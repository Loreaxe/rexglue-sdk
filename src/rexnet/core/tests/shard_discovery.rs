// @file        rexnet/core/tests/shard_discovery.rs
// @brief       Players find each other with no server and no DHT.
//
// @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
//              All rights reserved.
//
// @license     BSD 3-Clause License
//              See LICENSE file in the project root for full license text.

//! Main shards, introductions, and the address book over live nodes.
//!
//! mDNS introduces every node on a LAN by itself and hides what is tested here,
//! so run this where it cannot: `unshare -rn sh -c 'ip link set lo up; ...'`.
#![cfg(feature = "net-tests")]

use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use libp2p::identity::Keypair;
use libp2p::multiaddr::Protocol;
use libp2p::{Multiaddr, PeerId};
use rexnet_core::engine::{self, Command, EngineConfig, EngineHandles, Event};
use rexnet_core::shard;
use tokio::sync::oneshot;

struct Node {
    handles: EngineHandles,
    heard: HashSet<PeerId>,
}

impl Node {
    async fn start(dir: &Path, key: Keypair, title_id: u32) -> Self {
        Self::start_with(dir, key, title_id, false).await
    }

    /// Without mDNS and the DHT the only links are those the test makes.
    async fn start_alone(dir: &Path, key: Keypair, title_id: u32) -> Self {
        Self::start_with(dir, key, title_id, true).await
    }

    async fn start_with(dir: &Path, key: Keypair, title_id: u32, loopback_only: bool) -> Self {
        let config = EngineConfig {
            data_dir: dir.to_path_buf(),
            title_id,
            display_name: "test".into(),
            bootstrap: vec![],
            listen_port: 0,
            game_port: 0,
            relays: Vec::new(),
            force_tunnel: true,
            loopback_only,
        };
        let handles = engine::spawn(key, config).await.expect("engine start");
        Self { handles, heard: HashSet::new() }
    }

    fn send(&self, command: Command) {
        let _ = self.handles.cmd_tx.send(command);
    }

    fn enable(&self) {
        self.send(Command::ShardEnable { cap: 0 });
    }

    async fn shard(&self) -> Option<[u8; 16]> {
        let (tx, rx) = oneshot::channel();
        self.send(Command::ShardStatus { reply: tx });
        rx.await.unwrap_or(None)
    }

    /// Members heard on the shard topic since the start.
    fn heard(&mut self) -> &HashSet<PeerId> {
        while let Ok(event) = self.handles.evt_rx.try_recv() {
            if let Event::ShardPresence { peer, .. } = event {
                self.heard.insert(peer);
            }
        }
        &self.heard
    }

    async fn addrs(&self) -> Vec<Multiaddr> {
        let (tx, rx) = oneshot::channel();
        self.send(Command::LocalAddrs { reply: tx });
        let addrs: Vec<Multiaddr> = rx.await.unwrap_or_default();
        assert!(!addrs.is_empty(), "a node never reported a listen address");
        addrs
    }

    fn dial_addr(&self, to: PeerId, addr: &Multiaddr) {
        let addr = addr.clone().with(Protocol::P2p(to));
        self.send(Command::ConnectManual { multiaddr: addr.to_string() });
    }

    async fn dial(&self, to: &Node) {
        self.dial_addr(to.handles.peer_id, &to.addrs().await[0]);
    }
}

fn dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("rexnet-discovery-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    dir
}

async fn wait(limit: u64, mut done: impl FnMut() -> bool) -> Option<Duration> {
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(limit) {
        if done() {
            return Some(start.elapsed());
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    None
}

#[tokio::test(flavor = "multi_thread")]
async fn strangers_are_in_one_shard_before_they_meet() {
    const TITLE: u32 = 0x7E57_0101;
    let main = shard::main_shard(TITLE, 0, 254).shard_id;
    for name in ["s1", "s2"] {
        let node = Node::start(&dir(name), Keypair::generate_ed25519(), TITLE).await;
        node.enable();
        assert_eq!(node.shard().await, Some(main));
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_returning_player_finds_the_shard_from_the_address_book() {
    const TITLE: u32 = 0x7E57_0102;
    let (dir_a, key) = (dir("return-a"), Keypair::generate_ed25519());
    let b = Node::start(&dir("return-b"), Keypair::generate_ed25519(), TITLE).await;
    b.enable();
    let mut a = Node::start(&dir_a, key.clone(), TITLE).await;
    a.enable();
    tokio::time::sleep(Duration::from_millis(500)).await;
    a.dial(&b).await;
    wait(40, || !a.heard().is_empty()).await.expect("the pair never met");
    a.send(Command::Shutdown);
    wait(5, || dir_a.join("known_peers.txt").exists()).await.expect("no address book was written");
    tokio::time::sleep(Duration::from_secs(1)).await;

    // Same player, next launch: nobody introduces them this time.
    let mut again = Node::start(&dir_a, key, TITLE).await;
    again.enable();
    let took = wait(40, || !again.heard().is_empty()).await.expect("the address book led nowhere");
    println!("returning player heard the shard after {took:?}");
    assert!(took < Duration::from_secs(3), "a returning player waited {took:?}");
}

/// Both dial at once, on every address: several connections stand for a moment and
/// all but one or two close again. What the closing ones carried must not be lost.
#[tokio::test(flavor = "multi_thread")]
async fn players_who_dial_each_other_at_once_hear_each_other() {
    const TITLE: u32 = 0x7E57_0104;
    const PAIRS: usize = 40;
    let mut pairs = Vec::new();
    for n in 0..PAIRS {
        let a = Node::start_alone(&dir(&format!("once-a{n}")), Keypair::generate_ed25519(), TITLE).await;
        let b = Node::start_alone(&dir(&format!("once-b{n}")), Keypair::generate_ed25519(), TITLE).await;
        a.enable();
        b.enable();
        pairs.push((a, b));
    }
    tokio::time::sleep(Duration::from_millis(500)).await;
    for (a, b) in &pairs {
        let (to_a, to_b) = (a.addrs().await, b.addrs().await);
        for (at_a, at_b) in to_a.iter().zip(&to_b) {
            a.dial_addr(b.handles.peer_id, at_b);
            b.dial_addr(a.handles.peer_id, at_a);
        }
    }
    let took = wait(15, || pairs.iter_mut().all(|(a, b)| !a.heard().is_empty() && !b.heard().is_empty())).await;
    let deaf = pairs.iter_mut().filter_map(|(a, b)| (a.heard().is_empty() || b.heard().is_empty()).then_some(())).count();
    println!("{deaf} of {PAIRS} pairs stayed deaf; everyone heard after {took:?}");
    assert_eq!(deaf, 0, "pairs that are connected and do not hear each other");
}

/// How a game ends, in the tests below.
enum End {
    /// The process is gone and nobody was told.
    Crash,
    /// `rexnet_shutdown`.
    Quit,
}

/// A player meets another over QUIC, leaves and starts again at once. How long until
/// they hear the shard again?
fn leave_and_return(name: &str, title_id: u32, end: End) -> Option<Duration> {
    let runtime = || tokio::runtime::Builder::new_multi_thread().enable_all().build().unwrap();
    let ours = runtime();
    let (dir_a, key) = (dir(&format!("{name}-a")), Keypair::generate_ed25519());
    let (b, quic) = ours.block_on(async {
        let b = Node::start_alone(&dir(&format!("{name}-b")), Keypair::generate_ed25519(), title_id).await;
        b.enable();
        tokio::time::sleep(Duration::from_millis(500)).await;
        let quic = b.addrs().await.into_iter().find(|a| a.iter().any(|p| p == Protocol::QuicV1));
        (b, quic.expect("no QUIC address"))
    });
    let play = |limit| {
        let (dir_a, key, quic, to) = (dir_a.clone(), key.clone(), quic.clone(), b.handles.peer_id);
        async move {
            let mut a = Node::start_alone(&dir_a, key, title_id).await;
            a.enable();
            a.dial_addr(to, &quic);
            (wait(limit, || !a.heard().is_empty()).await, a)
        }
    };
    let theirs = runtime();
    let (met, node) = theirs.block_on(play(20));
    met.expect("the pair never met");
    if let End::Quit = end {
        node.send(Command::Shutdown);
        theirs.block_on(node.handles.cmd_tx.closed());
    }
    // Dropping the node would shut it down.
    std::mem::forget(node);
    theirs.shutdown_background();
    let (took, _node) = ours.block_on(play(60));
    println!("{name}: back, heard the shard after {took:?}");
    took
}

/// To the others the old connection stands until it times out after 10 s.
#[test]
fn a_player_back_from_a_crash_hears_the_shard() {
    let took = leave_and_return("crash", 0x7E57_0105, End::Crash);
    assert!(took.is_some_and(|t| t < Duration::from_secs(15)), "waited {took:?}");
}

#[test]
fn a_player_who_quit_hears_the_shard_at_once_when_back() {
    let took = leave_and_return("quit", 0x7E57_0106, End::Quit);
    assert!(took.is_some_and(|t| t < Duration::from_secs(4)), "waited {took:?}");
}

#[tokio::test(flavor = "multi_thread")]
async fn one_contact_leads_to_the_whole_shard() {
    const TITLE: u32 = 0x7E57_0103;
    const NODES: usize = 40;
    let mut nodes = Vec::new();
    for n in 0..NODES {
        nodes.push(Node::start(&dir(&format!("many-{n}")), Keypair::generate_ed25519(), TITLE).await);
    }
    tokio::time::sleep(Duration::from_secs(1)).await;
    nodes.iter().for_each(Node::enable);
    for node in &nodes[1..] {
        node.dial(&nodes[0]).await;
    }
    let took = wait(120, || nodes.iter_mut().all(|n| n.heard().len() >= NODES - 1)).await;
    let mut counts: Vec<usize> = nodes.iter_mut().map(|n| n.heard().len()).collect();
    counts.sort_unstable();
    println!("{NODES} nodes; everyone heard after {took:?}; heard per node {counts:?}");
    assert!(took.is_some(), "some members never heard the whole shard: {counts:?}");

    // Reached, not only heard: the book lists those a node was connected to.
    let hub = nodes[0].handles.peer_id.to_string();
    for node in &nodes {
        node.send(Command::Shutdown);
    }
    tokio::time::sleep(Duration::from_secs(2)).await;
    for n in 1..NODES {
        let text = std::fs::read_to_string(dir_path(&format!("many-{n}"))).unwrap_or_default();
        let others = text.lines().filter(|l| !l.starts_with(&hub)).count();
        assert!(others >= 8, "node {n} met only {others} members besides its contact");
    }
}

fn dir_path(name: &str) -> PathBuf {
    std::env::temp_dir()
        .join(format!("rexnet-discovery-{name}-{}", std::process::id()))
        .join("known_peers.txt")
}

/// One player of each title, and one more who has only met the first title's.
#[tokio::test(flavor = "multi_thread")]
async fn a_title_is_seen_from_another_through_one_link() {
    const OURS: u32 = 0x7E57_0107;
    const THEIRS: u32 = 0x7E57_0108;
    let there = Node::start(&dir("else-there"), Keypair::generate_ed25519(), THEIRS).await;
    let a = Node::start(&dir("else-a"), Keypair::generate_ed25519(), OURS).await;
    let mut b = Node::start(&dir("else-b"), Keypair::generate_ed25519(), OURS).await;
    for node in [&there, &a, &b] {
        node.enable();
    }
    for node in [&a, &b] {
        node.send(Command::WatchTitle { title_id: THEIRS });
    }
    tokio::time::sleep(Duration::from_millis(500)).await;
    a.dial(&there).await;
    b.dial(&a).await;
    let player = there.handles.peer_id;
    let mut members = HashSet::new();
    wait(90, || {
        while let Ok(event) = b.handles.evt_rx.try_recv() {
            match event {
                Event::PlayingElsewhere { peer, title_id: THEIRS, .. } if peer == player => return true,
                Event::ShardPresence { peer, .. } => {
                    members.insert(peer);
                }
                _ => {}
            }
        }
        false
    })
    .await
    .expect("the second player never heard of the other title's");
    assert!(!members.contains(&player), "a player of another title is no member of our shard");
}
