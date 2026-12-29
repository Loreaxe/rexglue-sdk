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
        let config = EngineConfig {
            data_dir: dir.to_path_buf(),
            title_id,
            display_name: "test".into(),
            bootstrap: vec![],
            listen_port: 0,
            game_port: 0,
            relays: Vec::new(),
            force_tunnel: true,
            loopback_only: false,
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

    async fn dial(&self, to: &Node) {
        let (tx, rx) = oneshot::channel();
        to.send(Command::LocalAddrs { reply: tx });
        let addrs: Vec<Multiaddr> = rx.await.unwrap_or_default();
        assert!(!addrs.is_empty(), "a node never reported a listen address");
        let addr = addrs[0].clone().with(libp2p::multiaddr::Protocol::P2p(to.handles.peer_id));
        self.send(Command::ConnectManual { multiaddr: addr.to_string() });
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
