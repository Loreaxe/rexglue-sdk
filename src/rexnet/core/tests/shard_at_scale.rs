// @file        rexnet/core/tests/shard_at_scale.rs
// @brief       A full shard, with players behind closed routers and players leaving.
//
// @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
//              All rights reserved.
//
// @license     BSD 3-Clause License
//              See LICENSE file in the project root for full license text.

//! 254 nodes, two in five refusing every connection they did not open. Needs a
//! release build, the `nft` tool and a network namespace of its own, so it is
//! run by hand:
//!
//!   unshare -rn sh -c 'ip link set lo up; cargo test --release \
//!     --features net-tests --test shard_at_scale -- --ignored --nocapture'
#![cfg(feature = "net-tests")]

use std::collections::{HashMap, HashSet};
use std::time::{Duration, Instant};

use libp2p::identity::Keypair;
use libp2p::multiaddr::Protocol;
use libp2p::{Multiaddr, PeerId};
use rexnet_core::engine::{self, Command, EngineConfig, EngineHandles, Event};
use rexnet_core::shard::SHARD_PLACES;
use tokio::sync::oneshot;

const TITLE: u32 = 0x7E57_0254;
/// Nodes that stand for the public DHT. Players are its clients, as in the game:
/// with none, players would be the DHT and its lookups would connect them all.
const DHT_NODES: usize = 10;

struct Node {
    handles: EngineHandles,
    addrs: Vec<Multiaddr>,
    heard: HashMap<PeerId, Instant>,
    requests: HashSet<PeerId>,
    connected: HashSet<PeerId>,
    errors: Vec<String>,
}

impl Node {
    async fn start(n: usize, title_id: u32, bootstrap: Vec<String>) -> Self {
        let dir = std::env::temp_dir().join(format!("rexnet-scale-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let config = EngineConfig {
            data_dir: dir,
            title_id,
            display_name: format!("node {n}"),
            bootstrap,
            listen_port: 0,
            game_port: 0,
            relays: Vec::new(),
            force_tunnel: true,
            loopback_only: false,
        };
        let handles = engine::spawn(Keypair::generate_ed25519(), config).await.expect("engine start");
        let mut node = Self {
            handles,
            addrs: Vec::new(),
            heard: HashMap::new(),
            requests: HashSet::new(),
            connected: HashSet::new(),
            errors: Vec::new(),
        };
        while node.addrs.is_empty() {
            tokio::time::sleep(Duration::from_millis(20)).await;
            let (tx, rx) = oneshot::channel();
            node.send(Command::LocalAddrs { reply: tx });
            node.addrs = rx.await.unwrap_or_default();
        }
        node
    }

    fn send(&self, command: Command) {
        let _ = self.handles.cmd_tx.send(command);
    }

    fn address(&self) -> String {
        self.addrs[0].clone().with(Protocol::P2p(self.handles.peer_id)).to_string()
    }

    fn dial(&self, to: &Node) {
        self.send(Command::ConnectManual { multiaddr: to.address() });
    }

    fn drain(&mut self) {
        while let Ok(event) = self.handles.evt_rx.try_recv() {
            match event {
                Event::ShardPresence { peer, .. } => {
                    self.heard.insert(peer, Instant::now());
                }
                Event::FriendRequest { peer, .. } => {
                    self.requests.insert(peer);
                }
                Event::PeerConnected { peer, .. } => {
                    self.connected.insert(peer);
                }
                Event::PeerDisconnected { peer, .. } => {
                    self.connected.remove(&peer);
                }
                Event::Error { message } => self.errors.push(message),
                _ => {}
            }
        }
    }
}

/// Drop what the nodes listening on `ports` did not ask for, as a home router does.
fn close_routers(ports: &HashSet<u16>) {
    let list: Vec<String> = ports.iter().map(u16::to_string).collect();
    let list = list.join(",");
    let rules = format!(
        "table inet routers {{\nchain input {{\ntype filter hook input priority 0;\n\
         udp dport {{ {list} }} ct state new drop\ntcp dport {{ {list} }} ct state new drop\n}}\n}}\n"
    );
    let file = std::env::temp_dir().join(format!("rexnet-scale-{}.nft", std::process::id()));
    std::fs::write(&file, rules).expect("rules file");
    let status = std::process::Command::new("nft").arg("-f").arg(&file).status().expect("nft");
    assert!(status.success(), "nft refused the rules: is this a namespace of its own?");
}

async fn wait(nodes: &mut [Node], limit: u64, mut done: impl FnMut(&[Node]) -> bool) -> Option<Duration> {
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(limit) {
        nodes.iter_mut().for_each(Node::drain);
        if done(nodes) {
            return Some(start.elapsed());
        }
        tokio::time::sleep(Duration::from_millis(250)).await;
    }
    None
}

#[ignore = "needs a release build and its own network namespace"]
#[tokio::test(flavor = "multi_thread")]
async fn a_full_shard_with_closed_routers_and_leavers() {
    // A smaller shard on a machine that cannot hold a full one.
    let count = std::env::var("SCALE_NODES")
        .map_or(usize::from(SHARD_PLACES), |n| n.parse().expect("SCALE_NODES is a number"));
    let closed = |n: usize| n % 5 >= 3;
    let contact = |n: usize| (n * 7 % n.clamp(1, 50)) / 5 * 5;

    let mut dht: Vec<Node> = Vec::new();
    for n in 0..DHT_NODES {
        let known = dht.iter().map(Node::address).collect();
        dht.push(Node::start(1000 + n, TITLE + 1, known).await);
    }
    let mut nodes = Vec::new();
    for n in 0..count {
        let known = [dht[n % DHT_NODES].address(), dht[(n + 3) % DHT_NODES].address()];
        nodes.push(Node::start(n, TITLE, known.to_vec()).await);
    }
    let ports: HashSet<u16> = nodes
        .iter()
        .enumerate()
        .filter(|(n, _)| closed(*n))
        .flat_map(|(_, node)| node.addrs.iter().flatten())
        .filter_map(|part| match part {
            Protocol::Udp(port) | Protocol::Tcp(port) => Some(port),
            _ => None,
        })
        .collect();
    close_routers(&ports);

    // Everybody arrives knowing one open player, as from an invite or the DHT.
    for (n, node) in nodes.iter().enumerate() {
        node.send(Command::ShardEnable { cap: 0 });
        if n != 0 {
            node.dial(&nodes[contact(n)]);
        }
    }
    let most = (count - 1) * 95 / 100;
    let first = wait(&mut nodes, 60, |all| all.iter().all(|n| !n.heard.is_empty())).await;
    println!("everyone heard somebody after {first:?}");
    for (n, node) in nodes.iter().enumerate().filter(|(_, node)| node.heard.is_empty()) {
        println!(
            "alone: node {n} {}, closed {}, knew node {}, connected to {}, errors {:?}",
            node.handles.peer_id, closed(n), contact(n), node.connected.len(), node.errors
        );
    }
    assert!(first.is_some(), "somebody was left alone");
    let full = wait(&mut nodes, 240, |all| all.iter().all(|n| n.heard.len() >= most)).await;
    let mut heard: Vec<usize> = nodes.iter().map(|n| n.heard.len()).collect();
    heard.sort_unstable();
    println!("everyone heard {most} of {} after {full:?} more; fewest {}", count - 1, heard[0]);
    assert!(full.is_some(), "the shard never filled: {heard:?}");

    // Requests to closed players the sender holds no connection to.
    let mut pairs = Vec::new();
    for from in (0..count).step_by(5).take(30) {
        let to = (0..count).find(|to| {
            let peer = nodes[*to].handles.peer_id;
            closed(*to) && !nodes[from].connected.contains(&peer) && !pairs.iter().any(|(_, t)| t == to)
        });
        pairs.push((from, to.expect("no closed player without a connection")));
    }
    for (from, to) in &pairs {
        nodes[*from].send(Command::FriendRequest { peer: nodes[*to].handles.peer_id, note: String::new() });
    }
    let arrived = |all: &[Node]| {
        pairs.iter().filter(|(from, to)| all[*to].requests.contains(&all[*from].handles.peer_id)).count()
    };
    let took = wait(&mut nodes, 60, |all| arrived(all) == pairs.len()).await;
    println!("{} of {} friend requests to closed players arrived; all after {took:?}", arrived(&nodes), pairs.len());
    assert!(took.is_some(), "friend requests were lost");

    // A quarter crash. The rest still hear each other.
    let mut left = Vec::new();
    for (n, node) in nodes.into_iter().enumerate() {
        if n % 4 == 0 {
            node.send(Command::Shutdown);
        } else {
            left.push(node);
        }
    }
    let gone_at = Instant::now() + Duration::from_secs(10);
    let here: HashSet<PeerId> = left.iter().map(|n| n.handles.peer_id).collect();
    let still = wait(&mut left, 120, |all| {
        all.iter().all(|n| {
            n.heard.iter().filter(|(p, at)| here.contains(p) && **at > gone_at).count() >= (here.len() - 1) * 95 / 100
        })
    })
    .await;
    println!("after a quarter left, the rest heard each other again within {still:?}");
    assert!(still.is_some(), "the shard fell apart when players left");
}
