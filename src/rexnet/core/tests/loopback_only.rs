// @file        rexnet/core/tests/loopback_only.rs
// @brief       A node told to stay on this machine does.
//
// @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
//              All rights reserved.
//
// @license     BSD 3-Clause License
//              See LICENSE file in the project root for full license text.

//! `loopback_only` is what tests of a whole game run with, so it must hold: the
//! node listens on loopback addresses alone and still meets a second node through
//! a stated address.
//!
//! Needs no `net-tests`: nothing here leaves the machine. That mDNS and UPnP are
//! not built is checked beside the behaviours in `engine.rs`, and that any other
//! address is refused in `loopback.rs`.

use std::path::{Path, PathBuf};
use std::time::Duration;

use libp2p::multiaddr::Protocol;
use libp2p::Multiaddr;
use rexnet_core::engine::{self, Command, EngineConfig, EngineHandles};
use rexnet_core::loopback::is_loopback;
use tokio::sync::oneshot;

const TIMEOUT: Duration = Duration::from_secs(20);

/// A data folder that goes with the test.
struct TempDir(PathBuf);

impl TempDir {
    fn new(name: &str) -> Self {
        let path = std::env::temp_dir()
            .join(format!("rexnet-loopback-test-{}-{name}", std::process::id()));
        std::fs::create_dir_all(&path).expect("temp dir");
        Self(path)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

async fn spawn_node(dir: &Path) -> EngineHandles {
    engine::spawn(
        libp2p::identity::Keypair::generate_ed25519(),
        EngineConfig {
            data_dir: dir.to_path_buf(),
            title_id: 0x4D53_0917,
            display_name: "loopback".into(),
            bootstrap: vec![],
            listen_port: 0,
            game_port: 0,
            relays: Vec::new(),
            force_tunnel: false,
            loopback_only: true,
        },
    )
    .await
    .expect("engine start")
}

/// The listen addresses, once both QUIC and TCP have reported theirs.
async fn listen_addrs(node: &EngineHandles) -> Vec<Multiaddr> {
    tokio::time::timeout(TIMEOUT, async {
        loop {
            let (reply, addrs) = oneshot::channel();
            node.cmd_tx.send(Command::LocalAddrs { reply }).expect("engine gone");
            let addrs = addrs.await.expect("engine gone");
            let quic = addrs.iter().any(|a| a.iter().any(|p| p == Protocol::QuicV1));
            let tcp = addrs.iter().any(|a| a.iter().any(|p| matches!(p, Protocol::Tcp(_))));
            if quic && tcp {
                return addrs;
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
    })
    .await
    .expect("the node never reported its listen addresses")
}

#[tokio::test(flavor = "multi_thread")]
async fn it_listens_on_loopback_and_meets_a_stated_peer() {
    let (dir_a, dir_b) = (TempDir::new("a"), TempDir::new("b"));
    let a = spawn_node(&dir_a.0).await;
    let b = spawn_node(&dir_b.0).await;

    let addrs = listen_addrs(&a).await;
    for addr in addrs.iter().chain(&listen_addrs(&b).await) {
        assert!(is_loopback(addr), "listens on {addr}");
    }

    for addr in addrs {
        let multiaddr = addr.with(Protocol::P2p(a.peer_id)).to_string();
        b.cmd_tx.send(Command::ConnectManual { multiaddr }).expect("engine gone");
    }

    // The game socket too: the punched endpoint is a loopback address. A punch
    // asked for before the connection stands fails, so it is asked again.
    let endpoint = tokio::time::timeout(TIMEOUT, async {
        loop {
            let (reply, punched) = oneshot::channel();
            b.cmd_tx
                .send(Command::Punch { peer: a.peer_id, reply: Some(reply) })
                .expect("engine gone");
            if let Ok(Ok(endpoint)) = punched.await {
                return endpoint;
            }
            tokio::time::sleep(Duration::from_millis(200)).await;
        }
    })
    .await
    .expect("the nodes never met");
    assert!(endpoint.ip().is_loopback(), "plays over {endpoint}");

    let _ = a.cmd_tx.send(Command::Shutdown);
    let _ = b.cmd_tx.send(Command::Shutdown);
}
