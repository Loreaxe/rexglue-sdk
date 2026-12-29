// @file        rexnet/core/src/loopback.rs
// @brief       The transport of a node that never leaves this machine.
//
// @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
//              All rights reserved.
//
// @license     BSD 3-Clause License
//              See LICENSE file in the project root for full license text.

//! The transport of a node that never leaves this machine
//! ([`crate::engine::EngineConfig::loopback_only`]).
//!
//! Addresses to dial come from many places: the address book, kad, identify,
//! invites, the player. They all end in the transport, so the rule is kept
//! there, once, and no address learned from a peer can get around it.

use std::pin::Pin;
use std::task::{Context, Poll};

use libp2p::core::muxing::StreamMuxerBox;
use libp2p::core::transport::{Boxed, DialOpts, ListenerId, TransportError, TransportEvent};
use libp2p::core::upgrade::Version;
use libp2p::core::Transport;
use libp2p::identity::Keypair;
use libp2p::multiaddr::Protocol;
use libp2p::{Multiaddr, PeerId};

use crate::engine::BoxError;

/// Does this address start on this machine? A host name does not: resolving it
/// would already ask a server.
pub fn is_loopback(addr: &Multiaddr) -> bool {
    match addr.iter().next() {
        Some(Protocol::Ip4(ip)) => ip.is_loopback(),
        Some(Protocol::Ip6(ip)) => ip.is_loopback(),
        _ => false,
    }
}

/// Listens on and dials loopback addresses only.
pub struct LoopbackOnly<T>(T);

impl<T: Transport + Unpin> Transport for LoopbackOnly<T> {
    type Output = T::Output;
    type Error = T::Error;
    type ListenerUpgrade = T::ListenerUpgrade;
    type Dial = T::Dial;

    fn listen_on(
        &mut self,
        id: ListenerId,
        addr: Multiaddr,
    ) -> Result<(), TransportError<Self::Error>> {
        if !is_loopback(&addr) {
            return Err(TransportError::MultiaddrNotSupported(addr));
        }
        self.0.listen_on(id, addr)
    }

    fn remove_listener(&mut self, id: ListenerId) -> bool {
        self.0.remove_listener(id)
    }

    fn dial(
        &mut self,
        addr: Multiaddr,
        opts: DialOpts,
    ) -> Result<Self::Dial, TransportError<Self::Error>> {
        if !is_loopback(&addr) {
            tracing::debug!(%addr, "loopback only: dial refused");
            return Err(TransportError::MultiaddrNotSupported(addr));
        }
        self.0.dial(addr, opts)
    }

    fn poll(
        mut self: Pin<&mut Self>,
        cx: &mut Context<'_>,
    ) -> Poll<TransportEvent<Self::ListenerUpgrade, Self::Error>> {
        Pin::new(&mut self.0).poll(cx)
    }
}

/// TCP and QUIC as every node has them, behind the rule.
pub fn transport(
    keypair: &Keypair,
) -> Result<LoopbackOnly<Boxed<(PeerId, StreamMuxerBox)>>, BoxError> {
    let tcp = libp2p::tcp::tokio::Transport::new(libp2p::tcp::Config::default().nodelay(true))
        .upgrade(Version::V1Lazy)
        .authenticate(libp2p::noise::Config::new(keypair)?)
        .multiplex(libp2p::yamux::Config::default())
        .map(|(peer, muxer), _| (peer, StreamMuxerBox::new(muxer)));
    let quic = libp2p::quic::tokio::Transport::new(libp2p::quic::Config::new(keypair))
        .map(|(peer, muxer), _| (peer, StreamMuxerBox::new(muxer)));
    Ok(LoopbackOnly(tcp.or_transport(quic).map(|either, _| either.into_inner()).boxed()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use libp2p::core::transport::PortUse;
    use libp2p::core::Endpoint;
    use std::future::Ready;
    use std::io;

    /// Counts what gets through, and opens nothing.
    #[derive(Default)]
    struct Counter {
        listens: usize,
        dials: usize,
    }

    impl Transport for Counter {
        type Output = ();
        type Error = io::Error;
        type ListenerUpgrade = Ready<Result<(), io::Error>>;
        type Dial = Ready<Result<(), io::Error>>;

        fn listen_on(
            &mut self,
            _: ListenerId,
            _: Multiaddr,
        ) -> Result<(), TransportError<io::Error>> {
            self.listens += 1;
            Ok(())
        }

        fn remove_listener(&mut self, _: ListenerId) -> bool {
            false
        }

        fn dial(
            &mut self,
            _: Multiaddr,
            _: DialOpts,
        ) -> Result<Self::Dial, TransportError<io::Error>> {
            self.dials += 1;
            Ok(std::future::ready(Ok(())))
        }

        fn poll(
            self: Pin<&mut Self>,
            _: &mut Context<'_>,
        ) -> Poll<TransportEvent<Self::ListenerUpgrade, io::Error>> {
            Poll::Pending
        }
    }

    const OPTS: DialOpts = DialOpts { role: Endpoint::Dialer, port_use: PortUse::Reuse };

    #[test]
    fn loopback_addresses_pass() {
        let mut transport = LoopbackOnly(Counter::default());
        for addr in ["/ip4/127.0.0.1/tcp/4001", "/ip6/::1/udp/4001/quic-v1"] {
            let addr: Multiaddr = addr.parse().unwrap();
            assert!(transport.listen_on(ListenerId::next(), addr.clone()).is_ok(), "{addr}");
            assert!(transport.dial(addr.clone(), OPTS).is_ok(), "{addr}");
        }
        assert_eq!((transport.0.listens, transport.0.dials), (2, 2));
    }

    #[test]
    fn every_other_address_is_refused() {
        let mut transport = LoopbackOnly(Counter::default());
        for addr in [
            "/ip4/0.0.0.0/tcp/0",
            "/ip6/::/udp/0/quic-v1",
            "/ip4/192.168.1.2/tcp/4001",
            "/ip4/203.0.113.9/udp/4001/quic-v1",
            "/ip6/2001:db8::1/tcp/4001",
            "/dns4/localhost/tcp/4001",
            "/dnsaddr/example.invalid",
        ] {
            let addr: Multiaddr = addr.parse().unwrap();
            assert!(transport.listen_on(ListenerId::next(), addr.clone()).is_err(), "{addr}");
            assert!(transport.dial(addr.clone(), OPTS).is_err(), "{addr}");
        }
        assert_eq!((transport.0.listens, transport.0.dials), (0, 0));
    }
}
