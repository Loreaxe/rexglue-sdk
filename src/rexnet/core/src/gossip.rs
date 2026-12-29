// @file        rexnet/core/src/gossip.rs
// @brief       Gossipsub that keeps its subscriptions when a second connection closes.
//
// @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
//              All rights reserved.
//
// @license     BSD 3-Clause License
//              See LICENSE file in the project root for full license text.

//! Gossipsub that keeps its subscriptions when a second connection closes.
//!
//! libp2p's gossipsub tells a peer our topics once, when the first connection to
//! it stands. All connections to a peer take from one queue, so whichever is
//! polled first carries that message. Two players who dial each other at the same
//! moment hold two or three connections for a moment, and the extra ones close
//! again. When one of those had taken the message, the peer never learned that we
//! are on the topic: connected, and deaf to each other until they reconnect.
//!
//! A player who comes back before we noticed that they were gone is the same case:
//! their node is new and knows nothing of us, but to us it is a second connection.
//!
//! So our topics are told again with each further connection and after each one that
//! closes beside another. A peer that knows them already ignores that.

use std::ops::{Deref, DerefMut};
use std::task::{Context, Poll};

use libp2p::core::transport::PortUse;
use libp2p::core::{ConnectedPoint, Endpoint};
use libp2p::gossipsub;
use libp2p::swarm::behaviour::ConnectionEstablished;
use libp2p::swarm::{
    ConnectionDenied, ConnectionId, FromSwarm, NetworkBehaviour, THandler, THandlerInEvent,
    THandlerOutEvent, ToSwarm,
};
use libp2p::{Multiaddr, PeerId};

pub struct Behaviour(gossipsub::Behaviour);

impl Behaviour {
    pub fn new(inner: gossipsub::Behaviour) -> Self {
        Self(inner)
    }

    /// Tell `peer_id` our topics. Gossipsub has no call for this; it does it, and
    /// without peer scoring nothing else, for a peer whose first connection stands.
    fn tell_topics(
        &mut self,
        peer_id: PeerId,
        connection_id: ConnectionId,
        endpoint: &ConnectedPoint,
    ) {
        self.0.on_swarm_event(FromSwarm::ConnectionEstablished(ConnectionEstablished {
            peer_id,
            connection_id,
            endpoint,
            failed_addresses: &[],
            other_established: 0,
        }));
    }
}

impl Deref for Behaviour {
    type Target = gossipsub::Behaviour;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl DerefMut for Behaviour {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}

impl NetworkBehaviour for Behaviour {
    type ConnectionHandler = <gossipsub::Behaviour as NetworkBehaviour>::ConnectionHandler;
    type ToSwarm = gossipsub::Event;

    fn handle_pending_inbound_connection(
        &mut self,
        id: ConnectionId,
        local: &Multiaddr,
        remote: &Multiaddr,
    ) -> Result<(), ConnectionDenied> {
        self.0.handle_pending_inbound_connection(id, local, remote)
    }

    fn handle_established_inbound_connection(
        &mut self,
        id: ConnectionId,
        peer: PeerId,
        local: &Multiaddr,
        remote: &Multiaddr,
    ) -> Result<THandler<Self>, ConnectionDenied> {
        self.0.handle_established_inbound_connection(id, peer, local, remote)
    }

    fn handle_pending_outbound_connection(
        &mut self,
        id: ConnectionId,
        peer: Option<PeerId>,
        addresses: &[Multiaddr],
        role: Endpoint,
    ) -> Result<Vec<Multiaddr>, ConnectionDenied> {
        self.0.handle_pending_outbound_connection(id, peer, addresses, role)
    }

    fn handle_established_outbound_connection(
        &mut self,
        id: ConnectionId,
        peer: PeerId,
        address: &Multiaddr,
        role: Endpoint,
        port_use: PortUse,
    ) -> Result<THandler<Self>, ConnectionDenied> {
        self.0.handle_established_outbound_connection(id, peer, address, role, port_use)
    }

    fn on_swarm_event(&mut self, event: FromSwarm) {
        self.0.on_swarm_event(event);
        match event {
            FromSwarm::ConnectionEstablished(e) if e.other_established != 0 => {
                self.tell_topics(e.peer_id, e.connection_id, e.endpoint);
            }
            FromSwarm::ConnectionClosed(e) if e.remaining_established != 0 => {
                self.tell_topics(e.peer_id, e.connection_id, e.endpoint);
            }
            _ => {}
        }
    }

    fn on_connection_handler_event(
        &mut self,
        peer: PeerId,
        id: ConnectionId,
        event: THandlerOutEvent<Self>,
    ) {
        self.0.on_connection_handler_event(peer, id, event);
    }

    fn poll(
        &mut self,
        cx: &mut Context<'_>,
    ) -> Poll<ToSwarm<Self::ToSwarm, THandlerInEvent<Self>>> {
        self.0.poll(cx)
    }
}
