// @file        rexnet/core/src/address_book.rs
// @brief       Known RexNet peers: where they were reached, and their own signed word for it.
//
// @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
//              All rights reserved.
//
// @license     BSD 3-Clause License
//              See LICENSE file in the project root for full license text.

//! The address book: how a node reaches other players without a DHT walk.
//!
//! Two sources fill it. Peers we were connected to are kept on disk and dialled
//! at the next start. Peers we were told about arrive as signed peer records:
//! each is signed by the peer it describes, so whoever passes one on can
//! neither forge an address nor alter it.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::str::FromStr;

use libp2p::core::{PeerRecord, SignedEnvelope};
use libp2p::identity::Keypair;
use libp2p::multiaddr::Protocol;
use libp2p::{Multiaddr, PeerId};

/// Peers kept, in memory and on disk. More than one full shard.
pub const BOOK_PEERS: usize = 300;
/// Addresses kept per peer, and signed into our own record.
pub const BOOK_ADDRS: usize = 8;
/// A peer not reached for this long is not worth a dial at start-up.
const KEEP_SECS: u64 = 30 * 24 * 60 * 60;
/// A signed record older than this is not passed on: its addresses have moved.
const RECORD_SECS: u64 = 60 * 60;
/// How far ahead of our clock a record may be dated.
const CLOCK_SKEW_SECS: u64 = 24 * 60 * 60;
/// Largest encoded record accepted from a peer.
const RECORD_BYTES_MAX: usize = 4096;

#[derive(Debug, Clone, Default)]
struct Entry {
    addrs: Vec<Multiaddr>,
    /// Unix seconds of the last connection; 0 = only heard of.
    reached: u64,
    /// The peer's own signed record: (sequence, encoded envelope).
    record: Option<(u64, Vec<u8>)>,
    /// When the record was taken, by our clock.
    record_at: u64,
}

#[derive(Debug)]
pub struct AddressBook {
    path: PathBuf,
    entries: HashMap<PeerId, Entry>,
    dirty: bool,
}

/// Can this address be dialled, as far as its shape says?
fn dialable(addr: &Multiaddr, peer: &PeerId) -> bool {
    addr.len() <= 512
        && addr.iter().any(|p| matches!(p, Protocol::Tcp(n) if n != 0) || matches!(p, Protocol::QuicV1))
        && !addr.iter().any(|p| {
            matches!(p, Protocol::Ip4(ip) if ip.is_unspecified() || ip.is_multicast() || ip.is_broadcast())
                || matches!(p, Protocol::Ip6(ip) if ip.is_unspecified() || ip.is_multicast())
                || matches!(p, Protocol::Udp(0))
                || matches!(p, Protocol::Ws(_) | Protocol::Wss(_) | Protocol::WebTransport)
        })
        && !matches!(addr.iter().last(), Some(Protocol::P2p(id)) if id != *peer)
}

impl AddressBook {
    pub fn load(data_dir: &Path, now: u64) -> Self {
        let path = data_dir.join("known_peers.txt");
        let mut entries = HashMap::new();
        for line in std::fs::read_to_string(&path).unwrap_or_default().lines() {
            let mut fields = line.split('\t');
            let (Some(peer), Some(reached), Some(addrs)) = (fields.next(), fields.next(), fields.next())
            else {
                continue;
            };
            let (Ok(peer), Ok(reached)) = (PeerId::from_str(peer), reached.parse::<u64>()) else {
                continue;
            };
            if now.saturating_sub(reached) > KEEP_SECS || entries.len() >= BOOK_PEERS {
                continue;
            }
            let addrs: Vec<Multiaddr> = addrs
                .split(' ')
                .filter_map(|a| a.parse().ok())
                .filter(|a| dialable(a, &peer))
                .take(BOOK_ADDRS)
                .collect();
            if !addrs.is_empty() {
                // A clock set back must not make an entry immortal.
                let reached = reached.min(now);
                entries.insert(peer, Entry { addrs, reached, ..Entry::default() });
            }
        }
        Self { path, entries, dirty: false }
    }

    /// Write the reached peers out, if anything changed. Replaces the file in
    /// one step, so a crash leaves the old one whole.
    pub fn save(&mut self) {
        if !self.dirty {
            return;
        }
        self.dirty = false;
        let mut text = String::new();
        for (peer, entry) in self.newest_first().filter(|(_, e)| e.reached != 0) {
            let addrs: Vec<String> = entry.addrs.iter().map(|a| a.to_string()).collect();
            text.push_str(&format!("{peer}\t{}\t{}\n", entry.reached, addrs.join(" ")));
        }
        if let Some(parent) = self.path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let temp = self.path.with_extension("tmp");
        if let Err(err) = std::fs::write(&temp, text).and_then(|()| std::fs::rename(&temp, &self.path)) {
            tracing::warn!(%err, "failed to persist known peers");
        }
    }

    fn newest_first(&self) -> impl Iterator<Item = (&PeerId, &Entry)> {
        let mut all: Vec<_> = self.entries.iter().collect();
        all.sort_by(|a, b| b.1.reached.cmp(&a.1.reached).then_with(|| a.0.cmp(b.0)));
        all.into_iter()
    }

    /// Room for one more: the peer reached longest ago makes way, and one only
    /// heard of makes way before any we have reached.
    fn make_room(&mut self, peer: &PeerId) {
        if self.entries.contains_key(peer) || self.entries.len() < BOOK_PEERS {
            return;
        }
        let oldest = self
            .entries
            .iter()
            .min_by_key(|(_, e)| (e.reached, e.record_at))
            .map(|(p, _)| *p);
        if let Some(oldest) = oldest {
            self.entries.remove(&oldest);
        }
    }

    /// Somebody handed us this address. Dialled again until the peer is reached,
    /// and written out only then.
    pub fn told(&mut self, peer: PeerId, addr: Multiaddr) {
        if !dialable(&addr, &peer) {
            return;
        }
        self.make_room(&peer);
        let entry = self.entries.entry(peer).or_default();
        if !entry.addrs.contains(&addr) {
            entry.addrs.insert(0, addr);
            entry.addrs.truncate(BOOK_ADDRS);
        }
    }

    /// We are connected to this peer; these addresses are its own or worked.
    pub fn reached(&mut self, peer: PeerId, addrs: impl IntoIterator<Item = Multiaddr>, now: u64) {
        let fresh: Vec<Multiaddr> = addrs.into_iter().filter(|a| dialable(a, &peer)).collect();
        if fresh.is_empty() && !self.entries.contains_key(&peer) {
            return;
        }
        self.make_room(&peer);
        let entry = self.entries.entry(peer).or_default();
        entry.reached = now;
        for addr in fresh.into_iter().rev() {
            entry.addrs.retain(|a| *a != addr);
            entry.addrs.insert(0, addr);
        }
        entry.addrs.truncate(BOOK_ADDRS);
        self.dirty = true;
    }

    /// Take a signed record. The peer it names when it is genuine, current and
    /// newer than the one held, and whether it states an address we did not have;
    /// `None` otherwise.
    pub fn learn(&mut self, encoded: &[u8], now: u64) -> Option<(PeerId, bool)> {
        if encoded.len() > RECORD_BYTES_MAX {
            return None;
        }
        let envelope = SignedEnvelope::from_protobuf_encoding(encoded).ok()?;
        let record = PeerRecord::from_signed_envelope(envelope).ok()?;
        let (peer, seq) = (record.peer_id(), record.seq());
        if seq > now + CLOCK_SKEW_SECS || now.saturating_sub(seq) > RECORD_SECS + CLOCK_SKEW_SECS {
            return None;
        }
        if self.entries.get(&peer).and_then(|e| e.record.as_ref()).is_some_and(|(held, _)| *held >= seq) {
            return None;
        }
        let addrs: Vec<Multiaddr> =
            record.addresses().iter().filter(|a| dialable(a, &peer)).take(BOOK_ADDRS).cloned().collect();
        if addrs.is_empty() {
            return None;
        }
        self.make_room(&peer);
        let entry = self.entries.entry(peer).or_default();
        let moved = addrs.iter().any(|a| !entry.addrs.contains(a));
        entry.addrs = addrs;
        entry.record = Some((seq, encoded.to_vec()));
        entry.record_at = now;
        Some((peer, moved))
    }

    pub fn addresses(&self, peer: &PeerId) -> Vec<Multiaddr> {
        self.entries.get(peer).map(|e| e.addrs.clone()).unwrap_or_default()
    }

    /// Records to pass on for `peers`, at most `max`, in the order given.
    pub fn records<'a>(
        &self,
        peers: impl IntoIterator<Item = &'a PeerId>,
        max: usize,
        now: u64,
    ) -> Vec<Vec<u8>> {
        peers
            .into_iter()
            .filter_map(|peer| self.entries.get(peer))
            .filter(|e| now.saturating_sub(e.record_at) <= RECORD_SECS)
            .filter_map(|e| e.record.as_ref().map(|(_, bytes)| bytes.clone()))
            .take(max)
            .collect()
    }

    /// Who to dial first with nobody connected: most recently reached first.
    pub fn best(&self, max: usize) -> Vec<PeerId> {
        self.newest_first().take(max).map(|(peer, _)| *peer).collect()
    }
}

/// Our own record, signed. `None` with no address worth giving out.
pub fn own_record(keypair: &Keypair, addrs: &[Multiaddr]) -> Option<Vec<u8>> {
    let peer = keypair.public().to_peer_id();
    let addrs: Vec<Multiaddr> = addrs.iter().filter(|a| dialable(a, &peer)).take(BOOK_ADDRS).cloned().collect();
    if addrs.is_empty() {
        return None;
    }
    let record = PeerRecord::new(keypair, addrs).ok()?;
    Some(record.into_signed_envelope().into_protobuf_encoding())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_address_we_were_told_is_dialled_but_not_written_out() {
        let dir = dir("told");
        let mut book = AddressBook::load(&dir, now());
        let peer = PeerId::random();
        book.told(peer, addr(7));
        assert_eq!(book.best(8), vec![peer]);
        assert_eq!(book.addresses(&peer), vec![addr(7)]);
        book.reached(PeerId::random(), [addr(8)], now());
        book.save();
        assert!(AddressBook::load(&dir, now()).addresses(&peer).is_empty());
    }

    fn now() -> u64 {
        std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap().as_secs()
    }

    fn addr(n: u8) -> Multiaddr {
        format!("/ip4/203.0.113.{n}/udp/4001/quic-v1").parse().unwrap()
    }

    fn dir(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("rexnet-book-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        dir
    }

    #[test]
    fn reached_peers_survive_a_restart_newest_first() {
        let dir = dir("restart");
        let (a, b, heard) = (PeerId::random(), PeerId::random(), Keypair::generate_ed25519());
        let mut book = AddressBook::load(&dir, 1000);
        book.reached(a, [addr(1)], 1000);
        book.reached(b, [addr(2)], 2000);
        book.save();
        let mut again = AddressBook::load(&dir, 3000);
        assert_eq!(again.best(8), vec![b, a]);
        assert_eq!(again.addresses(&a), vec![addr(1)]);
        // One only heard of is not written out.
        again.learn(&own_record(&heard, &[addr(3)]).unwrap(), now());
        again.dirty = true;
        again.save();
        assert_eq!(AddressBook::load(&dir, 3000).best(8).len(), 2);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn stale_and_broken_lines_are_dropped() {
        let dir = dir("stale");
        std::fs::create_dir_all(&dir).unwrap();
        let good = PeerId::random();
        std::fs::write(
            dir.join("known_peers.txt"),
            format!("{good}\t{KEEP_SECS}\t{}\n{}\t1\t{}\nrubbish\n{}\t9\t/ip4/0.0.0.0/tcp/1\n",
                addr(1), PeerId::random(), addr(2), PeerId::random()),
        )
        .unwrap();
        assert_eq!(AddressBook::load(&dir, KEEP_SECS + 100).best(8), vec![good]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_record_is_taken_only_from_the_peer_it_names() {
        let mut book = AddressBook::load(&dir("signed"), now());
        let key = Keypair::generate_ed25519();
        let peer = key.public().to_peer_id();
        let mut bytes = own_record(&key, &[addr(7)]).unwrap();
        assert_eq!(book.learn(&bytes, now()), Some((peer, true)));
        assert_eq!(book.addresses(&peer), vec![addr(7)]);
        // The same record again is not news.
        assert_eq!(book.learn(&bytes, now()), None);
        assert_eq!(book.records([&peer], 8, now()).len(), 1);
        assert!(book.records([&peer], 8, now() + RECORD_SECS + 1).is_empty(), "a stale record was passed on");
        // Altered in passing: refused.
        let mut other = AddressBook::load(&dir("signed2"), now());
        let at = bytes.len() / 2;
        bytes[at] ^= 1;
        assert_eq!(other.learn(&bytes, now()), None);
    }

    #[test]
    fn a_full_book_drops_the_heard_of_before_the_reached() {
        let mut book = AddressBook::load(&dir("full"), now());
        let friend = PeerId::random();
        book.reached(friend, [addr(1)], 5);
        for _ in 0..BOOK_PEERS + 20 {
            let key = Keypair::generate_ed25519();
            assert!(book.learn(&own_record(&key, &[addr(2)]).unwrap(), now()).is_some());
        }
        assert_eq!(book.entries.len(), BOOK_PEERS);
        assert_eq!(book.best(1), vec![friend]);
    }
}
