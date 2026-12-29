// @file        rexnet/core/src/knock.rs
// @brief       Asking a shard member we cannot dial to dial us.
//
// @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
//              All rights reserved.
//
// @license     BSD 3-Clause License
//              See LICENSE file in the project root for full license text.

//! A knock travels the shard's gossip, so it reaches a member no path of ours
//! does. It says who knocks and where they can be dialled, nothing else: what
//! we have to say waits for the connection, which is private.

use std::collections::HashMap;
use std::time::{Duration, Instant};

use libp2p::PeerId;
use serde::{Deserialize, Serialize};

/// One member is knocked for, and one knocker answered, once in this long.
const KNOCK_GAP: Duration = Duration::from_secs(20);
/// Knockers remembered. Beyond it none is answered until one ages out, so a
/// flood of identities cannot make us dial without end.
const KNOCKERS_MAX: usize = 64;

/// Postcard, on `protocol::knock_topic`. The knocker is the gossip message's
/// signed author; `record` is their signed address record.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Knock {
    pub schema: u8, // = 1
    pub to: Vec<u8>,
    pub record: Vec<u8>,
}

/// When each peer was last knocked for, and last answered.
#[derive(Default)]
pub struct Knocks {
    sent: HashMap<PeerId, Instant>,
    answered: HashMap<PeerId, Instant>,
}

impl Knocks {
    pub fn may_send(&mut self, to: &PeerId, now: Instant) -> bool {
        age_out(&mut self.sent, now);
        !self.sent.contains_key(to)
    }

    pub fn sent(&mut self, to: PeerId, now: Instant) {
        self.sent.insert(to, now);
    }

    /// True when this knock is to be answered with a dial, which is noted.
    pub fn answer(&mut self, from: PeerId, now: Instant) -> bool {
        age_out(&mut self.answered, now);
        if self.answered.len() >= KNOCKERS_MAX || self.answered.contains_key(&from) {
            return false;
        }
        self.answered.insert(from, now);
        true
    }
}

fn age_out(times: &mut HashMap<PeerId, Instant>, now: Instant) {
    times.retain(|_, at| now.saturating_duration_since(*at) < KNOCK_GAP);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_member_is_knocked_for_once_per_gap() {
        let (mut knocks, peer, now) = (Knocks::default(), PeerId::random(), Instant::now());
        assert!(knocks.may_send(&peer, now));
        knocks.sent(peer, now);
        assert!(!knocks.may_send(&peer, now + KNOCK_GAP / 2));
        assert!(knocks.may_send(&PeerId::random(), now));
        assert!(knocks.may_send(&peer, now + KNOCK_GAP));
    }

    #[test]
    fn a_flood_of_knockers_is_not_answered() {
        let (mut knocks, now) = (Knocks::default(), Instant::now());
        let first = PeerId::random();
        assert!(knocks.answer(first, now));
        assert!(!knocks.answer(first, now));
        for _ in 1..KNOCKERS_MAX {
            assert!(knocks.answer(PeerId::random(), now));
        }
        assert!(!knocks.answer(PeerId::random(), now));
        assert!(knocks.answer(PeerId::random(), now + KNOCK_GAP));
    }
}
