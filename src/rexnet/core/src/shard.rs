// @file        rexnet/core/src/shard.rs
// @brief       Ambient title shards.
//
// @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
//              All rights reserved.
//
// @license     BSD 3-Clause License
//              See LICENSE file in the project root for full license text.

//! Ambient title shards — design spec §17.3.
//!
//! A shard is the "Connected" tier: up to 255 peers playing the same title,
//! joined automatically, carrying passive presence (orbs, lobby population).
//! It is **not** the game's own session — see [`crate::protocol::shard_key`]
//! for why the two must never share a DHT namespace.
//!
//! Placement and convergence live here as pure functions over a snapshot of
//! candidates, so the interesting behaviour (main shards, overflow, the walk
//! back) is testable without a swarm.

use serde::{Deserialize, Serialize};

/// Spec default; a title may lower it via config (§17.5).
pub const DEFAULT_SHARD_CAP: u16 = 255;

/// Members a /24 can address (`subnet::HOST_MAX`): the cap placement works to.
pub const SHARD_PLACES: u16 = 254;

/// Descriptor published under `rexnet/v1/title/<id>/shards` (§17.3.1) and
/// returned by the `/rexnet/shard/1.0.0` query.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ShardDesc {
    pub schema: u8, // = 1
    pub shard_id: [u8; 16],
    pub title_id: u32,
    /// Creator's wall clock, unix seconds. Advisory: used to pick the oldest
    /// shard, with `shard_id` as the tie-break so a wrong or hostile clock
    /// cannot stop peers agreeing.
    pub created_at: u64,
    pub cap: u16,
    /// Last known population. Advisory only — the authoritative count is the
    /// number of live gossipsub topic peers (§17.3.4).
    pub members_hint: u16,
    /// Creator. May have left; never treated as an authority.
    pub anchor: Vec<u8>,
}

impl ShardDesc {
    pub fn has_capacity(&self) -> bool {
        self.members_hint < self.cap
    }
}

/// A candidate shard plus what the local node knows about it.
#[derive(Debug, Clone)]
pub struct Candidate {
    pub desc: ShardDesc,
    /// Friends observed in this shard. Breaks a tie between main shards.
    pub friends_present: u16,
}

/// How many main shards a title has: 64 full shards is ~16,000 players.
pub const MAIN_SHARDS: u16 = 64;

/// A node in an overflow shard walks back only once the earlier one has this
/// many places free, so one departure does not set off a swap.
pub const RETURN_MARGIN: u16 = 16;

/// THE TITLE'S MAIN SHARDS ARE KNOWN, NOT FOUND (§17.3.2). Their ids follow from
/// the title id, so two nodes that have never heard of each other are already in
/// the same shard, and a node that finds nobody waits in the one everybody else
/// will enter. Nobody founds a shard, so a population cannot start split.
///
/// `created_at` is the index plus one: older than any shard a clock ever dated.
/// A build from before main shards walks to the oldest shard it hears of, which
/// brings it here by its own rule.
pub fn main_shard(title_id: u32, index: u16, cap: u16) -> ShardDesc {
    use sha2::{Digest, Sha256};
    let mut hash = Sha256::new();
    hash.update(b"rexnet-main-shard-v1");
    hash.update(title_id.to_be_bytes());
    hash.update(index.to_be_bytes());
    let mut shard_id = [0u8; 16];
    shard_id.copy_from_slice(&hash.finalize()[..16]);
    ShardDesc {
        schema: 1,
        shard_id,
        title_id,
        created_at: u64::from(index) + 1,
        cap,
        members_hint: 1,
        anchor: Vec::new(),
    }
}

/// Which main shard of `title_id` this id is, if it is one.
pub fn main_index(title_id: u32, shard_id: &[u8; 16]) -> Option<u16> {
    (0..MAIN_SHARDS).find(|index| main_shard(title_id, *index, 0).shard_id == *shard_id)
}

/// A descriptor dated as a main shard must be that main shard. Any other is a
/// forgery made to sort first.
pub fn genuine(desc: &ShardDesc) -> bool {
    desc.created_at > u64::from(MAIN_SHARDS)
        || main_index(desc.title_id, &desc.shard_id).is_some_and(|i| u64::from(i) + 1 == desc.created_at)
}

/// The main shard to be in: the first one not known to be full, unless a later
/// one with room holds more friends.
pub fn place(title_id: u32, cap: u16, candidates: &[Candidate]) -> ShardDesc {
    let known = |index: u16| {
        let id = main_shard(title_id, index, cap).shard_id;
        candidates.iter().find(move |c| c.desc.shard_id == id)
    };
    let full = |index: u16| known(index).is_some_and(|c| c.desc.members_hint >= cap);
    let friends = |index: u16| known(index).map_or(0, |c| c.friends_present);
    let first = (0..MAIN_SHARDS).find(|index| !full(*index)).unwrap_or(0);
    let best = (first..MAIN_SHARDS)
        .filter(|index| !full(*index))
        .max_by_key(|index| (friends(*index), std::cmp::Reverse(*index)))
        .unwrap_or(first);
    main_shard(title_id, best, cap)
}

/// Why a migration was or was not taken. Returned rather than a bare bool so
/// the caller can log the reason — shard churn is otherwise hard to explain.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Migration {
    Stay,
    MoveTo(ShardDesc),
}

/// Convergence (§17.3.3). A node outside the main shards walks to one. A node in
/// an overflow shard walks back to an earlier one that has RETURN_MARGIN places
/// free. Every step is to a strictly earlier shard, so the walk ends.
///
/// A GAME IN PROGRESS DOES NOT STOP THE WALK: the engine moves a node mid-game
/// without re-addressing anyone (its own address and every peer's stay pinned
/// until the game ends).
pub fn should_migrate(
    title_id: u32,
    cap: u16,
    current: &ShardDesc,
    candidates: &[Candidate],
) -> Migration {
    let Some(here) = main_index(title_id, &current.shard_id) else {
        return Migration::MoveTo(place(title_id, cap, candidates));
    };
    let room = cap.saturating_sub(RETURN_MARGIN);
    (0..here)
        .map(|index| main_shard(title_id, index, cap))
        // Only one we have heard from: silence is not room.
        .find(|main| {
            candidates
                .iter()
                .any(|c| c.desc.shard_id == main.shard_id && c.desc.members_hint < room)
        })
        .map_or(Migration::Stay, Migration::MoveTo)
}

/// The next main shard, for a node that has just entered one and found it over
/// its cap. `None` when it fits, or outside the main shards.
pub fn overflow(title_id: u32, cap: u16, current: &ShardDesc, members: u16) -> Option<ShardDesc> {
    if members <= cap {
        return None;
    }
    let next = main_index(title_id, &current.shard_id)? + 1;
    (next < MAIN_SHARDS).then(|| main_shard(title_id, next, cap))
}

/// What a rescan does with the DHT provider sweep (§17.3.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sweep {
    /// None in flight: start one.
    Start,
    /// One is in flight and still inside its budget: let it run.
    Keep,
    /// One has run past its budget: finish it where it stands, so its last
    /// step lands now and counts as the sweep.
    Finish,
}

/// ONE SWEEP AT A TIME, AND EVERY SWEEP ENDS. Only a sweep's last step marks
/// the DHT swept, and only a swept node may found a shard; a sweep replaced
/// before its last step is lost. `in_flight_for` is how long the current sweep
/// has run, `None` with none in flight.
pub fn sweep_step(
    in_flight_for: Option<std::time::Duration>,
    budget: std::time::Duration,
) -> Sweep {
    match in_flight_for {
        None => Sweep::Start,
        Some(age) if age >= budget => Sweep::Finish,
        Some(_) => Sweep::Keep,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TITLE: u32 = 0x4D53_0910;
    const CAP: u16 = 254;

    /// A shard from a build that founded its own.
    fn founded(id: u8, created_at: u64) -> ShardDesc {
        ShardDesc { shard_id: [id; 16], created_at, ..main_shard(TITLE, 0, CAP) }
    }

    fn main_with(index: u16, members: u16, friends: u16) -> Candidate {
        let desc = ShardDesc { members_hint: members, ..main_shard(TITLE, index, CAP) };
        Candidate { desc, friends_present: friends }
    }

    fn index_of(desc: &ShardDesc) -> Option<u16> {
        main_index(TITLE, &desc.shard_id)
    }

    #[test]
    fn strangers_agree_on_the_shard_without_meeting() {
        assert_eq!(place(TITLE, CAP, &[]), place(TITLE, CAP, &[]));
        assert_eq!(index_of(&place(TITLE, CAP, &[])), Some(0));
        assert_ne!(main_shard(TITLE, 0, CAP).shard_id, main_shard(TITLE + 1, 0, CAP).shard_id);
        // The id is a wire contract: changing the derivation splits the population.
        assert_eq!(main_shard(TITLE, 0, CAP).shard_id, main_shard(TITLE, 0, 1).shard_id);
    }

    #[test]
    fn every_main_shard_is_distinct_and_genuine() {
        let ids: std::collections::HashSet<_> =
            (0..MAIN_SHARDS).map(|i| main_shard(TITLE, i, CAP).shard_id).collect();
        assert_eq!(ids.len(), usize::from(MAIN_SHARDS));
        assert!((0..MAIN_SHARDS).all(|i| genuine(&main_shard(TITLE, i, CAP))));
    }

    #[test]
    fn a_shard_forged_to_sort_first_is_refused() {
        assert!(!genuine(&founded(7, 0)));
        assert!(!genuine(&founded(7, 1)));
        // A real main shard under a better date than its own.
        assert!(!genuine(&ShardDesc { created_at: 1, ..main_shard(TITLE, 3, CAP) }));
        assert!(genuine(&founded(7, 1_796_565_282)));
    }

    #[test]
    fn an_older_build_walks_to_the_main_shard_by_its_own_rule() {
        // That rule: strictly older by (created_at, shard_id) wins.
        let main = main_shard(TITLE, 0, CAP);
        let theirs = founded(0, 1_795_611_246);
        assert!((main.created_at, main.shard_id) < (theirs.created_at, theirs.shard_id));
    }

    #[test]
    fn a_founded_shard_is_left_for_the_main_one() {
        let Migration::MoveTo(to) = should_migrate(TITLE, CAP, &founded(1, 100_000), &[]) else {
            panic!("stayed in a founded shard");
        };
        assert_eq!(index_of(&to), Some(0));
    }

    #[test]
    fn nothing_draws_a_node_out_of_the_first_main_shard() {
        let here = main_shard(TITLE, 0, CAP);
        let others = [
            Candidate { desc: founded(1, 100_000), friends_present: 9 },
            main_with(1, 3, 9),
        ];
        assert_eq!(should_migrate(TITLE, CAP, &here, &others), Migration::Stay);
    }

    #[test]
    fn a_full_shard_overflows_into_the_next() {
        assert_eq!(index_of(&place(TITLE, CAP, &[main_with(0, CAP, 0)])), Some(1));
        let two_full = [main_with(0, CAP, 0), main_with(1, CAP, 0)];
        assert_eq!(index_of(&place(TITLE, CAP, &two_full)), Some(2));
        let here = main_shard(TITLE, 0, CAP);
        assert_eq!(overflow(TITLE, CAP, &here, CAP), None);
        assert_eq!(overflow(TITLE, CAP, &here, CAP + 1).as_ref().and_then(index_of), Some(1));
    }

    #[test]
    fn friends_choose_between_shards_with_room() {
        let candidates = [main_with(0, 200, 0), main_with(1, 20, 2)];
        assert_eq!(index_of(&place(TITLE, CAP, &candidates)), Some(1));
        let full = [main_with(0, 200, 0), main_with(1, CAP, 2)];
        assert_eq!(index_of(&place(TITLE, CAP, &full)), Some(0));
    }

    #[test]
    fn an_overflow_node_returns_only_when_there_is_real_room() {
        let here = main_shard(TITLE, 1, CAP);
        let move_from = |members| should_migrate(TITLE, CAP, &here, &[main_with(0, members, 0)]);
        assert_eq!(move_from(CAP - 1), Migration::Stay, "one free place set off a swap");
        assert!(matches!(move_from(CAP - RETURN_MARGIN - 1), Migration::MoveTo(_)));
        // Never heard from the earlier one: no claim that it has room.
        assert_eq!(should_migrate(TITLE, CAP, &here, &[]), Migration::Stay);
    }

    #[test]
    fn a_sweep_in_flight_is_kept_until_its_budget_then_finished() {
        use std::time::Duration;
        let budget = Duration::from_secs(15);
        assert_eq!(sweep_step(None, budget), Sweep::Start);
        assert_eq!(sweep_step(Some(Duration::ZERO), budget), Sweep::Keep);
        assert_eq!(sweep_step(Some(Duration::from_secs(14)), budget), Sweep::Keep);
        assert_eq!(sweep_step(Some(budget), budget), Sweep::Finish);
        assert_eq!(sweep_step(Some(Duration::from_secs(600)), budget), Sweep::Finish);
    }

    #[test]
    fn rescans_faster_than_the_walk_still_end_a_sweep() {
        // Rescans every 20 s, each finding a sweep of the previous tick still
        // walking (kad's own timeout is 60 s): the old rule replaced it every
        // time and no sweep ever ended. Under this one the second tick ends it.
        use std::time::Duration;
        let budget = Duration::from_secs(15);
        let rescan = Duration::from_secs(20);
        let mut started: Option<Duration> = None;
        let mut ended_at = None;
        for tick in 1..=30u64 {
            let now = rescan * tick as u32;
            match sweep_step(started.map(|s| now - s), budget) {
                Sweep::Start => started = Some(now),
                Sweep::Keep => {}
                Sweep::Finish => {
                    ended_at = Some(now);
                    break;
                }
            }
        }
        assert_eq!(ended_at, Some(Duration::from_secs(40)));
    }
}
