// @file        rexnet/core/src/elsewhere.rs
// @brief       Who is playing the other titles we watch.
//
// @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
//              All rights reserved.
//
// @license     BSD 3-Clause License
//              See LICENSE file in the project root for full license text.

//! The players of other titles, as their own shards see them.
//!
//! A shard is one title's, and we are in ours. A player of another title tells
//! us who is in theirs, and every player of ours we pass that to can answer the
//! same question, so one link between two titles serves both shards. It is for
//! showing and for friend requests: a title's games are joined from that title.
//!
//! What is here is hearsay. Each entry carries the time since the player was
//! last heard by somebody in their own shard, which only grows as it is passed
//! on, so a player who left drops out everywhere.

use std::collections::HashMap;
use std::time::{Duration, Instant};

use libp2p::PeerId;
use serde::{Deserialize, Serialize};

/// A player not heard in their own shard for this long is gone.
pub const FORGET: Duration = Duration::from_secs(180);
/// With nothing heard for this long, the DHT is asked for the title's players.
pub const STALE: Duration = Duration::from_secs(90);
/// Between two DHT searches for one title.
pub const SEARCH_GAP: Duration = Duration::from_secs(60);
/// Players of one title kept, and taken from one answer.
pub const PLAYERS_MAX: usize = 254;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Playing {
    pub peer: Vec<u8>,
    pub state: u8, // as ShardBeat
    /// Seconds since the player was heard in their shard.
    pub age: u16,
}

impl Playing {
    pub fn new(peer: &PeerId, state: u8, heard: Instant, now: Instant) -> Self {
        let age = now.saturating_duration_since(heard).as_secs().min(u64::from(u16::MAX));
        Self { peer: peer.to_bytes(), state, age: age as u16 }
    }
}

#[derive(Default)]
struct Title {
    players: HashMap<PeerId, (u8, Instant)>,
    searched: Option<Instant>,
}

#[derive(Default)]
pub struct Elsewhere {
    titles: HashMap<u32, Title>,
}

impl Elsewhere {
    pub fn watch(&mut self, title_id: u32) {
        self.titles.entry(title_id).or_default();
    }

    pub fn watched(&self) -> Vec<u32> {
        self.titles.keys().copied().collect()
    }

    /// Take what a peer said. Returns the players it brought newer word of.
    pub fn learn(&mut self, title_id: u32, said: &[Playing], now: Instant) -> Vec<(PeerId, u8, u16)> {
        let Some(title) = self.titles.get_mut(&title_id) else { return Vec::new() };
        title.players.retain(|_, (_, heard)| now.saturating_duration_since(*heard) < FORGET);
        let mut news = Vec::new();
        for playing in said.iter().take(PLAYERS_MAX) {
            let Ok(peer) = PeerId::from_bytes(&playing.peer) else { continue };
            let age = Duration::from_secs(u64::from(playing.age));
            let Some(heard) = now.checked_sub(age).filter(|_| age < FORGET) else { continue };
            let known = title.players.get(&peer);
            if known.is_some_and(|(_, at)| *at >= heard)
                || (known.is_none() && title.players.len() >= PLAYERS_MAX)
            {
                continue;
            }
            title.players.insert(peer, (playing.state, heard));
            news.push((peer, playing.state, playing.age));
        }
        news
    }

    /// What we tell a peer that asks about `title_id`.
    pub fn players(&self, title_id: u32, now: Instant) -> Vec<Playing> {
        self.titles.get(&title_id).map_or_else(Vec::new, |title| {
            title
                .players
                .iter()
                .filter(|(_, (_, heard))| now.saturating_duration_since(*heard) < FORGET)
                .map(|(peer, (state, heard))| Playing::new(peer, *state, *heard, now))
                .collect()
        })
    }

    /// Whether to search the DHT for this title's players now; counted as done.
    pub fn search_due(&mut self, title_id: u32, now: Instant) -> bool {
        let Some(title) = self.titles.get_mut(&title_id) else { return false };
        let fresh = title.players.values().any(|(_, h)| now.saturating_duration_since(*h) < STALE);
        let lately = title.searched.is_some_and(|at| now.saturating_duration_since(at) < SEARCH_GAP);
        if fresh || lately {
            return false;
        }
        title.searched = Some(now);
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TITLE: u32 = 7;

    #[test]
    fn word_of_a_player_ages_as_it_is_passed_on() {
        let start = Instant::now();
        let at = |s: u64| start + Duration::from_secs(s);
        let player = PeerId::random();
        let (mut a, mut b) = (Elsewhere::default(), Elsewhere::default());
        a.watch(TITLE);
        b.watch(TITLE);
        // `Instant` may not reach far back on a machine just started.
        let now = at(1000);
        assert_eq!(a.learn(TITLE, &[Playing::new(&player, 2, at(990), now)], now), [(player, 2, 10)]);
        let told = a.players(TITLE, at(1100));
        assert_eq!(told[0].age, 110);
        assert_eq!(b.learn(TITLE, &told, at(1100)).len(), 1);
        // Told again, it is no news, and it runs out for both at the same time.
        assert!(b.learn(TITLE, &told, at(1100)).is_empty());
        assert!(a.players(TITLE, at(1171)).is_empty());
        assert!(b.players(TITLE, at(1171)).is_empty());
    }

    #[test]
    fn the_dht_is_asked_only_while_nobody_is_known() {
        let now = Instant::now();
        let mut e = Elsewhere::default();
        assert!(!e.search_due(TITLE, now), "a title nobody watches");
        e.watch(TITLE);
        assert!(e.search_due(TITLE, now));
        assert!(!e.search_due(TITLE, now));
        assert!(e.search_due(TITLE, now + SEARCH_GAP));
        e.learn(TITLE, &[Playing::new(&PeerId::random(), 1, now, now)], now);
        assert!(!e.search_due(TITLE, now + SEARCH_GAP));
    }

    #[test]
    fn an_answer_cannot_grow_the_list_without_end() {
        let now = Instant::now();
        let mut e = Elsewhere::default();
        e.watch(TITLE);
        for _ in 0..3 {
            let many: Vec<Playing> =
                (0..400).map(|_| Playing::new(&PeerId::random(), 1, now, now)).collect();
            e.learn(TITLE, &many, now);
        }
        assert_eq!(e.players(TITLE, now).len(), PLAYERS_MAX);
    }
}
