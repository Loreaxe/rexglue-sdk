// @file        rexnet/core/src/publish.rs
// @brief       When each of our DHT records is published again.
//
// @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
//              All rights reserved.
//
// @license     BSD 3-Clause License
//              See LICENSE file in the project root for full license text.

//! Our provider records, and when each is next due.
//!
//! A provider record carries the external addresses its publisher had at the
//! moment it was sent, and kad calls a publish that no node stored a success. So
//! a record is published again when our addresses change, retried soon when
//! nothing stored it, and refreshed on a slow beat otherwise.

use std::collections::HashMap;
use std::hash::Hash;
use std::time::{Duration, Instant};

/// Between an address change and the publish, so a burst of changes is one.
pub const SETTLE: Duration = Duration::from_secs(3);
/// A stored record is refreshed this often.
pub const REFRESH: Duration = Duration::from_secs(600);
const RETRY_FIRST: Duration = Duration::from_secs(15);
const RETRY_MAX: Duration = Duration::from_secs(240);

struct Record<Q> {
    due: Instant,
    retry: Duration,
    query: Option<Q>,
    /// Addresses changed while a publish was in flight: it may carry the old ones.
    outdated: bool,
}

pub struct Publisher<K, Q> {
    records: HashMap<K, Record<Q>>,
}

impl<K: Clone + Eq + Hash, Q: Copy + PartialEq> Default for Publisher<K, Q> {
    fn default() -> Self {
        Self { records: HashMap::new() }
    }
}

impl<K: Clone + Eq + Hash, Q: Copy + PartialEq> Publisher<K, Q> {
    /// Publish `key` from now on. No change for one already kept.
    pub fn add(&mut self, key: K, now: Instant) {
        self.records.entry(key).or_insert(Record {
            due: now,
            retry: RETRY_FIRST,
            query: None,
            outdated: false,
        });
    }

    pub fn remove(&mut self, key: &K) {
        self.records.remove(key);
    }

    /// Our addresses changed: every record is due once they settle.
    pub fn addresses_changed(&mut self, now: Instant) {
        for record in self.records.values_mut() {
            record.outdated = record.query.is_some();
            record.due = record.due.min(now + SETTLE);
        }
    }

    pub fn due(&self, now: Instant) -> Vec<K> {
        self.records
            .iter()
            .filter(|(_, r)| r.query.is_none() && now >= r.due)
            .map(|(k, _)| k.clone())
            .collect()
    }

    pub fn started(&mut self, key: &K, query: Q) {
        if let Some(record) = self.records.get_mut(key) {
            record.query = Some(query);
        }
    }

    /// A publish ended. `stored`: at least one DHT node answered it.
    pub fn finished(&mut self, query: Q, stored: bool, now: Instant) {
        let Some(record) = self.records.values_mut().find(|r| r.query == Some(query)) else {
            return;
        };
        record.query = None;
        if std::mem::take(&mut record.outdated) {
            record.due = now + SETTLE;
        } else if stored {
            record.retry = RETRY_FIRST;
            record.due = now + REFRESH;
        } else {
            record.due = now + record.retry;
            record.retry = (record.retry * 2).min(RETRY_MAX);
        }
    }

    /// The publish could not start: try again as for one nobody stored.
    pub fn refused(&mut self, key: &K, now: Instant) {
        if let Some(record) = self.records.get_mut(key) {
            record.due = now + record.retry;
            record.retry = (record.retry * 2).min(RETRY_MAX);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S: fn(u64) -> Duration = Duration::from_secs;

    #[test]
    fn an_unstored_record_is_retried_soon_and_a_stored_one_rests() {
        let t = Instant::now();
        let mut p: Publisher<&str, u32> = Publisher::default();
        p.add("k", t);
        assert_eq!(p.due(t), ["k"]);
        p.started(&"k", 1);
        assert!(p.due(t + S(999)).is_empty(), "published twice at once");
        p.finished(1, false, t);
        assert!(p.due(t + S(14)).is_empty());
        assert_eq!(p.due(t + S(15)), ["k"]);
        p.started(&"k", 2);
        p.finished(2, false, t);
        assert!(p.due(t + S(29)).is_empty(), "no backoff");
        p.started(&"k", 3);
        p.finished(3, true, t);
        assert!(p.due(t + S(599)).is_empty());
        assert_eq!(p.due(t + REFRESH), ["k"]);
    }

    #[test]
    fn an_address_change_brings_every_record_forward() {
        let t = Instant::now();
        let mut p: Publisher<&str, u32> = Publisher::default();
        p.add("k", t);
        p.started(&"k", 1);
        // Mid-publish: that one may have left with the old addresses.
        p.addresses_changed(t);
        p.finished(1, true, t);
        assert_eq!(p.due(t + SETTLE), ["k"]);
        p.started(&"k", 2);
        p.finished(2, true, t);
        p.addresses_changed(t);
        assert!(p.due(t).is_empty(), "did not wait for the addresses to settle");
        assert_eq!(p.due(t + SETTLE), ["k"]);
    }
}
