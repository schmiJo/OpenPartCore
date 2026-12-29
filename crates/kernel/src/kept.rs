//! Answers kept for the next time they're asked for, by all threads together, in no more than a fixed amount of memory.
//!
//! Only for answers that go by nothing but what they're kept under, so that a kept one is the same as a new one to the
//! last bit, and it makes no difference which are still there.

use crate::hash::{FixedHasher, HashMap};
use std::hash::{Hash, Hasher};
use std::sync::{Mutex, MutexGuard};

/// In parts, so that threads seldom wait for each other.
const PARTS: usize = 16;

/// How many times as much the two largest stores hold in a program of its own as in a browser, which has less memory to give.
pub(crate) const ROOM: usize = if cfg!(target_arch = "wasm32") { 1 } else { 2 };

/// Each part has a newer half and an older one. Once the newer is full it takes the older one's place, which is let go.
/// What's asked for again is put in the newer half again, so what stays is what was used last.
pub(crate) struct Kept<K, V> {
    parts: [Mutex<Halves<K, V>>; PARTS],
    /// How many answers fill a half.
    full: usize,
}

struct Halves<K, V> {
    new: Option<HashMap<K, V>>,
    old: Option<HashMap<K, V>>,
}

impl<K: Copy + Eq + Hash, V: Copy> Kept<K, V> {
    /// Keeps the last `least` answers used, or nearly, and at most twice as many. Seven eighths of a power of two makes the
    /// best use of the memory, as that's what a table holds before it doubles.
    pub const fn new(least: usize) -> Kept<K, V> {
        Kept { parts: [const { Mutex::new(Halves { new: None, old: None }) }; PARTS], full: least / PARTS }
    }

    fn part(&self, key: &K) -> MutexGuard<'_, Halves<K, V>> {
        let mut h = FixedHasher::default();
        key.hash(&mut h);
        // Bits that a table within a part makes no use of, or its keys would crowd together.
        let part = (h.finish() >> 40) as usize % PARTS;
        self.parts[part].lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn get(&self, key: &K) -> Option<V> {
        let mut part = self.part(key);
        if let Some(found) = part.new.as_ref().and_then(|m| m.get(key)) {
            return Some(*found);
        }
        let found = *part.old.as_ref()?.get(key)?;
        part.put(*key, found, self.full);
        Some(found)
    }

    pub fn put(&self, key: K, value: V) {
        self.part(&key).put(key, value, self.full);
    }
}

impl<K: Copy + Eq + Hash, V: Copy> Halves<K, V> {
    fn put(&mut self, key: K, value: V, full: usize) {
        if self.new.as_ref().is_some_and(|m| m.len() >= full) {
            self.old = self.new.take();
        }
        self.new.get_or_insert_default().insert(key, value);
    }
}

/// The most places a [`Recent`] makes.
pub(crate) const RECENT_AT_MOST: usize = 1 << 14;

/// One thread's own answers about points near a curve or a surface, which it can look at without waiting for another. Each
/// is in the one place its curve's or surface's number and its point come to, where it stays until another takes it.
pub(crate) struct Recent<const N: usize, V> {
    places: Vec<Option<(u64, [u64; N], V)>>,
    /// How many were put in since there were last made more places.
    put: usize,
}

impl<const N: usize, V: Copy> Recent<N, V> {
    /// How many places there are to begin with. Most threads only ask a little.
    const FEW: usize = 64;

    pub const fn new() -> Recent<N, V> {
        Recent { places: Vec::new(), put: 0 }
    }

    fn place(&self, id: u64, at: [u64; N]) -> usize {
        let mixed = at.iter().fold(id, |h, x| (h.rotate_left(23) ^ x).wrapping_mul(0x9e37_79b9_7f4a_7c15));
        (mixed ^ mixed >> 32) as usize & self.places.len().wrapping_sub(1)
    }

    pub fn get(&self, id: u64, at: [u64; N]) -> Option<V> {
        let (i, p, found) = self.places.get(self.place(id, at))?.as_ref()?;
        (*i == id && *p == at).then_some(*found)
    }

    pub fn put(&mut self, id: u64, at: [u64; N], found: V) {
        if self.places.is_empty() || self.put > self.places.len() && self.places.len() < RECENT_AT_MOST {
            let more = (self.places.len() * 4).clamp(Self::FEW, RECENT_AT_MOST);
            let old = std::mem::replace(&mut self.places, vec![None; more]);
            self.put = 0;
            for x in old.into_iter().flatten() {
                let k = self.place(x.0, x.1);
                self.places[k] = Some(x);
            }
        }
        self.put += 1;
        let k = self.place(id, at);
        self.places[k] = Some((id, at, found));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn holds_the_last_used_and_no_more_than_twice_as_many() {
        static KEPT: Kept<(u64, u32), u64> = Kept::new(16 * 100);
        let held = || KEPT.parts.iter().map(|p| p.lock().unwrap()).map(|p| p.new.as_ref().map_or(0, |m| m.len()) + p.old.as_ref().map_or(0, |m| m.len())).sum::<usize>();
        for i in 0..20_000u64 {
            KEPT.put((i, 7), i * i);
            // Asked for all along, so it stays however many come after it.
            assert_eq!(KEPT.get(&(0, 7)), Some(0));
            assert!(held() <= 2 * 16 * 100);
        }
        assert_eq!(KEPT.get(&(19_999, 7)), Some(19_999 * 19_999));
        assert_eq!(KEPT.get(&(19_999, 8)), None);
        assert_eq!(KEPT.get(&(1, 7)), None);
        // Each part gets its share.
        assert!(KEPT.parts.iter().all(|p| p.lock().unwrap().new.as_ref().is_some_and(|m| !m.is_empty())));
    }
}
