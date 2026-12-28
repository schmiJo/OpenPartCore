//! Results that a step has had before, kept for a while in memory, so that going back and forth between two states of a
//! document, by undoing or trying a dimension both ways, doesn't build the slow steps again.
//!
//! Dragging a value builds the history only up to a feature, dozens of times in a row. What those builds leave behind never
//! pushes out what was part of a build of the whole history, so that going back to that builds nothing.

use crate::{Cached, Document, FeatureId};
use coreshape::memory::body_memory;
use std::collections::HashSet;
use std::sync::Arc;

/// Only a step that took this long, in milliseconds, is worth keeping. One whose time isn't known isn't kept.
const SLOW_MS: f64 = 100.0;
/// How many results of one step are kept besides the one it has now, of those that were part of a build of the whole history,
/// and as many again of those that weren't.
const PER_STEP: usize = 2;
/// How much all of them may take, in bytes, beyond what the document's present results take anyway, unless it's told otherwise.
pub const EARLIER_LIMIT: usize = 200 << 20;

/// A result a step had, and which rebuild put it away.
#[derive(Clone)]
pub(crate) struct Earlier {
    feature: FeatureId,
    built: Cached,
    turn: u64,
}

impl Earlier {
    pub(crate) fn is_of(&self, id: FeatureId) -> bool {
        self.feature == id
    }
}

fn worth_keeping(c: &Cached) -> bool {
    // An import can be hundreds of megabytes by itself, and there are saved ones for that.
    c.ms.is_some_and(|ms| ms >= SLOW_MS) && c.sketch.is_none() && c.import.is_none()
}

/// About how much a result takes, but for what's in `seen` already.
fn memory(c: &Cached, seen: &mut HashSet<usize>) -> usize {
    let bodies = c.changed.iter().filter_map(|(_, b)| b.as_ref()).chain(&c.added).chain(c.tools.iter().flat_map(|(list, _)| list.iter()));
    let mut sum = 0;
    for b in bodies {
        if seen.insert(Arc::as_ptr(b) as usize) {
            sum += body_memory(b, seen);
        }
    }
    sum
}

impl Document {
    /// How many bytes the results that slow steps had before may take, beyond what the present ones do: `EARLIER_LIMIT` until
    /// it's set, and none are kept at 0. What's over a lower limit is let go of at once. It's an app's setting and not saved.
    pub fn set_earlier_limit(&mut self, bytes: usize) {
        let lower = bytes < self.earlier_limit();
        self.earlier_limit = Some(bytes);
        if lower {
            self.keep_within(bytes);
        }
    }

    fn earlier_limit(&self) -> usize {
        self.earlier_limit.unwrap_or(EARLIER_LIMIT)
    }

    /// Makes this a step's result, and puts away the one it had, if that's for something else and was slow.
    pub(crate) fn take_up(&mut self, id: FeatureId, built: Cached) {
        let key = built.key;
        let Some(old) = self.cache.insert(id, built) else { return };
        if old.key != key && worth_keeping(&old) {
            self.put_away(id, old);
            self.keep_within(self.earlier_limit());
        }
    }

    fn put_away(&mut self, id: FeatureId, built: Cached) {
        self.earlier.retain(|e| !e.is_of(id) || e.built.key != built.key);
        let whole = built.whole;
        self.earlier.push(Earlier { feature: id, built, turn: self.turn });
        // They're in the order they were put away in, the latest last.
        let alike = |e: &Earlier| e.is_of(id) && e.built.whole == whole;
        while self.earlier.iter().filter(|e| alike(e)).count() > PER_STEP {
            let first = self.earlier.iter().position(alike).expect("there are some");
            self.earlier.remove(first);
        }
    }

    /// The result a step had for this key, if it's still kept.
    #[cfg(not(target_arch = "wasm32"))]
    pub(crate) fn had_earlier(&self, id: FeatureId, key: u64) -> Option<&Cached> {
        self.earlier.iter().find(|e| e.is_of(id) && e.built.key == key).map(|e| &e.built)
    }

    /// The result a step had for this key, if it's still kept. It's the step's own again, and the one it had is put away.
    pub(crate) fn bring_back(&mut self, id: FeatureId, key: u64) -> Option<Cached> {
        let at = self.earlier.iter().position(|e| e.is_of(id) && e.built.key == key)?;
        let found = self.earlier.remove(at).built;
        // Changing places takes no more memory than there was.
        if let Some(old) = self.cache.insert(id, found.clone()).filter(worth_keeping) {
            self.put_away(id, old);
        }
        Some(found)
    }

    /// Lets go of what was never part of a whole build, then of what was put away longest ago, and of the quickest among those
    /// from one rebuild, until the rest takes no more than this.
    fn keep_within(&mut self, bytes: usize) {
        if bytes == 0 || self.earlier.is_empty() {
            self.earlier = Vec::new();
            return;
        }
        let mut seen = HashSet::new();
        for c in self.cache.values() {
            memory(c, &mut seen);
        }
        let mut order: Vec<usize> = (0..self.earlier.len()).collect();
        let ms = |e: &Earlier| e.built.ms.unwrap_or(0.0);
        order.sort_by(|a, b| {
            let (a, b) = (&self.earlier[*a], &self.earlier[*b]);
            b.built.whole.cmp(&a.built.whole).then(b.turn.cmp(&a.turn)).then(ms(b).total_cmp(&ms(a)))
        });
        let mut sum = 0;
        let mut keep = vec![false; self.earlier.len()];
        for k in order {
            sum += memory(&self.earlier[k].built, &mut seen);
            if sum > bytes {
                break;
            }
            keep[k] = true;
        }
        let mut keep = keep.into_iter();
        self.earlier.retain(|_| keep.next() == Some(true));
    }

    /// Takes what `other`, this document in another state, has built: as this one's present results if they're `newer`, and
    /// otherwise put away with the earlier ones. For when a rebuild of the other was broken off. A rebuild checks each
    /// result's key, so one that doesn't fit is never used.
    pub fn keep_results_of(&mut self, other: Document, newer: bool) {
        self.turn = self.turn.max(other.turn);
        let there: HashSet<FeatureId> = self.features.iter().map(|f| f.id).collect();
        let present = |doc: &Document, id: FeatureId, key: u64| doc.cache.get(&id).is_some_and(|c| c.key == key);
        for e in other.earlier.into_iter().filter(|e| there.contains(&e.feature)) {
            if !present(self, e.feature, e.built.key) {
                self.put_away(e.feature, e.built);
            }
        }
        for (id, built) in other.cache.into_iter().filter(|(id, _)| there.contains(id)) {
            if newer {
                self.take_up(id, built);
            } else if !present(self, id, built.key) && worth_keeping(&built) {
                self.put_away(id, built);
            }
        }
        self.keep_within(self.earlier_limit());
    }

    /// Takes over what another document had put away, and what it had that isn't for this one as it is now.
    pub(crate) fn take_over(&mut self, earlier: Vec<Earlier>, rest: Vec<(FeatureId, Cached)>, turn: u64) {
        self.turn = turn;
        self.earlier = earlier;
        self.earlier.retain(|e| self.features.iter().any(|f| f.id == e.feature));
        for (id, built) in rest {
            if worth_keeping(&built) && self.features.iter().any(|f| f.id == id) {
                self.put_away(id, built);
            }
        }
        self.keep_within(self.earlier_limit());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::*;

    thread_local!(static STEP: std::cell::Cell<(f64, f64)> = const { std::cell::Cell::new((0.0, 0.0)) });

    /// Has every step from now on take this long, going by the clock.
    fn each_takes(ms: f64) {
        STEP.with(|s| s.set((s.get().0, ms)));
        set_clock(|| {
            STEP.with(|s| {
                let (now, ms) = s.get();
                s.set((now + ms, ms));
                now
            })
        });
    }

    /// A block with a rounded edge, and a ball that has nothing to do with it.
    fn block() -> Document {
        let mut doc = Document::new();
        doc.set_parameter("w", 10.0).unwrap();
        let at = |x: f64| Placement::at(point3(x, 0.0, 0.0));
        let f = doc.with(Op::solid(Primitive::Box { dx: "w".into(), dy: 10.0.into(), dz: 10.0.into() }, at(0.0), Mode::NewBody));
        let round = doc.with(Op::fillet(EdgeSelect::Near { point: point3(0.0, 0.0, 5.0), tolerance: 0.1.into() }, 1.0));
        doc.set_scope(round, vec![BodyId { feature: f, index: 0 }]).unwrap();
        doc.with(Op::solid(Primitive::Sphere { radius: 2.0.into() }, at(50.0), Mode::NewBody));
        doc
    }

    fn built(doc: &mut Document, w: f64) -> usize {
        doc.set_parameter("w", w).unwrap();
        let o = doc.rebuild(None);
        // Whatever is brought back is what it would be from nothing.
        let mut fresh = Document::load_text(&doc.save_text()).unwrap();
        let bits = |o: &Outcome| o.bodies.iter().map(|b| (b.id, coreshape::saved::body_bits(&b.body))).collect::<Vec<_>>();
        assert!(bits(&o) == bits(&fresh.rebuild(None)));
        o.rebuilt_count()
    }

    #[test]
    fn going_back_and_forth_builds_nothing_again() {
        each_takes(500.0);
        let mut doc = block();
        assert_eq!([10.0, 12.0, 10.0, 12.0, 14.0, 10.0, 12.0, 14.0].map(|w| built(&mut doc, w)), [3, 2, 0, 0, 2, 0, 0, 0]);
        // A fourth state pushes out the one that was left longest ago, which is 10 by then.
        assert_eq!([16.0, 12.0, 14.0, 10.0].map(|w| built(&mut doc, w)), [2, 0, 0, 2]);
    }

    /// The states of the steps after building the history up to one of them.
    fn tried(doc: &mut Document, w: f64, upto: usize) -> Vec<StepState> {
        doc.set_parameter("w", w).unwrap();
        doc.rebuild(Some(upto)).steps.into_iter().map(|s| s.state).collect()
    }

    #[test]
    fn dragging_a_value_pushes_out_nothing_that_was_whole() {
        use StepState::*;
        each_takes(500.0);
        let mut doc = block();
        assert_eq!([10.0, 12.0, 14.0].map(|w| built(&mut doc, w)), [3, 2, 2]);
        for k in 0..40 {
            assert_eq!(tried(&mut doc, 20.0 + k as f64, 0), [Rebuilt, RolledBack, RolledBack]);
        }
        // The latest of what was tried are there too, and no more of them than of the others.
        assert_eq!([58.0, 57.0, 59.0, 56.0].map(|w| tried(&mut doc, w, 0)[0].clone()), [Reused, Reused, Reused, Rebuilt]);
        assert_eq!(doc.earlier.iter().filter(|e| e.is_of(FeatureId(1))).count(), 2 * PER_STEP);
        // Letting go of the change builds nothing, and neither does undoing the one before it.
        assert_eq!([14.0, 12.0].map(|w| built(&mut doc, w)), [0; 2]);
        // Keeping it builds only what wasn't.
        assert_eq!(tried(&mut doc, 30.0, 0)[0], Rebuilt);
        assert_eq!([30.0, 12.0].map(|w| built(&mut doc, w)), [1, 0]);
        // Where there isn't room for all, what was only tried goes first.
        for w in [40.0, 41.0, 42.0] {
            tried(&mut doc, w, 1);
        }
        let mut seen = HashSet::new();
        doc.cache.values().for_each(|c| _ = memory(c, &mut seen));
        let whole = doc.earlier.iter().filter(|e| e.built.whole).map(|e| memory(&e.built, &mut seen)).sum();
        doc.set_earlier_limit(whole);
        assert!(!doc.earlier.is_empty() && doc.earlier.iter().all(|e| e.built.whole));
        assert_eq!(built(&mut doc, 12.0), 0);
    }

    #[test]
    fn quick_steps_and_deleted_ones_arent_kept() {
        each_takes(20.0);
        let mut doc = block();
        assert_eq!([10.0, 12.0, 10.0].map(|w| built(&mut doc, w)), [3, 2, 2]);
        each_takes(500.0);
        assert_eq!([13.0, 14.0, 13.0].map(|w| built(&mut doc, w)), [2, 2, 0]);
        assert_eq!(doc.earlier.len(), 2);
        doc.delete(FeatureId(2)).unwrap();
        assert_eq!(doc.earlier.len(), 1);
    }

    #[test]
    fn the_same_document_opened_in_another_state_goes_back_too() {
        each_takes(500.0);
        let mut doc = block();
        built(&mut doc, 10.0);
        for (w, count) in [(12.0, 2), (10.0, 0), (12.0, 0)] {
            let mut next = block();
            next.set_parameter("w", w).unwrap();
            next.keep_built_from(doc);
            assert_eq!(built(&mut next, w), count);
            doc = next;
        }
        assert_eq!(doc.earlier.len(), 2);
        // One with nothing in common keeps nothing.
        let mut other = Document::new();
        other.with(Op::solid(Primitive::Sphere { radius: 3.0.into() }, Placement::xy(0.0), Mode::NewBody));
        other.keep_built_from(doc);
        assert!(other.earlier.is_empty() && other.cache.is_empty());
    }

    #[test]
    fn no_more_is_kept_than_there_is_room_for() {
        each_takes(500.0);
        let mut doc = block();
        for w in [10.0, 12.0, 14.0] {
            built(&mut doc, w);
        }
        assert_eq!(doc.earlier.iter().map(|e| (e.feature.0, e.turn)).collect::<Vec<_>>(), [(1, 2), (2, 2), (1, 3), (2, 3)]);
        let mut seen = HashSet::new();
        let latest: usize = doc.earlier[2..].iter().map(|e| memory(&e.built, &mut seen)).sum();
        assert!(latest > 2000, "{latest}");
        // A lower limit holds at once, and a higher one brings nothing back.
        doc.set_earlier_limit(latest);
        assert_eq!(doc.earlier.iter().map(|e| (e.feature.0, e.turn)).collect::<Vec<_>>(), [(1, 3), (2, 3)]);
        assert_eq!(built(&mut doc, 12.0), 0);
        doc.set_earlier_limit(0);
        assert!(doc.earlier.is_empty());
        assert_eq!([14.0, 12.0, 14.0].map(|w| built(&mut doc, w)), [2; 3]);
        // The same document opened again goes by the limit it had, unless it has its own.
        let mut next = block();
        next.keep_built_from(doc);
        assert_eq!([10.0, 14.0].map(|w| built(&mut next, w)), [2; 2]);
        assert!(next.earlier.is_empty());
        let mut last = block();
        last.set_earlier_limit(EARLIER_LIMIT);
        last.keep_built_from(next);
        assert_eq!([10.0, 14.0, 10.0].map(|w| built(&mut last, w)), [2, 0, 0]);
    }
}
