//! What's wrong with sketches, as data beside an error's words: which constraint, which entities, and why.
//!
//! The kernel's errors hold only text. So where a fault in a sketch becomes one of those, the fault is noted on the side, with
//! the words it was put in, and whoever has the error in the end takes the notes whose words are in it. An error that was
//! handled on the way leaves its note behind, which matches no other error's words, and the next piece of work clears it.

use crate::{Error, FeatureId, Value};
use coreshape_sketch::{EntityId, Fault, Reason, SketchError};
use std::cell::RefCell;

/// A fault in a sketch, and which sketch, where that's known: one that's only being read has no feature yet.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchFault {
    pub sketch: Option<FeatureId>,
    pub fault: Fault,
}

impl SketchFault {
    /// `{"sketch": 4, "constraint": 25, "entities": [3], "reason": "not_a_point"}`.
    pub fn to_json(&self) -> Value {
        let mut items: Vec<(&'static str, Value)> = self.sketch.map(|s| ("sketch", Value::Num(s.0 as f64))).into_iter().collect();
        items.extend(self.fault.json_items());
        Value::obj(items)
    }
}

struct Note {
    words: String,
    faults: Vec<SketchFault>,
}

thread_local! {
    static NOTES: RefCell<Vec<Note>> = const { RefCell::new(Vec::new()) };
}

/// Clears what's been noted, before a piece of work whose faults are wanted.
pub fn forget_faults() {
    NOTES.with(|n| n.borrow_mut().clear());
}

/// The sketch faults behind an error, going by its text, each once.
pub fn faults_behind(text: &str) -> Vec<SketchFault> {
    let mut out: Vec<SketchFault> = Vec::new();
    NOTES.with(|n| {
        for note in n.borrow().iter().filter(|note| text.contains(&note.words)) {
            for f in &note.faults {
                // The same one noted again further out, where it's known which sketch it's in.
                match out.iter_mut().find(|o| o.fault == f.fault && (o.sketch.is_none() || f.sketch.is_none() || o.sketch == f.sketch)) {
                    Some(o) => o.sketch = o.sketch.or(f.sketch),
                    None => out.push(f.clone()),
                }
            }
        }
    });
    out
}

/// The same for a feature that failed, which is what's at fault if it's a sketch and nothing says otherwise.
pub(crate) fn faults_of(why: &str, feature: &crate::Feature) -> Vec<SketchFault> {
    let mut faults = faults_behind(why);
    for f in faults.iter_mut().filter(|_| matches!(feature.op, crate::Op::ConstrainedSketch { .. })) {
        f.sketch.get_or_insert(feature.id);
    }
    faults
}

/// Says which sketch it is that the faults noted without one are in.
pub fn faults_are_in(sketch: FeatureId) {
    NOTES.with(|n| n.borrow_mut().iter_mut().flat_map(|note| &mut note.faults).for_each(|f| f.sketch = f.sketch.or(Some(sketch))));
}

/// Notes faults that `words` tell of.
pub fn note_faults(words: &str, sketch: Option<FeatureId>, faults: &[Fault]) {
    if faults.is_empty() || words.is_empty() {
        return;
    }
    let faults = faults.iter().map(|f| SketchFault { sketch, fault: f.clone() }).collect();
    NOTES.with(|n| {
        let mut notes = n.borrow_mut();
        // Nothing takes this many, so what's here is from work that nobody asked about.
        if notes.len() >= 64 {
            notes.remove(0);
        }
        notes.push(Note { words: words.to_string(), faults });
    });
}

/// The words of a fault about these entities, noted.
pub(crate) fn noted(words: String, sketch: Option<FeatureId>, reason: Reason, entities: &[EntityId]) -> String {
    note_faults(&words, sketch, &[Fault::new(reason, entities)]);
    words
}

/// A sketch's error as a feature's.
pub(crate) fn unsolved(e: SketchError, sketch: Option<FeatureId>) -> Error {
    note_faults(&e.message, sketch, &e.faults);
    Error::InvalidProfile(e.message)
}
