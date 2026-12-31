//! Knowing that nothing has changed. Working out what each step goes by takes a look at the parts for every sketch on a face, and
//! an app asks about one sketch after another with the document as it is, each time through all the steps before it. So the
//! steps' keys are kept for as long as nothing in the document changes, and every way of changing it goes through here.

use crate::{Key, FeatureId};
use std::ops::{Deref, DerefMut};
use std::sync::atomic::{AtomicU64, Ordering};

/// What a document is made of, with a number that's a new one, and no other document's, whenever it may have been changed.
#[derive(Clone)]
pub(crate) struct Watched<T> {
    held: T,
    state: u64,
}

fn new_state() -> u64 {
    static LAST: AtomicU64 = AtomicU64::new(0);
    LAST.fetch_add(1, Ordering::Relaxed) + 1
}

impl<T> Watched<T> {
    pub(crate) fn state(&self) -> u64 {
        self.state
    }
}

impl<T> From<T> for Watched<T> {
    fn from(held: T) -> Watched<T> {
        Watched { held, state: new_state() }
    }
}

impl<T: Default> Default for Watched<T> {
    fn default() -> Watched<T> {
        T::default().into()
    }
}

impl<T> Deref for Watched<T> {
    type Target = T;
    fn deref(&self) -> &T {
        &self.held
    }
}

impl<T> DerefMut for Watched<T> {
    fn deref_mut(&mut self) -> &mut T {
        self.state = new_state();
        &mut self.held
    }
}

/// The keys of the first steps, those that aren't suppressed, as worked out with the document as it was then.
#[derive(Clone, Default)]
pub(crate) struct KnownKeys {
    /// The states of the parameters and the features.
    state: (u64, u64),
    keys: Vec<(FeatureId, Key)>,
}

impl KnownKeys {
    /// Forgets them if the document has changed since.
    pub(crate) fn check(&mut self, state: (u64, u64)) {
        if self.state != state {
            *self = KnownKeys { state, keys: Vec::new() };
        }
    }

    /// The key of the step after this many others.
    pub(crate) fn get(&self, before: usize, id: FeatureId) -> Option<Key> {
        self.keys.get(before).filter(|k| k.0 == id).map(|k| k.1)
    }

    /// Keeps the key of the step after this many others, where those before it are known.
    pub(crate) fn keep(&mut self, before: usize, id: FeatureId, key: Key) {
        if before <= self.keys.len() {
            self.keys.truncate(before);
            self.keys.push((id, key));
        }
    }
}
