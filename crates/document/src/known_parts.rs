//! What finding faces and edges by name takes, kept for the parts last asked about. An app asks for one sketch's regions after
//! another with the document as it is, and working out every face's key and every edge's chain again for each was most of it.

use crate::keys::{FaceKey, Keys, Uses};
use crate::picks::Meets;
use crate::{whole_of, Document, Held};
use coreshape::topo::Body;
use std::sync::{Arc, Mutex, OnceLock, Weak};

/// How many are kept: the part as a feature finds it, which many sketches are asked about with, and those under the last few
/// sketches.
const KEPT: usize = 4;

/// How many faces those have between them at most. Several bodies as one are a copy of them all, and of a big assembly a few of
/// those would be a lot to hold on to.
const FACES: usize = 20_000;

/// All the bodies there are at one place in the history as one, with what's been worked out about it so far.
pub(crate) struct KnownPart {
    pub whole: Arc<Body>,
    pub keys: Keys,
    face_keys: OnceLock<Vec<FaceKey>>,
    meets: OnceLock<Meets>,
}

impl KnownPart {
    fn new(whole: Arc<Body>) -> KnownPart {
        KnownPart { whole, keys: Keys::default(), face_keys: OnceLock::new(), meets: OnceLock::new() }
    }

    pub fn size(&self) -> f64 {
        self.keys.size(&self.whole)
    }

    pub fn uses(&self) -> &Uses {
        self.keys.uses(&self.whole)
    }

    pub fn face_keys(&self) -> &[FaceKey] {
        self.face_keys.get_or_init(|| self.keys.all(&self.whole))
    }

    pub fn meets(&self) -> &Meets {
        self.meets.get_or_init(|| Meets::of(&self.whole, &self.keys, self.face_keys()))
    }
}

/// The parts last asked about, the latest last, each with the bodies it's of. Those are only told by which they are, so none is
/// kept from being dropped, and while one is listed here, no other can be where it was.
#[derive(Default)]
pub(crate) struct KnownParts(Mutex<Kept>);

#[derive(Default)]
struct Kept {
    /// The document's state they're from.
    state: (u64, u64),
    parts: Vec<(Vec<Weak<Body>>, Arc<KnownPart>)>,
}

/// A copy of a document works them out for itself.
impl Clone for KnownParts {
    fn clone(&self) -> KnownParts {
        KnownParts::default()
    }
}

impl Document {
    /// All the bodies as one, for finding faces and edges by name, or none if there are none.
    pub(crate) fn known_part(&self, all: &[Held]) -> Option<Arc<KnownPart>> {
        if all.is_empty() {
            return None;
        }
        let state = (self.params.state(), self.features.state());
        let mut kept = self.parts.0.lock().unwrap_or_else(|e| e.into_inner());
        if kept.state != state {
            *kept = Kept { state, parts: Vec::new() };
        }
        let same = |of: &[Weak<Body>]| of.len() == all.len() && of.iter().zip(all).all(|(x, h)| x.as_ptr() == Arc::as_ptr(&h.body));
        let found = match kept.parts.iter().position(|p| same(&p.0)) {
            Some(k) => kept.parts.remove(k),
            None => (all.iter().map(|h| Arc::downgrade(&h.body)).collect(), Arc::new(KnownPart::new(whole_of(all)?))),
        };
        let part = found.1.clone();
        kept.parts.push(found);
        while kept.parts.len() > KEPT || kept.parts.iter().map(|p| p.1.whole.faces.len()).sum::<usize>() > FACES {
            kept.parts.remove(0);
        }
        Some(part)
    }
}
