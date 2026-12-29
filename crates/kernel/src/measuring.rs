//! Two ways of working out volumes and meshes of parts with moved free-form faces, such as hollowed lofts, and volumes of
//! parts with edges fitted in many pieces, such as rounded ones.
//!
//! On a moved face, both find where a point of an edge is on such a face, for many points one after another. `AsBefore` searches the whole
//! face each time. `Quick` follows the face from the last point by Newton's method, which takes a fraction of the time and
//! ends at the same place but for the last few digits. Along an edge in many pieces, `AsBefore` takes as many points on each
//! as if it were the only one, and `Quick` a third of them where the piece is nearly straight. So volumes and areas differ in
//! their last few digits on both kinds of part, meshes on the first, and nothing else.
//!
//! Building a part always goes as before, whatever is chosen here for looking at it: nothing in a part, nor whether a
//! feature works, depends on this.

use crate::curve::Curve;
use crate::surface::Surface;
use crate::topo::Body;
use std::cell::Cell;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Measuring {
    Quick,
    /// As everything is worked out that doesn't say.
    #[default]
    AsBefore,
}

thread_local! {
    static NOW: Cell<Measuring> = const { Cell::new(Measuring::AsBefore) };
}

/// What `f` works out, one way or the other: `measured(Measuring::Quick, || mass_properties(&body))`. It holds for what `f`
/// shares among the cores too.
pub fn measured<R>(way: Measuring, f: impl FnOnce() -> R) -> R {
    // Put back even if `f` panics and that's caught further up.
    struct Back(Measuring);
    impl Drop for Back {
        fn drop(&mut self) {
            NOW.with(|n| n.set(self.0));
            crate::mass::forget_traced_nodes();
        }
    }
    let _back = Back(NOW.with(|n| n.replace(way)));
    crate::mass::forget_traced_nodes();
    f()
}

pub(crate) fn now() -> Measuring {
    NOW.with(|n| n.get())
}

/// Whether the two ways can differ on a body: whether it has a moved free-form face, or an edge traced along one or fitted in
/// many pieces.
pub fn depends_on_measuring(body: &Body) -> bool {
    let moved = |s: &Surface| matches!(s, Surface::Free { patch, .. } if patch.offset() != 0.0);
    body.faces.iter().any(|f| moved(&f.surface)) || body.edges.iter().any(|e| matches!(&e.curve, Curve::Sampled(c) if moved(&c.surfaces.0) || moved(&c.surfaces.1))) || crate::mass::has_short_pieces(body)
}
