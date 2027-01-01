//! What the exact route came to on a blend that's then asked for with edges giving way.
//!
//! That's the same route again, told to do otherwise in a few places. Where it got to none of them, it would come to the same
//! to the last bit, so what it came to is handed on instead of being made twice.

use crate::blend::{Firsts, Kind};
use crate::error::Result;
use crate::topo::Body;
use std::cell::{Cell, RefCell};

struct Tried {
    edges: Vec<usize>,
    kind: Kind,
    firsts: Firsts,
    feature: u32,
    /// Whether its lines ended on its arcs: see `ending_on_arcs`.
    capped: bool,
    made: Result<Body>,
}

thread_local! {
    /// The body whose blends are noted, by where it is, and what came of them.
    static NOTED: RefCell<Option<(usize, Vec<Tried>)>> = const { RefCell::new(None) };
    static DIFFERS: Cell<bool> = const { Cell::new(false) };
}

/// Blends on a body are noted for as long as this is there, and the body with it, so that no other can be where it is.
pub(crate) struct Noting<'a> {
    before: Option<(usize, Vec<Tried>)>,
    _body: std::marker::PhantomData<&'a Body>,
}

impl<'a> Noting<'a> {
    pub fn start(body: &'a Body) -> Noting<'a> {
        Noting { before: NOTED.replace(Some((at(body), Vec::new()))), _body: std::marker::PhantomData }
    }
}

impl Drop for Noting<'_> {
    fn drop(&mut self) {
        NOTED.replace(self.before.take());
    }
}

fn at(body: &Body) -> usize {
    std::ptr::from_ref(body) as usize
}

/// Said where a blend would go on otherwise if edges gave way.
pub(crate) fn either_way_differs() {
    DIFFERS.set(true);
}

/// Makes a blend with no edges told to give way, and notes what came of it if it would be the same with them told to.
pub(crate) fn noted(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, feature: u32, capped: bool, make: impl FnOnce() -> Result<Body>) -> Result<Body> {
    DIFFERS.set(false);
    let made = make();
    if !DIFFERS.get() {
        NOTED.with_borrow_mut(|noted| {
            if let Some((_, tried)) = noted.as_mut().filter(|(b, _)| *b == at(body)) {
                tried.push(Tried { edges: edges.to_vec(), kind, firsts: firsts.clone(), feature, capped, made: made.clone() });
            }
        });
    }
    made
}

/// What this blend comes to with edges told to give way, if that's known.
pub(crate) fn known(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, feature: u32, capped: bool) -> Option<Result<Body>> {
    NOTED.with_borrow(|noted| {
        let (_, tried) = noted.as_ref().filter(|(b, _)| *b == at(body))?;
        tried.iter().find(|t| t.edges == edges && t.kind == kind && t.firsts == *firsts && t.feature == feature && t.capped == capped).map(|t| t.made.clone())
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::Error;
    use crate::{box_solid, math::Frame};

    #[test]
    fn only_the_same_blend_of_the_body_being_noted_is_known() {
        let (body, other) = (box_solid(&Frame::WORLD, 1.0, 2.0, 3.0, 1).unwrap(), box_solid(&Frame::WORLD, 1.0, 2.0, 3.0, 1).unwrap());
        let (none, kind) = (Firsts::default(), Kind::Fillet(0.5));
        let refused = || Err(Error::Unsupported("x".into()));
        let ask = |b: &Body, edges: &[usize], kind: Kind, feature: u32, capped: bool| known(b, edges, kind, &none, feature, capped).is_some();
        // Nothing is noted unless it was asked to be.
        let _ = noted(&body, &[3], kind, &none, 9, false, refused);
        assert!(!ask(&body, &[3], kind, 9, false));
        {
            let _noting = Noting::start(&body);
            let _ = noted(&body, &[3], kind, &none, 9, false, refused);
            let _ = noted(&other, &[4], kind, &none, 9, false, refused);
            // What would go on otherwise isn't the same.
            let _ = noted(&body, &[5], kind, &none, 9, false, || {
                either_way_differs();
                refused()
            });
            assert!(ask(&body, &[3], kind, 9, false));
            assert!(!ask(&other, &[3], kind, 9, false) && !ask(&body, &[4], kind, 9, false) && !ask(&other, &[4], kind, 9, false) && !ask(&body, &[5], kind, 9, false));
            assert!(!ask(&body, &[3], Kind::Chamfer(0.5), 9, false) && !ask(&body, &[3], Kind::Fillet(0.6), 9, false));
            assert!(!ask(&body, &[3], kind, 8, false) && !ask(&body, &[3], kind, 9, true));
        }
        assert!(!ask(&body, &[3], kind, 9, false));
    }
}
