//! Whether two free-form faces are clearly apart, from boxes alone.
//!
//! Tracing where two free-form surfaces meet takes a search for each of many points, and most pairs of faces whose boxes
//! overlap don't meet at all: they run side by side, or their surfaces only cross where neither face is. This says so for
//! many of them, in a fraction of the time. It halves one face's window again and again, and drops a part that's farther
//! from the other face than it could reach, or off its own face. If nothing is left, no point of one face is near the other,
//! so no curve can run in both. If something is, that says nothing, and the surfaces are traced as ever.

use super::classify::{FaceLoc, Index};
use crate::math::{v2, Aabb, Vec2, Vec3};
use crate::patch::Slab;
use crate::surface::Surface;
use crate::topo::Body;

/// How far apart they have to be: a great deal more than any tolerance a curve's place on a face is judged by.
const CLEAR: f64 = 1e-3;
/// How much looking is worth it before tracing them instead.
const PARTS: usize = 40_000;
const SLABS: usize = 12_000_000;

/// A face: its body, that body's index, and its number.
pub(super) type FaceOf<'a, 'b> = (&'a Body, &'a Index<'b>, usize);

/// Balls that together hold all of a face's edges.
fn rim(body: &Body, f: usize) -> Vec<(Vec3, f64)> {
    const EACH: usize = 64;
    let mut out = Vec::new();
    for c in body.faces[f].loops.iter().flatten() {
        let e = &body.edges[c.edge];
        let step = (e.t1 - e.t0) / EACH as f64;
        let radius = e.curve.speed_bound() * step / 2.0;
        out.extend((0..EACH).map(|k| (e.curve.eval(e.t0 + step * (k as f64 + 0.5)), radius)));
    }
    out
}

/// Whether everything within `radius` of a point on a face's surface is off the face, or on it. `None` if its edges are too
/// near to tell.
fn side(index: &Index, f: usize, rim: &[(Vec3, f64)], p: Vec3, radius: f64) -> Option<bool> {
    // Going from the point to anywhere else on the surface within that never gets to an edge.
    if rim.iter().any(|(q, r)| q.dist(p) <= radius + r + CLEAR) {
        return None;
    }
    Some(index.locate_on_face(f, p, CLEAR / 10.0) != FaceLoc::Outside)
}

/// Whether two free-form faces are certain to be apart. `region` is where the boxes of both are.
pub(super) fn apart(a: FaceOf, b: FaceOf, window: (Vec2, Vec2), region: &Aabb) -> bool {
    let (face, other) = (&a.0.faces[a.2], &b.0.faces[b.2]);
    let Surface::Free { frame, patch } = &other.surface else { return false };
    if !b.1.on_patch(b.2) {
        return false;
    }
    let mut near = Aabb::EMPTY;
    for k in 0..8 {
        let corner = Vec3 {
            x: [region.min.x, region.max.x][k & 1],
            y: [region.min.y, region.max.y][k >> 1 & 1],
            z: [region.min.z, region.max.z][k >> 2],
        };
        near.add(frame.to_local(corner));
    }
    let slabs: Vec<Slab> = patch.slabs(near.min, near.max, CLEAR);
    // Whether each has been found to be off the other face.
    let mut off: Vec<Option<bool>> = vec![None; slabs.len()];
    let (mut own_rim, mut other_rim) = (None, None);

    struct Part {
        lo: Vec2,
        hi: Vec2,
        slabs: Vec<u32>,
        /// Known to be all on its own face.
        on: bool,
    }
    // An edge can bulge a little past the points the window was made from.
    let (lo, hi) = window;
    let pad = (hi - lo) * 0.05;
    let mut parts = vec![Part { lo: lo - pad, hi: hi + pad, slabs: (0..slabs.len() as u32).collect(), on: false }];
    let (mut seen, mut held) = (0, 0);
    while let Some(part) = parts.pop() {
        crate::breaking::look();
        seen += 1;
        held += part.slabs.len();
        if seen > PARTS || held > SLABS {
            return false;
        }
        let size = part.hi - part.lo;
        // No two points of a surface are farther apart than they are in its chart.
        let radius = size.norm() / 2.0;
        let p = face.surface.from_chart(&face.chart, part.lo + size * 0.5);
        if !region.inflated(radius + CLEAR).contains(p) {
            continue;
        }
        let local = frame.to_local(p);
        let reach = radius + CLEAR;
        let mut left: Vec<u32> = part.slabs.into_iter().filter(|&s| off[s as usize] != Some(true) && slabs[s as usize].could_be_within(local, reach)).collect();
        if left.is_empty() {
            continue;
        }
        let mut on = part.on;
        if !on {
            match side(a.1, a.2, own_rim.get_or_insert_with(|| rim(a.0, a.2)), p, radius) {
                Some(false) => continue,
                Some(true) => on = true,
                None => {}
            }
        }
        // Once the other face's pieces are the bigger ones, those off that face go.
        left.retain(|&s| {
            let slab = &slabs[s as usize];
            if off[s as usize].is_none() && slab.moves >= radius {
                let rim = other_rim.get_or_insert_with(|| rim(b.0, b.2));
                off[s as usize] = Some(side(b.1, b.2, rim, frame.to_world(slab.middle), slab.moves) == Some(false));
            }
            off[s as usize] != Some(true)
        });
        if left.is_empty() {
            continue;
        }
        if radius < 4.0 * CLEAR {
            return false;
        }
        let middle = part.lo + size * 0.5;
        let halves = if size.x >= size.y {
            [(part.lo, v2(middle.x, part.hi.y)), (v2(middle.x, part.lo.y), part.hi)]
        } else {
            [(part.lo, v2(part.hi.x, middle.y)), (v2(part.lo.x, middle.y), part.hi)]
        };
        for (lo, hi) in halves {
            parts.push(Part { lo, hi, slabs: left.clone(), on });
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::super::ssi;
    use super::*;
    use crate::curve::Curve;
    use crate::math::{v3, Frame, Rng};
    use crate::patch::Patch;
    use crate::surface::Chart;
    use crate::topo::{Coedge, Edge, Face};
    use std::sync::Arc;

    /// A sheet of one face: the part of a bumpy surface, 30 by 30, between these parameters.
    fn piece(frame: Frame, bump: f64, u: (f64, f64), v: (f64, f64)) -> Body {
        let points = (0..16).map(|k| v3((k / 4) as f64 * 10.0, (k % 4) as f64 * 10.0, if matches!(k, 5 | 6 | 9 | 10) { bump } else { 0.0 })).collect();
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let patch = Patch::new((3, 3), (knots.clone(), knots), (4, 4), points, vec![1.0; 16]).unwrap();
        let at = |u: f64, v: f64| frame.to_world(patch.eval(u, v));
        let vertices = vec![at(u.0, v.0), at(u.1, v.0), at(u.1, v.1), at(u.0, v.1)];
        let side = |along_v: bool, fixed: f64, (t0, t1): (f64, f64), v0: usize, v1: usize| {
            let spline = patch.iso_curve(fixed, along_v).unwrap();
            Edge { curve: Curve::Spline(Arc::new(spline.mapped(|p| frame.to_world(p)))), t0, t1, v0, v1 }
        };
        let edges = vec![side(false, v.0, u, 0, 1), side(true, u.1, v, 1, 2), side(false, v.1, u, 3, 2), side(true, u.0, v, 0, 3)];
        let on = |edge: usize, reversed: bool| Coedge { edge, reversed };
        let loops = vec![vec![on(0, false), on(1, false), on(2, true), on(3, true)]];
        let surface = Surface::Free { frame, patch: Arc::new(patch) };
        let face = Face { surface, flipped: false, chart: Chart::default(), loops, tag: Default::default(), origin: Default::default() };
        Body { vertices, edges, faces: vec![face], shells: vec![vec![0]], tolerance: 0.0, sheet: true }
    }

    /// What the check says, and whether tracing the two finds a point on both faces.
    fn both(a: &Body, b: &Body) -> (bool, bool) {
        let index = [Index::new(a), Index::new(b)];
        let (x, y) = (index[0].face_box(0), index[1].face_box(0));
        let region = Aabb {
            min: v3(x.min.x.max(y.min.x), x.min.y.max(y.min.y), x.min.z.max(y.min.z)),
            max: v3(x.max.x.min(y.max.x), x.max.y.min(y.max.y), x.max.z.min(y.max.z)),
        };
        if region.min.x > region.max.x || region.min.y > region.max.y || region.min.z > region.max.z {
            return (true, false);
        }
        let region = region.inflated(1e-6);
        let window = a.face_chart_bounds(0);
        let clear = apart((a, &index[0], 0), (b, &index[1], 0), window, &region);
        let shared = |p: Vec3| (0..2).all(|s| index[s].locate_on_face(0, p, 1e-6) != FaceLoc::Outside);
        // A trace that's refused says nothing.
        let curves = ssi::contour(&a.faces[0].surface, &a.faces[0].chart, window.0, window.1, &b.faces[0].surface, &region, &shared, false).unwrap_or_default();
        let meets = curves.iter().any(|c| (0..=200).any(|k| shared(c.curve.eval(c.t0 + (c.t1 - c.t0) * k as f64 / 200.0))));
        (clear, meets)
    }

    const ALL: (f64, f64) = (0.0, 1.0);

    #[test]
    fn faces_side_by_side_are_apart_and_ones_that_cross_are_not() {
        let base = piece(Frame::WORLD, 6.0, ALL, ALL);
        let above = |h: f64| piece(Frame::new(v3(0.0, 0.0, h), Vec3::Z, Vec3::X), 6.0, ALL, ALL);
        assert_eq!(both(&base, &above(0.5)), (true, false));
        assert_eq!(both(&base, &above(-0.5)), (true, false));
        // Flatter, but higher at its sides, so they cross in a ring.
        assert_eq!(both(&base, &piece(Frame::new(v3(0.0, 0.0, 1.0), Vec3::Z, Vec3::X), 0.0, ALL, ALL)), (false, true));
        // Closer than what counts as clear.
        assert!(!both(&base, &above(5e-4)).0);
    }

    /// Two surfaces that cross along a line, with faces that both stop short of it.
    #[test]
    fn surfaces_that_only_cross_off_the_faces_are_apart_there() {
        let tilted = Frame::new(v3(0.0, 0.0, -2.0), v3(-0.1, 0.0, 1.0).normalized(), v3(1.0, 0.0, 0.1).normalized());
        let of = |u| (piece(Frame::WORLD, 0.0, u, ALL), piece(tilted, 0.0, u, ALL));
        let (a, b) = of(ALL);
        assert_eq!(both(&a, &b), (false, true));
        let (a, b) = of((0.0, 0.6));
        assert_eq!(both(&a, &b), (true, false));
        let (a, b) = of((0.72, 1.0));
        assert_eq!(both(&a, &b), (true, false));
    }

    #[test]
    fn faces_said_to_be_apart_share_no_point_that_tracing_finds() {
        let mut rng = Rng::new(20261228);
        let (mut clear, mut met) = (0, 0);
        for _ in 0..400 {
            let mut range = || {
                let a = rng.range(0.0, 0.6);
                (a, rng.range(a + 0.2, 1.0))
            };
            let (ua, va, ub, vb) = (range(), range(), range(), range());
            let up = v3(rng.range(-0.3, 0.3), rng.range(-0.3, 0.3), 1.0).normalized();
            let frame = Frame::new(v3(rng.range(-5.0, 5.0), rng.range(-5.0, 5.0), rng.range(-2.0, 2.0)), up, up.any_perpendicular());
            let turned = Frame::new(frame.origin, up, (Vec3::X - up * up.x).normalized());
            let a = piece(Frame::WORLD, rng.range(-6.0, 6.0), ua, va);
            let b = piece(turned, rng.range(-6.0, 6.0), ub, vb);
            let (says, meets) = both(&a, &b);
            assert!(!(says && meets), "said to be apart, and they meet");
            clear += says as usize;
            met += meets as usize;
        }
        assert!(clear > 100 && met > 50, "{clear} apart and {met} that meet");
    }
}
