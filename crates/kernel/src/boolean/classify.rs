//! Point queries: where is a point relative to a face, and relative to a body?

use super::roots::{curve_surface_contact, Contact};
use super::winding::{is_straight, step_count, Outline};
use crate::curve::Curve;
use crate::math::*;
use crate::spline::box_distance;
use crate::surface::{Chart, Surface};
use crate::topo::{Body, Edge};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaceLoc {
    Inside,
    Boundary,
    Outside,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyLoc {
    Inside,
    Outside,
    /// On the boundary, on this face.
    OnFace(usize),
}

/// A body with its bounding boxes cached.
/// Where a ray crosses a body's surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RayHit {
    pub t: f64,
    pub face: usize,
    /// Going from outside to inside.
    pub entering: bool,
}

pub struct Index<'a> {
    pub body: &'a Body,
    pub edge_boxes: Vec<Aabb>,
    /// A box round each face that's quick to make: its edges', or for a face that can bulge past them on a sphere or
    /// a torus, the whole sphere's or torus's. Never smaller than its box.
    quick_boxes: Vec<Aabb>,
    /// Each face's box, as `Body::face_aabb` makes it, worked out the first time it's wanted: a face on a sphere or
    /// a torus takes work to bound, and most faces of a big body are never near what it's being cut by.
    face_boxes: Vec<std::sync::OnceLock<Aabb>>,
    /// Chart bounds of each loop of each face. A face can have hundreds of holes, and a
    /// point outside a closed loop's bounds gets no winding from it and is near none of
    /// its edges, so most loops can be skipped without touching their edges. Worked out for a
    /// face when a point is first looked for on it, as most faces of a big body never are.
    loop_boxes: Vec<std::sync::OnceLock<Vec<(Vec2, Vec2)>>>,
    pub bounds: Aabb,
    /// Each loop of each face as it's followed round a point, made when a point is first inside its bounds.
    outlines: Vec<std::sync::OnceLock<Vec<std::sync::OnceLock<Option<Outline>>>>>,
    /// Chart positions already worked out along edges, for each face by edge and parameter.
    chart_points: Vec<std::sync::Mutex<crate::hash::HashMap<(u32, u64), Vec2>>>,
    /// Whether each free-form face stays on its patch, so that the patch's own boxes can rule things out. One that runs off
    /// the end of it along its tangent, as a moved one can, doesn't.
    on_patch: Vec<bool>,
}

/// Bounds of a loop in its face's chart, with a margin for curve between samples.
fn loop_bounds(body: &Body, f: usize, l: usize) -> (Vec2, Vec2) {
    let face = &body.faces[f];
    let (mut lo, mut hi) = (v2(f64::INFINITY, f64::INFINITY), v2(f64::NEG_INFINITY, f64::NEG_INFINITY));
    for &c in &face.loops[l] {
        let e = &body.edges[c.edge];
        let samples = if matches!(e.curve, Curve::Line { .. }) { 1 } else { 8 };
        for k in 0..=samples {
            let t = e.t0 + (e.t1 - e.t0) * k as f64 / samples as f64;
            let uv = face.surface.to_chart(&face.chart, e.curve.eval(t));
            lo = v2(lo.x.min(uv.x), lo.y.min(uv.y));
            hi = v2(hi.x.max(uv.x), hi.y.max(uv.y));
        }
    }
    let margin = (hi - lo).norm() * 0.15;
    (v2(lo.x - margin, lo.y - margin), v2(hi.x + margin, hi.y + margin))
}

/// Winding angle of an edge around a chart point, refined near the point so that
/// the polygon approximation can never put the point on the wrong side.
pub(crate) fn edge_winding(surface: &Surface, chart: &Chart, e: &Edge, reversed: bool, target: Vec2, memo: &mut dyn FnMut(f64, &dyn Fn(f64) -> Vec2) -> Vec2) -> f64 {
    let exact = |t: f64| surface.to_chart(chart, e.curve.eval(t));
    let memo = std::cell::RefCell::new(memo);
    let at = |t: f64| (memo.borrow_mut())(t, &exact);
    fn piece(at: &impl Fn(f64) -> Vec2, ta: f64, tb: f64, a: Vec2, b: Vec2, target: Vec2, depth: u32) -> f64 {
        let tm = (ta + tb) / 2.0;
        let m = at(tm);
        let reach = a.dist(m).max(b.dist(m));
        // By 20 halvings a curve is straight to far less than rounding, so a piece still reaching this far is a jump in the
        // chart and not a curve. A jump is one straight step, and refining it further would just cost time.
        if target.dist(m) > 1.5 * reach || depth >= 20 {
            let (u, v) = (a - target, b - target);
            u.cross(v).atan2(u.dot(v))
        } else {
            piece(at, ta, tm, a, m, target, depth + 1) + piece(at, tm, tb, m, b, target, depth + 1)
        }
    }
    let straight = is_straight(surface, &e.curve);
    let pieces = if straight { 1 } else { step_count(e) };
    // Where an edge runs into a pole of a free-form surface, its chart position jumps along the side that shrank to a point,
    // however close it gets. No amount of refining can close that up, so that last sliver is one straight step in the chart.
    let at_pole = |t: f64| match surface {
        Surface::Free { frame, patch } => patch.at_pole(frame.to_local(e.curve.eval(t))),
        _ => false,
    };
    let sliver = 1e-6 * (e.t1 - e.t0);
    let (from, to) = (if at_pole(e.t0) { e.t0 + sliver } else { e.t0 }, if at_pole(e.t1) { e.t1 - sliver } else { e.t1 });
    let dt = (to - from) / pieces as f64;
    let chord = |p: Vec2, q: Vec2| {
        let (u, v) = (p - target, q - target);
        u.cross(v).atan2(u.dot(v))
    };
    let mut total = 0.0;
    if from > e.t0 {
        total += chord(at(e.t0), at(from));
    }
    if to < e.t1 {
        total += chord(at(to), at(e.t1));
    }
    for i in 0..pieces {
        let (ta, tb) = (from + dt * i as f64, from + dt * (i + 1) as f64);
        total += if straight {
            let (u, v) = (at(ta) - target, at(tb) - target);
            u.cross(v).atan2(u.dot(v))
        } else {
            piece(&at, ta, tb, at(ta), at(tb), target, 0)
        };
    }
    if reversed {
        -total
    } else {
        total
    }
}

impl<'a> Index<'a> {
    pub fn new(body: &'a Body) -> Index<'a> {
        let edge_boxes: Vec<Aabb> = body.edges.iter().map(|e| e.aabb(&body.vertices)).collect();
        let face_boxes: Vec<std::sync::OnceLock<Aabb>> = (0..body.faces.len()).map(|_| std::sync::OnceLock::new()).collect();
        let mut quick_boxes: Vec<Aabb> = Vec::with_capacity(body.faces.len());
        // Faces that can't bulge past their edges are bounded by them, as `face_aabb` bounds them. The rest are known
        // to be within their sphere or torus, or, on other surfaces, are bounded now.
        let mut bulging = Vec::new();
        for (f, face) in body.faces.iter().enumerate() {
            match &face.surface {
                Surface::Sphere { frame, radius } => {
                    let mut quick = Aabb { min: frame.origin - Vec3::splat(*radius), max: frame.origin + Vec3::splat(*radius) };
                    for c in face.loops.iter().flatten() {
                        quick.union(&edge_boxes[c.edge]);
                    }
                    quick_boxes.push(quick);
                    bulging.push(f);
                }
                Surface::Torus { frame, major, minor } => {
                    // The tube's middle circle, widened by the tube.
                    let mut quick = crate::topo::conic_box(frame, *major, *major, 0.0, std::f64::consts::TAU).inflated(minor.abs());
                    for c in face.loops.iter().flatten() {
                        quick.union(&edge_boxes[c.edge]);
                    }
                    quick_boxes.push(quick);
                    bulging.push(f);
                }
                Surface::Revolved { .. } | Surface::Free { .. } => {
                    let tight = body.face_aabb_with(f, &edge_boxes);
                    let _ = face_boxes[f].set(tight);
                    quick_boxes.push(tight);
                }
                _ => {
                    let tight = body.face_aabb_with(f, &edge_boxes);
                    let _ = face_boxes[f].set(tight);
                    quick_boxes.push(tight);
                }
            }
        }
        // The body's box: the union of its faces' boxes. A face whose quick box is already within the rest adds
        // nothing to it, so its own box isn't needed for that.
        let mut bounds = Aabb::EMPTY;
        for (f, b) in quick_boxes.iter().enumerate() {
            if face_boxes[f].get().is_some() {
                bounds.union(b);
            }
        }
        for &f in &bulging {
            let quick = &quick_boxes[f];
            if !(bounds.contains(quick.min) && bounds.contains(quick.max)) {
                bounds.union(face_boxes[f].get_or_init(|| body.face_aabb_with(f, &edge_boxes)));
            }
        }
        let loop_boxes = (0..body.faces.len()).map(|_| std::sync::OnceLock::new()).collect();
        let outlines = (0..body.faces.len()).map(|_| std::sync::OnceLock::new()).collect();
        let chart_points = (0..body.faces.len()).map(|_| Default::default()).collect();
        let on_patch = body
            .faces
            .iter()
            .enumerate()
            .map(|(f, face)| match &face.surface {
                Surface::Free { frame, patch } => {
                    let room = 1e-6 * face_boxes[f].get().map_or(1.0, |b| b.diagonal()).max(1.0);
                    let inside = |q: Vec3| {
                        let l = frame.to_local(q);
                        patch.boxes_hold(l, room)
                    };
                    face.loops.iter().flatten().all(|c| (0..=4).all(|k| inside(body.coedge_point(*c, k as f64 / 4.0))))
                }
                _ => false,
            })
            .collect();
        Index { body, edge_boxes, quick_boxes, face_boxes, loop_boxes, bounds, outlines, chart_points, on_patch }
    }

    /// The chart position of a point of an edge on a face, worked out by `exact` the first time. Another thread may want
    /// it at the same time, and then both work it out and get the same, instead of one waiting for the other's search.
    fn chart_point(&self, f: usize, edge: usize, t: f64, exact: &dyn Fn(f64) -> Vec2) -> Vec2 {
        let key = (edge as u32, t.to_bits());
        let known = || self.chart_points[f].lock().unwrap_or_else(|e| e.into_inner());
        let found = known().get(&key).copied();
        found.unwrap_or_else(|| {
            let uv = exact(t);
            known().insert(key, uv);
            uv
        })
    }

    /// Whether a free-form face stays on its patch.
    pub(super) fn on_patch(&self, f: usize) -> bool {
        self.on_patch[f]
    }

    /// A face's box, as `Body::face_aabb` makes it.
    pub fn face_box(&self, f: usize) -> Aabb {
        *self.face_boxes[f].get_or_init(|| self.body.face_aabb_with(f, &self.edge_boxes))
    }

    /// Whether a face's box overlaps this one, without bounding the face when its quick box already says not.
    pub fn face_box_overlaps(&self, f: usize, b: &Aabb) -> bool {
        self.quick_boxes[f].overlaps(b) && self.face_box(f).overlaps(b)
    }

    /// Whether a face's box, made larger by `room`, holds a point, without bounding the face when its quick box says not.
    pub fn face_box_holds(&self, f: usize, p: Vec3, room: f64) -> bool {
        self.quick_boxes[f].inflated(room).contains(p) && self.face_box(f).inflated(room).contains(p)
    }

    /// Locates a point relative to a face. A point farther than `tol` from the
    /// surface is outside.
    pub fn locate_on_face(&self, f: usize, p: Vec3, tol: f64) -> FaceLoc {
        let face = &self.body.faces[f];
        if face.surface.sdf(p).abs() > tol || !self.face_box_holds(f, p, tol) {
            return FaceLoc::Outside;
        }
        let target = face.surface.to_chart(&face.chart, p);
        let near = 16.0 * tol;
        let boxes = self.loop_boxes[f].get_or_init(|| (0..face.loops.len()).map(|l| loop_bounds(self.body, f, l)).collect());
        let in_box = |l: usize| {
            let (lo, hi) = boxes[l];
            target.x >= lo.x - near && target.x <= hi.x + near && target.y >= lo.y - near && target.y <= hi.y + near
        };
        // Outside the outer loop's bounds means outside the face.
        if !in_box(0) {
            return FaceLoc::Outside;
        }
        let flat = matches!(face.surface, Surface::Plane(_));
        let near_loops = || face.loops.iter().enumerate().filter(|(l, _)| *l == 0 || in_box(*l));
        for (_, lp) in near_loops() {
            for c in lp {
                if self.edge_boxes[c.edge].inflated(tol).contains(p) {
                    let e = &self.body.edges[c.edge];
                    if e.curve.could_be_within(p, e.t0, e.t1, tol) && e.curve.closest(p, e.t0, e.t1).1 <= tol {
                        return FaceLoc::Boundary;
                    }
                }
            }
        }
        let outlines = self.outlines[f].get_or_init(|| face.loops.iter().map(|_| std::sync::OnceLock::new()).collect());
        let counted: Option<i32> = near_loops()
            .map(|(l, lp)| {
                let outline = outlines[l].get_or_init(|| Outline::new(&face.surface, &face.chart, &self.body.edges, lp)).as_ref()?;
                let apart = |e: usize| flat && !self.edge_boxes[e].inflated(tol).contains(p);
                let mut known = |e: usize, t: f64, exact: &dyn Fn(f64) -> Vec2| self.chart_point(f, e, t, exact);
                outline.turns(&face.surface, &face.chart, &self.body.edges, target, &apart, &mut known)
            })
            .sum();
        if let Some(turns) = counted {
            return if (if face.flipped { -turns } else { turns }) > 0 { FaceLoc::Inside } else { FaceLoc::Outside };
        }
        // Where the turns can't be counted, the angles are added up.
        let mut winding = 0.0;
        for (_, lp) in near_loops() {
            for c in lp {
                // In a plane, an edge goes round a point outside its box by just what the straight line between its ends does, as
                // both are in the box, and nothing in a box goes round what's outside it.
                if flat && !self.edge_boxes[c.edge].inflated(tol).contains(p) {
                    let e = &self.body.edges[c.edge];
                    let (u, v) = (face.surface.to_chart(&face.chart, e.curve.eval(e.t0)) - target, face.surface.to_chart(&face.chart, e.curve.eval(e.t1)) - target);
                    let by = u.cross(v).atan2(u.dot(v));
                    winding += if c.reversed { -by } else { by };
                    continue;
                }
                // Each point of an edge is worth working out once. A curve on a free-form surface costs a search for each, and
                // the next point looked up will want the same ones again.
                let mut memo = |t: f64, exact: &dyn Fn(f64) -> Vec2| self.chart_point(f, c.edge, t, exact);
                winding += edge_winding(&face.surface, &face.chart, &self.body.edges[c.edge], c.reversed, target, &mut memo);
            }
        }
        let turns = winding / TAU * if face.flipped { -1.0 } else { 1.0 };
        if turns > 0.5 {
            FaceLoc::Inside
        } else {
            FaceLoc::Outside
        }
    }

    /// Locates a point relative to the whole body by casting rays. A ray is only
    /// trusted when it crosses faces cleanly. If it grazes a surface or hits an
    /// edge it is thrown away and another direction is tried.
    /// Where a curve meets a face's surface, looking only where a free-form face's own boxes say that it could. A long face's
    /// one bounding box says very little, and each distance on it costs a search.
    pub(crate) fn edge_meets_face(&self, f: usize, curve: &Curve, t0: f64, t1: f64, tol: f64) -> Contact {
        let surface = &self.body.faces[f].surface;
        super::again::contact(curve, (t0, t1), surface, tol, self.on_patch[f], || self.find_contacts(f, curve, t0, t1, tol))
    }

    fn find_contacts(&self, f: usize, curve: &Curve, t0: f64, t1: f64, tol: f64) -> Contact {
        let surface = &self.body.faces[f].surface;
        if let (Surface::Free { frame, patch }, true, false) = (surface, self.on_patch[f], matches!(curve, Curve::Sampled(_))) {
            let spans = patch.curve_spans(&|t| frame.to_local(curve.eval(t)), t0, t1, curve.speed_bound(), tol + TOL * 4.0);
            let mut found = Vec::new();
            for (a, b) in spans {
                match curve_surface_contact(curve, a, b, surface, tol) {
                    Contact::Roots(list) => found.extend(list),
                    // Lying on it is for the whole curve to say.
                    Contact::OnSurface => return curve_surface_contact(curve, t0, t1, surface, tol),
                }
            }
            found.sort_by(f64::total_cmp);
            return Contact::Roots(found);
        }
        curve_surface_contact(curve, t0, t1, surface, tol)
    }

    /// False if a free-form face's own boxes show that a point isn't on it, which is much quicker than finding out how far
    /// off it is. A long face's one bounding box is too big to rule out much.
    fn could_hold(&self, f: usize, p: Vec3) -> bool {
        match &self.body.faces[f].surface {
            Surface::Free { frame, patch } if self.on_patch[f] => patch.boxes_hold(frame.to_local(p), TOL * 4.0),
            _ => true,
        }
    }

    pub fn locate_in_body(&self, p: Vec3) -> BodyLoc {
        for f in 0..self.body.faces.len() {
            if self.face_box_holds(f, p, TOL * 2.0)
                && self.could_hold(f, p)
                && self.body.faces[f].surface.sdf(p).abs() <= TOL * 1.5
                && self.locate_on_face(f, p, TOL * 1.5) != FaceLoc::Outside
            {
                return BodyLoc::OnFace(f);
            }
        }
        if !self.bounds.inflated(TOL * 2.0).contains(p) {
            return BodyLoc::Outside;
        }
        let mut rng = Rng::new(0x5EED);
        let reach = self.bounds.diagonal() + 1.0;
        for _ in 0..64 {
            let d = rng.unit_vector();
            if let Some(inside) = self.cast_ray(p, d, reach) {
                return if inside { BodyLoc::Inside } else { BodyLoc::Outside };
            }
        }
        // Extremely unlikely: every random direction hit an edge or grazed a face.
        BodyLoc::Outside
    }

    /// Whether a point is inside the body with no face nearer than `room`. A point that is may be missed, never the reverse:
    /// a face is no nearer than its surface or its box is.
    pub fn is_deep_inside(&self, p: Vec3, room: f64) -> bool {
        (0..self.body.faces.len()).all(|f| {
            let b = &self.quick_boxes[f];
            box_distance(p, b.min, b.max) > room || self.body.faces[f].surface.sdf(p).abs() > room
        }) && matches!(self.locate_in_body(p), BodyLoc::Inside)
    }

    /// Where a ray crosses a face's surface, whether or not that's on the face itself. `None` if that can't be told from here.
    fn surface_crossings(&self, f: usize, p: Vec3, d: Vec3, reach: f64) -> Option<Vec<f64>> {
        let surface = &self.body.faces[f].surface;
        // A free-form face that stays on its patch has its crossings solved for. If they can't be told from here, as when
        // a ray runs along it, a different ray will do. A moved one is traced, only where its cells' boxes say.
        Some(match surface {
            Surface::Free { frame, patch } if self.on_patch[f] => {
                let local = v3(d.dot(frame.x), d.dot(frame.y), d.dot(frame.z));
                if patch.offset() == 0.0 {
                    patch.ray_crossings(frame.to_local(p), local, reach)?
                } else {
                    let mut found = Vec::new();
                    for (a, b) in patch.ray_spans(frame.to_local(p), local, TOL * 4.0) {
                        let (a, b) = (a.max(0.0), b.min(reach));
                        if a <= b {
                            found.extend(ray_surface_between(surface, p, d, (a, b)));
                        }
                    }
                    found
                }
            }
            _ => ray_surface(surface, p, d, reach),
        })
    }

    /// Where a ray from `p` along `d` crosses the body, nearest first, with which face and which way. A ray that only grazes
    /// a face doesn't cross it. `None` if a crossing can't be told from here, as when it runs along a free-form face.
    pub fn ray_hits(&self, p: Vec3, d: Vec3, reach: f64) -> Option<Vec<RayHit>> {
        let mut out = Vec::new();
        for f in 0..self.body.faces.len() {
            if !ray_hits_box(p, d, &self.quick_boxes[f].inflated(TOL * 2.0)) || !ray_hits_box(p, d, &self.face_box(f).inflated(TOL * 2.0)) {
                continue;
            }
            let face = &self.body.faces[f];
            for t in self.surface_crossings(f, p, d, reach)? {
                let q = p + d * t;
                if t <= 0.0 || self.locate_on_face(f, q, TOL * 2.0) == FaceLoc::Outside {
                    continue;
                }
                let along = face.surface.normal(q).dot(d) * if face.flipped { -1.0 } else { 1.0 };
                if along.abs() >= 1e-4 {
                    out.push(RayHit { t, face: f, entering: along < 0.0 });
                }
            }
        }
        out.sort_by(|a, b| a.t.total_cmp(&b.t));
        Some(out)
    }

    /// Where a ray crosses these faces, nearest first, and whether against the way each faces, so into what it bounds. `None` if
    /// anything about it is in doubt: at an edge, along a face, or where it can't be told from here.
    pub(crate) fn clean_crossings(&self, faces: &[usize], p: Vec3, d: Vec3, reach: f64) -> Option<Vec<(f64, bool)>> {
        let mut out = Vec::new();
        for &f in faces {
            if !ray_hits_box(p, d, &self.quick_boxes[f].inflated(TOL * 2.0)) || !ray_hits_box(p, d, &self.face_box(f).inflated(TOL * 2.0)) {
                continue;
            }
            let face = &self.body.faces[f];
            for t in self.surface_crossings(f, p, d, reach)?.into_iter().filter(|t| *t > 0.0) {
                let q = p + d * t;
                match self.locate_on_face(f, q, TOL * 2.0) {
                    FaceLoc::Outside => {}
                    FaceLoc::Boundary => return None,
                    FaceLoc::Inside => {
                        let along = face.outward_normal(q).dot(d);
                        if along.abs() < 1e-2 {
                            return None;
                        }
                        out.push((t, along < 0.0));
                    }
                }
            }
        }
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        Some(out)
    }

    fn cast_ray(&self, p: Vec3, d: Vec3, reach: f64) -> Option<bool> {
        let mut inside = false;
        for f in 0..self.body.faces.len() {
            if !ray_hits_box(p, d, &self.quick_boxes[f].inflated(TOL * 2.0)) || !ray_hits_box(p, d, &self.face_box(f).inflated(TOL * 2.0)) {
                continue;
            }
            let surface = &self.body.faces[f].surface;
            let hits = self.surface_crossings(f, p, d, reach)?;
            for t in hits {
                if t <= 0.0 {
                    continue;
                }
                let q = p + d * t;
                match self.locate_on_face(f, q, TOL * 2.0) {
                    FaceLoc::Outside => {}
                    FaceLoc::Boundary => return None,
                    FaceLoc::Inside => {
                        if surface.normal(q).dot(d).abs() < 1e-4 {
                            return None;
                        }
                        inside = !inside;
                    }
                }
            }
        }
        Some(inside)
    }
}

fn ray_hits_box(p: Vec3, d: Vec3, b: &Aabb) -> bool {
    let (mut lo, mut hi) = (0.0f64, f64::INFINITY);
    for (o, v, min, max) in [(p.x, d.x, b.min.x, b.max.x), (p.y, d.y, b.min.y, b.max.y), (p.z, d.z, b.min.z, b.max.z)] {
        if v.abs() < 1e-300 {
            if o < min || o > max {
                return false;
            }
        } else {
            let (mut a, mut c) = ((min - o) / v, (max - o) / v);
            if a > c {
                std::mem::swap(&mut a, &mut c);
            }
            lo = lo.max(a);
            hi = hi.min(c);
            if lo > hi {
                return false;
            }
        }
    }
    true
}

/// Distances along a ray to a surface. Closed form where that is simple.
/// Where a ray from `p` along `d` meets a free-form surface, looking only between these distances.
fn ray_surface_between(s: &Surface, p: Vec3, d: Vec3, span: (f64, f64)) -> Vec<f64> {
    let ray = Curve::Line { origin: p, dir: d };
    match curve_surface_contact(&ray, span.0, span.1, s, 0.0) {
        Contact::Roots(list) => list,
        Contact::OnSurface => Vec::new(),
    }
}

pub fn ray_surface(s: &Surface, p: Vec3, d: Vec3, reach: f64) -> Vec<f64> {
    let quadratic = |a: f64, b: f64, c: f64| -> Vec<f64> {
        if a.abs() < 1e-300 {
            return Vec::new();
        }
        let disc = b * b - 4.0 * a * c;
        if disc < 0.0 {
            return Vec::new();
        }
        let root = disc.sqrt();
        let q = -0.5 * (b + b.signum() * root);
        let mut out = vec![q / a];
        if q != 0.0 {
            out.push(c / q);
        }
        out
    };
    match *s {
        Surface::Plane(f) => {
            let denom = d.dot(f.z);
            if denom == 0.0 {
                Vec::new()
            } else {
                vec![(f.origin - p).dot(f.z) / denom]
            }
        }
        Surface::Cylinder { frame, radius } => {
            let l = frame.to_local(p);
            let v = v3(d.dot(frame.x), d.dot(frame.y), 0.0);
            quadratic(v.x * v.x + v.y * v.y, 2.0 * (l.x * v.x + l.y * v.y), l.x * l.x + l.y * l.y - radius * radius)
        }
        Surface::Sphere { frame, radius } => {
            let l = p - frame.origin;
            quadratic(1.0, 2.0 * l.dot(d), l.norm2() - radius * radius)
        }
        _ => {
            let line = Curve::Line { origin: p, dir: d };
            match curve_surface_contact(&line, 0.0, reach, s, 0.0) {
                Contact::Roots(r) => r,
                Contact::OnSurface => Vec::new(),
            }
        }
    }
}
