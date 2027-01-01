//! Fillets and chamfers on any edge, including those whose true surface has no exact form: traced intersection
//! curves, ellipses, and spline or free-form faces.
//!
//! The other blends in `blend.rs` are exact, and they cut with a tool in a Boolean. Here that can't work: a fillet is
//! tangent to its neighbours all along them, and the Boolean rightly refuses to trace a tangency. So this works on the
//! faces directly, with the geometry coming from the true definition of the blend:
//!
//! * A ball of the fillet's radius touching both faces has its center where both offset surfaces meet, found by Newton's
//!   method at stations along the edge. The contact points are the center's closest points, and the arc between them
//!   around the center is exactly the section of the true surface, as a rational quadratic.
//! * Those sections go through a cubic in homogeneous form, the same as a loft's, which gives a patch. Between stations
//!   it's a fit, so stations are doubled until its two long sides are within `FIT` of the faces they lie on, as measured.
//! * The neighbours are trimmed back to those sides. A seam the sides cross gets shortened. An open end gets cut by the
//!   third face there, and where a side ends past the edge it should end on, as at a reflex corner, that edge is carried on
//!   to it and the third face grows to take the end.
//!
//! Corners where chains end together are made the way a rolling ball, or the exact route, makes them:
//!
//! * Three chains at one vertex, all convex or all concave, meet in the ball that touches all three faces, whose own
//!   sphere is the corner, exactly. Each chain stops at the section that ball makes on it. Three chamfers meet at the one
//!   point all three of their surfaces share, each pair cut along a curve to it.
//! * Two chains meeting with the third edge left sharp cut each other in a mitre: from where their sides on the face they
//!   share cross, to where their other sides reach the third edge. Where they reach it at different heights, as on a wedge,
//!   the deeper one's end also cuts across the other's wall.
//! * A chain whose two faces become tangent at its end, as at the crotch of a tee of equal pipes, narrows to nothing there.
//!
//! Where a side's face ends part of the way along, so that the ball would touch past it, the ball rides on that face's edge
//! instead, touching the other face and the edge, and the blend's side runs along the edge there: it rolls over it, as
//! real kernels do, where it would otherwise hang over nothing. The exact route still keeps such a blend to the face.
//!
//! So unlike nearly everything else in the kernel, the result is a stated approximation and not exact.
//!
//! Where this can't work it refuses by name: a vertex passed where an edge that isn't blended is sharp, or turns sharp a
//! little way along, other corners, and ends that would take reshaping the neighbouring faces in ways not listed here.

use crate::blend::{Bulge, Firsts, Kind};
use crate::boolean::classify::{BodyLoc, FaceLoc, Index};
use crate::boolean::ssi::sampled_from_points;
use crate::build::SLOT_SEG_BASE;
use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::hash::HashMap;
use crate::math::*;
use crate::patch::{interpolation_knots, Collocation, Patch, PatchFoot};
use crate::spline::{basis_functions, find_knot_span, Hom, Spline};
use crate::surface::{refine_on_two, Surface};
use crate::tess::{tessellate, TessParams};
use crate::topo::{Body, Coedge, Edge, Face, FaceOrigin, FaceTag};
use crate::validate::validate;
use std::cell::{Cell, RefCell};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

mod ball;
mod gap;
mod runout;
pub(crate) use ball::blend_rolling;
use gap::{gap_at, Gap};
pub(crate) use runout::{blend_running_out, fillet_running_out, opposites_meet};

/// How far the patch's long sides may be from the faces they lie on. The validator allows 5e-7.
pub const FIT: f64 = 1.5e-7;
const MAX_STATIONS: usize = 1024;
/// How close stations go where more are put in one place, in the blend's radius or distance. Closer than this, what they're
/// solved to starts to show in how a fit bends between them.
const SHORTEST: f64 = 1e-4;
/// A piece of a chain shorter than this, as where two of a sketch's curves end a hair's breadth apart, has no room for
/// stations of its own: the pieces either side can be further out of line than that, and what goes through them folds over.
const SLIVER: f64 = 1e-5;
/// How far off the way its sides head may be where it ends at a corner that's filled, in radians.
const TURN: f64 = 1e-5;

fn sign(face: &Face) -> f64 {
    if face.flipped {
        -1.0
    } else {
        1.0
    }
}

pub(crate) fn out_sdf(face: &Face, p: Vec3) -> f64 {
    face.surface.sdf(p) * sign(face)
}

fn out_normal(face: &Face, p: Vec3) -> Vec3 {
    face.surface.normal(p) * sign(face)
}

/// Solves `x . a = p`, `x . b = q`, `x . c = r`.
fn solve3(a: Vec3, b: Vec3, c: Vec3, p: f64, q: f64, r: f64) -> Option<Vec3> {
    let (bc, ca, ab) = (b.cross(c), c.cross(a), a.cross(b));
    let det = a.dot(bc);
    if det.abs() < 1e-12 {
        return None;
    }
    Some((bc * p + ca * q + ab * r) / det)
}

/// Solves for the step `(dc, dt)` with `rows[i].0 . dc + rows[i].1 * dt = f[i]`, by elimination with pivoting.
fn solve4(rows: &[(Vec3, f64); 4], f: &[f64; 4]) -> Option<(Vec3, f64)> {
    let mut m: Vec<[f64; 5]> = rows.iter().zip(f).map(|((v, s), b)| [v.x, v.y, v.z, *s, *b]).collect();
    for col in 0..4 {
        let pivot = (col..4).max_by(|a, b| m[*a][col].abs().total_cmp(&m[*b][col].abs()))?;
        if m[pivot][col].abs() < 1e-14 {
            return None;
        }
        m.swap(col, pivot);
        for row in 0..4 {
            if row != col {
                let k = m[row][col] / m[col][col];
                for j in col..5 {
                    m[row][j] -= k * m[col][j];
                }
            }
        }
    }
    let x: Vec<f64> = (0..4).map(|i| m[i][4] / m[i][i]).collect();
    Some((v3(x[0], x[1], x[2]), x[3]))
}

/// One edge of a chain, walked in the chain's direction.
#[derive(Clone, Copy)]
struct Element {
    edge: usize,
    forward: bool,
    /// The face on the left of travel seen from outside, and the one on the right.
    left: usize,
    right: usize,
    start: usize,
    end: usize,
}

struct Chain {
    elements: Vec<Element>,
    closed: bool,
}

impl Chain {
    /// A point on it, to say where something is by: halfway along its middle edge.
    fn middle(&self, body: &Body) -> Vec3 {
        self.elements[self.elements.len() / 2].point(body, 0.5)
    }

    /// The same chain walked the other way.
    fn turned_round(&self) -> Chain {
        let elements = self.elements.iter().rev().map(|e| Element { edge: e.edge, forward: !e.forward, left: e.right, right: e.left, start: e.end, end: e.start }).collect();
        Chain { elements, closed: self.closed }
    }

    /// The nearest point on its edges.
    fn nearest(&self, body: &Body, p: Vec3) -> Vec3 {
        let on = |e: &Element| {
            let edge = &body.edges[e.edge];
            edge.curve.eval(edge.curve.closest(p, edge.t0, edge.t1).0)
        };
        self.elements.iter().map(on).min_by(|a, b| a.dist(p).total_cmp(&b.dist(p))).unwrap_or(p)
    }
}

impl Element {
    fn point(&self, body: &Body, s: f64) -> Vec3 {
        let e = &body.edges[self.edge];
        e.curve.eval(if self.forward { e.t0 + (e.t1 - e.t0) * s } else { e.t1 - (e.t1 - e.t0) * s })
    }

    fn tangent(&self, body: &Body, s: f64) -> Vec3 {
        let e = &body.edges[self.edge];
        let t = if self.forward { e.t0 + (e.t1 - e.t0) * s } else { e.t1 - (e.t1 - e.t0) * s };
        (e.curve.derivative(t) * if self.forward { 1.0 } else { -1.0 }).normalized()
    }
}

/// The edge's direction leaving a vertex.
fn leaving(body: &Body, e: usize, v: usize) -> Vec3 {
    let edge = &body.edges[e];
    if edge.v0 == v {
        edge.curve.derivative(edge.t0).normalized()
    } else {
        -edge.curve.derivative(edge.t1).normalized()
    }
}

fn is_sharp(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], e: usize) -> bool {
    let [a, b] = uses[e].as_slice() else {
        return false;
    };
    let p = body.edge_midpoint(e);
    out_normal(&body.faces[a.0], p).cross(out_normal(&body.faces[b.0], p)).norm() > 1e-4
}

/// Whether an edge is sharp at one of its ends: a rail between two sides can be sharp along its length and smooth at
/// the end that matters here.
fn is_sharp_at(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], e: usize, v: usize) -> bool {
    let [a, b] = uses[e].as_slice() else {
        return false;
    };
    let p = body.vertices[v];
    out_normal(&body.faces[a.0], p).cross(out_normal(&body.faces[b.0], p)).norm() > 1e-3
}

/// Whether an edge is a crease where a blend's ball touches it, near one of its ends: sharp right at the end, or turning
/// sharp within `reach` of it, as the rails of a loft that are smooth only right at the end section do.
fn creases_near(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], g: usize, v: usize, reach: f64) -> bool {
    if is_sharp_at(body, uses, g, v) {
        return true;
    }
    let e = &body.edges[g];
    let length = (e.t1 - e.t0) * e.curve.speed_bound();
    let along = (2.0 * reach / length.max(1e-12)).min(1.0);
    let t = if e.v0 == v { e.t0 + (e.t1 - e.t0) * along } else { e.t1 - (e.t1 - e.t0) * along };
    let p = e.curve.eval(t);
    let [x, y] = uses[g].as_slice() else {
        return false;
    };
    out_normal(&body.faces[x.0], p).cross(out_normal(&body.faces[y.0], p)).norm() > 2e-3
}

/// Whether an element's two faces are tangent at one of its ends, so a blend along it narrows to nothing there.
fn vanishes_at(body: &Body, e: &Element, v: usize) -> bool {
    let p = body.vertices[v];
    let (a, b) = (out_normal(&body.faces[e.left], p), out_normal(&body.faces[e.right], p));
    a.dot(b) > 0.0 && a.cross(b).norm() < 1e-7
}

/// Sorts the selected edges into chains, adding what continues them smoothly, so picking part of a rim means the rim.
fn chains_of(body: &Body, selected: &[usize], uses: &[Vec<(usize, usize, usize, bool)>], at_vertex: &[Vec<usize>]) -> Result<Vec<Chain>> {
    let continuing = |e: usize, v: usize| -> Option<usize> {
        let out = -leaving(body, e, v);
        let convex = |g: usize| crate::blend::edge_is_convex(body, uses, g);
        at_vertex[v].iter().copied().find(|&g| g != e && is_sharp(body, uses, g) && leaving(body, g, v).dot(out) > 1.0 - 1e-4 && convex(g) == convex(e))
    };
    let mut done = vec![false; body.edges.len()];
    let mut chains = Vec::new();
    for &first in selected {
        if first >= body.edges.len() {
            return Err(Error::InvalidInput(format!("there is no edge {first}")));
        }
        if done[first] {
            continue;
        }
        if uses[first].len() != 2 {
            return Err(Error::InvalidBody(vec![format!("edge {first} is not used by two faces")]));
        }
        if !is_sharp(body, uses, first) {
            let why = Error::InvalidInput("this edge is smooth, with its two faces tangent along it, so there's nothing to blend".into());
            return Err(why.at(body.edges[first].eval_mid()));
        }
        // Back to where the chain starts, or all the way round to here.
        let (mut e, mut v) = (first, body.edges[first].v0);
        let mut closed = false;
        let mut steps = 0;
        while let Some(g) = continuing(e, v) {
            if g == first {
                closed = true;
                break;
            }
            v = if body.edges[g].v0 == v { body.edges[g].v1 } else { body.edges[g].v0 };
            e = g;
            steps += 1;
            if steps > body.edges.len() {
                return Err(Error::Internal("a chain of edges doesn't end".into()));
            }
        }
        // Walk it forward from there.
        let (start_edge, start_vertex) = if closed { (first, body.edges[first].v0) } else { (e, v) };
        let mut elements = Vec::new();
        let (mut e, mut v) = (start_edge, start_vertex);
        loop {
            let forward = body.edges[e].v0 == v;
            let end = if forward { body.edges[e].v1 } else { body.edges[e].v0 };
            let [p, q] = uses[e].as_slice() else {
                return Err(Error::InvalidBody(vec![format!("edge {e} is not used by two faces")]));
            };
            // A loop that runs along the chain has its face on the left.
            let (left, right) = if p.3 != forward { (p.0, q.0) } else { (q.0, p.0) };
            elements.push(Element { edge: e, forward, left, right, start: v, end });
            done[e] = true;
            match continuing(e, end) {
                Some(g) if g == start_edge => break,
                Some(g) => {
                    e = g;
                    v = end;
                }
                None => break,
            }
            if elements.len() > body.edges.len() {
                return Err(Error::Internal("a chain of edges doesn't end".into()));
            }
        }
        chains.push(Chain { elements, closed });
    }
    Ok(chains)
}

/// Splits chains where they pass a vertex at which an edge that isn't theirs creases near the ball, so each part ends
/// there and the two meet in a mitre, as two blends ending at a corner whose third edge is left sharp do. A closed chain
/// with one such vertex becomes one open chain that starts and finishes there.
fn split_at_creases(body: &Body, chains: Vec<Chain>, uses: &[Vec<(usize, usize, usize, bool)>], at_vertex: &[Vec<usize>], reach: f64) -> Vec<Chain> {
    let mut out = Vec::new();
    for chain in chains {
        let els = &chain.elements;
        let mine = |g: usize| els.iter().any(|e| e.edge == g);
        let creased = |v: usize| at_vertex[v].iter().any(|&g| !mine(g) && creases_near(body, uses, g, v, reach));
        let joints: Vec<usize> = (0..els.len()).filter(|&j| (j > 0 || chain.closed) && creased(els[j].start)).collect();
        if joints.is_empty() {
            out.push(chain);
            continue;
        }
        // From the first such place round, or from the chain's start.
        let mut order: Vec<Element> = els.clone();
        if chain.closed {
            order.rotate_left(joints[0]);
        }
        let mut piece: Vec<Element> = Vec::new();
        for (k, e) in order.iter().enumerate() {
            if k > 0 && creased(e.start) && !piece.is_empty() {
                out.push(Chain { elements: std::mem::take(&mut piece), closed: false });
            }
            piece.push(*e);
        }
        out.push(Chain { elements: piece, closed: false });
    }
    out
}

/// Which way a chain's ball sits: -1 inside the body on a convex chain, +1 outside on a concave one. It has to be the same
/// all the way along.
fn side_of(body: &Body, chain: &Chain) -> Result<f64> {
    let mut side = 0.0;
    for e in &chain.elements {
        let p = e.point(body, 0.5);
        let t = e.tangent(body, 0.5);
        let turn = out_normal(&body.faces[e.left], p).cross(out_normal(&body.faces[e.right], p)).dot(t);
        let here = if turn > 0.0 { -1.0 } else { 1.0 };
        if side != 0.0 && here != side {
            let why = Error::Unsupported("a chain of edges that goes from convex to concave along its length needs a blend this kernel doesn't have".into());
            return Err(why.at(e.point(body, 0.0)));
        }
        side = here;
    }
    Ok(side)
}

/// A corner where three chains end, all convex or all concave, rounded by the ball that touches all three faces there. The
/// surface of the corner is that ball's own, exactly, and each chain stops at the section the ball makes on it, which is
/// an arc of the same ball.
struct Ball {
    center: Vec3,
    radius: f64,
    side: f64,
    /// The faces around the corner, where the ball touches each, and that point's vertex once it's been made.
    contacts: Vec<(usize, Vec3, Option<usize>)>,
    /// The arcs where the chains stop, each the way the ball's face runs along it.
    arcs: Vec<Coedge>,
    /// The tags of the faces around it.
    between: Vec<FaceTag>,
    copies: Vec<crate::topo::CopyStep>,
    /// Where it rests in the groove of a blend of its own radius: the edges along which it doesn't roll, which it covers,
    /// and the other vertex chains end at it by, besides the one it's listed with.
    grooves: Vec<usize>,
    also: Vec<usize>,
    /// Where more than three blends meet at a corner and it takes more than one ball, the edges whose chains end at this
    /// one there. Empty where every chain ending at its vertex does.
    ends: Vec<usize>,
    /// Where no ball fits, what fills the corner instead.
    gap: Option<Gap>,
}

/// A short blend between two balls of a corner where four or more blends meet, along an edge the part doesn't have: where
/// the two faces it's between would meet if the corner were split into corners of three. Its ends are at balls `from`
/// and `to`, and it runs from `start` to `end` along that edge's line, a little past each.
struct Phantom {
    left: usize,
    right: usize,
    from: usize,
    to: usize,
    start: Vec3,
    end: Vec3,
}

/// The center of a ball of radius `r` touching all three faces, on the side `side` says, starting from a vertex where they
/// meet.
pub(crate) fn ball_touching(body: &Body, faces: [usize; 3], from: Vec3, r: f64, side: f64) -> Option<Vec3> {
    let target = side * r;
    let n = |f: usize, c: Vec3| out_normal(&body.faces[f], c);
    let mut c = from + solve3(n(faces[0], from), n(faces[1], from), n(faces[2], from), target, target, target)?;
    for _ in 0..40 {
        let f: Vec<f64> = faces.iter().map(|&k| out_sdf(&body.faces[k], c) - target).collect();
        if f.iter().all(|x| x.abs() < 1e-12 * r.max(1.0)) {
            return Some(c);
        }
        c -= solve3(n(faces[0], c), n(faces[1], c), n(faces[2], c), f[0], f[1], f[2])?;
        if !c.is_finite() || c.dist(from) > 12.0 * r {
            return None;
        }
    }
    None
}

/// The center and radius of the ball that touches all three faces, on the side `side` says, with its center in the plane
/// through `from` square to `along`. It starts from a ball of about this radius, touching the second face near `from`.
pub(crate) fn ball_between(body: &Body, faces: [usize; 3], from: Vec3, along: Vec3, about: f64, side: f64) -> Option<(Vec3, f64)> {
    let n = |f: usize, c: Vec3| out_normal(&body.faces[f], c);
    let (mut c, mut r) = (from + n(faces[1], from) * (side * about), about);
    for _ in 0..60 {
        let off = |k: usize| out_sdf(&body.faces[faces[k]], c) - side * r;
        let f = [-off(0), -off(1), -off(2), -(c - from).dot(along)];
        if f.iter().all(|x| x.abs() < 1e-12 * about.max(1.0)) {
            return (r > 0.0).then_some((c, r));
        }
        let (dc, dr) = solve4(&[(n(faces[0], c), -side), (n(faces[1], c), -side), (n(faces[2], c), -side), (along, 0.0)], &f)?;
        c += dc;
        r += dr;
        if !c.is_finite() || c.dist(from) > 100.0 * about || !(r.abs() < 100.0 * about) {
            return None;
        }
    }
    None
}

/// How an open end of a chain finishes.
enum Finish {
    /// Cut by the face across its end.
    Cut(End),
    /// At a ball corner, by its index.
    Ball(usize),
    /// At a vertex where its two faces are tangent, as at the crotch of a tee of equal pipes, so the blend narrows to
    /// nothing there.
    Point,
    /// Where it meets another chain at a corner whose third edge is left sharp, by the mitre's index, with what's across
    /// the end, which it runs on far enough to get past.
    Mitre(usize, End),
    /// At a corner where three chamfers meet, by its index, with what's across the end.
    Pyramid(usize, End),
}

/// A chain's fitted surfaces, before they're put into the body.
struct Fitted {
    surfaces: Vec<Surface>,
    params: Vec<f64>,
    cuts: Vec<(usize, usize)>,
    joints: Vec<usize>,
    lead: usize,
    side: f64,
    start: Option<Finish>,
    finish: Option<Finish>,
    /// Stretches where a side rides on an edge of its face, as that face ends before the ball can touch it.
    rides: Vec<Ride>,
}

/// A stretch of a chain where one side, 0 left or 1 right, rides on an edge: between parameters `v0` and `v1` along the
/// fitted surface, and `t0` and `t1` along the edge.
#[derive(Clone, Copy, Debug)]
struct Ride {
    which: usize,
    edge: usize,
    v0: f64,
    v1: f64,
    t0: f64,
    t1: f64,
}

/// What a station's side does: rides on an edge, at a parameter along it, or only just reaches it there, where riding
/// starts or ends.
#[derive(Clone, Copy, Debug)]
struct RideMark {
    which: usize,
    edge: usize,
    t: f64,
    transition: bool,
}

/// Where a station's contact on one side isn't on any of that side's faces: that side, and the edge of the face it's held
/// to that it has run over, the one nearest the contact. Both sides running off is no blend.
fn runs_off(body: &Body, index: &Index, solver: &Solver, st: &Station, chain_edges: &[usize], ends: &[usize]) -> std::result::Result<Option<(usize, usize)>, ()> {
    let mut out = None;
    for (which, list) in [(0usize, &solver.lefts), (1, &solver.rights)] {
        let q = if which == 0 { st.section[0].point() } else { st.section[st.section.len() - 1].point() };
        if list.iter().any(|&f| index.locate_on_face(f, q, 1e-6) != FaceLoc::Outside) {
            continue;
        }
        let f = solver.holding_of(list, q);
        let mut best: Option<(usize, f64)> = None;
        for c in body.faces[f].loops.iter().flatten() {
            if chain_edges.contains(&c.edge) {
                continue;
            }
            let e = &body.edges[c.edge];
            let (_, d) = e.curve.closest(q, e.t0, e.t1);
            if best.is_none_or(|(_, b)| d < b) {
                best = Some((c.edge, d));
            }
        }
        // Past an edge that meets the chain's end is past the face across the end, which cuts it there.
        let Some((g, _)) = best.filter(|(g, _)| !ends.contains(&body.edges[*g].v0) && !ends.contains(&body.edges[*g].v1)) else {
            continue;
        };
        if out.is_some() {
            return Err(());
        }
        out = Some((which, g));
    }
    Ok(out)
}

impl Fitted {
    fn patch_at(&self, at_finish: bool) -> &Patch {
        match &self.surfaces[if at_finish { self.surfaces.len() - 1 } else { 0 }] {
            Surface::Free { patch, .. } => patch,
            _ => unreachable!(),
        }
    }

    /// Its parameter along at the section through the chain's end vertex.
    fn at_vertex(&self, at_finish: bool) -> f64 {
        self.params[self.lead + if at_finish { self.joints[self.joints.len() - 1] } else { self.joints[0] }]
    }
}

/// Two chains meeting at a corner whose third edge is left sharp. Their surfaces cut each other along a curve from where
/// their sides on the face they share cross, to where their other sides reach the third edge, which they do at one point
/// when the corner is regular, as at a box's corner or the top of any upright wall.
struct Mitre {
    /// Whether it may be at a reflex corner so slight that neither chain gets past the other's wall.
    slight: bool,
    vertex: usize,
    /// The face both chains run along, and the sharp edge between their other faces.
    shared: usize,
    third_edge: usize,
    /// The chains, each with whether it's its finish that ends here.
    chains: [(usize, bool); 2],
    /// Once both are fitted: the two ends of the curve where they meet, each chain's parameter along at those, the curve,
    /// and the vertices and edge they become.
    q: Vec3,
    m: Vec3,
    at: [(f64, f64); 2],
    curve: Option<Curve>,
    q_vertex: Option<usize>,
    m_vertex: Option<usize>,
    edge: Option<usize>,
    /// Where the corner isn't regular, which of the two reaches further down the third edge. That one's surface then cuts
    /// across the other's other face as well, from K, where the other's side on that face meets it, to M: `cap`, on
    /// `cap_face`, and the curve where the two meet runs from Q to K.
    deeper: Option<usize>,
    k: Vec3,
    cap: Option<Curve>,
    cap_face: usize,
    k_vertex: Option<usize>,
    cap_edge: Option<usize>,
}

/// Three chamfered chains ending at one corner: each pair is cut along a curve from where their sides on the face they share
/// cross, to the one point where all three surfaces meet, which is how the exact route's chamfers meet too.
struct Pyramid {
    vertex: usize,
    chains: [(usize, bool); 3],
    pairs: Vec<Pair>,
    apex: Vec3,
    apex_vertex: Option<usize>,
}

/// Two of a pyramid's chains, by their places in its list, and the face they share. Once fitted: where their sides on it
/// cross, each one's parameter along there, the curve from there to the apex, and what those become in the body.
struct Pair {
    a: usize,
    b: usize,
    face: usize,
    q: Vec3,
    at: (f64, f64),
    curve: Option<Curve>,
    q_vertex: Option<usize>,
    edge: Option<usize>,
}

/// Where along an element its section's plane passes through a point, looking from one end.
fn station_through(body: &Body, e: &Element, c: Vec3, from_end: bool) -> Option<f64> {
    let g = |s: f64| e.tangent(body, s).dot(c - e.point(body, s));
    const STEPS: usize = 64;
    let at = |k: usize| if from_end { 1.0 - k as f64 / STEPS as f64 } else { k as f64 / STEPS as f64 };
    let mut before = g(at(0));
    for k in 1..=STEPS {
        let here = g(at(k));
        if before * here <= 0.0 {
            let (mut x, mut y) = (at(k - 1), at(k));
            let gx = g(x);
            for _ in 0..80 {
                let m = (x + y) / 2.0;
                if g(m) * gx > 0.0 {
                    x = m;
                } else {
                    y = m;
                }
            }
            return Some((x + y) / 2.0);
        }
        before = here;
    }
    None
}

/// How much a face curves in the direction `along` at a point on it: positive toward its outward normal. `size` is how large
/// what's made there is, which says how close to look.
fn bend_along(face: &Face, p: Vec3, along: Vec3, size: f64) -> f64 {
    let h = 1e-4 * size;
    let turned = out_normal(face, p + along * h) - out_normal(face, p - along * h);
    let bend = -turned.dot(along) / (2.0 * h);
    // Flat faces, and straight lines on others, are that exactly.
    if bend.abs() * size < 1e-9 { 0.0 } else { bend }
}

/// The six points of a quintic from one face to another that has the faces' own tangents and curvatures at its ends: each end is
/// the point, the face's normal there and how much the face curves along the section. `peak` is where the tangents meet.
fn curved_section(a: (Vec3, Vec3, f64), b: (Vec3, Vec3, f64), peak: Vec3, magnitude: f64) -> [Vec3; 6] {
    // How far along the tangents the second and third point are.
    let far = (1.0 + 2.0 * magnitude) / 3.0;
    let near = 0.55 * far;
    let end = |(p, n, bend): (Vec3, Vec3, f64)| {
        let first = (peak - p) * near;
        // The curvature there is 4/5 of how far the third point is off the tangent, over the square of the way to the second.
        [p, p + first, p + (peak - p) * far + n * (1.25 * bend * first.dot(first))]
    };
    let ([a0, a1, a2], [b0, b1, b2]) = (end(a), end(b));
    [a0, a1, a2, b2, b1, b0]
}

/// A cross section of the blend at one station.
#[derive(Clone)]
struct Station {
    section: Vec<Hom>,
    /// The middle of the section, which parameters along the blend are measured through.
    mid: Vec3,
    /// A ball's center, which the next station starts from.
    center: Vec3,
}

struct Solver<'a> {
    /// The faces along each side of the whole chain, since a ball by a joint can be touching the next one along.
    lefts: Vec<usize>,
    rights: Vec<usize>,
    kind: Kind,
    /// Which way a ball sits: -1 inside the body on a convex edge, +1 outside on a concave one.
    side: f64,
    body: &'a Body,
    index: &'a Index<'a>,
    walk: Option<Walk>,
}

/// Where the ball last touched each free-form face, so that the next nearest point is found by walking there from it, with no
/// search over the face. That isn't proof that it's the nearest, so what's made of it gets proven once it's used. Kept with each
/// solver, as what's found depends a little on where the walk starts, and that has to be the same place each time.
#[derive(Default)]
struct Walk {
    /// Whether it's the ball that's being looked for, and not what it's checked by.
    on: Cell<bool>,
    last: RefCell<Vec<(usize, Vec3, PatchFoot)>>,
}

impl<'a> Solver<'a> {
    /// The nearest point of a free-form face's surface to a point, both in its own frame.
    fn foot(&self, f: usize, patch: &Patch, p: Vec3) -> PatchFoot {
        let Some(walk) = self.walk.as_ref().filter(|w| w.on.get()) else { return patch.foot(p) };
        let mut last = walk.last.borrow_mut();
        let at = last.iter().position(|x| x.0 == f);
        let from = at.map(|k| last[k]);
        if let Some((_, _, foot)) = from.filter(|x| x.1 == p) {
            return foot;
        }
        let foot = from.and_then(|(_, _, x)| patch.foot_from(p, x.u, x.v)).unwrap_or_else(|| patch.foot(p));
        match at {
            Some(k) => last[k] = (f, p, foot),
            None => last.push((f, p, foot)),
        }
        foot
    }

    /// How far a point is out from a face's surface.
    fn out(&self, f: usize, p: Vec3) -> f64 {
        let face = &self.body.faces[f];
        match &face.surface {
            Surface::Free { frame, patch } => {
                let p = frame.to_local(p);
                patch.signed_distance_at(p, &self.foot(f, patch, p)) * sign(face)
            }
            _ => out_sdf(face, p),
        }
    }

    /// Which way is out from a face's surface at the point of it that's nearest.
    fn way_out(&self, f: usize, p: Vec3) -> Vec3 {
        let face = &self.body.faces[f];
        match &face.surface {
            Surface::Free { frame, patch } => frame.dir_to_world(self.foot(f, patch, frame.to_local(p)).normal) * sign(face),
            _ => out_normal(face, p),
        }
    }

    /// How far a blend's side is from the faces it's on. A place on a face that close to it is proof enough that it fits, so only
    /// where walking finds none does it take a search.
    fn off_faces(&self, list: &[usize], q: Vec3) -> f64 {
        if let Some(walk) = &self.walk {
            walk.on.set(true);
            let off = self.out(self.holding_of(list, q), q).abs();
            walk.on.set(false);
            if off <= FIT {
                return off;
            }
        }
        self.holding(list, q).surface.sdf(q).abs()
    }

    /// Whether the ball of a section found by walking is the one a full search finds: with nothing of either side nearer.
    fn is_proven(&self, st: &Station) -> bool {
        [(&self.lefts, st.section[0].point()), (&self.rights, st.section[st.section.len() - 1].point())].into_iter().all(|(list, q)| (out_sdf(self.holding(list, st.center), st.center) - self.side * st.center.dist(q)).abs() < 1e-9)
    }

    /// The one of these faces that really has the nearest point to `p`. A seam needn't be square to the edge, so a contact can
    /// still be on the face before while the edge has gone on to the next, and all that says which is where the foot lands.
    fn holding_of(&self, list: &[usize], p: Vec3) -> usize {
        if let [only] = list {
            return *only;
        }
        let faces = &self.body.faces;
        // A face further off than a few times the ball's size isn't one it can be touching, wherever the foot lands: a
        // chain carried on round a corner brings faces from far along it, and past where its own face ends near an end,
        // the ball goes on with that face's surface.
        let reach = 4.0 * self.kind.size();
        let mut within: Vec<(usize, f64)> = Vec::with_capacity(list.len());
        for &f in list {
            // Most of those are ruled out by the box round them, without looking for a foot.
            if let Surface::Free { frame, patch } = &faces[f].surface {
                if patch.is_beyond(frame.to_local(p), reach) {
                    continue;
                }
            }
            let inside = match &faces[f].surface {
                Surface::Free { frame, patch } => patch.holds_foot(&self.foot(f, patch, frame.to_local(p))),
                other => other.foot_within(p),
            };
            if inside {
                let off = self.out(f, p).abs();
                if off <= reach {
                    within.push((f, off));
                }
            }
        }
        let holds = |f: usize| self.index.locate_on_face(f, faces[f].surface.project(p), 1e-6) != FaceLoc::Outside;
        match within.as_slice() {
            [] => list[0],
            // One that doesn't hold it either, where the element's own face is out of reach only because the foot is
            // past its surface's edge: the ball goes on with that surface carried on, as a ball much like the one its
            // face was made by does by a mitre, where where it touches races ahead of its centre.
            [(only, _)] if *only != list[0] && faces[list[0]].surface.sdf(p).abs() <= reach && !holds(*only) => list[0],
            [(only, _)] => *only,
            // Pieces of one surface, as two halves of a cylinder are: whichever it's on, it's the same surface.
            [(first, _), rest @ ..] if rest.iter().all(|(f, _)| faces[*f].surface == faces[*first].surface && faces[*f].flipped == faces[*first].flipped) => *first,
            // The nearest that holds it: the foot on a wall across the way can be on that wall too. Asked from the nearest on,
            // since looking whether a face holds a point is far slower than how far off it is, and the first is nearly always it.
            several => {
                let or_else = several[0].0;
                within.sort_by(|a, b| a.1.total_cmp(&b.1));
                within.iter().map(|w| w.0).find(|f| holds(*f)).unwrap_or(or_else)
            }
        }
    }

    fn holding(&self, list: &[usize], p: Vec3) -> &'a Face {
        &self.body.faces[self.holding_of(list, p)]
    }
    /// The section in the plane through `p` with normal `n`. `near` is a center to start from, if there is one.
    fn station(&self, p: Vec3, n: Vec3, near: Option<Vec3>) -> Option<Station> {
        self.station_as(self.kind, p, n, near)
    }

    /// The same, for a radius other than the usual one.
    fn station_as(&self, kind: Kind, p: Vec3, n: Vec3, near: Option<Vec3>) -> Option<Station> {
        match kind {
            Kind::Fillet(r) => self.fillet_station(p, n, r, near),
            Kind::Chamfer(d) | Kind::Ramp(d) => self.chamfer_station(p, n, d, d),
            Kind::Bevel(left, right) => self.chamfer_station(p, n, left, right),
            Kind::Shaped(left, right, bulge, _) => self.shaped_station(p, n, left, right, bulge, near),
        }
    }

    fn fillet_station(&self, p: Vec3, n: Vec3, r: f64, near: Option<Vec3>) -> Option<Station> {
        let target = self.side * r;
        let (c, na, nb) = self.ball_between(p, n, r, near)?;
        let (pa, pb) = (c - na * target, c - nb * target);
        let (a, b) = ((pa - c).normalized(), (pb - c).normalized());
        let half = 0.5 * a.dot(b).clamp(-1.0, 1.0).acos();
        // Close to a half turn, the faces nearly face each other and there's no sensible arc.
        if half > 87f64.to_radians() || half < 1e-3 {
            return None;
        }
        let w = half.cos();
        let across = ((pa + pb) * 0.5 - c).normalized();
        let peak = c + across * (r / w);
        Some(Station { section: vec![Hom::of(pa, 1.0), Hom::of(peak, w), Hom::of(pb, 1.0)], mid: c + across * r, center: c })
    }

    /// A section tangent to both sides that isn't one circle's arc. It touches each where a ball of that side's radius does.
    fn shaped_station(&self, p: Vec3, n: Vec3, left: f64, right: f64, bulge: Bulge, near: Option<Vec3>) -> Option<Station> {
        let one = self.fillet_station(p, n, left, near)?;
        let other = if left == right { one.clone() } else { self.fillet_station(p, n, right, near)? };
        let (pa, pb, center) = (one.section[0].point(), other.section[2].point(), one.center);
        let (na, nb) = (out_normal(self.holding(&self.lefts, pa), pa), out_normal(self.holding(&self.rights, pb), pb));
        // Where the two tangents in this plane meet.
        let peak = pa + solve3(na, nb, n, 0.0, nb.dot(pb - pa), n.dot(pb - pa))?;
        let (ta, tb) = ((peak - pa).normalized(), (pb - peak).normalized());
        // Each has to go from its face's point on toward the edge, and turn less than half round there.
        let toward = |a: Vec3| (peak - a).dot(p - a) > 0.0;
        let half = 0.5 * ta.cross(tb).norm().atan2(ta.dot(tb));
        if !toward(pa) || !toward(pb) || !(1e-3..=87f64.to_radians()).contains(&half) {
            return None;
        }
        let w = match bulge {
            Bulge::Round => half.cos(),
            Bulge::Conic(rho) => rho / (1.0 - rho),
            Bulge::Curved(magnitude) => {
                let (at_a, at_b) = (self.holding(&self.lefts, pa), self.holding(&self.rights, pb));
                let section = curved_section((pa, na, bend_along(at_a, pa, ta, left)), (pb, nb, bend_along(at_b, pb, tb, right)), peak, magnitude);
                let mid = (section[0] + section[5] + (section[1] + section[4]) * 5.0 + (section[2] + section[3]) * 10.0) / 32.0;
                return Some(Station { section: section.map(|q| Hom::of(q, 1.0)).to_vec(), mid, center });
            }
        };
        let mid = (pa + pb + peak * (2.0 * w)) / (2.0 + 2.0 * w);
        Some(Station { section: vec![Hom::of(pa, 1.0), Hom::of(peak, w), Hom::of(pb, 1.0)], mid, center })
    }

    /// The centre of a ball of radius `r` touching both sides, in the plane through `p` with normal `n`.
    fn ball_center(&self, p: Vec3, n: Vec3, r: f64, near: Option<Vec3>) -> Option<Vec3> {
        self.ball_between(p, n, r, near).map(|b| b.0)
    }

    /// Whether both sides of a section are on the faces they're held to.
    fn touches(&self, st: &Station) -> bool {
        let (a, b) = (st.section[0].point(), st.section[st.section.len() - 1].point());
        [(&self.lefts, a), (&self.rights, b)].into_iter().all(|(list, q)| out_sdf(self.holding(list, q), q).abs() < 1e-9)
    }

    /// The same, with which way is out from the face it touches on either side.
    fn ball_between(&self, p: Vec3, n: Vec3, r: f64, near: Option<Vec3>) -> Option<(Vec3, Vec3, Vec3)> {
        let Some(walk) = &self.walk else { return self.ball_from(p, n, r, near) };
        walk.on.set(true);
        let found = self.ball_from(p, n, r, near);
        walk.on.set(false);
        found
    }

    fn ball_from(&self, p: Vec3, n: Vec3, r: f64, near: Option<Vec3>) -> Option<(Vec3, Vec3, Vec3)> {
        let target = self.side * r;
        let mut c = match near {
            Some(c) => c + n * n.dot(p - c),
            None => {
                let (na, nb) = (self.way_out(self.holding_of(&self.lefts, p), p), self.way_out(self.holding_of(&self.rights, p), p));
                p + solve3(na, nb, n, target, target, 0.0)?
            }
        };
        for _ in 0..24 {
            let (left, right) = (self.holding_of(&self.lefts, c), self.holding_of(&self.rights, c));
            let (fa, fb, fc) = (self.out(left, c) - target, self.out(right, c) - target, n.dot(c - p));
            if fa.abs().max(fb.abs()).max(fc.abs()) < 1e-11 {
                return Some((c, self.way_out(left, c), self.way_out(right, c)));
            }
            c -= solve3(self.way_out(left, c), self.way_out(right, c), n, fa, fb, fc)?;
            if !c.is_finite() || c.dist(p) > 8.0 * r + 8.0 * p.dist(near.unwrap_or(p)) {
                return None;
            }
        }
        None
    }

    /// Whether a section's two sides are on the faces that hold them, not out on those faces' surfaces carried on.
    fn touches_on_faces(&self, st: &Station) -> bool {
        let (a, b) = (st.section[0].point(), st.section[st.section.len() - 1].point());
        let on = |list: &[usize], q: Vec3| {
            let f = self.holding_of(list, q);
            self.index.locate_on_face(f, self.body.faces[f].surface.project(q), 1e-6) != FaceLoc::Outside
        };
        on(&self.lefts, a) && on(&self.rights, b)
    }

    /// Which way the centre of a ball touching both sides at `c` goes on: square to both faces' normals where it touches
    /// them, the way `along` points. Where they're nearly parallel, as where the faces become tangent, there's no telling.
    fn center_heading(&self, c: Vec3, along: Vec3) -> Option<Vec3> {
        let (a, b) = (out_normal(self.holding(&self.lefts, c), c), out_normal(self.holding(&self.rights, c), c));
        let d = a.cross(b);
        (d.norm() > 1e-6).then(|| if d.dot(along) < 0.0 { -d.normalized() } else { d.normalized() })
    }

    /// A ball of radius `r` in the plane through `p` with normal `n`, touching one side's faces as usual, and on the other
    /// side riding on an edge of its face, where that face ends before the ball can touch it: the ball touches the edge's
    /// curve. `riding` is 0 for the left side and 1 for the right. The section is the arc between the two points it touches.
    fn riding_station(&self, p: Vec3, n: Vec3, r: f64, riding: usize, edge: &Edge, near: Vec3) -> Option<(Station, f64)> {
        let target = self.side * r;
        let others = if riding == 0 { &self.rights } else { &self.lefts };
        let mut c = near + n * n.dot(p - near);
        let (mut t, _) = edge.curve.closest(c, edge.t0, edge.t1);
        let span = edge.t1 - edge.t0;
        let mut converged = false;
        for _ in 0..40 {
            let face = self.holding(others, c);
            let (q, dq) = (edge.curve.eval(t), edge.curve.derivative(t));
            let h = 1e-6 * span.max(1e-9);
            let ddq = (edge.curve.derivative(t + h) - edge.curve.derivative(t - h)) / (2.0 * h);
            let d = c - q;
            let f = [out_sdf(face, c) - target, n.dot(c - p), (d.norm2() - r * r) / 2.0, d.dot(dq)];
            if f.iter().all(|x| x.abs() < 1e-11) {
                converged = true;
                break;
            }
            // Rows: d f / d (c, t).
            let rows = [
                (out_normal(face, c), 0.0),
                (n, 0.0),
                (d, -d.dot(dq)),
                (dq, -dq.dot(dq) + d.dot(ddq)),
            ];
            let step = solve4(&rows, &f)?;
            c -= step.0;
            t -= step.1;
            if !c.is_finite() || c.dist(p) > 8.0 * r {
                return None;
            }
        }
        if !converged || t < edge.t0 - 1e-9 * span.max(1.0) || t > edge.t1 + 1e-9 * span.max(1.0) {
            return None;
        }
        let touch = c - out_normal(self.holding(others, c), c) * target;
        let on_edge = edge.curve.eval(t);
        let (pa, pb) = if riding == 0 { (on_edge, touch) } else { (touch, on_edge) };
        let (a, b) = ((pa - c).normalized(), (pb - c).normalized());
        let half = 0.5 * a.dot(b).clamp(-1.0, 1.0).acos();
        if half > 87f64.to_radians() || half < 1e-3 {
            return None;
        }
        let w = half.cos();
        let across = ((pa + pb) * 0.5 - c).normalized();
        Some((Station { section: vec![Hom::of(pa, 1.0), Hom::of(c + across * (r / w), w), Hom::of(pb, 1.0)], mid: c + across * r, center: c }, t))
    }

    fn chamfer_station(&self, p: Vec3, n: Vec3, left: f64, right: f64) -> Option<Station> {
        // At this distance from the edge in this plane, going into each face.
        let reach = |list: &[usize], into: Vec3, d: f64| -> Option<Vec3> {
            let mut q = p + into * d;
            for _ in 0..24 {
                let face = self.holding(list, q);
                let (f0, f1, f2) = (out_sdf(face, q), n.dot(q - p), ((q - p).norm2() - d * d) * 0.5);
                if f0.abs().max(f1.abs()).max(f2.abs()) < 1e-11 {
                    return Some(q);
                }
                q -= solve3(out_normal(face, q), n, q - p, f0, f1, f2)?;
            }
            None
        };
        let (na, nb) = (out_normal(self.holding(&self.lefts, p), p), out_normal(self.holding(&self.rights, p), p));
        // Left of travel seen from outside, and right of it.
        let pa = reach(&self.lefts, na.cross(n).normalized(), left)?;
        let pb = reach(&self.rights, n.cross(nb).normalized(), right)?;
        let mid = (pa + pb) * 0.5;
        Some(Station { section: vec![Hom::of(pa, 1.0), Hom::of(pb, 1.0)], mid, center: mid })
    }
}

/// Past which of a free-form surface's edges the foot of a point is, in the surface's own coordinates, as bits: none, or 1
/// and then one bit for each of the low and high ends in u and in v it's clamped to. Past an edge the surface carries on
/// along its tangents there, and past a corner as the corner's tangent plane, so its curvature jumps where this changes.
fn past_edges(patch: &Patch, local: Vec3) -> u8 {
    let foot = patch.foot(local);
    if !foot.boundary {
        return 0;
    }
    let ((u0, u1), (v0, v1)) = patch.domain();
    let at = |x: f64, y: f64, span: f64| u8::from((x - y).abs() <= 1e-9 * span.max(1e-300));
    1 | at(foot.u, u0, u1 - u0) << 1 | at(foot.u, u1, u1 - u0) << 2 | at(foot.v, v0, v1 - v0) << 3 | at(foot.v, v1, v1 - v0) << 4
}

/// Where along an element a blend's side crosses a knot line of a free-form face, or goes past one of its surface's edges,
/// since a surface can have a real kink there, which a fit should stop at instead of trying to bend through. As fractions
/// along the element.
fn knot_crossings(body: &Body, e: &Element, solver: &Solver, kind_at: &dyn Fn(f64) -> Kind, plane: &dyn Fn(f64) -> Plane) -> Vec<f64> {
    const SAMPLES: usize = 48;
    let mut out = Vec::new();
    // Each of the looks below goes over the same places, and finding a section is most of the work.
    let known: RefCell<HashMap<u64, Option<(Vec3, Vec3)>>> = RefCell::default();
    let contact = |s: f64| -> Option<(Vec3, Vec3)> {
        if let Some(found) = known.borrow().get(&s.to_bits()) {
            return *found;
        }
        let (p, n, near) = plane(s);
        let found = solver.station_as(kind_at(s), p, n, near).map(|st| (st.section[0].point(), st.section[st.section.len() - 1].point()));
        known.borrow_mut().insert(s.to_bits(), found);
        found
    };
    // Where a side goes from one face to the next away from the joint, as across a slanted seam, the surface it's fitted to
    // changes, and so does how it bends.
    for (which, list) in [(0usize, &solver.lefts), (1, &solver.rights)] {
        if list.len() < 2 {
            continue;
        }
        let on = |s: f64| -> Option<usize> {
            let (a, b) = contact(s)?;
            Some(solver.holding_of(list, if which == 0 { a } else { b }))
        };
        let mut before = on(0.0);
        for k in 1..=SAMPLES {
            let (lo, hi) = ((k - 1) as f64 / SAMPLES as f64, k as f64 / SAMPLES as f64);
            let here = on(hi);
            if let (Some(a), Some(b)) = (before, here) {
                if a != b {
                    let (mut x, mut y) = (lo, hi);
                    for _ in 0..30 {
                        let m = (x + y) / 2.0;
                        if on(m) == Some(a) {
                            x = m;
                        } else {
                            y = m;
                        }
                    }
                    let at = (x + y) / 2.0;
                    if at > 1e-6 && at < 1.0 - 1e-6 {
                        out.push(at);
                    }
                }
            }
            before = here;
        }
    }
    let (left, right) = (&body.faces[e.left], &body.faces[e.right]);
    for (which, face) in [(0usize, left), (1, right)] {
        let Surface::Free { frame, patch } = &face.surface else { continue };
        let knots = patch.interior_knots();
        let at = |s: f64| -> Option<[f64; 2]> {
            let (a, b) = contact(s)?;
            let foot = patch.foot(frame.to_local(if which == 0 { a } else { b }));
            Some([foot.u, foot.v])
        };
        // Past which of the surface's edges a side is, where it carries on along its tangents, and how that changes too.
        let past = |s: f64| -> Option<u8> {
            let (a, b) = contact(s)?;
            Some(past_edges(patch, frame.to_local(if which == 0 { a } else { b })))
        };
        let mut was = past(0.0);
        for k in 1..=SAMPLES {
            let (lo, hi) = ((k - 1) as f64 / SAMPLES as f64, k as f64 / SAMPLES as f64);
            let now = past(hi);
            if let (Some(a), Some(b)) = (was, now) {
                if a != b {
                    let (mut x, mut y) = (lo, hi);
                    for _ in 0..40 {
                        let m = (x + y) / 2.0;
                        if past(m) == Some(a) {
                            x = m;
                        } else {
                            y = m;
                        }
                    }
                    // A hair before it: right on the edge, how far a point is from the surface jumps a little, and a
                    // section there can't settle.
                    let at = x - 2e-7;
                    if at > 1e-6 && at < 1.0 - 1e-6 {
                        out.push(at);
                    }
                }
            }
            was = now;
        }
        let mut before = at(0.0);
        for k in 1..=SAMPLES {
            let (lo, hi) = ((k - 1) as f64 / SAMPLES as f64, k as f64 / SAMPLES as f64);
            let here = at(hi);
            if let (Some(a), Some(b)) = (before, here) {
                for (direction, list) in knots.iter().enumerate() {
                    for &knot in list.iter() {
                        if (a[direction] - knot) * (b[direction] - knot) >= 0.0 {
                            continue;
                        }
                        let (mut x, mut y) = (lo, hi);
                        let below = a[direction] < knot;
                        for _ in 0..30 {
                            let m = (x + y) / 2.0;
                            match at(m) {
                                Some(q) if (q[direction] < knot) == below => x = m,
                                _ => y = m,
                            }
                        }
                        out.push((x + y) / 2.0);
                    }
                }
            }
            before = here;
        }
    }
    out.sort_by(f64::total_cmp);
    out.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    out
}

/// Where a side of a blend jumps over a ridge in its face as it goes along: a chamfer along a slanted rim has one where its
/// wall turns from flat to round, since the wall's bend starts there all at once. A ball touches such a face on one side of
/// the ridge and then on the other, and never on it.
struct Jump {
    /// Where along the element, and which side: 0 for the left and 1 for the right.
    s: f64,
    which: usize,
    /// The knot the ridge is at, and whether it's one in v.
    knot: f64,
    in_v: bool,
    /// Whether the side comes from below the knot.
    rising: bool,
    /// Where the side is just before and just after, in the surface's own coordinates.
    from: (f64, f64),
    to: (f64, f64),
    /// How far either way it's evened out.
    room: f64,
}

/// Where the fit of a blend whose jumps are evened out starts afresh.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Afresh {
    /// Only where a side jumps, changes faces or goes past its surface.
    AtRidges,
    /// At each knot line a side goes over, as a fit does otherwise.
    AtKnots,
}

/// The jumps among an element's crossings, with room to even each out before the next place a fit starts afresh, and those places:
/// a knot line that a side just goes on over isn't one. A chamfer's face can have so many of them that starting afresh at each
/// takes more stations than there may be.
#[allow(clippy::too_many_arguments)]
fn jumps_at(body: &Body, e: &Element, solver: &Solver, kind_at: &dyn Fn(f64) -> Kind, plane: &dyn Fn(f64) -> Plane, crossings: &[f64], bounds: (f64, f64), widest: f64, afresh: Afresh) -> (Vec<Jump>, Vec<f64>) {
    let (mut jumps, mut stops) = (Vec::new(), Vec::new());
    let sides = [(e.left, &solver.lefts), (e.right, &solver.rights)];
    for &s in crossings {
        let hair = 1e-7;
        let contacts = |s: f64| -> Option<[Vec3; 2]> {
            let (p, n, near) = plane(s);
            let st = solver.station_as(kind_at(s), p, n, near)?;
            Some([st.section[0].point(), st.section[st.section.len() - 1].point()])
        };
        let (Some(before), Some(after)) = (contacts(s - hair), contacts(s + hair)) else {
            stops.push(s);
            continue;
        };
        // Going on evenly a side gets about as far as the edge does in the same stretch.
        let goes = e.point(body, s - hair).dist(e.point(body, s + hair));
        let mut stop = afresh == Afresh::AtKnots;
        for (which, (face, list)) in sides.into_iter().enumerate() {
            let (a, b) = (before[which], after[which]);
            if solver.holding_of(list, a) != solver.holding_of(list, b) {
                stop = true;
                continue;
            }
            let Surface::Free { frame, patch } = &body.faces[face].surface else { continue };
            let (from, to) = (patch.foot(frame.to_local(a)), patch.foot(frame.to_local(b)));
            stop |= from.boundary || to.boundary;
            if a.dist(b) <= 10.0 * goes {
                continue;
            }
            stop = true;
            if a.dist(b) > 0.1 * kind_at(s).size() {
                continue;
            }
            let (from, to) = ((from.u, from.v), (to.u, to.v));
            for (direction, knots) in patch.interior_knots().iter().enumerate() {
                let of = |q: (f64, f64)| if direction == 1 { q.1 } else { q.0 };
                if let Some(&knot) = knots.iter().find(|k| (of(from) - **k) * (of(to) - **k) < 0.0) {
                    jumps.push(Jump { s, which, knot, in_v: direction == 1, rising: of(from) < knot, from, to, room: 0.0 });
                }
            }
        }
        if stop {
            stops.push(s);
        }
    }
    for j in &mut jumps {
        j.room = stops.iter().copied().chain([bounds.0, bounds.1]).filter(|x| *x != j.s).map(|x| (x - j.s).abs() / 2.0).fold(widest, f64::min);
    }
    (jumps, stops)
}

impl Jump {
    /// A fillet's section by the jump, with its side slid along its face so that it gets to the ridge just where the jump is,
    /// from both ways. How far that is goes by the ridge's angle: the ball is still within a few millionths of touching it.
    fn evened(&self, body: &Body, face: usize, s: f64, st: Station) -> Option<Station> {
        let far = (s - self.s).abs() / self.room;
        let Surface::Free { frame, patch } = &body.faces[face].surface else { return Some(st) };
        if far >= 1.0 || st.section.len() != 3 {
            return Some(st);
        }
        let end = if self.which == 0 { 0 } else { 2 };
        let foot = patch.foot(frame.to_local(st.section[end].point()));
        let along = if self.in_v { foot.v } else { foot.u };
        let last = if (along < self.knot) == self.rising { self.from } else { self.to };
        let half = ((self.from.0 + self.to.0) / 2.0, (self.from.1 + self.to.1) / 2.0);
        let ridge = if self.in_v { (half.0, self.knot) } else { (self.knot, half.1) };
        let near = 1.0 - far;
        let share = near * near * near * (near * (6.0 * near - 15.0) + 10.0);
        let q = if far == 0.0 {
            ridge
        } else {
            (foot.u + (ridge.0 - last.0) * share, foot.v + (ridge.1 - last.1) * share)
        };
        let slid = frame.to_world(patch.eval(q.0, q.1));
        let other = st.section[2 - end].point();
        // Still the ball's own arc, so what's between the sides stays round right up to the ridge.
        let (a, b) = ((slid - st.center).normalized(), (other - st.center).normalized());
        let peak = slid + solve3(a, b, a.cross(b).normalized(), 0.0, b.dot(other - slid), 0.0)?;
        let w = (0.5 * a.dot(b).clamp(-1.0, 1.0).acos()).cos();
        let mut section = st.section;
        section[end] = Hom::of(slid, 1.0);
        section[1] = Hom::of(peak, w);
        let mid = (slid + other + peak * (2.0 * w)) / (2.0 + 2.0 * w);
        Some(Station { section, mid, center: st.center })
    }
}

/// The plane a station is found in, and a centre to start from where the plane alone doesn't say which ball.
type Plane = (Vec3, Vec3, Option<Vec3>);

/// Whether the planes square to an element fold over before they reach the ball's centre, so that one plane can cut the
/// centre's path twice, once back where it's been. Where an edge bends more tightly than the ball is from it, toward the
/// ball, as up where a second fillet runs onto the curve between two of a first one's that meet in a mitre, they do. Each
/// plane's normal turns as it moves on, and at the centre the plane goes back where that turn outruns how fast it moves.
/// Also the centre at the element's end, carried along from `near` at its start.
fn normal_planes_fold(body: &Body, e: &Element, solver: &Solver, r: f64, mut near: Option<Vec3>) -> (bool, Option<Vec3>) {
    const SAMPLES: usize = 32;
    let mut folds = false;
    for k in 0..=SAMPLES {
        let s = k as f64 / SAMPLES as f64;
        let (p, t) = (e.point(body, s), e.tangent(body, s));
        let Some(c) = solver.ball_center(p, t, r, near) else { continue };
        near = Some(c);
        let h = 1e-4;
        let (a, b) = ((s - h).max(0.0), (s + h).min(1.0));
        let (dt, dp) = ((e.tangent(body, b) - e.tangent(body, a)) / (b - a), (e.point(body, b) - e.point(body, a)) / (b - a));
        if dt.dot(c - p) > 0.8 * dp.dot(t) {
            folds = true;
        }
    }
    (folds, near)
}

/// The path of a ball's centre along an element, marched along it, for an element whose own normal planes fold: its
/// stations are found in planes square to this path instead, which never fold near it. By length along the path, each
/// centre and which way the path goes there.
struct Guide {
    at: Vec<f64>,
    centers: Vec<Vec3>,
    headings: Vec<Vec3>,
}

impl Guide {
    /// From the ball in the plane square to the element at its start, to the plane square to it at its end, or to the ball
    /// `end` where the element's faces become tangent and the blend narrows to nothing. Measured by how far the section's
    /// middle moves as well as the centre: a ball nearly the size of the fillets it runs between hardly moves its centre
    /// while its section sweeps right across them.
    fn march(body: &Body, e: &Element, solver: &Solver, r: f64, start: Vec3, end: Option<Vec3>) -> Option<Guide> {
        let (p1, t1) = (e.point(body, 1.0), e.tangent(body, 1.0));
        let first = solver.center_heading(start, e.tangent(body, 0.0)).unwrap_or(e.tangent(body, 0.0));
        let mut guide = Guide { at: vec![0.0], centers: vec![start], headings: vec![first] };
        let mut mid = solver.fillet_station(e.point(body, 0.0), e.tangent(body, 0.0), r, Some(start))?.mid;
        let most = r / 4.0;
        let mut h = r / 32.0;
        let shorter = |h: &mut f64| {
            *h /= 2.0;
            *h >= 1e-9 * r
        };
        for _ in 0..100_000 {
            let (c, d) = (guide.centers[guide.centers.len() - 1], guide.headings[guide.headings.len() - 1]);
            let push = |guide: &mut Guide, to: Vec3, heading: Vec3, moved: f64| {
                guide.at.push(guide.at[guide.at.len() - 1] + moved.max(to.dist(c)));
                guide.centers.push(to);
                guide.headings.push(heading);
            };
            match end {
                Some(z) if c.dist(z) <= 1.5 * h && mid.dist(body.vertices[e.end]) <= r / 8.0 => {
                    push(&mut guide, z, (z - c).normalized(), mid.dist(body.vertices[e.end]));
                    return Some(guide);
                }
                None if t1.dot(c + d * h - p1) >= 0.0 => {
                    let st = solver.fillet_station(p1, t1, r, Some(c))?;
                    if (st.center - c).dot(d) < 0.0 || st.center.dist(c) > 2.0 * h || st.mid.dist(mid) > r / 4.0 {
                        if !shorter(&mut h) {
                            return None;
                        }
                        continue;
                    }
                    let heading = solver.center_heading(st.center, d).unwrap_or(t1);
                    push(&mut guide, st.center, heading, st.mid.dist(mid));
                    return Some(guide);
                }
                _ => {}
            }
            let found = solver.fillet_station(c + d * h, d, r, Some(c)).filter(|st| solver.touches_on_faces(st));
            let Some(st) = found else {
                // Right by where the faces become tangent there's no telling the ball from its neighbours.
                if let Some(z) = end.filter(|z| c.dist(*z) <= 8.0 * h && mid.dist(body.vertices[e.end]) <= r / 4.0) {
                    push(&mut guide, z, (z - c).normalized(), mid.dist(body.vertices[e.end]));
                    return Some(guide);
                }
                if !shorter(&mut h) {
                    return None;
                }
                continue;
            };
            let next = st.center;
            let heading = solver.center_heading(next, d).unwrap_or_else(|| (next - c).normalized());
            let turn = heading.dot(d).clamp(-1.0, 1.0).acos();
            if (next - c).dot(d) < 0.5 * h || turn > 0.15 || st.mid.dist(mid) > r / 8.0 {
                if !shorter(&mut h) {
                    return None;
                }
                continue;
            }
            push(&mut guide, next, heading, st.mid.dist(mid));
            if turn < 0.03 && st.mid.dist(mid) < r / 32.0 {
                h = (h * 1.5).min(most);
            }
            mid = st.mid;
        }
        None
    }

    /// The same path, run the other way.
    fn reversed(mut self) -> Guide {
        let total = self.at[self.at.len() - 1];
        self.at = self.at.iter().rev().map(|a| total - a).collect();
        self.centers.reverse();
        self.headings = self.headings.iter().rev().map(|h| -*h).collect();
        self
    }

    /// The plane at `s` of the way along, by length along the path, and the centre there to start from.
    fn plane(&self, s: f64) -> Plane {
        let total = self.at[self.at.len() - 1];
        let x = s.clamp(0.0, 1.0) * total;
        let k = self.at.partition_point(|a| *a <= x).clamp(1, self.at.len() - 1);
        let (a, b) = (self.at[k - 1], self.at[k]);
        let w = if b > a { ((x - a) / (b - a)).clamp(0.0, 1.0) } else { 0.0 };
        let c = self.centers[k - 1] + (self.centers[k] - self.centers[k - 1]) * w;
        let n = (self.headings[k - 1] * (1.0 - w) + self.headings[k] * w).normalized();
        (c, n, Some(c))
    }
}

/// How far along an element each place on it is, by length. A traced edge counts by its samples, which can be a hair's
/// breadth apart in one place and half a radius in the next, so even steps of that count are nothing like even steps along
/// the edge. By where along the element, from 0 to 1, and the length up to there.
struct Lengths {
    at: Vec<(f64, f64)>,
}

impl Lengths {
    /// Along a guide, where along it already goes by length.
    fn new(body: &Body, e: &Element, guided: bool) -> Lengths {
        const PIECES: usize = 64;
        let edge = &body.edges[e.edge];
        let mut places: Vec<f64> = match &edge.curve {
            _ if guided => vec![0.0, 1.0],
            Curve::Sampled(_) => {
                let (first, last) = (edge.t0.ceil() as i64, edge.t1.floor() as i64);
                let along = |t: f64| (t - edge.t0) / (edge.t1 - edge.t0);
                let inner = (first..=last).map(|t| along(t as f64)).map(|s| if e.forward { s } else { 1.0 - s });
                inner.filter(|s| *s > 0.0 && *s < 1.0).chain([0.0, 1.0]).collect()
            }
            _ => (0..=PIECES).map(|k| k as f64 / PIECES as f64).collect(),
        };
        places.sort_by(f64::total_cmp);
        let mut at = Vec::with_capacity(places.len());
        let (mut length, mut before) = (0.0, e.point(body, 0.0));
        for s in places {
            let p = e.point(body, s);
            length += p.dist(before);
            before = p;
            at.push((s, length));
        }
        Lengths { at }
    }

    /// The length up to `s`.
    fn up_to(&self, s: f64) -> f64 {
        let k = self.at.partition_point(|x| x.0 <= s).clamp(1, self.at.len() - 1);
        let ((a, la), (b, lb)) = (self.at[k - 1], self.at[k]);
        la + (lb - la) * ((s - a) / (b - a)).clamp(0.0, 1.0)
    }

    fn between(&self, a: f64, b: f64) -> f64 {
        self.up_to(b) - self.up_to(a)
    }

    /// The place `share` of the way from `a` to `b`, by length.
    fn share(&self, a: f64, b: f64, share: f64) -> f64 {
        let (la, lb) = (self.up_to(a), self.up_to(b));
        let want = la + (lb - la) * share;
        let k = self.at.partition_point(|x| x.1 <= want).clamp(1, self.at.len() - 1);
        let ((s0, l0), (s1, l1)) = (self.at[k - 1], self.at[k]);
        let s = if l1 > l0 { s0 + (s1 - s0) * ((want - l0) / (l1 - l0)).clamp(0.0, 1.0) } else { s0 };
        // Where there's no length to speak of, by the count.
        if s > a && s < b { s } else { a + (b - a) * share }
    }
}

/// Puts a station halfway along each of these stretches between two others, and then along any left over three times as
/// long as the one beside it, as a cubic through stations at very uneven steps swings between them. Not across `stops`,
/// where a fit starts afresh. False if there was nothing to put in, as every stretch is too short already.
fn split_stretches(places: &mut Vec<f64>, stops: &[f64], lengths: &Lengths, stretches: &[(f64, f64)], shortest: f64) -> bool {
    const UNEVEN: f64 = 3.0;
    let before = places.len();
    for &(a, b) in stretches {
        if lengths.between(a, b) >= 2.0 * shortest {
            places.push(lengths.share(a, b, 0.5));
        }
    }
    places.sort_by(f64::total_cmp);
    places.dedup();
    loop {
        let steps: Vec<f64> = places.windows(2).map(|w| lengths.between(w[0], w[1])).collect();
        let stopped = |k: usize| stops.contains(&places[k]);
        let uneven: Vec<f64> = (0..steps.len())
            .filter(|&k| {
                let left = (k > 0 && !stopped(k)).then(|| steps[k - 1]);
                let right = (k + 1 < steps.len() && !stopped(k + 1)).then(|| steps[k + 1]);
                let beside = left.unwrap_or(f64::INFINITY).min(right.unwrap_or(f64::INFINITY));
                steps[k] >= 2.0 * shortest && steps[k] > UNEVEN * beside.max(shortest)
            })
            .map(|k| lengths.share(places[k], places[k + 1], 0.5))
            .collect();
        if uneven.is_empty() || places.len() > MAX_STATIONS {
            return places.len() > before;
        }
        places.extend(uneven);
        places.sort_by(f64::total_cmp);
    }
}

/// A patch through stations, with `params` along it. A fit only converges quickly where the faces are smooth, and a
/// face's curvature can jump where one element gives way to the next, or at an open end, where a surface may stop being
/// itself and carry on along its tangents. So each stretch between `breaks` is fitted on its own, sharing only the
/// section where they meet, and they join with a knot of full multiplicity.
fn patch_through(stations: &[Station], params: &[f64], breaks: &[usize]) -> Result<Patch> {
    threads_through(stations, params, breaks)?.patch()
}

/// The curves along a blend that its patch is made of, one through each control point of its sections. The first and the last are
/// its two sides, which is all that's looked at to see whether it fits.
struct Threads {
    knots: Vec<f64>,
    columns: Vec<Vec<Hom>>,
}

impl Threads {
    const DEGREE: usize = 3;

    /// Where one of them is: just where the patch's side is, for the first and the last.
    fn at(&self, which: usize, v: f64) -> Vec3 {
        let column = &self.columns[which];
        let span = find_knot_span(&self.knots, Self::DEGREE, v, column.len());
        let basis = basis_functions(&self.knots, Self::DEGREE, span, v);
        basis.iter().zip(&column[span - Self::DEGREE..]).fold(Hom::ZERO, |sum, (b, q)| Hom { a: sum.a + q.a * *b, w: sum.w + q.w * *b }).point()
    }

    fn patch(self) -> Result<Patch> {
        let across = self.columns.len();
        let mut knots_u = vec![0.0; across];
        knots_u.extend(vec![1.0; across]);
        let count = self.columns[0].len();
        let mut points = Vec::with_capacity(across * count);
        let mut weights = Vec::with_capacity(across * count);
        for q in self.columns.iter().flatten() {
            points.push(q.point());
            weights.push(q.w);
        }
        Patch::new((across - 1, Self::DEGREE), (knots_u, self.knots), (across, count), points, weights)
    }
}

fn threads_through(stations: &[Station], params: &[f64], breaks: &[usize]) -> Result<Threads> {
    const DEGREE: usize = Threads::DEGREE;
    let stuck = || Error::NearDegenerate("a blend's stations can't be interpolated".into());
    let across = stations[0].section.len();
    let mut knots_v: Vec<f64> = Vec::new();
    let mut columns: Vec<Vec<Hom>> = vec![Vec::new(); across];
    // Stretches of at least four stations, which a cubic needs.
    let mut stops = vec![0usize];
    for &b in breaks {
        if b >= stops[stops.len() - 1] + 3 && b + 3 < stations.len() {
            stops.push(b);
        }
    }
    stops.push(stations.len() - 1);
    for w in stops.windows(2) {
        let (a, b) = (w[0], w[1]);
        let (degree, knots) = interpolation_knots(&params[a..=b]);
        if degree != DEGREE {
            return Err(stuck());
        }
        let collocation = Collocation::new(&params[a..=b], degree, &knots).ok_or_else(stuck)?;
        for (i, column) in columns.iter_mut().enumerate() {
            let values: Vec<Hom> = stations[a..=b].iter().map(|s| s.section[i]).collect();
            let solved = collocation.solve(&values);
            let skip = usize::from(!column.is_empty());
            column.extend_from_slice(&solved[skip..]);
        }
        if knots_v.is_empty() {
            knots_v = knots;
        } else {
            // The last value already appears `degree + 1` times, and an inner knot takes `degree`.
            knots_v.pop();
            knots_v.extend_from_slice(&knots[DEGREE + 1..]);
        }
    }
    if columns.iter().flatten().any(|q| !(q.w > 1e-6)) {
        return Err(Error::NearDegenerate("a blend's weights went out of range between stations".into()));
    }
    Ok(Threads { knots: knots_v, columns })
}

/// Where a run of the chain on one side ends: a seam that the side's curve crosses there.
struct Crossing {
    v: f64,
    seam: usize,
    junction: usize,
}

/// What the chain's end has to be cut by.
struct End {
    vertex: usize,
    /// The edges along the left and right faces, and the face between them.
    left_edge: usize,
    right_edge: usize,
    third: usize,
    /// Where there are two faces across the end: the edge between them, and the second one, which is on the right. `third` is then
    /// the one on the left.
    second: Option<(usize, usize)>,
}

/// An end with two faces across it, where the edges there are this one and three more.
fn end_on_two(body: &Body, at_vertex: &[Vec<usize>], uses: &[Vec<(usize, usize, usize, bool)>], vertex: usize, e: &Element) -> Option<End> {
    let others: Vec<usize> = at_vertex[vertex].iter().copied().filter(|&g| g != e.edge).collect();
    if others.len() != 3 || e.left == e.right || others.iter().any(|&g| uses[g].len() != 2 || body.edges[g].v0 == body.edges[g].v1) {
        return None;
    }
    // The edge here with this face and another than the one it's come from, and that other face.
    let next = |face: usize, from: usize| -> Option<(usize, usize)> {
        let mut found = others.iter().copied().filter(|&g| g != from).filter_map(|g| match (uses[g][0].0, uses[g][1].0) {
            (a, b) if a == face && b != face => Some((g, b)),
            (a, b) if b == face && a != face => Some((g, a)),
            _ => None,
        });
        found.next().filter(|_| found.next().is_none())
    };
    let (left_edge, third) = next(e.left, usize::MAX)?;
    let (middle, second) = next(third, left_edge)?;
    let (right_edge, last) = next(second, middle)?;
    (last == e.right && ![e.left, e.right].contains(&third) && ![e.left, e.right].contains(&second)).then_some(End { vertex, left_edge, right_edge, third, second: Some((middle, second)) })
}

fn end_at(body: &Body, at_vertex: &[Vec<usize>], uses: &[Vec<(usize, usize, usize, bool)>], vertex: usize, e: &Element) -> Result<End> {
    let others: Vec<usize> = at_vertex[vertex].iter().copied().filter(|&g| g != e.edge).collect();
    let [x, y] = others.as_slice() else {
        return Err(Error::Unsupported(format!(
            "a blended edge ending where {} edges meet needs a corner blend, which isn't available on these edges yet",
            others.len() + 1
        ))
        .at(body.vertices[vertex]));
    };
    let touches = |g: usize, f: usize| uses[g].iter().any(|u| u.0 == f);
    let (left_edge, right_edge) = if touches(*x, e.left) && touches(*y, e.right) {
        (*x, *y)
    } else if touches(*y, e.left) && touches(*x, e.right) {
        (*y, *x)
    } else {
        return Err(Error::Unsupported("a blended edge's end doesn't have one edge on each side, so it needs a corner blend".into()).at(body.vertices[vertex]));
    };
    let third = uses[left_edge].iter().map(|u| u.0).find(|&f| f != e.left).ok_or_else(|| Error::Internal("an edge with one face".into()))?;
    if !touches(right_edge, third) {
        return Err(Error::Unsupported("a blended edge's end has more than one face beyond it, so it needs a corner blend".into()).at(body.vertices[vertex]));
    }
    Ok(End { vertex, left_edge, right_edge, third, second: None })
}

fn too_big(kind: Kind) -> String {
    match kind {
        Kind::Fillet(r) => format!("a fillet of radius {r} doesn't fit on this edge"),
        Kind::Chamfer(d) | Kind::Ramp(d) => format!("a chamfer of {d} doesn't fit on this edge"),
        Kind::Bevel(a, b) => format!("a chamfer of {a} by {b} doesn't fit on this edge"),
        Kind::Shaped(a, b, Bulge::Curved(_), _) if a == b => format!("a curvature-continuous fillet of radius {a} doesn't fit on this edge"),
        Kind::Shaped(a, b, Bulge::Round, _) if a == b => format!("a fillet of radius {a} doesn't fit on this edge"),
        Kind::Shaped(a, b, ..) if a == b => format!("a conic fillet of radius {a} doesn't fit on this edge"),
        Kind::Shaped(a, b, ..) => format!("a fillet of radii {a} and {b} doesn't fit on this edge"),
    }
}

/// Moves one end of an edge to a new vertex at the point on it closest to `p`.
fn trim_edge(body: &mut Body, original: &Body, edge: usize, at: usize, new_vertex: usize, p: Vec3) -> Result<()> {
    // As the edge is now, which an earlier end may already have moved.
    let o = body.edges[edge].clone();
    let at_start = if o.v0 == at {
        true
    } else if o.v1 == at {
        false
    } else {
        return Err(Error::Internal("trimming an edge at a vertex it doesn't have".into()));
    };
    let (mut t, off) = o.curve.closest(p, o.t0, o.t1);
    if off > 4e-7 {
        // Past the end: where the curve carries on as itself, as a line, circle or ellipse does, the edge can be made longer
        // to reach it, as at a reflex corner, where the face across the end grows to take the blend's end.
        let reach = 4.0 * off + o.curve.eval(o.t0).dist(o.curve.eval(o.t1));
        let longer = match o.curve {
            Curve::Line { .. } => Some(if at_start { (o.t0 - reach, o.t0) } else { (o.t1, o.t1 + reach) }),
            Curve::Circle { radius, .. } => {
                let room = (TAU - (o.t1 - o.t0)) / 2.0;
                let more = (reach / radius).min(room);
                (room > 1e-6).then_some(if at_start { (o.t0 - more, o.t0) } else { (o.t1, o.t1 + more) })
            }
            Curve::Ellipse { major, .. } => {
                let room = (TAU - (o.t1 - o.t0)) / 2.0;
                let more = (reach / major).min(room);
                (room > 1e-6).then_some(if at_start { (o.t0 - more, o.t0) } else { (o.t1, o.t1 + more) })
            }
            _ => None,
        };
        let found = longer.map(|(a, b)| o.curve.closest(p, a, b)).filter(|(_, d)| *d <= 4e-7);
        match found {
            Some((x, _)) => t = x,
            // Any other curve: where its two faces carry on meeting, traced on to the point, the whole edge made one
            // traced curve.
            None => {
                let curve = traced_on(original, edge, &o, at_start, p).ok_or_else(|| {
                    Error::InvalidInput(format!("a blend's side ends {off:.1e} past where a neighbouring edge does, which would take reshaping the neighbours")).at(original.vertices[at])
                })?;
                let (t0, t1) = match &curve {
                    Curve::Sampled(c) => (0.0, (c.points.len() - 1) as f64),
                    _ => return Err(Error::Internal("a traced edge isn't sampled".into())),
                };
                let e = &mut body.edges[edge];
                e.curve = curve;
                e.t0 = t0;
                e.t1 = t1;
                if at_start {
                    e.v0 = new_vertex;
                } else {
                    e.v1 = new_vertex;
                }
                return Ok(());
            }
        }
    }
    let e = &mut body.edges[edge];
    if at_start {
        e.t0 = t;
        e.v0 = new_vertex;
    } else {
        e.t1 = t;
        e.v1 = new_vertex;
    }
    if !(e.t1 > e.t0) {
        return Err(Error::InvalidInput("a blend of this size uses up the whole of a neighbouring edge".into()).at(original.vertices[at]));
    }
    Ok(())
}

/// An edge carried on past one end to `p`, along where its two faces meet: its own points as it is, then points traced on
/// both surfaces out to `p`, as one traced curve. None if the surfaces don't carry on meeting there, near the straight way
/// to it.
fn traced_on(original: &Body, edge: usize, e: &Edge, at_start: bool, p: Vec3) -> Option<Curve> {
    let faces: Vec<usize> = (0..original.faces.len()).filter(|&f| original.faces[f].loops.iter().flatten().any(|c| c.edge == edge)).collect();
    let [fa, fb] = faces.as_slice() else { return None };
    let (sa, sb) = (&original.faces[*fa].surface, &original.faces[*fb].surface);
    let end = e.curve.eval(if at_start { e.t0 } else { e.t1 });
    let gap = end.dist(p);
    // Out from the end, a point at a time in planes across the way, each from the last.
    const STEPS: usize = 16;
    let d = (p - end) / gap;
    let mut out = Vec::with_capacity(STEPS);
    let mut x = end;
    for k in 1..STEPS {
        let g = end + (p - end) * (k as f64 / STEPS as f64);
        x += (p - end) / STEPS as f64;
        let mut done = false;
        for _ in 0..40 {
            let (fa, fb, fd) = (sa.sdf(x), sb.sdf(x), d.dot(x - g));
            if fa.abs().max(fb.abs()).max(fd.abs()) < 1e-12 {
                done = true;
                break;
            }
            x -= solve3(sa.normal(x), sb.normal(x), d, fa, fb, fd)?;
        }
        // It mustn't wander off: a curve that bends right round isn't the one meant.
        if !done || x.dist(g) > gap {
            return None;
        }
        out.push(x);
    }
    if !(sa.sdf(p).abs() < 1e-6 && sb.sdf(p).abs() < 1e-6) {
        return None;
    }
    out.push(p);
    // Its own points, from the far end to this one.
    let along: Vec<Vec3> = match &e.curve {
        Curve::Sampled(c) => {
            let mut list = vec![e.curve.eval(e.t0)];
            list.extend(c.points.iter().enumerate().filter(|(i, _)| (*i as f64) > e.t0 + 1e-9 && (*i as f64) < e.t1 - 1e-9).map(|(_, q)| *q));
            list.push(e.curve.eval(e.t1));
            list
        }
        _ => (0..=32).map(|k| e.curve.eval(e.t0 + (e.t1 - e.t0) * k as f64 / 32.0)).collect(),
    };
    let points: Vec<Vec3> = if at_start {
        out.iter().rev().copied().chain(along).collect()
    } else {
        along.into_iter().chain(out).collect()
    };
    sampled_from_points(points, sa, sb).ok()
}

/// Has a closed chain start where the two places its patches join, in its first element and the one halfway through them, are
/// on elements as long as can be. On a short one that bends, a fit that ends there can swing so far that it folds over.
/// `choice` is 0 for the best such place, 1 for leaving it as it is, 2 for the next best, and so on.
fn join_on_long_ones(body: &Body, chain: &mut Chain, choice: usize) {
    let n = chain.elements.len();
    let lengths = chain_lengths(body, chain);
    let shorter = |k: usize| lengths[k].min(lengths[(k + n / 2) % n]);
    let mut places: Vec<usize> = (0..n).collect();
    places.sort_by(|a, b| shorter(*b).total_cmp(&shorter(*a)));
    if choice != 1 {
        chain.elements.rotate_left(places[choice.saturating_sub(1) % n]);
    }
}

/// The edges of a chain along one of its faces, where that's in several places only those of the place nearest `p`.
fn stretch_beside(body: &Body, chain: &Chain, on: &dyn Fn(&Element) -> bool, p: Vec3) -> Vec<usize> {
    let els = &chain.elements;
    let mut stretches: Vec<Vec<usize>> = Vec::new();
    for (i, e) in els.iter().enumerate().filter(|(_, e)| on(e)) {
        match stretches.last_mut() {
            Some(list) if i > 0 && on(&els[i - 1]) => list.push(e.edge),
            _ => stretches.push(vec![e.edge]),
        }
    }
    // Round a closed chain, the last can go on in the first.
    if chain.closed && stretches.len() > 1 && on(&els[0]) && on(&els[els.len() - 1]) {
        let last = stretches.pop().unwrap_or_default();
        stretches[0].extend(last);
    }
    let off = |list: &[usize]| list.iter().map(|&e| body.edges[e].curve.closest(p, body.edges[e].t0, body.edges[e].t1).1).fold(f64::INFINITY, f64::min);
    stretches.into_iter().min_by(|a, b| off(a).total_cmp(&off(b))).unwrap_or_default()
}

/// What a chain is refused with that needs `blend_touching_twice`.
pub(crate) const TWICE: &str = "a blended chain that touches one face in separate places isn't available yet";

/// Puts `pieces` in a face's loop in place of the coedges of `gone`, which have to run consecutively in it.
fn replace_in_loop(face: &mut Face, gone: &[usize], pieces: &[Coedge]) -> Result<()> {
    for lp in &mut face.loops {
        if !lp.iter().any(|c| gone.contains(&c.edge)) {
            continue;
        }
        let n = lp.len();
        // Start just after a coedge that stays, if there is one.
        let start = (0..n).find(|&i| !gone.contains(&lp[i].edge) && gone.contains(&lp[(i + 1) % n].edge)).map_or(0, |i| (i + 1) % n);
        let rest: Vec<Coedge> = (0..n).map(|k| lp[(start + k) % n]).skip_while(|c| gone.contains(&c.edge)).collect();
        if rest.iter().any(|c| gone.contains(&c.edge)) {
            return Err(Error::Unsupported(TWICE.into()));
        }
        let mut out = pieces.to_vec();
        out.extend(rest);
        *lp = out;
        return Ok(());
    }
    Err(Error::Internal("a blended edge isn't in the face beside it".into()))
}

/// How far round a closed chain places along it are measured from: the point on it nearest `start`, or its lowest by x, then
/// y, then z, the way the chain runs.
fn round_from(body: &Body, chain: &Chain, lengths: &[f64], start: Option<Vec3>) -> f64 {
    let samples = 64;
    let mut origin = (f64::INFINITY, 0.0);
    let mut lowest: Option<(Vec3, f64)> = None;
    let mut before = 0.0;
    for (e, l) in chain.elements.iter().zip(lengths) {
        for k in 0..samples {
            let s = k as f64 / samples as f64;
            let p = e.point(body, s);
            let pos = before + s * l;
            if let Some(want) = start {
                if p.dist(want) < origin.0 {
                    origin = (p.dist(want), pos);
                }
            } else if lowest.is_none_or(|(q, _)| [p.x, p.y, p.z] < [q.x, q.y, q.z]) {
                lowest = Some((p, pos));
            }
        }
        before += l;
    }
    lowest.map_or(origin.1, |(_, pos)| pos)
}

/// Whether places along an open chain are measured from its far end: that's the one nearest `start`, or without one, the one
/// with the lowest x, then y, then z.
fn measured_backwards(body: &Body, chain: &Chain, start: Option<Vec3>) -> bool {
    let els = &chain.elements;
    let (a, z) = (els[0].point(body, 0.0), els[els.len() - 1].point(body, 1.0));
    match start {
        Some(p) => z.dist(p) < a.dist(p),
        None => {
            let key = |q: Vec3| [q.x, q.y, q.z];
            let (ka, kz) = (key(a), key(z));
            let first = ka.iter().zip(&kz).find(|(x, y)| (**x - **y).abs() > 1e-9);
            first.is_some_and(|(x, y)| y < x)
        }
    }
}

/// The stretches of the chains these edges are in that lie between two places along each, given the chain's length: each edge
/// with where along it, as its own fractions, the stretch goes from and to, in order along the chain.
pub(crate) fn stretches(body: &Body, edges: &[usize], start: Option<Vec3>, between: &dyn Fn(f64) -> Result<(f64, f64)>) -> Result<Vec<(usize, f64, f64)>> {
    let uses = body.edge_uses();
    let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for (i, e) in body.edges.iter().enumerate() {
        at_vertex[e.v0].push(i);
        at_vertex[e.v1].push(i);
    }
    let mut out = Vec::new();
    for chain in chains_of(body, edges, &uses, &at_vertex)? {
        let mut lengths = chain_lengths(body, &chain);
        for (l, e) in lengths.iter_mut().zip(&chain.elements) {
            let edge = &body.edges[e.edge];
            if let Curve::Circle { radius, .. } = &edge.curve {
                *l = radius * (edge.t1 - edge.t0);
            }
        }
        let total: f64 = lengths.iter().sum();
        let (from, to) = between(total).map_err(|e| e.at(chain.middle(body)))?;
        // As lengths along the chain the way it runs: one piece, or two where it goes over a closed one's own start.
        let pieces: Vec<(f64, f64)> = if chain.closed {
            let a = (round_from(body, &chain, &lengths, start) + from).rem_euclid(total);
            let b = a + (to - from);
            if b > total { vec![(a, total), (0.0, b - total)] } else { vec![(a, b)] }
        } else if measured_backwards(body, &chain, start) {
            vec![(total - to, total - from)]
        } else {
            vec![(from, to)]
        };
        for (a, b) in pieces {
            let mut before = 0.0;
            for (e, l) in chain.elements.iter().zip(&lengths) {
                let (x, y) = (((a - before) / l).max(0.0), ((b - before) / l).min(1.0));
                before += l;
                // Less than a place can be told to is nothing, and next to an end is the end.
                let (x, y) = (if x * l < TOL { 0.0 } else { x }, if (1.0 - y) * l < TOL { 1.0 } else { y });
                if (y - x) * l > TOL {
                    out.push(if e.forward { (e.edge, x, y) } else { (e.edge, 1.0 - y, 1.0 - x) });
                }
            }
        }
    }
    Ok(out)
}

/// How a fillet's radius goes along a chain of edges, where it isn't the same all along.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Varying {
    /// By how far along the chain, from 0 to 1, in straight lines between these, measured from the end nearest `start`, or
    /// without one, from the end with the lowest x, then y, then z.
    Along { stations: Vec<(f64, f64)>, start: Option<Vec3> },
    /// By edge. Edges in the chain with none take it smoothly from the radius before them to the one after.
    ByEdge(Vec<(usize, f64)>),
    /// By edge, each in straight lines between radii at fractions along it, from its start to its end as the edge runs.
    /// Edges in the chain with none take it smoothly from the radius before them to the one after, as with `ByEdge`, and one
    /// that goes from a radius to nothing starts level.
    Spans(Vec<(usize, Vec<(f64, f64)>)>),
    /// By edge, for every edge of the chains: a table of radii from its start to its end.
    Tables(Vec<(usize, Table)>),
}

/// Each edge's part of a radius that varies along the chains it's in, worked out on the chains as picked, before they're
/// split at creases, so that a radius measured along a chain stays measured along the whole of it.
type Laws = std::collections::HashMap<usize, (Span, Vec<f64>)>;

fn chain_lengths(body: &Body, chain: &Chain) -> Vec<f64> {
    chain.elements.iter().map(|e| (0..8).map(|k| e.point(body, k as f64 / 8.0).dist(e.point(body, (k + 1) as f64 / 8.0))).sum::<f64>()).collect()
}

fn laws_of(body: &Body, chains: &[Chain], varying: &Varying) -> Result<Laws> {
    let mut out = Laws::default();
    for chain in chains {
        let law = Law::new(varying, chain, body, &chain_lengths(body, chain)).map_err(|e| e.at(chain.middle(body)))?;
        for (i, e) in chain.elements.iter().enumerate() {
            out.insert(e.edge, (law.spans[i].clone(), law.kinks[i].clone()));
        }
    }
    Ok(out)
}

/// A chain with the elements where the radius is nothing all along taken out, in the pieces either side.
fn without_nothing(chain: Chain, laws: &Laws) -> Vec<Chain> {
    let nothing = |e: &Element| match laws.get(&e.edge) {
        Some((Span::Lines(points), _)) => points.iter().all(|p| p.1 <= 0.0),
        Some((Span::Table(_), _)) => false,
        Some((Span::Smooth { from, to, .. } | Span::Fading { from, to }, _)) => *from <= 0.0 && *to <= 0.0,
        None => false,
    };
    if !chain.elements.iter().any(nothing) {
        return vec![chain];
    }
    let mut order = chain.elements.clone();
    if chain.closed {
        let k = order.iter().position(nothing).unwrap_or(0);
        order.rotate_left(k);
    }
    let mut out = Vec::new();
    let mut piece: Vec<Element> = Vec::new();
    for e in order {
        if nothing(&e) {
            if !piece.is_empty() {
                out.push(Chain { elements: std::mem::take(&mut piece), closed: false });
            }
        } else {
            piece.push(e);
        }
    }
    if !piece.is_empty() {
        out.push(Chain { elements: piece, closed: false });
    }
    out
}

fn law_for(chain: &Chain, laws: &Laws) -> Result<Law> {
    let mut spans = Vec::with_capacity(chain.elements.len());
    let mut kinks = Vec::with_capacity(chain.elements.len());
    for e in &chain.elements {
        let (span, kink) = laws.get(&e.edge).ok_or_else(|| Error::Internal("an edge of a chain has no radius worked out".into()))?;
        spans.push(span.clone());
        kinks.push(kink.clone());
    }
    Ok(Law { spans, kinks })
}

/// A radius by how far along the chains of `edges`, as each edge's own radius from its start to its end as it runs, for
/// running on smoothly into edges with radii of their own.
pub(crate) fn along_spans(body: &Body, edges: &[usize], stations: &[(f64, f64)], start: Option<Vec3>) -> Result<Vec<(usize, Vec<(f64, f64)>)>> {
    let uses = body.edge_uses();
    let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for (i, e) in body.edges.iter().enumerate() {
        at_vertex[e.v0].push(i);
        at_vertex[e.v1].push(i);
    }
    let varying = Varying::Along { stations: stations.to_vec(), start };
    // Chains carry on along smooth edges whether they're picked or not; this radius is along these edges' own runs.
    let mut runs: Vec<Chain> = Vec::new();
    for chain in chains_of(body, edges, &uses, &at_vertex)? {
        let mine = |e: &Element| edges.contains(&e.edge);
        if chain.elements.iter().all(mine) {
            runs.push(chain);
            continue;
        }
        let mut order = chain.elements.clone();
        if chain.closed {
            let k = order.iter().position(|e| !mine(e)).unwrap_or(0);
            order.rotate_left(k);
        }
        let mut piece: Vec<Element> = Vec::new();
        for e in order {
            if mine(&e) {
                piece.push(e);
            } else if !piece.is_empty() {
                runs.push(Chain { elements: std::mem::take(&mut piece), closed: false });
            }
        }
        if !piece.is_empty() {
            runs.push(Chain { elements: piece, closed: false });
        }
    }
    let mut out = Vec::new();
    for chain in runs {
        let law = Law::new(&varying, &chain, body, &chain_lengths(body, &chain))?;
        for (i, e) in chain.elements.iter().enumerate() {
            let Span::Lines(points) = &law.spans[i] else {
                return Err(Error::Internal("a radius along a chain came out smooth".into()));
            };
            let list: Vec<(f64, f64)> = if e.forward { points.clone() } else { points.iter().rev().map(|(f, r)| (1.0 - f, *r)).collect() };
            out.push((e.edge, list));
        }
    }
    Ok(out)
}

/// A radius worked out for each element of one chain.
#[derive(Clone)]
struct Law {
    /// For each element, its radius at each end, and whether it goes between them smoothly or in a straight line.
    spans: Vec<Span>,
    /// For each element, where along it the radius changes direction, as a fit has to stop there.
    kinks: Vec<Vec<f64>>,
}

#[derive(Clone)]
enum Span {
    /// In straight lines between these fractions along the element.
    Lines(Vec<(f64, f64)>),
    /// From one radius to another, level at both ends, between these fractions of the stretch it's in.
    Smooth { from: f64, to: f64, start: f64, end: f64 },
    /// From a radius to nothing, or the other way, one of these being that. It's level where there's a radius, so it carries
    /// on smoothly from there, and comes to nothing in a point. Level there as well, it would be a cusp, so thin for so long
    /// that nothing could tell its two sides apart.
    Fading { from: f64, to: f64 },
    /// By a table of them along the element.
    Table(Table),
}

/// A radius along an edge, from its start at 0 to its end at 1: in each piece, by where it ends, the polynomial through values
/// at even steps. An edge's parameter can change its pace at the places it was traced through, so those are where pieces meet.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Table(Vec<(f64, [f64; Table::NODES])>);

impl Table {
    const NODES: usize = 7;

    fn at(&self, s: f64) -> f64 {
        let k = self.0.partition_point(|piece| piece.0 < s).min(self.0.len() - 1);
        let from = if k == 0 { 0.0 } else { self.0[k - 1].0 };
        let (to, values) = &self.0[k];
        let x = ((s - from) / (to - from)).clamp(0.0, 1.0) * (Table::NODES - 1) as f64;
        // Lagrange's form.
        (0..Table::NODES).map(|i| (0..Table::NODES).filter(|j| *j != i).fold(values[i], |w, j| w * (x - j as f64) / (i as f64 - j as f64))).sum()
    }

    fn reversed(&self) -> Table {
        let starts = std::iter::once(0.0).chain(self.0.iter().map(|p| p.0));
        let mut out: Vec<(f64, [f64; Table::NODES])> = starts.zip(&self.0).map(|(from, (_, values))| { let mut v = *values; v.reverse(); (1.0 - from, v) }).collect();
        out.reverse();
        Table(out)
    }

    fn largest(&self) -> f64 {
        self.0.iter().flat_map(|p| p.1).fold(0.0, f64::max)
    }

    /// The one radius it is, if it's the same all along.
    pub(crate) fn level(&self) -> Option<f64> {
        let r = self.0[0].1[Table::NODES / 2];
        self.0.iter().flat_map(|p| p.1).all(|x| (x - r).abs() <= 1e-9 * r).then_some(r)
    }
}

/// Where along an edge, as fractions, its parameter can change its pace: at least every sixteenth, and at its end.
fn paces(e: &Edge) -> Vec<f64> {
    let span = e.t1 - e.t0;
    let own: Vec<f64> = match &e.curve {
        Curve::Sampled(_) => (e.t0.ceil() as i64..=e.t1.floor() as i64).map(|t| t as f64).collect(),
        Curve::Spline(s) => s.knots().to_vec(),
        _ => Vec::new(),
    };
    let mut out: Vec<f64> = own.iter().map(|t| (t - e.t0) / span).chain((1..16).map(|k| k as f64 / 16.0)).filter(|s| *s > 1e-6 && *s < 1.0 - 1e-6).collect();
    out.sort_by(f64::total_cmp);
    out.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    out.push(1.0);
    out
}

/// How far a table may be from the radius it stands for between its values, as a share of it.
const TABLE: f64 = 1e-7;

/// For each of the edges, and what carries on smoothly from it, the radius that makes a fillet `width` wide from rim to rim,
/// measured straight across: as a table of it from the edge's start to its end.
pub(crate) fn radii_for_width(body: &Body, edges: &[usize], width: f64) -> Result<Vec<(usize, Table)>> {
    let uses = body.edge_uses();
    let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for (i, e) in body.edges.iter().enumerate() {
        at_vertex[e.v0].push(i);
        at_vertex[e.v1].push(i);
    }
    let index = Index::new(body);
    let mut out: Vec<(usize, Table)> = Vec::new();
    for chain in chains_of(body, edges, &uses, &at_vertex)? {
        let side = side_of(body, &chain).map_err(|e| e.at(chain.middle(body)))?;
        let mut ends: Vec<(f64, f64)> = Vec::with_capacity(chain.elements.len());
        for e in &chain.elements {
            let place = |s: f64| e.point(body, s);
            let at = |s: f64| -> Result<f64> {
                let (p, n) = (e.point(body, s), e.tangent(body, s));
                let turn = {
                    let (a, b) = (out_normal(&body.faces[e.left], p), out_normal(&body.faces[e.right], p));
                    a.cross(b).norm().atan2(a.dot(b))
                };
                if turn < 1e-3 {
                    return Err(Error::InvalidInput(format!("a fillet {width} wide can't be made where its two faces are nearly in line with each other: its radius would grow without end")).at(p));
                }
                // Between flat faces that's it. Between others it's close, and the way from there is by how the width grows.
                let mut r = width / (2.0 * (turn / 2.0).sin());
                let across = |r: f64| -> Option<f64> {
                    let solver = Solver { lefts: vec![e.left], rights: vec![e.right], kind: Kind::Fillet(r), side, body, index: &index, walk: None };
                    let st = solver.station(p, n, None)?;
                    Some(st.section[0].point().dist(st.section[2].point()))
                };
                let misfit = || Error::InvalidInput(format!("a fillet {width} wide doesn't fit on this edge")).at(p);
                let mut off = across(r).ok_or_else(misfit)? - width;
                let mut before: Option<(f64, f64)> = None;
                for _ in 0..40 {
                    if off.abs() <= 1e-12 * width.max(1.0) {
                        break;
                    }
                    let slope = match before {
                        Some((q, was)) if (r - q).abs() > 1e-13 * r && ((off - was) / (r - q)).abs() > 1e-6 => (off - was) / (r - q),
                        _ => width / r,
                    };
                    let next = (r - off / slope).clamp(r / 3.0, r * 3.0);
                    before = Some((r, off));
                    if (next - r).abs() <= 1e-15 * r {
                        break;
                    }
                    r = next;
                    off = across(r).ok_or_else(misfit)? - width;
                }
                if off.abs() > 1e-10 * width.max(1.0) {
                    return Err(misfit());
                }
                Ok(r)
            };
            // The edge's own fractions, whichever way the chain runs along it.
            let along = |s: f64| at(if e.forward { s } else { 1.0 - s });
            let mut table = Table(Vec::new());
            let mut from = 0.0;
            for to in paces(&body.edges[e.edge]) {
                let mut values = [0.0; Table::NODES];
                for (k, v) in values.iter_mut().enumerate() {
                    *v = along(from + (to - from) * k as f64 / (Table::NODES - 1) as f64)?;
                }
                table.0.push((to, values));
                from = to;
            }
            if table.level().is_none() {
                let mut from = 0.0;
                for (to, _) in &table.0 {
                    let s = from + (to - from) * 0.083;
                    let r = along(s)?;
                    if (table.at(s) - r).abs() > TABLE * r {
                        return Err(Error::Unsupported(format!("a fillet {width} wide along an edge where its radius has to change this suddenly isn't available yet")).at(place(if e.forward { s } else { 1.0 - s })));
                    }
                    from = *to;
                }
            }
            let (a, z) = (table.at(0.0), table.at(1.0));
            ends.push(if e.forward { (a, z) } else { (z, a) });
            out.push((e.edge, table));
        }
        // Where one edge goes on smoothly in the next, a face can start to bend, and the radius would have to jump.
        let n = ends.len();
        for k in 0..if chain.closed { n } else { n - 1 } {
            let (a, b) = (ends[k].1, ends[(k + 1) % n].0);
            if (a - b).abs() > 1e-7 * a {
                return Err(Error::Unsupported(format!("a fillet {width} wide would need its radius to jump from {a:.4} to {b:.4}, as a face beside its edge starts to bend there. Give it a radius")).at(chain.elements[k].point(body, 1.0)));
            }
        }
    }
    Ok(out)
}

impl Law {
    fn new(varying: &Varying, chain: &Chain, body: &Body, lengths: &[f64]) -> Result<Law> {
        let els = &chain.elements;
        let total: f64 = lengths.iter().sum();
        let mut before = Vec::with_capacity(els.len());
        let mut sum = 0.0;
        for l in lengths {
            before.push(sum);
            sum += l;
        }
        match varying {
            Varying::Along { stations, start } if chain.closed => {
                // Round a closed chain it goes on round from the last station back to the first, so there's no break.
                let origin = round_from(body, chain, lengths, *start);
                let (first, last) = (stations[0], stations[stations.len() - 1]);
                if first.0 <= 1e-12 && last.0 >= 1.0 - 1e-12 && (first.1 - last.1).abs() > 1e-9 * first.1.max(last.1) {
                    return Err(Error::InvalidInput(format!(
                        "round a closed chain, where it starts is where it ends, so a radius of {} there and {} can't both be: give one",
                        first.1, last.1
                    )));
                }
                // The stations once round, with the last before the first and the first after the last.
                let mut ring: Vec<(f64, f64)> = vec![(stations[stations.len() - 1].0 - 1.0, stations[stations.len() - 1].1)];
                ring.extend(stations.iter().copied());
                ring.push((stations[0].0 + 1.0, stations[0].1));
                let at_ring = |x: f64| -> f64 {
                    for w in ring.windows(2) {
                        if x <= w[1].0 {
                            if w[1].0 - w[0].0 < 1e-12 {
                                return w[1].1;
                            }
                            return w[0].1 + (w[1].1 - w[0].1) * (x - w[0].0) / (w[1].0 - w[0].0);
                        }
                    }
                    ring[ring.len() - 1].1
                };
                let share = |pos: f64| ((pos - origin) / total).rem_euclid(1.0);
                let mut spans = Vec::with_capacity(els.len());
                let mut kinks = Vec::with_capacity(els.len());
                for (i, l) in lengths.iter().enumerate() {
                    // Where along this element a station falls, once round.
                    let mut here: Vec<f64> = stations
                        .iter()
                        .map(|st| ((origin + st.0 * total - before[i]).rem_euclid(total)) / l)
                        .filter(|s| *s > 1e-9 && *s < 1.0 - 1e-9)
                        .collect();
                    here.sort_by(f64::total_cmp);
                    here.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
                    let mut points = vec![0.0];
                    points.extend(here.iter().copied());
                    points.push(1.0);
                    // Each piece's ends, with the end of one just before a station kept apart from the next's start.
                    spans.push(Span::Lines(points.iter().map(|s| (*s, at_ring(share(before[i] + s * l)))).collect()));
                    kinks.push(here);
                }
                Ok(Law { spans, kinks })
            }
            Varying::Along { stations, start } => {
                let flip = measured_backwards(body, chain, *start);
                let at_chain = |x: f64| -> f64 {
                    let x = x.clamp(0.0, 1.0);
                    let x = if flip { 1.0 - x } else { x };
                    if x <= stations[0].0 {
                        return stations[0].1;
                    }
                    for w in stations.windows(2) {
                        if x <= w[1].0 {
                            return w[0].1 + (w[1].1 - w[0].1) * (x - w[0].0) / (w[1].0 - w[0].0);
                        }
                    }
                    stations[stations.len() - 1].1
                };
                let mut spans = Vec::with_capacity(els.len());
                let mut kinks = Vec::with_capacity(els.len());
                for (i, l) in lengths.iter().enumerate() {
                    // Fractions along this element where a station falls.
                    let mut here: Vec<f64> = stations
                        .iter()
                        .map(|st| if flip { 1.0 - st.0 } else { st.0 })
                        .map(|x| (x * total - before[i]) / l)
                        .filter(|s| *s > 1e-9 && *s < 1.0 - 1e-9)
                        .collect();
                    here.sort_by(f64::total_cmp);
                    let mut points = vec![0.0];
                    points.extend(here.iter().copied());
                    points.push(1.0);
                    spans.push(Span::Lines(points.iter().map(|s| (*s, at_chain((before[i] + s * l) / total))).collect()));
                    kinks.push(here);
                }
                Ok(Law { spans, kinks })
            }
            Varying::Tables(list) => {
                let of = |e: &Element| -> Result<Span> {
                    let table = &list.iter().find(|x| x.0 == e.edge).ok_or_else(|| Error::Internal("an edge of a chain has no radius worked out".into()))?.1;
                    Ok(match table.level() {
                        Some(r) => Span::Lines(vec![(0.0, r), (1.0, r)]),
                        None => Span::Table(if e.forward { table.clone() } else { table.reversed() }),
                    })
                };
                Ok(Law { spans: els.iter().map(of).collect::<Result<_>>()?, kinks: vec![Vec::new(); els.len()] })
            }
            Varying::Spans(list) => {
                // Each element's own radii, the way it runs.
                let of = |k: usize| -> Option<Vec<(f64, f64)>> {
                    let points = &list.iter().find(|x| x.0 == els[k].edge)?.1;
                    Some(if els[k].forward { points.clone() } else { points.iter().rev().map(|(f, r)| (1.0 - f, *r)).collect() })
                };
                let n = els.len();
                let pairs = if chain.closed { n } else { n - 1 };
                for k in 0..pairs {
                    if let (Some(a), Some(b)) = (of(k), of((k + 1) % n)) {
                        let (x, y) = (a[a.len() - 1].1, b[0].1);
                        if (x - y).abs() > 1e-9 * x.max(y) {
                            return Err(Error::Unsupported(format!(
                                "two edges running smoothly into each other with radii {x} and {y} need an edge between them for the radius to go from one to the other"
                            )));
                        }
                    }
                }
                let mut spans = Vec::with_capacity(n);
                let mut kinks = Vec::with_capacity(n);
                for i in 0..n {
                    if let Some(points) = of(i) {
                        if let [(_, from), (_, to)] = points.as_slice() {
                            if (*from <= 0.0) != (*to <= 0.0) {
                                spans.push(Span::Fading { from: *from, to: *to });
                                kinks.push(Vec::new());
                                continue;
                            }
                        }
                        kinks.push(points.iter().map(|p| p.0).filter(|f| *f > 1e-9 && *f < 1.0 - 1e-9).collect());
                        spans.push(Span::Lines(points));
                        continue;
                    }
                    let step = |k: usize, forward: bool| -> Option<usize> {
                        if forward {
                            (k + 1 < n).then_some(k + 1).or(chain.closed.then_some(0))
                        } else {
                            (k > 0).then(|| k - 1).or(chain.closed.then_some(n - 1))
                        }
                    };
                    // The radius where the nearest edges with radii back and on meet this stretch, and how far.
                    let walk = |forward: bool| -> (Option<f64>, f64) {
                        let (mut k, mut gone) = (i, 0.0);
                        for _ in 0..n {
                            let Some(next) = step(k, forward) else {
                                return (None, gone);
                            };
                            if let Some(points) = of(next) {
                                return (Some(if forward { points[0].1 } else { points[points.len() - 1].1 }), gone);
                            }
                            gone += lengths[next];
                            k = next;
                        }
                        (None, gone)
                    };
                    let ((from, back), (to, on)) = (walk(false), walk(true));
                    let (from, to) = match (from, to) {
                        (Some(a), Some(b)) => (a, b),
                        (Some(a), None) => (a, a),
                        (None, Some(b)) => (b, b),
                        (None, None) => return Err(Error::InvalidInput("none of this chain's edges has a radius".into())),
                    };
                    let stretch = back + lengths[i] + on;
                    spans.push(Span::Smooth { from, to, start: back / stretch, end: (back + lengths[i]) / stretch });
                    kinks.push(Vec::new());
                }
                Ok(Law { spans, kinks })
            }
            Varying::ByEdge(list) => {
                let of = |e: usize| list.iter().find(|x| x.0 == e).map(|x| x.1);
                let n = els.len();
                // Straight from one radius to another, with nothing between them to go from one to the other, there's no
                // ball that rolls along it.
                let pairs = if chain.closed { n } else { n - 1 };
                for k in 0..pairs {
                    if let (Some(a), Some(b)) = (of(els[k].edge), of(els[(k + 1) % n].edge)) {
                        if (a - b).abs() > 1e-9 * a.max(b) {
                            return Err(Error::Unsupported(format!(
                                "two edges running smoothly into each other with radii {a} and {b} need an edge between them for the radius to go from one to the other"
                            )));
                        }
                    }
                }
                let mut spans = Vec::with_capacity(n);
                for i in 0..n {
                    if let Some(r) = of(els[i].edge) {
                        spans.push(Span::Lines(vec![(0.0, r), (1.0, r)]));
                        continue;
                    }
                    // How far back and on to edges that have a radius.
                    let step = |k: usize, forward: bool| -> Option<usize> {
                        if forward {
                            (k + 1 < n).then_some(k + 1).or(chain.closed.then_some(0))
                        } else {
                            (k > 0).then(|| k - 1).or(chain.closed.then_some(n - 1))
                        }
                    };
                    let walk = |forward: bool| -> (Option<f64>, f64) {
                        let (mut k, mut gone) = (i, 0.0);
                        for _ in 0..n {
                            let Some(next) = step(k, forward) else {
                                return (None, gone);
                            };
                            if let Some(r) = of(els[next].edge) {
                                return (Some(r), gone);
                            }
                            gone += lengths[next];
                            k = next;
                        }
                        (None, gone)
                    };
                    let ((from, back), (to, on)) = (walk(false), walk(true));
                    let (from, to) = match (from, to) {
                        (Some(a), Some(b)) => (a, b),
                        (Some(a), None) => (a, a),
                        (None, Some(b)) => (b, b),
                        (None, None) => return Err(Error::InvalidInput("none of this chain's edges has a radius".into())),
                    };
                    let stretch = back + lengths[i] + on;
                    spans.push(Span::Smooth { from, to, start: back / stretch, end: (back + lengths[i]) / stretch });
                }
                Ok(Law { spans, kinks: vec![Vec::new(); n] })
            }
        }
    }

    /// The radius a fraction of the way along an element.
    fn radius(&self, i: usize, s: f64) -> f64 {
        match &self.spans[i] {
            Span::Lines(points) => {
                for w in points.windows(2) {
                    if s <= w[1].0 {
                        return w[0].1 + (w[1].1 - w[0].1) * (s - w[0].0) / (w[1].0 - w[0].0);
                    }
                }
                points[points.len() - 1].1
            }
            Span::Smooth { from, to, start, end } => {
                let x = start + (end - start) * s;
                from + (to - from) * x * x * (3.0 - 2.0 * x)
            }
            Span::Fading { from, to } => from * (1.0 - s * s) + to * s * (2.0 - s),
            Span::Table(table) => table.at(s),
        }
    }
}

impl Varying {
    fn largest(&self) -> f64 {
        match self {
            Varying::Along { stations, .. } => stations.iter().map(|s| s.1).fold(0.0, f64::max),
            Varying::ByEdge(list) => list.iter().map(|x| x.1).fold(0.0, f64::max),
            Varying::Spans(list) => list.iter().flat_map(|x| x.1.iter().map(|p| p.1)).fold(0.0, f64::max),
            Varying::Tables(list) => list.iter().map(|x| x.1.largest()).fold(0.0, f64::max),
        }
    }
}

/// Fillets edges with a radius that varies along them.
pub(crate) fn blend_varying(body: &Body, edges: &[usize], varying: &Varying, feature: u32) -> Result<Body> {
    blend_with(body, edges, Kind::Fillet(varying.largest()), &Firsts::default(), Some(varying), feature)
}

/// Blends edges by working on the faces directly: see the notes at the top of this module.
pub(crate) fn blend(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, feature: u32) -> Result<Body> {
    blend_with(body, edges, kind, firsts, None, feature)
}

/// The same, with the fit starting afresh past an open end too, where the section passes an edge or a knot line of the face
/// it's on. Past an edge a face's surface carries on only along its tangents, so there the ball's path has a kink in it that
/// one smooth cubic can't follow. That's for where nothing else worked, so that what's built without it stays as it is.
pub(crate) fn blend_afresh(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, feature: u32) -> Result<Body> {
    blend_chains(body, edges, kind, firsts, None, feature, Tries { afresh: true, ..Tries::default() })
}

/// What's only tried once a blend was refused without it.
#[derive(Clone, Copy, Default)]
struct Tries {
    /// Going on round a corner that hardly bends, inwards.
    slight: bool,
    /// Starting the fit afresh past open ends.
    afresh: bool,
    /// Evening out a side that jumps over a ridge in its face.
    ridges: bool,
    /// Touching one face in more than one place, with a closed chain's patches joined where `join_on_long_ones` says.
    twice: Option<usize>,
    /// Ending where a side comes down to the face across the end smoothly and only just touches it.
    settling: bool,
    /// And that isn't right at the end of the edge, but a little before or past it.
    beside_the_end: bool,
    /// Cutting each blend's surface off where its face ends: see `blend_nearly_round`.
    cut_off: bool,
    /// With `afresh`, also where more than one such place is between two stations past the end.
    at_each: bool,
    /// Ending where two faces are across the end, with a fourth edge between them: see `blend_ending_on_two`.
    on_two: bool,
}

/// The same, for a chain that touches one face in more than one place, as one round an ear does whose rim is one round from
/// the top of its foot to the bottom.
pub(crate) fn blend_touching_twice(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, feature: u32) -> Result<Body> {
    touching_twice(body, edges, kind, firsts, None, feature)
}

/// `blend_varying` for such a chain.
pub(crate) fn blend_varying_touching_twice(body: &Body, edges: &[usize], varying: &Varying, feature: u32) -> Result<Body> {
    touching_twice(body, edges, Kind::Fillet(varying.largest()), &Firsts::default(), Some(varying), feature)
}

fn touching_twice(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, varying: Option<&Varying>, feature: u32) -> Result<Body> {
    let from = |k: usize| blend_chains(body, edges, kind, firsts, varying, feature, Tries { twice: Some(k), ..Tries::default() });
    from(0).or_else(|why| (1..3).find_map(|k| from(k).ok()).ok_or(why))
}

/// The same as `blend`, also where a chain ends at a face that one of its sides comes down to smoothly, as at the end of a
/// foot's round on the floor. Going on, that side would only rise again, so the ball stops there and the floor cuts what's
/// under it.
pub(crate) fn blend_settling(body: &Body, edges: &[usize], kind: Kind, feature: u32) -> Result<Body> {
    blend_chains(body, edges, kind, &Firsts::default(), None, feature, Tries { settling: true, ..Tries::default() })
}

/// The same where the edge comes to that face at a slant, so that the side gets down to it a little before the edge's end or past it.
pub(crate) fn blend_settling_beside(body: &Body, edges: &[usize], kind: Kind, feature: u32) -> Result<Body> {
    blend_chains(body, edges, kind, &Firsts::default(), None, feature, Tries { settling: true, beside_the_end: true, ..Tries::default() })
}

/// The same as `blend_afresh`, starting afresh at each place past an open end where a side passes an edge or a knot line of its face,
/// also where the two sides do within one step, as at the top of a block with twisted walls, whose two walls end at one height.
pub(crate) fn blend_afresh_at_each(body: &Body, edges: &[usize], kind: Kind, feature: u32) -> Result<Body> {
    blend_chains(body, edges, kind, &Firsts::default(), None, feature, Tries { afresh: true, at_each: true, ..Tries::default() })
}

/// The same as `blend`, for a chain that goes nearly all the way round, as along a bore's rim from one side of its keyway to the
/// other. Its surface is carried on past both ends, to meet what it ends at, and there can run over its own other end. A point
/// that's on it twice may then be looked for on the wrong one of the two, so here the surface stops where its face does.
/// Refused where no chain is like that.
pub(crate) fn blend_nearly_round(body: &Body, edges: &[usize], kind: Kind, feature: u32) -> Result<Body> {
    blend_chains(body, edges, kind, &Firsts::default(), None, feature, Tries { cut_off: true, ..Tries::default() })
}

/// The same as `blend`, also where a chain ends at a vertex of four edges, so that there are two faces across its end and an edge
/// between them. Each cuts the blend on its own side of that edge, which gets shorter.
pub(crate) fn blend_ending_on_two(body: &Body, edges: &[usize], kind: Kind, feature: u32) -> Result<Body> {
    let blend = |each: bool| blend_chains(body, edges, kind, &Firsts::default(), None, feature, Tries { on_two: true, afresh: each, at_each: each, ..Tries::default() });
    blend(false).or_else(|why| blend(true).map_err(|_| why))
}

/// A face's surface cut off a little past where the face ends along it, which is found by following its loop from where it's at
/// `middle` along, so that it doesn't matter if the surface goes over the same place twice. As it is where it can't be followed.
fn cut_off(work: &Body, surface: &Surface, lp: &[Coedge], middle: f64, room: f64) -> Surface {
    const STEPS: usize = 128;
    let Surface::Free { frame, patch } = surface else { return surface.clone() };
    let points: Vec<Vec3> = lp.iter().flat_map(|c| (0..STEPS).map(|k| frame.to_local(work.coedge_point(*c, k as f64 / STEPS as f64)))).collect();
    let from = patch.eval(0.0, middle);
    let Some(first) = (0..points.len()).min_by(|a, b| points[*a].dist(from).total_cmp(&points[*b].dist(from))) else { return surface.clone() };
    let (mut u, mut v) = (0.0, middle);
    let (mut lo, mut hi) = (middle, middle);
    let mut started = None;
    for k in 0..=points.len() {
        let p = points[(first + k) % points.len()];
        let Some(foot) = patch.foot_from(p, u, v).filter(|f| f.distance < 0.02 * room) else { return surface.clone() };
        (u, v) = (foot.u, foot.v);
        started.get_or_insert(v);
        lo = lo.min(v);
        hi = hi.max(v);
    }
    // Back where it started, or it went off onto the other lap.
    if started.is_none_or(|s| (v - s).abs() > 1e-3 * room) {
        return surface.clone();
    }
    let (across, along) = patch.domain();
    match patch.restricted(across, ((lo - room).max(along.0), (hi + room).min(along.1))) {
        Ok(patch) => Surface::Free { frame: *frame, patch: Arc::new(patch) },
        Err(_) => surface.clone(),
    }
}

/// `blend_varying` where some of the chains' ends come down to a face smoothly, at the end of the edge or beside it.
pub(crate) fn blend_varying_settling(body: &Body, edges: &[usize], varying: &Varying, feature: u32) -> Result<Body> {
    blend_chains(body, edges, Kind::Fillet(varying.largest()), &Firsts::default(), Some(varying), feature, Tries { settling: true, beside_the_end: true, ..Tries::default() })
}

/// Where a side of a chain comes down smoothly to the face across its end, how far along the end's element it gets there: from 0
/// to 1 along it, and past that straight on. `None` where neither side does, or not near the end.
fn settled_at(body: &Body, solver: &Solver, uses: &[Vec<(usize, usize, usize, bool)>], e: &Element, end: &End, at_finish: bool, size: f64, length: f64) -> Option<f64> {
    let v = body.vertices[end.vertex];
    let third = &body.faces[end.third];
    let smooth = |face: usize| out_normal(&body.faces[face], v).cross(out_normal(third, v)).norm() < 1e-6 && out_normal(&body.faces[face], v).dot(out_normal(third, v)) > 0.0;
    let (which, face, edge) = match (smooth(e.left), smooth(e.right)) {
        (true, false) => (0, e.left, end.left_edge),
        (false, true) => (1, e.right, end.right_edge),
        _ => return None,
    };
    if !uses[edge].iter().any(|u| u.0 == face) || !uses[edge].iter().any(|u| u.0 == end.third) {
        return None;
    }
    let g = &body.edges[edge];
    let (tip, way) = if at_finish { (1.0, 1.0) } else { (0.0, -1.0) };
    // How far on its face it is from that edge, `d` past the end or, below zero, before it.
    let from = |d: f64| -> Option<f64> {
        let (p, t) = if d > 0.0 { (e.point(body, tip) + e.tangent(body, tip) * (way * d), e.tangent(body, tip)) } else { (e.point(body, tip + way * d / length), e.tangent(body, tip + way * d / length)) };
        let st = solver.station(p, t, None)?;
        let q = if which == 0 { st.section[0].point() } else { st.section[st.section.len() - 1].point() };
        let (t, _) = g.curve.closest(q, g.t0, g.t1);
        let on = g.curve.eval(t);
        let across = out_normal(&body.faces[face], on).cross(g.curve.derivative(t).normalized());
        let inward = across * across.dot(e.point(body, 0.5) - on).signum();
        Some((q - on).dot(inward))
    };
    let start = from(0.0)?;
    let step = 0.02 * size;
    let (mut lo, mut hi) = (0.0, 0.0);
    for k in 1..=100 {
        let d = step * k as f64 * start.signum();
        if d <= -0.5 * length {
            return None;
        }
        if from(d)? * start <= 0.0 {
            (lo, hi) = (d - step * start.signum(), d);
            break;
        }
    }
    if lo == hi {
        return None;
    }
    for _ in 0..60 {
        let m = (lo + hi) / 2.0;
        if from(m)? * start > 0.0 {
            lo = m;
        } else {
            hi = m;
        }
    }
    let d = (lo + hi) / 2.0;
    Some(tip + way * d / length)
}

/// The same as `blend`, also along a face with a slight ridge in it that the ball gets over in a jump: see `Jump`. That's for
/// where nothing else worked.
pub(crate) fn blend_over_ridges(body: &Body, edges: &[usize], kind: Kind, feature: u32) -> Result<Body> {
    blend_chains(body, edges, kind, &Firsts::default(), None, feature, Tries { ridges: true, ..Tries::default() })
}

/// The same as `blend`, also where two chains meet at a corner that hardly bends, inwards, as where a line leaves a circle it nearly
/// touches. That's for where nothing else worked: this route goes on round such a corner to the next edge, where stopping
/// square at it, as the exact one does, is what a part may have been built with.
pub(crate) fn blend_round_slight_corners(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, feature: u32) -> Result<Body> {
    blend_chains(body, edges, kind, firsts, None, feature, Tries { slight: true, ..Tries::default() })
}

fn blend_with(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, varying: Option<&Varying>, feature: u32) -> Result<Body> {
    blend_chains(body, edges, kind, firsts, varying, feature, Tries::default()).map_err(|why| {
        // With one edge there's no doubt which it's about, whatever it was that failed.
        match edges {
            [only] if *only < body.edges.len() => why.at(body.edges[*only].eval_mid()),
            _ => why,
        }
    })
}

/// A fillet's fits are first done the quick way: with the ball walked along free-form faces and not searched for at each of its
/// steps, and only made into surfaces once their sides are where they should be. Where that's refused, for whatever reason, it's all
/// fitted the thorough way, so that whether there's a fillet, and what's said when there isn't, never hangs on it.
fn blend_chains(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, varying: Option<&Varying>, feature: u32, tries: Tries) -> Result<Body> {
    let fitted = AtomicBool::new(false);
    let quick = matches!(kind, Kind::Fillet(_));
    match blend_chains_by(body, edges, kind, firsts, varying, feature, tries, quick.then_some(&fitted)) {
        Err(_) if fitted.into_inner() => blend_chains_by(body, edges, kind, firsts, varying, feature, tries, None),
        done => done,
    }
}

/// The quick way with `quick`, which is told if that's how all of it was fitted.
#[allow(clippy::too_many_arguments)]
fn blend_chains_by(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, varying: Option<&Varying>, feature: u32, tries: Tries, quick: Option<&AtomicBool>) -> Result<Body> {
    let uses = body.edge_uses();
    let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for (i, e) in body.edges.iter().enumerate() {
        at_vertex[e.v0].push(i);
        at_vertex[e.v1].push(i);
    }
    let mut chains = chains_of(body, edges, &uses, &at_vertex)?;
    // With two distances, the first is on the left.
    if kind.has_first_side() {
        for chain in &mut chains {
            let first = |e: &Element| firsts.get(&e.edge).copied();
            if chain.elements.iter().any(|e| first(e) != Some(e.left)) {
                *chain = chain.turned_round();
            }
            if chain.elements.iter().any(|e| first(e) != Some(e.left)) {
                return Err(Error::Internal("a blend's first side isn't the same one all along its chain".into()).at(chain.middle(body)));
            }
        }
    }
    let laws = varying.map(|v| laws_of(body, &chains, v)).transpose()?;
    // Where a radius comes to nothing and stays there, as where a blend fades out into an edge left sharp, the chain ends.
    if let Some(laws) = &laws {
        chains = chains.into_iter().flat_map(|c| without_nothing(c, laws)).collect();
    }
    chains = split_at_creases(body, chains, &uses, &at_vertex, kind.size());
    if tries.cut_off {
        // Its ends are so near each other that going on past them can take it from one to the other.
        let nearly_round = |c: &Chain| {
            let (start, end) = (body.vertices[c.elements[0].start], body.vertices[c.elements[c.elements.len() - 1].end]);
            let gap = start.dist(end);
            !c.closed && gap <= 12.0 * kind.size() && c.elements.iter().any(|e| e.point(body, 0.5).dist(start) > gap)
        };
        if !chains.iter().any(nearly_round) {
            return Err(Error::Unsupported("no chain goes nearly all the way round".into()));
        }
    }
    if let Some(choice) = tries.twice {
        for chain in chains.iter_mut().filter(|c| c.closed) {
            join_on_long_ones(body, chain, choice);
        }
    }
    let index = Index::new(body);
    let mut resting = Vec::new();
    if let (Kind::Fillet(r), None) = (kind, varying) {
        (chains, resting) = grooves_of(body, &index, chains, r)?;
    }
    let (mut balls, mut mitres, mut pyramids, phantoms) = corners_of(body, &chains, kind, laws.as_ref(), &at_vertex, &uses)?;
    balls.extend(resting);
    // The short blends between a corner's balls run along edges the part doesn't have, so they're added to a copy of it,
    // in no face. Where they meet a face, their sides go into its loop afterwards.
    let original = body;
    let real = chains.len();
    let with_phantoms;
    let (body, uses, at_vertex, index) = if phantoms.is_empty() {
        (body, uses, at_vertex, index)
    } else {
        let mut copy = body.clone();
        for ph in &phantoms {
            let (a, b) = (copy.add_vertex(ph.start), copy.add_vertex(ph.end));
            let length = ph.end.dist(ph.start);
            let edge = copy.add_edge(Curve::Line { origin: ph.start, dir: (ph.end - ph.start) / length }, 0.0, length, a, b).edge;
            balls[ph.from].1.also.push(a);
            balls[ph.to].1.also.push(b);
            chains.push(Chain { elements: vec![Element { edge, forward: true, left: ph.left, right: ph.right, start: a, end: b }], closed: false });
        }
        with_phantoms = copy;
        let uses = with_phantoms.edge_uses();
        let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); with_phantoms.vertices.len()];
        for (i, e) in with_phantoms.edges.iter().enumerate() {
            at_vertex[e.v0].push(i);
            at_vertex[e.v1].push(i);
        }
        (&with_phantoms, uses, at_vertex, Index::new(&with_phantoms))
    };
    for m in &mut mitres {
        m.slight = tries.slight;
    }
    // Each chain's fit goes by what's there already and by nothing of the others', so they can be done side by side. The first
    // to be refused is the one that's told of, in the chains' order.
    let fit = |chain: &Chain, quick: bool| {
        let go = |even: Option<Afresh>| fit_chain(body, &index, chain, kind, laws.as_ref(), &uses, &at_vertex, &balls, &mitres, &pyramids, tries, even, quick);
        let fitted = go(None);
        let fitted = if tries.ridges { fitted.or_else(|why| go(Some(Afresh::AtRidges)).or_else(|_| go(Some(Afresh::AtKnots))).map_err(|_| why)) } else { fitted };
        fitted.map_err(|e| e.at(chain.middle(body)))
    };
    let fit_all = |quick: bool| -> Result<Vec<Fitted>> {
        let mut fits = crate::par::ahead(&chains, true, |chain| fit(chain, quick));
        chains.iter().enumerate().map(|(i, chain)| fits.take(i, || fit(chain, quick))).collect()
    };
    // On flat and round faces alone looking for the nearest point is quick as it is.
    let slow = |f: usize| matches!(body.faces[f].surface, Surface::Free { .. } | Surface::Extruded { .. } | Surface::Revolved { .. });
    let pays = chains.iter().flat_map(|c| &c.elements).any(|e| slow(e.left) || slow(e.right));
    let quickly = quick.filter(|_| pays).and_then(|used| fit_all(true).ok().inspect(|_| used.store(true, Ordering::Relaxed)));
    let fitted = quickly.map_or_else(|| fit_all(false), Ok)?;
    for m in &mut mitres {
        let corner = body.vertices[m.vertex];
        meet(body, &chains, &fitted, m, kind).map_err(|e| e.at(corner))?;
    }
    for p in &mut pyramids {
        let corner = body.vertices[p.vertex];
        meet_three(body, &chains, &fitted, p, kind).map_err(|e| e.at(corner))?;
    }
    let mut work = body.clone();
    let mut new_faces: Vec<Face> = Vec::new();
    let mut placed: Vec<Placed> = Vec::new();
    let mut ridden: Vec<Ridden> = Vec::new();
    let mut inserts: Vec<(usize, Vec<Coedge>)> = Vec::new();
    for (chain_index, (chain, f)) in chains.iter().zip(fitted).enumerate() {
        let shape = Shape { surfaces: &f.surfaces, params: &f.params, cuts: &f.cuts, joints: &f.joints, lead: f.lead, side: f.side, rides: &f.rides };
        let inserted = (chain_index >= real).then_some(&mut inserts);
        assemble(body, &mut work, &index, chain, kind, feature, &uses, &at_vertex, &mut new_faces, &mut placed, &shape, f.start, f.finish, &mut balls, &mut mitres, &mut pyramids, chain_index, &mut ridden, inserted, tries).map_err(|e| e.at(chain.middle(body)))?;
    }
    // Each short blend's sides go into its faces' loops, across the gap between the balls at either end.
    for (f, pieces) in &inserts {
        put_between(&mut work, *f, pieces)?;
    }
    // Each edge ridden on: split where riding starts and stops, the middle now the blend's, and the face the side would
    // have been on joined up again round the blend's side.
    let mut edges_ridden: Vec<usize> = ridden.iter().map(|r| r.edge).collect();
    edges_ridden.sort_unstable();
    edges_ridden.dedup();
    for g in edges_ridden {
        let mut pieces: Vec<&Ridden> = ridden.iter().filter(|r| r.edge == g).collect();
        pieces.sort_by(|a, b| a.t.0.total_cmp(&b.t.0));
        ride_apart(&mut work, &uses, &pieces).map_err(|e| e.at(body.edges[g].eval_mid()))?;
    }
    for m in &mitres {
        // The sharp edge between the chains' other faces now ends where they reach it.
        let (Some(id), Some(_)) = (m.m_vertex, m.edge) else {
            return Err(Error::Internal("a mitre wasn't made".into()));
        };
        trim_edge(&mut work, body, m.third_edge, m.vertex, id, m.m)?;
        // At an irregular one, the deeper chain's cut across the other's face goes into that face, between the other's
        // side, which ends at K, and the third edge, which ends at M.
        if let (Some(cap), Some(k)) = (m.cap_edge, m.k_vertex) {
            let face = &mut work.faces[m.cap_face];
            let mut placed = false;
            for lp in &mut face.loops {
                let n = lp.len();
                for i in 0..n {
                    let (a, b) = (lp[i], lp[(i + 1) % n]);
                    let end_of = |c: Coedge, w: &[Edge]| if c.reversed { w[c.edge].v0 } else { w[c.edge].v1 };
                    let start_of = |c: Coedge, w: &[Edge]| if c.reversed { w[c.edge].v1 } else { w[c.edge].v0 };
                    let (ea, sb) = (end_of(a, &work.edges), start_of(b, &work.edges));
                    let c = if ea == k && sb == id {
                        Some(Coedge { edge: cap, reversed: false })
                    } else if ea == id && sb == k {
                        Some(Coedge { edge: cap, reversed: true })
                    } else {
                        None
                    };
                    if let Some(c) = c {
                        lp.insert(i + 1, c);
                        placed = true;
                        break;
                    }
                }
                if placed {
                    break;
                }
            }
            if !placed {
                return Err(Error::Internal("an irregular mitre's cut across isn't where the face's loop says".into()));
            }
        }
    }
    for (_, ball) in &mut balls {
        if !ball.grooves.is_empty() {
            into_grooves(&mut work, body, &uses, ball)?;
        }
    }
    for (v, ball) in &balls {
        match &ball.gap {
            Some(gap) => new_faces.extend(gap.fill(&mut work, body, &index, ball, kind, feature).map_err(|e| e.at(body.vertices[*v]))?),
            None => new_faces.push(ball_face(&work, ball, feature).map_err(|e| e.at(body.vertices[*v]))?),
        }
    }
    let out = finish(work, new_faces, body, &chains[..real], &index, &placed, kind)?;
    // At the middle of each edge, whether it's convex, as the chain says. The edges themselves have been taken out of their
    // faces here, so one point each is enough to see that the blend went the right way, and finding a point among
    // free-form faces is slow.
    let mut along = Vec::new();
    for chain in &chains[..real] {
        for e in &chain.elements {
            let (p, t) = (e.point(body, 0.5), e.tangent(body, 0.5));
            let turn = out_normal(&body.faces[e.left], p).cross(out_normal(&body.faces[e.right], p)).dot(t);
            along.push((p, turn > 0.0, false));
        }
    }
    let name = kind.name();
    crate::blend::check_blend(original, &out, &along, name)?;
    Ok(out)
}

/// Puts a run of coedges into a face's loop where it fits: between a coedge ending where the run starts and one starting
/// where it ends, either way round.
fn put_between(work: &mut Body, f: usize, pieces: &[Coedge]) -> Result<()> {
    let start_of = |c: Coedge, w: &[Edge]| if c.reversed { w[c.edge].v1 } else { w[c.edge].v0 };
    let end_of = |c: Coedge, w: &[Edge]| if c.reversed { w[c.edge].v0 } else { w[c.edge].v1 };
    let forward = pieces.to_vec();
    let backward: Vec<Coedge> = pieces.iter().rev().map(|c| c.flipped()).collect();
    for run in [forward, backward] {
        let (a, z) = (start_of(run[0], &work.edges), end_of(run[run.len() - 1], &work.edges));
        let edges = work.edges.clone();
        for lp in &mut work.faces[f].loops {
            let n = lp.len();
            if let Some(i) = (0..n).find(|&i| end_of(lp[i], &edges) == a && start_of(lp[(i + 1) % n], &edges) == z) {
                for (k, c) in run.iter().enumerate() {
                    lp.insert(i + 1 + k, *c);
                }
                return Ok(());
            }
        }
    }
    Err(Error::Internal("a corner's short blend doesn't fit between its balls in the face beside it".into()))
}

/// Where a chain runs along a blend of its own radius, as a rim does round the end of an upright's fillet, or an upright
/// up into where two of the rim's fillets meet, the ball rests in that blend's groove and doesn't move: its centre is on
/// the other blend's spine. Those elements are taken out of the chain, whose parts end there at a ball corner, the sphere
/// bounded by their end arcs and by circles on the grooves, as if the edges had all been rounded at once. An element is
/// one of those where the balls at its two ends, from the elements either side, are one ball, or, at the chain's end,
/// where its far end lies on the ball from the element before it.
fn grooves_of(body: &Body, index: &Index, chains: Vec<Chain>, r: f64) -> Result<(Vec<Chain>, Vec<(usize, Ball)>)> {
    let tol = 1e-6 * (1.0 + r);
    let mut out = Vec::new();
    let mut balls = Vec::new();
    for chain in chains {
        let els = &chain.elements;
        let n = els.len();
        if n < 2 {
            out.push(chain);
            continue;
        }
        let side = side_of(body, &chain)?;
        let ball_at = |i: usize, s: f64| -> Option<Vec3> {
            let e = &els[i];
            let solver = Solver { lefts: vec![e.left], rights: vec![e.right], kind: Kind::Fillet(r), side, body, index, walk: None };
            solver.station(e.point(body, s), e.tangent(body, s), None).map(|st| st.center)
        };
        // The ball has to touch the faces the chain runs on either side. A groove can't be measured that way: from its spine
        // every point round it is as near, and a fitted blend's surface carries on past its face. The circle it's cut back
        // to is checked to lie on it instead, in `into_grooves`.
        let runs_on = |i: usize| -> Vec<usize> {
            let mut list = Vec::new();
            for (k, near) in [((i + n - 1) % n, i > 0 || chain.closed), ((i + 1) % n, i + 1 < n || chain.closed)] {
                if near {
                    list.extend([els[k].left, els[k].right]);
                }
            }
            list
        };
        let touches = |c: Vec3, f: usize, i: usize| !runs_on(i).contains(&f) || (out_sdf(&body.faces[f], c) - side * r).abs() < tol;
        let mut still: Vec<Option<Vec3>> = vec![None; n];
        for i in 0..n {
            let prev = (i > 0 || chain.closed).then(|| (i + n - 1) % n);
            let next = (i + 1 < n || chain.closed).then(|| (i + 1) % n);
            let before = prev.and_then(|k| ball_at(k, 1.0));
            let after = next.and_then(|k| ball_at(k, 0.0));
            let on_ball = |c: Vec3, v: usize| (body.vertices[v].dist(c) - r).abs() < tol;
            let c = match (before, after) {
                (Some(a), Some(b)) if a.dist(b) < tol => Some((a + b) * 0.5),
                (Some(a), None) if next.is_none() && on_ball(a, els[i].end) => Some(a),
                (None, Some(b)) if prev.is_none() && on_ball(b, els[i].start) => Some(b),
                _ => None,
            };
            // Along a sliver it hardly moves either, and that's no groove.
            let sliver = els[i].point(body, 0.0).dist(els[i].point(body, 0.5)) < SLIVER / 2.0;
            still[i] = c.filter(|_| !sliver).filter(|c| touches(*c, els[i].left, i) && touches(*c, els[i].right, i));
        }
        // Two in a row would leave nothing to say where the ball is between them.
        let flagged: Vec<bool> = (0..n).map(|i| still[i].is_some()).collect();
        for i in 0..n {
            let (prev, next) = ((i + n - 1) % n, (i + 1) % n);
            let near = (i > 0 || chain.closed) && flagged[prev] || (i + 1 < n || chain.closed) && flagged[next];
            if flagged[i] && near {
                still[i] = None;
            }
        }
        if still.iter().all(Option::is_none) {
            out.push(chain);
            continue;
        }
        let mut order: Vec<usize> = (0..n).collect();
        if chain.closed {
            let first = still.iter().position(Option::is_some).unwrap_or(0);
            order.rotate_left(first);
        }
        let mut piece: Vec<Element> = Vec::new();
        for &i in &order {
            let Some(c) = still[i] else {
                piece.push(els[i]);
                continue;
            };
            if !piece.is_empty() {
                out.push(Chain { elements: std::mem::take(&mut piece), closed: false });
            }
            let e = &els[i];
            // It touches the faces of the elements either side, where their sections end.
            let mut faces: Vec<usize> = Vec::new();
            for k in [(i + n - 1) % n, (i + 1) % n] {
                let near = (k == (i + n - 1) % n && (i > 0 || chain.closed)) || (k == (i + 1) % n && (i + 1 < n || chain.closed));
                if near {
                    for f in [els[k].left, els[k].right] {
                        if !faces.contains(&f) {
                            faces.push(f);
                        }
                    }
                }
            }
            let contacts = faces.iter().map(|&f| (f, c - out_normal(&body.faces[f], c) * (side * r), None)).collect();
            let mut between: Vec<FaceTag> = faces.iter().chain([e.left, e.right].iter()).map(|f| body.faces[*f].tag).collect();
            between.sort_unstable();
            between.dedup();
            let copies = faces.iter().map(|&f| &body.faces[f].origin.copies).max().cloned().unwrap_or_default();
            balls.push((e.start, Ball { center: c, radius: r, side, contacts, arcs: Vec::new(), between, copies, grooves: vec![e.edge], also: vec![e.end], ends: Vec::new(), gap: None }));
        }
        if !piece.is_empty() {
            out.push(Chain { elements: piece, closed: false });
        }
    }
    Ok((out, balls))
}

/// Where a ball rests in a groove: the edges it doesn't roll along come out of the faces they bounded. A face the chains
/// run on beside it loses the edge, as their sides meet at the ball there. A groove is cut back to the circle the ball
/// touches it along, its neighbouring edges trimmed to that circle's ends, and the circle becomes one of the ball face's
/// arcs.
fn into_grooves(work: &mut Body, original: &Body, uses: &[Vec<(usize, usize, usize, bool)>], ball: &mut Ball) -> Result<()> {
    let (c, r) = (ball.center, ball.radius);
    let tol = 1e-6 * (1.0 + r);
    let lost = || Error::Internal("a ball resting in a groove doesn't fit the faces round it".into());
    let start_of = |w: &Body, x: Coedge| if x.reversed { w.edges[x.edge].v1 } else { w.edges[x.edge].v0 };
    let end_of = |w: &Body, x: Coedge| if x.reversed { w.edges[x.edge].v0 } else { w.edges[x.edge].v1 };
    let ran_on: Vec<usize> = ball.contacts.iter().map(|x| x.0).collect();
    for g in ball.grooves.clone() {
        for u in &uses[g] {
            let f = u.0;
            let (li, ci) = work.faces[f]
                .loops
                .iter()
                .enumerate()
                .find_map(|(li, lp)| lp.iter().position(|x| x.edge == g).map(|ci| (li, ci)))
                .ok_or_else(lost)?;
            let n = work.faces[f].loops[li].len();
            let (prev, next) = (work.faces[f].loops[li][(ci + n - 1) % n], work.faces[f].loops[li][(ci + 1) % n]);
            if ran_on.contains(&f) {
                if end_of(work, prev) != start_of(work, next) {
                    return Err(lost());
                }
                work.faces[f].loops[li].remove(ci);
                continue;
            }
            // Each neighbour, cut back to where the ball touches it: a vertex that's already there, if one is.
            let cut_to = |work: &mut Body, x: Coedge, at_end: bool| -> Result<usize> {
                let e = work.edges[x.edge].clone();
                let (t, d) = e.curve.closest(c, e.t0, e.t1);
                if (d - r).abs() > tol {
                    return Err(lost());
                }
                let p = e.curve.eval(t);
                let at = if at_end { end_of(work, x) } else { start_of(work, x) };
                if work.vertices[at].dist(p) < tol {
                    return Ok(at);
                }
                let id = match ball.contacts.iter().find(|k| k.1.dist(p) < tol).and_then(|k| k.2) {
                    Some(id) => id,
                    None => work.add_vertex(p),
                };
                trim_edge(work, original, x.edge, at, id, p)?;
                Ok(id)
            };
            let a = cut_to(work, prev, true)?;
            let b = cut_to(work, next, false)?;
            let (pa, pb) = (work.vertices[a] - c, work.vertices[b] - c);
            let normal = pa.cross(pb);
            if normal.norm() < 1e-9 * r * r {
                return Err(lost());
            }
            let frame = Frame::new(c, normal, pa);
            let angle = pb.dot(frame.y).atan2(pb.dot(frame.x));
            let arc = Curve::Circle { frame, radius: r };
            // It has to lie on the groove.
            if (0..=4).any(|k| work.faces[f].surface.sdf(arc.eval(angle * k as f64 / 4.0)).abs() > tol) {
                return Err(lost());
            }
            let coedge = work.add_edge(arc, 0.0, angle, a, b);
            work.faces[f].loops[li][ci] = coedge;
            ball.arcs.push(coedge.flipped());
        }
    }
    Ok(())
}

/// Vertices where chains end together, each made a ball corner, or refused by name. Each comes with its vertex.
#[allow(clippy::type_complexity)]
#[allow(clippy::type_complexity)]
fn corners_of(body: &Body, chains: &[Chain], kind: Kind, laws: Option<&Laws>, at_vertex: &[Vec<usize>], uses: &[Vec<(usize, usize, usize, bool)>]) -> Result<(Vec<(usize, Ball)>, Vec<Mitre>, Vec<Pyramid>, Vec<Phantom>)> {
    // Each chain's open ends, with whether each is its finish. One chain can have both at one vertex.
    let mut ends: Vec<Vec<(usize, bool)>> = vec![Vec::new(); body.vertices.len()];
    for (i, c) in chains.iter().enumerate() {
        if !c.closed {
            ends[c.elements[0].start].push((i, false));
            ends[c.elements[c.elements.len() - 1].end].push((i, true));
        }
    }
    let mut balls = Vec::new();
    let mut mitres = Vec::new();
    let mut pyramids = Vec::new();
    let mut phantoms = Vec::new();
    for (v, here) in ends.iter().enumerate() {
        if here.len() < 2 {
            continue;
        }
        let refuse = |why: &str| Err(Error::Unsupported(format!("blended edges meeting at a corner {why}, which needs a corner blend this kernel doesn't have yet")).at(body.vertices[v]));
        // The end element of each chain here.
        let end_of = |&(i, at_finish): &(usize, bool)| -> Element {
            let els = &chains[i].elements;
            if at_finish {
                els[els.len() - 1]
            } else {
                els[0]
            }
        };
        // Where every edge is blended and nothing exact fits, what's between the chains' ends is filled. It can take nearly all
        // of an edge with nothing at its other end.
        let whole = here.len() == at_vertex[v].len() && here.iter().all(|x| here.iter().filter(|y| y.0 == x.0).count() == 1);
        let filled = |sizes: &[f64]| -> Result<(usize, Ball)> {
            let list: Vec<(Element, f64, f64)> = here
                .iter()
                .zip(sizes)
                .map(|(x, size)| {
                    let e = end_of(x);
                    let free = chains[x.0].elements.len() > 1 || ends[if e.start == v { e.end } else { e.start }].len() < 2;
                    (e, *size, if free { 0.75 } else { 0.45 })
                })
                .collect();
            let level = laws.is_none_or(|laws| {
                here.iter().all(|&(i, at_finish)| {
                    let Ok(law) = law_for(&chains[i], laws) else { return false };
                    let (k, s, next) = if at_finish { (chains[i].elements.len() - 1, 1.0, 1.0 - 1e-6) } else { (0, 0.0, 1e-6) };
                    (law.radius(k, next) - law.radius(k, s)).abs() < 1e-10 * law.radius(k, s)
                })
            });
            Ok((v, gap_at(body, v, &list, kind, level)?))
        };
        // Blends that each narrow to nothing here only touch.
        if here.iter().all(|x| vanishes_at(body, &end_of(x), v)) {
            continue;
        }
        if let [a, b] = here.as_slice() {
            if at_vertex[v].len() == 3 {
                let (ea, eb) = (end_of(a), end_of(b));
                let third = at_vertex[v].iter().copied().find(|&g| g != ea.edge && g != eb.edge);
                let shared = [ea.left, ea.right].into_iter().find(|f| *f == eb.left || *f == eb.right);
                let (Some(third), Some(shared)) = (third, shared) else {
                    return refuse("in a way this can't follow");
                };
                if !creases_near(body, uses, third, v, kind.size()) {
                    return refuse("where the edge left between them is smooth");
                }
                if side_of(body, &chains[a.0])? != side_of(body, &chains[b.0])? {
                    return refuse("where a convex one meets a concave one");
                }
                match kind {
                    Kind::Bevel(..) if (ea.left == shared) != (eb.left == shared) => return refuse("as chamfers with different distances on the face they share"),
                    Kind::Shaped(a, b, ..) if a != b && (ea.left == shared) != (eb.left == shared) => return refuse("as fillets with different radii on the face they share"),
                    _ => {}
                }
                mitres.push(Mitre {
                    vertex: v,
                    slight: false,
                    shared,
                    third_edge: third,
                    chains: [*a, *b],
                    q: Vec3::ZERO,
                    m: Vec3::ZERO,
                    at: [(0.0, 0.0); 2],
                    curve: None,
                    q_vertex: None,
                    m_vertex: None,
                    edge: None,
                    deeper: None,
                    k: Vec3::ZERO,
                    cap: None,
                    cap_face: 0,
                    k_vertex: None,
                    cap_edge: None,
                });
                continue;
            }
        }
        if let (Kind::Chamfer(_) | Kind::Ramp(_), [a, b, c]) = (kind, here.as_slice()) {
            if at_vertex[v].len() == 3 && here.iter().all(|x| here.iter().filter(|y| y.0 == x.0).count() == 1) {
                let list = [*a, *b, *c];
                let sides: Vec<f64> = list.iter().map(|x| side_of(body, &chains[x.0])).collect::<Result<_>>()?;
                if sides.iter().any(|s| *s != sides[0]) {
                    balls.push(filled(&[kind.size(); 3])?);
                    continue;
                }
                let mut pairs = Vec::new();
                for (i, j) in [(0, 1), (1, 2), (2, 0)] {
                    let (ei, ej) = (end_of(&list[i]), end_of(&list[j]));
                    let Some(face) = [ei.left, ei.right].into_iter().find(|f| *f == ej.left || *f == ej.right) else {
                        return refuse("in a way this can't follow");
                    };
                    pairs.push(Pair { a: i, b: j, face, q: Vec3::ZERO, at: (0.0, 0.0), curve: None, q_vertex: None, edge: None });
                }
                pyramids.push(Pyramid { vertex: v, chains: list, pairs, apex: Vec3::ZERO, apex_vertex: None });
                continue;
            }
        }
        let Kind::Fillet(largest) = kind else {
            if matches!(kind, Kind::Shaped(.., true)) && whole {
                balls.push(filled(&vec![kind.size(); here.len()])?);
                continue;
            }
            match kind {
                Kind::Bevel(..) => return refuse(&format!("where {} chamfers with two distances end", here.len())),
                Kind::Shaped(..) => return refuse(&format!("where {} fillets with two radii, or conic ones, end", here.len())),
                _ => {}
            }
            if whole {
                balls.push(filled(&vec![kind.size(); here.len()])?);
                continue;
            }
            return refuse("as chamfers");
        };
        // Where the radius varies, the ball's is what each chain's comes to at the corner, which has to be the same.
        let r = match laws {
            None => largest,
            Some(laws) => {
                let mut radii = Vec::with_capacity(here.len());
                for &(i, at_finish) in here {
                    let law = law_for(&chains[i], laws)?;
                    let n = chains[i].elements.len();
                    radii.push(if at_finish { law.radius(n - 1, 1.0) } else { law.radius(0, 0.0) });
                }
                if radii.iter().any(|x| (x - radii[0]).abs() > 1e-9 * radii[0]) {
                    if whole {
                        balls.push(filled(&radii)?);
                        continue;
                    }
                    let list: Vec<String> = radii.iter().map(|x| format!("{x}")).collect();
                    return refuse(&format!("with radii {} there, which a ball corner needs to be one", list.join(", ")));
                }
                radii[0]
            }
        };
        if here.len() >= 4 && whole {
            let sides: Vec<f64> = here.iter().map(|x| side_of(body, &chains[x.0])).collect::<Result<_>>()?;
            if sides.iter().any(|s| *s != sides[0]) {
                balls.push(filled(&vec![r; here.len()])?);
                continue;
            }
            let list: Vec<Element> = here.iter().map(end_of).collect();
            match many_at_corner(body, v, &list, r, sides[0], balls.len()) {
                Ok((corner_balls, corner_phantoms)) => {
                    balls.extend(corner_balls);
                    phantoms.extend(corner_phantoms);
                }
                // More than it can sort out, or no balls that fit.
                Err(why) => balls.push(filled(&vec![r; here.len()]).map_err(|_| why)?),
            }
            continue;
        }
        if here.len() != 3 || at_vertex[v].len() != 3 || here.iter().any(|x| here.iter().filter(|y| y.0 == x.0).count() > 1) {
            return refuse(&format!("where {} of its {} edges are blended", here.len(), at_vertex[v].len()));
        }
        let sides: Vec<f64> = here.iter().map(|x| side_of(body, &chains[x.0])).collect::<Result<_>>()?;
        if sides.iter().any(|s| *s != sides[0]) {
            balls.push(filled(&[r; 3])?);
            continue;
        }
        let side = sides[0];
        // The three faces around it.
        let mut faces: Vec<usize> = Vec::new();
        for &(i, _) in here {
            for e in &chains[i].elements {
                if e.start == v || e.end == v {
                    for f in [e.left, e.right] {
                        if !faces.contains(&f) {
                            faces.push(f);
                        }
                    }
                }
            }
        }
        let [a, b, c] = faces.as_slice() else {
            return refuse(&format!("among {} faces", faces.len()));
        };
        let center = ball_touching(body, [*a, *b, *c], body.vertices[v], r, side)
            .ok_or_else(|| Error::InvalidInput(format!("a fillet of radius {r} has no ball that fits the corner at ({:.4}, {:.4}, {:.4})", body.vertices[v].x, body.vertices[v].y, body.vertices[v].z)))?;
        let mut between: Vec<FaceTag> = faces.iter().map(|f| body.faces[*f].tag).collect();
        between.sort_unstable();
        between.dedup();
        let copies = faces.iter().map(|&f| &body.faces[f].origin.copies).max().cloned().unwrap_or_default();
        let contacts = faces.iter().map(|&f| (f, center - out_normal(&body.faces[f], center) * (side * r), None)).collect();
        balls.push((v, Ball { center, radius: r, side, contacts, arcs: Vec::new(), between, copies, grooves: Vec::new(), also: Vec::new(), ends: Vec::new(), gap: None }));
    }
    Ok((balls, mitres, pyramids, phantoms))
}

/// The ways to cut a polygon with corners `list` into triangles, each as its triangles.
fn triangulations(list: &[usize]) -> Vec<Vec<[usize; 3]>> {
    if list.len() < 3 {
        return vec![Vec::new()];
    }
    let (first, last) = (list[0], list[list.len() - 1]);
    let mut out = Vec::new();
    for k in 1..list.len() - 1 {
        for a in triangulations(&list[..=k]) {
            for b in triangulations(&list[k..]) {
                let mut t = vec![[first, list[k], last]];
                t.extend(a.iter().copied());
                t.extend(b.iter().copied());
                out.push(t);
            }
        }
    }
    out
}

/// A corner where four or more blends of radius `r` meet, every edge there blended. Seen from the corner, its faces go
/// round in a ring, a blend between each and the next. No one ball touches them all, in general: what balls inside reach
/// is the corner moved in by r, which has corners of three of its faces each, joined by short edges between faces that
/// aren't next to each other, and grown by the ball. So the corner is split into triangles of faces, each with the ball
/// touching its three, the one way round where each ball keeps clear of all the other faces. Each blend ends at the ball of
/// the triangle it's a side of, and where two triangles share a side that isn't a blend, a short blend between those two
/// faces runs from one's ball to the other's, along where the faces would meet. Balls that come out as one, as at the tip
/// of an even pyramid, are one ball, touching all of their faces. `first` is how many balls there are already.
fn many_at_corner(body: &Body, v: usize, list: &[Element], r: f64, side: f64, first: usize) -> Result<(Vec<(usize, Ball)>, Vec<Phantom>)> {
    let refuse = |why: &str| Error::Unsupported(format!("blended edges meeting at a corner {why}, which needs a corner blend this kernel doesn't have yet")).at(body.vertices[v]);
    let n = list.len();
    if n > 8 {
        return Err(refuse(&format!("{n} at once")));
    }
    let point = body.vertices[v];
    // The faces in order round the corner, and which blend is between each and the next.
    let mut faces = vec![list[0].left, list[0].right];
    let mut between = vec![0usize];
    let mut used = vec![false; n];
    used[0] = true;
    while faces.len() <= n {
        let last = faces[faces.len() - 1];
        let k = (0..n).find(|&k| !used[k] && (list[k].left == last || list[k].right == last)).ok_or_else(|| refuse("in a way this can't follow"))?;
        used[k] = true;
        faces.push(if list[k].left == last { list[k].right } else { list[k].left });
        between.push(k);
    }
    if faces[n] != faces[0] {
        return Err(refuse("in a way this can't follow"));
    }
    faces.pop();
    if (0..n).any(|i| faces[i + 1..].contains(&faces[i])) {
        return Err(refuse("where one face comes round twice"));
    }
    // Each triangle's ball, and how far it keeps clear of the corner's other faces.
    let tol = 1e-9 * (1.0 + r);
    let ball_of = |t: [usize; 3]| -> Option<(Vec3, f64)> {
        let c = ball_touching(body, [faces[t[0]], faces[t[1]], faces[t[2]]], point, r, side)?;
        let clear = (0..n).filter(|k| !t.contains(k)).map(|k| (out_sdf(&body.faces[faces[k]], c) - side * r) * side).fold(f64::INFINITY, f64::min);
        Some((c, clear))
    };
    let ring: Vec<usize> = (0..n).collect();
    let mut best: Option<(f64, Vec<[usize; 3]>, Vec<Vec3>)> = None;
    for t in triangulations(&ring) {
        let found: Option<Vec<(Vec3, f64)>> = t.iter().map(|x| ball_of(*x)).collect();
        let Some(found) = found else { continue };
        let worst = found.iter().map(|x| x.1).fold(f64::INFINITY, f64::min);
        if worst >= -tol && best.as_ref().is_none_or(|b| worst > b.0) {
            best = Some((worst, t, found.iter().map(|x| x.0).collect()));
        }
    }
    let Some((_, triangles, centers)) = best else {
        return Err(Error::InvalidInput(format!("a fillet of radius {r} has no ball that fits the corner at ({:.4}, {:.4}, {:.4})", point.x, point.y, point.z)));
    };
    // Triangles whose balls come out as one are one ball.
    let m = triangles.len();
    let mut group: Vec<usize> = (0..m).collect();
    let find = |group: &Vec<usize>, mut a: usize| {
        while group[a] != a {
            a = group[a];
        }
        a
    };
    let side_of_ring = |a: usize, b: usize| (a + 1) % n == b || (b + 1) % n == a;
    let shares = |x: [usize; 3], y: [usize; 3]| -> Option<(usize, usize)> {
        let common: Vec<usize> = x.iter().copied().filter(|a| y.contains(a)).collect();
        (common.len() == 2).then(|| (common[0], common[1]))
    };
    for i in 0..m {
        for j in i + 1..m {
            if shares(triangles[i], triangles[j]).is_some() && centers[i].dist(centers[j]) < 1e-7 * (1.0 + r) {
                let (a, b) = (find(&group, i), find(&group, j));
                group[a] = b;
            }
        }
    }
    let roots: Vec<usize> = (0..m).filter(|&i| find(&group, i) == i).collect();
    let index_of = |i: usize| first + roots.iter().position(|x| *x == find(&group, i)).unwrap_or(0);
    let mut balls = Vec::new();
    for &root in &roots {
        let members: Vec<usize> = (0..m).filter(|&i| find(&group, i) == root).collect();
        let center = members.iter().fold(Vec3::ZERO, |a, i| a + centers[*i]) / members.len() as f64;
        let mut touched: Vec<usize> = Vec::new();
        let mut ends = Vec::new();
        for &i in &members {
            for &k in &triangles[i] {
                if !touched.contains(&faces[k]) {
                    touched.push(faces[k]);
                }
            }
            for (a, b) in [(0, 1), (1, 2), (0, 2)] {
                let (x, y) = (triangles[i][a], triangles[i][b]);
                if side_of_ring(x, y) {
                    let k = if (x + 1) % n == y { x } else { y };
                    ends.push(list[between[k]].edge);
                }
            }
        }
        let mut tags: Vec<FaceTag> = touched.iter().map(|f| body.faces[*f].tag).collect();
        tags.sort_unstable();
        tags.dedup();
        let copies = touched.iter().map(|&f| &body.faces[f].origin.copies).max().cloned().unwrap_or_default();
        let contacts = touched.iter().map(|&f| (f, center - out_normal(&body.faces[f], center) * (side * r), None)).collect();
        balls.push((v, Ball { center, radius: r, side, contacts, arcs: Vec::new(), between: tags, copies, grooves: Vec::new(), also: Vec::new(), ends, gap: None }));
    }
    // A short blend along each side two triangles share that isn't a blend already, between two balls.
    let mut phantoms = Vec::new();
    for i in 0..m {
        for j in i + 1..m {
            let Some((a, b)) = shares(triangles[i], triangles[j]) else { continue };
            if side_of_ring(a, b) || find(&group, i) == find(&group, j) {
                continue;
            }
            let (fa, fb) = (faces[a], faces[b]);
            let (from, to) = (index_of(i), index_of(j));
            let (c0, c1) = (balls[from - first].1.center, balls[to - first].1.center);
            let d = (c1 - c0).normalized();
            let (na, nb) = (out_normal(&body.faces[fa], point), out_normal(&body.faces[fb], point));
            // Convex, it turns from left to right the way it runs, seen from outside, and concave the other way.
            let (left, right) = if (na.cross(nb).dot(d) > 0.0) == (side < 0.0) { (fa, fb) } else { (fb, fa) };
            let (t0, t1) = ((c0 - point).dot(d), (c1 - point).dot(d));
            phantoms.push(Phantom { left, right, from, to, start: point + d * (t0 - r), end: point + d * (t1 + r) });
        }
    }
    Ok((balls, phantoms))
}

/// Where two curves cross, as parameters along each and the point, by Gauss-Newton from a start on each. Each gives its
/// point and derivative. None if they don't come within `gap` of each other there.
fn cross_curves(f: &dyn Fn(f64) -> (Vec3, Vec3), g: &dyn Fn(f64) -> (Vec3, Vec3), s0: f64, t0: f64, gap: f64) -> Option<(f64, f64, Vec3)> {
    let (mut s, mut t) = (s0, t0);
    for _ in 0..60 {
        let ((p, dp), (q, dq)) = (f(s), g(t));
        let r = p - q;
        // Normal equations for [dp, -dq] (ds, dt) = -r.
        let (a, b, c) = (dp.dot(dp), -dp.dot(dq), dq.dot(dq));
        let (x, y) = (-dp.dot(r), dq.dot(r));
        let det = a * c - b * b;
        if det.abs() < 1e-14 * (a * c).max(1e-300) {
            return None;
        }
        let (ds, dt) = ((x * c - b * y) / det, (a * y - b * x) / det);
        s += ds;
        t += dt;
        if !(s.is_finite() && t.is_finite()) {
            return None;
        }
        if ds.abs() * dp.norm() + dt.abs() * dq.norm() < 1e-13 {
            break;
        }
    }
    let ((p, _), (q, _)) = (f(s), g(t));
    (p.dist(q) <= gap).then_some((s, t, (p + q) * 0.5))
}

/// One side of a patch, `u` fixed, as a point and its derivative along `v`, kept to its range.
fn along(p: &Patch, u: f64, range: (f64, f64)) -> impl Fn(f64) -> (Vec3, Vec3) + '_ {
    move |v: f64| {
        let (q, _, dv) = p.derivs(u, v.clamp(range.0, range.1));
        (q, dv)
    }
}

/// Where three chamfered chains meet at a corner: the apex, on all three of their surfaces, and for each pair, where their
/// sides on the face they share cross, and the curve from there to the apex.
fn meet_three(body: &Body, chains: &[Chain], fitted: &[Fitted], p: &mut Pyramid, kind: Kind) -> Result<()> {
    let corner = body.vertices[p.vertex];
    let refuse = |why: &str| Error::Unsupported(format!("three chamfers meeting at the corner at ({:.4}, {:.4}, {:.4}) {why}", corner.x, corner.y, corner.z));
    let surface = |k: usize| -> &Surface {
        let (i, at_finish) = p.chains[k];
        let s = &fitted[i].surfaces;
        &s[if at_finish { s.len() - 1 } else { 0 }]
    };
    // The apex, from the corner.
    let mut x = corner;
    let mut found = false;
    for _ in 0..60 {
        let f: Vec<f64> = (0..3).map(|k| surface(k).sdf(x)).collect();
        if f.iter().all(|v| v.abs() < 1e-12) {
            found = true;
            break;
        }
        let Some(step) = solve3(surface(0).normal(x), surface(1).normal(x), surface(2).normal(x), f[0], f[1], f[2]) else { break };
        x -= step;
    }
    if !found || x.dist(corner) > 16.0 * kind.size() {
        return Err(refuse("don't meet at one point near it"));
    }
    p.apex = x;
    for k in 0..p.pairs.len() {
        let (a, b, face) = (p.pairs[k].a, p.pairs[k].b, p.pairs[k].face);
        // Each one's side on the shared face, and where along it the corner is.
        let side = |which: usize| -> (&Patch, f64, f64, (f64, f64)) {
            let (i, at_finish) = p.chains[which];
            let els = &chains[i].elements;
            let e = if at_finish { &els[els.len() - 1] } else { &els[0] };
            let patch = fitted[i].patch_at(at_finish);
            (patch, if e.left == face { 0.0 } else { 1.0 }, fitted[i].at_vertex(at_finish), patch.domain().1)
        };
        let (pa, ua, va0, da) = side(a);
        let (pb, ub, vb0, db) = side(b);
        let (va, vb, q) = cross_curves(&along(pa, ua, da), &along(pb, ub, db), va0, vb0, 4.0 * FIT).ok_or_else(|| refuse("have sides that don't cross"))?;
        if !(va > da.0 && va < da.1 && vb > db.0 && vb < db.1) {
            return Err(Error::InvalidInput(format!("{}: there isn't room for the corner", too_big(kind))));
        }
        if !(fits_out_to(body, pa, ua, face, va0, va, kind.size()) && fits_out_to(body, pb, ub, face, vb0, vb, kind.size())) {
            return Err(Error::NearDegenerate(format!("{}: it doesn't keep to its faces as far past the corner as it meets the others", too_big(kind))));
        }
        let points = trace_between(surface(a), surface(b), q, p.apex).ok_or_else(|| Error::NearDegenerate(format!("{}: where it meets the others at a corner couldn't be traced", too_big(kind))))?;
        let pair = &mut p.pairs[k];
        pair.q = q;
        pair.at = (va, vb);
        pair.curve = Some(sampled_from_points(points, surface(a), surface(b))?);
    }
    Ok(())
}

/// Points where two surfaces meet, from one point on both to another, in planes across the way between, each found from
/// the last. None where it can't be followed.
fn trace_between(a: &Surface, b: &Surface, from: Vec3, to: Vec3) -> Option<Vec<Vec3>> {
    trace_in_steps(a, b, from, to, 16)
}

fn trace_in_steps(a: &Surface, b: &Surface, from: Vec3, to: Vec3, across: usize) -> Option<Vec<Vec3>> {
    let chord = to - from;
    let d = chord.normalized();
    let mut points = vec![from];
    let mut x = from;
    for k in 1..across {
        let g = from + chord * (k as f64 / across as f64);
        x += chord / across as f64;
        let mut done = false;
        for _ in 0..40 {
            let (fa, fb, fd) = (a.sdf(x), b.sdf(x), d.dot(x - g));
            if fa.abs().max(fb.abs()).max(fd.abs()) < 1e-12 {
                done = true;
                break;
            }
            x -= solve3(a.normal(x), b.normal(x), d, fa, fb, fd)?;
        }
        if !done || x.dist(g) > chord.norm() {
            return None;
        }
        points.push(x);
    }
    points.push(to);
    Some(points)
}

/// How far past a chain's end, in its radius or distance, the fit is held to `FIT` while fitting. A corner that meets the
/// other further out checks the fit out to there with `fits_out_to`.
const PAST_CHECKED: f64 = 1.0;

/// Whether one side of a chain's patch, `u` fixed, is within the fit of its face from where the fit was checked past the
/// end, at `vertex` plus or minus `PAST_CHECKED` times `size`, out to `to`. Nearer in than that, it was checked already.
fn fits_out_to(body: &Body, patch: &Patch, u: f64, face: usize, vertex: f64, to: f64, size: f64) -> bool {
    let reach = PAST_CHECKED * size;
    if (to - vertex).abs() <= reach {
        return true;
    }
    let from = vertex + reach * (to - vertex).signum();
    let surface = &body.faces[face].surface;
    (0..=64).all(|k| surface.sdf(patch.eval(u, from + (to - from) * k as f64 / 64.0)).abs() <= 2.0 * FIT)
}

/// The curve where two surfaces meet, through traced points from one given end to the other. Followed on both surfaces as
/// usual, unless they meet so nearly tangentially that following them moves its ends off the points it was asked to run
/// between, as where a corner's third edge is only a little sharp: then a spline through the points, which ends exactly
/// there and is as close to both as the points are.
fn meeting_curve(points: Vec<Vec3>, x: &Surface, y: &Surface) -> Result<Curve> {
    let (first, last) = (points[0], points[points.len() - 1]);
    let followed = sampled_from_points(points.clone(), x, y)?;
    let (t0, t1) = match &followed {
        Curve::Sampled(c) => (0.0, (c.points.len() - 1) as f64),
        _ => return Ok(followed),
    };
    let off = followed.eval(t0).dist(first).max(followed.eval(t1).dist(last));
    if off <= 1e-9 * (1.0 + first.norm().max(last.norm())) {
        return Ok(followed);
    }
    Ok(Curve::Spline(Arc::new(Spline::through(&points)?)))
}

/// Where two chains meeting at a mitre cut each other: from where their sides on the face they share cross, to where their
/// other sides reach the third edge, which at a regular corner they do at one point.
fn meet(body: &Body, chains: &[Chain], fitted: &[Fitted], m: &mut Mitre, kind: Kind) -> Result<()> {
    let corner = body.vertices[m.vertex];
    let refuse = |why: &str| Error::Unsupported(format!("two blends meeting at the corner at ({:.4}, {:.4}, {:.4}) {why}", corner.x, corner.y, corner.z));
    // Each chain's patch at this end, which side of it is on the shared face, and where along it the corner is.
    let info = |k: usize| -> (&Patch, f64, f64, (f64, f64)) {
        let (i, at_finish) = m.chains[k];
        let els = &chains[i].elements;
        let e = if at_finish { &els[els.len() - 1] } else { &els[0] };
        let patch = fitted[i].patch_at(at_finish);
        (patch, if e.left == m.shared { 0.0 } else { 1.0 }, fitted[i].at_vertex(at_finish), patch.domain().1)
    };
    let (pa, ua, va0, da) = info(0);
    let (pb, ub, vb0, db) = info(1);
    let gap = 4.0 * FIT;
    // Where the two chains carry on smoothly from each other and the ball at the corner already touches all three faces,
    // as by a loft's rail that's square to the rim, their sides on the face they share only touch there.
    let touching = || -> Option<(f64, f64, Vec3)> {
        let (p, q) = (pa.eval(ua, va0), pb.eval(ub, vb0));
        (p.dist(q) <= gap).then_some((va0, vb0, (p + q) * 0.5))
    };
    let (va_q, vb_q, q) = cross_curves(&along(pa, ua, da), &along(pb, ub, db), va0, vb0, gap).or_else(touching).ok_or_else(|| refuse("have sides on the face they share that don't cross"))?;
    let c = &body.edges[m.third_edge];
    let tc = if c.v0 == m.vertex { c.t0 } else { c.t1 };
    let on_c = |t: f64| -> (Vec3, Vec3) { (c.curve.eval(t), c.curve.derivative(t)) };
    let (va_m, ta, ma) = cross_curves(&along(pa, 1.0 - ua, da), &on_c, va0, tc, gap).ok_or_else(|| refuse("has a side that doesn't reach the edge left sharp"))?;
    let (vb_m, tb, mb) = cross_curves(&along(pb, 1.0 - ub, db), &on_c, vb0, tc, gap).ok_or_else(|| refuse("has a side that doesn't reach the edge left sharp"))?;
    let inside = |x: f64, r: (f64, f64)| x > r.0 + 1e-9 && x < r.1 - 1e-9;
    if !(inside(va_q, da) && inside(vb_q, db) && inside(va_m, da) && inside(vb_m, db)) {
        return Err(Error::InvalidInput(format!("{}: there isn't room for the corner where it meets the other", too_big(kind))));
    }
    if !(ta.min(tb) > c.t0 && ta.max(tb) < c.t1) {
        return Err(Error::InvalidInput(format!("{}: it uses up the whole of the edge left sharp at its corner", too_big(kind))));
    }
    // Where they meet further past their ends than the fit was held to, it has to hold out to there too.
    let other = |k: usize| -> usize {
        let (i, at_finish) = m.chains[k];
        let els = &chains[i].elements;
        let e = if at_finish { &els[els.len() - 1] } else { &els[0] };
        if e.left == m.shared {
            e.right
        } else {
            e.left
        }
    };
    let size = kind.size();
    let held = fits_out_to(body, pa, ua, m.shared, va0, va_q, size)
        && fits_out_to(body, pb, ub, m.shared, vb0, vb_q, size)
        && fits_out_to(body, pa, 1.0 - ua, other(0), va0, va_m, size)
        && fits_out_to(body, pb, 1.0 - ub, other(1), vb0, vb_m, size);
    if !held {
        return Err(Error::NearDegenerate(format!("{}: it doesn't keep to its faces as far past the corner as it meets the other", too_big(kind))));
    }
    let (sa, sb) = (&fitted[m.chains[0].0].surfaces, &fitted[m.chains[1].0].surfaces);
    let (sa, sb) = (&sa[if m.chains[0].1 { sa.len() - 1 } else { 0 }], &sb[if m.chains[1].1 { sb.len() - 1 } else { 0 }]);
    // Where the third edge is hardly a crease, and bends inwards, the two run almost side by side: where they cut each other
    // comes out somewhere else than at the edge, and tracing it ends in a jump to there. What belongs there is a piece where
    // the ball rolls round the edge, which this doesn't make.
    let smooth = |points: &[Vec3]| -> bool {
        points.windows(3).all(|w| {
            let (a, b) = (w[1] - w[0], w[2] - w[1]);
            a.dot(b) > 0.9 * a.norm() * b.norm()
        })
    };
    let runs_smoothly = |c: &Curve| -> bool {
        let Curve::Sampled(s) = c else { return true };
        smooth(&s.points)
    };
    let traced = |x: &Surface, y: &Surface, from: Vec3, to: Vec3, has_to_run_smoothly: bool| -> Result<Curve> {
        let points = trace_between(x, y, from, to).ok_or_else(|| Error::NearDegenerate(format!("{}: where it meets the other at a corner couldn't be traced", too_big(kind))))?;
        let can_be_smooth = has_to_run_smoothly && smooth(&points);
        let curve = meeting_curve(points, x, y)?;
        // A spline through that few points can be further off the two between them than an edge may be. Then it takes more.
        // And so it does where the points run smoothly but following the two goes back and forth, as it can by a hair where
        // they start out tangent to each other, on the face they share.
        let off = |c: &Curve, n: usize| -> f64 {
            let Curve::Spline(s) = c else { return 0.0 };
            let (t0, t1) = s.domain();
            (0..=n).map(|k| c.eval(t0 + (t1 - t0) * k as f64 / n as f64)).map(|p| x.sdf(p).abs().max(y.sdf(p).abs())).fold(0.0, f64::max)
        };
        if off(&curve, 4) <= crate::validate::GEOM_TOL.max(1.5 * body.tolerance) && !(can_be_smooth && !runs_smoothly(&curve)) {
            return Ok(curve);
        }
        for across in [64, 256] {
            let Some(finer) = trace_in_steps(x, y, from, to, across).and_then(|points| Spline::through(&points).ok()) else { break };
            let finer = Curve::Spline(Arc::new(finer));
            if off(&finer, 4 * across) <= FIT {
                return Ok(finer);
            }
        }
        Ok(curve)
    };
    let side_by_side = || refuse("run almost side by side there, as the edge left sharp between them hardly bends near it, and where they cut each other doesn't come out at that edge. That needs a corner piece this kernel doesn't have");
    m.q = q;
    if ma.dist(mb) <= 2.0 * gap {
        // Regular: both reach the third edge at one point, M, and the curve where they meet runs from Q to it.
        let mm = (ma + mb) * 0.5;
        let curve = traced(sa, sb, q, mm, true)?;
        if !runs_smoothly(&curve) {
            return Err(side_by_side());
        }
        m.curve = Some(curve);
        m.m = mm;
        m.k = mm;
        m.at = [(va_q, va_m), (vb_q, vb_m)];
        return Ok(());
    }
    // Not regular: the one that reaches further down the third edge has its end cut across the other's other face too.
    let deeper = if mb.dist(corner) > ma.dist(corner) { 1 } else { 0 };
    let shallow = 1 - deeper;
    let (ps, us, vs_m, ds) = if shallow == 0 { (pa, 1.0 - ua, va_m, da) } else { (pb, 1.0 - ub, vb_m, db) };
    let (pd, dd) = if deeper == 0 { (pa, da) } else { (pb, db) };
    // K: where the shallower one's side on its other face meets the deeper one's surface.
    let start = ps.eval(us, vs_m);
    let foot = pd.foot(start);
    let (mut v, mut u, mut w) = (vs_m, foot.u, foot.v);
    let mut met = false;
    for _ in 0..60 {
        let (p, _, dv) = ps.derivs(us, v.clamp(ds.0, ds.1));
        let (q2, du2, dw2) = pd.derivs(u.clamp(0.0, 1.0), w.clamp(dd.0, dd.1));
        let f = p - q2;
        if f.norm() < 1e-12 {
            met = true;
            break;
        }
        // Columns dv, -du2, -dw2 times the step make -f.
        let (c1, c2, c3) = (dv, -du2, -dw2);
        let det = c1.dot(c2.cross(c3));
        if det.abs() < 1e-14 {
            break;
        }
        v += (-f).dot(c2.cross(c3)) / det;
        u += c1.dot((-f).cross(c3)) / det;
        w += c1.dot(c2.cross(-f)) / det;
    }
    if !(met && u > 1e-6 && u < 1.0 - 1e-6 && v > ds.0 && v < ds.1 && w > dd.0 && w < dd.1) {
        return Err(refuse("have sides that don't cut each other where they should"));
    }
    let k = ps.eval(us, v);
    let (i, at_finish) = m.chains[shallow];
    let els = &chains[i].elements;
    let e = if at_finish { &els[els.len() - 1] } else { &els[0] };
    m.cap_face = if e.left == m.shared { e.right } else { e.left };
    let (s_shallow, s_deeper) = if shallow == 0 { (sa, sb) } else { (sb, sa) };
    let mm = if deeper == 0 { ma } else { mb };
    let curve = traced(s_shallow, s_deeper, q, k, true)?;
    if !runs_smoothly(&curve) {
        return Err(side_by_side());
    }
    m.curve = Some(curve);
    m.cap = Some(traced(s_deeper, &body.faces[m.cap_face].surface, k, mm, false)?);
    m.m = mm;
    m.k = k;
    m.deeper = Some(deeper);
    let at = [(va_q, va_m), (vb_q, vb_m)];
    m.at[deeper] = at[deeper];
    m.at[shallow] = (at[shallow].0, v);
    let _ = (ta, tb);
    Ok(())
}

/// The face of a ball corner, from the arcs the chains stopped at, each run the other way from how its chain's face runs it.
fn ball_face(work: &Body, ball: &Ball, feature: u32) -> Result<Face> {
    let ends = |c: &Coedge| -> (usize, usize) {
        let e = &work.edges[c.edge];
        if c.reversed {
            (e.v1, e.v0)
        } else {
            (e.v0, e.v1)
        }
    };
    let mut left: Vec<Coedge> = ball.arcs.clone();
    if left.len() < 2 || (ball.grooves.is_empty() && left.len() < 3) {
        return Err(Error::Internal(format!("a ball corner has {} arcs", left.len())));
    }
    let mut lp = vec![left.remove(0)];
    while !left.is_empty() {
        let (_, to) = ends(&lp[lp.len() - 1]);
        let k = left.iter().position(|c| ends(c).0 == to).ok_or_else(|| Error::Internal("a ball corner's arcs don't join up".into()))?;
        lp.push(left.remove(k));
    }
    if ends(&lp[lp.len() - 1]).1 != ends(&lp[0]).0 {
        return Err(Error::Internal("a ball corner's arcs don't close".into()));
    }
    // With its poles and seam away from the corner: the middle of the three contacts is on its equator.
    let middle = ball.contacts.iter().fold(Vec3::ZERO, |s, c| s + (c.1 - ball.center).normalized()).normalized();
    let frame = Frame::new(ball.center, middle.any_perpendicular(), middle);
    let surface = Surface::Sphere { frame, radius: ball.radius };
    let flipped = ball.side > 0.0;
    let chart = work.fit_face_chart(&surface, flipped, std::slice::from_ref(&lp));
    let origin = FaceOrigin { copies: ball.copies.clone(), between: ball.between.clone(), also: Vec::new() };
    Ok(Face { surface, flipped, chart, loops: vec![lp], tag: FaceTag { feature, slot: SLOT_SEG_BASE + 1 }, origin })
}

/// Splits an edge a blend rides on: it keeps the part before where riding starts, a new edge takes the part after where it
/// stops, and the middle is the blend's piece. The far face takes the three in its place; the near face, whose side the
/// blend was on, takes the two outer parts, and its loops are joined up again round the blend's side.
fn ride_apart(work: &mut Body, uses: &[Vec<(usize, usize, usize, bool)>], pieces: &[&Ridden]) -> Result<()> {
    let (first, last) = (pieces[0], pieces[pieces.len() - 1]);
    if pieces.windows(2).any(|w| w[0].ends.1 != w[1].ends.0) || pieces.iter().any(|p| p.face != first.face) {
        return Err(Error::InvalidInput("a blend rides on an edge in pieces that don't join up".into()));
    }
    let r = Ridden { edge: first.edge, piece: first.piece, t: (first.t.0, last.t.1), ends: (first.ends.0, last.ends.1), face: first.face };
    let e = work.edges[r.edge].clone();
    if !(r.t.0 > e.t0 && r.t.1 < e.t1) {
        return Err(Error::InvalidInput("a blend rides on all of an edge, which would take reshaping the faces beside it".into()));
    }
    let after = work.add_edge(e.curve.clone(), r.t.1, e.t1, r.ends.1, e.v1).edge;
    {
        let g = &mut work.edges[r.edge];
        g.t1 = r.t.0;
        g.v1 = r.ends.0;
    }
    // The faces of the edge: the near one is the one the blend's side would have been on.
    let faces: Vec<usize> = uses[r.edge].iter().map(|u| u.0).collect();
    let near = r.face;
    if !faces.contains(&near) {
        return Err(Error::Internal("a ridden edge isn't on the face the blend's side is on".into()));
    }
    for &f in &faces {
        let takes_middle = f != near;
        for lp in &mut work.faces[f].loops {
            if let Some(i) = lp.iter().position(|c| c.edge == r.edge) {
                let c = lp[i];
                let parts: Vec<Coedge> = if !c.reversed {
                    let mut v = vec![Coedge { edge: r.edge, reversed: false }];
                    if takes_middle {
                        v.extend(pieces.iter().map(|p| Coedge { edge: p.piece, reversed: false }));
                    }
                    v.push(Coedge { edge: after, reversed: false });
                    v
                } else {
                    let mut v = vec![Coedge { edge: after, reversed: true }];
                    if takes_middle {
                        v.extend(pieces.iter().rev().map(|p| Coedge { edge: p.piece, reversed: true }));
                    }
                    v.push(Coedge { edge: r.edge, reversed: true });
                    v
                };
                lp.splice(i..=i, parts);
                break;
            }
        }
    }
    reloop(work, near)
}

/// Puts a face's coedges back into loops, by where each ends and the next starts, the largest loop first.
fn reloop(work: &mut Body, f: usize) -> Result<()> {
    let start = |c: Coedge, w: &Body| if c.reversed { w.edges[c.edge].v1 } else { w.edges[c.edge].v0 };
    let end = |c: Coedge, w: &Body| if c.reversed { w.edges[c.edge].v0 } else { w.edges[c.edge].v1 };
    let mut left: Vec<Coedge> = work.faces[f].loops.iter().flatten().copied().collect();
    let mut loops: Vec<Vec<Coedge>> = Vec::new();
    while !left.is_empty() {
        let mut lp = vec![left.remove(0)];
        loop {
            let at = end(lp[lp.len() - 1], work);
            if at == start(lp[0], work) {
                break;
            }
            let next: Vec<usize> = (0..left.len()).filter(|&k| start(left[k], work) == at).collect();
            let [k] = next.as_slice() else {
                return Err(Error::NearDegenerate(format!("a blend's face doesn't join up into loops: {} ways on from a vertex", next.len())));
            };
            lp.push(left.remove(*k));
        }
        loops.push(lp);
    }
    // The outer loop first, as the largest.
    let size = |lp: &Vec<Coedge>, w: &Body| -> f64 {
        let mut b = Aabb::EMPTY;
        for c in lp {
            let e = &w.edges[c.edge];
            for k in 0..=8 {
                b.add(e.curve.eval(e.t0 + (e.t1 - e.t0) * k as f64 / 8.0));
            }
        }
        b.diagonal()
    };
    loops.sort_by(|a, b| size(b, work).total_cmp(&size(a, work)));
    work.faces[f].loops = loops;
    Ok(())
}

/// A stretch of a new face, to check that it's where a blend belongs.
struct Placed {
    patch: Arc<Patch>,
    from: f64,
    to: f64,
    side: f64,
}

/// Fillets edges by this route even where an exact one exists, which is how the exact ones can check it.
pub fn fillet_fitted(body: &Body, edges: &[usize], radius: f64, feature: u32) -> Result<Body> {
    blend(body, edges, Kind::Fillet(radius), &Firsts::default(), feature)
}

/// Fillets one chain of edges with a ball that rolls over whatever it comes to, even where another way would do, which is how
/// those can check it.
pub fn fillet_rolled(body: &Body, edges: &[usize], radius: f64, feature: u32) -> Result<Body> {
    blend_rolling(body, edges, radius, feature)
}

/// Chamfers edges by this route even where an exact one exists.
pub fn chamfer_fitted(body: &Body, edges: &[usize], distance: f64, feature: u32) -> Result<Body> {
    blend(body, edges, Kind::Chamfer(distance), &Firsts::default(), feature)
}

#[allow(clippy::too_many_arguments)]
fn fit_chain(
    body: &Body,
    index: &Index,
    chain: &Chain,
    kind: Kind,
    laws: Option<&Laws>,
    uses: &[Vec<(usize, usize, usize, bool)>],
    at_vertex: &[Vec<usize>],
    balls: &[(usize, Ball)],
    mitres: &[Mitre],
    pyramids: &[Pyramid],
    tries: Tries,
    even: Option<Afresh>,
    quick: bool,
) -> Result<Fitted> {
    let els = &chain.elements;
    let size = kind.size();
    // Convex or concave, the same all the way along.
    let side = side_of(body, chain)?;

    // Where the radius comes to nothing at an end, the blend narrows to the vertex there.
    let end_radius = laws.map(|m| law_for(chain, m)).transpose()?.map(|l| (l.radius(0, 0.0), l.radius(els.len() - 1, 1.0)));
    let finish_at = |vertex: usize, e: &Element| -> Result<Finish> {
        let none_left = end_radius.is_some_and(|(a, z)| if vertex == els[0].start && e.edge == els[0].edge && !chain.closed { a <= 0.0 } else { z <= 0.0 && vertex == els[els.len() - 1].end });
        if vanishes_at(body, e, vertex) || none_left {
            return Ok(Finish::Point);
        }
        if let Some(k) = balls.iter().position(|(v, b)| (*v == vertex && (b.ends.is_empty() || b.ends.contains(&e.edge))) || b.also.contains(&vertex)) {
            return Ok(Finish::Ball(k));
        }
        let on_two = || end_on_two(body, at_vertex, uses, vertex, e).filter(|_| tries.on_two && !mitres.iter().any(|m| m.vertex == vertex) && !pyramids.iter().any(|p| p.vertex == vertex));
        let end = end_at(body, at_vertex, uses, vertex, e).or_else(|why| on_two().ok_or(why))?;
        if let Some(k) = pyramids.iter().position(|p| p.vertex == vertex) {
            return Ok(Finish::Pyramid(k, end));
        }
        match mitres.iter().position(|m| m.vertex == vertex) {
            Some(k) => Ok(Finish::Mitre(k, end)),
            None => Ok(Finish::Cut(end)),
        }
    };
    let (start_end, finish_end) = if chain.closed {
        (None, None)
    } else {
        let (a, z) = (&els[0], &els[els.len() - 1]);
        (Some(finish_at(a.start, a)?), Some(finish_at(z.end, z)?))
    };
    // How much of each element it runs along: all of it, except where it stops short of a ball corner.
    let mut bounds: Vec<(f64, f64)> = vec![(0.0, 1.0); els.len()];
    let stop_at_ball = |k: usize, e: &Element, from_end: bool| -> Result<f64> {
        let too_tight = || Error::InvalidInput(format!("{}: there's no room for its corner", too_big(kind))).at(body.vertices[if from_end { e.end } else { e.start }]);
        if let Some(gap) = &balls[k].1.gap {
            return gap.stop(body, e, from_end).ok_or_else(too_tight);
        }
        let c = balls[k].1.center;
        // Along a straight edge, the ball can be past the edge's end, where corners are close together and the faces
        // meet at a slant: the blend runs on along the edge's line to it. Whether there's room between the two ends is
        // seen below.
        if let Curve::Line { .. } = body.edges[e.edge].curve {
            let (a, b) = (e.point(body, 0.0), e.point(body, 1.0));
            let s = (c - a).dot(b - a) / (b - a).norm2();
            if (-1.0..=2.0).contains(&s) {
                return Ok(s);
            }
        }
        station_through(body, e, c, from_end).filter(|s| *s > 1e-6 && *s < 1.0 - 1e-6).ok_or_else(too_tight)
    };
    // A ball resting in a groove is where the chain's own end is.
    if let Some(Finish::Ball(k)) = &start_end {
        if balls[*k].1.grooves.is_empty() {
            bounds[0].0 = stop_at_ball(*k, &els[0], false)?;
        }
    }
    if let Some(Finish::Ball(k)) = &finish_end {
        let l = els.len() - 1;
        if balls[*k].1.grooves.is_empty() {
            bounds[l].1 = stop_at_ball(*k, &els[l], true)?;
        }
    }
    if let Some(i) = bounds.iter().position(|(lo, hi)| !(hi - lo > 1e-6)) {
        return Err(Error::InvalidInput(format!("{}: its corners leave no room for it", too_big(kind))).at(els[i].point(body, 0.5)));
    }
    // Vertices along the way may only have seams besides the chain's own edges.
    let in_chain = |g: usize| els.iter().any(|e| e.edge == g);
    let joints: Vec<usize> = if chain.closed { (0..els.len()).collect() } else { (1..els.len()).collect() };
    let crease = || Error::Unsupported("a blended edge passing a vertex where a sharp edge meets it, which it can't be split at, needs a corner blend this kernel doesn't have".into());
    let reach = kind.size();
    for &j in &joints {
        let v = els[j].start;
        for &g in &at_vertex[v] {
            if in_chain(g) {
                continue;
            }
            // Smooth at the vertex isn't enough: the ball touches a little way along, and rolling over a crease there
            // is a corner too, as on the rails of a loft that are only smooth right at the end. Chains are split at such
            // places to meet in a mitre, except where the radius varies.
            if creases_near(body, uses, g, v, reach) {
                return Err(crease().at(body.vertices[v]));
            }
        }
    }

    // Stations, doubling until the fit holds.
    let lengths: Vec<f64> = els.iter().map(|e| (0..8).map(|k| e.point(body, k as f64 / 8.0).dist(e.point(body, (k + 1) as f64 / 8.0))).sum::<f64>()).collect();
    // The faces a ball by an element can be touching: its own, and those of the elements near it along the chain, since by
    // a joint it can be touching the next one along. Only near ones: a chain split at a crease can come back round to the
    // face across it, and a ball by that end mustn't take that face for its own.
    let gap_between = |i: usize, k: usize| -> f64 {
        let n = els.len();
        let forward = |a: usize, b: usize| -> f64 { (1..(b + n - a) % n).map(|j| lengths[(a + j) % n]).sum() };
        if chain.closed {
            forward(i, k).min(forward(k, i))
        } else if k > i {
            lengths[i + 1..k].iter().sum()
        } else {
            lengths[k + 1..i].iter().sum()
        }
    };
    let near_faces = |i: usize, left: bool| -> Vec<usize> {
        let mut list: Vec<usize> = Vec::new();
        for (k, e) in els.iter().enumerate() {
            let f = if left { e.left } else { e.right };
            if (k == i || gap_between(i, k) < 4.0 * size) && !list.contains(&f) {
                list.push(f);
            }
        }
        list
    };
    // The current element's face first, for where a point is equally on two.
    let solver_at = |e: &Element| {
        let i = els.iter().position(|x| x.edge == e.edge).unwrap_or(0);
        let mut lefts = near_faces(i, true);
        let mut rights = near_faces(i, false);
        lefts.sort_by_key(|f| *f != e.left);
        rights.sort_by_key(|f| *f != e.right);
        Solver { lefts, rights, kind, side, body, index, walk: quick.then(Walk::default) }
    };
    // Past an open end, on the end element's own faces as they carry on.
    let solver_past = |e: &Element, kind: Kind| Solver { lefts: vec![e.left], rights: vec![e.right], kind, side, body, index, walk: quick.then(Walk::default) };
    // Where a side settles onto the face across an end beside the end itself, it runs to there: short of the end, or on past it.
    let mut on_by = [0.0; 2];
    if tries.beside_the_end {
        for (k, finish) in [(0, &start_end), (1, &finish_end)] {
            let (Some(Finish::Cut(end)), i) = (finish, if k == 0 { 0 } else { els.len() - 1 }) else { continue };
            let e = &els[i];
            let Some(s) = settled_at(body, &solver_past(e, kind), uses, e, end, k == 1, size, lengths[i]) else { continue };
            // A traced edge's direction right at its end can be a little off, and then it's a hair past.
            let hair = 1e-4 * size / lengths[i].max(1e-12);
            if (-hair..=1.0 + hair).contains(&s) {
                if k == 0 { bounds[i].0 = s } else { bounds[i].1 = s }
            } else {
                on_by[k] = (if k == 0 { -s } else { s - 1.0 }) * lengths[i];
            }
        }
    }
    let bounds = bounds;
    // Where it isn't the same all along, what it is at each place.
    let law = laws.map(|m| law_for(chain, m)).transpose()?;
    // Where the chain stops short of a ball corner, its radius gets to its value at the corner there, at the ball.
    let law_s = |i: usize, s: f64| -> f64 {
        let (lo, hi) = bounds[i];
        ((s - lo) / (hi - lo)).clamp(0.0, 1.0)
    };
    let kind_at = |i: usize, s: f64| -> Kind { law.as_ref().map_or(kind, |l| kind.sized(l.radius(i, law_s(i, s)))) };
    // Where an element's own normal planes fold over before they reach the ball, its stations go by the path of the
    // ball's centre instead. With one radius all along the element, and the whole of it.
    let mut guides: Vec<Option<Guide>> = (0..els.len()).map(|_| None).collect();
    if let Kind::Fillet(largest) = kind {
        let mut near: Option<Vec3> = None;
        for (i, e) in els.iter().enumerate() {
            let solver = solver_at(e);
            let r = match &law {
                None => largest,
                Some(l) => {
                    let r = l.radius(i, 0.0);
                    if (1..=4).any(|k| (l.radius(i, k as f64 / 4.0) - r).abs() > 1e-9 * r.max(1e-9)) || r <= 0.0 {
                        // Where it varies, only the ball it ends with matters here, for the element after to start from.
                        let last = l.radius(i, 1.0);
                        near = if last > 0.0 { solver.ball_center(e.point(body, 1.0), e.tangent(body, 1.0), last, None) } else { None };
                        continue;
                    }
                    r
                }
            };
            // Narrowing to nothing at the chain's start, it's marched from its other end, where the next one starts.
            if i == 0 && matches!(start_end, Some(Finish::Point)) {
                let back = Element { edge: e.edge, forward: !e.forward, left: e.right, right: e.left, start: e.end, end: e.start };
                let solver = Solver { lefts: solver.rights.clone(), rights: solver.lefts.clone(), kind, side, body, index, walk: None };
                let start = match els.get(1) {
                    Some(next) => solver_at(next).ball_center(next.point(body, 0.0), next.tangent(body, 0.0), r, None),
                    None => solver.ball_center(back.point(body, 0.0), back.tangent(body, 0.0), r, None),
                };
                near = start;
                let Some(start) = start.filter(|c| bounds[0] == (0.0, 1.0) && normal_planes_fold(body, &back, &solver, r, Some(*c)).0) else { continue };
                let p = body.vertices[back.end];
                let end = p + out_normal(&body.faces[back.left], p) * (side * r);
                guides[0] = Guide::march(body, &back, &solver, r, start, Some(end)).map(Guide::reversed);
                continue;
            }
            // The ball the element before ends with, which this one starts with: a traced edge's direction right at its
            // end can be a little off, and the plane square to it there with it.
            let start = if i > 0 && near.is_some() { near } else { solver.ball_center(e.point(body, 0.0), e.tangent(body, 0.0), r, None) };
            let (folds, end) = normal_planes_fold(body, e, &solver, r, near);
            near = end;
            if !folds || bounds[i] != (0.0, 1.0) {
                continue;
            }
            let Some(start) = start else { continue };
            // Narrowing to nothing at the chain's end, the last ball is the one at the vertex.
            let point_end = (i + 1 == els.len() && matches!(finish_end, Some(Finish::Point))).then(|| {
                let p = body.vertices[e.end];
                p + out_normal(&body.faces[e.left], p) * (side * r)
            });
            if let Some(g) = Guide::march(body, e, &solver, r, start, point_end) {
                near = Some(g.centers[g.centers.len() - 1]);
                guides[i] = Some(g);
            }
        }
    }
    let plane_at = |i: usize, s: f64| -> Plane {
        match &guides[i] {
            Some(g) => g.plane(s),
            // That hair past an end is straight on, where a traced edge would stop.
            None if tries.beside_the_end && !(0.0..=1.0).contains(&s) => {
                let (tip, way) = (s.clamp(0.0, 1.0), els[i].tangent(body, s.clamp(0.0, 1.0)));
                (els[i].point(body, tip) + way * ((s - tip) * lengths[i]), way, None)
            }
            None => (els[i].point(body, s), els[i].tangent(body, s), None),
        }
    };
    // A closed chain's patches join partway along elements, and each part needs enough for a cubic.
    let least = if chain.closed { 8 } else { 4 };
    let mut per_element: Vec<usize> = lengths.iter().map(|l| ((l / (0.75 * size)).ceil() as usize).clamp(least, 64)).collect();
    let numbered: Vec<(usize, &Element)> = els.iter().enumerate().collect();
    let mut crossings: Vec<Vec<f64>> = crate::par::map(
        &numbered,
        |&(i, e)| {
            let mut list = knot_crossings(body, e, &solver_at(e), &|s| kind_at(i, s), &|s| plane_at(i, s));
            // Not right by a joint or another restart: where a side moves onto the next face just past a joint, it crosses
            // that face's edge a hair along, and a stretch that short has stations nearly on top of each other, which a
            // cubic can fold between. The fit is still checked all along, kink or no kink.
            let close = 2e-3 * size / lengths[i].max(1e-12);
            list.retain(|x| *x > close && *x < 1.0 - close);
            list.dedup_by(|a, b| (*a - *b).abs() < close);
            if let Some(l) = &law {
                let (lo, hi) = bounds[i];
                list.extend(l.kinks[i].iter().map(|k| lo + k * (hi - lo)));
                list.sort_by(f64::total_cmp);
                list.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
            }
            list
        },
        |_| {},
    );
    // Where a side jumps over a ridge in its face, evened out if asked for.
    let mut jumps: Vec<Vec<Jump>> = els.iter().map(|_| Vec::new()).collect();
    if let (Some(afresh), Kind::Fillet(_)) = (even, kind) {
        for i in 0..els.len() {
            let widest = (0.5 * size / lengths[i].max(1e-12)).min(0.5);
            (jumps[i], crossings[i]) = jumps_at(body, &els[i], &solver_at(&els[i]), &|s| kind_at(i, s), &|s| plane_at(i, s), &crossings[i], bounds[i], widest, afresh);
        }
    }
    if even.is_some() && jumps.iter().all(Vec::is_empty) {
        return Err(Error::InvalidInput(too_big(kind)));
    }
    // Which way its sides head where it ends at a corner that's filled, from the sections right by there.
    let heading = |finish: &Option<Finish>, i: usize, s: f64, step: f64| -> Option<[Vec3; 2]> {
        match finish {
            Some(Finish::Ball(k)) if balls[*k].1.gap.is_some() => {}
            _ => return None,
        }
        let solver = solver_at(&els[i]);
        let at = |k: f64| -> Option<(Vec3, Vec3)> {
            let (p, n, near) = plane_at(i, s + k * step);
            let st = solver.station_as(kind_at(i, s + k * step), p, n, near)?;
            Some((st.section[0].point(), st.section[st.section.len() - 1].point()))
        };
        let (a, b, c) = (at(0.0)?, at(1.0)?, at(2.0)?);
        let of = |a: Vec3, b: Vec3, c: Vec3| (b * 4.0 - a * 3.0 - c).normalized() * step.signum();
        Some([of(a.0, b.0, c.0), of(a.1, b.1, c.1)])
    };
    let last = els.len() - 1;
    let headings = [heading(&start_end, 0, bounds[0].0, 1e-4), heading(&finish_end, last, bounds[last].1, -1e-4)];
    // How far off the last fit was, and where.
    let mut last_error = (f64::INFINITY, chain.middle(body));
    // Evenly spaced by each edge's own count, and doubled all along, is enough for nearly every blend. It isn't where the
    // ball hardly moves while its sides sweep round, as at the sharp end of where a slanted grip meets a barrel, since
    // there a fit needs far closer stations than elsewhere; nor where a traced edge has samples a hair's breadth apart,
    // since stations bunched there with wide gaps beside them make a cubic swing. Then it's done again with the stations
    // placed by length, and more only in the stretches where the fit is off.
    let coarse = per_element.clone();
    let by_length = || -> (Vec<Lengths>, Vec<Vec<f64>>) {
        let along: Vec<Lengths> = els.iter().zip(&guides).map(|(e, g)| Lengths::new(body, e, g.is_some())).collect();
        let places = (0..els.len())
            .map(|i| {
                let (lo, hi) = bounds[i];
                let whole = along[i].between(lo, hi);
                let mut list = vec![lo];
                let mut from = lo;
                for to in crossings[i].iter().copied().filter(|x| *x > lo + 1e-6 && *x < hi - 1e-6).chain([hi]) {
                    let count = ((coarse[i] as f64 * along[i].between(from, to) / whole.max(1e-300)).ceil() as usize).clamp(3, coarse[i].max(3));
                    list.extend((1..count).map(|j| along[i].share(from, to, j as f64 / count as f64)));
                    list.push(to);
                    from = to;
                }
                list
            })
            .collect();
        (along, places)
    };
    // What the first go was refused for, if not for being a little off, to say if the second doesn't get there either.
    let mut refused: Option<Error> = None;
    let mut placed_by_length: Option<(Vec<Lengths>, Vec<Vec<f64>>)> = None;
    // Stations found so far, by what they were found from. Placed by length, most of them are the same ones each time.
    let known: RefCell<HashMap<[u64; 5], Option<Station>>> = RefCell::default();
    // And for those walked to, which edge a side has run off its face over.
    let known_off: RefCell<HashMap<(usize, u64), Option<(usize, usize)>>> = RefCell::default();
    loop {
        let total: usize = match &placed_by_length {
            None => per_element.iter().sum(),
            Some((_, places)) => places.iter().map(|p| p.len() - 1).sum(),
        };
        if total > MAX_STATIONS {
            if placed_by_length.is_none() {
                placed_by_length = Some(by_length());
                continue;
            }
            let off = || Error::NearDegenerate(format!("a blend on these surfaces only came within {:.1e} of them with {MAX_STATIONS} stations", last_error.0)).at(last_error.1);
            return Err(refused.unwrap_or_else(off));
        }
        let mut stations: Vec<Station> = Vec::with_capacity(total + 1);
        let mut near = None;
        // For each station, whether a side rides on an edge there, and for each element, where riding starts and ends.
        let mut marks: Vec<Option<RideMark>> = Vec::with_capacity(total + 1);
        let mut rides_here: Vec<(usize, Vec<f64>, (usize, usize), bool)> = Vec::new();
        // Which station each element starts at, and which element each stretch between stations belongs to.
        let mut joints: Vec<usize> = Vec::with_capacity(els.len() + 1);
        let mut owner: Vec<usize> = Vec::with_capacity(total);
        // And from where to where along that element.
        let mut stretches: Vec<(f64, f64)> = Vec::with_capacity(total);
        // Stations where a fit starts afresh: at joints, and where a side crosses a knot line.
        let mut stops: Vec<usize> = Vec::new();
        // Pieces too short for stations of their own share the one before them. A chain keeps two that aren't, at least.
        let roomy = |i: usize| lengths[i] >= SLIVER || (!chain.closed && (i == 0 || i + 1 == els.len()));
        let enough = (0..els.len()).filter(|i| roomy(*i)).count() >= 2;
        for (i, e) in els.iter().enumerate() {
            let solver = solver_at(e);
            // Where on the edge something is that stops it.
            let place = |s: f64| e.point(body, s);
            joints.push(stations.len() - usize::from(i > 0));
            // Evenly spaced between the crossings, with enough in each stretch for a cubic.
            let (lo, hi) = bounds[i];
            let mut fractions = vec![lo];
            let edges: Vec<f64> = crossings[i].iter().copied().filter(|x| *x > lo + 1e-6 && *x < hi - 1e-6).chain([hi]).collect();
            let mut from = lo;
            // Where a fit starts afresh, by where along the element: made station numbers once all are placed.
            let mut stop_at: Vec<f64> = Vec::new();
            if let Some((_, places)) = &placed_by_length {
                fractions.clone_from(&places[i]);
                stop_at.extend(&edges[..edges.len() - 1]);
            }
            for (k, &to) in edges.iter().enumerate().filter(|_| placed_by_length.is_none()) {
                let count = ((per_element[i] as f64 * (to - from)).ceil() as usize).max(3);
                // The last one is the crossing itself, exactly, as it's found again among them by value.
                for j in 1..=count {
                    fractions.push(if j == count { to } else { from + (to - from) * j as f64 / count as f64 });
                }
                if k + 1 < edges.len() {
                    stop_at.push(to);
                }
                from = to;
            }
            if enough && !roomy(i) {
                fractions.truncate(1);
                stop_at.clear();
            }
            // Where a side runs off its face part of the way along, the ball rides on that face's edge instead. Where riding
            // starts and ends, the contact is just on the edge, and the fit starts afresh there.
            // Looking for such places finds most of the stations that are then used, from the same ones before them.
            let regular = |s: f64, near: Option<Vec3>| {
                let (p, n, hint) = plane_at(i, s);
                let near = near.or(hint);
                // Walked to, it's proven in the end, whichever ball it was found from, so it's kept when there are more stations.
                let from = if quick { Some([i as u64, s.to_bits(), 0, 0, 0]) } else { near.map(|c| [i as u64, s.to_bits(), c.x.to_bits(), c.y.to_bits(), c.z.to_bits()]) };
                if let Some(found) = from.and_then(|k| known.borrow().get(&k).cloned()) {
                    return found;
                }
                let mut found = solver.station_as(kind_at(i, s), p, n, near);
                // Right on a knot the foot found can be a hair beside the nearest, and then the side isn't on its face, or the ball
                // never settles. A hair further along it does.
                if even.is_some() && !found.as_ref().is_some_and(|st| solver.touches(st)) {
                    found = [0.0, 1e-6, -1e-6, 1e-5, -1e-5].into_iter().find_map(|by| {
                        let (p, n, hint) = plane_at(i, (s + by).clamp(0.0, 1.0));
                        solver.station_as(kind_at(i, s), p, n, hint).filter(|st| solver.touches(st))
                    });
                }
                for j in &jumps[i] {
                    found = found.and_then(|st| j.evened(body, if j.which == 0 { e.left } else { e.right }, s, st));
                }
                if let Some(k) = from.filter(|_| !quick || found.is_some()) {
                    known.borrow_mut().insert(k, found.clone());
                }
                found
            };
            let chain_edges: Vec<usize> = els.iter().map(|x| x.edge).collect();
            let chain_ends: Vec<usize> = if chain.closed { Vec::new() } else { vec![els[0].start, els[els.len() - 1].end] };
            let mode = |s: f64, st: &Station| {
                if !quick {
                    return runs_off(body, index, &solver, st, &chain_edges, &chain_ends);
                }
                let asked = (i, s.to_bits());
                if let Some(found) = known_off.borrow().get(&asked) {
                    return Ok(*found);
                }
                let found = runs_off(body, index, &solver, st, &chain_edges, &chain_ends)?;
                known_off.borrow_mut().insert(asked, found);
                Ok(found)
            };
            if matches!(kind, Kind::Fillet(_)) && !fractions.is_empty() {
                let mut marked: Vec<(f64, Option<(usize, usize)>)> = Vec::with_capacity(fractions.len());
                let mut probe_near = near;
                // Near an open end, a side past its face is the end's to cut, as is an edge carried on to meet it.
                let by_an_end = |s: f64| -> bool {
                    !chain.closed && ((i == 0 && s * lengths[0] < 2.0 * size) || (i + 1 == els.len() && (1.0 - s) * lengths[i] < 2.0 * size))
                };
                for &s in &fractions {
                    let m = match regular(s, probe_near) {
                        Some(st) if !by_an_end(s) => {
                            probe_near = Some(st.center);
                            mode(s, &st).map_err(|()| Error::InvalidInput(format!("{}: both its sides run off their faces", too_big(kind_at(i, s)))).at(place(s)))?
                        }
                        Some(st) => {
                            probe_near = Some(st.center);
                            None
                        }
                        None => None,
                    };
                    marked.push((s, m));
                }
                if marked.iter().any(|m| m.1.is_some()) {
                    let open_start = !chain.closed && i == 0 && marked[0].1.is_some();
                    let open_end = !chain.closed && i + 1 == els.len() && marked[marked.len() - 1].1.is_some();
                    if open_start || open_end {
                        return Err(Error::InvalidInput(format!("{}: it runs off a neighbouring face at an end", too_big(kind))).at(place(if open_start { 0.0 } else { 1.0 })));
                    }
                    let mut more: Vec<f64> = Vec::new();
                    for w in marked.windows(2) {
                        let ((sa, ma), (sb, mb)) = (w[0], w[1]);
                        if ma.map(|x| x.1) == mb.map(|x| x.1) {
                            continue;
                        }
                        if ma.is_some() && mb.is_some() {
                            return Err(Error::InvalidInput(format!("{}: it runs off its face over one edge and on over another", too_big(kind))).at(place(sa)));
                        }
                        // Where it just reaches the edge: the regular contact's distance across the edge, within its face,
                        // signed so that it's positive on the face, goes through zero there.
                        let start = regular(sa, None).map(|st| st.center);
                        let off_at_a = ma.is_some();
                        let (which, edge) = ma.or(mb).ok_or_else(|| Error::Internal("a ride with no edge".into()))?;
                        let list = if which == 0 { &solver.lefts } else { &solver.rights };
                        let g = &body.edges[edge];
                        let across = |m: f64| -> Option<f64> {
                            let st = regular(m, start)?;
                            let q = if which == 0 { st.section[0].point() } else { st.section[st.section.len() - 1].point() };
                            let (t, _) = g.curve.closest(q, g.t0, g.t1);
                            let on = g.curve.eval(t);
                            let n = out_normal(solver.holding(list, q), on);
                            Some((q - on).dot(n.cross(g.curve.derivative(t).normalized())))
                        };
                        let inside = if off_at_a { sb } else { sa };
                        let sign = across(inside).map(f64::signum).ok_or_else(|| Error::InvalidInput(too_big(kind)).at(place(inside)))?;
                        let (mut x, mut y) = (sa, sb);
                        for _ in 0..60 {
                            let m = (x + y) / 2.0;
                            let on_face = across(m).is_some_and(|d| d * sign > 0.0);
                            if on_face != off_at_a {
                                x = m;
                            } else {
                                y = m;
                            }
                        }
                        more.push((x + y) / 2.0);
                    }
                    let ridden: Vec<(usize, usize)> = marked.iter().filter_map(|m| m.1).collect();
                    if let Some((s, _)) = marked.iter().find(|m| m.1.is_some_and(|r| r != ridden[0])) {
                        return Err(Error::InvalidInput(format!("{}: it runs off its face over more than one edge", too_big(kind))).at(place(*s)));
                    }
                    rides_here.push((i, more.clone(), ridden[0], marked[0].1.is_some()));
                    for s in more {
                        let k = fractions.partition_point(|f| *f < s);
                        fractions.insert(k, s);
                        stop_at.push(s);
                    }
                }
            }
            // Riding or not at the element's start, and turning over at each place it starts or stops; it can carry on
            // across joints between elements.
            let riding_of = |s: f64| -> Option<(usize, usize)> {
                let (_, list, (which, edge), at_start) = rides_here.iter().find(|r| r.0 == i)?;
                if list.iter().any(|x| (*x - s).abs() < 1e-12) {
                    return None;
                }
                let turns = list.iter().filter(|x| **x < s).count();
                (*at_start != (turns % 2 == 1)).then_some((*which, *edge))
            };
            for &s in &fractions[usize::from(i > 0)..] {
                if let Some((which, edge)) = riding_of(s) {
                    let r = kind_at(i, s).size();
                    let from = near.ok_or_else(|| Error::Internal("a ride with no station before it".into()))?;
                    let (p, n, _) = plane_at(i, s);
                    let (st, t) = solver.riding_station(p, n, r, which, &body.edges[edge], from).ok_or_else(|| Error::InvalidInput(format!("{}: it can't ride on the edge of the face it runs off", too_big(kind_at(i, s)))).at(place(s)))?;
                    near = Some(st.center);
                    stations.push(st);
                    marks.push(Some(RideMark { which, edge, t, transition: false }));
                    continue;
                }
                if let Some((_, list, (which, edge), _)) = rides_here.iter().find(|r| r.0 == i) {
                    if list.iter().any(|x| *x == s) {
                        let st = regular(s, near).ok_or_else(|| Error::InvalidInput(too_big(kind_at(i, s))).at(place(s)))?;
                        let q = if *which == 0 { st.section[0].point() } else { st.section[st.section.len() - 1].point() };
                        let g = &body.edges[*edge];
                        let (t, d) = g.curve.closest(q, g.t0, g.t1);
                        if d > 1e-9 * (1.0 + q.norm()) {
                            return Err(Error::InvalidInput(format!("{}: where it runs off its face isn't on the face's edge", too_big(kind))).at(place(s)));
                        }
                        near = Some(st.center);
                        stations.push(st);
                        marks.push(Some(RideMark { which: *which, edge: *edge, t, transition: true }));
                        continue;
                    }
                }
                marks.push(None);
                let point_end = (i == 0 && s == 0.0 && matches!(start_end, Some(Finish::Point))) || (i + 1 == els.len() && s == 1.0 && matches!(finish_end, Some(Finish::Point)));
                if point_end {
                    // Where the faces are tangent, the section is the vertex itself.
                    let v = if s == 0.0 { e.start } else { e.end };
                    let p = body.vertices[v];
                    let section = match kind_at(i, s) {
                        Kind::Shaped(_, _, Bulge::Curved(_), _) => vec![Hom::of(p, 1.0); 6],
                        Kind::Fillet(_) | Kind::Shaped(..) => vec![Hom::of(p, 1.0); 3],
                        Kind::Chamfer(_) | Kind::Ramp(_) | Kind::Bevel(..) => vec![Hom::of(p, 1.0); 2],
                    };
                    let reach = kind_at(i, s).size();
                    let center = p + out_normal(&body.faces[e.left], p) * (side * reach);
                    stations.push(Station { section, mid: p, center });
                    near = Some(center);
                    continue;
                }
                let st = regular(s, near).ok_or_else(|| Error::InvalidInput(too_big(kind_at(i, s))).at(place(s)))?;
                near = Some(st.center);
                stations.push(st);
            }
            let first = stations.len() - (fractions.len() - usize::from(i > 0));
            for s in stop_at {
                if let Some(k) = fractions.iter().position(|f| *f == s) {
                    stops.push(first + k - usize::from(i > 0));
                }
            }
            owner.extend(std::iter::repeat_n(i, fractions.len() - 1));
            stretches.extend(fractions.windows(2).map(|w| (w[0], w[1])));
        }
        joints.push(stations.len() - 1);
        if chain.closed {
            // Exactly closed, and starting partway along an element, so that where the patches join is never at a
            // joint, which is where the sides cross seams and the two would land on one point.
            let last = stations.len() - 1;
            let long = (0..els.len()).find(|k| joints[k + 1] > joints[*k]).unwrap_or(0);
            let turn = joints[long] + (joints[long + 1] - joints[long]) / 2;
            stations = (0..=last).map(|k| stations[(k + turn) % last].clone()).collect();
            marks = (0..=last).map(|k| marks[(k + turn) % last]).collect();
            owner = (0..last).map(|k| owner[(k + turn) % last]).collect();
            stretches = (0..last).map(|k| stretches[(k + turn) % last]).collect();
            for j in joints.iter_mut().chain(stops.iter_mut()) {
                *j = (*j + last - turn) % last;
            }
        }
        // How far apart stations are at an open end.
        let step_at = |i: usize| -> f64 {
            match &placed_by_length {
                None => lengths[i] / per_element[i] as f64,
                Some((along, places)) => {
                    let p = &places[i];
                    let k = if i == 0 { 0 } else { p.len() - 2 };
                    along[i].between(p[k], p[k + 1])
                }
            }
        };
        if tries.beside_the_end {
            let last = stations.len() - 1;
            for (finish, k) in [(&start_end, 0), (&finish_end, last)] {
                if let Some(Finish::Cut(end)) = finish {
                    put_down(&body.faces[end.third].surface, &mut stations[k]);
                }
            }
        }
        // Past open ends, far enough that the end's third face cuts the whole section.
        let mut before: Vec<Station> = Vec::new();
        let mut after: Vec<Station> = Vec::new();
        let (mut breaks_before, mut breaks_after): (Vec<usize>, Vec<usize>) = (Vec::new(), Vec::new());
        if let Some(Finish::Cut(a) | Finish::Mitre(_, a) | Finish::Pyramid(_, a)) = &start_end {
            let step = step_at(0);
            let solver = solver_past(&els[0], kind_at(0, 0.0));
            // Into a mitre, as far as it might take to reach where the other chain's side crosses this one's, which at a
            // reflex corner is past the corner.
            let at_least = if matches!(start_end, Some(Finish::Mitre(..) | Finish::Pyramid(..))) { 4.0 * size } else { 0.0 };
            let slight = matches!(&start_end, Some(Finish::Mitre(k, _)) if mitres[*k].slight);
            let past = |third: usize| extend(body, &solver, els[0].point(body, 0.0), els[0].tangent(body, 0.0), -step.min(size * 0.5).max(size * 0.05), third, stations[0].clone(), els[0].point(body, 0.5), kind, at_least, slight, on_by[0], tries);
            (before, breaks_before) = past_both(a, past).map_err(|e| e.at(els[0].point(body, 0.0)))?;
        }
        if let Some(Finish::Cut(z) | Finish::Mitre(_, z) | Finish::Pyramid(_, z)) = &finish_end {
            let l = els.len() - 1;
            let step = step_at(l);
            let solver = solver_past(&els[l], kind_at(l, 1.0));
            let at_least = if matches!(finish_end, Some(Finish::Mitre(..) | Finish::Pyramid(..))) { 4.0 * size } else { 0.0 };
            let slight = matches!(&finish_end, Some(Finish::Mitre(k, _)) if mitres[*k].slight);
            let past = |third: usize| extend(body, &solver, els[l].point(body, 1.0), els[l].tangent(body, 1.0), step.min(size * 0.5).max(size * 0.05), third, stations[stations.len() - 1].clone(), els[l].point(body, 0.5), kind, at_least, slight, on_by[1], tries);
            (after, breaks_after) = past_both(z, past).map_err(|e| e.at(els[l].point(body, 1.0)))?;
        }
        let lead = before.len();
        // Where on the chain's edges the stretch after a station is.
        let place_after = |j: usize| -> Vec3 {
            let k = j.saturating_sub(lead).min(owner.len() - 1);
            els[owner[k]].point(body, (stretches[k].0 + stretches[k].1) / 2.0)
        };
        // Where fits start afresh past the ends, among all the stations.
        let past_breaks: Vec<usize> = breaks_before.iter().map(|k| lead - 1 - k).chain(breaks_after.iter().map(|k| lead + stations.len() + k)).collect();
        let mut all: Vec<Station> = before.into_iter().rev().collect();
        all.extend(stations.iter().cloned());
        all.extend(after);
        let mut params = vec![0.0f64];
        // Stations on top of each other can be a traced edge's samples a hair's breadth apart, which by length they aren't.
        let on_top = |w: &[Station]| !(w[0].mid.dist(w[1].mid) > 1e-9);
        if let Some(j) = all.windows(2).position(on_top).filter(|_| placed_by_length.is_none()) {
            refused = Some(Error::InvalidInput(too_big(kind)).at(place_after(j)));
            placed_by_length = Some(by_length());
            continue;
        }
        for (j, w) in all.windows(2).enumerate() {
            let gap = w[0].mid.dist(w[1].mid);
            if !(gap > 1e-9) {
                return Err(Error::InvalidInput(too_big(kind)).at(place_after(j)));
            }
            params.push(params[params.len() - 1] + gap);
        }
        // The stretches ridden on an edge, each from where riding starts to where it ends.
        let mut rides: Vec<Ride> = Vec::new();
        {
            let mut open: Option<(usize, RideMark)> = None;
            for (k, m) in marks.iter().enumerate() {
                let Some(m) = m else { continue };
                if !m.transition {
                    continue;
                }
                match open.take() {
                    None => open = Some((k, *m)),
                    Some((a, ma)) => rides.push(Ride { which: ma.which, edge: ma.edge, v0: params[lead + a], v1: params[lead + k], t0: ma.t, t1: m.t }),
                }
            }
            if let Some((k, _)) = open {
                return Err(Error::InvalidInput(format!("{}: it runs off its face round where its patches join", too_big(kind))).at(place_after(lead + k)));
            }
        }
        let riding_at = |v: f64, which: usize| -> Option<&Ride> { rides.iter().find(|r| r.which == which && v > r.v0 && v < r.v1) };
        // A closed chain is two patches, since a face can't wrap all the way round on one.
        let cuts: Vec<(usize, usize)> = if chain.closed {
            // Partway along an element, for the same reason as the start.
            let span_of = |k: usize| (joints[(k + 1) % els.len()] + all.len() - 1 - joints[k]) % (all.len() - 1);
            let k = (0..els.len()).map(|x| (els.len() / 2 + x) % els.len()).find(|k| span_of(*k) > 0).unwrap_or(els.len() / 2);
            let span = span_of(k);
            let m = (joints[k] + span / 2) % (all.len() - 1);
            vec![(0, m), (m, all.len() - 1)]
        } else if matches!((&start_end, &finish_end), (Some(Finish::Point), Some(Finish::Point))) && els[0].start == els[els.len() - 1].end {
            // Once round from a point back to the same one, its sides would each be an edge from a vertex to itself.
            let k = els.len() / 2;
            let m = lead + (joints[k] + joints[k + 1]) / 2;
            vec![(0, m), (m, all.len() - 1)]
        } else {
            vec![(0, all.len() - 1)]
        };
        let mut patches = Vec::with_capacity(cuts.len());
        let mut threaded = Vec::new();
        // Why there's no patch, and between which stations.
        let mut folds: Option<(Error, usize, usize)> = None;
        let mut worst = 0.0f64;
        let mut worst_after = 0;
        // Which elements the fit is off on.
        let mut off_on = vec![false; els.len()];
        // And between which stations, where more go only there.
        let mut off_between: Vec<usize> = Vec::new();
        for &(a, b) in &cuts {
            let mut breaks: Vec<usize> = joints.iter().chain(stops.iter()).map(|j| lead + j).chain(past_breaks.iter().copied()).filter(|j| *j > a && *j < b).map(|j| j - a).collect();
            breaks.sort_unstable();
            breaks.dedup();
            // Walked to, it's only made into a patch, which is most of the work, once its sides fit.
            let made = threads_through(&all[a..=b], &params[a..=b], &breaks).and_then(|threads| if quick { Ok((Some(threads), None)) } else { threads.patch().map(|patch| (None, Some(patch))) });
            let (threads, patch) = match made {
                Ok(made) => made,
                Err(why) => {
                    folds = Some((why, a, b));
                    break;
                }
            };
            let side_at = |which: usize, v: f64| match (&threads, &patch) {
                (Some(threads), _) => threads.at(if which == 0 { 0 } else { threads.columns.len() - 1 }, v),
                (None, Some(patch)) => patch.eval(which as f64, v),
                (None, None) => unreachable!(),
            };
            // Halfway between stations, where a fit is at its worst, measured on the faces themselves. What's past
            // an open end gets cut off, so it doesn't count, except into a mitre or where chamfers meet at a point, where
            // what's past the end can be where it meets the other.
            let keeps = |end: &Option<Finish>| matches!(end, Some(Finish::Mitre(..) | Finish::Pyramid(..)));
            let first = if keeps(&start_end) { a } else { a.max(lead) };
            let last = if keeps(&finish_end) { b } else { b.min(lead + stations.len() - 1) };
            // With stations placed only where they're needed, a quarter of the way either side as well.
            let looks: &[f64] = if placed_by_length.is_some() { &[0.5, 0.25, 0.75] } else { &[0.5] };
            let at = |(j, look): (usize, f64)| if look == 0.5 { (params[j] + params[j + 1]) / 2.0 } else { params[j] + (params[j + 1] - params[j]) * look };
            // Past an end, only as far as a corner usually reaches: where it meets the other further out, that's
            // checked once it's known.
            let too_far = |j: usize, v: f64| (j < lead && params[lead] - v > PAST_CHECKED * size) || (j >= lead + stations.len() - 1 && v - params[lead + stations.len() - 1] > PAST_CHECKED * size);
            let places: Vec<(usize, f64)> = (first..last).flat_map(|j| looks.iter().map(move |x| (j, at((j, *x))))).filter(|(j, v)| !too_far(*j, *v)).collect();
            // By a joint it can be on the next element's face, whose surface may not be this one's.
            let beside = |j: usize| -> usize {
                if j < lead {
                    0
                } else if j >= lead + stations.len() - 1 {
                    els.len() + 1
                } else {
                    owner[j - lead] + 1
                }
            };
            let solver_beside = |which: usize| match which {
                0 => solver_past(&els[0], kind),
                x if x > els.len() => solver_past(&els[els.len() - 1], kind),
                x => solver_at(&els[x - 1]),
            };
            let off_at = |solver: &Solver, v: f64| -> f64 {
                let (pa, pb) = (side_at(0, v), side_at(1, v));
                // Where a side rides on an edge, it has to stay on the edge.
                let off = |which: usize, q: Vec3, list: &[usize]| -> f64 {
                    match riding_at(v, which) {
                        Some(r) => {
                            let g = &body.edges[r.edge];
                            g.curve.closest(q, g.t0, g.t1).1
                        }
                        None => solver.off_faces(list, q),
                    }
                };
                off(0, pa, &solver.lefts).max(off(1, pb, &solver.rights))
            };
            // Each takes a search on every free-form face beside it, and goes by none of the others.
            let slow = places.len() >= 16 && els.iter().any(|e| [e.left, e.right].iter().any(|f| matches!(body.faces[*f].surface, Surface::Free { .. })));
            // A few at a time, so that one can be walked to from the one before.
            let runs: Vec<&[(usize, f64)]> = places.chunks(if quick { 16 } else { 1 }).collect();
            let off_along = |run: &&[(usize, f64)]| -> Vec<f64> {
                let mut last: Option<(usize, Solver)> = None;
                let mut out = Vec::with_capacity(run.len());
                for &(j, v) in *run {
                    let which = beside(j);
                    let (_, solver) = match last.take() {
                        Some(x) if x.0 == which => last.insert(x),
                        _ => last.insert((which, solver_beside(which))),
                    };
                    out.push(off_at(solver, v));
                }
                out
            };
            let found: Vec<Vec<f64>> = if slow { crate::par::map(&runs, off_along, |_| {}) } else { runs.iter().map(off_along).collect() };
            for (&(j, _), here) in places.iter().zip(found.into_iter().flatten()) {
                if here > FIT {
                    off_on[if j < lead { 0 } else { owner.get(j - lead).copied().unwrap_or(els.len() - 1) }] = true;
                    off_between.push(j.saturating_sub(lead).min(owner.len() - 1));
                }
                if here > worst {
                    (worst, worst_after) = (here, j);
                }
            }
            patches.extend(patch);
            threaded.extend(threads.map(|x| (x, a, b)));
        }
        if worst <= FIT && folds.is_none() {
            for (threads, a, b) in threaded {
                match threads.patch() {
                    Ok(patch) => patches.push(patch),
                    Err(why) => {
                        folds = Some((why, a, b));
                        break;
                    }
                }
            }
        }
        if let Some((why, a, b)) = folds {
            let why = match why {
                Error::InvalidInput(why) if why.contains("fold") || why.contains("pole") => {
                    // The patch says how far along itself, which is how far along the stations.
                    let v = why.split("v = ").nth(1).and_then(|x| x.split(',').next()).and_then(|x| x.parse::<f64>().ok());
                    let j = v.map_or(a, |v| params.partition_point(|p| *p <= v).clamp(a + 1, b) - 1);
                    Error::InvalidInput(too_big(kind)).at(place_after(j))
                }
                other => other,
            };
            // It can be too few stations, or their uneven steps, that make a cubic swing so far it folds over. One
            // that really does still does with twice as many.
            if quick || (placed_by_length.is_some() && 2 * total > MAX_STATIONS) {
                return Err(why);
            }
            refused = Some(why);
            match &mut placed_by_length {
                None => placed_by_length = Some(by_length()),
                Some((along, places)) => {
                    for (i, list) in places.iter_mut().enumerate() {
                        let whole: Vec<(f64, f64)> = list.windows(2).map(|w| (w[0], w[1])).collect();
                        split_stretches(list, &crossings[i], &along[i], &whole, 0.0);
                    }
                }
            }
            continue;
        }
        last_error = (worst, place_after(worst_after));
        // Where a corner is filled, the surface there carries on from this one, so its sides have to head the right way there as
        // well as being in the right place.
        let mut square = true;
        for (there, e, patch, v) in [(0, 0, patches.first(), params[0]), (1, els.len() - 1, patches.last(), params[params.len() - 1])] {
            // With no patch yet, it doesn't fit yet.
            let (Some(want), Some(patch)) = (&headings[there], patch) else { continue };
            for (u, d) in [(0.0, want[0]), (1.0, want[1])] {
                if patch.derivs(u, v).2.normalized().cross(d).norm() > TURN {
                    off_on[e] = true;
                    off_between.push(if there == 0 { 0 } else { owner.len() - 1 });
                    square = false;
                }
            }
        }
        if !square && worst <= FIT && 2 * total > MAX_STATIONS {
            square = true;
        }
        if let (true, Some((along, places))) = (worst > FIT || !square, &mut placed_by_length) {
            off_between.sort_unstable();
            off_between.dedup();
            let mut more = false;
            for (i, list) in places.iter_mut().enumerate() {
                let off: Vec<(f64, f64)> = off_between.iter().filter(|k| owner[**k] == i).map(|k| stretches[*k]).collect();
                more |= !off.is_empty() && split_stretches(list, &crossings[i], &along[i], &off, SHORTEST * size);
            }
            if more {
                continue;
            }
            if worst > FIT {
                let off = || Error::NearDegenerate(format!("a blend on these surfaces only came within {:.1e} of them, however close its stations", last_error.0)).at(last_error.1);
                return Err(refused.unwrap_or_else(off));
            }
            square = true;
        }
        if worst > FIT || !square {
            // More stations all along, while there's room for that. After, only where it's still off.
            let room = 2 * total <= MAX_STATIONS;
            for (n, off) in per_element.iter_mut().zip(&off_on) {
                if room || *off {
                    *n *= 2;
                }
            }
            continue;
        }
        // What was found by walking, held to a full search. A side riding on an edge isn't up to its face.
        if quick {
            let solvers: Vec<Solver> = els.iter().map(&solver_at).collect();
            let unproven = |k: &usize| marks[*k].is_none() && !solvers[owner[(*k).min(owner.len() - 1)]].is_proven(&stations[*k]);
            // Past an open end, on the end element's own faces.
            let (first, last) = (solver_past(&els[0], kind), solver_past(&els[els.len() - 1], kind));
            let past = all[..lead].iter().find(|st| !first.is_proven(st)).or_else(|| all[lead + stations.len()..].iter().find(|st| !last.is_proven(st)));
            if let Some(st) = past {
                return Err(Error::NearDegenerate("a ball walked along its faces isn't up to them past its end".into()).at(st.center));
            }
            if let Some(k) = (0..stations.len()).find(unproven) {
                return Err(Error::NearDegenerate("a ball walked along its faces isn't up to them".into()).at(stations[k].center));
            }
        }
        let frame = Frame::WORLD;
        let surfaces: Vec<Surface> = patches.into_iter().map(|p| Surface::Free { frame, patch: Arc::new(p) }).collect();
        return Ok(Fitted { surfaces, params, cuts, joints, lead, side, start: start_end, finish: finish_end, rides });
    }
}

/// The fitted surfaces of a chain, and how they lie along it.
struct Shape<'a> {
    surfaces: &'a [Surface],
    params: &'a [f64],
    cuts: &'a [(usize, usize)],
    joints: &'a [usize],
    lead: usize,
    side: f64,
    rides: &'a [Ride],
}

/// A ridden stretch once made: the edge ridden on, the part of it the blend now takes, between which parameters and
/// vertices, and the face the side would have been on.
struct Ridden {
    edge: usize,
    piece: usize,
    t: (f64, f64),
    ends: (usize, usize),
    face: usize,
}

/// Stations beyond an open end, until the third face has been passed by every point of the section. `inside` is a
/// point of the edge away from its end, which says which side of that face is the near one. A section's plane keeps
/// the direction of travel, which says which face is on which side, also going backward from a chain's start, where
/// the step is negative. With them, where among them a fit has to start afresh: where a side crosses a knot line of
/// its face's surface or goes past one of its edges, where the surface carries on only along its tangents. That
/// matters into a mitre, which keeps some of what's past the end, so those are looked for when `at_least` asks to go some
/// way past, and otherwise only on a second try (`afresh`).
#[allow(clippy::too_many_arguments)]
fn extend(body: &Body, solver: &Solver, from: Vec3, travel: Vec3, step: f64, third: usize, first: Station, inside: Vec3, kind: Kind, at_least: f64, slight: bool, on_by: f64, tries: Tries) -> Result<(Vec<Station>, Vec<usize>)> {
    let afresh = tries.afresh;
    let c = &body.faces[third];
    let near_side = c.surface.sdf(inside);
    let points = |s: &Station| -> Vec<Vec3> { s.section.iter().map(|q| q.point()).chain([s.mid]).collect() };
    // Into a corner with another chain (`at_least`) it goes on, whatever a side touches there.
    if tries.settling && !(tries.beside_the_end && at_least > 0.0) && settles(&c.surface, near_side, &first) {
        return Ok((Vec::new(), Vec::new()));
    }
    if on_by > 0.0 {
        let count = ((on_by / step.abs()).ceil() as usize).max(3);
        let mut near = Some(first.center);
        let on: Option<Vec<Station>> = (1..=count)
            .map(|k| {
                let st = solver.station(from + travel * (step.signum() * on_by * k as f64 / count as f64), travel, near)?;
                near = Some(st.center);
                Some(st)
            })
            .collect();
        if let Some(mut on) = on.filter(|on| on.last().is_some_and(|st| settles(&c.surface, near_side, st))) {
            on.iter_mut().rev().take(1).for_each(|st| put_down(&c.surface, st));
            return Ok((on, Vec::new()));
        }
    }
    // For each side, between which knot lines of its face's surface it is, where it has them, and past which of the
    // surface's edges, where past an edge the surface carries on along its tangents there, and past a corner along the
    // corner's tangent plane.
    let cell = |face: usize, p: Vec3| -> (u8, usize, usize) {
        let surface = &body.faces[face].surface;
        let Surface::Free { frame, patch } = surface else {
            return (u8::from(!surface.foot_within(p)), 0, 0);
        };
        let local = frame.to_local(p);
        let foot = patch.foot(local);
        let knots = patch.interior_knots();
        let count = |list: &[f64], x: f64| list.iter().filter(|k| **k < x).count();
        (past_edges(patch, local), count(&knots[0], foot.u), count(&knots[1], foot.v))
    };
    let within = |s: &Station| -> [(u8, usize, usize); 2] {
        let (a, b) = (s.section[0].point(), s.section[s.section.len() - 1].point());
        [cell(solver.lefts[0], a), cell(solver.rights[0], b)]
    };
    let mut out = Vec::new();
    let mut breaks = Vec::new();
    let mut near = Some(first.center);
    let mut was = within(&first);
    let mut passed = 0;
    let enough = |passed: usize, count: usize| passed >= 2 && count >= 3;
    // Into a mitre at a slight reflex corner (`slight`) it never gets past the third face, which is nearly in line with it, and doesn't
    // have to: the other chain is what cuts it, not far past the corner. So as far as was asked for will do, or as far as
    // there's a ball. Whether they meet within that is seen where they're cut.
    let mut far_enough: Option<usize> = None;
    let reached = |mut out: Vec<Station>, mut breaks: Vec<usize>, far_enough: Option<usize>| -> Option<(Vec<Station>, Vec<usize>)> {
        if !slight || out.len() < 3 {
            return None;
        }
        out.truncate(far_enough.unwrap_or(out.len()).max(3));
        // A fit needs some way after where it starts afresh, too.
        breaks.retain(|b| b + 2 < out.len());
        Some((out, breaks))
    };
    let steps = ((at_least / step.abs()).ceil() as usize).max(200);
    for k in 1..=steps {
        // Further than it has to go, it stops where the faces stop giving a ball.
        let Some(st) = solver.station(from + travel * (step * k as f64), travel, near) else {
            if enough(passed, out.len()) {
                return Ok((out, breaks));
            }
            return reached(out, breaks, far_enough).ok_or_else(|| Error::InvalidInput(too_big(kind)));
        };
        let now = within(&st);
        let mut begin = step * (k - 1) as f64;
        // Two sides, each past an edge and a knot line or two, and no more where rounding has one go back and forth.
        let mut looks = 8;
        while (at_least > 0.0 || afresh) && now != was {
            // Just where it goes past.
            let (mut lo, mut hi) = (begin, step * k as f64);
            let mut at = None;
            for _ in 0..48 {
                let m = (lo + hi) / 2.0;
                let Some(x) = solver.station(from + travel * m, travel, near) else { break };
                if within(&x) == was {
                    lo = m;
                } else {
                    hi = m;
                    at = Some((m, x));
                }
            }
            let start = begin;
            // Where more than one is looked for, what's just past this one is where the next begins.
            let next = at.as_ref().filter(|_| tries.at_each).map(|(m, x)| (*m, within(x))).filter(|(_, past)| *past != was);
            if let Some((m, x)) = at.filter(|(m, _)| (m - start).abs() > 1e-6 * step.abs() && (step * k as f64 - m).abs() > 1e-6 * step.abs()) {
                // A fit needs three stretches between where it starts afresh: more stations before this one if it's
                // close after the last such place.
                let since = out.len() - breaks.last().map_or(0, |b| b + 1) + 1;
                let more = 3usize.saturating_sub(since);
                let mut ok = true;
                let mut extra = Vec::new();
                let mut from_near = near;
                for j in 1..=more {
                    let d = start + (m - start) * j as f64 / (more + 1) as f64;
                    match solver.station(from + travel * d, travel, from_near) {
                        Some(y) => {
                            from_near = Some(y.center);
                            extra.push(y);
                        }
                        None => ok = false,
                    }
                }
                if ok {
                    out.extend(extra);
                    breaks.push(out.len());
                    near = Some(x.center).filter(|_| tries.at_each).or(near);
                    out.push(x);
                }
            }
            looks -= 1;
            let Some((m, past)) = next.filter(|_| looks > 0) else { break };
            (begin, was) = (m, past);
        }
        was = now;
        near = Some(st.center);
        let beyond = points(&st).iter().all(|p| c.surface.sdf(*p) * near_side < 0.0);
        out.push(st);
        if beyond {
            passed += 1;
        }
        if enough(passed, out.len()) && (step * k as f64).abs() >= at_least {
            return Ok((out, breaks));
        }
        if far_enough.is_none() && (step * k as f64).abs() >= at_least {
            far_enough = Some(out.len());
        }
    }
    reached(out, breaks, far_enough).ok_or_else(|| Error::NearDegenerate("a blend's end never gets past the face that should cut it".into()))
}

/// The stations past an end, as far as is needed for each face across it. Where only one of two is passed, that may do, as each
/// only cuts some of the blend, and whether it does is seen when it's cut.
fn past_both(end: &End, past: impl Fn(usize) -> Result<(Vec<Station>, Vec<usize>)>) -> Result<(Vec<Station>, Vec<usize>)> {
    let first = past(end.third);
    let Some((_, second)) = end.second else { return first };
    match (first, past(second)) {
        (Ok(a), Ok(b)) => Ok(if a.0.len() >= b.0.len() { a } else { b }),
        (Ok(a), Err(_)) | (Err(_), Ok(a)) => Ok(a),
        (Err(why), Err(_)) => Err(why),
    }
}

/// Whether the section at a chain's end is past the face across it, but for one side that's just on it.
fn settles(third: &Surface, near_side: f64, at: &Station) -> bool {
    let past = |p: Vec3| -third.sdf(p) * near_side.signum();
    let ends = [past(at.section[0].point()), past(at.section[at.section.len() - 1].point())];
    ends[0].min(ends[1]).abs() <= TOL && ends[0].max(ends[1]) > 1e-3 * at.section[0].point().dist(at.section[at.section.len() - 1].point()) && past(at.mid) > TOL
}

/// Puts the side that has come down to a flat face right onto it. The patch is tangent to it there, so what's left between them, as
/// little as it is, moves the end of the curve where they meet by about its square root.
fn put_down(third: &Surface, st: &mut Station) {
    let Surface::Plane(at) = third else { return };
    let last = st.section.len() - 1;
    for k in [0, last] {
        let p = st.section[k].point();
        let off = (p - at.origin).dot(at.z);
        if off != 0.0 && off.abs() < 1e-9 {
            st.section[k] = Hom::of(p - at.z * off, st.section[k].w);
        }
    }
}

/// Where a blend ends on two faces: the curve it meets each in, and where it meets the edge between them.
struct OnTwo {
    at: Vec3,
    /// On the left face, and on the right one. Both run the way the blend's end is gone across, left to right at its start.
    curves: [(Curve, f64, f64); 2],
    /// How far along the patch the blend's left and right sides end, and where.
    sides: (f64, f64),
    ends: (Vec3, Vec3),
}

/// Cuts a blend's end by the two faces across it, each on its own side of the edge between them.
#[allow(clippy::too_many_arguments)]
fn cut_by_two(body: &Body, surface: &Surface, end: &End, middle: usize, second: usize, inside: f64, outside: f64, forward: bool, kind: Kind) -> Result<OnTwo> {
    const ACROSS: usize = 16;
    const LOOKS: usize = 200;
    let too_much = || Error::InvalidInput(too_big(kind));
    let Surface::Free { frame, patch } = surface else { return Err(Error::Internal("a blend that isn't a patch".into())) };
    // Along the edge between the faces, from the corner on: where it first goes through the blend.
    let g = &body.edges[middle];
    let (from, to) = if g.v0 == end.vertex { (g.t0, g.t1) } else { (g.t1, g.t0) };
    let reach = (8.0 * kind.size() / g.curve.eval(from).dist(g.eval_mid()).max(1e-12) / 2.0).min(1.0);
    let at = |k: f64| g.curve.eval(from + (to - from) * k);
    let over = |k: f64| {
        let p = frame.to_local(at(k));
        let foot = patch.foot(p);
        (patch.signed_distance_at(p, &foot), foot)
    };
    let mut before = (0.0, over(0.0).0);
    let mut found = None;
    for j in 1..=LOOKS {
        let k = reach * j as f64 / LOOKS as f64;
        let (d, _) = over(k);
        if d * before.1 <= 0.0 {
            let (mut lo, mut hi) = (before.0, k);
            for _ in 0..60 {
                let m = (lo + hi) / 2.0;
                if over(m).0 * before.1 > 0.0 {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            let m = (lo + hi) / 2.0;
            let (_, foot) = over(m);
            if foot.distance < TOL && !foot.boundary && foot.u > 1e-6 && foot.u < 1.0 - 1e-6 {
                found = Some((at(m), foot.u));
                break;
            }
        }
        before = (k, d);
    }
    let (x, across) = found.ok_or_else(too_much)?;
    let part = |third: &Surface, from: f64, to: f64| -> Result<(Curve, f64, f64, [(Vec3, f64); 2])> {
        let mut points = Vec::with_capacity(ACROSS + 1);
        let mut ends = [(x, 0.0); 2];
        for k in 0..=ACROSS {
            let u = from + (to - from) * k as f64 / ACROSS as f64;
            if (k == 0 && from == across) || (k == ACROSS && to == across) {
                points.push(x);
                continue;
            }
            let (mut lo, mut hi) = (inside, outside);
            let start = third.sdf(frame.to_world(patch.eval(u, lo)));
            if start * third.sdf(frame.to_world(patch.eval(u, hi))) > 0.0 {
                return Err(too_much());
            }
            for _ in 0..60 {
                let m = (lo + hi) / 2.0;
                if third.sdf(frame.to_world(patch.eval(u, m))) * start > 0.0 {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            let v = (lo + hi) / 2.0;
            let p = frame.to_world(patch.eval(u, v));
            points.push(if k == 0 || k == ACROSS {
                ends[usize::from(k != 0)] = (p, v);
                p
            } else {
                refine_on_two(surface, third, p).ok_or_else(|| Error::NearDegenerate(format!("a blend meets a {} too close to tangent to cut it", third.name())))?
            });
        }
        let curve = sampled_from_points(points, surface, third)?;
        let last = match &curve {
            Curve::Sampled(c) => (c.points.len() - 1) as f64,
            _ => ACROSS as f64,
        };
        Ok((curve, 0.0, last, ends))
    };
    let (first, other) = (&body.faces[end.third].surface, &body.faces[second].surface);
    let (left, right, l, r) = if forward {
        let (a, b) = (part(first, 0.0, across)?, part(other, across, 1.0)?);
        let (l, r) = (a.3[0], b.3[1]);
        (a, b, l, r)
    } else {
        let (a, b) = (part(first, across, 0.0)?, part(other, 1.0, across)?);
        let (l, r) = (a.3[1], b.3[0]);
        (a, b, l, r)
    };
    Ok(OnTwo { at: x, curves: [(left.0, left.1, left.2), (right.0, right.1, right.2)], sides: (l.1, r.1), ends: (l.0, r.0) })
}

/// The curve where a blend's patch meets a third face, across from `u = 0` to `u = 1`, or the other way. It looks
/// between two parameters along the patch.
#[allow(clippy::too_many_arguments)]
fn cut_across(surface: &Surface, patch: &Patch, third: &Surface, inside: f64, outside: f64, forward: bool, kind: Kind, settled: bool) -> Result<(Curve, f64, f64, Vec3, Vec3, f64, f64)> {
    const ACROSS: usize = 16;
    let mut points = Vec::with_capacity(ACROSS + 1);
    let mut v_at_ends = (0.0, 0.0);
    for k in 0..=ACROSS {
        let u = if forward { k as f64 / ACROSS as f64 } else { 1.0 - k as f64 / ACROSS as f64 };
        let (mut lo, mut hi) = (inside, outside);
        let mut flo = third.sdf(patch.eval(u, lo));
        let fhi = third.sdf(patch.eval(u, hi));
        if settled && (k == 0 || k == ACROSS) && fhi.abs() <= TOL {
            // The side that has come down to the face, right there.
            if k == 0 {
                v_at_ends.0 = outside;
            } else {
                v_at_ends.1 = outside;
            }
            points.push(patch.eval(u, outside));
            continue;
        }
        if flo * fhi > 0.0 {
            return Err(Error::InvalidInput(too_big(kind)));
        }
        for _ in 0..60 {
            let m = (lo + hi) / 2.0;
            let f = third.sdf(patch.eval(u, m));
            if f * flo > 0.0 {
                lo = m;
                flo = f;
            } else {
                hi = m;
            }
        }
        let v = (lo + hi) / 2.0;
        // The two ends stay on the patch's edges, so they stay on the neighbouring faces.
        let p = if k == 0 || k == ACROSS {
            if k == 0 {
                v_at_ends.0 = v;
            } else {
                v_at_ends.1 = v;
            }
            patch.eval(u, v)
        } else {
            refine_on_two(surface, third, patch.eval(u, v)).ok_or_else(|| Error::NearDegenerate(format!("a blend meets a {} too close to tangent to cut it", third.name())))?
        };
        points.push(p);
    }
    let (a, b) = (points[0], points[ACROSS]);
    let curve = sampled_from_points(points, surface, third)?;
    let last = match &curve {
        Curve::Sampled(c) => (c.points.len() - 1) as f64,
        _ => ACROSS as f64,
    };
    Ok((curve, 0.0, last, a, b, v_at_ends.0, v_at_ends.1))
}

#[allow(clippy::too_many_arguments)]
fn assemble(
    body: &Body,
    work: &mut Body,
    index: &Index,
    chain: &Chain,
    kind: Kind,
    feature: u32,
    uses: &[Vec<(usize, usize, usize, bool)>],
    at_vertex: &[Vec<usize>],
    new_faces: &mut Vec<Face>,
    placed: &mut Vec<Placed>,
    shape: &Shape,
    start_finish: Option<Finish>,
    finish_finish: Option<Finish>,
    balls: &mut [(usize, Ball)],
    mitres: &mut [Mitre],
    pyramids: &mut [Pyramid],
    chain_index: usize,
    ridden: &mut Vec<Ridden>,
    mut inserted: Option<&mut Vec<(usize, Vec<Coedge>)>>,
    tries: Tries,
) -> Result<()> {
    let twice = tries.twice.is_some();
    let els = &chain.elements;
    let Shape { surfaces, params, cuts, joints, lead, side, rides } = *shape;
    // At a mitre, which of its two chains this is.
    let mitre_of = |f: &Option<Finish>, at_finish: bool| -> Option<(usize, usize)> {
        match f {
            Some(Finish::Mitre(k, _)) => Some((*k, mitres[*k].chains.iter().position(|c| *c == (chain_index, at_finish))?)),
            _ => None,
        }
    };
    let (start_mitre, finish_mitre) = (mitre_of(&start_finish, false), mitre_of(&finish_finish, true));
    // At a pyramid, which of its three chains this is.
    let pyramid_of = |f: &Option<Finish>, at_finish: bool| -> Option<(usize, usize)> {
        match f {
            Some(Finish::Pyramid(k, _)) => Some((*k, pyramids[*k].chains.iter().position(|c| *c == (chain_index, at_finish))?)),
            _ => None,
        }
    };
    let (start_pyramid, finish_pyramid) = (pyramid_of(&start_finish, false), pyramid_of(&finish_finish, true));
    if start_pyramid.is_none() == matches!(start_finish, Some(Finish::Pyramid(..))) || finish_pyramid.is_none() == matches!(finish_finish, Some(Finish::Pyramid(..))) {
        return Err(Error::Internal("a chain's end at a pyramid isn't one of the pyramid's".into()));
    }
    // The pair of a pyramid with this chain in it that shares this face.
    let pair_on = |pyramids: &[Pyramid], k: usize, which: usize, face: usize| -> Option<usize> {
        pyramids[k].pairs.iter().position(|p| (p.a == which || p.b == which) && p.face == face)
    };
    if start_mitre.is_none() != !matches!(start_finish, Some(Finish::Mitre(..))) || finish_mitre.is_none() != !matches!(finish_finish, Some(Finish::Mitre(..))) {
        return Err(Error::Internal("a chain's end at a mitre isn't one of the mitre's".into()));
    }
    let (start_point, finish_point) = (matches!(start_finish, Some(Finish::Point)), matches!(finish_finish, Some(Finish::Point)));
    let (start_ball, finish_ball) = (
        match &start_finish {
            Some(Finish::Ball(k)) => Some(*k),
            _ => None,
        },
        match &finish_finish {
            Some(Finish::Ball(k)) => Some(*k),
            _ => None,
        },
    );
    let (start_end, finish_end) = (
        match start_finish {
            Some(Finish::Cut(e)) => Some(e),
            _ => None,
        },
        match finish_finish {
            Some(Finish::Cut(e)) => Some(e),
            _ => None,
        },
    );
    let patch_of = |s: &Surface| -> Arc<Patch> {
        match s {
            Surface::Free { patch, .. } => patch.clone(),
            _ => unreachable!(),
        }
    };
    let seg_of = |v: f64| -> usize { cuts.iter().position(|&(_, b)| v <= params[b]).unwrap_or(cuts.len() - 1) };
    // A patch's side, once for all the edges along it.
    let mut sides: Vec<(usize, f64, Arc<Spline>)> = Vec::new();
    let mut iso = |seg: usize, u: f64| -> Result<Arc<Spline>> {
        if let Some((.., made)) = sides.iter().find(|s| (s.0, s.1) == (seg, u)) {
            return Ok(made.clone());
        }
        let made = Arc::new(patch_of(&surfaces[seg]).iso_curve(u, true)?);
        sides.push((seg, u, made.clone()));
        Ok(made)
    };
    let point_at = |side_u: f64, v: f64| patch_of(&surfaces[seg_of(v)]).eval(side_u, v);

    // The first station from an open end whose whole section is on the edge's side of the third face.
    let clear_of = |third: &Surface, seg: usize, from: usize, step: i64, near: Vec3| -> usize {
        let patch = patch_of(&surfaces[seg]);
        let reference = third.sdf(near);
        let mut j = from as i64;
        while j >= 0 && (j as usize) < params.len() {
            let v = params[j as usize];
            if v >= params[cuts[seg].0] && v <= params[cuts[seg].1] && [0.0, 0.25, 0.5, 0.75, 1.0].iter().all(|u| third.sdf(patch.eval(*u, v)) * reference > 0.0) {
                return j as usize;
            }
            j += step;
        }
        from
    };

    // Open ends first: where the patch meets the third face, which fixes the two ends of each side.
    let (mut range_start, mut range_end) = (params[0], params[params.len() - 1]);
    let mut start_trace = None;
    let mut finish_trace = None;
    let (mut start_two, mut finish_two) = (None, None);
    if let Some(end) = &start_end {
        let p = patch_of(&surfaces[0]);
        let third = &body.faces[end.third].surface;
        let inside = clear_of(third, 0, lead, 1, els[0].point(body, 0.5));
        if let Some((middle, second)) = end.second {
            let inside = inside.max(clear_of(&body.faces[second].surface, 0, lead, 1, els[0].point(body, 0.5)));
            let two = cut_by_two(body, &surfaces[0], end, middle, second, params[inside], params[0], true, kind).map_err(|e| e.at(els[0].point(body, 0.0)))?;
            let ((a, b), (va, vb), (curve, t0, t1)) = (two.ends, two.sides, two.curves[0].clone());
            range_start = va.max(vb);
            start_trace = Some((curve, t0, t1, a, b, va, vb));
            start_two = Some(two);
        } else {
            let (curve, t0, t1, a, b, va, vb) = cut_across(&surfaces[0], &p, third, params[inside], params[0], true, kind, tries.settling).map_err(|e| e.at(els[0].point(body, 0.0)))?;
            range_start = va.max(vb);
            start_trace = Some((curve, t0, t1, a, b, va, vb));
        }
    }
    // Where each side ends at a mitre: at Q on the face the two chains share, and at M on the third edge.
    let mitre_sides = |at: Option<(usize, usize)>, e: &Element| -> Option<(f64, f64)> {
        let (k, which) = at?;
        let (vq, vm) = mitres[k].at[which];
        Some(if e.left == mitres[k].shared { (vq, vm) } else { (vm, vq) })
    };
    // And at a pyramid, where each side crosses the side of the chain that shares its face.
    let pyramid_sides = |at: Option<(usize, usize)>, e: &Element| -> Option<(f64, f64)> {
        let (k, which) = at?;
        let v_on = |face: usize| -> Option<f64> {
            let pair = &pyramids[k].pairs[pair_on(pyramids, k, which, face)?];
            Some(if pair.a == which { pair.at.0 } else { pair.at.1 })
        };
        Some((v_on(e.left)?, v_on(e.right)?))
    };
    let start_sides = start_trace.as_ref().map(|t| (t.5, t.6)).or(mitre_sides(start_mitre, &els[0])).or(pyramid_sides(start_pyramid, &els[0]));
    if let Some((va, vb)) = pyramid_sides(start_pyramid, &els[0]) {
        range_start = va.max(vb);
    }
    if let Some((va, vb)) = mitre_sides(start_mitre, &els[0]) {
        range_start = va.max(vb);
    }
    if let Some(end) = &finish_end {
        let last = surfaces.len() - 1;
        let p = patch_of(&surfaces[last]);
        let third = &body.faces[end.third].surface;
        let z = &els[els.len() - 1];
        let inside = clear_of(third, last, lead + joints[joints.len() - 1], -1, z.point(body, 0.5));
        if let Some((middle, second)) = end.second {
            let inside = inside.min(clear_of(&body.faces[second].surface, last, lead + joints[joints.len() - 1], -1, z.point(body, 0.5)));
            let two = cut_by_two(body, &surfaces[last], end, middle, second, params[inside], params[params.len() - 1], false, kind).map_err(|e| e.at(z.point(body, 1.0)))?;
            let ((a, b), (va, vb), (curve, t0, t1)) = (two.ends, two.sides, two.curves[0].clone());
            range_end = va.min(vb);
            finish_trace = Some((curve, t0, t1, a, b, va, vb));
            finish_two = Some(two);
        } else {
            let (curve, t0, t1, b, a, vb, va) = cut_across(&surfaces[last], &p, third, params[inside], params[params.len() - 1], false, kind, tries.settling).map_err(|e| e.at(els[els.len() - 1].point(body, 1.0)))?;
            range_end = va.min(vb);
            finish_trace = Some((curve, t0, t1, a, b, va, vb));
        }
    }
    let finish_sides = finish_trace.as_ref().map(|t| (t.5, t.6)).or(mitre_sides(finish_mitre, &els[els.len() - 1])).or(pyramid_sides(finish_pyramid, &els[els.len() - 1]));
    if let Some((va, vb)) = pyramid_sides(finish_pyramid, &els[els.len() - 1]) {
        range_end = va.min(vb);
    }
    if start_pyramid.is_some() && start_sides.is_none() || finish_pyramid.is_some() && finish_sides.is_none() {
        return Err(Error::Internal("a chain's end at a pyramid has a side on no pair's face".into()));
    }
    if let Some((va, vb)) = mitre_sides(finish_mitre, &els[els.len() - 1]) {
        range_end = va.min(vb);
    }

    // One side at a time: where it crosses seams, and which face each stretch is on.
    // Where one patch gives way to the next, which an open chain's first doesn't have at its start.
    let mut vertex_at_cuts: Vec<Option<[usize; 2]>> = Vec::new();
    for (k, &(a, _)) in cuts.iter().enumerate() {
        let v = params[a];
        vertex_at_cuts.push((chain.closed || k > 0).then(|| [work.add_vertex(point_at(0.0, v)), work.add_vertex(point_at(1.0, v))]));
    }
    let mut piece_edges: [Vec<(f64, f64, Coedge)>; 2] = [Vec::new(), Vec::new()];
    for (which, side_u) in [(0usize, 0.0f64), (1, 1.0)] {
        let face_of = |e: &Element| if which == 0 { e.left } else { e.right };
        // Crossings of seams, at each joint where the side changes face.
        let mut crossings: Vec<Crossing> = Vec::new();
        let joint_list: Vec<usize> = if chain.closed { (0..els.len()).collect() } else { (1..els.len()).collect() };
        for &j in &joint_list {
            let before = &els[if j == 0 { els.len() - 1 } else { j - 1 }];
            let this = &els[j];
            if face_of(before) == face_of(this) {
                continue;
            }
            let (fa, fb) = (face_of(before), face_of(this));
            let vertex = this.start;
            let seam = at_vertex[vertex]
                .iter()
                .copied()
                .find(|&g| g != before.edge && g != this.edge && uses[g].iter().any(|u| u.0 == fa) && uses[g].iter().any(|u| u.0 == fb))
                .ok_or_else(|| Error::Unsupported("a blend passing between two faces with no seam between them needs a corner blend".into()).at(body.vertices[vertex]))?;
            let center = params[lead + joints[j]];
            let s = &body.edges[seam];
            let measure = |v: f64| -> f64 {
                let q = wrapped_point(surfaces, params, cuts, side_u, v, chain.closed);
                let (t, _) = s.curve.closest(q, s.t0, s.t1);
                let on = s.curve.eval(t);
                let n = out_normal(&body.faces[fa], on);
                (q - on).dot(n.cross(s.curve.derivative(t)))
            };
            let total = params[params.len() - 1] - params[0];
            let mut reach = (params[(lead + joints[j] + 1).min(params.len() - 1)] - center).abs().max(1e-6);
            let mut bracket = None;
            for _ in 0..12 {
                let (x, y) = (center - reach, center + reach);
                if measure(x) * measure(y) <= 0.0 {
                    bracket = Some((x, y));
                    break;
                }
                reach *= 2.0;
                if reach > total / 2.0 {
                    break;
                }
            }
            let (mut x, mut y) = bracket.ok_or_else(|| Error::InvalidInput(too_big(kind)).at(body.vertices[vertex]))?;
            let fx = measure(x);
            for _ in 0..60 {
                let m = (x + y) / 2.0;
                if measure(m) * fx > 0.0 {
                    x = m;
                } else {
                    y = m;
                }
            }
            let mut v = (x + y) / 2.0;
            if chain.closed {
                let (lo, hi) = (params[0], params[params.len() - 1]);
                if v < lo {
                    v += hi - lo;
                } else if v >= hi {
                    v -= hi - lo;
                }
            }
            crossings.push(Crossing { v, seam, junction: vertex });
        }
        crossings.sort_by(|a, b| a.v.total_cmp(&b.v));

        // Vertices along this side, in order.
        let mut stops: Vec<(f64, usize)> = cuts.iter().zip(&vertex_at_cuts).filter_map(|(&(a, _), at)| Some((params[a], at.as_ref()?[which]))).collect();
        if !chain.closed {
            let (first_v, last_v) = (start_sides.map(|t| if which == 0 { t.0 } else { t.1 }), finish_sides.map(|t| if which == 0 { t.0 } else { t.1 }));
            let (first_v, last_v) = (first_v.unwrap_or(range_start), last_v.unwrap_or(range_end));
            // At a ball corner, where the ball touches the face, which the chain beside it on that face shares.
            let mut at_ball = |k: Option<usize>, mitre: Option<(usize, usize)>, pyramid: Option<(usize, usize)>, e: &Element, v: f64| -> usize {
                if let Some((k, which)) = pyramid {
                    if let Some(i) = pair_on(pyramids, k, which, face_of(e)) {
                        let pair = &mut pyramids[k].pairs[i];
                        let at = pair.q;
                        return *pair.q_vertex.get_or_insert_with(|| work.add_vertex(at));
                    }
                }
                if let Some((k, which)) = mitre {
                    let m = &mut mitres[k];
                    let on_shared = face_of(e) == m.shared;
                    // The shallower one of an irregular mitre ends its other side at K, not at the third edge.
                    let short = m.deeper.is_some_and(|d| d != which);
                    let (slot, at) = if on_shared {
                        (&mut m.q_vertex, m.q)
                    } else if short {
                        (&mut m.k_vertex, m.k)
                    } else {
                        (&mut m.m_vertex, m.m)
                    };
                    return *slot.get_or_insert_with(|| work.add_vertex(at));
                }
                let Some(k) = k else {
                    return work.add_vertex(point_at(side_u, v));
                };
                let f = face_of(e);
                let ball = &mut balls[k].1;
                match ball.contacts.iter().position(|c| c.0 == f) {
                    Some(i) => match ball.contacts[i].2 {
                        Some(id) => id,
                        None => {
                            let id = work.add_vertex(ball.contacts[i].1);
                            ball.contacts[i].2 = Some(id);
                            id
                        }
                    },
                    None => work.add_vertex(point_at(side_u, v)),
                }
            };
            // Where it narrows to nothing, both sides end at the vertex that's already there.
            let a = if start_point { els[0].start } else { at_ball(start_ball, start_mitre, start_pyramid, &els[0], first_v) };
            let z = if finish_point { els[els.len() - 1].end } else { at_ball(finish_ball, finish_mitre, finish_pyramid, &els[els.len() - 1], last_v) };
            stops.push((first_v, a));
            stops.push((last_v, z));
        }
        for c in &crossings {
            let p = wrapped_point(surfaces, params, cuts, side_u, c.v, chain.closed);
            let id = work.add_vertex(p);
            trim_edge(work, body, c.seam, c.junction, id, p)?;
            stops.push((c.v, id));
        }
        // Where this side starts and stops riding on an edge: points on the edge.
        let mut ride_ends: Vec<(f64, f64, usize, usize, Ride)> = Vec::new();
        for r in rides.iter().filter(|r| r.which == which) {
            let g = &body.edges[r.edge];
            let (a, b) = (work.add_vertex(g.curve.eval(r.t0)), work.add_vertex(g.curve.eval(r.t1)));
            stops.push((r.v0, a));
            stops.push((r.v1, b));
            ride_ends.push((r.v0, r.v1, a, b, *r));
        }
        stops.sort_by(|a, b| a.0.total_cmp(&b.0));
        if chain.closed {
            let hi = params[params.len() - 1];
            let first = stops[0].1;
            stops.push((hi, first));
        }
        // Contact edges between the stops. Where it rides on an edge, the edge itself, between the two points.
        let mut ride_pieces: Vec<usize> = Vec::new();
        for w in stops.windows(2) {
            let ((a, va), (b, vb)) = (w[0], w[1]);
            if !(b > a) {
                return Err(Error::InvalidInput(too_big(kind)).at(chain.nearest(body, work.vertices[va])));
            }
            if let Some(&(_, _, _, _, r)) = ride_ends.iter().find(|x| a >= x.0 - 1e-12 && b <= x.1 + 1e-12) {
                // The ridden edge between the two ends of this piece, which a cut between patches can split.
                let g = &body.edges[r.edge];
                let (ta, tb) = (g.curve.closest(work.vertices[va], g.t0, g.t1).0, g.curve.closest(work.vertices[vb], g.t0, g.t1).0);
                let (lo, hi, vlo, vhi) = if ta < tb { (ta, tb, va, vb) } else { (tb, ta, vb, va) };
                let c = work.add_edge(g.curve.clone(), lo, hi, vlo, vhi);
                // Along the side, from va to vb.
                let along = if vlo == va { c } else { c.flipped() };
                piece_edges[which].push((a, b, along));
                ride_pieces.push(c.edge);
                // The face this side would have been on: the side's face the edge bounds.
                let near = els.iter().map(|e| face_of(e)).find(|&f| body.faces[f].loops.iter().flatten().any(|x| x.edge == r.edge));
                let near = near.ok_or_else(|| Error::InvalidInput(format!("{}: it runs off its face over an edge of another", too_big(kind))).at(chain.nearest(body, work.vertices[va])))?;
                ridden.push(Ridden { edge: r.edge, piece: c.edge, t: (lo, hi), ends: (vlo, vhi), face: near });
                continue;
            }
            let seg = seg_of((a + b) / 2.0);
            let curve = Curve::Spline(iso(seg, side_u)?);
            let c = work.add_edge(curve, a, b, va, vb);
            piece_edges[which].push((a, b, c));
        }
        // Which face each piece is on, and that it stays on it.
        let candidates: Vec<usize> = {
            let mut list: Vec<usize> = els.iter().map(|e| face_of(e)).collect();
            list.dedup();
            list
        };
        let mut pieces_of_face: Vec<(usize, Vec<Coedge>)> = Vec::new();
        for &(a, b, c) in &piece_edges[which] {
            if ride_pieces.contains(&c.edge) {
                // On the far face of the edge it rides on, which is put right once all chains are done.
                continue;
            }
            // Which face this stretch is on, and that every point of it is on one of them.
            let mut votes = vec![0usize; candidates.len()];
            for k in 1..16 {
                let q = point_at(side_u, a + (b - a) * k as f64 / 16.0);
                let mut any = false;
                for (n, &f) in candidates.iter().enumerate() {
                    match index.locate_on_face(f, q, 5e-7) {
                        FaceLoc::Inside => {
                            votes[n] += 2;
                            any = true;
                        }
                        FaceLoc::Boundary => {
                            votes[n] += 1;
                            any = true;
                        }
                        FaceLoc::Outside => {}
                    }
                }
                if !any {
                    return Err(Error::InvalidInput(format!("{}: it runs off a neighbouring face", too_big(kind))).at(chain.nearest(body, q)));
                }
            }
            let f = candidates[(0..candidates.len()).max_by_key(|&n| votes[n]).unwrap_or(0)];
            let coedge = if which == 0 { c } else { c.flipped() };
            match pieces_of_face.last_mut() {
                Some((g, list)) if *g == f => list.push(coedge),
                _ => pieces_of_face.push((f, vec![coedge])),
            }
        }
        if chain.closed && pieces_of_face.len() > 1 && pieces_of_face[0].0 == pieces_of_face[pieces_of_face.len() - 1].0 {
            let (_, tail) = pieces_of_face.pop().unwrap();
            let mut joined = tail;
            joined.extend(pieces_of_face[0].1.iter().copied());
            pieces_of_face[0].1 = joined;
        }
        for (f, mut list) in pieces_of_face {
            if which == 1 {
                list.reverse();
            }
            if let Some(out) = inserted.as_deref_mut() {
                out.push((f, list));
                continue;
            }
            let gone: Vec<usize> = if twice {
                stretch_beside(body, chain, &|e| face_of(e) == f, work.edges[list[0].edge].eval_mid())
            } else {
                els.iter().filter(|e| face_of(e) == f).map(|e| e.edge).collect()
            };
            replace_in_loop(&mut work.faces[f], &gone, &list)?;
        }
    }

    // Open ends: shorten the two edges along the sides, and add the cut to the third face.
    let add_end = |work: &mut Body, end: &End, trace: &(Curve, f64, f64, Vec3, Vec3, f64, f64), two: &Option<OnTwo>, at_start: bool, piece_edges: &[Vec<(f64, f64, Coedge)>; 2]| -> Result<Vec<Coedge>> {
        let (curve, t0, t1, ..) = trace;
        let side_vertex = |which: usize| -> usize {
            let (_, _, c) = if at_start { piece_edges[which][0] } else { piece_edges[which][piece_edges[which].len() - 1] };
            let e = &work.edges[c.edge];
            if at_start {
                e.v0
            } else {
                e.v1
            }
        };
        let (left, right) = (side_vertex(0), side_vertex(1));
        let (pl, pr) = (work.vertices[left], work.vertices[right]);
        // Where a side ends past a neighbouring edge's far end, there's nothing left of that edge. Making it longer the wrong way
        // would only give a face whose outline crosses itself, and slowly.
        for (e, p) in [(end.left_edge, pl), (end.right_edge, pr)] {
            let edge = &work.edges[e];
            let far = if edge.v0 == end.vertex { edge.t1 } else { edge.t0 };
            let (t, off) = edge.curve.closest(p, edge.t0, edge.t1);
            if off > 4e-7 && (t - far).abs() <= 1e-9 * (edge.t1 - edge.t0) {
                return Err(Error::InvalidInput("a blend of this size uses up the whole of a neighbouring edge".into()).at(body.vertices[end.vertex]));
            }
        }
        trim_edge(work, body, end.left_edge, end.vertex, left, pl)?;
        trim_edge(work, body, end.right_edge, end.vertex, right, pr)?;
        // The cut runs left to right at the start of the chain, and right to left at its end, as the patch's loop has it.
        let (from, to) = if at_start { (left, right) } else { (right, left) };
        if let (Some((middle, second)), Some(two)) = (end.second, two) {
            // Each of the two cuts from its side to the edge between the faces, which ends there.
            let x = work.add_vertex(two.at);
            trim_edge(work, body, middle, end.vertex, x, two.at)?;
            let [(on_left, a0, a1), (on_right, b0, b1)] = two.curves.clone();
            let (l, r) = if at_start { (work.add_edge(on_left, a0, a1, left, x), work.add_edge(on_right, b0, b1, x, right)) } else { (work.add_edge(on_left, a0, a1, x, left), work.add_edge(on_right, b0, b1, right, x)) };
            for (face, side, c) in [(end.third, end.left_edge, l), (second, end.right_edge, r)] {
                let beside = |p: Coedge, q: Coedge| p.edge == side && q.edge == middle || p.edge == middle && q.edge == side;
                let ends_at = |work: &Body, p: Coedge| if p.reversed { work.edges[p.edge].v0 } else { work.edges[p.edge].v1 };
                let c = c.flipped();
                let from = if c.reversed { work.edges[c.edge].v1 } else { work.edges[c.edge].v0 };
                let place = work.faces[face].loops.iter().enumerate().find_map(|(k, lp)| (0..lp.len()).find(|&i| beside(lp[i], lp[(i + 1) % lp.len()]) && ends_at(work, lp[i]) == from).map(|i| (k, i)));
                let (k, i) = place.ok_or_else(|| Error::Internal("a blend's end isn't where the loop of a face across it says".into()))?;
                work.faces[face].loops[k].insert(i + 1, c);
            }
            return Ok(if at_start { vec![l, r] } else { vec![r, l] });
        }
        let c = work.add_edge(curve.clone(), *t0, *t1, from, to);
        // In the third face's loop it goes the other way, between the two shortened edges.
        let third = &mut work.faces[end.third];
        let (first, second) = if at_start { (end.right_edge, end.left_edge) } else { (end.left_edge, end.right_edge) };
        let mut placed = false;
        for lp in &mut third.loops {
            for i in 0..lp.len() {
                let j = (i + 1) % lp.len();
                if lp[i].edge == first && lp[j].edge == second {
                    lp.insert(i + 1, c.flipped());
                    placed = true;
                    break;
                }
            }
            if placed {
                break;
            }
        }
        if !placed {
            return Err(Error::Internal("a blend's end isn't where the third face's loop says".into()));
        }
        Ok(vec![c])
    };
    // At a ball corner: the section there, which is an arc of the ball, from the left side to the right.
    let ball_arc = |work: &mut Body, balls: &mut [(usize, Ball)], k: usize, at_start: bool| -> Result<Vec<Coedge>> {
        let (seg, v) = if at_start { (0, params[0]) } else { (surfaces.len() - 1, params[params.len() - 1]) };
        let side_vertex = |which: usize| -> usize {
            let (_, _, c) = if at_start { piece_edges[which][0] } else { piece_edges[which][piece_edges[which].len() - 1] };
            let e = &work.edges[c.edge];
            if at_start {
                e.v0
            } else {
                e.v1
            }
        };
        let (left, right) = (side_vertex(0), side_vertex(1));
        if let Some(gap) = &mut balls[k].1.gap {
            return gap.end_chain(work, if at_start { &els[0] } else { &els[els.len() - 1] }, patch_of(&surfaces[seg]), v, at_start, left, right);
        }
        let curve = patch_of(&surfaces[seg]).iso_curve(v, false)?;
        let (t0, t1) = curve.domain();
        let c = work.add_edge(Curve::Spline(Arc::new(curve)), t0, t1, left, right);
        // The chain's face runs across its start left to right and across its end the other way, and the ball's face
        // runs each the other way from that.
        let used = if at_start { c } else { c.flipped() };
        balls[k].1.arcs.push(used.flipped());
        Ok(vec![used])
    };
    // At a mitre: the curve where the two chains meet, from Q to M, made once and run whichever way this loop goes. At an
    // irregular one it runs from Q to K, and the deeper chain's end goes on across the other's face from K to M.
    let mitre_path = |work: &mut Body, mitres: &mut [Mitre], k: usize, which: usize, at_start: bool| -> Result<Vec<Coedge>> {
        let side_vertex = |which: usize| -> usize {
            let (_, _, c) = if at_start { piece_edges[which][0] } else { piece_edges[which][piece_edges[which].len() - 1] };
            let e = &work.edges[c.edge];
            if at_start {
                e.v0
            } else {
                e.v1
            }
        };
        // Across the start left to right, across the end right to left.
        let from = if at_start { side_vertex(0) } else { side_vertex(1) };
        let m = &mut mitres[k];
        let sampled = |c: &Curve| -> Result<(f64, f64)> {
            match c {
                Curve::Sampled(s) => Ok((0.0, (s.points.len() - 1) as f64)),
                Curve::Spline(s) => Ok(s.domain()),
                _ => Err(Error::Internal("a mitre's curve isn't sampled".into())),
            }
        };
        let Some(q) = m.q_vertex else {
            return Err(Error::Internal("a mitre's ends weren't made".into()));
        };
        let mv = *m.m_vertex.get_or_insert_with(|| work.add_vertex(m.m));
        let kv = if m.deeper.is_some() { *m.k_vertex.get_or_insert_with(|| work.add_vertex(m.k)) } else { mv };
        let mitre_id = match m.edge {
            Some(id) => id,
            None => {
                let curve = m.curve.clone().ok_or_else(|| Error::Internal("a mitre has no curve".into()))?;
                let (t0, t1) = sampled(&curve)?;
                let id = work.add_edge(curve, t0, t1, q, kv).edge;
                m.edge = Some(id);
                id
            }
        };
        let mitre = |forward: bool| Coedge { edge: mitre_id, reversed: !forward };
        if m.deeper == Some(which) {
            let cap_id = match m.cap_edge {
                Some(id) => id,
                None => {
                    let curve = m.cap.clone().ok_or_else(|| Error::Internal("an irregular mitre has no cut across".into()))?;
                    let (t0, t1) = sampled(&curve)?;
                    let id = work.add_edge(curve, t0, t1, kv, mv).edge;
                    m.cap_edge = Some(id);
                    id
                }
            };
            let cap = |forward: bool| Coedge { edge: cap_id, reversed: !forward };
            if from == q {
                Ok(vec![mitre(true), cap(true)])
            } else if from == mv {
                Ok(vec![cap(false), mitre(false)])
            } else {
                Err(Error::Internal("a mitre's curve doesn't start where the chain's side ends".into()))
            }
        } else if from == q {
            Ok(vec![mitre(true)])
        } else if from == kv {
            Ok(vec![mitre(false)])
        } else {
            Err(Error::Internal("a mitre's curve doesn't start where the chain's side ends".into()))
        }
    };
    // At a pyramid: from this side's crossing to the apex along the curve shared with that side's neighbour, then on to the
    // other side's crossing along the one shared with the other.
    let pyramid_path = |work: &mut Body, pyramids: &mut [Pyramid], k: usize, which: usize, at_start: bool| -> Result<Vec<Coedge>> {
        let side_vertex = |which: usize| -> usize {
            let (_, _, c) = if at_start { piece_edges[which][0] } else { piece_edges[which][piece_edges[which].len() - 1] };
            let e = &work.edges[c.edge];
            if at_start {
                e.v0
            } else {
                e.v1
            }
        };
        let from = if at_start { side_vertex(0) } else { side_vertex(1) };
        let py = &mut pyramids[k];
        let apex = *py.apex_vertex.get_or_insert_with(|| work.add_vertex(py.apex));
        let mine: Vec<usize> = (0..py.pairs.len()).filter(|&i| py.pairs[i].a == which || py.pairs[i].b == which).collect();
        let [x, y] = mine.as_slice() else {
            return Err(Error::Internal("a pyramid's chain isn't in two of its pairs".into()));
        };
        let (first, second) = if py.pairs[*x].q_vertex == Some(from) { (*x, *y) } else if py.pairs[*y].q_vertex == Some(from) { (*y, *x) } else {
            return Err(Error::Internal("a pyramid's curves don't start where the chain's side ends".into()));
        };
        let mut edge_of = |i: usize| -> Result<usize> {
            let pair = &mut py.pairs[i];
            if let Some(id) = pair.edge {
                return Ok(id);
            }
            let q = pair.q_vertex.ok_or_else(|| Error::Internal("a pyramid's crossing wasn't made".into()))?;
            let curve = pair.curve.clone().ok_or_else(|| Error::Internal("a pyramid's pair has no curve".into()))?;
            let (t0, t1) = match &curve {
                Curve::Sampled(c) => (0.0, (c.points.len() - 1) as f64),
                _ => return Err(Error::Internal("a pyramid's curve isn't sampled".into())),
            };
            let id = work.add_edge(curve, t0, t1, q, apex).edge;
            pair.edge = Some(id);
            Ok(id)
        };
        let (a, b) = (edge_of(first)?, edge_of(second)?);
        Ok(vec![Coedge { edge: a, reversed: false }, Coedge { edge: b, reversed: true }])
    };
    let start_coedge: Option<Vec<Coedge>> = match (&start_end, &start_trace, start_ball, start_mitre, start_pyramid) {
        (Some(end), Some(trace), _, _, _) => Some(add_end(work, end, trace, &start_two, true, &piece_edges)?),
        (_, _, Some(k), _, _) => Some(ball_arc(work, balls, k, true)?),
        (_, _, _, Some((k, which)), _) => Some(mitre_path(work, mitres, k, which, true)?),
        (_, _, _, _, Some((k, which))) => Some(pyramid_path(work, pyramids, k, which, true)?),
        _ => None,
    };
    let finish_coedge: Option<Vec<Coedge>> = match (&finish_end, &finish_trace, finish_ball, finish_mitre, finish_pyramid) {
        (Some(end), Some(trace), _, _, _) => Some(add_end(work, end, trace, &finish_two, false, &piece_edges)?),
        (_, _, Some(k), _, _) => Some(ball_arc(work, balls, k, false)?),
        (_, _, _, Some((k, which)), _) => Some(mitre_path(work, mitres, k, which, false)?),
        (_, _, _, _, Some((k, which))) => Some(pyramid_path(work, pyramids, k, which, false)?),
        _ => None,
    };

    // The blend's own faces.
    let first = &els[0];
    let mut between = vec![body.faces[first.left].tag, body.faces[first.right].tag];
    between.sort_unstable();
    between.dedup();
    let copies = [first.left, first.right].iter().map(|&f| &body.faces[f].origin.copies).max().cloned().unwrap_or_default();
    let origin = FaceOrigin { copies, between, also: Vec::new() };
    let tag = FaceTag { feature, slot: SLOT_SEG_BASE + 1 };
    // Between a chain's patches, one edge across, which both of them have since it's the same station.
    let mut arcs: Vec<Option<Coedge>> = Vec::new();
    for (k, (&(a, _), at)) in cuts.iter().zip(&vertex_at_cuts).enumerate() {
        let Some([left, right]) = *at else {
            arcs.push(None);
            continue;
        };
        let curve = patch_of(&surfaces[k]).iso_curve(params[a], false)?;
        let (t0, t1) = curve.domain();
        arcs.push(Some(work.add_edge(Curve::Spline(Arc::new(curve)), t0, t1, left, right)));
    }
    for (k, &(a, b)) in cuts.iter().enumerate() {
        let (lo, hi) = (params[a], params[b]);
        let inside = |p: &(f64, f64, Coedge)| p.0 >= lo - 1e-12 && p.1 <= hi + 1e-12;
        // Across the start, left to right. Then up the right side, across the end, and back down the left.
        let mut lp = Vec::new();
        if let Some(arc) = arcs[k] {
            lp.push(arc);
        } else if !start_point {
            lp.extend(start_coedge.clone().ok_or_else(|| Error::Internal("an open chain with no start".into()))?);
        }
        lp.extend(piece_edges[1].iter().filter(|p| inside(p)).map(|p| p.2));
        if let Some(arc) = arcs[(k + 1) % cuts.len()] {
            lp.push(arc.flipped());
        } else if !finish_point {
            lp.extend(finish_coedge.clone().ok_or_else(|| Error::Internal("an open chain with no end".into()))?);
        }
        let mut back: Vec<Coedge> = piece_edges[0].iter().filter(|p| inside(p)).map(|p| p.2.flipped()).collect();
        back.reverse();
        lp.extend(back);
        let chart = work.fit_face_chart(&surfaces[k], false, std::slice::from_ref(&lp));
        let surface = if tries.cut_off { cut_off(work, &surfaces[k], &lp, (lo.max(range_start) + hi.min(range_end)) / 2.0, 0.05 * kind.size()) } else { surfaces[k].clone() };
        new_faces.push(Face { surface, flipped: false, chart, loops: vec![lp], tag, origin: origin.clone() });
        placed.push(Placed { patch: patch_of(&surfaces[k]), from: lo.max(range_start), to: hi.min(range_end), side });
    }
    Ok(())
}

/// A point on one side of the blend, with `v` allowed past either end of a closed chain.
fn wrapped_point(surfaces: &[Surface], params: &[f64], cuts: &[(usize, usize)], u: f64, v: f64, closed: bool) -> Vec3 {
    let (lo, hi) = (params[0], params[params.len() - 1]);
    let mut v = v;
    if closed {
        if v < lo {
            v += hi - lo;
        } else if v > hi {
            v -= hi - lo;
        }
    }
    let seg = cuts.iter().position(|&(_, b)| v <= params[b]).unwrap_or(cuts.len() - 1);
    match &surfaces[seg] {
        Surface::Free { patch, .. } => patch.eval(u, v.clamp(params[cuts[seg].0], params[cuts[seg].1])),
        _ => unreachable!(),
    }
}

/// Takes out everything no loop uses any more, then checks the whole result.
fn finish(mut work: Body, new_faces: Vec<Face>, original: &Body, chains: &[Chain], index: &Index, placed: &[Placed], kind: Kind) -> Result<Body> {
    work.faces.extend(new_faces);
    let mut edge_map = vec![usize::MAX; work.edges.len()];
    let mut vertex_map = vec![usize::MAX; work.vertices.len()];
    let mut edges: Vec<Edge> = Vec::new();
    let mut vertices: Vec<Vec3> = Vec::new();
    for face in &mut work.faces {
        for lp in &mut face.loops {
            for c in lp.iter_mut() {
                if edge_map[c.edge] == usize::MAX {
                    edge_map[c.edge] = edges.len();
                    let mut e = work.edges[c.edge].clone();
                    for v in [&mut e.v0, &mut e.v1] {
                        if vertex_map[*v] == usize::MAX {
                            vertex_map[*v] = vertices.len();
                            vertices.push(work.vertices[*v]);
                        }
                        *v = vertex_map[*v];
                    }
                    edges.push(e);
                }
                c.edge = edge_map[c.edge];
            }
        }
    }
    let mut out = Body { vertices, edges, faces: Vec::with_capacity(work.faces.len()), shells: Vec::new(), tolerance: work.tolerance, sheet: false };
    for f in std::mem::take(&mut work.faces) {
        let i = out.add_face(f.surface, f.flipped, f.loops, f.tag);
        out.faces[i].origin = f.origin;
    }
    out.compute_shells();
    validate(&out).map_err(|defects| Error::NearDegenerate(format!("a blend didn't come out valid: {}", defects.join("; "))))?;
    let mesh = tessellate(&out, &TessParams::for_size(out.aabb().diagonal()))?;
    if mesh.open_edge_count() != 0 {
        return Err(Error::NearDegenerate("a blend didn't mesh closed".into()));
    }
    // A blend belongs inside the part on a convex edge and outside it on a concave one. Anywhere else, it has run
    // through some other part of the body, which nothing above would notice.
    for p in placed {
        for k in 1..16 {
            let q = p.patch.eval(0.5, p.from + (p.to - p.from) * k as f64 / 16.0);
            let loc = index.locate_in_body(q);
            let wrong = if p.side < 0.0 { loc == BodyLoc::Outside } else { loc == BodyLoc::Inside };
            if wrong {
                // Where on the edges asked for that is.
                let on = chains.iter().map(|c| c.nearest(original, q)).min_by(|a, b| a.dist(q).total_cmp(&b.dist(q))).unwrap_or(q);
                return Err(Error::InvalidInput(format!("{}: it runs through another part of the body", too_big(kind))).at(on));
            }
        }
    }
    Ok(out)
}
