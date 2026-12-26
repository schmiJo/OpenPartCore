//! How far apart two bodies are at the least, and where.
//!
//! Their meshes, which are no farther from them than they're told to be, say which pieces could hold the nearest points: all
//! those no farther apart than the nearest two and what the meshes may be off. From each such place the two points are then
//! moved along the faces, edges and corners they're on, to where nothing nearer is left beside them.

use crate::boolean::classify::{BodyLoc, FaceLoc, Index};
use crate::error::{Error, Result};
use crate::math::*;
use crate::necks::triangle_nearest;
use crate::tess::{tessellate, Mesh, TessParams};
use crate::topo::Body;
use std::collections::BTreeMap;

/// The nearest points of two bodies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Nearest {
    /// Between the two points: nothing where the bodies touch or are in each other.
    pub distance: f64,
    /// The point on the first body, and the one on the second.
    pub a: Vec3,
    pub b: Vec3,
    /// Whether every place that could hold the nearest points was followed to its end. Otherwise the distance is one
    /// between two points of the bodies all the same, so the true one is no more than that.
    pub exact: bool,
    /// What the meshes show the distance to be at the least.
    pub at_least: f64,
}

/// How many pairs of triangles are looked at, and places followed for each pair of faces, before it's left at that.
const MOST_PAIRS: usize = 2_000_000;
const MOST_PLACES: usize = 400;

/// The nearest points of two bodies, or nothing if they're farther apart than `cutoff`.
pub fn nearest(a: &Body, b: &Body, cutoff: Option<f64>) -> Result<Option<Nearest>> {
    if a.faces.is_empty() || b.faces.is_empty() {
        return Err(Error::InvalidInput("there's no distance to a body without faces".into()));
    }
    let far = cutoff.unwrap_or(f64::INFINITY);
    if far.is_nan() || far < 0.0 {
        return Err(Error::InvalidInput(format!("a cutoff is a length, not {far}")));
    }
    let (box_a, box_b) = (a.aabb(), b.aabb());
    if box_gap(&box_a, &box_b) > far {
        return Ok(None);
    }
    let size = box_a.diagonal().max(box_b.diagonal());
    let chord = 1e-3 * box_a.diagonal().min(box_b.diagonal()).max(1e-3 * size);
    let found = nearest_at(a, b, far, size, chord)?;
    // Where the gap is less than the meshes can tell, as between two gears' teeth, they leave far more places to follow than
    // could be nearest, and say nothing of how near the bodies come. So once more, with meshes fine enough for the gap.
    match found {
        Some(n) if !n.exact && n.distance < 20.0 * chord => {
            let finer = nearest_at(a, b, far, size, (0.05 * n.distance).max(1e-6 * size))?;
            Ok(finer.map(|f| {
                let least = f.at_least.max(n.at_least);
                if f.distance <= n.distance || f.exact { Nearest { at_least: least.min(f.distance), ..f } } else { Nearest { at_least: least.min(n.distance), ..n } }
            }))
        }
        found => Ok(found),
    }
}

/// The same, with meshes no farther than `chord` from the bodies.
fn nearest_at(a: &Body, b: &Body, far: f64, size: f64, chord: f64) -> Result<Option<Nearest>> {
    let params = TessParams { chord, angle: 20f64.to_radians() };
    let sides = [Side::new(a, &params)?, Side::new(b, &params)?];
    // The meshes' own fineness, and a little.
    let off = 2.2 * chord;
    let (seeds, least, all) = places(&sides, off, far);
    let at_least = (least - off).max(0.0);
    if at_least > far {
        return Ok(None);
    }
    let tiny = 1e-9 * size;
    let mut best: Option<Nearest> = None;
    let mut exact = all;
    for (faces, x, y) in seeds {
        let (end, settled) = follow(&sides, faces, [x, y], size, chord);
        let d = end[0].dist(end[1]);
        exact &= settled;
        if best.map_or(true, |n| d < n.distance) {
            best = Some(Nearest { distance: d, a: end[0], b: end[1], exact: false, at_least });
        }
        if d <= tiny {
            break;
        }
    }
    let Some(mut best) = best else { return Ok(None) };
    if best.distance <= tiny {
        return Ok(Some(Nearest { distance: 0.0, exact: true, at_least: 0.0, ..best }));
    }
    // One all inside the other's material, without their faces meeting.
    for (one, other) in [(0, 1), (1, 0)] {
        if sides[other].body.sheet {
            continue;
        }
        for shell in Shells::of(sides[one].body) {
            if matches!(sides[other].index.locate_in_body(shell), BodyLoc::Inside) {
                return Ok(Some(Nearest { distance: 0.0, a: shell, b: shell, exact: true, at_least: 0.0 }));
            }
        }
    }
    best.exact = exact;
    best.at_least = at_least.min(best.distance);
    Ok((best.distance <= far).then_some(best))
}

/// A point on each piece of a body: one for each of its shells.
struct Shells;

impl Shells {
    fn of(body: &Body) -> Vec<Vec3> {
        let mut with_shells;
        let body = if body.shells.is_empty() {
            with_shells = body.clone();
            with_shells.compute_shells();
            &with_shells
        } else {
            body
        };
        body.shells.iter().filter_map(|s| s.iter().find_map(|&f| body.faces[f].loops.iter().flatten().next())).map(|c| body.coedge_point(*c, 0.37)).collect()
    }
}

fn box_gap(a: &Aabb, b: &Aabb) -> f64 {
    let off = |lo: f64, hi: f64, lo2: f64, hi2: f64| (lo2 - hi).max(lo - hi2).max(0.0);
    v3(off(a.min.x, a.max.x, b.min.x, b.max.x), off(a.min.y, a.max.y, b.min.y, b.max.y), off(a.min.z, a.max.z, b.min.z, b.max.z)).norm()
}

/// A body with its mesh and what's looked up on it.
struct Side<'a> {
    body: &'a Body,
    index: Index<'a>,
    mesh: Mesh,
    tree: Vec<Node>,
    order: Vec<u32>,
}

/// A box round some of a mesh's triangles: `order[from..to]`, in halves at `kids` unless there are few.
struct Node {
    bounds: Aabb,
    from: usize,
    to: usize,
    kids: Option<(usize, usize)>,
}

impl<'a> Side<'a> {
    fn new(body: &'a Body, params: &TessParams) -> Result<Side<'a>> {
        let mesh = tessellate(body, params)?;
        let boxes: Vec<Aabb> = (0..mesh.triangles.len()).map(|t| box_of(corners(&mesh, t))).collect();
        let mut order: Vec<u32> = (0..mesh.triangles.len() as u32).collect();
        let mut tree = Vec::new();
        fn grow(tree: &mut Vec<Node>, order: &mut [u32], from: usize, boxes: &[Aabb]) -> usize {
            let mut bounds = boxes[order[0] as usize];
            for t in &order[1..] {
                bounds.union(&boxes[*t as usize]);
            }
            let at = tree.len();
            tree.push(Node { bounds, from, to: from + order.len(), kids: None });
            if order.len() > 4 {
                let s = bounds.max - bounds.min;
                let along = |v: Vec3| if s.x >= s.y && s.x >= s.z { v.x } else if s.y >= s.z { v.y } else { v.z };
                let half = order.len() / 2;
                order.select_nth_unstable_by(half, |a, b| along(boxes[*a as usize].center()).total_cmp(&along(boxes[*b as usize].center())));
                let (lo, hi) = order.split_at_mut(half);
                let kids = (grow(tree, lo, from, boxes), grow(tree, hi, from + half, boxes));
                tree[at].kids = Some(kids);
            }
            at
        }
        if order.is_empty() {
            return Err(Error::InvalidInput("a body came out without a mesh".into()));
        }
        grow(&mut tree, &mut order, 0, &boxes);
        Ok(Side { body, index: Index::new(body), mesh, tree, order })
    }
}

fn box_of(p: [Vec3; 3]) -> Aabb {
    let mut b = Aabb { min: p[0], max: p[0] };
    p.iter().for_each(|q| b.add(*q));
    b
}

fn corners(mesh: &Mesh, t: usize) -> [Vec3; 3] {
    mesh.triangles[t].map(|v| mesh.positions[v as usize])
}

/// The point of a triangle that's nearest to a place.
pub fn on_triangle(p: Vec3, t: [Vec3; 3]) -> Vec3 {
    triangle_nearest(p, t)
}

/// The nearest points of two triangles, which are one where they cross.
fn between(p: [Vec3; 3], q: [Vec3; 3]) -> (f64, Vec3, Vec3) {
    let mut best = (f64::INFINITY, p[0], q[0]);
    let mut take = |x: Vec3, y: Vec3| {
        let d = x.dist(y);
        if d < best.0 {
            best = (d, x, y);
        }
    };
    for v in p {
        take(v, triangle_nearest(v, q));
    }
    for v in q {
        take(triangle_nearest(v, p), v);
    }
    for i in 0..3 {
        for j in 0..3 {
            let (x, y) = segments(p[i], p[(i + 1) % 3], q[j], q[(j + 1) % 3]);
            take(x, y);
        }
    }
    for (s, t, turned) in [(p, q, false), (q, p, true)] {
        let n = (t[1] - t[0]).cross(t[2] - t[0]);
        for i in 0..3 {
            let (a, b) = (s[i], s[(i + 1) % 3]);
            let (ha, hb) = ((a - t[0]).dot(n), (b - t[0]).dot(n));
            if (ha > 0.0) != (hb > 0.0) {
                let x = a.lerp(b, ha / (ha - hb));
                let y = triangle_nearest(x, t);
                if turned { take(y, x) } else { take(x, y) }
            }
        }
    }
    best
}

/// The nearest points of two straight stretches.
fn segments(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> (Vec3, Vec3) {
    let (u, v, w) = (b - a, d - c, a - c);
    let (uu, uv, vv, uw, vw) = (u.dot(u), u.dot(v), v.dot(v), u.dot(w), v.dot(w));
    let det = uu * vv - uv * uv;
    let mut s = if det > 1e-14 * uu * vv { ((uv * vw - vv * uw) / det).clamp(0.0, 1.0) } else { 0.0 };
    let mut t = if vv > 0.0 { (uv * s + vw) / vv } else { 0.0 };
    if !(0.0..=1.0).contains(&t) {
        t = t.clamp(0.0, 1.0);
        s = if uu > 0.0 { ((uv * t - uw) / uu).clamp(0.0, 1.0) } else { 0.0 };
    }
    (a + u * s, c + v * t)
}

/// Whether two bodies' surfaces are shown to stay apart by meshes of them, both much finer than `gap`, about how far apart
/// they should be. The meshes have to come no nearer than half of it, which leaves ten times what they may be off.
pub(crate) fn surfaces_apart(a: &Body, b: &Body, gap: f64) -> Result<bool> {
    let params = TessParams { chord: gap / 40.0, angle: 20f64.to_radians() };
    let sides = [Side::new(a, &params)?, Side::new(b, &params)?];
    Ok(meshes_gap(&sides, gap / 2.0) >= gap / 2.0)
}

type Place = ([usize; 2], Vec3, Vec3);

fn gap_of([a, b]: &[Side; 2], i: usize, j: usize) -> f64 {
    box_gap(&a.tree[i].bounds, &b.tree[j].bounds)
}

/// Two boxes with the bigger of them in halves, or nothing if neither has any.
fn halves([a, b]: &[Side; 2], i: usize, j: usize) -> Vec<(usize, usize)> {
    let (na, nb) = (&a.tree[i], &b.tree[j]);
    match (na.kids, nb.kids) {
        (Some((x, y)), Some(_)) if na.bounds.diagonal() >= nb.bounds.diagonal() => vec![(x, j), (y, j)],
        (_, Some((x, y))) => vec![(i, x), (i, y)],
        (Some((x, y)), None) => vec![(x, j), (y, j)],
        (None, None) => Vec::new(),
    }
}

/// How near two meshes come, the nearer halves first, or infinity if that's more than `far`.
fn meshes_gap(sides: &[Side; 2], far: f64) -> f64 {
    let [a, b] = sides;
    let mut least = f64::INFINITY;
    let mut stack = vec![(gap_of(sides, 0, 0), 0usize, 0usize)];
    while let Some((d, i, j)) = stack.pop() {
        if d >= least || d > far {
            continue;
        }
        let mut next: Vec<(f64, usize, usize)> = halves(sides, i, j).into_iter().map(|(i, j)| (gap_of(sides, i, j), i, j)).collect();
        if next.is_empty() {
            for &s in &a.order[a.tree[i].from..a.tree[i].to] {
                for &t in &b.order[b.tree[j].from..b.tree[j].to] {
                    least = least.min(between(corners(&a.mesh, s as usize), corners(&b.mesh, t as usize)).0);
                }
            }
            continue;
        }
        next.sort_by(|x, y| y.0.total_cmp(&x.0));
        stack.extend(next);
    }
    least
}

/// The places to follow: for each two faces that could hold the nearest points, some of their triangles' nearest points,
/// apart from each other. Also how near the meshes come, and whether that's all of the places.
fn places(sides: &[Side; 2], off: f64, far: f64) -> (Vec<Place>, f64, bool) {
    let [a, b] = sides;
    let gap = |i: usize, j: usize| gap_of(sides, i, j);
    let split = |i: usize, j: usize| halves(sides, i, j);
    let least = meshes_gap(sides, far + off);
    // Everything as near as that, give or take what both meshes may be off. Sorted by distance, for each two faces.
    let within = least + 2.0 * off;
    let mut found: BTreeMap<[usize; 2], Vec<(f64, Vec3, Vec3)>> = BTreeMap::new();
    let (mut looked, mut all) = (0usize, true);
    let mut stack = vec![(0usize, 0usize)];
    while let Some((i, j)) = stack.pop() {
        if gap(i, j) > within {
            continue;
        }
        let next = split(i, j);
        if !next.is_empty() {
            stack.extend(next);
            continue;
        }
        for &s in &a.order[a.tree[i].from..a.tree[i].to] {
            for &t in &b.order[b.tree[j].from..b.tree[j].to] {
                let (d, x, y) = between(corners(&a.mesh, s as usize), corners(&b.mesh, t as usize));
                looked += 1;
                if d <= within {
                    found.entry([a.mesh.face_of_triangle[s as usize] as usize, b.mesh.face_of_triangle[t as usize] as usize]).or_default().push((d, x, y));
                }
            }
        }
        if looked > MOST_PAIRS {
            all = false;
            break;
        }
    }
    let mut out: Vec<(f64, Place)> = Vec::new();
    for (faces, mut list) in found {
        list.sort_by(|p, q| p.0.total_cmp(&q.0));
        let apart = 0.08 * a.index.face_box(faces[0]).diagonal().min(b.index.face_box(faces[1]).diagonal());
        let mut kept: Vec<(f64, Vec3, Vec3)> = Vec::new();
        for (d, x, y) in list {
            if kept.iter().all(|k| k.1.dist(x) > apart && k.2.dist(y) > apart) {
                if kept.len() == MOST_PLACES {
                    all = false;
                    break;
                }
                kept.push((d, x, y));
            }
        }
        out.extend(kept.into_iter().map(|(d, x, y)| (d, (faces, x, y))));
    }
    out.sort_by(|p, q| p.0.total_cmp(&q.0));
    (out.into_iter().map(|p| p.1).collect(), least, all)
}

/// What a point is on: a face, away from its edges, an edge and where on it, or an edge's end.
#[derive(Clone, Copy, Debug, PartialEq)]
enum On {
    Face(usize),
    Edge(usize, f64),
    Corner,
}

impl Side<'_> {
    /// The point of a face that's nearest to `p`, near where `p` is.
    fn foot(&self, f: usize, p: Vec3, tol: f64) -> (Vec3, On) {
        let on = self.body.faces[f].surface.project(p);
        let mut best = (f64::INFINITY, on, On::Face(f));
        if !matches!(self.index.locate_on_face(f, on, tol), FaceLoc::Outside) {
            best.0 = on.dist(p);
        }
        for c in self.body.faces[f].loops.iter().flatten() {
            let e = &self.body.edges[c.edge];
            let (t, d) = e.curve.closest(p, e.t0, e.t1);
            // On the face where it's as near, as a point on an edge can't be followed into it.
            if d < best.0 - tol {
                let at = e.curve.eval(t);
                let room = 1e-9 * (e.t1 - e.t0).abs();
                best = (d, at, if (t - e.t0).abs() <= room || (t - e.t1).abs() <= room { On::Corner } else { On::Edge(c.edge, t) });
            }
        }
        (best.1, best.2)
    }

    /// The directions a point can go, and where it comes to if it goes `s` along each.
    fn ways(&self, on: On, x: Vec3) -> Vec<Vec3> {
        match on {
            On::Face(f) => {
                let n = self.body.faces[f].surface.normal(x);
                let u = n.any_perpendicular();
                vec![u, n.cross(u)]
            }
            On::Edge(e, t) => vec![self.body.edges[e].curve.derivative(t)],
            On::Corner => Vec::new(),
        }
    }

    fn go(&self, on: On, x: Vec3, ways: &[Vec3], s: &[f64]) -> (Vec3, On) {
        match on {
            On::Face(f) => (self.body.faces[f].surface.project(x + ways[0] * s[0] + ways[1] * s[1]), on),
            On::Edge(e, t) => {
                let edge = &self.body.edges[e];
                let t = (t + s[0]).clamp(edge.t0.min(edge.t1), edge.t0.max(edge.t1));
                (edge.curve.eval(t), On::Edge(e, t))
            }
            On::Corner => (x, on),
        }
    }
}

/// Moves two points, one on each of two faces, as near to each other as they come from there, and says whether they got to
/// where they can't go nearer.
fn follow(sides: &[Side; 2], faces: [usize; 2], start: [Vec3; 2], size: f64, chord: f64) -> ([Vec3; 2], bool) {
    let tol = 1e-9 * size;
    let (x, on_x) = sides[0].foot(faces[0], start[1], tol);
    let (y, on_y) = sides[1].foot(faces[1], x, tol);
    let (mut at, mut on) = ([x, y], [on_x, on_y]);
    let mut settled = false;
    for _ in 0..60 {
        let before = at[0].dist(at[1]);
        // One after the other onto the nearest of its face, which also finds what each is on.
        (at[0], on[0]) = sides[0].foot(faces[0], at[1], tol);
        (at[1], on[1]) = sides[1].foot(faces[1], at[0], tol);
        let (next, still) = slide(sides, on, at, size, chord);
        let inside = |on: &[On; 2], p: &[Vec3; 2], k: usize| match on[k] {
            On::Face(f) => !matches!(sides[k].index.locate_on_face(f, p[k], tol), FaceLoc::Outside),
            _ => true,
        };
        let stayed = inside(&on, &next, 0) && inside(&on, &next, 1);
        if next[0].dist(next[1]) <= at[0].dist(at[1]) && stayed {
            at = next;
            if still && (0..2).all(|k| sides[k].foot(faces[k], at[1 - k], tol).0.dist(at[1 - k]) >= at[0].dist(at[1]) - tol) {
                settled = true;
                break;
            }
        }
        if !stayed {
            // Slid off a face: as far that way as the face goes, and on along the edge it left over. The other can then slide
            // off its own, and either come to an edge's end.
            let (mut p, mut held) = (next, on);
            for _ in 0..4 {
                for k in 0..2 {
                    if !inside(&held, &p, k) {
                        (p[k], held[k]) = sides[k].foot(faces[k], p[k], tol);
                        // The other goes along with it, as it may still be on its own face where this one left.
                        (p[1 - k], held[1 - k]) = sides[1 - k].foot(faces[1 - k], p[k], tol);
                    }
                }
                if p[0].dist(p[1]) < at[0].dist(at[1]) {
                    at = p;
                }
                p = slide(sides, held, p, size, chord).0;
                if inside(&held, &p, 0) && inside(&held, &p, 1) {
                    if p[0].dist(p[1]) < at[0].dist(at[1]) {
                        at = p;
                    }
                    break;
                }
            }
        }
        if at[0].dist(at[1]) <= tol {
            settled = true;
            break;
        }
        // Neither going back and forth between the two faces nor along them gets any nearer. Where that's slow because the two
        // are nearly as far apart all along, there's as little left to gain.
        if (before - at[0].dist(at[1])).abs() <= 1e-13 * size {
            settled = true;
            break;
        }
    }
    (at, settled)
}

/// Newton's method for half the squared distance, over the ways the two points can go on what they're on.
fn slide(sides: &[Side; 2], mut on: [On; 2], mut at: [Vec3; 2], size: f64, chord: f64) -> ([Vec3; 2], bool) {
    let half = |p: [Vec3; 2]| 0.5 * (p[0] - p[1]).norm2();
    for _ in 0..30 {
        let ways = [sides[0].ways(on[0], at[0]), sides[1].ways(on[1], at[1])];
        let (n0, n) = (ways[0].len(), ways[0].len() + ways[1].len());
        let d = at[0] - at[1];
        let way = |i: usize| if i < n0 { ways[0][i] } else { -ways[1][i - n0] };
        let g: Vec<f64> = (0..n).map(|i| way(i).dot(d)).collect();
        // Square to every way it can go, by the sine of the angle.
        if (0..n).all(|i| g[i].abs() <= 1e-10 * way(i).norm() * d.norm().max(1e-6 * size)) {
            return (at, true);
        }
        let go = |s: &[f64]| {
            let (x, p) = sides[0].go(on[0], at[0], &ways[0], &s[..n0]);
            let (y, q) = sides[1].go(on[1], at[1], &ways[1], &s[n0..]);
            ([x, y], [p, q])
        };
        // How it bends, by going a little each way: only what each point does by itself, as the rest is known.
        let small: Vec<f64> = (0..n).map(|i| (0.05 * chord).max(1e-5 * size) / way(i).norm().max(1e-300)).collect();
        let bent = |i: usize, j: usize| -> f64 {
            let to = |a: f64, b: f64| {
                let mut s = vec![0.0; n];
                s[i] += a * small[i];
                s[j] += b * small[j];
                let p = go(&s).0;
                (p[0] - p[1]).dot(d)
            };
            if i == j {
                (to(1.0, 0.0) + to(-1.0, 0.0) - 2.0 * d.dot(d)) / (small[i] * small[i])
            } else {
                (to(1.0, 1.0) + to(-1.0, -1.0) - to(1.0, -1.0) - to(-1.0, 1.0)) / (4.0 * small[i] * small[j])
            }
        };
        let mut h = vec![vec![0.0; n]; n];
        for i in 0..n {
            for j in i..n {
                let own = (i < n0) == (j < n0);
                h[i][j] = way(i).dot(way(j)) + if own { bent(i, j) } else { 0.0 };
                h[j][i] = h[i][j];
            }
        }
        let now = half(at);
        let mut damp = 1e-12;
        let mut moved = false;
        while damp < 1e6 {
            let mut m = h.clone();
            for i in 0..n {
                m[i][i] += damp * way(i).norm2();
            }
            if let Some(mut s) = solved(m, g.iter().map(|x| -x).collect()) {
                let far = (0..n).map(|i| s[i].abs() * way(i).norm()).fold(0.0, f64::max);
                let most = 0.05 * size;
                if far > most {
                    s.iter_mut().for_each(|x| *x *= most / far);
                }
                let (p, q) = go(&s);
                if half(p) < now {
                    moved = now - half(p) > 1e-15 * now;
                    (at, on) = (p, q);
                    break;
                }
            }
            damp *= 30.0;
        }
        if !moved {
            // As near as rounding lets it come: right if it's nearly square already.
            let square = (0..n).all(|i| g[i].abs() <= 1e-6 * way(i).norm() * d.norm().max(1e-6 * size));
            return (at, square);
        }
    }
    (at, false)
}

/// Solves a symmetric system that has to be positive, or gives nothing if it isn't.
fn solved(mut m: Vec<Vec<f64>>, mut r: Vec<f64>) -> Option<Vec<f64>> {
    let n = r.len();
    for i in 0..n {
        for j in 0..i {
            m[i][j] = (m[i][j] - (0..j).map(|k| m[i][k] * m[j][k]).sum::<f64>()) / m[j][j];
        }
        let d = m[i][i] - (0..i).map(|k| m[i][k] * m[i][k]).sum::<f64>();
        if !(d > 0.0) {
            return None;
        }
        m[i][i] = d.sqrt();
        r[i] = (r[i] - (0..i).map(|k| m[i][k] * r[k]).sum::<f64>()) / m[i][i];
    }
    for i in (0..n).rev() {
        r[i] = (r[i] - (i + 1..n).map(|k| m[k][i] * r[k]).sum::<f64>()) / m[i][i];
    }
    Some(r)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build::box_solid;

    fn block(at: f64, size: f64) -> Body {
        box_solid(&Frame { origin: v3(at, at, at), ..Frame::WORLD }, size, size, size, 1).unwrap()
    }

    /// Bodies are only said to be apart where they are, by about as much as they should be: not where one comes too near,
    /// touches the other or runs through it.
    #[test]
    fn surfaces_apart_are_told_from_ones_that_meet() {
        let outside = block(0.0, 20.0);
        for (inside, apart) in [(block(2.0, 16.0), true), (block(2.0, 17.5), false), (block(2.0, 18.0), false), (block(2.0, 30.0), false), (block(0.5, 5.0), false)] {
            assert_eq!(surfaces_apart(&outside, &inside, 2.0).unwrap(), apart, "{:?}", inside.aabb());
        }
        // A hollow taken out without looking where the two meet is the same as one taken out looking.
        let ball = crate::build::sphere(&Frame { origin: v3(10.0, 10.0, 10.0), ..Frame::WORLD }, 7.0, 2).unwrap();
        assert!(surfaces_apart(&outside, &ball, 3.0).unwrap());
        let (one, other) = (crate::boolean::subtract_apart(&outside, &ball).unwrap(), crate::boolean::subtract(&outside, &ball).unwrap());
        assert_eq!((one.faces.len(), one.edges.len(), one.shells.len()), (other.faces.len(), other.edges.len(), other.shells.len()));
        assert_eq!(crate::mass::mass_properties(&one).volume, crate::mass::mass_properties(&other).volume);
    }
}
