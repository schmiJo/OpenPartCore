//! A view of a body, as a drawing shows it: each edge projected onto the view's plane and cut into what's seen and what's
//! hidden behind the body, the outlines curved faces show where they turn away, the cut faces of a section, and the
//! circles seen face on and the axes seen side on, for center marks and lines.
//!
//! What hides what is worked out against a fine mesh of the body, in the view's plane, so a point counts as hidden when
//! some triangle is in front of it by more than twice the mesh's own error. The edges themselves are exact, from the
//! body. An outline where a curved face turns away is found from the mesh, then moved onto the exact line on a cylinder,
//! cone or sphere.

use coreshape::math::*;
use coreshape::{tessellate, Body, Curve, Mesh, Surface, TessParams};
use std::collections::HashMap;

/// Which way a view looks: `toward` points at the viewer, and `right` and `up` lie across the sheet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewFrame {
    pub right: Vec3,
    pub up: Vec3,
    pub toward: Vec3,
}

impl ViewFrame {
    /// A view looking along `-toward`, with `up` as near as it can be to the given direction.
    pub fn looking(toward: Vec3, up_hint: Vec3) -> ViewFrame {
        let toward = toward.normalized();
        let mut up = up_hint - toward * up_hint.dot(toward);
        if up.norm() < 1e-9 {
            up = toward.any_perpendicular();
        }
        let up = up.normalized();
        ViewFrame { right: up.cross(toward), up, toward }
    }

    pub fn flat(&self, p: Vec3) -> Vec2 {
        v2(p.dot(self.right), p.dot(self.up))
    }

    fn depth(&self, p: Vec3) -> f64 {
        p.dot(self.toward)
    }
}

/// A circle seen face on: where its center is in the view, its radius, and its center in the model.
#[derive(Clone, Debug, PartialEq)]
pub struct Circle {
    pub center: Vec2,
    pub radius: f64,
    pub at: Vec3,
    /// How far the body's edges go round the circle, in radians, each edge counted: a hole's two rims are twice round.
    pub sweep: f64,
    /// Where each of those edges is on it, from and to, in radians anticlockwise from the view's right.
    pub arcs: Vec<(f64, f64)>,
    /// Whether any of them can be seen, other than through a gap.
    pub seen: bool,
}

impl Circle {
    /// How much of the circle there are edges on, in radians, each place counted once.
    pub fn covered(&self) -> f64 {
        // Each arc unrolled from 0, one past the full turn in two.
        let mut spans: Vec<(f64, f64)> = Vec::new();
        for &(a, b) in &self.arcs {
            let from = a.rem_euclid(TAU);
            let to = from + (b - a).min(TAU);
            spans.push((from, to.min(TAU)));
            if to > TAU {
                spans.push((0.0, to - TAU));
            }
        }
        spans.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (mut sum, mut end) = (0.0, 0.0f64);
        for (a, b) in spans {
            sum += (b - a.max(end)).max(0.0);
            end = end.max(b);
        }
        sum
    }

    pub fn whole(&self) -> bool {
        self.covered() > TAU - 1e-6
    }

    /// Whether there's an edge on it at an angle.
    pub fn has(&self, angle: f64) -> bool {
        self.arcs.iter().any(|&(a, b)| (angle - a + 1e-9).rem_euclid(TAU) <= b - a + 2e-9)
    }
}

/// What's in front of what in a view: its mesh, and how much farther forward something has to be to hide a point.
#[derive(Debug)]
struct Sight {
    screen: Screen,
    margin: f64,
}

/// What a view shows, in the model's units, in the view's plane.
#[derive(Clone, Debug, Default)]
pub struct ViewLines {
    pub visible: Vec<Vec<Vec2>>,
    pub hidden: Vec<Vec<Vec2>>,
    /// Edges between faces that meet smoothly, as at a fillet: drawn thin, and only where they're seen.
    pub tangent: Vec<Vec<Vec2>>,
    /// The cut faces of a section, as triangles, for hatching.
    pub cut: Vec<[Vec2; 3]>,
    /// How each of those triangles is hatched, under `HATCHINGS`: parts beside each other differently.
    pub hatching: Vec<u8>,
    pub circles: Vec<Circle>,
    /// Axes of round faces seen side on, from end to end.
    pub axes: Vec<(Vec2, Vec2)>,
    pub lo: Vec2,
    pub hi: Vec2,
    sight: Option<std::rc::Rc<Sight>>,
}

impl ViewLines {
    /// Whether something is in front of a point of the view, which is as far along `toward` as `depth`.
    pub fn covered(&self, at: Vec2, depth: f64) -> bool {
        self.sight.as_ref().is_some_and(|s| s.screen.covered(at, depth, s.margin))
    }
}

/// The faces a section's cut made, by the tag the cut gives them.
pub const CUT_FEATURE: u32 = u32::MAX - 31;

/// How much of a round edge or face has to be seen for it to get a center mark or line where hidden lines aren't drawn.
const SEEN_SHARE: f64 = 0.25;

/// How many kinds of hatching there are: up to the right, up to the left, and each of them with its lines halfway between.
pub const HATCHINGS: u8 = 4;

/// Points along an edge: its ends if it's straight, and otherwise enough that it turns little from one to the next.
pub(crate) fn along_edge(body: &Body, e: usize) -> Vec<Vec3> {
    let edge = &body.edges[e];
    let n = if matches!(edge.curve, Curve::Line { .. }) { 1 } else { 96 };
    (0..=n).map(|k| edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / n as f64)).collect()
}

/// How far round an axis some faces go, in radians: as far as their edges do, as a face reaches all the way round between
/// them.
pub(crate) fn turn(body: &Body, faces: &[usize], axis: &Frame) -> f64 {
    let mut there = [false; 360];
    for c in faces.iter().flat_map(|f| body.faces[*f].loops.iter().flatten()) {
        // A straight line on a cylinder or a cone is at one angle.
        if matches!(body.edges[c.edge].curve, Curve::Line { .. }) {
            continue;
        }
        let angles: Vec<f64> = along_edge(body, c.edge).iter().map(|p| axis.to_local(*p)).map(|q| q.y.atan2(q.x).to_degrees()).collect();
        for w in angles.windows(2) {
            let step = (w[1] - w[0] + 540.0).rem_euclid(360.0) - 180.0;
            let (from, to) = (w[0].min(w[0] + step), w[0].max(w[0] + step));
            for k in (from + 0.5).floor() as i64..=(to - 0.5).floor() as i64 {
                there[k.rem_euclid(360) as usize] = true;
            }
        }
    }
    (there.iter().filter(|x| **x).count() as f64).to_radians()
}

/// Whether that's half a turn or more, as a hole's or a slot's end is, and a fillet between two faces isn't.
pub(crate) const HALF_TURN: f64 = 177.0 * PI / 180.0;

/// The axes of the cylinders and cones that go at least half round: a point on each and its direction. The rest are fillets
/// and rounded corners, which get no center lines.
pub(crate) fn round_axes(body: &Body) -> Vec<(Vec3, Vec3)> {
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for (f, face) in body.faces.iter().enumerate() {
        if matches!(face.surface, Surface::Cylinder { .. } | Surface::Cone { .. }) {
            match groups.iter_mut().find(|g| same_surface(&body.faces[g[0]].surface, &face.surface)) {
                Some(g) => g.push(f),
                None => groups.push(vec![f]),
            }
        }
    }
    let of = |g: &Vec<usize>| *body.faces[g[0]].surface.frame();
    groups.iter().filter(|g| turn(body, g, &of(g)) >= HALF_TURN).map(|g| (of(g).origin, of(g).z)).collect()
}

/// Triangles in the view's plane, bucketed in a grid, with the depth of each corner.
#[derive(Debug)]
struct Screen {
    tris: Vec<([Vec2; 3], [f64; 3])>,
    lo: Vec2,
    cell: f64,
    nx: usize,
    ny: usize,
    cells: Vec<Vec<u32>>,
}

impl Screen {
    fn new(mesh: &Mesh, view: &ViewFrame) -> Screen {
        let mut tris = Vec::with_capacity(mesh.triangles.len());
        let (mut lo, mut hi) = (v2(f64::INFINITY, f64::INFINITY), v2(f64::NEG_INFINITY, f64::NEG_INFINITY));
        for t in &mesh.triangles {
            let p = [mesh.positions[t[0] as usize], mesh.positions[t[1] as usize], mesh.positions[t[2] as usize]];
            let q = [view.flat(p[0]), view.flat(p[1]), view.flat(p[2])];
            // Seen edge on, a triangle covers nothing.
            let area = (q[1] - q[0]).cross(q[2] - q[0]);
            let size = (q[1] - q[0]).norm().max((q[2] - q[0]).norm());
            if !(area.abs() > 1e-12 * size * size) {
                continue;
            }
            for v in q {
                lo = v2(lo.x.min(v.x), lo.y.min(v.y));
                hi = v2(hi.x.max(v.x), hi.y.max(v.y));
            }
            tris.push((q, [view.depth(p[0]), view.depth(p[1]), view.depth(p[2])]));
        }
        if tris.is_empty() {
            return Screen { tris, lo: v2(0.0, 0.0), cell: 1.0, nx: 1, ny: 1, cells: vec![Vec::new()] };
        }
        let side = ((tris.len() as f64).sqrt() * 1.5).ceil().clamp(1.0, 600.0);
        let cell = ((hi.x - lo.x).max(hi.y - lo.y) / side).max(1e-9);
        let (nx, ny) = (((hi.x - lo.x) / cell).floor() as usize + 1, ((hi.y - lo.y) / cell).floor() as usize + 1);
        let mut cells = vec![Vec::new(); nx * ny];
        for (i, (q, _)) in tris.iter().enumerate() {
            let (mut a, mut b) = (q[0], q[0]);
            for v in &q[1..] {
                a = v2(a.x.min(v.x), a.y.min(v.y));
                b = v2(b.x.max(v.x), b.y.max(v.y));
            }
            let (x0, x1) = (((a.x - lo.x) / cell) as usize, (((b.x - lo.x) / cell) as usize).min(nx - 1));
            let (y0, y1) = (((a.y - lo.y) / cell) as usize, (((b.y - lo.y) / cell) as usize).min(ny - 1));
            for y in y0..=y1 {
                for x in x0..=x1 {
                    cells[y * nx + x].push(i as u32);
                }
            }
        }
        Screen { tris, lo, cell, nx, ny, cells }
    }

    /// Whether some triangle is in front of this point, by more than `margin`.
    fn covered(&self, at: Vec2, depth: f64, margin: f64) -> bool {
        let (x, y) = ((at.x - self.lo.x) / self.cell, (at.y - self.lo.y) / self.cell);
        if x < 0.0 || y < 0.0 {
            return false;
        }
        let (x, y) = (x as usize, y as usize);
        if x >= self.nx || y >= self.ny {
            return false;
        }
        for &i in &self.cells[y * self.nx + x] {
            let (q, d) = &self.tris[i as usize];
            let (e1, e2, r) = (q[1] - q[0], q[2] - q[0], at - q[0]);
            let det = e1.cross(e2);
            let (s, t) = (r.cross(e2) / det, e1.cross(r) / det);
            // On its edges too: a point on a line between two triangles in front of it is behind both. A triangle of the
            // point's own face is at its depth, which the margin leaves alone.
            let rim = 1e-9;
            if s < -rim || t < -rim || s + t > 1.0 + rim {
                continue;
            }
            let there = d[0] + (d[1] - d[0]) * s + (d[2] - d[0]) * t;
            if there > depth + margin {
                return true;
            }
        }
        false
    }
}

/// Whether two faces' surfaces are the same, so that an edge between them is only where a round face was cut in two.
pub(crate) fn same_surface(a: &Surface, b: &Surface) -> bool {
    let near = |x: f64, y: f64| (x - y).abs() <= 1e-9 * x.abs().max(y.abs()).max(1.0);
    let frames = |f: &Frame, g: &Frame| f.origin.dist(g.origin) <= 1e-9 * f.origin.norm().max(1.0) && f.z.cross(g.z).norm() < 1e-9;
    match (a, b) {
        (Surface::Plane(f), Surface::Plane(g)) => f.z.cross(g.z).norm() < 1e-9 && (g.origin - f.origin).dot(f.z).abs() < 1e-9,
        (Surface::Cylinder { frame: f, radius: r }, Surface::Cylinder { frame: g, radius: s }) => {
            near(*r, *s) && f.z.cross(g.z).norm() < 1e-9 && { let d = g.origin - f.origin; (d - f.z * d.dot(f.z)).norm() < 1e-9 * r.max(1.0) }
        }
        (Surface::Sphere { frame: f, radius: r }, Surface::Sphere { frame: g, radius: s }) => near(*r, *s) && f.origin.dist(g.origin) < 1e-9 * r.max(1.0),
        (Surface::Cone { frame: f, radius: r, half_angle: h }, Surface::Cone { frame: g, radius: s, half_angle: k }) => frames(f, g) && near(*r, *s) && near(*h, *k),
        (Surface::Torus { frame: f, major: a1, minor: b1 }, Surface::Torus { frame: g, major: a2, minor: b2 }) => frames(f, g) && near(*a1, *a2) && near(*b1, *b2),
        (Surface::Free { patch: p, .. }, Surface::Free { patch: q, .. }) => std::sync::Arc::ptr_eq(p, q),
        (Surface::Extruded { curve: p, .. }, Surface::Extruded { curve: q, .. }) | (Surface::Revolved { curve: p, .. }, Surface::Revolved { curve: q, .. }) => std::sync::Arc::ptr_eq(p, q),
        _ => false,
    }
}

/// A point on a face's surface moved onto the exact outline that surface shows from this view, where there's a formula.
fn onto_outline(surface: &Surface, p: Vec3, toward: Vec3) -> Vec3 {
    match surface {
        Surface::Cylinder { frame, radius } => {
            let t = (p - frame.origin).dot(frame.z);
            let side = frame.z.cross(toward);
            if side.norm() < 1e-9 {
                return p;
            }
            let side = side.normalized();
            let sign = if (p - frame.origin).dot(side) >= 0.0 { 1.0 } else { -1.0 };
            frame.origin + frame.z * t + side * (sign * radius)
        }
        Surface::Sphere { frame, radius } => {
            let r = p - frame.origin;
            let flat = r - toward * r.dot(toward);
            if flat.norm() < 1e-12 {
                return p;
            }
            frame.origin + flat.normalized() * *radius
        }
        _ => p,
    }
}

/// Splits a run of points along a curve into what's seen and what's hidden: each piece, and whether it's hidden.
/// Between samples whose answers differ, the change is found by halving. Points closer together than `step` in the
/// view aren't sampled further. `off` moves each point to where it's looked at from, if that isn't where it is.
fn split_by_sight(points: &[Vec3], off: &[Vec3], view: &ViewFrame, screen: &Screen, margin: f64, step: f64) -> Vec<(bool, Vec<Vec2>)> {
    if points.len() < 2 {
        return Vec::new();
    }
    let hidden_at = |(p, o): (Vec3, Vec3)| screen.covered(view.flat(p + o), view.depth(p + o), margin);
    let off_at = |i: usize| off.get(i).copied().unwrap_or(Vec3::ZERO);
    // Every sample, close enough together in the view.
    let mut samples: Vec<(Vec3, Vec3)> = vec![(points[0], off_at(0))];
    for (i, w) in points.windows(2).enumerate() {
        let (from, to) = (off_at(i), off_at(i + 1));
        let n = ((view.flat(w[1]) - view.flat(w[0])).norm() / step).ceil().clamp(1.0, 2000.0) as usize;
        for k in 1..=n {
            let t = k as f64 / n as f64;
            samples.push((w[0] + (w[1] - w[0]) * t, from + (to - from) * t));
        }
    }
    let states: Vec<bool> = samples.iter().map(|p| hidden_at(*p)).collect();
    let mut runs: Vec<(bool, Vec<Vec2>)> = Vec::new();
    let mut current: Vec<Vec2> = vec![view.flat(samples[0].0)];
    let mut state = states[0];
    for i in 1..samples.len() {
        if states[i] == state {
            current.push(view.flat(samples[i].0));
            continue;
        }
        // Where it changes, between this sample and the last.
        let (mut a, mut b) = (samples[i - 1], samples[i]);
        for _ in 0..24 {
            let m = ((a.0 + b.0) * 0.5, (a.1 + b.1) * 0.5);
            if hidden_at(m) == state {
                a = m;
            } else {
                b = m;
            }
        }
        let at = view.flat((a.0 + b.0) * 0.5);
        current.push(at);
        runs.push((state, std::mem::take(&mut current)));
        current.push(at);
        current.push(view.flat(samples[i].0));
        state = states[i];
    }
    runs.push((state, current));
    // Not the ones too short to draw.
    runs.retain(|(_, run)| run.len() >= 2 && run.windows(2).map(|w| (w[1] - w[0]).norm()).sum::<f64>() >= step * 0.05);
    runs
}

/// The pieces of the lines kept so far, bucketed in a grid, to find what's under a point without looking at all of them.
struct Kept {
    tol: f64,
    cell: f64,
    cells: HashMap<(i64, i64), Vec<(Vec2, Vec2)>>,
}

impl Kept {
    /// `cell` is about as long as the pieces are.
    fn new(tol: f64, cell: f64) -> Kept {
        Kept { tol, cell: cell.max(4.0 * tol), cells: HashMap::new() }
    }

    fn add(&mut self, run: &[Vec2]) {
        // A little more than the distance that counts, so that rounding can't put a point in a cell its piece isn't in.
        let room = 1.5 * self.tol;
        let at = |x: f64| (x / self.cell).floor() as i64;
        for w in run.windows(2) {
            let (a, b) = (w[0], w[1]);
            for x in at(a.x.min(b.x) - room)..=at(a.x.max(b.x) + room) {
                for y in at(a.y.min(b.y) - room)..=at(a.y.max(b.y) + room) {
                    self.cells.entry((x, y)).or_default().push((a, b));
                }
            }
        }
    }

    fn near(&self, p: Vec2) -> bool {
        let Some(list) = self.cells.get(&((p.x / self.cell).floor() as i64, (p.y / self.cell).floor() as i64)) else { return false };
        list.iter().any(|&(a, b)| {
            let d = b - a;
            let len2 = d.dot(d);
            let t = if len2 > 0.0 { ((p - a).dot(d) / len2).clamp(0.0, 1.0) } else { 0.0 };
            p.dist(a + d * t) <= self.tol
        })
    }

    /// Whether every point of a run, and the middle of each of its pieces, is on one of these lines.
    fn has(&self, run: &[Vec2]) -> bool {
        run.iter().all(|p| self.near(*p)) && run.windows(2).all(|w| self.near((w[0] + w[1]) * 0.5))
    }
}

/// What a piece of a line in the view is, as far as it can be said exactly.
enum Shape {
    Straight(Vec2, Vec2),
    /// On a circle: from an angle, counterclockwise for `sweep`.
    Arc { center: Vec2, radius: f64, from: f64, sweep: f64 },
    Other,
}

/// A piece of a line the view has: its points, close together, and what it is.
struct Piece {
    points: Vec<Vec2>,
    shape: Shape,
}

impl Piece {
    /// `on` is the circle it's on, if it's on one.
    fn new(points: Vec<Vec2>, on: Option<(Vec2, f64)>, straight: f64) -> Piece {
        let shape = if let Some((center, radius)) = on {
            let angle = |p: Vec2| (p.y - center.y).atan2(p.x - center.x);
            let sweep: f64 = points.windows(2).map(|w| (w[0] - center).cross(w[1] - center).atan2((w[0] - center).dot(w[1] - center))).sum();
            let from = if sweep >= 0.0 { angle(points[0]) } else { angle(points[points.len() - 1]) };
            Shape::Arc { center, radius, from, sweep: sweep.abs().min(TAU) }
        } else {
            let mut ends = points.clone();
            straighten(&mut ends, straight);
            if ends.len() == 2 { Shape::Straight(ends[0], ends[1]) } else { Shape::Other }
        };
        Piece { points, shape }
    }
}

/// The stretches some spans cover, and `without` don't: joined where they lie over each other, and with `join` where they only
/// meet too. Ones shorter than `least` are left out.
fn covered_by(spans: &[(f64, f64)], without: &[(f64, f64)], join: bool, least: f64) -> Vec<(f64, f64)> {
    let mut at: Vec<f64> = spans.iter().chain(without).flat_map(|s| [s.0, s.1]).collect();
    at.sort_by(f64::total_cmp);
    at.dedup_by(|b, a| *b - *a <= least);
    let over = |list: &[(f64, f64)], x: f64| list.iter().any(|s| s.0 < x && x < s.1);
    // Where something begins or ends, only one that goes well past it on both sides holds it together.
    let through = |x: f64| join || spans.iter().any(|s| s.0 < x - least && x + least < s.1);
    let mut out: Vec<(f64, f64)> = Vec::new();
    for w in at.windows(2) {
        let middle = 0.5 * (w[0] + w[1]);
        if !over(spans, middle) || over(without, middle) {
            continue;
        }
        match out.last_mut() {
            Some(last) if last.1 == w[0] && through(w[0]) => last.1 = w[1],
            _ => out.push((w[0], w[1])),
        }
    }
    out
}

/// Pieces that lie over each other made one, and with what's under one of `above` taken away: so that dashes don't fill
/// each other's gaps, and a circle made of two halves is a circle.
fn merged(pieces: &[Piece], above: &[Piece], tol: f64) -> Vec<Vec<Vec2>> {
    // In the order the pieces came, each by the first one on its line or circle.
    let mut out: Vec<(usize, Vec<Vec2>)> = Vec::new();
    // Straight ones, by the line they're on, longest first, as that says best which way the line goes.
    struct Along {
        origin: Vec2,
        dir: Vec2,
        first: usize,
        spans: [Vec<(f64, f64)>; 2],
    }
    let mut ends: Vec<(usize, Vec2, Vec2, usize)> = Vec::new();
    for (k, list) in [pieces, above].into_iter().enumerate() {
        ends.extend(list.iter().enumerate().filter_map(|(n, p)| if let Shape::Straight(a, b) = p.shape { Some((k, a, b, n)) } else { None }));
    }
    ends.sort_by(|a, b| b.1.dist(b.2).total_cmp(&a.1.dist(a.2)));
    let mut lines: Vec<Along> = Vec::new();
    // By their direction, in whole degrees, so that only ones that go nearly the same way are compared.
    let mut by_way: Vec<Vec<usize>> = vec![Vec::new(); 180];
    for (k, a, b, n) in ends {
        let d = (b - a).normalized();
        let way = (d.y.atan2(d.x).to_degrees().rem_euclid(180.0) as usize).min(179);
        let on = |l: &Along, p: Vec2| l.dir.cross(p - l.origin).abs() <= tol;
        let found = [way, (way + 1) % 180, (way + 179) % 180].into_iter().flat_map(|w| by_way[w].iter().copied()).find(|&i| on(&lines[i], a) && on(&lines[i], b));
        let i = found.unwrap_or_else(|| {
            lines.push(Along { origin: a, dir: d, first: usize::MAX, spans: Default::default() });
            by_way[way].push(lines.len() - 1);
            lines.len() - 1
        });
        let l = &mut lines[i];
        if k == 0 {
            l.first = l.first.min(n);
        }
        let (s, t) = ((a - l.origin).dot(l.dir), (b - l.origin).dot(l.dir));
        l.spans[k].push((s.min(t), s.max(t)));
    }
    for l in &lines {
        out.extend(covered_by(&l.spans[0], &l.spans[1], false, tol).into_iter().map(|(s, t)| (l.first, vec![l.origin + l.dir * s, l.origin + l.dir * t])));
    }
    // Arcs, by their circle.
    let mut circles: Vec<(Vec2, f64, [Vec<(f64, f64)>; 2], usize)> = Vec::new();
    for (k, list) in [pieces, above].into_iter().enumerate() {
        for (n, p) in list.iter().enumerate() {
            let Shape::Arc { center, radius, from, sweep } = p.shape else { continue };
            let i = circles.iter().position(|c| c.0.dist(center) <= tol && (c.1 - radius).abs() <= tol).unwrap_or_else(|| {
                circles.push((center, radius, Default::default(), n));
                circles.len() - 1
            });
            circles[i].2[k].push((from, sweep));
        }
    }
    for (center, radius, spans, order) in &circles {
        let Some(&(first, _)) = spans[0].first() else { continue };
        let least = tol / radius;
        // Unrolled from where the first one starts, those that go on past there in two.
        let unrolled = |list: &[(f64, f64)]| -> Vec<(f64, f64)> {
            list.iter()
                .flat_map(|&(from, sweep)| {
                    let a = (from - first).rem_euclid(TAU);
                    let a = if TAU - a <= least { 0.0 } else { a };
                    let b = a + sweep;
                    if b > TAU + least { vec![(a, TAU), (0.0, b - TAU)] } else { vec![(a, if TAU - b <= least { TAU } else { b })] }
                })
                .collect()
        };
        let mut runs = covered_by(&unrolled(&spans[0]), &unrolled(&spans[1]), true, least);
        // One that comes round to where the first starts goes on from there.
        if runs.len() > 1 && runs[0].0 == 0.0 && runs[runs.len() - 1].1 == TAU {
            let last = runs.pop().unwrap();
            runs[0].0 = last.0 - TAU;
        }
        out.extend(runs.into_iter().map(|(a, b)| (*order, arc_points(*center, *radius, first + a, b - a))));
    }
    out.sort_by_key(|o| o.0);
    out.into_iter().map(|o| o.1).collect()
}

/// Points round an arc, close enough together to be known for one again: every 2 degrees, and 8 pieces at least.
pub(crate) fn arc_points(center: Vec2, radius: f64, from: f64, sweep: f64) -> Vec<Vec2> {
    let n = (sweep.abs() / 2f64.to_radians()).ceil().max(8.0) as usize;
    (0..=n).map(|k| from + sweep * k as f64 / n as f64).map(|t| center + v2(t.cos(), t.sin()) * radius).collect()
}

/// Leaves out the points of a run that lie straight between their neighbours, as the samples along a straight edge do.
fn straighten(run: &mut Vec<Vec2>, tol: f64) {
    let mut kept: Vec<Vec2> = Vec::with_capacity(run.len());
    for i in 0..run.len() {
        if let (Some(a), Some(b)) = (kept.last(), run.get(i + 1)) {
            let (d, r) = (*b - *a, run[i] - *a);
            let along = r.dot(d);
            if along >= 0.0 && along <= d.dot(d) && d.cross(r).abs() <= tol * d.norm() {
                continue;
            }
        }
        kept.push(run[i]);
    }
    *run = kept;
}

/// How fine a body's mesh is for a drawing of it, in the model's units: as fine as asked, but no finer than a
/// ten-thousandth of its size.
pub fn mesh_chord(body: &Body, finest: f64) -> f64 {
    (body.aabb().diagonal() * 1e-4).max(finest).max(1e-6)
}

/// A body as a view shows it. `chord` is how far the mesh used for what hides what may be from the surfaces; `hidden`
/// says whether to keep hidden lines at all.
pub fn project(body: &Body, view: &ViewFrame, chord: f64, hidden: bool) -> coreshape::Result<ViewLines> {
    project_with(body, view, chord, hidden, &round_axes(body))
}

/// The same, given the axes that are drawn where they're seen side on. A section's are its whole body's, as what's left of a
/// hole cut lengthwise may be less than half round.
pub(crate) fn project_with(body: &Body, view: &ViewFrame, chord: f64, hidden: bool, round: &[(Vec3, Vec3)]) -> coreshape::Result<ViewLines> {
    let mesh = tessellate(body, &TessParams { chord, angle: 8f64.to_radians() })?;
    let screen = Screen::new(&mesh, view);
    let size = body.aabb().diagonal().max(1e-9);
    let margin = (2.0 * chord).max(1e-7 * size);
    let mut out = ViewLines::default();
    let (mut lo, mut hi) = (v2(f64::INFINITY, f64::INFINITY), v2(f64::NEG_INFINITY, f64::NEG_INFINITY));
    for p in &mesh.positions {
        let q = view.flat(*p);
        lo = v2(lo.x.min(q.x), lo.y.min(q.y));
        hi = v2(hi.x.max(q.x), hi.y.max(q.y));
    }
    out.lo = lo;
    out.hi = hi;
    let step = (hi - lo).norm().max(1e-9) / 600.0;
    let straight = 1e-10 * size;
    let (mut seen, mut unseen, mut smooth_ones): (Vec<Piece>, Vec<Piece>, Vec<Piece>) = Default::default();
    // The edges, each as the mesh traced it, which is on the edge itself.
    let uses = body.edge_uses();
    for (e, line) in mesh.edge_lines.iter().enumerate() {
        if e >= body.edges.len() || line.len() < 2 {
            continue;
        }
        let faces: Vec<usize> = uses[e].iter().map(|u| u.0).collect();
        // Smooth, or not an edge at all where a round face was only cut in two.
        let mid = line[line.len() / 2];
        let normal_of = |f: usize| {
            let face = &body.faces[f];
            let n = face.surface.normal(face.surface.project(mid));
            if face.flipped {
                -n
            } else {
                n
            }
        };
        let smooth = faces.len() == 2 && faces[0] != faces[1] && normal_of(faces[0]).dot(normal_of(faces[1])) > 1.0 - 1e-6;
        // A smooth edge the view sees side on all along is an outline, as where a round face was cut in two right where it
        // turns away: drawn as one. Otherwise a smooth edge within one surface isn't drawn, and one between two is thin.
        let outline = smooth && [0.2, 0.5, 0.8].iter().all(|s| {
            let at = line[((line.len() - 1) as f64 * s).round() as usize];
            let face = &body.faces[faces[0]];
            face.surface.normal(face.surface.project(at)).dot(view.toward).abs() < 1e-6
        });
        if smooth && !outline && same_surface(&body.faces[faces[0]].surface, &body.faces[faces[1]].surface) {
            continue;
        }
        let on = match &body.edges[e].curve {
            Curve::Circle { frame, radius } if frame.z.dot(view.toward).abs() > 1.0 - 1e-9 => Some((view.flat(frame.origin), *radius)),
            // Whatever runs round a cylinder seen end on is on its circle.
            _ => faces.iter().find_map(|&f| match &body.faces[f].surface {
                Surface::Cylinder { frame, radius } if frame.z.dot(view.toward).abs() > 1.0 - 1e-9 => Some((view.flat(frame.origin), *radius)),
                _ => None,
            }),
        };
        // An outline is looked at from just off its wall. Between the mesh's points it runs a little inside the round, where a
        // rounding that goes on from the wall is in front of it, and it would come out dotted.
        let off: Vec<Vec3> = if outline {
            let face = &body.faces[faces[0]];
            line.iter()
                .map(|p| {
                    let n = face.surface.normal(face.surface.project(*p)) * if face.flipped { -1.0 } else { 1.0 };
                    (n - view.toward * n.dot(view.toward)).normalized() * margin
                })
                .collect()
        } else {
            Vec::new()
        };
        let (mut in_sight, mut in_all) = (0.0, 0.0);
        for (is_hidden, run) in split_by_sight(line, &off, view, &screen, margin, step) {
            let long: f64 = run.windows(2).map(|w| w[0].dist(w[1])).sum();
            in_all += long;
            in_sight += if is_hidden { 0.0 } else { long };
            let piece = Piece::new(run, on, straight);
            match (is_hidden, smooth && !outline) {
                (false, true) => smooth_ones.push(piece),
                (false, false) => seen.push(piece),
                (true, false) if hidden => unseen.push(piece),
                _ => {}
            }
        }
        // A circle seen face on.
        if let Curve::Circle { frame, radius } = &body.edges[e].curve {
            if frame.z.dot(view.toward).abs() > 1.0 - 1e-9 {
                let center = view.flat(frame.origin);
                let edge = &body.edges[e];
                let sweep = (edge.t1 - edge.t0).abs();
                let out_to = view.flat(frame.point(edge.t0.min(edge.t1).cos(), edge.t0.min(edge.t1).sin(), 0.0) - frame.origin);
                let from = out_to.y.atan2(out_to.x);
                let arc = if frame.z.dot(view.toward) > 0.0 { (from, from + sweep) } else { (from - sweep, from) };
                match out.circles.iter_mut().find(|c| c.center.dist(center) < 1e-9 * size && (c.radius - radius).abs() < 1e-9 * size) {
                    Some(c) => {
                        c.sweep += sweep;
                        c.seen |= in_sight > SEEN_SHARE * in_all;
                        c.arcs.push(arc);
                    }
                    None => out.circles.push(Circle { center, radius: *radius, at: frame.origin, sweep, arcs: vec![arc], seen: in_sight > SEEN_SHARE * in_all }),
                }
            }
        }
    }
    // Outlines: where a curved face turns from facing the viewer to facing away, which is where its true normal, at the
    // mesh's points, is square to the view. Across each triangle whose corners differ in that, the line where it's
    // nothing, from edge to edge, as a contour is traced; then joined up by the mesh edges they cross.
    let facing: Vec<f64> = mesh.normals.iter().map(|n| n.dot(view.toward)).collect();
    let mut pieces: Vec<((u32, u32), (u32, u32), usize)> = Vec::new();
    let mut point_on: HashMap<(u32, u32), Vec3> = HashMap::new();
    for (t, tri) in mesh.triangles.iter().enumerate() {
        let face = mesh.face_of_triangle[t] as usize;
        if matches!(body.faces[face].surface, Surface::Plane(_)) {
            continue;
        }
        let ahead = |v: u32| facing[v as usize] >= 0.0;
        if ahead(tri[0]) == ahead(tri[1]) && ahead(tri[1]) == ahead(tri[2]) {
            continue;
        }
        let mut crossed = Vec::with_capacity(2);
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            if ahead(a) != ahead(b) {
                let key = (a.min(b), a.max(b));
                let (fa, fb) = (facing[key.0 as usize], facing[key.1 as usize]);
                let (pa, pb) = (mesh.positions[key.0 as usize], mesh.positions[key.1 as usize]);
                point_on.entry(key).or_insert_with(|| pa + (pb - pa) * (fa / (fa - fb)));
                crossed.push(key);
            }
        }
        if crossed.len() == 2 {
            pieces.push((crossed[0], crossed[1], face));
        }
    }
    // Joined into runs, end to end, on each face.
    let mut next: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
    for (i, (a, b, _)) in pieces.iter().enumerate() {
        next.entry(*a).or_default().push(i);
        next.entry(*b).or_default().push(i);
    }
    let mut used = vec![false; pieces.len()];
    for start in 0..pieces.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let face = pieces[start].2;
        let mut run: Vec<(u32, u32)> = vec![pieces[start].0, pieces[start].1];
        for forward in [true, false] {
            loop {
                let end = if forward { run[run.len() - 1] } else { run[0] };
                let Some(&k) = next.get(&end).and_then(|list| list.iter().find(|&&k| !used[k] && pieces[k].2 == face)) else { break };
                used[k] = true;
                let other = if pieces[k].0 == end { pieces[k].1 } else { pieces[k].0 };
                if forward {
                    run.push(other);
                } else {
                    run.insert(0, other);
                }
            }
        }
        let surface = &body.faces[face].surface;
        let points: Vec<Vec3> = run.iter().map(|k| onto_outline(surface, point_on[k], view.toward)).collect();
        // One traced on the mesh is a little inside the surface, and just beside it, the mesh in front reaches farther out: so it's
        // looked at from just off the surface, clear of its own face. How far that is, is no more than the mesh is off.
        let off: Vec<Vec3> = points
            .iter()
            .map(|p| {
                let n = surface.normal(surface.project(*p)) * if body.faces[face].flipped { -1.0 } else { 1.0 };
                let flat = n - view.toward * n.dot(view.toward);
                if flat.norm() > 0.5 { flat.normalized() * margin } else { Vec3::ZERO }
            })
            .collect();
        // A ball's outline is a circle.
        let on = if let Surface::Sphere { frame, radius } = surface { Some((view.flat(frame.origin), *radius)) } else { None };
        for (is_hidden, run) in split_by_sight(&points, &off, view, &screen, margin, step) {
            if !is_hidden {
                seen.push(Piece::new(run, on, straight));
            } else if hidden {
                unseen.push(Piece::new(run, on, straight));
            }
        }
    }
    // Lines over one another, as a back face's edge behind its front's, are drawn once, as seen if one of them is. Straight ones
    // and arcs are joined up exactly; of the others, one that lies on what's drawn already is left out.
    let tol = 1e-6 * size;
    let exact = |p: &Piece| !matches!(p.shape, Shape::Other);
    let mut kept = Kept::new(tol, step);
    let others = |list: &[Piece], over: Option<&Kept>, kept: &mut Kept| -> Vec<Vec<Vec2>> {
        list.iter().filter(|p| exact(p) && !over.is_some_and(|o| o.has(&p.points))).for_each(|p| kept.add(&p.points));
        let mut out = Vec::new();
        for p in list.iter().filter(|p| !exact(p)) {
            if !kept.has(&p.points) && !over.is_some_and(|o| o.has(&p.points)) {
                kept.add(&p.points);
                let mut run = p.points.clone();
                straighten(&mut run, straight);
                out.push(run);
            }
        }
        out
    };
    let curved = others(&seen, None, &mut kept);
    out.visible = merged(&seen, &[], tol);
    out.visible.extend(curved);
    unseen.retain(|p| !kept.has(&p.points));
    let curved = others(&unseen, Some(&kept), &mut Kept::new(tol, step));
    out.hidden = merged(&unseen, &seen, tol);
    out.hidden.extend(curved);
    out.tangent = merged(&smooth_ones, &[], tol);
    out.tangent.extend(others(&smooth_ones, None, &mut Kept::new(tol, step)));
    // Axes of round faces seen side on, from end to end of the face.
    // A gap between two parts can show a sliver of what's behind them, so a face counts as seen where some of it is along a
    // quarter of its length.
    let mut on_face: HashMap<usize, Vec<[u32; 3]>> = HashMap::new();
    if !hidden {
        for (t, tri) in mesh.triangles.iter().enumerate() {
            on_face.entry(mesh.face_of_triangle[t] as usize).or_default().push(*tri);
        }
    }
    let in_view = |f: usize, frame: &Frame, (t0, t1): (f64, f64)| -> bool {
        const STATIONS: usize = 16;
        let tris = on_face.get(&f).map_or(&[][..], |l| l.as_slice());
        let shown = (0..STATIONS).filter(|k| {
            let t = t0 + (t1 - t0) * (*k as f64 + 0.5) / STATIONS as f64;
            tris.iter().any(|tri| {
                let p = tri.map(|v| mesh.positions[v as usize]);
                let h = p.map(|q| (q - frame.origin).dot(frame.z) - t);
                // The middle of where the triangle crosses this place along the axis.
                let mut crossing = [0, 1, 2].into_iter().filter(|&i| (h[i] < 0.0) != (h[(i + 1) % 3] < 0.0)).map(|i| p[i].lerp(p[(i + 1) % 3], h[i] / (h[i] - h[(i + 1) % 3])));
                let (Some(a), Some(b)) = (crossing.next(), crossing.next()) else { return false };
                let q = a.lerp(b, 0.5);
                !screen.covered(view.flat(q), view.depth(q), margin)
            })
        });
        shown.count() as f64 >= SEEN_SHARE * STATIONS as f64
    };
    for (f, face) in body.faces.iter().enumerate() {
        let (Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. }) = &face.surface else { continue };
        if frame.z.dot(view.toward).abs() > 1e-9 {
            continue;
        }
        let on_axis = |(o, z): &(Vec3, Vec3)| z.cross(frame.z).norm() < 1e-9 && (frame.origin - *o).cross(*z).norm() < 1e-9 * size;
        if !round.iter().any(on_axis) {
            continue;
        }
        // Where hidden lines aren't drawn, a face that's hidden doesn't get one either.
        let (mut t0, mut t1) = (f64::INFINITY, f64::NEG_INFINITY);
        for c in face.loops.iter().flatten() {
            for k in 0..=8 {
                let q = body.coedge_point(*c, k as f64 / 8.0);
                let t = (q - frame.origin).dot(frame.z);
                t0 = t0.min(t);
                t1 = t1.max(t);
            }
        }
        if !(t1 > t0) || !(hidden || in_view(f, frame, (t0, t1))) {
            continue;
        }
        let (a, b) = (view.flat(frame.origin + frame.z * t0), view.flat(frame.origin + frame.z * t1));
        let fits = |x: &(Vec2, Vec2)| (x.0.dist(a) < 1e-9 * size && x.1.dist(b) < 1e-9 * size) || (x.0.dist(b) < 1e-9 * size && x.1.dist(a) < 1e-9 * size);
        if !out.axes.iter().any(fits) {
            out.axes.push((a, b));
        }
    }
    // The cut faces of a section, as the mesh has them.
    let mut solid: Vec<u32> = Vec::new();
    for (t, tri) in mesh.triangles.iter().enumerate() {
        let face = mesh.face_of_triangle[t] as usize;
        if body.faces[face].tag.feature == CUT_FEATURE {
            out.cut.push([view.flat(mesh.positions[tri[0] as usize]), view.flat(mesh.positions[tri[1] as usize]), view.flat(mesh.positions[tri[2] as usize])]);
            solid.push(body.faces[face].tag.slot);
        }
    }
    out.hatching = hatching(&out.cut, &solid, 1e-6 * size);
    out.sight = Some(std::rc::Rc::new(Sight { screen, margin }));
    Ok(out)
}

/// A body cut by a plane through `point`, the half `normal` points to taken away, for a section seen looking back along
/// `normal`. The faces the cut makes carry `CUT_FEATURE` in their tags, to be hatched, and which solid they're of in `slot`.
///
/// Each solid of the body is cut by itself, as an assembly's parts touch or overlap, which one Boolean of them all can't
/// tell from a body that doesn't close. A sheet among them is trimmed, and has no cut face. One wholly on one side of the plane is kept or left out as it is.
pub fn section(body: &Body, point: Vec3, normal: Vec3) -> coreshape::Result<Body> {
    let n = normal.normalized();
    let size = body.aabb().diagonal().max(1.0) * 4.0;
    let center = body.aabb().center();
    // A box over all of the half that goes, its near face on the plane.
    let along = center - n * (center - point).dot(n);
    let frame = Frame::new(along - n.any_perpendicular() * size - n.cross(n.any_perpendicular()) * size, n, n.any_perpendicular());
    let block = coreshape::box_solid(&frame, 2.0 * size, 2.0 * size, size, CUT_FEATURE)?;
    let solids = apart(body);
    if solids.len() < 2 {
        return coreshape::boolean::subtract(body, &block);
    }
    let near = 1e-9 * size;
    let mut kept: Vec<Body> = Vec::new();
    for (i, solid) in solids.iter().enumerate() {
        let b = solid.aabb();
        // How far the box round it reaches along the normal, either side of its middle.
        let half = (b.max - b.min) * 0.5;
        let (at, reach) = ((b.center() - point).dot(n), half.x * n.x.abs() + half.y * n.y.abs() + half.z * n.z.abs());
        if at - reach >= -near {
            continue;
        }
        if at + reach <= near {
            kept.push(solid.clone());
            continue;
        }
        let cut = if solid.sheet { coreshape::boolean::trim_sheet(solid, &block, coreshape::boolean::Keep::Outside) } else { coreshape::boolean::subtract(solid, &block) };
        let mut cut = cut.map_err(|e| {
            let (c, why) = (b.center(), match e {
                coreshape::Error::InvalidInput(what) => what,
                other => other.to_string(),
            });
            let at = [c.x, c.y, c.z].map(crate::format_length).join(", ");
            coreshape::Error::InvalidInput(format!("{} {} of {}, the one about ({at}), can't be cut: {why}", if solid.sheet { "sheet" } else { "solid" }, i + 1, solids.len()))
        })?;
        for face in cut.faces.iter_mut().filter(|f| f.tag.feature == CUT_FEATURE) {
            face.tag.slot = i as u32;
        }
        kept.push(cut);
    }
    Ok(Body::side_by_side(&kept.iter().collect::<Vec<_>>()))
}

/// The same for an assembly's parts, of which some are left whole, as shafts and bolts are drawn. One of those that's all in
/// front of the plane goes with the rest of what's taken away. Also says whether the plane goes through one that's left whole.
pub fn section_around(cut: &[Body], whole: &[Body], point: Vec3, normal: Vec3) -> coreshape::Result<(Body, bool)> {
    let n = normal.normalized();
    let mut kept: Vec<Body> = Vec::new();
    if !cut.is_empty() {
        kept.push(section(&Body::side_by_side(&cut.iter().collect::<Vec<_>>()), point, normal)?);
    }
    let mut crossed = false;
    for part in whole {
        let size = part.aabb().diagonal().max(1e-9);
        let mesh = tessellate(part, &TessParams { chord: 1e-3 * size, angle: 8f64.to_radians() })?;
        let (lo, hi) = mesh.positions.iter().map(|p| (*p - point).dot(n)).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), d| (lo.min(d), hi.max(d)));
        if lo >= -1e-6 * size {
            continue;
        }
        crossed |= hi > 1e-6 * size;
        kept.push(part.clone());
    }
    Ok((Body::side_by_side(&kept.iter().collect::<Vec<_>>()), crossed))
}

/// A body's solids, and its sheets. A body with a sheet among its parts counts as one all through, so the shells that close
/// are put back together as solids, each with its hollows.
fn apart(body: &Body) -> Vec<Body> {
    let pieces = body.solids();
    if !body.sheet || pieces.len() < 2 {
        return pieces;
    }
    let (closed, open): (Vec<Body>, Vec<Body>) = pieces.into_iter().partition(|p| p.edge_uses().iter().all(|u| u.len() == 2));
    if closed.is_empty() || open.is_empty() {
        return closed.into_iter().chain(open).collect();
    }
    let mut solid = Body::side_by_side(&closed.iter().collect::<Vec<_>>());
    solid.sheet = false;
    solid.solids().into_iter().chain(open).collect()
}

/// Which of a few kinds of hatching each solid of a section gets, by the solid's number on each triangle: ones beside each
/// other get different ones as far as there are any, and the first gets the plain one.
fn hatching(cut: &[[Vec2; 3]], of: &[u32], tol: f64) -> Vec<u8> {
    let mut boxes: Vec<(u32, Vec2, Vec2)> = Vec::new();
    for (t, solid) in cut.iter().zip(of) {
        let k = boxes.iter().position(|b| b.0 == *solid).unwrap_or_else(|| {
            boxes.push((*solid, t[0], t[0]));
            boxes.len() - 1
        });
        for q in t {
            let b = &mut boxes[k];
            (b.1, b.2) = (v2(b.1.x.min(q.x), b.1.y.min(q.y)), v2(b.2.x.max(q.x), b.2.y.max(q.y)));
        }
    }
    let mut kinds: Vec<u8> = Vec::with_capacity(boxes.len());
    for (i, a) in boxes.iter().enumerate() {
        let beside = |b: &(u32, Vec2, Vec2)| a.1.x <= b.2.x + tol && b.1.x <= a.2.x + tol && a.1.y <= b.2.y + tol && b.1.y <= a.2.y + tol;
        let mut uses = [0; HATCHINGS as usize];
        for (b, kind) in boxes[..i].iter().zip(&kinds) {
            if beside(b) {
                uses[*kind as usize] += 1;
            }
        }
        kinds.push((0..HATCHINGS).min_by_key(|k| uses[*k as usize]).unwrap_or(0));
    }
    of.iter().map(|s| kinds[boxes.iter().position(|b| b.0 == *s).expect("it's there")]).collect()
}
