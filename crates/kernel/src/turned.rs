//! Moving the faces of a part turned about one axis, by moving its meridian.
//!
//! Moved in past half the width of a round neck, a part comes in two, and where the neck flares into what's either side of
//! it, each half ends in a point on the axis. No face can be moved to that where it is, as the neck's faces turn inside out
//! at the axis. But in the half-plane through the axis it's only an outline: each of its lines and arcs moves by its own
//! distance, each corner goes to where its two now cross, and whatever ends up across the axis is cut away there. What's
//! left is turned again.
//!
//! Only lines and arcs, as those move to lines and arcs. A part that isn't quite this, say with a hole across it, may still
//! come here with its other features taken off first.

use crate::error::{Error, Result};
use crate::boolean::classify::Index;
use crate::math::*;
use crate::profile::{Profile, Seg, SegGeom, Wire};
use crate::spline::Spline;
use crate::boolean::ssi;
use crate::surface::Surface;
use crate::topo::*;
use crate::validate::validate;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

fn refuse(why: &str) -> Error {
    Error::InvalidInput(format!("this part's outline about its axis can't be moved: {why}"))
}

fn is_one(a: &Surface, b: &Surface, size: f64) -> bool {
    ssi::coincident(a, b, size).is_some()
}

/// A line or a circle's arc of the outline, travelled with the material on the left. The outline's x is the distance from
/// the axis, and its y the height along it.
#[derive(Clone, Copy, Debug)]
struct Piece {
    /// The face it stands for.
    face: usize,
    kind: Kind,
    from: Vec2,
    to: Vec2,
}

#[derive(Clone, Copy, Debug)]
enum Kind {
    Line,
    /// Counter-clockwise, with the material inside, or clockwise around a hollow.
    Arc { center: Vec2, radius: f64, ccw: bool },
}

impl Piece {
    /// How far round an arc it is from its start to `p`, the way it goes, from 0 to a whole turn.
    fn turn_to(&self, p: Vec2) -> f64 {
        let Kind::Arc { center, ccw, .. } = self.kind else { return 0.0 };
        let angle = |q: Vec2| (q.y - center.y).atan2(q.x - center.x);
        let a = angle(p) - angle(self.from);
        (if ccw { a } else { -a }).rem_euclid(TAU)
    }

    fn at(&self, s: f64) -> Vec2 {
        match self.kind {
            Kind::Line => self.from.lerp(self.to, s),
            Kind::Arc { center, radius, ccw } => {
                let start = (self.from.y - center.y).atan2(self.from.x - center.x);
                let t = start + self.turn_to(self.to) * s * if ccw { 1.0 } else { -1.0 };
                center + v2(t.cos(), t.sin()) * radius
            }
        }
    }

    /// Outward, at a point of it.
    fn normal(&self, p: Vec2) -> Vec2 {
        match self.kind {
            Kind::Line => (self.to - self.from).normalized().right(),
            Kind::Arc { center, ccw, .. } => (p - center).normalized() * if ccw { 1.0 } else { -1.0 },
        }
    }

    fn seg(&self, id: u32) -> Seg {
        let geom = match self.kind {
            Kind::Line => SegGeom::Line { a: self.from, b: self.to },
            Kind::Arc { center, radius, ccw } => {
                let a0 = (self.from.y - center.y).atan2(self.from.x - center.x);
                SegGeom::Arc { center, radius, a0, a1: a0 + self.turn_to(self.to) * if ccw { 1.0 } else { -1.0 } }
            }
        };
        Seg { geom, id }
    }
}

/// A piece's line or circle, moved, with no ends.
#[derive(Clone, Copy, Debug)]
enum Carrier {
    Line { at: Vec2, way: Vec2 },
    Circle { center: Vec2, radius: f64 },
}

fn crossings(a: Carrier, b: Carrier) -> Vec<Vec2> {
    match (a, b) {
        (Carrier::Line { at: p, way: u }, Carrier::Line { at: q, way: v }) => {
            let det = u.x * v.y - u.y * v.x;
            if det.abs() < 1e-9 {
                return Vec::new();
            }
            let r = q - p;
            vec![p + u * ((r.x * v.y - r.y * v.x) / det)]
        }
        (Carrier::Line { at, way }, Carrier::Circle { center, radius }) | (Carrier::Circle { center, radius }, Carrier::Line { at, way }) => {
            let foot = at + way * (center - at).dot(way);
            let off = foot.dist(center);
            if off > radius + TOL {
                return Vec::new();
            }
            let half = (radius * radius - off * off).max(0.0).sqrt();
            vec![foot + way * half, foot - way * half]
        }
        (Carrier::Circle { center: p, radius: r }, Carrier::Circle { center: q, radius: s }) => {
            let d = p.dist(q);
            if d < TOL || d > r + s + TOL || d < (r - s).abs() - TOL {
                return Vec::new();
            }
            let along = (d * d + r * r - s * s) / (2.0 * d);
            let half = (r * r - along * along).max(0.0).sqrt();
            let way = (q - p) * (1.0 / d);
            let foot = p + way * along;
            vec![foot + way.right() * half, foot - way.right() * half]
        }
    }
}

/// The axis the part's curved faces all turn about.
fn axis_of(body: &Body) -> Option<Frame> {
    let own = |s: &Surface| match s {
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Torus { frame, .. } => Some(*frame),
        _ => None,
    };
    let frame = body.faces.iter().find_map(|f| own(&f.surface))?;
    let tol = TOL * 10.0;
    let on = |p: Vec3| {
        let r = p - frame.origin;
        (r - frame.z * r.dot(frame.z)).norm() < tol
    };
    let same = |z: Vec3| z.cross(frame.z).norm() < 1e-9;
    body.faces
        .iter()
        .all(|f| match &f.surface {
            Surface::Plane(p) => same(p.z),
            Surface::Sphere { frame: s, .. } => on(s.origin),
            s => own(s).is_some_and(|g| same(g.z) && on(g.origin)),
        })
        .then_some(frame)
}

/// The part's outline, in order from one place on the axis to the other, or round and back where it has a bore.
fn outline(body: &Body, axis: &Frame) -> Result<Vec<Piece>> {
    let flat = |p: Vec3| {
        let l = axis.to_local(p);
        v2(l.x.hypotenuse(l.y), l.z)
    };
    let index = Index::new(body);
    let size = body.rough_size().max(1.0);
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for f in 0..body.faces.len() {
        let s = &body.faces[f].surface;
        // Faces in one, such as the two halves of a cylinder. The same surface may come twice along the part, though.
        let touching = |g: &Vec<usize>| {
            g.iter().any(|&h| {
                let shares = body.faces[h].loops.iter().flatten().any(|c| body.faces[f].loops.iter().flatten().any(|x| x.edge == c.edge));
                shares && body.faces[h].flipped == body.faces[f].flipped && is_one(&body.faces[h].surface, s, size)
            })
        };
        let (with, mut rest): (Vec<_>, Vec<_>) = groups.into_iter().partition(touching);
        rest.push(with.into_iter().flatten().chain([f]).collect());
        groups = rest;
    }
    let mut pieces = Vec::new();
    for group in &groups {
        let face = &body.faces[group[0]];
        let mut ends: Vec<Vec2> = Vec::new();
        for c in group.iter().flat_map(|&f| body.faces[f].loops.iter().flatten()) {
            for s in [0.0, 1.0] {
                let q = flat(body.coedge_point(*c, s));
                if !ends.iter().any(|e| e.dist(q) < 1e-5) {
                    ends.push(q);
                }
            }
        }
        let inside = group
            .iter()
            .flat_map(|&f| crate::tweak::samples_across(body, &index, f))
            .find(|p| ends.iter().all(|e| e.dist(flat(*p)) > 1e-3 * size.min(1.0)))
            .ok_or_else(|| refuse("a face is too small to read"))?;
        let middle = flat(inside);
        let out = {
            let n = face.outward_normal(inside);
            let l = axis.to_local(inside);
            let radial = (axis.x * l.x + axis.y * l.y).normalized();
            v2(n.dot(radial), n.dot(axis.z))
        };
        // A disc, or a cap of a sphere, ends on the axis, where it may have no corner.
        if ends.len() == 1 {
            ends.push(match &face.surface {
                Surface::Plane(_) => v2(0.0, middle.y),
                Surface::Sphere { frame, radius } => {
                    let h = axis.to_local(frame.origin).z;
                    v2(0.0, h + radius * (middle.y - h - (ends[0].y - h)).signum())
                }
                _ => return Err(refuse("a face has only one end")),
            });
        }
        let [a, b] = ends[..] else { return Err(refuse("a face doesn't go right round")) };
        let circle = match &face.surface {
            Surface::Sphere { frame, radius } => Some((v2(0.0, axis.to_local(frame.origin).z), *radius)),
            Surface::Torus { frame, major, minor } => Some((v2(*major, axis.to_local(frame.origin).z), *minor)),
            _ => None,
        };
        let piece = match circle {
            None => {
                let forward = (b - a).right().dot(out) > 0.0;
                Piece { face: group[0], kind: Kind::Line, from: if forward { a } else { b }, to: if forward { b } else { a } }
            }
            Some((center, radius)) => {
                let kind = Kind::Arc { center, radius, ccw: (middle - center).dot(out) > 0.0 };
                let one = Piece { face: group[0], kind, from: a, to: b };
                if one.turn_to(middle) < one.turn_to(b) { one } else { Piece { from: b, to: a, ..one } }
            }
        };
        pieces.push(piece);
    }
    // In order. One that starts on the axis is first.
    let near = |p: Vec2, q: Vec2| p.dist(q) < 1e-5;
    let first = pieces.iter().position(|p| p.from.x < 1e-6 && !pieces.iter().any(|q| near(q.to, p.from))).unwrap_or(0);
    let mut chain = vec![pieces.swap_remove(first)];
    while let Some(k) = pieces.iter().position(|p| near(p.from, chain[chain.len() - 1].to)) {
        chain.push(pieces.swap_remove(k));
    }
    if !pieces.is_empty() {
        return Err(refuse("it has more than one outline"));
    }
    let (start, end) = (chain[0].from, chain[chain.len() - 1].to);
    if !(near(start, end) || start.x < 1e-6 && end.x < 1e-6) {
        return Err(refuse("its outline doesn't close"));
    }
    Ok(chain)
}

/// The moved outline, over the whole plane, taking no notice of the axis.
fn moved(mut chain: Vec<Piece>, distance: &dyn Fn(usize) -> f64) -> Result<Vec<Piece>> {
    let ring = chain[0].from.dist(chain[chain.len() - 1].to) < 1e-5;
    let axis = Carrier::Line { at: v2(0.0, 0.0), way: v2(0.0, 1.0) };
    // Each goes that shrinks to nothing or turns round, for its neighbours to meet instead.
    loop {
        let n = chain.len();
        if n < 2 {
            return Err(refuse("nothing would be left of it"));
        }
        let mut gone = None;
        let mut carriers = Vec::with_capacity(n);
        for (i, p) in chain.iter().enumerate() {
            let d = distance(p.face);
            carriers.push(match p.kind {
                Kind::Line => Carrier::Line { at: p.from + p.normal(p.from) * d, way: (p.to - p.from).normalized() },
                Kind::Arc { center, radius, ccw } => {
                    let radius = radius + if ccw { d } else { -d };
                    if radius < MIN_FEATURE {
                        gone.get_or_insert(i);
                    }
                    Carrier::Circle { center, radius }
                }
            });
        }
        if let Some(i) = gone {
            chain.remove(i);
            continue;
        }
        // Where one ends on the axis, near `p`.
        let on_axis = |k: usize, p: Vec2| crossings(carriers[k], axis).into_iter().min_by(|a, b| a.dist(p).total_cmp(&b.dist(p))).ok_or_else(|| refuse("it no longer reaches its axis"));
        // Where one ends and the next starts, which is one place, but for one that's all across the axis by now, too far for
        // its neighbour to reach. The neighbour ends on the axis then.
        let joint = |i: usize, j: usize| -> Result<(Vec2, Vec2)> {
            let (a, b) = (&chain[i], &chain[j]);
            let (da, db) = (distance(a.face), distance(b.face));
            let (m, n) = (a.normal(a.to), b.normal(b.from));
            let whole = a.to.dist(b.from) < 1e-5;
            if whole && m.dot(n) > 1.0 - 1e-9 {
                if (da - db).abs() > TOL {
                    return Err(refuse("two faces that meet smoothly can't move by different distances"));
                }
                return Ok((a.to + m * da, a.to + m * da));
            }
            let guess = a.to.lerp(b.from, 0.5) + if whole && m.dot(n) > -0.9 { (m + n) * ((da + db) / 2.0 / (1.0 + m.dot(n))) } else { v2(0.0, 0.0) };
            if let Some(p) = crossings(carriers[i], carriers[j]).into_iter().min_by(|p, q| p.dist(guess).total_cmp(&q.dist(guess))) {
                return Ok((p, p));
            }
            let across = |k: usize| {
                let d = distance(chain[k].face);
                matches!(chain[k].kind, Kind::Line) && [chain[k].from, chain[k].to].iter().all(|p| (*p + chain[k].normal(*p) * d).x < 0.0)
            };
            let ends = (a.to + m * da, b.from + n * db);
            match (across(i), across(j)) {
                (false, true) => Ok((on_axis(i, ends.0)?, ends.1)),
                (true, false) => Ok((ends.0, on_axis(j, ends.1)?)),
                (true, true) => Ok(ends),
                (false, false) => Err(refuse("two of its faces no longer meet")),
            }
        };
        let mut corners: Vec<(Vec2, Vec2)> = Vec::with_capacity(n + 1);
        for i in 0..=n {
            corners.push(if ring && (i == 0 || i == n) {
                joint(n - 1, 0)?
            } else if i == 0 || i == n {
                let (p, k) = if i == 0 { (chain[0].from, 0) } else { (chain[n - 1].to, n - 1) };
                let there = p + chain[k].normal(p) * distance(chain[k].face);
                if p.x > 1e-6 && there.x < 0.0 {
                    // Its neighbour at the axis has gone, and it's across the axis itself by now.
                    (there, there)
                } else {
                    let p = on_axis(k, there)?;
                    (p, p)
                }
            } else {
                joint(i - 1, i)?
            });
        }
        let after: Vec<Piece> = (0..n)
            .map(|i| {
                let kind = match (chain[i].kind, carriers[i]) {
                    (Kind::Arc { ccw, .. }, Carrier::Circle { center, radius }) => Kind::Arc { center, radius, ccw },
                    _ => Kind::Line,
                };
                Piece { face: chain[i].face, kind, from: corners[i].1, to: corners[i + 1].0 }
            })
            .collect();
        let turned = (0..n).find(|&i| match chain[i].kind {
            Kind::Line => (after[i].to - after[i].from).dot(chain[i].to - chain[i].from) <= 0.0,
            Kind::Arc { center, ccw, .. } => {
                let angle = |p: Vec2| (p.y - center.y).atan2(p.x - center.x);
                let slip = |p: Vec2, q: Vec2| (angle(q) - angle(p) + PI).rem_euclid(TAU) - PI;
                let change = (slip(chain[i].to, after[i].to) - slip(chain[i].from, after[i].from)) * if ccw { 1.0 } else { -1.0 };
                chain[i].turn_to(chain[i].to) + change <= 0.0
            }
        });
        match turned {
            Some(i) => {
                chain.remove(i);
            }
            None => return Ok(after),
        }
    }
}

/// What's left of an outline on its own side of the axis, as closed outlines.
fn on_its_side(chain: &[Piece]) -> Result<Vec<Vec<Piece>>> {
    let axis = Carrier::Line { at: v2(0.0, 0.0), way: v2(0.0, 1.0) };
    let ring = chain[0].from.dist(chain[chain.len() - 1].to) < TOL;
    let mut runs: Vec<Vec<Piece>> = Vec::new();
    let mut open = false;
    for p in chain {
        let carrier = match p.kind {
            Kind::Line => Carrier::Line { at: p.from, way: (p.to - p.from).normalized() },
            Kind::Arc { center, radius, .. } => Carrier::Circle { center, radius },
        };
        let whole = p.turn_to(p.to);
        let along = |q: Vec2| match p.kind {
            Kind::Line => (q - p.from).dot(p.to - p.from) / (p.to - p.from).dot(p.to - p.from),
            Kind::Arc { .. } => p.turn_to(q) / whole,
        };
        let mut stops: Vec<(f64, Vec2)> = crossings(carrier, axis).into_iter().map(|q| (along(q), v2(0.0, q.y))).filter(|(s, q)| *s < 1.0 && q.dist(p.from) > TOL && q.dist(p.to) > TOL && *s > 0.0).collect();
        stops.sort_by(|a, b| a.0.total_cmp(&b.0));
        stops.insert(0, (0.0, p.from));
        stops.push((1.0, p.to));
        for w in stops.windows(2) {
            let part = Piece { from: w[0].1, to: w[1].1, ..*p };
            if p.at((w[0].0 + w[1].0) / 2.0).x <= TOL {
                open = false;
                continue;
            }
            if !open {
                runs.push(Vec::new());
                open = true;
            }
            runs.last_mut().expect("just made sure").push(part);
        }
        open &= p.to.x > TOL;
    }
    if ring && runs.len() > 1 && chain[0].from.x > TOL {
        // The first run goes on from the last.
        let mut last = runs.pop().expect("more than one");
        last.extend(runs.remove(0));
        runs.push(last);
    }
    // One going down its axis is inside out, all of it past where the faces cross.
    runs.retain(|r| {
        let (a, b) = (r[0].from, r[r.len() - 1].to);
        a.dist(b) < TOL || a.y < b.y
    });
    if runs.is_empty() {
        return Err(refuse("moving this far leaves nothing of it"));
    }
    Ok(runs)
}

/// Moves each face of a turned part outward by its own distance.
pub(crate) fn offset(body: &Body, distances: &[f64]) -> Result<Body> {
    let axis = axis_of(body).ok_or_else(|| refuse("its faces don't all turn about one axis"))?;
    let chain = outline(body, &axis)?;
    // Read right, it gives the part back.
    let again = turned(body, &axis, &[chain.clone()])?;
    let (was, is) = (crate::mass::mass_properties(body), crate::mass::mass_properties(&again));
    if (was.volume - is.volume).abs() > 1e-7 * was.volume.abs() || (was.area - is.area).abs() > 1e-7 * was.area {
        return Err(refuse("there's more to it than an outline"));
    }
    // Every face of a group has to go the same way as the one that stands for it.
    let size = body.rough_size().max(1.0);
    for (f, face) in body.faces.iter().enumerate() {
        if !chain.iter().any(|p| (distances[p.face] - distances[f]).abs() < 1e-12 && is_one(&body.faces[p.face].surface, &face.surface, size)) {
            return Err(refuse("half of a face would move by itself"));
        }
    }
    let runs = on_its_side(&moved(chain, &|f| distances[f])?)?;
    let result = turned(body, &axis, &runs)?;
    validate(&result).map_err(|defects| refuse(&format!("the result isn't a valid solid: {}", defects.join("; "))))?;
    Ok(result)
}

/// The solid its outlines sweep, its faces named for the ones they stand for.
fn turned(body: &Body, axis: &Frame, runs: &[Vec<Piece>]) -> Result<Body> {
    let mut out = Body::default();
    for run in runs {
        let mut segs = Vec::with_capacity(run.len() + 1);
        for p in run {
            let mut seg = p.seg(p.face as u32);
            // A hollow arc into the axis leaves a point there, which a torus's own face can't have, but a swept curve's can.
            if let Kind::Arc { center, radius, .. } = p.kind {
                if center.x > TOL && (p.from.x < TOL || p.to.x < TOL) {
                    let SegGeom::Arc { a0, a1, .. } = seg.geom else { unreachable!("an arc's") };
                    let at = v3(center.x, center.y, 0.0);
                    let (lo, hi) = (a0.min(a1), a0.max(a1));
                    let arc = Spline::ellipse_arc(at, Vec3::X, Vec3::Y, radius, radius, lo, hi)?;
                    seg.geom = SegGeom::Spline(Arc::new(if a1 > a0 { arc } else { arc.reversed() }));
                }
            }
            segs.push(seg);
        }
        let (start, end) = (run[0].from, run[run.len() - 1].to);
        if start.dist(end) > TOL {
            segs.push(Seg { geom: SegGeom::Line { a: v2(0.0, end.y), b: v2(0.0, start.y) }, id: u32::MAX / 2 });
        }
        let part = crate::build::revolve(&Profile::new(Wire { segs }), axis, TAU, 0)?;
        // Outlines beside each other are parts beside each other, or one would cross another.
        if !out.faces.is_empty() {
            let mine = crate::boolean::intersect(&out, &part);
            if !matches!(&mine, Ok(b) if b.faces.is_empty()) {
                return Err(refuse("two parts of it run into each other"));
            }
        }
        let (v, e) = (out.vertices.len(), out.edges.len());
        out.vertices.extend_from_slice(&part.vertices);
        out.edges.extend(part.edges.iter().map(|x| Edge { v0: x.v0 + v, v1: x.v1 + v, ..x.clone() }));
        for face in &part.faces {
            let old = &body.faces[(face.tag.slot - crate::build::SLOT_SEG_BASE) as usize];
            let loops = face.loops.iter().map(|l| l.iter().map(|c| Coedge { edge: c.edge + e, ..*c }).collect()).collect();
            let i = out.add_face(face.surface.clone(), face.flipped, loops, old.tag);
            out.faces[i].origin = old.origin.clone();
        }
    }
    out.compute_shells();
    Ok(out)
}
