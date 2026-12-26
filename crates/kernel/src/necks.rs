//! Necks, for moving faces past half the width of one.
//!
//! Moved in past half a neck's width, a part comes in two, and the neck's walls, moved, cross each other. Every section of
//! the neck that's all within reach of its walls goes altogether, so that stretch of it says nothing about the result, and
//! can be cut out before anything moves. What's left is a part with a flat cut where each lobe's neck was. The cut isn't a
//! wall, so it doesn't move: it closes up, as the walls around it, moved, meet each other in front of it. Where they go
//! round one axis they meet in a point on it, and where they're separate faces they meet in a ridge, or in ridges that join
//! like a hipped roof's.
//!
//! This module finds the necks, on a mesh, which only has to be about right, cuts them out, and works out how a cut closes.
//! `tweak` moves the faces and checks the result against the part, which is what makes it safe to have found a neck by
//! sampling: a stretch cut out that shouldn't have been leaves something missing, and that's looked for.

use crate::boolean::subtract;
use crate::build::box_solid;
use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::hash::HashMap;
use crate::math::*;
use crate::patch::Patch;
use crate::spline::{PlaneCurve, Spline};
use crate::surface::Surface;
use crate::tess::{tessellate, TessParams};
use crate::topo::{Body, Coedge, Edge};
use crate::tweak::point_on_surfaces;
use std::collections::{BTreeSet, HashSet};
use std::sync::Arc;

/// What the flat cuts at the ends of a neck are tagged with. One still there in a result has shaped it.
pub(crate) const CUT: u32 = u32::MAX - 42;

fn refuse(why: &str) -> Error {
    Error::InvalidInput(why.to_string())
}

// ---------------------------------------------------------------- finding necks

/// A part's mesh, to slice.
struct Slices {
    points: Vec<Vec3>,
    /// A ball around each triangle.
    balls: Vec<(Vec3, f64)>,
    /// Corners, with the face it's on.
    triangles: Vec<([usize; 3], usize)>,
}

/// One place the part is cut by a plane: its outline there, holes and all.
struct Slice {
    /// The outer loop first, then the holes in it.
    loops: Vec<Vec<Vec2>>,
    faces: BTreeSet<usize>,
    area: f64,
    middle: Vec2,
    /// The box of the outer loop, and those of the other loops the plane cuts, which aren't part of this.
    lo: Vec2,
    hi: Vec2,
    others: Vec<(Vec2, Vec2)>,
}

fn holds(outline: &[Vec2], p: Vec2) -> bool {
    let mut inside = false;
    let n = outline.len();
    for i in 0..n {
        let (a, b) = (outline[i], outline[(i + 1) % n]);
        if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y) {
            inside = !inside;
        }
    }
    inside
}

fn box_of(outline: &[Vec2]) -> (Vec2, Vec2) {
    outline.iter().fold((v2(f64::INFINITY, f64::INFINITY), v2(f64::NEG_INFINITY, f64::NEG_INFINITY)), |(l, h), p| (v2(l.x.min(p.x), l.y.min(p.y)), v2(h.x.max(p.x), h.y.max(p.y))))
}

/// A part whose mesh takes more than this isn't looked through, as each look slices all of it a few hundred times. A twisted
/// loft's can, however coarse.
const MOST_TRIANGLES: usize = 60_000;

impl Slices {
    fn new(body: &Body, deepest: f64) -> Result<Slices> {
        let size = body.aabb().diagonal();
        let mesh = tessellate(body, &TessParams { chord: (0.01 * deepest).max(4e-4 * size), angle: 18f64.to_radians() })?;
        if mesh.triangles.len() > MOST_TRIANGLES {
            return Err(refuse("it takes too fine a mesh to look for necks in"));
        }
        let mut ids: HashMap<[u64; 3], usize> = HashMap::default();
        let mut points = Vec::new();
        let own: Vec<usize> = mesh
            .positions
            .iter()
            .map(|p| {
                *ids.entry([p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]).or_insert_with(|| {
                    points.push(*p);
                    points.len() - 1
                })
            })
            .collect();
        let triangles = mesh.triangles.iter().zip(&mesh.face_of_triangle).map(|(t, f)| ([own[t[0] as usize], own[t[1] as usize], own[t[2] as usize]], *f as usize)).collect();
        let mut out = Slices { points, triangles, balls: Vec::new() };
        out.balls = (0..out.triangles.len())
            .map(|t| {
                let c = out.corners(t);
                let m = (c[0] + c[1] + c[2]) / 3.0;
                (m, c.iter().map(|p| p.dist(m)).fold(0.0f64, f64::max))
            })
            .collect();
        Ok(out)
    }

    fn corners(&self, t: usize) -> [Vec3; 3] {
        self.triangles[t].0.map(|i| self.points[i])
    }

    /// The part of the slice by the plane of `frame` that `at` is in, in the frame's own coordinates.
    fn slice(&self, frame: &Frame, at: Vec2) -> Option<Slice> {
        let height: Vec<bool> = self.points.iter().map(|p| (*p - frame.origin).dot(frame.z) >= 0.0).collect();
        // Each crossed edge of the mesh is a point, and each crossed triangle joins two of them.
        let mut next: HashMap<(usize, usize), ((usize, usize), usize)> = HashMap::default();
        for (t, face) in &self.triangles {
            let up = t.map(|i| height[i]);
            if up[0] == up[1] && up[1] == up[2] {
                continue;
            }
            let (mut from, mut to) = (None, None);
            for i in 0..3 {
                let j = (i + 1) % 3;
                let key = (t[i].min(t[j]), t[i].max(t[j]));
                match (up[i], up[j]) {
                    (true, false) => from = Some(key),
                    (false, true) => to = Some(key),
                    _ => {}
                }
            }
            next.insert(from?, (to?, *face));
        }
        let place = |k: &(usize, usize)| {
            let (a, b) = (self.points[k.0], self.points[k.1]);
            let (ha, hb) = ((a - frame.origin).dot(frame.z), (b - frame.origin).dot(frame.z));
            let s = if (ha - hb).abs() > 1e-300 { (ha / (ha - hb)).clamp(0.0, 1.0) } else { 0.5 };
            let p = a.lerp(b, s) - frame.origin;
            v2(p.dot(frame.x), p.dot(frame.y))
        };
        let mut all: Vec<(Vec<Vec2>, BTreeSet<usize>)> = Vec::new();
        let mut keys: Vec<(usize, usize)> = next.keys().copied().collect();
        keys.sort_unstable();
        for start in keys {
            let (mut outline, mut faces) = (Vec::new(), BTreeSet::new());
            let mut k = start;
            while let Some((to, face)) = next.remove(&k) {
                outline.push(place(&k));
                faces.insert(face);
                k = to;
            }
            if outline.len() >= 3 && k == start {
                all.push((outline, faces));
            }
        }
        let area = |o: &[Vec2]| (0..o.len()).map(|i| o[i].cross(o[(i + 1) % o.len()])).sum::<f64>() / 2.0;
        let around: Vec<usize> = (0..all.len()).filter(|&i| holds(&all[i].0, at)).collect();
        if around.len() % 2 == 0 {
            return None;
        }
        let outer = around.into_iter().min_by(|&a, &b| area(&all[a].0).abs().total_cmp(&area(&all[b].0).abs()))?;
        let sign = area(&all[outer].0).signum();
        let mut loops = vec![all[outer].0.clone()];
        let mut faces = all[outer].1.clone();
        let mut others = Vec::new();
        for (i, (o, on)) in all.iter().enumerate() {
            if i == outer {
                continue;
            }
            if holds(&all[outer].0, o[0]) {
                // The holes in it, and not what's inside those.
                if area(o) * sign < 0.0 {
                    loops.push(o.clone());
                    faces.extend(on);
                }
            } else {
                others.push(box_of(o));
            }
        }
        let total: f64 = loops.iter().map(|o| area(o) * sign).sum();
        let first = loops.iter().fold(v2(0.0, 0.0), |m, o| {
            (0..o.len()).fold(m, |m, i| {
                let (p, q) = (o[i], o[(i + 1) % o.len()]);
                m + (p + q) * (p.cross(q) * sign / 6.0)
            })
        });
        let (lo, hi) = box_of(&loops[0]);
        Some(Slice { middle: first * (1.0 / total.max(1e-300)), area: total, loops, faces, lo, hi, others })
    }

    /// Whether everything in a slice is nearer a wall than that wall moves. `near` lists the triangles that move in, with how
    /// far, around the neck.
    fn all_goes(&self, frame: &Frame, slice: &Slice, near: &[(usize, f64)]) -> bool {
        const N: usize = 14;
        let inside = |p: Vec2| holds(&slice.loops[0], p) && !slice.loops[1..].iter().any(|h| holds(h, p));
        let near: Vec<([Vec3; 3], (Vec3, f64), f64)> = near
            .iter()
            .filter(|(t, d)| {
                let (m, r) = self.balls[*t];
                (m - frame.origin).dot(frame.z).abs() < d + r
            })
            .map(|(t, d)| (self.corners(*t), self.balls[*t], *d))
            .collect();
        // How far short of a wall's reach a point is, at the least. What's nearest one point is mostly near the next.
        let mut first = 0;
        let mut spare = |p: Vec2| {
            let q = frame.to_world(v3(p.x, p.y, 0.0));
            let of = |k: usize| triangle_distance(q, near[k].0) - near[k].2;
            let mut best = if near.is_empty() { f64::INFINITY } else { of(first) };
            for (k, (_, (m, r), d)) in near.iter().enumerate() {
                if q.dist(*m) - r - d < best {
                    let s = of(k);
                    if s < best {
                        best = s;
                        first = k;
                    }
                }
            }
            best
        };
        let size = slice.hi - slice.lo;
        let mut best = (f64::NEG_INFINITY, slice.middle);
        for k in 0..=N * N {
            let p = if k == N * N { slice.middle } else { v2(slice.lo.x + size.x * ((k % N) as f64 + 0.5) / N as f64, slice.lo.y + size.y * ((k / N) as f64 + 0.5) / N as f64) };
            if inside(p) {
                let s = spare(p);
                if s >= 0.0 {
                    return false;
                }
                if s > best.0 {
                    best = (s, p);
                }
            }
        }
        // What's left starts at a point, between those: up to there from the best of them.
        let mut step = v2(size.x, size.y) * (0.5 / N as f64);
        for _ in 0..8 {
            let before = best.0;
            for way in [v2(step.x, 0.0), v2(-step.x, 0.0), v2(0.0, step.y), v2(0.0, -step.y)] {
                let p = best.1 + way;
                if inside(p) {
                    let s = spare(p);
                    if s >= 0.0 {
                        return false;
                    }
                    if s > best.0 {
                        best = (s, p);
                    }
                }
            }
            if best.0 <= before {
                step = step * 0.5;
            }
        }
        true
    }
}

/// The nearest point of a triangle.
pub(crate) fn triangle_nearest(p: Vec3, [a, b, c]: [Vec3; 3]) -> Vec3 {
    let along = |a: Vec3, b: Vec3| {
        let ab = b - a;
        a + ab * ((p - a).dot(ab) / ab.norm2().max(1e-300)).clamp(0.0, 1.0)
    };
    let n = (b - a).cross(c - a);
    if n.norm2() > 1e-300 {
        let within = |a: Vec3, b: Vec3| (b - a).cross(p - a).dot(n) >= 0.0;
        if within(a, b) && within(b, c) && within(c, a) {
            return p - n * ((p - a).dot(n) / n.norm2());
        }
    }
    [along(a, b), along(b, c), along(c, a)].into_iter().min_by(|q, r| (*q - p).norm2().total_cmp(&(*r - p).norm2())).expect("three of them")
}

fn triangle_distance(p: Vec3, t: [Vec3; 3]) -> f64 {
    p.dist(triangle_nearest(p, t))
}

/// Where a ray first meets a triangle, past a little way along it.
fn ray_meets(p: Vec3, d: Vec3, [a, b, c]: [Vec3; 3]) -> Option<f64> {
    let (e, f) = (b - a, c - a);
    let h = d.cross(f);
    let det = e.dot(h);
    if det.abs() < 1e-300 {
        return None;
    }
    let s = p - a;
    let u = s.dot(h) / det;
    let q = s.cross(e);
    let v = d.dot(q) / det;
    let t = f.dot(q) / det;
    (u >= -1e-9 && v >= -1e-9 && u + v <= 1.0 + 1e-9 && t > 1e-6).then_some(t)
}

/// A stretch of a neck that goes altogether, along the frame's z, and no wider than the box, which only this neck is in.
#[derive(Clone, Debug)]
pub(crate) struct Neck {
    frame: Frame,
    /// How far it goes each way. All the way is first, and then only as far as where the walls it's between changed on the
    /// way there, as they do where a cone runs into a ball: past there the walls may never close over a cut.
    from: Vec<f64>,
    to: Vec<f64>,
    lo: Vec2,
    hi: Vec2,
}

/// How many places to try cutting it, each nearer its middle.
pub(crate) const MOST_TRIES: usize = 3;

impl Neck {
    fn ends(&self, attempt: usize) -> (f64, f64) {
        let at = |list: &[f64]| list[attempt.min(list.len() - 1)];
        (at(&self.from), at(&self.to))
    }

    /// Somewhere in the middle of it, to say where it is.
    pub(crate) fn middle(&self) -> Vec3 {
        self.frame.origin
    }

    /// Whether there's anywhere else to cut it by now.
    pub(crate) fn has_more(&self, attempt: usize) -> bool {
        attempt < self.from.len().max(self.to.len())
    }
}

/// How many places are looked at closely, and how many necks are cut out at once.
const MOST_LOOKS: usize = 10;
const MOST_NECKS: usize = 8;

/// The necks of a part whose faces move by these distances, going by a mesh: stretches where every section is all within
/// reach of walls that move in, with something either side of them that isn't.
pub(crate) fn find(body: &Body, distances: &[f64]) -> Result<Vec<Neck>> {
    let deepest = distances.iter().fold(0.0f64, |m, d| m.max(-d));
    if deepest <= 0.0 {
        return Ok(Vec::new());
    }
    let mesh = Slices::new(body, deepest)?;
    let size = body.rough_size().max(1e-9);
    let moving: Vec<usize> = (0..mesh.triangles.len()).filter(|&t| distances[mesh.triangles[t].1] < 0.0).collect();
    // Points all over the walls that, moved, would be past another wall's reach: the ball that touches the wall there and
    // another across from it says how narrow the part is, and where its middle is.
    let mut from: Vec<(usize, Vec3)> = Vec::new();
    for &t in &moving {
        // A long triangle, as a cone's are, gets points all along it.
        let c = mesh.corners(t);
        let long = c[0].dist(c[1]).max(c[1].dist(c[2])).max(c[2].dist(c[0]));
        let n = ((long / deepest).ceil() as usize).clamp(1, 8);
        for i in 0..n {
            for j in 0..n - i {
                let (a, b) = ((i as f64 + 1.0 / 3.0) / n as f64, (j as f64 + 1.0 / 3.0) / n as f64);
                from.push((t, c[0] * (1.0 - a - b) + c[1] * a + c[2] * b));
            }
        }
    }
    // And at the mesh's own corners, one of which is right at the waist where two cones meet.
    let mut seen_at: HashSet<(usize, usize)> = HashSet::new();
    let mut corners: Vec<(usize, Vec3)> = Vec::new();
    for &t in &moving {
        let (of, face) = mesh.triangles[t];
        let c = mesh.corners(t);
        for i in 0..3 {
            if seen_at.insert((of[i], face)) {
                corners.push((t, c[i] * 0.98 + (c[(i + 1) % 3] + c[(i + 2) % 3]) * 0.01));
            }
        }
    }
    let few = |list: &[(usize, Vec3)]| -> Vec<(usize, Vec3)> { list.iter().copied().step_by((list.len() / 500).max(1)).collect() };
    let from: Vec<(usize, Vec3)> = few(&from).into_iter().chain(few(&corners)).collect();
    let round = &mesh.balls;
    let nearest = |x: Vec3, most: f64, but: usize| {
        let mut best: Option<(f64, Vec3)> = None;
        for &g in &moving {
            let within = best.map_or(most, |b| b.0);
            if g == but || x.dist(round[g].0) - round[g].1 >= within {
                continue;
            }
            let q = triangle_nearest(x, mesh.corners(g));
            if x.dist(q) < within {
                best = Some((x.dist(q), q));
            }
        }
        best
    };
    let mut narrow: Vec<(f64, f64, Vec3, Vec3)> = Vec::new();
    for &(t, p) in &from {
        let c = mesh.corners(t);
        let n = (c[1] - c[0]).cross(c[2] - c[0]);
        if n.norm() < 1e-12 {
            continue;
        }
        let way = -n.normalized();
        // Straight across, as in a neck with four square sides, the ball would touch the one beside it first.
        let mut hit: Option<(f64, usize)> = None;
        for g in 0..mesh.triangles.len() {
            if g != t && (round[g].0 - p).cross(way).norm() <= round[g].1 {
                if let Some(s) = ray_meets(p, way, mesh.corners(g)) {
                    if hit.is_none_or(|h| s < h.0) {
                        hit = Some((s, g));
                    }
                }
            }
        }
        if let Some((wide, g)) = hit {
            let far = distances[mesh.triangles[g].1];
            let k = mesh.corners(g);
            let facing = -(k[1] - k[0]).cross(k[2] - k[0]).normalized().dot(way);
            if far < 0.0 && facing < -0.5 && wide > MIN_FEATURE && wide <= -(distances[mesh.triangles[t].1] + far) * 1.02 {
                narrow.push(((facing * 10.0).round(), wide / 2.0, p + way * (wide / 2.0), way));
                continue;
            }
        }
        let mut r = -distances[mesh.triangles[t].1] * (1.0 - 1e-3);
        let mut past = false;
        for _ in 0..12 {
            // As near as makes no odds, or the facets of one round wall would be told apart.
            let Some((_, q)) = nearest(p + way * r, r * 0.95, t) else { break };
            let ahead = (q - p).dot(way);
            past = ahead > 1e-9 * size;
            if !past {
                break;
            }
            r = q.dist(p).powi(2) / (2.0 * ahead);
        }
        if !past {
            continue;
        }
        let c = p + way * r;
        // Of all it touches, what's most across from here.
        let mut across: Option<(f64, Vec3)> = None;
        for &g in moving.iter().filter(|&&g| c.dist(round[g].0) - round[g].1 < 1.05 * r) {
            let q = triangle_nearest(c, mesh.corners(g));
            let facing = (p - c).dot(q - c) / (r * q.dist(c)).max(1e-300);
            if q.dist(c) < 1.05 * r && across.is_none_or(|a| facing < a.0) {
                across = Some((facing, q));
            }
        }
        let Some((facing, q)) = across else { continue };
        if facing < -0.15 && r > MIN_FEATURE {
            narrow.push(((facing * 10.0).round(), r, c, (q - p).normalized()));
        }
    }
    // The most squarely across first, as that's a neck or a thin wall and not a sharp corner, and the narrowest of those.
    narrow.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    let mut found: Vec<Neck> = Vec::new();
    let mut seen: Vec<(Frame, f64, f64, Vec2, Vec2)> = Vec::new();
    let mut looks = 0;
    for (_, _, middle, across) in narrow {
        let been = |(f, a, b, lo, hi): &(Frame, f64, f64, Vec2, Vec2)| {
            let l = f.to_local(middle);
            l.z > a - 1e-3 * size && l.z < b + 1e-3 * size && l.x > lo.x && l.x < hi.x && l.y > lo.y && l.y < hi.y
        };
        if seen.iter().any(been) {
            continue;
        }
        looks += 1;
        if looks > MOST_LOOKS || found.len() >= MOST_NECKS {
            break;
        }
        let looked = look(body, &mesh, distances, middle, across, deepest, size);
        match looked {
            Some((neck, whole)) => {
                let spare = if whole { deepest } else { 0.0 };
                seen.push((neck.frame, neck.from[0] - spare, neck.to[0] + spare, neck.lo, neck.hi));
                if whole {
                    found.push(neck);
                }
            }
            None => seen.push((Frame::from_z(middle, across), -0.5 * deepest, 0.5 * deepest, v2(-deepest, -deepest), v2(deepest, deepest))),
        }
    }
    Ok(found)
}

/// Follows a narrow place both ways, to where something would be left. The flag says whether it's a neck.
fn look(body: &Body, mesh: &Slices, distances: &[f64], middle: Vec3, across: Vec3, deepest: f64, size: f64) -> Option<(Neck, bool)> {
    let centre = v2(0.0, 0.0);
    // The plane through here with the least of the part in it, which is square to the neck near enough.
    let (u, w) = (across.any_perpendicular(), across.cross(across.any_perpendicular()));
    let planted = |origin: Vec3, z: Vec3| Frame::new(origin, z, if z.cross(across).norm() > 0.1 { across } else { z.any_perpendicular() });
    let mut best: Option<(f64, Frame)> = None;
    for k in 0..12 {
        let (s, c) = (k as f64 * PI / 12.0).sin_cos();
        let frame = planted(middle, u * c + w * s);
        if let Some(slice) = mesh.slice(&frame, centre) {
            if best.as_ref().is_none_or(|b| slice.area < b.0) {
                best = Some((slice.area, frame));
            }
        }
    }
    let (mut area, mut frame) = best?;
    let settle = |area: &mut f64, frame: &mut Frame, tilting: bool| {
        let (mut step, mut turn) = (0.5 * deepest, 0.3);
        for _ in 0..12 {
            let mut better = false;
            for way in 0..if tilting { 6 } else { 2 } {
                let by = if way % 2 == 0 { 1.0 } else { -1.0 };
                let next = match way / 2 {
                    0 => Frame { origin: frame.origin + frame.z * (by * step), ..*frame },
                    1 => planted(frame.origin, (frame.z + frame.x * (by * turn)).normalized()),
                    _ => planted(frame.origin, (frame.z + frame.y * (by * turn)).normalized()),
                };
                if let Some(slice) = mesh.slice(&next, centre) {
                    if slice.area < *area * (1.0 - 1e-9) {
                        *area = slice.area;
                        *frame = Frame { origin: next.to_world(v3(slice.middle.x, slice.middle.y, 0.0)), ..next };
                        // A crescent's middle may be outside it.
                        if mesh.slice(frame, centre).is_none() {
                            *frame = next;
                        }
                        better = true;
                    }
                }
            }
            if !better {
                step *= 0.5;
                turn *= 0.5;
            }
        }
    };
    settle(&mut area, &mut frame, true);
    // Square to the axis its walls turn about, or along the way they were extruded, exactly, as that's what they close to.
    let slice = mesh.slice(&frame, centre)?;
    let turning: Vec<Option<Turned>> = slice.faces.iter().map(|&f| turned(&body.faces[f].surface)).collect();
    let mut snapped = None;
    if let Some(Some(first)) = turning.first() {
        let axis = first.axis;
        if turning.iter().all(|t| t.as_ref().is_some_and(|t| t.about(&axis))) && axis.z.dot(frame.z).abs() > 0.8 {
            let z = axis.z * axis.z.dot(frame.z).signum();
            snapped = Some(Frame::new(axis.origin + axis.z * (frame.origin - axis.origin).dot(axis.z), z, frame.x));
        }
    }
    if snapped.is_none() {
        let mut z = frame.z;
        for &f in &slice.faces {
            if let Surface::Extruded { frame: along, .. } | Surface::Cylinder { frame: along, .. } = &body.faces[f].surface {
                if z.dot(along.z).abs() < 0.4 {
                    z = (z - along.z * z.dot(along.z)).normalized();
                    break;
                }
            }
        }
        if z != frame.z {
            snapped = Some(Frame::new(frame.origin, z, frame.x));
        }
    }
    if let Some(to) = snapped {
        frame = to;
        area = mesh.slice(&frame, centre)?.area;
        settle(&mut area, &mut frame, false);
    }
    let start = mesh.slice(&frame, centre)?;
    let far = 0.5 * start.lo.dist(start.hi) + 2.0 * deepest;
    let near_to = |at: Vec3| -> Vec<(usize, f64)> {
        (0..mesh.triangles.len())
            .filter_map(|t| {
                let d = -distances[mesh.triangles[t].1];
                (d > 0.0 && at.dist(mesh.balls[t].0) - mesh.balls[t].1 < far).then_some((t, d))
            })
            .collect()
    };
    let blank = |frame: Frame, s: &Slice| Neck { frame, from: vec![-0.25 * deepest], to: vec![0.25 * deepest], lo: s.lo, hi: s.hi };
    let near = near_to(frame.origin);
    if !mesh.all_goes(&frame, &start, &near) {
        return Some((blank(frame, &start), false));
    }
    let (mut lo, mut hi) = (start.lo, start.hi);
    let mut others = start.others.clone();
    let step = (deepest / 5.0).max(size / 400.0);
    // To where something would be left, with whether anything is.
    let mut keep = |c: &Slice| {
        lo = v2(lo.x.min(c.lo.x), lo.y.min(c.lo.y));
        hi = v2(hi.x.max(c.hi.x), hi.y.max(c.hi.y));
        others.extend(c.others.iter().copied());
    };
    let mut follow = |way: f64| -> (Vec<f64>, bool) {
        let (mut turns, mut on): (Vec<f64>, _) = (Vec::new(), start.faces.clone());
        let mut turn = |c: &Slice, before: f64| {
            if c.faces != on {
                turns.push(before);
                on = c.faces.clone();
            }
        };
        let at = |s: f64| Frame { origin: frame.origin + frame.z * (way * s), ..frame };
        let (mut s, mut spot, mut near, mut listed, mut size_here) = (0.0, start.middle, near.clone(), 0.0, start.area);
        for _ in 0..800 {
            let next = s + step;
            if next - listed > deepest {
                near = near_to(at(next).to_world(v3(spot.x, spot.y, 0.0)));
                listed = next;
            }
            // As far as what's there all goes, and it's still the same neck: it hasn't opened all at once into something else.
            let slice = |s: f64| mesh.slice(&at(s), spot);
            let goes = |c: &Slice, s: f64| mesh.all_goes(&at(s), c, &near);
            let Some(c) = slice(next) else { return (Vec::new(), false) };
            let gone = goes(&c, next);
            if gone && c.area < 1.5 * size_here && c.area > size_here / 1.5 {
                turn(&c, s);
                s = next;
                size_here = c.area;
                keep(&c);
                if holds(&c.loops[0], c.middle) && !c.loops[1..].iter().any(|h| holds(h, c.middle)) {
                    spot = c.middle;
                }
                continue;
            }
            let (mut a, mut b, mut last, mut then) = (s, next, size_here, c.area);
            for _ in 0..16 {
                let m = (a + b) / 2.0;
                let c = slice(m);
                match c {
                    Some(c) if goes(&c, m) && (c.area / last).max(last / c.area) < (c.area / then).max(then / c.area).max(1.2) => {
                        turn(&c, a);
                        a = m;
                        last = c.area;
                        keep(&c);
                    }
                    Some(c) => {
                        b = m;
                        then = c.area;
                    }
                    None => return (Vec::new(), false),
                }
            }
            if gone && (then / last).max(last / then) < 1.2 {
                // Only quick to change, and not all at once.
                turn(&c, a);
                s = next;
                size_here = c.area;
                keep(&c);
                continue;
            }
            // The deepest first, and none so near another as to be the same.
            let mut stops = vec![a];
            for t in turns.into_iter().rev() {
                if t > 0.0 && stops[stops.len() - 1] - t > 0.05 * deepest {
                    stops.push(t);
                }
            }
            return (stops, true);
        }
        (Vec::new(), false)
    };
    let ((up, more_up), (down, more_down)) = (follow(1.0), follow(-1.0));
    // One with nothing left at an end is only a tip, or a corner, and those go with the faces around them.
    if !(more_up && more_down) {
        let mut tip = blank(frame, &start);
        (tip.from, tip.to) = (vec![-2.0 * deepest], vec![2.0 * deepest]);
        return Some((tip, false));
    }
    // A little short of there, to leave the walls something to meet in front of.
    let reach = |s: f64| s - (0.12 * deepest).min(0.25 * s);
    let to: Vec<f64> = up.into_iter().map(reach).collect();
    let from: Vec<f64> = down.into_iter().map(|s| -reach(s)).collect();
    // Halfway to what else is beside it.
    let gap = others
        .iter()
        .map(|(l, h)| (l.x - hi.x).max(lo.x - h.x).max(l.y - hi.y).max(lo.y - h.y))
        .fold(f64::INFINITY, f64::min);
    let wide = (hi.x - lo.x).max(hi.y - lo.y);
    let room = v2(1.0, 1.0) * (0.5 * gap).clamp(0.01 * wide, 0.25 * wide);
    let long = to[0] - from[0];
    Some((Neck { frame, from, to, lo: lo - room, hi: hi + room }, long > 1e-4 * size))
}

/// The part with its necks cut out, each cut flat and tagged for it.
pub(crate) fn without(body: &Body, necks: &[Neck], attempt: usize) -> Result<Body> {
    let mut out = body.clone();
    let mut cuts = 0;
    for n in necks {
        let f = &n.frame;
        let (from, to) = n.ends(attempt);
        if to - from < 1e-6 {
            return Err(refuse("there's nothing of a neck to cut out"));
        }
        let at = f.to_world(v3(n.lo.x, n.lo.y, from));
        let block = box_solid(&Frame { origin: at, ..*f }, n.hi.x - n.lo.x, n.hi.y - n.lo.y, to - from, CUT)?;
        out = subtract(&out, &block)?;
        cuts += 2;
        let flat = |s: &Surface| matches!(s, Surface::Plane(p) if necks.iter().any(|m| p.z.cross(m.frame.z).norm() < 1e-9));
        let made: Vec<_> = out.faces.iter().filter(|f| f.tag.feature == CUT).collect();
        if made.len() != cuts || made.iter().any(|f| !flat(&f.surface)) {
            return Err(refuse("a neck couldn't be cut out by itself"));
        }
    }
    Ok(out)
}

// ---------------------------------------------------------------- closing a cut

/// A face that goes round an axis, and its curve in the half-plane through that: x the distance from the axis, y along it.
struct Turned {
    axis: Frame,
    line: Meridian,
}

enum Meridian {
    /// A cylinder's, a cone's or a flat face's.
    Straight,
    Arc { center: Vec2, radius: f64 },
    Curve(Spline),
}

impl Turned {
    fn about(&self, axis: &Frame) -> bool {
        let r = self.axis.origin - axis.origin;
        self.axis.z.cross(axis.z).norm() < 1e-7 && (r - axis.z * r.dot(axis.z)).norm() < 1e-6
    }
}

fn turned(s: &Surface) -> Option<Turned> {
    match s {
        Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => Some(Turned { axis: *frame, line: Meridian::Straight }),
        Surface::Torus { frame, major, minor } if *major > 0.0 => Some(Turned { axis: *frame, line: Meridian::Arc { center: v2(*major, 0.0), radius: *minor } }),
        Surface::Revolved { frame, curve } => Some(Turned { axis: *frame, line: Meridian::Curve(curve.spline.clone()) }),
        Surface::Free { frame, patch } if patch.offset() == 0.0 => patch_turned(frame, patch),
        _ => None,
    }
}

/// The axis a free-form surface goes round, if it does, as a loft between circles on one line does.
fn patch_turned(frame: &Frame, patch: &Patch) -> Option<Turned> {
    let ((u0, u1), (v0, v1)) = patch.domain();
    let at = |round_u: bool, s: f64, t: f64| {
        let (a, b) = if round_u { (s, t) } else { (t, s) };
        frame.to_world(patch.eval(u0 + (u1 - u0) * a, v0 + (v1 - v0) * b))
    };
    let size = at(true, 0.0, 0.0).dist(at(true, 1.0, 1.0)).max(1e-6);
    let tol = (1e-8 * size).max(1e-8);
    'ways: for round_u in [true, false] {
        // The circle through three points of the way round it, halfway along.
        let (a, b, c) = (at(round_u, 0.0, 0.5), at(round_u, 0.4, 0.5), at(round_u, 0.8, 0.5));
        let (p, q) = (b - a, c - a);
        let n = p.cross(q);
        if n.norm() < 1e-6 * size * size {
            continue;
        }
        let centre = a + (n.cross(p) * q.norm2() + q.cross(n) * p.norm2()) / (2.0 * n.norm2());
        let axis = Frame::new(centre, n, a - centre);
        let flat = |p: Vec3| {
            let l = axis.to_local(p);
            v2(l.x.hypotenuse(l.y), l.z)
        };
        for j in 0..=12 {
            let first = flat(at(round_u, 0.0, j as f64 / 12.0));
            if (1..=12).any(|i| flat(at(round_u, i as f64 / 12.0, j as f64 / 12.0)).dist(first) > tol) {
                continue 'ways;
            }
        }
        // One line of it along the axis lies in a half-plane through that, so its control points flatten as it does.
        let line = patch.iso_curve(if round_u { u0 } else { v0 }, round_u).ok()?;
        let line = line.mapped(|p| frame.to_world(p));
        let start = line.points().iter().map(|p| axis.to_local(*p)).max_by(|a, b| a.x.hypotenuse(a.y).total_cmp(&b.x.hypotenuse(b.y)))?;
        let out = v2(start.x, start.y).normalized();
        let there = |p: Vec3| {
            let l = axis.to_local(p);
            (v2(l.x, l.y).dot(out), v2(l.x, l.y).cross(out), l.z)
        };
        if line.points().iter().any(|p| there(*p).1.abs() > 10.0 * tol) {
            continue;
        }
        return Some(Turned {
            axis,
            line: Meridian::Curve(line.mapped(|p| {
                let (x, _, z) = there(p);
                v3(x, z, 0.0)
            })),
        });
    }
    None
}

/// Where an edge of the closed part runs, when that's known better than by finding it again.
pub(crate) enum Along {
    Straight,
    On(Curve),
}

/// What's known about a closed part before its faces are moved.
#[derive(Default)]
pub(crate) struct Given {
    pub points: HashMap<usize, Vec3>,
    pub along: HashMap<usize, Along>,
    /// Edges between faces that didn't meet before, so nothing about how they did says anything.
    pub ridges: HashSet<usize>,
}

/// A part with its cuts closed, in name: its faces are joined as they will be, though they aren't moved there yet.
pub(crate) struct Closed {
    pub body: Body,
    pub given: Given,
    /// Which face, and which edge if any, each of its own was.
    pub faces: Vec<usize>,
    pub edges: Vec<Option<usize>>,
}

/// Closes each cut of a part that its walls, moved, meet in front of, and takes rims off seams they no longer reach. `moved` is each face moved, where it can be, and gets
/// what a wall round an axis moves to, up to the axis. `None` if there's nothing here to close.
pub(crate) fn close(body: &Body, moves: &dyn Fn(usize) -> f64, moved: &mut [Result<Surface>]) -> Option<Closed> {
    let mut out = Closed { body: body.clone(), given: Given::default(), faces: Vec::new(), edges: Vec::new() };
    let mut gone = vec![false; body.faces.len()];
    for c in (0..body.faces.len()).filter(|&c| body.faces[c].tag.feature == CUT) {
        gone[c] = to_a_point(&mut out, c, moves, moved).is_some() || to_ridges(&mut out, c, moves, moved).is_some();
    }
    let mut slid = false;
    for _ in 0..body.faces.len() {
        if ring_off_a_seam(&mut out, &gone, moved).is_none() {
            break;
        }
        slid = true;
    }
    if !slid && !gone.iter().any(|g| *g) {
        return None;
    }
    // Without what's gone: faces, then the edges and corners nothing uses.
    let old = std::mem::take(&mut out.body);
    let mut used = vec![false; old.edges.len()];
    for (f, face) in old.faces.iter().enumerate() {
        if !gone[f] {
            face.loops.iter().flatten().for_each(|c| used[c.edge] = true);
        }
    }
    let mut corner: HashMap<usize, usize> = HashMap::default();
    let mut edge_now = vec![usize::MAX; old.edges.len()];
    let mut given = Given::default();
    for (e, edge) in old.edges.iter().enumerate().filter(|(e, _)| used[*e]) {
        let mut put = |v: usize| {
            *corner.entry(v).or_insert_with(|| {
                let now = out.body.add_vertex(old.vertices[v]);
                if let Some(p) = out.given.points.get(&v) {
                    given.points.insert(now, *p);
                }
                now
            })
        };
        let (v0, v1) = (put(edge.v0), put(edge.v1));
        edge_now[e] = out.body.edges.len();
        out.body.edges.push(Edge { v0, v1, ..edge.clone() });
        out.edges.push((e < body.edges.len()).then_some(e));
        if out.given.ridges.contains(&e) {
            given.ridges.insert(edge_now[e]);
        }
        if let Some(a) = out.given.along.remove(&e) {
            given.along.insert(edge_now[e], a);
        }
    }
    for (f, face) in old.faces.into_iter().enumerate() {
        if gone[f] {
            continue;
        }
        let mut face = face;
        face.loops.iter_mut().flatten().for_each(|c| c.edge = edge_now[c.edge]);
        out.faces.push(f);
        out.body.faces.push(face);
    }
    out.body.compute_shells();
    out.given = given;
    Some(out)
}

/// Whether every cut of a part has something it can come to, and if so, how sure that is, the least of them: 0 where each
/// closes to a point, 1 where one closes to ridges, and 2 where walls around one go, or run straight on from it, as a rod's
/// do, to go with it.
pub(crate) fn can_close(body: &Body, moves: &dyn Fn(usize) -> f64, moved: &mut [Result<Surface>]) -> Option<usize> {
    let mut out = Closed { body: body.clone(), given: Given::default(), faces: Vec::new(), edges: Vec::new() };
    let mut worst = 0;
    for c in (0..body.faces.len()).filter(|&c| body.faces[c].tag.feature == CUT) {
        let Some(walls) = walls_of(body, c) else {
            worst = 2;
            continue;
        };
        let whole = walls.iter().all(|w| moved[w.1].is_ok());
        let n = body.faces[c].outward_normal(body.edges[walls[0].0.edge].eval_mid());
        worst = worst.max(if whole && to_a_point(&mut out, c, moves, moved).is_some() {
            0
        } else if whole && to_ridges(&mut out, c, moves, moved).is_some() {
            1
        } else if !whole || walls.iter().all(|w| body.faces[w.1].outward_normal(body.edges[w.0.edge].eval_mid()).dot(n).abs() < 1e-6) {
            2
        } else {
            return None;
        });
    }
    Some(worst)
}

/// The walls around a cut: for each of its edges in turn, the face across it. One loop only.
fn walls_of(body: &Body, cut: usize) -> Option<Vec<(Coedge, usize)>> {
    let [outline] = body.faces[cut].loops.as_slice() else { return None };
    let across = |e: usize| {
        let mut on = (0..body.faces.len()).filter(|&f| f != cut && body.faces[f].loops.iter().flatten().any(|c| c.edge == e));
        let one = on.next()?;
        (on.next().is_none() && body.faces[one].tag.feature != CUT).then_some(one)
    };
    outline.iter().map(|c| Some((*c, across(c.edge)?))).collect()
}

/// Joins corners of a part into others, and drops edges, in every loop.
fn rejoin(body: &mut Body, corners: &HashMap<usize, usize>) {
    for e in &mut body.edges {
        for v in [&mut e.v0, &mut e.v1] {
            if let Some(to) = corners.get(v) {
                *v = *to;
            }
        }
    }
}

/// A cut whose walls all go round one axis square to it: moved, they come to a point on the axis.
fn to_a_point(out: &mut Closed, cut: usize, moves: &dyn Fn(usize) -> f64, moved: &mut [Result<Surface>]) -> Option<()> {
    let walls = walls_of(&out.body, cut)?;
    let body = &out.body;
    let on_cut = body.vertices[body.start_vertex(walls[0].0)];
    let into = -body.faces[cut].outward_normal(on_cut);
    let mut faces: Vec<usize> = walls.iter().map(|w| w.1).collect();
    faces.sort_unstable();
    faces.dedup();
    let mut tip: Option<Vec3> = None;
    let mut to: Vec<(usize, Surface, Option<(Frame, PlaneCurve)>)> = Vec::new();
    for &f in &faces {
        let (face, d) = (&body.faces[f], moves(f));
        let t = turned(&face.surface)?;
        if t.axis.z.cross(into).norm() > 1e-7 {
            return None;
        }
        let up = t.axis.z.dot(into).signum();
        let l = t.axis.to_local(on_cut);
        let start = v2(l.x.hypotenuse(l.y), l.z);
        // Outward in the half-plane, off the wall there.
        let radial = (t.axis.x * l.x + t.axis.y * l.y).normalized();
        let flat = |n: Vec3| v2(n.dot(radial), n.dot(t.axis.z));
        let out_there = flat(face.outward_normal(on_cut));
        let (height, surface, curve) = match &t.line {
            Meridian::Straight => {
                let s = moved[f].as_ref().ok()?;
                let apex = s.apex()?;
                (t.axis.to_local(apex).z, s.clone(), None)
            }
            line => {
                let made = match line {
                    Meridian::Arc { center, radius } => {
                        // Only where it's hollow, narrowest level with its middle and widening from there.
                        if out_there.dot(start - *center) > 0.0 {
                            return None;
                        }
                        let r = radius - d;
                        let rise = (r * r - center.x * center.x).max(0.0).sqrt();
                        if !(r > center.x) {
                            return None;
                        }
                        let tip = v2(0.0, center.y + up * rise);
                        let a0 = (tip.y - center.y).atan2(tip.x - center.x);
                        // Towards the lobe it goes from the axis round to right under its middle, and a bit more.
                        let a1 = up * PI / 2.0 - up * 0.05;
                        let arc = |a: f64, b: f64| Spline::ellipse_arc(v3(center.x, center.y, 0.0), Vec3::X, Vec3::Y, r, r, a, b);
                        if a0 < a1 { arc(a0, a1) } else { arc(a1, a0).map(|s| s.reversed()) }.ok()?
                    }
                    Meridian::Curve(c) => moved_meridian(c, start, up, out_there, d)?,
                    Meridian::Straight => unreachable!("matched above"),
                };
                // Its normal on the side the face's was.
                let first = made.derivative(made.domain().0);
                let n = v2(first.x, first.y).right() * if face.flipped { -1.0 } else { 1.0 };
                let height = made.start().y;
                let made = if n.dot(out_there) > 0.0 { made } else { made.reversed() };
                let curve = PlaneCurve::new(made);
                (height, Surface::Revolved { frame: t.axis, curve: Arc::new(curve.clone()) }, Some((t.axis, curve)))
            }
        };
        let here = t.axis.origin + t.axis.z * height;
        if !((here - on_cut).dot(into) > 0.0) || tip.is_some_and(|p| p.dist(here) > 1e-6) {
            return None;
        }
        tip.get_or_insert(here);
        to.push((f, surface, curve));
    }
    let tip = tip?;
    let going: HashSet<usize> = walls.iter().map(|w| w.0.edge).collect();
    let round: Vec<usize> = walls.iter().map(|w| body.start_vertex(w.0)).collect();
    let mut along: Vec<(usize, Along)> = Vec::new();
    for (e, edge) in body.edges.iter().enumerate() {
        let ends = [edge.v0, edge.v1].iter().filter(|v| round.contains(v)).count();
        if going.contains(&e) || ends == 0 {
            continue;
        }
        let (at, f) = (if round.contains(&edge.v0) { edge.v0 } else { edge.v1 }, faces.iter().position(|&f| body.faces[f].loops.iter().flatten().any(|c| c.edge == e)));
        let (Some(f), 1) = (f, ends) else { return None };
        along.push((
            e,
            match &to[f].2 {
                None => Along::Straight,
                Some((axis, curve)) => {
                    let l = axis.to_local(body.vertices[at]);
                    let way = (axis.x * l.x + axis.y * l.y).normalized();
                    Along::On(Curve::Spline(Arc::new(curve.spline.mapped(|p| axis.origin + way * p.x + axis.z * p.y))))
                }
            },
        ));
    }
    let v = out.body.add_vertex(tip);
    out.given.points.insert(v, tip);
    out.given.along.extend(along);
    let corners: HashMap<usize, usize> = round.iter().map(|r| (*r, v)).collect();
    rejoin(&mut out.body, &corners);
    for f in &faces {
        out.body.faces[*f].loops.iter_mut().for_each(|l| l.retain(|c| !going.contains(&c.edge)));
    }
    for (f, s, _) in to {
        moved[f] = Ok(s);
    }
    Some(())
}

/// Where a rim, such as a neck's on a ball, crosses the seam between the two halves of what it's on, moved it may lie
/// wholly on one of them. The seam then goes on straight through where it was, and the rim is a hole in that half. One at a
/// time.
fn ring_off_a_seam(out: &mut Closed, gone: &[bool], moved: &[Result<Surface>]) -> Option<()> {
    let body = &out.body.clone();
    let every = body.edge_uses();
    let uses = |e: usize| -> Vec<(usize, usize, usize)> { every[e].iter().filter(|u| !gone[u.0]).map(|u| (u.0, u.1, u.2)).collect() };
    let size = body.rough_size().max(1.0);
    let one = |f: usize, g: usize| f != g && body.faces[f].flipped == body.faces[g].flipped && crate::boolean::ssi::coincident(&body.faces[f].surface, &body.faces[g].surface, size).is_some();
    // A seam's edge, and the two faces it's between.
    let seam = |e: usize| match uses(e)[..] {
        [(f, _, _), (g, _, _)] if one(f, g) => Some((f, g)),
        _ => None,
    };
    for (f, face) in body.faces.iter().enumerate().filter(|(f, _)| !gone[*f]) {
        if matches!(face.surface, Surface::Plane(_)) {
            continue;
        }
        for (l, lp) in face.loops.iter().enumerate() {
            let n = lp.len();
            for i in 0..n {
                // In along the seam, round by the rim to the seam again, and on along that, which may be the same piece of it.
                let Some((x, y)) = seam(lp[i].edge) else { continue };
                let g = if x == f { y } else { x };
                let Some(k) = (1..=n).find(|k| seam(lp[(i + k) % n].edge).is_some()) else { continue };
                let last = (i + k) % n;
                if k < 2 || seam(lp[last].edge).is_none_or(|s| s != (x, y) && s != (y, x)) {
                    continue;
                }
                let (a, b) = (body.end_vertex(lp[i]), body.start_vertex(lp[last]));
                let (into, on) = (lp[i], lp[last]);
                // The same on the other half, the other way: in by the second piece of the seam, and out by the first.
                let find = |e: usize| uses(e).into_iter().find(|u| u.0 == g).map(|u| (u.1, u.2));
                let ((m, back), (m2, out_again)) = (find(on.edge)?, find(into.edge)?);
                if m != m2 || a == b {
                    continue;
                }
                let other = &body.faces[g].loops[m];
                let r = other.len();
                let across: Vec<Coedge> = (1..r).map(|j| other[(back + j) % r]).take_while(|c| c.edge != into.edge).collect();
                if across.is_empty() || (back + across.len() + 1) % r != out_again {
                    continue;
                }
                let rim: Vec<Coedge> = (1..k).map(|j| lp[(i + j) % n]).collect();
                // Where the rim goes, by the two faces along it. It has to have left the seam's plane.
                let sa = moved[f].as_ref().ok()?;
                let wall = |c: &Coedge| uses(c.edge).into_iter().map(|u| u.0).find(|h| *h != f && *h != g).and_then(|h| moved[h].as_ref().ok());
                let curve = &body.edges[into.edge].curve;
                let normal = match curve {
                    Curve::Circle { frame, .. } | Curve::Ellipse { frame, .. } => frame.z,
                    Curve::Line { dir, .. } => dir.cross(body.faces[f].surface.normal(body.vertices[a])).normalized(),
                    _ => continue,
                };
                let flat = Surface::Plane(Frame::from_z(body.vertices[a], normal));
                // Mostly it hasn't, which its points furthest off the seam on each half say at once.
                let furthest = |half: &[Coedge]| {
                    half.iter()
                        .flat_map(|c| [0.0, 0.25, 0.5, 0.75].map(|s| (body.coedge_point(*c, s), *c)))
                        .max_by(|p, q| flat.sdf(p.0).abs().total_cmp(&flat.sdf(q.0).abs()))
                        .and_then(|(p, c)| point_on_surfaces(&[sa.clone(), wall(&c)?.clone()], p))
                        .map(|q| flat.sdf(q))
                };
                let (Some(this), Some(that)) = (furthest(&rim), furthest(&across)) else { continue };
                if this * that <= 0.0 {
                    continue;
                }
                let mut sides = Vec::new();
                let (mut whole, mut before) = (true, 0.0);
                for (c, mine) in rim.iter().map(|c| (c, true)).chain(across.iter().map(|c| (c, false))) {
                    let Some(w) = wall(c) else { whole = false; break };
                    for s in [0.0, 0.25, 0.5, 0.75] {
                        let p = body.coedge_point(*c, s);
                        let Some(q) = point_on_surfaces(&[sa.clone(), w.clone()], p) else { whole = false; break };
                        sides.push(flat.sdf(q));
                        if mine {
                            before += flat.sdf(p);
                        }
                    }
                }
                let clear = 1e-6 * size;
                let (all_up, all_down) = (sides.iter().all(|s| *s > clear), sides.iter().all(|s| *s < -clear));
                if !whole || !(all_up || all_down) {
                    continue;
                }
                let onto_f = all_up == (before > 0.0);
                // The seam in one piece, along its own curve.
                let (p, q) = (body.start_vertex(into), body.end_vertex(on));
                let e = out.body.edges.len();
                let mut pieces = Vec::new();
                let far = match curve {
                    Curve::Circle { .. } if k == n => {
                        let t = curve.closest(body.vertices[a].lerp(body.vertices[b], 0.5), 0.0, TAU).0;
                        out.body.vertices.push(curve.eval(t + PI));
                        Some(body.vertices.len())
                    }
                    Curve::Circle { .. } if p == q => Some(p),
                    _ => None,
                };
                if let (Some(far), Curve::Circle { frame, .. }) = (far, curve) {
                    // All the way round, as where the rim went round a ball's pole.
                    let near = out.body.vertices.len();
                    out.body.vertices.push(frame.origin * 2.0 - out.body.vertices[far]);
                    pieces.extend([(far, near, body.vertices[a]), (near, far, body.vertices[b])]);
                } else if p != q && k < n {
                    let (t0, t1) = if matches!(curve, Curve::Line { .. }) { (-1e9, 1e9) } else { (0.0, TAU) };
                    let middle = curve.eval(curve.closest(body.vertices[a].lerp(body.vertices[b], 0.5), t0, t1).0);
                    pieces.push((p, q, middle));
                } else {
                    continue;
                }
                let corner = |v: usize| out.body.vertices[v];
                let Some(seam) = pieces.iter().map(|w| Some((crate::tweak::fitted(curve, corner(w.0), corner(w.1), w.2)?, w.0, w.1))).collect::<Option<Vec<_>>>() else {
                    out.body.vertices.truncate(body.vertices.len());
                    continue;
                };
                let hole: Vec<Coedge> = rim.iter().chain(&across).copied().collect();
                let ahead = (0..seam.len()).map(|i| Coedge { edge: e + i, reversed: false });
                let behind = (0..seam.len()).rev().map(|i| Coedge { edge: e + i, reversed: true });
                let mine: Vec<Coedge> = ahead.chain((1..n - k).map(|j| lp[(last + j) % n])).collect();
                let theirs: Vec<Coedge> = behind.chain((1..r - across.len() - 1).map(|j| other[(out_again + j) % r])).collect();
                for ((curve, t0, t1), v0, v1) in seam {
                    out.body.edges.push(Edge { curve, t0, t1, v0, v1 });
                }
                out.body.faces[f].loops[l] = mine;
                out.body.faces[g].loops[m] = theirs;
                out.body.faces[if onto_f { f } else { g }].loops.push(hole);
                return Some(());
            }
        }
    }
    None
}

/// A turned face's curve, moved in, from where it comes to the axis on, fitted as closely as the kernel's edges are.
fn moved_meridian(c: &Spline, start: Vec2, up: f64, out: Vec2, d: f64) -> Option<Spline> {
    let (t0, t1) = c.domain();
    let first = c.closest(v3(start.x, start.y, 0.0), t0, t1).0;
    let way = {
        let v = c.derivative(first);
        if v.y * up > 0.0 { 1.0 } else { -1.0 }
    };
    let side = {
        let v = c.derivative(first);
        if v2(v.x, v.y).right().dot(out) > 0.0 { 1.0 } else { -1.0 }
    };
    let end = if way > 0.0 { t1 } else { t0 };
    let at = |t: f64| {
        let (p, v, _) = c.derivs(t);
        let n = v2(v.x, v.y).normalized().right() * side;
        v3(p.x + n.x * d, p.y + n.y * d, 0.0)
    };
    // Where it comes to the axis, once, on its way into the lobe. That can be off a point of the wall that was cut away, as
    // where the wall flares it moves along the neck as well as in.
    let first = if way > 0.0 { t0 } else { t1 };
    let n = 256;
    let t = |k: usize| first + (end - first) * k as f64 / n as f64;
    let crossings: Vec<usize> = (0..n).filter(|&k| at(t(k)).x < 0.0 && at(t(k + 1)).x >= 0.0).collect();
    let [k] = crossings[..] else { return None };
    let (mut a, mut b) = (t(k), t(k + 1));
    for _ in 0..100 {
        let m = (a + b) / 2.0;
        if at(m).x < 0.0 {
            a = m;
        } else {
            b = m;
        }
    }
    let from = b;
    // It mustn't fold on the way.
    let ahead = |t: f64| {
        let v = c.derivative(t);
        let h = 1e-5 * (end - first);
        (at((t + h).clamp(t0, t1)) - at((t - h).clamp(t0, t1))).dot(v) * (end - first).signum() > 0.0
    };
    if (0..=64).any(|i| !ahead(from + (end - from) * i as f64 / 64.0)) {
        return None;
    }
    let mut count = 16;
    while count <= 1024 {
        let mut points: Vec<Vec3> = (0..=count).map(|i| at(from + (end - from) * i as f64 / count as f64)).collect();
        points[0].x = 0.0;
        let made = Spline::through(&points).ok()?;
        let (d0, d1) = made.domain();
        let worst = (0..count).map(|i| made.closest(at(from + (end - from) * (i as f64 + 0.5) / count as f64), d0, d1).1).fold(0.0f64, f64::max);
        if worst <= crate::rolling::FIT {
            return Some(made);
        }
        count *= 2;
    }
    None
}

/// A cut between separate walls: moved, they meet in ridges, joined where three or more of them meet, like a hipped roof.
fn to_ridges(out: &mut Closed, cut: usize, moves: &dyn Fn(usize) -> f64, moved: &[Result<Surface>]) -> Option<()> {
    let walls = walls_of(&out.body, cut)?;
    let n = walls.len();
    let body = &out.body;
    let faces: Vec<usize> = walls.iter().map(|w| w.1).collect();
    if !(3..=8).contains(&n) || faces.iter().collect::<HashSet<_>>().len() != n {
        return None;
    }
    let corners: Vec<Vec3> = walls.iter().map(|w| body.vertices[body.start_vertex(w.0)]).collect();
    let centre = corners.iter().fold(Vec3::ZERO, |m, p| m + *p) / n as f64;
    let into = -body.faces[cut].outward_normal(centre);
    let deep = faces.iter().map(|&f| moves(f).abs()).fold(0.0f64, f64::max);
    let far = corners.iter().map(|p| p.dist(centre)).fold(0.0f64, f64::max) + 4.0 * deep;
    let surfaces: Vec<&Surface> = faces.iter().map(|&f| moved[f].as_ref().ok()).collect::<Option<_>>()?;
    // Each three that meet somewhere that all the others, moved, leave alone.
    let clear = |p: Vec3| {
        p.dist(centre) < far && (p - centre).dot(into) > 0.0 && (0..n).all(|k| surfaces[k].sdf(p) * if body.faces[faces[k]].flipped { -1.0 } else { 1.0 } < 1e-6)
    };
    let mut tops: Vec<(Vec3, BTreeSet<usize>)> = Vec::new();
    for i in 0..n {
        for j in i + 1..n {
            for k in j + 1..n {
                let three = [i, j, k].map(|x| surfaces[x].clone());
                let whole = |p: Vec3| three.iter().all(|s| s.foot_within(p));
                let met = [0.1, 0.3, 0.6, 1.0, 1.5].iter().find_map(|s| point_on_surfaces(&three, centre + into * (deep * s)).filter(|p| clear(*p) && whole(*p)));
                let Some(p) = met else { continue };
                match tops.iter_mut().find(|t| t.0.dist(p) < 1e-5) {
                    Some(t) => t.1.extend([i, j, k]),
                    None => tops.push((p, BTreeSet::from([i, j, k]))),
                }
            }
        }
    }
    // A tree of them, with every corner of the cut going to one.
    if tops.is_empty() || tops.iter().map(|t| t.1.len() - 2).sum::<usize>() != n - 2 {
        return None;
    }
    let mut ridges: Vec<(usize, usize, [usize; 2])> = Vec::new();
    for a in 0..tops.len() {
        for b in a + 1..tops.len() {
            let both: Vec<usize> = tops[a].1.intersection(&tops[b].1).copied().collect();
            match both[..] {
                [] | [_] => {}
                [f, g] => ridges.push((a, b, [f, g])),
                _ => return None,
            }
        }
    }
    if ridges.len() + 1 != tops.len() {
        return None;
    }
    let goes_to: Vec<usize> = (0..n)
        .map(|i| {
            let mut has = (0..tops.len()).filter(|&t| tops[t].1.contains(&i) && tops[t].1.contains(&((i + n - 1) % n)));
            let one = has.next()?;
            has.next().is_none().then_some(one)
        })
        .collect::<Option<_>>()?;
    // The ridges a wall runs along, in order from one corner's to the next one's.
    let path = |f: usize, a: usize, b: usize| -> Option<Vec<(usize, bool)>> {
        let mut steps = Vec::new();
        let mut at = a;
        while at != b {
            // They're on one wall, so they're in a row, and there's one way to go on that hasn't been taken.
            let ways = |from: usize| ridges.iter().enumerate().filter(move |(_, r)| r.2.contains(&f) && (r.0 == from || r.1 == from));
            let reaches = |r: usize, from: usize| {
                let (mut last, mut p) = (r, if ridges[r].0 == from { ridges[r].1 } else { ridges[r].0 });
                loop {
                    if p == b {
                        return true;
                    }
                    let Some((next, _)) = ways(p).find(|(k, _)| *k != last) else { return false };
                    p = if ridges[next].0 == p { ridges[next].1 } else { ridges[next].0 };
                    last = next;
                }
            };
            let (r, _) = ways(at).find(|(r, _)| reaches(*r, at))?;
            let forward = ridges[r].0 == at;
            steps.push((r, !forward));
            at = if forward { ridges[r].1 } else { ridges[r].0 };
            if steps.len() > ridges.len() {
                return None;
            }
        }
        Some(steps)
    };
    let mut paths = Vec::with_capacity(n);
    for (i, (c, f)) in walls.iter().enumerate() {
        // The wall runs along the cut's edge the other way from the cut.
        let steps = path(i, goes_to[(i + 1) % n], goes_to[i])?;
        paths.push((c.edge, *f, steps));
    }
    let first_vertex = out.body.vertices.len();
    let first_edge = out.body.edges.len();
    let round: Vec<usize> = walls.iter().map(|w| out.body.start_vertex(w.0)).collect();
    for (p, _) in &tops {
        let v = out.body.add_vertex(*p);
        out.given.points.insert(v, *p);
    }
    for (a, b, _) in &ridges {
        let (p, q) = (tops[*a].0, tops[*b].0);
        out.given.ridges.insert(out.body.edges.len());
        out.body.edges.push(Edge { curve: Curve::line_through(p, q), t0: 0.0, t1: p.dist(q), v0: first_vertex + a, v1: first_vertex + b });
    }
    let to: HashMap<usize, usize> = round.iter().zip(&goes_to).map(|(v, t)| (*v, first_vertex + t)).collect();
    // Not the cut's own edges, which go.
    rejoin(&mut out.body, &to);
    for (e, f, steps) in paths {
        for l in &mut out.body.faces[f].loops {
            if let Some(k) = l.iter().position(|c| c.edge == e) {
                l.splice(k..=k, steps.iter().map(|(r, reversed)| Coedge { edge: first_edge + r, reversed: *reversed }));
            }
        }
    }
    Some(())
}
