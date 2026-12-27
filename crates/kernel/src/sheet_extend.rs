//! Moving a sheet's boundary: out, to extend it, or in, to pull it back, or out as far as something else.
//!
//! **What a distance means.** Every point of an edge goes that far along the sheet's surface, square to the edge. So a flat
//! panel's side moves over by it, a tube's rim along the tube by it, a curved panel's straight side round the cylinder by an
//! arc that long, and a cap's rim by an arc that long along the sphere.
//!
//! **What a surface carries on as.** A plane, cylinder, cone, sphere or torus is what it is, everywhere, so extending one is
//! exact. An extruded or turned curve carries on straight past its ends, along its tangent there, as it does everywhere in
//! this kernel, and that's written into its curve, exactly. A free-form patch carries on past a side straight along its
//! tangents across that side: a ruled strip, exact, meeting the patch with one tangent plane but not one curvature.
//!
//! **What the edges next to it do.** They carry on as what they are: a line stays straight, an arc goes on round, and an edge
//! where the sheet was cut by another surface goes on along that surface. A corner moves along them.
//!
//! The new edge itself is exact where it's a line or a circle. Any other is fitted, within `thicken`'s tolerance of 1.5e-7.

use crate::boolean::{split_sheet_by_sheet, trim_sheet, trim_sheet_by_plane, Keep};
use crate::boolean::classify::{FaceLoc, Index};
use crate::boolean::roots::{curve_surface_contact, Contact};
use crate::boolean::ssi;
use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::math::*;
use crate::patch::Patch;
use crate::rolling::FIT;
use crate::sheet::sew;
use crate::spline::Spline;
use crate::sheet_move::{at, finished, meets_smoothly, samples, Move, Path, Stuck, Uses};
use crate::surface::Surface;
use crate::thicken::{ruled, sample_breaks};
use crate::topo::{Body, Edge};
use std::cell::RefCell;
use std::collections::HashMap;
use std::sync::Arc;

const WHAT: &str = "moving a sheet's boundary";

fn refuse(why: String) -> Error {
    Error::InvalidInput(format!("{WHAT}: {why}"))
}

// ----- Walls -----

/// The plane a curve lies in, as a point and a normal, if it's in just one.
fn plane_of(c: &Curve) -> Option<(Vec3, Vec3)> {
    match c {
        Curve::Circle { frame, .. } | Curve::Ellipse { frame, .. } => Some((frame.origin, frame.z)),
        Curve::Spline(s) => {
            let pts = s.points();
            let size = pts.iter().map(|p| p.dist(pts[0])).fold(0.0, f64::max);
            let far = pts.iter().copied().max_by(|p, q| p.dist(pts[0]).total_cmp(&q.dist(pts[0])))?;
            let along = (far - pts[0]).normalized();
            let off = |p: Vec3| (p - pts[0]) - along * (p - pts[0]).dot(along);
            let side = pts.iter().copied().max_by(|p, q| off(*p).norm().total_cmp(&off(*q).norm()))?;
            if off(side).norm() < 1e-6 * size {
                return None;
            }
            let n = along.cross(off(side)).normalized();
            pts.iter().all(|p| (*p - pts[0]).dot(n).abs() <= 1e-9 * size.max(1.0)).then_some((pts[0], n))
        }
        _ => None,
    }
}

/// A curve's knots, where a cubic fitted along it has to stop.
fn breaks_of(c: &Curve) -> Vec<f64> {
    match c {
        Curve::Spline(s) => s.bezier_spans().iter().map(|x| x.1).collect(),
        _ => Vec::new(),
    }
}

/// [`standing`] on an edge's curve or one that goes along with it. For a traced edge that can't be fitted, it's tried again
/// stopping at the samples too.
fn standing_along(edge: &Edge, curve: &dyn Fn(f64) -> Vec3, normal: &dyn Fn(Vec3) -> Vec3, breaks: &[f64], size: f64) -> Result<Arc<Patch>> {
    standing(curve, normal, edge.t0, edge.t1, breaks, size).or_else(|why| {
        let mut all = sample_breaks(&edge.curve, edge.t0, edge.t1);
        if all.is_empty() {
            return Err(why);
        }
        all.extend_from_slice(breaks);
        all.sort_by(f64::total_cmp);
        all.dedup_by(|a, b| (*a - *b).abs() <= 1e-5 * (edge.t1 - edge.t0));
        standing(curve, normal, edge.t0, edge.t1, &all, size)
    })
}

/// A strip standing on a curve, along a surface's normals, reaching a little either side of it.
fn standing(curve: &dyn Fn(f64) -> Vec3, normal: &dyn Fn(Vec3) -> Vec3, t0: f64, t1: f64, breaks: &[f64], size: f64) -> Result<Arc<Patch>> {
    let mut h = size;
    let mut last = None;
    for _ in 0..6 {
        let foot = |t: f64| {
            let p = curve(t);
            p - normal(p) * h
        };
        let head = |t: f64| {
            let p = curve(t);
            p + normal(p) * h
        };
        match ruled(t0, t1, breaks, &foot, &head) {
            Ok(p) => return Ok(Arc::new(p)),
            // Shorter, in case the normals cross further out.
            Err(why) => last = Some(why),
        }
        h /= 4.0;
    }
    Err(last.unwrap_or_else(|| Error::Internal("a strip was never tried".into())))
}

/// A surface that crosses a face along one of its edges, and says how the edge carries on: the plane it's in, where that
/// crosses the face, or the surface it was cut by, or for anything else, a strip along the face's normals, which carries on
/// straight.
pub(crate) fn natural_wall(surface: &Surface, edge: &Edge, size: f64) -> Result<Surface> {
    let probes = samples(edge, 6);
    let crosses = |w: &Surface| probes.iter().all(|p| surface.normal(*p).cross(w.normal(*p)).norm() > 0.05);
    match &edge.curve {
        Curve::Line { dir, .. } => {
            let p = edge.eval_mid();
            let w = Surface::Plane(Frame::from_z(p, dir.cross(surface.normal(p))));
            if crosses(&w) {
                return Ok(w);
            }
        }
        Curve::Sampled(c) => {
            for s in [&c.surfaces.0, &c.surfaces.1] {
                if ssi::coincident(s, surface, size).is_none() && crosses(s) {
                    return Ok(s.clone());
                }
            }
        }
        c => {
            if let Some((p, n)) = plane_of(c) {
                let w = Surface::Plane(Frame::from_z(p, n));
                if crosses(&w) {
                    return Ok(w);
                }
                if let Curve::Circle { frame, radius } = c {
                    let w = Surface::Cylinder { frame: *frame, radius: *radius };
                    if crosses(&w) {
                        return Ok(w);
                    }
                }
            }
        }
    }
    let length: f64 = probes.windows(2).map(|w| w[0].dist(w[1])).sum();
    let patch = standing_along(edge, &|t| edge.curve.eval(t), &|p| surface.normal(p), &breaks_of(&edge.curve), 0.25 * length)?;
    Ok(Surface::Free { frame: Frame::WORLD, patch })
}

// ----- Going along a surface -----

/// The point `d` along a surface from `p`, going straight along it from the direction `way`, which touches it there.
pub(crate) fn travel(s: &Surface, p: Vec3, way: Vec3, d: f64) -> Option<Vec3> {
    let frame = *s.frame();
    let l = frame.to_local(p);
    let rho = l.x.hypotenuse(l.y);
    match s {
        Surface::Plane(_) => Some(p + way * d),
        Surface::Cylinder { radius, .. } => {
            let radial = (frame.x * l.x + frame.y * l.y) / rho;
            let around = way.dot(frame.z.cross(radial)) * d / radius;
            let a = l.y.atan2(l.x) + around;
            Some(frame.point(radius * a.cos(), radius * a.sin(), l.z + way.dot(frame.z) * d))
        }
        Surface::Cone { half_angle, .. } => {
            // Laid out flat, a cone is a sector, and going straight is a straight line on it.
            let apex = s.apex()?;
            let slant = p.dist(apex);
            if slant < 1e-6 {
                return None;
            }
            let along = (p - apex) / slant;
            let radial = (frame.x * l.x + frame.y * l.y) / rho;
            let (x, y) = (slant + way.dot(along) * d, way.dot(frame.z.cross(radial)) * d);
            let far = x.hypotenuse(y);
            if far < 1e-6 || (x <= 0.0 && y.abs() < 1e-6) {
                return None;
            }
            let (sin, cos) = half_angle.sin_cos();
            let a = l.y.atan2(l.x) + y.atan2(x) / sin;
            Some(apex + (frame.x * a.cos() + frame.y * a.sin()) * (far * sin) + frame.z * (far * cos))
        }
        Surface::Sphere { frame, radius } => {
            let n = (p - frame.origin) / *radius;
            let (sin, cos) = (d / radius).sin_cos();
            Some(frame.origin + (n * cos + way * sin) * *radius)
        }
        Surface::Extruded { curve, .. } => {
            let foot = curve.foot(v2(l.x, l.y));
            let across = way.dot(frame.x * foot.tangent.x + frame.y * foot.tangent.y);
            let t = along_curve(&curve.spline, foot.t, across * d)?;
            let q = curve.eval(t);
            Some(frame.point(q.x, q.y, l.z + way.dot(frame.z) * d))
        }
        Surface::Revolved { curve, .. } if rho > 1e-9 && way.dot(frame.z.cross(p - frame.origin)).abs() <= 1e-12 * rho => {
            let foot = curve.foot(v2(rho, l.z));
            let radial = (frame.x * l.x + frame.y * l.y) / rho;
            let up = way.dot(radial * foot.tangent.x + frame.z * foot.tangent.y);
            let q = curve.eval(along_curve(&curve.spline, foot.t, up * d)?);
            (q.x > 0.0).then(|| frame.origin + radial * q.x + frame.z * q.y)
        }
        Surface::Torus { major, minor, .. } if rho > 1e-9 && way.dot(frame.z.cross(p - frame.origin)).abs() <= 1e-12 * rho => {
            let radial = (frame.x * l.x + frame.y * l.y) / rho;
            let v = l.z.atan2(rho - major);
            let up = way.dot(frame.z * v.cos() - radial * v.sin());
            let v = v + up * d / minor;
            let r = major + minor * v.cos();
            (r > 0.0).then(|| frame.origin + radial * r + frame.z * (minor * v.sin()))
        }
        Surface::Free { frame, patch } if patch.offset() == 0.0 => patch_geodesic(frame, patch, p, way, d).map(|x| x.0),
        _ => geodesic(s, p, way, d),
    }
}

/// The parameter an arc length `d` along a curve from `t`, which carries on straight past its ends.
fn along_curve(c: &Spline, t: f64, d: f64) -> Option<f64> {
    let gone = |x: f64| if x >= t { c.length(t, x) } else { -c.length(x, t) };
    let mut x = t + d / c.derivative(t).norm();
    for _ in 0..60 {
        let off = gone(x) - d;
        if off.abs() < 1e-12 * (1.0 + d.abs()) {
            return Some(x);
        }
        x -= off / c.derivative(x).norm();
    }
    ((gone(x) - d).abs() < 1e-9).then_some(x)
}

/// The same on a free-form patch, worked out in its parameters, which is much closer than its nearest points could be.
/// Gives the cells it went through as well, by their corners.
fn patch_geodesic(frame: &Frame, patch: &Patch, p: Vec3, way: Vec3, d: f64) -> Option<(Vec3, Vec<(f64, f64)>)> {
    let foot = patch.foot(frame.to_local(p));
    let way = v3(way.dot(frame.x), way.dot(frame.y), way.dot(frame.z));
    let ((u0, u1), (v0, v1)) = patch.domain();
    let solve = |a: Vec3, b: Vec3, w: Vec3| -> (f64, f64) {
        let (aa, ab, bb) = (a.dot(a), a.dot(b), b.dot(b));
        let det = aa * bb - ab * ab;
        ((w.dot(a) * bb - w.dot(b) * ab) / det, (w.dot(b) * aa - w.dot(a) * ab) / det)
    };
    type State = [f64; 4];
    let go = |x: &State, k: &State, h: f64| [x[0] + k[0] * h, x[1] + k[1] * h, x[2] + k[2] * h, x[3] + k[3] * h];
    // A step, with the surface as it is in one cell, since its curvature can jump from one to the next.
    let step = |x: &State, h: f64, cell: (f64, f64)| -> State {
        let rate = |x: State| -> State {
            let [su, sv, uu, uv, vv] = patch.second_derivs(cell, x[0], x[1]);
            let bend = uu * (x[2] * x[2]) + uv * (2.0 * x[2] * x[3]) + vv * (x[3] * x[3]);
            let (a, b) = solve(su, sv, -bend);
            [x[2], x[3], a, b]
        };
        let k1 = rate(*x);
        let k2 = rate(go(x, &k1, h / 2.0));
        let k3 = rate(go(x, &k2, h / 2.0));
        let k4 = rate(go(x, &k3, h));
        let mut out = *x;
        for i in 0..4 {
            out[i] += (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) * h / 6.0;
        }
        out
    };
    let (wu, wv) = (1e-10 * (u1 - u0), 1e-10 * (v1 - v0));
    let sign = d.signum();
    let run = |steps: usize| -> Option<(Vec3, Vec<(f64, f64)>)> {
        let mut cells: Vec<(f64, f64)> = Vec::new();
        let h = d.abs() / steps as f64;
        // Just ahead, so that at a knot it's in the cell it's going into.
        let ahead = |x: &State| ((x[0] + (x[2] * sign).signum() * wu).clamp(u0, u1), (x[1] + (x[3] * sign).signum() * wv).clamp(v0, v1));
        let cell = ahead(&[foot.u, foot.v, 0.0, 0.0]);
        let [su, sv, ..] = patch.second_derivs(cell, foot.u, foot.v);
        let (du, dv) = solve(su, sv, way);
        let mut x = [foot.u, foot.v, du, dv];
        let mut left = d.abs();
        let mut tries = 0;
        while left > 1e-13 * d.abs() {
            tries += 1;
            if tries > 8 * steps + 1000 {
                return None;
            }
            let cell = ahead(&x);
            let ((a0, a1), (b0, b1)) = patch.cell_range(cell.0, cell.1);
            if cells.last() != Some(&(a0, b0)) {
                cells.push((a0, b0));
            }
            let within = |x: &State| x[0] >= a0 - 2.0 * wu && x[0] <= a1 + 2.0 * wu && x[1] >= b0 - 2.0 * wv && x[1] <= b1 + 2.0 * wv;
            let full = h.min(left);
            let mut taken = full;
            let mut next = step(&x, full * sign, cell);
            if !next.iter().all(|y| y.is_finite()) {
                return None;
            }
            if !within(&next) {
                // Only as far as the edge of the cell.
                let (mut lo, mut hi) = (0.0f64, full);
                for _ in 0..60 {
                    let m = (lo + hi) / 2.0;
                    if within(&step(&x, m * sign, cell)) {
                        lo = m;
                    } else {
                        hi = m;
                    }
                }
                taken = hi;
                next = step(&x, taken * sign, cell);
                // Past the patch, what's there is no longer it.
                if next[0] < u0 - wu || next[0] > u1 + wu || next[1] < v0 - wv || next[1] > v1 + wv {
                    return None;
                }
            }
            x = next;
            left -= taken;
        }
        Some((frame.to_world(patch.eval(x[0].clamp(u0, u1), x[1].clamp(v0, v1))), cells))
    };
    let mut last = run(8)?;
    let mut steps = 16;
    while steps <= 512 {
        let next = run(steps)?;
        if next.0.dist(last.0) < 1e-10 * (1.0 + d.abs()) {
            return Some(next);
        }
        last = next;
        steps *= 2;
    }
    (run(1024)?.0.dist(last.0) < FIT / 10.0).then_some(last)
}

/// The same by following the surface: going straight along it, a path turns only the way the surface does.
fn geodesic(s: &Surface, p: Vec3, way: Vec3, d: f64) -> Option<Vec3> {
    let hint = RefCell::new(None);
    let normal = |q: Vec3| s.side_near(q, &mut hint.borrow_mut()).1;
    let bend = |q: Vec3, v: Vec3| -> Vec3 {
        let h = 1e-3;
        let u = v.normalized();
        let turn = ((normal(q + u * h) - normal(q - u * h)) * 8.0 - (normal(q + u * (2.0 * h)) - normal(q - u * (2.0 * h)))) / (12.0 * h);
        normal(q) * -(turn.dot(u))
    };
    let run = |steps: usize| -> Vec3 {
        let h = d / steps as f64;
        let (mut q, mut v) = (p, way);
        for _ in 0..steps {
            let (a1, b1) = (v, bend(q, v));
            let (a2, b2) = (v + b1 * (h / 2.0), bend(q + a1 * (h / 2.0), v + b1 * (h / 2.0)));
            let (a3, b3) = (v + b2 * (h / 2.0), bend(q + a2 * (h / 2.0), v + b2 * (h / 2.0)));
            let (a4, b4) = (v + b3 * h, bend(q + a3 * h, v + b3 * h));
            q += (a1 + a2 * 2.0 + a3 * 2.0 + a4) * (h / 6.0);
            v += (b1 + b2 * 2.0 + b3 * 2.0 + b4) * (h / 6.0);
            q = s.project(q);
            let n = normal(q);
            v = (v - n * v.dot(n)).normalized();
        }
        q
    };
    let mut last = run(8);
    let mut steps = 16;
    while steps <= 512 {
        let next = run(steps);
        if !next.is_finite() {
            return None;
        }
        if next.dist(last) < 1e-9 {
            return Some(next);
        }
        last = next;
        steps *= 2;
    }
    (run(1024).dist(last) < FIT / 3.0).then_some(last)
}

/// Where along an edge the paths off it start going through other cells of a free-form patch than those before them. What they
/// come to has a bend in its curvature there, which a curve fitted to it has to be told of.
fn cells_change(s: &Surface, edge: &Edge, out: &dyn Fn(f64) -> Vec3, d: f64) -> Vec<f64> {
    let Surface::Free { frame, patch } = s else { return Vec::new() };
    if patch.offset() != 0.0 {
        return Vec::new();
    }
    let through = |t: f64| patch_geodesic(frame, patch, edge.curve.eval(t), out(t), d).map(|x| x.1);
    let mut found = Vec::new();
    const LOOKS: usize = 64;
    let place = |i: usize| edge.t0 + (edge.t1 - edge.t0) * i as f64 / LOOKS as f64;
    let mut was = through(place(0));
    for i in 1..=LOOKS {
        let now = through(place(i));
        // More than one change in a stretch are found one after the other.
        let (mut from, mut start) = (place(i - 1), was.clone());
        for _ in 0..4 {
            if start == now {
                break;
            }
            let (mut lo, mut hi) = (from, place(i));
            let mut past = now.clone();
            for _ in 0..40 {
                let m = (lo + hi) / 2.0;
                let x = through(m);
                if x == start {
                    lo = m;
                } else {
                    (hi, past) = (m, x);
                }
            }
            found.push(hi);
            (from, start) = (hi, past);
        }
        was = now;
    }
    found
}

/// An edge moved `d` along a surface, square to itself.
struct Moved {
    wall: Surface,
    curve: (Curve, f64, f64),
    track: Vec<Vec3>,
}

/// `out` gives the way off the face at a point of the edge, which touches the surface and is square to the edge.
fn moved_edge(s: &Surface, edge: &Edge, out: &dyn Fn(f64) -> Vec3, d: f64) -> Result<Moved> {
    let lost = || refuse(format!("the sheet can't be followed {d} from the edge {}", at(edge.eval_mid())));
    let known: RefCell<HashMap<u64, Option<Vec3>>> = RefCell::new(HashMap::new());
    let go = |t: f64| -> Option<Vec3> { *known.borrow_mut().entry(t.to_bits()).or_insert_with(|| travel(s, edge.curve.eval(t), out(t), d)) };
    let n = 16;
    let track: Vec<Vec3> = (0..=n).map(|i| go(edge.t0 + (edge.t1 - edge.t0) * i as f64 / n as f64)).collect::<Option<_>>().ok_or_else(lost)?;
    let same = 1e-9 * (1.0 + d.abs() + edge.curve.eval(edge.t0).norm());
    let q = track[n / 2];
    match &edge.curve {
        Curve::Line { dir, .. } => {
            let line = Curve::Line { origin: q - *dir * ((edge.t0 + edge.t1) / 2.0), dir: *dir };
            let steady = s.normal(track[0]).dist(s.normal(track[n])) < 1e-9 && s.normal(track[0]).dist(s.normal(q)) < 1e-9;
            if steady && track.iter().enumerate().all(|(i, p)| line.eval(edge.t0 + (edge.t1 - edge.t0) * i as f64 / n as f64).dist(*p) <= same) {
                let wall = Surface::Plane(Frame::from_z(q, dir.cross(s.normal(q))));
                return Ok(Moved { wall, curve: (line, edge.t0, edge.t1), track });
            }
        }
        Curve::Circle { frame, .. } => {
            let l = frame.to_local(q);
            let around = |radius: f64| Curve::Circle { frame: Frame { origin: frame.origin + frame.z * l.z, ..*frame }, radius };
            // Its middle point went out or in along the same line from the axis, or else through it.
            let m = edge.eval_mid() - frame.origin;
            let radius = (frame.x * l.x + frame.y * l.y).dot(m.normalized());
            if track.iter().enumerate().all(|(i, p)| around(radius).eval(edge.t0 + (edge.t1 - edge.t0) * i as f64 / n as f64).dist(*p) <= same) {
                if !(radius > MIN_FEATURE) {
                    return Err(refuse(format!("a round edge {} would shrink away to nothing", at(edge.eval_mid()))));
                }
                let f = Frame { origin: frame.origin + frame.z * l.z, ..*frame };
                let wall = if s.normal(q).dot(frame.z).abs() > 0.8 { Surface::Cylinder { frame: f, radius } } else { Surface::Plane(f) };
                return Ok(Moved { wall, curve: (around(radius), edge.t0, edge.t1), track });
            }
        }
        _ => {}
    }
    // All of it moved the same way: it's the same curve, somewhere else.
    let shift = track[0] - edge.curve.eval(edge.t0);
    if track.iter().enumerate().all(|(i, p)| (edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * i as f64 / n as f64) + shift).dist(*p) <= same) && !matches!(edge.curve, Curve::Sampled(_)) {
        let curve = edge.curve.transformed(&Frame::translation(shift));
        if let Some((p, z)) = plane_of(&curve).filter(|w| track.iter().all(|p| s.normal(*p).cross(w.1).norm() > 0.05)) {
            return Ok(Moved { wall: Surface::Plane(Frame::from_z(p, z)), curve: (curve, edge.t0, edge.t1), track });
        }
    }
    let missed = RefCell::new(false);
    let at_t = |t: f64| go(t).unwrap_or_else(|| {
        *missed.borrow_mut() = true;
        q
    });
    let length: f64 = track.windows(2).map(|w| w[0].dist(w[1])).sum();
    let mut breaks = breaks_of(&edge.curve);
    breaks.extend(cells_change(s, edge, out, d));
    breaks.sort_by(f64::total_cmp);
    breaks.dedup_by(|a, b| (*a - *b).abs() <= 1e-5 * (edge.t1 - edge.t0));
    let patch = standing_along(edge, &at_t, &|p| s.normal(p), &breaks, 0.1 * length);
    if *missed.borrow() {
        return Err(lost());
    }
    let patch = patch.map_err(|why| refuse(format!("the edge {} moved by {d}: {why}", at(edge.eval_mid()))))?;
    let curve = patch.iso_curve(0.5, true)?;
    // Its weights are ones, give or take the rounding from working it out.
    let curve = Spline::new(curve.degree(), curve.knots().to_vec(), curve.points().to_vec(), vec![1.0; curve.points().len()])?;
    let (a, b) = curve.domain();
    Ok(Moved { wall: Surface::Free { frame: Frame::WORLD, patch }, curve: (Curve::Spline(Arc::new(curve)), a, b), track })
}

// ----- Free-form patches carried on -----

/// A patch's sides, for saying which to carry on: along `v = v0`, `u = u1`, `v = v1` and `u = u0`.
type Sides = [bool; 4];

/// A patch carried on past these sides, straight along its tangents across each, for at least `reach`.
fn longer_patch(p: &Patch, sides: Sides, reach: f64) -> Result<Patch> {
    let mut knots = (p.knots().0.to_vec(), p.knots().1.to_vec());
    let (mut nu, mut nv) = p.count();
    // Control points as points times weights, and weights, by u and then v.
    let mut h: Vec<(Vec3, f64)> = p.points().iter().zip(p.weights()).map(|(q, w)| (*q * *w, *w)).collect();
    for (side, on) in sides.iter().enumerate() {
        if !on {
            continue;
        }
        let along_v = side == 0 || side == 2;
        let at_end = side == 1 || side == 2;
        // The slowest the surface moves across this side says how far in its parameter to go.
        let ((u0, u1), (v0, v1)) = p.domain();
        let slowest = (0..=32)
            .map(|i| {
                let s = i as f64 / 32.0;
                let (_, du, dv) = if along_v { p.derivs(u0 + (u1 - u0) * s, if at_end { v1 } else { v0 }) } else { p.derivs(if at_end { u1 } else { u0 }, v0 + (v1 - v0) * s) };
                if along_v { dv.norm() } else { du.norm() }
            })
            .fold(f64::INFINITY, f64::min);
        if !(slowest > 1e-9) {
            return Err(refuse("a free-form face can't be carried on past a side where it comes to a point".into()));
        }
        let by = reach / slowest;
        let degree = if along_v { p.degree().1 } else { p.degree().0 };
        let k = if along_v { &mut knots.1 } else { &mut knots.0 };
        let (n, lines) = if along_v { (nv, nu) } else { (nu, nv) };
        let get = |line: usize, i: usize| if along_v { h[line * nv + i] } else { h[i * nv + line] };
        let mut grown: Vec<Vec<(Vec3, f64)>> = Vec::with_capacity(lines);
        for line in 0..lines {
            let mut row: Vec<(Vec3, f64)> = (0..n).map(|i| get(line, i)).collect();
            let (end, next, step) = if at_end { (row[n - 1], row[n - 2], k[n] - k[n - 1]) } else { (row[0], row[1], k[degree + 1] - k[degree]) };
            let slope = ((end.0 - next.0) * (degree as f64 / step), (end.1 - next.1) * (degree as f64 / step));
            let more: Vec<(Vec3, f64)> = (1..=degree).map(|i| {
                let x = by * i as f64 / degree as f64;
                (end.0 + slope.0 * x, end.1 + slope.1 * x)
            }).collect();
            if more.iter().any(|m| m.1 < 0.2 * end.1) {
                return Err(refuse("a free-form face with weights falling away toward a side can't be carried on that far past it".into()));
            }
            // Going on with one derivative, the joint takes a knot less than a corner, and has no control point of its own.
            if at_end {
                row.pop();
                row.extend(more);
            } else {
                row.remove(0);
                row.splice(0..0, more.into_iter().rev());
            }
            grown.push(row);
        }
        if at_end {
            let end = k[n];
            k.truncate(n);
            k.extend(vec![end; degree - 1]);
            k.extend(vec![end + by; degree + 1]);
        } else {
            let start = k[0];
            let mut list = vec![start - by; degree + 1];
            list.extend(vec![start; degree - 1]);
            list.extend_from_slice(&k[degree + 1..]);
            *k = list;
        }
        let m = grown[0].len();
        h = if along_v { grown.concat() } else { (0..m).flat_map(|i| grown.iter().map(move |r| r[i])).collect() };
        if along_v {
            nv = m;
        } else {
            nu = m;
        }
    }
    let made = Patch::new(p.degree(), knots, (nu, nv), h.iter().map(|x| x.0 / x.1).collect(), h.iter().map(|x| x.1).collect())?;
    if p.offset() != 0.0 { made.moved_by(p.offset()) } else { Ok(made) }
}

/// The sides of a patch that these points go past, or with `touching`, that all of them are on.
fn sides_past(frame: &Frame, patch: &Patch, points: &[Vec3], touching: bool) -> Sides {
    let ((u0, u1), (v0, v1)) = patch.domain();
    let mut count = [0usize; 4];
    for p in points {
        let foot = patch.foot(frame.to_local(*p));
        if touching || (foot.boundary && foot.at.dist(frame.to_local(*p)) > 5.0 * TOL) {
            let near = |x: f64, y: f64, size: f64| (x - y).abs() <= 1e-9 * size;
            for (k, on) in [near(foot.v, v0, v1 - v0), near(foot.u, u1, u1 - u0), near(foot.v, v1, v1 - v0), near(foot.u, u0, u1 - u0)].into_iter().enumerate() {
                count[k] += usize::from(on);
            }
        }
    }
    count.map(|c| if touching { c == points.len() } else { c > 0 })
}

/// A sheet's surfaces as they are, with each free-form patch carried on past sides of it, as they turn out to be needed.
pub(crate) struct Patches {
    /// Each different patch, with the faces on it and what's been asked for.
    list: Vec<(Frame, Arc<Patch>, Vec<usize>, Sides)>,
    reach: f64,
}

impl Patches {
    pub(crate) fn of(body: &Body, reach: f64) -> Patches {
        let mut list: Vec<(Frame, Arc<Patch>, Vec<usize>, Sides)> = Vec::new();
        for (f, face) in body.faces.iter().enumerate() {
            if let Surface::Free { frame, patch } = &face.surface {
                match list.iter_mut().find(|x| x.0 == *frame && x.1 == *patch) {
                    Some(x) => x.2.push(f),
                    None => list.push((*frame, patch.clone(), vec![f], [false; 4])),
                }
            }
        }
        Patches { list, reach }
    }

    /// Asks for whichever sides of a face's patch an edge lies along.
    pub(crate) fn past_edge(&mut self, f: usize, edge: &Edge) {
        for x in self.list.iter_mut().filter(|x| x.2.contains(&f)) {
            let found = sides_past(&x.0, &x.1, &samples(edge, 4), true);
            (0..4).for_each(|k| x.3[k] |= found[k]);
        }
    }

    pub(crate) fn surfaces(&self, body: &Body) -> Result<Vec<Surface>> {
        let mut out: Vec<Surface> = body.faces.iter().map(|f| f.surface.clone()).collect();
        for (frame, patch, faces, sides) in &self.list {
            if sides.iter().any(|s| *s) {
                let grown = Arc::new(longer_patch(patch, *sides, self.reach)?);
                for &f in faces {
                    out[f] = Surface::Free { frame: *frame, patch: grown.clone() };
                }
            }
        }
        Ok(out)
    }

    /// Whether a result keeps to its patches. If not, what it went past is asked for, for another try.
    pub(crate) fn enough(&mut self, body: &Body) -> bool {
        let mut fine = true;
        for (f, face) in body.faces.iter().enumerate() {
            let Surface::Free { frame, patch } = &face.surface else { continue };
            let points: Vec<Vec3> = face.loops.iter().flatten().flat_map(|c| (0..8).map(|i| body.coedge_point(*c, i as f64 / 8.0)).collect::<Vec<_>>()).collect();
            let past = sides_past(frame, patch, &points, false);
            if past.iter().any(|s| *s) {
                fine = false;
                // Faces have kept their order only if none merged, so it's by the patch that it's told: one with this frame.
                let _ = f;
                for x in self.list.iter_mut().filter(|x| x.0 == *frame) {
                    (0..4).for_each(|k| x.3[k] |= past[k]);
                }
            }
        }
        if !fine {
            self.reach *= 2.0;
        }
        fine
    }

    /// Asks for every side that can be, for when nothing said which was missing. False if that's been done.
    pub(crate) fn everything(&mut self) -> bool {
        let mut more = false;
        for x in &mut self.list {
            for (k, on) in x.3.iter_mut().enumerate() {
                let along_v = k == 0 || k == 2;
                if !*on && !x.1.closes_up(along_v) && longer_patch(&x.1, [k == 0, k == 1, k == 2, k == 3], self.reach).is_ok() {
                    *on = true;
                    more = true;
                }
            }
        }
        more
    }
}

/// Takes off what a carried-on patch has beyond where its faces go, so that a surface doesn't reach further than it needs to.
fn patches_cut_back(mut body: Body, was: &Body) -> Result<Body> {
    let mut done: Vec<(Surface, Surface)> = Vec::new();
    for f in 0..body.faces.len() {
        let surface = body.faces[f].surface.clone();
        let Surface::Free { frame, patch } = &surface else { continue };
        if was.faces.iter().any(|g| g.surface == surface) {
            continue;
        }
        let cut = match done.iter().find(|d| d.0 == surface) {
            Some(d) => d.1.clone(),
            None => {
                let ((u0, u1), (v0, v1)) = patch.domain();
                let (mut lo, mut hi) = ((u1, v1), (u0, v0));
                let mut note = |u: f64, v: f64| {
                    lo = (lo.0.min(u), lo.1.min(v));
                    hi = (hi.0.max(u), hi.1.max(v));
                };
                for face in body.faces.iter().filter(|g| g.surface == surface) {
                    for c in face.loops.iter().flatten() {
                        for i in 0..32 {
                            let foot = patch.foot(frame.to_local(body.coedge_point(*c, i as f64 / 32.0)));
                            note(foot.u, foot.v);
                        }
                    }
                }
                // Never less than there was, and with a little room past a fitted edge between the points looked at.
                for g in &was.faces {
                    if let Surface::Free { frame: old, patch: before } = &g.surface {
                        let ((a, b), (c, d)) = before.domain();
                        if old == frame && a >= u0 && b <= u1 && c >= v0 && d <= v1 && before.eval(a, c).dist(patch.eval(a, c)) < TOL && before.eval(b, d).dist(patch.eval(b, d)) < TOL {
                            note(a, c);
                            note(b, d);
                        }
                    }
                }
                let room = (0.02 * (hi.0 - lo.0), 0.02 * (hi.1 - lo.1));
                let cut = patch.restricted(((lo.0 - room.0).max(u0), (hi.0 + room.0).min(u1)), ((lo.1 - room.1).max(v0), (hi.1 + room.1).min(v1)))?;
                let cut = Surface::Free { frame: *frame, patch: Arc::new(cut) };
                done.push((surface.clone(), cut.clone()));
                cut
            }
        };
        let loops = body.faces[f].loops.clone();
        body.faces[f].chart = body.fit_face_chart(&cut, body.faces[f].flipped, &loops);
        body.faces[f].surface = cut;
    }
    Ok(body)
}

// ----- Moving a boundary -----

/// Moves boundary edges of a sheet by `distance` along its surface: out, which extends it, or in, if that's negative. The
/// edges next to them carry on as what they are, or are cut short. A sheet that would run into itself is refused.
pub fn extend_sheet(sheet: &Body, edges: &[usize], distance: f64) -> Result<Body> {
    extended(sheet, edges, distance).map(|(body, _)| body)
}

/// How many times an edge can be taken a part of the way.
const MOST_STEPS: usize = 12;

/// The same, with a surface through each of the edges that moved, where it's gone, square to the sheet.
fn extended(sheet: &Body, edges: &[usize], distance: f64) -> Result<(Body, Vec<Surface>)> {
    let mut list = checked(sheet, edges, distance)?;
    // On a surface that comes round on itself, an edge could go past where it started without anything showing it. So it goes a
    // quarter of a turn at a time, and each of those is checked for running into the sheet.
    let mut turn = 0.0f64;
    if distance > 0.0 {
        let uses = sheet.edge_uses();
        for &e in &list {
            let s = &sheet.faces[uses[e][0].0].surface;
            if matches!(s, Surface::Plane(_) | Surface::Extruded { .. } | Surface::Free { .. }) {
                continue;
            }
            let (p, way) = (sheet.edges[e].eval_mid(), way_out(sheet, &uses, e, 0.5));
            let mut last = s.normal(p);
            let mut sum = 0.0;
            for i in 1..=256 {
                let Some(q) = travel(s, p, way, distance * i as f64 / 256.0) else { break };
                let n = s.normal(q);
                sum += n.dot(last).clamp(-1.0, 1.0).acos();
                last = n;
            }
            turn = turn.max(sum);
        }
    }
    let steps = (turn / std::f64::consts::FRAC_PI_2 - 1e-9).ceil().max(1.0) as usize;
    if steps > MOST_STEPS {
        return Err(refuse("the sheet would go round its own surface more than once".into()));
    }
    let mut now = sheet.clone();
    let mut walls = Vec::new();
    for k in 0..steps {
        walls.clear();
        let next = moved_out(&now, &list, distance / steps as f64, 0, &mut walls)?;
        contains(if distance > 0.0 { &next } else { &now }, if distance > 0.0 { &now } else { &next })?;
        if k + 1 < steps {
            let index = Index::new(&now);
            list = next
                .boundary_edges()
                .into_iter()
                .filter(|e| {
                    let points = samples(&next.edges[*e], 4);
                    walls.iter().any(|w| points.iter().all(|p| w.sdf(*p).abs() <= 1e-6)) && !on_sheet(&index, &now, points[2])
                })
                .collect();
            if list.is_empty() {
                return Err(refuse("the edge that moved can't be found again part of the way".into()));
            }
        }
        now = next;
    }
    Ok((now, walls))
}

fn on_sheet(index: &Index, sheet: &Body, p: Vec3) -> bool {
    (0..sheet.faces.len()).any(|f| index.locate_on_face(f, p, 1e-6) != FaceLoc::Outside)
}

/// Whether all of one sheet is still on another that it grew into or was cut from, going by points of its edges and faces.
fn contains(big: &Body, small: &Body) -> Result<()> {
    let index = Index::new(big);
    let own = Index::new(small);
    let mut points: Vec<Vec3> = small.edges.iter().flat_map(|e| samples(e, 4)).collect();
    const GRID: usize = 6;
    for (f, face) in small.faces.iter().enumerate() {
        let (lo, hi) = small.face_chart_bounds(f);
        for k in 0..GRID * GRID {
            let uv = v2(lo.x + (hi.x - lo.x) * ((k % GRID) as f64 + 0.5) / GRID as f64, lo.y + (hi.y - lo.y) * ((k / GRID) as f64 + 0.5) / GRID as f64);
            let p = face.surface.from_chart(&face.chart, uv);
            if own.locate_on_face(f, p, 1e-6) == FaceLoc::Inside {
                points.push(p);
            }
        }
    }
    match points.iter().find(|p| !on_sheet(&index, big, **p)) {
        Some(p) => Err(refuse(format!("it would leave a gap or an overlap {}, so it's too far for the sheet's shape", at(*p)))),
        None => Ok(()),
    }
}

/// The way off a sheet at one of its boundary edges, `s` of the way along it: along the surface, and square to the edge.
fn way_out(sheet: &Body, uses: &Uses, e: usize, s: f64) -> Vec3 {
    let (f, _, _, reversed) = uses[e][0];
    let (face, edge) = (&sheet.faces[f], &sheet.edges[e]);
    let t = edge.t0 + (edge.t1 - edge.t0) * s;
    let sign = if face.flipped != reversed { -1.0 } else { 1.0 };
    (edge.curve.derivative(t).cross(face.surface.normal(edge.curve.eval(t))) * sign).normalized()
}

/// The edges asked for, once each, if they and the distance make sense.
fn checked(sheet: &Body, edges: &[usize], distance: f64) -> Result<Vec<usize>> {
    if !sheet.sheet {
        return Err(Error::InvalidInput("extending takes a sheet, and this is a solid, which has no boundary to extend".into()));
    }
    if !(distance.is_finite() && distance.abs() >= MIN_FEATURE && distance.abs() <= MAX_COORD) {
        return Err(refuse(format!("a distance of {distance} isn't a sensible one")));
    }
    if edges.is_empty() {
        return Err(refuse("it takes at least one edge".into()));
    }
    let uses = sheet.edge_uses();
    for &e in edges {
        match uses.get(e).map(Vec::len) {
            None => return Err(refuse(format!("there is no edge {e}"))),
            Some(1) => {}
            Some(_) => return Err(refuse(format!("the edge {} is between two faces, and only an edge of the boundary can move", at(sheet.edges[e].eval_mid())))),
        }
    }
    let mut list = edges.to_vec();
    list.sort_unstable();
    list.dedup();
    Ok(list)
}

/// The boundary edges of a piece of a sheet that are along these edges of the whole, each being part of one of them, or parts
/// of several joined up.
fn same_edges(whole: &Body, edges: &[usize], piece: &Body) -> Vec<usize> {
    let on_one = |p: Vec3| edges.iter().map(|e| &whole.edges[*e]).any(|o| o.curve.closest(p, o.t0, o.t1).1 <= 1e-6);
    piece.boundary_edges().into_iter().filter(|e| samples(&piece.edges[*e], 7).into_iter().all(on_one)).collect()
}

/// A sheet cut in two across a face, for when the face would come to more than half way round its surface, which is as far as
/// one can go: each side then goes on from there on its own. The cuts to try, in turn. Each is along a plane that the edges at
/// it carry on along, so the two sides still meet once they've moved. `tube` says it's round a torus's tube that it's too much.
pub(crate) fn cut_across(sheet: &Body, wide: usize, tube: bool) -> Vec<Result<(Body, Body)>> {
    let face = &sheet.faces[wide];
    let frame = *face.surface.frame();
    let middle = {
        let mut sum = Vec3::ZERO;
        for c in face.loops.iter().flatten() {
            for i in 0..8 {
                sum += (sheet.coedge_point(*c, i as f64 / 8.0) - frame.origin).normalized();
            }
        }
        sum
    };
    let flat = middle - frame.z * middle.dot(frame.z);
    let mut planes = Vec::new();
    match face.surface {
        Surface::Sphere { .. } => {
            // Across the way it reaches furthest.
            let m = middle.normalized();
            let (x, y) = (m.any_perpendicular(), m.cross(m.any_perpendicular()));
            let reach = |n: Vec3| face.loops.iter().flatten().flat_map(|c| (0..8).map(|i| sheet.coedge_point(*c, i as f64 / 8.0)).collect::<Vec<_>>()).map(|p| (p - frame.origin).dot(n).powi(2)).sum::<f64>();
            let best = (0..12).map(|k| k as f64 * std::f64::consts::PI / 12.0).map(|a| x * a.cos() + y * a.sin()).max_by(|a, b| reach(*a).total_cmp(&reach(*b))).unwrap_or(x);
            planes.extend([(frame.origin, best), (frame.origin, m.cross(best))]);
        }
        _ => {
            if let (Surface::Torus { major, minor, .. }, true) = (&face.surface, tube) {
                // Along parallels, away from the top and bottom, which a plane only touches.
                let around: Vec<f64> = face
                    .loops
                    .iter()
                    .flatten()
                    .flat_map(|c| (0..8).map(|i| frame.to_local(sheet.coedge_point(*c, i as f64 / 8.0))).collect::<Vec<_>>())
                    .map(|l| l.z.atan2(l.x.hypotenuse(l.y) - major))
                    .collect();
                let mean = around.iter().fold(v2(0.0, 0.0), |s, a| s + v2(a.cos(), a.sin()));
                let mean = mean.y.atan2(mean.x);
                let off: Vec<f64> = around.iter().map(|a| wrap_pi(a - mean)).collect();
                let (lo, hi) = (off.iter().copied().fold(0.0, f64::min), off.iter().copied().fold(0.0, f64::max));
                for share in [0.5, 0.35, 0.65] {
                    let v = mean + lo + (hi - lo) * share;
                    if v.cos().abs() > 0.05 {
                        planes.push((frame.origin + frame.z * (minor * v.sin()), frame.z));
                    }
                }
            } else if flat.norm() > 1e-9 {
                planes.push((frame.origin, frame.z.cross(flat).normalized()));
            }
        }
    }
    planes
        .into_iter()
        .filter_map(|(origin, normal)| {
            let half = |k| trim_sheet_by_plane(sheet, origin, normal, k);
            match (half(Keep::Outside), half(Keep::Inside)) {
                (Ok(a), Ok(b)) if !a.faces.is_empty() && !b.faces.is_empty() => Some(Ok((a, b))),
                (Err(why), _) | (_, Err(why)) => Some(Err(why)),
                _ => None,
            }
        })
        .collect()
}

/// `walls` gets a surface through each edge where it's gone, square to the sheet.
fn moved_out(sheet: &Body, edges: &[usize], d: f64, depth: usize, walls: &mut Vec<Surface>) -> Result<Body> {
    let wide = match moved_once(sheet, edges, d, walls) {
        Ok(done) => {
            // An outline on a sphere says where a face stops, but not which side of it the face is on.
            let round = sheet.faces.iter().position(|f| matches!(f.surface, Surface::Sphere { .. }));
            match round {
                Some(f) if d > 0.0 && contains(&done, sheet).is_err() => (f, false),
                _ => return Ok(done),
            }
        }
        Err(Stuck::Why(why)) => return Err(why),
        Err(Stuck::Wide(f, tube)) => (f, tube),
    };
    if depth >= 4 {
        return Err(refuse("a face would go too far round its own surface".into()));
    }
    let mut last = refuse("a face would go too far round its own surface".into());
    for halves in cut_across(sheet, wide.0, wide.1) {
        let (a, b) = match halves {
            Ok(both) => both,
            Err(why) => {
                last = why;
                continue;
            }
        };
        let mut moves = 0;
        let mut go = |half: Body| -> Result<Body> {
            let own = same_edges(sheet, edges, &half);
            moves += own.len();
            if own.is_empty() { Ok(half) } else { moved_out(&half, &own, d, depth + 1, walls) }
        };
        match (go(a), go(b)) {
            (Ok(_), Ok(_)) if moves == 0 => last = refuse("the edges to move can't be found again once the sheet is cut across".into()),
            (Ok(a), Ok(b)) => {
                let whole = sew(&[&a, &b], 1e-6)?;
                if !whole.sheet {
                    return Err(refuse("the sheet would close up on itself".into()));
                }
                finished(&whole, sheet).map_err(refuse)?;
                return Ok(whole);
            }
            (Err(why), _) | (_, Err(why)) => last = why,
        }
    }
    Err(last)
}

/// The paths of a sheet's edges as they are, with walls on those that touch `vertices`.
pub(crate) fn still_paths(body: &Body, uses: &Uses, surfaces: &[Surface], vertices: &dyn Fn(usize) -> bool) -> Result<Vec<Path>> {
    let size = body.rough_size();
    let mut paths = Vec::with_capacity(body.edges.len());
    for (e, edge) in body.edges.iter().enumerate() {
        let near = vertices(edge.v0) || vertices(edge.v1);
        let wall = if near && (uses[e].len() == 1 || (uses[e].len() == 2 && meets_smoothly(body, uses, e)?)) { Some(natural_wall(&surfaces[uses[e][0].0], edge, size)?) } else { None };
        paths.push(Path { wall, curve: Some((edge.curve.clone(), edge.t0, edge.t1)), track: samples(edge, 16), still: true });
    }
    Ok(paths)
}

fn moved_once(sheet: &Body, edges: &[usize], d: f64, walls: &mut Vec<Surface>) -> std::result::Result<Body, Stuck> {
    let uses = sheet.edge_uses();
    let mut patches = Patches::of(sheet, 1.5 * d.abs() + 1e-3);
    if d > 0.0 {
        for &e in edges {
            patches.past_edge(uses[e][0].0, &sheet.edges[e]);
        }
    }
    let mut last: Option<Stuck> = None;
    for _ in 0..4 {
        let surfaces = match patches.surfaces(sheet) {
            Ok(s) => s,
            // What it was asked for can't be, so whatever stopped it before is why.
            Err(why) => return Err(last.unwrap_or(Stuck::Why(why))),
        };
        match moved_on(sheet, &uses, edges, d, &surfaces, walls) {
            Ok(done) => {
                if patches.enough(&done) {
                    let done = patches_cut_back(done, sheet)?;
                    finished(&done, sheet).map_err(refuse)?;
                    return Ok(done);
                }
                last = Some(Stuck::Why(refuse("a free-form face would have to be carried on further than it can be".into())));
            }
            Err(wide @ Stuck::Wide(..)) => return Err(wide),
            Err(why) => {
                if !patches.everything() {
                    return Err(why);
                }
                last = Some(why);
            }
        }
    }
    Err(last.unwrap_or_else(|| Stuck::Why(refuse("a free-form face would have to be carried on further than it can be".into()))))
}

fn moved_on(sheet: &Body, uses: &Uses, edges: &[usize], d: f64, surfaces: &[Surface], walls: &mut Vec<Surface>) -> std::result::Result<Body, Stuck> {
    let touched: Vec<usize> = edges.iter().flat_map(|e| [sheet.edges[*e].v0, sheet.edges[*e].v1]).collect();
    let mut paths = still_paths(sheet, uses, surfaces, &|v| touched.contains(&v))?;
    let mut shifts: HashMap<usize, Vec<Vec3>> = HashMap::new();
    for &e in edges {
        let (f, _, _, reversed) = uses[e][0];
        let edge = &sheet.edges[e];
        let sign = if sheet.faces[f].flipped != reversed { -1.0 } else { 1.0 };
        // Off the face, to the right of the way its loop runs.
        let out = |t: f64| (edge.curve.derivative(t).cross(surfaces[f].normal(edge.curve.eval(t))) * sign).normalized();
        let moved = moved_edge(&surfaces[f], edge, &out, d)?;
        shifts.entry(edge.v0).or_default().push(moved.track[0] - sheet.vertices[edge.v0]);
        shifts.entry(edge.v1).or_default().push(moved.track[moved.track.len() - 1] - sheet.vertices[edge.v1]);
        walls.push(moved.wall.clone());
        paths[e] = Path { wall: Some(moved.wall), curve: Some(moved.curve), track: moved.track, still: false };
    }
    let mut starts = sheet.vertices.clone();
    for (v, list) in &shifts {
        starts[*v] += match list.as_slice() {
            [one] => *one,
            [a, b] => {
                // As far as each of them, the ways they go.
                let (x, y) = (a.normalized(), b.normalized());
                let c = x.dot(y);
                if c.abs() > 0.98 {
                    (*a + *b) * 0.5
                } else {
                    let k = 1.0 - c * c;
                    x * ((a.norm() - c * b.norm()) / k) + y * ((b.norm() - c * a.norm()) / k)
                }
            }
            _ => Vec3::ZERO,
        };
    }
    Move { body: sheet, surfaces: surfaces.to_vec(), moved: vec![false; sheet.faces.len()], paths, starts, what: WHAT }.rebuilt()
}

// ----- Up to something -----

/// Extends boundary edges of a sheet until they meet `target`, a solid or another sheet, and stops them there. All of each
/// edge has to reach it: one that would run past beside the target is refused.
pub fn extend_sheet_to(sheet: &Body, edges: &[usize], target: &Body) -> Result<Body> {
    extend_up_to(sheet, edges, target).map(|(body, _)| body)
}

/// The same, with how far the edges had to go to be sure of passing it.
pub(crate) fn extend_up_to(sheet: &Body, edges: &[usize], target: &Body) -> Result<(Body, f64)> {
    if target.faces.is_empty() {
        return Err(refuse("there's nothing to extend up to".into()));
    }
    if edges.iter().any(|e| *e >= sheet.edges.len()) {
        return Err(refuse("one of the edges isn't there".into()));
    }
    let points: Vec<Vec3> = edges.iter().flat_map(|e| samples(&sheet.edges[*e], 8)).collect();
    let mut whole = sheet.aabb();
    whole.union(&target.aabb());
    let most = 2.0 * whole.diagonal();
    let nearest = points.iter().map(|p| target.faces.iter().map(|f| f.surface.sdf(*p).abs()).fold(f64::INFINITY, f64::min)).fold(0.0, f64::max);
    let mut d = (1.25 * nearest).max(1e-3 * most);
    // The first failure says the most, if none of them come to anything: further out there's more to go wrong.
    let mut first = None;
    loop {
        match extended_and_cut(sheet, edges, target, d) {
            Ok(done) => return Ok((done, d)),
            Err(why) => first = first.or(Some(why)),
        }
        if d >= most {
            return Err(first.unwrap_or_else(|| refuse("the sheet doesn't come to it, however far it's extended".into())));
        }
        d = (d * 1.6).min(most);
    }
}

fn extended_and_cut(sheet: &Body, edges: &[usize], target: &Body, d: f64) -> Result<Body> {
    let (long, walls) = extended(sheet, edges, d)?;
    // What has to be left is what was there. What mustn't be is any of the far edge.
    let (front, back) = if target.sheet { split_sheet_by_sheet(&long, target)? } else { (trim_sheet(&long, target, Keep::Outside)?, trim_sheet(&long, target, Keep::Inside)?) };
    let own: Vec<Vec3> = sheet.edges.iter().map(Edge::eval_mid).collect();
    let mut kept: Vec<Body> = Vec::new();
    for piece in front.solids().into_iter().chain(back.solids()).filter(|p| !p.faces.is_empty()) {
        let index = Index::new(&piece);
        if own.iter().any(|p| (0..piece.faces.len()).any(|f| index.locate_on_face(f, *p, 1e-6) != FaceLoc::Outside)) {
            kept.push(piece);
        }
    }
    let list: Vec<&Body> = kept.iter().collect();
    let mut out = Body::side_by_side(&list);
    out.sheet = true;
    let far = |p: Vec3| walls.iter().any(|w| w.sdf(p).abs() <= 1e-6);
    if out.faces.is_empty() || out.boundary_edges().iter().any(|e| samples(&out.edges[*e], 4).iter().all(|p| far(*p))) {
        return Err(refuse(format!("extended by {d:.4}, some of it would still be going past what it's extended up to")));
    }
    // All of the sheet as it was has to be there still, or it was past the target already.
    let index = Index::new(&out);
    if own.iter().any(|p| !(0..out.faces.len()).any(|f| index.locate_on_face(f, *p, 1e-6) != FaceLoc::Outside)) {
        return Err(refuse("the sheet already crosses what it's extended up to: trim it there".into()));
    }
    finished(&out, sheet).map_err(refuse)?;
    Ok(out)
}

/// Cuts a sheet in two along another that may stop short of cutting right across it: the cutter is carried on past its
/// boundary, by more and more until it does, and the pieces in front of it and behind it are given back. Edges of the cutter
/// that end on the sheet go first, and all of its boundary if that isn't enough.
pub fn split_sheet_extending(sheet: &Body, cutter: &Body) -> Result<(Body, Body)> {
    if !cutter.sheet {
        return Err(Error::InvalidInput("only a sheet can be extended to cut with, and this is a solid".into()));
    }
    let through = |c: &Body| -> Result<Option<(Body, Body)>> { split_sheet_by_sheet(sheet, c).map(|(a, b)| (!a.faces.is_empty() && !b.faces.is_empty()).then_some((a, b))) };
    let mut first = match through(cutter) {
        Ok(Some(done)) => return Ok(done),
        Ok(None) => None,
        Err(why) => Some(why),
    };
    // Which of its edges cross the sheet's faces.
    let index = Index::new(sheet);
    let all = cutter.boundary_edges();
    let crossing: Vec<usize> = all
        .iter()
        .copied()
        .filter(|&e| {
            let edge = &cutter.edges[e];
            sheet.faces.iter().enumerate().any(|(f, face)| match curve_surface_contact(&edge.curve, edge.t0, edge.t1, &face.surface, TOL) {
                Contact::Roots(list) => list.iter().any(|t| index.locate_on_face(f, edge.curve.eval(*t), 4.0 * TOL) != FaceLoc::Outside),
                Contact::OnSurface => index.locate_on_face(f, edge.eval_mid(), 4.0 * TOL) != FaceLoc::Outside,
            })
        })
        .collect();
    let mut whole = sheet.aabb();
    whole.union(&cutter.aabb());
    let most = 2.0 * whole.diagonal();
    let mut d = 0.02 * most;
    loop {
        for list in [&crossing, &all] {
            if list.is_empty() {
                continue;
            }
            match extend_sheet(cutter, list, d).and_then(|long| through(&long)) {
                Ok(Some(done)) => return Ok(done),
                Ok(None) => {}
                Err(why) => first = first.or(Some(why)),
            }
        }
        if d >= most {
            let why = first.map_or("it doesn't meet it".into(), |w| w.to_string());
            return Err(Error::InvalidInput(format!("the cutting sheet doesn't cut right across, however far it's extended: {why}")));
        }
        d = (d * 1.8).min(most);
    }
}
