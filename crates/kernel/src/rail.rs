//! The moved edge between two faces that come near tangent somewhere along it, as a loft's side edges do that go from a
//! rectangle's corners to a circle.
//!
//! Where two surfaces cross at a small angle, a point on both is settled across the edge only to its error over that angle,
//! and where they're tangent, not at all. Following such an edge by moving points onto both surfaces throws them about, far
//! enough for its derivative to be useless. But where a face moves by a distance, the new edge has a place of its own. Off a
//! point of the old edge, with the faces' normals `m` and `n` there, it's at the one point as far along both normals as the
//! faces move, `(m + n) d / (1 + m . n)`, which is as well settled where they're tangent as where they're square. That's
//! exact where the faces part, as past its side a patch carries on along its tangent plane. Where they pass through each
//! other instead, it's off by about the square of the angle, and gets moved onto both. That's by least squares with a little
//! damping, so that the faces' shared normal counts in full, and the way across, the less the nearer they are to tangent.
//!
//! Past an end of the old edge where the faces are near tangent, the new one goes on along the side of its patch, if there's
//! more of it, and past the patch's own end, straight and square to that end, with a corner in it there, as the surfaces do.
//! Where two patches come to one smooth end curve, that line is all their extensions share, whichever way the edge itself
//! was leaning.

use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::math::*;
use crate::patch::Patch;
use crate::rolling::FIT;
use crate::spline::Spline;
use crate::surface::Surface;
use crate::topo::Edge;
use std::sync::Arc;

/// The sine of the angle two faces meet at, below which somewhere along an edge its new curve comes from here.
const NEARLY_TANGENT: f64 = 0.05;
/// The same, below which at an end of the edge its corner goes by the edge, in place of by all the surfaces at it.
const TANGENT_END: f64 = 0.02;
/// Damping of the step onto both surfaces, as a share of the squared sine of the angle, at which half of it is taken.
const DAMPING: f64 = 1e-7;
/// How far the fitted curve may stray along the faces, where they're so near tangent that it's on both all the same.
const STRAY: f64 = 1e-5;

/// Whether an edge's faces come near tangent somewhere along it, and whether they're within `tangent` of it all along.
pub(crate) fn near_tangent(edge: &Edge, s: &Surface, t: &Surface, tangent: f64) -> (bool, bool) {
    const SAMPLES: usize = 16;
    let (mut near, mut all) = (false, true);
    for k in 0..=SAMPLES {
        let p = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / SAMPLES as f64);
        let (m, n) = (s.normal(p), t.normal(p));
        let sine = m.cross(n).norm();
        near |= sine < NEARLY_TANGENT && m.dot(n).abs() > 0.5;
        all &= sine < tangent;
    }
    (near, all)
}

/// How far off a surface a point close to it is, by its height over the tangent plane at the nearest point. Within the
/// tolerance past a side of a patch, a point counts as on the patch, and its distance there is how far along it's past it.
fn height(s: &Surface, p: Vec3) -> f64 {
    match s {
        Surface::Free { frame, patch } => {
            let l = frame.to_local(p);
            let foot = patch.foot(l);
            (l - foot.at).dot(foot.normal)
        }
        _ => s.sdf(p),
    }
}

/// An edge between two faces that both move by one distance along their outward normals.
pub(crate) struct Rail<'a> {
    edge: &'a Edge,
    /// The faces' surfaces before, whether they're turned over, and the surfaces after.
    old: [(&'a Surface, bool); 2],
    new: [&'a Surface; 2],
    distance: f64,
    /// How the new edge goes on past each end of the old one.
    past: [Past<'a>; 2],
}

/// How an edge goes on past an end of itself.
enum Past<'a> {
    /// Straight, by this much per unit of the edge's parameter.
    Straight(Vec3),
    /// Along a side of a patch, from `from` to its end at `to`, by `rate` per unit of the edge's parameter, and then
    /// straight, by `beyond`. The side is where `u` is `side`, or `v` is, if not `along_v`.
    Side { frame: &'a Frame, patch: &'a Patch, along_v: bool, side: f64, from: f64, to: f64, rate: f64, beyond: Vec3 },
}

impl Past<'_> {
    /// How far past the end, in the edge's parameter, the patch ends, if there's more of it.
    fn bend(&self) -> Option<f64> {
        match self {
            Past::Side { from, to, rate, .. } if from != to => Some((to - from) / rate),
            _ => None,
        }
    }
}

/// The side of a surface's patch that an edge runs along to its end at `p`, going `along` per unit of its parameter, with
/// `outward` 1 at the end of its range and -1 at the start.
fn side_past(s: &Surface, p: Vec3, along: Vec3, outward: f64) -> Option<Past<'_>> {
    let Surface::Free { frame, patch } = s else { return None };
    let foot = patch.foot(frame.to_local(p));
    let ((u0, u1), (v0, v1)) = patch.domain();
    let local = v3(along.dot(frame.x), along.dot(frame.y), along.dot(frame.z));
    let mut best: Option<(f64, bool, f64, f64)> = None;
    for (along_v, side) in [(true, u0), (true, u1), (false, v0), (false, v1)] {
        let (u, v) = if along_v { (side, foot.v) } else { (foot.u, side) };
        let (q, du, dv) = patch.derivs(u, v);
        let way = if along_v { dv } else { du };
        let off = q.dist(frame.to_local(p));
        if !(way.normalized().dot(local.normalized()).abs() > 0.9) || off > 0.05 * (1.0 + patch.offset().abs()) || best.is_some_and(|b| b.0 <= off) {
            continue;
        }
        best = Some((off, along_v, side, local.dot(way) / way.dot(way)));
    }
    let (_, along_v, side, rate) = best?;
    let (from, (lo, hi)) = if along_v { (foot.v, (v0, v1)) } else { (foot.u, (u0, u1)) };
    let to = if rate * outward > 0.0 { hi } else { lo };
    let from = if (to - from).abs() < 1e-9 * (hi - lo) { to } else { from };
    let (u, v) = if along_v { (side, to) } else { (to, side) };
    let (across_u, across_v) = patch.ways_out(u, v);
    let square = if along_v { across_v } else { across_u };
    if !(square.norm() > 0.1 * local.norm() / rate.abs()) {
        return None;
    }
    let beyond = square * rate;
    Some(Past::Side { frame, patch, along_v, side, from, to, rate, beyond: frame.x * beyond.x + frame.y * beyond.y + frame.z * beyond.z })
}

impl<'a> Rail<'a> {
    pub fn new(edge: &'a Edge, old: [(&'a Surface, bool); 2], new: [&'a Surface; 2], distance: f64) -> Rail<'a> {
        let mut rail = Rail { edge, old, new, distance, past: [edge.t0, edge.t1].map(|t| Past::Straight(edge.curve.derivative(t))) };
        for (k, t) in [edge.t0, edge.t1].into_iter().enumerate() {
            if !rail.tangent_at(t) {
                continue;
            }
            let (p, along) = (edge.curve.eval(t), edge.curve.derivative(t));
            let outward = if k == 0 { -1.0 } else { 1.0 };
            if let Some(past) = old.into_iter().find_map(|(s, _)| side_past(s, p, along, outward)) {
                rail.past[k] = past;
            }
        }
        rail
    }

    fn normals(&self, p: Vec3) -> (Vec3, Vec3) {
        let at = |k: usize| self.old[k].0.normal(p) * if self.old[k].1 { -1.0 } else { 1.0 };
        (at(0), at(1))
    }

    /// Whether the faces are so near tangent at one end of the edge that its corner goes by the edge.
    pub fn tangent_at(&self, t: f64) -> bool {
        let (m, n) = self.normals(self.edge.curve.eval(t));
        m.cross(n).norm() < TANGENT_END
    }

    /// The old edge's point at `t`, or where it would go on to past its end as far as its faces do, and how much further on
    /// from there it is straight.
    fn before(&self, t: f64) -> (Vec3, Vec3) {
        let e = self.edge;
        let on = t.clamp(e.t0, e.t1);
        if t == on {
            return (e.curve.eval(t), Vec3::ZERO);
        }
        let over = t - on;
        match &self.past[usize::from(t > on)] {
            Past::Straight(way) => (e.curve.eval(on), *way * over),
            Past::Side { frame, patch, along_v, side, from, to, rate, beyond } => {
                let bend = (to - from) / rate;
                let rest = if over.abs() > bend.abs() { over - bend } else { 0.0 };
                if from == to {
                    return (e.curve.eval(on), *beyond * rest);
                }
                let w = if rest != 0.0 { *to } else { from + rate * over };
                (frame.to_world(if *along_v { patch.eval(*side, w) } else { patch.eval(w, *side) }), *beyond * rest)
            }
        }
    }

    /// Where the old edge's point at `t` goes.
    pub fn at(&self, t: f64) -> Result<Vec3> {
        let (p, on) = self.before(t);
        let (m, n) = self.normals(p);
        let together = 1.0 + m.dot(n);
        if together < 0.1 {
            return Err(Error::InvalidInput("two faces fold back on each other along an edge, which can't be moved".to_string()));
        }
        let mut q = p + (m + n) * (self.distance / together) + on;
        let (a, b) = (self.new[0], self.new[1]);
        for _ in 0..8 {
            let (da, db) = (height(a, q), height(b, q));
            if da.abs().max(db.abs()) < 1e-13 {
                break;
            }
            let (na, nb) = (a.normal(q), b.normal(q));
            let g = na.dot(nb);
            let own = 1.0 + DAMPING;
            let det = own * own - g * g;
            q -= na * ((da * own - db * g) / det) + nb * ((db * own - da * g) / det);
        }
        if height(a, q).abs().max(height(b, q).abs()) > 0.1 * TOL {
            return Err(Error::InvalidInput(format!("an edge can't be followed onto the new surfaces near ({:.3}, {:.3}, {:.3}): they may have stopped meeting there", p.x, p.y, p.z)));
        }
        Ok(q)
    }

    /// How far along, in the old edge's parameter, the new one is at zero of `f`, from `t`.
    fn solve(&self, mut t: f64, f: &dyn Fn(Vec3) -> f64) -> Result<f64> {
        let span = self.edge.t1 - self.edge.t0;
        let h = 1e-5 * span;
        let mut value = f(self.at(t)?);
        for _ in 0..60 {
            let slope = (f(self.at(t + h)?) - f(self.at(t - h)?)) / (2.0 * h);
            if slope == 0.0 || !slope.is_finite() {
                break;
            }
            let step = (-value / slope).clamp(-0.25 * span, 0.25 * span);
            t += step;
            value = f(self.at(t)?);
            if step.abs() <= 1e-13 * span {
                break;
            }
        }
        Ok(t)
    }

    /// The corner the new edge comes to from its end at `t`, where it meets one of the other surfaces there, all of which it
    /// has to be on.
    pub fn corner(&self, t: f64, others: &[Surface]) -> Option<Vec3> {
        let along = self.edge.curve.derivative(t).normalized();
        let start = self.at(t).ok()?;
        let s = others.iter().max_by(|x, y| x.normal(start).dot(along).abs().total_cmp(&y.normal(start).dot(along).abs()))?;
        let q = self.at(self.solve(t, &|p| s.sdf(p)).ok()?).ok()?;
        others.iter().all(|s| s.sdf(q).abs() < 0.1 * TOL).then_some(q)
    }

    /// The new edge between corners `a` and `b`, as a spline within `FIT` of both new surfaces.
    pub fn curve(&self, a: Vec3, b: Vec3) -> Result<(Curve, f64, f64)> {
        let e = self.edge;
        let refuse = |why: String| Error::InvalidInput(format!("where two faces come near tangent, the edge between them can't be moved: {why}"));
        let place = |corner: Vec3, t: f64| -> Result<f64> {
            let along = e.curve.derivative(t).normalized();
            let found = self.solve(t, &|p| (p - corner).dot(along))?;
            let off = self.at(found)?.dist(corner);
            if !(off <= STRAY) {
                return Err(refuse(format!("it misses its new corner by {off:.1e}")));
            }
            Ok(found)
        };
        let (start, end) = (place(a, e.t0)?, place(b, e.t1)?);
        if !(end > start) {
            return Err(refuse("it turns round".to_string()));
        }
        // It has corners where it leaves the old edge, and may have where the old one's own pieces join, and it's less smooth
        // where a surface is.
        let mut breaks = vec![e.t0, e.t1];
        if let Curve::Spline(s) = &e.curve {
            let knots = s.knots();
            breaks.extend(s.breaks_between(e.t0, e.t1).into_iter().filter(|k| knots.iter().filter(|x| *x == k).count() + 1 >= s.degree()));
        }
        breaks.extend(self.past[0].bend().map(|b| e.t0 + b));
        breaks.extend(self.past[1].bend().map(|b| e.t1 + b));
        breaks.extend(self.crossings(start, end)?);
        // Not so close to an end or each other that there's nothing between.
        let close = 1e-6 * (end - start);
        breaks.retain(|t| *t > start + close && *t < end - close);
        breaks.extend([start, end]);
        breaks.sort_by(f64::total_cmp);
        breaks.dedup_by(|x, y| (*x - *y).abs() <= close);
        let corners: Vec<Vec3> = breaks.iter().map(|&t| if t == start { Ok(a) } else if t == end { Ok(b) } else { self.at(t) }).collect::<Result<_>>()?;
        let mut knots: Vec<f64> = Vec::new();
        let mut points: Vec<Vec3> = Vec::new();
        for (w, c) in breaks.windows(2).zip(corners.windows(2)) {
            let piece = self.fitted((w[0], w[1]), (c[0], c[1]))?;
            let from = knots.last().copied().unwrap_or(0.0);
            if knots.is_empty() {
                knots.extend_from_slice(piece.knots());
                points.extend_from_slice(piece.points());
            } else {
                knots.pop();
                knots.extend(piece.knots()[4..].iter().map(|k| k + from));
                points.extend_from_slice(&piece.points()[1..]);
            }
        }
        let weights = vec![1.0; points.len()];
        let joined = Spline::new(3, knots, points, weights)?;
        let (t0, t1) = joined.domain();
        Ok((Curve::Spline(Arc::new(joined)), t0, t1))
    }

    /// Where along the new edge it crosses the lines its patches are less smooth at: their knots, and their ends, past which
    /// they carry on straight. Lines it runs along, as it does a patch's side, don't count.
    fn crossings(&self, start: f64, end: f64) -> Result<Vec<f64>> {
        const STEPS: usize = 32;
        let mut out = Vec::new();
        let times: Vec<f64> = (0..=STEPS).map(|i| start + (end - start) * i as f64 / STEPS as f64).collect();
        let points: Vec<Vec3> = times.iter().map(|&t| self.at(t)).collect::<Result<_>>()?;
        for s in self.new {
            let Surface::Free { frame, patch } = s else { continue };
            let at = |p: Vec3| patch.parameters_at(patch.to_chart(frame.to_local(p)));
            let places: Vec<(f64, f64)> = points.iter().map(|p| at(*p)).collect();
            let (u, v) = patch.domain();
            let inner = patch.interior_knots();
            for (k, (lo, hi)) in [u, v].into_iter().enumerate() {
                let of = |p: (f64, f64)| if k == 0 { p.0 } else { p.1 };
                let (least, most) = places.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |m, p| (m.0.min(of(*p)), m.1.max(of(*p))));
                if most - least < 0.05 * (hi - lo) {
                    continue;
                }
                for &line in [lo, hi].iter().chain(inner[k]) {
                    for i in 0..STEPS {
                        let (a, b) = (of(places[i]) - line, of(places[i + 1]) - line);
                        if a * b >= 0.0 {
                            continue;
                        }
                        let (mut x, mut y) = (times[i], times[i + 1]);
                        while y - x > 1e-9 * (end - start) {
                            let m = (x + y) / 2.0;
                            if (of(at(self.at(m)?)) - line) * a > 0.0 {
                                x = m;
                            } else {
                                y = m;
                            }
                        }
                        out.push((x + y) / 2.0);
                    }
                }
            }
        }
        Ok(out)
    }

    /// One smooth piece of the new edge, through as many of its points as it takes.
    fn fitted(&self, (t0, t1): (f64, f64), (a, b): (Vec3, Vec3)) -> Result<Spline> {
        const MOST: usize = 1024;
        let mut n = 4usize;
        let mut points: Vec<Vec3> = (0..=n).map(|i| if i == 0 { Ok(a) } else if i == n { Ok(b) } else { self.at(t0 + (t1 - t0) * i as f64 / n as f64) }).collect::<Result<_>>()?;
        loop {
            let spline = Spline::through(&points)?;
            let (d0, d1) = spline.domain();
            let middles: Vec<Vec3> = (0..n).map(|i| self.at(t0 + (t1 - t0) * (i as f64 + 0.5) / n as f64)).collect::<Result<_>>()?;
            let worst = middles.iter().map(|m| {
                let (t, off) = spline.closest(*m, d0, d1);
                let q = spline.eval(t);
                self.new.iter().map(|s| height(s, q).abs() / FIT).fold(off / STRAY, f64::max)
            }).fold(0.0f64, f64::max);
            if worst <= 1.0 {
                return Ok(spline);
            }
            if n >= MOST {
                return Err(Error::InvalidInput("where two faces come near tangent, the edge between them can't be moved to within the tolerance".to_string()));
            }
            points = points.iter().zip(&middles).flat_map(|(p, m)| [*p, *m]).chain([b]).collect();
            n *= 2;
        }
    }
}
