//! A path in space for a sweep to go along: lines, arcs and splines put end to end, each with its derivatives.
//!
//! A piece is measured by `s` from 0 at its start to 1 at its end. A spline keeps its own knots inside that, and is cut
//! into pieces wherever it turns a corner, so inside a piece the direction never jumps.

use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::loft::split_span;
use crate::math::*;
use crate::multi::PathCurve;
use crate::patch::Collocation;
use crate::spline::{Hom, Spline};
use crate::topo::Body;
use std::sync::Arc;

/// How far a path made from an edge held as samples may be from the edge.
pub const EDGE_FIT: f64 = 1e-7;
/// A turn between two pieces up to this is taken as none, in radians, between lines and arcs.
pub(crate) const SMOOTH: f64 = 1e-6;
/// And beside a spline, whose direction at its end is often only as good as whatever drew it.
pub(crate) const SMOOTH_FREE: f64 = 1e-4;

/// One piece of a sweep's path in space.
#[derive(Clone, Debug, PartialEq)]
pub enum PathPiece {
    Line { from: Vec3, to: Vec3 },
    /// From `from`, around `center` by `angle` radians, right-handed about the unit vector `axis`.
    Arc { center: Vec3, axis: Vec3, from: Vec3, angle: f64 },
    Spline(Arc<Spline>),
}

impl From<PathCurve> for PathPiece {
    fn from(c: PathCurve) -> PathPiece {
        match c {
            PathCurve::Line { from, to } => PathPiece::Line { from, to },
            PathCurve::Arc { center, axis, from, angle } => PathPiece::Arc { center, axis, from, angle },
        }
    }
}

impl PathPiece {
    /// An edge of a body as a piece of path. Lines, circles, ellipses and splines are kept exactly. An edge held as samples,
    /// where two surfaces meet, becomes a spline through points on both of them, checked to be within `EDGE_FIT` of it.
    pub fn of_edge(body: &Body, e: usize) -> Result<PathPiece> {
        let edge = &body.edges[e];
        let (a, b) = (body.vertices[edge.v0], body.vertices[edge.v1]);
        Ok(match &edge.curve {
            Curve::Line { .. } => PathPiece::Line { from: a, to: b },
            Curve::Circle { frame, .. } => PathPiece::Arc { center: frame.origin, axis: frame.z, from: a, angle: edge.t1 - edge.t0 },
            Curve::Ellipse { frame, major, minor } => {
                PathPiece::Spline(Arc::new(Spline::ellipse_arc(frame.origin, frame.x, frame.y, *major, *minor, edge.t0, edge.t1)?))
            }
            Curve::Spline(s) => PathPiece::Spline(Arc::new(s.sub(edge.t0, edge.t1)?)),
            Curve::Sampled(_) => PathPiece::Spline(Arc::new(through_samples(&edge.curve, edge.t0, edge.t1)?)),
        })
    }
}

/// A quintic through points of a curve held as samples, close enough together that it's within `EDGE_FIT` in between too.
fn through_samples(curve: &Curve, t0: f64, t1: f64) -> Result<Spline> {
    let mut worst = 0.0;
    for count in [12, 24, 48, 96, 192, 384] {
        // Evenly by length, as nearly as a walk along it can tell.
        let fine = count * 4;
        let walk: Vec<(f64, Vec3)> = (0..=fine).map(|i| t0 + (t1 - t0) * i as f64 / fine as f64).map(|t| (t, curve.eval(t))).collect();
        let mut run = vec![0.0];
        for w in walk.windows(2) {
            run.push(run[run.len() - 1] + w[0].1.dist(w[1].1));
        }
        let total = run[fine];
        if !(total > MIN_FEATURE) {
            break;
        }
        let points: Vec<Vec3> = (0..=count)
            .map(|i| {
                let l = total * i as f64 / count as f64;
                let k = run.partition_point(|r| *r <= l).clamp(1, fine) - 1;
                let f = ((l - run[k]) / (run[k + 1] - run[k]).max(1e-300)).clamp(0.0, 1.0);
                curve.eval(walk[k].0 + (walk[k + 1].0 - walk[k].0) * f)
            })
            .collect();
        let mut params = vec![0.0];
        for w in points.windows(2) {
            params.push(params[params.len() - 1] + w[0].dist(w[1]));
        }
        let (n, degree) = (points.len(), 5);
        if params.windows(2).any(|w| w[1] <= w[0]) {
            break;
        }
        let mut knots = vec![params[0]; degree + 1];
        for j in 1..n - degree {
            knots.push(params[j..j + degree].iter().sum::<f64>() / degree as f64);
        }
        knots.extend(vec![params[n - 1]; degree + 1]);
        let Some(system) = Collocation::new(&params, degree, &knots) else { break };
        let solved = system.solve(&points.iter().map(|p| Hom::of(*p, 1.0)).collect::<Vec<_>>());
        let spline = Spline::new(degree, knots, solved.iter().map(|h| h.a).collect(), vec![1.0; n])?;
        worst = params
            .windows(2)
            .flat_map(|w| [0.25, 0.5, 0.75].map(|f| spline.eval(w[0] + (w[1] - w[0]) * f)))
            .map(|p| curve.closest(p, t0, t1).1)
            .fold(0.0, f64::max);
        if worst <= EDGE_FIT {
            return Ok(spline);
        }
    }
    let m = curve.eval((t0 + t1) / 2.0);
    Err(Error::Unsupported(format!(
        "the edge through ({:.4}, {:.4}, {:.4}) is where two surfaces meet, and no smooth curve through its points follows it to {EDGE_FIT:e}: the closest is {worst:.1e} off",
        m.x, m.y, m.z
    )))
}

#[derive(Clone, Debug)]
pub(crate) enum Kind {
    Line { from: Vec3, to: Vec3 },
    Arc { center: Vec3, axis: Vec3, from: Vec3, angle: f64 },
    /// Rational Bezier pieces, with where each starts and ends.
    Free(Vec<(f64, f64, Vec<Hom>)>),
}

/// One smooth piece of a route.
#[derive(Clone, Debug)]
pub(crate) struct Leg {
    pub(crate) kind: Kind,
    /// What its faces are numbered, to tell them from the others along the path. 0 is the first, which they leave out.
    pub(crate) number: u32,
}

pub(crate) fn place(p: Vec3) -> String {
    let tidy = |x: f64| if x.abs() < 5e-5 { 0.0 } else { x };
    format!("({:.4}, {:.4}, {:.4})", tidy(p.x), tidy(p.y), tidy(p.z))
}

/// The angle between two directions, good for small ones too.
pub(crate) fn angle_between(a: Vec3, b: Vec3) -> f64 {
    a.cross(b).norm().atan2(a.dot(b))
}

/// Position and three derivatives of a rational Bezier piece by its own parameter from 0 to 1.
fn bezier_derivatives(h: &[Hom], s: f64) -> [Vec3; 4] {
    let mut out = [Hom::ZERO; 4];
    let mut work = h.to_vec();
    let mut factor = 1.0;
    for (k, slot) in out.iter_mut().enumerate() {
        if work.is_empty() {
            break;
        }
        let mut level = work.clone();
        while level.len() > 1 {
            for i in 0..level.len() - 1 {
                level[i] = level[i].lerp(level[i + 1], s);
            }
            level.pop();
        }
        *slot = Hom { a: level[0].a * factor, w: level[0].w * factor };
        factor *= (h.len() - 1).saturating_sub(k) as f64;
        work = work.windows(2).map(|w| Hom { a: w[1].a - w[0].a, w: w[1].w - w[0].w }).collect();
    }
    let [a, b, c, d] = out;
    let p0 = a.a / a.w;
    let p1 = (b.a - p0 * b.w) / a.w;
    let p2 = (c.a - p1 * (2.0 * b.w) - p0 * c.w) / a.w;
    let p3 = (d.a - p2 * (3.0 * b.w) - p1 * (3.0 * c.w) - p0 * d.w) / a.w;
    [p0, p1, p2, p3]
}

impl Leg {
    fn new(kind: Kind) -> Leg {
        Leg { kind, number: 0 }
    }

    pub(crate) fn is_free(&self) -> bool {
        matches!(self.kind, Kind::Free(_))
    }

    /// Where its own formula changes: its knots, and its ends.
    pub(crate) fn breaks(&self) -> Vec<f64> {
        match &self.kind {
            Kind::Free(spans) => std::iter::once(0.0).chain(spans.iter().map(|s| s.1)).collect(),
            _ => vec![0.0, 1.0],
        }
    }

    /// Position and three derivatives by `s`, by the formula of the stretch between breaks that holds `near`.
    pub(crate) fn derivatives(&self, s: f64, near: f64) -> [Vec3; 4] {
        match &self.kind {
            Kind::Line { from, to } => [*from + (*to - *from) * s, *to - *from, Vec3::ZERO, Vec3::ZERO],
            Kind::Arc { center, axis, from, angle } => {
                let r = *from - *center;
                let (along, flat) = (*axis * r.dot(*axis), r - *axis * r.dot(*axis));
                let side = axis.cross(flat);
                let (sin, cos) = (angle * s).sin_cos();
                let (out, on) = (flat * cos + side * sin, side * cos - flat * sin);
                [*center + along + out, on * *angle, -out * (angle * angle), -on * (angle * angle * angle)]
            }
            Kind::Free(spans) => {
                let k = spans.partition_point(|x| x.1 < near).min(spans.len() - 1);
                let (a, b, h) = &spans[k];
                let w = b - a;
                let [p, d1, d2, d3] = bezier_derivatives(h, (s - a) / w);
                [p, d1 / w, d2 / (w * w), d3 / (w * w * w)]
            }
        }
    }

    pub(crate) fn point(&self, s: f64) -> Vec3 {
        self.derivatives(s, s)[0]
    }

    /// The unit direction of travel.
    pub(crate) fn tangent(&self, s: f64) -> Vec3 {
        self.derivatives(s, s)[1].normalized()
    }

    pub(crate) fn start(&self) -> Vec3 {
        self.point(0.0)
    }

    pub(crate) fn end(&self) -> Vec3 {
        self.point(1.0)
    }

    /// The length up to `s`.
    pub(crate) fn length_to(&self, s: f64) -> f64 {
        match &self.kind {
            Kind::Line { from, to } => from.dist(*to) * s,
            Kind::Arc { .. } => self.derivatives(0.0, 0.0)[1].norm() * s,
            Kind::Free(spans) => {
                let mut sum = 0.0;
                for (a, b, h) in spans {
                    let share = ((s - a) / (b - a)).clamp(0.0, 1.0);
                    if share <= 0.0 {
                        break;
                    }
                    // In four parts, as a spline's speed can vary a lot within one of its pieces.
                    for part in 0..4 {
                        let (lo, half) = (share * part as f64 / 4.0, share / 8.0);
                        sum += gauss_24().iter().map(|(x, w)| bezier_derivatives(h, lo + half * (1.0 + x))[1].norm() * w * half).sum::<f64>();
                    }
                }
                sum
            }
        }
    }

    pub(crate) fn length(&self) -> f64 {
        self.length_to(1.0)
    }

    /// Where it has gone this far.
    pub(crate) fn at_length(&self, l: f64) -> f64 {
        let total = self.length();
        if !self.is_free() {
            return (l / total).clamp(0.0, 1.0);
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..60 {
            let mid = (lo + hi) / 2.0;
            if self.length_to(mid) < l {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        (lo + hi) / 2.0
    }

    pub(crate) fn reversed(&self) -> Leg {
        let kind = match &self.kind {
            Kind::Line { from, to } => Kind::Line { from: *to, to: *from },
            Kind::Arc { center, axis, angle, .. } => Kind::Arc { center: *center, axis: -*axis, from: self.end(), angle: *angle },
            Kind::Free(spans) => Kind::Free(spans.iter().rev().map(|(a, b, h)| (1.0 - b, 1.0 - a, h.iter().rev().copied().collect())).collect()),
        };
        Leg { kind, ..*self }
    }

    /// The part from `a` to `b`.
    pub(crate) fn part(&self, a: f64, b: f64) -> Leg {
        let kind = match &self.kind {
            Kind::Line { .. } => Kind::Line { from: self.point(a), to: self.point(b) },
            Kind::Arc { center, axis, angle, .. } => Kind::Arc { center: *center, axis: *axis, from: self.point(a), angle: angle * (b - a) },
            Kind::Free(spans) => {
                let mut out = Vec::new();
                for (lo, hi, h) in spans {
                    let (from, to) = (lo.max(a), hi.min(b));
                    if to - from <= 1e-12 {
                        continue;
                    }
                    let mut h = h.clone();
                    if to < *hi {
                        h = split_span(&h, (to - lo) / (hi - lo)).0;
                    }
                    if from > *lo {
                        h = split_span(&h, (from - lo) / (to - lo)).1;
                    }
                    out.push(((from - a) / (b - a), (to - a) / (b - a), h));
                }
                out[0].0 = 0.0;
                let last = out.len() - 1;
                out[last].1 = 1.0;
                Kind::Free(out)
            }
        };
        Leg { kind, ..*self }
    }

    /// How sharply it bends: the radius there, and the unit direction toward the middle of the bend. A straight one has none.
    pub(crate) fn bend(&self, s: f64, near: f64) -> Option<(f64, Vec3)> {
        let [_, d1, d2, _] = self.derivatives(s, near);
        let v2 = d1.norm2();
        let k = (d2 - d1 * (d2.dot(d1) / v2)) / v2;
        (k.norm() > 1e-12).then(|| (1.0 / k.norm(), k.normalized()))
    }

    /// Where it crosses a plane, as `n . (q - o) = 0`.
    pub(crate) fn crossings(&self, o: Vec3, n: Vec3) -> Vec<f64> {
        let height = |s: f64| n.dot(self.point(s) - o);
        let mut out = Vec::new();
        for w in self.breaks().windows(2) {
            let steps = 64;
            let at = |i: usize| w[0] + (w[1] - w[0]) * i as f64 / steps as f64;
            for i in 0..steps {
                let (mut lo, mut hi) = (at(i), at(i + 1));
                let (a, b) = (height(lo), height(hi));
                if a == 0.0 {
                    out.push(lo);
                } else if a * b < 0.0 {
                    for _ in 0..60 {
                        let mid = (lo + hi) / 2.0;
                        if height(mid) * a > 0.0 {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    out.push((lo + hi) / 2.0);
                }
            }
        }
        if height(1.0) == 0.0 {
            out.push(1.0);
        }
        out
    }
}

/// A spline as smooth legs, cut where it turns a corner. A straight one is a line.
fn legs_of_spline(s: &Spline) -> Result<Vec<Leg>> {
    let points = s.points();
    let (a, b) = (points[0], points[points.len() - 1]);
    let along = b - a;
    let mut progress = 0.0;
    let straight = along.norm() > MIN_FEATURE
        && s.is_polynomial()
        && points.iter().all(|p| {
            let d = along.normalized();
            let here = (*p - a).dot(d);
            let fine = here >= progress - 1e-12 && (*p - a - d * here).norm() <= 1e-9 * along.norm();
            progress = here;
            fine
        });
    if straight {
        return Ok(vec![Leg::new(Kind::Line { from: a, to: b })]);
    }
    let (t0, t1) = s.domain();
    let spans: Vec<(f64, f64, Vec<Hom>)> = s.bezier_spans().into_iter().map(|(x, y, h)| ((x - t0) / (t1 - t0), (y - t0) / (t1 - t0), h)).collect();
    let whole = Leg::new(Kind::Free(spans.clone()));
    // A curve that stops has no direction there, and so nowhere for the profile to face.
    let typical = whole.length();
    for (x, y, _) in &spans {
        for i in 0..=32 {
            let at = x + (y - x) * i as f64 / 32.0;
            let [p, d, ..] = whole.derivatives(at, (x + y) / 2.0);
            if !(d.norm() > 1e-7 * typical) {
                return Err(Error::InvalidInput(format!("sweeping along that path: its spline comes to a stop at {}, so it has no direction there", place(p))));
            }
        }
    }
    let mut cuts = vec![0.0];
    for w in spans.windows(2) {
        let x = w[0].1;
        let (before, after) = (whole.derivatives(x, w[0].0 + 0.5 * (x - w[0].0))[1], whole.derivatives(x, x + 0.5 * (w[1].1 - x))[1]);
        if angle_between(before, after) > SMOOTH_FREE {
            cuts.push(x);
        }
    }
    cuts.push(1.0);
    Ok(cuts.windows(2).map(|w| whole.part(w[0], w[1])).collect())
}

/// Smooth pieces end to end.
#[derive(Clone, Debug)]
pub(crate) struct Route {
    pub(crate) legs: Vec<Leg>,
    pub(crate) closed: bool,
    /// How close two ends count as one.
    pub(crate) join: f64,
}

impl Route {
    /// Puts pieces end to end, whatever order they come in and whichever way round. `what` is what a refusal calls them.
    pub(crate) fn of(pieces: &[PathPiece], what: &str) -> Result<Route> {
        let refuse = |why: String| Error::InvalidInput(format!("{what}: {why}"));
        if pieces.is_empty() {
            return Err(refuse("there's nothing in it".into()));
        }
        let mut list: Vec<Leg> = Vec::new();
        for p in pieces {
            match p {
                PathPiece::Line { from, to } => list.push(Leg::new(Kind::Line { from: *from, to: *to })),
                PathPiece::Arc { center, axis, from, angle } => {
                    if !(*angle > 0.0 && *angle <= TAU + 1e-9) {
                        return Err(refuse(format!("an arc's angle must be above 0 and at most a full turn, not {angle}")));
                    }
                    list.push(Leg::new(Kind::Arc { center: *center, axis: axis.normalized(), from: *from, angle: *angle }));
                }
                PathPiece::Spline(s) => list.extend(legs_of_spline(s)?),
            }
        }
        let size = list.iter().map(|c| c.start().norm().max(c.end().norm()) + c.length()).fold(1.0f64, f64::max);
        let join = 1e-7 * size;
        if let Some(short) = list.iter().find(|c| !(c.length() > join.max(MIN_FEATURE))) {
            return Err(refuse(format!("a piece of it at {} has no length", place(short.start()))));
        }

        // One curve that comes back to its own start is a ring by itself.
        if list.len() == 1 && list[0].start().dist(list[0].end()) <= join {
            return Ok(Route { legs: list, closed: true, join });
        }
        // Each end meets one other end, or none if it's an end of the whole path.
        let ends: Vec<Vec3> = list.iter().flat_map(|c| [c.start(), c.end()]).collect();
        let others = |k: usize| -> Vec<usize> { (0..ends.len()).filter(|&j| j != k && ends[j].dist(ends[k]) <= join).collect() };
        let mut free = Vec::new();
        for k in 0..ends.len() {
            match others(k).len() {
                0 => free.push(k),
                1 => {}
                n => return Err(refuse(format!("{} pieces meet at {}, so it branches", n + 1, place(ends[k])))),
            }
        }
        let closed = free.is_empty();
        if !closed && free.len() != 2 {
            return Err(refuse(format!("it's in {} pieces that don't join", free.len() / 2)));
        }
        let mut legs: Vec<Leg> = Vec::with_capacity(list.len());
        let mut used = vec![false; list.len()];
        let mut k = if closed { 0 } else { free[0] };
        loop {
            let i = k / 2;
            used[i] = true;
            legs.push(if k % 2 == 0 { list[i].clone() } else { list[i].reversed() });
            // On from the other end of this piece.
            match others(k ^ 1).into_iter().find(|j| !used[j / 2]) {
                Some(j) => k = j,
                None => break,
            }
        }
        if used.iter().any(|u| !u) {
            return Err(refuse(format!("it's in more than one piece: {} of its {} curves don't join the rest", used.iter().filter(|u| !**u).count(), list.len())));
        }
        Ok(Route { legs, closed, join })
    }

    pub(crate) fn reversed(&self) -> Route {
        Route { legs: self.legs.iter().rev().map(Leg::reversed).collect(), ..*self }
    }

    pub(crate) fn length(&self) -> f64 {
        self.legs.iter().map(Leg::length).sum()
    }

    /// Goes from where it meets a plane: an open one from its end on it, a closed one from where it crosses it nearest `middle`.
    pub(crate) fn started_at(mut self, o: Vec3, n: Vec3, middle: Vec3) -> Result<Route> {
        let refuse = |why: String| Error::InvalidInput(format!("sweeping along that path: {why}"));
        let off = |p: Vec3| n.dot(p - o).abs();
        if self.closed {
            let mut best: Option<(f64, usize, f64)> = None;
            for (i, c) in self.legs.iter().enumerate() {
                let mut at = c.crossings(o, n);
                at.extend([0.0, 1.0].into_iter().filter(|s| off(c.point(*s)) <= self.join));
                for s in at {
                    let d = c.point(s).dist(middle);
                    if best.is_none_or(|b| d < b.0) {
                        best = Some((d, i, s));
                    }
                }
            }
            let (_, i, s) = best.ok_or_else(|| refuse("it's closed and never crosses the profile's plane".into()))?;
            self.legs.rotate_left(i);
            let tiny = self.join.max(MIN_FEATURE) / self.legs[0].length();
            if s > tiny && s < 1.0 - tiny {
                let whole = self.legs[0].clone();
                self.legs[0] = whole.part(s, 1.0);
                self.legs.push(whole.part(0.0, s));
            } else if s >= 1.0 - tiny {
                self.legs.rotate_left(1);
            }
        } else {
            let (first, last) = (self.legs[0].start(), self.legs[self.legs.len() - 1].end());
            let (a, b) = (off(first), off(last));
            if b < a - self.join || (b <= a + self.join && last.dist(middle) < first.dist(middle)) {
                self = self.reversed();
            }
        }
        let start = self.legs[0].start();
        if off(start) > self.join {
            return Err(refuse(format!(
                "it starts {:.4} from the profile's plane. The profile goes along the path from its start, so the path has to start in the profile's plane",
                off(start)
            )));
        }
        Ok(self)
    }

    /// The turn between the leg before joint `j` and the one after it, in radians, or none if that's an end. Turns too small to
    /// be meant as corners are none.
    pub(crate) fn corner(&self, j: usize) -> f64 {
        let n = self.legs.len();
        if !self.closed && (j == 0 || j == n) {
            return 0.0;
        }
        let (a, b) = (&self.legs[(j + n - 1) % n], &self.legs[j % n]);
        let turn = angle_between(a.tangent(1.0), b.tangent(0.0));
        let limit = if a.is_free() || b.is_free() { SMOOTH_FREE } else { SMOOTH };
        if turn > limit {
            turn
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Derivatives against differences, on every kind of leg, a rational spline among them.
    #[test]
    fn derivatives_match_differences() {
        let ellipse = Spline::ellipse_arc(v3(1.0, 2.0, 3.0), Vec3::X, Vec3::Z, 7.0, 3.0, 0.2, 4.0).unwrap();
        let free = Spline::through(&[v3(0.0, 0.0, 0.0), v3(3.0, 1.0, 2.0), v3(5.0, -2.0, 4.0), v3(9.0, 0.0, 3.0)]).unwrap();
        let mut legs = legs_of_spline(&ellipse).unwrap();
        legs.extend(legs_of_spline(&free).unwrap());
        legs.push(Leg::new(Kind::Arc { center: v3(1.0, 1.0, 1.0), axis: v3(1.0, 2.0, 2.0) / 3.0, from: v3(4.0, 1.0, 0.0), angle: 2.0 }));
        legs.push(legs[0].reversed());
        legs.push(legs[1].part(0.2, 0.7));
        for leg in &legs {
            for s in [0.1, 0.45, 0.8] {
                let h = 1e-4;
                let d = leg.derivatives(s, s);
                for k in 0..3 {
                    let (a, b) = (leg.derivatives(s - h, s)[k], leg.derivatives(s + h, s)[k]);
                    let slope = (b - a) / (2.0 * h);
                    assert!(slope.dist(d[k + 1]) < 1e-4 * (1.0 + d[k + 1].norm()), "{k} at {s}: {slope:?} {:?}", d[k + 1]);
                }
            }
        }
    }

    #[test]
    fn parts_and_lengths_agree_with_the_spline() {
        let free = Spline::through(&[v3(0.0, 0.0, 0.0), v3(3.0, 1.0, 2.0), v3(5.0, -2.0, 4.0), v3(9.0, 0.0, 3.0)]).unwrap();
        let leg = &legs_of_spline(&free).unwrap()[0];
        let (t0, t1) = free.domain();
        // Over short stretches, as in one go `Spline::length` is 4.5e-7 off on a curve that's all one piece, like this one.
        let at = |i: usize| t0 + (t1 - t0) * i as f64 / 16.0;
        let length: f64 = (0..16).map(|i| free.length(at(i), at(i + 1))).sum();
        assert!((leg.length() - length).abs() < 1e-9, "{} {length}", leg.length());
        let part = leg.part(0.15, 0.85);
        for s in [0.0, 0.3, 0.77, 1.0] {
            assert!(part.point(s).dist(free.eval(t0 + (t1 - t0) * (0.15 + 0.7 * s))) < 1e-12);
        }
        let half = leg.at_length(leg.length() / 2.0);
        assert!((leg.length_to(half) - leg.length() / 2.0).abs() < 1e-9);
    }
}
