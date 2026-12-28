//! Edge geometry. Lines, circles and ellipses are exact. General surface-surface
//! intersection curves have no closed form, so they are stored as refined
//! samples that are snapped back onto both defining surfaces on evaluation.

use crate::kept::Kept;
use crate::math::*;
use crate::spline::Spline;
use crate::surface::{refine_on_two, refine_on_two_hinted, Hints, Surface};
use std::sync::Arc;

#[derive(Clone, Debug)]
pub enum Curve {
    /// `t` is arc length; `dir` is a unit vector.
    Line { origin: Vec3, dir: Vec3 },
    /// `t` is the angle in the frame's XY plane.
    Circle { frame: Frame, radius: f64 },
    /// `t` is the eccentric angle.
    Ellipse { frame: Frame, major: f64, minor: f64 },
    /// `t` runs over `[0, n-1]`, one unit per sample.
    Sampled(Arc<SampledCurve>),
    /// A rational B-spline, exact. `t` is the spline's own parameter.
    Spline(Arc<Spline>),
}

/// Tells one traced curve or spline from every other made while the program runs. A copy counts as another curve, as it
/// can be changed.
#[derive(Debug)]
pub(crate) struct CurveId(u64);

impl CurveId {
    pub(crate) fn number(&self) -> u64 {
        self.0
    }

    pub(crate) fn new() -> CurveId {
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        CurveId(NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed))
    }
}

impl Clone for CurveId {
    fn clone(&self) -> CurveId {
        CurveId::new()
    }
}

/// A curve, one of its segments, and where along that.
type PointKey = (u64, u32, u64);

/// Points of traced curves on free-form surfaces, as found. Finding one takes a search on both surfaces, and the same ones
/// are asked for again and again: an edge is boxed, checked and integrated at the same places in every body it's in, and
/// most edges go through an operation unchanged. A point goes by nothing but its curve and place. All of them take 52 MB
/// at most, and half of that in a browser.
static POINTS: Kept<PointKey, Vec3> = Kept::new(crate::kept::ROOM * 16 * 14_336);

/// An intersection curve between two surfaces, held as samples on both.
#[derive(Clone, Debug)]
pub struct SampledCurve {
    pub points: Vec<Vec3>,
    /// Unit tangents in the direction of increasing `t`.
    pub tangents: Vec<Vec3>,
    pub surfaces: (Surface, Surface),
    /// Where each sample is on each free-form surface, worked out when first wanted: a point between two samples starts
    /// looking from there, in place of searching the whole surface.
    hints: std::sync::OnceLock<Vec<Hints>>,
    /// What its points are kept under.
    id: CurveId,
}

impl Curve {
    /// A traced curve's or a spline's number, which no other one has. The rest are few enough numbers to go by those.
    pub(crate) fn id(&self) -> Option<u64> {
        match self {
            Curve::Sampled(s) => Some(s.id.0),
            Curve::Spline(s) => Some(s.number()),
            _ => None,
        }
    }
}

impl SampledCurve {
    pub fn new(points: Vec<Vec3>, tangents: Vec<Vec3>, surfaces: (Surface, Surface)) -> SampledCurve {
        SampledCurve { points, tangents, surfaces, hints: std::sync::OnceLock::new(), id: CurveId::new() }
    }

    /// About how many bytes it takes in memory, without its surfaces' own.
    pub(crate) fn memory(&self) -> usize {
        size_of::<SampledCurve>() + (self.points.len() + self.tangents.len()) * 24 + self.hints.get().map_or(0, |h| h.len() * size_of::<Hints>())
    }

    pub fn touches_free_form(&self) -> bool {
        matches!(self.surfaces.0, Surface::Free { .. }) || matches!(self.surfaces.1, Surface::Free { .. })
    }

    /// Cubic Hermite through segment `i`, at local coordinate `s`. It is evaluated
    /// without clamping, so it can be used a little past its ends.
    fn hermite_local(&self, i: usize, s: f64) -> Vec3 {
        let (a, b) = (self.points[i], self.points[i + 1]);
        let chord = a.dist(b);
        let (ta, tb) = (self.tangents[i] * chord, self.tangents[i + 1] * chord);
        let (s2, s3) = (s * s, s * s * s);
        a * (2.0 * s3 - 3.0 * s2 + 1.0) + ta * (s3 - 2.0 * s2 + s) + b * (-2.0 * s3 + 3.0 * s2) + tb * (s3 - s2)
    }

    fn segment(&self, t: f64) -> (usize, f64) {
        let n = self.points.len();
        let t = t.clamp(0.0, (n - 1) as f64);
        let i = (t.floor() as usize).min(n - 2);
        (i, t - i as f64)
    }

    fn snapped(&self, i: usize, s: f64) -> Vec3 {
        let p = self.hermite_local(i, s);
        let (a, b) = (&self.surfaces.0, &self.surfaces.1);
        if !self.touches_free_form() {
            return refine_on_two(a, b, p).unwrap_or(p);
        }
        let key = (self.id.0, i as u32, s.to_bits());
        if let Some(found) = POINTS.get(&key) {
            return found;
        }
        // The nearer sample is on both surfaces, and says where on them to look.
        let hints = self.hints.get_or_init(|| Hints::along(a, b, &self.points));
        let mut near = hints[if s < 0.5 { i } else { i + 1 }];
        let found = refine_on_two_hinted(a, b, p, &mut near).unwrap_or(p);
        POINTS.put(key, found);
        found
    }

    pub fn eval(&self, t: f64) -> Vec3 {
        let (i, s) = self.segment(t);
        self.snapped(i, s)
    }

    /// Derivative of the snapped curve. The stencil stays on one segment's
    /// polynomial, which is smooth, so it never sees the kinks between segments.
    pub fn derivative(&self, t: f64) -> Vec3 {
        let (i, s) = self.segment(t);
        let h = 1e-3;
        (self.snapped(i, s - 2.0 * h) - self.snapped(i, s + 2.0 * h)
            + (self.snapped(i, s + h) - self.snapped(i, s - h)) * 8.0)
            / (12.0 * h)
    }

    /// Upper bound on the parametric speed.
    pub fn speed_bound(&self) -> f64 {
        // A cubic Hermite segment with tangent lengths equal to its chord has
        // speed at most 1.5 * chord, plus a margin for the snap to the surfaces.
        let chord = self.points.windows(2).map(|w| w[0].dist(w[1])).fold(0.0, f64::max);
        chord * 1.6
    }
}

impl Curve {
    pub fn line_through(a: Vec3, b: Vec3) -> Curve {
        Curve::Line { origin: a, dir: (b - a).normalized() }
    }

    pub fn eval(&self, t: f64) -> Vec3 {
        match self {
            Curve::Line { origin, dir } => *origin + *dir * t,
            Curve::Circle { frame, radius } => {
                let (s, c) = t.sine_cosine();
                frame.origin + frame.x * (radius * c) + frame.y * (radius * s)
            }
            Curve::Ellipse { frame, major, minor } => {
                let (s, c) = t.sine_cosine();
                frame.origin + frame.x * (major * c) + frame.y * (minor * s)
            }
            Curve::Sampled(c) => c.eval(t),
            Curve::Spline(s) => s.eval(t),
        }
    }

    /// Derivative with respect to `t`.
    pub fn derivative(&self, t: f64) -> Vec3 {
        match self {
            Curve::Line { dir, .. } => *dir,
            Curve::Circle { frame, radius } => {
                let (s, c) = t.sine_cosine();
                frame.y * (radius * c) - frame.x * (radius * s)
            }
            Curve::Ellipse { frame, major, minor } => {
                let (s, c) = t.sine_cosine();
                frame.y * (minor * c) - frame.x * (major * s)
            }
            Curve::Sampled(c) => c.derivative(t),
            Curve::Spline(s) => s.derivative(t),
        }
    }

    /// Upper bound on `|d(eval)/dt|`.
    pub fn speed_bound(&self) -> f64 {
        match self {
            Curve::Line { .. } => 1.0,
            Curve::Circle { radius, .. } => *radius,
            Curve::Ellipse { major, .. } => *major,
            Curve::Sampled(c) => c.speed_bound(),
            Curve::Spline(s) => s.speed_bound(),
        }
    }

    /// The parameter step that corresponds to at most `dist` of travel.
    pub fn param_step_for_distance(&self, dist: f64) -> f64 {
        dist / self.speed_bound()
    }

    /// Whether the curve is periodic in `t` with period 2*PI.
    pub fn is_periodic(&self) -> bool {
        matches!(self, Curve::Circle { .. } | Curve::Ellipse { .. })
    }

    /// False if the curve clearly isn't within `tol` of a point, where there's a short way of telling. A traced curve has
    /// one by its chords, which matters since each of its points costs a solve: a piece of one stays within a chord's length
    /// of it. A circle or an ellipse has one by how far off the whole of it the point is at the least, with `TOL` to spare for
    /// rounding.
    pub fn could_be_within(&self, p: Vec3, t0: f64, t1: f64, tol: f64) -> bool {
        let c = match self {
            Curve::Circle { frame, radius } => {
                let l = frame.to_local(p);
                let (off, reach) = ((l.x * l.x + l.y * l.y).sqrt() - radius, tol + TOL);
                return !(off * off + l.z * l.z > reach * reach);
            }
            Curve::Ellipse { frame, major, minor } => {
                // How many times too big or small the ellipse is to go through it changes by no more than one over the
                // shorter half axis for each unit of the way there.
                let l = frame.to_local(p);
                let (x, y) = (l.x / major, l.y / minor);
                let (off, reach) = (((x * x + y * y).sqrt() - 1.0) * major.min(*minor), tol + TOL);
                return !(off * off + l.z * l.z > reach * reach);
            }
            Curve::Sampled(c) => c,
            Curve::Line { .. } | Curve::Spline(_) => return true,
        };
        let (lo, hi) = (t0.max(0.0), t1.min((c.points.len() - 1) as f64));
        let first = lo.floor() as usize;
        let last = (hi.ceil() as usize).min(c.points.len() - 1);
        (first..last).any(|i| {
            let (a, b) = (c.points[i], c.points[i + 1]);
            let d = b - a;
            let length2 = d.norm2();
            let s = if length2 > 0.0 { ((p - a).dot(d) / length2).clamp(0.0, 1.0) } else { 0.0 };
            (a + d * s).dist(p) <= tol + length2.sqrt() * 0.25
        })
    }

    /// Parameter of the closest point within `[t0, t1]`, and the distance to it.
    pub fn closest(&self, p: Vec3, t0: f64, t1: f64) -> (f64, f64) {
        let best = |t: f64| {
            let t = t.clamp(t0, t1);
            (t, self.eval(t).dist(p))
        };
        let pick = |a: (f64, f64), b: (f64, f64)| if b.1 < a.1 { b } else { a };
        match self {
            Curve::Line { origin, dir } => best((p - *origin).dot(*dir)),
            Curve::Circle { frame, .. } => {
                let l = frame.to_local(p);
                let a = l.y.atan2(l.x);
                // Bring the angle into the interval if any period lands there.
                let k = ((t0 + t1) / 2.0 - a) / TAU;
                let t = a + k.round() * TAU;
                pick(pick(best(t), best(t0)), best(t1))
            }
            Curve::Ellipse { .. } => {
                let mut result = best(t0);
                let steps = 64;
                for i in 0..=steps {
                    let t = t0 + (t1 - t0) * i as f64 / steps as f64;
                    result = pick(result, best(t));
                }
                let mut h = (t1 - t0) / steps as f64;
                for _ in 0..50 {
                    for t in [result.0 - h, result.0 + h] {
                        result = pick(result, best(t));
                    }
                    h *= 0.6;
                }
                result
            }
            Curve::Sampled(c) => {
                // The best chord, then the stored cubic through the samples, which is far cheaper than a point of the curve
                // itself, as each of those is solved for on both surfaces. Only the last steps need the curve itself.
                let (lo, hi) = (t0.max(0.0), t1.min((c.points.len() - 1) as f64));
                let rough = |t: f64| {
                    let t = t.clamp(lo, hi);
                    let (i, s) = c.segment(t);
                    (t, c.hermite_local(i, s).dist(p))
                };
                let mut result = rough(lo);
                result = pick(result, rough(hi));
                let first = lo.floor() as usize;
                let last = (hi.ceil() as usize).min(c.points.len() - 1);
                for i in first..last {
                    let (a, b) = (c.points[i], c.points[i + 1]);
                    let d = b - a;
                    let s = ((p - a).dot(d) / d.norm2()).clamp(0.0, 1.0);
                    let t = (i as f64 + s).clamp(lo, hi);
                    if (a + d * s).dist(p) < result.1 + d.norm() {
                        result = pick(result, rough(t));
                    }
                }
                let mut h = 0.25;
                for _ in 0..24 {
                    for t in [result.0 - h, result.0 + h] {
                        result = pick(result, rough(t));
                    }
                    h *= 0.6;
                }
                // Newton on the curve itself from there, which takes few steps from so close. Each step needs the point of the
                // curve the last one ended at, which is kept, as finding one is nearly all the work.
                let cubic = |t: f64| {
                    let (i, s) = c.segment(t);
                    c.hermite_local(i, s)
                };
                let best_at = |t: f64| {
                    let t = t.clamp(t0, t1);
                    let q = self.eval(t);
                    ((t, q.dist(p)), q)
                };
                let (mut result, mut on_curve) = best_at(result.0);
                let mut unsettled = 0.0;
                for _ in 0..6 {
                    let t = result.0;
                    let (a, b) = ((t - 1e-4).max(0.0), (t + 1e-4).min((c.points.len() - 1) as f64));
                    if !(b > a) {
                        break;
                    }
                    let along = (cubic(b) - cubic(a)) / (b - a);
                    let speed2 = along.norm2();
                    if !(speed2 > 0.0) {
                        break;
                    }
                    let (next, there) = best_at(t + (p - on_curve).dot(along) / speed2);
                    unsettled = if (next.0 - t).abs() * speed2.sqrt() > 1e-9 { (next.0 - t).abs() } else { 0.0 };
                    if next.1 >= result.1 {
                        break;
                    }
                    (result, on_curve) = (next, there);
                }
                // Where the curve has a corner, as where one of its surfaces carries on straight past its side, the cubic
                // goes another way than the curve and those steps close in slowly, or not at all. What's left is settled by
                // halving, where the point is near enough for it to matter.
                if unsettled > 0.0 && result.1 > 1e-9 && result.1 < 1e-4 {
                    let least = unsettled * 1e-6;
                    let mut h = unsettled;
                    while h > least {
                        let nearer = pick(best(result.0 - h), best(result.0 + h));
                        if nearer.1 < result.1 {
                            result = nearer;
                        } else {
                            h *= 0.5;
                        }
                    }
                }
                result
            }
            Curve::Spline(s) => s.closest(p, t0, t1),
        }
    }

    /// Rigidly transforms the curve.
    /// The image under a reflection. A parameter still means the same point.
    pub fn mirrored(&self, m: &Mirror) -> Curve {
        match self {
            Curve::Line { origin, dir } => Curve::Line { origin: m.of_point(*origin), dir: m.of_dir(*dir) },
            Curve::Circle { frame, radius } => Curve::Circle { frame: m.of_curve_frame(frame), radius: *radius },
            Curve::Ellipse { frame, major, minor } => Curve::Ellipse { frame: m.of_curve_frame(frame), major: *major, minor: *minor },
            Curve::Sampled(c) => Curve::Sampled(Arc::new(SampledCurve::new(
                c.points.iter().map(|p| m.of_point(*p)).collect(),
                c.tangents.iter().map(|d| m.of_dir(*d)).collect(),
                (c.surfaces.0.mirrored(m), c.surfaces.1.mirrored(m)),
            ))),
            Curve::Spline(s) => Curve::Spline(Arc::new(s.mapped(|p| m.of_point(p)))),
        }
    }

    /// The image under a scaling by `k` about `c`, with `k` above 0. A line's parameter is a length, so it scales too, and
    /// an edge along one has to scale its ends: see `Body::scaled`. Every other curve's parameter still means the same point.
    pub fn scaled(&self, c: Vec3, k: f64) -> crate::error::Result<Curve> {
        let at = |p: Vec3| c + (p - c) * k;
        Ok(match self {
            Curve::Line { origin, dir } => Curve::Line { origin: at(*origin), dir: *dir },
            Curve::Circle { frame, radius } => Curve::Circle { frame: Frame { origin: at(frame.origin), ..*frame }, radius: radius * k },
            Curve::Ellipse { frame, major, minor } => Curve::Ellipse { frame: Frame { origin: at(frame.origin), ..*frame }, major: major * k, minor: minor * k },
            Curve::Sampled(s) => Curve::Sampled(Arc::new(SampledCurve::new(
                s.points.iter().map(|p| at(*p)).collect(),
                s.tangents.clone(),
                (s.surfaces.0.scaled(c, k)?, s.surfaces.1.scaled(c, k)?),
            ))),
            Curve::Spline(s) => Curve::Spline(Arc::new(s.mapped(at))),
        })
    }

    pub fn transformed(&self, t: &Frame) -> Curve {
        match self {
            Curve::Line { origin, dir } => Curve::Line { origin: t.to_world(*origin), dir: t.dir_to_world(*dir) },
            Curve::Circle { frame, radius } => Curve::Circle { frame: t.compose(frame), radius: *radius },
            Curve::Ellipse { frame, major, minor } => {
                Curve::Ellipse { frame: t.compose(frame), major: *major, minor: *minor }
            }
            Curve::Sampled(c) => Curve::Sampled(Arc::new(SampledCurve::new(
                c.points.iter().map(|p| t.to_world(*p)).collect(),
                c.tangents.iter().map(|d| t.dir_to_world(*d)).collect(),
                (c.surfaces.0.transformed(t), c.surfaces.1.transformed(t)),
            ))),
            Curve::Spline(s) => Curve::Spline(Arc::new(s.mapped(|p| t.to_world(p)))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn analytic_derivatives_match_differences() {
        let f = Frame::new(v3(1.0, 2.0, 3.0), v3(0.2, 0.3, 1.0), Vec3::X);
        let curves = [
            Curve::line_through(v3(0.0, 0.0, 0.0), v3(1.0, 2.0, 3.0)),
            Curve::Circle { frame: f, radius: 3.0 },
            Curve::Ellipse { frame: f, major: 5.0, minor: 2.0 },
        ];
        for c in &curves {
            for i in 0..20 {
                let t = i as f64 * 0.3;
                let h = 1e-6;
                let fd = (c.eval(t + h) - c.eval(t - h)) / (2.0 * h);
                assert!((fd - c.derivative(t)).norm() < 1e-7);
                assert!(c.derivative(t).norm() <= c.speed_bound() + 1e-12);
            }
        }
    }

    #[test]
    fn closest_point_on_arc_respects_the_interval() {
        let c = Curve::Circle { frame: Frame::WORLD, radius: 2.0 };
        let (t, d) = c.closest(v3(0.0, 3.0, 0.0), 0.0, PI);
        assert!((t - PI / 2.0).abs() < 1e-12 && (d - 1.0).abs() < 1e-12);
        // The point lies beyond the end of the arc, so an endpoint must win.
        let (t, _) = c.closest(v3(0.0, -3.0, 0.0), 0.0, 1.0);
        assert!(t.abs() < 1e-12);
        // Interval above 2*PI: the angle has to wrap into it.
        let (t, d) = c.closest(v3(2.0, 0.0, 0.0), TAU - 0.5, TAU + 0.5);
        assert!((t - TAU).abs() < 1e-12 && d < 1e-12);
    }

    #[test]
    fn a_curve_within_reach_is_never_ruled_out() {
        let mut rng = Rng::new(17);
        let frame = Frame::new(v3(40.0, -20.0, 7.0), v3(0.2, 0.3, 1.0), Vec3::X);
        for c in [Curve::Circle { frame, radius: 3.0 }, Curve::Ellipse { frame, major: 5.0, minor: 0.4 }, Curve::Ellipse { frame, major: 5.0, minor: 4.0 }] {
            let mut out = 0;
            for _ in 0..2000 {
                let tol = 10f64.powf(rng.range(-7.0, -1.0));
                let p = c.eval(rng.range(0.0, TAU)) + rng.unit_vector() * (tol * rng.range(0.0, 3.0));
                if !c.could_be_within(p, 0.0, TAU, tol) {
                    out += 1;
                    assert!(c.closest(p, 0.0, TAU).1 > tol);
                }
            }
            assert!(out > 300, "{out}");
        }
    }
}
