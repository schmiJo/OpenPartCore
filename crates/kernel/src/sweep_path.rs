//! A profile swept along any path: splines and ellipses as well as lines and arcs, round corners, twisting, keeping its
//! orientation, following a guide curve or keeping to a face.
//!
//! **How the profile is carried.** Its section is moved rigidly by a frame that goes along the path without spinning about
//! it, a rotation-minimizing frame: `x' = -(x . t') t` for a unit direction `t`. That has no flips where a path straightens
//! or bends the other way, as frames built on the curvature do. A section is an affine image of the profile, so everything
//! here is done to that map and not to points: a line slides it, an arc turns it, and both are exact.
//!
//! **Along a spline** the moving map has no rational form, so it's fitted, piece by piece, with the quintic that matches its
//! position and first two derivatives at both ends. The fit is the map's, so every point of the profile gets it alike and
//! faces side by side share their control points: no gap can open between them. It's cut finer until it's within `FIT` of
//! the true motion for every point of the profile, measured between the ends of each piece. A profile that keeps its
//! orientation only slides, which is exact along any rational path.
//!
//! **A corner** is mitred. Between straight pieces the two halves meet in the plane that halves the corner. Where a piece
//! is curved, each point of the profile runs on along its own line past the corner, or stops short of it, to where the two
//! pieces' lines for it cross, which for straight ones is that plane.
//!
//! **Round a closed path** the frame comes back turned by some angle about the path, unless the path is flat. That's undone
//! evenly along the path's length, on top of any twist asked for.

use crate::boolean::simplify::simplify;
use crate::build::{surface_of_seg, SLOT_END_CAP, SLOT_SEG_BASE, SLOT_START_CAP};
use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::loft::{edge_curve, elevate, flat_frame};
use crate::math::*;
use crate::multi::{mapped_profile, sweep_along, PathCurve, PathStep};
use crate::patch::{Collocation, Patch};
use crate::profile::{Profile, Seg, SegGeom, Wire};
use crate::route::{angle_between, place, Kind, Leg, PathPiece, Route, SMOOTH_FREE};
use crate::spline::{Hom, PlaneCurve, Spline};
use crate::surface::Surface;
use crate::topo::{Body, Coedge, CopyStep, FaceTag};
use crate::validate::validate;
use std::sync::Arc;

/// How far a fitted face may be from the true sweep.
pub const FIT: f64 = 1e-7;
/// The profile may come this close to the middle of a bend, as a share of the bend's radius, and no closer.
const FOLD: f64 = 1e-4;
/// A twisted side is cut into a face at every half turn, but not within this much of its end.
const SHORTEST: f64 = PI / 18.0;
const MAX_TURNS: f64 = 200.0;
/// Faces along a path are numbered from this many times their piece of path, which leaves room for `MAX_TURNS`.
const PER_PIECE: u32 = 1000;
/// More pieces than this in one stretch between knots means the motion isn't smooth there.
const MAX_CELLS: usize = 1500;

/// What a sweep does besides carrying its profile along square to the path.
#[derive(Clone, Copy, Default)]
pub struct SweepOptions<'a> {
    /// The profile only slides, and never turns with the path.
    pub keep_orientation: bool,
    /// How far the profile turns about the path from start to end, in radians, right-handed about the way it goes, evenly by
    /// length.
    pub twist: f64,
    /// A curve beside the path that one point of the profile's outline runs along: the profile turns about the path and
    /// grows or shrinks evenly to stay on it.
    pub guide: Option<&'a [PathPiece]>,
    /// A surface the path lies on: the profile keeps its angle to it.
    pub face: Option<&'a Surface>,
}

/// An affine map from the profile's plane into space: `(x, y)` goes to `o + u x + v y`.
#[derive(Clone, Copy, Debug)]
struct Section {
    o: Vec3,
    u: Vec3,
    v: Vec3,
}

impl Section {
    fn at(&self, q: Vec2) -> Vec3 {
        self.o + self.u * q.x + self.v * q.y
    }

    fn moved(&self, d: Vec3) -> Section {
        Section { o: self.o + d, ..*self }
    }

    fn turned(&self, about: Vec3, axis: Vec3, angle: f64) -> Section {
        let r = Frame::rotation(about, axis, angle);
        Section { o: r.to_world(self.o), u: r.dir_to_world(self.u), v: r.dir_to_world(self.v) }
    }

    fn normal(&self) -> Vec3 {
        self.u.cross(self.v).normalized()
    }

    fn frame(&self) -> Frame {
        let (x, z) = (self.u.normalized(), self.normal());
        Frame { origin: self.o, x, y: z.cross(x), z }
    }

    /// Slid along `d` onto the plane through `p` with normal `n`.
    fn slid_onto(&self, d: Vec3, p: Vec3, n: Vec3) -> Section {
        let by = d / d.dot(n);
        Section { o: self.o - by * (self.o - p).dot(n), u: self.u - by * self.u.dot(n), v: self.v - by * self.v.dot(n) }
    }

    fn plus(&self, o: &Section, s: f64) -> Section {
        Section { o: self.o + o.o * s, u: self.u + o.u * s, v: self.v + o.v * s }
    }

    fn scaled(&self, s: f64) -> Section {
        Section { o: self.o * s, u: self.u * s, v: self.v * s }
    }

    /// Where on it a point is, and how far off its plane.
    fn locate(&self, p: Vec3) -> (Vec2, f64) {
        let n = self.u.cross(self.v);
        let area = n.norm2();
        let r = p - self.o;
        (v2(r.cross(self.v).dot(n) / area, self.u.cross(r).dot(n) / area), r.dot(n) / area.sqrt())
    }
}

/// A rational Bezier piece of a motion: sections as control points, with their weights.
#[derive(Clone, Debug)]
struct Cell {
    a: f64,
    b: f64,
    control: Vec<(f64, Section)>,
}

/// How a section goes along one leg, by the leg's `s`, a little past its ends too.
#[derive(Clone, Debug)]
enum Motion {
    Slide(Section, Section),
    Turn { from: Section, center: Vec3, axis: Vec3, angle: f64 },
    Cells(Vec<Cell>),
}

impl Motion {
    fn at(&self, s: f64) -> Section {
        match self {
            Motion::Slide(a, b) => a.scaled(1.0 - s).plus(b, s),
            Motion::Turn { from, center, axis, angle } => from.turned(*center, *axis, angle * s),
            Motion::Cells(cells) => {
                let c = &cells[cells.partition_point(|c| c.b < s).min(cells.len() - 1)];
                let f = (s - c.a) / (c.b - c.a);
                let mut work: Vec<(f64, Section)> = c.control.iter().map(|(w, m)| (*w, m.scaled(*w))).collect();
                while work.len() > 1 {
                    for i in 0..work.len() - 1 {
                        let (p, q) = (work[i], work[i + 1]);
                        work[i] = (p.0 + (q.0 - p.0) * f, p.1.scaled(1.0 - f).plus(&q.1, f));
                    }
                    work.pop();
                }
                work[0].1.scaled(1.0 / work[0].0)
            }
        }
    }

    /// How fast a point goes, by `s`.
    fn speed(&self, q: Vec2, s: f64) -> Vec3 {
        match self {
            Motion::Slide(a, b) => b.at(q) - a.at(q),
            Motion::Turn { center, axis, angle, .. } => axis.cross(self.at(s).at(q) - *center) * *angle,
            Motion::Cells(_) => {
                let h = 1e-6;
                (self.at(s + h).at(q) - self.at(s - h).at(q)) / (2.0 * h)
            }
        }
    }

    /// As pieces from `lo` to `hi`, for a patch.
    fn cells(&self, lo: f64, hi: f64) -> Vec<Cell> {
        match self {
            Motion::Slide(..) => vec![Cell { a: lo, b: hi, control: vec![(1.0, self.at(lo)), (1.0, self.at(hi))] }],
            Motion::Turn { center, axis, angle, .. } => {
                let n = ((angle * (hi - lo) / (PI / 2.0)) - 1e-9).ceil().max(1.0) as usize;
                let stop = |i: usize| lo + (hi - lo) * i as f64 / n as f64;
                (0..n)
                    .map(|i| {
                        let (a, b) = (stop(i), stop(i + 1));
                        let half = (angle * (b - a) / 2.0).cos();
                        // Halfway round and out to where the tangents at both ends meet.
                        let m = self.at((a + b) / 2.0);
                        let out = |v: Vec3| v + (v - *axis * v.dot(*axis)) * (1.0 / half - 1.0);
                        let middle = Section { o: *center + out(m.o - *center), u: out(m.u), v: out(m.v) };
                        Cell { a, b, control: vec![(1.0, self.at(a)), (half, middle), (1.0, self.at(b))] }
                    })
                    .collect()
            }
            Motion::Cells(cells) => cells.clone(),
        }
    }
}

/// The outline as points, for measuring how far it reaches and whether it runs into itself.
struct Outline {
    points: Vec<Vec2>,
    lo: Vec2,
    hi: Vec2,
}

impl Outline {
    fn of(wire: &Wire) -> Outline {
        let mut points = Vec::new();
        for seg in &wire.segs {
            let steps = match &seg.geom {
                SegGeom::Line { .. } => 4,
                SegGeom::Arc { a0, a1, .. } => (((a1 - a0).abs() / (PI / 64.0)).ceil() as usize).max(2),
                SegGeom::Spline(c) => 48 * c.bezier_spans().len(),
            };
            points.extend((0..steps).map(|i| seg.at(i as f64 / steps as f64)));
        }
        let lo = points.iter().fold(points[0], |m, p| v2(m.x.min(p.x), m.y.min(p.y)));
        let hi = points.iter().fold(points[0], |m, p| v2(m.x.max(p.x), m.y.max(p.y)));
        Outline { points, lo, hi }
    }

    /// The corners of a box that holds it, a little larger as chords cut arcs short.
    fn corners(&self) -> [Vec2; 4] {
        let m = (self.hi - self.lo) * 0.01;
        let (lo, hi) = (self.lo - m, self.hi + m);
        [lo, v2(hi.x, lo.y), hi, v2(lo.x, hi.y)]
    }

    /// The least of `f`, which is linear, over the outline: where, and how much.
    fn least(&self, f: impl Fn(Vec2) -> f64) -> (Vec2, f64) {
        self.points.iter().map(|q| (*q, f(*q))).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap()
    }

    fn holds(&self, q: Vec2) -> bool {
        let mut odd = false;
        let mut near = f64::INFINITY;
        for i in 0..self.points.len() {
            let (a, b) = (self.points[i], self.points[(i + 1) % self.points.len()]);
            if (a.y > q.y) != (b.y > q.y) && q.x < a.x + (q.y - a.y) / (b.y - a.y) * (b.x - a.x) {
                odd = !odd;
            }
            let d = b - a;
            let t = if d.dot(d) > 0.0 { ((q - a).dot(d) / d.dot(d)).clamp(0.0, 1.0) } else { 0.0 };
            near = near.min((a + d * t - q).norm());
        }
        odd || near < 10.0 * MIN_FEATURE
    }
}

fn refuse(why: String) -> Error {
    Error::InvalidInput(format!("sweeping along that path: {why}"))
}

fn too_tight(leg: &Leg, s: f64, near: f64) -> Error {
    let at = place(leg.point(s));
    Error::InvalidProfile(match leg.bend(s, near) {
        Some((r, _)) => format!("sweeping along that path: the bend at {at} is too tight. Its radius there is {r:.4}, and the profile reaches as far as its center, so it would fold through itself"),
        None => format!("sweeping along that path: at {at} the profile lies along the path rather than across it, so it would fold through itself"),
    })
}

// ----- The motion along a curved leg -----

/// The unit direction of travel and its first two derivatives.
fn directions(d: &[Vec3; 4]) -> [Vec3; 3] {
    let speed = d[1].norm();
    let t = d[1] / speed;
    let t1 = (d[2] - t * d[2].dot(t)) / speed;
    let (s1, s2) = (d[2].dot(t), d[3].dot(t) + d[2].dot(t1));
    [t, t1, (d[3] - t * s2 - t1 * (2.0 * s1)) / speed]
}

/// Carries a direction across the path from `a` to `b` without spinning it, and the length gone. Fourth-order steps.
fn carried(leg: &Leg, mut x: Vec3, a: f64, b: f64, steps: usize, near: f64) -> (Vec3, f64) {
    let h = (b - a) / steps as f64;
    let mut length = 0.0;
    for i in 0..steps {
        let s = a + h * i as f64;
        let at = |s: f64| {
            let d = leg.derivatives(s, near);
            let [t, t1, _] = directions(&d);
            (t, t1, d[1].norm())
        };
        let (p, m, q) = (at(s), at(s + h / 2.0), at(s + h));
        let rate = |x: Vec3, k: &(Vec3, Vec3, f64)| -(k.0 * x.dot(k.1));
        let k1 = rate(x, &p);
        let k2 = rate(x + k1 * (h / 2.0), &m);
        let k3 = rate(x + k2 * (h / 2.0), &m);
        let k4 = rate(x + k3 * h, &q);
        x = x + (k1 + (k2 + k3) * 2.0 + k4) * (h / 6.0);
        x = (x - q.0 * x.dot(q.0)).normalized();
        length += (p.2 + 4.0 * m.2 + q.2) * h / 6.0;
    }
    (x, length)
}

/// Enough steps to carry a direction along this much of a leg to well within the fit.
fn steps_for(leg: &Leg, a: f64, b: f64, near: f64) -> usize {
    let mut turning = 0.0;
    for i in 0..16 {
        let d = leg.derivatives(a + (b - a) * (i as f64 + 0.5) / 16.0, near);
        turning += directions(&d)[1].norm() * (b - a).abs() / 16.0;
    }
    ((turning / 0.01).ceil() as usize).clamp(16, 100_000)
}

/// Turning and growing in the plane across the path, as a complex number with two derivatives by `s`.
type Spin = [Vec2; 3];

fn times(a: Vec2, b: Vec2) -> Vec2 {
    v2(a.x * b.x - a.y * b.y, a.x * b.y + a.y * b.x)
}

/// What turns the profile about the path besides the frame that carries it.
enum Turning<'a> {
    None,
    /// Radians for each unit of length.
    Even(f64),
    Guide { route: &'a Route, leg: usize, at: f64 },
    Face(&'a Surface),
}

/// The frame's two directions across the path, with their derivatives.
struct Across {
    x: [Vec3; 3],
    y: [Vec3; 3],
}

fn across(x: Vec3, t: &[Vec3; 3]) -> Across {
    let rates = |x: Vec3| {
        let x1 = -(t[0] * x.dot(t[1]));
        [x, x1, -(t[0] * (x1.dot(t[1]) + x.dot(t[2])) + t[1] * x.dot(t[1]))]
    };
    Across { x: rates(x), y: rates(t[0].cross(x)) }
}

/// A vector and its derivatives seen in that frame.
fn seen(r: &[Vec3; 3], f: &Across) -> Spin {
    let part = |e: &[Vec3; 3]| [r[0].dot(e[0]), r[1].dot(e[0]) + r[0].dot(e[1]), r[2].dot(e[0]) + 2.0 * r[1].dot(e[1]) + r[0].dot(e[2])];
    let (a, b) = (part(&f.x), part(&f.y));
    [v2(a[0], b[0]), v2(a[1], b[1]), v2(a[2], b[2])]
}

impl Turning<'_> {
    fn is_none(&self) -> bool {
        matches!(self, Turning::None)
    }

    /// Where the guide, face or twist points at `s`, not yet compared with where it pointed at the start of the leg.
    /// `length` is how far along the leg that is.
    fn points(&mut self, leg: &Leg, s: f64, near: f64, d: &[Vec3; 4], t: &[Vec3; 3], frame: &Across, length: f64) -> Result<Spin> {
        match self {
            Turning::None => Ok([v2(1.0, 0.0), v2(0.0, 0.0), v2(0.0, 0.0)]),
            Turning::Even(rate) => {
                let speed = d[1].norm();
                let (w, a, b) = (*rate * length, *rate * speed, *rate * d[2].dot(t[0]));
                let on = v2(w.cos(), w.sin());
                let side = v2(-w.sin(), w.cos());
                Ok([on, side * a, side * b - on * (a * a)])
            }
            Turning::Guide { route, leg: k, at } => {
                // Where the guide crosses the plane across the path: (g - c) . t = 0, followed from where it last did.
                let lost = |why: &str| refuse(format!("the guide {why} where the path is at {}", place(d[0])));
                for _ in 0..200 {
                    let g = route.legs[*k].derivatives(*at, *at);
                    let along = g[1].dot(t[0]);
                    if !(along > 1e-3 * g[1].norm()) {
                        return Err(lost("turns back or runs across the path"));
                    }
                    let step = -(g[0] - d[0]).dot(t[0]) / along;
                    let next = *at + step.clamp(-0.1, 0.1);
                    let n = route.legs.len();
                    if next > 1.0 && (*k + 1 < n || route.closed) {
                        *k = (*k + 1) % n;
                        *at = 0.0;
                        continue;
                    }
                    if next < 0.0 && (*k > 0 || route.closed) && step < -1e-12 {
                        *k = (*k + n - 1) % n;
                        *at = 1.0;
                        continue;
                    }
                    *at = next;
                    if step.abs() < 1e-14 || (step.abs() < 1e-11 && next != *at + step) {
                        break;
                    }
                }
                let g = route.legs[*k].derivatives(*at, *at);
                if (g[0] - d[0]).dot(t[0]).abs() > 1e-8 * (1.0 + g[1].norm()) || *at > 1.0 + 1e-7 || *at < -1e-7 {
                    return Err(lost("doesn't reach"));
                }
                // Its derivatives by `s`, from differentiating that condition twice.
                let r = g[0] - d[0];
                let along = g[1].dot(t[0]);
                let k1 = (d[1].dot(t[0]) - r.dot(t[1])) / along;
                let r1 = g[1] * k1 - d[1];
                let known = g[2] * (k1 * k1) - d[2];
                let k2 = -(known.dot(t[0]) + 2.0 * r1.dot(t[1]) + r.dot(t[2])) / along;
                Ok(seen(&[r, r1, known + g[1] * k2], frame))
            }
            Turning::Face(surface) => {
                let here = surface.project(d[0]);
                if here.dist(d[0]) > 1e-5 {
                    return Err(refuse(format!("the path is {:.2e} off the face it should keep to at {}", here.dist(d[0]), place(d[0]))));
                }
                // The normal's derivatives from five of it, on the side that stays within the leg.
                let h = if s < 0.5 { 1e-3 } else { -1e-3 };
                let n: Vec<Vec3> = (0..5).map(|i| surface.normal(leg.derivatives(s + h * i as f64, near)[0])).collect();
                let sum = |w: [f64; 5]| n.iter().zip(w).fold(Vec3::ZERO, |m, (v, w)| m + *v * w);
                let n1 = sum([-25.0, 48.0, -36.0, 16.0, -3.0]) / (12.0 * h);
                let n2 = sum([35.0, -104.0, 114.0, -56.0, 11.0]) / (12.0 * h * h);
                let z = seen(&[n[0], n1, n2], frame);
                // Only its direction counts.
                let r = z[0].norm();
                if !(r > 1e-3) {
                    return Err(refuse(format!("the path runs straight out of the face it should keep to at {}", place(d[0]))));
                }
                let r1 = z[0].dot(z[1]) / r;
                let r2 = (z[1].dot(z[1]) + z[0].dot(z[2]) - r1 * r1) / r;
                let e = z[0] * (1.0 / r);
                let e1 = (z[1] - e * r1) * (1.0 / r);
                Ok([e, e1, (z[2] - e * r2 - e1 * (2.0 * r1)) * (1.0 / r)])
            }
        }
    }
}

/// The profile's axes in the moving frame at the start of a leg: across the path as complex numbers, and along it.
struct Held {
    parts: [(Vec2, f64); 3],
}

impl Held {
    fn of(section: &Section, c: Vec3, x: Vec3, t: Vec3) -> Held {
        let y = t.cross(x);
        let see = |v: Vec3| (v2(v.dot(x), v.dot(y)), v.dot(t));
        Held { parts: [see(section.o - c), see(section.u), see(section.v)] }
    }

    /// The section and its derivatives, turned and grown by `g`.
    fn carried(&self, d: &[Vec3; 4], t: &[Vec3; 3], frame: &Across, g: &Spin) -> [Section; 3] {
        let size = g[0].norm();
        let l1 = g[0].dot(g[1]) / size;
        let l2 = (g[1].dot(g[1]) + g[0].dot(g[2]) - l1 * l1) / size;
        let of = |k: usize| -> [Vec3; 3] {
            let (z, w) = self.parts[k];
            let [a, a1, a2] = [times(g[0], z), times(g[1], z), times(g[2], z)];
            let (x, y) = (&frame.x, &frame.y);
            [
                x[0] * a.x + y[0] * a.y + t[0] * (w * size),
                x[0] * a1.x + x[1] * a.x + y[0] * a1.y + y[1] * a.y + t[0] * (w * l1) + t[1] * (w * size),
                x[0] * a2.x + x[1] * (2.0 * a1.x) + x[2] * a.x + y[0] * a2.y + y[1] * (2.0 * a1.y) + y[2] * a.y
                    + t[0] * (w * l2)
                    + t[1] * (2.0 * w * l1)
                    + t[2] * (w * size),
            ]
        };
        let (o, u, v) = (of(0), of(1), of(2));
        [0, 1, 2].map(|k| Section { o: d[k] + o[k], u: u[k], v: v[k] })
    }
}

/// What a point along a leg being fitted knows.
struct Stop {
    x: Vec3,
    length: f64,
    section: [Section; 3],
}

/// Fits the motion along a leg from `lo` to `hi`, where the section at 0 is `enter`. Cuts it at its breaks and at `more`, and
/// moves it evenly over by `close` as it goes, which is how a ring takes out the hair its path's joints are off by.
#[allow(clippy::too_many_arguments)]
fn fitted(leg: &Leg, enter: &Section, turning: &mut Turning, outline: &Outline, lo: f64, hi: f64, more: &[f64], close: Option<Section>) -> Result<Vec<Cell>> {
    let mut breaks: Vec<f64> = leg.breaks();
    let last = breaks.len() - 1;
    (breaks[0], breaks[last]) = (lo, hi);
    breaks.extend(more.iter().copied().filter(|b| *b > lo + 1e-9 && *b < hi - 1e-9));
    breaks.sort_by(f64::total_cmp);
    breaks.dedup_by(|a, b| (*a - *b).abs() < 1e-9);

    let first = (breaks[0] + breaks[1]) / 2.0;
    let d0 = leg.derivatives(0.0, first);
    let t0 = directions(&d0);
    let x0 = t0[0].any_perpendicular();
    let held = Held::of(enter, d0[0], x0, t0[0]);
    let z0 = turning.points(leg, 0.0, first, &d0, &t0, &across(x0, &t0), 0.0)?[0];
    if !(z0.norm() > MIN_FEATURE) {
        return Err(refuse(format!("the guide touches the path at {}, so it can't say which way the profile faces", place(d0[0]))));
    }
    let undo = v2(z0.x, -z0.y) * (1.0 / z0.dot(z0));
    let corners = outline.corners();

    let stop_at = |turning: &mut Turning, s: f64, near: f64, x: Vec3, length: f64| -> Result<Stop> {
        let d = leg.derivatives(s, near);
        let t = directions(&d);
        let frame = across(x, &t);
        let g = turning.points(leg, s, near, &d, &t, &frame, length)?.map(|z| times(z, undo));
        let mut section = held.carried(&d, &t, &frame, &g);
        if let Some(by) = &close {
            // From nothing to all of it, with no speed or change of speed at either end.
            let c = s.clamp(0.0, 1.0);
            let ease = [c * c * c * (10.0 - 15.0 * c + 6.0 * c * c), 30.0 * c * c * (1.0 - c) * (1.0 - c), 60.0 * c * (1.0 - c) * (1.0 - 2.0 * c)];
            for (part, share) in section.iter_mut().zip(ease) {
                *part = part.plus(by, share);
            }
        }
        // Every point of the profile has to move forward, or it folds.
        let n = section[0].normal();
        let (_, least) = outline.least(|q| section[1].at(q).dot(n));
        if !(least > FOLD * d[1].norm()) {
            return Err(too_tight(leg, s, near));
        }
        Ok(Stop { x, length, section })
    };

    // An extension back before the start is carried back to its own start first.
    let (mut x, mut length) = (x0, 0.0);
    if lo != 0.0 {
        let back = carried(leg, x, 0.0, lo, steps_for(leg, 0.0, lo, first), first);
        (x, length) = back;
    }
    let mut out: Vec<Cell> = Vec::new();
    for w in breaks.windows(2) {
        let near = (w[0] + w[1]) / 2.0;
        let mut count = 1;
        let saved = match turning {
            Turning::Guide { leg, at, .. } => Some((*leg, *at)),
            _ => None,
        };
        let (cells, end) = loop {
            if let (Turning::Guide { leg, at, .. }, Some(s)) = (&mut *turning, saved) {
                (*leg, *at) = s;
            }
            let stop = |i: usize| if i == count { w[1] } else { w[0] + (w[1] - w[0]) * i as f64 / count as f64 };
            let mut here = stop_at(turning, w[0], near, x, length)?;
            let mut cells = Vec::with_capacity(count);
            let mut worst = 0.0f64;
            for i in 0..count {
                let (a, b) = (stop(i), stop(i + 1));
                const LOOKS: usize = 8;
                let steps = steps_for(leg, a, b, near).div_ceil(LOOKS).max(2);
                let mut looked = Vec::with_capacity(LOOKS);
                let (mut x, mut length) = (here.x, here.length);
                for k in 0..LOOKS {
                    let at = |k: usize| if k == LOOKS { b } else { a + (b - a) * k as f64 / LOOKS as f64 };
                    let (nx, dl) = carried(leg, x, at(k), at(k + 1), steps, near);
                    (x, length) = (nx, length + dl);
                    looked.push((at(k + 1), stop_at(turning, at(k + 1), near, x, length)?));
                }
                let next = looked.pop().unwrap().1;
                let h = b - a;
                let (p, q) = (&here.section, &next.section);
                let control = vec![
                    (1.0, p[0]),
                    (1.0, p[0].plus(&p[1], h / 5.0)),
                    (1.0, p[0].plus(&p[1], h * 2.0 / 5.0).plus(&p[2], h * h / 20.0)),
                    (1.0, q[0].plus(&q[1], -h * 2.0 / 5.0).plus(&q[2], h * h / 20.0)),
                    (1.0, q[0].plus(&q[1], -h / 5.0)),
                    (1.0, q[0]),
                ];
                let cell = [Cell { a, b, control }];
                let fit = Motion::Cells(cell.to_vec());
                for (s, truth) in &looked {
                    let m = fit.at(*s);
                    for c in corners {
                        worst = worst.max(m.at(c).dist(truth.section[0].at(c)));
                    }
                }
                cells.extend(cell);
                here = next;
            }
            // The looks miss the very worst place between them by a few percent.
            if worst <= 0.9 * FIT {
                break (cells, here);
            }
            let more = (count as f64 * (worst / (0.9 * FIT)).powf(1.0 / 6.0) * 1.05).ceil() as usize;
            count = more.max(count + 1);
            if count > MAX_CELLS {
                return Err(refuse(format!("the profile's motion isn't smooth enough to follow to {FIT:e} near {}", place(leg.point(near)))));
            }
        };
        out.extend(cells);
        (x, length) = (end.x, end.length);
    }
    Ok(out)
}

/// A curve sliding along a path as rational pieces, exactly: the profile keeps its orientation.
fn slid(leg: &Leg, enter: &Section) -> Vec<Cell> {
    let start = leg.start();
    let move_to = |p: Vec3| enter.moved(p - start);
    match &leg.kind {
        Kind::Line { from, to } => vec![Cell { a: 0.0, b: 1.0, control: vec![(1.0, move_to(*from)), (1.0, move_to(*to))] }],
        Kind::Arc { center, axis, from, angle } => {
            let point = Section { o: *from, u: Vec3::ZERO, v: Vec3::ZERO };
            let turn = Motion::Turn { from: point, center: *center, axis: *axis, angle: *angle };
            turn.cells(0.0, 1.0).into_iter().map(|c| Cell { control: c.control.iter().map(|(w, s)| (*w, move_to(s.o))).collect(), ..c }).collect()
        }
        Kind::Free(spans) => {
            let degree = spans.iter().map(|s| s.2.len() - 1).max().unwrap();
            spans
                .iter()
                .map(|(a, b, h)| {
                    let mut h = h.clone();
                    while h.len() - 1 < degree {
                        h = elevate(&h);
                    }
                    Cell { a: *a, b: *b, control: h.iter().map(|q| (q.w, move_to(q.point()))).collect() }
                })
                .collect()
        }
    }
}

// ----- Building -----

/// A stretch of the sweep along one leg.
struct Stretch {
    leg: Leg,
    /// The section where the leg starts, before any mitre.
    enter: Section,
    motion: Motion,
    /// How far along each point of the profile goes from and to, where a curved mitre cuts it, as functions of the profile.
    low: Option<Arc<Mitre>>,
    high: Option<Arc<Mitre>>,
    /// What a ring's last fitted leg takes out: see `fitted`.
    close: Option<Section>,
    /// The motion's own range, which reaches past the leg where a mitre needs it to.
    range: (f64, f64),
}

/// A corner beside a curved piece: where the lines a point runs along on the two sides of it cross.
struct Mitre {
    before: Motion,
    after: Motion,
    /// The profile's point on the path itself, from which every other is reached.
    middle: Vec2,
    size: f64,
}

impl Mitre {
    /// How far along each side a point goes, and where that is.
    fn meet(&self, q: Vec2) -> Option<(f64, f64, Vec3)> {
        let (mut s, mut r) = (1.0, 0.0);
        const STEPS: usize = 12;
        for k in 1..=STEPS {
            let p = self.middle + (q - self.middle) * (k as f64 / STEPS as f64);
            let mut done = false;
            for _ in 0..40 {
                let (a, b) = (self.before.at(s).at(p), self.after.at(r).at(p));
                let (da, db) = (self.before.speed(p, s), self.after.speed(p, r));
                // a + da x = b + db y, as nearly as can be.
                let e = b - a;
                let (aa, ab, bb) = (da.norm2(), da.dot(db), db.norm2());
                let det = aa * bb - ab * ab;
                if !(det > 1e-10 * aa * bb) {
                    return None;
                }
                let (ea, eb) = (e.dot(da), e.dot(db));
                let x = (ea * bb - eb * ab) / det;
                let y = (ea * ab - eb * aa) / det;
                s += x.clamp(-0.5, 0.5);
                r += y.clamp(-0.5, 0.5);
                if x.abs() < 1e-13 && y.abs() < 1e-13 || (x.abs() < 1e-10 && y.abs() < 1e-10 && done) {
                    break;
                }
                done = x.abs() < 1e-10 && y.abs() < 1e-10;
            }
        }
        let (a, b) = (self.before.at(s).at(q), self.after.at(r).at(q));
        (a.dist(b) <= 1e-8 * self.size.max(1.0)).then(|| (s, r, (a + b) / 2.0))
    }
}

/// A profile's segment as a rational curve in its plane: degree, knots and control points.
struct Strip {
    degree: usize,
    knots: Vec<f64>,
    control: Vec<(Vec2, f64)>,
}

impl Strip {
    fn of(seg: &Seg) -> Result<Strip> {
        let spline = match &seg.geom {
            SegGeom::Line { a, b } => return Ok(Strip { degree: 1, knots: vec![0.0, 0.0, 1.0, 1.0], control: vec![(*a, 1.0), (*b, 1.0)] }),
            SegGeom::Arc { center, radius, a0, a1 } => Spline::ellipse_arc(v3(center.x, center.y, 0.0), Vec3::X, Vec3::Y, *radius, *radius, *a0, *a1)?,
            SegGeom::Spline(c) => (**c).clone(),
        };
        let control = spline.points().iter().zip(spline.weights()).map(|(p, w)| (v2(p.x, p.y), *w)).collect();
        Ok(Strip { degree: spline.degree(), knots: spline.knots().to_vec(), control })
    }
}

/// Knots for pieces put end to end, each a knot repeated as often as the degree.
fn knots_of(cells: &[Cell]) -> (usize, Vec<f64>) {
    let degree = cells[0].control.len() - 1;
    let mut knots = vec![cells[0].a; degree + 1];
    for c in &cells[1..] {
        knots.extend(vec![c.a; degree]);
    }
    knots.extend(vec![cells[cells.len() - 1].b; degree + 1]);
    (degree, knots)
}

/// Where one point of the profile goes, as control points.
fn trail(cells: &[Cell], q: Vec2, weight: f64) -> Vec<Hom> {
    let mut out = Vec::new();
    for (k, c) in cells.iter().enumerate() {
        out.extend(c.control.iter().skip(usize::from(k > 0)).map(|(w, s)| Hom::of(s.at(q), w * weight)));
    }
    out
}

/// A segment of the profile in space on a section, with its parameters at the start and end. A circle comes out an ellipse on a
/// mitre's plane.
fn lifted(seg: &Seg, s: &Section) -> (Curve, f64, f64) {
    match &seg.geom {
        SegGeom::Line { a, b } => {
            let (p, q) = (s.at(*a), s.at(*b));
            (Curve::line_through(p, q), 0.0, p.dist(q))
        }
        SegGeom::Arc { center, radius, a0, a1 } => {
            let (u, v) = (s.u * *radius, s.v * *radius);
            let origin = s.at(*center);
            let z = u.cross(v).normalized();
            let (uu, vv, uv) = (u.norm2(), v.norm2(), u.dot(v));
            if (uu - vv).abs() <= 1e-11 * uu && uv.abs() <= 1e-11 * uu {
                let x = u.normalized();
                return (Curve::Circle { frame: Frame { origin, x, y: z.cross(x), z }, radius: u.norm() }, *a0, *a1);
            }
            // The longest reach is at this angle, and the shortest square to it.
            let turn = 0.5 * (2.0 * uv).atan2(uu - vv);
            let major = u * turn.cos() + v * turn.sin();
            let minor = v * turn.cos() - u * turn.sin();
            let x = major.normalized();
            (Curve::Ellipse { frame: Frame { origin, x, y: z.cross(x), z }, major: major.norm(), minor: minor.norm() }, a0 - turn, a1 - turn)
        }
        SegGeom::Spline(c) => {
            let (t0, t1) = c.domain();
            (Curve::Spline(Arc::new(c.mapped(|p| s.at(v2(p.x, p.y))))), t0, t1)
        }
    }
}

/// A smooth curve through where a curved mitre puts a segment's points, within a tenth of the fit of all of them.
fn mitred_edge(seg: &Seg, mitre: &Mitre) -> Result<(Curve, f64, f64)> {
    let lost = || refuse("a corner beside a curve couldn't be mitred: the profile's edges don't meet across it".into());
    let at = |f: f64| mitre.meet(seg.at(f)).map(|m| m.2).ok_or_else(lost);
    let (a, b, middle) = (at(0.0)?, at(1.0)?, at(0.37)?);
    let (ends, along) = (a.dist(b), (b - a).normalized());
    let off = |p: Vec3| (p - a).cross(along).norm();
    if ends > MIN_FEATURE && off(middle) < 1e-10 * ends.max(1.0) {
        let line = [0.1, 0.25, 0.5, 0.75, 0.9].iter().map(|f| at(*f).map(off)).collect::<Result<Vec<f64>>>()?;
        if line.iter().all(|d| *d < 1e-10 * ends.max(1.0)) {
            return Ok((Curve::line_through(a, b), 0.0, ends));
        }
    }
    // It's only as smooth as the segment, so it's fitted between that one's knots.
    let mut breaks = vec![0.0];
    if let SegGeom::Spline(c) = &seg.geom {
        let (t0, t1) = c.domain();
        breaks.extend(c.breaks_between(t0, t1).iter().map(|t| (t - t0) / (t1 - t0)));
    }
    breaks.push(1.0);
    let degree = 5;
    let mut knots = vec![0.0; degree + 1];
    let mut points: Vec<Vec3> = Vec::new();
    for w in breaks.windows(2) {
        let mut fitted = false;
        for count in [8usize, 16, 32, 64, 128] {
            let params: Vec<f64> = (0..=count).map(|i| if i == count { w[1] } else { w[0] + (w[1] - w[0]) * i as f64 / count as f64 }).collect();
            let through = params.iter().map(|f| Ok(Hom::of(at(*f)?, 1.0))).collect::<Result<Vec<Hom>>>()?;
            let inner: Vec<f64> = (1..count + 1 - degree).map(|j| params[j..j + degree].iter().sum::<f64>() / degree as f64).collect();
            let own = [vec![w[0]; degree + 1], inner.clone(), vec![w[1]; degree + 1]].concat();
            let solved: Vec<Vec3> = Collocation::new(&params, degree, &own).ok_or_else(lost)?.solve(&through).iter().map(|h| h.a).collect();
            let piece = Spline::new(degree, own, solved.clone(), vec![1.0; count + 1])?;
            let mut worst = 0.0f64;
            for v in params.windows(2) {
                for f in [0.3, 0.5, 0.7] {
                    let f = v[0] + (v[1] - v[0]) * f;
                    worst = worst.max(piece.eval(f).dist(at(f)?));
                }
            }
            if worst <= 0.1 * FIT {
                knots.extend(inner);
                knots.extend(vec![w[1]; degree]);
                points.extend(&solved[usize::from(!points.is_empty())..]);
                fitted = true;
                break;
            }
        }
        if !fitted {
            return Err(lost());
        }
    }
    knots.push(1.0);
    let weights = vec![1.0; points.len()];
    Ok((Curve::Spline(Arc::new(Spline::new(degree, knots, points, weights)?)), 0.0, 1.0))
}

/// Sweeps a profile drawn in `frame`'s plane along a path in space, given as pieces in any order and either way round. It
/// goes from the end of the path in its plane, or for a closed path from where that crosses the plane nearest the profile,
/// and is carried along at the angle to the path it was drawn at. Lines and arcs give exact surfaces, and splines are
/// fitted within `FIT`. Corners are mitred. A sweep that would fold or run into itself is refused, saying where.
pub fn sweep_path(profile: &Profile, frame: &Frame, pieces: &[PathPiece], options: &SweepOptions, feature: u32) -> Result<Body> {
    profile.validate()?;
    let outline = Outline::of(&profile.outer);
    let middle = {
        let sum = outline.points.iter().fold(v2(0.0, 0.0), |m, p| m + *p);
        let m = sum * (1.0 / outline.points.len() as f64);
        frame.point(m.x, m.y, 0.0)
    };
    if !options.twist.is_finite() || options.twist.abs() > MAX_TURNS * TAU {
        return Err(refuse(format!("a twist can be at most {MAX_TURNS} turns, not {:.3}", options.twist / TAU)));
    }
    let twisted = options.twist.abs() > 1e-12;
    let asked = [options.keep_orientation, twisted, options.guide.is_some(), options.face.is_some()];
    if asked.iter().filter(|a| **a).count() > 1 {
        return Err(refuse("keeping the profile's orientation, twisting it, following a guide and keeping to a face each say how the profile turns, so only one can be asked for".into()));
    }
    let mut route = Route::of(pieces, "sweeping along that path")?.started_at(frame.origin, frame.z, middle)?;
    let plain = asked.iter().all(|a| !a);

    // Smooth lines and arcs square to the profile are what `sweep_along` has always made.
    let heading = route.legs[0].tangent(0.0);
    let joints = if route.closed { route.legs.len() } else { route.legs.len() + 1 };
    let corners: Vec<f64> = (0..joints).map(|j| route.corner(j)).collect();
    let cornered = corners.iter().any(|c| *c > 0.0);
    let curves: Option<Vec<PathCurve>> = pieces
        .iter()
        .map(|p| match p {
            PathPiece::Line { from, to } => Some(PathCurve::Line { from: *from, to: *to }),
            PathPiece::Arc { center, axis, from, angle } => Some(PathCurve::Arc { center: *center, axis: *axis, from: *from, angle: *angle }),
            PathPiece::Spline(_) => None,
        })
        .collect();
    if let (Some(curves), true, false) = (&curves, plain, cornered) {
        if heading.dot(frame.z).abs() >= 1.0 - 1e-9 {
            return sweep_along(profile, frame, curves, feature);
        }
    }

    // The profile as seen from behind, looking along the path.
    let ahead = heading.dot(frame.z) > 0.0;
    let flipped;
    let (profile, start) = if ahead {
        (profile, Section { o: frame.origin, u: frame.x, v: frame.y })
    } else {
        flipped = mapped_profile(profile, [[1.0, 0.0], [0.0, -1.0]], v2(0.0, 0.0));
        (&flipped, Section { o: frame.origin, u: frame.x, v: -frame.y })
    };
    let outline = Outline::of(&profile.outer);
    let slant = heading.dot(start.normal());
    if slant < 1e-3 {
        return Err(refuse(format!("it sets off along the profile's plane at {}, {:.3} degrees from it, so the profile would sweep nothing", place(route.legs[0].start()), slant.asin().to_degrees())));
    }
    if cornered && !plain && !options.keep_orientation {
        let j = corners.iter().position(|c| *c > 0.0).unwrap();
        let what = if twisted { "twisting" } else if options.guide.is_some() { "following a guide" } else { "keeping to a face" };
        // A path on a plane keeps to it without any turning, so there it's as plain as any.
        let flat = options.face.is_some_and(|s| matches!(s, Surface::Plane(_)));
        if !flat {
            return Err(refuse(format!(
                "it turns a corner of {:.3} degrees at {}, and the two sides of a corner only match where the profile isn't {what}. Round the corner first",
                corners[j].to_degrees(),
                place(route.legs[j % route.legs.len()].start())
            )));
        }
    }
    if let Some(j) = corners.iter().position(|c| *c > 179f64.to_radians()) {
        return Err(refuse(format!("it turns back on itself at {}", place(route.legs[j % route.legs.len()].start()))));
    }

    let guide = match options.guide {
        Some(g) => Some(guide_route(g, &route, &start, profile)?),
        None => None,
    };
    let mut turning = match (&guide, options.face) {
        (Some((r, leg, at)), _) => Turning::Guide { route: r, leg: *leg, at: *at },
        (None, Some(Surface::Plane(f))) => {
            for leg in &route.legs {
                for i in 0..=16 {
                    let p = leg.point(i as f64 / 16.0);
                    if (p - f.origin).dot(f.z).abs() > 1e-5 {
                        return Err(refuse(format!("the path is {:.2e} off the face it should keep to at {}", (p - f.origin).dot(f.z).abs(), place(p))));
                    }
                }
            }
            Turning::None
        }
        (None, Some(s)) => Turning::Face(s),
        _ => Turning::None,
    };

    // A closed path's frame comes back turned, and any twist has to bring the profile back onto itself.
    if turning.is_none() && !options.keep_orientation && !cornered {
        let mut left = 0.0;
        if route.closed {
            let turns = options.twist / TAU;
            if (turns - turns.round()).abs() > 1e-9 {
                return Err(refuse(format!("round a closed path a twist has to be a whole number of turns, so that the profile meets itself, and {turns:.4} isn't")));
            }
            let t0 = route.legs[0].tangent(0.0);
            let x0 = t0.any_perpendicular();
            let mut x = x0;
            for leg in &route.legs {
                for w in leg.breaks().windows(2) {
                    let near = (w[0] + w[1]) / 2.0;
                    let t = directions(&leg.derivatives(w[0], near))[0];
                    x = (x - t * x.dot(t)).normalized();
                    x = carried(leg, x, w[0], w[1], steps_for(leg, w[0], w[1], near), near).0;
                }
            }
            left = x.dot(t0.cross(x0)).atan2(x.dot(x0));
            if left.abs() < 1e-9 {
                left = 0.0;
            }
        }
        let total = options.twist - left;
        if total != 0.0 {
            turning = Turning::Even(total / route.length());
        }
    } else if route.closed && cornered && !options.keep_orientation {
        // With corners the frame is turned over at each, and nothing may spin along the straight pieces between them.
        let mut x = start.u;
        for (j, leg) in route.legs.iter().enumerate() {
            let t = leg.tangent(0.0);
            if j > 0 {
                let before = route.legs[j - 1].tangent(1.0);
                x = turned_corner(x, before, t);
            }
            for w in leg.breaks().windows(2) {
                let near = (w[0] + w[1]) / 2.0;
                let along = x.dot(t);
                let flat = carried(leg, (x - t * along).normalized(), w[0], w[1], steps_for(leg, w[0], w[1], near), near).0;
                x = flat * (1.0 - along * along).max(0.0).sqrt() + leg.tangent(w[1]) * along;
            }
        }
        x = turned_corner(x, route.legs[route.legs.len() - 1].tangent(1.0), route.legs[0].tangent(0.0));
        let off = angle_between(x, start.u);
        if off > 1e-8 {
            return Err(refuse(format!(
                "it's closed, has corners and isn't flat, and going round it leaves the profile turned by {:.4} degrees from where it started. That could only be taken out by twisting it along the way, and a corner's two sides don't match then. Round the corners first",
                off.to_degrees()
            )));
        }
    }

    // A ring needs two faces a side, an arc's face covers at most half a turn, and a twist is cut at each half turn.
    let mut legs: Vec<Leg> = Vec::new();
    let mut corner_before: Vec<f64> = Vec::new();
    let count = route.legs.len();
    let mut gone = 0.0;
    for (j, leg) in route.legs.iter().enumerate() {
        let next = if route.closed { corners[(j + 1) % count] } else { corners[j + 1] };
        let beside = corners[j] > 0.0 || next > 0.0;
        let mut parts = match &leg.kind {
            Kind::Arc { angle, .. } => {
                let most = if beside { TAU / 3.0 } else { PI };
                ((angle / most - 1e-9).ceil() as usize).max(1)
            }
            _ => 1,
        };
        if route.closed && count == 1 {
            parts = parts.max(2);
        }
        let mut cuts: Vec<f64> = (0..=parts).map(|i| i as f64 / parts as f64).collect();
        let length = leg.length();
        let mut half_turns: Vec<f64> = Vec::new();
        if let (Turning::Even(rate), true) = (&turning, twisted) {
            let each = PI / rate.abs();
            let total = route.length();
            let spare = SHORTEST / rate.abs();
            let mut k = (gone / each).floor() + 1.0;
            while k * each < (gone + length).min(total - spare) {
                half_turns.push(k * each);
                let s = leg.at_length(k * each - gone);
                cuts.retain(|c| *c == 0.0 || *c == 1.0 || (c - s).abs() * length > spare);
                if s * length > spare && (1.0 - s) * length > spare {
                    cuts.push(s);
                }
                k += 1.0;
            }
            cuts.sort_by(f64::total_cmp);
        }
        for (k, w) in cuts.windows(2).enumerate() {
            let mut part = if cuts.len() == 2 { leg.clone() } else { leg.part(w[0], w[1]) };
            // Numbered from the start of its own piece of path, so that what the others do doesn't move its name.
            part.number = j as u32 * PER_PIECE + k as u32;
            corner_before.push(if w[0] == 0.0 { corners[j] } else { 0.0 });
            legs.push(part);
        }
        gone += length;
    }
    route.legs = legs;
    let n = route.legs.len();
    let corner_at = |j: usize| if j == n && !route.closed { 0.0 } else { corner_before[j % n] };

    // The motion along each leg, handing its section on to the next.
    let mut stretches: Vec<Stretch> = Vec::with_capacity(n);
    let mut enter = start;
    // Where the guide was at the start of the last leg fitted.
    let mut guide_from = None;
    for (j, leg) in route.legs.iter().enumerate() {
        if j > 0 && corner_at(j) > 0.0 && !options.keep_orientation {
            enter = turned_section(&enter, leg.start(), route.legs[j - 1].tangent(1.0), leg.tangent(0.0));
        }
        let motion = if options.keep_orientation {
            for w in leg.breaks().windows(2) {
                for i in 0..=48 {
                    let s = w[0] + (w[1] - w[0]) * i as f64 / 48.0;
                    if !(leg.derivatives(s, (w[0] + w[1]) / 2.0)[1].normalized().dot(enter.normal()) > 1e-3) {
                        return Err(refuse(format!("the profile keeps its orientation, and at {} the path runs along the profile's plane or back through it, so it would fold through itself", place(leg.point(s)))));
                    }
                }
            }
            match leg.kind {
                Kind::Line { from, to } => Motion::Slide(enter, enter.moved(to - from)),
                _ => Motion::Cells(slid(leg, &enter)),
            }
        } else {
            match (&leg.kind, turning.is_none()) {
                (Kind::Line { from, to }, true) => Motion::Slide(enter, enter.moved(*to - *from)),
                (Kind::Arc { center, axis, angle, .. }, true) => {
                    let m = Motion::Turn { from: enter, center: *center, axis: *axis, angle: *angle };
                    let speed = leg.derivatives(0.0, 0.0)[1].norm();
                    if !(outline.least(|q| m.speed(q, 0.0).dot(enter.normal())).1 > FOLD * speed) {
                        return Err(too_tight(leg, 0.0, 0.0));
                    }
                    m
                }
                _ => {
                    let more = match &turning {
                        Turning::Guide { route: g, .. } => guide_breaks(g, leg),
                        _ => Vec::new(),
                    };
                    if let Turning::Guide { leg, at, .. } = &turning {
                        guide_from = Some((*leg, *at));
                    }
                    Motion::Cells(fitted(leg, &enter, &mut turning, &outline, 0.0, 1.0, &more, None)?)
                }
            }
        };
        let leave = motion.at(1.0);
        stretches.push(Stretch { leg: leg.clone(), enter, motion, low: None, high: None, range: (0.0, 1.0), close: None });
        enter = leave;
    }
    if route.closed {
        // The section the last leg has to leave with, and by how much it doesn't.
        let first = &stretches[0];
        let mitred = corner_at(0) > 0.0 && !options.keep_orientation;
        let wanted = if mitred { turned_section(&first.enter, first.leg.start(), route.legs[0].tangent(0.0), route.legs[n - 1].tangent(1.0)) } else { first.enter };
        let gap_from = |s: &Section| outline.corners().iter().map(|c| s.at(*c).dist(wanted.at(*c))).fold(0.0, f64::max);
        let mut gap = gap_from(&enter);
        // Joints count as smooth up to a small turn, and those add up. The last leg that's fitted anyway takes that out.
        let reach = outline.corners().iter().map(|c| first.enter.at(*c).dist(first.leg.start())).fold(0.0, f64::max);
        let last = stretches.iter().rposition(|s| matches!(s.motion, Motion::Cells(_)));
        if let (Some(k), true, false) = (last, gap > 1e-10 && gap <= SMOOTH_FREE * reach * n as f64 + route.join, options.keep_orientation) {
            // What's after it is rigid, so it's undone on the way back to it.
            let mut target = wanted;
            for m in (k + 1..n).rev() {
                target = match &stretches[m].motion {
                    Motion::Slide(a, b) => target.moved(a.o - b.o),
                    Motion::Turn { center, axis, angle, .. } => target.turned(*center, *axis, -angle),
                    Motion::Cells(_) => target,
                };
                if corner_at(m) > 0.0 {
                    target = turned_section(&target, stretches[m].leg.start(), route.legs[m].tangent(0.0), route.legs[m - 1].tangent(1.0));
                }
            }
            if let (Turning::Guide { leg, at, .. }, Some(from)) = (&mut turning, guide_from) {
                (*leg, *at) = from;
            }
            let more = match &turning {
                Turning::Guide { route: g, .. } => guide_breaks(g, &stretches[k].leg),
                _ => Vec::new(),
            };
            let close = target.plus(&stretches[k].motion.at(1.0), -1.0);
            let s = &mut stretches[k];
            s.close = Some(close);
            s.motion = Motion::Cells(fitted(&s.leg, &s.enter, &mut turning, &outline, 0.0, 1.0, &more, s.close)?);
            let mut enter = s.motion.at(1.0);
            for m in k + 1..n {
                if corner_at(m) > 0.0 {
                    enter = turned_section(&enter, stretches[m].leg.start(), route.legs[m - 1].tangent(1.0), route.legs[m].tangent(0.0));
                }
                let s = &mut stretches[m];
                s.enter = enter;
                match &mut s.motion {
                    Motion::Slide(a, b) => {
                        let by = b.o - a.o;
                        (*a, *b) = (enter, enter.moved(by));
                    }
                    Motion::Turn { from, .. } => *from = enter,
                    Motion::Cells(_) => {}
                }
                enter = s.motion.at(1.0);
            }
            gap = gap_from(&enter);
        }
        if gap > 2.0 * TOL {
            let at = place(stretches[0].leg.start());
            return Err(refuse(if options.guide.is_some() {
                format!("it's closed, and following the guide round it brings the profile back {gap:.2e} from where it started, at {at}")
            } else {
                format!("it's closed, and the profile comes back {gap:.2e} from where it started, at {at}")
            }));
        }
    }

    if !options.keep_orientation {
        mitre_corners(&mut stretches, &corner_at, route.closed, &outline)?;
    }
    // Each point of the profile has to go forward from one end of its stretch to the other.
    for (j, s) in stretches.iter().enumerate() {
        let short = |q: Vec2| -> Result<f64> {
            let (a, b) = ends_of(s, q)?;
            Ok(match &s.motion {
                // Its ends may already lean to a mitre's plane.
                Motion::Slide(..) => (s.motion.at(b).at(q) - s.motion.at(a).at(q)).dot(s.leg.tangent(0.0)),
                _ => (b - a) * s.leg.length(),
            })
        };
        for q in &outline.points {
            if !(short(*q)? > MIN_FEATURE.max(1e-6 * s.leg.length())) {
                let (a, b) = (corner_at(j) > 0.0, corner_at(j + 1) > 0.0);
                let at = place(if a { s.leg.start() } else { s.leg.end() });
                return Err(refuse(format!(
                    "the piece of path from {} to {} is too short for the mitre at {}: the profile is wide enough that its inside would have to go backwards",
                    place(s.leg.start()),
                    place(s.leg.end()),
                    if a && b { "each end of it".into() } else { at }
                )));
            }
        }
    }
    keeps_clear_of_itself(&stretches, &outline, route.closed)?;
    build(profile, &stretches, &corner_at, route.closed, feature)
}

/// A direction carried round a corner, by the turn that takes one direction of travel to the other.
fn turned_corner(x: Vec3, before: Vec3, after: Vec3) -> Vec3 {
    let axis = before.cross(after);
    if axis.norm() < 1e-14 {
        return x;
    }
    Frame::rotation(Vec3::ZERO, axis.normalized(), angle_between(before, after)).dir_to_world(x)
}

fn turned_section(s: &Section, about: Vec3, before: Vec3, after: Vec3) -> Section {
    Section { o: about + turned_corner(s.o - about, before, after), u: turned_corner(s.u, before, after), v: turned_corner(s.v, before, after) }
}

/// Where one point of the profile starts and ends along a stretch.
fn ends_of(s: &Stretch, q: Vec2) -> Result<(f64, f64)> {
    let lost = |at: Vec3| {
        refuse(format!(
            "the corner at {} can't be mitred: beside a curve, the two sides only match where the path stays in the corner's own plane as far as the mitre reaches, and it doesn't, or the profile is too wide for it",
            place(at)
        ))
    };
    let a = match &s.low {
        Some(m) => m.meet(q).ok_or_else(|| lost(s.leg.start()))?.1,
        None => 0.0,
    };
    let b = match &s.high {
        Some(m) => m.meet(q).ok_or_else(|| lost(s.leg.end()))?.0,
        None => 1.0,
    };
    if a < s.range.0 - 1e-9 || b > s.range.1 + 1e-9 {
        return Err(lost(if a < s.range.0 { s.leg.start() } else { s.leg.end() }));
    }
    Ok((a, b))
}

/// Trims the stretches either side of each corner to meet there.
fn mitre_corners(stretches: &mut [Stretch], corner_at: &impl Fn(usize) -> f64, closed: bool, outline: &Outline) -> Result<()> {
    let n = stretches.len();
    let straight = |s: &Stretch| matches!(s.motion, Motion::Slide(..));
    // Curved mitres first, as they need the motions as they are.
    let joints: Vec<usize> = (usize::from(!closed)..n).filter(|j| corner_at(*j) > 0.0).collect();
    for &j in &joints {
        let (a, b) = ((j + n - 1) % n, j);
        if straight(&stretches[a]) && straight(&stretches[b]) {
            continue;
        }
        let corner = stretches[b].leg.start();
        let q0 = stretches[b].enter.locate(corner).0;
        let reach = outline.points.iter().map(|q| stretches[b].enter.at(*q).dist(corner)).fold(0.0, f64::max);
        let past = reach * (corner_at(j) / 2.0).tan().max(0.1);
        // Free legs run on by their own formula, as far as the mitre turns out to need.
        let mut share = 1.2;
        let mitre = loop {
            for (k, start) in [(a, false), (b, true)] {
                let s = &mut stretches[k];
                if !s.leg.is_free() {
                    s.range = if start { (-f64::INFINITY, s.range.1) } else { (s.range.0, f64::INFINITY) };
                    continue;
                }
                let more = past * share / s.leg.length();
                s.range = if start { (-more, s.range.1) } else { (s.range.0, 1.0 + more) };
                s.motion = Motion::Cells(fitted(&s.leg, &s.enter, &mut Turning::None, outline, s.range.0, s.range.1, &[], s.close)?);
            }
            let mitre = Mitre { before: stretches[a].motion.clone(), after: stretches[b].motion.clone(), middle: q0, size: corner.norm() + reach };
            let fits = outline.points.iter().all(|q| mitre.meet(*q).is_some_and(|(s, r, _)| s <= stretches[a].range.1 && r >= stretches[b].range.0));
            if fits || share > 4.0 || !(stretches[a].leg.is_free() || stretches[b].leg.is_free()) {
                break mitre;
            }
            share *= 1.6;
        };
        let mitre = Arc::new(mitre);
        stretches[a].high = Some(mitre.clone());
        stretches[b].low = Some(mitre);
    }
    // Then the flat ones, which tilt the ends of what slides between them.
    let planes: Vec<Option<(Vec3, Vec3)>> = (0..=n)
        .map(|j| {
            if (!closed && (j == 0 || j == n)) || !(corner_at(j) > 0.0) {
                return None;
            }
            let (a, b) = (&stretches[(j + n - 1) % n], &stretches[j % n]);
            (straight(a) && straight(b)).then(|| (b.leg.start(), (a.leg.tangent(1.0) + b.leg.tangent(0.0)).normalized()))
        })
        .collect();
    for (k, s) in stretches.iter_mut().enumerate() {
        let d = s.leg.tangent(0.0);
        let Motion::Slide(a, b) = &mut s.motion else { continue };
        if s.low.is_some() || s.high.is_some() {
            // The other end is a curved mitre, which has its own copy of the motion as it was, going the same way at the same speed.
            // So the flat end becomes a mitre of its own, in the same terms.
            let length = s.leg.length();
            if let Some((p, m)) = planes[k] {
                s.low = Some(Arc::new(flat_mitre(a, d, length, p, m, true)));
                s.range.0 = -f64::INFINITY;
            }
            if let Some((p, m)) = planes[k + 1] {
                s.high = Some(Arc::new(flat_mitre(a, d, length, p, m, false)));
                s.range.1 = f64::INFINITY;
            }
            continue;
        }
        if let Some((p, m)) = planes[k] {
            *a = a.slid_onto(d, p, m);
        }
        if let Some((p, m)) = planes[k + 1] {
            *b = b.slid_onto(d, p, m);
        }
    }
    Ok(())
}

/// A flat mitre at one end of a straight stretch, as the meeting of its motion and the one mirrored across the mitre's plane.
fn flat_mitre(enter: &Section, d: Vec3, length: f64, p: Vec3, m: Vec3, low: bool) -> Mitre {
    let own = Motion::Slide(*enter, enter.moved(d * length));
    let mirror = Mirror::new(p, m);
    let over = |s: Section| Section { o: mirror.of_point(s.o), u: mirror.of_dir(s.u), v: mirror.of_dir(s.v) };
    // Mirrored, it runs the other way, so it's turned round to leave the corner as this one comes to it.
    let other = Motion::Slide(over(enter.moved(d * length)), over(*enter));
    let middle = enter.moved(if low { Vec3::ZERO } else { d * length }).locate(p).0;
    let (before, after) = if low { (other, own) } else { (own, other) };
    Mitre { before, after, middle, size: p.norm() + length }
}

/// Refuses a sweep that runs into itself: a point of the outline, carried along, that comes through the section somewhere
/// else on the way. It goes by sampling, at steps of a quarter of the profile's width.
fn keeps_clear_of_itself(stretches: &[Stretch], outline: &Outline, closed: bool) -> Result<()> {
    struct Look {
        stretch: usize,
        s: f64,
        section: Section,
        middle: Vec3,
        reach: f64,
    }
    let across = (outline.hi - outline.lo).norm();
    let total: f64 = stretches.iter().map(|s| s.leg.length()).sum();
    let step = (across / 4.0).max(total / 4000.0);
    let center = (outline.lo + outline.hi) * 0.5;
    let every = (outline.points.len() / 48).max(1);
    let points: Vec<Vec2> = outline.points.iter().copied().step_by(every).collect();
    let trims: Vec<Vec<(f64, f64)>> = stretches.iter().map(|s| points.iter().map(|q| ends_of(s, *q)).collect::<Result<_>>()).collect::<Result<_>>()?;
    let mut looks: Vec<Look> = Vec::new();
    for (k, st) in stretches.iter().enumerate() {
        let lo = trims[k].iter().map(|t| t.0).fold(0.0, f64::min);
        let hi = trims[k].iter().map(|t| t.1).fold(1.0, f64::max);
        let turning = steps_for(&st.leg, 0.0, 1.0, 0.5) as f64 * 0.01;
        let count = ((st.leg.length() / step).ceil() as usize).max((turning / 0.15).ceil() as usize).max(4);
        for i in 0..=count {
            let s = lo + (hi - lo) * i as f64 / count as f64;
            let section = st.motion.at(s);
            let middle = section.at(center);
            let reach = outline.corners().iter().map(|c| section.at(*c).dist(middle)).fold(0.0, f64::max);
            looks.push(Look { stretch: k, s, section, middle, reach });
        }
    }
    let n = looks.len();
    let gaps: Vec<f64> = (0..n - 1).map(|k| looks[k].middle.dist(looks[k + 1].middle)).collect();
    let ends = |k: usize| closed && (k == 0 || k == n - 1);
    for (i, a) in looks.iter().enumerate() {
        for k in 0..n - 1 {
            let (b, c) = (&looks[k], &looks[k + 1]);
            if b.stretch != c.stretch || i == k || i == k + 1 || (ends(i) && (ends(k) || ends(k + 1))) {
                continue;
            }
            if a.middle.dist(b.middle) > a.reach + b.reach + gaps[k] + c.reach.max(b.reach) * 0.1 {
                continue;
            }
            let joined = a.stretch != b.stretch;
            let st = &stretches[b.stretch];
            for (m, q) in points.iter().enumerate() {
                let (from, to) = trims[a.stretch][m];
                let room = 1e-6;
                if a.s < from - room || a.s > to + room {
                    continue;
                }
                let p = a.section.at(*q);
                let (h0, h1) = (b.section.locate(p).1, c.section.locate(p).1);
                if h0 * h1 > 0.0 {
                    continue;
                }
                let (mut lo, mut hi) = (b.s, c.s);
                for _ in 0..40 {
                    let mid = (lo + hi) / 2.0;
                    if st.motion.at(mid).locate(p).1 * h0 > 0.0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let s = (lo + hi) / 2.0;
                let (at, _) = st.motion.at(s).locate(p);
                if !outline.holds(at) {
                    continue;
                }
                // The two sides of a joint share its section, and a mitre's sides stop at it.
                if joined {
                    let (from, to) = ends_of(st, at)?;
                    let edge = 1e-5;
                    if s <= from + edge || s >= to - edge {
                        continue;
                    }
                }
                return Err(Error::InvalidProfile(format!("sweeping along that path: the sweep runs into itself near {}", place(p))));
            }
        }
    }
    Ok(())
}

/// The surface a segment sweeps along a stretch, and whether its normal points inward.
fn side(seg: &Seg, s: &Stretch, range: (f64, f64)) -> Result<(Surface, bool)> {
    let across_line = |d: Vec3, m: &Section| m.u.dot(d).abs() < 1e-11 && m.v.dot(d).abs() < 1e-11 && (m.u.norm() - 1.0).abs() < 1e-11 && (m.v.norm() - 1.0).abs() < 1e-11;
    let exact = match &s.motion {
        Motion::Slide(..) => {
            let d = s.leg.tangent(0.0);
            let m = &s.enter;
            match &seg.geom {
                SegGeom::Line { a, b } => {
                    let along = m.at(*b) - m.at(*a);
                    let x = (along - d * along.dot(d)).normalized();
                    Some(Surface::Plane(Frame { origin: m.at(*a), x, y: d, z: x.cross(d) }))
                }
                SegGeom::Arc { center, radius, .. } if across_line(d, m) => Some(Surface::Cylinder { frame: Frame { origin: m.at(*center), x: m.u, y: m.v, z: d }, radius: *radius }),
                SegGeom::Spline(c) if across_line(d, m) => Some(Surface::Extruded { frame: Frame { origin: m.o, x: m.u, y: m.v, z: d }, curve: Arc::new(PlaneCurve::new((**c).clone())) }),
                _ => None,
            }
        }
        Motion::Turn { from, center, axis, .. } if across_line(s.leg.tangent(0.0), from) => {
            let out = s.leg.start() - *center;
            let x = (out - *axis * out.dot(*axis)).normalized();
            let turning = Frame { origin: *center, x, y: axis.cross(x), z: *axis };
            // Distance from the axis and height along it, for a point of the profile.
            let m = [[from.u.dot(x), from.v.dot(x)], [from.u.dot(*axis), from.v.dot(*axis)]];
            let o = v2((from.o - *center).dot(x), (from.o - *center).dot(*axis));
            let at = |p: Vec2| v2(o.x + m[0][0] * p.x + m[0][1] * p.y, o.y + m[1][0] * p.x + m[1][1] * p.y);
            let geom = match &seg.geom {
                SegGeom::Line { a, b } => SegGeom::Line { a: at(*a), b: at(*b) },
                SegGeom::Arc { center, radius, .. } => SegGeom::Arc { center: at(*center), radius: *radius, a0: 0.0, a1: 1.0 },
                SegGeom::Spline(c) => SegGeom::Spline(Arc::new(c.mapped(|p| {
                    let q = at(v2(p.x, p.y));
                    v3(q.x, q.y, 0.0)
                }))),
            };
            Some(surface_of_seg(&Seg { geom, id: seg.id }, &turning))
        }
        _ => None,
    };
    if let Some(surface) = exact {
        // Outward lies to the right of the outline, looking along the path.
        let (q, d) = (seg.at(0.5), seg.direction(0.5));
        let m = s.motion.at(0.5);
        let out = (m.u * d.x + m.v * d.y).cross(s.motion.speed(q, 0.5));
        let flipped = surface.normal(m.at(q)).dot(out) < 0.0;
        return Ok((surface, flipped));
    }
    let strip = Strip::of(seg)?;
    let cells = s.motion.cells(range.0, range.1);
    let (degree, knots) = knots_of(&cells);
    let (mut points, mut weights) = (Vec::new(), Vec::new());
    let mut rows = 0;
    for (q, w) in &strip.control {
        let line = trail(&cells, *q, *w);
        rows = line.len();
        points.extend(line.iter().map(|h| h.point()));
        weights.extend(line.iter().map(|h| h.w));
    }
    let patch = Arc::new(Patch::new((strip.degree, degree), (strip.knots.clone(), knots), (strip.control.len(), rows), points, weights)?);
    Ok((flat_frame(&patch).map_or_else(|| Surface::Free { frame: Frame::WORLD, patch }, Surface::Plane), false))
}

/// The line one corner of the profile runs along through a stretch, from `a` to `b` of it.
fn rail(s: &Stretch, q: Vec2, a: f64, b: f64) -> Result<(Curve, f64, f64)> {
    match &s.motion {
        Motion::Slide(..) => {
            let (p, r) = (s.motion.at(a).at(q), s.motion.at(b).at(q));
            Ok((Curve::line_through(p, r), 0.0, p.dist(r)))
        }
        Motion::Turn { from, center, axis, angle } => {
            let r = from.at(q) - *center;
            let up = *axis * r.dot(*axis);
            let x = (r - up).normalized();
            Ok((Curve::Circle { frame: Frame { origin: *center + up, x, y: axis.cross(x), z: *axis }, radius: (r - up).norm() }, angle * a, angle * b))
        }
        Motion::Cells(cells) => {
            let (degree, knots) = knots_of(cells);
            let line = trail(cells, q, 1.0);
            if a == cells[0].a && b == cells[cells.len() - 1].b {
                return edge_curve(degree, &knots, &line);
            }
            let spline = Spline::new(degree, knots, line.iter().map(|h| h.point()).collect(), line.iter().map(|h| h.w).collect())?;
            Ok((Curve::Spline(Arc::new(spline)), a, b))
        }
    }
}

fn build(profile: &Profile, stretches: &[Stretch], corner_at: &impl Fn(usize) -> f64, closed: bool, feature: u32) -> Result<Body> {
    let tag = |slot| FaceTag { feature, slot };
    let n = stretches.len();
    let stations = if closed { n } else { n + 1 };
    let mut body = Body::default();
    let (mut start_loops, mut end_loops) = (Vec::new(), Vec::new());
    // Where every point of the profile is at each joint: on a section, or where a curved mitre puts it.
    let section_at = |j: usize| if j < n { stretches[j].motion.at(0.0) } else { stretches[n - 1].motion.at(1.0) };
    let mitre_at = |j: usize| -> Option<&Arc<Mitre>> {
        let curved = |s: &Stretch| !matches!(s.motion, Motion::Slide(..));
        if !(corner_at(j) > 0.0) || (!closed && (j == 0 || j == n)) {
            return None;
        }
        let (a, b) = (&stretches[(j + n - 1) % n], &stretches[j % n]);
        // A flat mitre can still be held as the meeting of two lines, where a stretch's other end is a curved one.
        if curved(a) || curved(b) {
            b.low.as_ref()
        } else {
            None
        }
    };
    let flat_at = |j: usize| -> Option<(Vec3, Vec3)> {
        if !(corner_at(j) > 0.0) || (!closed && (j == 0 || j == n)) || mitre_at(j).is_some() {
            return None;
        }
        let (a, b) = (&stretches[(j + n - 1) % n], &stretches[j % n]);
        Some((b.leg.start(), (a.leg.tangent(1.0) + b.leg.tangent(0.0)).normalized()))
    };
    let sections: Vec<Section> = (0..stations)
        .map(|j| match flat_at(j) {
            // The same plane whether or not the stretch's own ends were tilted to it. A profile that keeps its orientation has no mitres.
            Some((p, m)) if stretches[j % n].low.is_some() => stretches[j % n].enter.slid_onto(stretches[j % n].leg.tangent(0.0), p, m),
            _ => section_at(j),
        })
        .collect();

    // One range for each stretch's patches, a hair wider than what its corners need.
    let wires = profile.wires_for_faces();
    let mut ranges = Vec::with_capacity(n);
    for s in stretches {
        ranges.push(match (&s.motion, s.low.is_some() || s.high.is_some()) {
            (Motion::Cells(c), _) => (c[0].a, c[c.len() - 1].b),
            (_, false) => (0.0, 1.0),
            (_, true) => {
                let (mut lo, mut hi) = (0.0f64, 1.0f64);
                for q in Outline::of(&profile.outer).points {
                    let (a, b) = ends_of(s, q)?;
                    (lo, hi) = (lo.min(a), hi.max(b));
                }
                if let Motion::Turn { angle, .. } = s.motion {
                    if angle * (hi - lo) > PI {
                        return Err(refuse(format!("the mitre at {} reaches too far round its arc", place(s.leg.start()))));
                    }
                }
                let more = 1e-3 * (hi - lo);
                (if lo < 0.0 { lo - more } else { lo }, if hi > 1.0 { hi + more } else { hi })
            }
        });
    }

    for wire in &wires {
        let count = wire.segs.len();
        let mut vertices: Vec<Vec<usize>> = Vec::with_capacity(stations);
        let mut rings: Vec<Vec<Coedge>> = Vec::with_capacity(stations);
        for j in 0..stations {
            let mitre = mitre_at(j);
            let place_of = |q: Vec2| -> Result<Vec3> {
                match mitre {
                    Some(m) => Ok(m.meet(q).ok_or_else(|| refuse("a corner beside a curve couldn't be mitred".into()))?.2),
                    None => Ok(sections[j].at(q)),
                }
            };
            let here = wire.segs.iter().map(|s| Ok(body.add_vertex(place_of(s.start())?))).collect::<Result<Vec<usize>>>()?;
            let mut ring = Vec::with_capacity(count);
            for (i, seg) in wire.segs.iter().enumerate() {
                let (curve, a, b) = match mitre {
                    Some(m) => mitred_edge(seg, m)?,
                    None => lifted(seg, &sections[j]),
                };
                ring.push(body.add_edge(curve, a, b, here[i], here[(i + 1) % count]));
            }
            vertices.push(here);
            rings.push(ring);
        }
        for (k, s) in stretches.iter().enumerate() {
            let next = (k + 1) % stations;
            let mut rails = Vec::with_capacity(count);
            for i in 0..count {
                let q = wire.segs[i].start();
                let (a, b) = ends_of(s, q)?;
                let (a, b) = if s.low.is_none() && s.high.is_none() { ranges[k] } else { (a, b) };
                let (curve, t0, t1) = rail(s, q, a, b)?;
                rails.push(body.add_edge(curve, t0, t1, vertices[k][i], vertices[next][i]));
            }
            for (i, seg) in wire.segs.iter().enumerate() {
                let (surface, flipped) = side(seg, s, ranges[k])?;
                let around = vec![rings[k][i], rails[(i + 1) % count], rings[next][i].flipped(), rails[i].flipped()];
                let face = body.add_face(surface, flipped, vec![around], tag(SLOT_SEG_BASE + seg.id));
                if s.leg.number > 0 {
                    body.faces[face].origin.copies.push(CopyStep { feature, index: s.leg.number });
                }
            }
        }
        if !closed {
            start_loops.push(rings[0].iter().rev().map(|c| c.flipped()).collect::<Vec<_>>());
            end_loops.push(rings[n].clone());
        }
    }
    if !closed {
        body.add_face(Surface::Plane(sections[0].frame()), true, start_loops, tag(SLOT_START_CAP));
        body.add_face(Surface::Plane(sections[n].frame()), false, end_loops, tag(SLOT_END_CAP));
    }
    body.compute_shells();
    validate(&body).map_err(Error::InvalidBody)?;
    let body = simplify(body)?;
    validate(&body).map_err(Error::InvalidBody)?;
    Ok(body)
}

// ----- Guides -----

/// A guide going the way the path does, and where it starts: on the profile's outline.
fn guide_route(pieces: &[PathPiece], path: &Route, start: &Section, profile: &Profile) -> Result<(Route, usize, f64)> {
    let mut route = Route::of(pieces, "the sweep's guide")?;
    let joints = if route.closed { route.legs.len() } else { route.legs.len() + 1 };
    if let Some(j) = (0..joints).find(|j| route.corner(*j) > 0.0) {
        return Err(refuse(format!("its guide turns a corner at {}, which would crease every side. Round it first", place(route.legs[j % route.legs.len()].start()))));
    }
    let (o, n) = (path.legs[0].start(), start.normal());
    let t = path.legs[0].tangent(0.0);
    if t.dot(n) < 1.0 - 1e-9 {
        return Err(refuse("following a guide takes a profile drawn square to the path where it starts".into()));
    }
    let away = |p: Vec3| -> f64 {
        let q = start.locate(p).0;
        profile
            .outer
            .segs
            .iter()
            .map(|s| match &s.geom {
                SegGeom::Line { a, b } => {
                    let d = *b - *a;
                    let f = ((q - *a).dot(d) / d.dot(d)).clamp(0.0, 1.0);
                    (*a + d * f - q).norm()
                }
                SegGeom::Arc { center, radius, a0, a1 } => {
                    let r = q - *center;
                    let (lo, hi) = (a0.min(*a1), a0.max(*a1));
                    let angle = lo + (r.y.atan2(r.x) - lo).rem_euclid(TAU);
                    if angle <= hi {
                        (r.norm() - radius).abs()
                    } else {
                        (s.start() - q).norm().min((s.end() - q).norm())
                    }
                }
                SegGeom::Spline(c) => {
                    let (t0, t1) = c.domain();
                    c.closest(v3(q.x, q.y, 0.0), t0, t1).1
                }
            })
            .fold(f64::INFINITY, f64::min)
    };
    let mut best: Option<(f64, usize, f64)> = None;
    for (i, leg) in route.legs.iter().enumerate() {
        let mut at = leg.crossings(o, n);
        at.extend([0.0, 1.0].into_iter().filter(|s| (leg.point(*s) - o).dot(n).abs() <= route.join));
        for s in at {
            let d = away(leg.point(s));
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, i, s));
            }
        }
    }
    let (d, mut i, mut s) = best.ok_or_else(|| refuse("its guide never crosses the profile's plane, and it has to start on the profile's outline".into()))?;
    if d > 1e-6 * (1.0 + path.length()) {
        return Err(refuse(format!("its guide crosses the profile's plane {d:.6} from the profile's outline, and it has to start on it")));
    }
    if route.legs[i].tangent(s).dot(t) < 0.0 {
        route = route.reversed();
        i = route.legs.len() - 1 - i;
        s = 1.0 - s;
    }
    Ok((route, i, s))
}

/// Where along a leg the plane across the path passes each knot of the guide, as the motion isn't smooth there.
fn guide_breaks(guide: &Route, leg: &Leg) -> Vec<f64> {
    let mut out = Vec::new();
    for g in &guide.legs {
        for b in g.breaks() {
            let p = g.point(b);
            let height = |s: f64| (p - leg.point(s)).dot(leg.tangent(s));
            let steps = 256;
            for i in 0..steps {
                let (mut lo, mut hi) = (i as f64 / steps as f64, (i + 1) as f64 / steps as f64);
                let h = height(lo);
                if h * height(hi) >= 0.0 {
                    continue;
                }
                for _ in 0..60 {
                    let mid = (lo + hi) / 2.0;
                    if height(mid) * h > 0.0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                out.push((lo + hi) / 2.0);
            }
        }
    }
    out
}

/// A sweep's steps as pieces in space, from `frame`'s origin and heading along its z.
pub fn path_of_steps(frame: &Frame, steps: &[PathStep]) -> Result<Vec<PathPiece>> {
    let mut here = *frame;
    let mut out = Vec::with_capacity(steps.len());
    for (i, step) in steps.iter().enumerate() {
        match *step {
            PathStep::Line { length } => {
                if !(length > 0.0) {
                    return Err(Error::InvalidInput(format!("sweep step {i}: a length must be positive, not {length}")));
                }
                let to = here.origin + here.z * length;
                out.push(PathPiece::Line { from: here.origin, to });
                here.origin = to;
            }
            PathStep::Arc { radius, angle, toward } => {
                if !(radius > 0.0) {
                    return Err(Error::InvalidInput(format!("sweep step {i}: a bend's radius must be positive, not {radius}")));
                }
                if !(angle > 0.0 && angle <= TAU + 1e-9) {
                    return Err(Error::InvalidInput(format!("sweep step {i}: a bend's angle must be above 0 and at most a full turn")));
                }
                let inward = here.x * toward.cos() + here.y * toward.sin();
                let center = here.origin + inward * radius;
                let axis = (-inward).cross(here.z);
                out.push(PathPiece::Arc { center, axis, from: here.origin, angle });
                let spin = Frame::rotation(center, axis, angle);
                here = Frame { origin: spin.to_world(here.origin), x: spin.dir_to_world(here.x), y: spin.dir_to_world(here.y), z: spin.dir_to_world(here.z) };
            }
        }
    }
    Ok(out)
}
