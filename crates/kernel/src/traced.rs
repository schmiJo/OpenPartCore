//! A spline that follows an edge held as samples, for what needs a curve with an exact form: a wall swept from the edge, or
//! a sketch it's projected into.
//!
//! The edge itself is only known to about a tenth of `TOL`, as each of its points is solved for on two surfaces. The spline
//! keeps well inside `TOL` of it all along, which is what lets a Boolean take the two for one edge.

use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::math::*;
use crate::spline::Spline;
use crate::topo::Edge;

/// How far the spline can be from the edge.
pub const FOLLOWS: f64 = 0.2 * TOL;

/// The shortest piece worth fitting. Anything needing shorter ones has a corner in it.
const SHORTEST: f64 = 1e-4;

/// The edge by its length: places along it with their parameter, distance from the start and direction.
struct ByLength<'a> {
    edge: &'a Edge,
    /// What the edge's own curve misses its two vertices by, which is made up in proportion along it.
    miss: [Vec3; 2],
    marks: Vec<Mark>,
}

#[derive(Clone, Copy)]
struct Mark {
    t: f64,
    s: f64,
    p: Vec3,
    along: Vec3,
}

impl ByLength<'_> {
    fn direction(edge: &Edge, t: f64) -> Vec3 {
        // At its two ends it's taken from inside alone. Past them a surface can end, and go on another way.
        let h = 1e-3 * (edge.t1 - edge.t0).min(1.0);
        let inward = if t - edge.t0 < 2.0 * h {
            h
        } else if edge.t1 - t < 2.0 * h {
            -h
        } else {
            return edge.curve.derivative(t).normalized();
        };
        let at = |k: f64| edge.curve.eval(t + inward * k);
        ((at(1.0) * 48.0 - at(0.0) * 25.0 - at(2.0) * 36.0 + at(3.0) * 16.0 - at(4.0) * 3.0) / inward).normalized()
    }

    /// How far it is between two places close together: the chord, and what an arc turning as much is longer by.
    fn step(a: (Vec3, Vec3), b: (Vec3, Vec3)) -> f64 {
        let turn = a.1.cross(b.1).norm();
        a.0.dist(b.0) * (1.0 + turn * turn / 24.0)
    }

    fn length(&self) -> f64 {
        self.marks[self.marks.len() - 1].s
    }

    /// The point and direction at a distance from the start.
    fn at(&self, s: f64) -> (Vec3, Vec3) {
        let last = self.marks.len() - 1;
        let i = self.marks.partition_point(|m| m.s <= s).clamp(1, last) - 1;
        let (a, b) = (self.marks[i], self.marks[i + 1]);
        let mut t = a.t + (b.t - a.t) * ((s - a.s) / (b.s - a.s)).clamp(0.0, 1.0);
        let mut p = self.edge.curve.eval(t);
        for _ in 0..4 {
            let got = a.s + Self::step((a.p, a.along), (p, Self::direction(self.edge, t)));
            let off = s - got;
            if off.abs() < 1e-9 {
                break;
            }
            t = (t + off * (b.t - a.t) / (b.s - a.s)).clamp(a.t, b.t);
            p = self.edge.curve.eval(t);
        }
        let share = s / self.length();
        (p + self.miss[0] * (1.0 - share) + self.miss[1] * share, Self::direction(self.edge, t))
    }
}

/// A piece of the spline: a quintic by length from its start, as six control points.
type Quintic = [Vec3; 6];

fn point_on(q: &Quintic, x: f64) -> Vec3 {
    let mut w = *q;
    for left in (1..6).rev() {
        for i in 0..left {
            w[i] = w[i].lerp(w[i + 1], x);
        }
    }
    w[0]
}

/// The quintic with this place and direction at each end, through the points a third and two thirds of the way.
fn quintic(from: (Vec3, Vec3), to: (Vec3, Vec3), thirds: [Vec3; 2], h: f64) -> Quintic {
    let (c0, c1) = (from.0, from.0 + from.1 * (h / 5.0));
    let (c4, c5) = (to.0 - to.1 * (h / 5.0), to.0);
    let known = |x: f64| {
        let y = 1.0 - x;
        c0 * y.powi(5) + c1 * (5.0 * y.powi(4) * x) + c4 * (5.0 * y * x.powi(4)) + c5 * x.powi(5)
    };
    // What's left at x = 1/3 and 2/3 is 80/243 and 40/243 of the two inner points, one way round and the other.
    let (r1, r2) = ((thirds[0] - known(1.0 / 3.0)) * 243.0 / 40.0, (thirds[1] - known(2.0 / 3.0)) * 243.0 / 40.0);
    [c0, c1, (r1 * 2.0 - r2) / 3.0, (r2 * 2.0 - r1) / 3.0, c4, c5]
}

/// A smooth spline within [`FOLLOWS`] of an edge held as samples, from its first vertex to its second.
pub fn follow_traced(edge: &Edge, vertices: &[Vec3]) -> Result<Spline> {
    let Curve::Sampled(_) = &edge.curve else {
        return Err(Error::InvalidInput("the edge has an exact form already".into()));
    };
    let ends = [vertices[edge.v0], vertices[edge.v1]];
    // Places close enough together that the curve between two is nearly an arc, with one at every sample.
    let mut times = vec![edge.t0];
    let mut k = edge.t0.floor();
    while k < edge.t1 {
        for part in 1..=4 {
            let t = k + part as f64 / 4.0;
            if t > times[times.len() - 1] + 1e-3 && t < edge.t1 - 1e-3 {
                times.push(t);
            }
        }
        k += 1.0;
    }
    times.push(edge.t1);
    let mut marks: Vec<Mark> = Vec::with_capacity(times.len());
    for t in times {
        let (p, along) = (edge.curve.eval(t), ByLength::direction(edge, t));
        let s = marks.last().map_or(0.0, |m| m.s + ByLength::step((m.p, m.along), (p, along)));
        if !(p.is_finite() && along.is_finite()) {
            return Err(Error::NearDegenerate(format!("a traced edge has no direction near {}", place(p))));
        }
        if marks.last().is_some_and(|m| s <= m.s) {
            continue;
        }
        marks.push(Mark { t, s, p, along });
    }
    let miss = [ends[0] - edge.curve.eval(edge.t0), ends[1] - edge.curve.eval(edge.t1)];
    if marks.len() < 2 || miss.iter().any(|d| d.norm() > 5.0 * TOL) {
        return Err(Error::NearDegenerate(format!("a traced edge near {} doesn't reach its corners", place(ends[0]))));
    }
    let by = ByLength { edge, miss, marks };

    let whole = by.length();
    let mut pieces: Vec<(f64, Quintic)> = Vec::new();
    let mut from = (0.0, by.at(0.0));
    let last = by.at(whole);
    let mut waiting = vec![(whole, last)];
    while let Some(&(s1, to)) = waiting.last() {
        let (s0, start) = from;
        let h = s1 - s0;
        let of = |x: f64| by.at(s0 + h * x).0;
        let q = quintic(start, to, [of(1.0 / 3.0), of(2.0 / 3.0)], h);
        let near = [1.0 / 12.0, 1.0 / 6.0, 0.25, 0.42, 0.5, 0.58, 0.75, 5.0 / 6.0, 11.0 / 12.0].iter().all(|&x| point_on(&q, x).dist(of(x)) <= 0.5 * FOLLOWS);
        if near {
            pieces.push((s1, q));
            from = (s1, to);
            waiting.pop();
            continue;
        }
        if h < SHORTEST {
            return Err(Error::NearDegenerate(format!("a traced edge has a corner or a jump near {}, so no smooth curve follows it", place(start.0))));
        }
        let middle = s0 + h / 2.0;
        waiting.push((middle, by.at(middle)));
    }

    // Each piece starts where the one before ends, going the same way at the same speed.
    let mut knots = vec![0.0; 6];
    let mut points = vec![pieces[0].1[0]];
    for (i, (end, q)) in pieces.iter().enumerate() {
        let closing = i + 1 == pieces.len();
        knots.extend(vec![*end; if closing { 6 } else { 4 }]);
        // With the joint smooth, the control point at it is no freedom of its own, and is left out.
        points.extend_from_slice(if closing { &q[1..6] } else { &q[1..5] });
    }
    let weights = vec![1.0; points.len()];
    let spline = Spline::new(5, knots, points, weights)?;

    // Looked at again between the places it was fitted by, by distance alone.
    let (d0, d1) = spline.domain();
    let checks = (2 * by.marks.len()).max(16);
    for i in 0..=checks {
        let t = edge.t0 + (edge.t1 - edge.t0) * (i as f64 + 0.37) / (checks as f64 + 0.74);
        let p = edge.curve.eval(t);
        let off = spline.closest(p, d0, d1).1;
        if !(off <= FOLLOWS + by.miss[0].norm().max(by.miss[1].norm())) {
            return Err(Error::NearDegenerate(format!("a smooth curve along a traced edge is {off:.1e} off it near {}", place(p))));
        }
    }
    Ok(spline)
}

fn place(p: Vec3) -> String {
    format!("({:.4}, {:.4}, {:.4})", p.x, p.y, p.z)
}
