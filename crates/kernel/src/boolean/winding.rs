//! How often a face's loops go round a point, counted and not measured.
//!
//! The angle a closed outline turns through as seen from a point is a whole number of turns, and which number can be read
//! off from where the outline crosses a ray from the point, with no angles worked out. Each edge is followed by the same
//! straight steps as `classify::edge_winding` takes, refined by the same rule near the point, so both follow one and the
//! same polygon. Its steps' ends are kept, as they're the same for every point asked about.
//!
//! Where counting can't be relied on, there's no answer from here, and the angles have to be added up: a point on a step,
//! as near as rounding can tell, a curve that won't be told apart from the point however finely it's cut, and an outline
//! whose edges don't join up in the chart as seen from the point, which has no whole number of turns to count.

use crate::curve::Curve;
use crate::math::*;
use crate::surface::{Chart, Surface};
use crate::topo::{Coedge, Edge};
use std::sync::OnceLock;

/// How much further off the point an edge's end has to be than all the gaps in its loop together. The gaps then turn by less
/// than a thousandth of a radian together, which is all that the angles' sum can differ by from the whole number.
const GAPS: f64 = 1e3;

/// An edge as straight steps in a face's chart, along its parameter.
struct Steps {
    /// Where each step starts and, between those, its middle on the curve, and at last where the edge ends.
    points: Vec<Vec2>,
    from: f64,
    dt: f64,
    lo: Vec2,
    hi: Vec2,
    /// From further than this off the box of the points, no step needs refining.
    room: f64,
}

/// An edge of a loop, in its face's chart.
struct Side {
    edge: usize,
    reversed: bool,
    /// Its ends, by its parameter.
    a: Vec2,
    b: Vec2,
    straight: bool,
    steps: OnceLock<Option<Steps>>,
}

/// A loop in its face's chart.
pub(crate) struct Outline {
    sides: Vec<Side>,
    /// How far apart its edges' ends are in the chart where they join, all together.
    gaps: f64,
}

/// Whether an edge is one straight step in its face's chart.
pub(crate) fn is_straight(surface: &Surface, curve: &Curve) -> bool {
    matches!(curve, Curve::Line { .. }) && matches!(surface, Surface::Plane(_))
}

/// How many steps an edge that isn't straight starts out as.
pub(crate) fn step_count(e: &Edge) -> usize {
    match &e.curve {
        Curve::Sampled(_) => ((e.t1 - e.t0).ceil() as usize).clamp(1, 256),
        _ => 8,
    }
}

/// Which way a step from `u` to `v`, both seen from the point, crosses the ray from it along x: 1 going up, -1 going down.
/// None where rounding could have the wrong side.
#[inline]
fn crossing(u: Vec2, v: Vec2) -> Option<i32> {
    if (u.y > 0.0) == (v.y > 0.0) {
        return Some(0);
    }
    let (p, q) = (u.x * v.y, u.y * v.x);
    let side = p - q;
    if side.abs() <= 1e-15 * (p.abs() + q.abs()) {
        return None;
    }
    // Going up it crosses in front of the point if the point is on its left, and going down if it's on its right.
    Some(if v.y > 0.0 { i32::from(side > 0.0) } else { -i32::from(side < 0.0) })
}

/// A step of a curve, cut in halves until it's sure to pass the point on the same side as the curve does.
fn refined(at: &mut dyn FnMut(f64) -> Vec2, (ta, tb): (f64, f64), (a, b): (Vec2, Vec2), target: Vec2, depth: u32) -> Option<i32> {
    let tm = (ta + tb) / 2.0;
    let m = at(tm);
    let reach2 = square(a - m).max(square(b - m));
    if square(target - m) > 2.25 * reach2 {
        return crossing(a - target, b - target);
    }
    if depth >= 20 {
        return None;
    }
    Some(refined(at, (ta, tm), (a, m), target, depth + 1)? + refined(at, (tm, tb), (m, b), target, depth + 1)?)
}

#[inline]
fn square(d: Vec2) -> f64 {
    d.dot(d)
}

impl Steps {
    fn new(e: &Edge, a: Vec2, b: Vec2, at: &dyn Fn(f64) -> Vec2) -> Option<Steps> {
        let count = step_count(e);
        let dt = (e.t1 - e.t0) / count as f64;
        let mut points = Vec::with_capacity(2 * count + 1);
        points.push(a);
        for i in 0..count {
            let (ta, tb) = (e.t0 + dt * i as f64, e.t0 + dt * (i + 1) as f64);
            points.push(at((ta + tb) / 2.0));
            points.push(if i + 1 == count { b } else { at(tb) });
        }
        let (mut lo, mut hi) = (a, a);
        for p in &points {
            if !(p.x.is_finite() && p.y.is_finite()) {
                return None;
            }
            lo = v2(lo.x.min(p.x), lo.y.min(p.y));
            hi = v2(hi.x.max(p.x), hi.y.max(p.y));
        }
        let reach2 = (0..count).map(|i| square(points[2 * i] - points[2 * i + 1]).max(square(points[2 * i + 2] - points[2 * i + 1]))).fold(0.0, f64::max);
        Some(Steps { points, from: e.t0, dt, lo, hi, room: 1.5 * reach2.sqrt() })
    }

    fn crossings(&self, target: Vec2, at: &mut dyn FnMut(f64) -> Vec2) -> Option<i32> {
        let last = self.points.len() - 1;
        let off = (self.lo.x - target.x).max(target.x - self.hi.x).max(self.lo.y - target.y).max(target.y - self.hi.y);
        if off > self.room {
            // Clear of all of it. Beside or behind it, no step crosses the ray, and with all of it in front, what matters is
            // only on which sides of the ray it starts and ends.
            if target.x < self.lo.x {
                return Some(i32::from(self.points[last].y > target.y) - i32::from(self.points[0].y > target.y));
            }
            return Some(0);
        }
        let mut total = 0;
        for i in 0..last / 2 {
            let (a, m, b) = (self.points[2 * i], self.points[2 * i + 1], self.points[2 * i + 2]);
            let reach2 = square(a - m).max(square(b - m));
            total += if square(target - m) > 2.25 * reach2 {
                crossing(a - target, b - target)?
            } else {
                let (ta, tb) = (self.from + self.dt * i as f64, self.from + self.dt * (i + 1) as f64);
                let tm = (ta + tb) / 2.0;
                refined(at, (ta, tm), (a, m), target, 1)? + refined(at, (tm, tb), (m, b), target, 1)?
            };
        }
        Some(total)
    }
}

impl Outline {
    /// A loop in a face's chart. None where it can only be followed the careful way, as where an edge runs into a pole of a
    /// free-form surface and jumps along the side that shrank to a point.
    pub(crate) fn new(surface: &Surface, chart: &Chart, edges: &[Edge], lp: &[Coedge]) -> Option<Outline> {
        let mut sides = Vec::with_capacity(lp.len());
        for c in lp {
            let e = &edges[c.edge];
            let (p, q) = (e.curve.eval(e.t0), e.curve.eval(e.t1));
            if let Surface::Free { frame, patch } = surface {
                if patch.at_pole(frame.to_local(p)) || patch.at_pole(frame.to_local(q)) {
                    return None;
                }
            }
            let (a, b) = (surface.to_chart(chart, p), surface.to_chart(chart, q));
            sides.push(Side { edge: c.edge, reversed: c.reversed, a, b, straight: is_straight(surface, &e.curve), steps: OnceLock::new() });
        }
        let gaps: f64 = (0..sides.len()).map(|k| sides[k].leaves().dist(sides[(k + 1) % sides.len()].enters())).sum();
        gaps.is_finite().then_some(Outline { sides, gaps })
    }

    /// How many times the loop goes round a point. `apart` says of an edge that the point is outside a box the edge is in,
    /// on a flat face, where the straight line between its ends then goes round the point by just what the edge does.
    /// `known` gives a point of an edge in the chart, by the edge, its parameter and how it's worked out.
    pub(crate) fn turns(
        &self,
        surface: &Surface,
        chart: &Chart,
        edges: &[Edge],
        target: Vec2,
        apart: &dyn Fn(usize) -> bool,
        known: &mut dyn FnMut(usize, f64, &dyn Fn(f64) -> Vec2) -> Vec2,
    ) -> Option<i32> {
        let far2 = (GAPS * self.gaps) * (GAPS * self.gaps);
        let mut total = 0;
        for (k, side) in self.sides.iter().enumerate() {
            let (out, on) = (side.leaves() - target, self.sides[(k + 1) % self.sides.len()].enters() - target);
            if !(square(out) > far2 && square(on) > far2) {
                return None;
            }
            total += crossing(out, on)?;
            let along = if side.straight || apart(side.edge) {
                crossing(side.a - target, side.b - target)?
            } else {
                let e = &edges[side.edge];
                let exact = |t: f64| surface.to_chart(chart, e.curve.eval(t));
                let steps = side.steps.get_or_init(|| Steps::new(e, side.a, side.b, &exact)).as_ref()?;
                steps.crossings(target, &mut |t| known(side.edge, t, &exact))?
            };
            total += if side.reversed { -along } else { along };
        }
        Some(total)
    }
}

impl Side {
    fn enters(&self) -> Vec2 {
        if self.reversed { self.b } else { self.a }
    }

    fn leaves(&self) -> Vec2 {
        if self.reversed { self.a } else { self.b }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::classify::edge_winding;
    use crate::boolean::{subtract, union};
    use crate::build::{box_solid, cone_frustum, cylinder, sphere, torus};

    #[test]
    fn counting_turns_agrees_with_adding_up_the_angles() {
        let mut rng = Rng::new(5);
        let slanted = Frame::new(v3(1.0, -2.0, -9.0), v3(0.2, 0.1, 1.0), Vec3::X);
        let block = box_solid(&Frame::translation(v3(-10.0, -8.0, -5.0)), 20.0, 16.0, 10.0, 1).unwrap();
        let drilled = subtract(&block, &cylinder(&slanted, 3.0, 20.0, 2).unwrap()).unwrap();
        let hollowed = subtract(&drilled, &sphere(&Frame::translation(v3(6.0, 4.0, 5.0)), 2.5, 3).unwrap()).unwrap();
        let crossed = union(&cylinder(&Frame::translation(v3(0.0, 0.0, -9.0)), 4.0, 18.0, 1).unwrap(), &cylinder(&Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y), 2.5, 12.0, 2).unwrap()).unwrap();
        let others = [cone_frustum(&slanted, 4.0, 1.5, 6.0, 1).unwrap(), torus(&slanted, 6.0, 2.0, 1).unwrap()];
        let (mut asked, mut counted) = (0, 0);
        for body in [&hollowed, &crossed].into_iter().chain(&others) {
            for face in &body.faces {
                let (surface, chart) = (&face.surface, &face.chart);
                for lp in &face.loops {
                    let outline = Outline::new(surface, chart, &body.edges, lp).unwrap();
                    for k in 0..200 {
                        // Around the outline, from well off it to right beside it.
                        let c = lp[k % lp.len()];
                        let at = surface.to_chart(chart, body.coedge_point(c, rng.range(0.0, 1.0)));
                        let off = 10f64.powf(rng.range(-6.0, 0.7));
                        let target = at + v2(rng.range(-off, off), rng.range(-off, off));
                        let angles: f64 = lp.iter().map(|c| edge_winding(surface, chart, &body.edges[c.edge], c.reversed, target, &mut |t, exact| exact(t))).sum();
                        asked += 1;
                        if let Some(turns) = outline.turns(surface, chart, &body.edges, target, &|_| false, &mut |_, t, exact| exact(t)) {
                            counted += 1;
                            assert!((angles / TAU - turns as f64).abs() < 1e-3, "{turns} turns, but {angles} of angle at {target:?} on a {}", surface.name());
                        }
                    }
                }
            }
        }
        assert!(counted * 20 > asked * 19, "only {counted} of {asked} could be counted");
    }
}
