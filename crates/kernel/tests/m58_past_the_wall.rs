//! Rounds and chamfers on the edges of a flat ear that stands on a turned part, with a slanted underside that leans along the
//! part at a small angle. What's taken off there reaches past the foot of a whole side of the ear, and has to end on the part
//! all the same. Held to integrals over slices of the drawing.

use coreshape::blend::{chamfer_with, edge_is_convex, fillet_with, BlendOptions};
use coreshape::boolean::{subtract, union};
use coreshape::math::{v2, v3, Frame, Vec3};
use coreshape::profile::{PathBuilder, Profile};
use coreshape::spline::Spline;
use coreshape::validate::validate;
use coreshape::{build, mass_properties, Body, Result};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// The sides of the ear's outline, and its hole.
const UNDERSIDE: usize = 0;
const BOTTOM: usize = 1;
const END: usize = 2;
const TOP: usize = 3;
const HOLE: usize = 4;
const ALL: [bool; 5] = [true; 5];
const HIGH: f64 = 60.0;

/// What the ear stands on.
#[derive(Clone)]
enum Wall {
    Bell(Spline),
    Cone(f64, f64),
    Drum(f64),
}

impl Wall {
    fn bell() -> Wall {
        let points = [(40.0, 0.0), (38.0, 15.0), (24.0, 30.0), (11.0, 45.0), (12.0, HIGH)].map(|(x, z)| v3(x, z, 0.0));
        Wall::Bell(Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], points.to_vec(), vec![1.0; 5]).unwrap())
    }

    /// How far out it is at a height.
    fn at(&self, z: f64) -> f64 {
        match self {
            Wall::Drum(r) => *r,
            Wall::Cone(r, k) => r - k * z,
            Wall::Bell(s) => {
                let (mut a, mut b) = (0.0, 1.0);
                for _ in 0..50 {
                    let m = 0.5 * (a + b);
                    if s.eval(m).y < z {
                        a = m;
                    } else {
                        b = m;
                    }
                }
                s.eval(a).x
            }
        }
    }

    fn solid(&self, by: f64, feature: u32) -> Body {
        let start = PathBuilder::new(v2(self.at(0.0) - by, 0.0));
        let side = match self {
            Wall::Bell(s) => {
                let points: Vec<Vec3> = s.points().iter().map(|p| v3(p.x - by, p.y, 0.0)).collect();
                start.spline_to(Spline::new(3, s.knots().to_vec(), points, vec![1.0; 5]).unwrap())
            }
            _ => start.line_to(v2(self.at(HIGH) - by, HIGH)),
        };
        build::revolve(&Profile::new(side.line_to(v2(0.0, HIGH)).line_to(v2(0.0, 0.0)).close()), &Frame::WORLD, TAU, feature).unwrap()
    }
}

struct Ear {
    wall: Wall,
    half: f64,
    low: f64,
    high: f64,
    end: f64,
    /// How far out the underside starts, and how much it comes in for each mm up.
    foot: f64,
    slope: f64,
    hole: f64,
}

impl Ear {
    /// How far out the underside is at a height, moved `w` into the ear.
    fn lean(&self, z: f64, w: f64) -> f64 {
        self.foot - self.slope * (z - self.low) + w * (1.0 + self.slope * self.slope).sqrt()
    }

    fn middle(&self) -> f64 {
        (self.low + self.high) / 2.0
    }

    fn part(&self) -> Body {
        let path = PathBuilder::new(v2(self.lean(self.high, 0.0), self.high))
            .line_to(v2(self.foot, self.low))
            .line_to(v2(self.end, self.low))
            .arc_to(v2(self.end, self.high), v2(self.end, self.middle()), true)
            .close();
        let mut ear = build::extrude(&Profile::new(path), &Frame::new(v3(0.0, self.half, 0.0), -Vec3::Y, Vec3::X), 2.0 * self.half, 3).unwrap();
        if self.hole > 0.0 {
            let axis = Frame::new(v3(self.end, self.half + 1.0, self.middle()), -Vec3::Y, Vec3::X);
            ear = subtract(&ear, &build::cylinder(&axis, self.hole, 2.0 * self.half + 2.0, 4).unwrap()).unwrap();
        }
        subtract(&union(&self.wall.solid(0.0, 1), &ear).unwrap(), &self.wall.solid(2.0, 2)).unwrap()
    }

    /// The edges of the ear's two flat faces on these sides of its outline, and not those along the foot.
    fn edges(&self, body: &Body, on: [bool; 5]) -> Vec<usize> {
        let uses = body.edge_uses();
        (0..body.edges.len())
            .filter(|&e| {
                let edge = &body.edges[e];
                let at = |k: usize| edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 4.0);
                if edge_is_convex(body, &uses, e) != Some(true) || (0..=4).any(|k| (at(k).y.abs() - self.half).abs() > 1e-7) {
                    return false;
                }
                let m = at(2);
                on[if (m.x - self.lean(m.z, 0.0)).abs() < 1e-6 {
                    UNDERSIDE
                } else if (m.z - self.low).abs() < 1e-7 {
                    BOTTOM
                } else if (m.z - self.high).abs() < 1e-7 {
                    TOP
                } else if ((m.x - self.end).hypot(m.z - self.middle()) - self.hole).abs() < 1e-6 {
                    HOLE
                } else {
                    END
                }]
            })
            .collect()
    }

    /// The area outside the wall of a slice `y` off the ear's middle, its outline `w` further in on the sides picked.
    fn slice(&self, y: f64, w: f64, on: [bool; 5]) -> f64 {
        let by = |side: usize| if on[side] { w } else { 0.0 };
        let (lo, hi) = (self.low + by(BOTTOM), self.high - by(TOP));
        let wall = |z: f64| (self.wall.at(z).powi(2) - y * y).max(0.0).sqrt();
        let gap = |z: f64| self.lean(z, by(UNDERSIDE)) - wall(z);
        // In pieces that end where the underside goes into the wall.
        let mut stops = vec![lo];
        for i in 0..64 {
            let at = |i: usize| lo + (hi - lo) * i as f64 / 64.0;
            let (mut a, mut b) = (at(i), at(i + 1));
            let first = gap(a) > 0.0;
            if first != (gap(b) > 0.0) {
                for _ in 0..45 {
                    let m = (a + b) / 2.0;
                    if (gap(m) > 0.0) == first {
                        a = m;
                    } else {
                        b = m;
                    }
                }
                stops.push(a);
            }
        }
        stops.push(hi);
        let inner: f64 = stops.windows(2).map(|s| simpson(s[0], s[1], 60, |z| wall(z).max(self.lean(z, by(UNDERSIDE))))).sum();
        let r = (self.high - self.low) / 2.0 - by(END);
        let hole = if self.hole > 0.0 { PI * (self.hole + by(HOLE)).powi(2) } else { 0.0 };
        self.end * (hi - lo) - inner + PI * r * r / 2.0 - hole
    }

    /// What rounding these sides' edges on both flat faces takes off.
    fn rounding(&self, r: f64, on: [bool; 5]) -> f64 {
        let off = |w: f64, y: f64| self.slice(y, 0.0, on) - self.slice(y, w, on);
        2.0 * simpson(0.0, FRAC_PI_2, 200, |a| off(r * (1.0 - a.cos()), self.half - r + r * a.sin()) * r * a.cos())
    }

    fn chamfering(&self, d: f64, on: [bool; 5]) -> f64 {
        2.0 * simpson(0.0, d, 100, |w| self.slice(self.half - d + w, 0.0, on) - self.slice(self.half - d + w, w, on))
    }
}

fn simpson(a: f64, b: f64, n: usize, f: impl Fn(f64) -> f64) -> f64 {
    let h = (b - a) / n as f64;
    let weight = |i: usize| if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 };
    (0..=n).map(|i| f(a + h * i as f64) * weight(i)).sum::<f64>() * h / 3.0
}

const ONLY: BlendOptions = BlendOptions { propagate: false };

fn off(before: &Body, after: &Result<Body>, what: &str) -> f64 {
    let after = after.as_ref().unwrap_or_else(|e| panic!("{what}: {e}"));
    validate(after).unwrap();
    mass_properties(before).volume - mass_properties(after).volume
}

/// An ear with a hole on a bell, whose underside leans in along it, 7 degrees off its side at the foot.
fn on_a_bell() -> Ear {
    let wall = Wall::bell();
    let (low, high, foot) = (20.0, 36.0, wall_foot(&wall, 20.0));
    let slope = (foot - (wall.at(30.0) - 0.4)) / 10.0;
    Ear { wall, half: 4.0, low, high, end: 48.0, foot, slope, hole: 3.0 }
}

fn wall_foot(wall: &Wall, low: f64) -> f64 {
    wall.at(low) + 1.2
}

#[test]
fn every_edge_of_an_ear_with_a_hole_is_rounded_past_its_foot() {
    let ear = on_a_bell();
    let part = ear.part();
    let edges = ear.edges(&part, ALL);
    assert_eq!(edges.len(), 12);
    let mut last = 0.0;
    for r in [0.3, 0.6, 0.9, 1.0, 1.1, 1.3, 1.6, 2.0] {
        let got = off(&part, &fillet_with(&part, &edges, r, ONLY, 9), &format!("radius {r}"));
        let want = ear.rounding(r, ALL);
        assert!((got - want).abs() < 2e-5 * want + 1e-4, "radius {r}: took off {got}, wanted {want}");
        assert!(got > last);
        last = got;
    }
}

#[test]
fn the_slanted_edges_alone_and_chamfers_end_on_the_wall_too() {
    let ear = on_a_bell();
    let part = ear.part();
    let on = [true, false, false, false, false];
    let edges = ear.edges(&part, on);
    assert_eq!(edges.len(), 2);
    for r in [0.5, 1.0, 1.5, 2.5] {
        let got = off(&part, &fillet_with(&part, &edges, r, ONLY, 9), &format!("radius {r}"));
        let want = ear.rounding(r, on);
        assert!((got - want).abs() < 2e-5 * want + 1e-4, "radius {r}: took off {got}, wanted {want}");
        let got = off(&part, &chamfer_with(&part, &edges, r, ONLY, 9), &format!("chamfer {r}"));
        let want = ear.chamfering(r, on);
        assert!((got - want).abs() < 2e-5 * want + 1e-4, "chamfer {r}: took off {got}, wanted {want}");
    }
}

/// Where the edges go on round the ear's end and that isn't picked, it stays as it is.
#[test]
fn edges_that_were_not_picked_stay_sharp() {
    for wall in [Wall::bell(), Wall::Cone(38.0, 0.2), Wall::Drum(30.0)] {
        let foot = wall_foot(&wall, 20.0);
        let slope = (foot - (wall.at(30.0) - 0.4)) / 10.0;
        let ear = Ear { wall, half: 4.0, low: 20.0, high: 36.0, end: 48.0, foot, slope, hole: 0.0 };
        let part = ear.part();
        let on = [true, false, false, true, false];
        let edges = ear.edges(&part, on);
        assert_eq!(edges.len(), 4);
        for r in [0.4, 1.2] {
            let got = off(&part, &fillet_with(&part, &edges, r, ONLY, 9), &format!("radius {r}"));
            let want = ear.rounding(r, on);
            assert!((got - want).abs() < 2e-5 * want + 1e-4, "radius {r}: took off {got}, wanted {want}");
        }
    }
}

/// An ear so thick that the wall falls away from its sides, whose slanted edges get to its top without coming to the wall. The
/// round goes over the foot part of the way along, where it left a cliff on the foot and a step at the ear's bottom corner.
#[test]
fn a_round_over_the_foot_of_an_edge_that_misses_the_wall() {
    let wall = Wall::Cone(33.0, 0.075);
    let foot = wall.at(13.0) + 0.13;
    let slope = (foot - (wall.at(21.0) - 0.45)) / 8.0;
    let ear = Ear { wall, half: 5.8, low: 13.0, high: 21.6, end: 50.0, foot, slope, hole: 0.0 };
    let part = ear.part();
    let on = [true, false, false, false, false];
    let edges = ear.edges(&part, on);
    assert_eq!(edges.len(), 2);
    for &e in &edges {
        let edge = &part.edges[e];
        assert!([edge.v0, edge.v1].iter().any(|&v| (part.vertices[v].z - ear.high).abs() < 1e-7), "the edge ends at the wall");
    }
    for r in [1.0, 2.0, 3.3] {
        let got = off(&part, &fillet_with(&part, &edges, r, ONLY, 9), &format!("radius {r}"));
        let want = ear.rounding(r, on);
        assert!((got - want).abs() < 2e-5 * want + 1e-4, "radius {r}: took off {got}, wanted {want}");
    }
}

/// Radii that just take up the foot of a whole side, where the fitted route made a face whose outline crossed itself.
#[test]
fn a_round_that_just_uses_up_the_foot_builds_too() {
    let points = [(40.0, 0.0), (36.02, 15.0), (23.03, 30.0), (11.4, 45.0), (12.0, HIGH)].map(|(x, z)| v3(x, z, 0.0));
    let bell = Wall::Bell(Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], points.to_vec(), vec![1.0; 5]).unwrap());
    let on_a_bell = Ear { wall: bell, half: 4.11, low: 18.7, high: 34.64, end: 50.7, foot: 33.22, slope: 1.004, hole: 0.0 };
    let on_a_drum = Ear { wall: Wall::Drum(20.71), half: 5.63, low: 8.13, high: 29.14, end: 41.85, foot: 21.342, slope: 0.0749, hole: 0.0 };
    for (ear, on, radii) in [(on_a_bell, ALL, [1.5, 1.55, 1.58, 1.6, 1.65]), (on_a_drum, [true, false, false, false, false], [0.22, 0.224, 0.227, 0.23, 0.24])] {
        let part = ear.part();
        let edges = ear.edges(&part, on);
        for r in radii {
            let got = off(&part, &fillet_with(&part, &edges, r, ONLY, 9), &format!("radius {r}"));
            let want = ear.rounding(r, on);
            assert!((got - want).abs() < 2e-5 * want + 1e-4, "radius {r}: took off {got}, wanted {want}");
        }
    }
}
