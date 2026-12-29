//! An ear on a turned part with its rim rounded first and its foot after. The rim's round is one face from the foot's top to its
//! bottom on either side, and the ear's underside leans back along the part with only a narrow gap between them, as in
//! `m55_over_a_narrow_gap`. The foot's fillet goes all the way round the ear, along the rim's rounds too, and shuts the gap in.

use coreshape::blend::{edge_is_convex, fillet};
use coreshape::boolean::{subtract, union};
use coreshape::math::{v2, v3, Frame, Vec3};
use coreshape::profile::{PathBuilder, Profile};
use coreshape::spline::Spline;
use coreshape::validate::validate;
use coreshape::{build, mass_properties, Body};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Half the ear's width, its middle's height and half its height, and where its round end's middle is.
const HALF: f64 = 3.5;
const MIDDLE: f64 = 28.0;
const TALL: f64 = 7.0;
const END: f64 = 46.0;
/// The rim's round.
const RIM: f64 = 1.0;

/// A bell's outside, `by` further in.
fn side(by: f64) -> Spline {
    let points = [(41.0, 0.0), (38.0, 15.0), (23.0, 30.0), (10.0, 45.0), (12.0, 60.0)].map(|(x, z)| v3(x - by, z, 0.0));
    Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], points.to_vec(), vec![1.0; 5]).unwrap()
}

/// The bell's outside moved out by `by`, as points from the bottom up: how far out each is, and its height.
struct Outside(Vec<(f64, f64)>);

impl Outside {
    fn moved(by: f64) -> Outside {
        let s = side(0.0);
        let n = 40_000;
        let at = |i: usize| {
            let t = i as f64 / n as f64;
            let (p, d) = (s.eval(t), (s.eval((t + 1e-6).min(1.0)) - s.eval((t - 1e-6).max(0.0))).normalized());
            (p.x + d.y * by, p.y - d.x * by)
        };
        Outside((0..=n).map(at).collect())
    }

    /// How far out it is at a height.
    fn at(&self, z: f64) -> f64 {
        let i = self.0.partition_point(|p| p.1 < z).clamp(1, self.0.len() - 1);
        let (a, b) = (self.0[i - 1], self.0[i]);
        a.0 + (b.0 - a.0) * (z - a.1) / (b.1 - a.1)
    }
}

fn bell(by: f64, feature: u32) -> Body {
    let path = PathBuilder::new(v2(41.0 - by, 0.0)).spline_to(side(by)).line_to(v2(0.0, 60.0)).line_to(v2(0.0, 0.0)).close();
    build::revolve(&Profile::new(path), &Frame::WORLD, TAU, feature).unwrap()
}

/// A hollow bell with a sharp ear, whose underside starts 0.5 mm away from the bell at the bottom and leans back into it.
fn with_ear() -> Body {
    let out = Outside::moved(0.0);
    let (low, high) = (MIDDLE - TALL, MIDDLE + TALL);
    let foot = v2(out.at(low) + 0.5, low);
    let slope = (foot.x - out.at(low + 3.0)) / 3.0;
    let path = PathBuilder::new(v2(foot.x - slope * 6.0, low + 6.0))
        .line_to(foot)
        .line_to(v2(END, low))
        .arc_to(v2(END, high), v2(END, MIDDLE), true)
        .line_to(v2(5.0, high))
        .line_to(v2(5.0, low + 6.0))
        .close();
    let ear = build::extrude(&Profile::new(path), &Frame::new(v3(0.0, HALF, 0.0), -Vec3::Y, Vec3::X), 2.0 * HALF, 3).unwrap();
    subtract(&union(&bell(0.0, 1), &ear).unwrap(), &bell(2.0, 2)).unwrap()
}

/// The edges at the ear's sides, between the faces of these two features.
fn at_sides(b: &Body, between: [u32; 2], convex: bool) -> Vec<usize> {
    let uses = b.edge_uses();
    let on_side = |e: usize| {
        let edge = &b.edges[e];
        (0..=4).all(|k| (edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 4.0).y.abs() - HALF).abs() < 1e-7)
    };
    let found = |e: &usize| {
        let mut on: Vec<u32> = uses[*e].iter().map(|u| b.faces[u.0].tag.feature).collect();
        on.sort_unstable();
        on == between && edge_is_convex(b, &uses, *e) == Some(convex) && on_side(*e)
    };
    (0..b.edges.len()).filter(found).collect()
}

/// The ear's rim: its top edges, which its round end's and its bottom's follow on from.
fn rim(b: &Body) -> Vec<usize> {
    let top = |e: &usize| (b.edges[*e].eval_mid().z - MIDDLE - TALL).abs() < 1e-7;
    let found: Vec<usize> = at_sides(b, [3, 3], true).into_iter().filter(top).collect();
    assert_eq!(found.len(), 2);
    found
}

fn foot(b: &Body) -> Vec<usize> {
    let found = at_sides(b, [1, 3], false);
    assert_eq!(found.len(), 2);
    found
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

/// Simpson's rule.
fn integral(from: f64, to: f64, n: usize, f: impl Fn(f64) -> f64) -> f64 {
    let h = (to - from) / (2 * n) as f64;
    (0..=2 * n).map(|i| f(from + h * i as f64) * if i == 0 || i == 2 * n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0
}

/// The rounded ear outside the bell, if its underside didn't lean but went straight into the bell.
fn whole_ear() -> f64 {
    let out = Outside::moved(0.0);
    // A slice at one y is as tall as `2 * tall`, with a half disc at its end.
    let slice = |y: f64, tall: f64| integral(MIDDLE - tall, MIDDLE + tall, 100, |z| END - (out.at(z).powi(2) - y * y).sqrt()) + 0.5 * PI * tall * tall;
    let flat = integral(0.0, HALF - RIM, 50, |y| slice(y, TALL));
    let round = integral(0.0, FRAC_PI_2, 50, |a| slice(HALF - RIM + RIM * a.sin(), TALL - RIM + RIM * a.cos()) * RIM * a.cos());
    2.0 * (flat + round)
}

/// What a ball of radius `r` leaves between the bell and the rounded ear, going all the way round it. Seen along the ear, a place
/// beside it is some way round its outline and some way off it. There what's left reaches from the bell out to the first ball
/// in the way, and that's one of those that touch both, unless one touching the bell alone gets down to the bell itself.
fn round_the_foot(r: f64) -> f64 {
    let (bell, moved) = (Outside::moved(0.0), Outside::moved(r));
    let (wide, tall) = (HALF - RIM, TALL - RIM);
    // The outline, `off` further out, at `s` from the middle of the top round to the middle of the bottom, in five parts.
    let parts = [wide, RIM * FRAC_PI_2, 2.0 * tall, RIM * FRAC_PI_2, wide];
    let half: f64 = parts.iter().sum();
    let outline = |s: f64, off: f64| -> (f64, f64) {
        let (s, back) = if s < 0.0 { (-s, -1.0) } else if s > half { (2.0 * half - s, -1.0) } else { (s, 1.0) };
        let (mut left, mut k) = (s, 0);
        while k < 4 && left > parts[k] {
            left -= parts[k];
            k += 1;
        }
        let out = RIM + off;
        let (y, z) = match k {
            0 => (left, tall + out),
            1 => (wide + out * (left / RIM).sin(), tall + out * (left / RIM).cos()),
            2 => (wide + out, tall - left),
            3 => (wide + out * (left / RIM).cos(), -tall - out * (left / RIM).sin()),
            _ => (wide - left, -tall - out),
        };
        (y * back, MIDDLE + z)
    };
    let off_outline = |y: f64, z: f64| (y.abs() - wide).max(0.0).hypot(((z - MIDDLE).abs() - tall).max(0.0)) - RIM;
    let reaches = |s: f64, off: f64| {
        let (y, z) = outline(s, off);
        let x = (bell.at(z).powi(2) - y * y).sqrt();
        // The ball that touches the bell right there, if it's clear of the ear.
        let lean = (bell.at(z + 0.01) - bell.at(z - 0.01)) / 0.02;
        let way = r / (1.0 + lean * lean).sqrt();
        if off_outline(y + way * y / bell.at(z), z - way * lean) >= r {
            return 0.0;
        }
        let down_to = |t: f64| {
            let (cy, cz) = outline(t, r);
            let square = r * r - (cy - y).powi(2) - (cz - z).powi(2);
            if square < -1e-9 { f64::INFINITY } else { (moved.at(cz).powi(2) - cy * cy).sqrt() - square.max(0.0).sqrt() }
        };
        // The lowest of them all: the best of many, and then closer and closer round that.
        let (mut best, mut step) = (s, 0.3 * r);
        for _ in 0..7 {
            let from = best;
            for k in -6..=6 {
                let t = from + step * k as f64;
                if down_to(t) < down_to(best) {
                    best = t;
                }
            }
            step /= 5.0;
        }
        (down_to(best) - x).max(0.0)
    };
    let mut start = 0.0;
    let mut sum = 0.0;
    for (k, length) in parts.iter().enumerate() {
        sum += integral(start, start + length, 40, |s| {
            let at = |off: f64| reaches(s, off) * if k % 2 == 1 { (RIM + off) / RIM } else { 1.0 };
            // Below the ear, where the bell comes out to meet it, a ball touches the bell further off than its middle is.
            integral(0.0, FRAC_PI_2, 100, |a| at(r * (1.0 - a.cos())) * r * a.sin()) + integral(r, 2.0 * r, 100, at)
        });
        start += length;
    }
    2.0 * sum
}

/// Checks a bell whose rounded ear has a foot of radius `r`.
fn check(made: &Body, r: f64) {
    validate(made).unwrap();
    let hollow = subtract(&bell(0.0, 1), &bell(2.0, 2)).unwrap();
    let foot = round_the_foot(r);
    let (added, wanted) = (volume(made) - volume(&hollow), whole_ear() + foot);
    println!("foot {r}: {added:.6}, by slices {wanted:.6}, the foot alone {foot:.6}");
    assert!((added - wanted).abs() < 2e-5 * foot, "foot {r}: {added} for {wanted}");
    // The gap is filled, and not a hollow shut in by the fillet.
    let mut whole = made.clone();
    whole.compute_shells();
    assert_eq!(whole.shells.len(), 1, "foot {r}");
}

/// The rim and then the foot, as one would do it.
#[test]
fn an_ears_foot_is_rounded_after_its_rim() {
    let with_rim = fillet(&with_ear(), &rim(&with_ear()), RIM, 4).unwrap();
    for r in [1.5, 3.0] {
        let made = fillet(&with_rim, &foot(&with_rim), r, 5).unwrap_or_else(|e| panic!("foot {r}: {e}"));
        check(&made, r);
        assert!(made.faces.iter().filter(|f| f.tag.feature == 5).all(|f| !f.origin.between.is_empty()));
    }
}

/// Both at once.
#[test]
fn an_ears_rim_and_foot_are_rounded_together() {
    let part = with_ear();
    let both = [rim(&part), foot(&part)].concat();
    let made = fillet(&part, &both, RIM, 4).unwrap();
    check(&made, RIM);
}
