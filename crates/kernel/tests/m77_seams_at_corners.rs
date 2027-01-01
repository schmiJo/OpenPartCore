//! Hexagon heads whose top is tapered off by a cone. The cone is in two halves, and where those meet is only a matter of how it was
//! made: right at two of the head's corners, or anywhere else. The head is the same, and so is what's rounded off it.

use coreshape::boolean::intersect;
use coreshape::validate::validate;
use coreshape::*;
use std::f64::consts::{PI, TAU};

const TALL: f64 = 8.0;

/// A head 10 from its middle to its corners, with a cone at 30 degrees whose halves meet this far round from the corner on x. With
/// `both`, its foot is tapered off too, as a nut's is.
fn head(turn: f64, both: bool) -> Body {
    let corner = |k: usize| v2(10.0 * (k as f64 * PI / 3.0).cos(), 10.0 * (k as f64 * PI / 3.0).sin());
    let outline = (1..6).fold(PathBuilder::new(corner(0)), |path, k| path.line_to(corner(k)));
    let bar = extrude(&Profile::new(outline.close()), &Frame::WORLD, TALL, 1).unwrap();
    let down = (12.0 - 8.25) * (PI / 6.0).tan();
    let foot = if both { PathBuilder::new(v2(0.0, 0.0)).line_to(v2(8.25, 0.0)).line_to(v2(12.0, down)) } else { PathBuilder::new(v2(0.0, -1.0)).line_to(v2(12.0, -1.0)) };
    let outline = foot.line_to(v2(12.0, TALL - down)).line_to(v2(8.25, TALL)).line_to(v2(0.0, TALL));
    let cone = revolve(&Profile::new(outline.close()), &Frame::new(Vec3::ZERO, Vec3::Z, v3(turn.cos(), turn.sin(), 0.0)), TAU, 2).unwrap();
    intersect(&bar, &cone).unwrap()
}

/// The upright edge at the corner on x, and the edges at the top of the side next to it, in as many pieces as they are.
fn picked(b: &Body) -> Vec<usize> {
    let side = v3((PI / 6.0).cos(), (PI / 6.0).sin(), 0.0);
    let upright = |m: Vec3| m.dist(v3(10.0, 0.0, m.z)) < 1e-6;
    let top = |m: Vec3| (m.dot(side) - 75f64.sqrt()).abs() < 1e-6 && m.z > 6.9 && m.z < TALL - 1e-3;
    (0..b.edges.len()).filter(|&e| upright(b.edges[e].eval_mid()) || top(b.edges[e].eval_mid())).collect()
}

fn off(b: &Body, edges: &[usize], r: f64) -> f64 {
    let out = fillet(b, edges, r, 3).unwrap_or_else(|e| panic!("{} edges by {r}: {e}", edges.len()));
    validate(&out).unwrap();
    mass_properties(b).volume - mass_properties(&out).volume
}

#[test]
fn a_heads_corner_is_rounded_wherever_its_cones_halves_meet() {
    for both in [false, true] {
        let (at_corners, elsewhere) = (head(0.0, both), head(0.35, both));
        assert!((mass_properties(&at_corners).volume - mass_properties(&elsewhere).volume).abs() < 1e-5);
        assert_eq!((picked(&at_corners).len(), picked(&elsewhere).len()), (2, 3));
        for r in [0.3, 0.5] {
            let (one, other) = (off(&at_corners, &picked(&at_corners), r), off(&elsewhere, &picked(&elsewhere), r));
            assert!((one - other).abs() < 1e-5 && one > 0.5 * r * r, "by {r}: {one} and {other}");
        }
    }
}

/// A ring whose bore comes to a ridge halfway up, as a lens gasket's does. The seams of the bore's two cones and of its rims all end
/// at the same two places.
#[test]
fn a_ridge_in_a_bore_is_rounded_with_the_rim_beside_it() {
    let (half, r) = (0.75, 2.0);
    let outline = PathBuilder::new(v2(22.0, 0.0)).line_to(v2(50.0, 0.0)).line_to(v2(50.0, 2.0 * half)).line_to(v2(22.0, 2.0 * half)).line_to(v2(22.0 - half, half));
    let ring = revolve(&Profile::new(outline.close()), &Frame::WORLD, TAU, 1).unwrap();
    let picked: Vec<usize> = (0..ring.edges.len())
        .filter(|&e| {
            let m = ring.edges[e].eval_mid();
            let from_axis = m.x.hypot(m.y);
            (from_axis - 22.0).abs() < 1e-6 && m.z.abs() < 1e-6 || (from_axis - 22.0 + half).abs() < 1e-6
        })
        .collect();
    assert_eq!(picked.len(), 4);
    // The cones are too narrow for the ball, so it rolls on the lower face and the upper rim, which stays.
    let middle = 22.0 + (r * r - (r - 2.0 * half).powi(2)).sqrt();
    let steps = 20_000;
    let expected: f64 = (0..steps)
        .map(|k| {
            let z = 2.0 * half * (k as f64 + 0.5) / steps as f64;
            let (before, after) = (22.0 - half + (z - half).abs(), middle - (r * r - (r - z).powi(2)).sqrt());
            PI * (after * after - before * before) * 2.0 * half / steps as f64
        })
        .sum();
    let taken = off(&ring, &picked, r);
    assert!((taken - expected).abs() < 1e-3, "{taken} and not {expected}");
}
