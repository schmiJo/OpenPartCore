//! Shells of parts turned all the way round, with flat ends that go across the axis. Such an end is one face with nothing in
//! its middle, and the point left over there once had every one of these shells refused.

use coreshape::math::{v2, v3, Frame};
use coreshape::profile::{PathBuilder, Profile};
use coreshape::spline::Spline;
use coreshape::validate::validate;
use coreshape::{build, mass_properties, tweak, Body};
use std::f64::consts::{PI, TAU};

const HEIGHT: f64 = 60.0;

/// A bell's outside, wide at the foot and flaring a little at its top.
fn side() -> Spline {
    let points = [(40.0, 0.0), (38.0, 14.0), (22.0, 30.0), (10.0, 45.0), (12.0, HEIGHT)].map(|(x, y)| v3(x, y, 0.0));
    Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], points.to_vec(), vec![1.0; 5]).unwrap()
}

fn turned(path: PathBuilder) -> Body {
    build::revolve(&Profile::new(path.close()), &Frame::WORLD, TAU, 1).unwrap()
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

/// The flat face at a height.
fn at(b: &Body, z: f64) -> usize {
    (0..b.faces.len()).find(|&f| b.faces[f].surface.name() == "plane" && (b.edges[b.faces[f].loops[0][0].edge].eval_mid().z - z).abs() < 1e-9).unwrap()
}

/// What's inside the bell's outline moved in by `t`, between two heights: the integral of the moved outline's own width, worked
/// out from the spline's points and directions alone.
fn inside(t: f64, from: f64, to: f64) -> f64 {
    let s = side();
    let n = 400_000;
    let point = |k: usize| {
        let u = k as f64 / n as f64;
        let h = 1e-5;
        let (a, b) = ((u - h).max(0.0), (u + h).min(1.0));
        let (p, way) = (s.eval(u), (s.eval(b) - s.eval(a)).normalized());
        (p.x - way.y * t, p.y + way.x * t)
    };
    let mut sum = 0.0;
    let mut last = point(0);
    for k in 1..=n {
        let next = point(k);
        let rise = next.1 - last.1;
        assert!(rise > 0.0);
        let (lo, hi) = (last.1.max(from), next.1.min(to));
        if hi > lo {
            let wide = |z: f64| last.0 + (next.0 - last.0) * (z - last.1) / rise;
            sum += PI * (hi - lo) * (wide(lo).powi(2) + wide(lo) * wide(hi) + wide(hi).powi(2)) / 3.0;
        }
        last = next;
    }
    sum
}

#[test]
fn a_can_with_flat_ends() {
    let (r, h) = (20.0, 30.0);
    let can = turned(PathBuilder::new(v2(r, 0.0)).line_to(v2(r, h)).line_to(v2(0.0, h)).line_to(v2(0.0, 0.0)));
    let (foot, top) = (at(&can, 0.0), at(&can, h));
    for t in [0.5, 2.0, 9.0] {
        for (open, tall) in [(vec![], h - 2.0 * t), (vec![foot], h - t), (vec![top], h - t), (vec![foot, top], h)] {
            let shell = tweak::shell(&can, &open, t, 2).unwrap();
            validate(&shell).unwrap();
            let expected = PI * (r * r * h - (r - t) * (r - t) * tall);
            assert!((volume(&shell) - expected).abs() < 1e-8 * expected, "{t} {open:?}: {} instead of {expected}", volume(&shell));
        }
    }
    // Walls with no room for a hollow between them are still refused.
    for (open, t) in [(vec![], 15.0), (vec![], 16.0), (vec![foot], 20.0), (vec![foot], 21.0)] {
        tweak::shell(&can, &open, t, 2).unwrap_err();
    }
}

#[test]
fn a_bell_from_a_spline() {
    let bell = turned(PathBuilder::new(v2(40.0, 0.0)).spline_to(side()).line_to(v2(0.0, HEIGHT)).line_to(v2(0.0, 0.0)));
    let whole = inside(0.0, 0.0, HEIGHT);
    assert!((volume(&bell) - whole).abs() < 1e-7 * whole, "{} instead of {whole}", volume(&bell));
    let (foot, top) = (at(&bell, 0.0), at(&bell, HEIGHT));
    for t in [0.5, 2.0] {
        for (open, from, to) in [(vec![], t, HEIGHT - t), (vec![foot], 0.0, HEIGHT - t), (vec![foot, top], 0.0, HEIGHT)] {
            let shell = tweak::shell(&bell, &open, t, 2).unwrap();
            validate(&shell).unwrap();
            let expected = whole - inside(t, from, to);
            println!("walls of {t}, {} open: {} and {expected}", open.len(), volume(&shell));
            assert!((volume(&shell) - expected).abs() < 1e-6 * expected, "{t} {open:?}: {} instead of {expected}", volume(&shell));
        }
    }
    // The neck is about 11 from the axis at its narrowest.
    tweak::shell(&bell, &[foot], 13.0, 2).unwrap_err();
}
