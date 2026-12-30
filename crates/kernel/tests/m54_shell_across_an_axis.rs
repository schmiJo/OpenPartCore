//! Shells of parts turned all the way round, with flat ends that go across the axis. Such an end is one face with nothing in
//! its middle, and the point left over there once had every one of these shells refused.

use coreshape::math::{v2, v3, Frame};
use coreshape::profile::{PathBuilder, Profile};
use coreshape::spline::Spline;
use coreshape::validate::validate;
use coreshape::{blend, build, mass_properties, tweak, Body};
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

/// The same bell with a ball rolled round its top, and both ends open. At the foot the wall ends at the moved side. The flat top
/// runs smoothly into the round, so there the opening is cut straight down, as far in from the round as the walls are thick.
#[test]
fn a_bell_with_its_top_rounded_and_both_ends_open() {
    let bell = turned(PathBuilder::new(v2(40.0, 0.0)).spline_to(side()).line_to(v2(0.0, HEIGHT)).line_to(v2(0.0, 0.0)));
    let rim: Vec<usize> = bell.faces[at(&bell, HEIGHT)].loops.iter().flatten().map(|c| c.edge).collect();
    let ball = 4.0;
    let bell = blend::fillet(&bell, &rim, ball, 2).unwrap();
    let (foot, top) = (at(&bell, 0.0), at(&bell, HEIGHT));
    // The ball's middle is its radius below the top and as far in from the side, and touches the side straight across from there.
    let s = side();
    let (mut lo, mut hi) = (0.5, 1.0);
    let middle = |u: f64| {
        let (p, way) = (s.eval(u), (s.eval((u + 1e-6).min(1.0)) - s.eval(u - 1e-6)).normalized());
        (p.x - way.y * ball, p.y + way.x * ball, -way.x)
    };
    for _ in 0..60 {
        let u = (lo + hi) / 2.0;
        if middle(u).1 < HEIGHT - ball { lo = u } else { hi = u }
    }
    let (across, _, down) = middle(lo);
    // What the outline moved in by `t` takes up between the foot and a height: the side up to where the round starts, and then
    // the round, for as long as the ball is bigger than the walls are thick.
    let turned_in = |t: f64, to: f64| {
        let left = ball - t;
        if left <= 0.0 {
            return inside(t, 0.0, to);
        }
        let start = HEIGHT - ball + left * down;
        let up = |h: f64| PI * ((across * across + left * left) * h - h.powi(3) / 3.0 + across * (h * (left * left - h * h).max(0.0).sqrt() + left * left * (h / left).clamp(-1.0, 1.0).asin()));
        inside(t, 0.0, start) + up(to - (HEIGHT - ball)) - up(start - (HEIGHT - ball))
    };
    let whole = turned_in(0.0, HEIGHT);
    assert!((volume(&bell) - whole).abs() < 1e-6 * whole, "{} instead of {whole}", volume(&bell));
    for t in [0.5, 2.0, 3.5, 5.0] {
        let shell = tweak::shell(&bell, &[foot, top], t, 3).unwrap();
        validate(&shell).unwrap();
        let expected = whole - turned_in(t, HEIGHT - t) - PI * (across - t).powi(2) * t;
        println!("walls of {t}: {} and {expected}", volume(&shell));
        assert!((volume(&shell) - expected).abs() < 1e-6 * whole, "{t}: {} instead of {expected}", volume(&shell));
        assert_eq!(shell.solid_count(), 1);
    }
    // Walls as thick as the top is wide leave nothing to open there.
    tweak::shell(&bell, &[foot, top], across + 0.5, 3).unwrap_err();
}
