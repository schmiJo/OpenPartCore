//! The two ways of measuring parts with moved free-form faces, held against volumes known without the kernel.

use coreshape::measuring::depends_on_measuring;
use coreshape::spline::Spline;
use coreshape::*;
use std::f64::consts::TAU;

fn oval(a: f64, b: f64) -> Profile {
    let round = Spline::ellipse_arc(Vec3::ZERO, Vec3::X, Vec3::Y, a, b, 0.0, TAU).unwrap();
    Profile::new(PathBuilder::new(v2(a, 0.0)).spline_to(round).close())
}

fn hollow(a: f64, b: f64, h: f64, t: f64) -> (Body, Body) {
    let section = oval(a, b);
    let at = |z: f64| Frame { origin: v3(0.0, 0.0, z), ..Frame::WORLD };
    let whole = loft(&[(&section, at(0.0)), (&section, at(h / 3.0)), (&section, at(h))], 1).unwrap();
    let hollowed = shell(&whole, &[], t, 2).unwrap();
    (whole, hollowed)
}

/// An ellipse's length, as a sum around it, which for something smooth that closes up is right to rounding.
fn length(a: f64, b: f64) -> f64 {
    const N: usize = 4000;
    (0..N).map(|i| TAU * i as f64 / N as f64).map(|u| (a * u.sin()).hypot(b * u.cos())).sum::<f64>() * TAU / N as f64
}

/// A line inside an ellipse and t away from it takes in its area, less its length times t, and a circle's of radius t more.
#[test]
fn both_ways_give_the_known_volume_of_a_hollowed_oval() {
    for (a, b, h, t) in [(18.0, 15.0, 90.0, 3.0), (15.0, 13.0, 120.0, 1.5)] {
        let (whole, hollowed) = hollow(a, b, h, t);
        let inside = PI * a * b - length(a, b) * t + PI * t * t;
        let volume = PI * a * b * h - inside * (h - 2.0 * t);
        assert!(depends_on_measuring(&hollowed) && !depends_on_measuring(&whole));
        for way in [Measuring::Quick, Measuring::AsBefore] {
            let got = measured(way, || mass_properties(&hollowed));
            assert!((got.volume - volume).abs() < 1e-9 * volume, "{way:?}: {} for {volume}", got.volume);
        }
    }
}

/// It has to be asked for, holds for just what it's asked for, and only makes a difference on a moved face.
#[test]
fn what_does_not_say_is_measured_as_before() {
    let (whole, hollowed) = hollow(18.0, 13.0, 40.0, 2.0);
    let bits = |b: &Body| {
        let m = mass_properties(b);
        [m.volume, m.area, m.volume_error].map(f64::to_bits)
    };
    let before = bits(&hollowed);
    assert_eq!(measured(Measuring::AsBefore, || bits(&hollowed)), before);
    let quick = measured(Measuring::Quick, || {
        assert_eq!(measured(Measuring::AsBefore, || bits(&hollowed)), before);
        bits(&hollowed)
    });
    assert_eq!(bits(&hollowed), before);
    // Shared among threads or not, in the same way for each.
    assert_eq!(par::map(&[&hollowed, &whole, &hollowed], |b| bits(b), |_| {})[2], before);
    assert_eq!(measured(Measuring::Quick, || par::map(&[&hollowed, &whole, &hollowed], |b| bits(b), |_| {}))[2], quick);
    assert_eq!(measured(Measuring::Quick, || bits(&whole)), bits(&whole));
    // One that panics doesn't leave it on.
    assert!(std::panic::catch_unwind(|| measured(Measuring::Quick, || panic!("on purpose"))).is_err());
    assert_eq!(bits(&hollowed), before);
}
