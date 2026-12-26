//! Sketches where curves only just touch, through to the extrude. Rounding can make two crossings of a tangency, a hair apart,
//! and a piece between them that no profile takes. Every area here is known without the kernel.

use coreshape::mass_properties;
use coreshape_document::{Document, StepState};
use coreshape_sketch::*;
use std::f64::consts::PI;

type P = [f64; 2];

/// Turned about the origin.
fn turned(p: P, a: f64) -> P {
    let (s, c) = a.sin_cos();
    [p[0] * c - p[1] * s, p[0] * s + p[1] * c]
}

/// What's wrong with a sketch whose regions should have these areas, if anything: its regions, and what each extrudes to.
fn wrong(s: &Sketch, want: &[f64]) -> Option<String> {
    let found = s.arrangement();
    let mut areas: Vec<f64> = found.regions.iter().map(Region::area).collect();
    areas.sort_by(f64::total_cmp);
    let mut want = want.to_vec();
    want.sort_by(f64::total_cmp);
    if areas.len() != want.len() || areas.iter().zip(&want).any(|(a, w)| (a - w).abs() > 1e-5 * w.max(1.0)) {
        return Some(format!("areas {areas:?} for {want:?}"));
    }
    for r in &found.regions {
        let mut picked = s.clone();
        picked.pick_regions(&[r.id]);
        match extruded(&picked) {
            Ok(volume) if (volume - 2.0 * r.area()).abs() < 1e-5 * volume => {}
            Ok(volume) => return Some(format!("a region of {} extrudes to {volume}", r.area())),
            Err(why) => return Some(why),
        }
    }
    None
}

fn extruded(s: &Sketch) -> Result<f64, String> {
    let text = format!(
        r#"{{"format":"coreshape-document","version":1,"units":"mm","next_id":3,"parameters":[],"features":[{{"id":1,"name":"a","type":"constrained_sketch","sketch":{}}},{{"id":2,"name":"b","type":"extrude","sketch":1,"length":2,"mode":"new_body"}}]}}"#,
        s.to_json().to_text()
    );
    let mut doc = Document::load_text(&text).map_err(|e| e.to_string())?;
    let out = doc.rebuild(None);
    for step in &out.steps {
        if let StepState::Failed(why) = &step.state {
            return Err(why.to_string());
        }
    }
    Ok(out.bodies.iter().map(|b| mass_properties(&b.body).volume).sum())
}

fn report(what: &str, bad: Vec<(usize, String)>, of: usize) {
    assert!(bad.is_empty(), "{what}: {} of {of} wrong, such as {:?}", bad.len(), &bad[..bad.len().min(4)]);
}

/// A circle and a rectangle from its middle line outward, with two sides that touch it.
fn beside(i: usize, a: f64, whole: bool) -> (Sketch, Vec<f64>) {
    let (r, c) = (3.0 + 0.217 * i as f64, [1.37 * (i % 7) as f64, 2.11 * (i % 5) as f64]);
    let w = 1.6 * r;
    let at = |x: f64, y: f64| turned([c[0] + x, c[1] + y], a);
    let mut s = Sketch::new();
    s.circle(turned(c, a), r);
    let mut line = |p: P, q: P| s.line(p, q);
    let left = if whole { -w } else { 0.0 };
    line(at(left, -r), at(w, -r));
    line(at(w, -r), at(w, r));
    line(at(w, r), at(left, r));
    let half = PI * r * r / 2.0;
    if whole {
        line(at(left, r), at(left, -r));
        // The two sides beyond the circle are regions of their own, as it touches top and bottom.
        return (s, vec![2.0 * half, 2.0 * r * w - half, 2.0 * r * w - half]);
    }
    (s, vec![2.0 * half, 2.0 * r * w - half])
}

const ANGLES: [f64; 5] = [0.0, 0.1, 0.7391, 2.0, 4.4];

#[test]
fn a_rectangle_beside_a_circle_it_touches() {
    for a in ANGLES {
        report(&format!("turned {a}"), (0..200).filter_map(|i| { let (s, want) = beside(i, a, false); wrong(&s, &want).map(|w| (i, w)) }).collect(), 200);
    }
}

#[test]
fn a_circle_between_two_sides_of_a_rectangle() {
    for a in ANGLES {
        report(&format!("turned {a}"), (0..200).filter_map(|i| { let (s, want) = beside(i, a, true); wrong(&s, &want).map(|w| (i, w)) }).collect(), 200);
    }
}

#[test]
fn circles_that_touch_outside_and_inside() {
    let mut bad = Vec::new();
    for i in 0..300 {
        let (r, q, a) = (3.0 + 0.217 * i as f64, 2.0 + 0.0931 * i as f64, 0.37 * i as f64);
        let c = [1.37 * (i % 7) as f64, 2.11 * (i % 5) as f64];
        for (d, want) in [(r + q, vec![PI * r * r, PI * q * q]), (r - q, vec![PI * q * q, PI * (r * r - q * q)])] {
            let mut s = Sketch::new();
            s.circle(c, r);
            s.circle([c[0] + d * a.cos(), c[1] + d * a.sin()], q);
            bad.extend(wrong(&s, &want).map(|w| (i, w)));
        }
    }
    report("circles", bad, 600);
}

/// Two whole circles and the lines that touch both.
#[test]
fn a_slot_drawn_as_circles_and_lines() {
    for a in ANGLES {
        let bad = (0..200).filter_map(|i| {
            let (r, l) = (3.0 + 0.217 * i as f64, 40.0 + 3.0 * i as f64);
            let at = |x: f64, y: f64| turned([x + 1.37 * (i % 7) as f64, y], a);
            let mut s = Sketch::new();
            s.circle(at(0.0, 0.0), r);
            s.circle(at(l, 0.0), r);
            s.line(at(0.0, r), at(l, r));
            s.line(at(l, -r), at(0.0, -r));
            let round = PI * r * r;
            // The circles of the longest radii here overlap for none: l is over 2r all along.
            wrong(&s, &[round, round, 2.0 * r * l - round]).map(|w| (i, w))
        });
        report(&format!("turned {a}"), bad.collect(), 200);
    }
}

/// Lines that end on a circle or a hair past or short of where they'd touch it, as near as a solver leaves them and nearer than a
/// profile's shortest piece.
#[test]
fn a_line_that_ends_near_where_it_touches() {
    let mut bad = Vec::new();
    let mut n = 0;
    for i in 0..60 {
        for off in [-9e-7, -5e-7, -1.2e-7, -3e-8, -1e-9, 1e-9, 3e-8, 1.2e-7, 5e-7, 9e-7] {
            for a in [0.0, 0.7391] {
                let (r, w) = (3.0 + 0.517 * i as f64, 40.0);
                let at = |x: f64, y: f64| turned([x, y], a);
                let mut s = Sketch::new();
                s.circle([0.0, 0.0], r);
                s.line(at(off, -r), at(w, -r));
                s.line(at(w, -r), at(w, r));
                s.line(at(w, r), at(-off, r));
                let round = PI * r * r;
                n += 1;
                bad.extend(wrong(&s, &[round, 2.0 * r * w - round / 2.0]).map(|w| (i, format!("{off:e}: {w}"))));
            }
        }
    }
    report("ends", bad, n);
}

/// A line across a corner, or through where a line meets an arc, cutting off less than a profile's shortest piece.
#[test]
fn a_line_that_cuts_off_next_to_nothing() {
    let mut bad = Vec::new();
    let mut n = 0;
    for off in [2e-8, 1.5e-7, 4e-7, 6e-7] {
        for a in ANGLES {
            let at = |x: f64, y: f64| turned([x, y], a);
            let mut s = Sketch::new();
            for (p, q) in [([0.0, 0.0], [20.0, 0.0]), ([20.0, 0.0], [20.0, 10.0]), ([20.0, 10.0], [0.0, 10.0]), ([0.0, 10.0], [0.0, 0.0])] {
                s.line(at(p[0], p[1]), at(q[0], q[1]));
            }
            // From just beside one corner to the middle of the far side.
            s.line(at(off, 0.0), at(10.0, 10.0));
            n += 1;
            bad.extend(wrong(&s, &[50.0, 150.0]).map(|w| (0, format!("{off:e} turned {a}: {w}"))));
        }
    }
    report("corners", bad, n);
}

/// The sketch this was found on.
#[test]
fn the_sketch_that_could_not_be_extruded() {
    let r = 16.522789159038723;
    let mut s = Sketch::new();
    s.circle([0.0, 0.0], r);
    let (left, bottom, right, top) = (-0.09608571577412324, -16.522509770893517, 26.903346306880984, 16.52278915903872);
    s.line([left, bottom], [right, bottom]);
    s.line([right, bottom], [right, top]);
    s.line([right, top], [0.0, top]);
    let found = s.arrangement();
    assert!(found.regions.len() >= 2);
    for region in &found.regions {
        s.pick_regions(&[region.id]);
        let volume = extruded(&s).unwrap();
        assert!((volume - 2.0 * region.area()).abs() < 1e-6 * volume);
    }
}

/// An ellipse and a spline where a line touches them.
#[test]
fn ellipses_and_splines_that_touch_a_line() {
    let mut bad = Vec::new();
    for i in 0..60 {
        let (a, b, turn) = (6.0 + 0.31 * i as f64, 4.0 + 0.17 * i as f64, 0.21 * i as f64);
        let at = |x: f64, y: f64| turned([x, y], turn);
        let mut s = Sketch::new();
        s.ellipse([0.0, 0.0], at(a, 0.0), b);
        s.line(at(0.0, -b), at(30.0, -b));
        s.line(at(30.0, -b), at(30.0, b));
        s.line(at(30.0, b), at(0.0, b));
        bad.extend(wrong(&s, &[PI * a * b, 60.0 * b - PI * a * b / 2.0]).map(|w| (i, w)));
    }
    report("ellipses", bad, 60);
}

/// Closed splines and the lines that touch them, at any place along.
#[test]
fn lines_that_touch_a_spline() {
    let mut bad = Vec::new();
    for i in 0..60 {
        let ring: Vec<P> = (0..=8).map(|k| k as f64 * PI / 4.0).map(|t| turned([(9.0 + 0.2 * i as f64) * t.cos(), (7.0 + 0.1 * i as f64) * t.sin()], 0.3)).collect();
        let mut alone = Sketch::new();
        let id = alone.spline_through(&ring).unwrap();
        let round = alone.arrangement().regions[0].area();
        let Geometry::Spline(shape) = alone.entity(id).unwrap().geometry.clone() else { panic!() };
        // The line that touches it at a place that's no junction, and two more to close a triangle outside.
        let (t0, t1) = shape.domain();
        let (p, d) = shape.eval(t0 + (t1 - t0) * (0.03 + 0.0131 * i as f64));
        let l = d[0].hypot(d[1]);
        let (u, out) = ([d[0] / l, d[1] / l], [d[1] / l, -d[0] / l]);
        let at = |x: f64, y: f64| [p[0] + u[0] * x + out[0] * y, p[1] + u[1] * x + out[1] * y];
        let mut s = alone.clone();
        s.line(at(-3.0, 0.0), at(3.0, 0.0));
        s.line(at(3.0, 0.0), at(0.0, 5.0));
        s.line(at(0.0, 5.0), at(-3.0, 0.0));
        bad.extend(wrong(&s, &[round, 15.0]).map(|w| (i, w)));
    }
    report("splines", bad, 60);
}
