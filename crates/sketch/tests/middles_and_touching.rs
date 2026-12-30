//! Points halfway along arcs, and distances of nothing at all.

use coreshape_sketch::fuzz::{violations, CHECK_TOLERANCE};
use coreshape_sketch::*;

fn solved(s: &Sketch, what: &str) -> Solved {
    let out = s.solve().unwrap_or_else(|e| panic!("{what}: {}", e.message));
    let off = violations(&out.sketch, CHECK_TOLERANCE);
    assert!(off.is_empty(), "{what}: {off:?}");
    out
}

fn place(s: &Sketch, id: EntityId) -> P2 {
    match s.entity(id).unwrap().geometry {
        Geometry::Point { at } => at,
        ref other => panic!("{other:?}"),
    }
}

fn hold(s: &mut Sketch, what: Ref, at: &[f64]) {
    s.constrain(Rule::Fix { what, at: at.to_vec() });
}

#[test]
fn a_point_is_halfway_along_an_arc_wherever_it_starts() {
    for (from, to) in [(0.0, 90.0), (10.0, 40.0), (200.0, 530.0), (-60.0, 121.0), (170.0, 190.0)] {
        for start in 0..12 {
            let turn = (start as f64 * 30.0 + 1.0f64).to_radians();
            let mut s = Sketch::new();
            let arc = s.arc([3.0, -2.0], 7.0, from, to);
            let Geometry::Arc { start: a, end: b, .. } = s.entity(arc).unwrap().geometry else { panic!() };
            hold(&mut s, arc.whole(), &[3.0, -2.0, 7.0, a[0], a[1], b[0], b[1]]);
            // Right across from the middle too, where halfway round the other way is.
            let p = s.point(3.0 + 5.0 * turn.cos(), -2.0 + 5.0 * turn.sin());
            s.constrain(Rule::Midpoint { point: p.whole(), line: arc });
            let what = format!("{from} to {to}, from {start}");
            let out = solved(&s, &what);
            assert_eq!(out.analysis.dof, 0, "{what}");
            let (at, middle) = (place(&out.sketch, p), ((from + to) / 2.0f64).to_radians());
            let want = [3.0 + 7.0 * middle.cos(), -2.0 + 7.0 * middle.sin()];
            assert!((at[0] - want[0]).hypot(at[1] - want[1]) < 1e-7, "{what}: {at:?} isn't {want:?}");
        }
    }
}

#[test]
fn an_arc_moves_to_have_its_middle_at_a_point() {
    let mut s = Sketch::new();
    let arc = s.arc([0.0, 0.0], 10.0, 0.0, 90.0);
    let p = s.point(9.0, 9.0);
    hold(&mut s, p.whole(), &[9.0, 9.0]);
    hold(&mut s, arc.start(), &[10.0, 0.0]);
    hold(&mut s, arc.end(), &[0.0, 10.0]);
    s.constrain(Rule::Midpoint { point: p.whole(), line: arc });
    let out = solved(&s, "through three points");
    let Geometry::Arc { center, radius, .. } = out.sketch.entity(arc).unwrap().geometry else { panic!() };
    // Through (10, 0), (9, 9) and (0, 10), about a point on the diagonal: 2c^2 - 20c + 100 = 2(9 - c)^2.
    assert!((center[0] - 31.0 / 8.0).abs() < 1e-7 && (center[1] - 31.0 / 8.0).abs() < 1e-7, "{center:?}");
    assert!((radius - (9.0 - 31.0 / 8.0) * 2.0f64.sqrt()).abs() < 1e-7, "{radius}");
}

/// Each pair of things a distance goes between, with how much freedom touching takes from them.
#[test]
fn a_distance_of_nothing_makes_two_things_touch() {
    type Make = fn(&mut Sketch) -> (Ref, Ref);
    let pairs: [(&str, Make, usize); 7] = [
        ("two points", |s| (s.point(1.0, 2.0).whole(), s.point(6.0, -3.0).whole()), 2),
        ("a point and a line", |s| (s.point(1.0, 2.0).whole(), s.line([5.0, 0.0], [8.0, 9.0]).whole()), 1),
        ("a line and a point", |s| (s.line([5.0, 0.0], [8.0, 9.0]).whole(), s.point(1.0, 2.0).whole()), 1),
        ("a point and a circle", |s| (s.point(1.0, 2.0).whole(), s.circle([9.0, 0.0], 3.0).whole()), 1),
        ("a line and a circle", |s| (s.line([5.0, 0.0], [8.0, 9.0]).whole(), s.circle([14.0, 0.0], 3.0).whole()), 1),
        ("two circles", |s| (s.circle([0.0, 0.0], 2.0).whole(), s.circle([9.0, 1.0], 3.0).whole()), 1),
        ("two lines", |s| (s.line([0.0, 0.0], [9.0, 1.0]).whole(), s.line([0.0, 5.0], [9.0, 4.0]).whole()), 1),
    ];
    for (what, make, takes) in pairs {
        let mut s = Sketch::new();
        let (a, b) = make(&mut s);
        let free = s.analyze().unwrap().dof;
        let d = s.constrain(Rule::Distance { a, b: Some(b), value: 0.0.into() });
        let out = solved(&s, what);
        assert_eq!(out.analysis.dof + takes, free, "{what}");
        assert!(out.sketch.measure(d).unwrap().abs() < 1e-7, "{what}");
        // From there to a distance and back, as when it's typed in.
        let mut s = out.sketch;
        for v in [2.5, 0.0, 1.0] {
            s.set_value(d, v).unwrap();
            s = solved(&s, &format!("{what} at {v}")).sketch;
            assert!((s.measure(d).unwrap() - v).abs() < 1e-7, "{what} at {v}: {}", s.measure(d).unwrap());
        }
    }
}

#[test]
fn what_still_cannot_be_is_refused() {
    let mut s = Sketch::new();
    let l = s.line([0.0, 0.0], [10.0, 0.0]);
    let (p, e) = (s.point(3.0, 3.0), s.ellipse([20.0, 0.0], [25.0, 0.0], 2.0));
    for (rule, why) in [
        (Rule::Distance { a: l.whole(), b: None, value: 0.0.into() }, "must be positive"),
        (Rule::Distance { a: p.whole(), b: Some(l.whole()), value: (-1.0).into() }, "positive or 0"),
        (Rule::Midpoint { point: p.whole(), line: e }, "not a line"),
    ] {
        let mut t = s.clone();
        t.constrain(rule);
        let said = t.solve().err().expect(why).message;
        assert!(said.contains(why), "{said}");
    }
}
