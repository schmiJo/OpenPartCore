//! What's drawn on one side of something projected from a part stays there when the part moves it.

use coreshape_sketch::*;

fn from() -> json::Value {
    json::parse(r#"{"edge": {"between": ["f1:end", "f1:side.1"]}}"#).unwrap()
}

fn line(x: f64) -> Geometry {
    Geometry::Line { start: [x, 0.0], end: [x, 40.0] }
}

fn rim(x: f64, radius: f64) -> Geometry {
    Geometry::Circle { center: [x, 10.0], radius }
}

/// A sketch with something projected at `at`, which `more` draws the rest of.
fn with(at: Geometry, more: impl Fn(&mut Sketch, EntityId)) -> (Sketch, EntityId) {
    let mut s = Sketch::new();
    let edge = s.project(from());
    s.place_projected(edge, at).unwrap();
    more(&mut s, edge);
    (s, edge)
}

fn moved(s: &Sketch, id: EntityId, to: Geometry) -> Result<Solved, SketchError> {
    let mut s = s.clone();
    s.place_projected(id, to).unwrap();
    s.solve()
}

fn x_of(s: &Solved, id: EntityId) -> f64 {
    match s.sketch.entity(id).unwrap().geometry {
        Geometry::Line { start, .. } => start[0],
        Geometry::Circle { center, .. } | Geometry::Arc { center, .. } => center[0],
        Geometry::Point { at } => at[0],
        ref other => panic!("{other:?}"),
    }
}

fn distance(a: Ref, b: Ref, value: f64) -> Rule {
    Rule::Distance { a, b: Some(b), value: value.into() }
}

const PLACES: [f64; 9] = [62.0, 64.0, 70.0, 58.0, 57.0, 54.0, 50.0, 20.0, -30.0];

#[test]
fn a_line_stays_on_its_side_of_an_edge() {
    for (drawn, side) in [(57.0, -3.0), (63.0, 3.0)] {
        for flip in [false, true] {
            let own = EntityId(2);
            let (s, edge) = with(line(60.0), |s, edge| {
                let l = s.line([drawn, 5.0], [drawn, 20.0]);
                s.constrain(Rule::Vertical { a: l.whole(), b: None });
                let (a, b) = if flip { (edge, l) } else { (l, edge) };
                s.constrain(distance(a.whole(), b.whole(), 3.0));
            });
            for x in PLACES {
                let done = moved(&s, edge, line(x)).unwrap();
                assert!((x_of(&done, own) - x - side).abs() < 1e-9, "{drawn} at {x}: {}", x_of(&done, own));
                // The edge of the part may run the other way then.
                let turned = Geometry::Line { start: [x, 40.0], end: [x, 0.0] };
                let done = moved(&s, edge, turned).unwrap();
                assert!((x_of(&done, own) - x - side).abs() < 1e-9, "{drawn} at {x}, turned: {}", x_of(&done, own));
                // Solved, it's as if it were drawn there.
                let again = moved(&done.sketch, edge, line(x - 20.0)).unwrap();
                assert!((x_of(&again, own) - x + 20.0 - side).abs() < 1e-9);
                assert!(done.sketch.projected().all(|e| e.projection.as_ref().unwrap().drawn.is_none()));
            }
        }
    }
}

#[test]
fn so_does_what_goes_by_that_line() {
    let (s, edge) = with(line(60.0), |s, edge| {
        let mut last = edge;
        for x in [57.0, 50.0, 48.0] {
            let l = s.line([x, 5.0], [x, 20.0]);
            s.constrain(Rule::Vertical { a: l.whole(), b: None });
            s.constrain(distance(l.whole(), last.whole(), if x == 57.0 { 3.0 } else if x == 50.0 { 7.0 } else { 2.0 }));
            last = l;
        }
        // And a point and a circle beside it.
        let p = s.point(45.0, 10.0);
        s.constrain(distance(p.whole(), last.whole(), 3.0));
        let c = s.circle([40.0, 10.0], 2.0);
        s.constrain(Rule::Radius { of: c, value: 2.0.into() });
        s.constrain(distance(c.whole(), last.whole(), 6.0));
        let t = s.circle([46.0, 30.0], 2.0);
        s.constrain(Rule::Radius { of: t, value: 2.0.into() });
        s.constrain(Rule::Tangent { a: t, b: last });
    });
    for x in PLACES {
        let done = moved(&s, edge, line(x)).unwrap();
        for (id, by) in [(2, -3.0), (3, -10.0), (4, -12.0), (5, -15.0), (6, -20.0), (7, -14.0)] {
            assert!((x_of(&done, EntityId(id)) - x - by).abs() < 1e-8, "{id} at {x}: {}", x_of(&done, EntityId(id)));
        }
    }
}

#[test]
fn a_circle_round_a_rim_stays_round_it() {
    for (radius, side) in [(5.0, 1.0), (3.0, -1.0)] {
        let own = EntityId(2);
        let (s, hole) = with(rim(40.0, 4.0), |s, hole| {
            let c = s.circle([40.0, 10.0], radius);
            s.constrain(Rule::Concentric { a: c, b: hole });
            s.constrain(distance(c.whole(), hole.whole(), 1.0));
        });
        for (x, r) in [(40.5, 4.0), (42.0, 4.0), (90.0, 4.0), (0.0, 6.0), (42.0, 2.0)] {
            let done = moved(&s, hole, rim(x, r)).unwrap();
            let Geometry::Circle { center, radius } = done.sketch.entity(own).unwrap().geometry else { panic!() };
            assert!((center[0] - x).abs() < 1e-9 && (radius - r - side).abs() < 1e-9, "{x} {r}: {center:?} {radius}");
        }
        // There's no room for one inside.
        if side < 0.0 {
            assert!(moved(&s, hole, rim(42.0, 0.5)).is_err());
        }
    }
}

#[test]
fn points_and_circles_beside_a_corner_or_a_rim_stay_beside_it() {
    // Drawn at 50, level with what's at 60.
    let level = |s: &mut Sketch, id: EntityId, at: Ref| {
        let own = if matches!(s.entity(id).unwrap().geometry, Geometry::Point { .. }) { id.whole() } else { id.center() };
        s.constrain(Rule::Horizontal { a: own, b: Some(at) });
    };
    let corner = |x: f64| Geometry::Point { at: [x, 10.0] };
    let (s, id) = with(corner(60.0), |s, c| {
        let p = s.point(50.0, 10.0);
        level(s, p, c.whole());
        s.constrain(distance(p.whole(), c.whole(), 10.0));
        let l = s.line([48.0, 0.0], [48.0, 20.0]);
        s.constrain(Rule::Vertical { a: l.whole(), b: None });
        s.constrain(distance(c.whole(), l.whole(), 12.0));
    });
    for x in PLACES {
        let done = moved(&s, id, corner(x)).unwrap();
        assert!((x_of(&done, EntityId(2)) - x + 10.0).abs() < 1e-8 && (x_of(&done, EntityId(3)) - x + 12.0).abs() < 1e-8, "{x}");
    }
    let (s, id) = with(rim(60.0, 4.0), |s, c| {
        let p = s.point(50.0, 10.0);
        level(s, p, c.center());
        s.constrain(distance(p.whole(), c.whole(), 6.0));
        let o = s.circle([50.0, 10.0], 3.0);
        level(s, o, c.center());
        s.constrain(Rule::Radius { of: o, value: 3.0.into() });
        s.constrain(distance(o.whole(), c.whole(), 3.0));
        let t = s.circle([53.0, 10.0], 3.0);
        level(s, t, c.center());
        s.constrain(Rule::Radius { of: t, value: 3.0.into() });
        s.constrain(Rule::Tangent { a: t, b: c });
        let l = s.line([53.0, 0.0], [53.0, 20.0]);
        s.constrain(Rule::Vertical { a: l.whole(), b: None });
        s.constrain(distance(l.whole(), c.whole(), 3.0));
        let l = s.line([56.0, 0.0], [56.0, 20.0]);
        s.constrain(Rule::Vertical { a: l.whole(), b: None });
        s.constrain(Rule::Tangent { a: l, b: c });
        let p = s.point(58.0, 10.0);
        level(s, p, c.center());
        s.constrain(distance(p.whole(), c.whole(), 2.0));
    });
    for x in PLACES {
        let done = moved(&s, id, rim(x, 4.0)).unwrap();
        for (own, by) in [(2, -10.0), (3, -10.0), (4, -7.0), (5, -7.0), (6, -4.0), (7, -2.0)] {
            assert!((x_of(&done, EntityId(own)) - x - by).abs() < 1e-8, "{own} at {x}: {}", x_of(&done, EntityId(own)));
        }
    }
}

#[test]
fn where_nothing_is_passed_the_result_is_the_same_to_the_last_bit() {
    let mut compared = 0;
    for k in 0..400 {
        // Drawn a little off, so that there's something to solve.
        let off = (k * 37 % 101) as f64 * 0.007;
        let (s, id) = with(line(60.0), |s, edge| {
            let a = s.line([52.0 + off, 5.0 - off], [51.0 - off, 21.0]);
            s.constrain(distance(a.whole(), edge.whole(), 8.0));
            s.constrain(Rule::Parallel { a, b: edge });
            let c = s.circle([44.0 - off, 12.0 + off], 3.0 + off);
            s.constrain(distance(c.whole(), a.whole(), 2.0));
            s.constrain(distance(c.whole(), edge.whole(), 10.0));
            let p = s.point(43.0 + off, 11.0);
            s.constrain(distance(p.whole(), c.whole(), 1.0));
            s.constrain(distance(p.whole(), edge.whole(), 17.0));
        });
        let mut now = s.clone();
        let x = 57.0 + (k * 53 % 97) as f64 * 0.3;
        now.place_projected(id, Geometry::Line { start: [x, 0.0], end: [x + off, 40.0] }).unwrap();
        // Read from a file it's as if it had been drawn there.
        let as_if = Sketch::from_json(&now.to_json()).unwrap();
        assert!(now.entity(id).unwrap().projection.as_ref().unwrap().drawn.is_some());
        let bits = |s: Result<Solved, SketchError>| s.map(|s| s.sketch.to_json().to_text()).map_err(|e| e.message);
        assert_eq!(bits(now.solve()), bits(as_if.solve()), "{k}");
        compared += usize::from(now.solve().is_ok());
    }
    assert!(compared > 350, "{compared}");
}
