//! Ends that are each held on the other's curve, where the two curves are tangent. Between them that says that both ends are in
//! the one place where the curves touch, and that's where they have to come out, or the outline is open there.

use coreshape_sketch::rng::Rng;
use coreshape_sketch::*;

type P2 = [f64; 2];

fn dist(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn ends(s: &Sketch, id: EntityId) -> [P2; 2] {
    match s.entity(id).unwrap().geometry {
        Geometry::Line { start, end } | Geometry::Arc { start, end, .. } => [start, end],
        _ => panic!("no ends"),
    }
}

/// How the arc's end and the line's are held together: each on the other's curve, or as one point.
#[derive(Clone, Copy, PartialEq)]
enum Held {
    OnCurves,
    AsOne,
}

fn hold(s: &mut Sketch, held: Held, p: Ref, q: Ref) -> Vec<ConstraintId> {
    let rules = match held {
        Held::OnCurves => vec![Rule::Coincident { a: p, b: q.entity.whole() }, Rule::Coincident { a: q, b: p.entity.whole() }],
        Held::AsOne => vec![Rule::Coincident { a: p, b: q }],
    };
    rules.into_iter().map(|r| s.constrain(r)).collect()
}

/// A plate with a round side: an arc, and three lines round from its start to its end, where only tangency closes it.
fn plate(held: Held, off: P2) -> (Sketch, EntityId, EntityId) {
    let mut s = Sketch::new();
    let arc = s.arc([0.0, -2.0], 8.0, 90.0, 270.0);
    let top = s.line([0.0, 8.0], [35.0, 8.0]);
    let side = s.line([35.0, 8.0], [35.0, -10.0]);
    let low = s.line([35.0, -10.0], [off[0], -8.0 + off[1]]);
    s.constrain(Rule::Coincident { a: top.start(), b: arc.start() });
    s.constrain(Rule::Coincident { a: side.start(), b: top.end() });
    s.constrain(Rule::Coincident { a: low.start(), b: side.end() });
    hold(&mut s, held, low.end(), arc.end());
    s.constrain(Rule::Tangent { a: top, b: arc });
    s.constrain(Rule::Tangent { a: low, b: arc });
    s.constrain(Rule::Horizontal { a: top.whole(), b: None });
    s.constrain(Rule::Diameter { of: arc, value: 16.0.into() });
    (s, arc, low)
}

#[test]
fn an_outline_closes_where_a_line_touches_an_arc() {
    let mut rng = Rng::new(5);
    for round in 0..200 {
        let off = if round == 0 { [0.0, 0.0] } else { [rng.range(-3.0, 3.0), rng.range(-2.0, 2.0)] };
        let (s, arc, low) = plate(Held::OnCurves, off);
        let solved = s.solve().unwrap_or_else(|e| panic!("{off:?}: {e}"));
        let (p, q) = (ends(&solved.sketch, low)[1], ends(&solved.sketch, arc)[1]);
        assert!(dist(p, q) < 1e-8, "{off:?}: {:e} apart", dist(p, q));
        let regions = solved.sketch.arrangement().regions;
        assert_eq!(regions.len(), 1, "{off:?}");
        // It says the same as holding the two ends as one point does, and comes out the same.
        let (as_one, ..) = plate(Held::AsOne, off);
        let one = as_one.solve().unwrap();
        assert_eq!(solved.analysis.dof, one.analysis.dof);
        assert!(solved.analysis.redundant.is_empty() && one.analysis.redundant.is_empty());
        assert!((regions[0].area() - one.sketch.arrangement().regions[0].area()).abs() < 1e-5, "{off:?}");
        // Solved once, it stays, also through what a file holds.
        let again = Sketch::from_json(&solved.sketch.to_json()).unwrap().solve().unwrap().sketch;
        assert!(dist(ends(&again, low)[1], p) < 1e-8);
    }
}

#[test]
fn arcs_that_touch_end_there() {
    let mut rng = Rng::new(6);
    for round in 0..200 {
        // Side by side like an S, and one inside the other.
        let inside = round % 2 == 1;
        let (mut s, off) = (Sketch::new(), [rng.range(-0.3, 0.3), rng.range(-0.3, 0.3)]);
        let a = s.arc([0.0, 0.0], 5.0, 0.0, 90.0);
        let b = if inside { s.arc([2.0 + off[0], off[1]], 3.0, 0.0, 200.0) } else { s.arc([8.0 + off[0], off[1]], 3.0, 180.0, 300.0) };
        s.fix(a.center()).unwrap();
        s.constrain(Rule::Radius { of: a, value: 5.0.into() });
        s.constrain(Rule::Radius { of: b, value: 3.0.into() });
        hold(&mut s, Held::OnCurves, a.start(), b.start());
        s.constrain(Rule::Tangent { a, b });
        let solved = s.solve().unwrap_or_else(|e| panic!("{off:?} {inside}: {e}")).sketch;
        let (p, q) = (ends(&solved, a)[0], ends(&solved, b)[0]);
        assert!(dist(p, q) < 1e-8, "{off:?} {inside}: {:e} apart", dist(p, q));
        assert!((p[0].hypot(p[1]) - 5.0).abs() < 1e-8);
        let Geometry::Arc { center, .. } = solved.entity(b).unwrap().geometry else { panic!() };
        assert!((center[0].hypot(center[1]) - if inside { 2.0 } else { 8.0 }).abs() < 1e-8);
        assert!((dist(p, center) - 3.0).abs() < 1e-8);
    }
}

/// Two arcs of one circle are tangent all along, so their ends aren't held in one place by being on each other.
#[test]
fn arcs_of_one_circle_can_overlap() {
    let mut s = Sketch::new();
    let (a, b) = (s.arc([0.0, 0.0], 5.0, 0.0, 100.0), s.arc([0.0, 0.0], 5.0, 60.0, 180.0));
    hold(&mut s, Held::OnCurves, a.end(), b.start());
    s.constrain(Rule::Tangent { a, b });
    let solved = s.solve().unwrap().sketch;
    assert!(dist(ends(&solved, a)[1], ends(&solved, b)[0]) > 3.0);
}

/// Without the tangency the line crosses the circle, in two places, and the ends can be one at each.
#[test]
fn ends_on_curves_that_cross_stay_apart() {
    let mut s = Sketch::new();
    let arc = s.arc([0.0, 0.0], 5.0, 90.0, 180.0);
    let line = s.line([10.0, 0.5], [5.0, 0.5]);
    hold(&mut s, Held::OnCurves, line.end(), arc.end());
    let solved = s.solve().unwrap().sketch;
    assert!(dist(ends(&solved, line)[1], ends(&solved, arc)[1]) > 5.0);
}

/// What can't be met is told as before, by what each constraint says itself.
#[test]
fn a_conflict_names_the_constraints_it_is_about() {
    let mut s = Sketch::new();
    let arc = s.arc([0.0, 0.0], 5.0, 180.0, 270.0);
    let line = s.line([10.0, -5.0], [0.1, -5.0]);
    let held = hold(&mut s, Held::OnCurves, line.end(), arc.end());
    s.constrain(Rule::Tangent { a: line, b: arc });
    s.fix(arc.center()).unwrap();
    s.constrain(Rule::Radius { of: arc, value: 5.0.into() });
    // A line's end 7 from the middle isn't on an arc of radius 5.
    let far = s.constrain(Rule::Distance { a: line.end(), b: Some(arc.center()), value: 7.0.into() });
    let why = s.solve().unwrap_err();
    assert_eq!(why.kind, ErrorKind::Conflict, "{why}");
    assert!(why.constraints.contains(&held[0]) && why.constraints.contains(&far) && !why.constraints.contains(&held[1]), "{why}");
}

#[test]
fn dragging_keeps_them_together() {
    let (s, arc, low) = plate(Held::OnCurves, [0.0, 0.0]);
    let mut drag = DragSession::begin(&s, Grab::Point(low.start())).unwrap();
    for k in 1..=40 {
        drag.move_to([35.0 + 0.2 * k as f64, -10.0 - 0.3 * k as f64]);
        let now = drag.sketch();
        assert!(dist(ends(&now, low)[1], ends(&now, arc)[1]) < 1e-7, "step {k}");
    }
}
