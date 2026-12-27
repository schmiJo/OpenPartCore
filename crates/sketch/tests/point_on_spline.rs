//! A point held on a spline by `coincident`: where it lands, what freedom it takes, how it drags, and what's built on it.
//! What's on the curve is worked out here from the textbook's recursive formula, and not by the solver's own evaluation.

use coreshape_sketch::fuzz::violations;
use coreshape_sketch::json;
use coreshape_sketch::*;

type P2 = [f64; 2];

/// The B-spline basis by its recursive definition.
fn basis(knots: &[f64], i: usize, p: usize, t: f64) -> f64 {
    if p == 0 {
        let last = knots[knots.len() - 1];
        let inside = knots[i] <= t && t < knots[i + 1] || t == last && knots[i] < last && knots[i + 1] == last;
        return f64::from(inside);
    }
    let part = |num: f64, den: f64| if den > 0.0 { num / den } else { 0.0 };
    part(t - knots[i], knots[i + p] - knots[i]) * basis(knots, i, p - 1, t) + part(knots[i + p + 1] - t, knots[i + p + 1] - knots[i + 1]) * basis(knots, i + 1, p - 1, t)
}

fn place(s: &SplineShape, t: f64) -> P2 {
    let mut sum = [0.0; 3];
    for (i, (q, w)) in s.points.iter().zip(&s.weights).enumerate() {
        let b = basis(&s.knots, i, s.degree, t) * w;
        sum = [sum[0] + b * q[0], sum[1] + b * q[1], sum[2] + b];
    }
    [sum[0] / sum[2], sum[1] / sum[2]]
}

fn dist(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// How far a point is from a curve between its ends, by looking everywhere along it and then closer round the best places.
fn off(s: &SplineShape, p: P2) -> f64 {
    let (a, b) = s.domain();
    let n = 600;
    let at = |i: usize| a + (b - a) * i as f64 / n as f64;
    let d = |t: f64| dist(place(s, t.clamp(a, b)), p);
    let samples: Vec<f64> = (0..=n).map(|i| d(at(i))).collect();
    let mut best = f64::INFINITY;
    for i in 0..=n {
        if (i > 0 && samples[i - 1] < samples[i]) || (i < n && samples[i + 1] < samples[i]) {
            continue;
        }
        let (mut lo, mut hi) = (at(i.saturating_sub(1)), at((i + 1).min(n)));
        for _ in 0..90 {
            let (u, v) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if d(u) < d(v) {
                hi = v;
            } else {
                lo = u;
            }
        }
        best = best.min(d(lo)).min(d(hi));
    }
    best
}

fn shape(s: &Sketch, id: EntityId) -> SplineShape {
    match &s.entity(id).unwrap().geometry {
        Geometry::Spline(shape) => (**shape).clone(),
        other => panic!("{other:?}"),
    }
}

fn point(s: &Sketch, r: Ref) -> P2 {
    match (&s.entity(r.entity).unwrap().geometry, r.part) {
        (Geometry::Point { at }, Part::Whole) => *at,
        (Geometry::Line { start, .. }, Part::Start) => *start,
        (Geometry::Line { end, .. }, Part::End) => *end,
        (Geometry::Arc { center, .. }, Part::Center) => *center,
        (Geometry::Spline(shape), Part::Control(i)) => shape.points[i as usize],
        other => panic!("{other:?}"),
    }
}

fn on(s: &mut Sketch, p: Ref, curve: EntityId) -> ConstraintId {
    s.constrain(Rule::Coincident { a: p, b: curve.whole() })
}

fn from_edge() -> json::Value {
    json::parse(r#"{"edge": {"between": ["f2:end", "f2:side.0"]}}"#).unwrap()
}

/// A spline as a part's edge gives one: fixed.
fn projected(s: &mut Sketch, shape: SplineShape) -> EntityId {
    let id = s.project(from_edge());
    s.place_projected(id, Geometry::Spline(shape.into())).unwrap();
    id
}

fn wavy() -> SplineShape {
    let mut s = SplineShape::uniform(3, vec![[0.0, 0.0], [6.0, 9.0], [12.0, -8.0], [20.0, 7.0], [27.0, -3.0], [34.0, 2.0]]).unwrap();
    s.weights = vec![1.0, 2.5, 0.6, 1.0, 3.0, 1.0];
    s
}

/// A whole circle as four quarters, which a rational spline is exactly, with a double knot at each join.
fn circle(center: P2, r: f64) -> SplineShape {
    let h = std::f64::consts::FRAC_1_SQRT_2;
    let around = [[1.0, 0.0], [1.0, 1.0], [0.0, 1.0], [-1.0, 1.0], [-1.0, 0.0], [-1.0, -1.0], [0.0, -1.0], [1.0, -1.0], [1.0, 0.0]];
    let points = around.iter().map(|q| [center[0] + r * q[0], center[1] + r * q[1]]).collect();
    SplineShape::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 3.0, 3.0, 4.0, 4.0, 4.0], points, vec![1.0, h, 1.0, h, 1.0, h, 1.0, h, 1.0]).unwrap()
}

/// y = x² from x = -3 to 3, which a parabola's three control points are exactly.
fn parabola() -> SplineShape {
    SplineShape::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![[-3.0, 9.0], [0.0, -9.0], [3.0, 9.0]], vec![1.0; 3]).unwrap()
}

/// Straight legs with sharp corners between them, as cubics whose inner knots repeat three times.
fn bent(corners: &[P2]) -> SplineShape {
    let mut points = vec![corners[0]];
    let mut knots = vec![0.0; 4];
    for (i, w) in corners.windows(2).enumerate() {
        let f = |k: f64| [w[0][0] + (w[1][0] - w[0][0]) * k, w[0][1] + (w[1][1] - w[0][1]) * k];
        points.extend([f(0.2), f(0.7), w[1]]);
        knots.extend(vec![(i + 1) as f64; if i + 2 == corners.len() { 4 } else { 3 }]);
    }
    let n = points.len();
    SplineShape::new(3, knots, points, vec![1.0; n]).unwrap()
}

#[test]
fn it_goes_to_the_nearest_place_and_takes_one_freedom() {
    for fixed in [true, false] {
        for from in [[3.0, 9.0], [13.0, -6.0], [40.0, 5.0], [-4.0, -1.0], [20.0, 300.0]] {
            let mut s = Sketch::new();
            let k = if fixed { projected(&mut s, wavy()) } else { s.spline(wavy()) };
            let p = s.point(from[0], from[1]);
            let free = s.solve().unwrap().analysis.dof;
            on(&mut s, p.whole(), k);
            let solved = s.solve().unwrap();
            let (at, curve) = (point(&solved.sketch, p.whole()), shape(&solved.sketch, k));
            assert!(off(&curve, at) < 1e-9, "{from:?}: {at:?} is {} off", off(&curve, at));
            assert_eq!(solved.analysis.dof, free - 1);
            assert!(solved.analysis.free.contains(&p.whole()) && solved.analysis.redundant.is_empty());
            assert!(violations(&solved.sketch, 1e-8).is_empty());
            if fixed {
                assert!((dist(at, from) - off(&wavy(), from)).abs() < 1e-7, "{from:?} went to {at:?}, which isn't the nearest");
                assert_eq!(curve, wavy());
            }
            // Solved, it stays where it is, bit for bit.
            assert_eq!(solved.sketch.solve().unwrap().sketch, solved.sketch);
        }
    }
}

#[test]
fn on_two_crossing_curves_it_is_held_and_a_second_time_is_redundant_as_on_a_circle() {
    let mut s = Sketch::new();
    let a = projected(&mut s, parabola());
    let b = projected(&mut s, circle([0.0, 4.0], 4.0));
    let p = s.point(1.5, 6.0);
    on(&mut s, p.whole(), a);
    on(&mut s, p.whole(), b);
    let solved = s.solve().unwrap();
    let at = point(&solved.sketch, p.whole());
    // y = x² and x² + (y - 4)² = 16 meet at y = 7.
    assert!(dist(at, [7f64.sqrt(), 7.0]) < 1e-9, "{at:?}");
    assert_eq!((solved.analysis.dof, solved.analysis.free.len()), (0, 0));
    // What a circle says of the same twice, a spline says.
    let twice = |curve: &dyn Fn(&mut Sketch) -> EntityId| {
        let mut s = Sketch::new();
        let k = curve(&mut s);
        let p = s.point(5.5, 1.0);
        on(&mut s, p.whole(), k);
        on(&mut s, p.whole(), k);
        let found = s.solve().unwrap().analysis;
        (found.dof, found.free, found.redundant)
    };
    let on_circle = twice(&|s| {
        let id = s.project(from_edge());
        s.place_projected(id, Geometry::Circle { center: [0.0, 0.0], radius: 5.0 }).unwrap();
        id
    });
    assert_eq!(on_circle.2.len(), 1);
    assert_eq!(twice(&|s| projected(s, circle([0.0, 0.0], 5.0))), on_circle);
    // On one that moves too.
    let mut s = Sketch::new();
    let k = s.spline(wavy());
    let p = s.point(9.0, 2.0);
    let (first, second) = (on(&mut s, p.whole(), k), on(&mut s, p.whole(), k));
    let found = s.solve().unwrap().analysis;
    assert_eq!(found.dof, 13);
    assert_eq!(found.redundant, vec![Redundancy { constraint: second, partial: false, with: vec![first] }]);
}

#[test]
fn the_curve_ends_where_it_ends() {
    let upright_at = |x: f64| {
        let mut s = Sketch::new();
        let k = projected(&mut s, wavy());
        let p = s.point(30.0, 8.0);
        let c = on(&mut s, p.whole(), k);
        let d = s.constrain(Rule::HorizontalDistance { a: ORIGIN.whole(), b: p.whole(), value: x.into() });
        (s, p, c, d)
    };
    let (s, p, ..) = upright_at(25.0);
    let solved = s.solve().unwrap();
    assert_eq!(solved.analysis.dof, 0);
    assert!((point(&solved.sketch, p.whole())[0] - 25.0).abs() < 1e-9 && off(&wavy(), point(&solved.sketch, p.whole())) < 1e-9);
    // The curve stops at x = 34.
    let (s, _, c, d) = upright_at(36.0);
    let why = s.solve().unwrap_err();
    assert_eq!(why.kind, ErrorKind::Conflict, "{why}");
    assert_eq!(why.constraints, vec![c, d]);
}

#[test]
fn it_finds_the_part_of_the_curve_that_a_dimension_asks_for() {
    // From the first of three bends to a height that only the last one reaches.
    let shape = SplineShape::uniform(3, vec![[0.0, 0.0], [4.0, 6.0], [8.0, -6.0], [12.0, 6.0], [16.0, -6.0], [20.0, 30.0], [24.0, 0.0]]).unwrap();
    let mut s = Sketch::new();
    let k = projected(&mut s, shape.clone());
    let p = s.point(2.0, 2.0);
    on(&mut s, p.whole(), k);
    s.constrain(Rule::VerticalDistance { a: ORIGIN.whole(), b: p.whole(), value: 9.0.into() });
    let at = point(&s.solve().unwrap().sketch, p.whole());
    assert!((at[1] - 9.0).abs() < 1e-9 && off(&shape, at) < 1e-9 && at[0] > 16.0, "{at:?}");
}

#[test]
fn any_point_can_be_on_it_but_its_own() {
    let mut s = Sketch::new();
    let k = s.spline(wavy());
    let line = s.line([8.0, 20.0], [10.0, 5.0]);
    let arc = s.arc([22.0, 9.0], 3.0, 10.0, 120.0);
    let other = s.spline(SplineShape::uniform(2, vec![[15.0, -12.0], [18.0, -4.0], [30.0, -14.0]]).unwrap());
    let before = s.solve().unwrap().analysis.dof;
    let held = [line.end(), arc.center(), other.control(1)];
    for r in held {
        on(&mut s, r, k);
    }
    // Written the other way round, it's the same.
    let q = s.point(28.0, 4.0);
    s.constrain(Rule::Coincident { a: k.whole(), b: q.whole() });
    let solved = s.solve().unwrap();
    assert_eq!(solved.analysis.dof, before + 2 - 4);
    for r in held.into_iter().chain([q.whole()]) {
        let gap = off(&shape(&solved.sketch, k), point(&solved.sketch, r));
        assert!(gap < 1e-9, "{} is {gap} off", r.name());
    }
    // A spline's end on another's middle.
    let mut s = Sketch::new();
    let (a, b) = (s.spline(wavy()), s.spline(parabola()));
    s.constrain(Rule::Coincident { a: b.start(), b: a.whole() });
    let solved = s.solve().unwrap().sketch;
    assert!(off(&shape(&solved, a), shape(&solved, b).points[0]) < 1e-9);
    for (own, name) in [(k.control(1), "1.p1"), (k.start(), "1.start"), (k.end(), "1.end")] {
        let mut s = Sketch::new();
        let k = s.spline(wavy());
        on(&mut s, own, k);
        let why = s.solve().unwrap_err();
        assert!(why.message.contains(name) && why.message.contains("own points"), "{why}");
        assert_eq!(why.faults[0].reason, Reason::NotSupported);
    }
    // Two curves still have to have a point between them.
    let mut s = Sketch::new();
    let (a, b) = (s.spline(wavy()), s.spline(parabola()));
    s.constrain(Rule::Coincident { a: a.whole(), b: b.whole() });
    assert_eq!(s.solve().unwrap_err().faults[0].reason, Reason::NeedsAPoint);
}

#[test]
fn dragged_it_slides_along_and_stops_at_the_ends() {
    let mut s = Sketch::new();
    let k = projected(&mut s, wavy());
    let p = s.point(3.0, 3.0);
    on(&mut s, p.whole(), k);
    let s = s.solve().unwrap().sketch;
    let grab = Grab::Point(p.whole());
    for to in [[6.0, 5.0], [15.0, 0.0], [19.0, 4.0], [30.0, 0.0], [17.0, -40.0], [12.0, 60.0], [33.0, 2.0]] {
        let (moved, report) = s.drag(grab, to).unwrap();
        let at = point(&moved, p.whole());
        assert!(off(&wavy(), at) < 1e-9, "{to:?}: {}", off(&wavy(), at));
        assert!(dist(at, to) < off(&wavy(), to) + 1e-6, "{to:?}: went to {at:?}, {} away where {} is possible", dist(at, to), off(&wavy(), to));
        assert!(report.iterations < 1000, "{report:?}");
        assert_eq!(moved.entity(k), s.entity(k));
    }
    // Past both ends, far and near, and back.
    let mut session = DragSession::begin(&s, grab).unwrap();
    for (to, want) in [([80.0, 5.0], [34.0, 2.0]), ([35.0, 2.0], [34.0, 2.0]), ([-50.0, -80.0], [0.0, 0.0])] {
        let from = point(&session.sketch(), p.whole());
        for i in 1..=50 {
            let f = i as f64 / 50.0;
            session.move_to([from[0] + (to[0] - from[0]) * f, from[1] + (to[1] - from[1]) * f]);
            assert!(off(&wavy(), point(&session.sketch(), p.whole())) < 1e-9);
        }
        let at = point(&session.sketch(), p.whole());
        assert!(dist(at, want) < 1e-8, "{to:?}: {at:?}");
    }
    let there = place(&wavy(), wavy().domain().1 * 0.6);
    for i in 1..=40 {
        let f = i as f64 / 40.0;
        session.move_to([there[0] * f, there[1] * f]);
    }
    assert!(dist(point(&session.sketch(), p.whole()), there) < 1e-7);
}

/// A pointer going smoothly round just off a curve, and the point keeping up with it.
fn follow(shape: &SplineShape, path: &[P2], most: f64) -> Vec<P2> {
    let mut s = Sketch::new();
    let k = projected(&mut s, shape.clone());
    let p = s.point(path[0][0], path[0][1]);
    on(&mut s, p.whole(), k);
    let mut session = DragSession::begin(&s, Grab::Point(p.whole())).unwrap();
    let mut out = vec![point(&session.sketch(), p.whole())];
    for to in path {
        session.move_to(*to);
        let at = point(&session.sketch(), p.whole());
        assert!(off(shape, at) < 1e-9, "{to:?}: {at:?}");
        let last = out[out.len() - 1];
        assert!(dist(at, last) < most, "for {to:?} it went from {last:?} to {at:?}");
        out.push(at);
    }
    out
}

#[test]
fn round_a_closed_spline_it_keeps_up_without_a_jump() {
    let ring = circle([10.0, 5.0], 6.0);
    for off_by in [0.7, 1.0, 1.6] {
        // Three times round, over where its ends meet.
        let path: Vec<P2> = (0..=600)
            .map(|i| {
                let a = 0.4 + i as f64 * std::f64::consts::PI / 100.0;
                [10.0 + 6.0 * off_by * a.cos(), 5.0 + 6.0 * off_by * a.sin()]
            })
            .collect();
        let went = follow(&ring, &path, 0.4);
        for (at, to) in went[1..].iter().zip(&path) {
            let want = [10.0 + (to[0] - 10.0) / off_by, 5.0 + (to[1] - 5.0) / off_by];
            assert!(dist(*at, want) < 1e-4, "{off_by}: {at:?} {want:?}");
        }
    }
    // One request to the far side.
    let mut s = Sketch::new();
    let k = projected(&mut s, ring);
    let p = s.point(16.0, 5.0);
    on(&mut s, p.whole(), k);
    let (moved, _) = s.drag(Grab::Point(p.whole()), [-30.0, 5.0]).unwrap();
    assert!(dist(point(&moved, p.whole()), [4.0, 5.0]) < 1e-6, "{:?}", point(&moved, p.whole()));
}

#[test]
fn it_goes_round_corners() {
    // Along a square's legs from inside and outside, over each corner and over its ends, which meet at one.
    let square = bent(&[[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0], [0.0, 0.0]]);
    for off_by in [0.5, 0.0, -0.5] {
        let (lo, hi) = (-off_by, 10.0 + off_by);
        let ring = [[lo, lo], [hi, lo], [hi, hi], [lo, hi]];
        let mut path = Vec::new();
        for i in 0..8 {
            let (a, b) = (ring[i % 4], ring[(i + 1) % 4]);
            path.extend((0..100).map(|j| [a[0] + (b[0] - a[0]) * j as f64 / 100.0, a[1] + (b[1] - a[1]) * j as f64 / 100.0]));
        }
        let went = follow(&square, &path, 1.3);
        for (at, to) in went[1..].iter().zip(&path) {
            // It changes legs once the other is clearly nearer.
            assert!(dist(*at, *to) < off(&square, *to) / 0.8 + 1e-5, "{off_by}: for {to:?} at {at:?}");
        }
    }
    // Starting right at a corner, both ways on.
    let mut s = Sketch::new();
    let k = projected(&mut s, bent(&[[0.0, 0.0], [10.0, 0.0], [10.0, 10.0]]));
    let p = s.point(10.0, 0.0);
    on(&mut s, p.whole(), k);
    for to in [[10.0, 4.0], [3.0, 0.0]] {
        let mut session = DragSession::begin(&s, Grab::Point(p.whole())).unwrap();
        session.move_to(to);
        assert!(dist(point(&session.sketch(), p.whole()), to) < 1e-6, "{to:?} {:?}", point(&session.sketch(), p.whole()));
    }
    // And drawn round it by a level line of a fixed length, whose other end is what's grabbed.
    let mut t = s.clone();
    let line = t.line([5.0, 0.0], [10.0, 0.0]);
    t.constrain(Rule::Coincident { a: line.end(), b: p.whole() });
    t.constrain(Rule::Horizontal { a: line.whole(), b: None });
    t.constrain(Rule::Distance { a: line.whole(), b: None, value: 5.0.into() });
    for (to, want) in [([5.0, 4.0], [10.0, 4.0]), ([2.0, 0.0], [7.0, 0.0])] {
        let mut session = DragSession::begin(&t, Grab::Point(line.start())).unwrap();
        session.move_to(to);
        assert!(dist(point(&session.sketch(), p.whole()), want) < 1e-6, "{to:?} {:?}", point(&session.sketch(), p.whole()));
    }
    // A dimension takes it round the corner too.
    s.constrain(Rule::VerticalDistance { a: ORIGIN.whole(), b: p.whole(), value: 6.0.into() });
    let solved = s.solve().unwrap();
    assert!(dist(point(&solved.sketch, p.whole()), [10.0, 6.0]) < 1e-8);
    assert_eq!(solved.analysis.dof, 0);
}

#[test]
fn on_a_strongly_curved_spline_a_far_drag_lands_at_the_nearest_place() {
    // A narrow hairpin, a rational one whose weights bunch it up, and a curve that crosses itself.
    let hairpin = SplineShape::uniform(3, vec![[0.0, 0.0], [30.0, 0.0], [34.0, 1.0], [30.0, 2.0], [0.0, 2.0]]).unwrap();
    let mut bunched = SplineShape::uniform(4, vec![[0.0, 0.0], [5.0, 20.0], [10.0, -20.0], [15.0, 20.0], [20.0, -20.0], [25.0, 0.0]]).unwrap();
    bunched.weights = vec![1.0, 60.0, 0.05, 40.0, 0.2, 1.0];
    let looped = SplineShape::uniform(3, vec![[0.0, 0.0], [20.0, 0.0], [20.0, 15.0], [0.0, 15.0], [6.0, -10.0]]).unwrap();
    for (n, shape) in [hairpin, bunched, looped].into_iter().enumerate() {
        let mut s = Sketch::new();
        let k = projected(&mut s, shape.clone());
        let start = place(&shape, shape.domain().1 * 0.1);
        let p = s.point(start[0], start[1]);
        on(&mut s, p.whole(), k);
        for i in 0..40 {
            let a = i as f64 * 0.9;
            let to = [15.0 + (5.0 + i as f64) * a.cos(), (5.0 + i as f64) * a.sin()];
            let (moved, report) = s.drag(Grab::Point(p.whole()), to).unwrap();
            let at = point(&moved, p.whole());
            assert!(off(&shape, at) < 1e-9);
            assert!(dist(at, to) < off(&shape, to) + 1e-5, "{n}: {to:?} went to {at:?}, {} away where {} is possible", dist(at, to), off(&shape, to));
            assert!((report.distance - (at[0] - to[0]).abs().max((at[1] - to[1]).abs())).abs() < 1e-9);
        }
    }
}

#[test]
fn with_a_spline_that_moves_both_go_together() {
    let mut s = Sketch::new();
    let k = s.spline(wavy());
    let p = s.point(16.0, 2.0);
    on(&mut s, p.whole(), k);
    s.fix(k.start()).unwrap();
    s.fix(k.end()).unwrap();
    let s = s.solve().unwrap().sketch;
    // Dragging the point bends the curve to it, and the curve's ends stay.
    let (moved, report) = s.drag(Grab::Point(p.whole()), [17.0, 12.0]).unwrap();
    assert!(report.reached, "{report:?}");
    let curve = shape(&moved, k);
    assert!(off(&curve, point(&moved, p.whole())) < 1e-9 && curve != shape(&s, k));
    assert!(dist(curve.points[0], [0.0, 0.0]) < 1e-9 && dist(curve.points[5], [34.0, 2.0]) < 1e-9);
    // Dragging a control point takes the point along.
    let (moved, report) = s.drag(Grab::Point(k.control(3)), [21.0, 22.0]).unwrap();
    assert!(report.reached, "{report:?}");
    let (at, curve) = (point(&moved, p.whole()), shape(&moved, k));
    assert!(off(&curve, at) < 1e-9 && dist(at, point(&s, p.whole())) > 0.1, "{at:?}");
    // The whole curve, by its edge.
    let (moved, _) = s.drag(Grab::Edge { entity: k, at: [16.0, 2.0] }, [16.0, 5.0]).unwrap();
    assert!(off(&shape(&moved, k), point(&moved, p.whole())) < 1e-9);
    // Dimensions to the point hold it, and bend the curve.
    let mut s = s;
    s.constrain(Rule::HorizontalDistance { a: ORIGIN.whole(), b: p.whole(), value: 14.0.into() });
    s.constrain(Rule::VerticalDistance { a: ORIGIN.whole(), b: p.whole(), value: 9.0.into() });
    let solved = s.solve().unwrap();
    assert!(dist(point(&solved.sketch, p.whole()), [14.0, 9.0]) < 1e-9 && off(&shape(&solved.sketch, k), [14.0, 9.0]) < 1e-9);
    // Four control points free, less the one freedom the curve gives up to go by a fixed place.
    assert_eq!(solved.analysis.dof, 8 - 1);
    // Fixing the curve as well leaves nothing, and what no place on it meets is a conflict.
    let mut held = solved.sketch.clone();
    held.fix(k).unwrap();
    assert_eq!(held.solve().unwrap().analysis.dof, 0);
    held.constrain(Rule::Distance { a: p.whole(), b: Some(k.start()), value: 3.0.into() });
    assert_eq!(held.solve().unwrap_err().kind, ErrorKind::Conflict);
}

#[test]
fn a_line_ending_on_it_closes_a_region_there() {
    // Under the parabola y = x², level lines and upright ones that end on it: the areas are integrals of x².
    for (fixed, x, h) in [(true, 1.7, 1.0), (false, 1.7, 1.0), (true, 2.4, 3.0)] {
        let mut s = Sketch::new();
        let k = if fixed {
            let k = projected(&mut s, parabola());
            s.set_construction(k, false).unwrap();
            k
        } else {
            let k = s.spline(parabola());
            s.fix(k).unwrap();
            k
        };
        // Up from the bottom line to the curve on the right, and along the bottom to the curve's axis and up to it.
        let right = s.line([x + 0.1, -h], [x - 0.2, x * x + 0.3]);
        let bottom = s.line([0.1, -h], [x, -h]);
        let left = s.line([0.0, -h + 0.1], [0.1, 0.2]);
        on(&mut s, right.end(), k);
        on(&mut s, left.end(), k);
        s.constrain(Rule::Coincident { a: bottom.start(), b: left.start() });
        s.constrain(Rule::Coincident { a: bottom.end(), b: right.start() });
        for l in [right, left] {
            s.constrain(Rule::Vertical { a: l.whole(), b: None });
        }
        s.constrain(Rule::Horizontal { a: bottom.whole(), b: None });
        s.constrain(Rule::Coincident { a: left.end(), b: Y_AXIS.whole() });
        s.constrain(Rule::Distance { a: bottom.whole(), b: None, value: x.into() });
        s.constrain(Rule::VerticalDistance { a: bottom.start(), b: ORIGIN.whole(), value: h.into() });
        let solved = s.solve().unwrap();
        assert_eq!(solved.analysis.dof, 0, "{:?}", solved.analysis.free);
        let regions = solved.sketch.arrangement().regions;
        assert_eq!(regions.len(), 1, "{regions:?}");
        let want = x * h + x * x * x / 3.0;
        assert!((regions[0].area() - want).abs() < 1e-8, "{} isn't {want}", regions[0].area());
        assert!(regions[0].outer.segs.iter().any(|seg| seg.entity == k));
    }
    // A chord with both ends on a rational curve that goes all the way round cuts it in two, whose areas are a circle's segments.
    let (r, h) = (5.0f64, 2.0f64);
    let mut s = Sketch::new();
    let k = s.spline(circle([0.0, 0.0], r));
    s.fix(k).unwrap();
    let chord = s.line([-4.0, 1.0], [4.4, 2.5]);
    on(&mut s, chord.start(), k);
    on(&mut s, chord.end(), k);
    s.constrain(Rule::Horizontal { a: chord.whole(), b: None });
    s.constrain(Rule::Distance { a: ORIGIN.whole(), b: Some(chord.whole()), value: h.into() });
    let solved = s.solve().unwrap();
    assert_eq!(solved.analysis.dof, 0);
    let mut areas: Vec<f64> = solved.sketch.arrangement().regions.iter().map(|r| r.area()).collect();
    areas.sort_by(f64::total_cmp);
    let cap = r * r * (h / r).acos() - h * (r * r - h * h).sqrt();
    assert_eq!(areas.len(), 2);
    assert!((areas[0] - cap).abs() < 1e-8 && (areas[1] - (std::f64::consts::PI * r * r - cap)).abs() < 1e-8, "{areas:?} {cap}");
}

#[test]
fn a_tangency_away_from_the_ends_still_says_what_it_needs() {
    let mut s = Sketch::new();
    let k = s.spline(wavy());
    let line = s.line([10.0, 20.0], [11.0, 1.0]);
    on(&mut s, line.end(), k);
    assert!(s.solve().is_ok());
    s.constrain(Rule::Tangent { a: line, b: k });
    let why = s.solve().unwrap_err().message;
    assert!(why.contains("at one of its ends"), "{why}");
}

#[test]
fn it_saves_and_reads_back() {
    let mut s = Sketch::new();
    let k = s.spline(wavy());
    let p = s.point(9.0, 2.0);
    on(&mut s, p.whole(), k);
    assert_eq!(Sketch::load_text(&s.save_text()).unwrap(), s);
}
