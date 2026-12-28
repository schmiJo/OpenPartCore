//! Curves and points of an earlier sketch brought into a later one. Where each belongs is worked out here from the source
//! curve's own formula, point by point, and not from what the kernel says its projection is.

use coreshape::math::{v3, Frame, Vec3};
use coreshape::*;
use coreshape_document::*;
use coreshape_sketch::{EntityId, Geometry, Rule, Sketch, SplineShape, ORIGIN};
use std::f64::consts::TAU;

type P2 = [f64; 2];

fn ok(doc: &mut Document) -> Outcome {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    o
}

fn failure(doc: &mut Document) -> String {
    let o = doc.rebuild(None);
    let i = o.failed.unwrap_or_else(|| panic!("it should have failed: {:?}", o.steps));
    match &o.steps[i].state {
        StepState::Failed(why) => why.clone(),
        other => panic!("{other:?}"),
    }
}

fn of(entity: &str) -> json::Value {
    json::parse(&format!(r#"{{"sketch": 1, "entity": {entity}}}"#)).unwrap()
}

/// Where the last rebuild puts a sketch's entity.
fn placed(doc: &Document, sketch: FeatureId, id: EntityId) -> Geometry {
    let Op::ConstrainedSketch { plane, sketch: s } = doc.feature(sketch).unwrap().op.clone() else { panic!() };
    let mut doc = doc.clone();
    let at = doc.features().iter().position(|f| f.id == sketch).unwrap();
    doc.sketch_in_context(&s, &plane, at).unwrap().entity(id).unwrap().geometry.clone()
}

fn plane(frame: &Frame) -> Placement {
    let p = |v: Vec3| point3(v.x, v.y, v.z);
    Placement { z: p(frame.z), x: p(frame.x), ..Placement::at(p(frame.origin)) }
}

/// Points along a curve from its start to its end, by the textbook's formulas.
fn along(g: &Geometry, n: usize) -> Vec<P2> {
    let conic = |c: P2, u: P2, v: P2, ends: Option<(P2, P2)>| -> Vec<P2> {
        let det = u[0] * v[1] - u[1] * v[0];
        let angle = |p: P2| {
            let d = [p[0] - c[0], p[1] - c[1]];
            ((u[0] * d[1] - u[1] * d[0]) / det).atan2((d[0] * v[1] - d[1] * v[0]) / det)
        };
        let (a, b) = ends.map_or((0.0, TAU), |(s, e)| (angle(s), angle(e)));
        let b = if b > a { b } else { b + TAU };
        (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).map(|t| [0, 1].map(|k| c[k] + u[k] * t.cos() + v[k] * t.sin())).collect()
    };
    let axes = |c: P2, major: P2, minor: f64| {
        let u = [major[0] - c[0], major[1] - c[1]];
        let long = u[0].hypot(u[1]);
        (u, [-u[1] / long * minor, u[0] / long * minor])
    };
    match g {
        Geometry::Point { at } => vec![*at; n + 1],
        Geometry::Line { start, end } => (0..=n).map(|i| i as f64 / n as f64).map(|t| [0, 1].map(|k| start[k] + (end[k] - start[k]) * t)).collect(),
        Geometry::Circle { center, radius } => conic(*center, [*radius, 0.0], [0.0, *radius], None),
        Geometry::Arc { center, radius, start, end } => conic(*center, [*radius, 0.0], [0.0, *radius], Some((*start, *end))),
        Geometry::Ellipse { center, major, minor } => {
            let (u, v) = axes(*center, *major, *minor);
            conic(*center, u, v, None)
        }
        Geometry::EllipticalArc { center, major, minor, start, end } => {
            let (u, v) = axes(*center, *major, *minor);
            conic(*center, u, v, Some((*start, *end)))
        }
        Geometry::Spline(s) => {
            let (a, b) = s.domain();
            (0..=n).map(|i| a + (b - a) * i as f64 / n as f64).map(|t| bezier(s, (t - a) / (b - a))).collect()
        }
    }
}

/// The splines here have no inner knots, so they're Bézier curves.
fn bezier(s: &SplineShape, t: f64) -> P2 {
    let mut p: Vec<[f64; 3]> = s.points.iter().zip(&s.weights).map(|(q, w)| [q[0] * w, q[1] * w, *w]).collect();
    while p.len() > 1 {
        p = p.windows(2).map(|w| [0, 1, 2].map(|k| w[0][k] * (1.0 - t) + w[1][k] * t)).collect();
    }
    [p[0][0] / p[0][2], p[0][1] / p[0][2]]
}

fn dist(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// How far each of one curve's points is from another, at most.
fn off(points: &[P2], from: &[P2]) -> f64 {
    let to_piece = |p: P2, a: P2, b: P2| {
        let d = [b[0] - a[0], b[1] - a[1]];
        let l = d[0] * d[0] + d[1] * d[1];
        let t = if l > 0.0 { (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l).clamp(0.0, 1.0) } else { 0.0 };
        dist(p, [a[0] + d[0] * t, a[1] + d[1] * t])
    };
    points.iter().map(|p| from.windows(2).map(|w| to_piece(*p, w[0], w[1])).fold(f64::MAX, f64::min)).fold(0.0, f64::max)
}

/// One of each kind of curve.
fn all_kinds() -> (Sketch, Vec<EntityId>) {
    let mut s = Sketch::new();
    let mut ids = vec![s.point(3.0, -4.0), s.line([1.0, 2.0], [9.0, 5.0]), s.circle([20.0, 3.0], 4.0)];
    let mut add = |g: Geometry| {
        let id = s.point(0.0, 0.0);
        s.entities.iter_mut().find(|e| e.id == id).unwrap().geometry = g;
        ids.push(id);
    };
    add(Geometry::Arc { center: [40.0, 0.0], radius: 5.0, start: [43.0, 4.0], end: [40.0, -5.0] });
    add(Geometry::Ellipse { center: [60.0, 0.0], major: [66.0, 3.0], minor: 2.5 });
    let (long, short) = (10.0, 4.0);
    let at = |t: f64| [80.0 + long * (0.8 * t.cos()) - short * 0.6 * t.sin(), long * 0.6 * t.cos() + short * 0.8 * t.sin()];
    add(Geometry::EllipticalArc { center: [80.0, 0.0], major: [88.0, 6.0], minor: short, start: at(0.7), end: at(4.0) });
    let spline = SplineShape::new(3, vec![0.0, 0.0, 0.0, 0.0, 2.0, 2.0, 2.0, 2.0], vec![[0.0, 30.0], [5.0, 42.0], [12.0, 20.0], [18.0, 33.0]], vec![1.0, 2.0, 0.7, 1.0]);
    add(Geometry::Spline(std::sync::Arc::new(spline.unwrap())));
    (s, ids)
}

#[test]
fn every_kind_of_curve_comes_in_where_it_is_seen() {
    let there = Frame::new(v3(5.0, -3.0, 2.0), v3(0.2, 0.3, 1.0), v3(1.0, 0.4, 0.0));
    let views = [
        ("the same plane", there.clone()),
        ("a parallel one, turned", Frame::new(v3(1.0, 7.0, 40.0), there.z, v3(-0.3, 1.0, 0.0))),
        ("the other way round", Frame::new(v3(0.0, 0.0, -9.0), -there.z, v3(1.0, 1.0, 0.0))),
        ("at a slant", Frame::new(v3(2.0, 2.0, 2.0), v3(1.0, 0.2, 0.9), v3(0.0, 1.0, 0.0))),
        ("edge on", Frame::new(v3(0.0, 0.0, 0.0), there.x, there.z)),
    ];
    let (source, ids) = all_kinds();
    for (what, view) in views {
        let mut doc = Document::new();
        doc.add(Op::ConstrainedSketch { plane: plane(&there), sketch: source.clone() }).unwrap();
        let mut s = Sketch::new();
        let used: Vec<EntityId> = ids.iter().map(|id| s.project(of(&id.0.to_string()))).collect();
        let sk = doc.add(Op::ConstrainedSketch { plane: plane(&view), sketch: s }).unwrap();
        ok(&mut doc);
        for (id, now) in ids.iter().zip(&used) {
            let was = &source.entity(*id).unwrap().geometry;
            let seen = |n: usize| -> Vec<P2> {
                let flat = |p: P2| view.to_local(there.origin + there.x * p[0] + there.y * p[1]);
                along(was, n).into_iter().map(|p| [flat(p).x, flat(p).y]).collect()
            };
            let got = placed(&doc, sk, *now);
            let far = off(&seen(100), &along(&got, 4000)).max(off(&along(&got, 100), &seen(4000)));
            assert!(far < 1e-5, "{what}: {was:?} comes in as {got:?}, {far} off");
            if what == "the same plane" {
                assert_eq!(&got, was);
            }
            let kind = got.kind();
            match what {
                "edge on" => assert!(kind == "line" || kind == "point" || kind == "spline", "{kind}"),
                "at a slant" => assert_eq!(kind, if was.kind() == "circle" { "ellipse" } else if was.kind() == "arc" { "elliptical_arc" } else { was.kind() }),
                _ => assert_eq!(kind, was.kind()),
            }
        }
    }
}

/// A sketch with a circle whose radius is `r` and whose centre is `x` along, and one over it that uses it.
fn rings() -> (Document, FeatureId, EntityId) {
    let mut doc = Document::new();
    doc.set_parameter("r", 6.0).unwrap();
    doc.set_parameter("x", 10.0).unwrap();
    let mut s = Sketch::new();
    let c = s.circle([10.0, 0.0], 6.0);
    assert_eq!(c.0, 1);
    s.constrain(Rule::Radius { of: c, value: "r".into() });
    s.constrain(Rule::HorizontalDistance { a: ORIGIN.whole(), b: c.center(), value: "x".into() });
    s.constrain(Rule::VerticalDistance { a: ORIGIN.whole(), b: c.center(), value: 0.0.into() });
    doc.add(Op::ConstrainedSketch { plane: Placement::xy(0.0), sketch: s }).unwrap();
    let mut s = Sketch::new();
    let used = s.project(of("1"));
    s.entities.iter_mut().find(|e| e.id == used).unwrap().construction = false;
    let sk = doc.add(Op::ConstrainedSketch { plane: Placement::xy(5.0), sketch: s }).unwrap();
    doc.add(Op::Extrude {
        sketch: Some(sk),
        start: 0.0.into(),
        length: 3.0.into(),
        mode: Mode::Add,
        regions: vec![],
        faces: vec![],
        end: ExtrudeEnd::Blind,
        opposite: false,
        thin: None,
    })
    .unwrap();
    (doc, sk, used)
}

#[test]
fn it_follows_the_sketch_it_comes_from_and_bounds_a_region() {
    let (mut doc, sk, used) = rings();
    for (r, x) in [(6.0, 10.0), (2.5, 10.0), (2.5, -30.0)] {
        doc.set_parameter("r", r).unwrap();
        doc.set_parameter("x", x).unwrap();
        let o = ok(&mut doc);
        let Geometry::Circle { center, radius } = placed(&doc, sk, used) else { panic!("a circle") };
        assert!(dist(center, [x, 0.0]) < 1e-9 && (radius - r).abs() < 1e-9);
        let v = mass_properties(&o.bodies[0].body).volume;
        let due = TAU / 2.0 * r * r * 3.0;
        assert!((v - due).abs() < 1e-6 * due, "{v} for {due}");
    }
    assert_eq!(doc.dependents(FeatureId(1)), vec![sk]);
    assert!(doc.delete(FeatureId(1)).is_err());
    assert!(doc.reorder(sk, 0).is_err());
    let mut back = Document::load_text(&doc.save_text()).unwrap();
    ok(&mut back);
    assert_eq!(back.save_text(), doc.save_text());
}

#[test]
fn a_point_of_a_curve_can_be_used_by_itself_and_what_is_used_used_again() {
    let mut doc = Document::new();
    let mut s = Sketch::new();
    let l = s.line([1.0, 2.0], [7.0, 4.0]);
    s.fix(l).unwrap();
    doc.add(Op::ConstrainedSketch { plane: Placement::xy(0.0), sketch: s }).unwrap();
    let mut s = Sketch::new();
    let end = s.project(of("\"1.end\""));
    let origin = s.project(of("\"origin\""));
    let line = s.project(of("1"));
    let mine = s.point(0.0, 0.0);
    s.constrain(Rule::Coincident { a: mine.whole(), b: end.whole() });
    let sk = doc.add(Op::ConstrainedSketch { plane: Placement::at(point3(1.0, 1.0, 8.0)), sketch: s }).unwrap();
    let mut s = Sketch::new();
    let again = s.project(json::parse(&format!(r#"{{"sketch": {}, "entity": {}}}"#, sk.0, line.0)).unwrap());
    let third = doc.add(Op::ConstrainedSketch { plane: Placement::xy(3.0), sketch: s }).unwrap();
    ok(&mut doc);
    assert_eq!(placed(&doc, sk, end), Geometry::Point { at: [6.0, 3.0] });
    assert_eq!(placed(&doc, sk, origin), Geometry::Point { at: [-1.0, -1.0] });
    assert_eq!(placed(&doc, third, again), Geometry::Line { start: [1.0, 2.0], end: [7.0, 4.0] });
}

#[test]
fn what_cannot_be_used_is_refused_in_words() {
    let using = |entity: &str| {
        let mut s = Sketch::new();
        s.project(of(entity));
        Op::ConstrainedSketch { plane: Placement::xy(5.0), sketch: s }
    };
    let (doc, sk, _) = rings();
    for (entity, says) in [("9", "it has no entity 9"), ("\"1.start\"", "entity 1 is a circle, which has no start"), ("\"1.radius\"", "is not a reference"), ("\"x_axis\"", "isn't a curve or point"), ("\"one\"", "is not a reference")] {
        let mut doc = doc.clone();
        doc.edit(sk, using(entity)).unwrap();
        let why = failure(&mut doc);
        assert!(why.contains(says), "{entity}: {why}");
    }
    let mut doc = doc.clone();
    doc.suppress(FeatureId(1), true).unwrap();
    let why = failure(&mut doc);
    assert!(why.contains("suppressed"), "{why}");
    // A sketch of plain shapes has no entities, a solid no curves, and a sketch that comes later isn't there yet.
    let mut doc = Document::new();
    assert!(doc.add(using("1")).is_err());
    doc.add(Op::solid(Primitive::Box { dx: 1.0.into(), dy: 1.0.into(), dz: 1.0.into() }, Placement::xy(0.0), Mode::Add)).unwrap();
    let why = doc.add(using("1")).unwrap_err().to_string();
    assert!(why.contains("constrained sketch"), "{why}");
    let read = |from: &str| read_op(&json::parse(&format!(r#"{{"type": "constrained_sketch", "sketch": {{"format": "coreshape-sketch", "version": 1, "entities": [{{"id": 1, "type": "projected", "from": {from}}}], "constraints": []}}}}"#)).unwrap(), &[]);
    assert!(read(r#"{"sketch": 1, "entity": 5}"#).is_ok());
    for bad in [r#"{"sketch": 1}"#, r#"{"sketch": 1, "entity": 5.5}"#, r#"{"sketch": "a", "entity": 5}"#, r#"{"sketch": 1, "entity": 5, "curve": 3}"#] {
        assert!(read(bad).is_err(), "{bad}");
    }
}
