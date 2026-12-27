//! Regions that the lines of other sketches in the same plane cut, for the features that pick them. Areas and volumes are held
//! against closed formulas.

use coreshape::saved::body_bits;
use coreshape::*;
use coreshape_document::*;
use coreshape_sketch::{Arrangement, EntityId, RegionBy, RegionId, Rule, Sketch, SplineShape, ORIGIN};
use std::f64::consts::PI;

fn near(a: f64, b: f64, what: &str) {
    assert!((a - b).abs() <= 1e-6, "{what}: {a} isn't {b}");
}

fn ok(doc: &mut Document) -> Outcome {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    for b in &o.bodies {
        validate(&b.body).unwrap_or_else(|e| panic!("{e:?}"));
    }
    o
}

fn says(doc: &mut Document, words: &[&str]) {
    let o = doc.rebuild(None);
    let i = o.failed.unwrap_or_else(|| panic!("it should have failed: {:?}", o.steps));
    let StepState::Failed(why) = &o.steps[i].state else { panic!() };
    words.iter().for_each(|w| assert!(why.contains(w), "\"{w}\" isn't in: {why}"));
    assert!(!why.contains("42000000") && !why.contains("20000000"), "{why}");
}

fn volume(o: &Outcome, body: usize) -> f64 {
    mass_properties(&o.bodies[body].body).volume
}

fn names(o: &Outcome, body: usize) -> Vec<String> {
    let mut all: Vec<String> = face_keys(&o.bodies[body].body).iter().map(FaceKey::text).collect();
    all.sort();
    all
}

fn state(o: &Outcome) -> Vec<(BodyId, Vec<u8>)> {
    o.bodies.iter().map(|b| (b.id, format!("{:?}", body_bits(&b.body)).into_bytes())).collect()
}

fn how(o: &Outcome, id: FeatureId) -> StepState {
    o.steps.iter().find(|x| x.id == id).unwrap().state.clone()
}

fn plate(doc: &mut Document) -> FeatureId {
    doc.with(Op::Solid { primitive: Primitive::Box { dx: 40.0.into(), dy: 30.0.into(), dz: 5.0.into() }, at: Placement::xy(0.0), mode: Mode::NewBody })
}

fn top() -> Placement {
    Placement::xy(5.0).following(FaceKey::parse("f1:end").unwrap())
}

fn rect(s: &mut Sketch, x: f64, y: f64, w: f64, h: f64) {
    let c = [[x, y], [x + w, y], [x + w, y + h], [x, y + h]];
    (0..4).for_each(|i| {
        s.line(c[i], c[(i + 1) % 4]);
    });
}

fn lines(list: &[[f64; 4]]) -> Sketch {
    let mut s = Sketch::new();
    for l in list {
        s.line([l[0], l[1]], [l[2], l[3]]);
    }
    s
}

fn drawn(doc: &mut Document, plane: Placement, sketch: Sketch) -> FeatureId {
    doc.with(Op::ConstrainedSketch { plane, sketch })
}

fn extrude(regions: Vec<RegionPick>) -> Op {
    Op::Extrude { sketch: regions.first().map(|r| r.sketch), start: 0.0.into(), length: 2.0.into(), mode: Mode::NewBody, regions, faces: Vec::new(), end: ExtrudeEnd::Blind, opposite: false, thin: None }
}

fn at(found: &Arrangement, p: [f64; 2]) -> &coreshape_sketch::Region {
    let hits: Vec<_> = found.regions.iter().filter(|r| r.contains(p)).collect();
    assert_eq!(hits.len(), 1, "regions at {p:?}");
    hits[0]
}

fn inside(sketch: FeatureId, p: [f64; 2], imprint: Imprint, with: &[FeatureId]) -> RegionPick {
    RegionPick { sketch, region: RegionBy::Inside(p), imprint, with: with.to_vec() }
}

/// A plate with a rectangle 20 by 10 at (5, 5) on it (`f2`), and a sketch after that (`f3`) with an upright line (entity 1) `x`
/// from the origin that runs right across the plate.
fn cut_by_a_line() -> (Document, FeatureId, FeatureId) {
    let mut doc = Document::new();
    doc.set_parameter("x", 12.0).unwrap();
    plate(&mut doc);
    let mut own = Sketch::new();
    rect(&mut own, 5.0, 5.0, 20.0, 10.0);
    let a = drawn(&mut doc, top(), own);
    let mut line = Sketch::new();
    let l = line.line([12.0, 0.0], [12.0, 30.0]);
    line.constrain(Rule::Vertical { a: l.whole(), b: None });
    line.constrain(Rule::VerticalDistance { a: ORIGIN.whole(), b: l.start(), value: 0.0.into() });
    line.constrain(Rule::Distance { a: l.whole(), b: None, value: 30.0.into() });
    line.constrain(Rule::Distance { a: l.whole(), b: Some(ORIGIN.whole()), value: "x".into() });
    let b = drawn(&mut doc, top(), line);
    (doc, a, b)
}

#[test]
fn a_later_sketchs_line_cuts_an_area_that_follows_it() {
    let (mut doc, a, b) = cut_by_a_line();
    let found = doc.sketch_arrangement_with(a, None, false, &[b]).unwrap();
    near(at(&found, [6.0, 6.0]).area(), 70.0, "left of it");
    let id = at(&found, [6.0, 6.0]).id;
    let untouched = doc.clone();
    let e = doc.with(extrude(vec![RegionPick { sketch: a, region: id.into(), imprint: Imprint::No, with: vec![b] }]));
    // A round-off along the top edge of the wall that came from the other sketch, by name.
    let wall = format!("f{}:sketch_wall.0[f{}:side.1]", e.0, b.0);
    let edge = EdgeSelect::BetweenKeys(FaceKey::parse(&wall).unwrap(), FaceKey::plain(e.end_cap()));
    let round = doc.with(Op::fillet(edge, 1.0));
    doc.set_scope(round, vec![BodyId { feature: e, index: 0 }]).unwrap();
    let rounded = |x: f64| (x - 5.0) * 10.0 * 2.0 - 10.0 * (1.0 - PI / 4.0);
    let o = ok(&mut doc);
    near(volume(&o, 1), rounded(12.0), "with a rounded edge");
    let list = names(&o, 1);
    assert!(list.contains(&wall), "{list:?}");
    for side in [1, 3, 4] {
        assert!(list.contains(&format!("f{}:side.{side}", e.0)), "its own walls are named as ever: {list:?}");
    }
    for name in &list {
        assert_eq!(FaceKey::parse(name).unwrap().text(), *name);
    }
    // The other sketch changes: the area, the wall and the edge follow, and the sketch that's cut isn't built again.
    for x in [15.0, 21.5, 9.0] {
        doc.set_parameter("x", x).unwrap();
        let o = ok(&mut doc);
        near(volume(&o, 1), rounded(x), "as the line is now");
        assert_eq!((how(&o, a), how(&o, b), how(&o, e)), (StepState::Reused, StepState::Rebuilt, StepState::Rebuilt));
        assert_eq!(names(&o, 1), list);
        assert_eq!(state(&o), state(&ok(&mut Document::load_text(&doc.save_text()).unwrap())));
    }
    // Past the rectangle it cuts nothing, and the area is gone.
    doc.set_parameter("x", 30.0).unwrap();
    says(&mut doc, &[&format!("picked region {} isn't in sketch f2 any more. With the curves of f3 it has: r", id.name())]);
    // Nothing else is built again for it: a feature on the whole sketch isn't about the line.
    let mut doc = untouched;
    let whole = doc.with(Op::extrude(a, 0.0, 1.0, Mode::NewBody));
    ok(&mut doc);
    doc.set_parameter("x", 14.0).unwrap();
    assert_eq!(how(&ok(&mut doc), whole), StepState::Reused);
}

#[test]
fn extrude_revolve_and_loft_take_pieces_of_a_rectangle_a_circle_and_a_spline() {
    let mut doc = Document::new();
    let mut own = Sketch::new();
    rect(&mut own, 5.0, 0.0, 20.0, 10.0);
    own.circle([50.0, 0.0], 10.0);
    // y = x (20 - x) / 10 from 100 to 120.
    own.spline(SplineShape::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![[100.0, 0.0], [110.0, 20.0], [120.0, 0.0]], vec![1.0; 3]).unwrap());
    own.line([100.0, 0.0], [120.0, 0.0]);
    let a = drawn(&mut doc, Placement::xy(0.0), own);
    let b = drawn(&mut doc, Placement::xy(0.0), lines(&[[10.0, -1.0, 10.0, 11.0], [55.0, -20.0, 55.0, 20.0], [110.0, -5.0, 110.0, 15.0]]));
    let cap = 100.0 * 0.5f64.acos() - 5.0 * 75f64.sqrt();
    // Each area, and by Pappus how far its middle is from the y axis: for the half parabola, the integral of (100 + u) y.
    let (half, half_moment) = (200.0 / 3.0, 100.0 * 200.0 / 3.0 + 20.0 * 1000.0 / 30.0 - 10_000.0 / 40.0);
    let cap_moment = 50.0 * cap + 2.0 / 3.0 * 75f64.powf(1.5);
    let list = [("rectangle", [6.0, 1.0], 50.0, 50.0 * 7.5), ("circle", [58.0, 0.0], cap, cap_moment), ("spline", [105.0, 2.0], half, half_moment)];
    let found = doc.sketch_arrangement_with(a, None, false, &[b]).unwrap();
    for (what, p, area, moment) in list {
        near(at(&found, p).area(), area, what);
        for region in [at(&found, p).id.into(), RegionBy::Inside(p)] {
            let pick = RegionPick { region, ..inside(a, p, Imprint::No, &[b]) };
            let build = |op: Op| {
                let mut doc = doc.clone();
                let f = doc.with(op);
                let o = ok(&mut doc);
                let wall = format!("f{}:sketch_wall.0[f{}:side.", f.0, b.0);
                assert_eq!(names(&o, 0).iter().filter(|n| n.starts_with(&wall)).count(), 1, "{what}: {:?}", names(&o, 0));
                // To a file and back.
                let text = doc.save_text();
                let mut back = Document::load_text(&text).unwrap();
                assert_eq!((back.save_text(), state(&ok(&mut back))), (text, state(&o)), "{what}");
                volume(&o, 0)
            };
            near(build(extrude(vec![pick.clone()])), 2.0 * area, what);
            let axis = Some(RevolveAxis::in_sketch(point(0.0, 0.0), point(0.0, 1.0)));
            let turned = build(Op::Revolve { sketch: a, degrees: 90.0.into(), mode: Mode::NewBody, axis, regions: vec![pick.clone()], thin: None });
            assert!((turned / (moment * PI / 2.0) - 1.0).abs() < 1e-8, "{what}: {turned} isn't {}", moment * PI / 2.0);
        }
    }
    // A loft from one piece of the rectangle to another just like it, higher up.
    let mut upper = Sketch::new();
    rect(&mut upper, 5.0, 0.0, 5.0, 10.0);
    let c = drawn(&mut doc, Placement::xy(12.0), upper);
    let foot = inside(a, [6.0, 1.0], Imprint::No, &[b]);
    let l = doc.with(Op::Loft { sections: vec![foot.into(), c.into()], mode: Mode::NewBody, thin: None, shape: LoftShape::default() });
    let o = ok(&mut doc);
    near(volume(&o, 0), 600.0, "loft");
    assert!(names(&o, 0).contains(&format!("f{}:sketch_wall.0[f{}:side.1]", l.0, b.0)), "{:?}", names(&o, 0));
    let text = doc.save_text();
    assert!(text.contains("\"with\": [2]"), "{text}");
    assert_eq!(Document::load_text(&text).unwrap().save_text(), text);
    doc.edit(b, Op::ConstrainedSketch { plane: Placement::xy(0.0), sketch: lines(&[[15.0, -1.0, 15.0, 11.0]]) }).unwrap();
    // From 10 wide to 5.
    near(volume(&ok(&mut doc), 0), 12.0 * 10.0 * 7.5, "loft from the wider foot");
}

#[test]
fn everything_else_that_takes_a_region_takes_one() {
    let (mut doc, a, b) = cut_by_a_line();
    let pick = || vec![inside(a, [6.0, 6.0], Imprint::No, &[b])];
    let sweep = |thin| Op::Sweep { sketch: a, path: SweepPath::Steps(vec![SweepStep::Line { length: 3.0.into() }]), mode: Mode::NewBody, regions: pick(), thin };
    let wall = || Some(Thin { thickness: 1.0.into(), side: ThinSide::Inside });
    let axis = LineRef::Given { point: point3(-10.0, 0.0, 5.0), direction: point3(0.0, 1.0, 0.0) };
    // The piece is 7 by 10, and 1 inside that all round is 5 by 8.
    let list = vec![
        ("sweep", sweep(None), 210.0),
        ("thin sweep", sweep(wall()), 90.0),
        ("helix", Op::Helix { sketch: a, axis, pitch: 40.0.into(), turns: 0.5.into(), left_handed: false, mode: Mode::NewBody, regions: pick() }, 70.0 * 18.5 * PI),
        ("sheet metal", Op::SheetMetal { sketch: a, thickness: 2.0.into(), bend_radius: None, k_factor: None, depth: None, flip: false, minimal_gap: None, corner: Corner::Open, regions: pick() }, 140.0),
        ("fill", Op::Fill { sketch: a, regions: pick() }, 70.0),
    ];
    ok(&mut doc);
    for (what, op, want) in list {
        let mut doc = doc.clone();
        let f = doc.with(op);
        let o = ok(&mut doc);
        let got = if what == "fill" { mass_properties(&o.bodies[1].body).area } else { volume(&o, 1) };
        assert!((got / want - 1.0).abs() < 1e-3, "{what}: {got} isn't {want}");
        let all = names(&o, 1);
        let has = |name: &str| all.contains(&format!("f{}:{name}[f{}:side.1]", f.0, b.0));
        assert!(what == "fill" || has("sketch_wall.0"), "{what}: {all:?}");
        assert_eq!(has("inner.sketch_wall.0"), what == "thin sweep", "{all:?}");
        let text = doc.save_text();
        assert_eq!(Document::load_text(&text).unwrap().save_text(), text, "{what}");
    }
    // A flange stands on the wall the other sketch's line made.
    let s = doc.with(Op::SheetMetal { sketch: a, thickness: 2.0.into(), bend_radius: None, k_factor: None, depth: None, flip: false, minimal_gap: None, corner: Corner::Open, regions: pick() });
    let edge = EdgeSelect::BetweenKeys(FaceKey::parse(&format!("f{}:sketch_wall.0", s.0)).unwrap(), FaceKey::plain(s.end_cap()));
    let flange = json::parse(&format!(r#"{{"type": "flange", "edges": {}, "length": 8}}"#, edge_select_value(&edge).to_text())).unwrap();
    doc.with(read_op(&flange, &[]).unwrap());
    assert!(volume(&ok(&mut doc), 1) > 200.0);
}

#[test]
fn a_turned_shifted_and_flipped_sketch_cuts_where_its_lines_are() {
    // An arc about (15, 10) with radius 4 from its right round over the top to its left, and the line between its ends: half a
    // disc within the rectangle, drawn on planes that are the same but for their origin, turn and side.
    let (x, y) = (15.0, 10.0);
    let half = 8.0 * PI;
    let mut want: Option<Vec<RegionId>> = None;
    for (turn, flip) in [(0.0f64, false), (0.7, false), (2.0, true), (PI, true), (0.0, true)] {
        let mut doc = Document::new();
        plate(&mut doc);
        let mut own = Sketch::new();
        rect(&mut own, 5.0, 5.0, 20.0, 10.0);
        let a = drawn(&mut doc, top(), own);
        let z = if flip { -1.0 } else { 1.0 };
        let (ox, oy) = (3.0, -8.0);
        let axis = [turn.cos(), turn.sin()];
        // Its y axis is z cross x.
        let local = |p: [f64; 2]| {
            let d = [p[0] - ox, p[1] - oy];
            [d[0] * axis[0] + d[1] * axis[1], z * (d[1] * axis[0] - d[0] * axis[1])]
        };
        let mut other = Sketch::new();
        let (right, left, c) = (local([x + 4.0, y]), local([x - 4.0, y]), local([x, y]));
        let degrees = |p: [f64; 2]| (p[1] - c[1]).atan2(p[0] - c[0]).to_degrees();
        let (from, to) = if flip { (left, right) } else { (right, left) };
        let (d0, mut d1) = (degrees(from), degrees(to));
        while d1 < d0 {
            d1 += 360.0;
        }
        other.arc(c, 4.0, d0, d1);
        other.line(right, left);
        let plane = Placement::new(point3(ox, oy, 5.0), point3(0.0, 0.0, z), point3(axis[0], axis[1], 0.0));
        let b = drawn(&mut doc, plane, other);
        let found = doc.sketch_arrangement_with(a, None, false, &[b]).unwrap();
        near(at(&found, [x, y + 2.0]).area(), half, "half a disc");
        near(at(&found, [x, y - 2.0]).area(), 200.0 - half, "and the rest");
        let mut ids: Vec<RegionId> = found.regions.iter().map(|r| r.id).collect();
        ids.sort();
        assert_eq!(*want.get_or_insert(ids.clone()), ids, "the ids go by the lines and not by the frame they're drawn in");
        doc.with(extrude(vec![inside(a, [x, y + 2.0], Imprint::No, &[b])]));
        near(volume(&ok(&mut doc), 1), 2.0 * half, "extruded");
    }
}

#[test]
fn with_the_edges_of_the_face_too_at_the_sketch_and_here() {
    let mut doc = Document::new();
    plate(&mut doc);
    // A level line of its own from edge to edge, an upright one of the other's, and later a boss on the corner they make.
    let a = drawn(&mut doc, top(), lines(&[[0.0, 10.0, 40.0, 10.0]]));
    let b = drawn(&mut doc, top(), lines(&[[25.0, -3.0, 25.0, 33.0]]));
    let boss = Op::Solid { primitive: Primitive::Cylinder { radius: 4.0.into(), height: 9.0.into() }, at: Placement::at(point3(0.0, 0.0, 0.0)), mode: Mode::Add };
    doc.with(boss);
    let there = doc.sketch_arrangement_with(a, None, true, &[b]).unwrap();
    let here = doc.sketch_arrangement_with(a, Some(4), true, &[b]).unwrap();
    near(at(&there, [2.0, 5.0]).area(), 250.0, "as the face was at the sketch");
    near(at(&here, [2.0, 5.0]).area(), 250.0 - 4.0 * PI, "beside the boss");
    near(there.regions.iter().map(|r| r.area()).sum(), 1200.0, "the whole face");
    for (found, imprint, area) in [(&there, Imprint::AtSketch, 250.0), (&here, Imprint::Here, 250.0 - 4.0 * PI)] {
        for region in [at(found, [2.0, 5.0]).id.into(), RegionBy::Inside([2.0, 5.0])] {
            let mut doc = doc.clone();
            let e = doc.with(extrude(vec![RegionPick { region, ..inside(a, [2.0, 5.0], imprint, &[b]) }]));
            let o = ok(&mut doc);
            near(volume(&o, 1), 2.0 * area, "extruded");
            let list = names(&o, 1);
            for name in [format!("f{}:side.1", e.0), format!("f{}:sketch_wall.0[f3:side.1]", e.0), format!("f{}:edge_wall.0[f1:end|f1:side.0]", e.0)] {
                assert!(list.contains(&name), "{name} isn't in {list:?}");
            }
            assert_eq!(list.contains(&format!("f{}:edge_wall.0[f1:end|f4:side.0]", e.0)), imprint == Imprint::Here, "{list:?}");
            let text = doc.save_text();
            let mut back = Document::load_text(&text).unwrap();
            assert_eq!((back.save_text(), state(&ok(&mut back))), (text, state(&o)));
        }
    }
    // Each kind of pick in one feature, all with walls of their own.
    let mut all = doc.clone();
    all.with(extrude(vec![
        inside(a, [35.0, 5.0], Imprint::AtSketch, &[]),
        inside(a, [2.0, 20.0], Imprint::AtSketch, &[b]),
        inside(a, [35.0, 20.0], Imprint::Here, &[b]),
    ]));
    let o = ok(&mut all);
    // The first is all that's below the line, as the other sketch isn't asked.
    near((1..o.bodies.len()).map(|b| volume(&o, b)).sum(), 2.0 * (400.0 + 500.0 + 300.0), "three kinds");
}

#[test]
fn two_sketches_in_either_order_and_nothing_unasked() {
    let (mut doc, a, b) = cut_by_a_line();
    let c = drawn(&mut doc, top(), lines(&[[0.0, 8.0, 40.0, 8.0]]));
    let ids = |found: &Arrangement| found.regions.iter().map(|r| r.id).collect::<Vec<_>>();
    let found = doc.sketch_arrangement_with(a, None, false, &[c, b, c]).unwrap();
    assert_eq!(found, doc.sketch_arrangement_with(a, None, false, &[b, c]).unwrap());
    near(at(&found, [6.0, 6.0]).area(), 21.0, "the corner");
    let build = |with: &[FeatureId]| {
        let mut doc = doc.clone();
        doc.with(extrude(vec![inside(a, [6.0, 6.0], Imprint::No, with)]));
        let o = ok(&mut doc);
        assert!(doc.save_text().contains("\"with\": [3, 4]"));
        near(volume(&o, 1), 42.0, "extruded");
        let all = names(&o, 1);
        assert!(["f3:side.1", "f4:side.1"].iter().all(|n| all.contains(&format!("f5:sketch_wall.0[{n}]"))), "both lines are entity 1: {all:?}");
        state(&o)
    };
    assert_eq!(build(&[b, c]), build(&[c, b, b]));
    // Picks from two sketches with walls on one line are told apart by which sketch is cut.
    let mut own = Sketch::new();
    rect(&mut own, 5.0, 20.0, 20.0, 5.0);
    let d = drawn(&mut doc, top(), own);
    let mut two = doc.clone();
    two.with(extrude(vec![inside(a, [6.0, 6.0], Imprint::No, &[b]), inside(d, [6.0, 21.0], Imprint::No, &[b])]));
    let o = ok(&mut two);
    let all: Vec<String> = (1..o.bodies.len()).flat_map(|b| names(&o, b)).collect();
    assert!(["f6:sketch_wall.0[f3:side.1]", "f6:sketch_wall.1[f3:side.1]"].iter().all(|n| all.contains(&n.to_string())), "{all:?}");
    // What nobody asked for makes no difference, and what's added elsewhere in a sketch that was, none either.
    let one = ids(&doc.sketch_arrangement_with(a, None, false, &[b]).unwrap());
    let Op::ConstrainedSketch { sketch, plane } = doc.feature(b).unwrap().op.clone() else { panic!() };
    let mut more = sketch.clone();
    more.circle([80.0, 80.0], 2.0);
    doc.edit(b, Op::ConstrainedSketch { sketch: more, plane }).unwrap();
    // The circle is an area more, and the others are who they were.
    let after = ids(&doc.sketch_arrangement_with(a, None, false, &[b]).unwrap());
    assert!(after.len() == 3 && one.iter().all(|id| after.contains(id)), "{one:?} and {after:?}");
}

#[test]
fn what_cant_cut_is_refused_by_name() {
    let (mut doc, a, b) = cut_by_a_line();
    let pick = |with: &[FeatureId]| extrude(vec![inside(a, [6.0, 6.0], Imprint::No, with)]);
    let refused = |doc: &Document, with: &[FeatureId], words: &[&str]| {
        let added = doc.clone().add(pick(with)).unwrap_err().to_string();
        let asked = doc.clone().sketch_arrangement_with(a, None, false, with).unwrap_err().to_string();
        words.iter().for_each(|w| assert!(added.contains(w), "\"{w}\" isn't in: {added}"));
        asked
    };
    let itself = refused(&doc, &[b, a], &["the sketch f2 is in its own \"with\""]);
    assert!(itself.contains("the sketch f2 is in its own"), "{itself}");
    let solid = refused(&doc, &[FeatureId(1)], &["only the curves of a constrained sketch", "f1 in \"with\" is a feature of type solid"]);
    assert!(solid.contains("f1 in \"with\""), "{solid}");
    refused(&doc, &[FeatureId(77)], &["f77"]);
    let shapes = doc.with(Op::sketch(top(), vec![Region::new(Shape::rect(0.0, 0.0, 9.0, 9.0))]));
    refused(&doc, &[shapes], &["f4 in \"with\" is a sketch of shapes"]);
    // Out of the plane, and at an angle to it.
    let tilt = Placement::new(point3(0.0, 0.0, 5.0), point3(0.0, 1.0, 1.0), point3(1.0, 0.0, 0.0));
    for (plane, words) in [
        (Placement::xy(5.001), "the sketch f5 isn't in the plane of the sketch f2, so its curves can't cut the regions there: it's 0.001000 away from it"),
        (tilt, "the sketch f5 isn't in the plane of the sketch f2, so its curves can't cut the regions there: the two planes are 45.0000 degrees apart"),
    ] {
        let mut doc = doc.clone();
        let c = drawn(&mut doc, plane, lines(&[[10.0, 0.0, 10.0, 30.0]]));
        let asked = doc.sketch_arrangement_with(a, None, false, &[c]).unwrap_err().to_string();
        assert!(asked.contains("the sketch f5 isn't in the plane of the sketch, so"), "{asked}");
        doc.with(pick(&[c]));
        says(&mut doc, &[words]);
    }
    // Within the kernel's tolerance is in the plane.
    let mut close = doc.clone();
    let c = drawn(&mut close, Placement::xy(5.0 + 5e-8), lines(&[[10.0, 0.0, 10.0, 30.0]]));
    close.with(pick(&[c]));
    near(volume(&ok(&mut close), 1), 100.0, "as good as in the plane");
    // Suppressed, deleted, moved after the feature, and put before what it's for.
    let e = doc.with(pick(&[b]));
    let whole = state(&ok(&mut doc));
    assert_eq!(doc.dependents(b), vec![e]);
    assert!(doc.delete(b).unwrap_err().to_string().contains("f3 can't be deleted while f5 refer to it"));
    let last = doc.features().len() - 1;
    let moved = doc.clone().reorder(b, last).unwrap_err().to_string();
    assert!(moved.contains("would put f5 before f3"), "{moved}");
    assert!(doc.sketch_arrangement_with(a, Some(2), false, &[b]).unwrap_err().to_string().contains("the sketch f3 doesn't come before the feature that picks the regions"));
    doc.suppress(b, true).unwrap();
    says(&mut doc, &["the sketch f3, whose curves cut the regions, is suppressed"]);
    assert!(doc.sketch_arrangement_with(a, None, false, &[b]).unwrap_err().to_string().contains("f3, whose curves cut the regions, is suppressed"));
    doc.suppress(b, false).unwrap();
    assert_eq!(state(&ok(&mut doc)), whole);
    // Moving it before the sketch that it cuts changes nothing.
    doc.reorder(b, 1).unwrap();
    assert_eq!(state(&ok(&mut doc)), whole);
    // It can't be solved: it says so itself, and to who asks.
    let mut bad = Sketch::new();
    let l = bad.line([12.0, 0.0], [12.0, 30.0]);
    bad.constrain(Rule::Distance { a: l.whole(), b: None, value: 3.0.into() });
    bad.constrain(Rule::Distance { a: l.whole(), b: None, value: 4.0.into() });
    doc.edit(b, Op::ConstrainedSketch { plane: top(), sketch: bad }).unwrap();
    let o = doc.rebuild(None);
    assert_eq!(o.steps[o.failed.unwrap()].id, b);
    let asked = doc.sketch_arrangement_with(a, None, false, &[b]).unwrap_err().to_string();
    assert!(asked.contains("the sketch f3, whose curves cut the regions, did not build: "), "{asked}");
}

#[test]
fn a_point_on_the_others_line_says_whose_it_is() {
    let (mut doc, a, b) = cut_by_a_line();
    let e = doc.with(extrude(vec![inside(a, [12.0, 6.0], Imprint::No, &[b])]));
    says(&mut doc, &["along entity 1 of sketch f3, so it picks neither side. With the curves of f3 it has: r"]);
    let o = doc.rebuild(None);
    let faults: Vec<(Option<FeatureId>, Vec<EntityId>)> = o.steps[o.failed.unwrap()].faults.iter().map(|f| (f.sketch, f.fault.entities.clone())).collect();
    assert!(faults.contains(&(Some(b), vec![EntityId(1)])), "{faults:?}");
    assert!(faults.iter().all(|f| f.1.iter().all(|e| e.0 < 1000)), "{faults:?}");
    // The same area by two points, or by an id twice whatever it was picked with, is once too often.
    doc.edit(e, extrude(vec![inside(a, [6.0, 6.0], Imprint::No, &[b]), inside(a, [7.0, 7.0], Imprint::No, &[b])])).unwrap();
    says(&mut doc, &["is picked twice"]);
}

#[test]
fn a_pick_without_others_is_as_it_was_in_every_way() {
    let id = RegionId::parse("r0123456789ab").unwrap();
    let plain = RegionPick { sketch: FeatureId(4), region: id.into(), imprint: Imprint::AtSketch, with: Vec::new() };
    assert_eq!(format!("{plain:?}"), "RegionPick { sketch: FeatureId(4), region: RegionId(1250999896491), imprint: true }");
    assert_eq!(format!("{:#?}", plain), "RegionPick {\n    sketch: FeatureId(\n        4,\n    ),\n    region: RegionId(\n        1250999896491,\n    ),\n    imprint: true,\n}");
    assert_eq!(format!("{:?}", LoftSection::from(plain.clone())), "LoftSection { sketch: FeatureId(4), region: Some(RegionId(1250999896491)), imprint: true, start: None }");
    let cut = RegionPick { with: vec![FeatureId(9), FeatureId(3), FeatureId(9)], ..plain };
    assert!(format!("{cut:?}").ends_with("imprint: true, with: [FeatureId(3), FeatureId(9)] }"));
    // As text, and what isn't a list of sketches.
    let op = |with: &str| read_op(&json::parse(&format!(r#"{{"type": "extrude", "regions": [{{"sketch": 4, "region": "r0123456789ab"{with}}}], "length": 1}}"#)).unwrap(), &[]);
    assert_eq!(op("").unwrap(), op(r#", "with": []"#).unwrap());
    assert_eq!(op(r#", "with": [9, 3, 9]"#).unwrap(), op(r#", "with": [3, 9]"#).unwrap());
    for bad in ["3", "[0]", "[1.5]", "[\"f3\"]", "true", "[-1]"] {
        let why = op(&format!(r#", "with": {bad}"#)).unwrap_err().to_string();
        assert!(why.contains("\"with\" must be a list of the ids of other sketches"), "{why}");
    }
    for name in ["f9:sketch_wall.0", "f9:sketch_wall.3999", "f9:inner.sketch_wall.7", "f9:edge_wall.0", "f9:inner.edge_wall.3999"] {
        assert_eq!(FaceRef::parse(name).unwrap().name(), name);
    }
    assert!(FaceRef::parse("f9:sketch_wall.4000").is_err());
    // A number past a thousand is written as a wall of its own sketch is, and reads back.
    let far = format!("f9:sketch_wall.0[{}]", FeatureId(4).side(1234567).name());
    assert_eq!(FaceKey::parse(&far).unwrap().text(), far);
}
