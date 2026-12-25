//! Which place on one section of a loft goes with which on the next, through a document's sketches, and the start a section
//! can be given: it builds, saves, loads, and follows what it hangs on.

use coreshape::*;
use coreshape_document::*;
use coreshape_sketch::{Rule, Sketch};

fn ok(doc: &mut Document) -> Outcome {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    for b in &o.bodies {
        validate(&b.body).unwrap_or_else(|e| panic!("{e:?}"));
    }
    o
}

fn volume(doc: &mut Document) -> f64 {
    mass_properties(&ok(doc).body.unwrap()).volume
}

fn failure(doc: &mut Document) -> String {
    let o = doc.rebuild(None);
    let i = o.failed.unwrap_or_else(|| panic!("it should have failed: {:?}", o.steps));
    match &o.steps[i].state {
        StepState::Failed(why) => why.clone(),
        other => panic!("{other:?}"),
    }
}

fn close(a: f64, b: f64, rel: f64) {
    assert!((a - b).abs() <= rel * b.abs(), "{a} against {b}");
}

/// Saved, loaded back the same, and building to the same volume.
fn round_trip(doc: &mut Document) {
    let before = volume(doc);
    let text = doc.to_json().to_pretty();
    let mut back = Document::load_text(&text).unwrap();
    assert_eq!(back.to_json().to_pretty(), text);
    close(volume(&mut back), before, 1e-12);
}

/// How far each side edge turns about the z axis from the bottom to 40 mm up, in degrees.
fn turns(doc: &mut Document) -> Vec<f64> {
    let body = ok(doc).body.unwrap();
    let ends = body.edges.iter().map(|e| (body.vertices[e.v0], body.vertices[e.v1]));
    let angle = |p: Vec3| p.y.atan2(p.x).to_degrees();
    ends.filter(|(a, b)| (a.z - b.z).abs() > 39.0)
        .map(|(a, b)| if a.z < b.z { (a, b) } else { (b, a) })
        .map(|(a, b)| (angle(b) - angle(a) + 180.0).rem_euclid(360.0) - 180.0)
        .collect()
}

fn all_turn(doc: &mut Document, count: usize, by: f64) {
    let list = turns(doc);
    assert!(list.len() == count && list.iter().all(|t| (t - by).abs() < 1e-6), "{list:?}");
}

/// A 40 x 40 square, and a 30 mm circle 40 mm up. The volume is by the integral of straight lines between the corners'
/// places, which `kernel/tests/m34_loft_matching.rs` works out.
const STRAIGHT: f64 = 45_096.013_661;

fn square_and_circle(sections: &str) -> Document {
    from_json(&format!(
        r#"{{"type": "sketch", "regions": [{{"outer": {{"type": "rect", "x": -20, "y": -20, "w": 40, "h": 40}}}}]}}
           {{"type": "sketch", "plane": {{"origin": [0, 0, 40]}}, "regions": [{{"outer": {{"type": "circle", "r": 15}}}}]}}
           {{"type": "loft", "sections": {sections}}}"#
    ))
}

fn from_json(features: &str) -> Document {
    let mut doc = Document::new();
    for line in features.lines().map(str::trim).filter(|l| !l.is_empty()) {
        doc.add(read_op(&json::parse(line).unwrap(), &[]).unwrap()).unwrap();
    }
    doc
}

#[test]
fn a_square_goes_straight_out_to_a_circle_however_it_s_sketched() {
    let mut doc = square_and_circle("[1, 2]");
    close(volume(&mut doc), STRAIGHT, 1e-9);
    all_turn(&mut doc, 4, 0.0);
    // The names are what they were: the square's sides, whichever way the circle was cut before.
    let body = ok(&mut doc).body.unwrap();
    let mut slots: Vec<u32> = body.faces.iter().map(|f| f.tag.slot).collect();
    slots.sort_unstable();
    let side = build::SLOT_SEG_BASE;
    let mut want = vec![build::SLOT_START_CAP, build::SLOT_END_CAP, side, side + 1, side + 2, side + 3];
    want.sort_unstable();
    assert_eq!(slots, want);

    // The same with both drawn as constrained sketches, the circle on a plane with its x turned.
    let mut doc = Document::new();
    let mut square = Sketch::new();
    let c = [[-20.0, -20.0], [20.0, -20.0], [20.0, 20.0], [-20.0, 20.0]];
    let sides: Vec<_> = (0..4).map(|i| square.line(c[i], c[(i + 1) % 4])).collect();
    for i in 0..4 {
        square.constrain(Rule::Coincident { a: sides[i].end(), b: sides[(i + 1) % 4].start() });
    }
    let mut round = Sketch::new();
    round.circle([0.0, 0.0], 15.0);
    let a = doc.add(Op::ConstrainedSketch { plane: Placement::xy(0.0), sketch: square }).unwrap();
    let up = Placement::new(point3(0.0, 0.0, 40.0), point3(0.0, 0.0, 1.0), point3(0.8, 0.6, 0.0));
    let b = doc.add(Op::ConstrainedSketch { plane: up, sketch: round }).unwrap();
    doc.with(Op::Loft { sections: vec![a.into(), b.into()], mode: Mode::Add, thin: None, shape: LoftShape::default() });
    close(volume(&mut doc), STRAIGHT, 1e-9);
    all_turn(&mut doc, 4, 0.0);
}

#[test]
fn a_section_s_start_turns_the_loft_and_saves() {
    // Given on the circle alone, at 75 degrees: the corner at 45 goes there.
    let mut doc = square_and_circle(r#"[1, {"sketch": 2, "start": ["15 * cos(75)", "15 * sin(75)", 40]}]"#);
    all_turn(&mut doc, 4, 30.0);
    round_trip(&mut doc);
    // Where the loft goes by itself, it's the plain one, and with both given it's the corner that's given.
    let mut doc = square_and_circle(r#"[1, {"sketch": 2, "start": [10.607, 10.607, 40]}]"#);
    assert!(turns(&mut doc).iter().all(|t| t.abs() < 1e-2));
    let mut doc = square_and_circle(r#"[{"sketch": 1, "start": [20, -20, 0]}, {"sketch": 2, "start": [15, 0, 40]}]"#);
    all_turn(&mut doc, 4, 45.0);
    // A thin wall turns on both its sides, inside, outside and both ways.
    for side in ["inside", "outside", "both"] {
        let mut doc = square_and_circle(r#"[1, {"sketch": 2, "start": ["15 * cos(65)", "15 * sin(65)", 40]}]"#);
        let op = read_op(&json::parse(&format!(r#"{{"type": "loft", "sections": [{{"sketch": 1, "start": [20, 20, 0]}}, {{"sketch": 2, "start": ["15 * cos(65)", "15 * sin(65)", 40]}}], "thin": {{"thickness": 1.5, "side": "{side}"}}}}"#)).unwrap(), &[]).unwrap();
        doc.edit(FeatureId(3), op).unwrap();
        all_turn(&mut doc, 8, 20.0);
        round_trip(&mut doc);
    }
    // And one to a point.
    let mut doc = square_and_circle("[1, 2]");
    let op = r#"{"type": "loft", "sections": [1, {"sketch": 2, "start": ["15 * cos(65)", "15 * sin(65)", 40]}], "to": [0, 0, 70], "thin": {"thickness": 1.5}}"#;
    doc.edit(FeatureId(3), read_op(&json::parse(op).unwrap(), &[]).unwrap()).unwrap();
    let turned = volume(&mut doc);
    doc.edit(FeatureId(3), read_op(&json::parse(&op.replace("65", "45")).unwrap(), &[]).unwrap()).unwrap();
    let straight = volume(&mut doc);
    assert!(turned < straight && turned > 0.8 * straight, "{turned} against {straight}");
}

#[test]
fn a_start_follows_a_sketch_s_point() {
    let mut doc = Document::new();
    let a = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::centered(40.0, 40.0))]));
    let mut round = Sketch::new();
    round.circle([0.0, 0.0], 15.0);
    let (s, c) = 60f64.to_radians().sin_cos();
    let mark = round.point(15.0 * c, 15.0 * s);
    let b = doc.add(Op::ConstrainedSketch { plane: Placement::xy(40.0), sketch: round }).unwrap();
    let start = read_point_ref(&json::parse(&format!(r#"{{"sketch": {}, "point": "{}"}}"#, b.0, mark.0)).unwrap()).unwrap();
    let section = |start: PointRef| LoftSection::from(b).starting_at(start);
    let l = doc.with(Op::Loft { sections: vec![a.into(), section(start)], mode: Mode::Add, thin: None, shape: LoftShape::default() });
    all_turn(&mut doc, 4, 15.0);
    round_trip(&mut doc);
    // It's a use of what it points at, by a parameter too.
    doc.set_parameter("a", 50.0).unwrap();
    doc.edit(l, Op::Loft { sections: vec![a.into(), section(PointRef::At(point3("15 * cos(a)", "15 * sin(a)", 40.0)))], mode: Mode::Add, thin: None, shape: LoftShape::default() }).unwrap();
    all_turn(&mut doc, 4, 5.0);
    doc.set_parameter("a", 30.0).unwrap();
    all_turn(&mut doc, 4, -15.0);
}

#[test]
fn starts_are_read_and_refused_with_a_reason() {
    let read = |text: &str| read_op(&json::parse(text).unwrap(), &[]);
    let text = r#"{"type": "loft", "sections": [2, {"sketch": 3, "start": [1, 2, 3]}, {"sketch": 4}]}"#;
    let op = read(text).unwrap();
    let Op::Loft { sections, .. } = &op else { panic!() };
    assert_eq!(sections[1].start, Some(PointRef::At(point3(1.0, 2.0, 3.0))));
    assert_eq!(sections[2], LoftSection::from(FeatureId(4)));
    let written = op_value(&op).to_text();
    assert!(written.contains(r#""start""#), "{written}");
    assert_eq!(read(&written).unwrap(), op);
    assert!(read(r#"{"type": "loft", "sections": [2, {"sketch": 3, "begin": [1, 2, 3]}]}"#).is_err());
    assert!(read(r#"{"type": "loft", "sections": [2, {"sketch": 3, "start": 45}]}"#).is_err());
    let why = failure(&mut square_and_circle(r#"[1, {"sketch": 2, "start": [0, 0, 40]}]"#));
    assert!(why.contains("has to be on its outline"), "{why}");
    let mut open = from_json(
        r#"{"type": "sketch", "regions": [{"outer": {"type": "open_path", "start": [0, 0], "moves": [{"line_to": [10, 0]}]}}]}
           {"type": "sketch", "plane": {"origin": [0, 0, 9]}, "regions": [{"outer": {"type": "open_path", "start": [0, 0], "moves": [{"line_to": [10, 0]}]}}]}
           {"type": "loft", "sections": [1, {"sketch": 2, "start": [0, 0, 9]}], "mode": "surface"}"#,
    );
    let why = failure(&mut open);
    assert!(why.contains("open curves"), "{why}");
}
