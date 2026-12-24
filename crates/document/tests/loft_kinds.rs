//! Lofts to a point, round in a ring, along guides and with their ends set, as features: they build, save, load and
//! rebuild when what they hang on moves.

use coreshape::*;
use coreshape_document::*;
use std::f64::consts::PI;

fn ok(doc: &mut Document) -> Outcome {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    for b in &o.bodies {
        validate(&b.body).unwrap_or_else(|e| panic!("{e:?}"));
    }
    o
}

fn volume(doc: &mut Document) -> f64 {
    ok(doc).bodies.iter().map(|b| mass_properties(&b.body).volume).sum()
}

fn failure(doc: &mut Document) -> String {
    let o = doc.rebuild(None);
    let i = o.failed.unwrap_or_else(|| panic!("it should have failed: {:?}", o.steps));
    match &o.steps[i].state {
        StepState::Failed(why) => why.clone(),
        other => panic!("{other:?}"),
    }
}

fn circle(r: &str) -> Region {
    Region::new(Shape::Circle { cx: 0.0.into(), cy: 0.0.into(), r: Expr::parse(r).unwrap() })
}

fn rect(w: f64, h: f64) -> Region {
    Region::new(Shape::Rect { x: (-w / 2.0).into(), y: (-h / 2.0).into(), w: w.into(), h: h.into() })
}

fn close(a: f64, b: f64, rel: f64, what: &str) {
    assert!((a - b).abs() <= rel * b.abs().max(1.0), "{what}: {a} against {b}");
}

/// Saved, loaded back the same, and building to the same volume.
fn round_trip(doc: &mut Document) {
    let before = volume(doc);
    let text = doc.to_json().to_pretty();
    let mut back = Document::load_text(&text).unwrap();
    assert_eq!(back.to_json().to_pretty(), text);
    close(volume(&mut back), before, 1e-12, "loaded back");
}

fn loft(sections: Vec<LoftSection>, shape: LoftShape) -> Op {
    Op::Loft { sections, mode: Mode::Add, thin: None, shape }
}

#[test]
fn a_loft_to_a_point_is_a_cone_and_follows_its_point() {
    let mut doc = Document::new();
    doc.set_parameter("r", 5.0).unwrap();
    doc.set_parameter("h", 12.0).unwrap();
    let base = doc.with(Op::sketch(Placement::xy(0.0), vec![circle("r")]));
    let tip = PointRef::At(point3(0.0, 0.0, "h"));
    doc.with(loft(vec![base.into()], LoftShape { to: Some(tip), ..Default::default() }));
    close(volume(&mut doc), PI * 25.0 * 12.0 / 3.0, 1e-9, "cone");
    doc.set_parameter("h", 20.0).unwrap();
    close(volume(&mut doc), PI * 25.0 * 20.0 / 3.0, 1e-9, "taller");
    round_trip(&mut doc);
    let text = doc.to_json().to_text();
    assert!(text.contains("\"to\""), "{text}");
}

#[test]
fn a_loft_can_start_at_a_corner_of_a_part() {
    let mut doc = Document::new();
    doc.with(Op::Solid { primitive: Primitive::Box { dx: 10.0.into(), dy: 10.0.into(), dz: 10.0.into() }, at: Placement::xy(0.0), mode: Mode::Add });
    let top = doc.with(Op::sketch(Placement::xy(30.0), vec![rect(10.0, 10.0)]));
    // From the box's top corner at (10, 10, 10) up to the square at 30: a pyramid, standing apart from the box.
    let body = ok(&mut doc).body.unwrap();
    let v = body.vertices.iter().position(|p| p.dist(v3(10.0, 10.0, 10.0)) < 1e-9).expect("the corner");
    let VertexRef::Faces { faces, near } = vertex_picks(&body, &face_keys(&body)).remove(v) else { panic!() };
    let from = PointRef::Vertex { faces, near };
    doc.with(Op::Loft { sections: vec![top.into()], mode: Mode::NewBody, thin: None, shape: LoftShape { from: Some(from), ..Default::default() } });
    let o = ok(&mut doc);
    close(o.bodies.iter().map(|b| mass_properties(&b.body).volume).sum::<f64>(), 1000.0 + 100.0 * 20.0 / 3.0, 1e-9, "box and pyramid");
    round_trip(&mut doc);
}

#[test]
fn a_closed_loft_saves_and_rebuilds() {
    let mut doc = Document::new();
    let mut sections = Vec::new();
    for k in 0..8 {
        let a = 2.0 * PI * k as f64 / 8.0;
        let (c, s) = (a.cos(), a.sin());
        let place = Placement::new(point3(10.0 * c, 10.0 * s, 0.0), point3(-s, c, 0.0), point3(c, s, 0.0));
        sections.push(doc.with(Op::sketch(place, vec![circle("2")])).into());
    }
    doc.with(loft(sections, LoftShape { closed: true, ..Default::default() }));
    close(volume(&mut doc), 2.0 * PI * PI * 10.0 * 4.0, 3e-3, "ring");
    round_trip(&mut doc);
}

#[test]
fn ends_can_be_square_and_their_pull_a_parameter() {
    let mut doc = Document::new();
    doc.set_parameter("pull", 1.0).unwrap();
    let a = doc.with(Op::sketch(Placement::xy(0.0), vec![circle("5")]));
    let b = doc.with(Op::sketch(Placement::new(point3(8.0, 0.0, 20.0), point3(0.0, 0.0, 1.0), point3(1.0, 0.0, 0.0)), vec![circle("5")]));
    let pull = LoftEndSpec::Normal(Expr::parse("pull").unwrap());
    doc.with(loft(vec![a.into(), b.into()], LoftShape { start: pull.clone(), end: pull, ..Default::default() }));
    // The circle carried along one curve: its area times its height, whatever the pull.
    close(volume(&mut doc), PI * 25.0 * 20.0, 1e-9, "moved over");
    doc.set_parameter("pull", 2.0).unwrap();
    close(volume(&mut doc), PI * 25.0 * 20.0, 1e-9, "pulled harder");
    round_trip(&mut doc);
    doc.set_parameter("pull", 0.0).unwrap();
    assert!(failure(&mut doc).contains("pull"));
}

#[test]
fn guides_come_from_sketches_and_follow_them() {
    let mut doc = Document::new();
    doc.set_parameter("out", 16.0).unwrap();
    let a = doc.with(Op::sketch(Placement::xy(0.0), vec![rect(20.0, 10.0)]));
    let b = doc.with(Op::sketch(Placement::xy(40.0), vec![rect(20.0, 10.0)]));
    // On the plane y = 5, (u, v) at world (u, 5, v): out from the corner to x = out halfway up, and back.
    let plane = Placement::new(point3(0.0, 5.0, 0.0), point3(0.0, -1.0, 0.0), point3(1.0, 0.0, 0.0));
    let path = Region::new(Shape::OpenPath {
        start: point(10.0, 0.0),
        moves: vec![Move::Line { to: point("out", 20.0) }, Move::Line { to: point(10.0, 40.0) }],
    });
    let g = doc.with(Op::sketch(plane, vec![path]));
    doc.with(loft(vec![a.into(), b.into()], LoftShape { guides: vec![g], ..Default::default() }));
    // One guide moves every level alike, so the volume stays the box's.
    close(volume(&mut doc), 8000.0, 1e-9, "guided");
    let body = ok(&mut doc).body.unwrap();
    let mesh = tessellate(&body, &TessParams { chord: 1e-3, angle: 0.2 }).unwrap();
    let far = mesh.positions.iter().map(|p| p.x).fold(f64::MIN, f64::max);
    close(far, 16.0, 1e-6, "out to the guide");
    doc.set_parameter("out", 13.0).unwrap();
    let body = ok(&mut doc).body.unwrap();
    let mesh = tessellate(&body, &TessParams { chord: 1e-3, angle: 0.2 }).unwrap();
    close(mesh.positions.iter().map(|p| p.x).fold(f64::MIN, f64::max), 13.0, 1e-6, "the guide moved");
    round_trip(&mut doc);
    // A guide sketch with nothing open in it is refused, saying so.
    let c = doc.with(Op::sketch(Placement::xy(5.0), vec![circle("1")]));
    doc.add(loft(vec![a.into(), b.into()], LoftShape { guides: vec![c], ..Default::default() })).unwrap();
    assert!(failure(&mut doc).contains("open curve"));
}

#[test]
fn the_json_reads_and_writes_every_option() {
    let read = |text: &str| read_op(&json::parse(text).unwrap(), &[]);
    let op = read(r#"{"type": "loft", "sections": [2, 3], "to": [0, 0, 30], "start": "normal", "guides": [4, 5]}"#).unwrap();
    let Op::Loft { shape, .. } = &op else { panic!() };
    assert_eq!(shape.guides, vec![FeatureId(4), FeatureId(5)]);
    assert!(matches!(shape.start, LoftEndSpec::Normal(_)));
    assert!(shape.to.is_some() && shape.from.is_none() && !shape.closed);
    assert_eq!(read(&op_value(&op).to_text()).unwrap(), op);
    let op = read(r#"{"type": "loft", "sections": [2, 3, 4], "closed": true}"#).unwrap();
    assert_eq!(read(&op_value(&op).to_text()).unwrap(), op);
    let op = read(r#"{"type": "loft", "sections": [2], "from": {"sketch": 6, "point": "3"}, "end": {"round": "1.5 * k"}}"#).unwrap();
    assert_eq!(read(&op_value(&op).to_text()).unwrap(), op);
    // A plain loft writes nothing new.
    let plain = read(r#"{"type": "loft", "sections": [2, 3]}"#).unwrap();
    let text = op_value(&plain).to_text();
    for key in ["from", "to", "closed", "guides", "start", "end"] {
        assert!(!text.contains(&format!("\"{key}\"")), "{text}");
    }
    assert!(read(r#"{"type": "loft", "sections": [2, 3], "start": "sideways"}"#).is_err());
    assert!(read(r#"{"type": "loft", "sections": [2, 3], "closed": 1}"#).is_err());
}

/// A document from its features as JSON, as an app or an agent sends them.
fn from_json(features: &str) -> Document {
    let mut doc = Document::new();
    for line in features.lines().map(str::trim).filter(|l| !l.is_empty()) {
        doc.add(read_op(&json::parse(line).unwrap(), &[]).unwrap()).unwrap();
    }
    doc
}

#[test]
fn a_surface_loft_goes_between_open_curves() {
    let half = |z: f64, r: f64| format!(r#"{{"type": "sketch", "plane": {{"origin": [0, 0, {z}], "z": [0, 0, 1], "x": [1, 0, 0]}}, "regions": [{{"outer": {{"type": "open_path", "start": [{r}, 0], "moves": [{{"arc_to": [-{r}, 0], "center": [0, 0], "ccw": true}}]}}}}]}}"#);
    let mut doc = from_json(&format!("{}\n{}\n{}", half(0.0, 10.0), half(8.0, 6.0), r#"{"type": "loft", "sections": [1, 2], "mode": "surface"}"#));
    let made = ok(&mut doc);
    assert_eq!(made.bodies.len(), 1);
    let sheet = &made.bodies[0].body;
    assert!(sheet.sheet);
    // Half a cone.
    close(mass_properties(sheet).area, PI * 16.0 * 80f64.sqrt() / 2.0, 1e-9, "half a cone");
    let text = doc.to_json().to_pretty();
    let mut back = Document::load_text(&text).unwrap();
    assert_eq!(back.to_json().to_pretty(), text);
    close(mass_properties(&ok(&mut back).bodies[0].body).area, mass_properties(sheet).area, 1e-12, "loaded back");
    // As a solid it has nothing to be, and an outline doesn't go with a curve.
    let mut solid = from_json(&format!("{}\n{}\n{}", half(0.0, 10.0), half(8.0, 6.0), r#"{"type": "loft", "sections": [1, 2]}"#));
    assert!(failure(&mut solid).contains("needs a closed region"));
    let mut mixed = from_json(&format!("{}\n{}\n{}", half(0.0, 10.0), r#"{"type": "sketch", "plane": {"origin": [0, 0, 8], "z": [0, 0, 1], "x": [1, 0, 0]}, "regions": [{"outer": {"type": "circle", "r": 5}}]}"#, r#"{"type": "loft", "sections": [1, 2], "mode": "surface"}"#));
    assert!(failure(&mut mixed).contains("some of each"));
}

#[test]
fn a_ring_follows_a_guide_that_goes_round() {
    // Four squares 6 across, 20 off the z axis, and a circle through the outer edges' middles, corner to corner.
    let mut doc = Document::new();
    let mut sections = Vec::new();
    for (x, y) in [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)] {
        let at = Placement::new(point3(20.0 * x, 20.0 * y, 0.0), point3(y, -x, 0.0), point3(x, y, 0.0));
        sections.push(doc.with(Op::sketch(at, vec![rect(6.0, 6.0)])).into());
    }
    let guides: Vec<FeatureId> = [(17.0, -3.0), (23.0, -3.0), (23.0, 3.0), (17.0, 3.0)].iter().map(|&(r, z)| doc.with(Op::sketch(Placement::xy(z), vec![Region::new(Shape::Circle { cx: 0.0.into(), cy: 0.0.into(), r: r.into() })]))).collect();
    doc.with(loft(sections, LoftShape { closed: true, guides, ..Default::default() }));
    close(volume(&mut doc), 2.0 * PI * 20.0 * 36.0, 1e-9, "a square ring");
    round_trip(&mut doc);
}

#[test]
fn a_thin_loft_follows_guides() {
    let mut doc = Document::new();
    let a = doc.with(Op::sketch(Placement::xy(0.0), vec![rect(20.0, 20.0)]));
    let b = doc.with(Op::sketch(Placement::xy(30.0), vec![rect(20.0, 20.0)]));
    // One guide up a corner, out to 13 and back: every level moves alike, so the wall keeps its volume.
    let plane = Placement::new(point3(0.0, 10.0, 0.0), point3(0.0, -1.0, 0.0), point3(1.0, 0.0, 0.0));
    let bow = Region::new(Shape::OpenPath { start: point(10.0, 0.0), moves: vec![Move::Spline { through: vec![point(13.0, 15.0), point(10.0, 30.0)] }] });
    let g = doc.with(Op::sketch(plane, vec![bow]));
    let thin = Some(Thin { thickness: 1.5.into(), side: ThinSide::Inside });
    doc.with(Op::Loft { sections: vec![a.into(), b.into()], mode: Mode::Add, thin, shape: LoftShape { guides: vec![g], ..Default::default() } });
    close(volume(&mut doc), (400.0 - 289.0) * 30.0, 1e-9, "a bent duct");
    let body = ok(&mut doc).body.unwrap();
    let mesh = tessellate(&body, &TessParams { chord: 1e-3, angle: 0.2 }).unwrap();
    close(mesh.positions.iter().map(|p| p.x).fold(f64::MIN, f64::max), 13.0, 2e-4, "out to the guide");
    round_trip(&mut doc);
}

#[test]
fn guides_and_set_ends_together() {
    let mut doc = Document::new();
    let a = doc.with(Op::sketch(Placement::xy(0.0), vec![rect(20.0, 10.0)]));
    let b = doc.with(Op::sketch(Placement::xy(40.0), vec![rect(20.0, 10.0)]));
    let plane = Placement::new(point3(0.0, 5.0, 0.0), point3(0.0, -1.0, 0.0), point3(1.0, 0.0, 0.0));
    let slant = doc.with(Op::sketch(plane.clone(), vec![Region::new(Shape::OpenPath { start: point(10.0, 0.0), moves: vec![Move::Line { to: point(16.0, 20.0) }, Move::Line { to: point(10.0, 40.0) }] })]));
    // Straight up, then out and back: square at both ends.
    let bump = doc.with(Op::sketch(plane, vec![Region::new(Shape::OpenPath {
        start: point(10.0, 0.0),
        moves: vec![Move::Line { to: point(10.0, 10.0) }, Move::Line { to: point(15.0, 20.0) }, Move::Line { to: point(10.0, 30.0) }, Move::Line { to: point(10.0, 40.0) }],
    })]));
    let set = |guide: FeatureId| loft(vec![a.into(), b.into()], LoftShape { guides: vec![guide], start: LoftEndSpec::Normal(1.0.into()), end: LoftEndSpec::Normal(1.0.into()), ..Default::default() });
    let mut good = doc.clone();
    good.with(set(bump));
    close(volume(&mut good), 8000.0, 1e-9, "guided, with square ends");
    round_trip(&mut good);
    doc.with(set(slant));
    let why = failure(&mut doc);
    assert!(why.contains("16.6992 degrees from square"), "{why}");
}

/// A sketch on a plane given by its origin, normal and x, holding one open curve.
fn curve(doc: &mut Document, plane: ([f64; 3], [f64; 3], [f64; 3]), start: Point2, moves: Vec<Move>) -> FeatureId {
    let p = |a: [f64; 3]| point3(a[0], a[1], a[2]);
    doc.with(Op::sketch(Placement::new(p(plane.0), p(plane.1), p(plane.2)), vec![Region::new(Shape::OpenPath { start, moves })]))
}

fn surface(sections: Vec<LoftSection>, shape: LoftShape) -> Op {
    Op::Loft { sections, mode: Mode::Surface, thin: None, shape }
}

fn area(doc: &mut Document) -> f64 {
    ok(doc).bodies.iter().map(|b| mass_properties(&b.body).area).sum()
}

#[test]
fn a_sheet_between_two_profiles_follows_two_rails() {
    // Two lines 40 long, 30 apart, and arcs out by `sag` up both sides.
    let mut doc = Document::new();
    doc.set_parameter("sag", 3.0).unwrap();
    let up = |x: f64| ([x, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    let base = |doc: &mut Document, y: f64| curve(doc, ([0.0, y, 0.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]), point(0.0, 0.0), vec![Move::Line { to: point(40.0, 0.0) }]);
    let (a, b) = (base(&mut doc, 0.0), base(&mut doc, 30.0));
    let rail = |doc: &mut Document, x: f64| curve(doc, up(x), point(0.0, 0.0), vec![Move::Spline { through: vec![point(15.0, "sag"), point(30.0, 0.0)] }]);
    let (g, h) = (rail(&mut doc, 0.0), rail(&mut doc, 40.0));
    doc.with(surface(vec![a.into(), b.into()], LoftShape { guides: vec![g, h], ..Default::default() }));
    let first = area(&mut doc);
    let body = ok(&mut doc).bodies[0].body.clone();
    assert!(body.sheet && body.faces.len() == 1);
    // One curve carried straight across: its length times 40.
    let sides: Vec<f64> = body.edges.iter().map(|e| (0..2000).map(|i| { let t = |i: usize| e.t0 + (e.t1 - e.t0) * i as f64 / 2000.0; e.curve.eval(t(i)).dist(e.curve.eval(t(i + 1))) }).sum::<f64>()).filter(|l| (l - 40.0).abs() > 1e-6).collect();
    assert_eq!(sides.len(), 2);
    close(first, 40.0 * sides[0], 1e-6, "one rail carried across");
    let keys = |body: &Body| body.faces.iter().map(|f| f.tag).collect::<Vec<_>>();
    let before = keys(&body);
    doc.set_parameter("sag", 6.0).unwrap();
    assert!(area(&mut doc) > first);
    assert_eq!(keys(&ok(&mut doc).bodies[0].body), before);
    let text = doc.to_json().to_pretty();
    let mut back = Document::load_text(&text).unwrap();
    assert_eq!(back.to_json().to_pretty(), text);
    close(area(&mut back), area(&mut doc), 1e-12, "loaded back");
}

#[test]
fn open_curves_go_to_a_point_and_round_in_a_ring() {
    // A line to a point is a triangle.
    let mut doc = Document::new();
    let a = curve(&mut doc, ([0.0; 3], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]), point(0.0, 0.0), vec![Move::Line { to: point(10.0, 0.0) }]);
    doc.with(surface(vec![a.into()], LoftShape { to: Some(PointRef::At(point3(3.0, 0.0, 8.0))), ..Default::default() }));
    close(area(&mut doc), 40.0, 1e-9, "a triangle");
    // Lines out from the axis with a circle at each end: a flat ring.
    let mut doc = Document::new();
    let sections: Vec<LoftSection> = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0)]
        .iter()
        .map(|&(x, y)| curve(&mut doc, ([0.0; 3], [y, -x, 0.0], [x, y, 0.0]), point(6.0, 0.0), vec![Move::Line { to: point(10.0, 0.0) }]).into())
        .collect();
    let guides: Vec<FeatureId> = [6.0, 10.0].iter().map(|&r| doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::Circle { cx: 0.0.into(), cy: 0.0.into(), r: r.into() })]))).collect();
    doc.with(surface(sections, LoftShape { closed: true, guides, ..Default::default() }));
    close(area(&mut doc), PI * 64.0, 1e-9, "a flat ring");
}

#[test]
fn each_of_several_curves_has_guides_of_its_own() {
    // Two lines side by side in each sketch, and a rail along an end of each: the first bowed, the second straight.
    let mut doc = Document::new();
    let two = |doc: &mut Document, y: f64| {
        let line = |x: f64| Region::new(Shape::OpenPath { start: point(x, 0.0), moves: vec![Move::Line { to: point(x + 10.0, 0.0) }] });
        doc.with(Op::sketch(Placement::new(point3(0.0, y, 0.0), point3(0.0, -1.0, 0.0), point3(1.0, 0.0, 0.0)), vec![line(0.0), line(20.0)]))
    };
    let (a, b) = (two(&mut doc, 0.0), two(&mut doc, 30.0));
    let up = |x: f64| ([x, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    let bent = curve(&mut doc, up(20.0), point(0.0, 0.0), vec![Move::Line { to: point(15.0, 8.0) }, Move::Line { to: point(30.0, 0.0) }]);
    let straight = curve(&mut doc, up(0.0), point(0.0, 0.0), vec![Move::Line { to: point(30.0, 0.0) }]);
    doc.with(surface(vec![a.into(), b.into()], LoftShape { guides: vec![bent, straight], ..Default::default() }));
    let o = ok(&mut doc);
    let mut areas: Vec<f64> = o.bodies.iter().map(|b| mass_properties(&b.body).area).collect();
    areas.sort_by(f64::total_cmp);
    assert_eq!(areas.len(), 2);
    close(areas[0], 300.0, 1e-9, "the flat one");
    close(areas[1], 2.0 * 10.0 * 17.0, 1e-9, "the bent one");
}

#[test]
fn a_thin_loft_goes_to_a_point() {
    // A cone's wall, 1.5 thick across: the hollow is a cone that stops 1.5/8 of the way short.
    let mut doc = Document::new();
    doc.set_parameter("t", 1.5).unwrap();
    let base = doc.with(Op::sketch(Placement::xy(0.0), vec![circle("8")]));
    let cap = |side: ThinSide| Op::Loft {
        sections: vec![base.into()],
        mode: Mode::Add,
        thin: Some(Thin { thickness: Expr::parse("t").unwrap(), side }),
        shape: LoftShape { to: Some(PointRef::At(point3(0.0, 0.0, 20.0))), ..Default::default() },
    };
    let cone = |by: f64| PI * 64.0 * 20.0 / 3.0 * (1.0 + by / 8.0f64).powi(3);
    let mut inside = doc.clone();
    inside.with(cap(ThinSide::Inside));
    close(volume(&mut inside), cone(0.0) - cone(-1.5), 1e-9, "a wall inside");
    round_trip(&mut inside);
    // Both sides have names, which stay when the wall gets thicker.
    let names = |doc: &mut Document| {
        let mut tags: Vec<FaceTag> = ok(doc).body.unwrap().faces.iter().map(|f| f.tag).collect();
        tags.sort();
        tags
    };
    let before = names(&mut inside);
    // The wall's end, and an outside and an inside in two halves each.
    let slots: Vec<u32> = before.iter().map(|t| t.slot).collect();
    assert!(slots.len() == 5 && slots.contains(&build::SLOT_START_CAP) && !slots.contains(&build::SLOT_END_CAP), "{before:?}");
    assert_eq!(slots.iter().filter(|s| **s >= build::SLOT_SEG_BASE + 1_000_000).count(), 2, "{before:?}");
    inside.set_parameter("t", 2.5).unwrap();
    assert_eq!(names(&mut inside), before);
    let mut outside = doc.clone();
    outside.with(cap(ThinSide::Outside));
    close(volume(&mut outside), cone(1.5) - cone(0.0), 1e-9, "a wall outside");
    let mut both = doc.clone();
    both.with(cap(ThinSide::Both));
    close(volume(&mut both), cone(0.75) - cone(-0.75), 1e-9, "a wall both ways");
    // More than one outline, or an open curve, is refused.
    let two = doc.with(Op::sketch(Placement::xy(0.0), vec![circle("8").hole(Shape::Circle { cx: 0.0.into(), cy: 0.0.into(), r: 3.0.into() })]));
    let to = LoftShape { to: Some(PointRef::At(point3(0.0, 0.0, 20.0))), ..Default::default() };
    doc.with(Op::Loft { sections: vec![two.into()], mode: Mode::Add, thin: Some(Thin { thickness: 1.0.into(), side: ThinSide::Inside }), shape: to });
    let why = failure(&mut doc);
    assert!(why.contains("one outline"), "{why}");
}

#[test]
fn a_thin_loft_along_guides_takes_several_outlines() {
    // A square with a square hole, both walled, with a guide of its own up a corner of each: one bowed out, one in.
    let mut doc = Document::new();
    let square = |half: f64| Shape::Rect { x: (-half).into(), y: (-half).into(), w: (2.0 * half).into(), h: (2.0 * half).into() };
    let both = |doc: &mut Document, z: f64| doc.with(Op::sketch(Placement::xy(z), vec![Region::new(square(20.0)).hole(square(8.0))]));
    let (a, b) = (both(&mut doc, 0.0), both(&mut doc, 30.0));
    // On the plane y = `half`, from the corner out by `by` and back.
    let mut guide = |half: f64, by: f64| {
        let plane = Placement::new(point3(0.0, half, 0.0), point3(0.0, -1.0, 0.0), point3(1.0, 0.0, 0.0));
        doc.with(Op::sketch(plane, vec![Region::new(Shape::OpenPath { start: point(half, 0.0), moves: vec![Move::Spline { through: vec![point(half + by, 15.0), point(half, 30.0)] }] })]))
    };
    let (outer, inner) = (guide(20.0, 3.0), guide(8.0, -2.0));
    let thin = Some(Thin { thickness: 1.0.into(), side: ThinSide::Inside });
    let op = |guides: Vec<FeatureId>| Op::Loft { sections: vec![a.into(), b.into()], mode: Mode::Add, thin: thin.clone(), shape: LoftShape { guides, ..Default::default() } };
    // One guide moves every level alike, so each wall keeps its volume. Into the region is out from the hole.
    let want = 30.0 * ((40.0 * 40.0 - 38.0 * 38.0) + (18.0 * 18.0 - 16.0 * 16.0));
    for guides in [vec![outer, inner], vec![inner], vec![outer]] {
        let mut one = doc.clone();
        one.with(op(guides.clone()));
        close(volume(&mut one), want, 1e-9, "two bent ducts");
        let o = ok(&mut one);
        let mesh: Vec<Vec3> = o.bodies.iter().flat_map(|b| tessellate(&b.body, &TessParams { chord: 1e-3, angle: 0.1 }).unwrap().positions).collect();
        let reach = mesh.iter().map(|p| p.x).fold(f64::MIN, f64::max);
        close(reach, if guides.contains(&outer) { 23.0 } else { 20.0 }, 1e-3, "out to its guide");
        // The hole's wall, on its other side, goes in with its own.
        let near = mesh.iter().filter(|p| p.x.abs() < 14.0 && p.y.abs() < 14.0).map(|p| p.x).fold(f64::MAX, f64::min);
        close(near, if guides.contains(&inner) { -11.0 } else { -9.0 }, 2e-3, "the hole's wall");
    }
}
