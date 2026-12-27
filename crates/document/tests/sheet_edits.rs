//! Extending, trimming by each other, joining, offsetting, blending and deleting parts of sheets, as features: what they make,
//! that they follow parameters, keep names, and go to JSON and back.

use coreshape::*;
use coreshape_document::*;
use std::f64::consts::PI;

fn ok(doc: &mut Document) -> Outcome {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    o
}

fn fails(doc: &mut Document) -> String {
    let o = doc.rebuild(None);
    let i = o.failed.unwrap_or_else(|| panic!("this should have failed: {:?}", o.steps));
    match &o.steps[i].state {
        StepState::Failed(why) => why.clone(),
        other => panic!("{other:?}"),
    }
}

fn near(a: f64, b: f64, what: &str) {
    assert!((a - b).abs() < 1e-6 * b.abs().max(1.0), "{what}: {a} isn't {b}");
}

fn area(o: &Outcome, f: FeatureId) -> f64 {
    let b = o.bodies.iter().find(|b| b.id == id(f)).unwrap_or_else(|| panic!("no body of f{}", f.0));
    mass_properties(&b.body).area
}

fn id(f: FeatureId) -> BodyId {
    BodyId { feature: f, index: 0 }
}

/// A flat sheet 10 by 6 on a level, as wide as the parameter `w` says if there's one.
fn plate(doc: &mut Document, z: f64, width: impl Into<Expr>) -> FeatureId {
    let s = doc.with(Op::sketch(Placement::xy(z), vec![Region::new(Shape::rect(0.0, 0.0, width, 6.0))]));
    doc.with(Op::Fill { sketch: s, regions: Vec::new() })
}

/// An open L, 10 along x and then 7 up y, 5 high.
fn ell(doc: &mut Document) -> FeatureId {
    let path = Shape::OpenPath { start: point(0.0, 0.0), moves: vec![Move::Line { to: point(10.0, 0.0) }, Move::Line { to: point(10.0, 7.0) }] };
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(path)]));
    doc.with(Op::extrude(s, 0.0, 5.0, Mode::Surface))
}

/// A wall standing across a plate at `x`, from `y0` to `y1`, from z = -3 up to 5.
fn wall(doc: &mut Document, x: f64, y0: f64, y1: f64) -> FeatureId {
    let path = Shape::OpenPath { start: point(x, y0), moves: vec![Move::Line { to: point(x, y1) }] };
    let s = doc.with(Op::sketch(Placement::xy(-3.0), vec![Region::new(path)]));
    doc.with(Op::extrude(s, 0.0, 8.0, Mode::Surface))
}

fn right_side() -> EdgeSelect {
    EdgeSelect::Near { point: point3("w", 3.0, 0.0), tolerance: 1e-3.into() }
}

/// The same document through JSON gives the same thing.
fn round_trip(doc: &mut Document) {
    let text = doc.to_json();
    let mut back = Document::from_json(&text).unwrap();
    assert_eq!(back.to_json(), text);
    let (a, b) = (ok(doc), ok(&mut back));
    assert_eq!(a.bodies.len(), b.bodies.len());
    for (x, y) in a.bodies.iter().zip(&b.bodies) {
        assert_eq!(x.id, y.id);
        near(mass_properties(&x.body).area, mass_properties(&y.body).area, "after a trip through JSON");
    }
}

#[test]
fn extending_follows_its_parameters() {
    let mut doc = Document::new();
    doc.set_parameter("w", 10.0).unwrap();
    doc.set_parameter("d", 2.5).unwrap();
    let p = plate(&mut doc, 0.0, "w");
    let e = doc.with(Op::ExtendSheet { edges: right_side(), end: SheetEnd::Distance("d".into()) });
    near(area(&ok(&mut doc), p), 75.0, "out");
    doc.set_parameter("d", -4.0).unwrap();
    near(area(&ok(&mut doc), p), 36.0, "in");
    doc.set_parameter("w", 20.0).unwrap();
    let o = ok(&mut doc);
    near(area(&o, p), 96.0, "wider");
    assert_eq!(find_faces(&o.bodies[0].body, &FaceKey::plain(p.end_cap())).len(), 1, "its name stays");
    round_trip(&mut doc);
    // All round, by picking its face.
    doc.edit(e, Op::ExtendSheet { edges: EdgeSelect::OnFace(p.end_cap()), end: SheetEnd::Distance(1.0.into()) }).unwrap();
    near(area(&ok(&mut doc), p), 22.0 * 8.0, "all round");
    // Edges that aren't there, and a solid's.
    doc.edit(e, Op::ExtendSheet { edges: EdgeSelect::Near { point: point3(99.0, 0.0, 0.0), tolerance: 1.0.into() }, end: SheetEnd::Distance(1.0.into()) }).unwrap();
    assert!(!fails(&mut doc).is_empty());
}

#[test]
fn extending_up_to_a_face_a_plane_and_a_part() {
    let mut doc = Document::new();
    doc.set_parameter("w", 10.0).unwrap();
    doc.set_parameter("x", 15.0).unwrap();
    let p = plate(&mut doc, 0.0, "w");
    let block = doc.with(Op::solid(Primitive::Box { dx: 4.0.into(), dy: 20.0.into(), dz: 10.0.into() }, Placement::at(point3("x", -5.0, -5.0)), Mode::NewBody));
    let e = doc.with(Op::ExtendSheet { edges: right_side(), end: SheetEnd::UpToPart(id(block)) });
    near(area(&ok(&mut doc), p), 90.0, "to the block");
    doc.set_parameter("x", 13.0).unwrap();
    near(area(&ok(&mut doc), p), 78.0, "as it moves");
    round_trip(&mut doc);
    // Its far side, by a face's surface.
    let o = ok(&mut doc);
    let solid = o.bodies.iter().find(|b| b.id == id(block)).unwrap().body.clone();
    let far = (0..solid.faces.len()).find(|f| solid.faces[*f].outward_normal(Vec3::ZERO).x > 0.9).unwrap();
    let key = face_keys(&solid)[far].clone();
    doc.edit(e, Op::ExtendSheet { edges: right_side(), end: SheetEnd::UpToFace(key) }).unwrap();
    near(area(&ok(&mut doc), p), 17.0 * 6.0, "to the far side");
    round_trip(&mut doc);
    doc.edit(e, Op::ExtendSheet { edges: right_side(), end: SheetEnd::UpToPlane(PlaneRef::through(point3(12.0, 0.0, 0.0), point3(1.0, 0.5, 0.0))) }).unwrap();
    near(area(&ok(&mut doc), p), 6.0 * (12.0 - 1.5), "to a slanted plane");
    round_trip(&mut doc);
    // A part that the edge would go past.
    doc.edit(e, Op::ExtendSheet { edges: EdgeSelect::Near { point: point3(0.0, 3.0, 0.0), tolerance: 1e-3.into() }, end: SheetEnd::UpToPart(id(block)) }).unwrap();
    assert!(!fails(&mut doc).is_empty());
}

#[test]
fn trimmed_by_a_sheet_that_reaches_across_and_one_that_doesnt() {
    let mut doc = Document::new();
    let p = plate(&mut doc, 0.0, 10.0);
    let across = wall(&mut doc, 4.0, -1.0, 7.0);
    let t = doc.with(Op::Trim { tool: TrimTool::Body(id(across)), keep: TrimKeep::Outside });
    doc.set_scope(t, vec![id(p)]).unwrap();
    let a = area(&ok(&mut doc), p);
    doc.edit(t, Op::Trim { tool: TrimTool::Body(id(across)), keep: TrimKeep::Inside }).unwrap();
    let b = area(&ok(&mut doc), p);
    near(a + b, 60.0, "both");
    near(a.min(b), 24.0, "one");
    let mut doc = Document::new();
    let p = plate(&mut doc, 0.0, 10.0);
    let short = wall(&mut doc, 4.0, 1.0, 3.0);
    let t = doc.with(Op::Trim { tool: TrimTool::Body(id(short)), keep: TrimKeep::Both });
    doc.set_scope(t, vec![id(p)]).unwrap();
    assert!(fails(&mut doc).contains("partway"));
    doc.edit(t, Op::Trim { tool: TrimTool::ExtendedBody(id(short)), keep: TrimKeep::Both }).unwrap();
    let o = ok(&mut doc);
    assert_eq!(o.bodies.len(), 3);
    near(area(&o, short), 16.0, "the tool is as it was");
    let mut parts: Vec<f64> = o.bodies.iter().filter(|b| b.id != id(short)).map(|b| mass_properties(&b.body).area).collect();
    parts.sort_by(f64::total_cmp);
    near(parts[0], 24.0, "small");
    near(parts[1], 36.0, "big");
    round_trip(&mut doc);
}

#[test]
fn two_sheets_trimmed_by_each_other() {
    let mut doc = Document::new();
    let p = plate(&mut doc, 0.0, 10.0);
    let w = wall(&mut doc, 4.0, 0.0, 6.0);
    let mut got = Vec::new();
    let t = doc.with(Op::MutualTrim { tool: id(w), keep: TrimKeep::Outside, keep_tool: TrimKeep::Outside });
    doc.set_scope(t, vec![id(p)]).unwrap();
    for keep in [TrimKeep::Outside, TrimKeep::Inside] {
        for keep_tool in [TrimKeep::Outside, TrimKeep::Inside] {
            doc.edit(t, Op::MutualTrim { tool: id(w), keep, keep_tool }).unwrap();
            let o = ok(&mut doc);
            assert_eq!((o.bodies.len(), o.bodies[0].body.faces.len()), (1, 2));
            got.push(area(&o, p));
        }
    }
    // 24 or 36 of the plate, with 18 or 30 of the wall.
    got.sort_by(f64::total_cmp);
    for (a, b) in got.iter().zip([42.0, 54.0, 54.0, 66.0]) {
        near(*a, b, "each part with each");
    }
    round_trip(&mut doc);
    doc.edit(t, Op::MutualTrim { tool: id(w), keep: TrimKeep::Both, keep_tool: TrimKeep::Outside }).unwrap();
    assert!(fails(&mut doc).contains("one side of each"));
}

#[test]
fn booleans_with_sheets() {
    let mut doc = Document::new();
    let a = plate(&mut doc, 0.0, 10.0);
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(7.0, 2.0, 8.0, 9.0))]));
    let b = doc.with(Op::Fill { sketch: s, regions: Vec::new() });
    let op = |operation, keep_tools| Op::BooleanBodies { operation, tools: vec![id(b)], keep_tools };
    let f = doc.with(op(BodyBoolean::Union, false));
    doc.set_scope(f, vec![id(a)]).unwrap();
    for (operation, want) in [(BodyBoolean::Union, 120.0), (BodyBoolean::Intersect, 12.0), (BodyBoolean::Subtract, 48.0)] {
        doc.edit(f, op(operation, false)).unwrap();
        let o = ok(&mut doc);
        assert_eq!(o.bodies.len(), 1);
        near(area(&o, a), want, "with a sheet");
    }
    // With a solid: what's inside it, and what's outside.
    let mut doc = Document::new();
    let a = plate(&mut doc, 0.0, 10.0);
    let post = doc.with(Op::solid(Primitive::Cylinder { radius: 2.0.into(), height: 10.0.into() }, Placement::at(point3(5.0, 3.0, -5.0)), Mode::NewBody));
    let f = doc.with(Op::BooleanBodies { operation: BodyBoolean::Intersect, tools: vec![id(post)], keep_tools: false });
    doc.set_scope(f, vec![id(a)]).unwrap();
    near(area(&ok(&mut doc), a), 4.0 * PI, "inside");
    doc.edit(f, Op::BooleanBodies { operation: BodyBoolean::Subtract, tools: vec![id(post)], keep_tools: true }).unwrap();
    let o = ok(&mut doc);
    near(area(&o, a), 60.0 - 4.0 * PI, "outside");
    assert_eq!(o.bodies.len(), 2);
}

#[test]
fn offset_fillet_chamfer_draft_delete_and_thicken() {
    let mut doc = Document::new();
    let l = ell(&mut doc);
    let r = doc.with(Op::fillet(EdgeSelect::OnFace(l.side(0)), 1.5));
    let o = ok(&mut doc);
    near(area(&o, l), (14.0 + 0.75 * PI) * 5.0, "fillet");
    // Its name and the panels'.
    let body = &o.bodies[0].body;
    assert_eq!(body.faces.iter().filter(|f| f.tag.feature == r.0).count(), 1);
    assert_eq!(find_faces(body, &FaceKey::plain(l.side(0))).len(), 1);
    let blend = face_keys(body)[body.faces.iter().position(|f| f.tag.feature == r.0).unwrap()].clone();
    let gone = doc.with(Op::DeleteFace { faces: vec![blend.clone()] });
    near(area(&ok(&mut doc), l), 85.0, "healed");
    round_trip(&mut doc);
    doc.edit(gone, Op::RemoveFaces { faces: vec![blend] }).unwrap();
    let o = ok(&mut doc);
    near(o.bodies.iter().map(|b| mass_properties(&b.body).area).sum(), 70.0, "left open");
    assert_eq!(o.bodies.len(), 2);
    round_trip(&mut doc);
    doc.delete(gone).unwrap();
    doc.edit(r, Op::chamfer(EdgeSelect::OnFace(l.side(0)), 2.0)).unwrap();
    near(area(&ok(&mut doc), l), (13.0 + 8f64.sqrt()) * 5.0, "chamfer");
    doc.edit(r, Op::Offset { distance: 1.0.into() }).unwrap();
    // With no list, an offset is still for solids.
    assert!(!fails(&mut doc).is_empty());
    doc.set_scope(r, vec![id(l)]).unwrap();
    let out = area(&ok(&mut doc), l);
    assert!((out - 75.0).abs() < 1e-6 || (out - 95.0).abs() < 1e-6, "{out}");
    doc.set_scope(r, vec![]).unwrap();
    doc.edit(r, Op::Thicken { faces: vec![FaceKey::plain(l.side(0)), FaceKey::plain(l.side(1))], thickness: 1.0.into(), mode: Mode::NewBody }).unwrap();
    let o = ok(&mut doc);
    let v = o.bodies.iter().find(|b| !b.body.sheet).map(|b| mass_properties(&b.body).volume).unwrap();
    assert!((v - 80.0).abs() < 1e-6 || (v - 90.0).abs() < 1e-6, "{v}");
    let up = PlaneRef::through(point3(0.0, 0.0, 0.0), point3(0.0, 0.0, 1.0));
    doc.edit(r, Op::Draft { faces: vec![l.side(0), l.side(1)], neutral: up, degrees: 5.0.into() }).unwrap();
    let a = area(&ok(&mut doc), l);
    let (lean, slant) = (5.0 * 5f64.to_radians().tan(), 5.0 / 5f64.to_radians().cos());
    assert!((a - (17.0 - lean) * slant).abs() < 1e-5 || (a - (17.0 + lean) * slant).abs() < 1e-5, "{a}");
}

#[test]
fn a_solid_with_a_face_taken_off_is_a_sheet() {
    let mut doc = Document::new();
    let block = doc.with(Op::solid(Primitive::Box { dx: 10.0.into(), dy: 8.0.into(), dz: 6.0.into() }, Placement::xy(0.0), Mode::Add));
    doc.with(Op::RemoveFaces { faces: vec![FaceKey::plain(block.end_cap())] });
    let o = ok(&mut doc);
    assert!(o.bodies[0].body.sheet);
    near(area(&o, block), 80.0 + 36.0 * 6.0, "a tray");
}

#[test]
fn picks_on_a_solid_leave_sheets_alone() {
    let mut doc = Document::new();
    let block = doc.with(Op::solid(Primitive::Box { dx: 10.0.into(), dy: 10.0.into(), dz: 10.0.into() }, Placement::xy(20.0), Mode::Add));
    let l = ell(&mut doc);
    // Every upright edge of both: the block's go, and the sheet's fold stays.
    doc.with(Op::fillet(EdgeSelect::Parallel(point3(0.0, 0.0, 1.0)), 1.0));
    let o = ok(&mut doc);
    near(area(&o, l), 85.0, "the sheet");
    let solid = o.bodies.iter().find(|b| b.id == id(block)).unwrap();
    near(mass_properties(&solid.body).volume, 1000.0 - (4.0 - PI) * 10.0, "the block");
}

#[test]
fn json_that_makes_no_sense_is_refused() {
    let read = |text: &str| read_op(&json::parse(text).unwrap(), &[]).map(|_| ()).map_err(|e| e.to_string());
    let edges = r#""edges": "all""#;
    read(&format!(r#"{{"type": "extend", {edges}, "distance": 2}}"#)).unwrap();
    read(&format!(r#"{{"type": "extend", {edges}, "up_to_face": "front"}}"#)).unwrap();
    for bad in [
        format!(r#"{{"type": "extend", {edges}}}"#),
        format!(r#"{{"type": "extend", {edges}, "distance": 2, "up_to_part": "f1"}}"#),
        r#"{"type": "extend", "distance": 2}"#.into(),
        r#"{"type": "mutual_trim"}"#.into(),
        r#"{"type": "mutual_trim", "tool": "f1", "keep": "some"}"#.into(),
        r#"{"type": "trim", "sketch": 1, "extend": true}"#.into(),
        r#"{"type": "trim", "tool": "f1", "extend": "yes"}"#.into(),
        r#"{"type": "delete_face", "faces": ["f1:end"], "leave_open": 1}"#.into(),
    ] {
        assert!(read(&bad).is_err(), "{bad}");
    }
    // What was written before these existed still reads as it did.
    let old = r#"{"type": "delete_face", "faces": ["f1:end"]}"#;
    assert!(matches!(read_op(&json::parse(old).unwrap(), &[]).unwrap(), Op::DeleteFace { .. }));
    let old = r#"{"type": "trim", "tool": "f1", "keep": "inside"}"#;
    assert!(matches!(read_op(&json::parse(old).unwrap(), &[]).unwrap(), Op::Trim { tool: TrimTool::Body(_), keep: TrimKeep::Inside }));
}

#[test]
fn extending_up_to_a_plane_or_face_it_never_comes_to_is_refused() {
    // A wall in the xz plane, 40 long and 20 high, and its top edge. It used to stop where the block that stood for the
    // plane ended, 190 further up.
    let json = |end: &str| {
        format!(
            r#"{{"format":"coreshape-document","version":1,"units":"mm","next_id":4,"parameters":[],"features":[
            {{"id":1,"name":"Line","type":"sketch","regions":[{{"outer":{{"type":"open_path","start":[0,0],"moves":[{{"line_to":[40,0]}}]}}}}]}},
            {{"id":2,"name":"Wall","type":"extrude","sketch":1,"length":20,"mode":"surface"}},
            {{"id":3,"name":"Extend","type":"extend","edges":{{"near":[20,0,20]}},{end}}}]}}"#
        )
    };
    for plane in ["top", "right", "front"] {
        let mut doc = Document::load_text(&json(&format!(r#""up_to_face":"{plane}""#))).unwrap();
        let why = fails(&mut doc);
        assert!(!why.is_empty() && !why.contains("internal"), "{plane}: {why}");
    }
    // Planes it's moving away from, beside it, and slanting towards it but behind it, facing both ways.
    for n in [1.0, -1.0] {
        for (o, z) in [((0.0, 0.0, -5.0), (0.0, 0.0, 1.0)), ((60.0, 0.0, 0.0), (1.0, 0.0, 0.0)), ((-3.0, 0.0, 0.0), (1.0, 0.0, 0.0)), ((0.0, 0.0, -30.0), (0.3, 0.0, 1.0)), ((0.0, 9.0, 0.0), (0.0, 1.0, 0.0))] {
            let mut doc = Document::load_text(&json(r#""distance":1"#)).unwrap();
            let edges = EdgeSelect::Near { point: point3(20.0, 0.0, 20.0), tolerance: 1e-3.into() };
            let to = PlaneRef::through(point3(o.0, o.1, o.2), point3(n * z.0, n * z.1, n * z.2));
            doc.edit(FeatureId(3), Op::ExtendSheet { edges, end: SheetEnd::UpToPlane(to) }).unwrap();
            assert!(!fails(&mut doc).is_empty(), "{o:?} {z:?}");
        }
        // Ones it does come to, square and slanted: 40 by 50, and by 20 to 32 more on the slant.
        for (o, z, want) in [((0.0, 0.0, 50.0), (0.0, 0.0, 1.0), 2000.0), ((0.0, 0.0, 40.0), (0.3, 0.0, 1.0), 40.0 * 34.0), ((0.0, 0.0, 900.0), (0.0, 0.0, 1.0), 36000.0)] {
            let mut doc = Document::load_text(&json(r#""distance":1"#)).unwrap();
            let edges = EdgeSelect::Near { point: point3(20.0, 0.0, 20.0), tolerance: 1e-3.into() };
            let to = PlaneRef::through(point3(o.0, o.1, o.2), point3(n * z.0, n * z.1, n * z.2));
            doc.edit(FeatureId(3), Op::ExtendSheet { edges, end: SheetEnd::UpToPlane(to) }).unwrap();
            near(area(&ok(&mut doc), FeatureId(2)), want, "comes to it");
        }
    }
}

#[test]
fn a_sheet_inside_a_tube_never_comes_to_its_wall_going_along_it() {
    // A strip along the inside of a cylinder's surface, extended along its axis, and across to the wall.
    let mut doc = Document::new();
    let post = doc.with(Op::solid(Primitive::Cylinder { radius: 20.0.into(), height: 30.0.into() }, Placement::at(point3(5.0, 3.0, -15.0)), Mode::NewBody));
    let o = ok(&mut doc);
    let solid = o.bodies.iter().find(|b| b.id == id(post)).unwrap().body.clone();
    let round = (0..solid.faces.len()).find(|f| matches!(solid.faces[*f].surface, coreshape::Surface::Cylinder { .. })).unwrap();
    let key = face_keys(&solid)[round].clone();
    // Standing up: its top goes along the axis.
    let s = wall(&mut doc, 4.0, 1.0, 5.0);
    let up = doc.with(Op::ExtendSheet { edges: EdgeSelect::Near { point: point3(4.0, 3.0, 5.0), tolerance: 1e-3.into() }, end: SheetEnd::UpToFace(key.clone()) });
    doc.set_scope(up, vec![id(s)]).unwrap();
    assert!(fails(&mut doc).contains("doesn't come to"));
    // Its side goes across, to y = 3 + root(20^2 - 1).
    doc.edit(up, Op::ExtendSheet { edges: EdgeSelect::Near { point: point3(4.0, 5.0, 1.0), tolerance: 1e-3.into() }, end: SheetEnd::UpToFace(key) }).unwrap();
    near(area(&ok(&mut doc), s), 8.0 * (2.0 + 399f64.sqrt()), "across");
}
