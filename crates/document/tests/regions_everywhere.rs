//! Sweeps, helixes, fills and sheet metal from some of a sketch's regions, and a sweep along some of a sketch's curves.
//! Volumes are held against closed formulas: a profile's area times how far its centroid goes.

use coreshape::saved::body_bits;
use coreshape::*;
use coreshape_document::*;
use coreshape_sketch::{EntityId, RegionId, Rule, Sketch};
use std::f64::consts::PI;

fn near(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} isn't {b}");
}

fn ok(doc: &mut Document) -> Outcome {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    for b in &o.bodies {
        validate(&b.body).unwrap_or_else(|e| panic!("{e:?}"));
    }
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

/// The failure, which has to say all of these.
fn says(doc: &mut Document, words: &[&str]) {
    let why = failure(doc);
    for w in words {
        assert!(why.contains(w), "\"{w}\" isn't in: {why}");
    }
}

fn volume(o: &Outcome) -> f64 {
    o.bodies.iter().map(|b| mass_properties(&b.body).volume).sum()
}

fn area(o: &Outcome) -> f64 {
    o.bodies.iter().map(|b| mass_properties(&b.body).area).sum()
}

fn names(o: &Outcome) -> Vec<String> {
    o.bodies.iter().flat_map(|b| face_keys(&b.body)).map(|k| k.face.name()).collect()
}

fn rect(s: &mut Sketch, x0: f64, y0: f64, x1: f64, y1: f64) {
    let (a, b, c, d) = (s.line([x0, y0], [x1, y0]), s.line([x1, y0], [x1, y1]), s.line([x1, y1], [x0, y1]), s.line([x0, y1], [x0, y0]));
    for (p, q) in [(a, b), (b, c), (c, d), (d, a)] {
        s.constrain(Rule::Coincident { a: p.end(), b: q.start() });
    }
}

fn circles(list: &[(f64, f64, f64)]) -> Sketch {
    let mut s = Sketch::new();
    for &(x, y, r) in list {
        s.circle([x, y], r);
    }
    s
}

fn on(doc: &mut Document, plane: Placement, sketch: Sketch) -> FeatureId {
    doc.add(Op::ConstrainedSketch { plane, sketch }).unwrap()
}

/// The plane through the Z axis, with sketch (u, v) at world (u, 0, v).
fn upright() -> Placement {
    Placement::new(point3(0.0, 0.0, 0.0), point3(0.0, -1.0, 0.0), point3(1.0, 0.0, 0.0))
}

/// A region by its area, as a test can't know its id otherwise.
fn pick(doc: &Document, sketch: FeatureId, area: f64) -> RegionPick {
    let found = doc.sketch_arrangement(sketch).unwrap();
    let region = found.regions.iter().find(|r| (r.area() - area).abs() < 1e-3).unwrap_or_else(|| panic!("no region of area {area}")).id;
    RegionPick { sketch, region: region.into(), imprint: Imprint::No, with: Vec::new() }
}

fn gone(sketch: FeatureId) -> RegionPick {
    RegionPick { sketch, region: RegionId::parse("r0123456789ab").unwrap().into(), imprint: Imprint::No, with: Vec::new() }
}

fn sweep(sketch: FeatureId, path: SweepPath, regions: Vec<RegionPick>) -> Op {
    Op::Sweep { sketch, path, mode: Mode::NewBody, regions, thin: None }
}

fn up(length: f64) -> SweepPath {
    SweepPath::Steps(vec![SweepStep::Line { length: length.into() }])
}

fn along(sketch: FeatureId, curves: &[EntityId]) -> SweepPath {
    SweepPath::Curves { sketch, curves: curves.to_vec() }
}

fn helix(sketch: FeatureId, regions: Vec<RegionPick>) -> Op {
    Op::Helix { sketch, axis: LineRef::along(point3(0.0, 0.0, 1.0)), pitch: 8.0.into(), turns: 2.0.into(), left_handed: false, mode: Mode::NewBody, regions }
}

fn plate(sketch: FeatureId, regions: Vec<RegionPick>) -> Op {
    Op::SheetMetal { sketch, thickness: 2.0.into(), bend_radius: None, k_factor: None, depth: None, flip: false, minimal_gap: None, corner: Corner::Open, regions }
}

#[test]
fn a_sweep_takes_one_region_of_several() {
    let mut doc = Document::new();
    let s = on(&mut doc, Placement::xy(0.0), circles(&[(0.0, 0.0, 1.0), (10.0, 0.0, 2.0)]));
    let (small, big) = (pick(&doc, s, PI), pick(&doc, s, 4.0 * PI));
    // Up 10, then a quarter turn about a line 30 out along x, so the big one, 10 out, turns at a radius of 20.
    let path = || SweepPath::Steps(vec![SweepStep::Line { length: 10.0.into() }, SweepStep::Arc { radius: 30.0.into(), degrees: 90.0.into(), toward_degrees: 0.0.into() }]);
    let (one, other) = (PI * (10.0 + 30.0 * PI / 2.0), 4.0 * PI * (10.0 + 20.0 * PI / 2.0));
    let f = doc.add(sweep(s, path(), vec![big])).unwrap();
    near(volume(&ok(&mut doc)), other, 1e-6, "the big one");
    doc.edit(f, sweep(s, path(), vec![small])).unwrap();
    near(volume(&ok(&mut doc)), one, 1e-6, "the small one");
    doc.edit(f, sweep(s, path(), Vec::new())).unwrap();
    near(volume(&ok(&mut doc)), one + other, 1e-6, "all of the sketch");
}

#[test]
fn a_sweeps_regions_each_go_from_their_own_sketch() {
    // Steps go from each sketch's plane along its normal, as an extrude does.
    let mut doc = Document::new();
    let s = on(&mut doc, Placement::xy(0.0), circles(&[(0.0, 0.0, 1.0), (10.0, 0.0, 2.0)]));
    let t = on(&mut doc, upright(), circles(&[(0.0, 40.0, 3.0)]));
    let picks = vec![pick(&doc, s, PI), pick(&doc, t, 9.0 * PI)];
    doc.add(sweep(s, up(5.0), picks)).unwrap();
    let o = ok(&mut doc);
    assert_eq!(o.bodies.len(), 2);
    near(volume(&o), 5.0 * PI + 45.0 * PI, 1e-6, "both");
    let there = names(&o);
    assert!(there.iter().any(|n| n.starts_with("f3:side.")) && there.iter().any(|n| n.starts_with("f3:region.1.side.")), "{there:?}");
    let far = o.bodies.iter().map(|b| b.body.aabb()).find(|b| b.min.z > 30.0).unwrap();
    near(far.min.y, -5.0, 1e-9, "along its own normal");
}

#[test]
fn along_curves_each_region_goes_from_the_end_in_its_own_plane() {
    let mut doc = Document::new();
    let mut p = Sketch::new();
    let line = p.line([0.0, 0.0], [0.0, 30.0]);
    let path = on(&mut doc, upright(), p);
    let low = on(&mut doc, Placement::xy(0.0), circles(&[(5.0, 0.0, 1.0)]));
    let high = on(&mut doc, Placement::xy(30.0), circles(&[(-5.0, 0.0, 2.0)]));
    let middle = on(&mut doc, Placement::xy(10.0), circles(&[(-5.0, 0.0, 2.0)]));
    let picks = vec![pick(&doc, low, PI), pick(&doc, high, 4.0 * PI)];
    let f = doc.add(sweep(low, along(path, &[line]), picks)).unwrap();
    near(volume(&ok(&mut doc)), 150.0 * PI, 1e-6, "one from each end");
    // The path has no end in the plane at 10.
    let picks = vec![pick(&doc, low, PI), pick(&doc, middle, 4.0 * PI)];
    doc.edit(f, sweep(low, along(path, &[line]), picks)).unwrap();
    says(&mut doc, &["a region from sketch f4", "10.0000 from the profile's plane"]);
}

#[test]
fn regions_with_holes_keep_them() {
    // A ring of radii 2 and 3, 10 from the axis, beside a disc.
    let mut doc = Document::new();
    let s = on(&mut doc, upright(), circles(&[(10.0, 0.0, 3.0), (10.0, 0.0, 2.0), (30.0, 0.0, 1.0)]));
    let ring = pick(&doc, s, 5.0 * PI);
    let f = doc.add(sweep(s, up(7.0), vec![ring.clone()])).unwrap();
    near(volume(&ok(&mut doc)), 35.0 * PI, 1e-6, "swept");
    doc.edit(f, helix(s, vec![ring.clone()])).unwrap();
    near(volume(&ok(&mut doc)), 5.0 * PI * 2.0 * PI * 10.0 * 2.0, 1e-3, "two turns of a tube");
    doc.edit(f, Op::Fill { sketch: s, regions: vec![ring.clone()] }).unwrap();
    near(area(&ok(&mut doc)), 5.0 * PI, 1e-6, "filled");
    doc.edit(f, plate(s, vec![ring.clone()])).unwrap();
    near(volume(&ok(&mut doc)), 10.0 * PI, 1e-6, "a plate");
    // The hole of the ring is a region of its own, which the whole sketch leaves empty.
    let inside = pick(&doc, s, 4.0 * PI);
    doc.edit(f, sweep(s, up(7.0), vec![inside])).unwrap();
    near(volume(&ok(&mut doc)), 28.0 * PI, 1e-6, "the hole's own region");
}

#[test]
fn a_helix_and_a_fill_take_regions_of_two_sketches() {
    let mut doc = Document::new();
    let s = on(&mut doc, upright(), circles(&[(10.0, 0.0, 1.0), (30.0, 0.0, 1.5)]));
    // Upright too, a quarter turn round the axis.
    let side = Placement::new(point3(0.0, 0.0, 0.0), point3(1.0, 0.0, 0.0), point3(0.0, 1.0, 0.0));
    let t = on(&mut doc, side, circles(&[(20.0, 0.0, 2.0), (50.0, 0.0, 2.5)]));
    let picks = vec![pick(&doc, s, PI), pick(&doc, t, 4.0 * PI)];
    let f = doc.add(helix(s, picks.clone())).unwrap();
    let o = ok(&mut doc);
    assert_eq!(o.bodies.len(), 2);
    near(volume(&o), 4.0 * PI * (PI * 10.0 + 4.0 * PI * 20.0), 1e-3, "two springs");
    assert!(names(&o).iter().any(|n| n.starts_with("f3:region.1.side.")));
    doc.edit(f, Op::Fill { sketch: s, regions: picks }).unwrap();
    let o = ok(&mut doc);
    assert!(o.bodies.len() == 2 && o.bodies.iter().all(|b| b.body.sheet));
    near(area(&o), 5.0 * PI, 1e-6, "a disc on each plane");
    // One that crosses the axis is refused, saying whose it is.
    let u = on(&mut doc, upright(), circles(&[(0.5, 0.0, 1.0)]));
    let on_axis = pick(&doc, u, PI);
    doc.add(helix(s, vec![pick(&doc, s, PI), on_axis])).unwrap();
    says(&mut doc, &[&format!("a region from sketch f{}", u.0), "axis"]);
}

#[test]
fn a_plate_comes_from_one_region_whatever_else_is_drawn() {
    let mut doc = Document::new();
    let mut k = Sketch::new();
    rect(&mut k, 0.0, 0.0, 10.0, 5.0);
    rect(&mut k, 20.0, 0.0, 24.0, 5.0);
    k.line([0.0, 20.0], [10.0, 20.0]);
    let s = on(&mut doc, Placement::xy(0.0), k);
    let f = doc.add(plate(s, Vec::new())).unwrap();
    says(&mut doc, &["2 regions and 1 chains"]);
    let (a, b) = (pick(&doc, s, 50.0), pick(&doc, s, 20.0));
    doc.edit(f, plate(s, vec![a.clone()])).unwrap();
    let o = ok(&mut doc);
    near(volume(&o), 100.0, 1e-9, "10 by 5 by 2");
    // Laid flat it's the same plate, with no bends.
    let flat = doc.flat_pattern(&o, None).unwrap();
    near(mass_properties(&flat.body).volume, 100.0, 1e-9, "laid flat");
    assert!(flat.bends.is_empty());
    doc.edit(f, plate(s, vec![a, b])).unwrap();
    says(&mut doc, &["one region, and 2 are picked"]);
}

#[test]
fn a_thin_sweep_takes_walls_from_the_regions_it_picks() {
    let mut doc = Document::new();
    let mut k = circles(&[(0.0, 0.0, 3.0), (20.0, 0.0, 5.0)]);
    k.line([0.0, 20.0], [10.0, 20.0]);
    let s = on(&mut doc, Placement::xy(0.0), k);
    let t = on(&mut doc, Placement::xy(50.0), circles(&[(0.0, 0.0, 4.0)]));
    let thin = Some(Thin { thickness: 1.0.into(), side: ThinSide::Inside });
    let regions = vec![pick(&doc, s, 9.0 * PI), pick(&doc, t, 16.0 * PI)];
    doc.add(Op::Sweep { sketch: s, path: up(10.0), mode: Mode::NewBody, regions, thin }).unwrap();
    let o = ok(&mut doc);
    near(volume(&o), 10.0 * PI * (9.0 - 4.0 + 16.0 - 9.0), 1e-6, "two tubes, and no strip along the line");
    assert!(names(&o).iter().any(|n| n.starts_with("f3:region.1.")));
}

#[test]
fn a_surface_sweep_takes_the_regions_it_picks() {
    let mut doc = Document::new();
    let s = on(&mut doc, Placement::xy(0.0), circles(&[(0.0, 0.0, 3.0), (20.0, 0.0, 5.0)]));
    let regions = vec![pick(&doc, s, 9.0 * PI)];
    doc.add(Op::Sweep { sketch: s, path: up(10.0), mode: Mode::Surface, regions, thin: None }).unwrap();
    near(area(&ok(&mut doc)), 60.0 * PI, 1e-6, "a tube with no ends");
}

/// Everything about what came out: the bodies to the last bit, their faces' names among it.
fn bits(o: &Outcome) -> String {
    o.bodies.iter().map(|b| format!("{:?} {:?}\n", b.id, body_bits(&b.body))).collect()
}

#[test]
fn left_out_its_the_same_as_ever_and_picking_all_there_is_gives_the_same() {
    let make = |op: fn(FeatureId, Vec<RegionPick>) -> Op, all: bool| {
        let mut doc = Document::new();
        let s = on(&mut doc, upright(), circles(&[(10.0, 0.0, 3.0), (10.0, 0.0, 2.0)]));
        let regions = if all { vec![pick(&doc, s, 5.0 * PI)] } else { Vec::new() };
        doc.add(op(s, regions)).unwrap();
        let text = doc.save_text();
        assert_eq!(text.contains("\"regions\""), all, "{text}");
        let again = Document::load_text(&text).unwrap();
        assert_eq!(again.save_text(), text);
        bits(&ok(&mut doc))
    };
    let kinds: [fn(FeatureId, Vec<RegionPick>) -> Op; 4] = [|s, r| sweep(s, up(7.0), r), helix, |sketch, regions| Op::Fill { sketch, regions }, plate];
    for op in kinds {
        assert!(make(op, false) == make(op, true));
    }
}

#[test]
fn json_takes_regions_and_curves() {
    let read = |text: &str| read_op(&json::parse(text).unwrap(), &[]);
    for (kind, rest) in [
        ("sweep", r#", "path": [{"line": 10}], "mode": "add""#),
        ("sweep", r#", "path": {"sketch": 5, "curves": [7, 3]}, "mode": "add", "twist_degrees": 90"#),
        ("helix", r#", "pitch": 2, "turns": 3"#),
        ("fill", ""),
        ("sheet_metal", r#", "thickness": 2"#),
    ] {
        let op = read(&format!(r#"{{"type": "{kind}", "sketch": 4, "regions": ["r0123456789ab", {{"sketch": 5, "region": "r00000000abcd"}}]{rest}}}"#)).unwrap();
        let text = op_value(&op).to_text();
        assert!(text.contains(r#""sketch":4"#) || text.contains(r#""sketch": 4"#), "{text}");
        assert!(text.contains("[\"r0123456789ab\""), "{text}");
        assert_eq!(read(&text).unwrap(), op);
        assert!(op.references().starts_with(&[FeatureId(4), FeatureId(5)]), "{:?}", op.references());
        // With no sketch it's the first region's, and a plain id needs one.
        let op = read(&format!(r#"{{"type": "{kind}", "regions": [{{"sketch": 6, "region": "r00000000abcd"}}]{rest}}}"#)).unwrap();
        assert!(op.references().contains(&FeatureId(6)) && op_value(&op).to_text().contains("[\"r00000000abcd\"]"), "{op:?}");
        let why = read(&format!(r#"{{"type": "{kind}", "regions": ["r0123456789ab"]{rest}}}"#)).unwrap_err().to_string();
        assert!(why.contains("\"sketch\""), "{why}");
        let plain = read(&format!(r#"{{"type": "{kind}", "sketch": 4{rest}}}"#)).unwrap();
        assert!(!op_value(&plain).to_text().contains("regions"));
        assert!(read(&format!(r#"{{"type": "{kind}"{rest}}}"#)).is_err());
    }
    let op = read(r#"{"type": "sweep", "sketch": 4, "path": {"sketch": 5, "curves": [7, 3]}}"#).unwrap();
    assert!(matches!(&op, Op::Sweep { path: SweepPath::Curves { sketch: FeatureId(5), curves }, .. } if *curves == [EntityId(7), EntityId(3)]));
    for bad in ["[]", "3", "[1.5]", "[\"3\"]", "[0]"] {
        let why = read(&format!(r#"{{"type": "sweep", "sketch": 4, "path": {{"sketch": 5, "curves": {bad}}}}}"#)).unwrap_err().to_string();
        assert!(why.contains("\"curves\" is a list"), "{why}");
    }
}

#[test]
fn a_region_that_has_gone_or_is_picked_twice_is_refused() {
    let kinds: [fn(FeatureId, Vec<RegionPick>) -> Op; 4] = [|s, r| sweep(s, up(7.0), r), helix, |sketch, regions| Op::Fill { sketch, regions }, plate];
    for (i, op) in kinds.into_iter().enumerate() {
        let mut doc = Document::new();
        let s = on(&mut doc, upright(), circles(&[(10.0, 0.0, 3.0)]));
        let there = pick(&doc, s, 9.0 * PI);
        let f = doc.add(op(s, vec![gone(s)])).unwrap();
        says(&mut doc, &["r0123456789ab isn't in sketch f1 any more", &there.region.name()]);
        doc.edit(f, op(s, vec![there.clone(), there])).unwrap();
        says(&mut doc, &[if i == 3 { "2 are picked" } else { "is picked twice" }]);
        // A sketch of shapes has no ids to pick by, and what isn't a sketch has no regions.
        let plain = doc.insert(Op::sketch(upright(), vec![Region::new(Shape::circle(10.0, 0.0, 1.0))]), None, 0).unwrap();
        doc.edit(f, op(s, vec![gone(plain)])).unwrap();
        says(&mut doc, &[&format!("f{} isn't one", plain.0)]);
        let solid = doc.insert(Op::solid(Primitive::Sphere { radius: 1.0.into() }, Placement::xy(0.0), Mode::NewBody), None, 0).unwrap();
        assert!(doc.edit(f, op(s, vec![gone(solid)])).unwrap_err().to_string().contains("not a sketch"));
    }
}

#[test]
fn a_change_to_a_sketch_only_a_region_or_the_path_is_from_builds_it_again() {
    let mut doc = Document::new();
    let s = on(&mut doc, Placement::xy(0.0), circles(&[(0.0, 0.0, 1.0)]));
    let t = on(&mut doc, Placement::xy(0.0), circles(&[(0.0, 0.0, 2.0), (9.0, 0.0, 1.0)]));
    let mut p = Sketch::new();
    let line = p.line([0.0, 0.0], [0.0, 30.0]);
    let path = on(&mut doc, upright(), p);
    let regions = vec![pick(&doc, t, 4.0 * PI)];
    doc.add(sweep(s, along(path, &[line]), regions)).unwrap();
    near(volume(&ok(&mut doc)), 120.0 * PI, 1e-6, "at first");
    doc.edit(t, Op::ConstrainedSketch { plane: Placement::xy(0.0), sketch: circles(&[(0.0, 0.0, 3.0), (9.0, 0.0, 1.0)]) }).unwrap();
    near(volume(&ok(&mut doc)), 270.0 * PI, 1e-6, "a wider circle");
    let mut p = Sketch::new();
    p.line([0.0, 0.0], [0.0, 10.0]);
    doc.edit(path, Op::ConstrainedSketch { plane: upright(), sketch: p }).unwrap();
    near(volume(&ok(&mut doc)), 90.0 * PI, 1e-6, "a shorter path");
    // Neither can go while the sweep uses it.
    assert!(doc.delete(t).is_err() && doc.delete(path).is_err());
    assert!(doc.reorder(t, 3).is_err());
}

/// An upright sketch with a path of a line up 10, a quarter turn of radius 5 toward +x, and a line on 8, and other curves about
/// it. Gives the path's three curves.
fn bent(s: &mut Sketch) -> [EntityId; 3] {
    let on = s.line([13.0, 15.0], [5.0, 15.0]);
    s.line([5.0, 15.0], [5.0, 40.0]);
    let up = s.line([0.0, 0.0], [0.0, 10.0]);
    let turn = s.arc([5.0, 10.0], 5.0, 90.0, 180.0);
    rect(s, 50.0, 0.0, 60.0, 10.0);
    [up, turn, on]
}

#[test]
fn a_path_takes_some_curves_in_any_order() {
    let mut doc = Document::new();
    let mut k = Sketch::new();
    let [a, b, c] = bent(&mut k);
    let path = on(&mut doc, upright(), k);
    let s = on(&mut doc, Placement::xy(0.0), circles(&[(0.0, 0.0, 1.0)]));
    let f = doc.add(sweep(s, along(path, &[a, b, c]), Vec::new())).unwrap();
    let first = ok(&mut doc);
    near(volume(&first), PI * (10.0 + 5.0 * PI / 2.0 + 8.0), 1e-6, "all three");
    for order in [[a, c, b], [b, a, c], [b, c, a], [c, a, b], [c, b, a]] {
        doc.edit(f, sweep(s, along(path, &order), Vec::new())).unwrap();
        assert!(bits(&ok(&mut doc)) == bits(&first), "{order:?}");
    }
    doc.edit(f, sweep(s, along(path, &[b, a]), Vec::new())).unwrap();
    near(volume(&ok(&mut doc)), PI * (10.0 + 5.0 * PI / 2.0), 1e-6, "two of them");
    // All of the sketch isn't one path.
    doc.edit(f, sweep(s, SweepPath::Sketch(path), Vec::new())).unwrap();
    failure(&mut doc);
    // Turned by one of the ways a sweep turns.
    doc.edit(f, sweep(s, along(path, &[a]).turning(SweepHow::TwistDegrees(90.0.into())), Vec::new())).unwrap();
    near(volume(&ok(&mut doc)), 10.0 * PI, 1e-5, "twisted");
}

#[test]
fn construction_curves_can_be_a_path() {
    let mut doc = Document::new();
    let mut k = Sketch::new();
    let line = k.line([0.0, 0.0], [0.0, 10.0]);
    k.set_construction(line, true).unwrap();
    let path = on(&mut doc, upright(), k);
    let s = on(&mut doc, Placement::xy(0.0), circles(&[(0.0, 0.0, 1.0)]));
    doc.add(sweep(s, along(path, &[line]), Vec::new())).unwrap();
    near(volume(&ok(&mut doc)), 10.0 * PI, 1e-6, "along it");
}

#[test]
fn closed_paths_of_curves_make_rings() {
    let mut doc = Document::new();
    let mut k = Sketch::new();
    // A slot 20 between its centres and 10 in radius, whose left side goes up through the origin, a line across it, and a circle.
    let left = k.line([0.0, -10.0], [0.0, 10.0]);
    let top = k.arc([10.0, 10.0], 10.0, 0.0, 180.0);
    let right = k.line([20.0, 10.0], [20.0, -10.0]);
    let bottom = k.arc([10.0, -10.0], 10.0, 180.0, 360.0);
    k.line([0.0, 3.0], [20.0, 3.0]);
    let round = k.circle([-30.0, 0.0], 12.0);
    let path = on(&mut doc, upright(), k);
    let s = on(&mut doc, Placement::xy(0.0), circles(&[(0.0, 0.0, 2.0), (-18.0, 0.0, 1.0)]));
    let (big, small) = (pick(&doc, s, 4.0 * PI), pick(&doc, s, PI));
    let f = doc.add(sweep(s, along(path, &[right, left, bottom, top]), vec![big])).unwrap();
    let o = ok(&mut doc);
    near(volume(&o), 4.0 * PI * (40.0 + 20.0 * PI), 1e-6, "a slot's ring");
    assert!(!names(&o).iter().any(|n| n == "f3:start" || n == "f3:end"), "a ring has no ends");
    doc.edit(f, sweep(s, along(path, &[round]), vec![small])).unwrap();
    near(volume(&ok(&mut doc)), PI * 2.0 * PI * 12.0, 1e-6, "a torus");
}

#[test]
fn one_sketch_can_give_the_path_and_the_sweeps_name() {
    let mut doc = Document::new();
    let mut k = Sketch::new();
    let line = k.line([0.0, 0.0], [0.0, 10.0]);
    rect(&mut k, 5.0, 0.0, 9.0, 3.0);
    let s = on(&mut doc, upright(), k);
    let t = on(&mut doc, Placement::xy(0.0), circles(&[(0.0, 0.0, 1.0), (4.0, 0.0, 2.0)]));
    let (own, other) = (pick(&doc, s, 12.0), pick(&doc, t, PI));
    // Its path, and a region from another sketch, square to it.
    let f = doc.add(sweep(s, along(s, &[line]), vec![other.clone()])).unwrap();
    near(volume(&ok(&mut doc)), 10.0 * PI, 1e-6, "from the other sketch");
    // Its own regions lie along the path, which would sweep nothing.
    for regions in [Vec::new(), vec![own.clone()], vec![other, own]] {
        doc.edit(f, sweep(s, along(s, &[line]), regions)).unwrap();
        says(&mut doc, &["path is drawn in f1", "sweep nothing"]);
    }
}

#[test]
fn curves_that_make_no_path_are_refused_by_name() {
    let mut doc = Document::new();
    let mut k = Sketch::new();
    let up = k.line([0.0, 0.0], [0.0, 10.0]);
    let on_up = k.line([0.0, 10.0], [0.0, 20.0]);
    let aside = k.line([0.0, 10.0], [10.0, 20.0]);
    let apart = k.line([50.0, 0.0], [50.0, 10.0]);
    let round = k.circle([80.0, 0.0], 5.0);
    let dot = k.point(3.0, 3.0);
    let across = k.line([-5.0, 5.0], [5.0, 5.0]);
    let word = k.text("o", [100.0, 0.0], 5.0);
    let path = on(&mut doc, upright(), k);
    let s = on(&mut doc, Placement::xy(0.0), circles(&[(0.0, 0.0, 1.0)]));
    let f = doc.add(sweep(s, along(path, &[up]), Vec::new())).unwrap();
    ok(&mut doc);
    let no = |id: EntityId, rest: &str| format!("curve {}{rest}", id.0);
    let cases: Vec<(Vec<EntityId>, Vec<String>)> = vec![
        (vec![apart, up, on_up], vec![no(apart, " doesn't join up with"), format!("curves {} and {}", up.0, on_up.0), "(0, 0) and (0, 20)".into()]),
        (vec![up, across], vec![no(across, " doesn't join up with")]),
        (vec![aside, up, on_up], vec![format!("curves {}, {} and {} all meet at (0, 10)", up.0, on_up.0, aside.0), "branches".into()]),
        (vec![up, EntityId(99)], vec!["curve 99 isn't in sketch f1".into(), format!("Its curves are: {}, {}, {}, {}, {}, {}", up.0, on_up.0, aside.0, apart.0, round.0, across.0)]),
        (vec![up, dot], vec![format!("{} of sketch f1 is a point", dot.0)]),
        (vec![up, word], vec![format!("{} of sketch f1 is a text", word.0)]),
        (vec![up, round], vec![no(round, " is closed by itself")]),
        (vec![up, on_up, up], vec![no(up, " is picked twice")]),
        (Vec::new(), vec!["takes none of the curves of f1".into()]),
    ];
    for (curves, words) in cases {
        doc.edit(f, sweep(s, along(path, &curves), Vec::new())).unwrap();
        says(&mut doc, &words.iter().map(String::as_str).collect::<Vec<_>>());
    }
    // A sketch of shapes has no ids to name its curves by.
    let plain = doc.insert(Op::sketch(upright(), vec![Region::new(Shape::circle(10.0, 0.0, 1.0))]), None, 0).unwrap();
    doc.edit(f, sweep(s, along(plain, &[up]), Vec::new())).unwrap();
    says(&mut doc, &[&format!("f{} isn't one", plain.0)]);
    let solid = doc.insert(Op::solid(Primitive::Sphere { radius: 1.0.into() }, Placement::xy(0.0), Mode::NewBody), None, 0).unwrap();
    assert!(doc.edit(f, sweep(s, along(solid, &[up]), Vec::new())).unwrap_err().to_string().contains("not a sketch"));
}

#[test]
fn a_path_of_curves_that_crosses_itself_is_refused() {
    let mut doc = Document::new();
    let mut k = Sketch::new();
    let a = k.line([0.0, 0.0], [0.0, 30.0]);
    let b = k.line([0.0, 30.0], [20.0, 30.0]);
    let c = k.line([20.0, 30.0], [-20.0, 10.0]);
    // A bow tie, closed.
    let bow = [k.line([50.0, 0.0], [70.0, 20.0]), k.line([70.0, 20.0], [70.0, 0.0]), k.line([70.0, 0.0], [50.0, 21.0]), k.line([50.0, 21.0], [50.0, 0.0])];
    let path = on(&mut doc, upright(), k);
    let s = on(&mut doc, Placement::xy(0.0), circles(&[(0.0, 0.0, 1.0)]));
    let f = doc.add(sweep(s, along(path, &[a, b, c]), Vec::new())).unwrap();
    says(&mut doc, &["the sweep's path", "crosses itself"]);
    doc.edit(f, sweep(s, along(path, &bow), Vec::new())).unwrap();
    says(&mut doc, &["the sweep's path", "don't make a plain loop"]);
}
