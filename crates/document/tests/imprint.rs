//! Regions a sketch's curves make with the edges of the face it's on, as Onshape's imprinting has them. Areas and volumes are
//! held against closed formulas.

use coreshape::saved::body_bits;
use coreshape::*;
use coreshape_document::*;
use coreshape_sketch::{Arrangement, EntityId, RegionId, Rule, Seg, Sketch, WhyIgnored, ORIGIN};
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

fn says(doc: &mut Document, words: &[&str]) {
    let o = doc.rebuild(None);
    let i = o.failed.unwrap_or_else(|| panic!("it should have failed: {:?}", o.steps));
    let StepState::Failed(why) = &o.steps[i].state else { panic!() };
    for w in words {
        assert!(why.contains(w), "\"{w}\" isn't in: {why}");
    }
}

fn volume(o: &Outcome, body: usize) -> f64 {
    mass_properties(&o.bodies[body].body).volume
}

/// A plate `w` by 30 by 5 with a round hole of radius 5 at (20, 15): `f1` is its sketch and `f2` the plate.
fn plate(hole: bool) -> Document {
    let mut doc = Document::new();
    doc.set_parameter("w", 40.0).unwrap();
    let mut region = Region::new(Shape::Rect { x: 0.0.into(), y: 0.0.into(), w: "w".into(), h: 30.0.into() });
    if hole {
        region = region.hole(Shape::circle(20.0, 15.0, 5.0));
    }
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![region]));
    doc.with(Op::extrude(s, 0.0, 5.0, Mode::Add));
    doc
}

fn top() -> Placement {
    Placement::xy(5.0).following(FaceKey::parse("f2:end").unwrap())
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

/// The regions with the face's edges, checked: those on the face add up to `face`.
fn cells(doc: &mut Document, sketch: FeatureId, face: f64) -> Arrangement {
    let found = doc.sketch_arrangement_on_face(sketch).unwrap();
    near(found.regions.iter().filter(|r| !r.off_face).map(|r| r.area()).sum(), face, 1e-4, "all there is on the face");
    let mut ids: Vec<RegionId> = found.regions.iter().map(|r| r.id).collect();
    ids.sort();
    ids.dedup();
    assert_eq!(ids.len(), found.regions.len(), "each has its own id");
    found
}

fn at(found: &Arrangement, p: [f64; 2]) -> &coreshape_sketch::Region {
    let hits: Vec<_> = found.regions.iter().filter(|r| r.contains(p)).collect();
    assert_eq!(hits.len(), 1, "regions at {p:?}");
    hits[0]
}

fn pick(found: &Arrangement, sketch: FeatureId, p: [f64; 2]) -> RegionPick {
    RegionPick { sketch, region: at(found, p).id.into(), imprint: Imprint::AtSketch, with: Vec::new() }
}

fn extrude(regions: Vec<RegionPick>, length: f64) -> Op {
    Op::Extrude { sketch: regions.first().map(|r| r.sketch), start: 0.0.into(), length: length.into(), mode: Mode::NewBody, regions, faces: Vec::new(), end: ExtrudeEnd::Blind, opposite: false, thin: None }
}

fn edge_pieces(segs: &[Seg]) -> usize {
    segs.iter().filter(|s| s.entity.face_edge().is_some()).count()
}

fn names(o: &Outcome, body: usize) -> Vec<String> {
    let mut all: Vec<String> = face_keys(&o.bodies[body].body).iter().map(FaceKey::text).collect();
    all.sort();
    all
}

#[test]
fn lines_from_edge_to_edge_cut_a_face_into_regions() {
    let mut doc = plate(true);
    // Three lines: two from edge to edge clear of the hole, and one from the hole to the right side.
    let s = drawn(&mut doc, top(), lines(&[[10.0, 0.0, 5.0, 30.0], [0.0, 10.0, 40.0, 0.0], [25.0, 15.0, 40.0, 15.0]]));
    assert!(doc.sketch_arrangement(s).unwrap().regions.is_empty(), "alone they close nothing");
    let found = cells(&mut doc, s, 1200.0 - 25.0 * PI);
    // Left and right of the first line, above and below the second. The third only slits the piece the hole's in. And the hole.
    assert_eq!(found.regions.len(), 5);
    assert!(found.regions.iter().all(|r| r.imprint));
    let hole = at(&found, [20.0, 15.0]);
    assert!(hole.face_only && hole.off_face);
    near(hole.area(), 25.0 * PI, 1e-9, "the hole");
    assert!(found.ignored.iter().any(|i| i.entity == EntityId(3)), "the slit bounds nothing: {:?}", found.ignored);
    // The lines meet where 10 - y/6 = x and 10 - x/4 = y.
    let (x, y) = (10.0 * (5.0 / 6.0) / (23.0 / 24.0), 10.0 - 10.0 * (5.0 / 6.0) / (23.0 / 24.0) / 4.0);
    let shoelace = |p: &[[f64; 2]]| (0..p.len()).map(|i| p[i][0] * p[(i + 1) % p.len()][1] - p[(i + 1) % p.len()][0] * p[i][1]).sum::<f64>() / 2.0;
    let left = shoelace(&[[0.0, 0.0], [10.0, 0.0], [x, y], [0.0, 10.0]]);
    near(at(&found, [1.0, 1.0]).area(), left, 1e-9, "the corner");
    let r = pick(&found, s, [1.0, 1.0]);
    doc.with(extrude(vec![r], 3.0));
    let o = ok(&mut doc);
    near(volume(&o, 1), 3.0 * left, 1e-8, "extruded");
    // The rest of what the first line leaves on its left.
    near(at(&found, [1.0, 29.0]).area(), 225.0 - left, 1e-9, "above it");
}

#[test]
fn ids_names_and_builds_follow_the_part() {
    let mut doc = plate(true);
    let mut s = Sketch::new();
    let l = s.line([30.0, 0.0], [30.0, 30.0]);
    s.constrain(Rule::Vertical { a: l.whole(), b: None });
    s.constrain(Rule::Distance { a: l.whole(), b: Some(ORIGIN.whole()), value: 30.0.into() });
    let s = drawn(&mut doc, top(), s);
    let found = cells(&mut doc, s, 1200.0 - 25.0 * PI);
    let right = pick(&found, s, [35.0, 5.0]);
    let e = doc.with(extrude(vec![right], 2.0));
    let o = ok(&mut doc);
    near(volume(&o, 1), 10.0 * 30.0 * 2.0, 1e-9, "beside the line");
    let list = names(&o, 1);
    let n = e.0;
    let mut want = vec![
        format!("f{n}:start"),
        format!("f{n}:end"),
        format!("f{n}:side.1"),
        format!("f{n}:edge_wall.0[f2:end|f2:side.0]"),
        format!("f{n}:edge_wall.0[f2:end|f2:side.1]"),
        format!("f{n}:edge_wall.0[f2:end|f2:side.2]"),
    ];
    want.sort();
    assert_eq!(list, want);
    for name in &list {
        assert_eq!(FaceKey::parse(name).unwrap().text(), *name);
        assert_eq!(find_faces(&o.bodies[1].body, &FaceKey::parse(name).unwrap()).len(), 1);
    }
    // The part changes and nothing about the sketch does: the feature is built again, from the same region.
    doc.set_parameter("w", 50.0).unwrap();
    let o = ok(&mut doc);
    near(volume(&o, 1), 20.0 * 30.0 * 2.0, 1e-9, "with a wider plate");
    assert_eq!(names(&o, 1), list);
    // As from nothing, by way of a file.
    let text = doc.save_text();
    assert!(text.contains("\"imprint\": true"), "{text}");
    let mut again = Document::load_text(&text).unwrap();
    assert_eq!(again.save_text(), text);
    let p = ok(&mut again);
    assert!(o.bodies.iter().zip(&p.bodies).all(|(a, b)| body_bits(&a.body) == body_bits(&b.body)));
    // Something else on the plate, a pattern of it and a round-off away from the line leave the id alone.
    let boss = doc.insert(Op::solid(Primitive::Cylinder { radius: 1.0.into(), height: 9.0.into() }, Placement::at(point3(5.0, 5.0, 0.0)), Mode::Add), None, 2).unwrap();
    let line = LineRef::Given { point: point3(0.0, 0.0, 0.0), direction: point3(0.0, 1.0, 0.0) };
    doc.insert(Op::Pattern { of: vec![boss], along: PatternPath::Linear { direction: line, count: 2.0.into(), spacing: 10.0.into() } }, None, 3).unwrap();
    doc.insert(Op::fillet(EdgeSelect::Between(FeatureId(2).side(3), FeatureId(2).side(0)), 2.0), None, 4).unwrap();
    let o = ok(&mut doc);
    near(volume(&o, 1), 20.0 * 30.0 * 2.0, 1e-9, "with more on the plate");
    // The line past the plate's side: its region has gone, and that's said, with what there is.
    doc.set_parameter("w", 28.0).unwrap();
    says(&mut doc, &["isn't in sketch", "any more", "With the edges of its face it has: r"]);
}

#[test]
fn a_face_cut_by_a_turned_groove_is_taken_as_it_stands() {
    let mut doc = plate(false);
    // A round groove about (20, 15), 8 to 10 out and 2 deep.
    let profile = Region::new(Shape::rect(8.0, 3.0, 2.0, 4.0));
    let g = doc.with(Op::sketch(Placement::new(point3(20.0, 15.0, 0.0), point3(0.0, -1.0, 0.0), point3(1.0, 0.0, 0.0)), vec![profile]));
    let axis = Some(RevolveAxis::in_sketch(point(0.0, 0.0), point(0.0, 1.0)));
    doc.with(Op::Revolve { sketch: g, degrees: 360.0.into(), mode: Mode::Remove, axis, regions: Vec::new(), thin: None });
    let s = drawn(&mut doc, top(), lines(&[[0.0, 15.0, 40.0, 15.0]]));
    let found = cells(&mut doc, s, 1200.0 - 36.0 * PI);
    // The disc in two, the groove in two, and the rest in two.
    assert_eq!(found.regions.len(), 6);
    near(at(&found, [20.0, 16.0]).area(), 32.0 * PI, 1e-9, "half the disc");
    let half = at(&found, [20.0, 24.0]);
    near(half.area(), 18.0 * PI, 1e-9, "half the groove");
    assert!(half.off_face && half.imprint && !half.face_only);
    near(at(&found, [1.0, 1.0]).area(), 600.0 - 50.0 * PI, 1e-9, "beyond it");
    let picks = vec![pick(&found, s, [20.0, 16.0]), pick(&found, s, [1.0, 1.0])];
    doc.with(extrude(picks, 1.5));
    let o = ok(&mut doc);
    let made: f64 = (1..o.bodies.len()).map(|b| volume(&o, b)).sum();
    near(made, 1.5 * (600.0 - 18.0 * PI), 1e-8, "two of them");
}

#[test]
fn everything_that_takes_a_region_takes_an_imprinted_one() {
    let mut doc = plate(false);
    let mut drawing = lines(&[[10.0, 0.0, 10.0, 30.0]]);
    drawing.circle([25.0, 15.0], 4.0);
    let s = drawn(&mut doc, top(), drawing);
    let found = cells(&mut doc, s, 1200.0);
    // The circle is the sketch's own region, as it is without the edges.
    let disc = at(&found, [25.0, 15.0]);
    let plain = doc.sketch_arrangement(s).unwrap();
    assert_eq!((disc.id, disc.imprint, &disc.outer), (plain.regions[0].id, false, &plain.regions[0].outer));
    let strip = pick(&found, s, [5.0, 5.0]);
    let own = RegionPick { sketch: s, region: disc.id.into(), imprint: Imprint::No, with: Vec::new() };
    let (a, d) = (300.0, 16.0 * PI);
    let steps = |z: f64| SweepPath::Steps(vec![SweepStep::Line { length: z.into() }]);
    let thickness = Thin { thickness: 1.0.into(), side: ThinSide::Inside };
    let axis = || Some(RevolveAxis::in_sketch(point(-10.0, 0.0), point(0.0, 1.0)));
    let ring = 300.0 - 8.0 * 28.0;
    let list: Vec<(&str, Op, f64)> = vec![
        ("extrude", extrude(vec![strip.clone()], 2.0), 2.0 * a),
        ("mixed", extrude(vec![strip.clone(), own.clone()], 2.0), 2.0 * (a + d)),
        ("thin", Op::Extrude { sketch: Some(s), start: 0.0.into(), length: 2.0.into(), mode: Mode::NewBody, regions: vec![strip.clone()], faces: Vec::new(), end: ExtrudeEnd::Blind, opposite: false, thin: Some(thickness) }, 2.0 * ring),
        ("revolve", Op::Revolve { sketch: s, degrees: 90.0.into(), mode: Mode::NewBody, axis: axis(), regions: vec![strip.clone()], thin: None }, a * 15.0 * PI / 2.0),
        ("sweep", Op::Sweep { sketch: s, path: steps(3.0), mode: Mode::NewBody, regions: vec![strip.clone()], thin: None }, 3.0 * a),
        ("helix", Op::Helix { sketch: s, axis: LineRef::Given { point: point3(-10.0, 0.0, 5.0), direction: point3(0.0, 1.0, 0.0) }, pitch: 40.0.into(), turns: 0.5.into(), left_handed: false, mode: Mode::NewBody, regions: vec![strip.clone()] }, a * 15.0 * PI),
        ("sheet metal", Op::SheetMetal { sketch: s, thickness: 2.0.into(), bend_radius: None, k_factor: None, depth: None, flip: false, minimal_gap: None, corner: Corner::Open, regions: vec![strip.clone()] }, 2.0 * a),
        ("fill", Op::Fill { sketch: s, regions: vec![strip.clone(), own.clone()] }, f64::NAN),
    ];
    for (what, op, want) in list {
        let mut doc = doc.clone();
        let f = doc.with(op);
        let o = ok(&mut doc);
        let made: f64 = (1..o.bodies.len()).map(|b| volume(&o, b)).sum();
        match what {
            "fill" => near((1..o.bodies.len()).map(|b| mass_properties(&o.bodies[b].body).area).sum(), a + d, 1e-8, what),
            // By Pappus: its axis lies in the sketch's plane, and the climb along it takes nothing away.
            "helix" => near(made, want, 1e-3 * a, what),
            _ => near(made, want, 1e-6, what),
        }
        if what != "fill" {
            let all = names(&o, 1);
            let walls = all.iter().filter(|n| n.starts_with(&format!("f{}:edge_wall.0[f2:end|f2:side.", f.0))).count();
            assert!(walls >= 3, "{what}: {all:?}");
            if what == "thin" {
                assert_eq!(all.iter().filter(|n| n.starts_with(&format!("f{}:inner.edge_wall.0[f2:end|", f.0))).count(), 3, "{all:?}");
            }
        }
        // Read back the same.
        let text = doc.save_text();
        let back = Document::load_text(&text).unwrap();
        assert_eq!((back.features().last().unwrap().op.clone(), back.save_text()), (op_of(&doc, f), text), "{what}");
    }
    // A loft up to a circle, from the strip.
    let c = doc.with(Op::sketch(Placement::xy(20.0), vec![Region::new(Shape::rect(0.0, 0.0, 10.0, 30.0))]));
    let l = doc.with(Op::Loft { sections: vec![strip.clone().into(), c.into()], mode: Mode::NewBody, thin: None, shape: LoftShape::default() });
    let o = ok(&mut doc);
    near(volume(&o, 1), 15.0 * a, 1e-6, "loft");
    assert_eq!(names(&o, 1).iter().filter(|n| n.starts_with(&format!("f{}:edge_wall.0[f2:end|", l.0))).count(), 3);
    let text = doc.save_text();
    assert_eq!(Document::load_text(&text).unwrap().save_text(), text);
}

fn op_of(doc: &Document, id: FeatureId) -> Op {
    doc.feature(id).unwrap().op.clone()
}

#[test]
fn the_same_region_is_refused_twice_and_imprints_need_a_face() {
    let mut doc = plate(false);
    let mut drawing = Sketch::new();
    drawing.circle([25.0, 15.0], 4.0);
    let s = drawn(&mut doc, top(), drawing.clone());
    let disc = doc.sketch_arrangement(s).unwrap().regions[0].id;
    let both = [Imprint::AtSketch, Imprint::No].map(|imprint| RegionPick { sketch: s, region: disc.into(), imprint, with: Vec::new() }).to_vec();
    let mut twice = doc.clone();
    twice.with(Op::Fill { sketch: s, regions: both });
    says(&mut twice, &["is picked twice"]);
    // The very same region with and without the edges makes the very same part, but for the flag.
    let build = |imprint| {
        let mut doc = doc.clone();
        doc.with(extrude(vec![RegionPick { sketch: s, region: disc.into(), imprint, with: Vec::new() }], 2.0));
        body_bits(&ok(&mut doc).bodies[1].body)
    };
    assert_eq!(build(Imprint::AtSketch), build(Imprint::No));
    let free = drawn(&mut doc, Placement::xy(5.0), drawing.clone());
    assert!(doc.sketch_arrangement_on_face(free).unwrap_err().to_string().contains("on_face"));
    doc.with(extrude(vec![RegionPick { sketch: free, region: disc.into(), imprint: Imprint::AtSketch, with: Vec::new() }], 2.0));
    says(&mut doc, &["on_face"]);
    // On the face by way of `on_plane`, which is as good.
    let mut doc = plate(false);
    let s = drawn(&mut doc, Placement::on_plane(PlaneRef::Face(FaceKey::parse("f2:end").unwrap())), drawing);
    assert_eq!(cells(&mut doc, s, 1200.0).regions.len(), 2);
}

/// What the regions come to with one line on the plate without its hole.
fn with_lines(list: &[[f64; 4]]) -> Arrangement {
    let mut doc = plate(false);
    let s = drawn(&mut doc, top(), lines(list));
    cells(&mut doc, s, 1200.0)
}

#[test]
fn a_line_along_an_edge_counts_once() {
    // All along the bottom edge: the sketch's line is what bounds the face there.
    let found = with_lines(&[[0.0, 0.0, 40.0, 0.0]]);
    assert_eq!(found.regions.len(), 1);
    let r = &found.regions[0];
    assert!(r.imprint && !r.face_only);
    assert_eq!((r.outer.segs.len(), edge_pieces(&r.outer.segs)), (4, 3));
    // Along part of it, past its end, and a hair off it, by what the solver leaves, at a slant and side by side.
    for (what, l) in [
        ("part", [10.0, 0.0, 20.0, 0.0]),
        ("past its end", [30.0, 0.0, 60.0, 0.0]),
        ("the other way", [60.0, 0.0, -10.0, 0.0]),
        ("off by the solver's tolerance", [5.0, 1e-9, 25.0, -1e-9]),
        ("beside it", [5.0, 5e-8, 25.0, 5e-8]),
    ] {
        let found = with_lines(&[l]);
        assert_eq!(found.regions.len(), 1, "{what}");
        assert!(edge_pieces(&found.regions[0].outer.segs) >= 3, "{what}");
        near(found.regions[0].area(), 1200.0, 1e-4, what);
        assert!(!found.regions[0].face_only, "{what}");
    }
    // A rectangle of the sketch's own on the whole outline is the region it is without the face.
    let round = [[0.0, 0.0, 40.0, 0.0], [40.0, 0.0, 40.0, 30.0], [40.0, 30.0, 0.0, 30.0], [0.0, 30.0, 0.0, 0.0]];
    let found = with_lines(&round);
    let own = lines(&round).arrangement();
    assert_eq!((found.regions.len(), found.regions[0].id, found.regions[0].imprint), (1, own.regions[0].id, false));
    // One in the corner, on two of the edges, too. What's left of the face is imprinted.
    let corner = [[0.0, 0.0, 10.0, 0.0], [10.0, 0.0, 10.0, 8.0], [10.0, 8.0, 0.0, 8.0], [0.0, 8.0, 0.0, 0.0]];
    let found = with_lines(&corner);
    assert_eq!(found.regions.len(), 2);
    let small = at(&found, [1.0, 1.0]);
    assert_eq!((small.id, small.imprint), (lines(&corner).arrangement().regions[0].id, false));
    near(at(&found, [30.0, 20.0]).area(), 1120.0, 1e-9, "the rest");
}

#[test]
fn a_line_that_ends_on_an_edge_or_past_it_cuts_the_face() {
    let mut ids = Vec::new();
    for off in [0.0, 1e-9, -1e-9, 5e-8, -5e-8, -3e-7, -2e-6, -7.0] {
        // Short of both edges by `off`, or past them.
        let found = with_lines(&[[12.0, off, 12.0, 30.0 - off]]);
        assert_eq!(found.regions.len(), 2, "{off}");
        near(at(&found, [1.0, 1.0]).area(), 360.0, 2e-5, "left of it");
        ids.push((at(&found, [1.0, 1.0]).id, at(&found, [30.0, 1.0]).id));
        let ends = found.ignored.iter().filter(|i| matches!(i.why, WhyIgnored::FreeEnd { .. })).map(|i| i.pieces.len()).sum::<usize>();
        assert_eq!(ends, if off < -1e-6 { 2 } else { 0 }, "what's past the edges is left over, with {off}");
    }
    assert!(ids.iter().all(|i| *i == ids[0]), "{ids:?}");
    // One that stops visibly short of an edge doesn't close anything.
    let found = with_lines(&[[12.0, 0.01, 12.0, 30.0]]);
    assert_eq!(found.regions.len(), 1);
    // A corner of the face, just met and just missed.
    for off in [0.0, 1e-9, 5e-8, 1e-3] {
        let found = with_lines(&[[off, 0.0, 40.0, 30.0]]);
        assert_eq!(found.regions.len(), 2, "{off}");
        near(at(&found, [1.0, 20.0]).area(), 600.0 + 15.0 * off, 1e-5, "above the diagonal");
    }
}

#[test]
fn a_shape_hanging_over_the_edge_is_two_regions() {
    let mut doc = plate(false);
    let mut drawing = Sketch::new();
    drawing.circle([20.0, 0.0], 6.0);
    let s = drawn(&mut doc, top(), drawing);
    let found = cells(&mut doc, s, 1200.0);
    assert_eq!(found.regions.len(), 3);
    let (on, off) = (at(&found, [20.0, 3.0]), at(&found, [20.0, -3.0]));
    near(on.area(), 18.0 * PI, 1e-9, "on the face");
    near(off.area(), 18.0 * PI, 1e-9, "beside it");
    assert!(!on.off_face && off.off_face && on.imprint && off.imprint && !off.face_only);
    let whole = doc.sketch_arrangement(s).unwrap().regions[0].id;
    assert!(found.region(whole).is_none(), "it's cut");
}

#[test]
fn projected_edges_lie_on_the_faces_own() {
    for construction in [true, false] {
        let mut doc = plate(true);
        let mut s = Sketch::new();
        for side in 0..4 {
            let e = s.project(json::parse(&format!(r#"{{"edge": {{"between": ["f2:end", "f2:side.{side}"]}}}}"#)).unwrap());
            s.set_construction(e, construction).unwrap();
        }
        let rim = s.project(json::parse(r#"{"edge": {"between": ["f2:end", "f2:hole.0.side.0"]}}"#).unwrap());
        s.set_construction(rim, construction).unwrap();
        s.line([10.0, 0.0], [10.0, 30.0]);
        let s = drawn(&mut doc, top(), s);
        let found = cells(&mut doc, s, 1200.0 - 25.0 * PI);
        assert_eq!(found.regions.len(), 3);
        near(at(&found, [1.0, 1.0]).area(), 300.0, 1e-9, "left");
        assert!(found.regions.iter().all(|r| r.imprint == construction), "with none of them construction, the sketch closes all of it by itself");
        doc.with(extrude(vec![pick(&found, s, [30.0, 1.0])], 1.0));
        let o = ok(&mut doc);
        near(volume(&o, 1), 900.0 - 25.0 * PI, 1e-8, "right");
    }
}

#[test]
fn round_and_traced_edges_take_part() {
    // A disc with a slot of a cylinder lying across its top, so that the top's edges are two lines and arcs, and then a
    // slanting drill through the top, whose rim is an ellipse.
    let mut doc = Document::new();
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::circle(0.0, 0.0, 20.0))]));
    doc.with(Op::extrude(s, 0.0, 5.0, Mode::Add));
    let slant = Placement::new(point3(8.0, 0.0, 0.0), point3(0.5, 0.0, 1.0), point3(1.0, 0.0, -0.5));
    doc.with(Op::solid(Primitive::Cylinder { radius: 2.0.into(), height: 30.0.into() }, Placement { origin: point3(3.0, 0.0, -10.0), ..slant }, Mode::Remove));
    let mut drawing = lines(&[[-30.0, 0.0, 30.0, 0.0]]);
    // On the rim, which the kernel keeps as two halves.
    drawing.arc([0.0, 0.0], 20.0, 90.0, 180.0);
    let s = drawn(&mut doc, top(), drawing);
    // Seen along z, the drill's cross-section is stretched by one over the cosine.
    let ellipse = PI * 2.0 * 2.0 * 1.25f64.sqrt();
    let found = cells(&mut doc, s, 400.0 * PI - ellipse);
    assert_eq!(found.regions.len(), 4);
    near(at(&found, [0.0, 10.0]).area(), 200.0 * PI - ellipse / 2.0, 1e-6, "the upper half");
    near(at(&found, [0.0, -10.0]).area(), 200.0 * PI - ellipse / 2.0, 1e-6, "the lower half");
    let half = pick(&found, s, [0.0, -10.0]);
    doc.with(extrude(vec![half], 2.0));
    near(volume(&ok(&mut doc), 1), 400.0 * PI - ellipse, 1e-5, "extruded");
}

/// A square-to-round duct, hollowed, whose ends are rims with an inner edge that the kernel holds as samples.
fn duct() -> Document {
    let mut doc = Document::new();
    let square = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(-60.0, -40.0, 120.0, 80.0))]));
    let at = |x: f64, y: f64| [x.into(), y.into()];
    let arc = |x: f64, y: f64| Move::Arc { to: at(x, y), center: at(0.0, 0.0), ccw: true };
    let round = Shape::Path { start: at(40.0, 0.0), moves: vec![arc(0.0, 40.0), arc(-40.0, 0.0), arc(0.0, -40.0), arc(40.0, 0.0)] };
    let round = doc.with(Op::sketch(Placement::xy(100.0), vec![Region::new(round)]));
    doc.with(Op::Loft { sections: vec![square.into(), round.into()], mode: Mode::Add, thin: None, shape: LoftShape::default() });
    doc.with(Op::Shell { open: vec![FeatureId(3).start_cap(), FeatureId(3).end_cap()], thickness: 3.0.into() });
    doc
}

#[test]
fn edges_held_as_samples_take_part() {
    let mut doc = duct();
    let body = ok(&mut doc).body.unwrap();
    let face = find_faces(&body, &FaceKey::parse("f3:start").unwrap())[0];
    let traced: Vec<usize> = body.faces[face].loops.iter().flatten().map(|c| c.edge).filter(|&e| matches!(body.edges[e].curve, Curve::Sampled(_))).collect();
    assert!(!traced.is_empty());
    // From the mesh, which knows nothing of any fit.
    let mesh = tessellate(&body, &TessParams { chord: 1e-3, angle: 0.02 }).unwrap();
    let rim: f64 = mesh.triangles.iter().zip(&mesh.face_of_triangle).filter(|(_, f)| **f as usize == face).map(|(t, _)| {
        let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
        (b - a).cross(c - a).norm() / 2.0
    }).sum();
    let mut drawing = lines(&[[-70.0, 1.0, 70.0, 1.0], [2.0, -50.0, 2.0, 50.0]]);
    // One of those edges projected as a curve of the sketch, lying on the edge itself.
    let m = body.edge_midpoint(traced[0]);
    let e = drawing.project(json::parse(&format!(r#"{{"edge": {{"near": [{}, {}, {}], "tolerance": 0.001}}}}"#, m.x, m.y, m.z)).unwrap());
    drawing.set_construction(e, false).unwrap();
    let plane = Placement::xy(0.0).following(FaceKey::parse("f3:start").unwrap());
    let s = drawn(&mut doc, plane, drawing);
    let found = doc.sketch_arrangement_on_face(s).unwrap();
    let on: Vec<_> = found.regions.iter().filter(|r| !r.off_face).collect();
    assert_eq!((on.len(), found.regions.len()), (4, 8), "the rim in four, and what it goes round");
    near(on.iter().map(|r| r.area()).sum(), rim, 0.4, "the rim");
    let r = RegionPick { sketch: s, region: at(&found, [59.0, 39.0]).id.into(), imprint: Imprint::AtSketch, with: Vec::new() };
    let want = at(&found, [59.0, 39.0]).area();
    doc.with(extrude(vec![r], 4.0));
    near(volume(&ok(&mut doc), 1), 4.0 * want, 1e-4, "a quarter of it");
}

/// The plate with a notch 4 wide and 6 deep cut in its front edge at each of these places, all by one sketch.
fn notched(places: &[f64]) -> Document {
    let mut doc = plate(false);
    let regions = places.iter().map(|&x| Region::new(Shape::rect(x, -1.0, 4.0, 7.0))).collect();
    let n = doc.with(Op::sketch(Placement::xy(0.0), regions));
    doc.with(Op::extrude(n, 0.0, 5.0, Mode::Remove));
    doc
}

#[test]
fn an_edge_in_pieces_under_one_name_is_told_apart_by_its_ends() {
    // The front edge in three, and a line across all of it just behind: three regions with the line behind them.
    let mut doc = notched(&[8.0, 24.0]);
    let s = drawn(&mut doc, top(), lines(&[[0.0, 5.0, 40.0, 5.0]]));
    let found = cells(&mut doc, s, 1200.0 - 48.0);
    // In front of the line three pieces, and two bits of the notches, and behind it the rest and the notches' ends.
    let widths = [(1.0, 8.0), (20.0, 12.0), (35.0, 12.0)];
    for (x, w) in widths {
        near(at(&found, [x, 1.0]).area(), 5.0 * w, 1e-9, "a piece");
    }
    let picks = widths.map(|(x, _)| pick(&found, s, [x, 1.0]));
    doc.with(extrude(vec![picks[1].clone()], 1.0));
    near(volume(&ok(&mut doc), 1), 60.0, 1e-9, "the middle one");
    // The notches move and it's still the middle one.
    let Op::Sketch { plane, .. } = op_of(&doc, FeatureId(3)) else { panic!() };
    let regions = [10.0, 30.0].iter().map(|&x| Region::new(Shape::rect(x, -1.0, 4.0, 7.0))).collect();
    doc.edit(FeatureId(3), Op::Sketch { plane, regions }).unwrap();
    near(volume(&ok(&mut doc), 1), 80.0, 1e-9, "the middle one, moved");
}

#[test]
fn lobes_with_the_same_curves_round_them_are_told_apart_along_the_sketchs_curve() {
    // A wave along the front edge, three humps on the plate and two hollows beside it. It crosses the edge at points it's drawn
    // through, where one of its polynomials ends and the next starts.
    let mut doc = plate(false);
    let wave = |humps: usize| {
        let points: Vec<[f64; 2]> = (0..=16 * humps).map(|i| [2.0 + i as f64 * 6.0 / 16.0, 2.0 * (i as f64 * PI / 16.0).sin()]).collect();
        let mut s = Sketch::new();
        s.spline_through(&points).unwrap();
        s
    };
    let s = drawn(&mut doc, top(), wave(5));
    let found = cells(&mut doc, s, 1200.0);
    assert_eq!(found.regions.len(), 6);
    let middle = pick(&found, s, [17.0, 1.0]);
    near(at(&found, [17.0, 1.0]).area(), 24.0 / PI, 1e-2, "a hump of a sine");
    doc.with(extrude(vec![middle], 1.0));
    let o = ok(&mut doc);
    let v = &o.bodies[1].body.vertices;
    near(v.iter().map(|p| p.x).sum::<f64>() / v.len() as f64, 17.0, 1e-3, "the middle hump");
    // With one hump fewer, which was the middle one can't be told, so it's refused rather than another taken.
    let plane = top();
    doc.edit(s, Op::ConstrainedSketch { plane, sketch: wave(3) }).unwrap();
    says(&mut doc, &["any more"]);
}

#[test]
fn a_name_that_covers_two_faces_takes_both() {
    // A slot right across leaves two faces called f2:end.
    let mut doc = plate(false);
    let n = doc.with(Op::sketch(Placement::xy(3.0), vec![Region::new(Shape::rect(18.0, -1.0, 4.0, 32.0))]));
    doc.with(Op::extrude(n, 0.0, 5.0, Mode::Remove));
    let s = drawn(&mut doc, top(), lines(&[[0.0, 10.0, 40.0, 10.0]]));
    let found = cells(&mut doc, s, 1200.0 - 120.0);
    assert_eq!(found.regions.iter().filter(|r| !r.off_face).count(), 4);
    let (left, right) = (pick(&found, s, [1.0, 1.0]), pick(&found, s, [39.0, 1.0]));
    assert_ne!(left.region, right.region);
    let e = doc.with(extrude(vec![right], 1.0));
    let o = ok(&mut doc);
    let last = o.bodies.len() - 1;
    near(volume(&o, last), 180.0, 1e-9, "on the right");
    assert!(o.bodies[last].body.vertices.iter().all(|v| v.x > 21.9));
    assert!(names(&o, last).iter().any(|k| *k == format!("f{}:edge_wall.0[f2:end|f2:side.1]", e.0)), "{:?}", names(&o, last));
}

#[test]
fn a_sketch_facing_into_the_part_sees_the_same_face() {
    for (z, face) in [(-1.0, "f2:end"), (1.0, "f2:end"), (1.0, "f2:start"), (-1.0, "f2:start")] {
        let mut doc = plate(true);
        let height = if face == "f2:end" { 5.0 } else { 0.0 };
        let plane = Placement::new(point3(0.0, 0.0, height), point3(0.0, 0.0, z), point3(1.0, 0.0, 0.0)).following(FaceKey::parse(face).unwrap());
        let s = drawn(&mut doc, plane, lines(&[[12.0, -40.0, 12.0, 40.0]]));
        let found = cells(&mut doc, s, 1200.0 - 25.0 * PI);
        assert_eq!(found.regions.len(), 3);
        near(at(&found, [1.0, z]).area(), 360.0, 1e-9, "left of the line");
        doc.with(extrude(vec![pick(&found, s, [1.0, z])], 6.0));
        near(volume(&ok(&mut doc), 1), 2160.0, 1e-8, "extruded");
    }
}

#[test]
fn documents_without_imprints_build_what_they_did() {
    // A sketch on a face used both ways: the plain feature's bodies don't change for the other being there.
    let mut doc = plate(true);
    let mut drawing = lines(&[[30.0, 0.0, 30.0, 30.0]]);
    drawing.circle([10.0, 15.0], 3.0);
    let s = drawn(&mut doc, top(), drawing);
    doc.with(Op::extrude(s, 0.0, 2.0, Mode::NewBody));
    let before = ok(&mut doc);
    let found = cells(&mut doc, s, 1200.0 - 25.0 * PI);
    doc.with(extrude(vec![pick(&found, s, [35.0, 5.0])], 2.0));
    let after = ok(&mut doc);
    assert_eq!(body_bits(&before.bodies[1].body), body_bits(&after.bodies[1].body));
    near(volume(&after, 2), 600.0, 1e-9, "the imprinted one");
    near(volume(&after, 1), 18.0 * PI, 1e-9, "the plain one");
}

/// Steps of a generator that gives the same numbers every time.
struct Rng(u64);

impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[test]
fn random_lines_across_a_plate_with_a_hole_add_up_to_it() {
    let mut rng = Rng(0x2545f4914f6cdd1d);
    let (mut regions, mut extruded) = (0, 0);
    let mut base = plate(true);
    ok(&mut base);
    for case in 0..150 {
        let n = 1 + (rng.unit() * 6.0) as usize;
        let mut list: Vec<[f64; 4]> = Vec::new();
        for _ in 0..n {
            // From a place on one side to a place on another, some of it at round numbers, so that ends meet, lines go through
            // corners and along edges, and some of it running on past.
            let mut on_side = |side: usize| {
                let mut f = rng.unit();
                if rng.unit() < 0.4 {
                    f = (f * 4.0).round() / 4.0;
                }
                [[40.0 * f, 0.0], [40.0, 30.0 * f], [40.0 * f, 30.0], [0.0, 30.0 * f]][side]
            };
            let (p, q) = (on_side(case % 4), on_side((case / 4 + 1 + case % 4) % 4));
            let long = (p[0] - q[0]).hypot(p[1] - q[1]);
            if long < 1.0 {
                continue;
            }
            let past = [0.0, 0.3, 1e-9, -1e-9][(rng.unit() * 4.0) as usize];
            let d = [(q[0] - p[0]) / long * past, (q[1] - p[1]) / long * past];
            list.push([p[0] - d[0], p[1] - d[1], q[0] + d[0], q[1] + d[1]]);
        }
        let mut doc = base.clone();
        let s = drawn(&mut doc, top(), lines(&list));
        // `cells` has them add up to the plate's top, and here each point is in one region, on the side of every line that the
        // rest of its region is on.
        let found = cells(&mut doc, s, 1200.0 - 25.0 * PI);
        regions += found.regions.len();
        let sides = |p: [f64; 2]| list.iter().map(|l| (l[2] - l[0]) * (p[1] - l[1]) - (l[3] - l[1]) * (p[0] - l[0])).collect::<Vec<f64>>();
        let mut seen: Vec<(RegionId, Vec<bool>)> = Vec::new();
        for _ in 0..300 {
            let p = [40.0 * rng.unit(), 30.0 * rng.unit()];
            let far = (p[0] - 20.0).hypot(p[1] - 15.0);
            let side = sides(p);
            if side.iter().any(|x| x.abs() < 1e-3) || (far - 5.0).abs() < 1e-4 {
                continue;
            }
            let r = at(&found, p);
            assert_eq!(r.off_face, far < 5.0, "case {case} at {p:?}");
            let side: Vec<bool> = side.iter().map(|x| *x > 0.0).collect();
            match seen.iter().find(|x| x.0 == r.id) {
                Some((_, was)) => assert_eq!(*was, side, "case {case} at {p:?}"),
                None => seen.push((r.id, side)),
            }
        }
        // Now and then one is extruded, from the solid's side of things.
        if case % 5 == 0 {
            let r = found.regions.iter().filter(|r| !r.off_face).max_by(|a, b| a.area().total_cmp(&b.area())).unwrap();
            doc.with(extrude(vec![RegionPick { sketch: s, region: r.id.into(), imprint: Imprint::AtSketch, with: Vec::new() }], 2.0));
            near(volume(&ok(&mut doc), 1), 2.0 * r.area(), 1e-5, "extruded");
            extruded += 1;
        }
    }
    assert!(regions > 700 && extruded == 30, "{regions} regions, {extruded} extruded");
}

#[test]
fn curves_that_only_just_touch_the_edges_are_told_right_or_refused() {
    let mut rng = Rng(0x9e3779b97f4a7c15);
    let mut base = plate(true);
    ok(&mut base);
    let (mut told, mut refused) = (0, 0);
    for case in 0..300 {
        let mut off = || {
            let size = [0.0, 1e-9, 2e-8, 9e-8, 1.1e-7, 4e-7, 1e-6, 2e-6, 1e-5, 1e-4][(rng.unit() * 10.0) as usize];
            if rng.unit() < 0.5 { size } else { -size }
        };
        // Lines all but along the edges and through the corners, and circles that all but touch the edges, run along the hole's
        // rim or touch it from either side.
        let mut long: Vec<[f64; 4]> = Vec::new();
        let mut round: Vec<[f64; 3]> = Vec::new();
        let (a, b, c) = (off(), off(), off());
        match case % 6 {
            0 => long.extend([[-1.0, a, 41.0, b], [12.0 + c, -1.0, 12.0, 31.0]]),
            1 => long.extend([[a, b, 40.0 + c, 30.0], [0.0, 30.0 + a, 40.0, b]]),
            2 => round.push([20.0, 6.0 + a, 6.0 + b]),
            3 => round.push([20.0 + a, 15.0 + b, 5.0 + c]),
            4 => round.extend([[20.0, 23.0 + a, 3.0 + b], [28.0 + c, 15.0, 13.0]]),
            _ => {
                round.push([6.0 + a, 6.0 + b, 6.0 + c]);
                long.push([-1.0, 15.0 + a, 41.0, 15.0 + b]);
            }
        }
        // Slivers of a circle against a line are fine. One circle against another past the plate's side is too.
        let mut s = lines(&long);
        for r in &round {
            s.circle([r[0], r[1]], r[2]);
        }
        let mut doc = base.clone();
        let s = drawn(&mut doc, top(), s);
        let found = match doc.sketch_arrangement_on_face(s) {
            Ok(found) => found,
            Err(why) => {
                assert!(why.to_string().contains("too close"), "{why}");
                refused += 1;
                continue;
            }
        };
        told += 1;
        near(found.regions.iter().filter(|r| !r.off_face).map(|r| r.area()).sum(), 1200.0 - 25.0 * PI, 1e-3, "the face");
        // A line that stops short of an edge by more than ends are joined over closes nothing there, and is said to be left over.
        // Nothing else may be: with every gap within that, each line inside the face has to bound something.
        let open: Vec<usize> = (0..long.len())
            .filter(|i| {
                found.ignored.iter().filter(|g| g.entity == EntityId(*i as u32 + 1) && matches!(g.why, WhyIgnored::FreeEnd { .. })).flat_map(|g| &g.pieces).any(|piece| {
                    let ([x0, y0], [x1, y1]) = (piece.start(), piece.end());
                    let (x, y) = ((x0 + x1) / 2.0, (y0 + y1) / 2.0);
                    (x1 - x0).hypot(y1 - y0) > 1e-2 && x > 1e-2 && x < 39.99 && y > 1e-2 && y < 29.99
                })
            })
            .collect();
        assert!(open.is_empty() || [a, b, c].iter().any(|x| x.abs() > 1e-7), "case {case}: {long:?} {:?}", found.ignored);
        let mut seen: Vec<(RegionId, Vec<bool>)> = Vec::new();
        for _ in 0..200 {
            let p = [40.0 * rng.unit(), 30.0 * rng.unit()];
            let hole = (p[0] - 20.0).hypot(p[1] - 15.0) - 5.0;
            let mut side: Vec<f64> = long.iter().map(|l| ((l[2] - l[0]) * (p[1] - l[1]) - (l[3] - l[1]) * (p[0] - l[0])) / 30.0).collect();
            side.extend(round.iter().map(|r| (p[0] - r[0]).hypot(p[1] - r[1]) - r[2]));
            side.push(hole);
            if side.iter().any(|x| x.abs() < 1e-2) || p[0] < 1e-2 || p[1] < 1e-2 || p[0] > 39.99 || p[1] > 29.99 {
                continue;
            }
            let r = at(&found, p);
            assert_eq!(r.off_face, hole < 0.0, "case {case} at {p:?}");
            let side: Vec<bool> = side.iter().enumerate().filter(|(i, _)| !open.contains(i)).map(|(_, x)| *x > 0.0).collect();
            match seen.iter().find(|x| x.0 == r.id) {
                Some((_, was)) => assert_eq!(*was, side, "case {case} at {p:?}: {long:?} {round:?}"),
                None => seen.push((r.id, side)),
            }
        }
    }
    println!("{told} told, {refused} refused");
    assert!(told >= 290, "{told} told, {refused} refused");
}

/// Every edge's selection picks that edge: projected by it into a sketch, all of them together close the face by themselves,
/// so nothing of the face's own is left on any region's boundary.
#[test]
fn each_edges_selection_picks_it() {
    let mut slotted = plate(true);
    let n = slotted.with(Op::sketch(Placement::xy(3.0), vec![Region::new(Shape::rect(28.0, -1.0, 4.0, 32.0))]));
    slotted.with(Op::extrude(n, 0.0, 5.0, Mode::Remove));
    let duct_end = Placement::xy(0.0).following(FaceKey::parse("f3:start").unwrap());
    for (what, mut doc, plane, count) in [("plate", plate(true), top(), 5), ("notched", notched(&[8.0, 24.0]), top(), 12), ("slotted", slotted, top(), 9), ("duct", duct(), duct_end, 8)] {
        let empty = drawn(&mut doc, plane.clone(), Sketch::new());
        let bare = doc.sketch_arrangement_on_face(empty).unwrap();
        assert!(bare.regions.iter().all(|r| r.face_only && r.imprint), "{what}");
        let given = bare.to_json();
        let mut selections = Vec::new();
        for r in given.get("regions").unwrap().as_array().unwrap() {
            let holes = r.get("holes").and_then(Value::as_array).unwrap_or(&[]);
            for seg in std::iter::once(r.get("outer").unwrap()).chain(holes).flat_map(|l| l.as_array().unwrap()) {
                assert!(seg.get("entity").is_none(), "{what}");
                let text = seg.get("edge").unwrap().to_text();
                if !selections.contains(&text) {
                    selections.push(text);
                }
            }
        }
        assert!(selections.len() >= count, "{what}: {selections:?}");
        let mut s = Sketch::new();
        for text in &selections {
            let e = s.project(json::parse(&format!(r#"{{"edge": {text}}}"#)).unwrap());
            s.set_construction(e, false).unwrap();
        }
        let s = drawn(&mut doc, plane, s);
        let own = doc.sketch_arrangement_on_face(s).unwrap();
        assert_eq!(own.regions.len(), bare.regions.len(), "{what}");
        assert!(own.regions.iter().all(|r| !r.imprint), "{what}");
        let total = |a: &Arrangement| a.regions.iter().map(|r| r.area()).sum::<f64>();
        near(total(&own), total(&bare), 1e-5, what);
    }
}
