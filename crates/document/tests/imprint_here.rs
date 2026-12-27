//! Regions with the edges a sketch's face has at the feature that picks them, after what came in between. Held against closed
//! formulas, and against the same part with the sketch further down.

use coreshape::saved::body_bits;
use coreshape::*;
use coreshape_document::*;
use coreshape_sketch::{Arrangement, RegionBy, Sketch};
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

/// A plate 40 by 30 by 5 (`f1`), a sketch on its top with one line from edge to edge at x = 20 (`f2`), and then a round boss of
/// radius `r` in the middle of that line (`f3`), `up` high.
fn bossed() -> (Document, FeatureId) {
    let mut doc = Document::new();
    doc.set_parameter("r", 5.0).unwrap();
    doc.set_parameter("up", 7.0).unwrap();
    doc.with(Op::Solid { primitive: Primitive::Box { dx: 40.0.into(), dy: 30.0.into(), dz: 5.0.into() }, at: Placement::xy(0.0), mode: Mode::NewBody });
    let mut line = Sketch::new();
    line.line([20.0, 0.0], [20.0, 30.0]);
    let s = doc.with(Op::ConstrainedSketch { plane: Placement::xy(5.0).following(FaceKey::parse("f1:end").unwrap()), sketch: line });
    let mut at = Placement::xy(0.0);
    at.origin = [20.0.into(), 15.0.into(), 0.0.into()];
    doc.with(Op::Solid { primitive: Primitive::Cylinder { radius: "r".into(), height: "up".into() }, at, mode: Mode::Add });
    (doc, s)
}

fn pick(found: &Arrangement, sketch: FeatureId, p: [f64; 2], imprint: Imprint) -> RegionPick {
    let hits: Vec<_> = found.regions.iter().filter(|r| r.contains(p)).collect();
    assert_eq!(hits.len(), 1, "regions at {p:?}");
    RegionPick { sketch, region: hits[0].id.into(), imprint, with: Vec::new() }
}

fn extrude(regions: Vec<RegionPick>, mode: Mode) -> Op {
    Op::Extrude { sketch: regions.first().map(|r| r.sketch), start: 0.0.into(), length: 2.0.into(), mode, regions, faces: Vec::new(), end: ExtrudeEnd::Blind, opposite: false, thin: None }
}

const HALF: f64 = 600.0 - 12.5 * PI;

#[test]
fn a_boss_added_after_the_sketch_closes_its_regions() {
    let (mut doc, s) = bossed();
    let here = doc.sketch_arrangement_on_face_at(s, 3).unwrap();
    let there = doc.sketch_arrangement_on_face(s).unwrap();
    near(here.region_at([5.0, 5.0]).unwrap().area(), HALF, "beside the boss");
    near(there.region_at([5.0, 5.0]).unwrap().area(), 600.0, "before there was a boss");
    let (left, right) = (pick(&here, s, [5.0, 5.0], Imprint::Here), pick(&here, s, [35.0, 5.0], Imprint::Here));
    let old = pick(&there, s, [35.0, 5.0], Imprint::AtSketch);
    // By the id those edges give, or by a point.
    for region in [left.region, RegionBy::Inside([5.0, 5.0])] {
        let mut doc = doc.clone();
        let e = doc.with(extrude(vec![RegionPick { region, ..left.clone() }], Mode::NewBody));
        let o = ok(&mut doc);
        near(volume(&o, 1), 2.0 * HALF, "extruded");
        let walls = names(&o, 1);
        assert!(walls.contains(&format!("f{}:edge_wall.0[f1:end|f3:side.0]", e.0)), "{walls:?}");
        let text = doc.save_text();
        assert!(text.contains("\"imprint\": \"here\""));
        let mut back = Document::load_text(&text).unwrap();
        assert_eq!((back.save_text(), state(&ok(&mut back))), (text, state(&o)));
    }
    // Those at the sketch go on as they were, and one with both kinds has each with its own edges, and names them right.
    let build = |list: &[RegionPick]| {
        let mut doc = doc.clone();
        doc.with(extrude(list.to_vec(), Mode::NewBody));
        let o = ok(&mut doc);
        (1..o.bodies.len()).map(|b| volume(&o, b)).sum::<f64>()
    };
    near(build(&[old.clone()]), 1200.0, "at the sketch");
    near(build(&[left.clone(), right]), 4.0 * HALF, "both sides here");
    for both in [[left.clone(), old.clone()], [old, left]] {
        near(build(&both), 1200.0 + 2.0 * HALF, "one of each");
        let mut doc = doc.clone();
        doc.with(extrude(both.to_vec(), Mode::NewBody));
        let o = ok(&mut doc);
        let all: Vec<String> = (1..o.bodies.len()).flat_map(|b| names(&o, b)).collect();
        for (side, n) in [("f1:side.0", 1), ("f1:side.1", 1), ("f1:side.2", 1), ("f1:side.3", 1), ("f3:side.0", 1)] {
            let has = all.iter().filter(|k| k.contains("edge_wall") && k.contains(side)).count();
            assert!(has >= n, "{side} in {all:?}");
        }
        assert!(all.iter().all(|k| !k.contains("1000000")), "{all:?}");
    }
}

#[test]
fn the_same_as_with_the_sketch_after_the_boss() {
    let (mut doc, s) = bossed();
    let here = doc.sketch_arrangement_on_face_at(s, 3).unwrap();
    let mut moved = doc.clone();
    moved.reorder(s, 2).unwrap();
    let after = moved.sketch_arrangement_on_face(s).unwrap();
    let ids = |a: &Arrangement| a.regions.iter().map(|r| (r.id, r.area().to_bits())).collect::<Vec<_>>();
    assert_eq!(ids(&here), ids(&after));
    doc.with(extrude(vec![pick(&here, s, [5.0, 5.0], Imprint::Here)], Mode::NewBody));
    moved.with(extrude(vec![pick(&after, s, [5.0, 5.0], Imprint::AtSketch)], Mode::NewBody));
    assert_eq!(state(&ok(&mut doc)), state(&ok(&mut moved)));
}

#[test]
fn it_follows_what_changes_in_between_and_nothing_else() {
    let (mut doc, s) = bossed();
    let here = doc.sketch_arrangement_on_face_at(s, 3).unwrap();
    let e = doc.with(extrude(vec![pick(&here, s, [5.0, 5.0], Imprint::Here)], Mode::NewBody));
    ok(&mut doc);
    let how = |o: &Outcome, id: FeatureId| o.steps.iter().find(|x| x.id == id).unwrap().state.clone();
    // How high the boss is changes no edge of the face.
    doc.set_parameter("up", 9.0).unwrap();
    let o = ok(&mut doc);
    assert_eq!((how(&o, FeatureId(3)), how(&o, e)), (StepState::Rebuilt, StepState::Reused));
    for r in [4.0, 6.5, 14.0, 5.0] {
        doc.set_parameter("r", r).unwrap();
        let o = ok(&mut doc);
        assert_eq!((how(&o, s), how(&o, e)), (StepState::Reused, StepState::Rebuilt));
        near(volume(&o, 1), 2.0 * (600.0 - PI * r * r / 2.0), "as the boss is now");
        assert_eq!(state(&o), state(&ok(&mut Document::load_text(&doc.save_text()).unwrap())));
    }
    // Without the boss there's another region beside the line, so the id is gone, and with it, back.
    let whole = state(&ok(&mut doc));
    doc.suppress(FeatureId(3), true).unwrap();
    says(&mut doc, &["With the edges its face has at this point it has"]);
    doc.suppress(FeatureId(3), false).unwrap();
    assert_eq!(state(&ok(&mut doc)), whole);
    // Rolled back and on again.
    doc.rebuild(Some(1));
    assert_eq!(state(&ok(&mut doc)), whole);
}

#[test]
fn a_face_that_is_gone_or_elsewhere_is_said() {
    let (doc, s) = bossed();
    let cut = |z: f64| {
        let mut at = Placement::xy(z);
        at.origin = [(-1.0).into(), (-1.0).into(), z.into()];
        Op::Solid { primitive: Primitive::Box { dx: 42.0.into(), dy: 32.0.into(), dz: 9.0.into() }, at, mode: Mode::Remove }
    };
    let point = |imprint| RegionPick { sketch: s, region: RegionBy::Inside([5.0, 5.0]), imprint, with: Vec::new() };
    let mut gone = doc.clone();
    gone.with(cut(4.0));
    let at_sketch = {
        let mut doc = gone.clone();
        doc.with(extrude(vec![point(Imprint::AtSketch)], Mode::NewBody));
        volume(&ok(&mut doc), 1)
    };
    near(at_sketch, 1200.0, "at the sketch it's all there");
    gone.with(extrude(vec![point(Imprint::Here)], Mode::NewBody));
    says(&mut gone, &["the regions sketch f2 makes with the edges its face has at this point", "the end face of feature 1 no longer exists"]);
    // Moved up with the part, the face isn't where the sketch is any more.
    let mut away = doc.clone();
    away.with(Op::Transform { motion: Motion::Translate { by: [0.0.into(), 0.0.into(), 3.0.into()] }, copy: false });
    away.with(extrude(vec![point(Imprint::Here)], Mode::NewBody));
    says(&mut away, &["the face f1:end has no edges in the sketch's plane"]);
    // On no face at all.
    let mut free = doc.clone();
    let mut line = Sketch::new();
    line.line([20.0, 0.0], [20.0, 30.0]);
    let f = free.with(Op::ConstrainedSketch { plane: Placement::xy(5.0), sketch: line });
    free.with(extrude(vec![RegionPick { sketch: f, ..point(Imprint::Here) }], Mode::NewBody));
    says(&mut free, &["on_face"]);
}

#[test]
fn a_loft_takes_one_and_other_words_are_refused() {
    let (mut doc, s) = bossed();
    let mut top = Sketch::new();
    let corners = [[2.0, 2.0], [10.0, 2.0], [10.0, 10.0], [2.0, 10.0]];
    (0..4).for_each(|i| {
        top.line(corners[i], corners[(i + 1) % 4]);
    });
    let t = doc.with(Op::ConstrainedSketch { plane: Placement::xy(15.0), sketch: top });
    let loft = |region: &str| json::parse(&format!(r#"{{"type": "loft", "sections": [{region}, {}], "mode": "new_body"}}"#, t.0)).unwrap();
    let area = |doc: &Document, imprint: &str| {
        let mut doc = doc.clone();
        doc.with(read_op(&loft(&format!(r#"{{"sketch": {}, "inside": [5, 5], "imprint": {imprint}}}"#, s.0)), &[]).unwrap());
        let o = ok(&mut doc);
        let foot = o.bodies[1].body.faces.iter().position(|f| FaceRef::from_tag(f.tag).name().ends_with(":start")).unwrap();
        mass::face_areas(&o.bodies[1].body, &[foot])[0]
    };
    near(area(&doc, "\"here\""), HALF, "the foot of the loft");
    near(area(&doc, "true"), 600.0, "the foot of the loft at the sketch");
    for bad in ["\"now\"", "1", "\"true\""] {
        let why = read_op(&loft(&format!(r#"{{"sketch": {}, "inside": [5, 5], "imprint": {bad}}}"#, s.0)), &[]).unwrap_err().to_string();
        assert!(why.contains("\"here\""), "{why}");
    }
}
