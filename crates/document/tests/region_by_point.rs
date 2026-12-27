//! Features that take a region by a point in it, against volumes by formula while dimensions move the regions about, with every
//! state built again from nothing to show that what's kept between rebuilds goes by the right things.

use coreshape::mass_properties;
use coreshape_document::*;
use coreshape_sketch::Reason;
use std::f64::consts::PI;

struct Rng(u64);
impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn between(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.unit()
    }
}

fn op(text: &str) -> Op {
    read_op(&json::parse(text).unwrap(), &[]).unwrap_or_else(|e| panic!("{e} in {text}"))
}

fn refused(text: &str) -> String {
    read_op(&json::parse(text).unwrap(), &[]).expect_err(text).to_string()
}

/// The volume of everything, or why the last build failed, having checked that it's what building from nothing gives.
fn built(doc: &mut Document) -> std::result::Result<f64, Step> {
    let o = doc.rebuild(None);
    let mut fresh = Document::load_text(&doc.save_text()).unwrap();
    let f = fresh.rebuild(None);
    let bits = |o: &Outcome| o.bodies.iter().map(|b| (b.id, coreshape::saved::body_bits(&b.body))).collect::<Vec<_>>();
    assert!(bits(&o) == bits(&f), "what was kept isn't what a build from nothing gives");
    let failed = |o: &Outcome| o.failed.map(|i| format!("{:?} {:?}", o.steps[i].state, o.steps[i].faults));
    assert_eq!(failed(&o), failed(&f));
    assert_eq!(fresh.save_text(), doc.save_text());
    match o.failed {
        Some(i) => Err(o.steps[i].clone()),
        None => Ok(o.bodies.iter().map(|b| mass_properties(&b.body).volume).sum()),
    }
}

fn why(step: &Step) -> &str {
    let StepState::Failed(why) = &step.state else { panic!("{step:?}") };
    why
}

/// A plate `w` by 30 with a hole of radius `r` at (15, 15).
fn plate() -> (Document, FeatureId) {
    let mut doc = Document::new();
    doc.set_parameter("w", 40.0).unwrap();
    doc.set_parameter("r", 5.0).unwrap();
    let s = doc.with(op(r#"{"type": "constrained_sketch", "sketch": {"format": "coreshape-sketch", "version": 1, "entities": [
        {"id": 1, "type": "line", "start": [0, 0], "end": [40, 0]}, {"id": 2, "type": "line", "start": [40, 0], "end": [40, 30]},
        {"id": 3, "type": "line", "start": [40, 30], "end": [0, 30]}, {"id": 4, "type": "line", "start": [0, 30], "end": [0, 0]},
        {"id": 5, "type": "circle", "center": [15, 15], "radius": 5}], "constraints": [
        {"id": 1, "type": "fix", "what": "1.start", "at": [0, 0]}, {"id": 2, "type": "horizontal", "a": "1"}, {"id": 3, "type": "vertical", "a": "2"},
        {"id": 4, "type": "horizontal", "a": "3"}, {"id": 5, "type": "vertical", "a": "4"},
        {"id": 6, "type": "coincident", "a": "1.end", "b": "2.start"}, {"id": 7, "type": "coincident", "a": "2.end", "b": "3.start"},
        {"id": 8, "type": "coincident", "a": "3.end", "b": "4.start"}, {"id": 9, "type": "coincident", "a": "4.end", "b": "1.start"},
        {"id": 10, "type": "distance", "a": "1.start", "b": "1.end", "value": "w"}, {"id": 11, "type": "distance", "a": "2.start", "b": "2.end", "value": 30},
        {"id": 12, "type": "fix", "what": "5.center", "at": [15, 15]}, {"id": 13, "type": "radius", "of": "5", "value": "r"}]}}"#));
    (doc, s)
}

#[test]
fn an_extrude_follows_its_point_as_dimensions_change() {
    let mut rng = Rng(0xC0DE);
    let (mut inside, mut outside, mut none) = (0, 0, 0);
    for _ in 0..24 {
        let (mut doc, s) = plate();
        let p = [rng.between(12.0, 45.0), rng.between(12.0, 18.0)];
        doc.with(op(&format!(r#"{{"type": "extrude", "sketch": {}, "regions": [{{"sketch": {0}, "inside": [{}, {}]}}], "length": 2, "mode": "new_body"}}"#, s.0, p[0], p[1])));
        for _ in 0..8 {
            let (w, r) = (rng.between(30.0, 50.0), rng.between(2.0, 14.0));
            doc.set_parameter("w", w).unwrap();
            doc.set_parameter("r", r).unwrap();
            let volume = built(&mut doc);
            let expected = if (p[0] - 15.0).hypot(p[1] - 15.0) < r {
                inside += 1;
                2.0 * PI * r * r
            } else if p[0] < w {
                outside += 1;
                2.0 * (30.0 * w - PI * r * r)
            } else {
                none += 1;
                let step = volume.unwrap_err();
                assert!(why(&step).contains("is in no region of sketch f1. It has: r"), "{}", why(&step));
                assert_eq!((step.faults[0].sketch, step.faults[0].fault.reason), (Some(s), Reason::InNoRegion));
                continue;
            };
            let volume = volume.unwrap();
            assert!((volume - expected).abs() < 1e-6 * expected, "{volume} for {expected}");
        }
    }
    assert!(inside > 10 && outside > 10 && none > 5, "{inside} {outside} {none}");
}

#[test]
fn a_sketch_keeps_a_region_picked_by_a_point() {
    let (mut doc, s) = plate();
    let Op::ConstrainedSketch { plane, mut sketch } = doc.feature(s).unwrap().op.clone() else { panic!() };
    sketch.pick_regions_by(&[coreshape_sketch::RegionBy::Inside([15.0, 22.0])]);
    doc.edit(s, Op::ConstrainedSketch { plane, sketch }).unwrap();
    doc.with(Op::extrude(s, 0.0, 1.0, Mode::NewBody));
    assert!((built(&mut doc).unwrap() - (1200.0 - 25.0 * PI)).abs() < 1e-6);
    doc.set_parameter("r", 8.0).unwrap();
    assert!((built(&mut doc).unwrap() - 64.0 * PI).abs() < 1e-6);
    // Right on the circle.
    doc.set_parameter("r", 7.0).unwrap();
    let step = built(&mut doc).unwrap_err();
    assert_eq!(step.faults[0].to_json().to_text(), r#"{"sketch":1,"entities":[5],"pick":0,"reason":"on_a_boundary"}"#);
    assert!(why(&step).contains("is on a boundary"), "{}", why(&step));
}

#[test]
fn a_point_picks_a_region_the_edges_of_the_face_close() {
    // A line across the top of a box, `at` from its left edge.
    let mut doc = Document::new();
    doc.set_parameter("w", 40.0).unwrap();
    doc.with(op(r#"{"type": "solid", "shape": "box", "dx": "w", "dy": 20, "dz": 10, "mode": "new_body"}"#));
    let top = r#"{"origin": [0, 0, 10], "on_face": "f1:end"}"#;
    let s = doc.with(op(&format!(
        r#"{{"type": "constrained_sketch", "plane": {top}, "sketch": {{"format": "coreshape-sketch", "version": 1, "entities": [
        {{"id": 1, "type": "line", "start": [12, -5], "end": [12, 25]}}], "constraints": []}}}}"#
    )));
    let found = doc.sketch_arrangement_on_face(s).unwrap();
    // The point is on the part to the right of the line, wherever the box's corner is.
    let at = found.regions.iter().map(|r| r.contains([14.0, 3.0])).filter(|c| *c).count();
    assert_eq!(at, 1, "the sketch's origin isn't where this test has it");
    doc.with(op(&format!(r#"{{"type": "extrude", "sketch": {}, "regions": [{{"sketch": {0}, "inside": [14, 3], "imprint": true}}], "length": 5, "mode": "add"}}"#, s.0)));
    for w in [40.0, 30.0, 55.0, 16.0] {
        doc.set_parameter("w", w).unwrap();
        assert!((built(&mut doc).unwrap() - (w * 200.0 + (w - 12.0) * 100.0)).abs() < 1e-6, "{w}");
    }
    // Off the face now, where nothing is closed.
    doc.set_parameter("w", 13.0).unwrap();
    let step = built(&mut doc).unwrap_err();
    assert!(why(&step).contains("With the edges of its face it has: r"), "{}", why(&step));
    assert_eq!(step.faults[0].fault.reason, Reason::InNoRegion);
    // On the face's own edge.
    doc.set_parameter("w", 14.0).unwrap();
    let step = built(&mut doc).unwrap_err();
    assert!(why(&step).contains("along an edge of its face"), "{}", why(&step));
    assert_eq!(step.faults[0].fault.reason, Reason::OnABoundary);
}

#[test]
fn two_picks_of_one_region_are_refused_by_every_feature() {
    let id = {
        let (doc, s) = plate();
        doc.sketch_arrangement(s).unwrap().region_at([15.0, 15.0]).unwrap().id.name()
    };
    let twice = [r#"{"sketch": 1, "inside": [15, 15]}, {"sketch": 1, "inside": [16, 15]}"#.to_string(), format!(r#"{{"sketch": 1, "inside": [15, 15]}}, "{id}""#), r#"{"sketch": 1, "inside": [15, 15]}, {"sketch": 1, "inside": [15, 15]}"#.to_string()];
    let kinds = [
        r#"{"type": "extrude", "sketch": 1, "length": 3, "mode": "new_body", "regions": [@]}"#,
        r#"{"type": "extrude", "sketch": 1, "length": 3, "mode": "new_body", "thin": {"thickness": 1}, "regions": [@]}"#,
        r#"{"type": "revolve", "sketch": 1, "degrees": 90, "axis": {"point": [-50, 0, 0], "direction": [0, 1, 0]}, "mode": "new_body", "regions": [@]}"#,
        r#"{"type": "fill", "sketch": 1, "regions": [@]}"#,
    ];
    for kind in kinds {
        let (mut doc, _) = plate();
        // One is fine.
        let f = doc.with(op(&kind.replace('@', r#"{"sketch": 1, "inside": [15, 15]}"#)));
        assert!(doc.rebuild(None).failed.is_none(), "{kind}: {:?}", doc.rebuild(None).steps[1]);
        for picks in &twice {
            doc.edit(f, op(&kind.replace('@', picks))).unwrap();
            let step = built(&mut doc).unwrap_err();
            assert!(why(&step).contains(&format!("region {id} of sketch f1 is picked twice, by ")), "{kind}: {}", why(&step));
            assert_eq!(step.faults[0].fault.reason, Reason::PickedTwice);
        }
        // Two points in two regions are two regions.
        doc.edit(f, op(&kind.replace('@', r#"{"sketch": 1, "inside": [15, 15]}, {"sketch": 1, "inside": [30, 15]}"#))).unwrap();
        assert!(doc.rebuild(None).failed.is_none(), "{kind}");
    }
}

#[test]
fn a_lofts_section_can_be_a_region_by_a_point() {
    let (mut doc, _) = plate();
    let Op::ConstrainedSketch { mut plane, sketch } = doc.feature(FeatureId(1)).unwrap().op.clone() else { panic!() };
    plane.origin[2] = 6.0.into();
    doc.with(Op::ConstrainedSketch { plane, sketch });
    let loft = op(r#"{"type": "loft", "sections": [{"sketch": 1, "inside": [15, 15]}, {"sketch": 2, "inside": [15, 15]}], "mode": "new_body"}"#);
    doc.with(loft);
    assert!((built(&mut doc).unwrap() - 6.0 * 25.0 * PI).abs() < 1e-4);
    assert!(doc.save_text().contains("inside"));
}

#[test]
fn how_a_pick_is_written() {
    let extrude = |pick: &str| format!(r#"{{"type": "extrude", "sketch": 1, "length": 3, "mode": "new_body", "regions": [{pick}]}}"#);
    for bad in [r#"{"sketch": 1, "inside": [1, 2], "region": "r0123456789ab"}"#, r#"{"sketch": 1, "inside": ["w", 2]}"#, r#"{"sketch": 1, "inside": 4}"#, r#"{"sketch": 1}"#, r#"{"inside": [1, 2]}"#, r#"{"sketch": 1, "inside": [1, 2], "outside": 3}"#] {
        refused(&extrude(bad));
    }
    for good in [r#"{"sketch": 1, "inside": [12, 4]}"#, r#"{"sketch": 1, "inside": [-0.5, 4e-3], "imprint": true}"#] {
        let read = op(&extrude(good));
        let (mut doc, _) = plate();
        doc.with(read.clone());
        assert_eq!(Document::load_text(&doc.save_text()).unwrap().features()[1].op, read);
    }
}
