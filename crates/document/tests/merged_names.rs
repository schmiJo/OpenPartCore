//! A wall drawn as several lines in a row becomes one face at the next Boolean, and goes by the first line's name. What was
//! picked by another line's name still finds it.

use coreshape::{mass_properties, Body};
use coreshape_document::*;

/// A block 10 by 6 by 4 whose near side is two lines, meeting at (5, `bend`), with a boss on top at a later step.
fn block(bend: f64) -> Document {
    let mut doc = Document::new();
    doc.set_parameter("bend", bend).unwrap();
    add(&mut doc, r#"{"type": "sketch", "regions": [{"outer": {"type": "polygon", "points": [[0, 0], [5, "bend"], [10, 0], [10, 6], [0, 6]]}}]}"#);
    add(&mut doc, r#"{"type": "extrude", "sketch": 1, "length": 4, "mode": "add"}"#);
    add(&mut doc, r#"{"type": "solid", "shape": "box", "dx": 2, "dy": 2, "dz": 3, "at": {"origin": [4, 3, 2]}, "mode": "add"}"#);
    doc
}

fn add(doc: &mut Document, text: &str) -> FeatureId {
    doc.add(read_op(&json::parse(text).unwrap(), &[]).unwrap_or_else(|e| panic!("{text}: {e}"))).unwrap()
}

fn built(doc: &mut Document) -> std::sync::Arc<Body> {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    o.body.unwrap()
}

fn volume(doc: &mut Document) -> f64 {
    mass_properties(&built(doc)).volume
}

fn refusal(doc: &mut Document) -> String {
    let o = doc.rebuild(None);
    match &o.steps[o.failed.expect("it should have been refused")].state {
        StepState::Failed(why) => why.clone(),
        other => panic!("{other:?}"),
    }
}

/// Features that pick a wall, by the name put in for `W`.
const PICKS: [&str; 6] = [
    r#"{"type": "fillet", "edges": {"between": ["W", "f2:end"]}, "radius": 1}"#,
    r#"{"type": "chamfer", "edges": {"any": [{"between": ["W", "f2:end"]}, {"between": ["f2:side.2", "f2:end"]}]}, "distance": 0.5}"#,
    r#"{"type": "fillet", "edges": {"on_face": "W"}, "radius": 0.5}"#,
    r#"{"type": "shell", "open": ["W"], "thickness": 0.5}"#,
    r#"{"type": "draft", "faces": ["W"], "neutral": "f2:start", "degrees": 5}"#,
    r#"{"type": "extrude", "faces": ["W"], "length": 2, "mode": "add"}"#,
];

#[test]
fn a_wall_is_found_by_each_of_its_lines() {
    let walls = |b: &Body| b.faces.iter().filter(|f| f.outward_normal(b.coedge_point(f.loops[0][0], 0.5)).y < -0.99 && f.tag.feature == 2).count();
    assert_eq!(walls(&built(&mut block(0.0))), 1, "the two are one face");
    for pick in PICKS {
        let with = |name: &str| {
            let mut doc = block(0.0);
            add(&mut doc, &pick.replace('W', name));
            doc
        };
        let (mut by_first, mut by_second) = (with("f2:side.0"), with("f2:side.1"));
        let (a, b) = (volume(&mut by_first), volume(&mut by_second));
        assert!((a - b).abs() < 1e-9 && (a - volume(&mut block(0.0))).abs() > 1e-3, "{pick}: {a} and {b}");
        // As it's saved and read back, it still does.
        assert_eq!(volume(&mut Document::load_text(&by_second.save_text()).unwrap()), b, "{pick}");
    }
}

#[test]
fn a_name_that_still_has_a_face_means_that_face_alone() {
    // Bent, the two walls stay two, each with an edge of its own, alike as the block is the same from either side.
    let rounded = |bend: f64, walls: &[&str]| {
        let mut doc = block(bend);
        let before = volume(&mut doc);
        let edges: Vec<String> = walls.iter().map(|w| format!(r#"{{"between": ["{w}", "f2:end"]}}"#)).collect();
        add(&mut doc, &format!(r#"{{"type": "fillet", "edges": {{"any": [{}]}}, "radius": 1}}"#, edges.join(", ")));
        before - volume(&mut doc)
    };
    let (first, second, both) = (rounded(-0.5, &["f2:side.0"]), rounded(-0.5, &["f2:side.1"]), rounded(-0.5, &["f2:side.0", "f2:side.1"]));
    assert!((first - second).abs() < 1e-6 && both - first > 0.5, "{first}, {second} and {both}");
    // Once they're in line the whole edge is rounded by either name, as it's one: 1 - pi/4 square millimetres along 10.
    for walls in [&["f2:side.0"][..], &["f2:side.1"], &["f2:side.0", "f2:side.1"]] {
        let whole = rounded(0.0, walls);
        assert!((whole - 10.0 * (1.0 - std::f64::consts::FRAC_PI_4)).abs() < 1e-6, "{walls:?}: {whole}");
    }
}

#[test]
fn the_edge_between_walls_that_became_one_is_gone() {
    let mut doc = block(0.0);
    add(&mut doc, r#"{"type": "fillet", "edges": {"between": ["f2:side.0", "f2:side.1"]}, "radius": 1}"#);
    assert!(refusal(&mut doc).contains("no longer exist"));
    // So is a face that was never there.
    let mut doc = block(0.0);
    add(&mut doc, &PICKS[0].replace('W', "f2:side.9"));
    assert!(refusal(&mut doc).contains("no longer exist"));
}

#[test]
fn a_part_kept_as_bytes_keeps_the_other_names() {
    let mut doc = block(0.0);
    doc.keep_step_keys(true);
    let first = built(&mut doc);
    let mut again = Document::load_text(&doc.save_text()).unwrap();
    again.keep_step_keys(true);
    for s in doc.step_sources("a build").iter().filter(|s| s.key.is_some()) {
        again.offer_step(SavedStep::new(doc.saved_step(s.feature, "a build").unwrap(), "a build").unwrap());
    }
    assert!(coreshape::saved::body_bits(&built(&mut again)) == coreshape::saved::body_bits(&first));
    assert!(again.step_sources("a build").iter().any(|s| s.from == StepFrom::Saved), "none was taken");
    for d in [&mut doc, &mut again] {
        add(d, &PICKS[0].replace('W', "f2:side.1"));
    }
    assert_eq!(volume(&mut doc), volume(&mut again));
}
