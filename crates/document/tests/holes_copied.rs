//! The list of holes when they're copied, moved, scaled, or taken away: each entry is held against the bore it names.

use coreshape::*;
use coreshape_document::*;

fn feature(doc: &mut Document, text: &str) -> FeatureId {
    doc.add(read_op(&json::parse(text).unwrap(), &["bodies"]).unwrap_or_else(|e| panic!("{text}: {e}"))).unwrap()
}

/// Rebuilds, and checks each hole's axis and direction against its own bore face.
fn holes(doc: &mut Document, count: usize) -> Outcome {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    assert_eq!(o.holes.len(), count, "{:?}", o.holes);
    let whole = o.body.as_ref().unwrap();
    validate(whole).unwrap();
    let mut keys: Vec<String> = Vec::new();
    for (h, key) in o.holes.iter().zip(o.hole_keys()) {
        let faces = find_faces(whole, &key);
        assert!(!faces.is_empty(), "no face {}", key.text());
        for f in faces {
            let Surface::Cylinder { frame, .. } = &whole.faces[f].surface else { panic!("a bore is round") };
            let d = h.start - frame.origin;
            assert!((d - frame.z * d.dot(frame.z)).norm() < 1e-9, "{} is off its axis", key.text());
            assert!((h.direction.dot(frame.z).abs() - 1.0).abs() < 1e-12);
            // It goes in: the middle of the bore is ahead of where it starts.
            let b = whole.face_aabb(f);
            assert!(((b.min + b.max) * 0.5 - h.start).dot(h.direction) > 0.0);
        }
        keys.push(key.text());
    }
    keys.sort();
    keys.dedup();
    assert_eq!(keys.len(), count, "each has a key of its own: {keys:?}");
    o
}

fn plate() -> Document {
    let mut doc = Document::new();
    feature(&mut doc, r#"{"type":"solid","shape":"box","dx":60,"dy":60,"dz":10}"#);
    feature(&mut doc, r#"{"type":"hole","plane":"f1:end","points":[[10,10]],"size":"M4","tapped":{"depth":6},"end":"blind","depth":8}"#);
    doc
}

const ROUND: &str = r#"{"type":"pattern","of":[2],"center":[30,30,0],"axis":[0,0,1],"count":4,"degrees":360}"#;

#[test]
fn a_pattern_of_a_hole_lists_every_copy() {
    let mut doc = plate();
    feature(&mut doc, ROUND);
    let o = holes(&mut doc, 4);
    for (h, at) in o.holes.iter().zip([[10.0, 10.0], [50.0, 10.0], [50.0, 50.0], [10.0, 50.0]]) {
        assert!((h.start - v3(at[0], at[1], 10.0)).norm() < 1e-9, "{:?}", h.start);
        assert_eq!((&h.text, &h.thread), (&o.holes[0].text, &o.holes[0].thread));
        assert!(h.thread.is_some());
    }
    assert_eq!(o.hole_keys().iter().map(FaceKey::text).collect::<Vec<_>>(), ["f2:bore.0@f3.0", "f2:bore.0@f3.1", "f2:bore.0@f3.2", "f2:bore.0@f3.3"]);
    // Nothing changed, so everything's taken from before, and the list is the same.
    assert_eq!(holes(&mut doc, 4).holes, o.holes);
}

#[test]
fn copies_of_copies_mirrors_and_whole_bodies_list_theirs() {
    let mut doc = plate();
    feature(&mut doc, r#"{"type":"pattern","of":[2],"direction":[1,0,0],"spacing":15,"count":2}"#);
    feature(&mut doc, r#"{"type":"mirror","of":[2,3],"point":[0,30,0],"normal":[0,1,0]}"#);
    holes(&mut doc, 4);
    // The whole plate, mirrored in its own side.
    feature(&mut doc, r#"{"type":"mirror","point":[60,0,0],"normal":[1,0,0]}"#);
    let o = holes(&mut doc, 8);
    assert!((o.holes[4].start - v3(110.0, 10.0, 10.0)).norm() < 1e-9, "{:?}", o.holes[4].start);
}

#[test]
fn a_copy_that_cuts_nothing_is_no_hole() {
    let mut doc = plate();
    feature(&mut doc, r#"{"type":"pattern","of":[2],"direction":[1,0,0],"spacing":30,"count":3}"#);
    holes(&mut doc, 2);
}

#[test]
fn holes_go_where_their_body_goes() {
    let mut doc = plate();
    feature(&mut doc, ROUND);
    feature(&mut doc, r#"{"type":"transform","motion":{"type":"rotate","point":[0,0,0],"axis":[1,0,0],"degrees":90}}"#);
    let o = holes(&mut doc, 4);
    assert!((o.holes[0].direction - v3(0.0, 1.0, 0.0)).norm() < 1e-9, "{:?}", o.holes[0].direction);
    // A copy leaves them there as well.
    feature(&mut doc, r#"{"type":"transform","motion":{"type":"translate","by":[100,0,0]},"copy":true}"#);
    holes(&mut doc, 8);
}

#[test]
fn a_hole_through_two_parts_is_in_both_places_once_one_moves() {
    let mut doc = Document::new();
    feature(&mut doc, r#"{"type":"solid","shape":"box","dx":20,"dy":20,"dz":10,"mode":"new_body"}"#);
    feature(&mut doc, r#"{"type":"solid","shape":"box","dx":20,"dy":20,"dz":10,"at":{"origin":[0,0,-10]},"mode":"new_body"}"#);
    feature(&mut doc, r#"{"type":"hole","plane":"f1:end","points":[[10,10]],"diameter":5,"end":"through_all"}"#);
    let one = doc.rebuild(None);
    assert_eq!((one.failed, one.holes.len()), (None, 1));
    let id = feature(&mut doc, r#"{"type":"transform","motion":{"type":"translate","by":[50,0,0]}}"#);
    // Both moved: one hole still.
    assert_eq!(doc.rebuild(None).holes.len(), 1);
    doc.set_scope(id, vec![BodyId::parse("f1").unwrap()]).unwrap();
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    let mut x: Vec<f64> = o.holes.iter().map(|h| h.start.x).collect();
    x.sort_by(f64::total_cmp);
    assert_eq!(x, [10.0, 60.0]);
}

#[test]
fn a_hole_thats_gone_or_scaled_isnt_listed() {
    let mut doc = plate();
    feature(&mut doc, r#"{"type":"hole","plane":"f1:end","points":[[40,40]],"diameter":5,"end":"through_all"}"#);
    holes(&mut doc, 2);
    // Drilled out wider, all the way.
    feature(&mut doc, r#"{"type":"solid","shape":"box","dx":20,"dy":20,"dz":10,"at":{"origin":[30,30,0]},"mode":"remove"}"#);
    holes(&mut doc, 1);
    feature(&mut doc, r#"{"type":"transform","motion":{"type":"scale","factor":2}}"#);
    let o = doc.rebuild(None);
    assert_eq!((o.failed, o.holes.len()), (None, 0), "{:?}", o.steps);
}
