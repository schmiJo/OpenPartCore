//! Chamfers with two distances in a document: which face each is along, and that it stays so.

use coreshape_document::json::parse;
use coreshape::{mass_properties, validate};
use coreshape_document::*;

fn built(doc: &mut Document) -> f64 {
    let out = doc.rebuild(None);
    assert!(out.failed.is_none(), "{:?}", out.steps.last().map(|s| s.state.clone()));
    out.bodies.iter().map(|b| { validate(&b.body).unwrap(); mass_properties(&b.body).volume }).sum()
}

fn failed(doc: &mut Document) -> String {
    let out = doc.rebuild(None);
    match &out.steps[out.failed.expect("it was built")].state {
        StepState::Failed(why) => why.clone(),
        other => panic!("{other:?}"),
    }
}

fn loaded(chamfer: &str) -> Document {
    let chamfer = &chamfer[1..chamfer.len() - 1];
    let text = format!(
        r#"{{"format":"coreshape-document","version":1,"parameters":[{{"name":"w","value":"40"}},{{"name":"a","value":"4"}}],"next_id":4,"features":[
        {{"id":1,"name":"Block","type":"solid","shape":"box","dx":"w","dy":30,"dz":20,"mode":"new_body"}},
        {{"id":3,"name":"Chamfer",{chamfer}}}]}}"#
    );
    Document::from_json(&parse(&text).unwrap()).unwrap_or_else(|e| panic!("{e}"))
}

/// What a chamfer all round the top takes off, `wide` along the top and `deep` down the walls.
fn rim(w: f64, wide: f64, deep: f64) -> f64 {
    let area = |i: f64| (w - 2.0 * i) * (30.0 - 2.0 * i);
    w * 30.0 * deep - deep / 6.0 * (area(0.0) + 4.0 * area(wide / 2.0) + area(wide))
}

fn near(got: f64, want: f64) {
    assert!((got - want).abs() < 1e-6, "{got} for {want}");
}

#[test]
fn each_distance_keeps_its_face() {
    let with = |more: &str| loaded(&format!(r#"{{"type":"chamfer","edges":{{"on_face":"f1:end"}},"distance":"a","distance2":2{more}}}"#));
    let mut doc = with("");
    near(built(&mut doc), 24000.0 - rim(40.0, 4.0, 2.0));
    // Saved and read again it's the same, and it follows its dimensions, also past where one is the larger.
    let mut again = Document::from_json(&doc.to_json()).unwrap();
    assert_eq!(again.to_json().to_text(), doc.to_json().to_text());
    near(built(&mut again), 24000.0 - rim(40.0, 4.0, 2.0));
    for (w, a) in [("55", "1"), ("25", "7")] {
        doc.set_parameter("w", w).unwrap();
        doc.set_parameter("a", a).unwrap();
        let (w, a): (f64, f64) = (w.parse().unwrap(), a.parse().unwrap());
        near(built(&mut doc), w * 600.0 - rim(w, a, 2.0));
    }
    near(built(&mut with(r#","flip":true"#)), 24000.0 - rim(40.0, 2.0, 4.0));
    // All of them turned is the same as the two swapped.
    near(built(&mut with(r#","flipped":{"on_face":"f1:end"}"#)), 24000.0 - rim(40.0, 2.0, 4.0));
    near(built(&mut with(r#","flip":true,"flipped":{"on_face":"f1:end"}"#)), 24000.0 - rim(40.0, 4.0, 2.0));
}

#[test]
fn it_says_which_face_each_is_along() {
    let mut doc = loaded(r#"{"type":"chamfer","edges":{"on_face":"f1:end"},"distance":4,"distance2":2}"#);
    let edges = EdgeSelect::OnFace(FaceRef::parse("f1:end").unwrap());
    let one = EdgeSelect::Between(FaceRef::parse("f1:end").unwrap(), FaceRef::parse("f1:side.1").unwrap());
    let id = FeatureId(3);
    for flip in [false, true] {
        let sides = doc.chamfer_sides(&edges, flip, Some(&one), true, Some(id)).unwrap();
        assert_eq!(sides.len(), 4);
        for s in &sides {
            let turned = s.name.contains("side.1");
            let on_top = usize::from(flip != turned);
            assert_eq!(s.faces[on_top].1, "f1:end", "{s:?}");
            assert!(s.faces[1 - on_top].1.starts_with("f1:side."), "{s:?}");
        }
    }
    // One that isn't one of its edges.
    let bottom = EdgeSelect::OnFace(FaceRef::parse("f1:start").unwrap());
    assert!(doc.chamfer_sides(&one, false, Some(&bottom), true, Some(id)).unwrap_err().to_string().contains("the other way round"));
}

#[test]
fn a_query_picks_the_flipped_ones() {
    let mut doc = loaded(r#"{"type":"chamfer","edges":{"query":{"on":{"face":"f1:end"}},"count":[4,4]},"distance":4,"distance2":2,"flipped":{"query":{"on":{"face":"f1:end"}}}}"#);
    near(built(&mut doc), 24000.0 - rim(40.0, 2.0, 4.0));
}

#[test]
fn refusals() {
    let read = |chamfer: &str| Document::from_json(&parse(&format!(r#"{{"format":"coreshape-document","version":1,"parameters":[],"next_id":2,"features":[{{"id":1,"name":"C",{chamfer}}}]}}"#)).unwrap()).err().map(|e| e.to_string());
    for more in [r#""flip":true"#, r#""flipped":"all""#] {
        let why = read(&format!(r#""type":"chamfer","edges":"all","distance":4,{more}"#)).unwrap();
        assert!(why.contains("distance2"), "{why}");
    }
    let why = failed(&mut loaded(r#"{"type":"chamfer","edges":{"on_face":"f1:end"},"distance":2,"distance2":25}"#));
    assert!(why.contains("isn't that wide"), "{why}");
    let why = failed(&mut loaded(r#"{"type":"chamfer","edges":{"on_face":"f1:end"},"distance":2,"distance2":3,"flipped":{"on_face":"f1:start"}}"#));
    assert!(why.contains("the other way round"), "{why}");
}
