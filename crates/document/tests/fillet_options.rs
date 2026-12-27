//! What a fillet in a document can have beside one radius along whole edges.

use coreshape::{mass_properties, validate};
use coreshape_document::json::parse;
use coreshape_document::*;
use std::f64::consts::PI;

fn read(fillet: &str) -> Result<Document, coreshape::Error> {
    let text = format!(
        r#"{{"format":"coreshape-document","version":1,"parameters":[{{"name":"w","value":"3"}}],"next_id":4,"features":[
        {{"id":1,"name":"Block","type":"solid","shape":"box","dx":40,"dy":30,"dz":20,"mode":"new_body"}},
        {{"id":3,"name":"Fillet","type":"fillet",{fillet}}}]}}"#
    );
    Document::from_json(&parse(&text).unwrap())
}

fn built(doc: &mut Document) -> f64 {
    let out = doc.rebuild(None);
    assert!(out.failed.is_none(), "{:?}", out.steps.last().map(|s| s.state.clone()));
    out.bodies.iter().map(|b| { validate(&b.body).unwrap(); mass_properties(&b.body).volume }).sum()
}

fn near(got: f64, want: f64) {
    assert!((got - want).abs() < 1e-6, "{got} for {want}");
}

#[test]
fn a_width_in_place_of_a_radius() {
    let mut doc = read(r#""edges":{"between":["f1:end","f1:side.0"]},"width":"w""#).unwrap();
    // On a square edge, a round w wide has a radius of w over the root of 2.
    let taken = |w: f64| w * w / 2.0 * (1.0 - PI / 4.0) * 40.0;
    near(built(&mut doc), 24000.0 - taken(3.0));
    let mut again = Document::from_json(&doc.to_json()).unwrap();
    assert_eq!(again.to_json().to_text(), doc.to_json().to_text());
    again.set_parameter("w", "5").unwrap();
    near(built(&mut again), 24000.0 - taken(5.0));
    let why = read(r#""edges":"all","width":3,"radius":2"#).err().unwrap().to_string();
    assert!(why.contains("not both"), "{why}");
    assert!(read(r#""edges":"all""#).err().unwrap().to_string().contains("radius"));
}

#[test]
fn part_of_an_edge() {
    let taken = |r: f64, long: f64| r * r * (1.0 - PI / 4.0) * long;
    let with = |part: &str| read(&format!(r#""edges":{{"between":["f1:end","f1:side.0"]}},"radius":"w","part":{part}"#));
    for (part, long) in [
        (r#"{"from":0.25,"to":0.75}"#, 20.0),
        (r#"{"from":{"from_start":"w"},"to":{"from_end":7}}"#, 30.0),
        (r#"{"from":0,"to":{"from_start":12},"start":[40,0,20]}"#, 12.0),
    ] {
        let mut doc = with(part).unwrap_or_else(|e| panic!("{part}: {e}"));
        near(built(&mut doc), 24000.0 - taken(3.0, long));
        let mut again = Document::from_json(&doc.to_json()).unwrap();
        assert_eq!(again.to_json().to_text(), doc.to_json().to_text());
        near(built(&mut again), 24000.0 - taken(3.0, long));
    }
    // It follows its dimensions, the place along the edge as well as the radius.
    let mut doc = with(r#"{"from":{"from_start":"w"},"to":{"from_end":7}}"#).unwrap();
    doc.set_parameter("w", "5").unwrap();
    near(built(&mut doc), 24000.0 - taken(5.0, 28.0));
    for (fillet, said) in [
        (r#""edges":"all","width":3,"part":{"from":0,"to":0.5}"#, "width"),
        (r#""edges":"all","radius":3,"propagate":false,"part":{"from":0,"to":0.5}"#, "propagate"),
        (r#""edges":"all","radius":3,"part":{"from":0}"#, "to"),
        (r#""edges":"all","radius":3,"part":{"from":0,"to":{"mm":5}}"#, "from_start"),
        (r#""edges":"all","radius":3,"part":{"from":0,"to":1,"at":2}"#, "at"),
    ] {
        let why = read(fillet).err().unwrap().to_string();
        assert!(why.contains(said), "{why}");
    }
}
