//! Flat faces of parts as a loft's sections, and flat sides of a loft along guides as planes.

use coreshape::*;
use coreshape_document::json::parse;
use coreshape_document::*;

fn doc(features: &str) -> Result<Document> {
    Document::from_json(&parse(&format!(r#"{{"format":"coreshape-document","version":1,"next_id":90,"parameters":[{{"name":"gap","value":30}}],"features":[{features}]}}"#)).unwrap())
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
    match &o.steps[o.failed.expect("it should have failed")].state {
        StepState::Failed(why) => why.clone(),
        other => panic!("{other:?}"),
    }
}

fn near(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} isn't {b}");
}

fn volume(o: &Outcome) -> f64 {
    o.bodies.iter().map(|b| mass_properties(&b.body).volume).sum()
}

/// A sketch at a height and what's extruded from it.
fn block(sketch: u32, id: u32, z: &str, outline: &str, length: f64) -> String {
    format!(
        r#"{{"id":{sketch},"name":"S{sketch}","type":"sketch","plane":{{"origin":[0,0,{z}],"z":[0,0,1],"x":[1,0,0]}},"regions":[{outline}]}},
        {{"id":{id},"name":"B{id}","type":"extrude","sketch":{sketch},"length":{length},"mode":"new_body"}}"#
    )
}

fn rect(w: f64, h: f64, hole: f64) -> String {
    let holes = if hole > 0.0 { format!(r#","holes":[{{"type":"circle","r":{hole}}}]"#) } else { String::new() };
    format!(r#"{{"outer":{{"type":"rect","w":{w},"h":{h},"x":{},"y":{}}}{holes}}}"#, -w / 2.0, -h / 2.0)
}

fn loft(rest: &str) -> String {
    format!(r#"{{"id":50,"name":"Loft","type":"loft",{rest}}}"#)
}

/// Between two blocks one above the other, whose faces look at each other. The gap is a parameter.
fn between(hole: f64, rest: &str) -> String {
    format!("{},{},{}", block(1, 2, "0", &rect(40.0, 30.0, hole), 5.0), block(3, 4, r#""gap""#, &rect(20.0, 15.0, hole), 5.0), loft(rest))
}

/// A frustum's volume between rectangles in one proportion.
fn frustum(h: f64) -> f64 {
    h / 3.0 * (1200.0 + 300.0 + 600.0)
}

#[test]
fn a_loft_goes_from_face_to_face_and_follows_them() {
    let blocks = 5.0 * (1200.0 + 300.0);
    let mut d = doc(&between(0.0, r#""sections":[{"face":"f2:end"},{"face":"f4:start"}],"mode":"new_body""#)).unwrap();
    near(volume(&ok(&mut d)), blocks + frustum(25.0), 1e-8, "a part of its own");
    d.set_parameter("gap", 45.0).unwrap();
    near(volume(&ok(&mut d)), blocks + frustum(40.0), 1e-8, "with the upper one moved");
    // Joined to both, it's one part, and it's written and read back the same.
    let mut d = doc(&between(0.0, r#""sections":[{"face":"f2:end"},{"face":"f4:start"}],"mode":"add""#)).unwrap();
    let o = ok(&mut d);
    assert_eq!(o.bodies.len(), 1);
    near(volume(&o), blocks + frustum(25.0), 1e-8, "joined");
    let text = d.to_json().to_text();
    assert!(text.contains(r#""face""#));
    assert_eq!(Document::from_json(&parse(&text).unwrap()).unwrap().to_json().to_text(), text);
}

#[test]
fn a_face_goes_with_its_holes_and_with_a_sketch() {
    let hole = std::f64::consts::PI * 9.0;
    let blocks = 5.0 * (1200.0 + 300.0 - 2.0 * hole);
    let mut d = doc(&between(3.0, r#""sections":[{"face":"f2:end"},{"face":"f4:start"}],"mode":"add""#)).unwrap();
    near(volume(&ok(&mut d)), blocks + frustum(25.0) - 25.0 * hole, 1e-7, "a hole all the way through");
    // From the face to the other's sketch, the other way round, and to a point.
    for sections in [r#"[{"face":"f2:end"},3]"#, r#"[3,{"face":"f2:end"}]"#] {
        let mut d = doc(&between(0.0, &format!(r#""sections":{sections},"mode":"new_body""#))).unwrap();
        near(volume(&ok(&mut d)), 7500.0 + frustum(25.0), 1e-8, sections);
    }
    let mut d = doc(&between(0.0, r#""sections":[{"face":"f4:end"}],"to":[0,0,65],"mode":"add""#)).unwrap();
    near(volume(&ok(&mut d)), 7500.0 + 300.0 * 30.0 / 3.0, 1e-8, "to a point");
    // Starts say what goes with what, as for sketches: half a turn is refused as crossing or comes out the same size.
    let mut d = doc(&between(0.0, r#""sections":[{"face":"f2:end","start":[20,15,5]},{"face":"f4:start","start":[10,7.5,30]}],"mode":"new_body""#)).unwrap();
    near(volume(&ok(&mut d)), 7500.0 + frustum(25.0), 1e-8, "with starts");
}

#[test]
fn a_lofts_sides_are_named_by_what_is_across_the_faces_edges() {
    let mut d = doc(&between(0.0, r#""sections":[{"face":"f2:end"},{"face":"f4:start"}],"mode":"new_body""#)).unwrap();
    let o = ok(&mut d);
    let made = &o.bodies.iter().find(|b| b.id.feature == FeatureId(50)).unwrap().body;
    let keys: Vec<String> = face_keys(made).iter().map(FaceKey::text).collect();
    let mut different = keys.clone();
    different.sort();
    different.dedup();
    assert_eq!((keys.len(), different.len()), (6, 6), "{keys:?}");
    for side in ["f2:side.0", "f2:side.1", "f2:side.2", "f2:side.3"] {
        assert_eq!(keys.iter().filter(|k| k.contains(side)).count(), 1, "{side} in {keys:?}");
    }
}

#[test]
fn faces_a_loft_cannot_go_through_are_refused() {
    let on_side = |outline: &str| {
        let text = format!("{},{}", block(1, 2, "0", outline, 5.0), loft(r#""sections":[{"face":"f2:side.1"}],"to":[0,0,60],"mode":"new_body""#));
        failure(&mut doc(&text.replace("side.1", if outline.contains("circle") { "side.0" } else { "side.1" })).unwrap())
    };
    let why = on_side(r#"{"outer":{"type":"path","start":[0,-10],"moves":[{"line_to":[0,10]},{"arc_to":[0,-10],"center":[0,0],"ccw":true}]}}"#);
    assert!(why.contains("can't be a loft's section"), "{why}");
    // A whole cylinder's side is two faces.
    let why = on_side(r#"{"outer":{"type":"circle","r":10}}"#);
    assert!(why.contains("2 are called f2:side.0"), "{why}");
    let why = failure(&mut doc(&between(0.0, r#""sections":[{"face":"f2:end"},{"face":"f4:start"}],"thin":{"thickness":1},"mode":"new_body""#)).unwrap());
    assert!(why.contains("can't take a part's face"), "{why}");
    let why = failure(&mut doc(&between(0.0, r#""sections":[{"face":"f2:side.9"},{"face":"f4:start"}],"mode":"new_body""#)).unwrap());
    assert!(why.contains("side 9"), "{why}");
    assert!(doc(&between(0.0, r#""sections":[{"face":"f2:end","region":"r1"},3],"mode":"add""#)).is_err());
}

/// Along an arc every side carries the arc's weights, and the two it doesn't bend are still flat.
#[test]
fn flat_sides_along_an_arc_are_planes() {
    let sketch = |id: u32, z: f64| format!(r#"{{"id":{id},"name":"S","type":"sketch","plane":{{"origin":[0,0,{z}],"z":[0,0,1],"x":[1,0,0]}},"regions":[{}]}}"#, rect(40.0, 30.0, 0.0));
    let guide = r#"{"id":9,"name":"G","type":"sketch","plane":{"origin":[0,0,0],"z":[0,-1,0],"x":[1,0,0]},"regions":[{"outer":{"type":"open_path","start":[20,0],"moves":[{"arc_to":[20,30],"center":[0,15],"ccw":true}]}}]}"#;
    let text = format!("{},{},{guide},{}", sketch(1, 0.0), sketch(2, 30.0), loft(r#""sections":[1,2],"guides":[9],"mode":"new_body""#));
    let mut d = doc(&text).unwrap();
    let o = ok(&mut d);
    // The far side goes along with the bent one, so every slice is as wide as the sections.
    near(volume(&o), 40.0 * 30.0 * 30.0, 1e-7, "bent");
    let flat = o.bodies[0].body.faces.iter().filter(|f| matches!(f.surface, Surface::Plane(_))).count();
    assert_eq!(flat, 4, "both caps and both flat sides");
}
