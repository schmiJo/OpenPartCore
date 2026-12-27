//! Switching how an open document's parts are measured.

use coreshape::saved::body_bits;
use coreshape::{mass_properties, measured, Measuring};
use coreshape_document::json::{self, Value};
use coreshape_mcp::{Session, StepFrom};
use std::path::PathBuf;

fn call(s: &mut Session, name: &str, args: &str) -> String {
    let v = s.call_safely(name, &json::parse(args).unwrap());
    let text: String = v.get("content").and_then(Value::as_array).unwrap().iter().filter_map(|c| c.get("text")?.as_str()).collect();
    assert_eq!(v.get("isError"), Some(&Value::Bool(false)), "{text}");
    text
}

/// A hollowed loft and a block.
fn studio(way: Option<Measuring>) -> Session {
    let mut s = Session::new(PathBuf::from("."));
    s.set_build("a");
    if let Some(way) = way {
        s.set_measuring(way);
    }
    for feature in [
        r#"{"type":"sketch","regions":[{"outer":{"type":"ellipse","rx":18,"ry":13}}]}"#,
        r#"{"type":"sketch","plane":{"origin":[0,0,30],"z":[0,0,1],"x":[1,0,0]},"regions":[{"outer":{"type":"ellipse","rx":16,"ry":14}}]}"#,
        r#"{"type":"sketch","plane":{"origin":[0,0,60],"z":[0,0,1],"x":[1,0,0]},"regions":[{"outer":{"type":"ellipse","rx":19,"ry":13}}]}"#,
        r#"{"type":"loft","sections":[1,2,3]}"#,
        r#"{"type":"shell","open":[],"thickness":2}"#,
        r#"{"type":"sketch","regions":[{"outer":{"type":"rect","x":40,"w":10,"h":10}}]}"#,
        r#"{"type":"extrude","sketch":6,"length":5,"mode":"new_body"}"#,
    ] {
        call(&mut s, "feature_add", &format!(r#"{{"feature":{feature}}}"#));
    }
    s
}

fn looks(s: &mut Session) -> (String, Vec<coreshape_mcp::FlatMesh>) {
    let names: Vec<String> = s.outcome().bodies.iter().map(|b| b.id.text()).collect();
    (call(s, "bodies_list", "{}"), names.iter().map(|n| (*s.part_mesh(n, None, false).unwrap()).clone()).collect())
}

#[test]
fn switching_measures_again_and_builds_nothing() {
    let mut s = studio(None);
    assert_eq!(s.measuring(), Measuring::Quick);
    let quick = looks(&mut s);
    let built: Vec<_> = s.outcome().bodies.iter().map(|b| b.body.clone()).collect();
    let keys = |s: &Session| s.step_sources().into_iter().map(|x| x.key).collect::<Vec<_>>();
    let had = keys(&s);

    s.set_measuring(Measuring::AsBefore);
    let before = looks(&mut s);
    // The very same bodies, under the same keys, and what the kernel says when it isn't asked for either way.
    assert!(s.outcome().bodies.iter().zip(&built).all(|(b, was)| std::sync::Arc::ptr_eq(&b.body, was)));
    assert_eq!(keys(&s), had);
    for way in [Measuring::Quick, Measuring::AsBefore] {
        s.set_measuring(way);
        let want = measured(way, || mass_properties(&built[0])).volume;
        let list = json::parse(&call(&mut s, "bodies_list", "{}")).unwrap();
        let first = list.as_array().map(|l| l[0].clone()).or_else(|| list.get("bodies").and_then(Value::as_array).map(|l| l[0].clone())).unwrap();
        // It's told to six places.
        assert!((first.get("volume").and_then(Value::as_f64).unwrap() - want).abs() <= 5.1e-7, "{way:?}: {want}");
    }
    s.set_measuring(Measuring::Quick);
    assert!(looks(&mut s) == quick);
    s.set_measuring(Measuring::AsBefore);
    assert!(looks(&mut s) == before);

    // Built with the switch the other way, it's the same part, and a step saved by either is the other's.
    let mut other = studio(Some(Measuring::AsBefore));
    assert!(other.outcome().bodies.iter().zip(&built).all(|(b, was)| body_bits(&b.body) == body_bits(was)));
    assert_eq!(keys(&other), had);
    let shell = s.step_sources().into_iter().filter(|x| x.from == StepFrom::Built).nth(1).unwrap().feature;
    let bytes = other.saved_step(shell).unwrap();
    let text = s.document().save_text();
    let mut third = Session::new(PathBuf::from("."));
    third.set_build("a");
    third.offer_saved_step(bytes).unwrap();
    call(&mut third, "document_open", &Value::obj(vec![("text", Value::str(text.as_str()))]).to_text());
    assert_eq!(third.step_sources().iter().filter(|x| matches!(x.from, StepFrom::Saved)).count(), 1);
    assert!(looks(&mut third) == quick);
}

/// Each face's surface type and area, as `faces_list` gives them.
fn areas(features: &[&str]) -> Vec<(String, f64)> {
    let mut s = Session::new(PathBuf::from("."));
    for f in features {
        call(&mut s, "feature_add", &format!(r#"{{"feature":{f}}}"#));
    }
    let list = json::parse(&call(&mut s, "faces_list", "{}")).unwrap();
    let mut out: Vec<(String, f64)> = list.as_array().unwrap().iter().map(|f| (f.get("surface").and_then(Value::as_str).unwrap().to_string(), f.get("area").and_then(Value::as_f64).unwrap())).collect();
    out.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
    out
}

fn same(got: &[(String, f64)], mut want: Vec<(&str, f64)>) {
    want.sort_by(|a, b| a.0.cmp(b.0).then(a.1.total_cmp(&b.1)));
    assert_eq!(got.len(), want.len(), "{got:?}");
    for ((kind, area), (k, a)) in got.iter().zip(want) {
        // It's written to six places.
        assert!(kind == k && (area - a).abs() < 1e-5, "{kind} {area} for {k} {a}: {got:?}");
    }
}

#[test]
fn a_faces_area_is_its_own_and_not_its_facets() {
    use std::f64::consts::PI;
    // A plate with round corners and a hole.
    let plate = areas(&[
        r#"{"type":"sketch","regions":[{"outer":{"type":"rounded_rect","w":80,"h":50,"r":6},"holes":[{"type":"circle","r":10}]}]}"#,
        r#"{"type":"extrude","sketch":1,"length":5}"#,
    ]);
    let top = 80.0 * 50.0 - (4.0 - PI) * 36.0 - PI * 100.0;
    let bore: f64 = plate.iter().filter(|f| f.0 == "cylinder" && f.1 > 50.0).map(|f| f.1).sum();
    assert!((bore - 2.0 * PI * 10.0 * 5.0).abs() < 1e-5, "{plate:?}");
    let rest: Vec<(String, f64)> = plate.into_iter().filter(|f| f.0 != "cylinder" || f.1 <= 50.0).collect();
    let corner = PI / 2.0 * 6.0 * 5.0;
    same(&rest, [vec![("cylinder", corner); 4], vec![("plane", 68.0 * 5.0); 2], vec![("plane", 38.0 * 5.0); 2], vec![("plane", top); 2]].concat());

    // A cylinder of radius 10 with its top edge rounded by 3 and its bottom one bevelled by 2.
    let turned = areas(&[
        r#"{"type":"sketch","regions":[{"outer":{"type":"circle","r":10}}]}"#,
        r#"{"type":"extrude","sketch":1,"length":20}"#,
        r#"{"type":"fillet","edges":{"on_face":"f2:end"},"radius":3}"#,
        r#"{"type":"chamfer","edges":{"on_face":"f2:start"},"distance":2}"#,
    ]);
    let of = |kind: &str| turned.iter().filter(|f| f.0 == kind).map(|f| f.1).sum::<f64>();
    for (kind, want) in [
        ("plane", PI * (49.0 + 64.0)),
        ("cylinder", 2.0 * PI * 10.0 * 15.0),
        ("cone", PI * 18.0 * 8f64.sqrt()),
        ("torus", 2.0 * PI * 3.0 * (7.0 * PI / 2.0 + 3.0)),
    ] {
        assert!((of(kind) - want).abs() < 1e-5, "{kind}: {} for {want}, {turned:?}", of(kind));
    }

    // A ball, whose face can have no edge that isn't a seam.
    let ball = areas(&[
        r#"{"type":"sketch","regions":[{"outer":{"type":"path","start":[0,-7],"moves":[{"arc_to":[0,7],"center":[0,0],"ccw":true},{"line_to":[0,-7]}]}}]}"#,
        r#"{"type":"revolve","sketch":1,"axis":{"point":[0,0],"direction":[0,1]}}"#,
    ]);
    assert!((ball.iter().map(|f| f.1).sum::<f64>() - 4.0 * PI * 49.0).abs() < 1e-5, "{ball:?}");
}
