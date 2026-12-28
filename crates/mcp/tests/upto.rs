//! Changes that build only up to a feature, as an app makes while a value is dragged.

use coreshape::saved::body_sum;
use coreshape_document::json::{self, Value};
use coreshape_mcp::Session;
use std::path::PathBuf;

fn session() -> Session {
    Session::new(PathBuf::from("."))
}

fn v(text: &str) -> Value {
    json::parse(text).unwrap_or_else(|e| panic!("{e:?}: {text}"))
}

fn is_error(answer: &Value) -> bool {
    answer.get("isError") == Some(&Value::Bool(true))
}

fn call(s: &mut Session, name: &str, args: &str) {
    let answer = s.call_safely(name, &v(args));
    assert!(!is_error(&answer), "{}", answer.to_text());
}

/// A free-form part as a STEP file.
fn file() -> String {
    let mut s = session();
    for args in [
        r#"{"feature": {"type": "sketch", "plane": {"origin": [80, 0, 0], "z": [0, 0, 1], "x": [1, 0, 0]}, "regions": [{"outer": {"type": "rect", "x": -9, "y": -7, "w": 18, "h": 14}}]}}"#,
        r#"{"feature": {"type": "sketch", "plane": {"origin": [80, 0, 20], "z": [0, 0, 1], "x": [1, 0, 0]}, "regions": [{"outer": {"type": "circle", "r": 6}}]}}"#,
        r#"{"feature": {"type": "loft", "sections": [1, 2], "mode": "new_body"}}"#,
    ] {
        call(&mut s, "feature_add", args);
    }
    coreshape::export::step::write_step(&s.outcome().bodies[0].body, "part")
}

/// Lofts cut from each other, a fillet around the top, and an import with a hole drilled in it. `r` and `d` change it early and late.
fn build(s: &mut Session) {
    call(s, "parameter_set", r#"{"name": "r", "value": 10}"#);
    call(s, "parameter_set", r#"{"name": "d", "value": 3}"#);
    let import = Value::obj(vec![("feature", Value::obj(vec![("type", Value::str("import_step")), ("text", Value::str(file())), ("mode", Value::str("new_body"))]))]);
    let answer = s.call_safely("feature_add", &import);
    assert!(!is_error(&answer), "{}", answer.to_text());
    for args in [
        r#"{"feature": {"type": "sketch", "regions": [{"outer": {"type": "rect", "x": -15, "y": -12, "w": 30, "h": 24}}]}}"#,
        r#"{"feature": {"type": "sketch", "plane": {"origin": [0, 0, 40], "z": [0, 0, 1], "x": [1, 0, 0]}, "regions": [{"outer": {"type": "circle", "r": "r"}}]}}"#,
        r#"{"feature": {"type": "loft", "sections": [2, 3], "mode": "new_body"}}"#,
        r#"{"feature": {"type": "fillet", "edges": {"on_face": "f4:end"}, "radius": 1, "bodies": ["f4"]}}"#,
        r#"{"feature": {"type": "sketch", "plane": {"origin": [-30, 0, 18], "z": [1, 0, 0], "x": [0, 1, 0]}, "regions": [{"outer": {"type": "rect", "x": -5, "y": -4, "w": 10, "h": 8}}]}}"#,
        r#"{"feature": {"type": "sketch", "plane": {"origin": [30, 0, 18], "z": [1, 0, 0], "x": [0, 1, 0]}, "regions": [{"outer": {"type": "circle", "r": 4}}]}}"#,
        r#"{"feature": {"type": "loft", "sections": [6, 7], "mode": "remove", "bodies": ["f4"]}}"#,
        r#"{"feature": {"type": "solid", "shape": "cylinder", "radius": "d", "height": 60, "at": {"origin": [80, 0, -5]}, "mode": "remove", "bodies": ["f1"]}}"#,
    ] {
        call(s, "feature_add", args);
    }
    assert_eq!(s.outcome().bodies.len(), 2);
    assert!(s.outcome().failed.is_none());
}

/// Everything the document shows: its text, how each feature stands, and each body to the last bit. A step is as good reused
/// as built.
fn all_of(s: &mut Session) -> String {
    let text = s.document().to_json().to_text();
    let o = s.outcome();
    let steps: Vec<String> = o.steps.iter().map(|x| format!("{} {:?} {:?}", x.id.0, x.state, x.notes).replace("Reused", "Rebuilt")).collect();
    let bodies: Vec<String> = o.bodies.iter().map(|b| format!("{} {:x?}", b.id.text(), body_sum(&b.body))).collect();
    let sum = text.bytes().fold(0xcbf29ce484222325u64, |h, b| (h ^ b as u64).wrapping_mul(0x100000001b3));
    format!("{sum:x} {} {}", steps.join(";"), bodies.join(";"))
}

/// A tool's answer, which is JSON after what `feature_add` says first.
fn answer(s: &mut Session, name: &str, args: &str) -> Value {
    let a = s.call_safely(name, &v(args));
    assert!(!is_error(&a), "{}", a.to_text());
    let items = a.get("content").and_then(Value::as_array).unwrap();
    v(items.last().unwrap().get("text").and_then(Value::as_str).unwrap())
}

fn refusal(s: &mut Session, name: &str, args: &str) -> String {
    let a = s.call_safely(name, &v(args));
    assert!(is_error(&a), "{}", a.to_text());
    a.to_text()
}

fn states(summary: &Value) -> Vec<String> {
    summary.get("features").and_then(Value::as_array).unwrap().iter().map(|f| f.get("state").and_then(Value::as_str).unwrap().to_string()).collect()
}

/// As a text, with a step as good reused as built.
fn said(v: &Value) -> String {
    v.to_text().replace("\"reused\"", "\"rebuilt\"")
}

/// The second loft's end, at position 2, with a radius, and other arguments.
fn edit(r: f64, more: &str) -> String {
    format!(r#"{{"id": 3, "feature": {{"type": "sketch", "plane": {{"origin": [0, 0, 40], "z": [0, 0, 1], "x": [1, 0, 0]}}, "regions": [{{"outer": {{"type": "circle", "r": {r}}}}}]}}{more}}}"#)
}

#[test]
fn dragging_a_value_and_letting_go_or_keeping_it() {
    let (mut s, mut whole) = (session(), session());
    build(&mut s);
    build(&mut whole);
    for t in [&mut s, &mut whole] {
        call(t, "feature_edit", &edit(10.0, ""));
    }
    let before = all_of(&mut s);
    for k in 0..12 {
        let r = 8.0 + k as f64 * 0.13;
        let shown = answer(&mut s, "feature_edit", &edit(r, r#", "upto": 3"#));
        assert_eq!(states(&shown)[4..], ["rolledback"; 5]);
        // The same as a whole build and then a rebuild up to there.
        if k % 4 == 0 {
            call(&mut whole, "feature_edit", &edit(r, ""));
            assert_eq!(said(&shown), said(&answer(&mut whole, "rebuild", r#"{"upto": 3}"#)));
        }
        // An app asks for the rest by itself.
        assert_eq!(states(&answer(&mut s, "rebuild", r#"{"upto": 3}"#))[..4], ["reused"; 4]);
    }
    // Let go: nothing after the feature is built again.
    let back = states(&answer(&mut s, "feature_edit", &edit(10.0, "")));
    assert_eq!(back[4..], ["reused"; 5]);
    assert_eq!(all_of(&mut s), before);
    // Kept: the same to the last bit as with whole builds in between.
    for r in [9.0, 9.5, 8.7] {
        call(&mut s, "feature_edit", &edit(r, r#", "upto": 2, "mass": false"#));
        call(&mut whole, "feature_edit", &edit(r, ""));
    }
    assert_eq!(all_of(&mut s), all_of(&mut whole));
}

#[test]
fn whatever_comes_next_is_about_the_whole_document() {
    for (tool, args) in [("features_list", "{}"), ("bodies_list", "{}"), ("faces_list", "{}"), ("edges_list", r#"{"body": "f1"}"#), ("mass_properties", "{}"), ("planes_list", "{}"), ("rebuild", "{}")] {
        let (mut s, mut whole) = (session(), session());
        for t in [&mut s, &mut whole] {
            for x in [0, 20] {
                call(t, "feature_add", &format!(r#"{{"feature": {{"type": "solid", "shape": "box", "dx": 9, "dy": 9, "dz": 9, "at": {{"origin": [{x}, 0, 0]}}, "mode": "new_body"}}}}"#));
            }
        }
        let edit = |more: &str| format!(r#"{{"id": 1, "feature": {{"type": "solid", "shape": "box", "dx": 7, "dy": 9, "dz": 9, "mode": "new_body"}}{more}}}"#);
        assert_eq!(states(&answer(&mut s, "feature_edit", &edit(r#", "upto": 0"#))), ["rebuilt", "rolledback"]);
        call(&mut whole, "feature_edit", &edit(""));
        assert_eq!(said(&answer(&mut s, tool, args)), said(&answer(&mut whole, tool, args)), "{tool}");
        assert_eq!(all_of(&mut s), all_of(&mut whole));
    }
}

#[test]
fn adding_and_deleting_up_to_a_feature() {
    let cube = |x: u32, more: &str| format!(r#"{{"feature": {{"type": "solid", "shape": "box", "dx": 9, "dy": 9, "dz": 9, "at": {{"origin": [{x}, 0, 0]}}, "mode": "new_body"}}{more}}}"#);
    let mut s = session();
    call(&mut s, "feature_add", &cube(0, ""));
    call(&mut s, "feature_add", &cube(20, ""));
    // The position is one in the history with the change made.
    assert_eq!(states(&answer(&mut s, "feature_add", &cube(40, r#", "position": 1, "upto": 1"#))), ["reused", "rebuilt", "rolledback"]);
    assert_eq!(states(&answer(&mut s, "feature_delete", r#"{"id": 3, "upto": 0}"#)), ["reused", "rolledback"]);
    assert_eq!(states(&answer(&mut s, "rebuild", "{}")), ["reused", "reused"]);
    // Past the end is all of it.
    assert_eq!(states(&answer(&mut s, "feature_add", &cube(60, r#", "upto": 99"#))), ["reused", "reused", "rebuilt"]);
}

#[test]
fn refusals_are_what_they_were() {
    let cube = |dx: &str, more: &str| format!(r#"{{"id": 1, "feature": {{"type": "solid", "shape": "box", "dx": {dx}, "dy": 9, "dz": 9, "mode": "new_body"}}{more}}}"#);
    let mut s = session();
    call(&mut s, "feature_add", r#"{"feature": {"type": "solid", "shape": "box", "dx": 9, "dy": 9, "dz": 9, "mode": "new_body"}}"#);
    call(&mut s, "feature_add", r#"{"feature": {"type": "fillet", "edges": {"near": [9, 0, 4.5]}, "radius": 1}}"#);
    let before = all_of(&mut s);
    // A wrong position changes nothing, and what's refused without it is refused the same with it.
    for wrong in ["-1", "0.5", "\"all\""] {
        assert!(refusal(&mut s, "feature_edit", &cube("5", &format!(r#", "upto": {wrong}"#))).contains("must be a position"));
    }
    assert!(refusal(&mut s, "feature_edit", &cube("5", r#", "upto": 0, "id2": 1"#)).contains("id2"));
    assert_eq!(refusal(&mut s, "feature_delete", r#"{"id": 7, "upto": 0}"#), refusal(&mut s, "feature_delete", r#"{"id": 7}"#));
    assert_eq!(refusal(&mut s, "feature_edit", &cube("\"nothing\"", r#", "upto": 0, "bodies": 3"#)), refusal(&mut s, "feature_edit", &cube("\"nothing\"", r#", "bodies": 3"#)));
    let steps = format!(r#"{{"steps": [{{"tool": "feature_edit", "args": {}}}]}}"#, cube("5", r#", "upto": 0"#));
    assert!(refusal(&mut s, "document_edit", &steps).contains("no \\\\\\\"upto\\\\\\\""));
    assert_eq!(all_of(&mut s), before);
    // The edge that the fillet is on isn't there on this one, which only the next call finds out. So a series that has nothing to do with it isn't
    // refused over it, as it wouldn't be if it had failed already.
    assert_eq!(states(&answer(&mut s, "feature_edit", &cube("1", r#", "upto": 0"#))), ["rebuilt", "rolledback"]);
    let done = answer(&mut s, "document_edit", r#"{"steps": [{"tool": "parameter_set", "args": {"name": "w", "value": 3}}]}"#);
    assert_eq!(states(&done), ["reused", "failed"]);
}
