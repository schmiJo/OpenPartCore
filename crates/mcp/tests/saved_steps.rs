//! Steps saved by one session and taken up by another in place of building them.

use coreshape::saved::{body_bits, SavedError};
use coreshape_document::json::{self, Value};
use coreshape_document::{FeatureId, StepState};
use coreshape_mcp::{Session, StepFrom};
use std::path::PathBuf;

fn session(build: &str) -> Session {
    let mut s = Session::new(PathBuf::from("."));
    s.set_build(build);
    s
}

fn call(s: &mut Session, name: &str, args: &str) -> String {
    let v = s.call_safely(name, &json::parse(args).unwrap());
    // A drawing's answer has a picture beside the text.
    let text: String = v.get("content").and_then(Value::as_array).unwrap().iter().filter_map(|c| c.get("text")?.as_str()).collect();
    assert_eq!(v.get("isError"), Some(&Value::Bool(false)), "{text}");
    text
}

fn open(s: &mut Session, text: &str) -> String {
    call(s, "document_open", &Value::obj(vec![("text", Value::str(text))]).to_text()).replace("\"reused\"", "\"rebuilt\"")
}

/// A plate with rounded corners and four tapped holes, one made and three copied, and a sketch on it.
fn plate() -> String {
    let mut s = session("a");
    for (tool, args) in [
        ("parameter_set", r#"{"name": "w", "value": 60}"#),
        ("feature_add", r#"{"feature": {"type": "sketch", "regions": [{"outer": {"type": "rect", "w": "w", "h": 40}}]}}"#),
        ("feature_add", r#"{"feature": {"type": "extrude", "sketch": 1, "length": 8, "mode": "new_body"}}"#),
        ("feature_add", r#"{"feature": {"type": "fillet", "radius": 4, "edges": {"parallel": [0, 0, 1]}}}"#),
        ("feature_add", r#"{"feature": {"type": "hole", "plane": "f2:end", "points": [[10, 10]], "size": "M6", "tapped": {"depth": 5}, "end": "blind", "depth": 6}}"#),
        ("feature_add", r#"{"feature": {"type": "pattern", "of": [4], "direction": [1, 0, 0], "count": 2, "spacing": 30}}"#),
        ("feature_add", r#"{"feature": {"type": "mirror", "of": [4, 5], "point": [0, 20, 0], "normal": [0, 1, 0]}}"#),
    ] {
        call(&mut s, tool, args);
    }
    assert_eq!(s.outcome().holes.len(), 4);
    s.document().save_text()
}

fn save_all(s: &Session) -> Vec<Vec<u8>> {
    s.step_sources().iter().filter(|x| x.from != StepFrom::NotSaveable("a sketch isn't saved, as it's quick to solve".into())).map(|x| s.saved_step(x.feature).unwrap()).collect()
}

fn assert_same(a: &mut Session, b: &mut Session) {
    for tool in ["bodies_list", "faces_list", "edges_list", "holes_list", "document_show"] {
        assert_eq!(call(a, tool, "{}"), call(b, tool, "{}"), "{tool}");
    }
    let (x, y) = (a.outcome().clone(), b.outcome().clone());
    assert!(x.bodies.len() == y.bodies.len() && x.bodies.iter().zip(&y.bodies).all(|(p, q)| body_bits(&p.body) == body_bits(&q.body)));
}

#[test]
fn a_document_opened_with_saved_steps_is_the_one_built_from_nothing() {
    let text = plate();
    let mut first = session("a");
    let built = open(&mut first, &text);
    let sources = first.step_sources();
    assert_eq!(sources.iter().map(|s| s.feature.0).collect::<Vec<_>>(), [1, 2, 3, 4, 5, 6]);
    assert!(matches!(&sources[0].from, StepFrom::NotSaveable(why) if why.contains("a sketch")) && sources[0].key.is_none());
    assert!(sources[1..].iter().all(|s| s.from == StepFrom::Built && s.key.is_some() && s.ms.is_some() && s.bytes.is_none()));
    let saved = save_all(&first);
    assert_eq!(saved.len(), 5);
    // Now it's known how many bytes each takes.
    assert_eq!(first.step_sources()[1..].iter().map(|s| s.bytes).collect::<Vec<_>>(), saved.iter().map(|b| Some(b.len())).collect::<Vec<_>>());

    let mut second = session("a");
    for (bytes, s) in saved.iter().zip(&sources[1..]) {
        let header = second.offer_saved_step(bytes.clone()).unwrap();
        assert_eq!((header.feature, Some(&header.key), header.ms), (s.feature, s.key.as_ref(), s.ms));
    }
    assert_eq!(open(&mut second, &text), built);
    let states: Vec<StepState> = second.outcome().steps.iter().map(|s| s.state.clone()).collect();
    assert_eq!(states, [vec![StepState::Rebuilt], vec![StepState::Reused; 5]].concat());
    let again = second.step_sources();
    assert!(again[1..].iter().zip(&sources[1..]).all(|(a, b)| a.from == StepFrom::Saved && (&a.key, a.ms) == (&b.key, b.ms) && a.bytes.is_some()));
    assert_same(&mut first, &mut second);
    // A drawing of either, with its threads and its hole diameters, is the same.
    let drawing = |s: &mut Session| {
        call(s, "drawing_new", "{}");
        call(s, "drawing_export", r#"{"format": "svg"}"#)
    };
    let svg = drawing(&mut first);
    assert!(svg == drawing(&mut second), "the drawings differ");
    assert_eq!(svg.matches(">Ø5</text>").count(), 4, "each hole at its tap drill's diameter");
    // Saved again from there, the bytes are the same.
    assert!(save_all(&second) == saved);
    // And with an early dimension changed, which only what depends on it goes by.
    for s in [&mut first, &mut second] {
        call(s, "parameter_set", r#"{"name": "w", "value": 64}"#);
    }
    let mut fresh = session("a");
    open(&mut fresh, &first.document().save_text());
    assert_same(&mut first, &mut second);
    assert_same(&mut fresh, &mut second);
    // Put back, it's what it was.
    call(&mut second, "parameter_set", r#"{"name": "w", "value": 60}"#);
    let mut fresh = session("a");
    open(&mut fresh, &text);
    assert_same(&mut fresh, &mut second);
}

#[test]
fn offers_are_for_one_opening_and_one_build() {
    let text = plate();
    let mut first = session("a");
    open(&mut first, &text);
    let saved = save_all(&first);
    let from = |s: &Session| s.step_sources().iter().filter(|x| x.from == StepFrom::Saved).count();
    // Another build refuses them, and so does one without a name.
    assert_eq!(session("b").offer_saved_step(saved[0].clone()), Err(SavedError::Build));
    let mut nameless = Session::new(PathBuf::from("."));
    assert!(matches!(nameless.offer_saved_step(saved[0].clone()), Err(SavedError::NotSaveable(_))));
    open(&mut nameless, &text);
    assert!(nameless.step_sources().is_empty() && nameless.saved_step(FeatureId(2)).is_err());
    // Let go of by hand, or by another build's name.
    for how in 0..2 {
        let mut s = session("a");
        saved.iter().for_each(|b| drop(s.offer_saved_step(b.clone()).unwrap()));
        if how == 0 {
            s.drop_saved_offers();
        } else {
            s.set_build("b");
        }
        open(&mut s, &text);
        assert_eq!(from(&s), 0);
    }
    // Offered, but another document is opened: nothing of it is left for the next.
    let mut s = session("a");
    saved.iter().for_each(|b| drop(s.offer_saved_step(b.clone()).unwrap()));
    open(&mut s, r#"{"format": "coreshape-document", "version": 1, "features": []}"#);
    open(&mut s, &text);
    assert_eq!(from(&s), 0);
    // And offered for this one, they're there.
    let mut s = session("a");
    saved.iter().for_each(|b| drop(s.offer_saved_step(b.clone()).unwrap()));
    open(&mut s, &text);
    assert_eq!(from(&s), 5);
}

#[test]
fn a_step_as_json() {
    let mut s = session("a");
    open(&mut s, &plate());
    s.saved_step(FeatureId(2)).unwrap();
    let list: Vec<Value> = s.step_sources().iter().map(|x| json::parse(&x.json()).unwrap()).collect();
    let word = |v: &Value, key: &str| v.get(key).and_then(Value::as_str).map(str::to_string);
    assert_eq!((word(&list[0], "from").as_deref(), word(&list[0], "why").is_some(), word(&list[0], "key")), (Some("no"), true, None));
    assert_eq!((word(&list[1], "from").as_deref(), word(&list[1], "key").unwrap().len()), (Some("built"), 64));
    assert!(list[1].get("bytes").and_then(Value::as_f64).unwrap() > 500.0 && list[1].get("ms").and_then(Value::as_f64).is_some());
    assert!(list[2].get("bytes").is_none() && list[1].get("feature") == Some(&Value::Num(2.0)));
}
