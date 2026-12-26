//! An import saved by one session and taken up by another in place of reading the file.

use coreshape::profile::{Profile, Wire};
use coreshape::saved::{body_bits, SavedError};
use coreshape::*;
use coreshape_document::json::{self, Value};
use coreshape_document::{FeatureId, StepState};
use coreshape_mcp::{ImportSource, Session};
use std::path::PathBuf;
use std::sync::Arc;

fn step() -> String {
    let block = box_solid(&Frame::WORLD, 10.0, 20.0, 30.0, 1).unwrap();
    let rod = extrude(&Profile::new(Wire::circle(v2(50.0, 0.0), 6.0)), &Frame::WORLD, 9.0, 1).unwrap();
    export::step::write_step_bodies(&[&block, &rod], "two")
}

fn call(s: &mut Session, name: &str, args: Value) -> Value {
    let v = s.call_safely(name, &args);
    let text = v.get("content").and_then(Value::as_array).and_then(|c| c.last()).and_then(|c| c.get("text")).and_then(Value::as_str).unwrap().to_string();
    assert_eq!(v.get("isError"), Some(&Value::Bool(false)), "{text}");
    json::parse(&text).unwrap_or(Value::Null)
}

fn document(step: &str, mode: &str, after: &str) -> String {
    let import = Value::obj(vec![("type", Value::str("import_step")), ("text", Value::str(step)), ("mode", Value::str(mode))]);
    let mut session = Session::new(PathBuf::from("."));
    call(&mut session, "feature_add", Value::obj(vec![("feature", import)]));
    if !after.is_empty() {
        call(&mut session, "feature_add", Value::obj(vec![("feature", json::parse(after).unwrap())]));
    }
    session.document().save_text()
}

fn open(s: &mut Session, text: &str) -> Value {
    call(s, "document_open", Value::obj(vec![("text", Value::str(text))]))
}

fn mesh(b: &Arc<Body>) -> Option<(f64, Arc<Mesh>)> {
    Some((0.05, Arc::new(tessellate(b, &TessParams { chord: 0.05, angle: 0.2 }).unwrap())))
}

/// All a summary says but which steps were built and which reused.
fn sizes(summary: &Value) -> String {
    let Value::Obj(items) = summary else { panic!("{summary:?}") };
    Value::Obj(items.iter().filter(|(k, _)| k != "features").cloned().collect()).to_text()
}

#[test]
fn a_saved_import_opens_as_the_file_would_have() {
    let text = document(&step(), "new_body", r#"{"type":"fillet","radius":1,"edges":"all","bodies":["f1"]}"#);
    let mut first = Session::new(PathBuf::from("."));
    let built = open(&mut first, &text);
    assert_eq!(first.import_sources(), [(FeatureId(1), ImportSource::Built)]);
    // Each part is asked about once, in the order it comes back in.
    let asked = std::cell::RefCell::new(Vec::new());
    let bytes = first
        .saved_import(FeatureId(1), &|b| {
            asked.borrow_mut().push(body_bits(b));
            mesh(b)
        })
        .unwrap();

    let mut second = Session::new(PathBuf::from("."));
    let offered = second.offer_saved_import(&bytes).unwrap();
    drop(bytes);
    assert_eq!((offered.header.feature, offered.parts.len()), (1, 2));
    assert!(offered.parts.iter().all(|(_, m)| m.as_ref().is_some_and(|(c, m)| *c == 0.05 && m.open_edge_count() == 0)));
    assert!(asked.into_inner() == offered.parts.iter().map(|(b, _)| body_bits(b)).collect::<Vec<_>>());
    let taken = open(&mut second, &text);
    assert_eq!(second.import_sources(), [(FeatureId(1), ImportSource::Saved)]);
    assert_eq!(sizes(&built), sizes(&taken));
    let (a, b) = (first.outcome().clone(), second.outcome().clone());
    assert_eq!(a.bodies.len(), 2);
    for (x, y) in a.bodies.iter().zip(&b.bodies) {
        assert!((&x.name, x.id) == (&y.name, y.id) && body_bits(&x.body) == body_bits(&y.body));
    }
    // What the untouched body is a copy of is the very part that was offered, so its mesh can be shown for it.
    let part = &b.bodies[1].copy_of.as_ref().unwrap().body;
    assert!(offered.parts.iter().any(|(p, _)| Arc::ptr_eq(p, part)));
    // Saved again from there, it's the same.
    assert!(first.saved_import(FeatureId(1), &mesh).unwrap() == second.saved_import(FeatureId(1), &mesh).unwrap());
}

#[test]
fn an_offer_for_another_file_or_id_isnt_taken_and_is_let_go_of() {
    let text = document(&step(), "new_body", "");
    let mut first = Session::new(PathBuf::from("."));
    open(&mut first, &text);
    let bytes = first.saved_import(FeatureId(1), &|_| None).unwrap();
    // The same shapes in a file with one byte more, and the same file merged into one body.
    let merged = document(&step(), "add", "");
    for other in [document(&format!("{} ", step()), "new_body", ""), merged.clone()] {
        let mut s = Session::new(PathBuf::from("."));
        let offered = s.offer_saved_import(&bytes).unwrap();
        assert!(offered.parts.iter().all(|(_, m)| m.is_none()));
        open(&mut s, &other);
        assert!(!s.import_sources().iter().any(|(_, from)| *from == ImportSource::Saved));
        assert!(offered.parts.iter().all(|(b, _)| Arc::strong_count(b) == 1), "something still holds on to a part");
        assert!(s.outcome().steps.iter().all(|s| s.state == StepState::Rebuilt));
        // It was for that one opening only.
        open(&mut s, &text);
        assert_eq!(s.import_sources(), [(FeatureId(1), ImportSource::Built)]);
    }
    // And it doesn't outlive a document that can't be opened.
    let mut s = Session::new(PathBuf::from("."));
    let offered = s.offer_saved_import(&bytes).unwrap();
    assert_eq!(s.call_safely("document_open", &json::parse(r#"{"text": "{"}"#).unwrap()).get("isError"), Some(&Value::Bool(true)));
    assert!(offered.parts.iter().all(|(b, _)| Arc::strong_count(b) == 1));
    let mut s = Session::new(PathBuf::from("."));
    open(&mut s, &merged);
    assert!(matches!(&s.import_sources()[..], [(FeatureId(1), ImportSource::NotSaveable(why))] if why.contains("a body of their own")));
    assert!(matches!(s.saved_import(FeatureId(1), &mesh), Err(SavedError::NotSaveable(_))));
    assert!(matches!(s.saved_import(FeatureId(7), &mesh), Err(SavedError::NotSaveable(_))));
    assert!(matches!(s.offer_saved_import(&bytes[..100]), Err(SavedError::CutOff)));
}
