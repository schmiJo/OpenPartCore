//! What saving a STEP import is worth: opens a document with the file in it, saves the import, opens the document again with
//! that, and compares every body and all that's said of them. Prints nothing out of the file.
//!
//! cargo run --release -p coreshape-mcp --example saved_times -- <file.step>

use coreshape::saved::body_bits;
use coreshape::{tessellate, Body, TessParams};
use coreshape_document::json::Value;
use coreshape_document::{Document, FeatureId, Mode, Op};
use coreshape_mcp::Session;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

fn timed<T>(what: &str, f: impl FnOnce() -> T) -> T {
    let t = Instant::now();
    let out = f();
    println!("{what}: {:.2} s", t.elapsed().as_secs_f64());
    out
}

fn open(s: &mut Session, text: &str) -> String {
    let answer = s.call_safely("document_open", &Value::obj(vec![("text", Value::str(text))]));
    // The steps say which were built and which reused, not here as neither document had anything before.
    answer.to_text()
}

fn main() {
    let path = std::env::args().nth(1).expect("a STEP file");
    let step = String::from_utf8_lossy(&std::fs::read(path).unwrap()).into_owned();
    let mut doc = Document::new();
    let id: FeatureId = doc.add(Op::ImportStep { text: step.into(), mode: Mode::NewBody }).unwrap();
    let text = doc.save_text();
    drop(doc);
    let mut first = Session::new(PathBuf::from("."));
    let built = timed("opening it from the file's text", || open(&mut first, &text));
    let size = first.outcome().body.as_ref().expect("a solid").aabb().diagonal();
    let params = TessParams { chord: (size * 5e-4).max(1e-4), angle: 11f64.to_radians() };
    let mesh = |b: &Arc<Body>| tessellate(b, &params).ok().map(|m| (params.chord, Arc::new(m)));
    let bytes = timed("meshing and saving it", || first.saved_import(id, &mesh).unwrap());
    println!("{} bytes", bytes.len());
    let mut second = Session::new(PathBuf::from("."));
    let offered = timed("reading it back", || second.offer_saved_import(&bytes).unwrap());
    println!("{} parts, {} with a mesh", offered.parts.len(), offered.parts.iter().filter(|(_, m)| m.is_some()).count());
    let taken = timed("opening it with that", || open(&mut second, &text));
    println!("{:?}", second.import_sources());
    assert!(built == taken, "the two summaries differ");
    let (a, b) = (first.outcome().clone(), second.outcome().clone());
    assert!(a.bodies.len() == b.bodies.len() && a.bodies.iter().zip(&b.bodies).all(|(x, y)| x.id == y.id && x.name == y.name && body_bits(&x.body) == body_bits(&y.body)));
    println!("all {} bodies the same to the last bit, and the summaries too", a.bodies.len());
}
