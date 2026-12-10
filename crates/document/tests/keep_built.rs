//! What's built is kept where it can be used again: for a deleted feature put back under its id, for a document opened in
//! place of itself or another, and the bodies side by side when they're the same. A file's text is shared, and hashed once.

use coreshape::*;
use coreshape_document::*;
use std::sync::Arc;

fn vol(o: &Outcome) -> f64 {
    mass_properties(o.body.as_ref().expect("a body")).volume
}

fn states(o: &Outcome) -> Vec<StepState> {
    o.steps.iter().map(|s| s.state.clone()).collect()
}

/// A plate with a rounded edge and a hole: w, d, t, the radius r and the hole's radius.
fn plate() -> Document {
    let mut doc = Document::new();
    for (name, v) in [("w", 40.0), ("d", 20.0), ("t", 6.0), ("r", 2.0), ("hole", 3.0)] {
        doc.set_parameter(name, v).unwrap();
    }
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(0.0, 0.0, "w", "d"))]));
    let e = doc.with(Op::extrude(s, 0.0, "t", Mode::Add));
    doc.with(Op::fillet(EdgeSelect::Between(e.end_cap(), e.side(0)), "r"));
    let s2 = doc.with(Op::sketch(Placement::at(point3("w / 2", "d / 2", 0.0)), vec![Region::new(Shape::circle(0.0, 0.0, "hole"))]));
    doc.with(Op::extrude(s2, -1.0, "t + 2", Mode::Remove));
    doc
}

fn plate_volume(hole: f64) -> f64 {
    40.0 * 20.0 * 6.0 - 4.0 * (1.0 - PI / 4.0) * 40.0 - PI * hole * hole * 6.0
}

fn block(x: f64) -> Op {
    Op::solid(Primitive::Box { dx: 2.0.into(), dy: 2.0.into(), dz: 2.0.into() }, Placement::at(point3(x, 0.0, 0.0)), Mode::NewBody)
}

#[test]
fn a_deleted_feature_put_back_under_its_id_comes_back_as_it_was() {
    let mut doc = plate();
    let before = doc.rebuild(None);
    let hole = doc.features().last().unwrap().clone();
    doc.delete(hole.id).unwrap();
    let without = doc.rebuild(None);
    assert!((vol(&without) - plate_volume(0.0)).abs() < 1e-8);
    let back = doc.insert_as(hole.op.clone(), Some(hole.name.clone()), doc.features().len(), Some(hole.id)).unwrap();
    assert_eq!(back, hole.id);
    let o = doc.rebuild(None);
    assert_eq!(states(&o), vec![StepState::Reused; 5]);
    assert!(Arc::ptr_eq(o.body.as_ref().unwrap(), before.body.as_ref().unwrap()), "the same body as before it was deleted");
    assert_eq!(doc.features().last().unwrap().name, hole.name);
    // Its id is taken now, and 0 is never one.
    let err = doc.insert_as(hole.op.clone(), None, 0, Some(hole.id)).unwrap_err().to_string();
    assert!(err.contains("already a feature with the id 5"), "{err}");
    assert!(doc.insert_as(block(0.0), None, 5, Some(FeatureId(0))).is_err());
    // Without an id, a feature gets one after every id there's been.
    assert_eq!(doc.insert(block(0.0), None, 5).unwrap(), FeatureId(6));
}

#[test]
fn a_deleted_feature_put_back_changed_or_elsewhere_is_built_again() {
    let mut doc = plate();
    doc.rebuild(None);
    // The hole, deeper and wider: what it built before won't do.
    let hole = doc.features().last().unwrap().clone();
    doc.delete(hole.id).unwrap();
    doc.rebuild(None);
    let Op::Extrude { sketch, .. } = hole.op.clone() else { panic!() };
    doc.set_parameter("hole", 4.0).unwrap();
    doc.insert_as(Op::extrude(sketch.unwrap(), -1.0, "t + 2", Mode::Remove), None, 4, Some(hole.id)).unwrap();
    let o = doc.rebuild(None);
    assert_eq!(o.steps[4].state, StepState::Rebuilt);
    assert!((vol(&o) - plate_volume(4.0)).abs() < 1e-8, "{}", vol(&o));
    // The rounding, put back after the hole: it acts on a different body there.
    let round = doc.features()[2].clone();
    doc.delete(round.id).unwrap();
    doc.rebuild(None);
    doc.insert_as(round.op.clone(), None, 4, Some(round.id)).unwrap();
    let o = doc.rebuild(None);
    assert_eq!(o.steps[4].id, round.id);
    assert_eq!(o.steps[4].state, StepState::Rebuilt);
    assert!((vol(&o) - plate_volume(4.0)).abs() < 1e-8, "{}", vol(&o));
}

#[test]
fn an_id_put_back_past_the_last_moves_the_next_one_on() {
    let mut doc = Document::new();
    doc.add(block(0.0)).unwrap();
    assert_eq!(doc.insert_as(block(3.0), None, 1, Some(FeatureId(50))).unwrap(), FeatureId(50));
    assert_eq!(doc.add(block(6.0)).unwrap(), FeatureId(51));
    // Saved and read back, it's the same.
    let again = Document::load_text(&doc.save_text()).unwrap();
    assert_eq!(again.features().iter().map(|f| f.id.0).collect::<Vec<_>>(), [1, 50, 51]);
}

#[test]
fn only_the_latest_deleted_features_are_kept() {
    let mut doc = Document::new();
    let ops: Vec<Op> = (0..10).map(|k| block(3.0 * k as f64)).collect();
    for op in &ops {
        doc.add(op.clone()).unwrap();
    }
    doc.rebuild(None);
    for k in 1..=10 {
        doc.delete(FeatureId(k)).unwrap();
    }
    doc.insert_as(ops[0].clone(), None, 0, Some(FeatureId(1))).unwrap();
    doc.insert_as(ops[9].clone(), None, 1, Some(FeatureId(10))).unwrap();
    let o = doc.rebuild(None);
    assert_eq!(states(&o), [StepState::Rebuilt, StepState::Reused], "the first of ten is gone, and the last is kept");
}

#[test]
fn opening_a_document_in_place_of_itself_builds_nothing() {
    let mut doc = plate();
    let first = doc.rebuild(None);
    let mut again = Document::load_text(&doc.save_text()).unwrap();
    again.keep_built_from(doc);
    let o = again.rebuild(None);
    assert_eq!(states(&o), vec![StepState::Reused; 5]);
    assert!(Arc::ptr_eq(&o.bodies[0].body, &first.bodies[0].body));
}

#[test]
fn opening_a_changed_document_builds_only_what_changed() {
    let mut doc = plate();
    doc.rebuild(None);
    let mut changed = Document::load_text(&doc.save_text()).unwrap();
    changed.set_parameter("hole", 4.0).unwrap();
    changed.keep_built_from(doc);
    let o = changed.rebuild(None);
    assert_eq!(states(&o), [StepState::Reused, StepState::Reused, StepState::Reused, StepState::Rebuilt, StepState::Rebuilt]);
    assert!((vol(&o) - plate_volume(4.0)).abs() < 1e-8);
}

#[test]
fn opening_another_document_takes_nothing_from_the_one_before() {
    let mut doc = plate();
    doc.rebuild(None);
    // The same ids, for other features.
    let mut other = Document::new();
    other.set_parameter("t", 6.0).unwrap();
    let s = other.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(0.0, 0.0, 10.0, 10.0))]));
    other.with(Op::extrude(s, 0.0, "t", Mode::Add));
    other.keep_built_from(doc);
    let o = other.rebuild(None);
    assert_eq!(states(&o), [StepState::Rebuilt, StepState::Rebuilt]);
    assert!((vol(&o) - 600.0).abs() < 1e-8);
}

#[test]
fn bodies_side_by_side_are_put_together_again_only_when_they_change() {
    let mut doc = Document::new();
    doc.add(block(0.0)).unwrap();
    let second = doc.add(block(5.0)).unwrap();
    let a = doc.rebuild(None);
    let b = doc.rebuild(None);
    assert!(Arc::ptr_eq(a.body.as_ref().unwrap(), b.body.as_ref().unwrap()));
    doc.edit(second, block(7.0)).unwrap();
    let c = doc.rebuild(None);
    assert!(!Arc::ptr_eq(a.body.as_ref().unwrap(), c.body.as_ref().unwrap()));
    assert!((c.body.as_ref().unwrap().aabb().max.x - 9.0).abs() < 1e-9);
    // Rolled back to the first, it's that one alone, and all of it again is put together again.
    let first = doc.rebuild(Some(0));
    assert!(Arc::ptr_eq(first.body.as_ref().unwrap(), &first.bodies[0].body));
    assert!((vol(&doc.rebuild(None)) - 16.0).abs() < 1e-9);
}

#[test]
fn a_file_text_is_shared_and_shown_by_its_size_and_hash() {
    let block_at = block;
    let block = Document::new().with_rebuilt(block_at(0.0));
    let step = coreshape::export::step::write_step(&block, "block");
    let text = FileText::from(step.clone());
    let shared = text.clone();
    assert!(shared.same(&text));
    let equal = FileText::from(step.as_str());
    assert!(!equal.same(&text) && equal == text && equal.hash() == text.hash());
    assert_ne!(FileText::from(format!("{step} ")).hash(), text.hash());
    let shown = format!("{text:?}");
    assert!(shown.len() < 60 && shown.contains(&format!("{} bytes", step.len())), "{shown}");
    assert_eq!(text.sha256(), sha256::hex(step.as_bytes()));
    // A document with it in an import, shown with the text left out, and whole.
    let mut doc = Document::new();
    doc.add(Op::ImportStep { text: text.clone(), mode: Mode::NewBody }).unwrap();
    assert_eq!(doc.to_json_omitting(usize::MAX).to_text(), doc.to_json().to_text());
    let short = doc.to_json_omitting(100);
    let left = short.get("features").and_then(|f| f.as_array()).unwrap()[0].get("text").unwrap();
    assert_eq!(left.get("bytes").and_then(|b| b.as_f64()), Some(step.len() as f64));
    assert_eq!(left.get("sha256").and_then(|b| b.as_str()), Some(text.sha256()));
    assert_eq!(doc.file_texts().count(), 1);
    // Another file in its place is another import.
    let o = doc.rebuild(None);
    assert_eq!(o.steps[0].state, StepState::Rebuilt);
    let id = o.steps[0].id;
    doc.edit(id, Op::ImportStep { text: text.clone(), mode: Mode::NewBody }).unwrap();
    assert_eq!(doc.rebuild(None).steps[0].state, StepState::Reused);
    let moved = coreshape::export::step::write_step(&Document::new().with_rebuilt(block_at(5.0)), "block");
    doc.edit(id, Op::ImportStep { text: moved.into(), mode: Mode::NewBody }).unwrap();
    let o = doc.rebuild(None);
    assert_eq!(o.steps[0].state, StepState::Rebuilt);
    assert!((o.body.unwrap().aabb().min.x - 5.0).abs() < 1e-9);
}

trait Rebuilt {
    fn with_rebuilt(self, op: Op) -> Body;
}

impl Rebuilt for Document {
    fn with_rebuilt(mut self, op: Op) -> Body {
        self.add(op).unwrap();
        self.rebuild(None).body.unwrap().as_ref().clone()
    }
}
