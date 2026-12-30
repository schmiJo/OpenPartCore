//! What a step's key has to cover for a reused result to be what building it again would give.

use coreshape::saved::body_bits;
use coreshape_document::*;

fn block(x: f64, mode: Mode) -> Op {
    Op::solid(Primitive::Box { dx: 10.0.into(), dy: 10.0.into(), dz: 10.0.into() }, Placement::at(point3(x, 0.0, 0.0)), mode)
}

fn same_as_from_nothing(doc: &mut Document) {
    let a = doc.rebuild(None);
    let b = Document::load_text(&doc.save_text()).unwrap().rebuild(None);
    let word = |o: &Outcome| o.steps.iter().map(|s| matches!(s.state, StepState::Failed(_))).collect::<Vec<_>>();
    assert_eq!(word(&a), word(&b), "{:?}\n{:?}", a.steps, b.steps);
    assert_eq!(a.bodies.iter().map(|b| b.id).collect::<Vec<_>>(), b.bodies.iter().map(|b| b.id).collect::<Vec<_>>());
    assert!(a.bodies.iter().zip(&b.bodies).all(|(x, y)| body_bits(&x.body) == body_bits(&y.body)), "the bodies differ");
}

#[test]
fn a_feature_replaced_by_one_just_like_it_gives_its_faces_its_own_name() {
    let mut doc = Document::new();
    let e = doc.with(block(0.0, Mode::NewBody));
    let near = |x: f64, y: f64| EdgeSelect::Near { point: point3(x, y, 5.0), tolerance: 0.5.into() };
    let round = doc.with(Op::fillet(near(0.0, 0.0), 1.0));
    doc.with(Op::fillet(near(10.0, 10.0), 1.0));
    same_as_from_nothing(&mut doc);
    // The first rounding taken out and one just like it put in: it has another id, and so do its faces, on what the second
    // made too.
    let op = doc.feature(round).unwrap().op.clone();
    doc.delete(round).unwrap();
    let again = doc.insert(op, None, 1).unwrap();
    assert!(again != round && e.0 == 1);
    same_as_from_nothing(&mut doc);
}

#[test]
fn copies_of_new_bodies_notice_when_theres_nothing_left() {
    let mut doc = Document::new();
    let e = doc.with(block(0.0, Mode::NewBody));
    let line = LineRef::Given { point: point3(0.0, 0.0, 0.0), direction: point3(1.0, 0.0, 0.0) };
    doc.with(Op::Pattern { of: vec![e], along: PatternPath::Linear { direction: line, count: 3.0.into(), spacing: 20.0.into() } });
    same_as_from_nothing(&mut doc);
    let gone = doc.insert(Op::DeleteBodies, None, 1).unwrap();
    doc.set_scope(gone, vec![BodyId { feature: e, index: 0 }]).unwrap();
    same_as_from_nothing(&mut doc);
}

#[test]
fn copies_kept_apart_notice_what_they_are_copies_of() {
    let mut doc = Document::new();
    let first = doc.with(block(0.0, Mode::NewBody));
    let plane = PlaneRef::through(point3(10.0, 0.0, 0.0), point3(1.0, 0.0, 0.0));
    doc.with(Op::CopiesApart { op: Box::new(Op::Mirror { of: vec![], plane }) });
    same_as_from_nothing(&mut doc);
    // Another part before it is copied too, and with that gone again it isn't.
    let second = doc.insert(block(50.0, Mode::NewBody), None, 1).unwrap();
    same_as_from_nothing(&mut doc);
    assert_eq!(doc.rebuild(None).bodies.len(), 4);
    doc.delete(second).unwrap();
    same_as_from_nothing(&mut doc);
    assert_eq!(doc.rebuild(None).bodies.len(), 2);
    doc.suppress(first, true).unwrap();
    same_as_from_nothing(&mut doc);
}
