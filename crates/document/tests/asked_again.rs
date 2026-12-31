//! What a sketch's regions and its place are is asked for over and over, one sketch after another, and what the steps before it go
//! by is kept in between. Held against a document just read, after every kind of change.

use coreshape::saved::body_bits;
use coreshape_document::*;
use coreshape_sketch::Sketch;

fn on_top(of: &str, z: f64, x: f64) -> Op {
    let mut line = Sketch::new();
    line.line([x, 0.0], [x, 30.0]);
    Op::ConstrainedSketch { plane: Placement::xy(z).following(FaceKey::parse(of).unwrap()), sketch: line }
}

fn round(x: f64) -> Op {
    let mut at = Placement::xy(0.0);
    at.origin = [x.into(), 15.0.into(), 0.0.into()];
    Op::Solid { primitive: Primitive::Cylinder { radius: "r".into(), height: "up".into() }, at, mode: Mode::Add }
}

/// Everything there is to ask of each sketch, at every place, and what's built through each step.
fn answers(doc: &mut Document) -> Vec<String> {
    let n = doc.features().len();
    let sketches: Vec<(usize, Sketch, Placement)> = doc
        .features()
        .iter()
        .enumerate()
        .filter_map(|(i, f)| match &f.op {
            Op::ConstrainedSketch { sketch, plane } => Some((i, sketch.clone(), plane.clone())),
            _ => None,
        })
        .collect();
    let mut out = Vec::new();
    for (i, sketch, plane) in &sketches {
        out.push(format!("{:?}", doc.sketch_in_context(sketch, plane, *i).map(|s| s.to_json().to_text())));
        for at in *i..=n {
            out.push(format!("{i} at {at}: {:?}", doc.sketch_regions_with(sketch, plane, *i, Some(at), true, &[]).map(|a| a.to_json().to_text())));
        }
    }
    for upto in (0..n).rev().map(Some).chain([None]) {
        let o = doc.rebuild(upto);
        let states: Vec<&str> = o.steps.iter().map(|s| match &s.state {
            StepState::Rebuilt | StepState::Reused => "built",
            StepState::Suppressed => "suppressed",
            StepState::Failed(_) => "failed",
            StepState::Blocked => "blocked",
            StepState::RolledBack => "rolled back",
        }).collect();
        out.push(format!("{upto:?} {states:?} {:?} {:?}", o.failed, o.bodies.iter().map(|b| (b.id, body_bits(&b.body))).collect::<Vec<_>>()));
    }
    out
}

fn holds(doc: &mut Document, after: &str) -> Vec<String> {
    let mut fresh = Document::load_text(&doc.save_text()).unwrap();
    let there = answers(&mut fresh);
    let first = answers(doc);
    assert!(first == there, "{after}: not what a document just read says");
    assert!(answers(doc) == there, "{after}: another answer the second time");
    // With nothing changed, there's nothing to build.
    assert_eq!(doc.rebuild(None).rebuilt_count(), 0, "{after}");
    first
}

#[test]
fn answers_kept_go_with_every_change() {
    let mut doc = Document::new();
    doc.set_parameter("r", 5.0).unwrap();
    doc.set_parameter("up", 7.0).unwrap();
    doc.with(Op::Solid { primitive: Primitive::Box { dx: 40.0.into(), dy: 30.0.into(), dz: 5.0.into() }, at: Placement::xy(0.0), mode: Mode::NewBody });
    doc.with(on_top("f1:end", 5.0, 20.0));
    let boss = doc.with(round(20.0));
    let above = doc.with(on_top("f1:end", 5.0, 12.0));
    let other = doc.with(round(8.0));

    let mut seen = vec![holds(&mut doc, "as made")];
    let mut now = |doc: &mut Document, after: &str| {
        let next = holds(doc, after);
        assert!(!seen.contains(&next), "{after}: it should have changed something");
        seen.push(next);
    };
    doc.set_parameter("r", 4.0).unwrap();
    now(&mut doc, "a variable");
    doc.edit(boss, round(26.0)).unwrap();
    now(&mut doc, "a feature");
    doc.suppress(boss, true).unwrap();
    now(&mut doc, "suppressed");
    doc.suppress(boss, false).unwrap();
    doc.edit(above, on_top("f1:end", 5.0, 30.0)).unwrap();
    now(&mut doc, "a sketch");
    doc.reorder(other, 1).unwrap();
    now(&mut doc, "the order");
    // A copy goes its own way.
    let mut copy = doc.clone();
    copy.set_parameter("r", 3.0).unwrap();
    now(&mut copy, "a copy");
    holds(&mut doc, "after a copy changed");
    doc.set_parameter("r", 0.0).unwrap();
    now(&mut doc, "a feature that fails");
    doc.set_parameter("r", 4.5).unwrap();
    now(&mut doc, "a feature that works again");
    doc.delete(boss).unwrap();
    now(&mut doc, "a feature deleted");
}

/// The part a sketch looks at is kept as one body, with its faces' keys, for as long as nothing changes. Here it's of several
/// bodies, with a sketch that takes an edge of one and lies on another.
#[test]
fn several_bodies_are_looked_at_again_after_a_change() {
    let block = |x: Expr, size: Expr| {
        let mut at = Placement::xy(0.0);
        at.origin = [x, 0.0.into(), 0.0.into()];
        Op::Solid { primitive: Primitive::Box { dx: size, dy: 30.0.into(), dz: 5.0.into() }, at, mode: Mode::NewBody }
    };
    let across = |edge: &str| {
        let mut sketch = Sketch::new();
        sketch.line([10.0, 0.0], [10.0, 30.0]);
        sketch.project(json::parse(&format!(r#"{{"edge": {{"between": ["f1:end", "f1:side.{edge}"]}}}}"#)).unwrap());
        Op::ConstrainedSketch { plane: Placement::xy(5.0).following(FaceKey::parse("f2:end").unwrap()), sketch }
    };
    let mut doc = Document::new();
    doc.set_parameter("r", 5.0).unwrap();
    doc.set_parameter("up", 7.0).unwrap();
    doc.set_parameter("wide", 40.0).unwrap();
    doc.with(block(0.0.into(), "wide".into()));
    let second = doc.with(block(60.0.into(), 25.0.into()));
    let sketch = doc.with(across("0"));
    doc.with(round(20.0));

    let mut seen = vec![holds(&mut doc, "as made")];
    assert!(seen[0].iter().any(|a| a.contains("regions") && a.starts_with("2 at 4: Ok")), "{:?}", seen[0]);
    let mut now = |doc: &mut Document, after: &str| {
        let next = holds(doc, after);
        assert!(!seen.contains(&next), "{after}: it should have changed something");
        seen.push(next);
    };
    doc.set_parameter("wide", 35.0).unwrap();
    now(&mut doc, "the first body");
    doc.edit(second, block(55.0.into(), 25.0.into())).unwrap();
    now(&mut doc, "the second body");
    doc.edit(sketch, across("1")).unwrap();
    now(&mut doc, "the edge it takes");
    doc.suppress(second, true).unwrap();
    now(&mut doc, "the body it's on is gone");
    doc.suppress(second, false).unwrap();
    doc.set_parameter("wide", 45.0).unwrap();
    now(&mut doc, "and back");
}
