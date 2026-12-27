//! Features that fail over a sketch say what in it is at fault as data, with the sketch it's in.

use coreshape_document::*;

/// Two joined lines and a third apart, a circle, a point, and a point where three curves meet.
const CURVES: &str = r#"{"type": "constrained_sketch", "sketch": {"format": "coreshape-sketch", "version": 1, "entities": [
    {"id": 1, "type": "line", "start": [0, 0], "end": [10, 0]}, {"id": 2, "type": "line", "start": [10, 0], "end": [10, 10]},
    {"id": 3, "type": "line", "start": [30, 0], "end": [40, 0]}, {"id": 4, "type": "circle", "center": [60, 0], "radius": 5},
    {"id": 5, "type": "point", "at": [0, 0]}, {"id": 6, "type": "line", "start": [10, 0], "end": [20, -5]}@], "constraints": [#]}}"#;

fn sketch(more: &str, constraints: &str) -> String {
    CURVES.replace('@', more).replace('#', constraints)
}

fn op(text: &str) -> Op {
    read_op(&json::parse(text).unwrap(), &[]).unwrap_or_else(|e| panic!("{e} in {text}"))
}

/// The faults of a document that fails, twice over: the second rebuild has them from what's kept.
fn faults(ops: &[String]) -> Vec<String> {
    let mut doc = Document::new();
    for text in ops {
        doc.with(op(text));
    }
    let of = |o: &Outcome| {
        let step = &o.steps[o.failed.expect("it fails")];
        assert!(matches!(step.state, StepState::Failed(_)));
        step.faults.iter().map(|f| f.to_json().to_text()).collect::<Vec<_>>()
    };
    let first = of(&doc.rebuild(None));
    assert_eq!(first, of(&doc.rebuild(None)));
    first
}

#[test]
fn a_failed_feature_names_the_sketch_the_constraint_and_the_entity() {
    let disc = r#"{"type": "sketch", "regions": [{"outer": {"type": "circle", "cx": 0, "cy": 0, "r": 1}}]}"#.to_string();
    let block = r#"{"type": "solid", "shape": "box", "dx": 10, "dy": 10, "dz": 10, "mode": "new_body"}"#.to_string();
    let plain = || sketch("", "");
    let sweep = |curves: &str| vec![disc.clone(), plain(), format!(r#"{{"type": "sweep", "sketch": 1, "path": {{"sketch": 2, "curves": {curves}}}, "mode": "new_body"}}"#)];
    let projected = |from: &str| vec![block.clone(), sketch(&format!(r#", {{"id": 9, "type": "projected", "from": {from}}}"#), "")];
    let cases: Vec<(Vec<String>, &str)> = vec![
        // Its own sketch.
        (vec![sketch("", r#"{"id": 25, "type": "midpoint", "point": "4", "line": "1"}"#)], r#"{"sketch":1,"constraint":25,"entities":[4],"reason":"not_a_point"}"#),
        (vec![block.clone(), sketch("", r#"{"id": 25, "type": "radius", "of": "4", "value": 0}"#)], r#"{"sketch":2,"constraint":25,"entities":[],"reason":"not_positive"}"#),
        (projected(r#"{"edge": {"between": ["f1:start", "f1:end"]}}"#), r#"{"sketch":2,"entities":[9],"reason":"projection_lost"}"#),
        // A sketch it uses.
        (sweep("[1, 1]"), r#"{"sketch":2,"entities":[1],"reason":"picked_twice"}"#),
        (sweep("[1, 5]"), r#"{"sketch":2,"entities":[5],"reason":"not_a_curve"}"#),
        (sweep("[1, 77]"), r#"{"sketch":2,"entities":[77],"reason":"no_such_entity"}"#),
        (sweep("[1, 4]"), r#"{"sketch":2,"entities":[4],"reason":"closed_by_itself"}"#),
        (sweep("[1, 2, 3]"), r#"{"sketch":2,"entities":[3],"reason":"not_joined"}"#),
        (sweep("[1, 2, 6]"), r#"{"sketch":2,"entities":[1,2,6],"reason":"branches"}"#),
        (vec![plain(), r#"{"type": "extrude", "sketch": 1, "length": 1, "mode": "new_body", "regions": ["r0123456789ab"]}"#.into()], r#"{"sketch":1,"entities":[],"reason":"no_such_region"}"#),
        (
            vec![r#"{"type": "constrained_sketch", "sketch": {"format": "coreshape-sketch", "version": 1, "entities": [{"id": 3, "type": "line", "start": [0, 0], "end": [9, 0]}], "constraints": []}}"#.into(), r#"{"type": "extrude", "sketch": 1, "length": 1, "mode": "new_body"}"#.into()],
            r#"{"sketch":1,"entities":[3],"reason":"free_end"}"#,
        ),
        (vec![block.clone(), plain(), r#"{"type": "hole", "sketch": 2, "points": ["4.end"], "diameter": 3, "end": "through_all"}"#.into()], r#"{"sketch":2,"entities":[4],"reason":"not_a_point"}"#),
        (vec![block.clone(), plain(), r#"{"type": "hole", "sketch": 2, "points": ["44"], "diameter": 3, "end": "through_all"}"#.into()], r#"{"sketch":2,"entities":[44],"reason":"no_such_entity"}"#),
        (vec![plain(), r#"{"type": "revolve", "sketch": 1, "degrees": 90, "axis": {"sketch": 1, "line": 5}, "mode": "new_body"}"#.into()], r#"{"sketch":1,"entities":[5],"reason":"not_a_line"}"#),
        (vec![plain(), r#"{"type": "revolve", "sketch": 1, "degrees": 90, "axis": {"sketch": 1, "line": 55}, "mode": "new_body"}"#.into()], r#"{"sketch":1,"entities":[55],"reason":"no_such_entity"}"#),
    ];
    let mut off = Vec::new();
    for (ops, expected) in &cases {
        let got = faults(ops);
        if got != [*expected] {
            off.push(format!("{got:?} for {expected}"));
        }
    }
    assert!(off.is_empty(), "{off:#?}");
}

#[test]
fn a_failure_that_isnt_about_a_sketch_has_no_faults() {
    let mut doc = Document::new();
    doc.with(op(r#"{"type": "solid", "shape": "box", "dx": 10, "dy": 0, "dz": 10, "mode": "new_body"}"#));
    let o = doc.rebuild(None);
    assert!(o.failed.is_some() && o.steps[0].faults.is_empty());
}

#[test]
fn a_file_that_cant_be_read_says_which_sketch() {
    let feature = sketch("", r#"{"id": 25, "type": "parallel", "a": "1", "b": "99"}"#).replacen('{', r#"{"id": 7, "name": "S", "#, 1);
    let text = format!(r#"{{"format": "coreshape-document", "version": 1, "units": "mm", "next_id": 8, "parameters": [], "features": [{feature}]}}"#);
    faults::forget_faults();
    let why = Document::load_text(&text).err().unwrap().to_string();
    let found: Vec<String> = faults::faults_behind(&why).iter().map(|f| f.to_json().to_text()).collect();
    assert_eq!(found, [r#"{"sketch":7,"constraint":25,"entities":[99],"reason":"no_such_entity"}"#], "{why}");
}
