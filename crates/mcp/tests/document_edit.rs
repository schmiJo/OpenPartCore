//! `document_edit` against the single tools: random series of changes leave exactly what the tools one after another do, and a
//! refused series leaves everything as it was.

use coreshape_document::json::{self, Value};
use coreshape_document::*;
use coreshape_mcp::Session;

struct Rng(u64);
impl Rng {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as usize % n
    }
    fn of<'a>(&mut self, list: &[&'a str]) -> &'a str {
        list[self.below(list.len())]
    }
}

/// A call's answer as text, or its refusal.
fn call(s: &mut Session, name: &str, args: &Value) -> Result<String, String> {
    let r = s.call_safely(name, args);
    let t: Vec<&str> = r.get("content").unwrap().as_array().unwrap().iter().filter_map(|c| c.get("text").and_then(Value::as_str)).collect();
    if r.get("isError").unwrap().as_bool().unwrap() {
        Err(t.join("\n"))
    } else {
        Ok(t.join("\n"))
    }
}

fn v(text: &str) -> Value {
    json::parse(text).unwrap_or_else(|e| panic!("{e} in {text}"))
}

fn step(tool: &str, args: &Value) -> Value {
    Value::obj(vec![("tool", Value::str(tool)), ("args", args.clone())])
}

fn edit(s: &mut Session, steps: Vec<Value>, keep_failed: bool) -> Result<Value, Value> {
    let r = call(s, "document_edit", &Value::obj(vec![("steps", Value::Arr(steps)), ("keep_failed", Value::Bool(keep_failed))]));
    r.map(|t| v(&t)).map_err(|t| json::parse(&t).unwrap_or(Value::Str(t)))
}

/// Everything that shows: the document with its next id, what each feature came to, and the bodies to the bit with their names.
fn state(s: &mut Session) -> String {
    let mut out = s.document().save_text();
    let o = s.outcome().clone();
    for x in &o.steps {
        // Whether it was built this time or kept is told apart elsewhere.
        let stands = if x.state == StepState::Reused { StepState::Rebuilt } else { x.state.clone() };
        out.push_str(&format!("{:?} {} {:?} {:?} {:?}\n", x.id, x.name, stands, x.notes, x.faults));
    }
    for b in &o.bodies {
        let names: Vec<String> = face_keys(&b.body).iter().map(FaceKey::text).collect();
        out.push_str(&format!("{} {names:?} {:?}\n", b.id.text(), coreshape::saved::body_sum(&b.body)));
    }
    out
}

/// A plate with holes at a sketch's points, a boss on a sketch with a corner of the plate projected into it, and parameters.
const START: &str = r#"{"format": "coreshape-document", "version": 1, "units": "mm", "next_id": 7,
  "parameters": [{"name": "w", "value": 40}, {"name": "d", "value": 4}, {"name": "spare", "value": 1}], "features": [
  {"id": 1, "name": "Plate", "type": "solid", "shape": "box", "dx": "w", "dy": 30, "dz": 5, "mode": "new_body"},
  {"id": 2, "name": "Points", "type": "constrained_sketch", "plane": {"origin": [0, 0, 5], "on_face": "f1:end"}, "sketch": {"format": "coreshape-sketch", "version": 1, "entities": [
    {"id": 1, "type": "point", "at": [5, 5]}, {"id": 2, "type": "point", "at": [15, 8]}, {"id": 3, "type": "point", "at": [9, 22]}], "constraints": []}},
  {"id": 3, "name": "Holes", "type": "hole", "sketch": 2, "points": ["1", "2", "3"], "diameter": "d", "end": "through_all"},
  {"id": 4, "name": "Corner", "type": "constrained_sketch", "plane": {"origin": [0, 0, 5]}, "sketch": {"format": "coreshape-sketch", "version": 1, "entities": [
    {"id": 1, "type": "projected", "from": {"vertex": {"faces": ["f1:side.1", "f1:side.2", "f1:end"]}}}, {"id": 2, "type": "circle", "center": [35, 25], "radius": 2}],
    "constraints": [{"id": 1, "type": "horizontal_distance", "a": "2.center", "b": "1", "value": 5}, {"id": 2, "type": "vertical_distance", "a": "2.center", "b": "1", "value": 5}]}},
  {"id": 5, "name": "Boss", "type": "extrude", "sketch": 4, "length": 3, "mode": "add"},
  {"id": 6, "name": "Block", "type": "solid", "shape": "box", "dx": 5, "dy": 5, "dz": "d", "at": {"origin": [100, 0, 0]}, "mode": "new_body"}]}"#;

fn start() -> Session {
    let mut s = Session::new(".".into());
    let r = call(&mut s, "document_open", &Value::obj(vec![("text", Value::str(START))])).unwrap();
    assert!(!r.contains("\"failed\""), "{r}");
    s
}

/// A change at random, which may well be refused or make a feature fail.
fn change(r: &mut Rng, next: u32) -> (&'static str, Value) {
    let id = 1 + r.below(next as usize + 1);
    let n = r.below(24);
    match r.below(20) {
        0..=3 => ("parameter_set", v(&format!(r#"{{"name": "{}", "value": {}}}"#, r.of(&["w", "d", "new"]), r.of(&["40", "33.5", "4", "3", "0", "28", "\"d * 9\""])))),
        4 => ("parameter_set", v(&format!(r#"{{"values": {{"w": "p + 1", "p": {}}}}}"#, 30 + n))),
        5 => ("parameter_remove", v(&format!(r#"{{"name": "{}"}}"#, r.of(&["spare", "new", "w"])))),
        6..=8 => {
            let points = r.of(&[r#""1", "2", "3""#, r#""3", "1""#, r#""2""#, r#""2", "3", "1""#, r#""1", "9""#]);
            ("feature_edit", v(&format!(r#"{{"id": 3, "feature": {{"type": "hole", "sketch": 2, "points": [{points}], "diameter": {}, "end": "through_all"}}}}"#, r.of(&["\"d\"", "3", "\"d / 2\""]))))
        }
        9 => ("feature_edit", v(&format!(r#"{{"id": {id}, "feature": {{"type": "solid", "shape": "box", "dx": {}, "dy": 30, "dz": 5, "mode": "new_body", "bodies": []}}}}"#, 30 + n))),
        10 | 11 => {
            let at = if r.below(2) == 0 { String::new() } else { format!(r#", "position": {}"#, r.below(9)) };
            let own = if r.below(3) == 0 { format!(r#", "id": {}"#, 1 + r.below(next as usize + 3)) } else { String::new() };
            let feature = r.of(&[
                r#"{"type": "solid", "shape": "box", "dx": "w / 4", "dy": 8, "dz": 9, "mode": "add"}"#,
                r#"{"type": "solid", "shape": "cylinder", "radius": 3, "height": 20, "at": {"origin": [10, 10, -5]}, "mode": "remove", "bodies": ["f1"]}"#,
                r#"{"type": "extrude", "sketch": 4, "regions": [{"sketch": 4, "inside": [35, 25]}], "length": 9, "mode": "new_body"}"#,
                r#"{"type": "solid", "shape": "sphere", "radius": 2, "at": {"origin": [100, 0, 20]}, "mode": "new_body", "app": {"$note": "$5"}}"#,
                r#"{"type": "extrude", "sketch": 77, "length": 9, "mode": "add"}"#,
            ]);
            ("feature_add", v(&format!(r#"{{"feature": {feature}{at}{own}}}"#)))
        }
        12 | 13 => ("feature_suppress", v(&format!(r#"{{"id": {id}, "suppressed": {}}}"#, r.below(2) == 0))),
        14 | 15 => ("feature_delete", v(&format!(r#"{{"id": {id}}}"#))),
        16 | 17 => ("feature_move", v(&format!(r#"{{"id": {id}, "position": {}}}"#, r.below(next as usize)))),
        18 => ("feature_rename", v(&format!(r#"{{"id": {id}, "name": "Name {n} for $5"}}"#))),
        _ => ("app_set", v(&format!(r#"{{"id": {id}, "app": {{"n": {n}}}}}"#))),
    }
}

/// Whether the last build fails at a feature that was built in `before`, or wasn't there.
fn newly_failed(before: &mut Session, after: &mut Session) -> Option<FeatureId> {
    let o = after.outcome().clone();
    let id = o.steps[o.failed?].id;
    let was = before.outcome().steps.iter().any(|s| s.id == id && matches!(s.state, StepState::Failed(_) | StepState::Blocked));
    (!was).then_some(id)
}

#[test]
fn a_series_leaves_what_the_single_tools_leave() {
    let (mut kept, mut undone, mut refused, mut changes) = (0, 0, 0, 0);
    let next_id = |s: &Session| json::parse(&s.document().save_text()).unwrap().get("next_id").unwrap().as_f64().unwrap() as u32;
    'seeds: for seed in 0..320u64 {
        let mut r = Rng((seed + 1).wrapping_mul(0x9e3779b97f4a7c15));
        let (mut one, mut all) = (start(), start());
        // Several series on end, so that later ones start from whatever the earlier ones left.
        for _ in 0..3 {
            let mut steps = Vec::new();
            let mut ids = Vec::new();
            let mut bad = None;
            for _ in 0..1 + r.below(7) {
                let next = next_id(&one);
                let (tool, args) = change(&mut r, next);
                match call(&mut one, tool, &args) {
                    Ok(said) => {
                        if let Some(rest) = said.strip_prefix("Added feature f") {
                            ids.push((steps.len(), rest.split(' ').next().unwrap().parse::<u32>().unwrap()));
                        }
                        steps.push(step(tool, &args));
                    }
                    // What was refused alone is refused in the same words in a series, at that step.
                    Err(why) => {
                        // A feature_add refused over the bodies it names has used up an id by then, which a series doesn't.
                        if next_id(&one) != next {
                            continue 'seeds;
                        }
                        bad = Some((steps.len(), step(tool, &args), why));
                    }
                }
            }
            let before = state(&mut all);
            if let Some((at, wrong, why)) = bad {
                let mut with = steps.clone();
                with.insert(at, wrong);
                let e = edit(&mut all, with, r.below(2) == 0).unwrap_err();
                assert_eq!(e.get("step").unwrap().as_f64(), Some(at as f64), "{e:?}");
                assert_eq!(e.get("error").unwrap().as_str(), Some(why.as_str()));
                assert_eq!(state(&mut all), before);
                refused += 1;
            }
            if steps.is_empty() {
                continue;
            }
            changes += steps.len();
            let fails = newly_failed(&mut all, &mut one);
            let first = edit(&mut all, steps.clone(), false);
            assert_eq!(first.is_err(), fails.is_some(), "{seed}: {first:?} {fails:?}");
            let done = match first {
                Ok(done) => done,
                Err(e) => {
                    assert_eq!(e.get("feature").unwrap().as_f64(), fails.map(|f| f.0 as f64), "{e:?}");
                    assert_eq!(state(&mut all), before, "{seed}");
                    // Everything's still built.
                    let again = call(&mut all, "rebuild", &Value::Obj(vec![])).unwrap();
                    assert!(!again.contains("\"rebuilt\""), "{again}");
                    undone += 1;
                    edit(&mut all, steps, true).unwrap()
                }
            };
            kept += 1;
            assert_eq!(state(&mut all), state(&mut one), "{seed}");
            let added: Vec<(usize, u32)> = done.get("added").unwrap().as_array().unwrap().iter().map(|a| (a.get("step").unwrap().as_f64().unwrap() as usize, a.get("id").unwrap().as_f64().unwrap() as u32)).collect();
            assert_eq!(added, ids);
        }
    }
    println!("{kept} series of {changes} changes, {undone} undone over a new failure first, {refused} with a step that's refused");
    assert!(kept > 600 && undone > 60 && refused > 200, "{kept} {undone} {refused}");
}

#[test]
fn after_a_refusal_the_next_change_does_what_it_would_have() {
    let mut told = 0;
    for seed in 0..150u64 {
        let mut r = Rng((seed + 1).wrapping_mul(0x2545F4914F6CDD1D));
        let (mut plain, mut tried) = (start(), start());
        for s in [&mut plain, &mut tried] {
            call(s, "parameter_set", &v(r#"{"name": "w", "value": 41}"#)).unwrap();
        }
        // An assembly is the tab in use, and a feature is put in and gone, to be put back.
        for s in [&mut plain, &mut tried] {
            call(s, "feature_delete", &v(r#"{"id": 6}"#)).unwrap();
            call(s, "tab_new", &v(r#"{"type": "assembly", "name": "All"}"#)).unwrap();
        }
        let tabs = call(&mut tried, "tab_list", &Value::Obj(vec![])).unwrap();
        let mut steps: Vec<Value> = (0..r.below(4)).map(|_| step("parameter_set", &v(&format!(r#"{{"name": "w", "value": {}}}"#, 30 + r.below(20))))).collect();
        steps.push(match r.below(3) {
            0 => step("feature_delete", &v(r#"{"id": 1}"#)),
            1 => step("parameter_set", &v(r#"{"name": "d", "value": 0}"#)),
            _ => step("feature_edit", &v(r#"{"id": 5, "feature": {"type": "extrude", "sketch": 4, "regions": [{"sketch": 4, "inside": [1, 1]}], "length": 1, "mode": "add"}}"#)),
        });
        let last = steps.len() - 1;
        let e = edit(&mut tried, steps, false).unwrap_err();
        assert_eq!(e.get("step").and_then(Value::as_f64), Some(last as f64), "{e:?}");
        told += 1;
        assert_eq!(call(&mut tried, "tab_list", &Value::Obj(vec![])).unwrap(), tabs);
        // The same answers to the letter, with what was reused and what was built.
        for _ in 0..4 {
            let (tool, args) = change(&mut r, 9);
            assert_eq!(call(&mut plain, tool, &args), call(&mut tried, tool, &args), "{seed}: {tool} {args:?}");
        }
        let back = v(r#"{"id": 6, "feature": {"type": "solid", "shape": "box", "dx": 5, "dy": 5, "dz": "d", "at": {"origin": [100, 0, 0]}, "mode": "new_body"}}"#);
        assert_eq!(call(&mut plain, "feature_add", &back), call(&mut tried, "feature_add", &back));
        assert_eq!(state(&mut plain), state(&mut tried));
    }
    assert_eq!(told, 150);
}

#[test]
fn a_projected_corner_stays_where_the_single_tools_leave_it() {
    // The plate changes twice, and the sketch that has its corner is turned off between: it's saved where it was first put,
    // which is where it was drawn.
    let steps = [("parameter_set", r#"{"name": "w", "value": 60}"#), ("feature_suppress", r#"{"id": 5, "suppressed": true}"#), ("feature_suppress", r#"{"id": 4, "suppressed": true}"#), ("parameter_set", r#"{"name": "w", "value": 20}"#), ("feature_rename", r#"{"id": 1, "name": "Base"}"#)];
    let (mut one, mut all) = (start(), start());
    for (tool, args) in steps {
        call(&mut one, tool, &v(args)).unwrap();
    }
    edit(&mut all, steps.iter().map(|(t, a)| step(t, &v(a))).collect(), false).unwrap();
    assert_eq!(state(&mut one), state(&mut all));
    // A box's far corner at the 40 it was opened with, not at the 60 it had for a while nor at the 20 it has now.
    let saved = json::parse(&all.document().save_text()).unwrap();
    let corner = saved.get("features").unwrap().as_array().unwrap()[3].get("sketch").unwrap().get("entities").unwrap().as_array().unwrap()[0].to_text();
    assert!(corner.contains("40") && !corner.contains("60") && !corner.contains("20"), "{corner}");
    // One that comes without a place, and what it's from then changes: the first rebuild puts it.
    let sketch = r#"{"feature": {"type": "constrained_sketch", "plane": {"origin": [0, 0, 5]}, "sketch": {"format": "coreshape-sketch", "version": 1, "entities": [
      {"id": 1, "type": "projected", "from": {"vertex": {"faces": ["f1:side.1", "f1:side.2", "f1:end"]}}}, {"id": 2, "type": "circle", "center": [35, 25], "radius": 2}], "constraints": []}}}"#;
    let steps = [("feature_add", sketch), ("parameter_set", r#"{"name": "w", "value": 60}"#), ("parameter_set", r#"{"name": "w", "value": 30}"#)];
    let (mut one, mut all) = (start(), start());
    for (tool, args) in steps {
        call(&mut one, tool, &v(args)).unwrap();
    }
    edit(&mut all, steps.iter().map(|(t, a)| step(t, &v(a))).collect(), false).unwrap();
    assert_eq!(state(&mut one), state(&mut all));
}

#[test]
fn labels_name_features_added_before() {
    let mut s = start();
    let done = edit(
        &mut s,
        vec![
            v(r#"{"tool": "feature_add", "as": "box", "args": {"feature": {"type": "solid", "shape": "box", "dx": 9, "dy": 9, "dz": 9, "at": {"origin": [0, 100, 0]}, "mode": "new_body"}, "name": "Costs $box"}}"#),
            v(r#"{"tool": "feature_add", "as": "box_2", "args": {"id": 20, "feature": {"type": "solid", "shape": "box", "dx": 9, "dy": 9, "dz": 1, "at": {"origin": [20, 100, 0]}, "mode": "new_body"}}}"#),
            v(r#"{"tool": "feature_add", "args": {"feature": {"type": "fillet", "edges": {"between": ["f$box:end", "f$box:side.0"]}, "radius": 1, "bodies": ["f$box"]}}}"#),
            v(r#"{"tool": "feature_edit", "args": {"id": "$box_2", "feature": {"type": "solid", "shape": "box", "dx": 9, "dy": 9, "dz": 2, "at": {"origin": [20, 100, 0]}, "mode": "new_body", "app": "$box"}}}"#),
        ],
        false,
    )
    .unwrap();
    assert_eq!(done.get("added").unwrap().to_text(), r#"[{"step":0,"id":7,"as":"box"},{"step":1,"id":20,"as":"box_2"},{"step":2,"id":21}]"#);
    assert!(done.get("failed").is_none());
    let doc = s.document();
    assert_eq!(doc.feature(FeatureId(7)).unwrap().name, "Costs $box");
    assert_eq!(doc.feature(FeatureId(20)).unwrap().app.as_ref().unwrap().as_str(), Some("$box"));
    let before = state(&mut s);
    for (steps, at, why) in [
        (vec![r#"{"tool": "feature_delete", "args": {"id": "$nothing"}}"#], 0, "names no feature"),
        (vec![r#"{"tool": "feature_rename", "args": {"id": 1, "name": "x"}}"#, r#"{"tool": "feature_rename", "as": "a", "args": {"id": 1, "name": "x"}}"#], 1, "only a feature_add step"),
        (vec![r#"{"tool": "feature_add", "as": "2", "args": {}}"#], 0, "\"as\" is a label"),
        (vec![r#"{"tool": "feature_add", "to": 2}"#], 0, "a step has no field \"to\""),
        (vec![r#"{"tool": "feature_delete", "args": {"id": 6, "ids": 7}}"#], 0, "feature_delete has no field \"ids\""),
        (vec![r#"{"tool": "feature_rename", "args": {"id": 1, "name": "x"}}"#, r#"{"tool": "nonsense"}"#], 1, "there is no tool named"),
        (vec![r#"{"tool": "faces_list"}"#], 0, "faces_list can't be a step"),
        (vec![r#"{"tool": "document_save", "args": {"path": "x.json"}}"#], 0, "document_save can't be a step"),
        (vec![r#"{"tool": "document_edit", "args": {"steps": []}}"#], 0, "document_edit can't be a step"),
        (vec![r#"{"tool": "tab_new", "args": {"type": "assembly"}}"#], 0, "tab_new can't be a step"),
        (vec!["3"], 0, "a step is {"),
    ] {
        let e = edit(&mut s, steps.iter().map(|t| v(t)).collect(), true).unwrap_err();
        assert_eq!(e.get("step").unwrap().as_f64(), Some(at as f64), "{e:?}");
        assert!(e.get("error").unwrap().as_str().unwrap().contains(why), "{e:?} for {why}");
        assert_eq!(state(&mut s), before);
    }
    for whole in [r#"{}"#, r#"{"steps": []}"#, r#"{"steps": 3}"#, r#"{"steps": [], "keep": true}"#, r#"{"steps": [{"tool": "app_set"}], "keep_failed": 1}"#] {
        call(&mut s, "document_edit", &v(whole)).unwrap_err();
    }
}

#[test]
fn a_new_failure_is_given_to_the_step_that_made_it() {
    let set = |n: &str, x: f64| step("parameter_set", &Value::obj(vec![("name", Value::str(n)), ("value", Value::Num(x))]));
    let rename = || step("feature_rename", &v(r#"{"id": 3, "name": "H"}"#));
    let break_region = || step("feature_edit", &v(r#"{"id": 5, "feature": {"type": "extrude", "sketch": 4, "regions": [{"sketch": 4, "inside": [1, 1]}], "length": 1, "mode": "add"}}"#));
    let cases = [
        // Only one that could have.
        (vec![rename(), set("d", 0.0), rename()], Some(1), 3),
        // The first makes no difference, and nor does the last.
        (vec![set("w", 41.0), set("d", 0.0), set("w", 42.0)], Some(1), 3),
        // Put right in between, and then broken again.
        (vec![set("d", 0.0), set("d", 5.0), set("d", 0.0), set("w", 42.0)], Some(2), 3),
        (vec![set("w", 41.0), break_region()], Some(1), 5),
        // The boss was behind another failure when its own step came, so which it was can't be told.
        (vec![break_region(), set("d", 0.0), set("w", 44.0), set("d", 3.0)], None, 5),
    ];
    for (steps, at, feature) in cases {
        let mut s = start();
        let before = state(&mut s);
        let e = edit(&mut s, steps, false).unwrap_err();
        assert_eq!(e.get("step").and_then(Value::as_f64), at.map(|k: usize| k as f64), "{e:?}");
        assert_eq!(e.get("feature").unwrap().as_f64(), Some(feature as f64));
        assert_eq!(state(&mut s), before);
        if feature == 5 {
            let fault = &e.get("faults").unwrap().as_array().unwrap()[0];
            assert_eq!((fault.get("sketch").unwrap().as_f64(), fault.get("reason").unwrap().as_str()), (Some(4.0), Some("in_no_region")));
        }
    }
    // One that failed already may go on failing, for another reason too, and so may one that was behind it.
    let mut s = start();
    call(&mut s, "parameter_set", &v(r#"{"name": "d", "value": 0}"#)).unwrap();
    edit(&mut s, vec![set("w", 43.0)], false).unwrap();
    call(&mut s, "feature_edit", &v(r#"{"id": 5, "feature": {"type": "extrude", "sketch": 4, "length": 0, "mode": "add"}}"#)).unwrap();
    let state_of = |done: &Value, k: usize| done.get("features").unwrap().as_array().unwrap()[k].clone();
    let done = edit(&mut s, vec![set("d", 4.0)], false).unwrap();
    assert_eq!(state_of(&done, 4).get("state").unwrap().as_str(), Some("failed"), "{done:?}");
    let first = state_of(&done, 4).get("error").unwrap().to_text();
    let done = edit(&mut s, vec![break_region()], false).unwrap();
    assert_ne!(state_of(&done, 4).get("error").unwrap().to_text(), first);
    // A feature that's new is refused if it fails, unless failures are kept, and one that was built is again.
    let mut s = start();
    let bad = || step("feature_add", &v(r#"{"feature": {"type": "extrude", "sketch": 4, "length": 0, "mode": "add"}}"#));
    let e = edit(&mut s, vec![set("w", 41.0), bad()], false).unwrap_err();
    assert_eq!((e.get("step").unwrap().as_f64(), e.get("feature").unwrap().as_f64()), (Some(1.0), Some(7.0)), "{e:?}");
    let done = edit(&mut s, vec![set("w", 41.0), bad()], true).unwrap();
    assert_eq!(state_of(&done, 6).get("state").unwrap().as_str(), Some("failed"), "{done:?}");
}

#[test]
fn a_bad_sketch_says_what_is_wrong_as_data() {
    let bad = v(r#"{"type": "constrained_sketch", "sketch": {"format": "coreshape-sketch", "version": 1, "entities": [{"id": 3, "type": "circle", "center": [0, 0], "radius": 4}, {"id": 1, "type": "line", "start": [0, 0], "end": [9, 0]}],
        "constraints": [{"id": 25, "type": "midpoint", "point": "3", "line": "1"}]}}"#);
    let mut s = start();
    let args = Value::obj(vec![("id", Value::Num(2.0)), ("feature", bad.clone())]);
    let e = edit(&mut s, vec![step("feature_edit", &args)], false).unwrap_err();
    assert_eq!(e.get("faults").unwrap().to_text(), r#"[{"sketch":2,"constraint":25,"entities":[3],"reason":"not_a_point"}]"#);
    // The single tool keeps the change, and has them in the failed feature.
    let done = v(&call(&mut s, "feature_edit", &args).unwrap());
    assert_eq!(done.get("features").unwrap().as_array().unwrap()[1].get("faults").unwrap().to_text(), r#"[{"sketch":2,"constraint":25,"entities":[3],"reason":"not_a_point"}]"#);
    // One that can't even be read is refused in words, with the data beside them.
    let unread = v(&bad.to_text().replace("\"line\":\"1\"", "\"line\":\"8\""));
    let r = s.call_safely("feature_edit", &Value::obj(vec![("id", Value::Num(2.0)), ("feature", unread.clone())]));
    assert_eq!(r.get("structuredContent").unwrap().to_text(), r#"{"faults":[{"sketch":2,"constraint":25,"entities":[8],"reason":"no_such_entity"}]}"#);
    let e = edit(&mut s, vec![step("feature_add", &Value::obj(vec![("feature", unread)]))], false).unwrap_err();
    assert_eq!(e.get("faults").unwrap().to_text(), r#"[{"constraint":25,"entities":[8],"reason":"no_such_entity"}]"#);
    // Other refusals are as they were.
    assert!(s.call_safely("feature_delete", &v(r#"{"id": 1}"#)).get("structuredContent").is_none());
}

#[test]
fn queries_go_by_labels_and_say_what_they_found() {
    let chamfer = |count: &str| {
        vec![
            v(r#"{"tool": "feature_add", "as": "box", "args": {"feature": {"type": "solid", "shape": "box", "dx": 9, "dy": 9, "dz": 9, "at": {"origin": [0, 100, 0]}, "mode": "new_body"}}}"#),
            v(&format!(r#"{{"tool": "feature_add", "args": {{"feature": {{"type": "chamfer", "distance": 1, "edges": {{"query": {{"both": [{{"made_by": "$box"}}, {{"on": {{"face": "f$box:end"}}}}, {{"body": "f$box"}}]}}, "count": {count}}}}}}}}}"#)),
        ]
    };
    let mut s = start();
    let before = state(&mut s);
    let e = edit(&mut s, chamfer("[5, 6]"), false).unwrap_err();
    assert_eq!((e.get("step").unwrap().as_f64(), e.get("feature").unwrap().as_f64()), (Some(1.0), Some(8.0)), "{e:?}");
    let fault = e.get("query_fault").unwrap();
    assert_eq!((fault.get("found").unwrap().as_f64(), fault.get("expected").unwrap().to_text()), (Some(4.0), "[5,6]".to_string()));
    assert_eq!(state(&mut s), before);
    let done = edit(&mut s, chamfer("[4, 4]"), false).unwrap();
    assert!(done.get("failed").is_none(), "{done:?}");
    assert!(s.document().save_text().contains("\"made_by\": 7"));
}

#[test]
fn bends_can_be_edited_in_a_series() {
    let chain = r#"{"feature": {"type": "constrained_sketch", "sketch": {"format": "coreshape-sketch", "version": 1, "entities": [
        {"id": 1, "type": "line", "start": [0, 0], "end": [30, 0]}, {"id": 2, "type": "line", "start": [30, 0], "end": [30, 20]}], "constraints": [{"id": 1, "type": "coincident", "a": "1.end", "b": "2.start"}]}}}"#;
    let steps = [("feature_add", chain), ("feature_add", r#"{"feature": {"type": "sheet_metal", "sketch": 1, "thickness": 1, "depth": 20}}"#), ("bend_edit", r#"{"bend": "f2:bend.0", "bend_radius": 3}"#), ("bend_edit", r#"{"bend": "f2:bend.0", "k_factor": 0.4}"#)];
    let (mut one, mut all) = (Session::new(".".into()), Session::new(".".into()));
    for (tool, args) in steps {
        call(&mut one, tool, &v(args)).unwrap();
    }
    assert!(one.outcome().failed.is_none());
    edit(&mut all, steps.iter().map(|(t, a)| step(t, &v(a))).collect(), false).unwrap();
    assert_eq!(state(&mut one), state(&mut all));
    assert!(all.document().save_text().contains("bend_radius"));
}
