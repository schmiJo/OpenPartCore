//! What's wrong with a sketch as data: for each kind of mistake, the constraint, the entities and the reason, beside the words
//! and fields there have always been.

use coreshape_sketch::json::Value;
use coreshape_sketch::expr::Env;
use coreshape_sketch::{ErrorKind, Reason, Sketch, SketchError};

fn sketch(entities: &str, constraints: &str, more: &str) -> Result<Sketch, SketchError> {
    Sketch::load_text(&format!(r#"{{"format": "coreshape-sketch", "version": 1, "entities": [{entities}], "constraints": [{constraints}]{more}}}"#))
}

/// Reads, solves and closes a sketch, and gives what's wrong first.
fn wrong(entities: &str, constraints: &str, more: &str) -> SketchError {
    let env = Env::new();
    match sketch(entities, constraints, more).and_then(|s| s.solve_with(&env)).and_then(|s| s.sketch.regions()) {
        Err(e) => e,
        Ok(_) => panic!("nothing is wrong with {entities} {constraints} {more}"),
    }
}

/// Two joined lines, a circle, a point, a spline and an ellipse.
const SOME: &str = r#"
    {"id": 1, "type": "line", "start": [0, 0], "end": [10, 0]}, {"id": 2, "type": "line", "start": [10, 0], "end": [10, 8]},
    {"id": 3, "type": "circle", "center": [30, 0], "radius": 4}, {"id": 4, "type": "point", "at": [3, 3]},
    {"id": 5, "type": "spline", "points": [[50, 0], [55, 5], [60, 0], [65, 5]]},
    {"id": 6, "type": "ellipse", "center": [0, 40], "major": [9, 40], "minor": 3}"#;

/// The faults as short text: `c7 [1, 2] conflict`.
fn short(e: &SketchError) -> Vec<String> {
    e.faults
        .iter()
        .map(|f| {
            let ids: Vec<String> = f.entities.iter().map(|e| e.0.to_string()).collect();
            let of = f.constraint.map_or(String::new(), |c| format!("c{} ", c.0));
            let pick = f.pick.map_or(String::new(), |k| format!(" pick {k}"));
            format!("{of}[{}]{pick} {}", ids.join(", "), f.reason.word())
        })
        .collect()
}

#[test]
fn each_mistake_has_its_reason() {
    let with = |c: &str| wrong(SOME, &format!(r#"{{"id": 25, {c}}}"#), "");
    let cases: Vec<(SketchError, &str)> = vec![
        // Reading a constraint.
        (with(r#""type": "horizontal", "a": "1", "c": 3"#), "c25 [] unknown_field"),
        (with(r#""type": "horizontal""#), "c25 [] missing_field"),
        (with(r#""type": "sideways", "a": "1""#), "c25 [] unknown_type"),
        (with(r#""type": "horizontal", "a": "one""#), "c25 [] bad_reference"),
        (with(r#""type": "parallel", "a": "1.end", "b": "2""#), "c25 [1] not_whole"),
        (with(r#""type": "radius", "of": "3", "value": "2 +""#), "c25 [] bad_value"),
        (with(r#""type": "parallel", "a": "1", "b": "2", "reference": true"#), "c25 [] no_value"),
        (with(r#""type": "parallel", "a": "1", "b": "9""#), "c25 [9] no_such_entity"),
        (wrong(SOME, r#"{"id": 7, "type": "horizontal", "a": "1"}, {"id": 7, "type": "vertical", "a": "2"}"#, ""), "c7 [] id_twice"),
        // Reading an entity.
        (wrong(r#"{"id": 1, "type": "blob"}"#, "", ""), "[1] unknown_type"),
        (wrong(r#"{"id": 1, "type": "circle", "center": [0, 0]}"#, "", ""), "[1] missing_field"),
        (wrong(r#"{"id": 1, "type": "circle", "center": [0, "x"], "radius": 2}"#, "", ""), "[1] bad_value"),
        (wrong(r#"{"id": 1, "type": "point", "at": [0, 0]}, {"id": 1, "type": "point", "at": [1, 0]}"#, "", ""), "[1] id_twice"),
        (wrong(r#"{"id": 1, "type": "spline", "through": [[0, 0], [1, 1]], "points": [[0, 0]]}"#, "", ""), "[1] bad_spline"),
        (wrong(r#"{"id": 1, "type": "projected", "from": 3}"#, "", ""), "[1] bad_projection"),
        // Reading a text.
        (wrong(SOME, "", r#", "texts": [{"id": 9, "at": 4, "up": 4, "text": "a"}]"#), "[9, 4] point_taken"),
        (wrong(SOME, "", r#", "texts": [{"id": 9, "at": 1, "up": 4, "text": "a"}]"#), "[9, 1] not_a_point"),
        (wrong(SOME, "", r#", "texts": [{"id": 9, "at": 40, "up": 4, "text": "a"}]"#), "[9, 40] no_such_entity"),
        // Checking.
        (wrong(r#"{"id": 1, "type": "circle", "center": [0, 0], "radius": 0}"#, "", ""), "[1] not_positive"),
        (wrong(r#"{"id": 1, "type": "point", "at": [0, 1e300]}"#, "", ""), "[1] bad_number"),
        (wrong(r#"{"id": 1, "type": "projected", "from": {"vertex": {"point": [0, 0, 0]}}}"#, "", ""), "[1] not_placed"),
        (with(r#""type": "coincident", "a": "3", "b": "1""#), "c25 [1, 3] needs_a_point"),
        (with(r#""type": "midpoint", "point": "3", "line": "1""#), "c25 [3] not_a_point"),
        (with(r#""type": "parallel", "a": "1", "b": "3""#), "c25 [3] not_a_line"),
        (with(r#""type": "radius", "of": "2", "value": 3"#), "c25 [2] not_a_circle"),
        (with(r#""type": "minor_radius", "of": "3", "value": 3"#), "c25 [3] not_an_ellipse"),
        (with(r#""type": "coincident", "a": "5.p1", "b": "5""#), "c25 [5] not_supported"),
        (with(r#""type": "equal", "a": "1", "b": "3""#), "c25 [1, 3] not_alike"),
        (with(r#""type": "tangent", "a": "1", "b": "2""#), "c25 [1, 2] two_lines"),
        (with(r#""type": "normal", "a": "1", "b": "5""#), "c25 [5] not_supported"),
        (with(r#""type": "angle", "a": "3", "value": 30"#), "c25 [3] no_angle"),
        (with(r#""type": "radius", "of": "3", "value": -1"#), "c25 [] not_positive"),
        (with(r#""type": "radius", "of": "3", "value": "width""#), "c25 [] no_such_parameter"),
        (with(r#""type": "radius", "of": "3", "value": "1 / 0""#), "c25 [] bad_value"),
        (with(r#""type": "fix", "what": "4", "at": [1]"#), "c25 [4] wrong_count"),
        // Regions.
        (wrong(r#"{"id": 1, "type": "line", "start": [0, 0], "end": [10, 0]}"#, "", ""), "[1] free_end"),
        (wrong(r#"{"id": 1, "type": "point", "at": [0, 0]}"#, "", ""), "[] no_regions"),
        (wrong(SOME, "", r#", "picked_regions": ["r0123456789ab"]"#), "[] pick 0 no_such_region"),
        (wrong(SOME, "", r#", "picked_regions": [{"inside": [30, 1]}, {"inside": [80, 80]}]"#), "[] pick 1 in_no_region"),
        (wrong(SOME, "", r#", "picked_regions": [{"inside": [34, 0]}]"#), "[3] pick 0 on_a_boundary"),
        (wrong(SOME, "", r#", "picked_regions": [{"inside": [30, 1]}, {"inside": [31, 0]}]"#), "[] pick 1 picked_twice"),
        (wrong(SOME, "", r#", "picked_regions": [{"inside": [30]}]"#), "[] pick 0 bad_value"),
    ];
    let off: Vec<String> = cases.iter().filter(|(e, expected)| short(e) != [*expected]).map(|(e, expected)| format!("{:?} for {expected}: {e}", short(e))).collect();
    assert!(off.is_empty(), "{off:#?}");
    for (e, expected) in &cases {
        // The JSON says the same, after the fields there were.
        let json = e.to_json();
        let Value::Obj(items) = &json else { panic!() };
        assert_eq!(items.iter().map(|(k, _)| k.as_str()).collect::<Vec<_>>(), ["kind", "message", "constraints", "entities", "faults"]);
        let one = &json.get("faults").unwrap().as_array().unwrap()[0];
        assert_eq!(one.get("reason").unwrap().as_str(), expected.rsplit(' ').next());
    }
    // As the design has it, but for the message.
    let e = with(r#""type": "midpoint", "point": "3", "line": "1""#);
    assert_eq!(e.to_json().get("faults").unwrap().to_text(), r#"[{"constraint":25,"entities":[3],"reason":"not_a_point"}]"#);
    assert_eq!((e.kind, e.constraints.len(), e.entities.len()), (ErrorKind::Invalid, 1, 0));
}

#[test]
fn what_cant_all_hold_is_a_fault_for_each_constraint() {
    // A line held at two lengths, with a constraint that has nothing to do with it.
    let e = wrong(
        SOME,
        r#"{"id": 1, "type": "distance", "a": "1.start", "b": "1.end", "value": 10}, {"id": 2, "type": "vertical", "a": "2"},
           {"id": 3, "type": "distance", "a": "1.start", "b": "1.end", "value": 12}"#,
        "",
    );
    assert_eq!(short(&e), ["c1 [1] conflict", "c3 [1] conflict"]);
    assert_eq!(e.constraints.len(), 2);
    // Two points of a line put in one place leave nothing of it.
    let e = wrong(r#"{"id": 1, "type": "line", "start": [0, 0], "end": [10, 0]}"#, r#"{"id": 1, "type": "coincident", "a": "1.start", "b": "1.end"}"#, "");
    assert_eq!(e.kind, ErrorKind::Collapsed);
    assert!(short(&e).iter().all(|f| f.ends_with("[1] collapsed")) && !e.faults.is_empty(), "{:?}", short(&e));
}

#[test]
fn a_drag_says_what_cant_be_moved() {
    let s = sketch(SOME, "", "").unwrap();
    let grab = |id: &str| s.drag_with(coreshape_sketch::Grab::Point(coreshape_sketch::Ref::parse(id).unwrap()), [1.0, 1.0], &Env::new()).unwrap_err();
    assert_eq!(short(&grab("77.end")), ["[77] no_such_entity"]);
    assert_eq!(short(&grab("3.end")), ["[3] not_a_point"]);
}

#[test]
fn words_are_each_their_own() {
    let mut words: Vec<&str> = Reason::ALL.iter().map(|r| r.word()).collect();
    assert!(words.iter().all(|w| w.chars().all(|c| c.is_ascii_lowercase() || c == '_')));
    words.sort_unstable();
    words.dedup();
    assert_eq!(words.len(), Reason::ALL.len());
}
