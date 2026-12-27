//! Edges and faces asked for by what they are: each word of a query against what a person would count, and what a query does
//! when the model changes under it.

use coreshape::saved::body_bits;
use coreshape_document::json::{parse, Value};
use coreshape_document::*;
use std::f64::consts::PI;

fn add(doc: &mut Document, text: &str) -> FeatureId {
    let op = read_op(&parse(text).unwrap(), &[]).unwrap_or_else(|e| panic!("{text}: {e}"));
    doc.add(op).unwrap()
}

/// A plate 100 by 60 by 10 with its corner at the origin (f2), four M3 holes and an M4 one from its top (f3, f4), and a boss of
/// radius 8 and height 12 on its top (f6).
fn plate() -> Document {
    let mut doc = Document::new();
    add(&mut doc, r#"{"type":"sketch","regions":[{"outer":{"type":"rect","x":0,"y":0,"w":100,"h":60}}]}"#);
    add(&mut doc, r#"{"type":"extrude","sketch":1,"length":10}"#);
    add(&mut doc, r#"{"type":"hole","plane":"f2:end","points":[[10,10],[90,10],[10,50],[90,50]],"size":"M3","end":"through_all"}"#);
    add(&mut doc, r#"{"type":"hole","plane":"f2:end","points":[[30,30]],"size":"M4","style":"counterbore","end":"through_all"}"#);
    add(&mut doc, r#"{"type":"sketch","plane":{"origin":[0,0,10],"z":[0,0,1],"x":[1,0,0]},"regions":[{"outer":{"type":"circle","cx":65,"cy":30,"r":8}}]}"#);
    add(&mut doc, r#"{"type":"extrude","sketch":5,"length":12}"#);
    doc
}

fn edges(doc: &mut Document, q: &str) -> Vec<Match> {
    let ask = Ask::new(read_edge_query(&parse(q).unwrap()).unwrap_or_else(|e| panic!("{q}: {e}")));
    doc.find_edges(&ask, None).unwrap_or_else(|e| panic!("{q}: {e}"))
}

fn faces(doc: &mut Document, q: &str) -> Vec<Match> {
    let ask = Ask::new(read_face_query(&parse(q).unwrap()).unwrap_or_else(|e| panic!("{q}: {e}")));
    doc.find_faces(&ask, None).unwrap_or_else(|e| panic!("{q}: {e}"))
}

fn names(list: &[Match]) -> Vec<&str> {
    let mut out: Vec<&str> = list.iter().map(|m| m.name.as_str()).collect();
    out.sort();
    out
}

fn volume(o: &Outcome) -> f64 {
    coreshape::mass_properties(o.body.as_ref().unwrap()).volume
}

fn failure(o: &Outcome) -> (&str, Option<&QueryFault>) {
    let s = &o.steps[o.failed.expect("it should fail")];
    let StepState::Failed(why) = &s.state else { unreachable!() };
    (why, s.query_fault.as_deref())
}

#[test]
fn each_word_for_faces_finds_what_a_person_would() {
    let doc = &mut plate();
    // 6 of the plate, a bore for each hole, a counterbore and its floor, and the boss's side and top.
    assert_eq!(faces(doc, r#""all""#).len(), 6 + 5 + 2 + 2);
    assert_eq!(names(&faces(doc, r#"{"face":"f2:end"}"#)), ["f2:end"]);
    assert_eq!(faces(doc, r#"{"surface":"plane"}"#).len(), 6 + 1 + 1);
    assert_eq!(faces(doc, r#"{"surface":"cylinder"}"#).len(), 5 + 1 + 1);
    assert_eq!(faces(doc, r#"{"surface":"torus"}"#).len(), 0);
    assert_eq!(names(&faces(doc, r#"{"radius":"4 * 2"}"#)), ["f6:side.0"]);
    // Facing up: the plate's top, the boss's and the counterbore's floor. A length makes no difference to a direction.
    assert_eq!(names(&faces(doc, r#"{"facing":[0,0,5]}"#)), ["f2:end", "f4:cbore_floor.0", "f6:end"]);
    assert_eq!(names(&faces(doc, r#"{"facing":[0,0,-1]}"#)), ["f2:start"]);
    assert_eq!(names(&faces(doc, r#"{"hole":"M3"}"#)), ["f3:bore.0", "f3:bore.1", "f3:bore.2", "f3:bore.3"]);
    assert_eq!(names(&faces(doc, r#"{"hole":"m4"}"#)), ["f4:bore.0"]);
    assert_eq!(names(&faces(doc, r#"{"hole":{"metric":"2 + 2"}}"#)), ["f4:bore.0"]);
    assert_eq!(names(&faces(doc, r#"{"made_by":4}"#)), ["f4:bore.0", "f4:cbore.0", "f4:cbore_floor.0"]);
    assert_eq!(faces(doc, r#"{"body":"f2"}"#).len(), 15);
    assert_eq!(names(&faces(doc, r#"{"touching":{"face":"f6:end"}}"#)), ["f6:side.0"]);
    assert_eq!(names(&faces(doc, r#"{"touching":{"any":[{"face":"f6:end"},{"face":"f6:side.0"}]}}"#)), ["f2:end"]);
    assert_eq!(names(&faces(doc, r#"{"most":[0,0,1],"of":{"facing":[0,0,1]}}"#)), ["f6:end"]);
    assert_eq!(names(&faces(doc, r#"{"most":[0,-1,0],"of":"all"}"#)).len(), 1);
    assert_eq!(names(&faces(doc, r#"{"largest":"all"}"#)), ["f2:start"]);
    // The boss covers part of the plate's top, so the bottom is the larger. The two long sides are as large as each other.
    assert_eq!(faces(doc, r#"{"largest":{"any":[{"facing":[0,1,0]},{"facing":[0,-1,0]},{"facing":[1,0,0]}]}}"#).len(), 2);
    // An M3 bore, 3.4 across and 10 deep, is smaller than the M4's floor and wall, and there are four.
    assert_eq!(names(&faces(doc, r#"{"smallest":{"hole":"M3"}}"#)).len(), 4);
    assert_eq!(faces(doc, r#"{"both":[{"surface":"cylinder"},{"not":{"hole":"M3"}}]}"#).len(), 3);
    assert_eq!(faces(doc, r#"{"any":[{"hole":"M3"},{"hole":"M4"},{"hole":"M3"}]}"#).len(), 5);
}

#[test]
fn each_word_for_edges_finds_what_a_person_would() {
    let doc = &mut plate();
    // A rim listed in two halves is one edge: 12 of the box, 2 for each M3, 4 for the counterbored one, and the boss's 2.
    assert_eq!(edges(doc, r#""all""#).len(), 12 + 8 + 4 + 2);
    assert_eq!(edges(doc, r#"{"on":{"face":"f2:end"}}"#).len(), 4 + 4 + 1 + 1);
    assert_eq!(edges(doc, r#"{"on_face":"f2:end"}"#).len(), 10);
    assert_eq!(edges(doc, r#"{"both":[{"on":{"hole":"M3"}},{"on":{"face":"f2:end"}}]}"#).len(), 4);
    assert_eq!(edges(doc, r#"{"between":[{"hole":"M3"},"f2:start"]}"#).len(), 4);
    assert_eq!(edges(doc, r#"{"between":[{"face":"f6:side.0"},"f2:end"]}"#).len(), 1);
    assert_eq!(edges(doc, r#"{"between":["f2:end","f2:side.0"]}"#).len(), 1);
    assert_eq!(edges(doc, r#"{"curve":"line"}"#).len(), 12);
    assert_eq!(edges(doc, r#"{"curve":"circle"}"#).len(), 14);
    assert_eq!(edges(doc, r#"{"length":"50 * 2"}"#).len(), 4);
    assert_eq!(edges(doc, r#"{"parallel":[0,0,1]}"#).len(), 4);
    assert_eq!(edges(doc, r#"{"radius":8}"#).len(), 2);
    assert_eq!(edges(doc, r#"{"made_by":6}"#).len(), 2);
    assert_eq!(edges(doc, r#"{"body":"f2"}"#).len(), 26);
    assert_eq!(edges(doc, r#"{"not":{"curve":"line"}}"#).len(), 14);
    assert_eq!(edges(doc, r#"{"longest":"all"}"#).len(), 4);
    assert_eq!(edges(doc, r#"{"shortest":{"curve":"line"}}"#).len(), 4);
    assert_eq!(edges(doc, r#"{"any":[{"curve":"line"},{"radius":8}]}"#).len(), 14);
    // Only where the boss stands on the plate, and where the counterbore's floor meets its wall, is there more than half a turn of material.
    assert_eq!(edges(doc, r#"{"convex":false}"#).len(), 2);
    assert_eq!(edges(doc, r#"{"convex":true}"#).len(), 24);
    // The upright edges reach the plate's top and aren't at it.
    let top = edges(doc, r#"{"most":[0,0,1],"of":{"on":{"made_by":2}}}"#);
    assert!(top.iter().all(|m| m.at.z == 10.0) && top.len() == 4 + 4 + 1 + 1, "{top:?}");
    let upright = edges(doc, r#"{"most":[0,0,1],"of":{"parallel":[0,0,1]}}"#);
    assert_eq!(upright.len(), 4);
    assert_eq!(names(&edges(doc, r#"{"most":[0,0,1],"of":"all"}"#)), ["f6:end|f6:side.0"]);
}

#[test]
fn the_topmost_of_curved_edges_go_by_their_exact_lowest_points() {
    let mut doc = Document::new();
    // Two rods lying along y, their end rims standing upright: one of radius 10 whose rims go down to -10, and one of radius 4
    // at height 1 whose rims go down to -3, though the first ones reach higher. The big one's seams are at its top and bottom, so neither half's middle is its lowest point.
    add(&mut doc, r#"{"type":"solid","shape":"cylinder","radius":10,"height":20,"at":{"origin":[0,0,0],"z":[0,1,0],"x":[0,0,1]},"mode":"new_body"}"#);
    add(&mut doc, r#"{"type":"solid","shape":"cylinder","radius":4,"height":20,"at":{"origin":[40,0,1],"z":[0,1,0],"x":[0.6,0,0.8]},"mode":"new_body"}"#);
    let top = edges(&mut doc, r#"{"most":[0,0,1],"of":"all"}"#);
    assert_eq!(top.len(), 2);
    assert!(top.iter().all(|m| m.body.text() == "f2"));
    let body = doc.rebuild(None).body.unwrap();
    for (e, edge) in body.edges.iter().enumerate() {
        for d in [coreshape::Vec3::Z, coreshape::v3(0.3, -0.4, 0.5).normalized()] {
            let (sampled, exact) = (0..=20000).map(|k| edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 20000.0).dot(d)).fold((f64::MAX, edge.lowest_along(d)), |(m, x), v| (m.min(v), x));
            assert!(exact <= sampled + 1e-12 && sampled - exact < 1e-6, "edge {e}: {exact} against {sampled}");
        }
    }
}

#[test]
fn tangent_edges_carry_on_as_a_fillet_follows_them() {
    let mut doc = Document::new();
    add(&mut doc, r#"{"type":"sketch","regions":[{"outer":{"type":"rounded_rect","cx":0,"cy":0,"w":40,"h":30,"r":5}}]}"#);
    add(&mut doc, r#"{"type":"extrude","sketch":1,"length":10}"#);
    // From one straight edge at the top, all eight round it.
    assert_eq!(edges(&mut doc, r#"{"tangent_to":{"both":[{"on_face":"f2:end"},{"most":[1,0,0],"of":{"on_face":"f2:end"}}]}}"#).len(), 8);
    // The upright edges are where the corners go smoothly over: neither convex nor concave.
    assert_eq!(edges(&mut doc, r#"{"convex":true}"#).len(), 16);
    assert_eq!(edges(&mut doc, r#"{"convex":false}"#).len(), 0);
}

#[test]
fn a_fillet_by_a_query_is_the_one_by_picks() {
    let mut asked = plate();
    let mut picked = asked.clone();
    add(&mut asked, r#"{"type":"chamfer","edges":{"query":{"both":[{"on":{"hole":"M3"}},{"on":{"face":"f2:end"}}]},"count":[4,4]},"distance":0.5}"#);
    add(&mut picked, r#"{"type":"chamfer","edges":{"any":[{"between":["f2:end","f3:bore.0"]},{"between":["f2:end","f3:bore.1"]},{"between":["f2:end","f3:bore.2"]},{"between":["f2:end","f3:bore.3"]}]},"distance":0.5}"#);
    let (a, b) = (asked.rebuild(None), picked.rebuild(None));
    assert_eq!((a.failed, b.failed), (None, None));
    assert_eq!(body_bits(a.body.as_ref().unwrap()), body_bits(b.body.as_ref().unwrap()));
    // Each ring takes a triangle 0.5 by 0.5 turned round the hole, whose middle is a third of the way out.
    let ring = 2.0 * PI * (1.7 + 0.5 / 3.0) * 0.125;
    let before = asked.rebuild(Some(5));
    assert!((volume(&before) - volume(&a) - 4.0 * ring).abs() < 1e-6);
}

#[test]
fn queries_save_and_load_as_they_are() {
    for text in [
        r#"{"type":"fillet","edges":{"query":{"both":[{"on":{"hole":"M3"}},{"most":[0,0,1],"of":"all"}]},"count":[4,4]},"radius":1}"#,
        r#"{"type":"fillet","edges":{"query":{"between":[{"face":"f2:end"},{"touching":{"largest":"all"}}]}},"radius":1}"#,
        r#"{"type":"fillet","edges":{"any":[{"between":["f2:end","f2:side.0"]},{"query":{"tangent_to":{"length":"2 * w"}}}]},"radius":1}"#,
        r#"{"type":"fillet","edges":{"query":{"any":[{"curve":"line"},{"not":{"convex":false}},{"longest":{"body":"f2.1"}},{"shortest":{"made_by":2}},{"near":[1,2,3],"tolerance":0.5}]}},"radius":1}"#,
        r#"{"type":"shell","open":{"faces":{"most":[0,0,1],"of":{"facing":[0,0,1]}},"count":[1,2]},"thickness":2}"#,
        r#"{"type":"draft","faces":{"faces":{"not":{"surface":"plane"}}},"neutral":"f2:start","degrees":2}"#,
        r#"{"type":"delete_face","faces":{"faces":{"hole":{"metric":"d"}}}}"#,
        r#"{"type":"delete_face","faces":{"faces":{"radius":"w / 2"}},"leave_open":true}"#,
        r#"{"type":"thicken","faces":{"faces":{"both":[{"made_by":2},{"surface":"plane"}]}},"thickness":1,"mode":"new_body"}"#,
        r#"{"type":"copy_faces","faces":{"faces":{"smallest":{"body":"f2"}}}}"#,
        r#"{"type":"extrude","faces":{"faces":"all"},"length":5,"mode":"add"}"#,
        r#"{"type":"convert","faces":{"faces":{"face":"f2:end"}},"thickness":2,"relief":{"type":"obround"}}"#,
    ] {
        let op = read_op(&parse(text).unwrap(), &[]).unwrap_or_else(|e| panic!("{text}: {e}"));
        let written = op_value(&op).to_text();
        let again = read_op(&parse(&written).unwrap(), &[]).unwrap_or_else(|e| panic!("{written}: {e}"));
        assert_eq!(op, again, "{written}");
        assert_eq!(op_value(&again).to_text(), written);
        assert!(op.references().iter().all(|r| r.0 == 2 || r.0 == 1), "{:?}", op.references());
    }
    // The query is what's written, not its answer.
    let mut doc = plate();
    add(&mut doc, r#"{"type":"fillet","edges":{"query":{"radius":8},"count":[2,2]},"radius":1}"#);
    doc.rebuild(None);
    let text = doc.save_text();
    assert!(parse(&text).unwrap().to_text().contains(r#""edges":{"query":{"radius":8},"count":[2,2]}"#));
    let mut again = Document::load_text(&text).unwrap();
    assert_eq!(again.save_text(), text);
    assert_eq!(body_bits(again.rebuild(None).body.as_ref().unwrap()), body_bits(doc.rebuild(None).body.as_ref().unwrap()));
    // And clicking leaves a query as it is.
    let (clicked, _) = follow::as_clicked(&doc).unwrap();
    assert!(parse(&clicked.save_text()).unwrap().to_text().contains(r#""edges":{"query":{"radius":8},"count":[2,2]}"#));
}

#[test]
fn what_cant_be_read_is_refused_with_what_there_is() {
    let edges = |q: &str| read_edge_select(&parse(&format!(r#"{{"query":{q}}}"#)).unwrap()).unwrap_err().to_string();
    let faces = |q: &str| read_face_ask(&parse(&format!(r#"{{"faces":{q}}}"#)).unwrap()).unwrap_err().to_string();
    for (said, wants) in [
        (edges(r#"{"onn":{"hole":"M3"}}"#), vec!["no \"onn\"", "{\"on\": faces}", "tangent_to"]),
        (edges(r#"{"curve":"arc"}"#), vec!["line, circle, ellipse, traced, spline", "\"arc\""]),
        (edges(r#"{"on":"f2:end"}"#), vec![r#"{"face": "f2:end"}"#]),
        (edges(r#"{"most":[0,0,1]}"#), vec!["\"of\""]),
        (edges(r#"{"of":"all"}"#), vec!["\"most\""]),
        (edges(r#"{"any":[]}"#), vec!["at least one"]),
        (edges(r#"{"curve":"line","length":3}"#), vec!["one thing", "both"]),
        (edges(r#"{"query":"all"}"#), vec!["no \"query\""]),
        (edges(r#"{"convex":"yes"}"#), vec!["true"]),
        (edges(r#"{"made_by":"f2"}"#), vec!["feature's id"]),
        (faces(r#"{"colour":"red"}"#), vec!["no \"colour\"", "\"largest\""]),
        (faces(r#"{"surface":"round"}"#), vec!["plane, cylinder", "\"round\""]),
        (faces(r#"{"hole":"M3.3"}"#), vec!["M3.3", "M4"]),
        (faces(r#"{"hole":3}"#), vec!["\"metric\""]),
        (faces(r#""f2:end""#), vec![r#"{"face": "f2:end"}"#]),
        (faces(r#"[]"#), vec!["one of"]),
    ] {
        for want in wants {
            assert!(said.contains(want), "{said} should have {want}");
        }
    }
    for count in ["4", "[4]", "[5,4]", "[0,4]", "[1.5,2]", "[1,2,3]", "null"] {
        let why = read_edge_select(&parse(&format!(r#"{{"query":"all","count":{count}}}"#)).unwrap()).unwrap_err().to_string();
        assert!(why.contains("fewest and the most"), "{count}: {why}");
    }
    assert!(read_edge_select(&parse(r#"{"query":"all","counts":[1,1]}"#).unwrap()).unwrap_err().to_string().contains("unknown field \"counts\""));
    // A list isn't cut short or taken for a query, and a query isn't taken where one name goes.
    assert!(read_op(&parse(r#"{"type":"shell","open":{"facess":"all"},"thickness":1}"#).unwrap(), &[]).is_err());
    assert!(read_op(&parse(r#"{"type":"fillet","edges":{"faces":"all"},"radius":1}"#).unwrap(), &[]).is_err());
    assert!(Op::fillet(EdgeSelect::All, 1.0).asking_faces(Ask::new(FaceQuery::All)).is_err());
}

#[test]
fn a_query_from_a_file_is_only_so_deep_and_so_long() {
    let deep = |n: usize| format!("{}\"all\"{}", r#"{"not":"#.repeat(n), "}".repeat(n));
    assert!(read_edge_query(&parse(&deep(31)).unwrap()).is_ok());
    assert!(read_edge_query(&parse(&deep(32)).unwrap()).unwrap_err().to_string().contains("32 deep"));
    let wide = |n: usize| format!(r#"{{"any":[{}]}}"#, vec!["\"all\""; n].join(","));
    assert!(read_face_query(&parse(&wide(999)).unwrap()).is_ok());
    assert!(read_face_query(&parse(&wide(1000)).unwrap()).unwrap_err().to_string().contains("1000 parts"));
}

#[test]
fn finding_nothing_says_what_was_empty_in_words_and_as_data() {
    let mut doc = plate();
    let id = add(&mut doc, r#"{"type":"chamfer","edges":{"query":{"both":[{"on":{"hole":"M5"}},{"on":{"face":"f2:end"}}]}},"distance":0.5}"#);
    let o = doc.rebuild(None);
    let (why, fault) = failure(&o);
    assert!(why.contains("finds no edge") && why.contains(r#"its part {"on":{"hole":"M5"}} finds none"#) && why.contains("no hole here has the size M5, only M3, M4"), "{why}");
    assert_eq!(
        fault.unwrap().to_json().to_text(),
        r#"{"query":{"both":[{"on":{"hole":"M5"}},{"on":{"face":"f2:end"}}]},"found":0,"which":[],"empty":[{"on":{"hole":"M5"}}]}"#
    );
    // The same is there when the failure is only remembered.
    let first = o.steps[o.failed.unwrap()].query_fault.clone();
    assert_eq!(doc.rebuild(None).steps[o.failed.unwrap()].query_fault, first);
    // Too many, or too few.
    let edit = |doc: &mut Document, text: &str| doc.edit(id, read_op(&parse(text).unwrap(), &[]).unwrap()).unwrap();
    edit(&mut doc, r#"{"type":"chamfer","edges":{"query":{"on":{"hole":"M3"}},"count":[4,4]},"distance":0.5}"#);
    let o = doc.rebuild(None);
    let (why, fault) = failure(&o);
    let fault = fault.unwrap();
    assert!(why.contains("finds 8 edges, where \"count\" says 4: ") && why.contains(r#"{"between":["f2:end","f3:bore.0"]}"#) && why.ends_with('…'), "{why}");
    assert_eq!((fault.found, fault.expected, fault.which.len(), fault.empty.len()), (8, Some((4, 4)), 8, 0));
    // What it lists are selections that work.
    for which in &fault.which {
        assert_eq!(edges(&mut doc.clone(), &which.to_text()).len(), 1);
    }
    edit(&mut doc, r#"{"type":"chamfer","edges":{"query":{"radius":8},"count":[3,5]},"distance":0.5}"#);
    assert!(failure(&doc.rebuild(None)).0.contains("finds 2 edges, where \"count\" says 3 to 5"));
    // Parts that each find something, and share nothing.
    edit(&mut doc, r#"{"type":"chamfer","edges":{"query":{"both":[{"curve":"line"},{"radius":8}]}},"distance":0.5}"#);
    let o = doc.rebuild(None);
    let (why, fault) = failure(&o);
    assert!(why.contains(r#"{"curve":"line"} finds 12, {"radius":8} finds 2, and none is in all of them"#), "{why}");
    assert!(fault.unwrap().empty.is_empty());
    // Another failure has no fault, though a query was looked up.
    edit(&mut doc, r#"{"type":"fillet","edges":{"query":{"radius":8}},"radius":500}"#);
    let o = doc.rebuild(None);
    assert!(failure(&o).1.is_none());
    // Faces, by their keys.
    edit(&mut doc, r#"{"type":"delete_face","faces":{"faces":{"hole":"M3"},"count":[1,3]}}"#);
    let o = doc.rebuild(None);
    let (why, fault) = failure(&o);
    assert!(why.contains("4 faces"), "{why}");
    assert_eq!(fault.unwrap().which.iter().map(|v| v.as_str().unwrap()).collect::<Vec<_>>(), ["f3:bore.0", "f3:bore.1", "f3:bore.2", "f3:bore.3"]);
}

#[test]
fn a_query_that_places_something_fails_with_its_fault_too() {
    let mut doc = plate();
    add(&mut doc, r#"{"type":"plane","plane_type":"curve_point","edge":{"query":{"length":77}},"fraction":0.5}"#);
    let o = doc.rebuild(None);
    let (why, fault) = failure(&o);
    assert_eq!(fault.map(|f| f.found), Some(0), "{why}");
}

#[test]
fn a_parameter_changes_what_a_query_finds() {
    let mut doc = Document::new();
    doc.set_parameter("d", 3.0).unwrap();
    doc.set_parameter("w", 40.0).unwrap();
    doc.set_parameter("want", 3.0).unwrap();
    add(&mut doc, r#"{"type":"solid","shape":"box","dx":"w","dy":30,"dz":10}"#);
    // One hole's size follows a parameter, the other's is fixed.
    add(&mut doc, r#"{"type":"hole","plane":{"point":[0,0,10],"normal":[0,0,1]},"points":[[10,10]],"size":{"metric":"d"},"diameter":5,"end":"through_all"}"#);
    add(&mut doc, r#"{"type":"hole","plane":{"point":[0,0,10],"normal":[0,0,1]},"points":[[25,10]],"size":"M3","diameter":5,"end":"through_all"}"#);
    let id = add(&mut doc, r#"{"type":"chamfer","edges":{"query":{"on":{"hole":"M3"}}},"distance":0.5}"#);
    let chamfered = |o: &Outcome| o.body.as_ref().unwrap().faces.iter().filter(|f| f.tag.feature == id.0).map(|f| f.origin.between.clone()).collect::<std::collections::HashSet<_>>().len();
    let o = doc.rebuild(None);
    assert_eq!((o.failed, chamfered(&o)), (None, 4));
    // The bore keeps its diameter of 5, so the body the chamfer finds is the same to the last bit, and only what the hole is
    // called changes.
    let was = doc.rebuild(Some(2)).body.unwrap();
    doc.set_parameter("d", 4.0).unwrap();
    assert_eq!(body_bits(&was), body_bits(doc.rebuild(Some(2)).body.as_ref().unwrap()));
    let o = doc.rebuild(None);
    assert_eq!((o.failed, chamfered(&o)), (None, 2));
    assert_eq!(body_bits(o.body.as_ref().unwrap()), body_bits(Document::load_text(&doc.save_text()).unwrap().rebuild(None).body.as_ref().unwrap()));
    // A parameter in the query itself.
    doc.edit(id, read_op(&parse(r#"{"type":"chamfer","edges":{"query":{"on":{"hole":{"metric":"want + 1"}}}},"distance":0.5}"#).unwrap(), &[]).unwrap()).unwrap();
    let o = doc.rebuild(None);
    assert_eq!((o.failed, chamfered(&o)), (None, 2));
    doc.set_parameter("want", 2.0).unwrap();
    assert_eq!(chamfered(&doc.rebuild(None)), 2);
    doc.set_parameter("want", 5.0).unwrap();
    let o = doc.rebuild(None);
    assert!(failure(&o).0.contains("size M6, only M4, M3"), "{}", failure(&o).0);
    doc.set_parameter("want", 5.2).unwrap();
    assert!(failure(&doc.rebuild(None)).0.contains("no M6.2"));
    // The longest edges are the width's until it's the depth's.
    doc.edit(id, read_op(&parse(r#"{"type":"chamfer","edges":{"query":{"longest":"all"},"count":[4,4]},"distance":0.5}"#).unwrap(), &[]).unwrap()).unwrap();
    let along = |doc: &mut Document| {
        let o = doc.rebuild(None);
        assert_eq!(o.failed, None);
        let list = edges(doc, r#"{"longest":{"made_by":2}}"#);
        list.len()
    };
    assert!(along(&mut doc) > 0);
    let wide = volume(&doc.rebuild(None));
    doc.set_parameter("w", 28.0).unwrap();
    let narrow = volume(&doc.rebuild(None));
    // Four chamfers of 0.5 along the longest edges, 40 at first and 30 then.
    let bores = 2.0 * PI * 6.25 * 10.0;
    assert!((wide - (40.0 * 300.0 - bores - 4.0 * 0.125 * 40.0)).abs() < 1e-6, "{wide}");
    assert!((narrow - (28.0 * 300.0 - bores - 4.0 * 0.125 * 30.0)).abs() < 1e-6, "{narrow}");
}

#[test]
fn a_step_saved_to_a_file_isnt_taken_back_for_another_answer() {
    let mut doc = Document::new();
    doc.set_parameter("d", 3.0).unwrap();
    add(&mut doc, r#"{"type":"solid","shape":"box","dx":40,"dy":30,"dz":10}"#);
    add(&mut doc, r#"{"type":"hole","plane":{"point":[0,0,10],"normal":[0,0,1]},"points":[[10,10]],"size":{"metric":"d"},"diameter":5,"end":"through_all"}"#);
    add(&mut doc, r#"{"type":"hole","plane":{"point":[0,0,10],"normal":[0,0,1]},"points":[[25,10]],"size":"M3","diameter":5,"end":"through_all"}"#);
    let id = add(&mut doc, r#"{"type":"chamfer","edges":{"query":{"on":{"hole":"M3"}}},"distance":0.5}"#);
    doc.keep_step_keys(true);
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None);
    let bytes = doc.saved_step(id, "b").unwrap();
    let open = |d: f64| {
        let mut again = Document::load_text(&doc.save_text()).unwrap();
        again.set_parameter("d", d).unwrap();
        again.offer_step(SavedStep::new(bytes.clone(), "b").unwrap());
        let o = again.rebuild(None);
        (again.step_sources("b").into_iter().find(|s| s.feature == id).unwrap().from, body_bits(o.body.as_ref().unwrap()))
    };
    let (from, bits) = open(3.0);
    assert_eq!((from, &bits), (StepFrom::Saved, &body_bits(o.body.as_ref().unwrap())));
    let (from, bits) = open(4.0);
    assert_ne!(from, StepFrom::Saved);
    let mut fresh = Document::load_text(&doc.save_text()).unwrap();
    fresh.set_parameter("d", 4.0).unwrap();
    assert_eq!(bits, body_bits(fresh.rebuild(None).body.as_ref().unwrap()));
}

#[test]
fn a_feature_a_query_names_can_be_suppressed_and_not_deleted() {
    let mut doc = plate();
    let id = add(&mut doc, r#"{"type":"fillet","edges":{"query":{"made_by":6}},"radius":1}"#);
    assert_eq!(doc.rebuild(None).failed, None);
    assert!(doc.delete(FeatureId(6)).unwrap_err().to_string().contains("f7"));
    assert!(doc.reorder(id, 2).is_err());
    assert_eq!(doc.dependents(FeatureId(6)), [id]);
    doc.suppress(FeatureId(6), true).unwrap();
    let o = doc.rebuild(None);
    assert!(failure(&o).0.contains("f6 is suppressed"), "{}", failure(&o).0);
    doc.suppress(FeatureId(6), false).unwrap();
    assert_eq!(doc.rebuild(None).failed, None);
    // Holes by their size name no feature, so they can go, and the query finds what's left.
    let ask = add(&mut doc, r#"{"type":"chamfer","edges":{"query":{"both":[{"on":{"any":[{"hole":"M3"},{"hole":"M4"}]}},{"on":{"face":"f2:start"}}]}},"distance":0.3}"#);
    assert_eq!(doc.rebuild(None).failed, None);
    let made = |doc: &mut Document| faces(doc, &format!(r#"{{"made_by":{}}}"#, ask.0)).len();
    assert_eq!(made(&mut doc), 5);
    doc.suppress(FeatureId(4), true).unwrap();
    assert_eq!(made(&mut doc), 4);
    doc.delete(FeatureId(4)).unwrap();
    assert_eq!(doc.rebuild(None).failed, None);
    assert_eq!(made(&mut doc), 4);
}

#[test]
fn copies_are_of_what_was_copied_and_of_the_pattern() {
    let mut doc = Document::new();
    add(&mut doc, r#"{"type":"solid","shape":"box","dx":100,"dy":30,"dz":10}"#);
    add(&mut doc, r#"{"type":"hole","plane":{"point":[0,0,10],"normal":[0,0,1]},"points":[[10,15]],"size":"M3","style":"countersink","end":"through_all"}"#);
    add(&mut doc, r#"{"type":"pattern","of":[2],"direction":[1,0,0],"count":4,"spacing":20}"#);
    assert_eq!(doc.rebuild(None).failed, None);
    assert_eq!(faces(&mut doc, r#"{"hole":"M3"}"#).len(), 4);
    assert_eq!(faces(&mut doc, r#"{"made_by":2}"#).len(), 8);
    assert_eq!(faces(&mut doc, r#"{"made_by":3}"#).len(), 6);
    assert_eq!(faces(&mut doc, r#"{"both":[{"made_by":2},{"not":{"made_by":3}}]}"#).len(), 2);
    assert_eq!(edges(&mut doc, r#"{"both":[{"on":{"hole":"M3"}},{"on":{"facing":[0,0,-1]}}]}"#).len(), 4);
    // More copies, and a chamfer that asks finds them.
    add(&mut doc, r#"{"type":"chamfer","edges":{"query":{"both":[{"on":{"hole":"M3"}},{"on":{"facing":[0,0,-1]}}]}},"distance":0.3}"#);
    doc.edit(FeatureId(3), read_op(&parse(r#"{"type":"pattern","of":[2],"direction":[1,0,0],"count":5,"spacing":20}"#).unwrap(), &[]).unwrap()).unwrap();
    assert_eq!(doc.rebuild(None).failed, None);
    assert_eq!(faces(&mut doc, r#"{"made_by":4}"#).len(), 5);
}

/// Two blocks beside each other, the second taller, with the same hole through each, and a flat sheet above them.
fn several() -> Document {
    let mut doc = Document::new();
    add(&mut doc, r#"{"type":"solid","shape":"box","dx":20,"dy":20,"dz":10,"mode":"new_body"}"#);
    add(&mut doc, r#"{"type":"solid","shape":"box","dx":20,"dy":20,"dz":15,"at":{"origin":[50,0,0],"z":[0,0,1],"x":[1,0,0]},"mode":"new_body"}"#);
    add(&mut doc, r#"{"type":"sketch","plane":{"origin":[0,0,40],"z":[0,0,1],"x":[1,0,0]},"regions":[{"outer":{"type":"rect","x":0,"y":0,"w":30,"h":30}}]}"#);
    add(&mut doc, r#"{"type":"fill","sketch":3}"#);
    doc
}

#[test]
fn a_query_looks_on_the_bodies_its_feature_takes_from() {
    let mut doc = several();
    // With no feature to look for, over everything there is.
    assert_eq!(edges(&mut doc, r#"{"most":[0,0,1],"of":"all"}"#).iter().map(|m| m.body.text()).collect::<Vec<_>>(), ["f4"; 4]);
    let made = |doc: &Document, op: &str, bodies: &[&str]| {
        let mut doc = doc.clone();
        let id = add(&mut doc, op);
        doc.set_scope(id, bodies.iter().map(|b| BodyId::parse(b).unwrap()).collect()).unwrap();
        let o = doc.rebuild(None);
        assert_eq!(o.failed, None, "{:?}", failure(&o).0);
        let changed: Vec<String> = o.bodies.iter().filter(|b| b.body.faces.iter().any(|f| f.tag.feature == id.0 || f.origin.copies.iter().any(|c| c.feature == id.0))).map(|b| b.id.text()).collect();
        // Trying the query out where the feature stands finds as many as the feature took.
        let v = parse(op).unwrap();
        let count = match v.get("edges") {
            Some(q) => match read_edge_select(q).unwrap() {
                EdgeSelect::Query(ask) => doc.find_edges(&ask, Some(id)).unwrap().len(),
                _ => unreachable!(),
            },
            None => doc.find_faces(&read_face_ask(v.get("faces").or(v.get("open")).unwrap()).unwrap(), Some(id)).unwrap().len(),
        };
        (changed, count)
    };
    // A fillet takes from solids before sheets, so the topmost edges are the taller block's.
    let top = r#"{"type":"fillet","edges":{"query":{"most":[0,0,1],"of":"all"}},"radius":1}"#;
    assert_eq!(made(&doc, top, &[]), (vec!["f2".to_string()], 4));
    assert_eq!(made(&doc, top, &["f1"]), (vec!["f1".to_string()], 4));
    let open = r#"{"type":"shell","open":{"faces":{"most":[0,0,1],"of":"all"}},"thickness":1}"#;
    assert_eq!(made(&doc, open, &[]), (vec!["f2".to_string()], 1));
    assert_eq!(made(&doc, open, &["f1"]), (vec!["f1".to_string()], 1));
    // Copying takes from sheets as well.
    let copy = r#"{"type":"copy_faces","faces":{"faces":{"most":[0,0,1],"of":"all"}}}"#;
    assert_eq!(made(&doc, copy, &[]).1, 1);
    let lengthen = r#"{"type":"extend","edges":{"query":{"longest":"all"}},"distance":3}"#;
    assert_eq!(made(&doc, lengthen, &[]).1, 4);
    // A body that isn't one of the feature's says so.
    let id = add(&mut doc, r#"{"type":"fillet","edges":{"query":{"body":"f2"}},"radius":1}"#);
    assert_eq!(doc.rebuild(None).failed, None);
    doc.set_scope(id, vec![BodyId::parse("f1").unwrap()]).unwrap();
    let o = doc.rebuild(None);
    assert!(failure(&o).0.contains("body f2 isn't one this feature takes any from"), "{}", failure(&o).0);
}

#[test]
fn each_feature_with_a_list_of_faces_takes_a_query_as_it_takes_the_list() {
    let mut base = Document::new();
    add(&mut base, r#"{"type":"solid","shape":"box","dx":40,"dy":30,"dz":20}"#);
    add(&mut base, r#"{"type":"hole","plane":{"point":[0,0,20],"normal":[0,0,1]},"points":[[20,15]],"diameter":6,"end":"through_all"}"#);
    let up = parse(r#"{"facing":[0,0,1]}"#).unwrap().to_text();
    for (field, list, query, rest) in [
        ("open", r#"["f1:end"]"#, up.as_str(), r#""type":"shell","thickness":2"#),
        ("faces", r#"["f1:side.0"]"#, r#"{"face":"f1:side.0"}"#, r#""type":"draft","neutral":"f1:start","degrees":3"#),
        ("faces", r#"["f2:bore.0"]"#, r#"{"surface":"cylinder"}"#, r#""type":"delete_face""#),
        ("faces", r#"["f2:bore.0"]"#, r#"{"radius":3}"#, r#""type":"delete_face","leave_open":true"#),
        ("faces", r#"["f1:end"]"#, up.as_str(), r#""type":"thicken","thickness":2,"mode":"new_body""#),
        ("faces", r#"["f1:end"]"#, up.as_str(), r#""type":"copy_faces""#),
        ("faces", r#"["f1:end"]"#, up.as_str(), r#""type":"extrude","length":4,"mode":"add""#),
        ("faces", r#"["f1:end"]"#, up.as_str(), r#""type":"extrude","length":4,"mode":"new_body""#),
        ("faces", r#"["f1:side.0","f1:side.1"]"#, r#"{"any":[{"face":"f1:side.0"},{"face":"f1:side.1"}]}"#, r#""type":"convert","thickness":2,"bend_edges":{"between":["f1:side.0","f1:side.1"]}"#),
        ("faces", r#"["f1:side.0","f1:side.1"]"#, r#"{"any":[{"face":"f1:side.0"},{"face":"f1:side.1"}]}"#, r#""type":"convert","thickness":2,"bend_edges":{"query":{"both":[{"parallel":[0,0,1]},{"between":["f1:side.0","f1:side.1"]}]}}"#),
    ] {
        let (mut a, mut b) = (base.clone(), base.clone());
        add(&mut a, &format!(r#"{{{rest},"{field}":{list}}}"#));
        add(&mut b, &format!(r#"{{{rest},"{field}":{{"faces":{query}}}}}"#));
        let (oa, ob) = (a.rebuild(None), b.rebuild(None));
        assert_eq!((oa.failed, ob.failed), (None, None), "{rest}: {:?} {:?}", oa.steps[2].state, ob.steps[2].state);
        assert!((volume(&oa) - volume(&ob)).abs() < 1e-9, "{rest}");
        assert_eq!(oa.body.as_ref().unwrap().faces.len(), ob.body.as_ref().unwrap().faces.len(), "{rest}");
        // Everything but a wall two entries would name apart is named the same.
        if !rest.contains("convert") {
            assert_eq!(body_bits(oa.body.as_ref().unwrap()), body_bits(ob.body.as_ref().unwrap()), "{rest}");
        } else {
            assert!(b.flat_pattern(&ob, None).is_ok());
        }
        // A change upstream reaches a query for a new body too.
        b.edit(FeatureId(1), read_op(&parse(r#"{"type":"solid","shape":"box","dx":44,"dy":30,"dz":20}"#).unwrap(), &[]).unwrap()).unwrap();
        assert_eq!(b.rebuild(None).steps[2].state, StepState::Rebuilt, "{rest}");
    }
}

#[test]
fn a_whole_part_shelled_with_nothing_open_isnt_what_an_empty_answer_means() {
    let mut doc = plate();
    add(&mut doc, r#"{"type":"shell","open":{"faces":{"surface":"sphere"}},"thickness":1}"#);
    assert!(failure(&doc.rebuild(None)).0.contains("finds no face"));
}

#[test]
fn a_bends_own_radius_leaves_the_query_for_faces() {
    let mut doc = Document::new();
    add(&mut doc, r#"{"type":"solid","shape":"box","dx":40,"dy":30,"dz":20}"#);
    let id = add(&mut doc, r#"{"type":"convert","faces":{"faces":{"any":[{"face":"f1:side.0"},{"face":"f1:side.1"}]}},"thickness":2,"bend_edges":{"between":["f1:side.0","f1:side.1"]}}"#);
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps[1].state);
    let name = doc.bend_table(&o, None).unwrap()[0].name.clone();
    doc.edit_bend(&name, Some(Some(3.0.into())), None).unwrap();
    assert!(doc.feature(id).unwrap().op.asked_faces().is_some());
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None);
    assert_eq!(doc.bend_table(&o, None).unwrap()[0].radius, 3.0);
}

#[test]
fn flanges_and_joins_take_queries() {
    let mut doc = Document::new();
    add(&mut doc, r#"{"type":"solid","shape":"box","dx":20,"dy":20,"dz":50,"at":{"origin":[200,0,0],"z":[0,0,1],"x":[1,0,0]},"mode":"new_body"}"#);
    add(&mut doc, r#"{"type":"sketch","regions":[{"outer":{"type":"rect","x":0,"y":0,"w":60,"h":40}}]}"#);
    add(&mut doc, r#"{"type":"sheet_metal","sketch":2,"thickness":2,"bend_radius":2}"#);
    // The taller block isn't sheet metal, so the topmost edges are the plate's.
    let id = add(&mut doc, r#"{"type":"flange","edges":{"query":{"both":[{"most":[0,0,1],"of":"all"},{"parallel":[0,1,0]}]},"count":[2,2]},"length":15}"#);
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps[3].state);
    assert_eq!(doc.bend_table(&o, None).unwrap().len(), 2);
    assert_eq!(doc.feature(id).unwrap().op.references(), []);
}

#[test]
fn queries_place_things_and_make_paths() {
    let mut doc = plate();
    // An axis through the boss, a plane across the longest edge at the front, and a projected rim.
    let mirror = add(&mut doc, r#"{"type":"pattern","of":[4],"axis":{"axis_of":{"query":{"most":[0,0,1],"of":"all"}}},"count":2,"degrees":360}"#);
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps.last().unwrap().state);
    // Half a turn round the boss at 65 puts the hole at 30 at 100, and its middle on the plate's edge.
    assert_eq!(faces(&mut doc, &format!(r#"{{"both":[{{"made_by":{}}},{{"hole":"M4"}}]}}"#, mirror.0)).len(), 1);
    add(&mut doc, r#"{"type":"plane","plane_type":"curve_point","edge":{"query":{"between":["f2:start","f2:side.0"]}},"fraction":0.5}"#);
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps.last().unwrap().state);
    assert!((o.planes[0].frame.origin.x - 50.0).abs() < 1e-9);
}

#[test]
fn inch_sizes_go_by_their_thread_only_if_the_query_says_one() {
    let mut doc = Document::new();
    add(&mut doc, r#"{"type":"solid","shape":"box","dx":100,"dy":30,"dz":10}"#);
    for (x, size) in [(10, "1/4-20 UNC"), (40, "1/4-28 UNF"), (70, "3/8")] {
        add(&mut doc, &format!(r#"{{"type":"hole","plane":{{"point":[0,0,10],"normal":[0,0,1]}},"points":[[{x},15]],"size":"{size}","tapped":true,"end":"through_all"}}"#));
    }
    assert_eq!(doc.rebuild(None).failed, None);
    assert_eq!(faces(&mut doc, r#"{"hole":"1/4"}"#).len(), 2);
    assert_eq!(faces(&mut doc, r#"{"hole":"1/4-28"}"#).len(), 1);
    assert_eq!(faces(&mut doc, r#"{"hole":"1/4-20 UNC"}"#).len(), 1);
    assert_eq!(faces(&mut doc, r#"{"hole":"3/8"}"#).len(), 1);
}

#[test]
fn with_only_a_body_a_query_asks_what_a_body_can_say() {
    let mut doc = plate();
    let body = doc.rebuild(None).body.unwrap();
    let pick = |q: &str| select_edges(&read_edge_select(&parse(&format!(r#"{{"query":{q}}}"#)).unwrap()).unwrap(), &body, &Env::new());
    assert_eq!(pick(r#"{"most":[0,0,1],"of":"all"}"#).unwrap().len(), 2);
    assert!(pick(r#"{"on":{"hole":"M3"}}"#).unwrap_err().to_string().contains("only the body is known"));
    assert!(pick(r#"{"body":"f2"}"#).unwrap_err().to_string().contains("without its name"));
}

#[test]
fn trying_one_out_finds_the_model_as_a_feature_does() {
    let mut doc = plate();
    let ask = |q: &str| Ask::new(read_face_query(&parse(q).unwrap()).unwrap());
    assert_eq!(doc.find_faces(&ask(r#"{"most":[0,0,1],"of":"all"}"#), Some(FeatureId(6))).unwrap()[0].name, "f2:end");
    assert_eq!(doc.find_faces(&ask(r#"{"made_by":6}"#), Some(FeatureId(6))).unwrap(), []);
    assert_eq!(doc.find_faces(&ask(r#""all""#), Some(FeatureId(1))).unwrap(), []);
    assert!(doc.find_faces(&ask(r#""all""#), Some(FeatureId(99))).is_err());
    assert!(doc.find_faces(&Ask::exactly(FaceQuery::All, 3), None).unwrap_err().to_string().contains("15 faces"));
    doc.edit(FeatureId(4), read_op(&parse(r#"{"type":"shell","open":["f2:end"],"thickness":500}"#).unwrap(), &[]).unwrap()).unwrap();
    let why = doc.find_faces(&ask(r#""all""#), Some(FeatureId(6))).unwrap_err().to_string();
    assert!(why.contains("f4 fails before f6 is got to"), "{why}");
}

/// What a query is: a value that says so in the document, whatever it finds.
#[test]
fn made_in_code_as_in_json() {
    let query = FaceQuery::Most { direction: point3(0.0, 0.0, 1.0), of: Box::new(FaceQuery::Facing(point3(0.0, 0.0, 1.0))) };
    let op = Op::Shell { open: Vec::new(), thickness: 2.0.into() }.asking_faces(Ask::exactly(query, 1)).unwrap();
    assert_eq!(op.kind(), "shell");
    assert_eq!(op_value(&op), read_op(&parse(r#"{"type":"shell","open":{"faces":{"most":[0,0,1],"of":{"facing":[0,0,1]}},"count":[1,1]},"thickness":2}"#).unwrap(), &[]).map(|o| op_value(&o)).unwrap());
    assert!(matches!(op_value(&op).get("open"), Some(Value::Obj(_))));
}

#[test]
fn a_mirrors_copies_are_the_mirrors_and_the_holes() {
    let mut doc = Document::new();
    add(&mut doc, r#"{"type":"solid","shape":"box","dx":60,"dy":30,"dz":10,"at":{"origin":[-30,0,0]}}"#);
    add(&mut doc, r#"{"type":"hole","plane":{"point":[0,0,10],"normal":[0,0,1]},"points":[[10,15]],"size":"M3","end":"through_all"}"#);
    add(&mut doc, r#"{"type":"mirror","of":[2],"plane":{"point":[0,0,0],"normal":[1,0,0]}}"#);
    assert_eq!(doc.rebuild(None).failed, None);
    let at = |doc: &mut Document, q: &str| -> Vec<f64> { faces(doc, q).iter().map(|m| m.at.x.signum()).collect() };
    assert_eq!(at(&mut doc, r#"{"made_by":3}"#), [-1.0]);
    assert_eq!(at(&mut doc, r#"{"both":[{"made_by":2},{"not":{"made_by":3}}]}"#), [1.0]);
    assert_eq!(faces(&mut doc, r#"{"hole":"M3"}"#).len(), 2);
}

/// Whatever is changed, and in whatever order, what's built step by step is what building it from nothing gives, and what
/// fails says the same.
#[test]
fn changes_in_any_order_build_what_a_new_document_does() {
    let mut seed = 5u64;
    let mut below = |n: usize| {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 33) as usize % n
    };
    let mut doc = Document::new();
    doc.set_parameter("d", 3.0).unwrap();
    doc.set_parameter("want", 3.0).unwrap();
    doc.set_parameter("w", 60.0).unwrap();
    add(&mut doc, r#"{"type":"solid","shape":"box","dx":"w","dy":40,"dz":10}"#);
    let hole = |x: f64, y: f64, size: &str| format!(r#"{{"type":"hole","plane":{{"point":[0,0,10],"normal":[0,0,1]}},"points":[[{x},{y}]],"size":{size},"diameter":4,"end":"through_all"}}"#);
    add(&mut doc, &hole(10.0, 10.0, r#"{"metric":"d"}"#));
    add(&mut doc, &hole(25.0, 10.0, r#""M3""#));
    add(&mut doc, r#"{"type":"pattern","of":[3],"direction":[0,1,0],"count":2,"spacing":15}"#);
    add(&mut doc, r#"{"type":"chamfer","edges":{"query":{"both":[{"on":{"hole":{"metric":"want"}}},{"on":{"facing":[0,0,1]}}]}},"distance":0.5}"#);
    add(&mut doc, r#"{"type":"fillet","edges":{"query":{"longest":{"parallel":[0,0,1]}},"count":[1,8]},"radius":1}"#);
    add(&mut doc, r#"{"type":"shell","open":{"faces":{"both":[{"facing":[0,0,-1]},{"not":{"made_by":3}}]}},"thickness":1}"#);
    let (mut fine, mut refused) = (0, 0);
    for _ in 0..150 {
        match below(5) {
            0 => doc.set_parameter("d", 3.0 + below(3) as f64).unwrap(),
            1 => doc.set_parameter("want", 3.0 + below(3) as f64).unwrap(),
            2 => doc.set_parameter("w", 38.0 + 11.0 * below(3) as f64).unwrap(),
            3 => {
                let id = FeatureId(2 + below(3) as u32);
                let off = doc.feature(id).unwrap().suppressed;
                let _ = doc.suppress(id, !off);
            }
            // Rolled back and forward again.
            _ => drop(doc.rebuild(Some(2 + below(5)))),
        }
        let a = doc.rebuild(None);
        let b = Document::load_text(&doc.save_text()).unwrap().rebuild(None);
        let said = |o: &Outcome| format!("{:?}", o.steps).replace("Reused", "Rebuilt");
        assert_eq!(said(&a), said(&b));
        assert_eq!(a.bodies.len(), b.bodies.len());
        assert!(a.bodies.iter().zip(&b.bodies).all(|(x, y)| body_bits(&x.body) == body_bits(&y.body)), "the bodies differ");
        *(if a.failed.is_none() { &mut fine } else { &mut refused }) += 1;
    }
    assert!(fine > 20 && refused > 20, "{fine} built and {refused} refused");
}
