//! A fillet or chamfer that's refused says which of the edges it was asked for is at fault: by a point on it, and by the
//! faces it's between.

use coreshape_document::*;

fn op(text: &str) -> Op {
    read_op(&json::parse(text).unwrap(), &[]).unwrap_or_else(|e| panic!("{text}: {e}"))
}

/// Why the last of these features fails.
fn why(ops: &[&str]) -> String {
    let mut doc = Document::new();
    for text in ops {
        doc.add(op(text)).unwrap();
    }
    let out = doc.rebuild(None);
    match &out.steps.last().unwrap().state {
        StepState::Failed(why) => why.clone(),
        other => panic!("{other:?}"),
    }
}

/// The place a message names.
fn place(why: &str) -> [f64; 3] {
    let at = why.rfind(" at (").unwrap_or_else(|| panic!("no place: {why}"));
    let inside = &why[at + 5..at + why[at..].find(')').unwrap()];
    let list: Vec<f64> = inside.split(", ").map(|x| x.parse().unwrap()).collect();
    [list[0], list[1], list[2]]
}

const PLATE: &str = r#"{"type":"solid","shape":"box","dx":90,"dy":30,"dz":10}"#;

/// Three round pockets 6 deep, cut into a plate, the middle one narrower than the others.
const POCKETS: &str = r#"{"type":"sketch","plane":{"origin":[0,0,4],"z":[0,0,1],"x":[1,0,0]},"regions":[
    {"outer":{"type":"circle","cx":15,"cy":15,"r":10}},
    {"outer":{"type":"circle","cx":45,"cy":15,"r":2.5}},
    {"outer":{"type":"circle","cx":75,"cy":15,"r":10}}]}"#;
const CUT: &str = r#"{"type":"extrude","sketch":2,"start":0,"length":6,"mode":"remove"}"#;

#[test]
fn of_three_pockets_it_says_which() {
    let why = why(&[PLATE, POCKETS, CUT, r#"{"type":"chamfer","edges":{"on_face":"f3:start"},"distance":3}"#]);
    assert!(why.contains("the blend crosses the axis of this circular edge, at ("), "{why}");
    assert!(why.ends_with("on the edge between f3:region.1.side.0 and f3:start"), "{why}");
    let [x, y, z] = place(&why);
    assert!(((x - 45.0).hypot(y - 15.0) - 2.5).abs() < 1e-3 && z == 4.0, "{why}");
}

#[test]
fn where_a_fillet_would_fold_over_is_where_it_says() {
    // A branch leaning 40 degrees over along a barrel. In the sharp angle between them the fillet's own surface would fold
    // over, and that's where it says it is: by the end of the saddle furthest that way.
    let (lean, saddle) = (40f64.to_radians(), r#"{"between":["f1:side.0","f2:side.0"]}"#);
    let barrel = r#"{"type":"solid","shape":"cylinder","radius":20,"height":300,"at":{"origin":[-150,0,0],"z":[1,0,0],"x":[0,1,0]}}"#;
    let branch = format!(r#"{{"type":"solid","shape":"cylinder","radius":14,"height":200,"at":{{"origin":[0,0,0],"z":[{},0,{}],"x":[0,1,0]}},"mode":"add"}}"#, lean.sin(), lean.cos());
    let tip = 20.0 * lean.tan() + 14.0 / lean.cos();
    let why = why(&[barrel, &branch, &format!(r#"{{"type":"fillet","edges":{saddle},"radius":14}}"#)]);
    assert!(why.contains("a fillet of radius 14 doesn't fit on this edge at ("), "{why}");
    assert!(why.ends_with("on the edge between f1:side.0 and f2:side.0"), "{why}");
    let [x, y, z] = place(&why);
    assert!((x - tip).abs() < 1.0 && (y.hypot(z) - 20.0).abs() < 1e-3, "{why}");
}

#[test]
fn an_edge_with_no_room_between_its_corners_is_named() {
    let block = r#"{"type":"solid","shape":"box","dx":40,"dy":20,"dz":10}"#;
    let why = why(&[block, r#"{"type":"fillet","edges":"all","radius":6}"#]);
    assert!(why.contains("a fillet of radius 6 doesn't fit on this edge: its corners leave no room for it, at ("), "{why}");
    // One of the block's uprights, which are the ones too short.
    let [x, y, z] = place(&why);
    assert!((x == 0.0 || x == 40.0) && (y == 0.0 || y == 20.0) && z == 5.0, "{why}");
    assert!(why.contains(", on the edge between f1:side."), "{why}");
}
