//! What a fillet in a document can have beside one radius along whole edges.

use coreshape::{mass_properties, validate};
use coreshape_document::json::parse;
use coreshape_document::*;
use std::f64::consts::PI;

fn read(fillet: &str) -> Result<Document, coreshape::Error> {
    let text = format!(
        r#"{{"format":"coreshape-document","version":1,"parameters":[{{"name":"w","value":"3"}}],"next_id":4,"features":[
        {{"id":1,"name":"Block","type":"solid","shape":"box","dx":40,"dy":30,"dz":20,"mode":"new_body"}},
        {{"id":3,"name":"Fillet","type":"fillet",{fillet}}}]}}"#
    );
    Document::from_json(&parse(&text).unwrap())
}

fn built(doc: &mut Document) -> f64 {
    let out = doc.rebuild(None);
    assert!(out.failed.is_none(), "{:?}", out.steps.last().map(|s| s.state.clone()));
    out.bodies.iter().map(|b| { validate(&b.body).unwrap(); mass_properties(&b.body).volume }).sum()
}

fn near(got: f64, want: f64) {
    assert!((got - want).abs() < 1e-6, "{got} for {want}");
}

#[test]
fn a_width_in_place_of_a_radius() {
    let mut doc = read(r#""edges":{"between":["f1:end","f1:side.0"]},"width":"w""#).unwrap();
    // On a square edge, a round w wide has a radius of w over the root of 2.
    let taken = |w: f64| w * w / 2.0 * (1.0 - PI / 4.0) * 40.0;
    near(built(&mut doc), 24000.0 - taken(3.0));
    let mut again = Document::from_json(&doc.to_json()).unwrap();
    assert_eq!(again.to_json().to_text(), doc.to_json().to_text());
    again.set_parameter("w", "5").unwrap();
    near(built(&mut again), 24000.0 - taken(5.0));
    let why = read(r#""edges":"all","width":3,"radius":2"#).err().unwrap().to_string();
    assert!(why.contains("not both"), "{why}");
    assert!(read(r#""edges":"all""#).err().unwrap().to_string().contains("radius"));
}

#[test]
fn part_of_an_edge() {
    let taken = |r: f64, long: f64| r * r * (1.0 - PI / 4.0) * long;
    let with = |part: &str| read(&format!(r#""edges":{{"between":["f1:end","f1:side.0"]}},"radius":"w","part":{part}"#));
    for (part, long) in [
        (r#"{"from":0.25,"to":0.75}"#, 20.0),
        (r#"{"from":{"from_start":"w"},"to":{"from_end":7}}"#, 30.0),
        (r#"{"from":0,"to":{"from_start":12},"start":[40,0,20]}"#, 12.0),
    ] {
        let mut doc = with(part).unwrap_or_else(|e| panic!("{part}: {e}"));
        near(built(&mut doc), 24000.0 - taken(3.0, long));
        let mut again = Document::from_json(&doc.to_json()).unwrap();
        assert_eq!(again.to_json().to_text(), doc.to_json().to_text());
        near(built(&mut again), 24000.0 - taken(3.0, long));
    }
    // It follows its dimensions, the place along the edge as well as the radius.
    let mut doc = with(r#"{"from":{"from_start":"w"},"to":{"from_end":7}}"#).unwrap();
    doc.set_parameter("w", "5").unwrap();
    near(built(&mut doc), 24000.0 - taken(5.0, 28.0));
    for (fillet, said) in [
        (r#""edges":"all","width":3,"part":{"from":0,"to":0.5}"#, "width"),
        (r#""edges":"all","radius":3,"propagate":false,"part":{"from":0,"to":0.5}"#, "propagate"),
        (r#""edges":"all","radius":3,"part":{"from":0}"#, "to"),
        (r#""edges":"all","radius":3,"part":{"from":0,"to":{"mm":5}}"#, "from_start"),
        (r#""edges":"all","radius":3,"part":{"from":0,"to":1,"at":2}"#, "at"),
    ] {
        let why = read(fillet).err().unwrap().to_string();
        assert!(why.contains(said), "{why}");
    }
}

/// Fitted surfaces, so not to the last digit.
fn close(got: f64, want: f64) {
    assert!((got - want).abs() < 2e-4, "{got} for {want}");
}

#[test]
fn two_radii_and_conics() {
    let edge = r#""edges":{"between":["f1:end","f1:side.0"]}"#;
    let reaches = |doc: &mut Document, y: f64, z: f64| doc.rebuild(None).bodies[0].body.vertices.iter().any(|v| v.y.abs() < 1e-5 && (v.z - z).abs() < 1e-5) && doc.rebuild(None).bodies[0].body.vertices.iter().any(|v| (v.y - y).abs() < 1e-5 && (v.z - 20.0).abs() < 1e-5);
    // The radius is along the cap, whose name comes first, and radius2 down the side, unless it's turned round.
    for (extra, along, down) in [("", 6.0, 3.0), (r#","flip":true"#, 3.0, 6.0), (r#","flipped":{"between":["f1:end","f1:side.0"]}"#, 3.0, 6.0), (r#","flip":true,"flipped":{"between":["f1:end","f1:side.0"]}"#, 6.0, 3.0)] {
        let mut doc = read(&format!(r#"{edge},"radius":6,"radius2":"w"{extra}"#)).unwrap();
        close(built(&mut doc), 24000.0 - 18.0 * (1.0 - PI / 4.0) * 40.0);
        assert!(reaches(&mut doc, along, 20.0 - down), "{extra}");
        let mut again = Document::from_json(&doc.to_json()).unwrap();
        assert_eq!(again.to_json().to_text(), doc.to_json().to_text());
        again.set_parameter("w", "4").unwrap();
        close(built(&mut again), 24000.0 - 24.0 * (1.0 - PI / 4.0) * 40.0);
    }
    // A parabola leaves a third of the triangle between its ends and the corner outside it.
    let mut doc = read(&format!(r#"{edge},"radius":"w","rho":0.5"#)).unwrap();
    close(built(&mut doc), 24000.0 - 4.5 / 3.0 * 40.0);
    assert_eq!(Document::from_json(&doc.to_json()).unwrap().to_json().to_text(), doc.to_json().to_text());
    close(built(&mut read(&format!(r#"{edge},"radius":6,"radius2":3,"rho":0.5"#)).unwrap()), 24000.0 - 9.0 / 3.0 * 40.0);
    for (fillet, said) in [
        (r#""edges":"all","radius":3,"flip":true"#, "radius2"),
        (r#""edges":"all","radius":3,"rho":0.5,"flipped":"all""#, "radius2"),
        (r#""edges":"all","width":3,"rho":0.5"#, "width"),
        (r#""edges":"all","radius":3,"radius2":2,"part":{"from":0,"to":0.5}"#, "part"),
    ] {
        let why = read(fillet).err().unwrap().to_string();
        assert!(why.contains(said), "{why}");
    }
}

#[test]
fn as_curved_as_its_faces() {
    let edge = r#""edges":{"between":["f1:end","f1:side.0"]}"#;
    // What a quintic with its points on the two legs leaves of the corner, per unit of both radii: by adding up.
    let left = |m: f64| {
        let far = (1.0 + 2.0 * m) / 3.0;
        let legs = [1.0, 1.0 - 0.55 * far, 1.0 - far, 0.0, 0.0, 0.0];
        let times = [1.0, 5.0, 10.0, 10.0, 5.0, 1.0];
        let at = |t: f64, back: bool| (0..6).map(|i| times[i] * t.powi(i as i32) * (1.0 - t).powi(5 - i as i32) * legs[if back { 5 - i } else { i }]).sum::<f64>();
        let n = 50_000;
        (0..n).map(|k| { let (t, u) = (k as f64 / n as f64, (k + 1) as f64 / n as f64); (at(t, false) * at(u, true) - at(u, false) * at(t, true)) / 2.0 }).sum::<f64>()
    };
    let mut doc = read(&format!(r#"{edge},"radius":"w","curvature":0.5"#)).unwrap();
    close(built(&mut doc), 24000.0 - left(0.5) * 9.0 * 40.0);
    let mut again = Document::from_json(&doc.to_json()).unwrap();
    assert_eq!(again.to_json().to_text(), doc.to_json().to_text());
    again.set_parameter("w", "4").unwrap();
    close(built(&mut again), 24000.0 - left(0.5) * 16.0 * 40.0);
    // A parameter for the magnitude, and two radii.
    close(built(&mut read(&format!(r#"{edge},"radius":6,"radius2":3,"flip":true,"curvature":"w / 4""#)).unwrap()), 24000.0 - left(0.75) * 18.0 * 40.0);
    for (fillet, said) in [
        (r#""edges":"all","radius":3,"rho":0.5,"curvature":0.5"#, "not both"),
        (r#""edges":"all","width":3,"curvature":0.5"#, "width"),
        (r#""edges":"all","radius":3,"overflow":"keep","curvature":0.5"#, "together"),
        (r#""edges":"all","radius":3,"curvature":0.5,"flip":true"#, "radius2"),
    ] {
        let why = read(fillet).err().unwrap().to_string();
        assert!(why.contains(said), "{why}");
    }
    let why = format!("{:?}", read(&format!(r#"{edge},"radius":3,"curvature":1"#)).unwrap().rebuild(None).steps[1].state);
    assert!(why.contains("magnitude"), "{why}");
}

#[test]
fn smooth_corners() {
    // Every edge of a block, whose corners a ball would fill. What a smooth one takes is a little more or less than that.
    let plain = built(&mut read(r#""edges":"all","radius":3"#).unwrap());
    for extra in ["", r#","rho":0.5"#, r#","radius2":2"#, r#","curvature":0.5"#] {
        let mut doc = read(&format!(r#""edges":"all","radius":3{extra},"smooth_corners":true"#)).unwrap();
        let smooth = built(&mut doc);
        assert!((smooth - plain).abs() < if extra.is_empty() { 8.0 * 0.3 * 27.0 } else { 400.0 }, "{extra}: {smooth} beside {plain}");
        assert_eq!(Document::from_json(&doc.to_json()).unwrap().to_json().to_text(), doc.to_json().to_text());
    }
    // Said to be off, it's as if it hadn't been said.
    assert_eq!(built(&mut read(r#""edges":"all","radius":3,"smooth_corners":false"#).unwrap()), plain);
    for (fillet, said) in [
        (r#""edges":"all","width":3,"smooth_corners":true"#, "width"),
        (r#""edges":"all","radius":3,"smooth_corners":"yes""#, "true or false"),
        (r#""edges":"all","radius":3,"rho":0.5,"curvature":0.5,"smooth_corners":true"#, "not both"),
    ] {
        let why = read(fillet).err().unwrap().to_string();
        assert!(why.contains(said), "{why}");
    }
}

#[test]
fn a_full_round() {
    let text = |round: &str| {
        format!(
            r#"{{"format":"coreshape-document","version":1,"parameters":[{{"name":"w","value":"10"}}],"next_id":4,"features":[
            {{"id":1,"name":"Rib","type":"solid","shape":"box","dx":40,"dy":"w","dz":20,"mode":"new_body"}},
            {{"id":3,"name":"Round","type":"full_round",{round}}}]}}"#
        )
    };
    let read = |round: &str| Document::from_json(&parse(&text(round)).unwrap());
    let mut doc = read(r#""side1":["f1:side.0"],"middle":["f1:end"],"side2":["f1:side.2"]"#).unwrap();
    let want = |w: f64| 40.0 * w * 20.0 - 2.0 * (w / 2.0) * (w / 2.0) * (1.0 - PI / 4.0) * 40.0;
    near(built(&mut doc), want(10.0));
    let mut again = Document::from_json(&doc.to_json()).unwrap();
    assert_eq!(again.to_json().to_text(), doc.to_json().to_text());
    // The radius follows the rib's width.
    again.set_parameter("w", "6").unwrap();
    near(built(&mut again), want(6.0));
    assert!(read(r#""side1":["f1:side.0"],"middle":["f1:end"]"#).err().unwrap().to_string().contains("side2"));
    let out = read(r#""side1":[],"middle":["f1:end"],"side2":["f1:side.2"]"#).unwrap().rebuild(None);
    assert!(format!("{:?}", out.steps.last().unwrap().state).contains("side1"));
}

#[test]
fn an_edge_it_runs_into() {
    let with = |more: &str| {
        let text = format!(
            r#"{{"format":"coreshape-document","version":1,"parameters":[{{"name":"r","value":"6"}}],"next_id":4,"features":[
            {{"id":1,"name":"Plate","type":"solid","shape":"box","dx":40,"dy":30,"dz":4,"mode":"new_body"}},
            {{"id":3,"name":"Fillet","type":"fillet","edges":{{"between":["f1:end","f1:side.0"]}},"radius":"r"{more}}}]}}"#
        );
        Document::from_json(&parse(&text).unwrap())
    };
    let volume = |more: &str| built(&mut with(more).unwrap());
    let (plain, kept, moved) = (volume(""), volume(r#","overflow":"keep""#), volume(r#","overflow":"move""#));
    assert_eq!(plain, kept);
    // The section it takes: of a corner square 6 wide, what's outside the quarter circle, less what's under the plate.
    let under = |u: f64| (u * (36.0 - u * u).sqrt() + 36.0 * (u / 6.0).asin()) / 2.0;
    near(moved, 4800.0 - 40.0 * (24.0 - (under(6.0) - under(2.0))));
    let mut doc = with(r#","overflow":"move""#).unwrap();
    let text = doc.to_json().to_text();
    assert!(text.contains(r#""overflow""#));
    assert_eq!(Document::from_json(&parse(&text).unwrap()).unwrap().to_json().to_text(), text);
    // It follows its radius, down to where nothing's in the way.
    doc.set_parameter("r", "3").unwrap();
    near(built(&mut doc), 4800.0 - 40.0 * 9.0 * (1.0 - PI / 4.0));
    assert!(with(r#","overflow":"both""#).err().unwrap().to_string().contains("keep"));
    assert!(with(r#","overflow":"keep","rho":0.5"#).err().unwrap().to_string().contains("together"));
}

/// The volume, or why the last step failed.
fn built_or(doc: &mut Document) -> std::result::Result<f64, String> {
    let out = doc.rebuild(None);
    match (&out.failed, out.steps.last()) {
        (None, _) => Ok(out.bodies.iter().map(|b| mass_properties(&b.body).volume).sum()),
        (_, last) => Err(format!("{:?}", last.map(|s| &s.state))),
    }
}

#[test]
fn an_edge_a_chamfer_runs_into() {
    let with = |more: &str| {
        let text = format!(
            r#"{{"format":"coreshape-document","version":1,"parameters":[{{"name":"d","value":"6"}}],"next_id":4,"features":[
            {{"id":1,"name":"Plate","type":"solid","shape":"box","dx":40,"dy":30,"dz":4,"mode":"new_body"}},
            {{"id":3,"name":"Chamfer","type":"chamfer","edges":{{"between":["f1:end","f1:side.0"]}},"distance":"d"{more}}}]}}"#
        );
        Document::from_json(&parse(&text).unwrap())
    };
    let volume = |more: &str| built(&mut with(more).unwrap());
    near(volume(r#","overflow":"keep""#), 4800.0 - 40.0 * 6.0 * 4.0 / 2.0);
    // At 45 degrees, a triangle of 6 less the one of 2 that's under the plate. That's what it does without being told.
    let moved = volume(r#","overflow":"move""#);
    near(moved, 4800.0 - 40.0 * (36.0 - 4.0) / 2.0);
    assert_eq!(volume(""), moved);
    let mut doc = with(r#","overflow":"move""#).unwrap();
    let text = doc.to_json().to_text();
    assert!(text.contains(r#""overflow""#));
    assert_eq!(Document::from_json(&parse(&text).unwrap()).unwrap().to_json().to_text(), text);
    doc.set_parameter("d", "3").unwrap();
    near(built(&mut doc), 4800.0 - 40.0 * 9.0 / 2.0);
    assert!(with(r#","overflow":"both""#).err().unwrap().to_string().contains("keep"));
    assert!(with(r#","overflow":"keep","distance2":3"#).err().unwrap().to_string().contains("together"));
    // With two distances too: one down the side, which is 4 high, and the other along the end, whichever way round.
    for (more, down, back) in [(r#","distance2":9"#, 9.0, 6.0), (r#","distance2":9,"flip":true"#, 6.0, 9.0)] {
        assert!(built_or(&mut with(more).unwrap()).unwrap_err().contains("both are kept"));
        let more = format!(r#"{more},"overflow":"move""#);
        near(volume(&more), 4800.0 - 40.0 * 4.0 * back * (2.0 - 4.0 / down) / 2.0);
        let text = with(&more).unwrap().to_json().to_text();
        assert!(text.contains(r#""overflow""#) && Document::from_json(&parse(&text).unwrap()).unwrap().to_json().to_text() == text);
    }
}

/// Asked for every edge, a blend leaves out the ones where two faces are tangent all along, and makes just what it does with
/// the others picked by hand. A smooth edge that's picked alone is still refused, and so is a part that has no others.
#[test]
fn every_edge_leaves_out_the_smooth_ones() {
    let with = |last: &str| {
        let text = format!(
            r#"{{"format":"coreshape-document","version":1,"next_id":9,"features":[
            {{"id":1,"name":"A","type":"sketch","plane":{{"origin":[0,0,0],"z":[0,0,1],"x":[1,0,0]}},"regions":[{{"outer":{{"type":"circle","r":20}}}}]}},
            {{"id":2,"name":"B","type":"sketch","plane":{{"origin":[0,0,50],"z":[0,0,1],"x":[1,0,0]}},"regions":[{{"outer":{{"type":"ellipse","rx":30,"ry":15}}}}]}},
            {{"id":3,"name":"Loft","type":"loft","sections":[1,2],"mode":"new_body"}},
            {{"id":4,"name":"Last",{last}}}]}}"#
        );
        Document::from_json(&parse(&text).unwrap()).unwrap()
    };
    let refused = |mut doc: Document| {
        let out = doc.rebuild(None);
        assert!(out.failed.is_some());
        format!("{:?}", out.steps.last().unwrap().state)
    };
    let rims = r#"{"any":[{"between":["f3:start","f3:side.0"]},{"between":["f3:end","f3:side.0"]}]}"#;
    for blend in [r#""type":"fillet","radius":2"#, r#""type":"chamfer","distance":1"#] {
        let by_hand = built(&mut with(&format!(r#"{blend},"edges":{rims}"#)));
        for every in [r#""all""#, r#"{"query":"all"}"#] {
            assert_eq!(built(&mut with(&format!(r#"{blend},"edges":{every}"#))), by_hand, "{blend} {every}");
        }
        let why = refused(with(&format!(r#"{blend},"edges":{{"near":[25,0,25],"tolerance":1}}"#)));
        assert!(why.contains("smooth"), "{why}");
    }
    let ball = r#"{"format":"coreshape-document","version":1,"next_id":4,"features":[
        {"id":1,"name":"Ball","type":"solid","shape":"sphere","radius":10,"mode":"new_body"},
        {"id":2,"name":"Fillet","type":"fillet","edges":"all","radius":1}]}"#;
    let why = refused(Document::from_json(&parse(ball).unwrap()).unwrap());
    assert!(why.contains("every edge here is smooth"), "{why}");
}
