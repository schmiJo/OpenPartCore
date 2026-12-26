//! Holes keep their numbers, and so their faces their names, when others come or go, and copies act on the parts that what
//! they copy acts on.

use coreshape::*;
use coreshape_document::*;

fn op(text: &str) -> Op {
    read_op(&json::parse(text).unwrap(), &[]).unwrap_or_else(|e| panic!("{text}: {e}"))
}

/// Where each hole is along x, by its number, from the names of its bore's faces and from its callout.
fn holes(doc: &mut Document, id: FeatureId) -> Vec<(u32, f64)> {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    let mut out: Vec<(u32, f64)> = o.holes.iter().filter(|h| h.feature == id).map(|h| (h.number, h.start.x.round())).collect();
    out.sort_by_key(|h| h.0);
    let body = o.body.unwrap();
    for (n, x) in &out {
        let face = body.faces.iter().find(|f| f.tag.feature == id.0 && FeatureId(id.0).hole_face(*n, HoleFace::Bore).slot == f.tag.slot).unwrap_or_else(|| panic!("no bore.{n}"));
        assert!((face.surface.frame().origin.x - x).abs() < 1e-9, "bore.{n} isn't at {x}");
    }
    out
}

/// A plate with a sketch on it that has points 1, 2 and 3 at x = 10, 30 and 50, and 4 at 40.
fn plate() -> Document {
    let mut doc = Document::new();
    doc.add(op(r#"{"type":"solid","shape":"box","dx":60,"dy":20,"dz":5}"#)).unwrap();
    doc.add(op(r#"{"type":"constrained_sketch","plane":{"on_face":"f1:end"},"sketch":{"format":"coreshape-sketch","version":1,"next_entity":5,"next_constraint":1,"entities":[
        {"id":1,"type":"point","at":[10,10]},{"id":2,"type":"point","at":[30,10]},{"id":3,"type":"point","at":[50,10]},{"id":4,"type":"point","at":[40,10]}],"constraints":[]}}"#))
        .unwrap();
    doc
}

fn at_sketch(points: &str) -> Op {
    op(&format!(r#"{{"type":"hole","sketch":2,{points}"diameter":4,"end":"through_all"}}"#))
}

#[test]
fn a_sketchs_holes_keep_their_numbers() {
    let mut doc = plate();
    let h = doc.add(at_sketch(r#""points":["1","2","3"],"#)).unwrap();
    let first = doc.to_json().to_text();
    assert_eq!(holes(&mut doc, h), [(0, 10.0), (1, 30.0), (2, 50.0)]);
    assert!(!first.contains("numbers"));
    // One goes, and the others are what they were.
    doc.edit(h, at_sketch(r#""points":["1","3"],"#)).unwrap();
    assert_eq!(holes(&mut doc, h), [(0, 10.0), (2, 50.0)]);
    // A new one gets a number of its own, also after the file has been saved and read, and one that comes back its old one.
    let mut doc = Document::from_json(&json::parse(&doc.to_json().to_text()).unwrap()).unwrap();
    doc.edit(h, at_sketch(r#""points":["4","3","1"],"#)).unwrap();
    assert_eq!(holes(&mut doc, h), [(0, 10.0), (2, 50.0), (3, 40.0)]);
    doc.edit(h, at_sketch(r#""points":["1","2","3"],"#)).unwrap();
    assert_eq!(holes(&mut doc, h), [(0, 10.0), (1, 30.0), (2, 50.0)]);
    // From some of the points to all of them: one that never had a number has its id, unless another has that.
    doc.edit(h, at_sketch("")).unwrap();
    assert_eq!(holes(&mut doc, h), [(0, 10.0), (1, 30.0), (2, 50.0), (3, 40.0)]);
    // Taking an edit back brings back what there was.
    let was = doc.feature(h).unwrap().op.clone();
    doc.edit(h, at_sketch(r#""points":["2"],"#)).unwrap();
    assert_eq!(holes(&mut doc, h), [(1, 30.0)]);
    doc.edit(h, was).unwrap();
    assert_eq!(holes(&mut doc, h).len(), 4);
}

#[test]
fn holes_at_every_point_keep_their_ids_when_some_are_left_out() {
    let mut doc = plate();
    let h = doc.add(at_sketch("")).unwrap();
    assert_eq!(holes(&mut doc, h), [(1, 10.0), (2, 30.0), (3, 50.0), (4, 40.0)]);
    doc.edit(h, at_sketch(r#""points":["3","4"],"#)).unwrap();
    assert_eq!(holes(&mut doc, h), [(3, 50.0), (4, 40.0)]);
    doc.edit(h, at_sketch("")).unwrap();
    assert_eq!(holes(&mut doc, h), [(1, 10.0), (2, 30.0), (3, 50.0), (4, 40.0)]);
}

#[test]
fn holes_at_places_keep_their_numbers() {
    let mut doc = plate();
    let at = |points: &str| op(&format!(r#"{{"type":"hole","plane":"f1:end","points":{points},"diameter":4,"end":"through_all"}}"#));
    let h = doc.add(at("[[10,10],[30,10],[50,10]]")).unwrap();
    assert_eq!(holes(&mut doc, h), [(0, 10.0), (1, 30.0), (2, 50.0)]);
    doc.edit(h, at("[[10,10],[50,10]]")).unwrap();
    assert_eq!(holes(&mut doc, h), [(0, 10.0), (2, 50.0)]);
    // As many as there were: the one that's elsewhere has been moved.
    doc.edit(h, at("[[10,10],[45,10]]")).unwrap();
    assert_eq!(holes(&mut doc, h), [(0, 10.0), (2, 45.0)]);
    let mut doc = Document::from_json(&json::parse(&doc.to_json().to_text()).unwrap()).unwrap();
    doc.edit(h, at("[[10,10],[45,10],[20,10],[30,10]]")).unwrap();
    assert_eq!(holes(&mut doc, h), [(0, 10.0), (1, 30.0), (2, 45.0), (3, 20.0)]);
    // Numbers given are taken, and refused where they can't be right.
    let given = r#"{"type":"hole","plane":"f1:end","points":[[10,10],[50,10]],"numbers":[7,5],"diameter":4,"end":"through_all"}"#;
    doc.edit(h, op(given)).unwrap();
    assert_eq!(holes(&mut doc, h), [(5, 50.0), (7, 10.0)]);
    assert!(read_op(&json::parse(&given.replace("[7,5]", "[7,7]")).unwrap(), &[]).is_err());
}

fn volumes(doc: &mut Document) -> Vec<f64> {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    let mut out: Vec<f64> = o.bodies.iter().map(|b| mass_properties(&b.body).volume).collect();
    out.sort_by(f64::total_cmp);
    out
}

fn same(a: &[f64], b: &[f64]) {
    assert!(a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6), "{a:?}, not {b:?}");
}

#[test]
fn copies_act_on_what_their_original_acts_on() {
    // Two plates on each other, and a peg that goes through both and is added to the upper one alone.
    let peg = std::f64::consts::PI * 9.0;
    let two = || {
        let mut doc = Document::new();
        doc.add(op(r#"{"type":"solid","shape":"box","dx":60,"dy":40,"dz":10}"#)).unwrap();
        doc.add(op(r#"{"type":"solid","shape":"box","dx":60,"dy":40,"dz":4,"at":{"origin":[0,0,10]},"mode":"new_body"}"#)).unwrap();
        doc.add(op(r#"{"type":"sketch","plane":{"origin":[0,0,7]},"regions":[{"outer":{"type":"circle","cx":10,"cy":10,"r":3}}]}"#)).unwrap();
        let add = doc.add(op(r#"{"type":"extrude","sketch":3,"length":5,"mode":"add"}"#)).unwrap();
        doc.set_scope(add, vec![BodyId { feature: FeatureId(2), index: 0 }]).unwrap();
        doc
    };
    let mirror = r#"{"type":"mirror","of":[4],"plane":{"point":[30,0,0],"normal":[1,0,0]}}"#;
    let mut doc = two();
    let m = doc.add(op(mirror)).unwrap();
    same(&volumes(&mut doc), &[9600.0 + 2.0 * 3.0 * peg, 24000.0]);
    // Named, it's what the mirror says that counts: the lower plate has a peg of its own inside, which adds nothing.
    doc.set_scope(m, vec![BodyId { feature: FeatureId(1), index: 0 }]).unwrap();
    same(&volumes(&mut doc), &[9600.0 + 3.0 * peg, 24000.0 + 2.0 * peg]);
    // A pattern of it, and a pattern of that.
    let mut doc = two();
    doc.add(op(r#"{"type":"pattern","of":[4],"direction":[1,0,0],"count":3,"spacing":10}"#)).unwrap();
    same(&volumes(&mut doc), &[9600.0 + 3.0 * 3.0 * peg, 24000.0]);
    doc.add(op(r#"{"type":"pattern","of":[4,5],"direction":[0,1,0],"count":2,"spacing":15}"#)).unwrap();
    same(&volumes(&mut doc), &[9600.0 + 6.0 * 3.0 * peg, 24000.0]);
}

/// The feature as the document's text has it, with null for the two fields it doesn't have, as an app sends it to take an edit back.
fn as_it_was(doc: &Document, id: FeatureId) -> String {
    let all = doc.to_json();
    let f = all.get("features").and_then(json::Value::as_array).unwrap().iter().find(|f| f.get("id").and_then(json::Value::as_f64) == Some(id.0 as f64)).unwrap();
    let json::Value::Obj(items) = f else { panic!() };
    let mut items: Vec<_> = items.iter().filter(|(k, _)| !["id", "name", "suppressed"].contains(&k.as_str())).cloned().collect();
    for key in ["numbers", "gone"] {
        if !items.iter().any(|(k, _)| k == key) {
            items.push((key.into(), json::Value::Null));
        }
    }
    json::Value::Obj(items).to_text()
}

#[test]
fn an_edit_can_be_taken_back_to_the_byte_both_ways() {
    let sketch = |points: &str| at_sketch(&format!(r#""points":{points},"#));
    let places = |points: &str| op(&format!(r#"{{"type":"hole","plane":"f1:end","points":{points},"diameter":4,"end":"through_all"}}"#));
    let edits: [(Vec<Op>, &str); 3] = [
        (vec![sketch(r#"["1","2","3"]"#), sketch(r#"["1","3"]"#), sketch(r#"["3","4","1"]"#), at_sketch("")], "a list"),
        (vec![sketch(r#"["1","3"]"#), sketch(r#"["1","2","3"]"#), sketch(r#"["2"]"#)], "one that was saved with a hole gone"),
        (vec![places("[[10,10],[30,10],[50,10]]"), places("[[10,10],[50,10]]"), places("[[10,10],[45,10]]"), places("[[20,10],[45,10],[30,10]]")], "places"),
    ];
    for (ops, what) in edits {
        let mut doc = plate();
        let h = doc.add(ops[0].clone()).unwrap();
        let mut texts = vec![(doc.to_json().to_text(), as_it_was(&doc, h))];
        for o in &ops[1..] {
            doc.edit(h, o.clone()).unwrap();
            texts.push((doc.to_json().to_text(), as_it_was(&doc, h)));
        }
        for k in (0..ops.len()).rev().chain(0..ops.len()) {
            doc.edit(h, op(&texts[k].1)).unwrap();
            assert_eq!(doc.to_json().to_text(), texts[k].0, "{what}, step {k}");
            assert_eq!(doc.rebuild(None).failed, None);
        }
        // Deleted and put back, it's as it was.
        let mut again = Document::from_json(&json::parse(&texts[1].0).unwrap()).unwrap();
        let before = holes(&mut again, h);
        again.edit(h, op(&texts[2].1)).unwrap();
        again.edit(h, op(&texts[1].1)).unwrap();
        assert_eq!(holes(&mut again, h), before);
        let mut fresh = plate();
        let h = fresh.add(op(&texts[1].1)).unwrap();
        assert_eq!(holes(&mut fresh, h), before);
        assert_eq!(fresh.to_json().to_text(), texts[1].0, "{what}");
    }
    // Numbers that only say what the places do aren't kept, and ones that don't fit are refused.
    let mut doc = plate();
    let h = doc.add(places("[[10,10],[30,10]]")).unwrap();
    let plain = doc.to_json().to_text();
    let with = |numbers: &str| op(&format!(r#"{{"type":"hole","plane":"f1:end","points":[[10,10],[30,10]],"numbers":{numbers},"diameter":4,"end":"through_all"}}"#));
    doc.edit(h, with("[0,1]")).unwrap();
    assert_eq!(doc.to_json().to_text(), plain);
    for (numbers, why) in [("[4]", "are for 1 points, and it has 2"), (r#"{"1":3}"#, "a list for points on a plane")] {
        doc.edit(h, with(numbers)).unwrap();
        let o = doc.rebuild(None);
        assert!(o.failed.is_some() && format!("{:?}", o.steps).contains(why), "{:?}", o.steps);
    }
}

#[test]
fn what_is_on_a_hole_stays_on_it_while_another_comes_and_goes() {
    let mut doc = plate();
    let h = doc.add(at_sketch(r#""points":["1","2","3"],"#)).unwrap();
    doc.add(op(r#"{"type":"chamfer","edges":{"between":["f3:bore.2","f1:end"]},"distance":0.5}"#)).unwrap();
    doc.add(op(r#"{"type":"solid","shape":"cylinder","radius":1,"height":3,"mode":"new_body","at":{"on_face":"f1:end","origin":[5,5,0]}}"#)).unwrap();
    doc.add(op(r#"{"type":"pattern","of":[3],"axis":{"axis_of":"f3:bore.2"},"count":2,"degrees":360}"#)).unwrap();
    let cone_at = |doc: &mut Document| -> f64 {
        let o = doc.rebuild(None);
        assert_eq!(o.failed, None, "{:?}", o.steps);
        let cones: Vec<f64> = o.bodies.iter().flat_map(|b| b.body.faces.iter()).filter_map(|f| if let Surface::Cone { frame, .. } = &f.surface { Some(frame.origin.x) } else { None }).collect();
        assert!(!cones.is_empty() && cones.iter().all(|x| (x - cones[0]).abs() < 1e-9), "{cones:?}");
        cones[0]
    };
    assert!((cone_at(&mut doc) - 50.0).abs() < 1e-9);
    for points in [r#"["1","3"]"#, r#"["1","2","3"]"#, r#"["3"]"#, r#"["4","3","1"]"#] {
        doc.edit(h, at_sketch(&format!(r#""points":{points},"#))).unwrap();
        assert!((cone_at(&mut doc) - 50.0).abs() < 1e-9, "{points}");
    }
    // The hole itself gone, what's on it fails and says so.
    doc.edit(h, at_sketch(r#""points":["1","2"],"#)).unwrap();
    let o = doc.rebuild(None);
    assert_eq!(o.failed, Some(3), "{:?}", o.steps);
}

#[test]
fn numbers_are_written_in_the_order_of_the_ids() {
    // JavaScript puts an object's whole numbers first and in order, so a text that went through it has to come out the same.
    let text = r#"{"type":"hole","sketch":2,"points":["10","3","9.center","1"],"numbers":{"10":4,"9.center":7,"3":1,"1":2},"diameter":4,"end":"through_all"}"#;
    let out = op_value(&op(text)).to_text();
    let at = |k: &str| out[out.find("numbers").unwrap()..].find(k).unwrap_or_else(|| panic!("{k} in {out}"));
    assert!(at("\"1\"") < at("\"3\"") && at("\"3\"") < at("\"10\"") && at("\"10\"") < at("\"9.center\""), "{out}");
    assert_eq!(op_value(&op(&out)).to_text(), out);
}
