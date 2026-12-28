//! Holes at the middle of something round, which stay there when it moves.

use coreshape_document::*;

/// A bar that ends in two fillets that meet, as a lug does, with a boss on it from a sketch.
fn lug() -> Document {
    Document::load_text(
        r#"{"format": "coreshape-document", "version": 1, "parameters": [{"name": "l", "value": 40}, {"name": "h", "value": 16}, {"name": "x", "value": 10}],
        "features": [
        {"id": 1, "name": "Outline", "type": "constrained_sketch", "plane": {"origin": [0, 0, 0], "z": [0, 0, 1], "x": [1, 0, 0]}, "sketch": {"format": "coreshape-sketch", "version": 1,
          "entities": [{"id": 1, "type": "line", "start": [0, 0], "end": [40, 0]}, {"id": 2, "type": "line", "start": [40, 0], "end": [40, 16]}, {"id": 3, "type": "line", "start": [40, 16], "end": [0, 16]}, {"id": 4, "type": "line", "start": [0, 16], "end": [0, 0]}],
          "constraints": [{"id": 1, "type": "coincident", "a": "1.end", "b": "2.start"}, {"id": 2, "type": "coincident", "a": "2.end", "b": "3.start"}, {"id": 3, "type": "coincident", "a": "3.end", "b": "4.start"}, {"id": 4, "type": "coincident", "a": "4.end", "b": "1.start"},
            {"id": 5, "type": "coincident", "a": "1.start", "b": "origin"}, {"id": 6, "type": "horizontal", "a": "1"}, {"id": 7, "type": "horizontal", "a": "3"}, {"id": 8, "type": "vertical", "a": "2"}, {"id": 9, "type": "vertical", "a": "4"},
            {"id": 10, "type": "distance", "a": "1.start", "b": "1.end", "value": "l"}, {"id": 11, "type": "distance", "a": "2.start", "b": "2.end", "value": "h"}]}},
        {"id": 2, "name": "Bar", "type": "extrude", "sketch": 1, "length": 8, "mode": "new_body"},
        {"id": 3, "name": "End", "type": "fillet", "edges": {"any": [{"between": ["f2:side.1", "f2:side.2"]}, {"between": ["f2:side.2", "f2:side.3"]}]}, "radius": "h / 2 - 0.5"},
        {"id": 4, "name": "Boss outline", "type": "sketch", "plane": {"on_face": "f2:end"}, "regions": [{"outer": {"type": "circle", "cx": "x", "cy": 8, "r": 5}}]},
        {"id": 5, "name": "Boss", "type": "extrude", "sketch": 4, "length": 6, "mode": "add"}]}"#,
    )
    .unwrap()
}

fn built(doc: &mut Document) -> Outcome {
    let o = doc.rebuild(None);
    assert!(o.failed.is_none(), "{:?}", o.steps);
    o
}

fn names(doc: &mut Document) -> Vec<String> {
    let o = built(doc);
    face_keys(o.body.as_ref().unwrap()).iter().map(|k| k.text()).collect()
}

fn hole(plane: &str, points: &str) -> Op {
    read_op(&json::parse(&format!(r#"{{"type": "hole", "plane": "{plane}", "points": {points}, "diameter": 4, "end": "through_all"}}"#)).unwrap(), &[]).unwrap()
}

fn starts(o: &Outcome) -> Vec<[f64; 3]> {
    o.holes.iter().map(|h| [h.start.x, h.start.y, h.start.z]).collect()
}

fn near(a: &[[f64; 3]], b: &[[f64; 3]]) {
    assert!(a.len() == b.len() && a.iter().flatten().zip(b.iter().flatten()).all(|(x, y)| (x - y).abs() < 1e-9), "{a:?} where {b:?} was due");
}

#[test]
fn a_hole_stays_in_the_middle_of_a_round_face_and_of_its_edge() {
    let mut doc = lug();
    let all = names(&mut doc);
    let round = all.iter().find(|k| k.starts_with("f3:")).unwrap_or_else(|| panic!("{all:?}")).clone();
    let boss = all.iter().find(|k| k.starts_with("f5:side")).unwrap_or_else(|| panic!("{all:?}")).clone();
    // The end's rounding by its face and by its edge on top, which are both only parts of a circle, and the boss.
    let points = [format!(r#"{{"axis_of": "{round}"}}"#), format!(r#"{{"axis_of": {{"between": ["f2:end", "{round}"]}}}}"#)];
    let both = points.map(|p| doc.with(hole("f2:end", &format!("[{p}]"))));
    let on_boss = doc.with(hole("f5:end", &format!(r#"[{{"axis_of": "{boss}"}}, [3, 4]]"#)));
    doc.suppress(both[1], true).unwrap();
    for by_edge in [false, true] {
        both.iter().zip([by_edge, !by_edge]).for_each(|(id, off)| doc.suppress(*id, off).unwrap());
        for (l, h, x) in [(40.0, 16.0, 10.0), (55.0, 16.0, 14.0), (47.0, 20.0, 12.5)] {
            for (name, value) in [("l", l), ("h", h), ("x", x)] {
                doc.set_parameter(name, value).unwrap();
            }
            let o = built(&mut doc);
            let r = h / 2.0 - 0.5;
            let at = starts(&o);
            let y = if (at[0][1] - r).abs() < 1.0 { r } else { h - r };
            near(&at[..2], &[[l - r, y, 8.0], [x, 8.0, 14.0]]);
        }
    }
    assert!(doc.feature(both[0]).unwrap().op.references().contains(&FeatureId(3)));
    assert!(doc.feature(on_boss).unwrap().op.references().contains(&FeatureId(5)));
    // Saved and opened again, it's the same.
    let text = doc.save_text();
    let mut again = Document::load_text(&text).unwrap();
    assert_eq!(again.save_text(), text);
    near(&starts(&built(&mut again)), &starts(&built(&mut doc)));
}

#[test]
fn a_hole_keeps_its_number_beside_one_in_a_middle() {
    let mut doc = lug();
    let all = names(&mut doc);
    let boss = all.iter().find(|k| k.starts_with("f5:side")).unwrap();
    let middle = format!(r#"{{"axis_of": "{boss}"}}"#);
    let id = doc.with(hole("f5:end", &format!("[[7, 8], {middle}]")));
    built(&mut doc);
    let numbers = |doc: &mut Document| -> Vec<u32> { built(doc).holes.iter().map(|h| h.number).collect() };
    assert_eq!(numbers(&mut doc), [0, 1]);
    doc.edit(id, hole("f5:end", &format!("[{middle}]"))).unwrap();
    assert_eq!(numbers(&mut doc), [1]);
    doc.edit(id, hole("f5:end", "[[7, 8]]")).unwrap();
    let mut doc = Document::load_text(&doc.save_text()).unwrap();
    // The place that was there before has its number again, and the middle would too.
    doc.edit(id, hole("f5:end", &format!("[{middle}, [7, 8]]"))).unwrap();
    let mut now = numbers(&mut doc);
    now.sort();
    assert_eq!(now.len(), 2);
}

#[test]
fn whats_not_round_or_not_square_to_the_plane_is_refused() {
    let mut doc = lug();
    let all = names(&mut doc);
    let round = all.iter().find(|k| k.starts_with("f3:")).unwrap().clone();
    let mut why = |plane: &str, point: &str| {
        let id = doc.with(hole(plane, &format!("[{point}]")));
        let o = doc.rebuild(None);
        let text = format!("{:?}", o.failed.map(|_| &o.steps));
        doc.delete(id).unwrap();
        text
    };
    let text = why("f2:side.4", &format!(r#"{{"axis_of": "{round}"}}"#));
    assert!(text.contains("90 degrees off square"), "{text}");
    let text = why("f2:end", r#"{"axis_of": "f2:side.4"}"#);
    assert!(text.contains("has no axis"), "{text}");
    let text = why("f2:end", r#"{"axis_of": {"between": ["f2:end", "f2:side.4"]}}"#);
    assert!(text.contains("has no axis"), "{text}");
    for bad in ["7", r#"{"edge": {"between": ["f2:end", "f2:side.4"]}}"#, r#"{"direction": [0, 0, 1]}"#] {
        let e = read_op(&json::parse(&format!(r#"{{"type": "hole", "plane": "f2:end", "points": [{bad}], "diameter": 4, "end": "through_all"}}"#)).unwrap(), &[]).unwrap_err().to_string();
        assert!(e.contains("middle of something round"), "{e}");
    }
}
