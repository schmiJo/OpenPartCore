//! A sketch drawn beside a part's edge stays on its side of it when the part changes, whether or not it was saved in between.

use coreshape_document::*;

const DOC: &str = r#"{"format": "coreshape-document", "version": 1, "parameters": [{"name": "w", "value": 60}, {"name": "at", "value": 40}], "features": [
  {"id": 1, "name": "Plate", "type": "solid", "shape": "box", "dx": "w", "dy": 40, "dz": 5, "mode": "new_body"},
  {"id": 2, "name": "Beside", "type": "constrained_sketch", "plane": {"origin": [0, 0, 5]}, "sketch": {"format": "coreshape-sketch", "version": 1, "entities": [
    {"id": 1, "type": "projected", "from": {"edge": {"between": ["f1:end", "f1:side.1"]}}GEOMETRY},
    {"id": 2, "type": "circle", "center": [57, 20], "radius": 2}],
    "constraints": [{"id": 1, "type": "distance", "a": "2.center", "b": "1", "value": 3}, {"id": 2, "type": "radius", "of": "2", "value": 2}, {"id": 3, "type": "vertical_distance", "a": "origin", "b": "2.center", "value": 20}]}},
  {"id": 3, "name": "Pin", "type": "extrude", "sketch": 2, "length": 7, "mode": "new_body"}]}"#;

fn pin(doc: &mut Document) -> f64 {
    let o = doc.rebuild(None);
    assert!(o.failed.is_none(), "{:?}", o.steps);
    let b = &o.bodies.iter().find(|b| b.id.feature.0 == 3).unwrap().body;
    b.vertices.iter().map(|v| v.x).fold((f64::MAX, f64::MIN), |m, x| (m.0.min(x), m.1.max(x))).0 + 2.0
}

#[test]
fn it_stays_inside_the_part() {
    for geometry in ["", r#", "geometry": {"type": "line", "start": [60, 0], "end": [60, 40]}"#] {
        let mut doc = Document::load_text(&DOC.replace("GEOMETRY", geometry)).unwrap();
        let first = pin(&mut doc);
        for w in [62.0, 64.0, 50.0, 30.0, 54.0, 90.0, 60.0] {
            doc.set_parameter("w", w).unwrap();
            let x = pin(&mut doc);
            // The circle's first corner is at one end of it across or the other.
            assert!((x - first - (w - 60.0)).abs() < 1e-9, "{w}: {x}");
            // Saved and opened again it's the same, and so is what comes after.
            let text = doc.save_text();
            let mut back = Document::load_text(&text).unwrap();
            assert_eq!(pin(&mut back), x);
            assert_eq!(back.save_text(), text);
            back.set_parameter("w", 45.0).unwrap();
            assert!((pin(&mut back) - first + 15.0).abs() < 1e-9);
        }
        // Given its place at first, nothing had to be built again for that.
        doc.rebuild(None);
        assert_eq!(doc.rebuild(None).rebuilt_count(), 0);
    }
}

#[test]
fn giving_it_a_place_builds_nothing_twice() {
    let mut doc = Document::load_text(&DOC.replace("GEOMETRY", "")).unwrap();
    assert!(doc.has_unplaced());
    assert_eq!(doc.rebuild(None).rebuilt_count(), 3);
    assert!(!doc.has_unplaced());
    assert_eq!(doc.rebuild(None).rebuilt_count(), 0);
}
