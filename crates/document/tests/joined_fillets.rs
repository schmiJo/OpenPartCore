//! Two fillets of one radius made one after the other, on edges that meet, where the second alone wouldn't fit.

use coreshape::{mass_properties, validate};
use coreshape_document::{face_keys, Document, Outcome};

/// A block 30 by 20 by 20, whose right side leans out by `slant` going back, with these fillets.
fn built(slant: f64, fillets: &str) -> Outcome {
    let line = |id: u32, a: [f64; 2], b: [f64; 2]| format!(r#"{{"id":{id},"type":"line","start":[{},{}],"end":[{},{}]}}"#, a[0], a[1], b[0], b[1]);
    let p = [[0.0, 0.0], [30.0, 0.0], [30.0 + slant, 20.0], [0.0, 20.0]];
    let lines: Vec<String> = (0..4).map(|k| line(k as u32 + 1, p[k], p[(k + 1) % 4])).collect();
    let text = format!(
        r#"{{"format":"coreshape-document","version":1,"units":"mm","next_id":9,"parameters":[],"features":[
        {{"id":1,"name":"Sketch","type":"constrained_sketch","sketch":{{"format":"coreshape-sketch","version":1,"entities":[{}],"constraints":[]}}}},
        {{"id":2,"name":"Extrude","type":"extrude","sketch":1,"length":20,"mode":"new_body"}},{fillets}]}}"#,
        lines.join(",")
    );
    let o = Document::load_text(&text).unwrap().rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    validate(&o.bodies[0].body).unwrap();
    o
}

fn edge(faces: [&str; 2]) -> String {
    format!(r#"{{"between":["{}","{}"]}}"#, faces[0], faces[1])
}

fn fillet(id: u32, edges: &str) -> String {
    format!(r#"{{"id":{id},"name":"Fillet {id}","type":"fillet","edges":{edges},"radius":3}}"#)
}

fn volume(o: &Outcome) -> f64 {
    mass_properties(&o.bodies[0].body).volume
}

fn names(o: &Outcome, of: &str) -> Vec<String> {
    face_keys(&o.bodies[0].body).iter().map(|k| k.text()).filter(|k| k.starts_with(of)).collect()
}

const FRONT: [&str; 2] = ["f2:end", "f2:side.1"];
const RIGHT: [&str; 2] = ["f2:end", "f2:side.2"];
const UPRIGHT: [&str; 2] = ["f2:side.1", "f2:side.2"];

#[test]
fn one_after_the_other_is_as_both_at_once_and_each_keeps_its_name() {
    for slant in [4.0, 0.0] {
        let once = volume(&built(slant, &fillet(3, &format!(r#"{{"any":[{},{}]}}"#, edge(FRONT), edge(RIGHT)))));
        for (first, second) in [(FRONT, RIGHT), (RIGHT, FRONT)] {
            let alone = built(slant, &fillet(3, &edge(first)));
            let two = built(slant, &format!("{},{}", fillet(3, &edge(first)), fillet(4, &edge(second))));
            assert!((volume(&two) - once).abs() < 1e-7, "{slant}: {} for {once}", volume(&two));
            assert_eq!(names(&two, "f3:"), names(&alone, "f3:"));
            assert_eq!(names(&two, "f4:").len(), 1);
        }
    }
}

#[test]
fn the_third_edge_of_a_square_corner_can_be_picked_by_name_after_the_other_two() {
    let all = volume(&built(0.0, &fillet(3, &format!(r#"{{"any":[{},{},{}]}}"#, edge(FRONT), edge(RIGHT), edge(UPRIGHT)))));
    // Each on its own, and the last after a fillet that has the other two.
    let singly = built(0.0, &format!("{},{},{}", fillet(3, &edge(FRONT)), fillet(4, &edge(RIGHT)), fillet(5, &edge(UPRIGHT))));
    let after_two = built(0.0, &format!("{},{}", fillet(3, &format!(r#"{{"any":[{},{}]}}"#, edge(FRONT), edge(RIGHT))), fillet(4, &edge(UPRIGHT))));
    for o in [&singly, &after_two] {
        assert!((volume(o) - all).abs() < 1e-7, "{} for {all}", volume(o));
    }
    // The two rounds of the first fillet are still its own, and the last one's and the ball at the corner are the last's.
    assert_eq!((names(&after_two, "f3:").len(), names(&after_two, "f4:").len()), (2, 2));
}
