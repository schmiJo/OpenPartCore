//! Two fillets of one radius made one after the other, on edges that meet, where the second alone wouldn't fit.

use coreshape::{mass_properties, validate};
use coreshape_document::{face_keys, Document, Outcome};

fn built(fillets: &str) -> Outcome {
    let line = |id: u32, a: [f64; 2], b: [f64; 2]| format!(r#"{{"id":{id},"type":"line","start":[{},{}],"end":[{},{}]}}"#, a[0], a[1], b[0], b[1]);
    let p = [[0.0, 0.0], [30.0, 0.0], [34.0, 20.0], [0.0, 20.0]];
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

#[test]
fn one_after_the_other_is_as_both_at_once_and_each_keeps_its_name() {
    let edge = |side: u32| format!(r#"{{"between":["f2:end","f2:side.{side}"]}}"#);
    let fillet = |id: u32, edges: &str| format!(r#"{{"id":{id},"name":"Fillet {id}","type":"fillet","edges":{edges},"radius":3}}"#);
    let volume = |o: &Outcome| mass_properties(&o.bodies[0].body).volume;
    let names = |o: &Outcome, of: &str| face_keys(&o.bodies[0].body).iter().map(|k| k.text()).filter(|k| k.starts_with(of)).collect::<Vec<_>>();
    let once = volume(&built(&fillet(3, &format!(r#"{{"any":[{},{}]}}"#, edge(1), edge(2)))));
    for (first, second) in [(1, 2), (2, 1)] {
        let alone = built(&fillet(3, &edge(first)));
        let two = built(&format!("{},{}", fillet(3, &edge(first)), fillet(4, &edge(second))));
        assert!((volume(&two) - once).abs() < 1e-7, "{} for {once}", volume(&two));
        assert_eq!(names(&two, "f3:"), names(&alone, "f3:"));
        assert_eq!(names(&two, "f4:").len(), 1);
    }
}
