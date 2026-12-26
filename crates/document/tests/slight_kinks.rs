//! Blends round an outline whose line leaves its circle a hair beside where it would be tangent, as one drawn by hand does.

use coreshape::{mass_properties, validate};
use coreshape_document::{Document, StepState};

/// How much a blend takes off a rounded end, 20 mm deep, whose bottom line starts `off` beside the circle's lowest point.
/// `side` is the picked edge's: the circle's is 1 and the bottom line's is 2.
fn taken(off: f64, side: u32, blend: &str) -> f64 {
    let (r, w): (f64, f64) = (10.0, 18.0);
    let low = -(r * r - off * off).sqrt();
    let build = |more: &str| {
        let text = format!(
            r#"{{"format":"coreshape-document","version":1,"units":"mm","next_id":9,"parameters":[],"features":[
            {{"id":1,"name":"Sketch","type":"constrained_sketch","sketch":{{"format":"coreshape-sketch","version":1,"entities":[
            {{"id":1,"type":"circle","center":[0,0],"radius":{r}}},{{"id":2,"type":"line","start":[{},{low}],"end":[{w},{low}]}},
            {{"id":3,"type":"line","start":[{w},{low}],"end":[{w},{r}]}},{{"id":4,"type":"line","start":[{w},{r}],"end":[0,{r}]}}],"constraints":[]}}}},
            {{"id":2,"name":"Extrude","type":"extrude","sketch":1,"length":20,"mode":"new_body"}}{more}]}}"#,
            -off
        );
        let mut doc = Document::load_text(&text).unwrap();
        let o = doc.rebuild(None);
        for s in &o.steps {
            if let StepState::Failed(why) = &s.state {
                panic!("{off} beside, side {side}, {blend}: {why}");
            }
        }
        validate(&o.bodies[0].body).unwrap();
        mass_properties(&o.bodies[0].body).volume
    };
    let feature = format!(r#",{{"id":3,"name":"Blend","edges":{{"between":["f2:side.{side}","f2:end"]}},{blend}}}"#);
    build("") - build(&feature)
}

#[test]
fn a_blend_goes_round_a_line_a_hair_beside_tangent() {
    for blend in [r#""type":"fillet","radius":2"#, r#""type":"fillet","radius":0.5"#, r#""type":"chamfer","distance":2"#] {
        let smooth = taken(0.0, 1, blend);
        for off in [0.01, 0.06] {
            // A third of a degree at most, so what's taken off is within a hundredth of the smooth outline's.
            let got = taken(off, 1, blend);
            assert!((got - smooth).abs() < 0.01 * smooth, "{off} beside, {blend}: {got} where the smooth one is {smooth}");
            // The same from the straight side.
            let other = taken(off, 2, blend);
            assert!((got - other).abs() < 1e-6, "{off} beside, {blend}: {other} from the straight side, {got} from the round one");
        }
    }
}
