//! Solids on a sketch's smoothly closed spline. The spline has no corner where it closes, so neither has the solid.

use coreshape::*;
use coreshape_document::*;

const RING: &str = "[[30,0],[18,22],[-12,25],[-31,3],[-14,-21],[16,-19]]";

fn built(spline: &str, more: &str) -> Outcome {
    let text = format!(
        r#"{{"format":"coreshape-document","version":1,"features":[
            {{"id":1,"name":"Sketch","type":"constrained_sketch","sketch":{{"format":"coreshape-sketch","version":1,"entities":[{{"id":1,"type":"spline",{spline}}}],"constraints":[]}}}},
            {{"id":2,"name":"Extrude","type":"extrude","sketch":1,"length":10}}{more}]}}"#
    );
    let mut doc = Document::load_text(&text).unwrap();
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    validate(&o.bodies[0].body).unwrap();
    o
}

fn volume(o: &Outcome) -> f64 {
    mass_properties(&o.bodies[0].body).volume
}

#[test]
fn a_closed_spline_extrudes_and_its_rim_rounds() {
    let spline = format!(r#""through":{RING},"closed":true"#);
    let plain = built(&spline, "");
    let v = volume(&plain);
    // The outline's area is between that of the polygon through its points and that of a disc round them all.
    assert!(v > 21000.0 && v < 10.0 * std::f64::consts::PI * 33.0 * 33.0, "{v}");
    let round = built(&spline, r#",{"id":3,"name":"Fillet","type":"fillet","edges":{"on_face":"f2:end"},"radius":1.5}"#);
    // A rounded edge takes away (1 - pi/4) r^2 along its length, but for its bends.
    let gone = v - volume(&round);
    let (least, most) = (0.2146 * 2.25 * 150.0, 0.2146 * 2.25 * 200.0);
    assert!(gone > least && gone < most, "{gone}");
}
