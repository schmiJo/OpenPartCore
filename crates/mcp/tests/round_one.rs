//! Where a round face's middle is, hole sizes that follow a parameter, and drawings' numbers in German and as numbers.

use coreshape_document::json::{self, Value};
use coreshape_mcp::Session;

fn answer(s: &mut Session, tool: &str, args: &str) -> (bool, String) {
    let a = s.call_safely(tool, &json::parse(args).unwrap());
    let text: Vec<&str> = a.get("content").and_then(Value::as_array).unwrap().iter().filter_map(|c| c.get("text").and_then(Value::as_str)).collect();
    (a.get("isError").and_then(Value::as_bool) == Some(false), text.join("\n"))
}

fn call(s: &mut Session, tool: &str, args: &str) -> Value {
    let (ok, text) = answer(s, tool, args);
    assert!(ok, "{tool} {args}: {text}");
    json::parse(&text).unwrap_or(Value::Null)
}

fn new() -> Session {
    Session::new(std::path::PathBuf::from("."))
}

fn floats(v: &Value) -> Vec<f64> {
    v.as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect()
}

/// The `center` of each face on a surface, as (from the z axis, z).
fn centers(s: &mut Session, surface: &str) -> Vec<(f64, f64)> {
    let faces = call(s, "faces_list", "{}");
    let list = faces.as_array().or_else(|| faces.get("faces").and_then(Value::as_array)).unwrap();
    let of = list.iter().filter(|f| f.get("surface").and_then(Value::as_str) == Some(surface));
    of.map(|f| floats(f.get("center").unwrap())).map(|c| (c[0].hypot(c[1]), c[2])).collect()
}

#[test]
fn a_chamfers_and_a_fillets_center_is_on_the_part() {
    for (feature, surface) in [(r#"{"type":"chamfer","edges":{"on_face":"f1:end"},"distance":0.5}"#, "cone"), (r#"{"type":"fillet","edges":{"on_face":"f1:end"},"radius":0.5}"#, "torus")] {
        let mut s = new();
        call(&mut s, "feature_add", r#"{"feature":{"type":"solid","shape":"cylinder","radius":2.5,"height":10}}"#);
        call(&mut s, "feature_add", &format!(r#"{{"feature":{feature}}}"#));
        let found = centers(&mut s, surface);
        assert!(!found.is_empty());
        for (r, z) in found {
            assert!((2.0..=2.5).contains(&r) && (9.5..=10.0).contains(&z), "{surface}: {r} {z}");
            if surface == "cone" {
                // The middle by area is a little out from halfway, where there's more of it.
                assert!((r - 2.25).abs() < 0.02 && (r + z - 12.0).abs() < 1e-3, "{r} {z}");
            }
        }
    }
}

#[test]
fn a_holes_metric_size_follows_a_parameter() {
    let mut s = new();
    call(&mut s, "parameter_set", r#"{"values":{"screw_d":4}}"#);
    call(&mut s, "feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":40,"dy":40,"dz":20}}"#);
    call(&mut s, "feature_add", r#"{"feature":{"type":"hole","plane":"f1:end","points":[[10,10]],"size":{"metric":"screw_d"},"end":"through_all"}}"#);
    call(&mut s, "feature_add", r#"{"feature":{"type":"hole","plane":"f1:end","points":[[30,30]],"size":{"metric":"screw_d"},"tapped":true,"end":"through_all"}}"#);
    let radii = |s: &mut Session| {
        let faces = call(s, "faces_list", "{}");
        let list = faces.as_array().or_else(|| faces.get("faces").and_then(Value::as_array)).unwrap();
        let mut r: Vec<f64> = list.iter().filter_map(|f| f.get("radius").and_then(Value::as_f64)).collect();
        r.sort_by(f64::total_cmp);
        r.dedup();
        r
    };
    assert_eq!(radii(&mut s), [1.65, 2.25]);
    call(&mut s, "parameter_set", r#"{"name":"screw_d","value":5}"#);
    assert_eq!(radii(&mut s), [2.1, 2.75]);
    let (_, said) = answer(&mut s, "parameter_set", r#"{"name":"screw_d","value":7}"#);
    assert!(said.contains("the nearest are M6 and M8"), "{said}");
    for wrong in [r#"{"metric":5,"fit":"close"}"#, r#"{"inch":0.25}"#, "5"] {
        let (ok, said) = answer(&mut s, "feature_add", &format!(r#"{{"feature":{{"type":"hole","plane":"f1:end","points":[[20,20]],"size":{wrong},"end":"through_all"}}}}"#));
        assert!(!ok, "{wrong}: {said}");
    }
}

#[test]
fn german_drawings_have_a_decimal_comma_and_values_are_numbers() {
    let mut s = new();
    call(&mut s, "feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":10.5,"dy":20,"dz":30}}"#);
    call(&mut s, "drawing_new", r#"{"language":"de","auto_dimensions":false,"views":[{"type":"front"}]}"#);
    let args = r#"{"view":1,"type":"distance","a":[0,0,0],"b":[10.5,0,0],"along":"horizontal"}"#;
    let made = call(&mut s, "drawing_dimension_add", args);
    let one = &made.get("values").and_then(Value::as_array).unwrap()[0];
    assert_eq!(floats(one.get("values").unwrap()), [10.5]);
    assert!(one.get("dimension").and_then(Value::as_f64).is_some());
    let (_, svg) = answer(&mut s, "drawing_export", r#"{"format":"svg"}"#);
    assert!(svg.contains(">10,5<") && !svg.contains(">10.5<"));
    call(&mut s, "drawing_edit", r#"{"language":"en"}"#);
    let (_, svg) = answer(&mut s, "drawing_export", r#"{"format":"svg"}"#);
    assert!(svg.contains(">10.5<") && !svg.contains(">10,5<"));
}
