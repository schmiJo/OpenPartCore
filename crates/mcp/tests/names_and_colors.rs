//! Fields a tool doesn't have, several parameters at once, and colors for parts in pictures and STEP files.

use coreshape_document::json::{self, Value};
use coreshape_mcp::Session;

fn answer(s: &mut Session, tool: &str, args: &str) -> (bool, String) {
    let a = s.call_safely(tool, &json::parse(args).unwrap());
    let text: Vec<&str> = a.get("content").and_then(Value::as_array).unwrap().iter().filter_map(|c| c.get("text").and_then(Value::as_str)).collect();
    (a.get("isError").and_then(Value::as_bool) == Some(false), text.join("\n"))
}

fn call(s: &mut Session, tool: &str, args: &str) -> String {
    let (ok, text) = answer(s, tool, args);
    assert!(ok, "{tool} {args}: {text}");
    text
}

fn refused(s: &mut Session, tool: &str, args: &str, says: &str) {
    let (ok, text) = answer(s, tool, args);
    assert!(!ok && text.contains(says), "{tool} {args}: {text}");
}

fn two_parts() -> Session {
    let mut s = Session::new(std::path::PathBuf::from("."));
    call(&mut s, "feature_add", r#"{"name":"Base","feature":{"type":"solid","shape":"box","dx":10,"dy":20,"dz":30,"mode":"new_body"}}"#);
    call(&mut s, "feature_add", r#"{"name":"Pin","feature":{"type":"solid","shape":"cylinder","radius":3,"height":10,"at":{"origin":[50,0,0]},"mode":"new_body"}}"#);
    s
}

#[test]
fn a_field_a_tool_doesnt_have_is_refused_by_name() {
    let mut s = two_parts();
    refused(&mut s, "render", r#"{"veiw":"top"}"#, "render has no field \"veiw\"; it takes ");
    refused(&mut s, "bodies_list", r#"{"body":"f1"}"#, "it takes none");
    refused(&mut s, "bom", r#"{"tabs":1}"#, "it takes tab");
    call(&mut s, "render", r#"{"view":"top","width":64,"height":64}"#);
}

#[test]
fn several_parameters_are_set_together_or_not_at_all() {
    let mut s = two_parts();
    call(&mut s, "parameter_set", r#"{"values":{"b":"a * 2","a":12}}"#);
    refused(&mut s, "parameter_set", r#"{"values":{"a":5,"c":"nothing + 1"}}"#, "nothing");
    refused(&mut s, "parameter_set", r#"{"values":{"a":"b"}}"#, "");
    refused(&mut s, "parameter_set", r#"{"values":{"a":5},"name":"b","value":1}"#, "not both");
    let shown = json::parse(&call(&mut s, "document_show", "{}")).unwrap();
    let p = shown.get("parameters").unwrap().to_text();
    assert!(p.contains("12") && !p.contains('5') && !p.contains("\"c\""), "{p}");
}

#[test]
fn a_sketchs_dimensions_can_use_the_documents_parameters() {
    let mut s = two_parts();
    call(&mut s, "parameter_set", r#"{"name":"w","value":7}"#);
    let sketch = r#""sketch":{"format":"coreshape-sketch","version":1,"next_entity":2,"next_constraint":2,"entities":[{"id":1,"type":"circle","center":[0,0],"radius":1}],"constraints":[{"id":1,"type":"radius","of":1,"value":"w"}]}"#;
    let radius = |text: String| json::parse(&text).unwrap().to_text().split("\"radius\":").nth(1).unwrap().chars().take_while(|c| c.is_ascii_digit() || *c == '.').collect::<String>().parse::<f64>().unwrap();
    assert!((radius(call(&mut s, "sketch_solve", &format!("{{{sketch}}}"))) - 7.0).abs() < 1e-9);
    assert!((radius(call(&mut s, "sketch_solve", &format!("{{{sketch},\"parameters\":{{\"w\":3}}}}"))) - 3.0).abs() < 1e-9);
}

#[test]
fn step_files_carry_names_and_colors() {
    let mut s = two_parts();
    let plain = call(&mut s, "export", r#"{"format":"step"}"#);
    assert!(plain.contains("PRODUCT('Base',") && plain.contains("PRODUCT('Pin',") && !plain.contains("STYLED_ITEM"));
    let colored = call(&mut s, "export", r##"{"format":"step","part_colors":{"f2":"#FF0033"}}"##);
    assert_eq!(colored.matches("STYLED_ITEM").count(), 1);
    let rgb = colored.lines().find(|l| l.contains("COLOUR_RGB('',")).unwrap();
    let rgb: Vec<f64> = rgb.split("'',").nth(1).unwrap().trim_end_matches(");").split(',').map(|n| n.parse().unwrap()).collect();
    assert_eq!(rgb, [1.0, 0.0, 0.2]);
    let back = coreshape::import::step::read_step(&colored, 1).unwrap();
    let volume: f64 = back.iter().map(|b| coreshape::mass_properties(b).volume).sum();
    assert!((volume - 6000.0 - 90.0 * std::f64::consts::PI).abs() < 1e-6);
    refused(&mut s, "export", r##"{"format":"step","part_colors":{"f7":"#ff0033"}}"##, "there's f1, f2");
    refused(&mut s, "export", r##"{"format":"step","part_colors":{"f2":"red"}}"##, "f2");
    refused(&mut s, "export", r##"{"format":"coreshape","part_colors":{"f2":"#ff0033"}}"##, "has no colors");
}

#[test]
fn an_assembly_colors_by_instance() {
    let mut s = two_parts();
    call(&mut s, "tab_new", r#"{"type":"assembly"}"#);
    for at in [0, 100] {
        call(&mut s, "instance_add", &format!(r#"{{"part":"f2","studio":1,"name":"Pin at {at}","at":{{"origin":[{at},0,0]}},"fixed":true}}"#));
    }
    let one = call(&mut s, "export", r##"{"format":"step","part_colors":{"Pin at 0":"#ff0000","Pin at 100":"#ff0000"}}"##);
    assert_eq!((one.matches("MANIFOLD_SOLID_BREP(").count(), one.matches("STYLED_ITEM").count(), one.matches("NEXT_ASSEMBLY").count()), (1, 1, 2));
    // Two colors, so the part is in the file twice.
    let two = call(&mut s, "export", r##"{"format":"step","part_colors":{"Pin at 0":"#ff0000"}}"##);
    assert_eq!((two.matches("MANIFOLD_SOLID_BREP(").count(), two.matches("STYLED_ITEM").count(), two.matches("NEXT_ASSEMBLY").count()), (2, 1, 2));
    call(&mut s, "render", r##"{"width":64,"height":64,"part_colors":{"Pin at 0":"#ff0000"}}"##);
    refused(&mut s, "render", r##"{"part_colors":{"Pin":"#ff0000"}}"##, "Pin at 0");
    refused(&mut s, "render", r##"{"colors":"plain","part_colors":{"Pin at 0":"#ff0000"}}"##, "not both");
}

#[test]
fn a_ribs_open_line_is_no_mistake() {
    let mut s = Session::new(std::path::PathBuf::from("."));
    let line = r#"{"feature":{"type":"constrained_sketch","plane":{"on_plane":"front"},"sketch":{"format":"coreshape-sketch","version":1,"next_entity":2,"next_constraint":1,"entities":[{"id":1,"type":"line","start":[5,25],"end":[25,5]}],"constraints":[]}}}"#;
    call(&mut s, "feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":40,"dy":40,"dz":5,"at":{"origin":[0,-20,0]}}}"#);
    call(&mut s, "feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":5,"dy":40,"dz":40,"at":{"origin":[0,-20,0]}}}"#);
    let before = call(&mut s, "feature_add", line);
    assert!(before.contains("close no outline"), "{before}");
    let after = call(&mut s, "feature_add", r#"{"feature":{"type":"rib","sketch":3,"thickness":4}}"#);
    assert!(!after.contains("close no outline"), "{after}");
}

#[test]
fn places_are_given_in_full() {
    // Off by less than faces_list used to round to, and by more than parts that touch can be.
    let x = 34.0 / 2f64.sqrt();
    let mut s = Session::new(std::path::PathBuf::from("."));
    call(&mut s, "feature_add", &format!(r#"{{"feature":{{"type":"solid","shape":"cylinder","radius":{},"height":5,"at":{{"origin":[{x},0,0]}}}}}}"#, x / 7.0));
    let number = |v: &Value, k: usize| v.as_array().unwrap()[k].as_f64().unwrap();
    let faces = json::parse(&call(&mut s, "faces_list", "{}")).unwrap();
    let round = faces.as_array().unwrap().iter().find(|f| f.get("radius").is_some()).unwrap();
    assert!((round.get("radius").unwrap().as_f64().unwrap() - x / 7.0).abs() <= 1e-12);
    assert!((number(round.get("axis").unwrap().get("point").unwrap(), 0) - x).abs() <= 1e-12);
    let edges = json::parse(&call(&mut s, "edges_list", "{}")).unwrap();
    let rim = edges.as_array().unwrap().iter().find(|e| e.get("radius").is_some()).unwrap();
    assert!((number(rim.get("center").unwrap(), 0) - x).abs() <= 1e-12);
}

#[test]
fn assembly_tools_take_the_tab_they_name() {
    let mut s = two_parts();
    call(&mut s, "tab_new", r#"{"type":"assembly"}"#);
    let tabs = call(&mut s, "tab_list", "{}");
    call(&mut s, "instance_add", r#"{"part":"f2","studio":1,"name":"Pin"}"#);
    // With the Part Studio selected, the assembly has to be named.
    call(&mut s, "tab_select", r#"{"tab":1}"#);
    refused(&mut s, "instance_add", r#"{"part":"f2","studio":1}"#, "give a \"tab\"");
    call(&mut s, "instance_add", r#"{"part":"f2","studio":1,"tab":2}"#);
    let bom = call(&mut s, "bom", r#"{"tab":2}"#);
    assert!(bom.contains("\"count\": 2"), "{tabs} {bom}");
}

#[test]
fn names_outside_ascii_come_through_a_step_file() {
    let name = "Geh\u{e4}use \u{d8}10 'A' \\ \u{4e2d} \u{1f527}";
    let body = coreshape::extrude(&coreshape::profile::Profile::new(coreshape::profile::Wire::rect(0.0, 0.0, 1.0, 1.0)), &coreshape::Frame::WORLD, 1.0, 1).unwrap();
    let text = coreshape::export::step::write_step(&body, name);
    assert!(text.is_ascii());
    assert!(text.contains(r"Geh\X2\00E4\X0\use \X2\00D8\X0\10 ''A'' \\ \X2\4E2D\X0\ \X2\D83DDD27\X0\'"), "{}", &text[..400]);
    let back = coreshape::import::step::read_step_structure(&text).unwrap();
    assert_eq!(back.names, [name]);
}
