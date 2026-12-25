//! Gears: how they're read and written.

use coreshape_document::json::parse;
use coreshape_document::*;

fn read(text: &str) -> Result<Op, String> {
    read_op(&parse(text).unwrap(), &[]).map_err(|e| e.to_string())
}

#[test]
fn a_gear_reads_back_as_it_was_written() {
    for text in [
        r#"{"type":"gear","module":1,"teeth":24,"width":8}"#,
        r#"{"type":"gear","plane":"f1:end","center":["a / 2",3],"module":"m","teeth":"z","width":"b","pressure_angle":25,"profile_shift":0.3,"backlash":"j","helix_angle":15,"hand":"left","addendum":0.9,"dedendum":1.2,"root_fillet":0.2,"bore":5,"phase":"180 / z","opposite":true,"mode":"new_body"}"#,
        r#"{"type":"gear","plane":4,"module":1,"teeth":48,"width":8,"internal":true,"rim":3}"#,
        r#"{"type":"gear","module":1,"teeth":48,"width":8,"internal":true,"outer_diameter":"d"}"#,
    ] {
        let op = read(text).unwrap();
        assert_eq!(read(&op_value(&op).to_text()).unwrap(), op, "{text}");
    }
}

#[test]
fn a_gear_written_wrong_is_refused_with_why() {
    for (more, why) in [
        (r#""wibble":1"#, "wibble"),
        (r#""internal":true"#, "takes one of \"outer_diameter\" and \"rim\""),
        (r#""internal":true,"rim":2,"outer_diameter":60"#, "takes one of"),
        (r#""rim":2"#, "\"internal\": true"),
        (r#""internal":true,"rim":2,"bore":5"#, "open inside its teeth"),
        (r#""hand":"up""#, "right or left"),
        (r#""mode":"surface""#, "a gear is a solid"),
        (r#""internal":1"#, "true or false"),
    ] {
        let said = read(&format!(r#"{{"type":"gear","module":1,"teeth":48,"width":8,{more}}}"#)).unwrap_err();
        assert!(said.contains(why), "{more}: {said}");
    }
    assert!(read(r#"{"type":"gear","module":1,"width":8}"#).unwrap_err().contains("teeth"));
}
