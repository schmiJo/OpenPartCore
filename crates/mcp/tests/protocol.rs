//! Drives the real binary over its pipes, the way an MCP client does.

use coreshape_document::json::{self, Value};
use std::io::{BufRead, BufReader, Write};
use std::path::PathBuf;
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

struct Client {
    child: Child,
    input: ChildStdin,
    output: BufReader<ChildStdout>,
    next: f64,
}

fn folder(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!("coreshape-mcp-test-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

impl Client {
    fn start(root: &PathBuf) -> Client {
        let mut child = Command::new(env!("CARGO_BIN_EXE_coreshape-mcp"))
            .arg("--root")
            .arg(root)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::null())
            .spawn()
            .unwrap();
        let input = child.stdin.take().unwrap();
        let output = BufReader::new(child.stdout.take().unwrap());
        Client { child, input, output, next: 1.0 }
    }

    fn send_line(&mut self, line: &str) {
        writeln!(self.input, "{line}").unwrap();
        self.input.flush().unwrap();
    }

    fn read(&mut self) -> Value {
        let mut line = String::new();
        self.output.read_line(&mut line).unwrap();
        assert!(!line.is_empty(), "the server closed the connection");
        assert!(line.ends_with('\n') && !line.trim_end().contains('\n'), "one message per line");
        json::parse(&line).unwrap_or_else(|e| panic!("bad JSON from the server: {e}: {line}"))
    }

    fn request(&mut self, method: &str, params: &str) -> Value {
        let id = self.next;
        self.next += 1.0;
        self.send_line(&format!("{{\"jsonrpc\":\"2.0\",\"id\":{id},\"method\":\"{method}\",\"params\":{params}}}"));
        let answer = self.read();
        assert_eq!(answer.get("jsonrpc").and_then(Value::as_str), Some("2.0"));
        assert_eq!(answer.get("id").and_then(Value::as_f64), Some(id));
        answer
    }

    /// Calls a tool, and gives its content and whether it failed.
    fn call(&mut self, tool: &str, args: &str) -> (Vec<Value>, bool) {
        let answer = self.request("tools/call", &format!("{{\"name\":\"{tool}\",\"arguments\":{args}}}"));
        let result = answer.get("result").unwrap_or_else(|| panic!("{tool}: {}", answer.to_text()));
        let content = result.get("content").and_then(Value::as_array).expect("content").to_vec();
        (content, result.get("isError").and_then(Value::as_bool).unwrap_or(false))
    }

    /// Calls a tool that must work, and gives its text.
    fn ok(&mut self, tool: &str, args: &str) -> String {
        let (content, failed) = self.call(tool, args);
        let body = content.iter().filter_map(|c| c.get("text").and_then(Value::as_str)).collect::<Vec<_>>().join("\n");
        assert!(!failed, "{tool} {args} failed: {body}");
        body
    }

    fn refused(&mut self, tool: &str, args: &str) -> String {
        let (content, failed) = self.call(tool, args);
        let body = content.iter().filter_map(|c| c.get("text").and_then(Value::as_str)).collect::<Vec<_>>().join("\n");
        assert!(failed, "{tool} {args} should have been refused: {body}");
        body
    }
}

impl Drop for Client {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn volume(summary: &str) -> f64 {
    // A feature_add answer holds a sentence, then the summary.
    let at = summary.find('{').unwrap();
    let v = json::parse(&summary[at..]).unwrap_or_else(|e| panic!("{e}: {summary}"));
    v.get("solid").and_then(|s| s.get("volume")).and_then(Value::as_f64).expect("a volume")
}

fn decode_base64(s: &str) -> Vec<u8> {
    let val = |c: u8| match c {
        b'A'..=b'Z' => c - b'A',
        b'a'..=b'z' => c - b'a' + 26,
        b'0'..=b'9' => c - b'0' + 52,
        b'+' => 62,
        b'/' => 63,
        other => panic!("bad base64 byte {other}"),
    } as u32;
    let mut out = Vec::new();
    for chunk in s.as_bytes().chunks(4) {
        assert_eq!(chunk.len(), 4);
        let n = val(chunk[0]) << 18 | val(chunk[1]) << 12 | if chunk[2] != b'=' { val(chunk[2]) << 6 } else { 0 } | if chunk[3] != b'=' { val(chunk[3]) } else { 0 };
        out.push((n >> 16) as u8);
        if chunk[2] != b'=' {
            out.push((n >> 8) as u8);
        }
        if chunk[3] != b'=' {
            out.push(n as u8);
        }
    }
    out
}

#[test]
fn the_handshake_follows_the_protocol() {
    let dir = folder("handshake");
    let mut c = Client::start(&dir);
    let a = c.request("initialize", r#"{"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"test","version":"1"}}"#);
    let r = a.get("result").unwrap();
    assert_eq!(r.get("protocolVersion").and_then(Value::as_str), Some("2025-06-18"), "it agrees to a version it knows");
    assert!(r.get("capabilities").and_then(|x| x.get("tools")).is_some());
    assert_eq!(r.get("serverInfo").and_then(|x| x.get("name")).and_then(Value::as_str), Some("coreshape"));
    assert!(r.get("instructions").and_then(Value::as_str).unwrap().contains("feature_add"));
    // An unknown version gets its newest, and a client decides from there.
    let a = c.request("initialize", r#"{"protocolVersion":"1999-01-01"}"#);
    assert_eq!(a.get("result").and_then(|x| x.get("protocolVersion")).and_then(Value::as_str), Some("2025-11-25"));
    // A notification gets no answer: the next thing to come back is the ping's.
    c.send_line(r#"{"jsonrpc":"2.0","method":"notifications/initialized"}"#);
    let a = c.request("ping", "{}");
    assert!(a.get("result").is_some());
}

#[test]
fn every_tool_is_listed_with_a_schema() {
    let dir = folder("list");
    let mut c = Client::start(&dir);
    let a = c.request("tools/list", "{}");
    let tools = a.get("result").and_then(|r| r.get("tools")).and_then(Value::as_array).unwrap().to_vec();
    assert!(tools.len() >= 20);
    for t in &tools {
        let name = t.get("name").and_then(Value::as_str).unwrap();
        assert!(!t.get("description").and_then(Value::as_str).unwrap().is_empty(), "{name}");
        let schema = t.get("inputSchema").unwrap();
        assert_eq!(schema.get("type").and_then(Value::as_str), Some("object"), "{name}");
        // Everything required is described.
        let props = schema.get("properties").unwrap();
        for r in schema.get("required").and_then(Value::as_array).unwrap() {
            assert!(props.get(r.as_str().unwrap()).is_some(), "{name} requires an undescribed {r:?}");
        }
    }
    for needed in ["feature_add", "feature_edit", "faces_list", "edges_list", "rebuild", "export", "render", "sketch_solve"] {
        assert!(tools.iter().any(|t| t.get("name").and_then(Value::as_str) == Some(needed)), "{needed}");
    }
}

#[test]
fn protocol_errors_get_protocol_answers() {
    let dir = folder("errors");
    let mut c = Client::start(&dir);
    c.send_line("this isn't json");
    let a = c.read();
    assert_eq!(a.get("error").and_then(|e| e.get("code")).and_then(Value::as_f64), Some(-32700.0));
    assert_eq!(a.get("id"), Some(&Value::Null));
    c.send_line(r#"{"id":5,"method":"ping"}"#);
    assert_eq!(c.read().get("error").and_then(|e| e.get("code")).and_then(Value::as_f64), Some(-32600.0));
    let a = c.request("no/such/method", "{}");
    assert_eq!(a.get("error").and_then(|e| e.get("code")).and_then(Value::as_f64), Some(-32601.0));
    let a = c.request("tools/call", r#"{"name":"nope","arguments":{}}"#);
    assert_eq!(a.get("error").and_then(|e| e.get("code")).and_then(Value::as_f64), Some(-32602.0));
    // It's still alive after all that.
    assert!(c.request("ping", "{}").get("result").is_some());
}

#[test]
fn an_agent_can_build_edit_and_inspect_a_part() {
    let dir = folder("build");
    let mut c = Client::start(&dir);
    assert!(c.ok("format_guide", "{}").contains("Edge selections"));
    c.ok("parameter_set", r#"{"name":"w","value":40}"#);
    c.ok("parameter_set", r#"{"name":"half","value":"w / 2"}"#);
    let text = c.ok("feature_add", r#"{"feature":{"type":"sketch","regions":[{"outer":{"type":"rect","w":"w","h":20}}]}}"#);
    assert!(text.contains("f1"), "{text}");
    let text = c.ok("feature_add", r#"{"feature":{"type":"extrude","sketch":1,"length":10},"name":"Plate"}"#);
    assert!((volume(&text) - 8000.0).abs() < 1e-6, "{text}");
    // Names come back, and they work in a fillet.
    let faces = c.ok("faces_list", "{}");
    assert!(faces.contains("f2:end") && faces.contains("f2:side.0"), "{faces}");
    let edges = json::parse(&c.ok("edges_list", "{}")).unwrap();
    let list = edges.as_array().unwrap();
    assert_eq!(list.len(), 12);
    let top_front = list.iter().find(|e| e.get("name").and_then(Value::as_str) == Some("f2:end|f2:side.0")).expect("that edge");
    let select = top_front.get("select").unwrap().to_text();
    let text = c.ok("feature_add", &format!(r#"{{"feature":{{"type":"fillet","edges":{select},"radius":2}}}}"#));
    let corner = 4.0 * (1.0 - std::f64::consts::PI / 4.0);
    assert!((volume(&text) - (8000.0 - corner * 40.0)).abs() < 1e-5, "{text}");
    // Change a dimension: the name still finds the edge.
    let text = c.ok("parameter_set", r#"{"name":"w","value":60}"#);
    assert!((volume(&text) - (12000.0 - corner * 60.0)).abs() < 1e-5, "{text}");
    // Suppress, move, delete.
    let text = c.ok("feature_suppress", r#"{"id":3,"suppressed":true}"#);
    assert!((volume(&text) - 12000.0).abs() < 1e-5, "{text}");
    c.ok("feature_suppress", r#"{"id":3,"suppressed":false}"#);
    assert!(c.refused("feature_delete", r#"{"id":2}"#).contains("refer to it"));
    assert!(c.refused("feature_move", r#"{"id":1,"position":2}"#).contains("before"));
    c.ok("feature_rename", r#"{"id":3,"name":"Round"}"#);
    let steps = c.ok("features_list", "{}");
    assert!(steps.contains("Round") && steps.contains("Plate"), "{steps}");
}

#[test]
fn a_failing_feature_reports_why_and_keeps_the_last_good_solid() {
    let dir = folder("failing");
    let mut c = Client::start(&dir);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":10,"dy":10,"dz":10}}"#);
    let text = c.ok("feature_add", r#"{"feature":{"type":"fillet","edges":{"on_face":"f1:end"},"radius":50}}"#);
    assert!(text.contains("\"failed\""), "{text}");
    assert!(text.contains("before it"), "{text}");
    assert!((volume(&text) - 1000.0).abs() < 1e-9, "{text}");
    let (content, failed) = c.call("render", "{}");
    assert!(!failed);
    assert!(content.iter().any(|x| x.get("text").and_then(Value::as_str).is_some_and(|t| t.contains("from before"))));
    // A cut that misses isn't an error, and the answer points it out.
    c.ok("feature_delete", r#"{"id":2}"#);
    let text = c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"sphere","radius":1,"at":{"origin":[100,0,0]},"mode":"remove"}}"#);
    assert!(text.contains("it changed nothing: there's nothing where it removes"), "{text}");
    c.ok("feature_delete", r#"{"id":3}"#);
    c.ok("feature_add", r#"{"feature":{"type":"fillet","edges":{"on_face":"f1:end"},"radius":50}}"#);
    // Bad input is refused and leaves the document alone.
    assert!(c.refused("feature_add", r#"{"feature":{"type":"warp"}}"#).contains("unknown feature type"));
    assert!(c.refused("feature_add", r#"{"feature":{"type":"extrude","sketch":99,"length":1}}"#).contains("before"));
    assert!(c.refused("feature_edit", r#"{"id":77,"feature":{"type":"solid","shape":"sphere","radius":1}}"#).contains("no feature"));
    assert!(c.refused("parameter_set", r#"{"name":"bad name","value":1}"#).contains("parameter name"));
    assert!(c.refused("parameter_set", r#"{"name":"a","value":"1 +"}"#).contains("expression"));
    assert_eq!(json::parse(&c.ok("document_show", "{}")).unwrap().get("features").and_then(Value::as_array).map(<[Value]>::len), Some(2));
}

#[test]
fn render_returns_a_real_png() {
    let dir = folder("render");
    let mut c = Client::start(&dir);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":30,"dy":20,"dz":10}}"#);
    for args in [
        r#"{}"#,
        r#"{"view":"top","width":320,"height":240}"#,
        r#"{"view":"four","width":640,"height":480,"labels":true}"#,
        r#"{"azimuth":120,"elevation":-20,"colors":"faces"}"#,
        r#"{"highlight_faces":["f1:end"],"highlight_edges":{"on_face":"f1:start"}}"#,
    ] {
        let (content, failed) = c.call("render", args);
        assert!(!failed, "{args}: {content:?}");
        let image = content.iter().find(|x| x.get("type").and_then(Value::as_str) == Some("image")).expect("an image");
        assert_eq!(image.get("mimeType").and_then(Value::as_str), Some("image/png"));
        let bytes = decode_base64(image.get("data").and_then(Value::as_str).unwrap());
        assert_eq!(&bytes[..8], &[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]);
        assert!(bytes.len() > 500, "{args}: {} bytes", bytes.len());
        assert!(content.iter().any(|x| x.get("text").and_then(Value::as_str).is_some_and(|t| t.contains("visible_faces"))));
    }
    assert!(c.refused("render", r#"{"view":"sideways"}"#).contains("unknown view"));
    assert!(c.refused("render", r#"{"width":1}"#).contains("out of range"));
    assert!(c.refused("render", r#"{"highlight_faces":["f9:end"]}"#).contains("no face"));
    c.ok("render", r#"{"path":"picture.png"}"#);
    assert!(std::fs::metadata(dir.join("picture.png")).unwrap().len() > 500);
}

#[test]
fn render_with_no_solid_says_so() {
    let dir = folder("empty");
    let mut c = Client::start(&dir);
    assert!(c.refused("render", "{}").contains("no solid"));
    assert!(c.refused("faces_list", "{}").contains("no solid"));
    assert!(c.refused("export", r#"{"format":"step"}"#).contains("no solid"));
}

#[test]
fn files_stay_inside_the_root() {
    let dir = folder("root");
    let outside = folder("outside");
    let mut c = Client::start(&dir);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":3,"dy":2,"dz":1}}"#);
    c.ok("document_save", r#"{"path":"part.coreshape"}"#);
    assert!(dir.join("part.coreshape").exists());
    let step = c.ok("export", r#"{"format":"step"}"#);
    assert!(step.starts_with("ISO-10303-21;"));
    c.ok("export", r#"{"format":"step","path":"part.step"}"#);
    c.ok("export", r#"{"format":"stl","path":"part.stl"}"#);
    assert!(std::fs::read_to_string(dir.join("part.step")).unwrap().starts_with("ISO-10303-21;"));
    assert!(c.refused("export", r#"{"format":"stl"}"#).contains("needs a"));
    let escape = outside.join("x.step");
    for path in ["../x.step", "a/../../x.step", escape.to_str().unwrap(), "/etc/passwd"] {
        let args = format!(r#"{{"format":"step","path":"{path}"}}"#);
        let why = c.refused("export", &args);
        assert!(why.contains("outside") || why.contains("should end"), "{path}: {why}");
    }
    assert!(!escape.exists());
    assert!(c.refused("document_open", r#"{"path":"/etc/passwd"}"#).contains("outside"));
    assert!(c.refused("document_save", r#"{"path":"part.exe"}"#).contains("should end"));
    #[cfg(unix)]
    {
        std::os::unix::fs::symlink(&outside, dir.join("link")).unwrap();
        let why = c.refused("export", r#"{"format":"step","path":"link/x.step"}"#);
        assert!(why.contains("outside"), "{why}");
        assert!(!escape.exists());
    }
    // What was saved opens again as the same part.
    c.ok("document_new", "{}");
    let text = c.ok("document_open", r#"{"path":"part.coreshape"}"#);
    assert!((volume(&text) - 6.0).abs() < 1e-9, "{text}");
    assert!(c.refused("document_open", r#"{"text":"{}"}"#).contains("not a CoreShape document"));
}

#[test]
fn sketches_solve_drag_and_become_solids_through_the_tools() {
    let dir = folder("sketch");
    let mut c = Client::start(&dir);
    // A sketch with its header left out is fine here.
    let sketch = r#"{"entities":[{"id":1,"type":"line","start":[0,1],"end":[10,0]}],"constraints":[
        {"id":1,"type":"horizontal","a":"1"},{"id":2,"type":"coincident","a":"1.start","b":"origin"}]}"#
        .replace('\n', "");
    let solved = json::parse(&c.ok("sketch_solve", &format!(r#"{{"sketch":{sketch}}}"#))).unwrap();
    assert_eq!(solved.get("analysis").and_then(|a| a.get("dof")).and_then(Value::as_f64), Some(1.0));
    let dragged = json::parse(&c.ok("sketch_drag", &format!(r#"{{"sketch":{sketch},"grab":"1.end","to":[25,7]}}"#))).unwrap();
    assert_eq!(dragged.get("reached").and_then(Value::as_bool), Some(false), "it can only slide along x");
    // Conflicts name the constraints.
    let bad = r#"{"entities":[{"id":1,"type":"line","start":[0,0],"end":[10,0]}],"constraints":[{"id":1,"type":"distance","a":"1","value":5},{"id":2,"type":"distance","a":"1","value":9}]}"#;
    let why = c.refused("sketch_solve", &format!(r#"{{"sketch":{bad}}}"#));
    let v = json::parse(&why).unwrap();
    assert_eq!(v.get("kind").and_then(Value::as_str), Some("conflict"));
    assert_eq!(v.get("constraints").and_then(Value::as_array).map(<[Value]>::len), Some(2));
    // Regions say what's wrong.
    assert!(c.refused("sketch_regions", &format!(r#"{{"sketch":{sketch}}}"#)).contains("isn't closed"));
    // The arrangement never refuses: it says what it left out.
    let arrangement = json::parse(&c.ok("sketch_arrangement", &format!(r#"{{"sketch":{sketch}}}"#))).unwrap();
    assert_eq!(arrangement.get("regions").and_then(Value::as_array).map(<[Value]>::len), Some(0));
    assert_eq!(arrangement.get("ignored").and_then(Value::as_array).map(<[Value]>::len), Some(1));
    // Parameters drive dimensions.
    let param = r#"{"entities":[{"id":1,"type":"circle","center":[0,0],"radius":2}],"constraints":[{"id":1,"type":"radius","of":"1","value":"r * 2"}]}"#;
    let s = c.ok("sketch_solve", &format!(r#"{{"sketch":{param},"parameters":{{"r":5}}}}"#));
    assert!(s.contains("\"radius\":10"), "{s}");
    assert!(c.refused("sketch_solve", &format!(r#"{{"sketch":{param}}}"#)).contains("no parameter"));
    // And a constrained sketch as a feature.
    c.ok("parameter_set", r#"{"name":"size","value":10}"#);
    let square = r#"{"format":"coreshape-sketch","version":1,"entities":[
        {"id":1,"type":"line","start":[0,0],"end":[9,0]},{"id":2,"type":"line","start":[9,0],"end":[9,9]},
        {"id":3,"type":"line","start":[9,9],"end":[0,9]},{"id":4,"type":"line","start":[0,9],"end":[0,0]}],
        "constraints":[{"id":1,"type":"coincident","a":"1.end","b":"2.start"},{"id":2,"type":"coincident","a":"2.end","b":"3.start"},
        {"id":3,"type":"coincident","a":"3.end","b":"4.start"},{"id":4,"type":"coincident","a":"4.end","b":"1.start"},
        {"id":5,"type":"horizontal","a":"1"},{"id":6,"type":"vertical","a":"2"},{"id":7,"type":"horizontal","a":"3"},{"id":8,"type":"vertical","a":"4"},
        {"id":9,"type":"distance","a":"1","value":"size"},{"id":10,"type":"distance","a":"2","value":"size"}]}"#
        .replace('\n', "");
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"constrained_sketch","sketch":{square}}}}}"#));
    let text = c.ok("feature_add", r#"{"feature":{"type":"extrude","sketch":1,"length":3}}"#);
    assert!((volume(&text) - 300.0).abs() < 1e-6, "{text}");
    assert!(c.ok("faces_list", "{}").contains("f2:side.3"));
}

/// With `"mass": false` the answer is the same but for volumes and areas, and `mass_properties` gives just those.
#[test]
fn volumes_can_be_left_out_and_asked_for_afterwards() {
    let dir = folder("mass");
    let mut c = Client::start(&dir);
    let block = |size: f64, x: f64| format!(r#"{{"type":"solid","shape":"box","dx":{size},"dy":10,"dz":10,"at":{{"origin":[{x},0,0]}},"mode":"new_body"}}"#);
    let less = |v: &Value, drop: &[&str]| match v {
        Value::Obj(items) => Value::Obj(items.iter().filter(|(k, _)| !drop.contains(&k.as_str())).cloned().collect()),
        other => other.clone(),
    };
    let left_out = ["volume", "area", "volume_note"];
    // A summary without what's to be left out, and what that was.
    let split = |full: &str| {
        let full = json::parse(full).unwrap();
        let solid = full.get("solid").unwrap().clone();
        let bodies = full.get("bodies").and_then(Value::as_array).map(<[Value]>::to_vec);
        let Value::Obj(items) = &full else { panic!() };
        let rest = items.iter().map(|(k, v)| {
            let v = match k.as_str() {
                "solid" => less(v, &left_out),
                "bodies" => Value::Arr(v.as_array().unwrap().iter().map(|b| less(b, &left_out)).collect()),
                _ => v.clone(),
            };
            (k.clone(), v)
        });
        let rest = Value::Obj(rest.collect());
        let Value::Obj(solid) = solid else { panic!() };
        let mut mass: Vec<(String, Value)> = solid.into_iter().filter(|(k, _)| left_out.contains(&k.as_str())).collect();
        if let Some(bodies) = bodies {
            let each = bodies.iter().map(|b| Value::obj(["body", "volume", "area"].map(|k| (k, b.get(k).unwrap().clone())).to_vec()));
            mass.push(("bodies".into(), Value::Arr(each.collect())));
        }
        (rest.to_pretty(), Value::Obj(mass).to_pretty())
    };

    c.ok("feature_add", &format!(r#"{{"feature":{}}}"#, block(10.0, 0.0)));
    for two in [false, true] {
        if two {
            c.ok("feature_add", &format!(r#"{{"feature":{}}}"#, block(20.0, 50.0)));
        }
        let (rest, mass) = split(&c.ok("rebuild", "{}"));
        assert_eq!(c.ok("rebuild", r#"{"mass":true}"#), c.ok("rebuild", "{}"));
        assert_eq!(c.ok("rebuild", r#"{"mass":false}"#), rest);
        assert_eq!(c.ok("mass_properties", "{}"), mass);
        assert_eq!(mass.contains("bodies"), two);

        // The same after an edit and after opening, where every feature is built anew.
        let edit = |size: f64, more: &str| format!(r#"{{"id":1,"feature":{}{more}}}"#, block(size, 0.0));
        let without = c.ok("feature_edit", &edit(12.0, r#","mass":false"#));
        assert!(!without.contains("volume") && !without.contains("area") && without.contains("bounds_max"), "{without}");
        let after = c.ok("mass_properties", "{}");
        assert_eq!(after, split(&c.ok("rebuild", "{}")).1);
        assert_ne!(after, mass);
        c.ok("document_save", r#"{"path":"mass.coreshape"}"#);
        c.ok("document_new", "{}");
        let opened = c.ok("document_open", r#"{"path":"mass.coreshape","mass":false}"#);
        assert_eq!(c.ok("mass_properties", "{}"), after);
        c.ok("document_new", "{}");
        assert_eq!(split(&c.ok("document_open", r#"{"path":"mass.coreshape"}"#)).0, opened);

        // A wrong value changes nothing.
        assert!(c.refused("feature_edit", &edit(30.0, r#","mass":"no""#)).contains("true or false"));
        assert_eq!(c.ok("mass_properties", "{}"), after);
        c.ok("feature_edit", &edit(10.0, ""));
    }
    // An earlier state's, which is what was last built.
    c.ok("rebuild", r#"{"upto":0,"mass":false}"#);
    let earlier = json::parse(&c.ok("mass_properties", "{}")).unwrap();
    assert!((earlier.get("volume").and_then(Value::as_f64).unwrap() - 1000.0).abs() < 1e-6 && earlier.get("bodies").is_none());
    // For several changes together it goes beside them.
    let step = format!(r#"{{"steps":[{{"tool":"feature_edit","args":{{"id":1,"feature":{},"mass":false}}}}]}}"#, block(11.0, 0.0));
    assert!(c.refused("document_edit", &step).contains("beside"));
    c.ok("document_new", "{}");
    assert!(c.refused("mass_properties", "{}").contains("no solid"));
}

#[test]
fn several_bodies_can_be_made_chosen_listed_and_exported() {
    let dir = folder("bodies");
    let mut c = Client::start(&dir);
    let block = |x: f64, extra: &str| format!(r#"{{"feature":{{"type":"solid","shape":"box","dx":10,"dy":10,"dz":10,"at":{{"origin":[{x},0,0]}},"mode":"new_body"{extra}}}}}"#);
    c.ok("feature_add", &block(0.0, ""));
    c.ok("feature_add", &block(50.0, ""));

    let bodies = json::parse(&c.ok("bodies_list", "{}")).unwrap();
    let list = bodies.as_array().unwrap();
    assert_eq!(list.len(), 2);
    assert_eq!(list[0].get("body").unwrap().as_str(), Some("f1"));
    assert_eq!(list[1].get("body").unwrap().as_str(), Some("f2"));
    assert_eq!(list[1].get("volume").unwrap().as_f64(), Some(1000.0));

    // A feature acts on all it reaches, and it can list them.
    let cut = |x: f64, extra: &str| format!(r#"{{"feature":{{"type":"solid","shape":"cylinder","radius":1,"height":20,"at":{{"origin":[{x},5,-5]}},"mode":"remove"{extra}}}}}"#);
    c.ok("feature_add", &cut(55.0, ""));
    c.ok("feature_add", &cut(5.0, r#","bodies":["f1"]"#));
    let bodies = json::parse(&c.ok("bodies_list", "{}")).unwrap();
    let hole = 10.0 * std::f64::consts::PI;
    for b in bodies.as_array().unwrap() {
        assert!((b.get("volume").unwrap().as_f64().unwrap() - (1000.0 - hole)).abs() < 1e-6);
    }
    // A body it can't have leaves nothing behind.
    let before = c.ok("features_list", "{}");
    assert!(c.refused("feature_add", &cut(5.0, r#","bodies":["f9"]"#)).contains("f9"));
    assert!(c.refused("feature_add", &cut(5.0, r#","bodies":["nine"]"#)).contains("nine"));
    assert_eq!(c.ok("features_list", "{}"), before);
    // Editing keeps the choice unless it says otherwise.
    c.ok("feature_edit", &format!(r#"{{"id":4,{}"#, &cut(5.5, "")[1..]));
    assert!(c.ok("document_show", "{}").contains(r#""bodies""#));
    c.ok("feature_edit", &format!(r#"{{"id":4,{}"#, &cut(5.0, r#","bodies":[]"#)[1..]));
    assert!(!c.ok("document_show", "{}").contains(r#""bodies""#));
    assert!(c.refused("feature_edit", &format!(r#"{{"id":4,{}"#, &cut(5.0, r#","bodies":["f9"]"#)[1..])).contains("f9"));
    c.ok("feature_edit", &format!(r#"{{"id":4,{}"#, &cut(5.0, r#","bodies":["f1"]"#)[1..]));

    // Moving, joining and deleting parts, through the same tools.
    c.ok("feature_add", r#"{"feature":{"type":"transform","bodies":["f2"],"motion":{"type":"translate","by":[1,0,0]}}}"#);
    let moved = json::parse(&c.ok("bodies_list", "{}")).unwrap();
    assert!((moved.as_array().unwrap()[1].get("box_min").unwrap().as_array().unwrap()[0].as_f64().unwrap() - 51.0).abs() < 1e-3);
    c.ok("feature_add", r#"{"feature":{"type":"transform","bodies":["f2"],"motion":{"type":"translate","by":[-1,0,0]},"copy":false}}"#);
    // An app's own data, kept as it is.
    c.ok("app_set", r#"{"id":1,"app":{"color":"amber"}}"#);
    assert!(c.ok("document_show", "{}").contains("amber"));

    // The lists say whose each thing is, and can stick to one.
    let faces = json::parse(&c.ok("faces_list", "{}")).unwrap();
    let all = faces.as_array().unwrap();
    assert!(all.iter().any(|f| f.get("body").and_then(Value::as_str) == Some("f1")));
    assert!(all.iter().any(|f| f.get("body").and_then(Value::as_str) == Some("f2")));
    let one = json::parse(&c.ok("faces_list", r#"{"body":"f2"}"#)).unwrap();
    assert!(!one.as_array().unwrap().is_empty() && one.as_array().unwrap().len() < all.len());
    assert!(one.as_array().unwrap().iter().all(|f| f.get("body").and_then(Value::as_str) == Some("f2")));
    let edges = json::parse(&c.ok("edges_list", r#"{"body":"f1"}"#)).unwrap();
    assert!(edges.as_array().unwrap().iter().all(|e| e.get("body").and_then(Value::as_str) == Some("f1")));
    assert!(c.refused("faces_list", r#"{"body":"f7"}"#).contains("f1, f2"));

    // A rebuild's summary tells them apart.
    let summary = json::parse(&c.ok("rebuild", "{}")).unwrap();
    assert_eq!(summary.get("bodies").unwrap().as_array().unwrap().len(), 2);

    // A STEP file has both, or the one asked for, and pictures show them.
    let both = c.ok("export", r#"{"format":"step"}"#);
    assert_eq!(both.matches("MANIFOLD_SOLID_BREP").count(), 2);
    let single = c.ok("export", r#"{"format":"step","body":"f2"}"#);
    assert_eq!(single.matches("MANIFOLD_SOLID_BREP").count(), 1);
    for args in [r#"{}"#, r#"{"body":"f2"}"#, r#"{"colors":"bodies"}"#, r#"{"colors":"plain"}"#] {
        let (_, failed) = c.call("render", args);
        assert!(!failed, "{args}");
    }
    assert!(c.refused("render", r#"{"colors":"tartan"}"#).contains("bodies"));
}

#[test]
fn a_document_with_one_body_lists_as_it_did() {
    let dir = folder("one_body");
    let mut c = Client::start(&dir);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":10,"dy":10,"dz":10}}"#);
    let faces = c.ok("faces_list", "{}");
    assert!(!faces.contains("\"body\""), "{faces}");
    let summary = json::parse(&c.ok("rebuild", "{}")).unwrap();
    assert!(summary.get("bodies").is_none());
    let bodies = json::parse(&c.ok("bodies_list", "{}")).unwrap();
    assert_eq!(bodies.as_array().unwrap().len(), 1);
}

// ----- Assemblies -----

fn parsed(text: &str) -> Value {
    json::parse(text).unwrap_or_else(|e| panic!("{e}: {text}"))
}

fn numbers(v: &Value) -> Vec<f64> {
    v.as_array().unwrap().iter().map(|n| n.as_f64().unwrap()).collect()
}

/// Where an instance's frame is, from an assembly's state.
fn origin_of(state: &Value, name: &str) -> Vec<f64> {
    let list = state.get("instances").and_then(Value::as_array).unwrap();
    let it = list.iter().find(|i| i.get("name").and_then(Value::as_str) == Some(name)).unwrap_or_else(|| panic!("no {name} in {}", state.to_text()));
    numbers(it.get("at").unwrap().get("origin").unwrap())
}

fn near(got: Vec<f64>, want: [f64; 3]) {
    assert!(got.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-6), "{got:?} isn't {want:?}");
}

fn mate_value(state: &Value, mate: f64, dof: &str) -> f64 {
    let list = state.get("mates").and_then(Value::as_array).unwrap();
    let it = list.iter().find(|m| m.get("id").and_then(Value::as_f64) == Some(mate)).unwrap();
    it.get("values").unwrap().get(dof).and_then(Value::as_f64).unwrap()
}

fn id_of(state: &Value) -> f64 {
    state.get("id").and_then(Value::as_f64).unwrap()
}

/// A plate of height `h`, and a pin, and an assembly with one of each mated by a revolute on the plate's top face.
fn plate_and_pin(c: &mut Client) -> (f64, f64) {
    c.ok("parameter_set", r#"{"name":"h","value":10}"#);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":40,"dy":40,"dz":"h","mode":"new_body"}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"cylinder","radius":3,"height":20,"mode":"new_body"}}"#);
    c.ok("tab_new", r#"{"type":"assembly"}"#);
    let plate = id_of(&parsed(&c.ok("instance_add", r#"{"part":"f1","fixed":true,"name":"Plate"}"#)));
    let pin = id_of(&parsed(&c.ok("instance_add", r#"{"part":"f2","name":"Pin"}"#)));
    (plate, pin)
}

#[test]
fn an_assembly_can_be_built_moved_and_kept_through_the_tools() {
    let dir = folder("assembly");
    let mut c = Client::start(&dir);
    let (plate, pin) = plate_and_pin(&mut c);
    let tabs = parsed(&c.ok("tab_list", "{}"));
    let tabs = tabs.as_array().unwrap();
    assert_eq!(tabs.len(), 2);
    assert_eq!(tabs[1].get("selected").and_then(Value::as_bool), Some(true));

    // The places on offer on the plate's top, ready to use.
    let places = parsed(&c.ok("connector_candidates", &format!(r#"{{"instance":{plate},"face":"f1:end"}}"#)));
    let places = places.as_array().unwrap();
    assert_eq!(places.len(), 9);
    assert_eq!(numbers(places[0].get("at").unwrap().get("origin").unwrap()), vec![20.0, 20.0, 10.0]);
    let on_plate = places[0].get("on").unwrap().to_text();

    // The pin's end, on the plate. The first end moves, and two faces need flip to lie against each other.
    let answer = parsed(&c.ok("mate_add", &format!(r#"{{"type":"revolute","a":{{"instance":{pin},"on":{{"face":"f2:start"}}}},"b":{{"instance":{plate},"on":{on_plate}}},"flip":true}}"#)));
    let mate = id_of(&answer);
    near(origin_of(&answer, "Pin"), [20.0, 20.0, 10.0]);
    assert_eq!(answer.get("freedom").and_then(Value::as_f64), Some(1.0));

    // It turns, and keeps count.
    let turned = parsed(&c.ok("mate_set_value", &format!(r#"{{"id":{mate},"dof":"angle","value":400}}"#)));
    assert!((turned.get("reached").and_then(Value::as_f64).unwrap() - 400.0).abs() < 1e-5, "{}", turned.to_text());
    assert!((mate_value(&turned, mate, "angle") - 400.0).abs() < 1e-5);
    let dragged = parsed(&c.ok("assembly_drag", &format!(r#"{{"instance":{pin},"point":[3,0,0],"to":[20,23,10]}}"#)));
    assert!(dragged.get("remaining").and_then(Value::as_f64).unwrap() < 1e-5, "{}", dragged.to_text());

    // A taller plate, in the Part Studio, brings the pin up with it.
    c.ok("parameter_set", r#"{"name":"h","value":25}"#);
    let state = parsed(&c.ok("assembly_solve", "{}"));
    near(origin_of(&state, "Pin"), [20.0, 20.0, 25.0]);
    assert!(state.get("problems").is_none());

    // Touching parts are no distance apart.
    let near_ones = parsed(&c.ok("distance_check", &format!(r#"{{"a":{pin},"b":{plate}}}"#)));
    let list = near_ones.get("distances").unwrap().as_array().unwrap();
    assert_eq!((list.len(), list[0].get("distance").and_then(Value::as_f64)), (1, Some(0.0)), "{}", near_ones.to_text());
    assert!(c.call("distance_check", "{}").1, "all pairs need a cutoff");
    assert!(c.call("distance_check", &format!(r#"{{"a":{pin},"b":{pin}}}"#)).1);

    // Touching isn't interference, and two of the same part are one line of a bill of materials.
    let check = parsed(&c.ok("interference_check", "{}"));
    assert!(check.get("interferences").unwrap().as_array().unwrap().is_empty(), "{}", check.to_text());
    c.ok("instance_add", r#"{"part":"f2","name":"Spare","at":{"origin":[5,5,20]}}"#);
    let bom = parsed(&c.ok("bom", "{}"));
    let rows = bom.as_array().unwrap();
    assert_eq!(rows.len(), 2);
    assert_eq!(rows[1].get("count").and_then(Value::as_f64), Some(2.0));
    let check = parsed(&c.ok("interference_check", "{}"));
    let found = check.get("interferences").unwrap().as_array().unwrap();
    assert_eq!(found.len(), 1, "{}", check.to_text());
    // The spare is in the plate for 5 of its height.
    let want = std::f64::consts::PI * 9.0 * 5.0;
    assert!((found[0].get("volume").and_then(Value::as_f64).unwrap() - want).abs() < 1e-5);

    // Drawn, and written as an assembly, with each part once.
    let (content, failed) = c.call("render", r#"{"width":200,"height":150}"#);
    assert!(!failed);
    assert!(content.iter().any(|x| x.get("type").and_then(Value::as_str) == Some("image")));
    let step = c.ok("export", r#"{"format":"step"}"#);
    assert_eq!(step.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE").count(), 3);
    assert_eq!(step.matches("MANIFOLD_SOLID_BREP").count(), 2);

    // Saved and opened again, everything's there and the same.
    c.ok("document_save", r#"{"path":"joint.coreshape"}"#);
    c.ok("document_new", "{}");
    assert_eq!(parsed(&c.ok("tab_list", "{}")).as_array().unwrap().len(), 1);
    c.ok("document_open", r#"{"path":"joint.coreshape"}"#);
    assert_eq!(parsed(&c.ok("tab_list", "{}")).as_array().unwrap().len(), 2);
    let state = parsed(&c.ok("assembly_solve", r#"{"tab":2}"#));
    near(origin_of(&state, "Pin"), [20.0, 20.0, 25.0]);
    // Dragged from 400 degrees to the nearest place that gets there, a turn and a quarter.
    assert!((mate_value(&state, mate, "angle") - 450.0).abs() < 1e-5, "{}", state.to_text());
    let shown = c.ok("project_show", "{}");
    assert!(shown.contains("coreshape-project"));
}

#[test]
fn the_part_studio_tools_still_work_with_an_assembly_selected() {
    let dir = folder("assembly_studio");
    let mut c = Client::start(&dir);
    plate_and_pin(&mut c);
    // Features go to the Part Studio, and bodies are the Part Studio's.
    let added = c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":1,"dy":1,"dz":1,"at":{"origin":[100,0,0]},"mode":"new_body"}}"#);
    assert!(added.contains("\"id\": 3"), "{added}");
    assert_eq!(parsed(&c.ok("bodies_list", "{}")).as_array().unwrap().len(), 3);
    assert!(parsed(&c.ok("faces_list", r#"{"body":"f3"}"#)).as_array().is_some());
    // A second Part Studio has its own features, and the first is still there when it comes back.
    c.ok("tab_new", r#"{"type":"part_studio","name":"Other"}"#);
    assert!(c.refused("bodies_list", "{}").contains("no solid"));
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":2,"dy":2,"dz":2,"mode":"new_body"}}"#);
    assert_eq!(parsed(&c.ok("bodies_list", "{}")).as_array().unwrap().len(), 1);
    c.ok("tab_select", r#"{"tab":1}"#);
    assert_eq!(parsed(&c.ok("bodies_list", "{}")).as_array().unwrap().len(), 3);
    // An instance from the other Part Studio, by its tab, whichever is being worked on.
    c.ok("tab_select", r#"{"tab":2}"#);
    let state = parsed(&c.ok("instance_add", r#"{"part":"f1","studio":3,"name":"From the other"}"#));
    assert!(state.get("instances").unwrap().as_array().unwrap().iter().any(|i| i.get("tab").and_then(Value::as_f64) == Some(3.0)));
    // The file goes on being a plain document only as long as that's all there is.
    let saved = c.ok("export", r#"{"format":"coreshape"}"#);
    assert!(saved.contains("coreshape-project"));
}

#[test]
fn a_project_of_one_part_studio_stays_a_plain_document_through_the_tools() {
    let dir = folder("assembly_plain");
    let mut c = Client::start(&dir);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":1,"dy":1,"dz":1}}"#);
    let shown = c.ok("export", r#"{"format":"coreshape"}"#);
    assert!(shown.contains("coreshape-document") && !shown.contains("coreshape-project"));
    assert_eq!(shown, c.ok("document_show", "{}"));
    c.ok("document_save", r#"{"path":"plain.coreshape"}"#);
    assert_eq!(std::fs::read_to_string(dir.join("plain.coreshape")).unwrap(), shown);
    c.ok("document_open", r#"{"path":"plain.coreshape"}"#);
    assert_eq!(c.ok("document_show", "{}"), shown);
}

#[test]
fn assembly_tools_refuse_what_cant_be_done_and_say_why() {
    let dir = folder("assembly_refused");
    let mut c = Client::start(&dir);
    assert!(c.refused("assembly_solve", "{}").contains("no assembly is selected"));
    assert!(c.refused("mate_add", r#"{"type":"revolute","a":1,"b":2}"#).contains("no assembly is selected"));
    let (plate, pin) = plate_and_pin(&mut c);
    assert!(c.refused("instance_add", r#"{"part":"f9"}"#).contains("no part f9"));
    assert!(c.refused("instance_add", "{}").contains("part"));
    assert!(c.refused("instance_add", r#"{"assembly":1}"#).contains("Part Studio"));
    // It can't go in itself, and it's not kept for trying.
    assert!(c.refused("instance_add", r#"{"assembly":2}"#).contains("inside itself"));
    assert_eq!(parsed(&c.ok("assembly_solve", "{}")).get("instances").unwrap().as_array().unwrap().len(), 2);

    assert!(c.refused("connector_add", &format!(r#"{{"instance":{pin},"on":{{"face":"f9:end"}}}}"#)).contains("f9:end"));
    assert!(c.refused("connector_add", r#"{"instance":77,"on":{"face":"f1:end"}}"#).contains("77"));
    assert!(c.refused("connector_candidates", &format!(r#"{{"instance":{pin},"face":"nonsense"}}"#)).contains("nonsense"));
    assert!(c.refused("connector_candidates", &format!(r#"{{"instance":{pin}}}"#)).contains("face"));

    let a = format!(r#"{{"instance":{plate},"on":{{"face":"f1:end"}}}}"#);
    let b = format!(r#"{{"instance":{pin},"on":{{"face":"f2:start"}}}}"#);
    assert!(c.refused("mate_add", &format!(r#"{{"type":"welded","a":{a},"b":{b}}}"#)).contains("welded"));
    assert!(c.refused("mate_add", &format!(r#"{{"type":"revolute","a":{a}}}"#)).contains("\"b\""));
    assert!(c.refused("mate_add", &format!(r#"{{"type":"revolute","a":{a},"b":{a}}}"#)).contains("different instances"));
    assert!(c.refused("mate_add", &format!(r#"{{"type":"revolute","a":{a},"b":{b},"limits":[{{"dof":"z","min":0,"max":1}}]}}"#)).contains("no motion along z"));
    assert!(c.refused("mate_add", &format!(r#"{{"type":"revolute","a":{a},"b":{b},"limits":[{{"dof":"angle","min":5,"max":1}}]}}"#)).contains("more than"));
    // None of those left a connector behind.
    let shown = parsed(&c.ok("project_show", "{}"));
    let tabs = shown.get("tabs").unwrap().as_array().unwrap();
    assert!(tabs[1].get("assembly").unwrap().get("connectors").unwrap().as_array().unwrap().is_empty());

    let made = parsed(&c.ok("mate_add", &format!(r#"{{"type":"revolute","a":{b},"b":{a},"flip":true}}"#)));
    let mate = id_of(&made);
    assert!(c.refused("mate_set_value", &format!(r#"{{"id":{mate},"dof":"z","value":1}}"#)).contains("can't move along z"));
    assert!(c.refused("mate_set_value", r#"{"id":99,"dof":"angle","value":1}"#).contains("99"));
    assert!(c.refused("relation_add", &format!(r#"{{"type":"gear","ratio":1,"a":{mate},"b":99}}"#)).contains("99"));
    assert!(c.refused("relation_add", &format!(r#"{{"type":"gear","a":{mate},"b":{mate}}}"#)).contains("ratio"));
    assert!(c.refused("group_add", &format!(r#"{{"instances":[{plate}]}}"#)).contains("at least two"));
    assert!(c.refused("instance_edit", &format!(r#"{{"id":{pin},"locked":true}}"#)).contains("only a sub-assembly"));
    assert!(c.refused("assembly_drag", &format!(r#"{{"instance":{pin}}}"#)).contains("to"));
    assert!(c.refused("assembly_drag", r#"{"instance":77,"to":[1,2,3]}"#).contains("77"));
    let connector = shown_connector(&mut c);
    assert!(c.refused("connector_delete", &format!(r#"{{"id":{connector}}}"#)).contains("used by"));

    // A Part Studio in use stays, and the last one has to stay anyway.
    assert!(c.refused("tab_delete", r#"{"tab":1}"#).contains("Part Studio"));
    c.ok("tab_new", r#"{"type":"part_studio"}"#);
    assert!(c.refused("tab_delete", r#"{"tab":1}"#).contains("instances from it"));
    assert!(c.refused("tab_select", r#"{"tab":99}"#).contains("99"));

    // A bad file brings nothing in.
    let before = parsed(&c.ok("tab_list", "{}")).as_array().unwrap().len();
    assert!(!c.refused("assembly_import_step", r#"{"text":"not a file"}"#).is_empty());
    assert_eq!(parsed(&c.ok("tab_list", "{}")).as_array().unwrap().len(), before);
}

fn shown_connector(c: &mut Client) -> f64 {
    let shown = parsed(&c.ok("project_show", "{}"));
    let tab = shown.get("tabs").unwrap().as_array().unwrap().iter().find(|t| t.get("assembly").is_some()).unwrap().clone();
    tab.get("assembly").unwrap().get("connectors").unwrap().as_array().unwrap()[0].get("id").and_then(Value::as_f64).unwrap()
}

#[test]
fn a_failing_mate_and_a_missing_part_come_back_as_state_and_not_as_errors() {
    let dir = folder("assembly_failing");
    let mut c = Client::start(&dir);
    let (plate, pin) = plate_and_pin(&mut c);
    c.ok("instance_edit", &format!(r#"{{"id":{pin},"fixed":true,"at":{{"origin":[100,0,0]}}}}"#));
    let a = format!(r#"{{"instance":{plate},"on":{{"face":"f1:end"}}}}"#);
    let b = format!(r#"{{"instance":{pin},"on":{{"face":"f2:start"}}}}"#);
    // Both fixed, and nowhere near: it's kept, and it's named.
    let answer = parsed(&c.ok("mate_add", &format!(r#"{{"type":"fastened","a":{a},"b":{b}}}"#)));
    let mate = answer.get("mates").unwrap().as_array().unwrap()[0].clone();
    assert!(mate.get("failing").and_then(Value::as_str).is_some(), "{}", answer.to_text());
    // Let go, it's met.
    let answer = parsed(&c.ok("instance_edit", &format!(r#"{{"id":{pin},"fixed":false}}"#)));
    assert!(answer.get("mates").unwrap().as_array().unwrap()[0].get("failing").is_none(), "{}", answer.to_text());
    // Its part suppressed in the Part Studio, what's left still comes back, saying what's wrong.
    c.ok("feature_suppress", r#"{"id":2,"suppressed":true}"#);
    let answer = parsed(&c.ok("assembly_solve", "{}"));
    assert_eq!(answer.get("instances").unwrap().as_array().unwrap().len(), 1);
    assert!(answer.get("problems").unwrap().as_array().unwrap()[0].as_str().unwrap().contains("Pin"));
    assert!(answer.get("mates").unwrap().as_array().unwrap()[0].get("failing").is_some());
}

#[test]
fn a_step_assembly_comes_in_as_tabs_through_the_tools() {
    let dir = folder("assembly_import");
    let mut c = Client::start(&dir);
    let (_, pin) = plate_and_pin(&mut c);
    c.ok("instance_edit", &format!(r#"{{"id":{pin},"at":{{"origin":[1,2,3]}}}}"#));
    c.ok("instance_add", r#"{"part":"f2","at":{"origin":[20,0,0]}}"#);
    c.ok("export", r#"{"format":"step","path":"three.step"}"#);
    c.ok("document_new", "{}");
    let state = parsed(&c.ok("assembly_import_step", r#"{"path":"three.step","name":"Three"}"#));
    let list = state.get("instances").unwrap().as_array().unwrap();
    assert_eq!(list.len(), 3);
    assert_eq!(state.get("freedom").and_then(Value::as_f64), Some(0.0));
    near(numbers(list[1].get("at").unwrap().get("origin").unwrap()), [1.0, 2.0, 3.0]);
    let tabs = parsed(&c.ok("tab_list", "{}"));
    let tabs = tabs.as_array().unwrap();
    assert_eq!(tabs.len(), 3);
    assert_eq!(tabs[1].get("name").and_then(Value::as_str), Some("Three"));
    assert_eq!(tabs[2].get("selected").and_then(Value::as_bool), Some(true));
    // Its parts are there to work on, once.
    c.ok("tab_select", r#"{"tab":2}"#);
    assert_eq!(parsed(&c.ok("bodies_list", "{}")).as_array().unwrap().len(), 2);
}

#[test]
fn a_sub_assembly_can_be_added_locked_and_reached_into_through_the_tools() {
    let dir = folder("assembly_sub");
    let mut c = Client::start(&dir);
    let (plate, pin) = plate_and_pin(&mut c);
    c.ok("mate_add", &format!(r#"{{"type":"revolute","a":{{"instance":{pin},"on":{{"face":"f2:start"}}}},"b":{{"instance":{plate},"on":{{"face":"f1:end"}}}},"flip":true}}"#));
    c.ok("tab_new", r#"{"type":"assembly","name":"Top"}"#);
    let sub = id_of(&parsed(&c.ok("instance_add", r#"{"assembly":2,"at":{"origin":[0,0,100]}}"#)));
    let state = parsed(&c.ok("assembly_solve", "{}"));
    assert_eq!(state.get("instances").unwrap().as_array().unwrap().len(), 2);
    // Six for the base, which isn't fixed up here, and one for the turn.
    assert_eq!(state.get("freedom").and_then(Value::as_f64), Some(7.0));
    let state = parsed(&c.ok("instance_edit", &format!(r#"{{"id":{sub},"locked":true}}"#)));
    assert_eq!(state.get("freedom").and_then(Value::as_f64), Some(6.0));
    near(origin_of(&state, "Pin"), [20.0, 20.0, 110.0]);
    let state = parsed(&c.ok("instance_edit", &format!(r#"{{"id":{sub},"locked":false,"fixed":true}}"#)));
    assert_eq!(state.get("freedom").and_then(Value::as_f64), Some(0.0));
    // A connector reaching in has to get as far as a part.
    assert!(c.refused("connector_add", &format!(r#"{{"instance":{sub},"on":{{"face":"f1:end"}}}}"#)).contains("go all the way down"));
    c.ok("connector_add", &format!(r#"{{"instance":[{sub},{pin}],"on":{{"face":"f2:end"}}}}"#));
}

// ----- Extrude ends, and what an app shows -----

#[test]
fn an_extrude_takes_regions_and_ends_through_the_tools() {
    let dir = folder("extrude_ends");
    let mut c = Client::start(&dir);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":100,"dy":100,"dz":2,"at":{"origin":[0,0,30]},"mode":"new_body"}}"#);
    let sketch = r#"{"format":"coreshape-sketch","version":1,"next_entity":3,"next_constraint":1,"entities":[{"id":1,"type":"circle","center":[20,20],"radius":5},{"id":2,"type":"circle","center":[60,20],"radius":3}],"constraints":[]}"#;
    let regions = parsed(&c.ok("sketch_arrangement", &format!(r#"{{"sketch":{sketch}}}"#)));
    let regions = regions.get("regions").unwrap().as_array().unwrap().to_vec();
    assert_eq!(regions.len(), 2);
    let id = |r: &Value| r.get("id").and_then(Value::as_str).unwrap().to_string();
    let area = |r: &Value| r.get("area").and_then(Value::as_f64).unwrap();
    let big = regions.iter().find(|r| area(r) > 50.0).map(id).unwrap();
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"constrained_sketch","plane":{{"origin":[0,0,0]}},"sketch":{sketch}}}}}"#));
    // One region, to the plate above, without a copy of the sketch.
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"extrude","sketch":2,"regions":["{big}"],"end":{{"type":"up_to_face","face":"f1:start"}},"mode":"new_body"}}}}"#));
    let bodies = parsed(&c.ok("bodies_list", "{}"));
    let want = std::f64::consts::PI * 25.0 * 30.0;
    assert!((bodies.as_array().unwrap()[1].get("volume").and_then(Value::as_f64).unwrap() - want).abs() < 1e-5, "{}", bodies.to_text());
    // A region that isn't there comes back as that feature failing, saying what is.
    let added = c.ok("feature_add", r#"{"feature":{"type":"extrude","sketch":2,"regions":["r0000000000ab"],"length":1,"mode":"new_body"}}"#);
    assert!(added.contains("r0000000000ab") && added.contains(&big), "{added}");
    // A bad end is refused outright, as it's not something a rebuild would ever get past.
    assert!(c.refused("feature_add", r#"{"feature":{"type":"extrude","sketch":2,"end":"sideways","mode":"new_body"}}"#).contains("sideways"));
}

#[test]
fn a_face_cut_after_its_sketch_closes_regions_through_the_tools() {
    let mut c = Client::start(&folder("imprint_here"));
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":40,"dy":30,"dz":5,"mode":"new_body"}}"#);
    let sketch = r#"{"format":"coreshape-sketch","version":1,"next_entity":2,"next_constraint":1,"entities":[{"id":1,"type":"line","start":[20,0],"end":[20,30]}],"constraints":[]}"#;
    let plane = r#"{"origin":[0,0,5],"on_face":"f1:end"}"#;
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"constrained_sketch","plane":{plane},"sketch":{sketch}}}}}"#));
    // A slot across the line, 10 wide.
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":60,"dy":10,"dz":9,"at":{"origin":[-10,10,-2]},"mode":"remove"}}"#);
    let ask = |context: &str, imprint: &str| format!(r#"{{"sketch":{sketch},"context":{{"plane":{plane},"position":1{context}}}{imprint}}}"#);
    let on_face = |v: &Value| {
        let mut all: Vec<(f64, String)> = v.get("regions").unwrap().as_array().unwrap().iter().filter(|r| r.get("off_face").is_none()).map(|r| (r.get("area").and_then(Value::as_f64).unwrap(), r.get("id").unwrap().as_str().unwrap().to_string())).collect();
        all.sort_by(|a, b| a.0.total_cmp(&b.0));
        all
    };
    let yes = r#","imprint":true"#;
    let areas = |v: &Value| on_face(v).iter().map(|r| r.0.round()).collect::<Vec<f64>>();
    assert_eq!(areas(&parsed(&c.ok("sketch_arrangement", &ask("", yes)))), [600.0; 2]);
    assert_eq!(areas(&parsed(&c.ok("sketch_arrangement", &ask(r#","edges_at":2"#, yes)))), [600.0; 2]);
    let here = parsed(&c.ok("sketch_arrangement", &ask(r#","edges_at":3"#, yes)));
    assert_eq!(areas(&here), [200.0; 4]);
    // It says nothing without the face's edges, and to no other tool.
    assert!(c.refused("sketch_arrangement", &ask(r#","edges_at":3"#, "")).contains("edges_at"));
    assert!(c.refused("sketch_regions", &ask(r#","edges_at":3"#, "")).contains("edges_at"));
    assert!(c.refused("sketch_arrangement", &ask(r#","edges_at":0"#, yes)).contains("isn't before the sketch"));
    for (_, id) in on_face(&here) {
        c.ok("feature_add", &format!(r#"{{"feature":{{"type":"extrude","regions":[{{"sketch":2,"region":"{id}","imprint":"here"}}],"length":2,"mode":"new_body"}}}}"#));
        let bodies = parsed(&c.ok("bodies_list", "{}"));
        let last = bodies.as_array().unwrap().last().unwrap();
        assert!((last.get("volume").and_then(Value::as_f64).unwrap() - 400.0).abs() < 1e-9, "{}", bodies.to_text());
    }
}

#[test]
fn a_chamfer_with_two_distances_through_the_tools() {
    let mut c = Client::start(&folder("chamfer_two"));
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":40,"dy":30,"dz":20,"mode":"new_body"}}"#);
    let edge = r#""edges":{"between":["f1:end","f1:side.0"]}"#;
    let sides = parsed(&c.ok("chamfer_sides", &format!("{{{edge}}}")));
    let one = &sides.as_array().unwrap()[0];
    let face = |v: &Value, key: &str| v.get(key).unwrap().get("name").unwrap().as_str().unwrap().to_string();
    assert_eq!((face(one, "distance"), face(one, "distance2")), ("f1:end".to_string(), "f1:side.0".to_string()));
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"chamfer",{edge},"distance":5,"distance2":3,"flip":true}}}}"#));
    let bodies = parsed(&c.ok("bodies_list", "{}"));
    let volume = bodies.as_array().unwrap()[0].get("volume").and_then(Value::as_f64).unwrap();
    assert!((volume - 23700.0).abs() < 1e-6, "{volume}");
    // For the one that's there, as it finds the model.
    let sides = parsed(&c.ok("chamfer_sides", &format!(r#"{{{edge},"flip":true,"before":2}}"#)));
    assert_eq!(face(&sides.as_array().unwrap()[0], "distance"), "f1:side.0");
    assert!(c.refused("chamfer_sides", "{}").contains("edges"));
}

#[test]
fn a_faces_edges_close_regions_through_the_tools() {
    let mut c = Client::start(&folder("imprint"));
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":40,"dy":30,"dz":5,"mode":"new_body"}}"#);
    // A line from edge to edge, and one along part of an edge.
    let sketch = r#"{"format":"coreshape-sketch","version":1,"next_entity":3,"next_constraint":1,"entities":[{"id":1,"type":"line","start":[10,0],"end":[10,30]},{"id":2,"type":"line","start":[20,0],"end":[30,0]}],"constraints":[]}"#;
    let plane = r#"{"origin":[0,0,5],"on_face":"f1:end"}"#;
    let ask = |extra: &str| format!(r#"{{"sketch":{sketch}{extra}}}"#);
    let context = format!(r#","context":{{"plane":{plane},"position":1}}"#);
    let count = |v: &Value| v.get("regions").unwrap().as_array().unwrap().len();
    assert_eq!(count(&parsed(&c.ok("sketch_arrangement", &ask(&context)))), 0);
    assert_eq!(count(&parsed(&c.ok("sketch_arrangement", &ask(&format!(r#"{context},"imprint":false"#))))), 0);
    assert!(c.refused("sketch_arrangement", &ask(r#","imprint":true"#)).contains("context"));
    assert!(c.refused("sketch_arrangement", &ask(r#","imprint":true,"context":{"plane":{"origin":[0,0,5]}}"#)).contains("on_face"));
    let found = parsed(&c.ok("sketch_arrangement", &ask(&format!(r#"{context},"imprint":true"#))));
    assert_eq!(count(&found), 2);
    let regions = found.get("regions").unwrap().as_array().unwrap();
    let area = |r: &Value| r.get("area").and_then(Value::as_f64).unwrap();
    let small = regions.iter().find(|r| (area(r) - 300.0).abs() < 1e-9).unwrap();
    let large = regions.iter().find(|r| (area(r) - 900.0).abs() < 1e-9).unwrap();
    for r in [small, large] {
        assert_eq!(r.get("imprint"), Some(&Value::Bool(true)));
        assert!(r.get("face_only").is_none() && r.get("off_face").is_none());
        // Each piece is of an entity or of an edge, and never both.
        assert!(r.get("outer").unwrap().as_array().unwrap().iter().all(|s| s.get("entity").is_some() != s.get("edge").is_some()));
    }
    let entities = |r: &Value| r.get("outer").unwrap().as_array().unwrap().iter().filter_map(|s| s.get("entity").and_then(Value::as_f64)).collect::<Vec<f64>>();
    assert_eq!(entities(small), [1.0]);
    let mut on_large = entities(large);
    on_large.sort_by(f64::total_cmp);
    assert_eq!(on_large, [1.0, 2.0]);
    // The selections are as edges_list gives them.
    let listed: Vec<String> = parsed(&c.ok("edges_list", "{}")).as_array().unwrap().iter().map(|e| e.get("select").unwrap().to_text()).collect();
    for s in small.get("outer").unwrap().as_array().unwrap() {
        assert!(s.get("edge").is_none_or(|e| listed.contains(&e.to_text())), "{}", s.to_text());
    }
    // Picked, built, and still so in the document.
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"constrained_sketch","plane":{plane},"sketch":{sketch}}}}}"#));
    let id = small.get("id").and_then(Value::as_str).unwrap();
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"extrude","regions":[{{"sketch":2,"region":"{id}","imprint":true}}],"length":2,"mode":"new_body"}}}}"#));
    let bodies = parsed(&c.ok("bodies_list", "{}"));
    assert!((bodies.as_array().unwrap()[1].get("volume").and_then(Value::as_f64).unwrap() - 600.0).abs() < 1e-9, "{}", bodies.to_text());
    let shown = parsed(&c.ok("document_show", "{}")).to_text();
    assert!(shown.contains("\"imprint\"") && shown.contains(id), "{shown}");
    // Without the flag it isn't one of the sketch's own.
    let added = c.ok("feature_add", &format!(r#"{{"feature":{{"type":"extrude","sketch":2,"regions":["{id}"],"length":2,"mode":"new_body"}}}}"#));
    assert!(added.contains(id) && added.contains("isn't in"), "{added}");
}

#[test]
fn another_sketchs_line_cuts_regions_through_the_tools() {
    let mut c = Client::start(&folder("regions_with"));
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":40,"dy":30,"dz":5,"mode":"new_body"}}"#);
    let line = |id: u32, a: [i32; 2], b: [i32; 2]| format!(r#"{{"format":"coreshape-sketch","version":1,"next_entity":9,"next_constraint":1,"entities":[{{"id":{id},"type":"line","start":[{},{}],"end":[{},{}]}}],"constraints":[]}}"#, a[0], a[1], b[0], b[1]);
    let plane = r#"{"origin":[0,0,5],"on_face":"f1:end"}"#;
    // The sketch is f2, with a level line, and f3 after it has an upright one, by its own number 7.
    let (own, other) = (line(1, [0, 10], [40, 10]), line(7, [25, -2], [25, 32]));
    for sketch in [&own, &other] {
        c.ok("feature_add", &format!(r#"{{"feature":{{"type":"constrained_sketch","plane":{plane},"sketch":{sketch}}}}}"#));
    }
    let ask = |context: &str, imprint: &str| format!(r#"{{"sketch":{own},"context":{{"plane":{plane},"position":1{context}}}{imprint}}}"#);
    let yes = r#","imprint":true"#;
    let count = |v: &Value| v.get("regions").unwrap().as_array().unwrap().len();
    let found = parsed(&c.ok("sketch_arrangement", &ask(r#","with":[3]"#, yes)));
    assert_eq!(count(&found), 4);
    assert_eq!(found, parsed(&c.ok("sketch_arrangement", &ask(r#","with":[3,3],"edges_at":3"#, yes))), "nothing in between has changed the face");
    // Without the edges the two lines close nothing, and without the other sketch it's as it was.
    assert_eq!(count(&parsed(&c.ok("sketch_arrangement", &ask(r#","with":[3]"#, "")))), 0);
    assert_eq!(parsed(&c.ok("sketch_arrangement", &ask(r#","with":[]"#, yes))), parsed(&c.ok("sketch_arrangement", &ask("", yes))));
    // Every segment says what it's of: an entity of this sketch, one of another, or an edge.
    let area = |r: &Value| r.get("area").and_then(Value::as_f64).unwrap();
    let small = found.get("regions").unwrap().as_array().unwrap().iter().find(|r| (area(r) - 150.0).abs() < 1e-9).unwrap().clone();
    let segs: Vec<Value> = small.get("outer").unwrap().as_array().unwrap().to_vec();
    let of = |s: &Value| (s.get("entity").and_then(Value::as_f64), s.get("sketch").and_then(Value::as_f64), s.get("edge").is_some());
    let mut kinds: Vec<_> = segs.iter().map(of).collect();
    kinds.sort_by(|a, b| a.partial_cmp(b).unwrap());
    assert_eq!(kinds, [(None, None, true), (None, None, true), (Some(1.0), None, false), (Some(7.0), Some(3.0), false)]);
    // Picked as it says, by its id and by a point.
    let id = small.get("id").and_then(Value::as_str).unwrap();
    for by in [format!(r#""region":"{id}""#), r#""inside":[30,5]"#.to_string()] {
        for imprint in ["true", "\"here\""] {
            c.ok("feature_add", &format!(r#"{{"feature":{{"type":"extrude","regions":[{{"sketch":2,{by},"imprint":{imprint},"with":[3]}}],"length":2,"mode":"new_body"}}}}"#));
            let bodies = parsed(&c.ok("bodies_list", "{}"));
            let last = bodies.as_array().unwrap().last().unwrap();
            assert!((last.get("volume").and_then(Value::as_f64).unwrap() - 300.0).abs() < 1e-9, "{}", bodies.to_text());
        }
    }
    assert!(c.ok("faces_list", "{}").contains("f4:sketch_wall.0[f3:side.7]"));
    // What's wrong is said by the sketch.
    assert!(c.refused("feature_delete", r#"{"id":3}"#).contains("f4"));
    assert!(c.refused("sketch_arrangement", &ask(r#","with":[2]"#, yes)).contains("the sketch f2 is in its own"));
    assert!(c.refused("sketch_arrangement", &ask(r#","with":[1]"#, yes)).contains("f1 in \"with\""));
    assert!(c.refused("sketch_arrangement", &ask(r#","with":[88]"#, yes)).contains("f88"));
    assert!(c.refused("sketch_arrangement", &ask(r#","with":3"#, yes)).contains("must be a list"));
    assert!(c.refused("sketch_arrangement", &ask(r#","with":[3],"edges_at":2"#, yes)).contains("the sketch f3 doesn't come before"));
    assert!(c.refused("sketch_regions", &ask(r#","with":[3]"#, "")).contains("with"));
}

#[test]
fn faces_and_edges_say_what_a_tool_needs_to_pick_them() {
    let dir = folder("axis");
    let mut c = Client::start(&dir);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"cylinder","radius":5,"height":20,"at":{"origin":[1,2,3],"z":[0,0,1]},"mode":"new_body"}}"#);
    let faces = parsed(&c.ok("faces_list", "{}"));
    let list = faces.as_array().unwrap();
    let round = list.iter().find(|f| f.get("surface").and_then(Value::as_str) == Some("cylinder")).unwrap();
    let axis = round.get("axis").unwrap_or_else(|| panic!("{}", round.to_text()));
    near(numbers(axis.get("direction").unwrap()), [0.0, 0.0, 1.0]);
    near(numbers(axis.get("point").unwrap()), [1.0, 2.0, 3.0]);
    assert!(list.iter().find(|f| f.get("surface").and_then(Value::as_str) == Some("plane")).unwrap().get("axis").is_none());

    c.ok("document_new", "{}");
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"cone","r0":10,"r1":5,"height":10,"mode":"new_body"}}"#);
    let faces = parsed(&c.ok("faces_list", "{}"));
    let cone = faces.as_array().unwrap().iter().find(|f| f.get("surface").and_then(Value::as_str) == Some("cone")).unwrap().clone();
    let axis = cone.get("axis").unwrap();
    assert!((numbers(axis.get("direction").unwrap())[2].abs() - 1.0).abs() < 1e-9);
    assert!((cone.get("half_angle").and_then(Value::as_f64).unwrap() - 26.565051).abs() < 1e-5, "{}", cone.to_text());

    // A cylinder's rim has two vertices on the same faces, so naming one of them takes a place too, and that place works.
    c.ok("document_new", "{}");
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"cylinder","radius":5,"height":20,"mode":"new_body"}}"#);
    let edges = parsed(&c.ok("edges_list", "{}"));
    let on_rim = edges.as_array().unwrap().iter().find(|e| numbers(e.get("start").unwrap())[2] == 20.0 && numbers(e.get("end").unwrap())[2] == 20.0).unwrap().clone();
    let vertex = on_rim.get("end_vertex").unwrap().clone();
    assert!(vertex.get("near").is_some(), "{}", vertex.to_text());
    let sketch = r#"{"format":"coreshape-sketch","version":1,"next_entity":2,"next_constraint":1,"entities":[{"id":1,"type":"circle","center":[100,0],"radius":5}],"constraints":[]}"#;
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"constrained_sketch","plane":{{"origin":[0,0,0]}},"sketch":{sketch}}}}}"#));
    let answer = c.ok("feature_add", &format!(r#"{{"feature":{{"type":"extrude","sketch":2,"end":{{"type":"up_to_vertex","vertex":{}}},"mode":"new_body"}}}}"#, vertex.to_text()));
    assert!(!answer.contains("failed"), "{answer}");

    // An edge's ends are named so that an extrude can go up to them.
    c.ok("document_new", "{}");
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":10,"dy":20,"dz":30,"mode":"new_body"}}"#);
    let edges = parsed(&c.ok("edges_list", "{}"));
    let edge = edges.as_array().unwrap().iter().find(|e| numbers(e.get("end").unwrap())[2] == 30.0 && numbers(e.get("start").unwrap())[2] == 30.0).unwrap().clone();
    let vertex = edge.get("end_vertex").unwrap().to_text();
    let height = numbers(edge.get("end").unwrap())[2];
    assert_eq!(edge.get("end_vertex").unwrap().get("faces").unwrap().as_array().unwrap().len(), 3);
    let sketch = r#"{"format":"coreshape-sketch","version":1,"next_entity":2,"next_constraint":1,"entities":[{"id":1,"type":"circle","center":[100,0],"radius":5}],"constraints":[]}"#;
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"constrained_sketch","plane":{{"origin":[0,0,0]}},"sketch":{sketch}}}}}"#));
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"extrude","sketch":2,"end":{{"type":"up_to_vertex","vertex":{vertex}}},"mode":"new_body"}}}}"#));
    let bodies = parsed(&c.ok("bodies_list", "{}"));
    let want = std::f64::consts::PI * 25.0 * height;
    assert!((bodies.as_array().unwrap()[1].get("volume").and_then(Value::as_f64).unwrap() - want).abs() < 1e-5, "{}", bodies.to_text());
}

/// Two free blocks' worth of an assembly: the first fixed, and connectors at each one's corner.
fn two_blocks(c: &mut Client) -> (f64, f64, f64, f64) {
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":10,"dy":10,"dz":10,"mode":"new_body"}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":10,"dy":10,"dz":10,"at":{"origin":[50,0,0]},"mode":"new_body"}}"#);
    c.ok("tab_new", r#"{"type":"assembly"}"#);
    let a = id_of(&parsed(&c.ok("instance_add", r#"{"part":"f1","fixed":true,"name":"A"}"#)));
    let b = id_of(&parsed(&c.ok("instance_add", r#"{"part":"f2","name":"B"}"#)));
    let frame = r#"{"frame":{"origin":[0,0,0]}}"#;
    let ca = id_of(&parsed(&c.ok("connector_add", &format!(r#"{{"instance":{a},"on":{frame}}}"#))));
    let frame_b = r#"{"frame":{"origin":[50,0,0]}}"#;
    let cb = id_of(&parsed(&c.ok("connector_add", &format!(r#"{{"instance":{b},"on":{frame_b}}}"#))));
    (a, b, ca, cb)
}

/// An instance's frame, by name, as origin, z and x.
fn frame_of(state: &Value, name: &str) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let list = state.get("instances").and_then(Value::as_array).unwrap();
    let it = list.iter().find(|i| i.get("name").and_then(Value::as_str) == Some(name)).unwrap_or_else(|| panic!("no {name} in {}", state.to_text()));
    let at = it.get("at").unwrap();
    (numbers(at.get("origin").unwrap()), numbers(at.get("z").unwrap()), numbers(at.get("x").unwrap()))
}

fn freedom_of(state: &Value) -> f64 {
    state.get("freedom").and_then(Value::as_f64).unwrap()
}

fn shown_assembly(c: &mut Client) -> Value {
    let shown = parsed(&c.ok("project_show", "{}"));
    shown.get("tabs").unwrap().as_array().unwrap().iter().find(|t| t.get("assembly").is_some()).unwrap().get("assembly").unwrap().clone()
}

#[test]
fn a_connectors_adjustments_do_what_they_say_through_the_tools() {
    let dir = folder("connector_adjust");
    let mut c = Client::start(&dir);
    let (a, _, ca, _) = two_blocks(&mut c);
    // Moved along its own axes, turned by degrees and by quarter turns, then flipped.
    let made = parsed(&c.ok("connector_add", &format!(r#"{{"instance":{a},"on":{{"frame":{{"origin":[1,2,3]}}}},"offset":[1,0,0]}}"#)));
    near(numbers(made.get("at").unwrap().get("origin").unwrap()), [2.0, 2.0, 3.0]);
    let made = parsed(&c.ok("connector_add", &format!(r#"{{"instance":{a},"on":{{"frame":{{"origin":[0,0,0]}}}},"rotation":90}}"#)));
    near(numbers(made.get("at").unwrap().get("x").unwrap()), [0.0, 1.0, 0.0]);
    let made = parsed(&c.ok("connector_add", &format!(r#"{{"instance":{a},"on":{{"frame":{{"origin":[0,0,0]}}}},"quarter_turns":2}}"#)));
    near(numbers(made.get("at").unwrap().get("x").unwrap()), [-1.0, 0.0, 0.0]);
    let made = parsed(&c.ok("connector_add", &format!(r#"{{"instance":{a},"on":{{"frame":{{"origin":[0,0,0]}}}},"flip":true}}"#)));
    near(numbers(made.get("at").unwrap().get("z").unwrap()), [0.0, 0.0, -1.0]);
    let spare = id_of(&made);

    // Edited, the saved form has each of them.
    c.ok("connector_edit", &format!(r#"{{"id":{ca},"offset":[4,5,6],"rotation":30,"flip":true,"quarter_turns":1}}"#));
    let shown = shown_assembly(&mut c);
    let list = shown.get("connectors").unwrap().as_array().unwrap();
    let it = list.iter().find(|k| k.get("id").and_then(Value::as_f64) == Some(ca)).unwrap();
    assert_eq!(numbers(it.get("offset").unwrap()), vec![4.0, 5.0, 6.0]);
    assert_eq!(it.get("rotation").and_then(Value::as_f64), Some(30.0));
    assert_eq!(it.get("flip").and_then(Value::as_bool), Some(true));
    assert_eq!(it.get("quarter_turns").and_then(Value::as_f64), Some(1.0));
    // Edited to somewhere else altogether, by a place it can check.
    c.ok("connector_edit", &format!(r#"{{"id":{ca},"on":{{"face":"f1:end"}}}}"#));
    let shown = shown_assembly(&mut c);
    let list = shown.get("connectors").unwrap().as_array().unwrap();
    let it = list.iter().find(|k| k.get("id").and_then(Value::as_f64) == Some(ca)).unwrap();
    assert_eq!(it.get("on").unwrap().get("face").and_then(Value::as_str), Some("f1:end"));
    assert!(c.refused("connector_edit", &format!(r#"{{"id":{ca},"on":{{"face":"f9:end"}}}}"#)).contains("f9:end"));
    assert!(c.refused("connector_edit", r#"{"id":999,"rotation":1}"#).contains("999"));
    // One that nothing uses can go, and then it's gone.
    c.ok("connector_delete", &format!(r#"{{"id":{spare}}}"#));
    assert!(c.refused("connector_delete", &format!(r#"{{"id":{spare}}}"#)).contains("no connector"));
}

#[test]
fn a_mates_adjustments_and_edits_do_what_they_say_through_the_tools() {
    let dir = folder("mate_adjust");
    let mut c = Client::start(&dir);
    let (a, b, ca, cb) = two_blocks(&mut c);
    let made = parsed(&c.ok("mate_add", &format!(r#"{{"type":"fastened","a":{ca},"b":{cb},"name":"Held","offset":[1,2,3]}}"#)));
    let m = id_of(&made);
    assert_eq!(freedom_of(&made), 0.0);
    // Its connector was at x = 50 on the part, so that's the instance's frame less 50.
    near(frame_of(&made, "B").0, [-49.0, 2.0, 3.0]);
    let list = made.get("mates").unwrap().as_array().unwrap();
    assert_eq!(list[0].get("name").and_then(Value::as_str), Some("Held"));

    let edit = |c: &mut Client, fields: &str| parsed(&c.ok("mate_edit", &format!(r#"{{"id":{m},{fields}}}"#)));
    let state = edit(&mut c, r#""offset":[0,0,0]"#);
    near(frame_of(&state, "B").0, [-50.0, 0.0, 0.0]);
    let state = edit(&mut c, r#""rotation":90"#);
    near(frame_of(&state, "B").2, [0.0, 1.0, 0.0]);
    // A quarter turn the other way, on the second end, undoes that.
    let state = edit(&mut c, r#""quarter_turns":1"#);
    near(frame_of(&state, "B").2, [1.0, 0.0, 0.0]);
    let state = edit(&mut c, r#""rotation":0,"quarter_turns":0,"flip":true"#);
    near(frame_of(&state, "B").1, [0.0, 0.0, -1.0]);
    let state = edit(&mut c, r#""flip":false,"name":"Renamed""#);
    let list = state.get("mates").unwrap().as_array().unwrap();
    assert_eq!(list[0].get("name").and_then(Value::as_str), Some("Renamed"));

    // Another kind of mate, and limits on it.
    let state = edit(&mut c, r#""type":"revolute","limits":[{"dof":"angle","min":-10,"max":20}]"#);
    assert_eq!(freedom_of(&state), 1.0);
    let state = parsed(&c.ok("mate_set_value", &format!(r#"{{"id":{m},"dof":"angle","value":90}}"#)));
    assert!((state.get("reached").and_then(Value::as_f64).unwrap() - 20.0).abs() < 0.01, "{}", state.to_text());
    assert!(c.refused("mate_edit", &format!(r#"{{"id":{m},"type":"welded"}}"#)).contains("welded"));

    // Suppressed, it says nothing about where the part goes, and the instance is as free as any.
    let state = edit(&mut c, r#""suppressed":true"#);
    assert_eq!(freedom_of(&state), 6.0);
    assert_eq!(state.get("mates").unwrap().as_array().unwrap()[0].get("suppressed").and_then(Value::as_bool), Some(true));
    let state = edit(&mut c, r#""suppressed":false"#);
    assert_eq!(freedom_of(&state), 1.0);

    // Deleted, it takes a connector made only for it, and leaves those made on their own.
    let inline = parsed(&c.ok("mate_add", &format!(r#"{{"type":"planar","a":{{"instance":{b},"on":{{"face":"f2:start"}}}},"b":{{"instance":{a},"on":{{"face":"f1:end"}}}},"flip":true}}"#)));
    let second = id_of(&inline);
    assert_eq!(shown_assembly(&mut c).get("connectors").unwrap().as_array().unwrap().len(), 4);
    let state = parsed(&c.ok("mate_delete", &format!(r#"{{"id":{second}}}"#)));
    assert_eq!(state.get("mates").unwrap().as_array().unwrap().len(), 1);
    assert_eq!(shown_assembly(&mut c).get("connectors").unwrap().as_array().unwrap().len(), 2);
    assert!(c.refused("mate_delete", &format!(r#"{{"id":{second}}}"#)).contains("no mate"));
}

#[test]
fn instances_can_be_edited_and_deleted_through_the_tools() {
    let dir = folder("instance_edit");
    let mut c = Client::start(&dir);
    let (a, b, ca, cb) = two_blocks(&mut c);
    let state = parsed(&c.ok("instance_edit", &format!(r#"{{"id":{b},"name":"Other","at":{{"origin":[7,8,9]}}}}"#)));
    near(frame_of(&state, "Other").0, [7.0, 8.0, 9.0]);
    // Fixed, it doesn't go anywhere when a mate pulls on it, and that's what fails.
    c.ok("instance_edit", &format!(r#"{{"id":{b},"fixed":true}}"#));
    let state = parsed(&c.ok("mate_add", &format!(r#"{{"type":"fastened","a":{cb},"b":{ca}}}"#)));
    near(frame_of(&state, "Other").0, [7.0, 8.0, 9.0]);
    assert!(state.get("mates").unwrap().as_array().unwrap()[0].get("failing").is_some(), "{}", state.to_text());
    let state = parsed(&c.ok("instance_edit", &format!(r#"{{"id":{b},"fixed":false}}"#)));
    assert!(state.get("mates").unwrap().as_array().unwrap()[0].get("failing").is_none());
    // Suppressed, it isn't there, and its mate says so.
    let state = parsed(&c.ok("instance_edit", &format!(r#"{{"id":{b},"suppressed":true}}"#)));
    assert_eq!(state.get("instances").unwrap().as_array().unwrap().len(), 1);
    assert!(state.get("mates").unwrap().as_array().unwrap()[0].get("failing").is_some());
    let state = parsed(&c.ok("instance_edit", &format!(r#"{{"id":{b},"suppressed":false}}"#)));
    assert_eq!(state.get("instances").unwrap().as_array().unwrap().len(), 2);
    // A name for one from a part's maker, numbered among its copies.
    let state = parsed(&c.ok("instance_add", r#"{"part":"f2"}"#));
    let names: Vec<String> = state.get("instances").unwrap().as_array().unwrap().iter().map(|i| i.get("name").and_then(Value::as_str).unwrap().to_string()).collect();
    assert!(names.iter().any(|n| n.ends_with("<2>")), "{names:?}");
    // Deleted, its mates go too.
    let state = parsed(&c.ok("instance_delete", &format!(r#"{{"id":{b}}}"#)));
    assert!(state.get("mates").unwrap().as_array().unwrap().is_empty());
    assert!(c.refused("instance_delete", &format!(r#"{{"id":{b}}}"#)).contains("no instance"));
    assert!(c.refused("instance_edit", &format!(r#"{{"id":{b},"fixed":true}}"#)).contains("no instance"));
    let _ = a;
}

#[test]
fn groups_and_relations_go_through_the_tools() {
    let dir = folder("groups");
    let mut c = Client::start(&dir);
    let (a, b, ca, cb) = two_blocks(&mut c);
    let third = id_of(&parsed(&c.ok("instance_add", r#"{"part":"f2","name":"C","at":{"origin":[0,50,0]}}"#)));
    // Grouped, two free parts count as one, in six ways rather than twelve.
    let state = parsed(&c.ok("assembly_solve", "{}"));
    assert_eq!(freedom_of(&state), 12.0);
    let group = parsed(&c.ok("group_add", &format!(r#"{{"instances":[{b},[{third}]]}}"#)));
    assert_eq!(freedom_of(&group), 6.0);
    let state = parsed(&c.ok("group_delete", &format!(r#"{{"id":{}}}"#, id_of(&group))));
    assert_eq!(freedom_of(&state), 12.0);
    assert!(c.refused("group_delete", &format!(r#"{{"id":{}}}"#, id_of(&group))).contains("no group"));

    // Two turning parts, geared. Adding it moves nothing, and from then on they go by the ratio.
    let ground = format!(r#"{{"frame":{{"origin":[100,0,0]}}}}"#);
    let second = id_of(&parsed(&c.ok("connector_add", &format!(r#"{{"instance":{a},"on":{ground}}}"#))));
    let cc = id_of(&parsed(&c.ok("connector_add", &format!(r#"{{"instance":{third},"on":{{"frame":{{"origin":[0,0,0]}}}}}}"#))));
    let m1 = id_of(&parsed(&c.ok("mate_add", &format!(r#"{{"type":"revolute","a":{cb},"b":{ca}}}"#))));
    let m2 = id_of(&parsed(&c.ok("mate_add", &format!(r#"{{"type":"revolute","a":{cc},"b":{second}}}"#))));
    c.ok("mate_set_value", &format!(r#"{{"id":{m1},"dof":"angle","value":10}}"#));
    let geared = parsed(&c.ok("relation_add", &format!(r#"{{"type":"gear","ratio":3,"a":{m1},"b":{m2}}}"#)));
    assert!((mate_value(&geared, m1, "angle") - 10.0).abs() < 1e-5, "{}", geared.to_text());
    assert!(mate_value(&geared, m2, "angle").abs() < 1e-5, "{}", geared.to_text());
    assert_eq!(freedom_of(&geared), 1.0);
    let state = parsed(&c.ok("mate_set_value", &format!(r#"{{"id":{m1},"dof":"angle","value":20}}"#)));
    assert!((mate_value(&state, m2, "angle") - 30.0).abs() < 1e-4, "{}", state.to_text());
    // Taken off, they're free of each other.
    let state = parsed(&c.ok("relation_delete", &format!(r#"{{"id":{}}}"#, id_of(&geared))));
    assert_eq!(freedom_of(&state), 2.0);
    assert!(c.refused("relation_delete", &format!(r#"{{"id":{}}}"#, id_of(&geared))).contains("no relation"));
    // The other way round.
    let backward = parsed(&c.ok("relation_add", &format!(r#"{{"type":"gear","ratio":3,"a":{m1},"b":{m2},"reverse":true}}"#)));
    let was = mate_value(&backward, m2, "angle");
    let state = parsed(&c.ok("mate_set_value", &format!(r#"{{"id":{m1},"dof":"angle","value":30}}"#)));
    assert!((mate_value(&state, m2, "angle") - (was - 30.0)).abs() < 1e-4, "{}", state.to_text());
    // A screw is on one mate, named once.
    c.ok("mate_delete", &format!(r#"{{"id":{m2}}}"#));
    c.ok("mate_edit", &format!(r#"{{"id":{m1},"type":"cylindrical"}}"#));
    let screw = parsed(&c.ok("relation_add", &format!(r#"{{"type":"screw","lead":2,"a":{m1}}}"#)));
    let start = mate_value(&screw, m1, "z");
    let state = parsed(&c.ok("mate_set_value", &format!(r#"{{"id":{m1},"dof":"angle","value":390}}"#)));
    let turned = mate_value(&state, m1, "angle") - mate_value(&screw, m1, "angle");
    assert!((mate_value(&state, m1, "z") - start - turned / 360.0 * 2.0).abs() < 1e-4, "{}", state.to_text());
}

#[test]
fn tabs_can_be_renamed_deleted_and_moved_between_through_the_tools() {
    let dir = folder("tabs");
    let mut c = Client::start(&dir);
    let shown = parsed(&c.ok("tab_rename", r#"{"tab":1,"name":"Parts"}"#));
    assert_eq!(shown.as_array().unwrap()[0].get("name").and_then(Value::as_str), Some("Parts"));
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":1,"dy":1,"dz":1,"mode":"new_body"}}"#);
    // Deleting the Part Studio being worked on puts it on another, whose features are its own.
    c.ok("tab_new", r#"{"type":"part_studio","name":"Second"}"#);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":2,"dy":2,"dz":2,"mode":"new_body"},"name":"Mine"}"#);
    let shown = parsed(&c.ok("tab_delete", r#"{"tab":2}"#));
    let list = shown.as_array().unwrap();
    assert_eq!(list.len(), 1);
    assert_eq!(list[0].get("selected").and_then(Value::as_bool), Some(true));
    let bodies = parsed(&c.ok("bodies_list", "{}"));
    assert_eq!(bodies.as_array().unwrap()[0].get("volume").and_then(Value::as_f64), Some(1.0));
    // Deleting the selected assembly goes back to the Part Studio.
    c.ok("tab_new", r#"{"type":"assembly"}"#);
    let shown = parsed(&c.ok("tab_delete", r#"{"tab":3}"#));
    assert_eq!(shown.as_array().unwrap()[0].get("selected").and_then(Value::as_bool), Some(true));
    assert!(c.refused("assembly_solve", "{}").contains("no assembly is selected"));
    assert!(c.refused("tab_new", r#"{"type":"drawing"}"#).contains("drawing"));
    assert!(c.refused("tab_rename", r#"{"tab":9,"name":"x"}"#).contains("9"));
    assert!(c.refused("tab_delete", r#"{"tab":9}"#).contains("9"));
    // The tools take an assembly by its tab, whichever is selected.
    c.ok("tab_new", r#"{"type":"assembly","name":"Named"}"#);
    c.ok("tab_select", r#"{"tab":1}"#);
    assert_eq!(parsed(&c.ok("assembly_solve", r#"{"tab":4}"#)).get("tab").and_then(Value::as_f64), Some(4.0));
    assert_eq!(parsed(&c.ok("bom", r#"{"tab":4}"#)).as_array().unwrap().len(), 0);
    assert!(parsed(&c.ok("interference_check", r#"{"tab":4}"#)).get("interferences").unwrap().as_array().unwrap().is_empty());
    assert!(c.refused("assembly_solve", r#"{"tab":1}"#).contains("Part Studio"));
    let shown = parsed(&c.ok("tab_list", "{}"));
    let names: Vec<&str> = shown.as_array().unwrap().iter().map(|t| t.get("name").and_then(Value::as_str).unwrap()).collect();
    assert_eq!(names, vec!["Parts", "Named"]);
}

#[test]
fn a_whole_pose_an_edge_and_a_view_of_one_part_go_through_the_tools() {
    let dir = folder("assembly_more");
    let mut c = Client::start(&dir);
    let (_, b, _, _) = two_blocks(&mut c);
    // A whole new pose.
    let state = parsed(&c.ok("assembly_drag", &format!(r#"{{"instance":{b},"pose":{{"origin":[1,2,3],"z":[1,0,0],"x":[0,1,0]}}}}"#)));
    let (origin, z, x) = frame_of(&state, "B");
    near(origin, [1.0, 2.0, 3.0]);
    near(z, [1.0, 0.0, 0.0]);
    near(x, [0.0, 1.0, 0.0]);
    // With no point given, it's the part's own origin that goes there.
    let state = parsed(&c.ok("assembly_drag", &format!(r#"{{"instance":{b},"to":[4,5,6]}}"#)));
    near(frame_of(&state, "B").0, [4.0, 5.0, 6.0]);
    assert!(c.refused("assembly_drag", &format!(r#"{{"instance":{b},"to":[1,2]}}"#)).contains("three numbers"));
    assert!(c.refused("assembly_drag", &format!(r#"{{"instance":{b},"to":[1,2,3],"pose":{{}}}}"#)).contains("either"));

    // The places on an edge, in where the assembly has the part.
    let edges = parsed(&c.ok("edges_list", r#"{"body":"f2"}"#));
    assert!(!edges.as_array().unwrap().is_empty());
    let faces = parsed(&c.ok("faces_list", r#"{"body":"f2"}"#));
    let find = |wanted: &[f64; 3]| {
        let list = faces.as_array().unwrap();
        let hit = list.iter().find(|f| numbers(f.get("normal").unwrap()).iter().zip(wanted).all(|(a, b)| (a - b).abs() < 1e-9)).expect("a face that way");
        hit.get("key").and_then(Value::as_str).unwrap().to_string()
    };
    let (top, side) = (find(&[0.0, 0.0, 1.0]), find(&[1.0, 0.0, 0.0]));
    let places = parsed(&c.ok("connector_candidates", &format!(r#"{{"instance":{b},"edge":["{top}","{side}"]}}"#)));
    let list = places.as_array().unwrap();
    assert_eq!(list.len(), 3, "{}", places.to_text());
    assert_eq!(list[0].get("label").and_then(Value::as_str), Some("middle"));
    // Its middle: at (60, 5, 10) on the part, whose x, y and z axes now point along Y, Z and X, from (4, 5, 6).
    near(numbers(list[0].get("at").unwrap().get("origin").unwrap()), [4.0 + 10.0, 5.0 + 60.0, 6.0 + 5.0]);
    let on = list[0].get("on").unwrap().to_text();
    c.ok("connector_add", &format!(r#"{{"instance":{b},"on":{on}}}"#));
    assert!(c.refused("connector_candidates", &format!(r#"{{"instance":{b},"edge":["{top}","{top}x"]}}"#)).contains("x"));

    // An STL of it all, and one part on its own, by name, though an assembly's selected.
    c.ok("export", r#"{"format":"stl","path":"all.stl"}"#);
    c.ok("export", r#"{"format":"stl","path":"one.stl","body":"f2"}"#);
    let (all, one) = (std::fs::metadata(dir.join("all.stl")).unwrap().len(), std::fs::metadata(dir.join("one.stl")).unwrap().len());
    assert_eq!(one, 84 + 12 * 50);
    assert_eq!(all, 84 + 24 * 50);
    // A part's STEP on its own is the plain kind, and the whole is an assembly.
    assert!(!c.ok("export", r#"{"format":"step","body":"f2"}"#).contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE"));
    assert!(c.ok("export", r#"{"format":"step"}"#).contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE"));
    // With nothing in it, it says so.
    c.ok("tab_new", r#"{"type":"assembly"}"#);
    assert!(c.refused("render", "{}").contains("no parts in this assembly"));
    assert!(c.refused("export", r#"{"format":"stl","path":"none.stl"}"#).contains("no parts in this assembly"));
}

#[test]
fn a_session_gives_an_app_the_parts_and_where_they_go() {
    let dir = folder("assembly_session");
    let mut s = coreshape_mcp::Session::new(dir.clone());
    let call = |s: &mut coreshape_mcp::Session, name: &str, args: &str| {
        let answer = s.call_safely(name, &json::parse(args).unwrap());
        assert_eq!(answer.get("isError").and_then(Value::as_bool), Some(false), "{name}: {}", answer.to_text());
    };
    assert!(s.solved().unwrap_err().contains("no assembly is selected"));
    call(&mut s, "feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":2,"dy":3,"dz":4,"mode":"new_body"}}"#);
    let studio = s.active_tab();
    call(&mut s, "tab_new", r#"{"type":"assembly"}"#);
    assert_ne!(s.active_tab(), studio);
    call(&mut s, "instance_add", r#"{"part":"f1","at":{"origin":[10,0,0]}}"#);
    let solved = s.solved().unwrap();
    assert_eq!(solved.placed.len(), 1);
    assert_eq!(solved.placed[0].at.origin.x, 10.0);
    assert_eq!(solved.placed[0].body.faces.len(), 6);
    // Everything's there to be got at, and the Part Studio being worked on is in its place among the tabs for that.
    let bodies = s.with_project(|p| p.studio_mut(studio).unwrap().rebuild(None).bodies.len());
    assert_eq!(bodies, 1);
    assert_eq!(s.document().features().len(), 1);
    // A panic inside doesn't lose it.
    let lost = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.with_project(|_| panic!("on purpose"))));
    assert!(lost.is_err());
    assert_eq!(s.document().features().len(), 1);
    assert_eq!(s.with_project(|p| p.studio_mut(studio).unwrap().features().len()), 1);
}

#[test]
fn a_file_of_nothing_but_assemblies_still_has_a_part_studio_to_work_on() {
    let dir = folder("assembly_only");
    let mut c = Client::start(&dir);
    let text = r#"{"format":"coreshape-project","version":1,"next_id":5,"tabs":[{"id":4,"name":"Alone","type":"assembly","assembly":{"instances":[],"connectors":[],"mates":[]}}]}"#;
    c.ok("document_open", &format!(r#"{{"text":{}}}"#, Value::str(text).to_text()));
    let tabs = parsed(&c.ok("tab_list", "{}"));
    let list = tabs.as_array().unwrap();
    assert_eq!(list.len(), 2);
    assert!(list.iter().any(|t| t.get("type").and_then(Value::as_str) == Some("part_studio")));
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":1,"dy":1,"dz":1,"mode":"new_body"}}"#);
    assert_eq!(parsed(&c.ok("bodies_list", "{}")).as_array().unwrap().len(), 1);
}

#[test]
fn what_fails_in_a_sub_assembly_shows_above_it() {
    let dir = folder("assembly_sub_failing");
    let mut c = Client::start(&dir);
    let (_, b, ca, cb) = two_blocks(&mut c);
    // Two fixed parts in a tab, with a mate that can't be met there.
    c.ok("instance_edit", &format!(r#"{{"id":{b},"fixed":true,"at":{{"origin":[300,0,0]}}}}"#));
    c.ok("mate_add", &format!(r#"{{"type":"fastened","a":{ca},"b":{cb}}}"#));
    c.ok("tab_new", r#"{"type":"assembly","name":"Top"}"#);
    let sub = id_of(&parsed(&c.ok("instance_add", r#"{"assembly":2,"fixed":true}"#)));
    let state = parsed(&c.ok("assembly_solve", "{}"));
    let failing = state.get("failing_in_sub_assemblies").unwrap_or_else(|| panic!("{}", state.to_text())).as_array().unwrap();
    assert_eq!(failing.len(), 1, "{}", state.to_text());
    assert!(failing[0].get("failing").and_then(Value::as_str).unwrap().contains("sub-assembly"));
    // Locked, it's that tab's own business, and nothing's wrong up here.
    let state = parsed(&c.ok("instance_edit", &format!(r#"{{"id":{sub},"locked":true}}"#)));
    assert!(state.get("failing_in_sub_assemblies").is_none(), "{}", state.to_text());
}

#[test]
fn a_relation_that_cant_be_met_is_named() {
    let dir = folder("assembly_relation_failing");
    let mut c = Client::start(&dir);
    let (a, b, ca, cb) = two_blocks(&mut c);
    let cc = id_of(&parsed(&c.ok("connector_add", &format!(r#"{{"instance":{a},"on":{{"frame":{{"origin":[0,0,0]}}}}}}"#))));
    let m1 = id_of(&parsed(&c.ok("mate_add", &format!(r#"{{"type":"revolute","a":{cb},"b":{ca},"limits":[{{"dof":"angle","min":-5,"max":5}}]}}"#))));
    let third = id_of(&parsed(&c.ok("instance_add", r#"{"part":"f2","name":"C"}"#)));
    let cd = id_of(&parsed(&c.ok("connector_add", &format!(r#"{{"instance":{third},"on":{{"frame":{{"origin":[50,0,0]}}}}}}"#))));
    let m2 = id_of(&parsed(&c.ok("mate_add", &format!(r#"{{"type":"revolute","a":{cd},"b":{cc}}}"#))));
    let tied = parsed(&c.ok("relation_add", &format!(r#"{{"type":"gear","ratio":1,"a":{m1},"b":{m2}}}"#)));
    let r = id_of(&tied);
    // Its limit stops the first, so through the gear, the second can't get where it's told.
    let state = parsed(&c.ok("mate_set_value", &format!(r#"{{"id":{m2},"dof":"angle","value":90}}"#)));
    assert!(state.get("reached").and_then(Value::as_f64).unwrap() <= 5.0 + 1e-3, "{}", state.to_text());
    // Fixing the second where it isn't what the gear says makes it impossible, and that's what's named.
    c.ok("instance_edit", &format!(r#"{{"id":{third},"at":{{"origin":[0,-50,0],"z":[0,0,1],"x":[0,1,0]}},"fixed":true}}"#));
    c.ok("instance_edit", &format!(r#"{{"id":{b},"fixed":true}}"#));
    let state = parsed(&c.ok("assembly_solve", "{}"));
    let named = state.get("failing_relations").unwrap_or_else(|| panic!("{}", state.to_text())).as_array().unwrap();
    assert_eq!(named[0].as_f64(), Some(r));
}

#[test]
fn the_first_end_of_a_new_mate_is_what_moves_through_the_tools() {
    let dir = folder("assembly_first_end");
    let mut c = Client::start(&dir);
    let (a, b, ca, cb) = two_blocks(&mut c);
    // Neither is held, so it could be either that moves.
    c.ok("instance_edit", &format!(r#"{{"id":{a},"fixed":false,"at":{{"origin":[7,0,0]}}}}"#));
    c.ok("instance_edit", &format!(r#"{{"id":{b},"at":{{"origin":[0,30,0]}}}}"#));
    let state = parsed(&c.ok("mate_add", &format!(r#"{{"type":"fastened","a":{cb},"b":{ca}}}"#)));
    let (fa, fb) = (frame_of(&state, "A").0, frame_of(&state, "B").0);
    // The second stays, to within what a preference leaves, and the first has gone to it.
    assert!((fa[0] - 7.0).abs() < 1e-2 && fa[1].abs() < 1e-2, "{fa:?}");
    assert!((fb[0] + 43.0).abs() < 1e-2 && fb[1].abs() < 1e-2, "{fb:?}");
}

// ----- Sheets -----

/// What `bodies_list` says, as a list.
fn bodies(c: &mut Client) -> Vec<Value> {
    parsed(&c.ok("bodies_list", "{}")).as_array().unwrap().to_vec()
}

#[test]
fn sheets_can_be_made_cut_thickened_and_sewn_through_the_tools() {
    let dir = folder("sheets");
    let mut c = Client::start(&dir);
    // A flat panel, from a region.
    c.ok("feature_add", r#"{"feature":{"type":"sketch","regions":[{"outer":{"type":"rect","x":0,"y":0,"w":40,"h":40}}]}}"#);
    let answer = c.ok("feature_add", r#"{"feature":{"type":"fill","sketch":1}}"#);
    assert!(answer.contains("sheet_note"), "{answer}");
    let list = bodies(&mut c);
    assert_eq!(list.len(), 1);
    assert_eq!(list[0].get("sheet").and_then(Value::as_bool), Some(true));
    assert_eq!(list[0].get("area").and_then(Value::as_f64), Some(1600.0));
    assert_eq!(list[0].get("volume").and_then(Value::as_f64), Some(0.0));
    assert_eq!(list[0].get("boundary_edges").and_then(Value::as_f64), Some(4.0));

    // Its faces and edges are listed like any others, and its boundary says it's one.
    let faces = parsed(&c.ok("faces_list", "{}"));
    assert_eq!(faces.as_array().unwrap().len(), 1);
    assert_eq!(faces.as_array().unwrap()[0].get("name").and_then(Value::as_str), Some("f2:end"));
    let edges = parsed(&c.ok("edges_list", "{}"));
    let edges = edges.as_array().unwrap();
    assert_eq!(edges.len(), 4);
    assert!(edges.iter().all(|e| e.get("boundary").and_then(Value::as_bool) == Some(true)));
    assert!(edges[0].get("select").unwrap().get("near").is_some());

    // Drawn and exported.
    let (content, failed) = c.call("render", r#"{"width":200,"height":150}"#);
    assert!(!failed);
    assert!(content.iter().any(|x| x.get("type").and_then(Value::as_str) == Some("image")));
    let step = c.ok("export", r#"{"format":"step"}"#);
    assert!(step.contains("SHELL_BASED_SURFACE_MODEL") && step.contains("OPEN_SHELL") && !step.contains("MANIFOLD_SOLID_BREP"));
    c.ok("export", r#"{"format":"stl","path":"panel.stl"}"#);

    // Cut with a plane, keeping what's on the side the normal points to.
    let answer = c.ok("feature_add", r#"{"feature":{"type":"trim","point":[10,0,0],"normal":[1,0,0]}}"#);
    assert!(answer.contains("\"id\": 3"), "{answer}");
    assert_eq!(bodies(&mut c)[0].get("area").and_then(Value::as_f64), Some(1200.0));

    // A flat one has no edge between two faces to round, and that's said.
    let (content, _) = c.call("feature_add", r#"{"feature":{"type":"fillet","edges":"all","radius":1}}"#);
    let said = content.iter().filter_map(|x| x.get("text").and_then(Value::as_str)).collect::<Vec<_>>().join(" ");
    assert!(said.contains("sheet's boundary"), "{said}");
    c.ok("feature_delete", r#"{"id":4}"#);
    // Nor has it an inside to hollow.
    let (content, _) = c.call("feature_add", r#"{"feature":{"type":"shell","bodies":["f2"],"thickness":1}}"#);
    let said = content.iter().filter_map(|x| x.get("text").and_then(Value::as_str)).collect::<Vec<_>>().join(" ");
    assert!(said.contains("thicken it"), "{said}");
    c.ok("feature_delete", r#"{"id":5}"#);

    // Into a solid, by name, with no faces picked.
    c.ok("feature_add", r#"{"feature":{"type":"thicken","bodies":["f2"],"faces":[],"thickness":2,"mode":"new_body"}}"#);
    let list = bodies(&mut c);
    assert_eq!(list.len(), 2);
    let solid = list.iter().find(|b| b.get("sheet").is_none()).unwrap();
    assert_eq!(solid.get("volume").and_then(Value::as_f64), Some(2400.0));

    // It all comes back from a file.
    c.ok("document_save", r#"{"path":"sheets.coreshape"}"#);
    c.ok("document_new", "{}");
    c.ok("document_open", r#"{"path":"sheets.coreshape"}"#);
    assert_eq!(bodies(&mut c).len(), 2);
}

#[test]
fn sheets_are_extended_trimmed_by_each_other_and_rounded_through_the_tools() {
    let dir = folder("sheet_edits");
    let mut c = Client::start(&dir);
    let area = |c: &mut Client, name: &str| -> f64 {
        let list = bodies(c);
        let body = list.iter().find(|b| b.get("body").and_then(Value::as_str) == Some(name)).unwrap_or_else(|| panic!("no {name}: {list:?}"));
        body.get("area").and_then(Value::as_f64).unwrap()
    };
    // The example in docs/MCP.md.
    c.ok("feature_add", r#"{"feature":{"type":"sketch","regions":[{"outer":{"type":"open_path","start":[0,0],"moves":[{"line_to":[10,0]},{"line_to":[10,7]}]}}]}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"extrude","sketch":1,"length":5,"mode":"surface"}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"trim","point":[0,0,2],"normal":[0,0,1]}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"extend","edges":{"near":[5,0,5]},"distance":3}}"#);
    assert!((area(&mut c, "f2") - (51.0 + 30.0)).abs() < 1e-9);
    // A plate across it, and the two trimmed by each other.
    c.ok("feature_add", r#"{"feature":{"type":"sketch","plane":{"origin":[0,0,4]},"regions":[{"outer":{"type":"rect","x":-5,"y":-5,"w":15,"h":12}}]}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"fill","sketch":5}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"extend","edges":{"on_face":"f6:end"},"distance":1,"bodies":["f6"]}}"#);
    assert!((area(&mut c, "f6") - 17.0 * 14.0).abs() < 1e-9);
    // It has to reach across, and says so when it doesn't.
    let (content, _) = c.call("feature_add", r#"{"feature":{"type":"mutual_trim","tool":"f6","bodies":["f2"]}}"#);
    let said = content.iter().filter_map(|x| x.get("text").and_then(Value::as_str)).collect::<Vec<_>>().join(" ");
    assert!(said.contains("partway"), "{said}");
    c.ok("feature_delete", r#"{"id":8}"#);
    assert!(c.ok("format_guide", "{}").contains("mutual_trim"));
}

#[test]
fn an_open_curve_and_a_sew_through_the_tools() {
    let dir = folder("sheets_open");
    let mut c = Client::start(&dir);
    // Four walls of a box from one open path, with a floor and a lid sewn on.
    c.ok("feature_add", r#"{"feature":{"type":"sketch","regions":[{"outer":{"type":"open_path","start":[0,0],"moves":[{"line_to":[10,0]},{"line_to":[10,10]},{"line_to":[0,10]},{"line_to":[0,0]}]}}]}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"extrude","sketch":1,"start":0,"length":5,"mode":"surface"}}"#);
    let list = bodies(&mut c);
    assert_eq!(list[0].get("sheet").and_then(Value::as_bool), Some(true));
    assert_eq!(list[0].get("area").and_then(Value::as_f64), Some(200.0));
    c.ok("feature_add", r#"{"feature":{"type":"sketch","regions":[{"outer":{"type":"rect","x":0,"y":0,"w":10,"h":10}}]}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"fill","sketch":3}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"sketch","plane":{"origin":[0,0,5]},"regions":[{"outer":{"type":"rect","x":0,"y":0,"w":10,"h":10}}]}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"fill","sketch":5}}"#);
    assert_eq!(bodies(&mut c).len(), 3);
    c.ok("feature_add", r#"{"feature":{"type":"sew"}}"#);
    let list = bodies(&mut c);
    assert_eq!(list.len(), 1);
    assert!(list[0].get("sheet").is_none(), "it closes, so it's a solid: {}", list[0].to_text());
    assert_eq!(list[0].get("volume").and_then(Value::as_f64), Some(500.0));
    // A solid does what a solid does.
    c.ok("feature_add", r#"{"feature":{"type":"fillet","edges":"all","radius":0.5}}"#);

    // Bad requests are refused, saying what's wrong.
    let (content, failed) = c.call("feature_add", r#"{"feature":{"type":"trim","tool":"f2","keep":"middle"}}"#);
    assert!(failed);
    assert!(content[0].get("text").and_then(Value::as_str).unwrap().contains("middle"));
}

/// A sketch linked to a part's corner, as an app sketching on a part makes one: the sketch tools place it from a context,
/// vertices_list names the corner, and the feature follows the part.
#[test]
fn sketch_tools_place_projected_geometry_from_a_context() {
    let root = folder("projected");
    let mut c = Client::start(&root);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":10,"dy":20,"dz":30,"mode":"new_body"}}"#);
    let corners = parsed(&c.ok("vertices_list", "{}"));
    let corners = corners.as_array().unwrap();
    assert_eq!(corners.len(), 8);
    assert!(corners.iter().all(|v| v.get("edges").unwrap().as_array().unwrap().len() == 3 && v.get("body").and_then(Value::as_str).is_none()));
    let top = corners.iter().find(|v| numbers(v.get("at").unwrap()) == vec![10.0, 20.0, 30.0]).unwrap().get("vertex").unwrap().to_text();
    let sketch = format!(
        r#"{{"entities":[{{"id":1,"type":"projected","from":{{"vertex":{top}}}}},{{"id":2,"type":"circle","center":[5,5],"radius":2}}],"constraints":[{{"id":1,"type":"coincident","a":"2.center","b":"1"}}],"next_entity":3,"next_constraint":2}}"#
    );
    // Without a context it has no place.
    let why = c.refused("sketch_solve", &format!(r#"{{"sketch":{sketch}}}"#));
    assert!(why.contains("entity 1 is projected") && why.contains("context"), "{why}");
    let context = r#"{"plane":{"origin":[0,0,30]},"position":1}"#;
    let solved = parsed(&c.ok("sketch_solve", &format!(r#"{{"sketch":{sketch},"context":{context}}}"#)));
    let circle = solved.get("sketch").unwrap().get("entities").unwrap().as_array().unwrap().iter().find(|e| e.get("id").and_then(Value::as_f64) == Some(2.0)).unwrap().clone();
    assert_eq!(numbers(circle.get("center").unwrap()), vec![10.0, 20.0], "{}", circle.to_text());
    // It's saved with where it is, and as construction it bounds nothing.
    let projected = solved.get("sketch").unwrap().get("entities").unwrap().as_array().unwrap()[0].clone();
    assert_eq!(numbers(projected.get("geometry").unwrap().get("at").unwrap()), vec![10.0, 20.0], "{}", projected.to_text());
    let regions = parsed(&c.ok("sketch_regions", &format!(r#"{{"sketch":{sketch},"context":{context}}}"#)));
    assert_eq!(regions.as_array().unwrap().len(), 1);
    c.ok("sketch_arrangement", &format!(r#"{{"sketch":{sketch},"context":{context}}}"#));
    let why = c.refused("sketch_drag", &format!(r#"{{"sketch":{sketch},"context":{context},"grab":"1","to":[0,0]}}"#));
    assert!(why.contains("can't be dragged"), "{why}");
    c.refused("sketch_solve", &format!(r#"{{"sketch":{sketch},"context":{{"plane":{{"origin":[0,0,30]}},"where":1}}}}"#));

    // As features, and following the box when it grows.
    let full = sketch.replacen('{', r#"{"format":"coreshape-sketch","version":1,"#, 1);
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"constrained_sketch","plane":{{"origin":[0,0,30]}},"sketch":{full}}}}}"#));
    c.ok("feature_add", r#"{"feature":{"type":"extrude","sketch":2,"length":5,"mode":"new_body"}}"#);
    let axis_x = |c: &mut Client| -> Vec<f64> {
        let faces = parsed(&c.ok("faces_list", r#"{"body":"f3"}"#));
        let side = faces.as_array().unwrap().iter().find(|f| f.get("surface").and_then(Value::as_str) == Some("cylinder")).unwrap().clone();
        numbers(side.get("axis").unwrap().get("point").unwrap())
    };
    assert_eq!(axis_x(&mut c)[..2], [10.0, 20.0]);
    c.ok("feature_edit", r#"{"id":1,"feature":{"type":"solid","shape":"box","dx":15,"dy":20,"dz":30,"mode":"new_body"}}"#);
    assert_eq!(axis_x(&mut c)[..2], [15.0, 20.0]);
}

#[test]
fn planes_list_gives_where_each_plane_is_and_sketch_tools_take_one() {
    let root = folder("planes");
    let mut c = Client::start(&root);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":10,"dy":20,"dz":30}}"#);
    let added = c.ok("feature_add", r#"{"feature":{"type":"plane","plane_type":"offset","plane":"top","distance":12}}"#);
    // A plane makes no faces by design, and that's not worth a note.
    assert!(!added.contains("changed nothing"), "{added}");
    c.ok("feature_add", r#"{"feature":{"type":"sketch","plane":{"on_plane":2},"regions":[{"outer":{"type":"circle","r":1}}]}}"#);
    assert!(!c.ok("rebuild", "{}").contains("changed nothing"));
    let list = parsed(&c.ok("planes_list", "{}"));
    let list = list.as_array().unwrap();
    let names: Vec<&str> = list.iter().map(|p| p.get("name").and_then(Value::as_str).unwrap()).collect();
    assert_eq!(names, vec!["Top", "Front", "Right", "Plane 1", "Sketch 1"]);
    let front = &list[1];
    assert_eq!(front.get("plane").and_then(Value::as_str), Some("front"));
    assert_eq!(numbers(front.get("normal").unwrap()), vec![0.0, -1.0, 0.0]);
    assert_eq!(numbers(front.get("y").unwrap()), vec![0.0, 0.0, 1.0]);
    let plane = &list[3];
    assert_eq!(plane.get("plane_type").and_then(Value::as_str), Some("offset"));
    assert_eq!(plane.get("position").and_then(Value::as_f64), Some(1.0));
    assert_eq!(numbers(plane.get("origin").unwrap()), vec![0.0, 0.0, 12.0]);
    assert_eq!(numbers(list[4].get("origin").unwrap()), vec![0.0, 0.0, 12.0]);
    // Rolled back to before the plane, it hasn't been built.
    let back = parsed(&c.ok("planes_list", r#"{"upto":0}"#));
    let plane = &back.as_array().unwrap()[3];
    assert_eq!(plane.get("state").and_then(Value::as_str), Some("rolledback"));
    assert!(plane.get("origin").is_none());
    // A plane that can't be made says why.
    c.ok("feature_add", r#"{"feature":{"type":"plane","plane_type":"three_point","points":["origin",[1,0,0],[2,0,0]]}}"#);
    let list = parsed(&c.ok("planes_list", "{}"));
    let bad = list.as_array().unwrap().last().unwrap().clone();
    assert!(bad.get("error").and_then(Value::as_str).unwrap().contains("in a line"), "{}", bad.to_text());
    // The sketch tools see a sketch on a plane where the plane is: a corner of the box, from 12 above Top.
    let sketch = r#"{"entities":[{"id":1,"type":"projected","from":{"vertex":{"faces":["f1:end","f1:side.1","f1:side.2"]}}}],"constraints":[],"next_entity":2,"next_constraint":1}"#;
    let solved = parsed(&c.ok("sketch_solve", &format!(r#"{{"sketch":{sketch},"context":{{"plane":{{"on_plane":2}},"position":2}}}}"#)));
    let at = solved.get("sketch").unwrap().get("entities").unwrap().as_array().unwrap()[0].get("geometry").unwrap().get("at").unwrap().clone();
    assert_eq!(numbers(&at), vec![10.0, 20.0]);
}

#[test]
fn flat_pattern_lays_a_sheet_metal_part_out() {
    let root = folder("flat");
    let mut c = Client::start(&root);
    // Nothing to lay flat yet.
    c.ok("feature_add", r#"{"feature":{"type":"sketch","regions":[{"outer":{"type":"rect","x":0,"y":0,"w":100,"h":60}}]}}"#);
    assert!(c.refused("flat_pattern", "{}").contains("no sheet metal part"));
    // A plate 2 thick, and a flange 20 long on its edge at y = 60, bent up at the part's radius, 2.
    c.ok("feature_add", r#"{"feature":{"type":"sheet_metal","sketch":1,"thickness":2}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"flange","edges":{"near":[50,60,2]},"length":20}}"#);
    let flat = parsed(&c.ok("flat_pattern", "{}"));
    let strip = std::f64::consts::PI / 2.0 * (2.0 + 0.45 * 2.0);
    let mut size = numbers(flat.get("size").unwrap());
    size.sort_by(f64::total_cmp);
    assert!((size[0] - (56.0 + strip + 16.0)).abs() < 1e-9 && (size[1] - 100.0).abs() < 1e-9, "{size:?}");
    assert_eq!(flat.get("thickness").and_then(Value::as_f64), Some(2.0));
    assert_eq!(flat.get("k_factor").and_then(Value::as_f64), Some(0.45));
    assert_eq!(flat.get("outline").and_then(Value::as_array).map(|l| l.len()), Some(4));
    let bends = flat.get("bends").and_then(Value::as_array).unwrap();
    assert_eq!(bends.len(), 1);
    assert_eq!(bends[0].get("direction").and_then(Value::as_str), Some("up"));
    assert_eq!(bends[0].get("degrees").and_then(Value::as_f64), Some(90.0));
    assert!((bends[0].get("width").and_then(Value::as_f64).unwrap() - strip).abs() < 1e-9);
    // As it stood before the flange, it's the plate.
    let plate = parsed(&c.ok("flat_pattern", r#"{"upto":1}"#));
    assert_eq!(plate.get("bends").and_then(Value::as_array).map(|l| l.len()), Some(0));
    assert!((plate.get("area").and_then(Value::as_f64).unwrap() - 6000.0).abs() < 1e-6);
    // Written as a DXF.
    let wrote = c.ok("flat_pattern", r#"{"path":"flat.dxf"}"#);
    assert!(wrote.contains("Wrote"), "{wrote}");
    let dxf = std::fs::read_to_string(root.join("flat.dxf")).unwrap();
    assert!(dxf.contains("BEND_UP") && dxf.ends_with("EOF\n"));
    assert!(c.refused("flat_pattern", r#"{"path":"flat.txt"}"#).contains("dxf"));
}

#[test]
fn a_block_becomes_sheet_metal() {
    let root = folder("convert");
    let mut c = Client::start(&root);
    c.ok("feature_add", r#"{"feature":{"type":"sketch","regions":[{"outer":{"type":"rect","x":0,"y":0,"w":100,"h":60}}]}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"extrude","sketch":1,"length":30}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"convert","faces":["f2:start","f2:side.0","f2:side.1"],"bend_edges":{"any":[{"between":["f2:start","f2:side.0"]},{"between":["f2:start","f2:side.1"]}]},"thickness":2}}"#);
    let rows = parsed(&c.ok("bends_list", "{}"));
    let names: Vec<&str> = rows.as_array().unwrap().iter().map(|r| r.get("bend").and_then(Value::as_str).unwrap()).collect();
    assert_eq!(names, ["f3:bend.0", "f3:bend.1"]);
    c.ok("bend_edit", r#"{"bend":"f3:bend.1","bend_radius":4}"#);
    let flat = parsed(&c.ok("flat_pattern", "{}"));
    assert_eq!(flat.get("bends").and_then(Value::as_array).unwrap().len(), 2);
}

#[test]
fn a_bend_is_listed_and_edited_by_its_name() {
    let root = folder("bends");
    let mut c = Client::start(&root);
    c.ok("feature_add", r#"{"feature":{"type":"sketch","regions":[{"outer":{"type":"rect","x":0,"y":0,"w":100,"h":60}}]}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"sheet_metal","sketch":1,"thickness":2}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"flange","edges":{"near":[50,60,2]},"length":20}}"#);
    let row = |c: &mut Client| parsed(&c.ok("bends_list", "{}")).as_array().unwrap()[0].clone();
    let get = |r: &Value, k: &str| r.get(k).and_then(Value::as_f64).unwrap();
    let r = row(&mut c);
    assert_eq!(r.get("bend").and_then(Value::as_str), Some("f3:bend.0"));
    assert_eq!((get(&r, "radius"), get(&r, "k_factor"), get(&r, "degrees")), (2.0, 0.45, 90.0));
    assert!((get(&r, "length") - 100.0).abs() < 1e-9 && r.get("own").is_none());
    c.ok("bend_edit", r#"{"bend":"f3:bend.0","bend_radius":3,"k_factor":0.4}"#);
    let r = row(&mut c);
    assert_eq!((get(&r, "radius"), get(&r, "k_factor")), (3.0, 0.4));
    c.ok("bend_edit", r#"{"bend":"f3:bend.0","bend_radius":null}"#);
    let r = row(&mut c);
    assert_eq!((get(&r, "radius"), get(&r, "k_factor")), (2.0, 0.4));
    assert!(c.refused("bend_edit", r#"{"bend":"f3:bend.0"}"#).contains("to change"));
    assert!(c.refused("bend_edit", r#"{"bend":"f2:end","k_factor":0.4}"#).contains("isn't a bend's name"));
}

#[test]
fn holes_list_says_what_each_hole_is() {
    let root = folder("holes");
    let mut c = Client::start(&root);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":40,"dy":30,"dz":12}}"#);
    let added = c.ok("feature_add", r#"{"feature":{"type":"hole","plane":"f1:end","points":[[10,15],[30,15]],"size":"M6","tapped":{"depth":8},"depth":9}}"#);
    assert!(!added.contains("changed nothing"), "{added}");
    let list = parsed(&c.ok("holes_list", "{}"));
    let list = list.as_array().unwrap();
    assert_eq!(list.len(), 2);
    let first = &list[0];
    assert_eq!(first.get("callout").and_then(Value::as_str), Some("M6×1 tapped 8 deep, drill ⌀5 9 deep, 118° point"));
    assert_eq!(numbers(first.get("start").unwrap()), vec![10.0, 15.0, 12.0]);
    assert_eq!(numbers(first.get("direction").unwrap()), vec![0.0, 0.0, -1.0]);
    assert_eq!(first.get("bore").and_then(Value::as_str), Some("f2:bore.0"));
    let thread = first.get("thread").unwrap();
    assert_eq!(thread.get("size").and_then(Value::as_str), Some("M6"));
    assert_eq!(thread.get("pitch").and_then(Value::as_f64), Some(1.0));
    assert_eq!(thread.get("depth").and_then(Value::as_f64), Some(8.0));
    // Its faces are there to pick, and rolled back before it there are none.
    let faces = c.ok("faces_list", "{}");
    assert!(faces.contains("f2:tip.1"), "{faces}");
    assert!(parsed(&c.ok("holes_list", r#"{"upto":0}"#)).as_array().unwrap().is_empty());
    // A pipe thread round a shaft's side, from the direction its face says degrees are counted from, up to a plane across it.
    c.ok("document_new", "{}");
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"cylinder","radius":20,"height":50}}"#);
    let faces = parsed(&c.ok("faces_list", "{}"));
    let side = faces.as_array().unwrap().iter().find(|f| f.get("surface").and_then(Value::as_str) == Some("cylinder")).unwrap().clone();
    let axis = side.get("axis").unwrap();
    let (point, zero, key) = (numbers(axis.get("point").unwrap()), numbers(axis.get("zero").unwrap()), side.get("key").and_then(Value::as_str).unwrap());
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"hole","face":"{key}","points":[[25,0]],"size":"1/4 NPT","tapped":true,"end":{{"type":"up_to_vertex","vertex":{{"point":[0,0,0]}}}}}}}}"#));
    let list = parsed(&c.ok("holes_list", "{}"));
    let hole = &list.as_array().unwrap()[0];
    assert_eq!(hole.get("callout").and_then(Value::as_str), Some("1/4-18 NPT tapped 20 deep, drill ⌀11.1125 20 deep, flat bottom"));
    assert_eq!(hole.get("thread").unwrap().get("tapered"), Some(&Value::Bool(true)));
    let want: Vec<f64> = (0..3).map(|i| point[i] + 20.0 * zero[i] + if i == 2 { 25.0 } else { 0.0 }).collect();
    assert!(numbers(hole.get("start").unwrap()).iter().zip(&want).all(|(a, b)| (a - b).abs() < 1e-9), "{hole:?} against {want:?}");
}

#[test]
fn gears_list_says_what_each_gear_is_and_how_two_mesh() {
    let root = folder("gears");
    let mut c = Client::start(&root);
    assert!(parsed(&c.ok("gears_list", "{}")).as_array().unwrap().is_empty());
    let added = c.ok("feature_add", r#"{"feature":{"type":"gear","module":2,"teeth":12,"width":6,"bore":5,"profile_shift":0.2,"helix_angle":15,"mode":"new_body"}}"#);
    assert!(added.contains("undercut") && !added.contains("changed nothing"), "{added}");
    c.ok("feature_add", r#"{"feature":{"type":"gear","module":2,"teeth":30,"width":6,"center":[60,0],"profile_shift":0.3,"helix_angle":15,"hand":"left","mode":"new_body"}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"gear","module":2,"teeth":50,"width":6,"center":[0,200],"internal":true,"rim":4,"mode":"new_body"}}"#);
    let list = parsed(&c.ok("gears_list", "{}"));
    let list = list.as_array().unwrap();
    assert_eq!(list.len(), 3);
    let number = |v: &Value, key: &str| v.get(key).and_then(Value::as_f64).unwrap_or_else(|| panic!("{key} in {v:?}"));
    let first = &list[0];
    assert_eq!(first.get("key").and_then(Value::as_str), Some("f1:tip"));
    assert_eq!((number(first, "teeth"), number(first, "bore"), number(first, "helix_angle"), number(first, "pressure_angle")), (12.0, 5.0, 15.0, 20.0));
    let pitch = 24.0 / 15f64.to_radians().cos();
    assert!((number(first, "pitch_diameter") - pitch).abs() < 1e-12 && (number(first, "tip_diameter") - pitch - 4.8).abs() < 1e-12);
    assert_eq!(first.get("undercut"), Some(&Value::Bool(true)));
    assert_eq!(list[1].get("hand").and_then(Value::as_str), Some("left"));
    assert!(list[1].get("undercut").is_none() && list[1].get("bore").is_none());
    assert_eq!((list[2].get("internal"), number(&list[2], "outer_diameter")), (Some(&Value::Bool(true)), 100.0 + 5.0 + 8.0));
    // By a feature or a key. Their shifts put them further apart than half the pitch diameters.
    let pair = parsed(&c.ok("gears_list", r#"{"pair":[1,"f2:tip"]}"#));
    assert_eq!(pair.get("gears").and_then(Value::as_array).map(|l| l.len()), Some(3));
    let (far, angle) = (number(&pair, "center_distance"), number(&pair, "working_pressure_angle").to_radians());
    let (plain, across) = (42.0 / 15f64.to_radians().cos(), (20f64.to_radians().tan() / 15f64.to_radians().cos()).atan());
    assert!(far > plain + 0.9 && (far * angle.cos() - plain * across.cos()).abs() < 1e-9, "{pair:?}");
    assert!(c.refused("gears_list", r#"{"pair":[1,3]}"#).contains("helix angles"));
    assert!(c.refused("gears_list", r#"{"pair":[1,7]}"#).contains("there's f1:tip, f2:tip, f3:tip"));
    assert!(c.refused("gears_list", r#"{"pair":[1]}"#).contains("two gears"));
    assert_eq!(parsed(&c.ok("gears_list", r#"{"upto":0}"#)).as_array().unwrap().len(), 1);
    // Its faces are there to pick.
    let faces = c.ok("faces_list", r#"{"body":"f1"}"#);
    assert!(faces.contains("f1:tip@f1.3") && faces.contains("f1:left_foot.12") && faces.contains("f1:bore"), "{faces}");
}

#[test]
fn a_nozzle_taken_out_a_quarter_is_measured_closely() {
    // The nozzle loft, a rectangle through a circle to an ellipse, taken out a quarter. Its side edges go from sharp at the
    // rectangle's corners to smooth at the circle, where the moved faces meet nearly tangent. Its volume was once 1% high,
    // with a note saying it was only roughly known. The one it's held to is an integral over level cuts of the moved sides,
    // which the kernel's m26 test makes.
    let root = folder("uncertain");
    let mut c = Client::start(&root);
    c.ok("feature_add", r#"{"feature":{"type":"sketch","regions":[{"outer":{"type":"rect","x":-30,"y":-22.5,"w":60,"h":45}}]}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"sketch","plane":{"origin":[0,0,44],"z":[0,0,1],"x":[1,0,0]},"regions":[{"outer":{"type":"circle","r":14}}]}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"sketch","plane":{"origin":[0,0,80],"z":[0,0,1],"x":[1,0,0]},"regions":[{"outer":{"type":"ellipse","rx":22,"ry":15.4}}]}}"#);
    let lofted = c.ok("feature_add", r#"{"feature":{"type":"loft","sections":[1,2,3]}}"#);
    assert!(!lofted.contains("only good to within"), "{lofted}");
    let moved = c.ok("feature_add", r#"{"feature":{"type":"offset","distance":0.25}}"#);
    assert!(!moved.contains("only good to within"), "{moved}");
    assert!((volume(&moved) - 85681.7275).abs() < 0.01, "{moved}");
    let mut c = Client::start(&folder("certain"));
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":40,"dy":30,"dz":12}}"#);
    let moved = c.ok("feature_add", r#"{"feature":{"type":"offset","distance":0.25}}"#);
    assert!(!moved.contains("only good to within"), "{moved}");
}

#[test]
fn the_rest_of_the_assembly_tools_work_through_the_protocol() {
    let mut c = Client::start(&folder("assembly_rest"));
    let (plate, pin) = plate_and_pin(&mut c);
    // The pin lies on the plate's top by a tangent mate: on the outside of the top, though it starts inside the plate,
    // its axis 3 above the top at 10.
    let answer = parsed(&c.ok("mate_add", &format!(r#"{{"type":"tangent","a":{{"instance":{plate},"on":{{"face":"f1:end"}}}},"b":{{"instance":{pin},"on":{{"face":"f2:side.0"}}}}}}"#)));
    assert!(answer.get("failing").is_none(), "{}", answer.to_text());
    let tangent = id_of(&answer);
    let state = parsed(&c.ok("assembly_solve", "{}"));
    assert!((origin_of(&state, "Pin")[2] - 13.0).abs() < 1e-6, "{}", state.to_text());
    c.ok("mate_delete", &format!(r#"{{"id":{tangent}}}"#));
    // A row of three, and a ring of four of the plate, both following the pin and plate.
    let row = id_of(&parsed(&c.ok("pattern_add", &format!(r#"{{"of":[{pin}],"type":"linear","axis":{{"direction":[1,0,0]}},"spacing":8,"count":3}}"#))));
    let state = parsed(&c.ok("assembly_solve", "{}"));
    assert_eq!(state.get("instances").and_then(Value::as_array).unwrap().len(), 4, "{}", state.to_text());
    c.ok("pattern_add", &format!(r#"{{"of":[{plate}],"type":"circular","axis":{{"point":[0,0,0],"direction":[0,0,1]}},"degrees":90,"count":4}}"#));
    let bom = parsed(&c.ok("bom", "{}"));
    let counts: Vec<f64> = bom.as_array().unwrap().iter().map(|r| r.get("count").and_then(Value::as_f64).unwrap()).collect();
    assert_eq!(counts, vec![4.0, 3.0]);
    // An exploded view: the pins lifted, only as shown.
    let view = id_of(&parsed(&c.ok("explode_add", &format!(r#"{{"steps":[{{"instances":[{pin},[{row}]],"shift":[0,0,30]}}]}}"#))));
    let apart = parsed(&c.ok("assembly_explode", &format!(r#"{{"id":{view},"amount":0.5}}"#)));
    let still = parsed(&c.ok("assembly_solve", "{}"));
    assert!((origin_of(&apart, "Pin")[2] - origin_of(&still, "Pin")[2] - 15.0).abs() < 1e-9);
    let (content, failed) = c.call("render", &format!(r#"{{"width":160,"height":120,"explode":{{"id":{view}}}}}"#));
    assert!(!failed && content.iter().any(|x| x.get("type").and_then(Value::as_str) == Some("image")));
    // A named position, saved and gone back to, and the items deleted.
    let at = id_of(&parsed(&c.ok("position_save", r#"{"name":"Start"}"#)));
    c.ok("position_go", &format!(r#"{{"id":{at}}}"#));
    for id in [view, row, at] {
        c.ok("assembly_item_delete", &format!(r#"{{"id":{id}}}"#));
    }
    assert!(c.refused("assembly_item_delete", &format!(r#"{{"id":{row}}}"#)).contains("no pattern"));
    // The width mate's between-faces connector is offered by name.
    assert!(c.refused("mate_add", &format!(r#"{{"type":"width","a":{{"instance":{plate},"on":{{"between":["f1:end","f1:side.0"]}}}},"b":{{"instance":{pin},"on":{{"face":"f2:start"}}}}}}"#)).contains("parallel"));
}

#[test]
fn a_drawings_dimensions_name_faces_and_wrong_forms_are_refused() {
    let dir = folder("drawing_names");
    let mut c = Client::start(&dir);
    c.ok("parameter_set", r#"{"name":"d","value":28}"#);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":80,"dy":50,"dz":60}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"hole","plane":"f1:side.0","points":[[40,30]],"diameter":"d","end":"through_all"}}"#);
    c.ok("feature_add", r#"{"feature":{"type":"fillet","edges":{"any":[{"between":["f1:end","f1:side.0"]},{"between":["f1:end","f1:side.2"]}]},"radius":2}}"#);
    let (content, failed) = c.call("drawing_new", r#"{"sheet":"A2","scale":1,"language":"de","auto_dimensions":false,"views":[{"type":"front"},{"type":"section","point":[40,0,0],"normal":[1,0,0]}]}"#);
    assert!(!failed, "{content:?}");
    let answer = parsed(content[0].get("text").and_then(Value::as_str).unwrap());
    let tab = answer.get("tab").and_then(Value::as_f64).unwrap();
    // The place at the bore's corner names the bore in its refusal, and that name does it.
    let why = c.refused("drawing_dimension_add", r#"{"view":2,"type":"diameter","near":[40,0,44]}"#);
    assert!(why.contains(r#"{"face":"f2:bore.0"}"#), "{why}");
    let (content, failed) = c.call("drawing_dimension_add", r#"{"view":2,"type":"diameter","near":{"face":"f2:bore.0"}}"#);
    assert!(!failed, "{content:?}");
    for (tool, args, why) in [
        ("drawing_dimension_add", r#"{"view":2,"type":"diameter","near":"f2:bore.0"}"#, r#"a face is written {"face": "f2:bore.0"}"#),
        ("drawing_dimension_add", r#"{"view":2,"type":"diameter","near":{"face":"f2:bore.0"},"offset":"far"}"#, r#""offset" must be a number"#),
        ("drawing_dimension_add", r#"{"view":2,"type":"diameter","near":{"face":"f2:bore.0"},"text":5}"#, r#""text" must be text"#),
        ("drawing_dimension_add", r#"{"view":2,"type":"diameter","near":{"face":"f2:bore.0"},"wibble":3}"#, "wibble"),
        ("drawing_dimension_add", r#"{"view":2,"type":"diameter","near":{"face":"f2:bore.0","wibble":3}}"#, "wibble"),
        ("drawing_view_add", r#"{"type":"front","scale":"big"}"#, r#""scale" must be a number"#),
        ("drawing_edit", r#"{"title":{"titel":"x"}}"#, "titel"),
        ("drawing_edit", r#"{"views":[{"id":1,"att":[1,2]}]}"#, "att"),
        ("drawing_edit", r#"{"views":[{"id":1,"breaks":[{"along":"horizontal","from":[20,0,0],"to":[30,0,0],"gap":2}]}]}"#, "gap"),
        ("drawing_edit", r#"{"language":"fr"}"#, "expected en or de"),
    ] {
        let said = c.refused(tool, args);
        assert!(said.contains(why) && !said.contains("invalid input"), "{args}: {said}");
    }
    let svg = c.ok("drawing_export", r#"{"format":"svg"}"#);
    assert!(svg.contains("SCHNITT A-A") && svg.contains(">MASSSTAB<") && svg.matches(">Ø28<").count() == 1, "none of the refused ones was kept");
    // A point beside everything is drawn, and said.
    let (content, failed) = c.call("drawing_dimension_add", r#"{"view":1,"type":"distance","a":[0,0,0],"b":[70,0,5]}"#);
    let text = content[0].get("text").and_then(Value::as_str).unwrap();
    assert!(!failed && text.contains("is on nothing in view 1"), "{text}");
    c.ok("tab_select", r#"{"tab":1}"#);
    c.ok("parameter_set", r#"{"name":"d","value":20}"#);
    c.ok("tab_select", &format!(r#"{{"tab":{tab}}}"#));
    assert!(!c.call("drawing_edit", r#"{"language":"en"}"#).1);
    let svg = c.ok("drawing_export", r#"{"format":"svg"}"#);
    assert!(svg.contains(">Ø20<") && svg.contains("SECTION A-A") && !svg.contains("SCHNITT"));
}

#[test]
fn a_drawing_is_made_changed_and_written_through_the_tools() {
    let dir = folder("drawing");
    let mut c = Client::start(&dir);
    c.ok("parameter_set", r#"{"name":"w","value":60}"#);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"box","dx":"w","dy":40,"dz":10}}"#);
    let hole = c.ok("feature_add", r#"{"feature":{"type":"hole","plane":"f1:end","points":[[20,20]],"size":"M6","end":"through_all"}}"#);
    assert!(!hole.contains("failed"), "{hole}");
    let (content, failed) = c.call("drawing_new", r#"{"name":"Plate drawing","sheet":"A4","title":{"title":"Plate","material":"S235"}}"#);
    assert!(!failed, "{content:?}");
    assert!(content.iter().any(|x| x.get("type").and_then(Value::as_str) == Some("image")));
    let answer = parsed(content[0].get("text").and_then(Value::as_str).unwrap());
    let tab = answer.get("tab").and_then(Value::as_f64).unwrap();
    let views = answer.get("views").and_then(Value::as_array).unwrap().len();
    assert_eq!(views, 4);
    let tabs = parsed(&c.ok("tab_list", "{}"));
    assert!(tabs.as_array().unwrap().iter().any(|t| t.get("type").and_then(Value::as_str) == Some("drawing")));
    // A section through the hole, and a dimension from a corner of the part to another, which follows the part.
    let (content, failed) = c.call("drawing_view_add", r#"{"type":"section","point":[20,20,0],"normal":[0,-1,0],"letter":"A"}"#);
    assert!(!failed, "{content:?}");
    let corners = parsed(&c.ok("vertices_list", "{}"));
    let pick = |at: [f64; 3]| -> String {
        let list = corners.as_array().unwrap();
        let found = list.iter().find(|v| numbers(v.get("at").unwrap()).iter().zip(at).all(|(a, b)| (a - b).abs() < 1e-9)).unwrap_or_else(|| panic!("no corner at {at:?}"));
        found.get("vertex").unwrap().to_text()
    };
    let (a, b) = (pick([0.0, 0.0, 10.0]), pick([60.0, 0.0, 10.0]));
    let (content, failed) = c.call("drawing_dimension_add", &format!(r#"{{"view":1,"type":"distance","a":{a},"b":{b},"along":"horizontal","offset":12,"text":"<> wide"}}"#));
    assert!(!failed, "{content:?}");
    let svg = c.ok("drawing_export", r#"{"format":"svg"}"#);
    assert!(svg.contains(">60 wide<"), "the dimension's text");
    assert!(svg.contains("SECTION A-A") && svg.contains(">Plate<") && svg.contains(">S235<"));
    // The part made wider, in its Part Studio: the drawing follows.
    c.ok("tab_select", r#"{"tab":1}"#);
    c.ok("parameter_set", r#"{"name":"w","value":75}"#);
    let svg = c.ok("drawing_export", &format!(r#"{{"tab":{tab},"format":"svg"}}"#));
    assert!(svg.contains(">75 wide<"), "the dimension followed");
    // A diameter where the view sees no circle is refused, saying why, and not kept.
    c.ok("tab_select", &format!(r#"{{"tab":{tab}}}"#));
    assert!(c.refused("drawing_dimension_add", r#"{"view":1,"type":"diameter","near":[20,20,10]}"#).contains("no circle"));
    // Each answer says where the views are, and a section that misses the part, on either side, is refused and not kept.
    let placed = |c: &mut Client| parsed(c.call("drawing_edit", "{}").0[0].get("text").and_then(Value::as_str).unwrap()).get("views").and_then(Value::as_array).unwrap().to_vec();
    let before = placed(&mut c);
    assert_eq!(before.len(), 5);
    assert!(before.iter().all(|v| numbers(v.get("at").unwrap()).len() == 2 && numbers(v.get("center").unwrap()).len() == 3 && v.get("scale").and_then(Value::as_f64).is_some()));
    assert_eq!(numbers(before[0].get("toward").unwrap()), vec![0.0, -1.0, 0.0]);
    for z in [99, -99] {
        let why = c.refused("drawing_view_add", &format!(r#"{{"type":"section","point":[0,0,{z}],"normal":[0,0,1]}}"#));
        assert!(why.contains("section B's plane misses the part"), "{why}");
    }
    assert_eq!(placed(&mut c).len(), 5);
    // A detail with the next free letter, a view moved and broken, and the new dimensions, all through the tools.
    let (content, failed) = c.call("drawing_view_add", r#"{"type":"detail","of":2,"center":[20,20,0],"radius":6}"#);
    assert!(!failed, "{content:?}");
    let detail = parsed(content[0].get("text").and_then(Value::as_str).unwrap()).get("id").and_then(Value::as_f64).unwrap();
    let (content, failed) = c.call("drawing_edit", r#"{"views":[{"id":1,"at":[90,120],"breaks":[{"along":"horizontal","from":[30,0,0],"to":[60,0,0]}]}]}"#);
    assert!(!failed, "{content:?}");
    let after = placed(&mut c);
    assert_eq!(numbers(after[0].get("at").unwrap()), vec![90.0, 120.0]);
    assert!(after[0].get("across").and_then(|a| a.get("breaks")).is_some());
    for dim in [
        r#"{"view":1,"type":"angle","vertex":[0,0,0],"a":[20,0,0],"b":[0,0,10]}"#,
        r#"{"view":2,"type":"ordinate","origin":[0,0,0],"points":[[20,20,10],[75,0,0]]}"#,
        r#"{"view":3,"type":"chamfer","a":[0,0,0],"b":[0,10,10]}"#,
    ] {
        let (content, failed) = c.call("drawing_dimension_add", dim);
        assert!(!failed, "{dim}: {content:?}");
    }
    let svg = c.ok("drawing_export", r#"{"format":"svg"}"#);
    for text in ["DETAIL B (", ">90°<", ">10 × 45°<", ">75 wide<"] {
        assert!(svg.contains(text), "{text}");
    }
    let (content, failed) = c.call("drawing_edit", &format!(r#"{{"remove":[{detail}],"views":[{{"id":1,"at":null,"breaks":null}}]}}"#));
    assert!(!failed, "{content:?}");
    assert_eq!(placed(&mut c).len(), 5);
    // Written as files.
    for (format, name) in [("pdf", "plate.pdf"), ("dxf", "plate.dxf"), ("svg", "plate.svg"), ("png", "plate.png")] {
        let said = c.ok("drawing_export", &format!(r#"{{"format":"{format}","path":"{name}"}}"#));
        assert!(said.starts_with("Wrote"), "{said}");
        assert!(dir.join(name).metadata().unwrap().len() > 1000);
    }
    assert!(std::fs::read(dir.join("plate.pdf")).unwrap().starts_with(b"%PDF-1.4"));
    // Edited, saved and opened again, it's the same drawing.
    let (content, failed) = c.call("drawing_edit", r#"{"projection":"third_angle","scale":0.5,"title":{"author":"Test"}}"#);
    assert!(!failed, "{content:?}");
    let before = c.ok("drawing_export", r#"{"format":"svg"}"#);
    assert!(before.contains(">1:2<"));
    c.ok("document_save", r#"{"path":"drawn.coreshape"}"#);
    c.ok("document_new", "{}");
    c.ok("document_open", r#"{"path":"drawn.coreshape"}"#);
    let after = c.ok("drawing_export", &format!(r#"{{"tab":{tab},"format":"svg"}}"#));
    assert_eq!(after, before);
    // The Part Studio can't be deleted while the drawing shows it, even with another to work on.
    c.ok("tab_new", r#"{"type":"part_studio"}"#);
    let why = c.refused("tab_delete", r#"{"tab":1}"#);
    assert!(why.contains("drawing"), "{why}");
}

#[test]
fn a_point_slides_along_an_edge_that_comes_in_as_a_spline() {
    // A shaft of radius 10 with a slanted hole of radius d out of its front. Half of the hole's rim, seen from the front, is a
    // spline: at x it's on the shaft and d from the hole's axis.
    let root = folder("on_spline");
    let mut c = Client::start(&root);
    c.ok("parameter_set", r#"{"name":"d","value":4}"#);
    c.ok("feature_add", r#"{"feature":{"type":"solid","shape":"cylinder","radius":10,"height":40,"mode":"new_body"}}"#);
    let (s, k) = 25f64.to_radians().sin_cos();
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"solid","shape":"cylinder","radius":"d","height":20,"at":{{"origin":[0,0,15],"z":[0,{},{s}],"x":[1,0,0]}},"mode":"remove"}}}}"#, -k));
    let rim_at = |x: f64, d: f64| 15.0 + ((d * d - x * x).sqrt() + (100.0 - x * x).sqrt() * s) / k;
    let edge = r#"{"edge":{"both":[{"between":["f1:side.0","f2:side.0"]},{"in_box":[[-20,-20,18.7],[20,20,60]]}]}}"#;
    let sketch = |more: &str| {
        format!(
            r#"{{"format":"coreshape-sketch","version":1,"entities":[{{"id":1,"type":"projected","from":{edge}}},{{"id":2,"type":"circle","center":[2,30],"radius":0.5}}],
            "constraints":[{{"id":1,"type":"coincident","a":"2.center","b":"1"}},{{"id":2,"type":"radius","of":"2","value":0.5}}{more}],"next_entity":3,"next_constraint":4}}"#
        )
        .replace('\n', " ")
    };
    let plane = r#"{"origin":[0,-10,0],"z":[0,-1,0],"x":[1,0,0]}"#;
    let context = format!(r#"{{"plane":{plane},"position":2}}"#);
    let entity = |answer: &Value, i: usize| answer.get("sketch").unwrap().get("entities").unwrap().as_array().unwrap()[i].clone();
    let solved = parsed(&c.ok("sketch_solve", &format!(r#"{{"sketch":{},"context":{context}}}"#, sketch(""))));
    assert_eq!(entity(&solved, 0).get("geometry").unwrap().get("type").and_then(Value::as_str), Some("spline"), "{}", solved.to_text());
    let at = numbers(entity(&solved, 1).get("center").unwrap());
    assert!((at[1] - rim_at(at[0], 4.0)).abs() < 1e-6, "{at:?}");
    // Dragged to a place on it, to one above it, and past both ends, where it stops: they're where the rim is as wide as the hole.
    let mut drag = |to: [f64; 2]| {
        let moved = parsed(&c.ok("sketch_drag", &format!(r#"{{"sketch":{},"context":{context},"grab":"2.center","to":[{},{}]}}"#, sketch(""), to[0], to[1])));
        assert_eq!(entity(&moved, 0).to_text(), entity(&solved, 0).to_text(), "the edge stays");
        numbers(entity(&moved, 1).get("center").unwrap())
    };
    for to in [[-1.0, rim_at(-1.0, 4.0)], [3.0, rim_at(3.0, 4.0)]] {
        let at = drag(to);
        assert!((at[0] - to[0]).abs() < 1e-6 && (at[1] - to[1]).abs() < 1e-6, "{at:?} {to:?}");
    }
    let at = drag([0.0, 400.0]);
    assert!(at[0].abs() < 1e-4 && (at[1] - rim_at(0.0, 4.0)).abs() < 1e-6, "{at:?}");
    for x in [-4.0, 4.0] {
        let at = drag([x * 30.0, 10.0]);
        assert!((at[0] - x).abs() < 1e-6 && (at[1] - rim_at(x, 4.0)).abs() < 1e-6, "{at:?}");
    }
    // As features: a wider hole takes the point along, and the old width puts everything back as it was.
    let held = sketch(r#",{"id":3,"type":"horizontal_distance","a":"origin","b":"2.center","value":1.5}"#);
    c.ok("feature_add", &format!(r#"{{"feature":{{"type":"constrained_sketch","plane":{plane},"sketch":{held}}}}}"#));
    c.ok("feature_add", r#"{"feature":{"type":"extrude","sketch":3,"length":5,"mode":"new_body"}}"#);
    let mut pin = |d: f64| {
        c.ok("parameter_set", &format!(r#"{{"name":"d","value":{d}}}"#));
        let faces = parsed(&c.ok("faces_list", r#"{"body":"f4"}"#));
        let side = faces.as_array().unwrap().iter().find(|f| f.get("surface").and_then(Value::as_str) == Some("cylinder")).unwrap().clone();
        let axis = numbers(side.get("axis").unwrap().get("point").unwrap());
        assert!((axis[0] - 1.5).abs() < 1e-6 && (axis[2] - rim_at(1.5, d)).abs() < 1e-5, "{d}: {axis:?}, not {}", rim_at(1.5, d));
        (faces.to_text(), c.ok("document_show", "{}"))
    };
    let before = pin(4.0);
    let wider = pin(5.5);
    assert_ne!(before, wider);
    assert_eq!(pin(4.0), before);
}
