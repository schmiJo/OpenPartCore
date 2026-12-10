//! Times what an app does again and again with a large import in its document: rebuilding with nothing changed, listing
//! planes and holes, showing the document with its big text left out, opening it again, and deleting the import and putting
//! it back under its own id. Prints each call's time and the memory the process has peaked at so far.
//!
//! cargo run --release -p coreshape-mcp --example reopen_timing -- <file.step>

use coreshape_document::json::{self, Value};
use coreshape_mcp::Session;
use std::path::PathBuf;
use std::time::Instant;

/// The most memory the process has held so far, in MB, where the system says.
fn peak_mb() -> String {
    let status = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    let kb = status.lines().find(|l| l.starts_with("VmHWM:")).and_then(|l| l.split_whitespace().nth(1)).and_then(|n| n.parse::<f64>().ok());
    kb.map_or("?".to_string(), |kb| format!("{:.0}", kb / 1024.0))
}

fn words(answer: &Value) -> String {
    answer.get("content").and_then(|c| c.as_array()).and_then(|c| c.first()).and_then(|c| c.get("text")).and_then(Value::as_str).unwrap_or("").to_string()
}

fn time(session: &mut Session, what: &str, name: &str, arguments: Value) -> Value {
    let t = Instant::now();
    let answer = session.call_safely(name, &arguments);
    let refused = answer.get("isError") == Some(&Value::Bool(true));
    let said = words(&answer);
    println!("{what}: {:.2} s, {} bytes back, peak {} MB{}", t.elapsed().as_secs_f64(), said.len(), peak_mb(), if refused { format!(", refused: {}", &said[..said.len().min(300)]) } else { String::new() });
    answer
}

/// How many features the last rebuild reused and rebuilt, from its summary, which is what the answer ends with.
fn states(answer: &Value) -> String {
    let last = answer.get("content").and_then(|c| c.as_array()).and_then(|c| c.last()).and_then(|c| c.get("text")).and_then(Value::as_str).unwrap_or("");
    let Ok(summary) = json::parse(last) else { return String::new() };
    let list = summary.get("features").and_then(|f| f.as_array()).map(<[Value]>::to_vec).unwrap_or_default();
    let count = |s: &str| list.iter().filter(|f| f.get("state").and_then(Value::as_str) == Some(s)).count();
    format!("{} rebuilt, {} reused", count("rebuilt"), count("reused"))
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let path = args.get(1).expect("a STEP file");
    let text = String::from_utf8_lossy(&std::fs::read(path).unwrap()).into_owned();
    let mut session = Session::new(PathBuf::from("/"));
    let feature = Value::obj(vec![("type", Value::str("import_step")), ("text", Value::str(&text)), ("mode", Value::str("new_body"))]);
    drop(text);
    let added = time(&mut session, "feature_add, the import", "feature_add", Value::obj(vec![("feature", feature.clone())]));
    println!("  {}", states(&added));
    for _ in 0..2 {
        time(&mut session, "rebuild, nothing changed", "rebuild", Value::obj(vec![]));
    }
    time(&mut session, "planes_list", "planes_list", Value::obj(vec![]));
    time(&mut session, "holes_list", "holes_list", Value::obj(vec![]));
    for _ in 0..2 {
        time(&mut session, "document_show, big texts left out", "document_show", Value::obj(vec![("omit_texts_over", Value::Num(100_000.0))]));
    }
    let shown = time(&mut session, "document_show, whole", "document_show", Value::obj(vec![]));
    let file = words(&shown);
    drop(shown);
    let opened = time(&mut session, "document_open, the same document", "document_open", Value::obj(vec![("text", Value::str(&file))]));
    println!("  {}", states(&opened));
    let deleted = time(&mut session, "feature_delete, the import", "feature_delete", Value::obj(vec![("id", Value::Num(1.0))]));
    println!("  {}", states(&deleted));
    let back = time(&mut session, "feature_add, the import under id 1", "feature_add", Value::obj(vec![("feature", feature.clone()), ("id", Value::Num(1.0))]));
    println!("  {}: {}", states(&back), words(&back).lines().next().unwrap_or(""));
    time(&mut session, "document_new", "document_new", Value::obj(vec![]));
    let opened = time(&mut session, "document_open, after document_new", "document_open", Value::obj(vec![("text", Value::str(&file))]));
    println!("  {}", states(&opened));
}
