//! A call that's broken off while it builds, at many points, and what comes after it: the same as if nothing had been.
#![cfg(panic = "unwind")]

use coreshape::saved::body_sum;
use coreshape_document::json::{self, Value};
use coreshape_mcp::Session;
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

fn session() -> Session {
    Session::new(PathBuf::from("."))
}

fn v(text: &str) -> Value {
    json::parse(text).unwrap_or_else(|e| panic!("{e:?}: {text}"))
}

fn is_error(answer: &Value) -> bool {
    answer.get("isError") == Some(&Value::Bool(true))
}

/// What a broken off call says of its change, or `None` if it wasn't broken off.
fn broken_off(answer: &Value) -> Option<bool> {
    let said = answer.get("structuredContent")?;
    if said.get("broken_off") != Some(&Value::Bool(true)) {
        return None;
    }
    assert!(is_error(answer));
    said.get("changed").and_then(Value::as_bool)
}

fn call(s: &mut Session, name: &str, args: &str) {
    let answer = s.call_safely(name, &v(args));
    assert!(!is_error(&answer), "{}", answer.to_text());
}

/// A free-form part as a STEP file.
fn file() -> String {
    let mut s = session();
    for args in [
        r#"{"feature": {"type": "sketch", "plane": {"origin": [80, 0, 0], "z": [0, 0, 1], "x": [1, 0, 0]}, "regions": [{"outer": {"type": "rect", "x": -9, "y": -7, "w": 18, "h": 14}}]}}"#,
        r#"{"feature": {"type": "sketch", "plane": {"origin": [80, 0, 20], "z": [0, 0, 1], "x": [1, 0, 0]}, "regions": [{"outer": {"type": "circle", "r": 6}}]}}"#,
        r#"{"feature": {"type": "loft", "sections": [1, 2], "mode": "new_body"}}"#,
    ] {
        call(&mut s, "feature_add", args);
    }
    coreshape::export::step::write_step(&s.outcome().bodies[0].body, "part")
}

/// Lofts cut from each other, a fillet around the top, and an import with a hole drilled in it. `r` and `d` change it early and late.
fn build(s: &mut Session) {
    call(s, "parameter_set", r#"{"name": "r", "value": 10}"#);
    call(s, "parameter_set", r#"{"name": "d", "value": 3}"#);
    let import = Value::obj(vec![("feature", Value::obj(vec![("type", Value::str("import_step")), ("text", Value::str(file())), ("mode", Value::str("new_body"))]))]);
    let answer = s.call_safely("feature_add", &import);
    assert!(!is_error(&answer), "{}", answer.to_text());
    for args in [
        r#"{"feature": {"type": "sketch", "regions": [{"outer": {"type": "rect", "x": -15, "y": -12, "w": 30, "h": 24}}]}}"#,
        r#"{"feature": {"type": "sketch", "plane": {"origin": [0, 0, 40], "z": [0, 0, 1], "x": [1, 0, 0]}, "regions": [{"outer": {"type": "circle", "r": "r"}}]}}"#,
        r#"{"feature": {"type": "loft", "sections": [2, 3], "mode": "new_body"}}"#,
        r#"{"feature": {"type": "fillet", "edges": {"on_face": "f4:end"}, "radius": 1, "bodies": ["f4"]}}"#,
        r#"{"feature": {"type": "sketch", "plane": {"origin": [-30, 0, 18], "z": [1, 0, 0], "x": [0, 1, 0]}, "regions": [{"outer": {"type": "rect", "x": -5, "y": -4, "w": 10, "h": 8}}]}}"#,
        r#"{"feature": {"type": "sketch", "plane": {"origin": [30, 0, 18], "z": [1, 0, 0], "x": [0, 1, 0]}, "regions": [{"outer": {"type": "circle", "r": 4}}]}}"#,
        r#"{"feature": {"type": "loft", "sections": [6, 7], "mode": "remove", "bodies": ["f4"]}}"#,
        r#"{"feature": {"type": "solid", "shape": "cylinder", "radius": "d", "height": 60, "at": {"origin": [80, 0, -5]}, "mode": "remove", "bodies": ["f1"]}}"#,
    ] {
        call(s, "feature_add", args);
    }
    assert_eq!(s.outcome().bodies.len(), 2);
    assert!(s.outcome().failed.is_none());
}

/// Everything the document shows: its text, how each feature stands, and each body to the last bit. A step is as good reused
/// as built.
fn all_of(s: &mut Session) -> String {
    let text = s.document().to_json().to_text();
    let o = s.outcome();
    let steps: Vec<String> = o.steps.iter().map(|x| format!("{} {:?} {:?}", x.id.0, x.state, x.notes).replace("Reused", "Rebuilt")).collect();
    let bodies: Vec<String> = o.bodies.iter().map(|b| format!("{} {:x?}", b.id.text(), body_sum(&b.body))).collect();
    let sum = text.bytes().fold(0xcbf29ce484222325u64, |h, b| (h ^ b as u64).wrapping_mul(0x100000001b3));
    format!("{sum:x} {} {}", steps.join(";"), bodies.join(";"))
}

const ROUNDS: usize = 24;

fn first_edit(k: usize) -> String {
    format!(r#"{{"name": "r", "value": {}}}"#, 8.0 + k as f64 * 0.11)
}

fn second_edit(k: usize) -> String {
    format!(r#"{{"name": "d", "value": {}}}"#, 2.0 + k as f64 * 0.07)
}

const TWO: &str = r#"[{"tool": "parameter_set", "args": {"name": "r", "value": 9.03}}, {"tool": "parameter_set", "args": {"name": "d", "value": 2.51}}]"#;

/// The run that nothing breaks off, in a process of its own, so that neither can lean on what the other has kept.
#[test]
fn straight_through() {
    if std::env::var("COSHAPE_TEST_STRAIGHT").is_err() {
        return;
    }
    let mut s = session();
    build(&mut s);
    for k in 0..ROUNDS {
        call(&mut s, "parameter_set", &first_edit(k));
        call(&mut s, "parameter_set", &second_edit(k));
        println!("SAID {}", all_of(&mut s));
    }
    call(&mut s, "document_edit", &format!(r#"{{"steps": {TWO}}}"#));
    println!("SAID {}", all_of(&mut s));
}

fn straight() -> Vec<String> {
    let out = Command::new(std::env::current_exe().unwrap()).args(["straight_through", "--exact", "--nocapture", "--test-threads=1"]).env("COSHAPE_TEST_STRAIGHT", "1").output().unwrap();
    let text = String::from_utf8_lossy(&out.stdout).into_owned();
    assert!(out.status.success(), "{text}\n{}", String::from_utf8_lossy(&out.stderr));
    text.lines().filter_map(|l| l.split_once("SAID ").map(|x| x.1.to_string())).collect()
}

/// Makes a call that's broken off after `wait`, if it isn't done by then.
fn broken_after(s: &mut Session, flag: &Arc<AtomicBool>, wait: Duration, name: &str, args: &str) -> Value {
    let args = v(args);
    let done = Arc::new(AtomicBool::new(false));
    let (theirs, over, start) = (flag.clone(), done.clone(), Instant::now());
    let other = std::thread::spawn(move || {
        while start.elapsed() < wait && !over.load(Ordering::SeqCst) {
            std::thread::sleep(Duration::from_micros(200));
        }
        theirs.store(true, Ordering::SeqCst);
    });
    let answer = s.call_safely(name, &args);
    done.store(true, Ordering::SeqCst);
    other.join().unwrap();
    flag.store(false, Ordering::SeqCst);
    answer
}

#[test]
fn going_on_after_a_break_gives_what_no_break_gives() {
    let expected = straight();
    assert_eq!(expected.len(), ROUNDS + 1);
    let mut s = session();
    let flag = Arc::new(AtomicBool::new(false));
    s.set_break_off(Some(flag.clone()));
    let start = Instant::now();
    build(&mut s);
    // Spread over an edit of the first loft, which builds most of it again.
    let whole = start.elapsed().as_secs_f64() * 0.5;
    let mut broken = 0;
    for k in 0..ROUNDS {
        let wait = Duration::from_secs_f64(whole * k as f64 / ROUNDS as f64);
        let answer = broken_after(&mut s, &flag, wait, "parameter_set", &first_edit(k));
        if let Some(changed) = broken_off(&answer) {
            broken += 1;
            assert!(changed, "a change stays when only its building is broken off");
            if k % 3 == 1 {
                // And another, which only reads, broken off as well.
                let again = broken_after(&mut s, &flag, wait / 2, "bodies_list", "{}");
                assert!(broken_off(&again).is_none_or(|changed| !changed));
            }
        } else {
            assert!(!is_error(&answer), "{}", answer.to_text());
        }
        call(&mut s, "parameter_set", &second_edit(k));
        assert_eq!(all_of(&mut s), expected[k], "round {k}");
    }
    println!("{broken} of {ROUNDS} broken off");
    assert!(broken >= 3, "only {broken} of {ROUNDS} were broken off");
    // Several at once are all made or none, and whichever it was, making them again gives the same.
    let before = s.document().to_json().to_text();
    for part in [0.0, 0.1, 0.3] {
        let answer = broken_after(&mut s, &flag, Duration::from_secs_f64(whole * part), "document_edit", &format!(r#"{{"steps": {TWO}}}"#));
        match broken_off(&answer) {
            Some(changed) => {
                assert!(!changed);
                assert_eq!(s.document().to_json().to_text(), before);
                assert_eq!(all_of(&mut s), expected[ROUNDS - 1]);
            }
            None => break,
        }
    }
    call(&mut s, "document_edit", &format!(r#"{{"steps": {TWO}}}"#));
    assert_eq!(all_of(&mut s), expected[ROUNDS]);
}

#[test]
fn what_a_broken_off_call_leaves() {
    let mut s = session();
    build(&mut s);
    let was = s.document().to_json().to_text();
    let flag = Arc::new(AtomicBool::new(true));
    s.set_break_off(Some(flag.clone()));
    // What's refused without building is refused with the flag set, and says why.
    for (tool, args) in [
        ("feature_edit", r#"{"id": 99, "feature": {"type": "fillet", "edges": "all", "radius": 1}}"#),
        ("parameter_set", r#"{"name": "r", "value": "nothing_like_it"}"#),
        ("feature_delete", r#"{"id": 2}"#),
    ] {
        let answer = s.call_safely(tool, &v(args));
        assert!(is_error(&answer) && broken_off(&answer).is_none(), "{}", answer.to_text());
    }
    assert_eq!(s.document().to_json().to_text(), was);
    // One that can't be built is taken in, and fails in the next rebuild like any other.
    let answer = s.call_safely("parameter_set", &v(r#"{"name": "d", "value": -1}"#));
    assert_eq!(broken_off(&answer), Some(true), "{}", answer.to_text());
    // Reading builds first, so it's broken off too, and never answers with what was there before.
    assert_eq!(broken_off(&s.call_safely("bodies_list", &v("{}"))), Some(false));
    assert!(s.outcome_or_broken_off().is_err());
    flag.store(false, Ordering::SeqCst);
    assert_eq!(s.outcome_or_broken_off().unwrap().failed, Some(8));
    call(&mut s, "parameter_set", r#"{"name": "d", "value": 3}"#);
    // With `keep_failed`, several changes at once stay too.
    flag.store(true, Ordering::SeqCst);
    let answer = s.call_safely("document_edit", &v(&format!(r#"{{"keep_failed": true, "steps": {TWO}}}"#)));
    assert_eq!(broken_off(&answer), Some(true), "{}", answer.to_text());
    let text = s.document().to_json().to_text();
    assert!(text.contains("9.03") && text.contains("2.51"), "{text}");
    flag.store(false, Ordering::SeqCst);
    assert!(s.outcome().failed.is_none());
}
