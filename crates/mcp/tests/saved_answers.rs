//! What Booleans found out about free-form surfaces, kept as bytes for another run of the program.

use coreshape::saved::{body_sum, SavedError};
use coreshape_document::json::{self, Value};
use coreshape_mcp::Session;
use std::path::PathBuf;
use std::process::Command;

fn session() -> Session {
    let mut s = Session::new(PathBuf::from("."));
    s.set_build("a build");
    s
}

fn call(s: &mut Session, name: &str, args: &str) {
    let v = s.call_safely(name, &json::parse(args).unwrap());
    assert_eq!(v.get("isError"), Some(&Value::Bool(false)), "{}", v.to_text());
}

/// Two lofts across each other, one cut from the other, and a hole's worth of a cylinder cut from what's left.
fn build(s: &mut Session) {
    for args in [
        r#"{"feature": {"type": "sketch", "regions": [{"outer": {"type": "rect", "x": -15, "y": -12, "w": 30, "h": 24}}]}}"#,
        r#"{"feature": {"type": "sketch", "plane": {"origin": [0, 0, 40], "z": [0, 0, 1], "x": [1, 0, 0]}, "regions": [{"outer": {"type": "circle", "r": 10}}]}}"#,
        r#"{"feature": {"type": "loft", "sections": [1, 2], "mode": "new_body"}}"#,
        r#"{"feature": {"type": "sketch", "plane": {"origin": [-30, 0, 18], "z": [1, 0, 0], "x": [0, 1, 0]}, "regions": [{"outer": {"type": "rect", "x": -5, "y": -4, "w": 10, "h": 8}}]}}"#,
        r#"{"feature": {"type": "sketch", "plane": {"origin": [30, 0, 18], "z": [1, 0, 0], "x": [0, 1, 0]}, "regions": [{"outer": {"type": "circle", "r": 4}}]}}"#,
        r#"{"feature": {"type": "loft", "sections": [4, 5], "mode": "remove"}}"#,
        r#"{"feature": {"type": "solid", "shape": "cylinder", "radius": 3, "height": 60, "at": {"origin": [0, 0, -5]}, "mode": "remove"}}"#,
    ] {
        call(s, "feature_add", args);
    }
}

fn sums(s: &mut Session) -> String {
    format!("{:x?}", s.outcome().bodies.iter().map(|b| body_sum(&b.body)).collect::<Vec<_>>())
}

const FILE: &str = "COSHAPE_TEST_ANSWERS";
const EDIT: &str = r#"{"id": 7, "feature": {"type": "solid", "shape": "cylinder", "radius": 3.5, "height": 60, "at": {"origin": [0, 0, -5]}, "mode": "remove"}}"#;

/// The other run, which the test below starts: it does nothing of its own when all tests are run.
#[test]
fn another_run() {
    let Ok(path) = std::env::var(FILE) else { return };
    let mut s = session();
    let mut taken = 0;
    if !path.is_empty() {
        taken = s.offer_saved_answers(&std::fs::read(path).unwrap()).unwrap();
        assert_eq!(s.answers_added(), 0, "what's offered isn't new");
    }
    build(&mut s);
    let (added, built) = (s.answers_added(), sums(&mut s));
    call(&mut s, "feature_edit", EDIT);
    println!("SAID {taken} {added} {} {built} {}", s.answers_added(), sums(&mut s));
}

fn run(path: &str) -> (Vec<u64>, String) {
    let out = Command::new(std::env::current_exe().unwrap()).args(["another_run", "--exact", "--nocapture", "--test-threads=1"]).env(FILE, path).output().unwrap();
    let text = String::from_utf8_lossy(&out.stdout).into_owned();
    assert!(out.status.success(), "{text}\n{}", String::from_utf8_lossy(&out.stderr));
    let said = &text[text.find("SAID ").unwrap() + 5..];
    let mut words = said.lines().next().unwrap().splitn(4, ' ');
    let counts = words.by_ref().take(3).map(|n| n.parse().unwrap()).collect();
    (counts, words.next().unwrap().to_string())
}

#[test]
fn another_run_starts_with_the_answers_and_builds_the_same() {
    let mut s = session();
    build(&mut s);
    let (added, bytes) = (s.answers_added(), s.saved_answers(usize::MAX).unwrap());
    assert!(added > 0);
    assert_eq!(s.answers_added(), added, "taking adds nothing");
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"));
    let path = dir.join(format!("answers-{}", std::process::id()));
    std::fs::write(&path, &bytes).unwrap();
    let (without, with) = (run(""), run(path.to_str().unwrap()));
    std::fs::remove_file(&path).unwrap();
    assert_eq!(with.1, without.1, "the same to the last bit, before and after an edit");
    assert_eq!((without.0[0], without.0[1]), (0, added));
    assert!(with.0[0] > 0);
    assert_eq!(with.0[1], 0, "all of it was known");
    assert!(with.0[2] < without.0[2]);

    assert_eq!(s.offer_saved_answers(&bytes[..bytes.len() - 1]), Err(SavedError::CutOff));
    let mut unnamed = Session::new(PathBuf::from("."));
    assert!(matches!(unnamed.offer_saved_answers(&bytes), Err(SavedError::NotSaveable(_))));
    unnamed.set_build("another build");
    assert_eq!(unnamed.offer_saved_answers(&bytes), Err(SavedError::Build));
}
