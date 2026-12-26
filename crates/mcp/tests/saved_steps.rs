//! Steps saved by one session and taken up by another in place of building them.

use coreshape::saved::{body_bits, SavedError};
use coreshape_document::json::{self, Value};
use coreshape_document::{FeatureId, StepState};
use coreshape_mcp::{set_clock, Session, StepFrom, EARLIER_LIMIT};
use std::path::PathBuf;

fn session(build: &str) -> Session {
    let mut s = Session::new(PathBuf::from("."));
    s.set_build(build);
    s
}

fn call(s: &mut Session, name: &str, args: &str) -> String {
    let v = s.call_safely(name, &json::parse(args).unwrap());
    // A drawing's answer has a picture beside the text.
    let text: String = v.get("content").and_then(Value::as_array).unwrap().iter().filter_map(|c| c.get("text")?.as_str()).collect();
    assert_eq!(v.get("isError"), Some(&Value::Bool(false)), "{text}");
    text
}

fn open(s: &mut Session, text: &str) -> String {
    call(s, "document_open", &Value::obj(vec![("text", Value::str(text))]).to_text()).replace("\"reused\"", "\"rebuilt\"")
}

/// A plate with rounded corners and four tapped holes, one made and three copied, and a sketch on it.
fn plate() -> String {
    let mut s = session("a");
    for (tool, args) in [
        ("parameter_set", r#"{"name": "w", "value": 60}"#),
        ("feature_add", r#"{"feature": {"type": "sketch", "regions": [{"outer": {"type": "rect", "w": "w", "h": 40}}]}}"#),
        ("feature_add", r#"{"feature": {"type": "extrude", "sketch": 1, "length": 8, "mode": "new_body"}}"#),
        ("feature_add", r#"{"feature": {"type": "fillet", "radius": 4, "edges": {"parallel": [0, 0, 1]}}}"#),
        ("feature_add", r#"{"feature": {"type": "hole", "plane": "f2:end", "points": [[10, 10]], "size": "M6", "tapped": {"depth": 5}, "end": "blind", "depth": 6}}"#),
        ("feature_add", r#"{"feature": {"type": "pattern", "of": [4], "direction": [1, 0, 0], "count": 2, "spacing": 30}}"#),
        ("feature_add", r#"{"feature": {"type": "mirror", "of": [4, 5], "point": [0, 20, 0], "normal": [0, 1, 0]}}"#),
    ] {
        call(&mut s, tool, args);
    }
    assert_eq!(s.outcome().holes.len(), 4);
    s.document().save_text()
}

fn save_all(s: &Session) -> Vec<Vec<u8>> {
    s.step_sources().iter().filter(|x| x.from != StepFrom::NotSaveable("a sketch isn't saved, as it's quick to solve".into())).map(|x| s.saved_step(x.feature).unwrap()).collect()
}

fn assert_same(a: &mut Session, b: &mut Session) {
    for tool in ["bodies_list", "faces_list", "edges_list", "holes_list", "document_show"] {
        assert_eq!(call(a, tool, "{}"), call(b, tool, "{}"), "{tool}");
    }
    let (x, y) = (a.outcome().clone(), b.outcome().clone());
    assert!(x.bodies.len() == y.bodies.len() && x.bodies.iter().zip(&y.bodies).all(|(p, q)| body_bits(&p.body) == body_bits(&q.body)));
}

#[test]
fn a_document_opened_with_saved_steps_is_the_one_built_from_nothing() {
    let text = plate();
    let mut first = session("a");
    let built = open(&mut first, &text);
    let sources = first.step_sources();
    assert_eq!(sources.iter().map(|s| s.feature.0).collect::<Vec<_>>(), [1, 2, 3, 4, 5, 6]);
    assert!(matches!(&sources[0].from, StepFrom::NotSaveable(why) if why.contains("a sketch")) && sources[0].key.is_none());
    assert!(sources[1..].iter().all(|s| s.from == StepFrom::Built && s.key.is_some() && s.ms.is_some() && s.bytes.is_none()));
    let saved = save_all(&first);
    assert_eq!(saved.len(), 5);
    // Now it's known how many bytes each takes.
    assert_eq!(first.step_sources()[1..].iter().map(|s| s.bytes).collect::<Vec<_>>(), saved.iter().map(|b| Some(b.len())).collect::<Vec<_>>());

    let mut second = session("a");
    for (bytes, s) in saved.iter().zip(&sources[1..]) {
        let header = second.offer_saved_step(bytes.clone()).unwrap();
        assert_eq!((header.feature, Some(&header.key), header.ms), (s.feature, s.key.as_ref(), s.ms));
    }
    assert_eq!(open(&mut second, &text), built);
    let states: Vec<StepState> = second.outcome().steps.iter().map(|s| s.state.clone()).collect();
    assert_eq!(states, [vec![StepState::Rebuilt], vec![StepState::Reused; 5]].concat());
    let again = second.step_sources();
    assert!(again[1..].iter().zip(&sources[1..]).all(|(a, b)| a.from == StepFrom::Saved && (&a.key, a.ms) == (&b.key, b.ms) && a.bytes.is_some()));
    assert_same(&mut first, &mut second);
    // A drawing of either, with its threads and its hole diameters, is the same.
    let drawing = |s: &mut Session| {
        call(s, "drawing_new", "{}");
        call(s, "drawing_export", r#"{"format": "svg"}"#)
    };
    let svg = drawing(&mut first);
    assert!(svg == drawing(&mut second), "the drawings differ");
    assert_eq!(svg.matches(">Ø5</text>").count(), 4, "each hole at its tap drill's diameter");
    // Saved again from there, the bytes are the same.
    assert!(save_all(&second) == saved);
    // And with an early dimension changed, which only what depends on it goes by.
    for s in [&mut first, &mut second] {
        call(s, "parameter_set", r#"{"name": "w", "value": 64}"#);
    }
    let mut fresh = session("a");
    open(&mut fresh, &first.document().save_text());
    assert_same(&mut first, &mut second);
    assert_same(&mut fresh, &mut second);
    // Put back, it's what it was.
    call(&mut second, "parameter_set", r#"{"name": "w", "value": 60}"#);
    let mut fresh = session("a");
    open(&mut fresh, &text);
    assert_same(&mut fresh, &mut second);
}

#[test]
fn offers_are_for_one_document_and_one_build() {
    let text = plate();
    let mut first = session("a");
    open(&mut first, &text);
    let saved = save_all(&first);
    let from = |s: &Session| s.step_sources().iter().filter(|x| x.from == StepFrom::Saved).count();
    // Another build refuses them, and so does one without a name.
    assert_eq!(session("b").offer_saved_step(saved[0].clone()), Err(SavedError::Build));
    let mut nameless = Session::new(PathBuf::from("."));
    assert!(matches!(nameless.offer_saved_step(saved[0].clone()), Err(SavedError::NotSaveable(_))));
    open(&mut nameless, &text);
    assert!(nameless.step_sources().is_empty() && nameless.saved_step(FeatureId(2)).is_err());
    // Let go of by hand, or by another build's name.
    for how in 0..2 {
        let mut s = session("a");
        saved.iter().for_each(|b| drop(s.offer_saved_step(b.clone()).unwrap()));
        if how == 0 {
            s.drop_saved_offers();
        } else {
            s.set_build("b");
        }
        open(&mut s, &text);
        assert_eq!(from(&s), 0);
    }
    // Offered, but another document is opened: nothing of it is left for the next.
    let mut s = session("a");
    saved.iter().for_each(|b| drop(s.offer_saved_step(b.clone()).unwrap()));
    open(&mut s, r#"{"format": "coreshape-document", "version": 1, "features": []}"#);
    open(&mut s, &text);
    assert_eq!(from(&s), 0);
    // And offered for this one, they're there.
    let mut s = session("a");
    saved.iter().for_each(|b| drop(s.offer_saved_step(b.clone()).unwrap()));
    open(&mut s, &text);
    assert_eq!(from(&s), 5);
}

fn offer(s: &mut Session, saved: &[Vec<u8>]) {
    saved.iter().for_each(|b| drop(s.offer_saved_step(b.clone()).unwrap()));
}

fn select(s: &mut Session, tab: u32) {
    call(s, "tab_select", &format!("{{\"tab\": {tab}}}"));
}

/// Which steps of the Part Studio being worked on are from bytes.
fn from_bytes(s: &Session) -> Vec<u32> {
    s.step_sources().iter().filter(|x| x.from == StepFrom::Saved).map(|x| x.feature.0).collect()
}

/// The plate, another Part Studio, and one that's the plate again with wider hole spacing, as a project's text, and every
/// step of all three.
fn three_studios() -> (String, Vec<Vec<u8>>) {
    let mut s = session("a");
    open(&mut s, &plate());
    call(&mut s, "tab_new", r#"{"type": "part_studio"}"#);
    call(&mut s, "feature_add", r#"{"feature": {"type": "solid", "shape": "box", "dx": 20, "dy": 20, "dz": 20, "mode": "new_body"}}"#);
    call(&mut s, "feature_add", r#"{"feature": {"type": "chamfer", "distance": 2, "edges": "all"}}"#);
    call(&mut s, "tab_new", r#"{"type": "part_studio"}"#);
    let v = json::parse(&s.with_project(|p| p.save_text())).unwrap();
    let mut text = v.to_text();
    let document = |k: usize| v.get("tabs").and_then(Value::as_array).unwrap()[k].get("document").unwrap().to_text();
    let copy = document(0).replace("\"spacing\":30", "\"spacing\":32");
    assert_ne!(copy, document(0));
    let at = text.rfind(&document(2)).unwrap();
    text.replace_range(at..at + document(2).len(), &copy);
    let mut s = session("a");
    open(&mut s, &text);
    let mut saved = Vec::new();
    for (tab, steps) in [(1, 5), (2, 2), (3, 5)] {
        select(&mut s, tab);
        s.outcome();
        let its = save_all(&s);
        assert_eq!(its.len(), steps);
        saved.extend(its);
    }
    // The third has three steps that are the first's very own, and one is enough for both. The time each took is in the
    // bytes, and differs.
    let mut other = session("a");
    let mut seen = std::collections::HashSet::new();
    saved.retain(|b| seen.insert(other.offer_saved_step(b.clone()).unwrap().key));
    assert_eq!(saved.len(), 9);
    (text, saved)
}

#[test]
fn every_part_studio_takes_whats_its_own_whenever_its_got_to() {
    let (text, saved) = three_studios();
    let (mut s, mut plain) = (session("a"), session("a"));
    offer(&mut s, &saved);
    assert_eq!(open(&mut s, &text), open(&mut plain, &text));
    assert_eq!(from_bytes(&s), [2, 3, 4, 5, 6]);
    // With the bar rolled back at first, and then down.
    select(&mut s, 3);
    s.outcome_upto(Some(2));
    assert_eq!(from_bytes(&s), [2, 3]);
    call(&mut s, "tab_new", r#"{"type": "assembly"}"#);
    s.outcome_upto(Some(3));
    assert_eq!(from_bytes(&s), [2, 3, 4]);
    s.outcome_upto(None);
    assert_eq!(from_bytes(&s), [2, 3, 4, 5, 6]);
    select(&mut s, 2);
    s.outcome();
    assert_eq!(from_bytes(&s), [1, 2]);
    for tab in 1..=3 {
        select(&mut s, tab);
        select(&mut plain, tab);
        assert_same(&mut s, &mut plain);
    }
}

#[test]
fn offers_go_with_the_document_they_were_for() {
    let (text, saved) = three_studios();
    let bad = [r#"{"text": "{"}"#, r#"{"path": "../../nothing.json"}"#, r#"{}"#, r#"{"text": "{}", "nonsense": 1}"#];
    for how in 0..bad.len() + 5 {
        let mut s = session("a");
        offer(&mut s, &saved);
        open(&mut s, &text);
        // None of the second one's have been taken yet. What's offered now is for the next document.
        offer(&mut s, &saved);
        let mut kept = true;
        if let Some(args) = bad.get(how) {
            // It can't be opened, so the one that's open stays, with what it had.
            assert_eq!(s.call_safely("document_open", &json::parse(args).unwrap()).get("isError"), Some(&Value::Bool(true)), "{args}");
        } else {
            kept = false;
            match how - bad.len() {
                0 => s.drop_saved_offers(),
                1 => s.set_build("b"),
                2 => {
                    // Taken over by this one, which is the same, and gone by the next.
                    open(&mut s, &text);
                    open(&mut s, &text);
                }
                3 => {
                    call(&mut s, "document_new", "{}");
                    open(&mut s, &text);
                }
                _ => {
                    // From another tab, those of the one being worked on go too.
                    select(&mut s, 2);
                    s.drop_saved_offers();
                }
            }
        }
        select(&mut s, 2);
        s.outcome();
        assert_eq!(from_bytes(&s), if kept { vec![1, 2] } else { vec![] }, "{how}");
        // And nothing that was meant for the one that couldn't be opened is left for the next, but for what's built.
        call(&mut s, "document_new", "{}");
        open(&mut s, &text);
        select(&mut s, 2);
        s.outcome();
        assert!(from_bytes(&s).is_empty(), "{how}");
    }
    // Nothing waits after a document that couldn't be opened either, with nothing opened in between.
    for args in bad {
        let mut s = session("a");
        offer(&mut s, &saved);
        s.call_safely("document_open", &json::parse(args).unwrap());
        open(&mut s, &text);
        assert!(from_bytes(&s).is_empty(), "{args}");
    }
}

#[test]
fn a_build_named_late_is_for_what_was_built_before_too() {
    let text = plate();
    let mut first = session("a");
    open(&mut first, &text);
    let keys = |s: &Session| s.step_sources().iter().map(|x| x.key.clone()).collect::<Vec<_>>();
    let mut s = Session::new(PathBuf::from("."));
    open(&mut s, &text);
    s.set_build("a");
    let sources = s.step_sources();
    assert!(sources[1..].iter().all(|x| x.key.is_none() && matches!(&x.from, StepFrom::NotSaveable(why) if why.contains("after the next rebuild"))));
    assert!(matches!(s.saved_step(FeatureId(3)), Err(SavedError::NotSaveable(_))));
    // The next rebuild gives everything its key, and builds nothing for it.
    s.outcome_upto(Some(2));
    assert_eq!(keys(&s).iter().flatten().count(), 2);
    call(&mut s, "rebuild", "{}");
    assert_eq!(s.outcome().rebuilt_count(), 0);
    assert_eq!(keys(&s), keys(&first));
    assert_eq!(keys(&s).iter().flatten().count(), 5);
    let mut second = session("a");
    offer(&mut second, &save_all(&s));
    open(&mut second, &text);
    assert_eq!(from_bytes(&second), [2, 3, 4, 5, 6]);
}

#[test]
fn how_much_is_kept_of_earlier_results_is_the_apps_to_say() {
    thread_local!(static NOW: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) });
    set_clock(|| NOW.with(|n| n.replace(n.get() + 500.0)));
    // How many steps are built when a dimension of the plate is changed, and when it's changed back.
    let there_and_back = |s: &mut Session| {
        [64, 60].map(|w| {
            call(s, "parameter_set", &format!(r#"{{"name": "w", "value": {w}}}"#));
            s.outcome().rebuilt_count()
        })
    };
    let (text, _) = three_studios();
    let mut s = session("a");
    open(&mut s, &text);
    assert_eq!(there_and_back(&mut s), [6, 1]);
    // It holds at once, for each Part Studio, and for those opened after.
    call(&mut s, "parameter_set", r#"{"name": "w", "value": 64}"#);
    s.set_earlier_limit(0);
    call(&mut s, "parameter_set", r#"{"name": "w", "value": 60}"#);
    assert_eq!(s.outcome().rebuilt_count(), 6);
    for how in 0..3 {
        match how {
            0 => select(&mut s, 3),
            1 => drop(open(&mut s, &text)),
            _ => {
                call(&mut s, "document_new", "{}");
                open(&mut s, &text);
                select(&mut s, 3);
            }
        }
        s.outcome();
        assert_eq!(there_and_back(&mut s), [6, 6], "{how}");
    }
    let block = |s: &mut Session| {
        call(s, "tab_new", r#"{"type": "part_studio"}"#);
        call(s, "parameter_set", r#"{"name": "w", "value": 60}"#);
        call(s, "feature_add", r#"{"feature": {"type": "solid", "shape": "box", "dx": "w", "dy": 20, "dz": 20, "mode": "new_body"}}"#);
        there_and_back(s)
    };
    assert_eq!(block(&mut s), [1, 1]);
    s.set_earlier_limit(EARLIER_LIMIT);
    assert_eq!(block(&mut s), [1, 0]);
    select(&mut s, 1);
    s.outcome();
    assert_eq!(there_and_back(&mut s), [6, 1]);
}

#[test]
fn a_step_as_json() {
    let mut s = session("a");
    open(&mut s, &plate());
    s.saved_step(FeatureId(2)).unwrap();
    let list: Vec<Value> = s.step_sources().iter().map(|x| json::parse(&x.json()).unwrap()).collect();
    let word = |v: &Value, key: &str| v.get(key).and_then(Value::as_str).map(str::to_string);
    assert_eq!((word(&list[0], "from").as_deref(), word(&list[0], "why").is_some(), word(&list[0], "key")), (Some("no"), true, None));
    assert_eq!((word(&list[1], "from").as_deref(), word(&list[1], "key").unwrap().len()), (Some("built"), 64));
    assert!(list[1].get("bytes").and_then(Value::as_f64).unwrap() > 500.0 && list[1].get("ms").and_then(Value::as_f64).is_some());
    assert!(list[2].get("bytes").is_none() && list[1].get("feature") == Some(&Value::Num(2.0)));
}
