//! A feature that failed isn't worked out again until something it could depend on changes, and then it is.

use coreshape::progress;
use coreshape_document::*;
use std::cell::RefCell;
use std::rc::Rc;

fn op(text: &str) -> Op {
    read_op(&json::parse(text).unwrap(), &[]).unwrap_or_else(|e| panic!("{text}: {e}"))
}

/// Rebuilds, and gives which features were worked out and why the first one failed.
fn rebuilt(doc: &mut Document) -> (Vec<u32>, Option<String>) {
    let ran: Rc<RefCell<Vec<u32>>> = Rc::default();
    let told = ran.clone();
    progress::set_hook(move |p| {
        if let (Some(f), "rebuild") = (p.feature, p.stage) {
            told.borrow_mut().push(f);
        }
    });
    let o = doc.rebuild(None);
    progress::clear();
    let why = o.steps.iter().find_map(|s| if let StepState::Failed(why) = &s.state { Some(why.clone()) } else { None });
    let mut list = ran.borrow().clone();
    list.dedup();
    (list, why)
}

#[test]
fn a_failure_is_kept_until_something_changes() {
    let mut doc = Document::new();
    doc.set_parameter("h", 20.0).unwrap();
    doc.set_parameter("r", 30.0).unwrap();
    doc.add(op(r#"{"type":"solid","shape":"box","dx":20,"dy":20,"dz":"h"}"#)).unwrap();
    doc.add(op(r#"{"type":"fillet","edges":"all","radius":"r"}"#)).unwrap();
    let (ran, why) = rebuilt(&mut doc);
    assert_eq!(ran, [1, 2]);
    let why = why.expect("a radius of 30 doesn't fit");

    // Nothing changed, and then a later feature was added: it's still the same, and nothing is worked out for it.
    assert_eq!(rebuilt(&mut doc), (vec![], Some(why.clone())));
    let later = doc.add(op(r#"{"type":"solid","shape":"sphere","radius":4,"mode":"new_body"}"#)).unwrap();
    assert_eq!(rebuilt(&mut doc), (vec![], Some(why.clone())));

    // What's before it changed, so it's worked out again.
    doc.set_parameter("h", 22.0).unwrap();
    let (ran, again) = rebuilt(&mut doc);
    assert!(ran == [1, 2] && again.is_some(), "{ran:?}");

    // It's put right, and then wrong again as before: neither takes the other's answer.
    doc.set_parameter("r", 2.0).unwrap();
    assert_eq!(rebuilt(&mut doc), (vec![2, later.0], None));
    doc.set_parameter("r", 30.0).unwrap();
    let (ran, wrong) = rebuilt(&mut doc);
    assert_eq!((ran, wrong), (vec![2], again));
}
