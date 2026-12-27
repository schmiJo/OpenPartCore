//! Steps kept as bytes: a document opened with them is the one built from nothing, to the last bit, whatever was kept and
//! whatever is changed after, and bytes that aren't right are never worse than none.

use coreshape::saved::{body_bits, SavedError};
use coreshape_document::json::{self, Value};
use coreshape_document::*;
use std::collections::BTreeSet;
use std::sync::Arc;

const BUILD: &str = "a build";

fn open(text: &str) -> Document {
    let mut doc = Document::load_text(text).unwrap();
    doc.keep_step_keys(true);
    doc
}

/// Everything an outcome says, but whether a step was built or taken.
fn all_of(o: &Outcome) -> (Vec<String>, Vec<Vec<u64>>) {
    let mut out: Vec<String> = o.steps.iter().map(|s| format!("{:?} {} {:?} {:?}", s.id, s.kind, s.notes, if s.state == StepState::Reused { &StepState::Rebuilt } else { &s.state })).collect();
    out.extend(o.bodies.iter().map(|b| format!("{:?} {:?} {} {}", b.id, b.name, b.first_face, b.first_edge)));
    out.extend(o.body.iter().flat_map(|b| face_keys(b)).chain(o.hole_keys()).chain(o.gear_keys()).map(|k| k.text()));
    out.extend(o.body.iter().map(|b| format!("{:x}", coreshape::mass_properties(b).volume.to_bits())));
    out.push(format!("{:?} {:?} {:?}", o.planes, o.holes, o.gears));
    (out, o.bodies.iter().map(|b| body_bits(&b.body)).collect())
}

fn save_all(doc: &Document) -> Vec<Vec<u8>> {
    doc.step_sources(BUILD).iter().filter(|s| s.key.is_some()).map(|s| doc.saved_step(s.feature, BUILD).unwrap()).collect()
}

fn with(text: &str, saved: &[Vec<u8>]) -> Document {
    let mut doc = open(text);
    saved.iter().for_each(|b| doc.offer_step(SavedStep::new(b.clone(), BUILD).unwrap()));
    doc
}

fn taken(doc: &Document) -> Vec<u32> {
    doc.step_sources(BUILD).iter().filter(|s| s.from == StepFrom::Saved).map(|s| s.feature.0).collect()
}

/// Documents that between them have every kind of feature, from the other tests here.
fn kinds() -> Vec<String> {
    let Value::Arr(list) = json::parse(include_str!("every_kind.json")).unwrap() else { panic!() };
    list.iter().map(Value::to_text).collect()
}

/// A plate cut from a sketch, with a rounded edge, a tapped hole, three copies of it, and all of that mirrored.
const PLATE: &str = r#"{"format": "coreshape-document", "version": 1,
    "parameters": [{"name": "w", "value": 60}, {"name": "r", "value": 2}, {"name": "gap", "value": 8}],
    "features": [
        {"id": 1, "name": "Outline", "type": "sketch", "regions": [{"outer": {"type": "rect", "w": "w", "h": 40}}]},
        {"id": 2, "name": "Plate", "type": "extrude", "sketch": 1, "length": 8, "mode": "new_body"},
        {"id": 3, "name": "Round", "type": "fillet", "edges": {"between": ["f2:end", "f2:side.1"]}, "radius": "r"},
        {"id": 4, "name": "Tapped", "type": "hole", "plane": "f2:end", "points": [[8, 8]], "size": "M5", "tapped": {"depth": 5}, "end": "blind", "depth": 6},
        {"id": 5, "name": "Row", "type": "pattern", "of": [4], "direction": [1, 0, 0], "count": 3, "spacing": "gap"},
        {"id": 6, "name": "Other row", "type": "mirror", "of": [4, 5], "point": [0, 20, 0], "normal": [0, 1, 0]},
        {"id": 7, "name": "Post", "type": "solid", "shape": "cylinder", "radius": 3, "height": 20, "at": {"origin": [50, 20, 0]}, "mode": "new_body"}
    ]}"#;

#[test]
fn every_kind_of_step_comes_back_the_same_or_says_why_not() {
    let mut saved_kinds = BTreeSet::new();
    let mut refused = BTreeSet::new();
    for text in kinds() {
        let mut doc = open(&text);
        let o = doc.rebuild(None);
        assert_eq!(o.failed, None, "{:?}", o.steps);
        let want = all_of(&o);
        for s in doc.step_sources(BUILD) {
            let kind = doc.feature(s.feature).unwrap().op.kind();
            match (&s.from, doc.saved_step(s.feature, BUILD)) {
                (StepFrom::Built, Ok(bytes)) => {
                    // This one alone from bytes, and everything before and after it built.
                    let mut one = with(&text, &[bytes]);
                    assert_eq!(all_of(&one.rebuild(None)), want, "{kind}");
                    assert_eq!(taken(&one), [s.feature.0], "{kind}");
                    saved_kinds.insert(kind);
                }
                (StepFrom::NotSaveable(why), Err(SavedError::NotSaveable(same))) if *why == same => {
                    refused.insert(kind);
                }
                other => panic!("{kind}: {other:?}"),
            }
        }
        let mut all = with(&text, &save_all(&doc));
        assert_eq!(all_of(&all.rebuild(None)), want);
        assert!(all.step_sources(BUILD).iter().all(|s| s.from != StepFrom::Built));
    }
    assert_eq!(Vec::from_iter(&refused), [&"constrained_sketch", &"import_step", &"import_step_parts", &"sketch"]);
    // A new kind has to be added to these, and to `every_kind.json`.
    let kinds = [
        "bend", "boolean", "chamfer", "convert", "copy_faces", "delete_bodies", "delete_face", "draft", "extend", "extrude", "fill", "fillet", "fillet_radii", "flange", "full_round", "gear", "helix", "hem", "hole",
        "join", "loft", "mirror", "mutual_trim", "offset", "pattern", "plane", "revolve", "rib", "rip", "sew", "sheet_metal", "shell", "solid", "split", "sweep", "tab", "thicken", "transform", "trim",
    ];
    assert_eq!(Vec::from_iter(saved_kinds), kinds);
}

#[test]
fn a_change_after_opening_gives_what_it_gives_from_nothing() {
    let mut first = open(PLATE);
    first.rebuild(None);
    let saved = save_all(&first);
    assert_eq!(saved.len(), 6);
    for (name, to) in [("w", 66.0), ("r", 1.5), ("gap", 9.0)] {
        // With all of them, and with some, so that what's built goes on from what isn't.
        for keep in [0b111111u32, 0b010101, 0b101010, 0b000110, 0b111000] {
            let picked: Vec<Vec<u8>> = saved.iter().enumerate().filter(|(k, _)| keep >> k & 1 == 1).map(|(_, b)| b.clone()).collect();
            let mut doc = with(PLATE, &picked);
            assert_eq!(all_of(&doc.rebuild(None)), all_of(&first.rebuild(None)));
            assert_eq!(taken(&doc).len(), picked.len());
            let mut fresh = open(PLATE);
            doc.set_parameter(name, to).unwrap();
            fresh.set_parameter(name, to).unwrap();
            assert_eq!(all_of(&doc.rebuild(None)), all_of(&fresh.rebuild(None)), "{name} {keep:b}");
        }
        // Offered to the changed document, only what doesn't depend on the change is taken.
        let mut changed = open(PLATE);
        changed.set_parameter(name, to).unwrap();
        let want = all_of(&changed.rebuild(None));
        let mut offered = with(&changed.save_text(), &saved);
        assert_eq!(all_of(&offered.rebuild(None)), want);
        assert_eq!(taken(&offered), if name == "w" { vec![7] } else if name == "r" { vec![2, 7] } else { vec![2, 3, 4, 7] });
    }
}

#[test]
fn copies_are_made_of_a_step_from_bytes() {
    let mut first = open(PLATE);
    let want = all_of(&first.rebuild(None));
    let hole = first.saved_step(FeatureId(4), BUILD).unwrap();
    let mut doc = with(PLATE, &[hole]);
    let o = doc.rebuild(None);
    assert_eq!(o.holes.len(), 6);
    assert_eq!(all_of(&o), want);
    assert_eq!(taken(&doc), [4]);
}

#[test]
fn damaged_bytes_are_refused_or_built_instead() {
    let mut first = open(PLATE);
    let want = all_of(&first.rebuild(None));
    let bytes = first.saved_step(FeatureId(6), BUILD).unwrap();
    let mut offered = 0;
    let mut check = |bytes: Vec<u8>, what: &str| {
        let Ok(saved) = SavedStep::new(bytes, BUILD) else { return };
        offered += 1;
        let mut doc = open(PLATE);
        doc.offer_step(saved);
        assert_eq!(all_of(&doc.rebuild(None)), want, "{what}");
        assert!(taken(&doc).is_empty(), "{what} was taken");
    };
    // All of the header, and a sample of the rest.
    for at in (0..140).chain((140..bytes.len()).step_by(bytes.len() / 150)) {
        let mut b = bytes.clone();
        b[at] ^= 1 << (at % 8);
        check(b, &format!("byte {at} changed"));
        check(bytes[..at].to_vec(), &format!("{at} bytes"));
    }
    check([&bytes[..], &[0]].concat(), "a byte more");
    assert!(offered > 300, "{offered}");
    // The version, the machine and the build say what they are.
    let changed = |at: usize| {
        let mut b = bytes.clone();
        b[at] ^= 64;
        SavedStep::new(b, BUILD).err()
    };
    assert_eq!(changed(0), Some(SavedError::Damaged));
    assert_eq!(changed(8), Some(SavedError::Version { found: STEP_VERSION ^ 64, wanted: STEP_VERSION }));
    assert_eq!((changed(12), changed(48)), (Some(SavedError::Target), Some(SavedError::Build)));
    assert_eq!(SavedStep::new(bytes[..90].to_vec(), BUILD).err(), Some(SavedError::CutOff));
    assert_eq!(SavedStep::new(bytes.clone(), "another").err(), Some(SavedError::Build));
    assert_eq!(SavedStep::new(b"ISO-10303-21;".to_vec(), BUILD).err(), Some(SavedError::Damaged));
}

#[test]
fn whats_offered_waits_until_its_step_is_got_to_and_goes_when_its_taken() {
    let mut first = open(PLATE);
    let built = all_of(&first.rebuild(None));
    let saved: Vec<Arc<SavedStep>> = save_all(&first).into_iter().map(|b| Arc::new(SavedStep::new(b, BUILD).unwrap())).collect();
    let held = || saved.iter().map(|s| Arc::strong_count(s) - 1).collect::<Vec<_>>();
    // Two documents share them, and each takes them for itself.
    let mut docs = [open(PLATE), open(PLATE)];
    docs.iter_mut().for_each(|d| saved.iter().for_each(|s| d.offer_step(s.clone())));
    assert_eq!(held(), [2; 6]);
    // Rolled back to before the hole, and with the post suppressed.
    let [doc, other] = &mut docs;
    doc.suppress(FeatureId(7), true).unwrap();
    doc.rebuild(Some(2));
    assert_eq!((taken(doc), held()), (vec![2, 3], vec![1, 1, 2, 2, 2, 2]));
    // Another rebuild in between changes nothing, and neither does one of another state.
    doc.rebuild(Some(0));
    doc.set_parameter("gap", 9.0).unwrap();
    doc.rebuild(Some(4));
    doc.set_parameter("gap", 8.0).unwrap();
    // The hole was taken then, and the row was built with another gap.
    assert_eq!(held(), [1, 1, 1, 2, 2, 2]);
    doc.rebuild(None);
    assert_eq!((taken(doc), held()), (vec![2, 3, 4, 5, 6], vec![1, 1, 1, 1, 1, 2]));
    doc.suppress(FeatureId(7), false).unwrap();
    assert!(all_of(&doc.rebuild(None)) == built);
    assert_eq!((taken(doc), held()), (vec![2, 3, 4, 5, 6, 7], vec![1; 6]));
    assert!(all_of(&other.rebuild(None)) == built);
    assert_eq!((taken(other), held()), (vec![2, 3, 4, 5, 6, 7], vec![0; 6]));
}

#[test]
fn a_step_has_to_be_built_to_be_saved() {
    let mut first = open(PLATE);
    assert!(first.step_sources(BUILD).is_empty());
    first.rebuild(None);
    let saved = save_all(&first);
    let mut doc = with(PLATE, &saved);
    doc.drop_step_offers();
    doc.rebuild(None);
    assert!(taken(&doc).is_empty());
    // Changed and not built since, a step isn't what its bytes would say, and neither is one after a failure.
    let ids = |d: &Document| d.step_sources(BUILD).iter().map(|s| s.feature.0).collect::<Vec<_>>();
    doc.set_parameter("r", 1.0).unwrap();
    assert_eq!(ids(&doc), [1, 2, 4, 5, 6, 7]);
    assert!(doc.saved_step(FeatureId(3), BUILD).is_err());
    doc.set_parameter("r", 1000.0).unwrap();
    assert_eq!(doc.rebuild(None).failed, Some(2));
    assert_eq!(ids(&doc), [1, 2]);
    assert!(doc.saved_step(FeatureId(5), BUILD).is_err() && doc.saved_step(FeatureId(70), BUILD).is_err());
}

#[test]
fn a_key_is_of_the_build_and_of_everything_before() {
    let keys = |text: &str, build: &str| {
        let mut doc = open(text);
        doc.rebuild(None);
        doc.step_sources(build).into_iter().filter_map(|s| s.key).collect::<Vec<_>>()
    };
    let a = keys(PLATE, BUILD);
    assert_eq!(a, keys(PLATE, BUILD));
    assert!(a.iter().zip(keys(PLATE, "another")).all(|(x, y)| *x != y));
    // An app's names change nothing. The post depends on nothing before it, and all the rest on the sketch.
    assert_eq!(a, keys(&PLATE.replace("Outline", "Base"), BUILD));
    let b = keys(&PLATE.replace("\"h\": 40", "\"h\": 41"), BUILD);
    assert_eq!(a.iter().zip(&b).map(|(x, y)| x == y).collect::<Vec<_>>(), [false, false, false, false, false, true]);
}

#[test]
fn how_long_a_step_took_stays_with_it() {
    thread_local!(static NOW: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) });
    // Every look at this clock finds it a quarter of a second on.
    set_clock(|| NOW.with(|n| n.replace(n.get() + 250.0)));
    let mut first = open(PLATE);
    first.rebuild(None);
    assert!(first.step_sources(BUILD).iter().all(|s| s.ms == Some(250.0)));
    set_clock(|| NOW.with(|n| n.replace(n.get() + 1.0)));
    let mut doc = with(PLATE, &save_all(&first)[..2]);
    doc.rebuild(None);
    assert_eq!(doc.step_sources(BUILD).iter().map(|s| s.ms.unwrap()).collect::<Vec<_>>(), [1.0, 250.0, 250.0, 1.0, 1.0, 1.0, 1.0]);
    // One that goes backwards says nothing.
    set_clock(|| NOW.with(|n| n.replace(n.get() - 1.0)));
    let mut doc = open(PLATE);
    doc.rebuild(None);
    assert!(doc.step_sources(BUILD).iter().all(|s| s.ms.is_none()));
}
