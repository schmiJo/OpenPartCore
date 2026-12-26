//! Checks and times saved steps on documents: builds each from nothing, saves every step that can be, opens it again with all
//! of them, with every other one, and with the rest, and once more with its parameters changed, and compares everything there
//! is to the last bit each time. Prints ids, kinds, sizes and times, and nothing else out of a document.
//!
//! cargo run --release -p coreshape-document --example saved_steps -- <document.json or folder>... [--each]

use coreshape::saved::body_bits;
use coreshape_document::*;
use std::collections::BTreeMap;
use std::time::Instant;

const BUILD: &str = "this one";

fn timed<T>(f: impl FnOnce() -> T) -> (T, f64) {
    let t = Instant::now();
    let out = f();
    (out, t.elapsed().as_secs_f64() * 1e3)
}

/// Everything an outcome says, but whether a step was built or not.
fn all_of(o: &Outcome) -> (String, Vec<Vec<u64>>) {
    let steps: Vec<String> = o.steps.iter().map(|s| format!("{} {} {:?} {:?}", s.id.0, s.kind, s.notes, if s.state == StepState::Reused { &StepState::Rebuilt } else { &s.state })).collect();
    let keys = |v: Vec<FaceKey>| v.iter().map(FaceKey::text).collect::<Vec<_>>();
    let faces = o.body.as_ref().map_or(Vec::new(), |b| keys(face_keys(b)));
    let names: Vec<String> = o.bodies.iter().map(|b| format!("{} {:?} {} {}", b.id.text(), b.name, b.first_face, b.first_edge)).collect();
    let volume = o.body.as_ref().map(|b| coreshape::mass_properties(b).volume.to_bits());
    (format!("{steps:?} {names:?} {volume:?} {faces:?} {:?} {:?} {:?} {:?} {:?}", o.planes, o.holes, o.gears, keys(o.hole_keys()), keys(o.gear_keys())), o.bodies.iter().map(|b| body_bits(&b.body)).collect())
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let each = args.iter().any(|a| a == "--each");
    let mut files = Vec::new();
    for a in args.iter().filter(|a| !a.starts_with("--")) {
        match std::fs::read_dir(a) {
            Ok(dir) => files.extend(dir.map(|e| e.unwrap().path())),
            Err(_) => files.push(a.into()),
        }
    }
    files.sort();
    // For each kind: how many were saved, and why the others weren't.
    let mut kinds: BTreeMap<&str, (usize, BTreeMap<String, usize>)> = BTreeMap::new();
    let (mut documents, mut wrong, mut taken) = (0, 0, 0);
    for file in files {
        let Ok(text) = std::fs::read_to_string(&file) else { continue };
        let open = || Document::load_text(&text);
        let Ok(mut doc) = open() else { continue };
        documents += 1;
        doc.keep_step_keys(true);
        let (built, from_nothing) = timed(|| doc.rebuild(None));
        let want = all_of(&built);
        let kind = |id: FeatureId| doc.feature(id).unwrap().op.kind();
        let mut saved: Vec<Vec<u8>> = Vec::new();
        let (mut writing, mut reading) = (0.0, 0.0);
        for s in doc.step_sources(BUILD) {
            let entry = kinds.entry(kind(s.feature)).or_default();
            let (bytes, wrote) = timed(|| doc.saved_step(s.feature, BUILD));
            match bytes {
                Ok(bytes) => {
                    entry.0 += 1;
                    assert_eq!(SavedStep::new(bytes.clone(), BUILD).unwrap().header.key, s.key.clone().unwrap());
                    let (whole, read) = timed(|| SavedStep::new(bytes.clone(), BUILD).unwrap().is_whole());
                    assert!(whole);
                    writing += wrote;
                    reading += read;
                    if each {
                        println!("f{} {}: {:.0} ms to build, {} bytes, {wrote:.1} ms to write, {read:.1} ms to read", s.feature.0, kind(s.feature), s.ms.unwrap_or(f64::NAN), bytes.len());
                    }
                    saved.push(bytes);
                }
                Err(why) => *entry.1.entry(why.to_string()).or_default() += 1,
            }
        }
        let say = |what: &str, got: &Outcome, want: &(String, Vec<Vec<u64>>), wrong: &mut usize| {
            if all_of(got) != *want {
                *wrong += 1;
                println!("{}: {what} comes out otherwise", file.display());
            }
        };
        for (what, picked) in [("all", None), ("every other one", Some(0)), ("the rest", Some(1))] {
            let mut again = open().unwrap();
            for (_, b) in saved.iter().enumerate().filter(|(k, _)| picked.is_none_or(|p| k % 2 == p)) {
                again.offer_step(SavedStep::new(b.clone(), BUILD).unwrap());
            }
            let (o, ms) = timed(|| again.rebuild(None));
            say(what, &o, &want, &mut wrong);
            let sources = again.step_sources(BUILD);
            if picked.is_none() {
                let not = sources.iter().filter(|s| s.from == StepFrom::Built).count();
                let from = sources.iter().filter(|s| s.from == StepFrom::Saved).count();
                taken += from;
                if not > 0 || from != saved.len() {
                    wrong += 1;
                    println!("{}: {from} of {} taken, {not} built", file.display(), saved.len());
                }
                if each {
                    println!("{from} steps, {} bytes in all; {from_nothing:.0} ms from nothing, {ms:.0} ms with them; writing {writing:.0} ms, reading {reading:.0} ms", saved.iter().map(Vec::len).sum::<usize>());
                }
            }
            // And after its parameters change, which can well make it fail, and then has to fail the same.
            for p in again.parameters().to_vec().iter().take(2) {
                if again.environment().unwrap()[&p.name] == 0.0 {
                    continue;
                }
                let to = Expr::parse(&format!("({}) * 1.03", p.value)).unwrap();
                let mut fresh = open().unwrap();
                fresh.set_parameter(&p.name, to.clone()).unwrap();
                again.set_parameter(&p.name, to).unwrap();
                say(&format!("{what}, with a parameter changed"), &again.rebuild(None), &all_of(&fresh.rebuild(None)), &mut wrong);
                again.set_parameter(&p.name, p.value.clone()).unwrap();
                say(&format!("{what}, with a parameter put back"), &again.rebuild(None), &want, &mut wrong);
            }
        }
    }
    for (kind, (n, why)) in &kinds {
        println!("{kind}: {n} saved{}", why.iter().map(|(w, n)| format!("; {n} not: {w}")).collect::<String>());
    }
    println!("{documents} documents, {taken} steps taken from bytes, {wrong} differences");
}
