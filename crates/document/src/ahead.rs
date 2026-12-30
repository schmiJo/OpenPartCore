//! Building steps ahead of their turn, side by side, when some don't need what others are still busy with: a lid while the box
//! under it is being rounded, say.
//!
//! The rebuild still goes through the history one step after another, and is what decides. When it comes to a step that has to be
//! built, the steps from there on are looked through for all that can be, and each result is put down under the key it was
//! built for. The rebuild takes one only if it's for the very key it has worked out itself by then, and builds the step
//! otherwise. So what comes out can't depend on what was done here, only how long it takes.
//!
//! Most steps go by nothing but what's in their key, and start as soon as that's there. Some see a little more, as a fillet does
//! that counts its edges among those of all the parts. Those only start when every step before them is finished, and are only
//! taken if those steps came to the same in the rebuild.

use crate::hole::Listed;
use crate::{Document, Env, FeatureId, Held, Key, RunResult, SketchFault};
#[cfg(not(target_arch = "wasm32"))]
use crate::{looks_around, Body, BodyId, Cached, Mode, Op, SplitTool};
use crate::look_up::QueryFault;
use std::collections::HashMap;
use std::sync::Arc;

/// Why a step failed.
#[derive(Clone)]
pub(crate) struct Refused {
    pub why: String,
    pub faults: Vec<SketchFault>,
    pub query_fault: Option<Arc<QueryFault>>,
}

/// A step's result from before its turn.
#[derive(Clone)]
pub(crate) struct Early {
    feature: FeatureId,
    key: u64,
    /// What all the steps before it had come to, if it could depend on more of that than its key says.
    before: Option<u64>,
    pub ran: Result<RunResult, Refused>,
    pub ms: Option<f64>,
}

impl Early {
    /// Whether it's what the step would come to now.
    fn is_for(&self, feature: FeatureId, key: u64, before: Option<u64>) -> bool {
        self.feature == feature && self.key == key && (self.before.is_none() || self.before == before)
    }
}

/// What all steps so far come to, with one more.
pub(crate) fn after(before: u64, key: u64) -> u64 {
    crate::hash_text(before, &format!("{key:x}"))
}

impl Document {
    /// A step's result, if it was built ahead for just this.
    pub(crate) fn take_early(&mut self, feature: FeatureId, key: u64, before: u64) -> Option<Early> {
        let at = self.early.iter().position(|e| e.is_for(feature, key, Some(before)))?;
        #[cfg(all(test, not(target_arch = "wasm32")))]
        tests::TAKEN.with(|t| t.set(t.get() + 1));
        Some(self.early.swap_remove(at))
    }

    /// Builds the steps from `start` on, as many side by side as makes sense, as far as it can tell what they need. Gives the
    /// first step from which it's worth doing again.
    #[cfg(target_arch = "wasm32")]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn work_ahead(&mut self, _start: usize, _last: usize, _env: &Env, _held: &[Held], _keys: &HashMap<FeatureId, Key>, _listed: &Listed, _before: u64) -> usize {
        usize::MAX
    }

    #[cfg(not(target_arch = "wasm32"))]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn work_ahead(&mut self, start: usize, last: usize, env: &Env, held: &[Held], keys: &HashMap<FeatureId, Key>, listed: &Listed, before: u64) -> usize {
        // Saved steps are found by keys that aren't worked out here, picks are recorded on the rebuild's own thread, and a clock
        // it was given may only go there.
        if coreshape::par::threads() < 2 || coreshape::par::inside() || !self.step_offers.is_empty() || crate::trace::on() || coreshape::clock::is_given() {
            return usize::MAX;
        }
        // An import tells how far it is from the rebuild's own thread, and takes every core by itself.
        if is_import(&self.features[start].op) {
            return start + 1;
        }
        if !self.worth_it(start, last) {
            return usize::MAX;
        }
        let run = Run { doc: self, env, start, last, held, keys, listed, before, flag: coreshape::breaking::flag_here() };
        let (made, again) = run.all();
        for e in made {
            self.early.retain(|o| o.feature != e.feature);
            self.early.push(e);
        }
        again
    }

    /// The document with nothing but what steps are built from.
    #[cfg(not(target_arch = "wasm32"))]
    fn to_build_from(&self) -> Document {
        Document { params: self.params.clone(), features: self.features.clone(), next_id: self.next_id, cache: self.cache.clone(), offers: self.offers.clone(), ..Document::default() }
    }

    /// Whether there's enough left to build for it to matter, going by how long the steps took the last time.
    #[cfg(not(target_arch = "wasm32"))]
    fn worth_it(&self, start: usize, last: usize) -> bool {
        /// In milliseconds.
        const ENOUGH: f64 = 40.0;
        const UNKNOWN: f64 = 10.0;
        let left = || self.features[start..last].iter().filter(|f| !f.suppressed && !is_import(&f.op));
        let ms: f64 = left().map(|f| self.cache.get(&f.id).and_then(|c| c.ms).unwrap_or(if f.op.is_reference() { 0.0 } else { UNKNOWN })).sum();
        ms >= ENOUGH && left().filter(|f| !f.op.is_reference()).count() > 1
    }

    /// A step's result for a key, if it was built before and is still there somewhere the rebuild would look.
    #[cfg(not(target_arch = "wasm32"))]
    fn built_before(&self, id: FeatureId, key: u64) -> Option<&Cached> {
        let kept = self.cache.get(&id).filter(|c| c.key == key);
        kept.or_else(|| self.deleted.iter().find(|(d, c)| *d == id && c.key == key).map(|(_, c)| c)).or_else(|| self.had_earlier(id, key))
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn is_import(op: &Op) -> bool {
    matches!(op.plain(), Op::ImportStep { .. } | Op::ImportStepParts { .. })
}

/// Whether a feature makes bodies of its own, going by nothing about those there are. Copies of parts go by those parts.
#[cfg(not(target_arch = "wasm32"))]
fn makes_only_new(op: &Op) -> bool {
    matches!(op.mode(), Some(Mode::NewBody | Mode::Surface)) && !looks_around(op) && !matches!(op.plain(), Op::Thicken { .. } | Op::Pattern { .. } | Op::Mirror { .. })
}

/// Whether what a feature comes to goes by nothing but what its key is made from, so that it can be built before others are
/// finished. It's only what's known to be so: anything else waits its turn.
#[cfg(not(target_arch = "wasm32"))]
fn goes_by_its_key(op: &Op) -> bool {
    let alone = match op.plain() {
        Op::Sketch { .. }
        | Op::ConstrainedSketch { .. }
        | Op::Plane { .. }
        | Op::Extrude { .. }
        | Op::Revolve { .. }
        | Op::Loft { .. }
        | Op::Sweep { .. }
        | Op::Helix { .. }
        | Op::Solid { .. }
        | Op::Gear { .. }
        | Op::Fill { .. }
        | Op::Rib { .. }
        | Op::BooleanBodies { .. } => true,
        Op::Split { tool, .. } => !matches!(tool, SplitTool::Face(_)),
        _ => false,
    };
    // The edges of a face are looked for among all there is, and not finding them is no failure.
    alone && !looks_around(op) && !op.region_picks().iter().any(|p| p.imprint == crate::Imprint::Here)
}

#[cfg(not(target_arch = "wasm32"))]
struct Run<'a> {
    doc: &'a Document,
    env: &'a Env,
    start: usize,
    last: usize,
    /// What there is where it starts.
    held: &'a [Held],
    keys: &'a HashMap<FeatureId, Key>,
    listed: &'a Listed,
    before: u64,
    flag: Option<coreshape::breaking::Flag>,
}

/// One step to build, with all it's built from.
#[cfg(not(target_arch = "wasm32"))]
struct Job {
    doc: Arc<Document>,
    at: usize,
    key: u64,
    /// What all the steps before it came to, if they're all finished.
    before: Option<u64>,
    scope: Vec<(BodyId, Arc<Body>)>,
    held: Vec<Held>,
    listed: Listed,
}

#[cfg(not(target_arch = "wasm32"))]
fn spawn<'scope, T: Send + 'scope>(threads: &'scope std::thread::Scope<'scope, '_>, work: impl FnOnce() -> T + Send + 'scope) -> std::thread::ScopedJoinHandle<'scope, T> {
    // As much room as a program's first thread has at least, as that's where steps are built otherwise.
    std::thread::Builder::new().stack_size(16 << 20).spawn_scoped(threads, work).expect("a thread can be started")
}

/// What a thread comes back with: which step, and its result, or nothing if it was broken off or panicked.
#[cfg(not(target_arch = "wasm32"))]
type Back = (usize, Option<Early>);

#[cfg(not(target_arch = "wasm32"))]
impl Run<'_> {
    /// The steps that were built, and where it's worth doing this again.
    fn all(&self) -> (Vec<Early>, usize) {
        // The rebuild's own thread waits here and says how far it's got. What's noted on a thread about why something failed
        // is then only about the step that was built there.
        let (tell, told) = std::sync::mpsc::channel::<(FeatureId, usize)>();
        std::thread::scope(|threads| {
            let lead = spawn(threads, move || self.lead(threads, &tell));
            for (id, done) in told {
                coreshape::progress::feature(Some(id.0));
                coreshape::progress::report("rebuild", done, self.last);
            }
            coreshape::progress::feature(None);
            // Whatever went wrong there goes wrong again in its turn, if it matters.
            lead.join().unwrap_or((Vec::new(), usize::MAX))
        })
    }

    fn lead<'scope>(&'scope self, threads: &'scope std::thread::Scope<'scope, '_>, tell: &std::sync::mpsc::Sender<(FeatureId, usize)>) -> (Vec<Early>, usize) {
        let most = (coreshape::par::threads() / 2).clamp(2, 4);
        let (send, back) = std::sync::mpsc::channel::<Back>();
        // The document as it is with what's been built, for steps to be built from.
        let mut doc = Arc::new(self.doc.to_build_from());
        let mut done: HashMap<usize, Cached> = HashMap::new();
        let mut made: Vec<Early> = Vec::new();
        let mut running: Vec<usize> = Vec::new();
        // Steps that failed, to be tried again when all before them are finished.
        let mut refused: Vec<usize> = Vec::new();
        // Steps whose places weren't there, with what bodies there were.
        let mut tried: HashMap<usize, u64> = HashMap::new();
        let mut end = self.last;
        let mut again = usize::MAX;
        let mut stopped = false;
        loop {
            // Everything's gone through from the start each time, as if it were its turn, leaving out what isn't known yet.
            let mut held = self.held.to_vec();
            let mut keys = self.keys.clone();
            let mut listed = self.listed.clone();
            let mut before = Some(self.before);
            let mut waiting: Vec<FeatureId> = Vec::new();
            for j in self.start..self.last {
                if j >= end || stopped {
                    break;
                }
                let feature = &self.doc.features[j];
                if feature.suppressed {
                    continue;
                }
                if !done.contains_key(&j) && !running.contains(&j) && running.len() < most {
                    let there = held.iter().fold(0, |sum, h| after(sum, h.key.short));
                    let known = || self.doc.failures.contains_key(&feature.id) || refused.contains(&j);
                    let named = || !feature.scope.is_empty() || feature.op.is_reference() || makes_only_new(&feature.op);
                    let may = before.is_some()
                        || (goes_by_its_key(&feature.op)
                            && named()
                            && tried.get(&j) != Some(&there)
                            && !known()
                            && !self.needs_edges(feature.id, &feature.op)
                            && crate::body_tools(&feature.op).iter().all(|id| held.iter().any(|h| h.id == *id))
                            && !feature.references().iter().any(|r| waiting.contains(r)));
                    if may {
                        match doc.head_of(feature, self.env, &held, &keys) {
                            Ok(head) => {
                                let key = head.parts(feature).short();
                                let early = || self.doc.early.iter().chain(&made).find(|e| e.is_for(feature.id, key, before));
                                let found = self.doc.built_before(feature.id, key).cloned().or_else(|| early().and_then(|e| Some(e.ran.clone().ok()?.kept(key, None, head.own_hash, e.ms))));
                                if let Some(c) = found {
                                    Arc::make_mut(&mut doc).cache.insert(feature.id, c.clone());
                                    done.insert(j, c);
                                } else if before.is_some() && (early().is_some() || self.fails_as_before(feature.id, head.failure_key(key, &held))) {
                                    end = j;
                                    break;
                                } else if is_import(&feature.op) {
                                    // The rebuild does that itself, and can go on from there.
                                    if before.is_some() {
                                        (end, again) = (j, j + 1);
                                        break;
                                    }
                                } else {
                                    let _ = tell.send((feature.id, self.start + done.len()));
                                    running.push(j);
                                    let job = Job { doc: doc.clone(), at: j, key, before, scope: head.scope, held: held.clone(), listed: listed.clone() };
                                    let send = send.clone();
                                    spawn(threads, move || {
                                        let _ = send.send((j, self.build(job)));
                                    });
                                }
                            }
                            Err(_) if before.is_some() => {
                                end = j;
                                break;
                            }
                            Err(_) => {
                                tried.insert(j, there);
                            }
                        }
                    }
                }
                if let Some(c) = done.get(&j) {
                    let key = Key { short: c.key, ..Key::default() };
                    keys.insert(feature.id, key);
                    before = before.map(|b| after(b, c.key));
                    listed.take(&c.listed_gone, &c.listed);
                    if !feature.op.is_sketch() {
                        crate::take_result(&mut held, feature.id, key, &c.changed, &c.added, &c.names, &c.copies);
                    }
                    continue;
                }
                // It isn't known yet what this one does, so whatever it may change is left out.
                waiting.push(feature.id);
                before = None;
                if feature.op.is_reference() || makes_only_new(&feature.op) {
                    continue;
                }
                if feature.scope.is_empty() {
                    held.clear();
                }
                let used = crate::body_tools(&feature.op);
                held.retain(|h| !feature.scope.contains(&h.id) && !used.contains(&h.id));
            }
            if running.is_empty() {
                return (made, again);
            }
            let Ok((j, early)) = back.recv() else { return (made, again) };
            running.retain(|r| *r != j);
            match early {
                // It can fail for want of what wasn't there yet, or say so in other words.
                Some(early) if early.ran.is_err() && early.before.is_none() => refused.push(j),
                Some(early) => {
                    match &early.ran {
                        Ok(result) => {
                            let c = result.clone().kept(early.key, None, 0, early.ms);
                            Arc::make_mut(&mut doc).cache.insert(early.feature, c.clone());
                            done.insert(j, c);
                        }
                        Err(_) => end = end.min(j),
                    }
                    made.push(early);
                }
                None => stopped = true,
            }
        }
    }

    /// Whether a step's regions, or those another takes from it, are cut by the edges of a face. Which face is looked up among
    /// all there is.
    fn needs_edges(&self, id: FeatureId, op: &Op) -> bool {
        matches!(op, Op::ConstrainedSketch { .. }) && self.doc.features.iter().any(|f| f.op.uses_imprint_of(id))
    }

    fn fails_as_before(&self, id: FeatureId, key: u64) -> bool {
        self.doc.failures.get(&id).is_some_and(|f| f.0 == key)
    }

    /// Builds one step, on a thread of its own.
    fn build(&self, job: Job) -> Option<Early> {
        let _one = coreshape::par::one_more();
        let feature = &self.doc.features[job.at];
        let run = || {
            let start = crate::saved_steps::now();
            let ran = coreshape::breaking::allowed(|| job.doc.run(feature, self.env, &job.scope, &job.held, &job.listed));
            let ran = ran.map_err(|e| {
                let why = e.to_string();
                let faults = crate::faults::faults_of(&why, feature);
                Refused { query_fault: crate::look_up::fault_of(&why), faults, why }
            });
            // The words of a failure can name anything there is.
            let before = job.before.filter(|_| ran.is_err() || !goes_by_its_key(&feature.op));
            Early { feature: feature.id, key: job.key, before, ran, ms: crate::saved_steps::since(start) }
        };
        let run = || coreshape::breaking::watched(self.flag.as_ref(), || coreshape::measured(coreshape::Measuring::AsBefore, run));
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(run)).ok()?.ok()
    }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use crate::*;
    use std::cell::Cell;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex};

    thread_local! {
        pub(super) static TAKEN: Cell<usize> = const { Cell::new(0) };
    }

    /// How many threads there are is the same for the whole program.
    static ONE_AT_A_TIME: Mutex<()> = Mutex::new(());

    /// Three parts of their own, each built up, rounded and cut, and then put together, moved, copied and drilled.
    const PARTS: &str = r#"{"format":"coreshape-document","version":1,"parameters":[{"name":"r","value":2},{"name":"h","value":20},{"name":"d","value":4}],"features":[
        {"id":1,"name":"A","type":"solid","shape":"box","dx":40,"dy":30,"dz":"h","mode":"new_body"},
        {"id":2,"name":"B","type":"solid","shape":"box","dx":40,"dy":30,"dz":"h","at":{"origin":[60,0,0],"z":[0,0,1],"x":[1,0,0]},"mode":"new_body"},
        {"id":3,"name":"C","type":"solid","shape":"cylinder","radius":12,"height":"h","at":{"origin":[20,60,0],"z":[0,0,1],"x":[1,0,0]},"mode":"new_body"},
        {"id":4,"name":"Round A","type":"fillet","edges":{"on_face":"f1:end"},"radius":"r","bodies":["f1"]},
        {"id":5,"name":"Drawn on B","type":"sketch","plane":{"on_face":"f2:end"},"regions":[{"outer":{"type":"circle","cx":68,"cy":8,"r":"d"}}]},
        {"id":6,"name":"Boss on B","type":"extrude","sketch":5,"length":6,"mode":"add","bodies":["f2"]},
        {"id":7,"name":"Ball in C","type":"solid","shape":"sphere","radius":"d","at":{"origin":[20,60,"h"],"z":[0,0,1],"x":[1,0,0]},"mode":"remove","bodies":["f3"]},
        {"id":8,"name":"Hole in B","type":"hole","plane":"f2:end","points":[[90,20]],"style":"simple","size":"M4","end":"through_all","bodies":["f2"]},
        {"id":9,"name":"Bar","type":"solid","shape":"box","dx":80,"dy":6,"dz":6,"at":{"origin":[10,12,5],"z":[0,0,1],"x":[1,0,0]},"mode":"new_body"},
        {"id":10,"name":"Bar out of A","type":"boolean","operation":"subtract","tools":["f9"],"keep_tools":true,"bodies":["f1"]},
        {"id":11,"name":"Bar out of B","type":"boolean","operation":"subtract","tools":["f9"],"bodies":["f2"]},
        {"id":12,"name":"B moved","type":"transform","motion":{"type":"translate","by":[5,0,0]},"bodies":["f2"]},
        {"id":13,"name":"Round C","type":"fillet","edges":{"on_face":"f3:start"},"radius":1,"bodies":["f3"]},
        {"id":14,"name":"Cut off everything","type":"solid","shape":"box","dx":500,"dy":500,"dz":2,"at":{"origin":[-100,-100,-1],"z":[0,0,1],"x":[1,0,0]},"mode":"remove"}
    ]}"#;

    fn parts() -> Document {
        Document::load_text(PARTS).unwrap()
    }

    /// Everything a rebuild comes to and leaves behind, but for times.
    fn all_of(doc: &Document, o: &Outcome) -> String {
        let bodies: Vec<_> = o.bodies.iter().map(|b| (b.id, b.name.clone(), b.copy_of.clone(), coreshape::saved::body_sum(&b.body))).collect();
        let mut kept: Vec<_> = doc.cache.iter().map(|(id, c)| (id.0, c.key, c.own, c.whole, c.notes.clone())).collect();
        kept.sort();
        let mut failures: Vec<_> = doc.failures.iter().map(|(id, f)| (id.0, f.0, f.1.clone())).collect();
        failures.sort();
        format!("{:?}\n{bodies:?}\n{:?}\n{:?}\n{:?}\n{kept:?}\n{failures:?}", o.steps, o.planes, o.holes, o.failed)
    }

    /// Goes through the same changes with one thread and with several, and gives how many steps were built ahead.
    fn same_either_way(start: Document, changes: &[&dyn Fn(&mut Document)]) -> Vec<usize> {
        let _one = ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner());
        let (mut alone, mut together) = (start.clone(), start);
        let mut taken = Vec::new();
        for (n, change) in changes.iter().enumerate() {
            change(&mut alone);
            change(&mut together);
            coreshape::par::set_threads(1);
            TAKEN.with(|t| t.set(0));
            let a = alone.rebuild(None);
            assert_eq!(TAKEN.with(|t| t.get()), 0);
            coreshape::par::set_threads(8);
            let b = together.rebuild(None);
            assert_eq!(all_of(&alone, &a), all_of(&together, &b), "after change {n}");
            taken.push(TAKEN.with(|t| t.get()));
        }
        taken
    }

    fn set(name: &'static str, value: f64) -> impl Fn(&mut Document) {
        move |d| d.set_parameter(name, value).unwrap()
    }

    fn many() -> bool {
        std::thread::available_parallelism().is_ok_and(|n| n.get() > 1)
    }

    #[test]
    fn what_comes_out_is_the_same_however_many_threads_there_are() {
        let o = parts().rebuild(None);
        assert!(o.failed.is_none(), "{:?}", o.steps);
        let taken = same_either_way(parts(), &[&|_| {}, &set("h", 24.0), &set("d", 5.0), &set("h", 20.0), &|_| {}, &|d| d.suppress(FeatureId(9), true).unwrap()]);
        // All of it at first, and nothing where nothing changed.
        assert!(!many() || taken[0] == 14, "{taken:?}");
        assert_eq!(taken[4], 0);
    }

    #[test]
    fn a_failure_is_the_same_and_so_is_putting_it_right() {
        // Too large a radius, one that fails later while others are built already, and a body that's gone.
        let gone = |d: &mut Document| d.suppress(FeatureId(9), true).unwrap_or(());
        let taken = same_either_way(parts(), &[&set("r", 40.0), &|_| {}, &set("r", 2.0), &set("d", 90.0), &set("h", 22.0), &set("d", 4.0), &gone, &|_| {}]);
        assert!(!many() || taken[0] > 0 && taken[2] > 0, "{taken:?}");
        // Known already, so it isn't tried again.
        assert_eq!(taken[1], 0);
    }

    /// Broken off at any time, what was finished is there for the next rebuild, and that comes to what it always does.
    #[test]
    fn broken_off_it_goes_on_from_there() {
        let _one = ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner());
        coreshape::par::set_threads(1);
        let mut alone = parts();
        let a = alone.rebuild(None);
        coreshape::par::set_threads(8);
        let mut broken = 0;
        for wait in [0, 1, 3, 10, 30, 60, 100, 200] {
            let mut doc = parts();
            let flag = Arc::new(AtomicBool::new(false));
            let out = std::thread::scope(|s| {
                s.spawn(|| {
                    std::thread::sleep(std::time::Duration::from_millis(wait));
                    flag.store(true, Ordering::Relaxed);
                });
                coreshape::breaking::watched(Some(&flag), || doc.rebuild(None))
            });
            broken += out.is_err() as usize;
            let b = doc.rebuild(None);
            let bodies = |o: &Outcome| o.bodies.iter().map(|b| (b.id, coreshape::saved::body_sum(&b.body))).collect::<Vec<_>>();
            assert_eq!(bodies(&a), bodies(&b), "broken off after {wait} ms");
            assert!(b.failed.is_none() && doc.early.is_empty());
        }
        assert!(broken > 0);
    }

    /// A step that waits for all before it isn't taken if those came to something else.
    #[test]
    fn a_result_is_only_taken_for_what_it_was_built_for() {
        use super::Early;
        let early = |before| Early { feature: FeatureId(4), key: 7, before, ran: Ok(Default::default()), ms: None };
        let taken = |e: Early, id, key, before| {
            let mut doc = Document::new();
            doc.early.push(e);
            doc.take_early(FeatureId(id), key, before).is_some()
        };
        assert!(taken(early(None), 4, 7, 1) && taken(early(Some(1)), 4, 7, 1));
        assert!(!taken(early(Some(2)), 4, 7, 1) && !taken(early(None), 4, 8, 1) && !taken(early(None), 5, 7, 1));
    }
}
