//! What a slow step built, as bytes, so that a document opened again builds only what isn't in them.
//!
//! It's a cache and not a file format. A step's bytes go by a key: the SHA-256 of everything the step's result depends on, of
//! the program's build, and of the kind of machine. So bytes for another state of the document, or from another build, are
//! never taken, and whatever can't be read is built as if there were no bytes. The key a rebuild goes by is made in `Parts`
//! from the very same parts, so the two can't come to cover different things.
//!
//! Everything later steps or the outcome read of a result is in the bytes, or there are none. Bodies are checked when they're
//! written and not when they're read, and what's written is read back once and compared before it's handed out.

use crate::gear::GearCallout;
use crate::hole::{HoleCallout, HoleId, Listed, ThreadCallout};
use crate::{sha256, BodyId, Cached, Document, Feature, FeatureId, FileText, Mode, Op};
use coreshape::gear::{GearBody, GearShape, GearSizes};
use coreshape::saved::{body_bits, SavedError};
use coreshape::streams::{pack, unpack, Pool, Reader, Writer, TARGET};
use coreshape::topo::{Body, CopyStep};
use std::cell::Cell;
use std::collections::HashMap;
use std::sync::{Arc, OnceLock};

/// Raised when the layout of the bytes changes. What a build makes of a step is covered by the build's name.
pub const STEP_VERSION: u32 = 1;

const MAGIC: &[u8; 8] = b"csSTEPS\n";
/// Magic, version, target, the key, the build name's SHA-256, the feature, whether the time is known, and the time.
const OWN: usize = 96;

// ----- Keys -----

/// What one step or body goes by: a quick hash for finding what's built already in one session, and a SHA-256 for finding it
/// among bytes from another.
#[derive(Clone, Copy, Default)]
pub(crate) struct Key {
    pub short: u64,
    pub strong: [u8; 32],
}

/// Everything a step's result depends on. Both of its keys are made from this and nothing else.
pub(crate) struct Parts<'a> {
    pub feature: FeatureId,
    /// What the feature itself is, with every expression's value, and where what it's placed by is now.
    pub own: &'a str,
    /// The text of a file it holds, of which `own` has only a quick hash.
    pub file: Option<&'a FileText>,
    /// The bodies it acts on, in order.
    pub bodies: Vec<(BodyId, Key)>,
    /// Those it uses besides.
    pub tools: Vec<(BodyId, Key)>,
    /// Its sketches, or what it copies, in order.
    pub features: Vec<(FeatureId, Key)>,
}

impl Parts<'_> {
    pub(crate) fn short(&self) -> u64 {
        let bodies = self.bodies.iter().fold(0, |sum, (_, k)| sum ^ k.short);
        let tools = self.tools.iter().fold(0, |sum, (_, k)| sum ^ k.short.rotate_left(29));
        let features = self.features.iter().enumerate().fold(0, |sum, (n, (_, k))| sum ^ k.short.rotate_left(17 + n as u32));
        crate::hash_text(crate::hash_text(bodies ^ tools ^ features, &self.feature.0.to_string()), self.own)
    }

    /// Each list is written with its length, and each thing in it with its name, so that no two different sets come to the
    /// same, as they can where hashes are only put together with XOR.
    pub(crate) fn strong(&self) -> [u8; 32] {
        let mut all = Vec::with_capacity(self.own.len() + 256);
        let number = |all: &mut Vec<u8>, n: usize| all.extend_from_slice(&(n as u64).to_le_bytes());
        number(&mut all, self.feature.0 as usize);
        number(&mut all, self.own.len());
        all.extend_from_slice(self.own.as_bytes());
        number(&mut all, self.file.is_some() as usize);
        all.extend(self.file.iter().flat_map(|f| f.sha256().bytes()));
        for list in [&self.bodies, &self.tools] {
            number(&mut all, list.len());
            for (id, key) in list {
                number(&mut all, id.feature.0 as usize);
                number(&mut all, id.index as usize);
                all.extend_from_slice(&key.strong);
            }
        }
        number(&mut all, self.features.len());
        for (id, key) in &self.features {
            number(&mut all, id.0 as usize);
            all.extend_from_slice(&key.strong);
        }
        sha256::digest(&all)
    }
}

/// What a step's bytes go by: its own key, with what's the same for everything in one session.
fn saved_key(strong: &[u8; 32], build: &[u8; 32]) -> [u8; 32] {
    let words = [STEP_VERSION, TARGET].map(u32::to_le_bytes);
    sha256::digest(&[MAGIC, &words[0][..], &words[1], build, strong].concat())
}

// ----- Time -----

thread_local! {
    static CLOCK: Cell<Option<fn() -> f64>> = const { Cell::new(None) };
}

/// Sets what tells the time on this thread, in milliseconds from any start, for how long steps take. It's only needed in a
/// browser's WebAssembly, which has no clock of its own: there, without this, how long a step took is left out.
pub fn set_clock(now_ms: fn() -> f64) {
    CLOCK.with(|c| c.set(Some(now_ms)));
}

#[cfg(not(all(target_arch = "wasm32", target_os = "unknown")))]
fn own_clock() -> Option<f64> {
    static START: OnceLock<std::time::Instant> = OnceLock::new();
    Some(START.get_or_init(std::time::Instant::now).elapsed().as_secs_f64() * 1e3)
}

#[cfg(all(target_arch = "wasm32", target_os = "unknown"))]
fn own_clock() -> Option<f64> {
    None
}

pub(crate) fn now() -> Option<f64> {
    CLOCK.with(|c| c.get()).map_or_else(own_clock, |f| Some(f()))
}

/// How long it's been, if both times are known and make sense.
pub(crate) fn since(start: Option<f64>) -> Option<f64> {
    Some(now()? - start?).filter(|ms| ms.is_finite() && *ms >= 0.0)
}

// ----- What an app sees -----

/// What a saved step's first bytes say of it.
#[derive(Clone, Debug, PartialEq)]
pub struct StepHeader {
    /// What it goes by, as 64 lower-case hex digits: the same as `StepSource::key` for the step it can stand in for.
    pub key: String,
    pub feature: FeatureId,
    /// What it took to build, in milliseconds, if that was known.
    pub ms: Option<f64>,
}

impl StepHeader {
    /// `{"feature": 3, "key": "...", "ms": 812.4}`, without `ms` if it isn't known.
    pub fn json(&self) -> String {
        format!("{{\"feature\":{},\"key\":\"{}\"{}}}", self.feature.0, self.key, ms_json(self.ms))
    }
}

fn ms_json(ms: Option<f64>) -> String {
    ms.map_or(String::new(), |ms| format!(",\"ms\":{ms:.3}"))
}

/// Where a step's result came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum StepFrom {
    /// Bytes that were offered: see `Document::offer_step`.
    Saved,
    /// It was built.
    Built,
    /// It was built, and can't be saved, for this reason.
    NotSaveable(String),
}

/// One step that's built, for an app to choose which to save.
#[derive(Clone, Debug, PartialEq)]
pub struct StepSource {
    pub feature: FeatureId,
    /// What its bytes go by, unless it can't be saved.
    pub key: Option<String>,
    /// What it took to build, in milliseconds, whenever that was, if it's known.
    pub ms: Option<f64>,
    /// How many bytes it takes, if it has been written or read already.
    pub bytes: Option<usize>,
    pub from: StepFrom,
}

impl StepSource {
    /// `{"feature": 3, "key": "...", "ms": 812.4, "bytes": 51234, "from": "built"}`. `from` is `"saved"`, `"built"`, or
    /// `"no"` with a `why`. What isn't known is left out.
    pub fn json(&self) -> String {
        let key = self.key.as_ref().map_or(String::new(), |k| format!(",\"key\":\"{k}\""));
        let bytes = self.bytes.map_or(String::new(), |n| format!(",\"bytes\":{n}"));
        let from = match &self.from {
            StepFrom::Saved => "\"saved\"".to_string(),
            StepFrom::Built => "\"built\"".to_string(),
            StepFrom::NotSaveable(why) => format!("\"no\",\"why\":{}", crate::Value::str(why).to_text()),
        };
        format!("{{\"feature\":{}{key}{}{bytes},\"from\":{from}}}", self.feature.0, ms_json(self.ms))
    }
}

/// Bytes a rebuild can take in place of building a step. They stay as they are until a step turns out to need them.
pub struct SavedStep {
    pub header: StepHeader,
    key: [u8; 32],
    build: [u8; 32],
    bytes: Vec<u8>,
}

impl SavedStep {
    /// Looks only at the first bytes: that they're a step saved by this build, on this kind of machine. The rest is looked at
    /// when it's needed, and what's damaged there is built instead.
    pub fn new(bytes: Vec<u8>, build: &str) -> Result<SavedStep, SavedError> {
        if !MAGIC.starts_with(&bytes[..bytes.len().min(MAGIC.len())]) {
            return Err(SavedError::Damaged);
        }
        let word = |at: usize| bytes.get(at..at + 4).map(|b| u32::from_le_bytes(b.try_into().unwrap())).ok_or(SavedError::CutOff);
        // The version comes before anything else is looked at, as another version can have the rest otherwise.
        let found = word(8)?;
        if found != STEP_VERSION {
            return Err(SavedError::Version { found, wanted: STEP_VERSION });
        }
        if word(12)? != TARGET {
            return Err(SavedError::Target);
        }
        let own = bytes.get(..OWN).ok_or(SavedError::CutOff)?;
        let digest = |at: usize| -> [u8; 32] { own[at..at + 32].try_into().unwrap() };
        let (key, made_by) = (digest(16), digest(48));
        if made_by != sha256::digest(build.as_bytes()) {
            return Err(SavedError::Build);
        }
        let ms = match word(84)? {
            0 => None,
            _ => Some(f64::from_le_bytes(own[88..96].try_into().unwrap())).filter(|ms| ms.is_finite() && *ms >= 0.0),
        };
        let header = StepHeader { key: sha256::digits(&key), feature: FeatureId(word(80)?), ms };
        Ok(SavedStep { header, key, build: made_by, bytes })
    }

    /// Whether all of it can be read. A rebuild finds out by itself, so this is only for checking or timing one.
    pub fn is_whole(&self) -> bool {
        read(&self.bytes, &mut Pool::default()).is_ok()
    }
}

/// What's known of a step's bytes once they've been written: how many there are, or why there can't be any.
pub(crate) type Written = OnceLock<Result<usize, String>>;

/// Why a result can't be saved, as far as can be told without trying.
fn why_not(f: &Feature, c: &Cached) -> Option<&'static str> {
    if matches!(f.op, Op::ImportStep { .. } | Op::ImportStepParts { .. }) || c.import.is_some() {
        return Some("an import isn't saved as a step: one whose parts are each a body of their own can be saved as an import");
    }
    if c.sketch.is_some() {
        return Some("a sketch isn't saved, as it's quick to solve");
    }
    if c.copies.iter().any(Option::is_some) {
        return Some("it holds copies of parts, which share those parts");
    }
    c.strong.is_none().then_some("it was built before saved steps were wanted, and can be saved after the next rebuild")
}

impl Document {
    /// Lets rebuilds from now on take a saved step in place of building it, for a step that depends on exactly the same. It's
    /// let go of once it has been taken, and otherwise kept until `drop_step_offers`, for a step that's rolled back or
    /// suppressed for now. Documents can share one: each takes it for itself.
    pub fn offer_step(&mut self, saved: impl Into<Arc<SavedStep>>) {
        self.step_offers.push(saved.into());
    }

    /// Whether rebuilds work out what each step goes by as bytes, which `step_sources` and `saved_step` need. They don't until
    /// it's asked for, as it takes the SHA-256 of an import's whole text: most of a second for 100 MB. They always do while
    /// steps are on offer. What was built before has its key after the next rebuild, which builds nothing again for it.
    pub fn keep_step_keys(&mut self, wanted: bool) {
        self.step_keys = wanted;
    }

    /// Lets go of every saved step that was offered and not taken.
    pub fn drop_step_offers(&mut self) {
        self.step_offers = Vec::new();
    }

    /// Each step that the last rebuild got to and that's still as it was then, and where its result came from. `build` names
    /// the program's build, which has to change whenever anything in it does. It needs `keep_step_keys`.
    pub fn step_sources(&self, build: &str) -> Vec<StepSource> {
        let build = sha256::digest(build.as_bytes());
        let Ok(env) = self.environment() else { return Vec::new() };
        let mut out = Vec::new();
        for f in &self.features {
            let Some(c) = self.standing(f, &env) else { continue };
            let refused = why_not(f, c).map(str::to_string).or_else(|| c.written.get()?.as_ref().err().cloned());
            let saveable = refused.is_none();
            let from = match refused {
                Some(why) => StepFrom::NotSaveable(why),
                None if c.from_bytes => StepFrom::Saved,
                None => StepFrom::Built,
            };
            out.push(StepSource {
                feature: f.id,
                key: c.strong.filter(|_| saveable).map(|strong| sha256::digits(&saved_key(&strong, &build))),
                ms: c.ms,
                bytes: c.written.get().and_then(|w| w.as_ref().ok().copied()),
                from,
            });
        }
        out
    }

    /// A step's result as bytes, for `offer_step` when the document is opened again, or why there can't be any.
    pub fn saved_step(&self, id: FeatureId, build: &str) -> Result<Vec<u8>, SavedError> {
        let no = |why: &str| Err(SavedError::NotSaveable(why.to_string()));
        let Some(f) = self.feature(id) else { return no("there's no such feature") };
        let Some(c) = self.environment().ok().and_then(|env| self.standing(f, &env)) else { return no("it isn't built") };
        if let Some(why) = why_not(f, c) {
            return no(why);
        }
        if let Some(Err(why)) = c.written.get() {
            return no(why);
        }
        let build = sha256::digest(build.as_bytes());
        let written = write(id, c, &build);
        let known = written.as_ref().map(Vec::len).map_err(|e| match e {
            SavedError::NotSaveable(why) => why.clone(),
            other => other.to_string(),
        });
        let _ = c.written.set(known);
        written
    }

    /// Among what was offered, the result of a step with this key, if it can be read. It's taken out of the offers, and so is
    /// anything else for the same key that can't be.
    pub(crate) fn take_offered(&mut self, id: FeatureId, strong: &[u8; 32], pool: &mut Pool) -> Option<Cached> {
        while let Some(k) = self.step_offers.iter().position(|o| o.header.feature == id && o.key == saved_key(strong, &o.build)) {
            let offer = self.step_offers.swap_remove(k);
            if let Ok(mut c) = read(&offer.bytes, pool) {
                c.strong = Some(*strong);
                c.ms = offer.header.ms;
                let _ = c.written.set(Ok(offer.bytes.len()));
                return Some(c);
            }
        }
        None
    }
}

// ----- Writing -----

fn mode_number(m: Mode) -> usize {
    match m {
        Mode::Add => 0,
        Mode::Remove => 1,
        Mode::Intersect => 2,
        Mode::NewBody => 3,
        Mode::Surface => 4,
    }
}

fn write(id: FeatureId, c: &Cached, build: &[u8; 32]) -> Result<Vec<u8>, SavedError> {
    let bad = |why: String| SavedError::NotSaveable(why);
    // Everything there is in a result is named here, so that a new field can't be forgotten.
    let Cached { key: _, strong: Some(strong), own: _, ms, from_bytes: _, written: _, notes, names, copies, changed, added, sketch: None, tools, plane, listed, listed_gone, import: None } = c else {
        return Err(bad("it's a sketch or an import, or has no key".into()));
    };
    if copies.iter().any(Option::is_some) {
        return Err(bad("it holds copies of parts".into()));
    }
    let mut w = Writer::default();
    // Each body once, however many places it's in, so that it's shared again when it's read. A new body and the solid it's
    // made of are two that are the same, and are one from then on.
    let mut place: HashMap<usize, usize> = HashMap::new();
    let mut bodies: Vec<&Arc<Body>> = Vec::new();
    let mut bits: Vec<Vec<u64>> = Vec::new();
    let made = changed.iter().filter_map(|(_, b)| b.as_ref()).chain(added).chain(tools.iter().flat_map(|(list, _)| list.iter()));
    for b in made {
        place.entry(Arc::as_ptr(b) as usize).or_insert_with(|| {
            let its = body_bits(b);
            bits.iter().position(|x| *x == its).unwrap_or_else(|| {
                bodies.push(b);
                bits.push(its);
                bodies.len() - 1
            })
        });
    }
    let number = |b: &Arc<Body>| place[&(Arc::as_ptr(b) as usize)];
    for b in &bodies {
        coreshape::validate(b).map_err(|why| bad(format!("a body of it isn't valid: {}", why.join("; "))))?;
    }
    w.int(bodies.len());
    bodies.iter().for_each(|b| w.body(b));
    w.int(changed.len());
    for (id, now) in changed {
        w.int(id.feature.0 as usize);
        w.int(id.index as usize);
        w.int(now.as_ref().map_or(0, |b| number(b) + 1));
    }
    w.int(added.len());
    added.iter().for_each(|b| w.int(number(b)));
    w.int(tools.is_some() as usize);
    if let Some((list, mode)) = tools {
        w.int(mode_number(*mode));
        w.int(list.len());
        list.iter().for_each(|b| w.int(number(b)));
    }
    w.int(names.len());
    for name in names {
        w.int(name.is_some() as usize);
        name.iter().for_each(|n| w.text(n));
    }
    w.int(copies.len());
    w.int(plane.is_some() as usize);
    plane.iter().for_each(|f| w.frame(f));
    let Listed { holes, gears } = listed;
    w.int(holes.len());
    holes.iter().for_each(|h| write_hole(&mut w, h));
    w.int(gears.len());
    gears.iter().for_each(|g| write_gear(&mut w, g));
    w.int(listed_gone.len());
    for (feature, number, copies) in listed_gone {
        w.int(*feature as usize);
        w.int(*number as usize);
        write_copies(&mut w, copies);
    }
    w.int(notes.len());
    notes.iter().for_each(|n| w.text(n));

    let mut own = Vec::with_capacity(OWN);
    own.extend_from_slice(MAGIC);
    [STEP_VERSION, TARGET].iter().for_each(|x| own.extend_from_slice(&x.to_le_bytes()));
    own.extend_from_slice(&saved_key(strong, build));
    own.extend_from_slice(build);
    [id.0, ms.is_some() as u32].iter().for_each(|x| own.extend_from_slice(&x.to_le_bytes()));
    own.extend_from_slice(&ms.unwrap_or(0.0).to_le_bytes());
    let out = pack(&own, &w, &[]);
    // A body can hold something that isn't written, such as a curve's fit, where reading it works out another. Then there are
    // no bytes, rather than bytes that give something else.
    let back = read(&out, &mut Pool::default())?;
    let all_of = |c: &Cached| -> Vec<Arc<Body>> {
        let changed = c.changed.iter().filter_map(|(_, b)| b.clone());
        changed.chain(c.added.iter().cloned()).chain(c.tools.iter().flat_map(|(list, _)| list.iter().cloned())).collect()
    };
    let mut seen = vec![false; bodies.len()];
    for (was, is) in all_of(c).iter().zip(&all_of(&back)) {
        let k = number(was);
        if !std::mem::replace(&mut seen[k], true) && body_bits(is) != bits[k] {
            return Err(bad("a body of it doesn't come back from its bytes as it was".into()));
        }
    }
    Ok(out)
}

fn write_copies(w: &mut Writer, copies: &[CopyStep]) {
    w.int(copies.len());
    for c in copies {
        w.int(c.feature as usize);
        w.int(c.index as usize);
    }
}

fn write_maybe(w: &mut Writer, x: Option<f64>) {
    w.int(x.is_some() as usize);
    x.iter().for_each(|x| w.float(*x));
}

fn write_hole(w: &mut Writer, h: &HoleCallout) {
    let HoleCallout { feature, number, start, direction, text, thread, copies } = h;
    w.int(feature.0 as usize);
    w.int(*number as usize);
    w.vec3(*start);
    w.vec3(*direction);
    w.text(text);
    w.int(thread.is_some() as usize);
    if let Some(ThreadCallout { size, major, pitch, depth }) = thread {
        w.text(size);
        w.float(*major);
        w.float(*pitch);
        write_maybe(w, *depth);
    }
    write_copies(w, copies);
}

fn write_gear(w: &mut Writer, g: &GearCallout) {
    let GearCallout { feature, shape, sizes, center, axis, tooth, phase, copies } = g;
    w.int(feature.0 as usize);
    let GearShape { module, teeth, width, pressure_angle, profile_shift, backlash, helix_angle, addendum, dedendum, root_fillet, body, phase: turned, turned_over } = shape;
    [module, width, pressure_angle, profile_shift, backlash, helix_angle, dedendum, turned].into_iter().for_each(|x| w.float(*x));
    w.int(*teeth as usize);
    w.int(*turned_over as usize);
    write_maybe(w, *addendum);
    write_maybe(w, *root_fillet);
    match body {
        GearBody::Outside { bore } => {
            w.int(0);
            write_maybe(w, *bore);
        }
        GearBody::RingDiameter(d) => {
            w.int(1);
            w.float(*d);
        }
        GearBody::RingRim(t) => {
            w.int(2);
            w.float(*t);
        }
    }
    let GearSizes { pitch_diameter, tip_diameter, root_diameter, base_diameter, outer_diameter, addendum, root_fillet, transverse_pressure_angle, undercut } = sizes;
    [pitch_diameter, tip_diameter, root_diameter, base_diameter, addendum, root_fillet, transverse_pressure_angle].into_iter().for_each(|x| w.float(*x));
    write_maybe(w, *outer_diameter);
    write_maybe(w, *undercut);
    [center, axis, tooth].into_iter().for_each(|p| w.vec3(*p));
    w.float(*phase);
    write_copies(w, copies);
}

// ----- Reading -----

/// A result as it was, but for its keys and what it took, which aren't in what's read here. What it has in common with
/// others read with the same pool is shared.
fn read(bytes: &[u8], pool: &mut Pool) -> Result<Cached, SavedError> {
    let (mut r, words) = unpack(bytes, OWN)?;
    r.pool = Some(std::mem::take(pool));
    let read = contents(&mut r).filter(|_| r.at_end() && words.is_empty()).ok_or(SavedError::Damaged);
    *pool = r.pool.take().unwrap_or_default();
    read
}

fn contents(r: &mut Reader) -> Option<Cached> {
    let bodies = list(r, |r| r.body().map(Arc::new))?;
    let body = |n: usize| bodies.get(n).cloned();
    let changed = list(r, |r| {
        let id = BodyId { feature: FeatureId(r.small()?), index: r.small()? };
        Some((id, match r.int()? {
            0 => None,
            n => Some(body(n - 1)?),
        }))
    })?;
    let added = list(r, |r| body(r.int()?))?;
    let tools = if yes(r)? {
        let mode = match r.int()? {
            0 => Mode::Add,
            1 => Mode::Remove,
            2 => Mode::Intersect,
            3 => Mode::NewBody,
            4 => Mode::Surface,
            _ => return None,
        };
        Some((Arc::new(list(r, |r| body(r.int()?))?), mode))
    } else {
        None
    };
    let names = list(r, |r| Some(if yes(r)? { Some(r.text()?) } else { None }))?;
    let copies = r.small()?;
    if copies as usize > added.len() {
        return None;
    }
    let plane = if yes(r)? { Some(r.frame()?) } else { None };
    let listed = Listed { holes: list(r, read_hole)?, gears: list(r, read_gear)? };
    let listed_gone: Vec<HoleId> = list(r, |r| Some((r.small()?, r.small()?, read_copies(r)?)))?;
    let notes = list(r, |r| r.text())?;
    Some(Cached {
        key: 0,
        strong: None,
        own: 0,
        ms: None,
        from_bytes: true,
        written: Written::new(),
        notes,
        names,
        copies: vec![None; copies as usize],
        changed,
        added,
        sketch: None,
        tools,
        plane,
        listed,
        listed_gone,
        import: None,
    })
}

fn list<T>(r: &mut Reader, mut one: impl FnMut(&mut Reader) -> Option<T>) -> Option<Vec<T>> {
    let n = r.count()?;
    let mut out = Vec::new();
    for _ in 0..n {
        out.push(one(r)?);
    }
    Some(out)
}

fn yes(r: &mut Reader) -> Option<bool> {
    match r.int()? {
        0 => Some(false),
        1 => Some(true),
        _ => None,
    }
}

fn read_maybe(r: &mut Reader) -> Option<Option<f64>> {
    Some(if yes(r)? { Some(r.float()?) } else { None })
}

fn read_copies(r: &mut Reader) -> Option<Vec<CopyStep>> {
    list(r, |r| Some(CopyStep { feature: r.small()?, index: r.small()? }))
}

fn read_hole(r: &mut Reader) -> Option<HoleCallout> {
    let (feature, number, start, direction, text) = (FeatureId(r.small()?), r.small()?, r.vec3()?, r.vec3()?, r.text()?);
    let thread = if yes(r)? { Some(ThreadCallout { size: r.text()?, major: r.float()?, pitch: r.float()?, depth: read_maybe(r)? }) } else { None };
    Some(HoleCallout { feature, number, start, direction, text, thread, copies: read_copies(r)? })
}

fn read_gear(r: &mut Reader) -> Option<GearCallout> {
    let feature = FeatureId(r.small()?);
    let mut some = || r.float();
    let (module, width, pressure_angle, profile_shift) = (some()?, some()?, some()?, some()?);
    let (backlash, helix_angle, dedendum, phase) = (some()?, some()?, some()?, some()?);
    let (teeth, turned_over, addendum, root_fillet) = (r.small()?, yes(r)?, read_maybe(r)?, read_maybe(r)?);
    let body = match r.int()? {
        0 => GearBody::Outside { bore: read_maybe(r)? },
        1 => GearBody::RingDiameter(r.float()?),
        2 => GearBody::RingRim(r.float()?),
        _ => return None,
    };
    let shape = GearShape { module, teeth, width, pressure_angle, profile_shift, backlash, helix_angle, addendum, dedendum, root_fillet, body, phase, turned_over };
    let sizes = GearSizes {
        pitch_diameter: r.float()?,
        tip_diameter: r.float()?,
        root_diameter: r.float()?,
        base_diameter: r.float()?,
        addendum: r.float()?,
        root_fillet: r.float()?,
        transverse_pressure_angle: r.float()?,
        outer_diameter: read_maybe(r)?,
        undercut: read_maybe(r)?,
    };
    Some(GearCallout { feature, shape, sizes, center: r.vec3()?, axis: r.vec3()?, tooth: r.vec3()?, phase: r.float()?, copies: read_copies(r)? })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{point3, Placement, Primitive};

    fn block() -> Document {
        let mut doc = Document::new();
        doc.with(Op::solid(Primitive::Box { dx: 2.0.into(), dy: 2.0.into(), dz: 2.0.into() }, Placement::at(point3(0.0, 0.0, 0.0)), Mode::NewBody));
        doc.keep_step_keys(true);
        doc.rebuild(None);
        doc
    }

    #[test]
    fn a_body_in_two_places_is_written_once_and_shared_again() {
        let mut doc = block();
        let line = crate::LineRef::along(point3(1.0, 0.0, 0.0));
        doc.with(Op::Pattern { of: vec![FeatureId(1)], along: crate::PatternPath::Linear { direction: line, count: 3.0.into(), spacing: 5.0.into() } });
        doc.rebuild(None);
        // The block and the solid it's made of are only equal, and the copies are the very same.
        for (id, count) in [(1, 1), (2, 2)] {
            let read = read(&doc.saved_step(FeatureId(id), "a").unwrap(), &mut Pool::default()).unwrap();
            let tools = &read.tools.as_ref().unwrap().0;
            assert_eq!((read.added.len(), tools.len()), (count, count));
            assert!(read.added.iter().zip(tools.iter()).all(|(a, b)| Arc::ptr_eq(a, b)));
        }
    }

    #[test]
    fn a_body_that_isnt_valid_isnt_saved() {
        let mut doc = block();
        let built = doc.cache.get_mut(&FeatureId(1)).unwrap();
        let mut broken = (*built.added[0]).clone();
        broken.vertices[0].x += 0.5;
        built.added[0] = Arc::new(broken);
        assert!(matches!(doc.saved_step(FeatureId(1), "a"), Err(SavedError::NotSaveable(why)) if why.contains("isn't valid")));
        // From then on it says so by itself.
        assert!(matches!(&doc.step_sources("a")[0].from, StepFrom::NotSaveable(why) if why.contains("isn't valid")));
    }

    #[test]
    fn different_bodies_never_cancel_out_in_the_strong_key() {
        let key = |n: u8| Key { short: n as u64, strong: [n; 32] };
        let id = |n: u32| BodyId { feature: FeatureId(n), index: 0 };
        let parts = |bodies: Vec<(BodyId, Key)>, tools: Vec<(BodyId, Key)>| Parts { feature: FeatureId(9), own: "x", file: None, bodies, tools, features: Vec::new() };
        let a = parts(vec![(id(1), key(5)), (id(2), key(5))], Vec::new());
        let b = parts(vec![(id(1), key(6)), (id(2), key(6))], Vec::new());
        assert_eq!(a.short(), b.short(), "the short one can");
        let all = [
            a.strong(),
            b.strong(),
            parts(Vec::new(), Vec::new()).strong(),
            parts(vec![(id(1), key(5))], vec![(id(2), key(5))]).strong(),
            parts(vec![(id(2), key(5)), (id(1), key(5))], Vec::new()).strong(),
            Parts { feature: FeatureId(8), ..parts(Vec::new(), Vec::new()) }.strong(),
            Parts { file: Some(&FileText::from("")), ..parts(Vec::new(), Vec::new()) }.strong(),
            Parts { features: vec![(FeatureId(1), key(5))], ..parts(Vec::new(), Vec::new()) }.strong(),
        ];
        for (k, x) in all.iter().enumerate() {
            assert!(all[..k].iter().all(|y| x != y), "{k}");
        }
    }

    /// 100 MB of an import's text take a while, so they're not gone through for nothing.
    #[test]
    fn a_files_text_is_hashed_only_if_a_step_could_be_saved_or_taken() {
        let step = {
            let mut doc = Document::new();
            doc.with(Op::solid(Primitive::Box { dx: 9.0.into(), dy: 8.0.into(), dz: 7.0.into() }, Placement::at(point3(0.0, 0.0, 0.0)), Mode::NewBody));
            coreshape::export::step::write_step(doc.rebuild(None).body.as_ref().unwrap(), "block")
        };
        let text = FileText::from(step);
        let open = || {
            let mut doc = Document::new();
            doc.with(Op::ImportStep { text: text.clone(), mode: Mode::Add });
            doc.with(Op::fillet(crate::EdgeSelect::All, 1.0));
            doc
        };
        let mut doc = open();
        assert_eq!(doc.rebuild(None).failed, None);
        assert!(!text.knows_sha256());
        assert!(doc.step_sources("b").iter().all(|s| s.key.is_none()));
        doc.keep_step_keys(true);
        assert_eq!(doc.rebuild(None).rebuilt_count(), 0);
        assert!(text.knows_sha256());
        let bytes = doc.saved_step(FeatureId(2), "b").unwrap();
        // While steps are on offer, it's what they're found by.
        let mut other = open();
        other.offer_step(SavedStep::new(bytes, "b").unwrap());
        assert_eq!(other.rebuild(None).rebuilt_count(), 1);
        assert_eq!(other.step_sources("b")[1].from, StepFrom::Saved);
    }
}
