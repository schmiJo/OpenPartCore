//! What two surfaces, or a curve and a surface, were found to have in common, kept for when the same is asked again.
//!
//! A rebuilt document mostly cuts the same faces with the same faces: a change to one feature leaves most of what comes after
//! it where it was, and a big face is met by one tool after another. Following two free-form surfaces along each other is
//! the slowest part of all that, and it goes by nothing but the two surfaces and where it looks. So an old answer is the
//! same as a new one, to the last bit, as long as everything it goes by is the same to the last bit. That's what is compared
//! here, all of it and not just a hash of it.
//!
//! All of it can be taken as bytes, for the next run of the program to start with: see `take` and `offer`.

use super::apart::FaceOf;
use super::roots::Contact;
use super::ssi::SsiCurve;
use crate::clock;
use crate::curve::{Curve, SampledCurve};
use crate::hash::HashMap;
use crate::math::*;
use crate::patch::Patch;
use crate::saved::{curve_bits_with, frame_bits, surface_bits_with, SavedError, Ways};
use crate::spline::Spline;
use crate::streams::{pack, unpack, Reader, Writer, TARGET};
use crate::surface::{Chart, Surface};
use std::cell::RefCell;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};

/// How many bytes each of the three tables below may take: the patches and curves, the curves found, and the contacts. A
/// browser gives a page 4 GB at most and never takes any back.
const MOST: [usize; 3] = if cfg!(target_pointer_width = "32") { [12 << 20, 8 << 20, 4 << 20] } else { [48 << 20, 32 << 20, 16 << 20] };

type Key = Box<[u64]>;

/// An answer, with where in its key the numbers of patches and curves are, and how many milliseconds it took, if that's known.
struct Answer<T> {
    what: T,
    inner: Vec<u32>,
    ms: Option<f64>,
}

/// Answers by all that they go by. When those since the last clearing out take half of what there's room for, those from before
/// it go, except for the ones that were asked for again since.
struct Answers<V> {
    recent: HashMap<Key, (V, usize)>,
    before: HashMap<Key, (V, usize)>,
    /// What the recent ones take.
    bytes: usize,
}

impl<V: Clone> Answers<V> {
    fn new() -> Answers<V> {
        Answers { recent: HashMap::default(), before: HashMap::default(), bytes: 0 }
    }

    fn get(&mut self, key: &[u64], most: usize) -> Option<V> {
        if let Some((v, _)) = self.recent.get(key) {
            return Some(v.clone());
        }
        let (key, (v, bytes)) = self.before.remove_entry(key)?;
        self.put(key, v.clone(), bytes, most);
        Some(v)
    }

    /// Takes in an answer that takes `bytes` besides its key.
    fn put(&mut self, key: Key, v: V, bytes: usize, most: usize) {
        let all = bytes + key.len() * 8 + size_of::<(Key, (V, usize))>();
        if all > most / 2 {
            return;
        }
        if self.bytes + all > most / 2 {
            self.before = std::mem::take(&mut self.recent);
            self.bytes = 0;
        }
        self.before.remove(&key);
        if self.recent.insert(key, (v, bytes)).is_none() {
            self.bytes += all;
        }
    }
}

impl<T> Answers<Arc<Answer<T>>> {
    fn all(&self) -> impl Iterator<Item = (&[u64], &Answer<T>)> {
        self.recent.iter().chain(&self.before).map(|(k, v)| (&k[..], &*v.0))
    }
}

/// A table that all threads share, made when it's first wanted.
struct Shared<V>(Mutex<Option<Answers<V>>>);

impl<V: Clone> Shared<V> {
    const fn new() -> Shared<V> {
        Shared(Mutex::new(None))
    }

    fn with<R>(&self, f: impl FnOnce(&mut Answers<V>) -> R) -> R {
        f(self.0.lock().unwrap_or_else(PoisonError::into_inner).get_or_insert_with(Answers::new))
    }
}

/// The number of each patch and each long curve, by all that makes it.
static PIECES: Shared<Arc<Answer<u64>>> = Shared::new();
static TRACED: Shared<Arc<Answer<Traced>>> = Shared::new();
static CONTACTS: Shared<Arc<Answer<Contact>>> = Shared::new();
/// How many answers have been worked out and kept.
static ADDED: AtomicU64 = AtomicU64::new(0);

/// The curves that were found, without the two surfaces they run along, and what was asked about the faces on the way.
struct Traced {
    asked: Vec<(Vec3, bool)>,
    curves: Vec<Found>,
}

struct Found {
    points: Vec<Vec3>,
    tangents: Vec<Vec3>,
    closed: bool,
    range: (f64, f64),
}

impl Traced {
    fn bytes(&self) -> usize {
        self.asked.len() * size_of::<(Vec3, bool)>() + self.curves.iter().map(|f| size_of::<Found>() + (f.points.len() + f.tangents.len()) * 24).sum::<usize>()
    }
}

fn contact_bytes(c: &Contact) -> usize {
    if let Contact::Roots(list) = c { list.len() * 8 } else { 0 }
}

/// A number that patches and curves only share if they're the same to the last bit. One that was let go of is never given again.
fn number_of(words: Vec<u64>, inner: Vec<u32>) -> u64 {
    static NEXT: AtomicU64 = AtomicU64::new(1);
    PIECES.with(|all| {
        all.get(&words, MOST[0]).map_or_else(
            || {
                let n = NEXT.fetch_add(1, Ordering::Relaxed);
                let bytes = size_of::<Answer<u64>>() + inner.len() * 4;
                all.put(words.into(), Arc::new(Answer { what: n, inner, ms: None }), bytes, MOST[0]);
                n
            },
            |had| had.what,
        )
    })
}

/// A patch's number. Each rebuild makes its patches anew, and each is only looked up once.
fn number(patch: &Patch) -> u64 {
    *patch.number.get_or_init(|| {
        let mut words = Vec::new();
        patch.what_makes_it(&mut words);
        number_of(words, Vec::new())
    })
}

/// A key being put together. What everything else in a spline or a patch follows from is enough to compare.
struct Making {
    words: Vec<u64>,
    /// Where among them the numbers of patches and curves are.
    inner: Vec<u32>,
}

/// Among a curve's bits, that what follows is its number. The kinds of curves are told apart by smaller ones.
const NUMBERED: u64 = 9;

impl Making {
    fn new(words: Vec<u64>) -> Making {
        Making { words, inner: Vec::new() }
    }

    fn with(&mut self, put: impl FnOnce(&mut Vec<u64>, &Ways)) {
        let inner = RefCell::new(std::mem::take(&mut self.inner));
        let patch = |patch: &Patch, out: &mut Vec<u64>| {
            inner.borrow_mut().push(out.len() as u32);
            out.push(number(patch));
        };
        put(&mut self.words, &Ways { spline: &Spline::what_makes_it, patch: &patch });
        self.inner = inner.into_inner();
    }

    fn surface(&mut self, s: &Surface) {
        self.with(|out, ways| surface_bits_with(s, out, ways));
    }

    /// All that says where a face is on its surface.
    fn face(&mut self, (body, _, f): FaceOf) {
        let face = &body.faces[f];
        self.words.extend([face.flipped as u64, face.chart.u0.to_bits(), face.chart.v0.to_bits(), face.loops.len() as u64]);
        self.words.extend(frame_bits(&face.chart.frame));
        for lp in &face.loops {
            self.words.push(lp.len() as u64);
            for c in lp {
                let e = &body.edges[c.edge];
                self.words.extend([c.reversed as u64, e.t0.to_bits(), e.t1.to_bits()]);
                self.words.extend([body.vertices[e.v0], body.vertices[e.v1]].into_iter().flat_map(|p| [p.x, p.y, p.z]).map(f64::to_bits));
                self.curve(&e.curve);
            }
        }
    }

    /// A long curve goes by a number, as one edge is held against many faces, and its points would be in the key of each.
    fn curve(&mut self, c: &Curve) {
        if !matches!(c, Curve::Sampled(_) | Curve::Spline(_)) {
            return self.with(|out, ways| curve_bits_with(c, out, ways));
        }
        let mut own = Making::new(Vec::new());
        own.with(|out, ways| curve_bits_with(c, out, ways));
        self.words.push(NUMBERED);
        self.inner.push(self.words.len() as u32);
        self.words.push(number_of(own.words, own.inner));
    }
}

/// `ssi::contour`, or what it found before.
///
/// Besides the surfaces and where to look, it goes by what `relevant` says about a few points, which is up to the faces. So
/// those are asked about again, and only the same answers will do. It asks for the next one only by what the ones before said,
/// so they're also the ones it would ask about.
///
/// Two free-form faces that are clearly `apart` need no tracing, and that's kept as well. It goes by the faces' edges, so
/// they're in its key, and what it found is no curves, with nothing asked.
pub(super) fn contour(one: FaceOf, two: FaceOf, (lo, hi): (Vec2, Vec2), region: &Aabb, relevant: &dyn Fn(Vec3) -> bool, crossings: bool) -> crate::error::Result<Vec<SsiCurve>> {
    let (face, other) = (&one.0.faces[one.2], &two.0.faces[two.2]);
    let clear = |key: &Making| {
        if !matches!((&face.surface, &other.surface), (Surface::Free { .. }, Surface::Free { .. })) {
            return false;
        }
        let mut key = Making { words: key.words.clone(), inner: key.inner.clone() };
        key.face(one);
        key.face(two);
        if TRACED.with(|all| all.get(&key.words, MOST[1])).is_some() {
            return true;
        }
        let start = clock::now();
        let clear = super::apart::apart(one, two, (lo, hi), region);
        if clear {
            keep(&TRACED, key.words, Answer { what: Traced { asked: Vec::new(), curves: Vec::new() }, inner: key.inner, ms: clock::since(start) }, 0, MOST[1]);
            ADDED.fetch_add(1, Ordering::Relaxed);
        }
        clear
    };
    traced(&face.surface, &face.chart, lo, hi, &other.surface, region, relevant, crossings, &clear)
}

#[allow(clippy::too_many_arguments)]
fn traced(a: &Surface, chart: &Chart, lo: Vec2, hi: Vec2, b: &Surface, region: &Aabb, relevant: &dyn Fn(Vec3) -> bool, crossings: bool, clear: &dyn Fn(&Making) -> bool) -> crate::error::Result<Vec<SsiCurve>> {
    let mut key = Making::new(vec![crate::measuring::now() as u64 | (crossings as u64) << 8]);
    key.surface(a);
    key.surface(b);
    key.words.extend([chart.u0, chart.v0, lo.x, lo.y, hi.x, hi.y].map(f64::to_bits));
    key.words.extend(frame_bits(&chart.frame));
    key.words.extend([region.min, region.max].into_iter().flat_map(|p| [p.x, p.y, p.z]).map(f64::to_bits));
    if let Some(before) = TRACED.with(|all| all.get(&key.words, MOST[1])) {
        if before.what.asked.iter().all(|&(p, said)| relevant(p) == said) {
            let curve = |f: &Found| {
                let along = SampledCurve::new(f.points.clone(), f.tangents.clone(), (a.clone(), b.clone()));
                SsiCurve { curve: Curve::Sampled(Arc::new(along)), closed: f.closed, t0: f.range.0, t1: f.range.1 }
            };
            return Ok(before.what.curves.iter().map(curve).collect());
        }
    }
    if clear(&key) {
        return Ok(Vec::new());
    }
    let start = clock::now();
    let asked = RefCell::new(Vec::new());
    let curves = super::ssi::contour(a, chart, lo, hi, b, region, &|p| {
        let said = relevant(p);
        asked.borrow_mut().push((p, said));
        said
    }, crossings)?;
    let found = |c: &SsiCurve| match &c.curve {
        Curve::Sampled(s) => Some(Found { points: s.points.clone(), tangents: s.tangents.clone(), closed: c.closed, range: (c.t0, c.t1) }),
        _ => None,
    };
    if let Some(found) = curves.iter().map(found).collect::<Option<Vec<Found>>>() {
        let what = Traced { asked: asked.into_inner(), curves: found };
        let bytes = what.bytes();
        keep(&TRACED, key.words, Answer { what, inner: key.inner, ms: clock::since(start) }, bytes, MOST[1]);
        ADDED.fetch_add(1, Ordering::Relaxed);
    }
    Ok(curves)
}

/// Where a curve meets a surface, as `find` works it out from these alone and `how`, or as it did before. Only what takes
/// searching a free-form surface is worth keeping.
pub(super) fn contact(curve: &Curve, (t0, t1): (f64, f64), surface: &Surface, tol: f64, how: bool, find: impl FnOnce() -> Contact) -> Contact {
    if !matches!(surface, Surface::Free { .. }) {
        return find();
    }
    let mut key = Making::new(vec![crate::measuring::now() as u64, how as u64, t0.to_bits(), t1.to_bits(), tol.to_bits()]);
    key.surface(surface);
    key.curve(curve);
    if let Some(before) = CONTACTS.with(|all| all.get(&key.words, MOST[2])) {
        return before.what.clone();
    }
    let start = clock::now();
    let found = find();
    let bytes = contact_bytes(&found);
    keep(&CONTACTS, key.words, Answer { what: found.clone(), inner: key.inner, ms: clock::since(start) }, bytes, MOST[2]);
    ADDED.fetch_add(1, Ordering::Relaxed);
    found
}

fn keep<T>(table: &Shared<Arc<Answer<T>>>, words: Vec<u64>, answer: Answer<T>, bytes: usize, most: usize) {
    let bytes = bytes + size_of::<Answer<T>>() + answer.inner.len() * 4;
    table.with(|all| all.put(words.into(), Arc::new(answer), bytes, most));
}

// ----- As bytes -----

const MAGIC: &[u8; 8] = b"csAGAIN\n";
/// Raised when the layout of the bytes changes. How answers are worked out is covered by the build's name.
const VERSION: u32 = 1;
const OWN: usize = 16;

/// How many answers this run of the program has worked out and kept so far, whatever document they were for. As long as it's
/// the number it was at the last `take`, another would bring nothing new.
pub fn added() -> u64 {
    ADDED.load(Ordering::Relaxed)
}

/// An answer that could be written: how long it took, about how many bytes it takes without its pieces, and its key.
struct Candidate<'a> {
    ms: f64,
    bytes: usize,
    key: &'a [u64],
    inner: &'a [u32],
    what: What<'a>,
}

enum What<'a> {
    Traced(&'a Traced),
    Contact(&'a Contact),
}

/// No more than this many bytes for a whole number that's a count or a place in a list.
const WHOLE: usize = 5;

fn key_size(key: &[u64], inner: &[u32]) -> usize {
    key.len() * 8 + (2 + inner.len() * 2) * WHOLE
}

fn put_key(w: &mut Writer, key: &[u64], inner: &[u32], places: &HashMap<u64, usize>) {
    w.int(inner.len());
    for &at in inner {
        w.int(at as usize);
        w.int(places[&key[at as usize]]);
    }
    w.int(key.len());
    let mut next = inner.iter().peekable();
    for (at, word) in key.iter().enumerate() {
        // The numbers are only good in this run.
        if next.next_if(|n| **n as usize == at).is_none() {
            w.float(f64::from_bits(*word));
        }
    }
}

/// What's kept as bytes, at most `most` of them, for `offer` to another run of the same `build`. If not all of it fits, what
/// took the longest for its size goes first. It's of every document that was open in this run, as nothing here says which.
pub fn take(build: &str, most: usize) -> Vec<u8> {
    PIECES.with(|pieces| TRACED.with(|traced| CONTACTS.with(|contacts| written(build, most, pieces, traced, contacts))))
}

fn written(build: &str, most: usize, pieces: &Answers<Arc<Answer<u64>>>, traced: &Answers<Arc<Answer<Traced>>>, contacts: &Answers<Arc<Answer<Contact>>>) -> Vec<u8> {
    let known: HashMap<u64, (&[u64], &[u32])> = pieces.all().map(|(key, a)| (a.what, (key, &a.inner[..]))).collect();
    let mut all: Vec<Candidate> = Vec::new();
    for (key, a) in traced.all() {
        let floats = a.what.asked.len() * 3 + a.what.curves.iter().map(|c| (c.points.len() + c.tangents.len()) * 3 + 2).sum::<usize>();
        let whole = 1 + a.what.asked.len() + 1 + a.what.curves.len() * 3;
        // Without a clock, these are known to take far longer than contacts.
        all.push(Candidate { ms: a.ms.unwrap_or(10.0), bytes: key_size(key, &a.inner) + 8 + floats * 8 + whole * WHOLE, key, inner: &a.inner, what: What::Traced(&a.what) });
    }
    for (key, a) in contacts.all() {
        all.push(Candidate { ms: a.ms.unwrap_or(0.1), bytes: key_size(key, &a.inner) + 8 + 2 * WHOLE + contact_bytes(&a.what), key, inner: &a.inner, what: What::Contact(&a.what) });
    }
    // Ties go by the keys, so that the order is never up to the tables.
    all.sort_by(|a, b| (b.ms / b.bytes as f64).total_cmp(&(a.ms / a.bytes as f64)).then_with(|| a.key.cmp(b.key)));

    let mut sum = OWN + crate::streams::TAIL + (build.len() * 2 + 4) * WHOLE;
    let mut used: std::collections::BTreeSet<u64> = Default::default();
    let mut chosen = Vec::new();
    for c in all {
        // The pieces it needs that aren't in yet, and theirs. One that was let go of takes the answer with it.
        let mut needed: Vec<u64> = c.inner.iter().map(|&at| c.key[at as usize]).collect();
        let (mut bytes, mut at) = (c.bytes, 0);
        let whole = loop {
            let Some(&n) = needed.get(at) else { break true };
            at += 1;
            if used.contains(&n) || needed[..at - 1].contains(&n) {
                continue;
            }
            let Some((key, inner)) = known.get(&n) else { break false };
            bytes += key_size(key, inner);
            needed.extend(inner.iter().map(|&i| key[i as usize]));
        };
        if whole && sum + bytes <= most {
            sum += bytes;
            used.extend(needed);
            chosen.push(c);
        }
    }

    let mut w = Writer::default();
    w.text(build);
    // A curve gets its number after the patches it runs on, unless those were let go of in between and numbered again, so
    // they're put in an order in which each comes after what it's made of.
    let mut places: HashMap<u64, usize> = HashMap::default();
    let (first, then): (Vec<u64>, Vec<u64>) = used.iter().partition(|n| known[n].1.is_empty());
    w.int(first.len() + then.len());
    for n in first.into_iter().chain(then) {
        let (key, inner) = known[&n];
        put_key(&mut w, key, inner, &places);
        places.insert(n, places.len());
    }
    w.int(chosen.len());
    // The best come last, as what's offered last is let go of last.
    for c in chosen.iter().rev() {
        put_key(&mut w, c.key, c.inner, &places);
        w.float(c.ms);
        match c.what {
            What::Traced(t) => {
                w.int(0);
                w.int(t.asked.len());
                for (p, said) in &t.asked {
                    w.vec3(*p);
                    w.int(*said as usize);
                }
                w.int(t.curves.len());
                for f in &t.curves {
                    w.vecs(&f.points);
                    w.vecs(&f.tangents);
                    w.int(f.closed as usize);
                    w.float(f.range.0);
                    w.float(f.range.1);
                }
            }
            What::Contact(Contact::Roots(list)) => {
                w.int(1);
                w.list(list);
            }
            What::Contact(Contact::OnSurface) => w.int(2),
        }
    }
    let mut own = Vec::with_capacity(OWN);
    own.extend_from_slice(MAGIC);
    [VERSION, TARGET].iter().for_each(|x| own.extend_from_slice(&x.to_le_bytes()));
    pack(&own, &w, &[])
}

/// One piece or answer as it was read, whose key still has places in the list of pieces where numbers go.
struct ReadKey {
    words: Vec<u64>,
    inner: Vec<u32>,
}

enum ReadWhat {
    Traced(Traced),
    Contact(Contact),
}

/// What's in the bytes, of which nothing has been taken in yet.
fn read(bytes: &[u8], build: &str) -> Result<Contents, SavedError> {
    if !MAGIC.starts_with(&bytes[..bytes.len().min(MAGIC.len())]) {
        return Err(SavedError::Damaged);
    }
    let word = |at: usize| bytes.get(at..at + 4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]])).ok_or(SavedError::CutOff);
    let found = word(8)?;
    if found != VERSION {
        return Err(SavedError::Version { found, wanted: VERSION });
    }
    if word(12)? != TARGET {
        return Err(SavedError::Target);
    }
    let (mut r, words) = unpack(bytes, OWN)?;
    if r.text().ok_or(SavedError::Damaged)? != build {
        return Err(SavedError::Build);
    }
    contents(&mut r).filter(|_| words.is_empty()).ok_or(SavedError::Damaged)
}

/// Takes in what `take` gave another run of the same `build`, before or after a document is opened, and says how many answers
/// that was. Bytes that are damaged, or from another build or kind of machine, are refused, and then nothing of them is taken.
pub fn offer(bytes: &[u8], build: &str) -> Result<usize, SavedError> {
    let (pieces, answers) = read(bytes, build)?;

    let mut numbers: Vec<u64> = Vec::with_capacity(pieces.len());
    for mut p in pieces {
        p.inner.iter().for_each(|&at| p.words[at as usize] = numbers[p.words[at as usize] as usize]);
        numbers.push(number_of(p.words, p.inner));
    }
    let count = answers.len();
    for (mut key, ms, what) in answers {
        key.inner.iter().for_each(|&at| key.words[at as usize] = numbers[key.words[at as usize] as usize]);
        match what {
            ReadWhat::Traced(what) => {
                let bytes = what.bytes();
                keep(&TRACED, key.words, Answer { what, inner: key.inner, ms: Some(ms) }, bytes, MOST[1]);
            }
            ReadWhat::Contact(what) => {
                let bytes = contact_bytes(&what);
                keep(&CONTACTS, key.words, Answer { what, inner: key.inner, ms: Some(ms) }, bytes, MOST[2]);
            }
        }
    }
    Ok(count)
}

fn read_key(r: &mut Reader, pieces: usize) -> Option<ReadKey> {
    let n = r.count()?;
    let mut inner: Vec<(usize, usize)> = Vec::with_capacity(n);
    for _ in 0..n {
        let (at, piece) = (r.int()?, r.int()?);
        if piece >= pieces || inner.last().is_some_and(|l| l.0 >= at) {
            return None;
        }
        inner.push((at, piece));
    }
    let n = r.int()?;
    let mut words = Vec::new();
    let mut next = inner.iter().peekable();
    for at in 0..n {
        words.push(match next.next_if(|i| i.0 == at) {
            Some(i) => i.1 as u64,
            None => r.float()?.to_bits(),
        });
    }
    next.next().is_none().then(|| ReadKey { words, inner: inner.iter().map(|i| i.0 as u32).collect() })
}

type Contents = (Vec<ReadKey>, Vec<(ReadKey, f64, ReadWhat)>);

fn contents(r: &mut Reader) -> Option<Contents> {
    let yes = |n: usize| (n < 2).then_some(n == 1);
    let mut pieces = Vec::new();
    for k in 0..r.count()? {
        pieces.push(read_key(r, k)?);
    }
    let mut answers = Vec::new();
    for _ in 0..r.count()? {
        let key = read_key(r, pieces.len())?;
        let ms = r.float()?;
        let what = match r.int()? {
            0 => {
                let mut t = Traced { asked: Vec::new(), curves: Vec::new() };
                for _ in 0..r.count()? {
                    t.asked.push((r.vec3()?, yes(r.int()?)?));
                }
                for _ in 0..r.count()? {
                    let (points, tangents) = (r.vecs()?, r.vecs()?);
                    if points.len() != tangents.len() {
                        return None;
                    }
                    t.curves.push(Found { points, tangents, closed: yes(r.int()?)?, range: (r.float()?, r.float()?) });
                }
                ReadWhat::Traced(t)
            }
            1 => ReadWhat::Contact(Contact::Roots(r.list()?)),
            2 => ReadWhat::Contact(Contact::OnSurface),
            _ => return None,
        };
        answers.push((key, ms, what));
    }
    r.at_end().then_some((pieces, answers))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::roots::curve_surface_contact;
    use crate::saved::curve_bits;
    use std::cell::Cell;

    /// A bicubic surface over 30 by 30, with a bump, and its middle control points this much higher.
    fn bump(up: f64) -> Surface {
        let points = (0..16).map(|k| v3((k / 4) as f64 * 10.0, (k % 4) as f64 * 10.0, if matches!(k, 5 | 6 | 9 | 10) { 6.0 + up } else { 0.0 })).collect();
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let patch = Patch::new((3, 3), (knots.clone(), knots), (4, 4), points, vec![1.0; 16]).unwrap();
        Surface::Free { frame: Frame::WORLD, patch: Arc::new(patch) }
    }

    fn slanted() -> Surface {
        Surface::Plane(Frame::new(v3(0.0, 0.0, 1.0), v3(0.05, 0.1, 1.0).normalized(), Vec3::X))
    }

    /// The curves between two surfaces as bits, and how many times the faces were asked about a point.
    fn met(a: &Surface, b: &Surface, says: bool, before: bool) -> (Vec<u64>, usize) {
        let chart = Chart::default();
        let (lo, hi) = (a.to_chart(&chart, v3(1.0, 1.0, 0.0)), a.to_chart(&chart, v3(29.0, 29.0, 0.0)));
        let region = Aabb { min: v3(0.0, 0.0, -5.0), max: v3(30.0, 30.0, 10.0) };
        let asked = Cell::new(0);
        let relevant = |_: Vec3| {
            asked.set(asked.get() + 1);
            says
        };
        let (lo, hi) = (v2(lo.x.min(hi.x), lo.y.min(hi.y)), v2(lo.x.max(hi.x), lo.y.max(hi.y)));
        let again = |relevant: &dyn Fn(Vec3) -> bool| traced(a, &chart, lo, hi, b, &region, relevant, false, &|_| false);
        let plain = |relevant: &dyn Fn(Vec3) -> bool| super::super::ssi::contour(a, &chart, lo, hi, b, &region, relevant, false);
        let mut bits = Vec::new();
        for c in (if before { again(&relevant) } else { plain(&relevant) }).unwrap() {
            curve_bits(&c.curve, &mut bits);
            bits.extend([c.closed as u64, c.t0.to_bits(), c.t1.to_bits()]);
        }
        (bits, asked.get())
    }

    #[test]
    fn a_curve_found_before_is_the_same_to_the_last_bit() {
        let plain = met(&bump(0.0), &slanted(), true, false).0;
        assert!(plain.len() > 100);
        // Each is a surface of its own, as every rebuild makes them anew.
        for _ in 0..3 {
            assert!(met(&bump(0.0), &slanted(), true, true).0 == plain);
        }
        // One that's off by the least there is isn't the same surface.
        let near = met(&bump(1e-15), &slanted(), true, false).0;
        assert!(near != plain);
        assert!(met(&bump(1e-15), &slanted(), true, true).0 == near);
    }

    #[test]
    fn equal_patches_share_a_number_and_others_never_do() {
        let of = |s: &Surface| if let Surface::Free { patch, .. } = s { number(patch) } else { 0 };
        assert_eq!(of(&bump(2.0)), of(&bump(2.0)));
        assert_ne!(of(&bump(2.0)), of(&bump(2.0 + 1e-14)));
        let Surface::Free { patch, .. } = bump(2.0) else { unreachable!() };
        // Every control point counts, even one that changes nothing else about the patch.
        let mut key = Vec::new();
        patch.what_makes_it(&mut key);
        assert!(key.windows(3).any(|w| *w == [10.0f64, 20.0, 8.0].map(f64::to_bits)));
        assert_ne!(number(&patch.moved_by(0.5).unwrap()), number(&patch));
    }

    #[test]
    fn a_contact_found_before_is_the_same_and_only_for_the_same_curve_and_range() {
        let up = |x: f64| Curve::Line { origin: v3(x, 14.0, -20.0), dir: Vec3::Z };
        for (x, range) in [(12.0, (0.0, 40.0)), (12.5, (0.0, 40.0)), (12.0, (0.0, 15.0)), (12.0, (0.0, 40.0))] {
            let plain = curve_surface_contact(&up(x), range.0, range.1, &bump(1.0), TOL);
            for _ in 0..2 {
                assert_eq!(contact(&up(x), range, &bump(1.0), TOL, false, || curve_surface_contact(&up(x), range.0, range.1, &bump(1.0), TOL)), plain);
            }
        }
        // The second time, nothing is worked out.
        contact(&up(12.0), (0.0, 40.0), &bump(1.0), TOL, false, || panic!("it was found before"));
    }

    /// An answer goes by what the faces said, so one that got other answers from them can't be used.
    #[test]
    fn other_faces_on_the_same_surfaces_get_an_answer_of_their_own() {
        let (a, b) = (bump(3.0), slanted());
        let chart = Chart::default();
        let region = Aabb { min: v3(0.0, 0.0, -5.0), max: v3(30.0, 30.0, 10.0) };
        // Planted among the kept ones: no curves, for faces that say yes at one point.
        let (lo, hi) = (v2(-1.0, -1.0), v2(31.0, 31.0));
        let find = |says: bool| traced(&a, &chart, lo, hi, &b, &region, &|_| says, false, &|_| false).unwrap().len();
        let truly = find(false);
        assert!(truly > 0);
        TRACED.with(|all| {
            // Other tests fill the table too, and a patch's number is small enough to be in their keys as something else, so only
            // where the first patch's number belongs counts.
            let Surface::Free { patch, .. } = &a else { unreachable!() };
            let ours = |k: &[u64], v: &Answer<Traced>| v.inner.first().is_some_and(|&at| k[at as usize] == number(patch));
            let key: Key = all.all().find(|(k, v)| ours(k, v)).unwrap().0.into();
            all.put(key, Arc::new(Answer { what: Traced { asked: vec![(Vec3::ZERO, true)], curves: Vec::new() }, inner: Vec::new(), ms: None }), 0, MOST[1]);
        });
        assert_eq!(find(true), 0);
        assert_eq!(find(false), truly);
    }

    #[test]
    fn a_full_table_lets_go_of_what_was_not_asked_for_since() {
        let each = 8 + size_of::<(Key, (u32, usize))>();
        let most = 20 * each;
        let mut all: Answers<u32> = Answers::new();
        for k in 0..1000u64 {
            all.put(Box::new([k]), k as u32, 0, most);
            assert_eq!(all.get(&[0], most), Some(0), "asked for all along, and gone after {k}");
            assert_eq!(all.get(&[k], most), Some(k as u32));
            assert!(all.recent.len() + all.before.len() <= 20);
        }
        assert_eq!(all.get(&[500], most), None);
        // What's too big to keep isn't.
        all.put(Box::new([5000]), 1, most, most);
        assert_eq!(all.get(&[5000], most), None);
    }

    /// Bytes with a traced curve in them, and where that curve meets a surface, which goes by the curve and so by a patch.
    fn some_bytes(up: f64, most: usize) -> Vec<u8> {
        let (a, b) = (bump(up), slanted());
        let chart = Chart::default();
        let region = Aabb { min: v3(0.0, 0.0, -5.0), max: v3(30.0, 30.0, 10.0) };
        let found = traced(&a, &chart, v2(-1.0, -1.0), v2(31.0, 31.0), &b, &region, &|_| true, false, &|_| false).unwrap();
        for c in &found {
            let other = bump(up + 0.5);
            contact(&c.curve, (c.t0, c.t1), &other, TOL, false, || curve_surface_contact(&c.curve, c.t0, c.t1, &other, TOL));
        }
        take("a build", most)
    }

    #[test]
    fn answers_as_bytes_are_all_there_and_bytes_that_are_not_right_are_refused() {
        let bytes = some_bytes(4.0, usize::MAX);
        let (pieces, answers) = read(&bytes, "a build").unwrap();
        assert!(pieces.iter().any(|p| !p.inner.is_empty()), "a curve that runs along a patch");
        assert!(answers.iter().any(|a| matches!(a.2, ReadWhat::Traced(_))) && answers.iter().any(|a| matches!(a.2, ReadWhat::Contact(_))));
        assert_eq!(offer(&bytes, "a build"), Ok(answers.len()));
        assert_eq!(offer(&bytes, "another"), Err(SavedError::Build));
        for cut in (0..bytes.len()).step_by(bytes.len() / 200 + 1).chain([0, 7, 8, 15, 16, 40]) {
            assert!(offer(&bytes[..cut], "a build").is_err(), "cut off at {cut}");
        }
        for at in (0..64).chain((64..bytes.len()).step_by(bytes.len() / 300 + 1)) {
            let mut bad = bytes.clone();
            bad[at] ^= 1 << (at % 8);
            assert!(offer(&bad, "a build").is_err(), "damaged at {at}");
        }
    }

    #[test]
    fn a_limit_in_bytes_is_kept_to() {
        some_bytes(5.0, 0);
        let count = |b: &[u8]| read(b, "a build").unwrap().1.len();
        // All from the tables as they are at one moment, as other tests put answers in too.
        PIECES.with(|pieces| {
            TRACED.with(|traced| {
                CONTACTS.with(|contacts| {
                    let some = |most: usize| written("a build", most, pieces, traced, contacts);
                    let all = some(usize::MAX);
                    for part in [8, 4, 2, 1] {
                        assert!(some(all.len() / part).len() <= all.len() / part);
                    }
                    assert!(count(&some(all.len() / 2)) > 0);
                    assert_eq!(count(&some(0)), 0);
                })
            })
        });
    }

    /// What goes first is what took longest for its size, and an answer whose patch was let go of is left out.
    #[test]
    fn the_answers_that_took_longest_go_first() {
        let (mut pieces, mut contacts) = (Answers::new(), Answers::new());
        let most = 1 << 20;
        pieces.put(Box::new([77]), Arc::new(Answer { what: 5, inner: Vec::new(), ms: None }), 0, most);
        for k in 0..100u64 {
            let which = if k == 50 { 6 } else { 5 };
            contacts.put(Box::new([k, which]), Arc::new(Answer { what: Contact::Roots(vec![k as f64]), inner: vec![1], ms: Some(k as f64) }), 8, most);
        }
        let kept = |most: usize| -> Vec<u64> { read(&written("b", most, &pieces, &Answers::new(), &contacts), "b").unwrap().1.iter().map(|a| a.0.words[0]).collect() };
        assert_eq!(kept(usize::MAX), (0..100).filter(|k| *k != 50).collect::<Vec<u64>>());
        // These are all of one size, so more room never holds fewer. A big one could take the place of several small ones.
        let counts: Vec<usize> = (0..60).map(|k| kept(k * 100).len()).collect();
        assert!(counts.is_sorted() && counts[0] == 0 && counts[59] > counts[10]);
        let some = kept(1000);
        assert!(some.len() > 5 && some.len() < 50);
        assert_eq!(some, (100 - some.len() as u64..100).collect::<Vec<u64>>());
    }
}
