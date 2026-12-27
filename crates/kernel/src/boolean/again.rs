//! What two surfaces, or a curve and a surface, were found to have in common, kept for when the same is asked again.
//!
//! A rebuilt document mostly cuts the same faces with the same faces: a change to one feature leaves most of what comes after
//! it where it was, and a big face is met by one tool after another. Following two free-form surfaces along each other is
//! the slowest part of all that, and it goes by nothing but the two surfaces and where it looks. So an old answer is the
//! same as a new one, to the last bit, as long as everything it goes by is the same to the last bit. That's what is compared
//! here, all of it and not just a hash of it.

use super::roots::Contact;
use super::ssi::SsiCurve;
use crate::curve::{Curve, SampledCurve};
use crate::hash::HashMap;
use crate::math::*;
use crate::patch::Patch;
use crate::saved::{curve_bits_with, frame_bits, surface_bits_with, Ways};
use crate::spline::Spline;
use crate::surface::{Chart, Surface};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};

/// How many bytes each of the three tables below may take. A browser gives a page 4 GB at most and never takes any back.
const MOST: usize = if cfg!(target_pointer_width = "32") { 8 << 20 } else { 32 << 20 };

type Key = Box<[u64]>;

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

static PATCHES: Shared<u64> = Shared::new();
static TRACED: Shared<Arc<Traced>> = Shared::new();
static CONTACTS: Shared<Contact> = Shared::new();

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

/// A number that patches only share if they're the same to the last bit. Each rebuild makes its patches anew. One that was let
/// go of is never given again.
fn number(patch: &Patch) -> u64 {
    static NEXT: AtomicU64 = AtomicU64::new(1);
    *patch.number.get_or_init(|| {
        let mut key = Vec::new();
        patch.what_makes_it(&mut key);
        PATCHES.with(|all| {
            all.get(&key, MOST).unwrap_or_else(|| {
                let n = NEXT.fetch_add(1, Ordering::Relaxed);
                all.put(key.into(), n, 0, MOST);
                n
            })
        })
    })
}

/// What everything else in a spline or a patch follows from is enough to compare.
const WAYS: Ways = Ways { spline: Spline::what_makes_it, patch: |patch, out| out.push(number(patch)) };

/// `ssi::contour`, or what it found before.
///
/// Besides the surfaces and where to look, it goes by what `relevant` says about a few points, which is up to the faces. So
/// those are asked about again, and only the same answers will do. It asks for the next one only by what the ones before said,
/// so they're also the ones it would ask about.
#[allow(clippy::too_many_arguments)]
pub(super) fn contour(a: &Surface, chart: &Chart, lo: Vec2, hi: Vec2, b: &Surface, region: &Aabb, relevant: &dyn Fn(Vec3) -> bool) -> crate::error::Result<Vec<SsiCurve>> {
    let mut key = vec![crate::measuring::now() as u64];
    surface_bits_with(a, &mut key, &WAYS);
    surface_bits_with(b, &mut key, &WAYS);
    key.extend([chart.u0, chart.v0, lo.x, lo.y, hi.x, hi.y].map(f64::to_bits));
    key.extend(frame_bits(&chart.frame));
    key.extend([region.min, region.max].into_iter().flat_map(|p| [p.x, p.y, p.z]).map(f64::to_bits));
    if let Some(before) = TRACED.with(|all| all.get(&key, MOST)) {
        if before.asked.iter().all(|&(p, said)| relevant(p) == said) {
            let curve = |f: &Found| {
                let along = SampledCurve::new(f.points.clone(), f.tangents.clone(), (a.clone(), b.clone()));
                SsiCurve { curve: Curve::Sampled(Arc::new(along)), closed: f.closed, t0: f.range.0, t1: f.range.1 }
            };
            return Ok(before.curves.iter().map(curve).collect());
        }
    }
    let asked = std::cell::RefCell::new(Vec::new());
    let curves = super::ssi::contour(a, chart, lo, hi, b, region, &|p| {
        let said = relevant(p);
        asked.borrow_mut().push((p, said));
        said
    })?;
    let found = |c: &SsiCurve| match &c.curve {
        Curve::Sampled(s) => Some(Found { points: s.points.clone(), tangents: s.tangents.clone(), closed: c.closed, range: (c.t0, c.t1) }),
        _ => None,
    };
    if let Some(found) = curves.iter().map(found).collect::<Option<Vec<Found>>>() {
        let asked = asked.into_inner();
        let bytes = asked.len() * size_of::<(Vec3, bool)>() + found.iter().map(|f| size_of::<Found>() + (f.points.len() + f.tangents.len()) * 24).sum::<usize>();
        TRACED.with(|all| all.put(key.into(), Arc::new(Traced { asked, curves: found }), bytes, MOST));
    }
    Ok(curves)
}

/// Where a curve meets a surface, as `find` works it out from these alone and `how`, or as it did before. Only what takes
/// searching a free-form surface is worth keeping.
pub(super) fn contact(curve: &Curve, (t0, t1): (f64, f64), surface: &Surface, tol: f64, how: bool, find: impl FnOnce() -> Contact) -> Contact {
    if !matches!(surface, Surface::Free { .. }) {
        return find();
    }
    let mut key = vec![crate::measuring::now() as u64, how as u64, t0.to_bits(), t1.to_bits(), tol.to_bits()];
    surface_bits_with(surface, &mut key, &WAYS);
    curve_bits_with(curve, &mut key, &WAYS);
    if let Some(before) = CONTACTS.with(|all| all.get(&key, MOST)) {
        return before;
    }
    let found = find();
    let bytes = if let Contact::Roots(list) = &found { list.len() * 8 } else { 0 };
    CONTACTS.with(|all| all.put(key.into(), found.clone(), bytes, MOST));
    found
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
        let find = if before { contour } else { super::super::ssi::contour };
        let mut bits = Vec::new();
        for c in find(a, &chart, lo, hi, b, &region, &relevant).unwrap() {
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
        let find = |says: bool| contour(&a, &chart, lo, hi, &b, &region, &|_| says).unwrap().len();
        let truly = find(false);
        assert!(truly > 0);
        TRACED.with(|all| {
            let key = all.recent.iter().find(|(k, _)| k.contains(&(if let Surface::Free { patch, .. } = &a { number(patch) } else { 0 }))).unwrap().0.clone();
            all.put(key, Arc::new(Traced { asked: vec![(Vec3::ZERO, true)], curves: Vec::new() }), 0, MOST);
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
}
