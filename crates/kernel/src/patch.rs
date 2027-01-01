//! Free-form surfaces: a rational tensor-product B-spline, stored as a grid of Bezier cells.
//!
//! The kernel's Booleans rest on one guarantee: a surface's distance function never overstates how far away
//! the surface is, so a value of `d` proves nothing on the surface lies within `d`. A patch keeps that, and the
//! closest point is found with certainty rather than by following a guess from somewhere nearby:
//!
//! * The closest point in the interior makes `(A - p w) . (A_s w - A w_s)` and its partner in `t` both zero. In
//!   Bernstein form their coefficients are linear in `p` and bound their values, so a box where all of one
//!   polynomial's coefficients have one sign can't hold a closest point, and it's discarded.
//! * A box whose Jacobian is regular across its whole range holds at most one root, and Newton finds it.
//! * The rest of the closest points are on the four boundary curves, which `Spline::closest` handles.
//!
//! Past its boundary a patch carries on along its tangent planes, as a curve carries on along its end tangents,
//! so a section through the edge of a face continues smoothly. Out there the value is the height above the
//! tangent plane at the nearest boundary point. It's no larger than the distance to the patch, so the
//! guarantee still holds for every point of the patch, which is where faces are.

use crate::error::{Error, Result};
use crate::kept::Recent;
use crate::math::*;
use crate::measuring::Measuring;
use crate::spline::{basis_functions, box_distance, find_knot_span, product_weights, Hom, Spline, MAX_DEGREE};
use std::cell::{Cell as ThreadCell, RefCell};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, OnceLock, PoisonError, RwLock, Weak};

/// How many boxes one closest-point search may open. Near the surface a search takes a handful. This only
/// matters where a great many points are almost equally close, such as at the center of a sphere's patch,
/// and there the search reports a distance it can prove instead of an exact one.
const SEARCH_BUDGET: usize = 600;
const SEARCH_DEPTH: u32 = 28;

/// What a grid of Bernstein coefficients needs for halving.
trait Midpoint: Copy {
    fn midpoint(self, o: Self) -> Self;
}

impl Midpoint for f64 {
    fn midpoint(self, o: f64) -> f64 {
        (self + o) / 2.0
    }
}

impl Midpoint for Vec3 {
    fn midpoint(self, o: Vec3) -> Vec3 {
        (self + o) * 0.5
    }
}

impl Midpoint for Hom {
    fn midpoint(self, o: Hom) -> Hom {
        self.lerp(o, 0.5)
    }
}

/// A Bernstein polynomial over a rectangle: `r` coefficients across `s` and `c` across `t`.
#[derive(Clone)]
struct Grid<T = f64> {
    r: usize,
    c: usize,
    a: Vec<T>,
}

impl<T: Midpoint> Grid<T> {
    /// Both halves in `s`, or in `t` if `along_t`.
    fn halves(self, along_t: bool) -> (Grid<T>, Grid<T>) {
        let (r, c) = (self.r, self.c);
        let mut left = self;
        let mut right = left.clone();
        // Each round gives one more of the first half's control points, and leaves one more of the second half's in place.
        if along_t {
            for (left, right) in left.a.chunks_exact_mut(c).zip(right.a.chunks_exact_mut(c)) {
                for level in 0..c {
                    left[level] = right[0];
                    for i in 0..c - 1 - level {
                        right[i] = right[i].midpoint(right[i + 1]);
                    }
                }
            }
        } else {
            for level in 0..r {
                left.a[level * c..(level + 1) * c].copy_from_slice(&right.a[..c]);
                for i in 0..r - 1 - level {
                    let (a, b) = right.a[i * c..(i + 2) * c].split_at_mut(c);
                    for (x, y) in a.iter_mut().zip(b) {
                        *x = x.midpoint(*y);
                    }
                }
            }
        }
        (left, right)
    }
}

/// How many rows of a grid are worked on side by side. Each one's numbers come out as they would by itself.
const AT_ONCE: usize = 4;

/// The rows' numbers side by side: all the first ones, then all the second ones.
fn side_by_side(rows: &[f64], out: &mut [[f64; AT_ONCE]]) {
    for (lane, row) in rows.chunks_exact(out.len()).enumerate() {
        for (x, out) in row.iter().zip(out.iter_mut()) {
            out[lane] = *x;
        }
    }
}

fn halfway(a: [f64; AT_ONCE], b: [f64; AT_ONCE]) -> [f64; AT_ONCE] {
    std::array::from_fn(|i| (a[i] + b[i]) / 2.0)
}

/// The value of a polynomial in the middle, from its coefficients, which are used up.
fn middle_of(line: &mut [f64]) -> f64 {
    for level in (1..line.len()).rev() {
        for k in 0..level {
            line[k] = (line[k] + line[k + 1]) / 2.0;
        }
    }
    line[0]
}

/// A grid of coefficients held somewhere else.
#[derive(Clone, Copy)]
struct View<'a> {
    r: usize,
    c: usize,
    a: &'a [f64],
}

impl Grid<f64> {
    fn view(&self) -> View<'_> {
        View { r: self.r, c: self.c, a: &self.a }
    }
}

impl View<'_> {
    /// The value at the middle of the box.
    fn center_value(&self) -> f64 {
        let c = self.c;
        let mut middles = [0.0; MOST_LINES];
        for (rows, out) in self.a.chunks(AT_ONCE * c).zip(middles.chunks_mut(AT_ONCE)) {
            let mut work = [[0.0; AT_ONCE]; MOST_LINES];
            let work = &mut work[..c];
            side_by_side(rows, work);
            for level in (1..c).rev() {
                for k in 0..level {
                    work[k] = halfway(work[k], work[k + 1]);
                }
            }
            out.copy_from_slice(&work[0][..out.len()]);
        }
        middle_of(&mut middles[..self.r])
    }

    fn one_sign(&self) -> bool {
        self.a.iter().all(|&x| x > 0.0) || self.a.iter().all(|&x| x < 0.0)
    }

    /// The range of the derivative along `s`, or `t`, bounded by its own Bernstein coefficients.
    fn slope(&self, along_t: bool) -> (f64, f64) {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        let (r, c) = (self.r, self.c);
        let degree = if along_t { c } else { r } as f64 - 1.0;
        if degree < 1.0 {
            return (0.0, 0.0);
        }
        // From each coefficient to the next along the way, all taken in any order, as only the least and most count.
        let step = if along_t { 1 } else { c };
        for line in self.a.chunks_exact(c).take(if along_t { r } else { 1 }) {
            let line = if along_t { line } else { self.a };
            for (from, next) in line.iter().zip(&line[step..]) {
                let d = (next - from) * degree;
                lo = if d < lo { d } else { lo };
                hi = if d > hi { d } else { hi };
            }
        }
        (lo, hi)
    }
}

/// The ranges of the two polynomials' four partial derivatives over a box.
struct Slopes {
    a: (f64, f64),
    b: (f64, f64),
    c: (f64, f64),
    d: (f64, f64),
}

impl Slopes {
    fn of(gs: View, gt: View) -> Slopes {
        Slopes { a: gs.slope(false), b: gs.slope(true), c: gt.slope(false), d: gt.slope(true) }
    }

    /// Whether the Jacobian can't vanish over the box, which allows at most one common root.
    fn regular(&self) -> bool {
        let smallest = |(lo, hi): (f64, f64)| if lo > 0.0 { lo } else if hi < 0.0 { -hi } else { 0.0 };
        let largest = |(lo, hi): (f64, f64)| lo.abs().max(hi.abs());
        let (a, b, c, d) = (self.a, self.b, self.c, self.d);
        smallest(a) * smallest(d) > largest(b) * largest(c) || smallest(b) * smallest(c) > largest(a) * largest(d)
    }

    /// Krawczyk's test: every common root in the box lies in an image of the box worked out from its center,
    /// so an image that misses the box proves there's no root in it. A box right beside the answer gets
    /// settled here in one step, where cutting it up would take many.
    /// The two values at the center are asked for only if the ranges alone leave it open.
    fn no_root(&self, center: impl FnOnce() -> (f64, f64)) -> bool {
        let mid = |r: (f64, f64)| (r.0 + r.1) / 2.0;
        let rad = |r: (f64, f64)| (r.1 - r.0) / 2.0;
        let (ma, mb, mc, md) = (mid(self.a), mid(self.b), mid(self.c), mid(self.d));
        let det = ma * md - mb * mc;
        if det == 0.0 || !det.is_finite() {
            return false;
        }
        let (y11, y12, y21, y22) = (md / det, -mb / det, -mc / det, ma / det);
        let (fs, ft) = center();
        let (cx, cy) = (0.5 - (y11 * fs + y12 * ft), 0.5 - (y21 * fs + y22 * ft));
        let (ra, rb, rc, rd) = (rad(self.a), rad(self.b), rad(self.c), rad(self.d));
        // The box's half width is a half in each direction.
        let px = 0.5 * (y11.abs() * (ra + rb) + y12.abs() * (rc + rd));
        let py = 0.5 * (y21.abs() * (ra + rb) + y22.abs() * (rc + rd));
        const SLACK: f64 = 1e-9;
        cx - px > 1.0 + SLACK || cx + px < -SLACK || cy - py > 1.0 + SLACK || cy + py < -SLACK
    }
}

/// One of a leaf's two stationary polynomials for any point `p`, whose coefficients are `c[i] - p . v[i]`. The vectors are
/// held by coordinate, as a search works a whole table out at once, and most tables it meets only to find they have one sign.
struct Table {
    r: usize,
    c: usize,
    constant: Vec<f64>,
    x: Vec<f64>,
    y: Vec<f64>,
    z: Vec<f64>,
}

impl Table {
    fn new(cs: &Grid, vs: &Grid<Vec3>) -> Table {
        let part = |f: fn(&Vec3) -> f64| vs.a.iter().map(f).collect();
        Table { r: cs.r, c: cs.c, constant: cs.a.clone(), x: part(|v| v.x), y: part(|v| v.y), z: part(|v| v.z) }
    }

    fn len(&self) -> usize {
        self.constant.len()
    }

    /// The table over a part of the box: halved along `t` or not each time, and then the second half or the first.
    fn cut(&self, ways: &[(bool, bool)]) -> Table {
        let mut other = vec![0.0; self.len()];
        let mut part = |of: &[f64]| {
            let mut now = of.to_vec();
            for &(along_t, second) in ways {
                halve(&mut now, &mut other, (self.r, self.c), along_t);
                if second {
                    std::mem::swap(&mut now, &mut other);
                }
            }
            now
        };
        Table { r: self.r, c: self.c, constant: part(&self.constant), x: part(&self.x), y: part(&self.y), z: part(&self.z) }
    }

    /// Whether the polynomial's coefficients for a point are all of one sign, stopping as soon as that's known not to be.
    fn one_sign(&self, p: Vec3) -> bool {
        const AT_ONCE: usize = 8;
        let n = self.len();
        let (c, x, y, z) = (&self.constant[..n], &self.x[..n], &self.y[..n], &self.z[..n]);
        let (mut above, mut below) = (true, true);
        let mut from = 0;
        while from < n {
            let to = (from + AT_ONCE).min(n);
            for i in from..to {
                let g = c[i] - (p.x * x[i] + p.y * y[i] + p.z * z[i]);
                above &= g > 0.0;
                below &= g < 0.0;
            }
            if !above && !below {
                return false;
            }
            from = to;
        }
        true
    }

    /// Adds the polynomial's coefficients for a point to a list.
    fn put(&self, p: Vec3, out: &mut Vec<f64>) {
        out.extend(self.constant.iter().zip(&self.x).zip(&self.y).zip(&self.z).map(|(((c, x), y), z)| c - (p.x * x + p.y * y + p.z * z)));
    }
}

/// How far a point is from a patch compared with some reach, as far as can be told quickly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Reach {
    Within,
    Beyond,
    Unclear,
}

/// What's needed to tell quickly, for most points, that one of the stationary polynomials has one sign over a piece of a
/// surface: about a point `at` on the piece, its coefficients for `at + r` are `a[i] - r . v[i]`, and here are the least and
/// the most `a[i]`, the mean `v[i]`, and how far any `v[i]` is from that mean.
struct Lean {
    at: Vec3,
    mean: Vec3,
    spread: f64,
    least: f64,
    most: f64,
    /// The largest `c[i]` and `v[i]`, which is what rounding goes by.
    sizes: (f64, f64),
}

impl Lean {
    fn new(at: Vec3, cs: &[f64], vs: &[Vec3]) -> Lean {
        let mean = vs.iter().fold(Vec3::ZERO, |sum, v| sum + *v) / vs.len() as f64;
        let mut out = Lean { at, mean, spread: 0.0, least: f64::INFINITY, most: f64::NEG_INFINITY, sizes: (0.0, 0.0) };
        for (c, v) in cs.iter().zip(vs) {
            let a = c - at.dot(*v);
            out.spread = out.spread.max((*v - mean).norm());
            out.least = out.least.min(a);
            out.most = out.most.max(a);
            out.sizes = (out.sizes.0.max(c.abs()), out.sizes.1.max(v.norm()));
        }
        out
    }

    /// True only if all the coefficients for this point have one sign, by more than rounding could make up for: both here,
    /// and in what working them all out would give, on this piece or any piece of it.
    fn one_sign(&self, p: Vec3) -> bool {
        let r = p - self.at;
        let far = r.norm();
        let along = r.dot(self.mean);
        let room = far * self.spread + 1e-13 * (self.sizes.0 + (self.at.norm() + far) * self.sizes.1);
        self.least - along > room || along - self.most > room
    }
}

/// The boxes a closest-point search still has to look at, last in first out. Each one's two grids of coefficients are kept
/// one after the other in one list, so that a search takes no new memory for each box it cuts in two.
#[derive(Default)]
struct Waiting {
    boxes: Vec<(f64, f64, f64, f64, u32)>,
    coefficients: Vec<f64>,
}

/// Where a cell keeps its leaves.
#[derive(Default)]
struct Slot {
    leaves: RwLock<Option<Arc<Leaves>>>,
    /// How many times any cell's leaves had been made when these were last wanted.
    used: AtomicU64,
    bytes: AtomicUsize,
}

/// How many bytes the leaves of all cells may take together. A browser gives a page 4 GB at most and never takes any back.
const MOST_LEAVES: usize = if cfg!(target_pointer_width = "32") { 64 << 20 } else { 256 << 20 };

/// Which cells have leaves, all surfaces' together, and about how many bytes they take, with some of it gone since. They only
/// make a search quicker, and come out the same when they're made again. Kept as long as their surface was, those of a part
/// with a hundred free-form faces came to half a gigabyte, most of it never looked at again. So once there are too many,
/// those that haven't been wanted for longest go.
struct Kept {
    list: Mutex<Vec<Weak<Slot>>>,
    bytes: AtomicUsize,
    made: AtomicU64,
}

static KEPT: Kept = Kept { list: Mutex::new(Vec::new()), bytes: AtomicUsize::new(0), made: AtomicU64::new(0) };

impl Kept {
    /// Takes in a cell's new leaves.
    fn keep(&self, slot: &Arc<Slot>, bytes: usize) {
        slot.bytes.store(0, Ordering::Relaxed);
        self.list.lock().unwrap_or_else(PoisonError::into_inner).push(Arc::downgrade(slot));
        self.more(slot, bytes);
    }

    /// Counts what's been added to a cell's leaves. Whoever calls this can't be holding a lock on any.
    fn more(&self, slot: &Slot, bytes: usize) {
        slot.bytes.fetch_add(bytes, Ordering::Relaxed);
        if self.bytes.fetch_add(bytes, Ordering::Relaxed) + bytes > MOST_LEAVES {
            self.let_go(MOST_LEAVES);
        }
    }

    /// Lets go of as many as it takes to have some room again under `most`.
    fn let_go(&self, most: usize) {
        let mut list = self.list.lock().unwrap_or_else(PoisonError::into_inner);
        // Many are of surfaces that are gone by now, and one can be on the list twice.
        let mut there: Vec<Arc<Slot>> = list.iter().filter_map(Weak::upgrade).collect();
        there.sort_by_key(|s| Arc::as_ptr(s) as usize);
        there.dedup_by(|a, b| Arc::ptr_eq(a, b));
        // Other threads go on using them and adding to them, so each is asked just once when that last was and how big it is.
        // Asked again, they'd have no order to be in, and more could come off the sum than went into it.
        there.sort_by_cached_key(|s| s.used.load(Ordering::Relaxed));
        let bytes: Vec<usize> = there.iter().map(|s| s.bytes.load(Ordering::Relaxed)).collect();
        let mut sum: usize = bytes.iter().sum();
        let mut go = 0;
        while sum > most / 8 * 7 && go + 1 < there.len() {
            sum -= bytes[go];
            go += 1;
        }
        *list = there[go..].iter().map(Arc::downgrade).collect();
        self.bytes.store(sum, Ordering::Relaxed);
        // Only once the list is free again: another thread can be at one of these, waiting to put its own on the list.
        drop(list);
        for slot in &there[..go] {
            *slot.leaves.write().unwrap_or_else(PoisonError::into_inner) = None;
        }
    }
}

/// More rows or columns than any stationary polynomial has: at the highest degree, it's of three times that degree.
const MOST_LINES: usize = 3 * MAX_DEGREE + 1;

/// Halves a grid of `r` by `c` coefficients in `s`, or in `t` if `along_t`, as `Grid::halves` does. The first half takes
/// the grid's place and the second goes in `right`.
fn halve(grid: &mut [f64], right: &mut [f64], (r, c): (usize, usize), along_t: bool) {
    if along_t {
        for (left, right) in grid.chunks_mut(AT_ONCE * c).zip(right.chunks_mut(AT_ONCE * c)) {
            let (mut first, mut second) = ([[0.0; AT_ONCE]; MOST_LINES], [[0.0; AT_ONCE]; MOST_LINES]);
            let (first, second) = (&mut first[..c], &mut second[..c]);
            side_by_side(left, second);
            // Each round gives one more of the first half's coefficients, and leaves one more of the second half's in place.
            for level in 0..c {
                first[level] = second[0];
                for i in 0..c - 1 - level {
                    second[i] = halfway(second[i], second[i + 1]);
                }
            }
            for (lane, (left, right)) in left.chunks_exact_mut(c).zip(right.chunks_exact_mut(c)).enumerate() {
                for i in 0..c {
                    (left[i], right[i]) = (first[i][lane], second[i][lane]);
                }
            }
        }
        return;
    }
    right.copy_from_slice(grid);
    for level in 0..r {
        grid[level * c..(level + 1) * c].copy_from_slice(&right[..c]);
        for i in 0..r - 1 - level {
            let (a, b) = right[i * c..(i + 2) * c].split_at_mut(c);
            for (x, y) in a.iter_mut().zip(b) {
                *x = (*x + *y) / 2.0;
            }
        }
    }
}

/// The value at the center of a grid that's been halved in `t`, from the first half: its rows end in the middle.
fn middle_at_end(first_half: &[f64], (r, c): (usize, usize)) -> f64 {
    let mut middles = [0.0; MOST_LINES];
    for (row, out) in first_half.chunks_exact(c).zip(&mut middles) {
        *out = row[c - 1];
    }
    middle_of(&mut middles[..r])
}

/// A product of two gridded Bernstein polynomials, with `join` multiplying their coefficients.
fn product<A: Copy, B: Copy, C: Copy + Default + std::ops::AddAssign + std::ops::Mul<f64, Output = C>>(
    a: &[A],
    (ar, ac): (usize, usize),
    b: &[B],
    (br, bc): (usize, usize),
    join: impl Fn(A, B) -> C,
) -> (Vec<C>, (usize, usize)) {
    let (r, c) = (ar + br - 1, ac + bc - 1);
    let (across, along) = (product_weights(ar - 1, br - 1), product_weights(ac - 1, bc - 1));
    let mut out = vec![C::default(); r * c];
    for i in 0..ar {
        for j in 0..ac {
            for k in 0..br {
                for l in 0..bc {
                    let weight = across[i * br + k] * along[j * bc + l];
                    out[(i + k) * c + j + l] += join(a[i * ac + j], b[k * bc + l]) * weight;
                }
            }
        }
    }
    (out, (r, c))
}

/// The two stationary polynomials of a cell, as coefficients `c[i] - p . v[i]`.
struct Stationary {
    s: (usize, usize),
    cs: Vec<f64>,
    vs: Vec<Vec3>,
    t: (usize, usize),
    ct: Vec<f64>,
    vt: Vec<Vec3>,
}

type Basis = [f64; MAX_DEGREE + 1];

/// Bernstein basis values of one degree.
#[inline(always)]
fn bernstein_values(degree: usize, s: f64) -> Basis {
    let mut b = [0.0; MAX_DEGREE + 1];
    b[0] = 1.0;
    for n in 1..=degree {
        raise_bernstein(&mut b, n, s);
    }
    b
}

/// One degree's Bernstein basis values, made into the next degree's.
#[inline(always)]
fn raise_bernstein(b: &mut Basis, degree: usize, s: f64) {
    let r = 1.0 - s;
    let mut carried = 0.0;
    for x in &mut b[..degree] {
        let old = *x;
        *x = carried + old * r;
        carried = old * s;
    }
    b[degree] = carried;
}

/// The first derivatives of a degree's basis, from the values of the degree below.
#[inline(always)]
fn first_from(degree: usize, l: &Basis) -> Basis {
    let mut d = [0.0; MAX_DEGREE + 1];
    let n = degree as f64;
    d[0] = -n * l[0];
    for i in 1..degree {
        d[i] = n * (l[i - 1] - l[i]);
    }
    d[degree] = n * l[degree - 1];
    d
}

/// Calls one of the functions below for a degree. Those that nearly every surface has are told apart here, so that the compiler
/// knows how many steps each takes, which makes them far quicker. The steps are the same, and so are the numbers.
macro_rules! by_degree {
    ($of:ident($degree:expr, $s:expr)) => {
        match $degree {
            1 => $of(1, $s),
            2 => $of(2, $s),
            3 => $of(3, $s),
            degree => $of(degree, $s),
        }
    };
}

/// Bernstein basis values and their first derivatives.
fn bernstein_first(degree: usize, s: f64) -> (Basis, Basis) {
    by_degree!(first_of(degree, s))
}

#[inline(always)]
fn first_of(degree: usize, s: f64) -> (Basis, Basis) {
    let mut b = bernstein_values(degree - 1, s);
    let d = first_from(degree, &b);
    raise_bernstein(&mut b, degree, s);
    (b, d)
}

/// Bernstein basis values and their first two derivatives.
fn bernstein(degree: usize, s: f64) -> (Basis, Basis, Basis) {
    by_degree!(second_of(degree, s))
}

#[inline(always)]
fn second_of(degree: usize, s: f64) -> (Basis, Basis, Basis) {
    let mut d2 = [0.0; MAX_DEGREE + 1];
    if degree < 2 {
        let (b, d1) = first_of(degree, s);
        return (b, d1, d2);
    }
    let mut l = bernstein_values(degree - 2, s);
    let n = (degree * (degree - 1)) as f64;
    for i in 0..=degree {
        let a = if i >= 2 { l[i - 2] } else { 0.0 };
        let b = if i >= 1 && i - 1 <= degree - 2 { l[i - 1] } else { 0.0 };
        let c = if i <= degree - 2 { l[i] } else { 0.0 };
        d2[i] = n * (a - 2.0 * b + c);
    }
    raise_bernstein(&mut l, degree - 1, s);
    let d1 = first_from(degree, &l);
    raise_bernstein(&mut l, degree, s);
    (l, d1, d2)
}

/// A point of a surface with its derivatives, in the cell's own `s` and `t`.
#[derive(Clone, Copy)]
struct Local {
    p: Vec3,
    ds: Vec3,
    dt: Vec3,
    dss: Vec3,
    dst: Vec3,
    dtt: Vec3,
}

/// Where one coordinate of a chart position is: in which cell, and the basis there. See `Patch::chart_place`.
pub(crate) struct ChartPlace {
    cell: usize,
    width: f64,
    basis: (Basis, Basis),
}

/// How many times a cell is halved each way ahead of time. Most searches then open a leaf or two and find
/// everything already small enough to decide. A surface with a great many cells gets fewer, since each cell's
/// leaves take memory and those cells are small to begin with.
fn leaf_levels(cells: usize) -> u32 {
    match cells {
        0..=64 => 3,
        65..=512 => 2,
        _ => 1,
    }
}

/// A small piece of a cell: its range, two bounding boxes, and its stationary polynomials cut down to it.
struct Leaf {
    s: (f64, f64),
    t: (f64, f64),
    lo: Vec3,
    hi: Vec3,
    center: Vec3,
    /// The middle as `consider` works it out, which can differ from `center` in the last digit.
    middle: Vec3,
    /// How far the surface can move from the middle to anywhere on the piece.
    moves: f64,
    /// A box along the surface here, which fits a slanted piece far better than one along the axes: its
    /// axes, and the range of the control points along each, measured from the center.
    axes: [Vec3; 3],
    range: [(f64, f64); 3],
    lean: [Lean; 2],
    /// The polynomials' coefficients, along `s` and along `t`, once a search has had to look at them. Boxes and leans rule
    /// most leaves out before that, and these take five times the memory of all the rest.
    tables: OnceLock<[Table; 2]>,
}

/// How many leaves in a row, which lie together, have a box round them all.
const IN_A_GROUP: usize = 8;

/// A cell's leaves, with what makes a search among them quicker.
struct Leaves {
    all: Vec<Leaf>,
    /// The box round each `IN_A_GROUP` of them.
    groups: Vec<(Vec3, Vec3)>,
    /// The stationary polynomials over the whole cell, which the leaves' own are cut from.
    whole: [Table; 2],
}

impl std::ops::Deref for Leaves {
    type Target = [Leaf];
    fn deref(&self) -> &[Leaf] {
        &self.all
    }
}

impl Leaves {
    fn new(all: Vec<Leaf>, whole: [Table; 2]) -> Leaves {
        let groups = all.chunks(IN_A_GROUP).map(|g| g.iter().fold((g[0].lo, g[0].hi), |(lo, hi), l| (lo.min(l.lo), hi.max(l.hi)))).collect();
        Leaves { all, groups, whole }
    }

    fn bytes(&self) -> usize {
        size_of_val(&self.all[..]) + size_of_val(&self.groups[..]) + (self.whole[0].len() + self.whole[1].len()) * 32
    }

    /// The one whose center is nearest to a point, the first of them if several are.
    fn nearest(&self, p: Vec3) -> Option<&Leaf> {
        let first = self.all.first()?;
        let mut best = (first, first.center.dist2(p), first.center.dist(p));
        for (k, (lo, hi)) in self.groups.iter().enumerate() {
            // Each center is in its group's box, give or take rounding.
            if box_distance(p, *lo, *hi) > best.2 * (1.0 + 1e-9) + 1e-6 {
                continue;
            }
            for leaf in &self.all[k * IN_A_GROUP..((k + 1) * IN_A_GROUP).min(self.all.len())] {
                // No root is needed where the square is no less already.
                let square = leaf.center.dist2(p);
                if square < best.1 && square.sqrt() < best.2 {
                    best = (leaf, square, square.sqrt());
                }
            }
        }
        Some(best.0)
    }

    /// Those that could matter, in order, a group at a time: none of a group is nearer than the box round it.
    fn group(&self, k: usize, p: Vec3, best: f64) -> &[Leaf] {
        let (lo, hi) = self.groups[k];
        if box_distance(p, lo, hi) < best {
            &self.all[k * IN_A_GROUP..((k + 1) * IN_A_GROUP).min(self.all.len())]
        } else {
            &[]
        }
    }
}

/// A short piece of a patch's side: it's all within `room` of the straight line between two points.
struct Reachable {
    from: Vec3,
    along: Vec3,
    /// One over the square of its length, or nothing for a piece that's a point.
    over: f64,
    room: f64,
}

/// A side as such pieces, and which of them was in reach the last time, since the next search is mostly close by. That only
/// decides which is looked at first, so it doesn't matter who changes it.
struct SidePieces(Vec<Reachable>, AtomicUsize);

/// How many times each stretch of a side between knots is halved for those.
const SIDE_LEVELS: usize = 3;

impl Reachable {
    fn along(side: &Spline) -> Vec<Reachable> {
        let mut out = Vec::new();
        for (_, _, h) in side.bezier_spans() {
            let mut level = vec![Grid { r: 1, c: h.len(), a: h }];
            for _ in 0..SIDE_LEVELS {
                level = level.into_iter().flat_map(|g| <[_; 2]>::from(g.halves(true))).collect();
            }
            out.extend(level.iter().map(|g| {
                // The piece is in the hull of its control points, and so is no further from the line than they are.
                let (from, to) = (g.a[0].point(), g.a[g.c - 1].point());
                let along = to - from;
                let long = along.norm2();
                let mut piece = Reachable { from, along, over: if long > 0.0 { 1.0 / long } else { 0.0 }, room: 0.0 };
                piece.room = g.a.iter().fold(0.0f64, |m, q| m.max(piece.off(q.point()).sqrt()));
                piece
            }));
        }
        out
    }

    /// The square of how far a point is from its straight line.
    fn off(&self, p: Vec3) -> f64 {
        let r = p - self.from;
        (r - self.along * (r.dot(self.along) * self.over).clamp(0.0, 1.0)).norm2()
    }

    /// Whether all of it is further from a point than `reach`.
    fn is_beyond(&self, p: Vec3, reach: f64) -> bool {
        let clear = reach + self.room;
        self.off(p) > clear * clear
    }
}

/// A small piece of a surface as a box along it, and as a ball: all of it is in both.
pub(crate) struct Slab {
    center: Vec3,
    axes: [Vec3; 3],
    range: [(f64, f64); 3],
    pub(crate) middle: Vec3,
    pub(crate) moves: f64,
}

impl Slab {
    pub(crate) fn could_be_within(&self, p: Vec3, reach: f64) -> bool {
        let r = p - self.center;
        let mut sum = 0.0;
        for (axis, (lo, hi)) in self.axes.iter().zip(self.range) {
            let along = r.dot(*axis);
            let past = (lo - along).max(along - hi).max(0.0);
            sum += past * past;
        }
        !(sum > reach * reach)
    }
}

/// A leaf while it's still being cut down to size, with its coefficients as they were worked out.
struct Growing {
    s: (f64, f64),
    t: (f64, f64),
    cs: Grid,
    vs: Grid<Vec3>,
    ct: Grid,
    vt: Grid<Vec3>,
    net: Grid<Hom>,
}

impl Growing {
    /// Each way in turn: across whichever side is still longer in its own parameters.
    fn halves(self) -> [Growing; 2] {
        let g = self;
        let along_t = g.t.1 - g.t.0 > g.s.1 - g.s.0;
        let ((n0, n1), (cs0, cs1), (vs0, vs1), (ct0, ct1), (vt0, vt1)) =
            (g.net.halves(along_t), g.cs.halves(along_t), g.vs.halves(along_t), g.ct.halves(along_t), g.vt.halves(along_t));
        let (ms, mt) = ((g.s.0 + g.s.1) / 2.0, (g.t.0 + g.t.1) / 2.0);
        let ((s0, t0), (s1, t1)) = if along_t { ((g.s, (g.t.0, mt)), (g.s, (mt, g.t.1))) } else { (((g.s.0, ms), g.t), ((ms, g.s.1), g.t)) };
        [Growing { s: s0, t: t0, cs: cs0, vs: vs0, ct: ct0, vt: vt0, net: n0 }, Growing { s: s1, t: t1, cs: cs1, vs: vs1, ct: ct1, vt: vt1, net: n1 }]
    }
}

struct BezierCell {
    u: (f64, f64),
    v: (f64, f64),
    m: usize,
    n: usize,
    h: Vec<Hom>,
    lo: Vec3,
    hi: Vec3,
    /// No speed along `s`, or `t`, exceeds these.
    speed: (f64, f64),
    center: Vec3,
    levels: u32,
    leaves: Arc<Slot>,
    lean: OnceLock<[Lean; 2]>,
    /// Its corners, the middles of its sides and its own middle, across `t` first: where every search near it looks first.
    nine: OnceLock<Box<[Vec3; 9]>>,
}

/// Where along a cell those are.
const NINE: [f64; 3] = [0.0, 0.5, 1.0];

impl BezierCell {
    fn new(u: (f64, f64), v: (f64, f64), m: usize, n: usize, h: Vec<Hom>) -> BezierCell {
        let (mut lo, mut hi) = (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY));
        for q in &h {
            let p = q.point();
            lo = lo.min(p);
            hi = hi.max(p);
        }
        let mut out = BezierCell { u, v, m, n, h, lo, hi, speed: (0.0, 0.0), center: Vec3::ZERO, levels: 3, leaves: Arc::default(), lean: OnceLock::new(), nine: OnceLock::new() };
        out.center = out.point(0.5, 0.5);
        let (ns, nt, _, _) = out.tangent_numerators();
        let least = out.h.iter().fold(f64::INFINITY, |m, q| m.min(q.w));
        let bound = |list: &[Vec3]| list.iter().fold(0.0f64, |m, v| m.max(v.norm())) / (least * least);
        out.speed = (bound(&ns), bound(&nt));
        out
    }

    fn polynomial(&self) -> bool {
        self.h.iter().all(|q| q.w == self.h[0].w)
    }

    /// `A_s w - A w_s` and the same in `t`, with their shapes, divided through by the weight if it's constant.
    fn tangent_numerators(&self) -> (Vec<Vec3>, Vec<Vec3>, (usize, usize), (usize, usize)) {
        let (m, n) = (self.m, self.n);
        let width = n + 1;
        let a: Vec<Vec3> = self.h.iter().map(|q| q.a).collect();
        let w: Vec<f64> = self.h.iter().map(|q| q.w).collect();
        let along_s = |x: &dyn Fn(usize) -> Vec3| -> Vec<Vec3> {
            let mut out = Vec::with_capacity(m * width);
            for i in 0..m {
                for j in 0..width {
                    out.push((x((i + 1) * width + j) - x(i * width + j)) * m as f64);
                }
            }
            out
        };
        let along_t = |x: &dyn Fn(usize) -> Vec3| -> Vec<Vec3> {
            let mut out = Vec::with_capacity((m + 1) * n);
            for i in 0..=m {
                for j in 0..n {
                    out.push((x(i * width + j + 1) - x(i * width + j)) * n as f64);
                }
            }
            out
        };
        let (as_, at) = (along_s(&|k| a[k]), along_t(&|k| a[k]));
        if self.polynomial() {
            let scale = 1.0 / w[0];
            let down = |list: Vec<Vec3>| list.into_iter().map(|v| v * scale).collect::<Vec<_>>();
            return (down(as_), down(at), (m, width), (m + 1, n));
        }
        let (ws, wt): (Vec<f64>, Vec<f64>) = {
            let ws = along_s(&|k| v3(w[k], 0.0, 0.0)).iter().map(|v| v.x).collect();
            let wt = along_t(&|k| v3(w[k], 0.0, 0.0)).iter().map(|v| v.x).collect();
            (ws, wt)
        };
        let shape = (m + 1, width);
        let minus = |x: (Vec<Vec3>, (usize, usize)), y: (Vec<Vec3>, (usize, usize))| {
            let list: Vec<Vec3> = x.0.iter().zip(&y.0).map(|(a, b)| *a - *b).collect();
            (list, x.1)
        };
        let scaled = |v: Vec3, s: f64| v * s;
        let (ns, ss) = minus(product(&as_, (m, width), &w, shape, scaled), product(&a, shape, &ws, (m, width), scaled));
        let (nt, st) = minus(product(&at, (m + 1, n), &w, shape, scaled), product(&a, shape, &wt, (m + 1, n), scaled));
        (ns, nt, ss, st)
    }

    fn stationary(&self) -> Stationary {
        let (ns, nt, ss, st) = self.tangent_numerators();
        let shape = (self.m + 1, self.n + 1);
        let polynomial = self.polynomial();
        // On a constant weight, the factor it would contribute has been divided out.
        let a: Vec<Vec3> = self.h.iter().map(|q| if polynomial { q.a / q.w } else { q.a }).collect();
        let w: Vec<f64> = self.h.iter().map(|q| if polynomial { 1.0 } else { q.w }).collect();
        let (cs, s) = product(&a, shape, &ns, ss, |x, y| x.dot(y));
        let (vs, _) = product(&w, shape, &ns, ss, |x, y| y * x);
        let (ct, t) = product(&a, shape, &nt, st, |x, y| x.dot(y));
        let (vt, _) = product(&w, shape, &nt, st, |x, y| y * x);
        Stationary { s, cs, vs, t, ct, vt }
    }

    /// True only if one of the stationary polynomials clearly has one sign over the whole cell for this point, so that
    /// none of its leaves has anything to search. This doesn't need the leaves, which take far longer to make.
    fn clearly_no_root(&self, p: Vec3) -> bool {
        let lean = self.lean.get_or_init(|| {
            let poly = self.stationary();
            [Lean::new(self.center, &poly.cs, &poly.vs), Lean::new(self.center, &poly.ct, &poly.vt)]
        });
        lean.iter().any(|l| l.one_sign(p))
    }

    /// Its leaves, made the first time they're wanted, and again if they were let go of since.
    fn leaves(&self) -> Arc<Leaves> {
        self.leaves.used.store(KEPT.made.load(Ordering::Relaxed), Ordering::Relaxed);
        if let Some(there) = &*self.leaves.leaves.read().unwrap_or_else(PoisonError::into_inner) {
            return there.clone();
        }
        let made = Arc::new(self.make_leaves());
        *self.leaves.leaves.write().unwrap_or_else(PoisonError::into_inner) = Some(made.clone());
        self.leaves.used.store(KEPT.made.fetch_add(1, Ordering::Relaxed) + 1, Ordering::Relaxed);
        KEPT.keep(&self.leaves, made.bytes());
        made
    }

    fn nine(&self) -> &[Vec3; 9] {
        self.nine.get_or_init(|| Box::new(std::array::from_fn(|k| self.point(NINE[k / 3], NINE[k % 3]))))
    }

    fn make_leaves(&self) -> Leaves {
        let whole = self.whole();
        let tables = [Table::new(&whole.cs, &whole.vs), Table::new(&whole.ct, &whole.vt)];
        let mut level = vec![whole];
        for _ in 0..2 * self.levels {
            level = level.into_iter().flat_map(Growing::halves).collect();
        }
        Leaves::new(level.into_iter().map(|g| self.leaf(g)).collect(), tables)
    }

    /// The whole cell, to be cut down to leaves.
    fn whole(&self) -> Growing {
        let poly = self.stationary();
        let grid = |(r, c): (usize, usize), a: &[f64]| Grid { r, c, a: a.to_vec() };
        let grid3 = |(r, c): (usize, usize), a: &[Vec3]| Grid { r, c, a: a.to_vec() };
        Growing {
            s: (0.0, 1.0),
            t: (0.0, 1.0),
            cs: grid(poly.s, &poly.cs),
            vs: grid3(poly.s, &poly.vs),
            ct: grid(poly.t, &poly.ct),
            vt: grid3(poly.t, &poly.vt),
            net: Grid { r: self.m + 1, c: self.n + 1, a: self.h.clone() },
        }
    }

    /// A leaf's coefficients, cut down from the cell's just as they were for its boxes, so that they're the same numbers.
    fn tables<'a>(&self, whole: &[Table; 2], leaf: &'a Leaf) -> &'a [Table; 2] {
        leaf.tables.get_or_init(|| {
            // Which half it is each time, as `Growing::halves` goes about it.
            let mut ways = Vec::with_capacity(2 * self.levels as usize);
            let (mut s, mut t) = ((0.0, 1.0), (0.0, 1.0));
            for _ in 0..2 * self.levels {
                let along_t = t.1 - t.0 > s.1 - s.0;
                let (now, there) = if along_t { (&mut t, leaf.t.0) } else { (&mut s, leaf.s.0) };
                let mid = (now.0 + now.1) / 2.0;
                let second = there >= mid;
                *now = if second { (mid, now.1) } else { (now.0, mid) };
                ways.push((along_t, second));
            }
            let made = [whole[0].cut(&ways), whole[1].cut(&ways)];
            // Each coefficient is four numbers.
            KEPT.more(&self.leaves, (made[0].len() + made[1].len()) * 32);
            made
        })
    }

    /// A leaf cut down to size, with its boxes.
    fn leaf(&self, g: Growing) -> Leaf {
        let (mut lo, mut hi) = (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY));
        for q in &g.net.a {
            let x = q.point();
            lo = lo.min(x);
            hi = hi.max(x);
        }
        let q = self.local((g.s.0 + g.s.1) / 2.0, (g.t.0 + g.t.1) / 2.0);
        let (x, z) = (q.ds.normalized(), q.ds.cross(q.dt).normalized());
        let axes = [x, z.cross(x), z];
        let mut range = [(f64::INFINITY, f64::NEG_INFINITY); 3];
        for c in &g.net.a {
            let r = c.point() - q.p;
            for (axis, span) in axes.iter().zip(range.iter_mut()) {
                let along = r.dot(*axis);
                *span = (span.0.min(along), span.1.max(along));
            }
        }
        let lean = [Lean::new(q.p, &g.cs.a, &g.vs.a), Lean::new(q.p, &g.ct.a, &g.vt.a)];
        let middle = self.point((g.s.0 + g.s.1) / 2.0, (g.t.0 + g.t.1) / 2.0);
        let moves = self.speed.0 * (g.s.1 - g.s.0) / 2.0 + self.speed.1 * (g.t.1 - g.t.0) / 2.0;
        Leaf { s: g.s, t: g.t, lo, hi, center: q.p, middle, moves, axes, range, lean, tables: OnceLock::new() }
    }

    fn local(&self, s: f64, t: f64) -> Local {
        self.local_by(&bernstein(self.m, s), &bernstein(self.n, t))
    }

    /// The same, from the values and both derivatives of the basis along `s` and along `t`.
    fn local_by(&self, (bs, ds, dds): &(Basis, Basis, Basis), (bt, dt, ddt): &(Basis, Basis, Basis)) -> Local {
        let (mut a, mut as_, mut at, mut ass, mut ast, mut att) = (Hom::ZERO, Hom::ZERO, Hom::ZERO, Hom::ZERO, Hom::ZERO, Hom::ZERO);
        let add = |sum: &mut Hom, q: Hom, f: f64| {
            sum.a += q.a * f;
            sum.w += q.w * f;
        };
        let width = self.n + 1;
        for (i, row) in self.h.chunks_exact(width).enumerate() {
            let (bs, ds, dds) = (bs[i], ds[i], dds[i]);
            for (((&q, bt), dt), ddt) in row.iter().zip(bt).zip(dt).zip(ddt) {
                add(&mut a, q, bs * bt);
                add(&mut as_, q, ds * bt);
                add(&mut at, q, bs * dt);
                add(&mut ass, q, dds * bt);
                add(&mut ast, q, ds * dt);
                add(&mut att, q, bs * ddt);
            }
        }
        let w = a.w;
        let p = a.a / w;
        let d_s = (as_.a - p * as_.w) / w;
        let d_t = (at.a - p * at.w) / w;
        let dss = (ass.a - d_s * (2.0 * as_.w) - p * ass.w) / w;
        let dtt = (att.a - d_t * (2.0 * at.w) - p * att.w) / w;
        let dst = (ast.a - d_s * at.w - d_t * as_.w - p * ast.w) / w;
        Local { p, ds: d_s, dt: d_t, dss, dst, dtt }
    }

    /// The point and its first derivatives alone.
    fn first(&self, s: f64, t: f64) -> (Vec3, Vec3, Vec3) {
        self.first_by(&bernstein_first(self.m, s), &bernstein_first(self.n, t))
    }

    /// The same, from the values and slopes of the basis along `s` and along `t`.
    fn first_by(&self, (bs, ds): &(Basis, Basis), (bt, dt): &(Basis, Basis)) -> (Vec3, Vec3, Vec3) {
        let (mut a, mut a_s, mut a_t) = (Hom::ZERO, Hom::ZERO, Hom::ZERO);
        let width = self.n + 1;
        for ((row, bs), ds) in self.h.chunks_exact(width).zip(bs).zip(ds) {
            for ((q, bt), dt) in row.iter().zip(bt).zip(dt) {
                let (f, fs, ft) = (bs * bt, ds * bt, bs * dt);
                a.a += q.a * f;
                a.w += q.w * f;
                a_s.a += q.a * fs;
                a_s.w += q.w * fs;
                a_t.a += q.a * ft;
                a_t.w += q.w * ft;
            }
        }
        let p = a.a / a.w;
        (p, (a_s.a - p * a_s.w) / a.w, (a_t.a - p * a_t.w) / a.w)
    }

    fn point(&self, s: f64, t: f64) -> Vec3 {
        let (bs, bt) = (bernstein_values(self.m, s), bernstein_values(self.n, t));
        let (mut a, mut w) = (Vec3::ZERO, 0.0);
        let width = self.n + 1;
        for (row, bs) in self.h.chunks_exact(width).zip(&bs) {
            for (q, bt) in row.iter().zip(&bt) {
                let f = bs * bt;
                a += q.a * f;
                w += q.w * f;
            }
        }
        a / w
    }

    /// A stationary point of the distance, by Newton's method, in the cell's own parameters.
    /// Where two planes through `p`, with normals `e1` and `e2`, meet on this cell, by Newton's method from a start.
    fn crossing(&self, p: Vec3, e1: Vec3, e2: Vec3, mut s: f64, mut t: f64) -> Option<(f64, f64)> {
        for _ in 0..24 {
            let (q, ds, dt) = self.first(s, t);
            let r = q - p;
            let (f1, f2) = (r.dot(e1), r.dot(e2));
            let (a, b, c, d) = (ds.dot(e1), dt.dot(e1), ds.dot(e2), dt.dot(e2));
            let det = a * d - b * c;
            if det == 0.0 || !det.is_finite() {
                return None;
            }
            let (x, y) = ((d * f1 - b * f2) / det, (a * f2 - c * f1) / det);
            s -= x;
            t -= y;
            if !(-0.5..=1.5).contains(&s) || !(-0.5..=1.5).contains(&t) {
                return None;
            }
            if x.abs() + y.abs() < 1e-14 {
                return Some((s, t));
            }
        }
        None
    }

    /// Whether the distance to `p` is at a minimum here, rather than a saddle or a maximum.
    fn is_minimum(&self, s: f64, t: f64, p: Vec3) -> bool {
        let q = self.local(s, t);
        let r = q.p - p;
        let (a, b, d) = (q.ds.dot(q.ds) + r.dot(q.dss), q.ds.dot(q.dt) + r.dot(q.dst), q.dt.dot(q.dt) + r.dot(q.dtt));
        a > 0.0 && d > 0.0 && a * d - b * b > 0.0
    }

    fn newton(&self, mut s: f64, mut t: f64, p: Vec3) -> Option<(f64, f64)> {
        for _ in 0..16 {
            let q = self.local(s, t);
            let r = q.p - p;
            let (g1, g2) = (r.dot(q.ds), r.dot(q.dt));
            let (a, b, d) = (q.ds.dot(q.ds) + r.dot(q.dss), q.ds.dot(q.dt) + r.dot(q.dst), q.dt.dot(q.dt) + r.dot(q.dtt));
            let det = a * d - b * b;
            if det == 0.0 || !det.is_finite() {
                return None;
            }
            let (dx, dy) = ((d * g1 - b * g2) / det, (a * g2 - b * g1) / det);
            s -= dx;
            t -= dy;
            if !(-0.05..=1.05).contains(&s) || !(-0.05..=1.05).contains(&t) {
                return None;
            }
            if dx.abs() + dy.abs() < 1e-14 {
                return ((-1e-9..=1.0 + 1e-9).contains(&s) && (-1e-9..=1.0 + 1e-9).contains(&t))
                    .then_some((s.clamp(0.0, 1.0), t.clamp(0.0, 1.0)));
            }
        }
        None
    }
}

impl Leaf {
    /// Whether this piece of surface could be nearer to a point than `best`, going by its two boxes.
    fn could_be_within(&self, p: Vec3, best: f64) -> bool {
        if !(box_distance(p, self.lo, self.hi) < best) {
            return false;
        }
        let r = p - self.center;
        let mut sum = 0.0;
        for (axis, (lo, hi)) in self.axes.iter().zip(&self.range) {
            let along = r.dot(*axis);
            let gap = (lo - along).max(along - hi).max(0.0);
            sum += gap * gap;
        }
        !(sum.sqrt() >= best)
    }
}

/// The nearest point of a patch to some point.
#[derive(Clone, Copy, Debug)]
pub struct PatchFoot {
    pub u: f64,
    pub v: f64,
    pub at: Vec3,
    /// The unit normal there, along `S_u x S_v`.
    pub normal: Vec3,
    /// How far it is. Far from the surface, in the rare case a search ran out of budget, this is a smaller
    /// value it could prove instead.
    pub distance: f64,
    /// Whether it's on the boundary with the point off to one side, rather than straight off the surface.
    pub boundary: bool,
}

thread_local! {
    /// The last answer, since one point usually gets its distance and then its normal.
    static LAST: ThreadCell<Option<(u64, [u64; 3], PatchFoot)>> = const { ThreadCell::new(None) };
    /// The last answer for each of a patch's sides.
    static BESIDE: [ThreadCell<Option<OnSide>>; 4] = const { [const { ThreadCell::new(None) }; 4] };
    /// What searches have found. Building asks about the same points many times over: a step toward two surfaces asks each
    /// for a distance and then for a normal, and a check of what was built asks about the points it was built from. They
    /// take about 2 MB at most.
    static FEET: RefCell<Recent<3, PatchFoot>> = const { RefCell::new(Recent::new()) };
}

/// A patch and a point, and the parameter and distance of the nearest point on one of the patch's sides.
type OnSide = ((u64, [u64; 3]), (f64, f64));

/// What searches have found, for all threads and for longer than `FEET` has room for: a change to a large part asks about
/// more points than that, and about most of them again in the next step. They take 60 MB at
/// most, and half of that in a browser.
static FOUND: crate::kept::Kept<(u64, [u64; 3]), PatchFoot> = crate::kept::Kept::new(crate::kept::ROOM * 16 * 7_168);

static NEXT_ID: AtomicU64 = AtomicU64::new(1);

/// A rational B-spline surface with clamped ends. `points` and `weights` run over `u` first: index
/// `i * count_v + j`. Normal is along `S_u x S_v`.
pub struct Patch {
    id: u64,
    degree: (usize, usize),
    knots: (Vec<f64>, Vec<f64>),
    count: (usize, usize),
    points: Vec<Vec3>,
    weights: Vec<f64>,
    cells: Vec<BezierCell>,
    breaks: (Vec<f64>, Vec<f64>),
    /// The boundary, as `v = v0`, `u = u1`, `v = v1` and `u = u0`, with their bounding boxes. A side that has shrunk to
    /// a point is a pole, and has no curve.
    sides: Vec<Option<(Spline, Vec3, Vec3)>>,
    /// The sides as short, nearly straight pieces, once something has wanted to know if one is out of reach.
    side_pieces: [OnceLock<SidePieces>; 4],
    /// The poles, as points.
    poles: Vec<Vec3>,
    /// Chart units per unit of `u` and `v`. Large enough that 3D distance never exceeds chart distance.
    scale: (f64, f64),
    lo: Vec3,
    hi: Vec3,
    min_radius: f64,
    /// How far the surface is moved along its normal from the one the control points define. Everything about
    /// closest points still happens on those, which is why an offset costs no precision: see `moved_by`.
    offset: f64,
    /// `poles`, moved with the surface. It's `poles` itself when there's no offset.
    moved_poles: Vec<Vec3>,
    /// The normal at each of `poles`, when something needs it exactly, as a moved surface does: a moved pole has to land
    /// on one point, and the normal from a little way in is only nearly that.
    pole_normals: Vec<(Vec3, Vec3)>,
    /// What `boolean::again` calls it, once that has met it.
    pub(crate) number: std::sync::OnceLock<u64>,
}

impl std::fmt::Debug for Patch {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Patch(degree {:?}, {:?} control points, offset {})", self.degree, self.count, self.offset)
    }
}

impl PartialEq for Patch {
    fn eq(&self, o: &Patch) -> bool {
        self.id == o.id
            || (self.degree == o.degree && self.knots == o.knots && self.points == o.points && self.weights == o.weights && self.offset == o.offset)
    }
}

/// Raises every interior knot to full multiplicity, so that each knot interval is one Bezier piece.
/// `lines` holds control points in lines along this direction. Returns the distinct knots.
fn extract(degree: usize, knots: &[f64], lines: &mut [Vec<Hom>]) -> Vec<f64> {
    let (first, last) = (knots[0], knots[knots.len() - 1]);
    let mut working = knots.to_vec();
    let mut distinct = vec![first];
    let mut interior: Vec<f64> = knots.iter().copied().filter(|k| *k > first && *k < last).collect();
    interior.dedup();
    for x in interior {
        distinct.push(x);
        raise_knot(degree, &mut working, x, lines);
    }
    distinct.push(last);
    distinct
}

/// Raises a knot to full multiplicity in every line, which makes the surface pass through a control line there.
fn raise_knot(degree: usize, knots: &mut Vec<f64>, x: f64, lines: &mut [Vec<Hom>]) {
    let mut multiplicity = knots.iter().filter(|k| **k == x).count();
    while multiplicity < degree {
        let k = knots.iter().rposition(|u| *u <= x).unwrap();
        // Only the few points whose span the knot falls in change, and the rest move along by one. In place, from the last
        // one down, as copying whole lines for each knot takes a time that grows with the square of their length.
        let (from, to) = (k + 1 - degree, k - multiplicity);
        let alphas: Vec<f64> = (from..=to).map(|i| (x - knots[i]) / (knots[i + degree] - knots[i])).collect();
        for line in lines.iter_mut() {
            let mut after = line[to];
            line.insert(to, after);
            for i in (from..=to).rev() {
                let before = line[i - 1];
                line[i] = before.lerp(after, alphas[i - from]);
                after = before;
            }
        }
        knots.insert(k + 1, x);
        multiplicity += 1;
    }
}

/// Knots and which control points make up the part of the lines between two parameters.
pub(crate) fn cut_lines(degree: usize, knots: &[f64], (a, b): (f64, f64), lines: &mut [Vec<Hom>]) -> (Vec<f64>, (usize, usize)) {
    let mut working = knots.to_vec();
    let (first, last) = (knots[0], knots[knots.len() - 1]);
    if a > first {
        raise_knot(degree, &mut working, a, lines);
    }
    if b < last {
        raise_knot(degree, &mut working, b, lines);
    }
    let start = if a > first { working.iter().position(|k| *k == a).unwrap() - 1 } else { 0 };
    let end = if b < last { working.iter().position(|k| *k == b).unwrap() - 1 } else { lines[0].len() - 1 };
    let mut out = vec![a; degree + 1];
    out.extend(working.iter().copied().filter(|k| *k > a && *k < b));
    out.extend(vec![b; degree + 1]);
    (out, (start, end))
}

impl Patch {
    /// About how many bytes it takes in memory, with what's been worked out so far. The leaves are most of it.
    pub(crate) fn memory(&self) -> usize {
        let cell = |c: &BezierCell| size_of::<BezierCell>() + c.h.len() * size_of::<Hom>();
        let sides: usize = self.sides.iter().flatten().map(|(s, ..)| s.memory()).sum();
        size_of::<Patch>() + self.points.len() * 32 + self.cells.iter().map(cell).sum::<usize>() + sides
    }

    /// The part of `every_bit` that the rest follows from: what `new` was given, and what `moved_by` changed.
    pub(crate) fn what_makes_it(&self, out: &mut Vec<u64>) {
        let put = |out: &mut Vec<u64>, p: &Vec3| out.extend([p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]);
        out.extend([self.degree.0, self.degree.1, self.count.0, self.count.1, self.knots.0.len(), self.moved_poles.len(), self.pole_normals.len()].map(|n| n as u64));
        out.extend([&self.knots.0, &self.knots.1, &self.weights].into_iter().flatten().map(|x| x.to_bits()));
        self.points.iter().chain(&self.moved_poles).chain(self.pole_normals.iter().flat_map(|(p, n)| [p, n])).chain([&self.lo, &self.hi]).for_each(|p| put(out, p));
        out.extend([self.scale.0, self.scale.1, self.min_radius, self.offset].map(|x| x.to_bits()));
    }

    /// Its number, which no other patch has.
    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    /// All of it as bits, with what was worked out from the control points, but not its id, which is a new one each time, nor
    /// the leaves of its cells, which are worked out when first wanted. For `saved`'s comparisons.
    pub(crate) fn every_bit(&self, out: &mut Vec<u64>) {
        let Patch { id: _, number: _, degree, knots, count, points, weights, cells, breaks, sides, side_pieces: _, poles, scale, lo, hi, min_radius, offset, moved_poles, pole_normals } = self;
        let put = |out: &mut Vec<u64>, p: &Vec3| out.extend([p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]);
        out.extend([degree.0, degree.1, count.0, count.1, knots.0.len(), knots.1.len(), points.len(), cells.len(), breaks.0.len(), breaks.1.len(), poles.len()].map(|n| n as u64));
        out.extend([&knots.0, &knots.1, weights, &breaks.0, &breaks.1].into_iter().flatten().map(|x| x.to_bits()));
        points.iter().chain(poles).chain(moved_poles).chain([lo, hi]).for_each(|p| put(out, p));
        pole_normals.iter().for_each(|(p, n)| {
            put(out, p);
            put(out, n);
        });
        out.extend([scale.0, scale.1, *min_radius, *offset].map(|x| x.to_bits()));
        for BezierCell { u, v, m, n, h, lo, hi, speed, center, levels, leaves: _, lean: _, nine: _ } in cells {
            out.extend([*m as u64, *n as u64, *levels as u64]);
            out.extend([u.0, u.1, v.0, v.1, speed.0, speed.1].map(|x| x.to_bits()));
            for q in h {
                put(out, &q.a);
                out.push(q.w.to_bits());
            }
            [lo, hi, center].into_iter().for_each(|p| put(out, p));
        }
        for side in sides {
            out.push(side.is_some() as u64);
            if let Some((s, lo, hi)) = side {
                s.every_bit(out);
                put(out, lo);
                put(out, hi);
            }
        }
    }

    pub fn new(degree: (usize, usize), knots: (Vec<f64>, Vec<f64>), count: (usize, usize), points: Vec<Vec3>, weights: Vec<f64>) -> Result<Patch> {
        let bad = |why: String| Err(Error::InvalidInput(format!("free-form surface: {why}")));
        let (p, q) = degree;
        let (nu, nv) = count;
        if !(1..=MAX_DEGREE).contains(&p) || !(1..=MAX_DEGREE).contains(&q) {
            return bad(format!("degree {p} by {q} isn't within 1 to {MAX_DEGREE}"));
        }
        if points.len() != nu * nv || weights.len() != nu * nv {
            return bad(format!("{nu} by {nv} control points need {} points and weights", nu * nv));
        }
        if !points.iter().all(|c| c.is_finite() && c.x.abs().max(c.y.abs()).max(c.z.abs()) <= MAX_COORD) {
            return bad(format!("a control point is beyond the {MAX_COORD} mm this kernel works within"));
        }
        // The boundary curves check the knots and weights, and they're needed anyway.
        let row = |j: usize| -> (Vec<Vec3>, Vec<f64>) { ((0..nu).map(|i| points[i * nv + j]).collect(), (0..nu).map(|i| weights[i * nv + j]).collect()) };
        let column = |i: usize| -> (Vec<Vec3>, Vec<f64>) { (points[i * nv..(i + 1) * nv].to_vec(), weights[i * nv..(i + 1) * nv].to_vec()) };
        let along_u = |(c, w): (Vec<Vec3>, Vec<f64>)| Spline::new(p, knots.0.clone(), c, w);
        let along_v = |(c, w): (Vec<Vec3>, Vec<f64>)| Spline::new(q, knots.1.clone(), c, w);
        // A side that has shrunk to a point is a pole, and has no curve to search.
        let raw = [(row(0), true), (column(nu - 1), false), (row(nv - 1), true), (column(0), false)];
        let size = points.iter().fold(0.0f64, |m, c| m.max(c.dist(points[0])));
        let mut sides = Vec::with_capacity(4);
        let mut poles = Vec::new();
        for ((c, w), is_u) in raw {
            if c.iter().all(|q| q.dist(c[0]) <= 1e-9 * size.max(1.0)) {
                poles.push(c[0]);
                sides.push(None);
                continue;
            }
            let s = if is_u { along_u((c, w)) } else { along_v((c, w)) };
            let s = match s {
                Ok(s) => s,
                Err(e) => return bad(e.to_string()),
            };
            let pts = s.points();
            let (mut lo, mut hi) = (pts[0], pts[0]);
            for q in pts {
                lo = lo.min(*q);
                hi = hi.max(*q);
            }
            sides.push(Some((s, lo, hi)));
        }

        // Bezier pieces: along u, then along v.
        let mut along: Vec<Vec<Hom>> = (0..nv).map(|j| (0..nu).map(|i| Hom::of(points[i * nv + j], weights[i * nv + j])).collect()).collect();
        let breaks_u = extract(p, &knots.0, &mut along);
        let full_u = along[0].len();
        let mut across: Vec<Vec<Hom>> = (0..full_u).map(|i| along.iter().map(|l| l[i]).collect()).collect();
        let breaks_v = extract(q, &knots.1, &mut across);
        let mut cells = Vec::with_capacity((breaks_u.len() - 1) * (breaks_v.len() - 1));
        for a in 0..breaks_u.len() - 1 {
            for b in 0..breaks_v.len() - 1 {
                let mut h = Vec::with_capacity((p + 1) * (q + 1));
                for i in 0..=p {
                    h.extend_from_slice(&across[a * p + i][b * q..=b * q + q]);
                }
                cells.push(BezierCell::new((breaks_u[a], breaks_u[a + 1]), (breaks_v[b], breaks_v[b + 1]), p, q, h));
            }
        }

        let levels = leaf_levels(cells.len());
        for c in &mut cells {
            c.levels = levels;
        }
        let (mut lo, mut hi) = (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY));
        let (mut speed_u, mut speed_v) = (0.0f64, 0.0f64);
        for c in &cells {
            lo = lo.min(c.lo);
            hi = hi.max(c.hi);
            speed_u = speed_u.max(c.speed.0 / (c.u.1 - c.u.0));
            speed_v = speed_v.max(c.speed.1 / (c.v.1 - c.v.0));
        }
        let scale = (std::f64::consts::SQRT_2 * speed_u, std::f64::consts::SQRT_2 * speed_v);

        // No normal anywhere means a pole or a fold, and the sign and the chart both need one. Sampled, along
        // with the tightest curve, which sets how fine a trace over this surface has to be.
        let mut min_radius = f64::INFINITY;
        // At most this many samples a side per cell. A surface with many small cells gets fewer per cell, down to a limit,
        // as they're that much closer together already: a helix would otherwise spend most of its time here.
        const MOST: usize = 12;
        let samples = ((12.0 * 12.0 * 8.0 / cells.len() as f64).sqrt() as usize).clamp(4, MOST);
        let near_pole = |q: Vec3| poles.iter().any(|p: &Vec3| p.dist(q) <= 1e-6 * size.max(1.0));
        // What a look at a cell finds at a given spacing: the tightest bend, or why it can't be used.
        // The basis at each of them is the same for every cell.
        let places = |n: usize| -> [Vec<(Basis, Basis, Basis)>; 2] { [p, q].map(|degree| (0..=n).map(|a| bernstein(degree, a as f64 / n as f64)).collect()) };
        let usual = places(samples);
        let scan = |c: &BezierCell, [along_s, along_t]: &[Vec<(Basis, Basis, Basis)>; 2]| -> std::result::Result<f64, String> {
            let n = along_s.len() - 1;
            let mut tightest = f64::INFINITY;
            // A fold is narrow and the normal doesn't have to come near zero at any sample, but it does turn over
            // between two close ones, which no smooth surface does at this spacing.
            let mut last_row = [Vec3::ZERO; MOST + 1];
            for a in 0..=n {
                for b in 0..=n {
                    let q = c.local_by(&along_s[a], &along_t[b]);
                    let unit_n = q.ds.cross(q.dt);
                    let (e, f, g) = (q.ds.dot(q.ds), q.ds.dot(q.dt), q.dt.dot(q.dt));
                    let area2 = e * g - f * f;
                    // A pole has no normal, and that's all right: it's a point, and what's around it has one.
                    if near_pole(q.p) {
                        continue;
                    }
                    let (u, v) = (c.u.0 + (c.u.1 - c.u.0) * a as f64 / n as f64, c.v.0 + (c.v.1 - c.v.0) * b as f64 / n as f64);
                    if !(area2 > 1e-14 * e * g) || !(e > 0.0) || !(g > 0.0) {
                        return Err(format!("it has no normal near u = {u:.6}, v = {v:.6}, which means a pole or a fold, and those aren't supported yet"));
                    }
                    let unit = unit_n.normalized();
                    if unit.dot(last_row[b]) < -0.5 || (b > 0 && unit.dot(last_row[b - 1]) < -0.5) {
                        return Err(format!("it folds over itself near u = {u:.6}, v = {v:.6}, which means a pole or a fold, and those aren't supported yet"));
                    }
                    last_row[b] = unit;
                    let (l, m, r) = (q.dss.dot(unit), q.dst.dot(unit), q.dtt.dot(unit));
                    let mean = (e * r - 2.0 * f * m + g * l) / (2.0 * area2);
                    let gauss = (l * r - m * m) / area2;
                    let bend = mean.abs() + (mean * mean - gauss).max(0.0).sqrt();
                    if bend > 1e-12 {
                        tightest = tightest.min(1.0 / bend);
                    }
                }
            }
            Ok(tightest)
        };
        for c in &cells {
            // A cell that looks wrong from a distance gets a closer look before anything is refused, since a sharp twist looks
            // like a fold if the samples are far enough apart.
            let found = scan(c, &usual).or_else(|why| if samples < MOST { scan(c, &places(MOST)) } else { Err(why) });
            match found {
                Ok(tightest) => min_radius = min_radius.min(tightest),
                Err(why) => return bad(why),
            }
        }

        Ok(Patch {
            id: NEXT_ID.fetch_add(1, Ordering::Relaxed),
            degree,
            knots,
            count,
            points,
            weights,
            cells,
            breaks: (breaks_u, breaks_v),
            sides,
            side_pieces: Default::default(),
            moved_poles: poles.clone(),
            pole_normals: Vec::new(),
            poles,
            scale,
            lo,
            hi,
            min_radius,
            offset: 0.0,
            number: std::sync::OnceLock::new(),
        })
    }

    /// This surface moved `d` along its normal, further than it already is.
    ///
    /// That's exact, and no fit: a point of the moved surface is `S + d n`. The nearest point on it to anything is straight
    /// off the nearest point of `S`, so the certified search below still does all the work, and the signed distance is the
    /// one to `S`, less `d`. It never overstates, since moving a point by some distance can't change its distance from
    /// anything by more than that. Refused where the surface would fold, past a center of curvature, or where it has a
    /// crease, whose offset would leave a gap or an overlap.
    pub fn moved_by(&self, d: f64) -> Result<Patch> {
        let bad = |why: String| Err(Error::InvalidInput(format!("moving a free-form surface by {d}: {why}")));
        let mut out = Patch::new(self.degree, self.knots.clone(), self.count, self.points.clone(), self.weights.clone())?;
        out.offset = self.offset + d;
        let total = out.offset;
        if total == 0.0 {
            return Ok(out);
        }
        const SAMPLES: usize = 9;
        // A crease at a knot.
        for (which, list) in [&self.breaks.0, &self.breaks.1].iter().enumerate() {
            let other = if which == 0 { &self.breaks.1 } else { &self.breaks.0 };
            for &k in &list[1..list.len() - 1] {
                let (a, b) = (other[0], other[other.len() - 1]);
                for i in 0..=SAMPLES {
                    let at = a + (b - a) * i as f64 / SAMPLES as f64;
                    let (lo, hi) = if which == 0 { (self.cell_normal(k, at, true, false), self.cell_normal(k, at, false, false)) } else { (self.cell_normal(at, k, false, true), self.cell_normal(at, k, false, false)) };
                    if lo.dot(hi) < 1.0 - 1e-9 {
                        return bad("it has a sharp crease, whose offset would need a gap filled".into());
                    }
                }
            }
        }
        // A fold: the moved surface's own normal turns against this one's.
        for cell in &self.cells {
            for a in 0..=SAMPLES {
                for b in 0..=SAMPLES {
                    let (u, v) = (cell.u.0 + (cell.u.1 - cell.u.0) * a as f64 / SAMPLES as f64, cell.v.0 + (cell.v.1 - cell.v.0) * b as f64 / SAMPLES as f64);
                    let (_, du, dv) = out.derivs(u, v);
                    let n = self.normal_at(u, v);
                    if self.base_at_pole(self.base_point(u, v)) {
                        continue;
                    }
                    let (bu, bv) = self.base_derivs(u, v);
                    if du.cross(dv).dot(n) <= 1e-6 * bu.cross(bv).norm() {
                        return bad(format!("that passes a center of curvature near u = {u:.4}, v = {v:.4}, where the surface would fold over"));
                    }
                }
            }
        }
        // A pole stays a point only if the normal around it is one direction.
        let ((u0, u1), (v0, v1)) = self.domain();
        let mut moved = Vec::with_capacity(self.poles.len());
        for (i, side) in self.sides.iter().enumerate() {
            if side.is_some() {
                continue;
            }
            let along = |t: f64| match i {
                0 => (u0 + (u1 - u0) * t, v0),
                1 => (u1, v0 + (v1 - v0) * t),
                2 => (u0 + (u1 - u0) * t, v1),
                _ => (u0, v0 + (v1 - v0) * t),
            };
            let (u, v) = along(0.5);
            let at = self.base_point(u, v);
            // All round it from just inside. The tilt there is in proportion to how far inside, so two distances give the
            // limit, and if it has one normal, those all agree.
            let inside = |t: f64, by: f64| -> Vec3 {
                let (u, v) = along(t);
                let (u, v) = match i {
                    0 => (u, v0 + (v1 - v0) * by),
                    1 => (u1 - (u1 - u0) * by, v),
                    2 => (u, v1 - (v1 - v0) * by),
                    _ => (u0 + (u1 - u0) * by, v),
                };
                let (a, b) = self.base_derivs(u, v);
                a.cross(b).normalized()
            };
            let around: Vec<Vec3> = (0..=8)
                .map(|k| {
                    let t = k as f64 / 8.0;
                    (inside(t, 1e-5) * 2.0 - inside(t, 2e-5)).normalized()
                })
                .collect();
            let mean = around.iter().fold(Vec3::ZERO, |sum, n| sum + *n).normalized();
            if around.iter().any(|n| n.dot(mean) < 1.0 - 1e-6) {
                return bad("it has a pole with a point to it, whose offset would need a gap filled".into());
            }
            moved.push(at + mean * total);
            out.pole_normals.push((at, mean));
        }
        out.moved_poles = moved;
        out.lo = out.lo - Vec3::splat(total.abs());
        out.hi = out.hi + Vec3::splat(total.abs());
        // Moving out along a bend stretches it by at most this.
        let stretch = 1.0 + total.abs() / self.min_radius.max(1e-9);
        out.scale = (out.scale.0 * stretch, out.scale.1 * stretch);
        out.min_radius = (self.min_radius - total.abs()).max(self.min_radius * 0.1);
        Ok(out)
    }

    /// How far it's moved along its normal from what its control points define.
    pub fn offset(&self) -> f64 {
        self.offset
    }

    /// The normal from one side of a knot, for looking for creases.
    fn cell_normal(&self, u: f64, v: f64, before_u: bool, before_v: bool) -> Vec3 {
        let find = |list: &[f64], x: f64, before: bool| {
            let k = list.partition_point(|b| *b <= x).clamp(1, list.len() - 1) - 1;
            if before && k > 0 && (x - list[k]).abs() < 1e-12 { k - 1 } else { k }
        };
        let (a, b) = (find(&self.breaks.0, u, before_u), find(&self.breaks.1, v, before_v));
        let cell = &self.cells[a * (self.breaks.1.len() - 1) + b];
        // A little way in from the knot along the other direction too, so that a pole's neighbourhood still has a normal.
        let s = ((u - cell.u.0) / (cell.u.1 - cell.u.0)).clamp(1e-6, 1.0 - 1e-6);
        let t = ((v - cell.v.0) / (cell.v.1 - cell.v.0)).clamp(1e-6, 1.0 - 1e-6);
        let (_, ds, dt) = cell.first(s, t);
        ds.cross(dt).normalized()
    }

    pub fn degree(&self) -> (usize, usize) {
        self.degree
    }

    pub fn knots(&self) -> (&[f64], &[f64]) {
        (&self.knots.0, &self.knots.1)
    }

    pub fn count(&self) -> (usize, usize) {
        self.count
    }

    pub fn points(&self) -> &[Vec3] {
        &self.points
    }

    pub fn weights(&self) -> &[f64] {
        &self.weights
    }

    pub fn is_polynomial(&self) -> bool {
        self.weights.iter().all(|w| *w == self.weights[0])
    }

    pub fn domain(&self) -> ((f64, f64), (f64, f64)) {
        let (u, v) = (&self.knots.0, &self.knots.1);
        ((u[0], u[u.len() - 1]), (v[0], v[v.len() - 1]))
    }

    /// A box holding everything between these parameters, from the control points, so it's certain. A face
    /// can bulge past its own edges here, so the edges alone don't give this.
    pub fn bounds_over(&self, u: (f64, f64), v: (f64, f64)) -> (Vec3, Vec3) {
        let (mut lo, mut hi) = (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY));
        let room = Vec3::splat(self.offset.abs());
        for cell in &self.cells {
            if cell.u.1 < u.0 || cell.u.0 > u.1 || cell.v.1 < v.0 || cell.v.0 > v.1 {
                continue;
            }
            // All of this cell: its own control points bound it, without building anything for a search.
            if cell.u.0 >= u.0 && cell.u.1 <= u.1 && cell.v.0 >= v.0 && cell.v.1 <= v.1 {
                lo = lo.min(cell.lo - room);
                hi = hi.max(cell.hi + room);
                continue;
            }
            let (du, dv) = (cell.u.1 - cell.u.0, cell.v.1 - cell.v.0);
            for leaf in cell.leaves().iter() {
                let (a, b) = (cell.u.0 + du * leaf.s.0, cell.u.0 + du * leaf.s.1);
                let (c, d) = (cell.v.0 + dv * leaf.t.0, cell.v.0 + dv * leaf.t.1);
                if b >= u.0 && a <= u.1 && d >= v.0 && c <= v.1 {
                    lo = lo.min(leaf.lo - room);
                    hi = hi.max(leaf.hi + room);
                }
            }
        }
        (lo, hi)
    }

    /// The surface's small pieces that may come within `room` of a box, in the patch's own coordinates.
    pub(crate) fn slabs(&self, lo: Vec3, hi: Vec3, room: f64) -> Vec<Slab> {
        let room = room + self.offset.abs();
        let meets = |a: Vec3, b: Vec3| {
            a.x - room <= hi.x && b.x + room >= lo.x && a.y - room <= hi.y && b.y + room >= lo.y && a.z - room <= hi.z && b.z + room >= lo.z
        };
        let mut out = Vec::new();
        for cell in self.cells.iter().filter(|c| meets(c.lo, c.hi)) {
            for leaf in cell.leaves().iter().filter(|l| meets(l.lo, l.hi)) {
                let room = self.offset.abs();
                out.push(Slab { center: leaf.center, axes: leaf.axes, range: leaf.range.map(|(a, b)| (a - room, b + room)), middle: leaf.middle, moves: leaf.moves + room });
            }
        }
        out
    }

    /// The tightest bend, as a radius, sampled. It guides how fine a trace is, and isn't a proof.
    pub fn min_radius(&self) -> f64 {
        self.min_radius
    }

    pub fn bounds(&self) -> (Vec3, Vec3) {
        (self.lo, self.hi)
    }

    /// Whether a point is at one of this surface's poles, where a whole side has shrunk to a point.
    pub fn at_pole(&self, p: Vec3) -> bool {
        self.moved_poles.iter().any(|q| q.dist(p) <= 1e-7)
    }

    /// Which side of the chart a point at a pole is, as the side's fixed chart coordinate: `(true, y)` for a side along
    /// u at chart y, `(false, x)` for one along v at chart x. A pole is a whole side shrunk to a point, so in the chart
    /// it has no one place.
    pub fn pole_side(&self, p: Vec3) -> Option<(bool, f64)> {
        if !self.at_pole(p) {
            return None;
        }
        let ((u0, u1), (v0, v1)) = self.domain();
        let near = |a: Vec3| a.dist(p) <= 1e-7;
        for v in [v0, v1] {
            if [u0, (u0 + u1) / 2.0, u1].iter().all(|&u| near(self.eval(u, v))) {
                return Some((true, v * self.scale.1));
            }
        }
        for u in [u0, u1] {
            if [v0, (v0 + v1) / 2.0, v1].iter().all(|&v| near(self.eval(u, v))) {
                return Some((false, u * self.scale.0));
            }
        }
        None
    }

    fn base_at_pole(&self, p: Vec3) -> bool {
        self.poles.iter().any(|q| q.dist(p) <= 1e-7)
    }

    /// The normal at these parameters. At a pole there isn't one, so it's the limit from a little way in.
    fn normal_at(&self, u: f64, v: f64) -> Vec3 {
        self.point_and_normal(u, v).1
    }

    /// The same with the point, on the surface as its control points have it, that it's at.
    fn point_and_normal(&self, u: f64, v: f64) -> (Vec3, Vec3) {
        let (cell, s, t) = self.cell_at(u, v);
        let (at, ds, dt) = cell.first(s, t);
        let (du, dv) = (ds / (cell.u.1 - cell.u.0), dt / (cell.v.1 - cell.v.0));
        let n = du.cross(dv);
        if n.norm() > 1e-12 * du.norm().max(dv.norm()).max(1e-300) * du.norm().max(dv.norm()) && !self.base_at_pole(at) {
            return (at, n.normalized());
        }
        if let Some((_, known)) = self.pole_normals.iter().find(|(q, _)| q.dist(at) <= 1e-7) {
            return (at, *known);
        }
        let ((u0, u1), (v0, v1)) = self.domain();
        let (a, b) = self.base_derivs(u + (0.5 * (u0 + u1) - u) * 1e-6, v + (0.5 * (v0 + v1) - v) * 1e-6);
        (at, a.cross(b).normalized())
    }

    fn base_point(&self, u: f64, v: f64) -> Vec3 {
        let (cell, s, t) = self.cell_at(u, v);
        cell.point(s, t)
    }

    fn base_derivs(&self, u: f64, v: f64) -> (Vec3, Vec3) {
        let (cell, s, t) = self.cell_at(u, v);
        let (_, ds, dt) = cell.first(s, t);
        (ds / (cell.u.1 - cell.u.0), dt / (cell.v.1 - cell.v.0))
    }

    /// The same surface scaled by `k` about its frame's origin, moved as far along its normal, scaled, as this one is.
    pub fn scaled(&self, k: f64) -> Result<Patch> {
        let plain = Patch::new(self.degree, self.knots.clone(), self.count, self.points.iter().map(|p| *p * k).collect(), self.weights.clone())?;
        if self.offset != 0.0 {
            plain.moved_by(self.offset * k)
        } else {
            Ok(plain)
        }
    }

    /// The same surface reflected in local y, with `v` running the other way, which makes its normal the
    /// reflection of this one's.
    pub fn reflected_y(&self) -> Result<Patch> {
        let (nu, nv) = self.count;
        let mut points = Vec::with_capacity(self.points.len());
        let mut weights = Vec::with_capacity(self.weights.len());
        for i in 0..nu {
            for j in (0..nv).rev() {
                let c = self.points[i * nv + j];
                points.push(v3(c.x, -c.y, c.z));
                weights.push(self.weights[i * nv + j]);
            }
        }
        let (v0, v1) = self.domain().1;
        let knots_v: Vec<f64> = self.knots.1.iter().rev().map(|k| v0 + v1 - k).collect();
        let plain = Patch::new(self.degree, (self.knots.0.clone(), knots_v), self.count, points, weights)?;
        if self.offset != 0.0 {
            plain.moved_by(self.offset)
        } else {
            Ok(plain)
        }
    }

    /// Whether its two `u` sides, or `v` sides, are the same curve in space, so that it closes up.
    pub fn closes_up(&self, along_v: bool) -> bool {
        let (a, b) = if along_v { (&self.sides[0], &self.sides[2]) } else { (&self.sides[3], &self.sides[1]) };
        let (Some((a, ..)), Some((b, ..))) = (a, b) else {
            return false;
        };
        let (t0, t1) = a.domain();
        let size = self.lo.dist(self.hi);
        (0..=16).all(|k| {
            let t = t0 + (t1 - t0) * k as f64 / 16.0;
            a.eval(t).dist(b.eval(t)) <= 1e-7 * size.max(1.0)
        })
    }

    /// The curve at a fixed `u`, running along `v`, or at a fixed `v` running along `u`.
    pub fn iso_curve(&self, at: f64, along_v_at_u: bool) -> Result<Spline> {
        if self.offset != 0.0 {
            return Err(Error::Unsupported("a line of constant parameter on an offset surface isn't a spline".into()));
        }
        let (nu, nv) = self.count;
        let (degree, knots, count, other_degree, other_knots) = if along_v_at_u {
            (self.degree.0, &self.knots.0, nu, self.degree.1, &self.knots.1)
        } else {
            (self.degree.1, &self.knots.1, nv, self.degree.0, &self.knots.0)
        };
        let span = find_knot_span(knots, degree, at, count);
        let basis = basis_functions(knots, degree, span, at);
        let lines = if along_v_at_u { nv } else { nu };
        let (mut points, mut weights) = (Vec::with_capacity(lines), Vec::with_capacity(lines));
        for line in 0..lines {
            let mut sum = Hom::ZERO;
            for (b, f) in basis.iter().enumerate() {
                let k = span - degree + b;
                let index = if along_v_at_u { k * nv + line } else { line * nv + k };
                let q = Hom::of(self.points[index], self.weights[index]);
                sum.a += q.a * *f;
                sum.w += q.w * f;
            }
            points.push(sum.point());
            weights.push(sum.w);
        }
        Spline::new(other_degree, other_knots.clone(), points, weights)
    }

    /// The part of the surface between these parameters, keeping its parameters, as a patch of its own.
    pub fn restricted(&self, u: (f64, f64), v: (f64, f64)) -> Result<Patch> {
        let ((u0, u1), (v0, v1)) = self.domain();
        if !(u.0 >= u0 && u.1 <= u1 && u.1 > u.0 && v.0 >= v0 && v.1 <= v1 && v.1 > v.0) {
            return Err(Error::InvalidInput(format!("free-form surface: {u:?} by {v:?} isn't inside its range")));
        }
        // A cut that rounding has put a hair from a knot belongs on it. Past it, the piece would start with a cell of
        // no width, which has no tangent to speak of.
        let snap = |x: f64, knots: &[f64], range: f64| knots.iter().copied().find(|k| (k - x).abs() <= 1e-9 * range).unwrap_or(x);
        let u = (snap(u.0, &self.knots.0, u1 - u0), snap(u.1, &self.knots.0, u1 - u0));
        let v = (snap(v.0, &self.knots.1, v1 - v0), snap(v.1, &self.knots.1, v1 - v0));
        let (nu, nv) = self.count;
        let mut along: Vec<Vec<Hom>> = (0..nv).map(|j| (0..nu).map(|i| Hom::of(self.points[i * nv + j], self.weights[i * nv + j])).collect()).collect();
        let (knots_u, keep_u) = cut_lines(self.degree.0, &self.knots.0, u, &mut along);
        let across_count = along[0].len();
        let mut across: Vec<Vec<Hom>> = (keep_u.0..=keep_u.1).map(|i| along.iter().map(|l| l[i]).collect()).collect();
        let _ = across_count;
        let (knots_v, keep_v) = cut_lines(self.degree.1, &self.knots.1, v, &mut across);
        let (mut points, mut weights) = (Vec::new(), Vec::new());
        for line in &across {
            for q in &line[keep_v.0..=keep_v.1] {
                points.push(q.point());
                weights.push(q.w);
            }
        }
        let plain = Patch::new(self.degree, (knots_u, knots_v), (across.len(), keep_v.1 - keep_v.0 + 1), points, weights)?;
        if self.offset != 0.0 {
            plain.moved_by(self.offset)
        } else {
            Ok(plain)
        }
    }

    fn cell_at(&self, u: f64, v: f64) -> (&BezierCell, f64, f64) {
        let find = |list: &[f64], x: f64| list.partition_point(|b| *b <= x).clamp(1, list.len() - 1) - 1;
        let (a, b) = (find(&self.breaks.0, u), find(&self.breaks.1, v));
        let cell = &self.cells[a * (self.breaks.1.len() - 1) + b];
        (cell, (u - cell.u.0) / (cell.u.1 - cell.u.0), (v - cell.v.0) / (cell.v.1 - cell.v.0))
    }

    /// The point at these parameters, which must be in the domain.
    pub fn eval(&self, u: f64, v: f64) -> Vec3 {
        let (cell, s, t) = self.cell_at(u, v);
        let p = cell.point(s, t);
        if self.offset == 0.0 {
            return p;
        }
        p + self.normal_at(u, v) * self.offset
    }

    /// The point and its derivatives with respect to `u` and `v`.
    pub fn derivs(&self, u: f64, v: f64) -> (Vec3, Vec3, Vec3) {
        let (cell, s, t) = self.cell_at(u, v);
        let (p, ds, dt) = cell.first(s, t);
        let (du, dv) = (ds / (cell.u.1 - cell.u.0), dt / (cell.v.1 - cell.v.0));
        if self.offset == 0.0 {
            return (p, du, dv);
        }
        // The normal's rate of change, by differences within this cell, which are good to about ten digits here.
        let step = 1e-5;
        let normal = |s: f64, t: f64| -> Vec3 {
            let (_, a, b) = cell.first(s, t);
            let n = a.cross(b);
            if n.norm() > 1e-12 * a.norm() * b.norm() {
                n.normalized()
            } else {
                Vec3::ZERO
            }
        };
        let (s0, s1) = ((s - step).max(0.0), (s + step).min(1.0));
        let (t0, t1) = ((t - step).max(0.0), (t + step).min(1.0));
        let (na, nb) = (normal(s0, t), normal(s1, t));
        let (nc, ne) = (normal(s, t0), normal(s, t1));
        let (nu, nv) = if na == Vec3::ZERO || nb == Vec3::ZERO || nc == Vec3::ZERO || ne == Vec3::ZERO {
            // At a pole the surface isn't regular, and it stays a point when moved.
            (Vec3::ZERO, Vec3::ZERO)
        } else {
            ((nb - na) / ((s1 - s0) * (cell.u.1 - cell.u.0)), (ne - nc) / ((t1 - t0) * (cell.v.1 - cell.v.0)))
        };
        (p + self.normal_at(u, v) * self.offset, du + nu * self.offset, dv + nv * self.offset)
    }

    /// The parameter ranges of the cell, between knots, that these parameters are in. At a knot, it's the one after it.
    pub(crate) fn cell_range(&self, u: f64, v: f64) -> ((f64, f64), (f64, f64)) {
        let (cell, ..) = self.cell_at(u, v);
        (cell.u, cell.v)
    }

    /// The first and second derivatives at these parameters: `S_u`, `S_v`, `S_uu`, `S_uv` and `S_vv`, of the surface as it is
    /// in the cell that `within` is in, going on as it does there if `(u, v)` is outside that cell. Those of the surface this
    /// was moved from, if it was.
    pub(crate) fn second_derivs(&self, within: (f64, f64), u: f64, v: f64) -> [Vec3; 5] {
        let (cell, ..) = self.cell_at(within.0, within.1);
        let (a, b) = (1.0 / (cell.u.1 - cell.u.0), 1.0 / (cell.v.1 - cell.v.0));
        let q = cell.local((u - cell.u.0) * a, (v - cell.v.0) * b);
        [q.ds * a, q.dt * b, q.dss * (a * a), q.dst * (a * b), q.dtt * (b * b)]
    }

    /// The closest point of the patch, found with certainty as the module's notes describe.
    pub fn foot(&self, p: Vec3) -> PatchFoot {
        let key = [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        if let Some((id, at, foot)) = LAST.with(|c| c.get()) {
            if id == self.id && at == key {
                return foot;
            }
        }
        let foot = FEET.with(|f| f.borrow().get(self.id, key)).unwrap_or_else(|| {
            let foot = FOUND.get(&(self.id, key)).unwrap_or_else(|| {
                let foot = self.search(p);
                let foot = if self.offset == 0.0 { foot } else { self.moved_foot(p, foot) };
                FOUND.put((self.id, key), foot);
                foot
            });
            FEET.with(|f| f.borrow_mut().put(self.id, key, foot));
            foot
        });
        LAST.with(|c| c.set(Some((self.id, key, foot))));
        foot
    }

    /// The nearest point on the moved surface, from the nearest on the one it was moved from. The distance goes by where
    /// that point is. What a search that ran out of budget could prove about the unmoved surface is no use here, as the
    /// difference between that and the offset would look like a real gap.
    fn moved_foot(&self, p: Vec3, foot: PatchFoot) -> PatchFoot {
        let at = foot.at + foot.normal * self.offset;
        PatchFoot { at, distance: p.dist(at), ..foot }
    }

    /// Whether the whole patch is further than `reach` from a point, going by nothing but the box round it. No means it may be.
    pub(crate) fn is_beyond(&self, p: Vec3, reach: f64) -> bool {
        box_distance(p, self.lo, self.hi) > reach * (1.0 + 1e-9) + TOL
    }

    /// Whether a foot is on the patch itself, with the point straight off it, and not off to one side past its boundary. Where
    /// two pieces of a fitted patch meet at an angle of a few millionths, a point straight off that line isn't quite straight
    /// off either piece, but it isn't past anything either.
    pub(crate) fn holds_foot(&self, foot: &PatchFoot) -> bool {
        let ((u0, u1), (v0, v1)) = self.domain();
        !foot.boundary || (foot.u > u0 && foot.u < u1 && foot.v > v0 && foot.v < v1)
    }

    /// Has `foot` answer for this point at once, for a point whose foot is known from before.
    pub(crate) fn remember(&self, p: Vec3, foot: PatchFoot) {
        LAST.with(|c| c.set(Some((self.id, [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()], foot))));
    }

    /// Whether a point is clearly within `reach` of the surface by `signed_distance`, clearly beyond it, or neither can be told
    /// without the longer search that `foot` does, and the closest place found so far. `near` is where on the patch to look
    /// first, such as that place for a point close by.
    ///
    /// Within is easy: no point of the surface is nearer than the foot, and past a side the height above the tangent plane is
    /// less still. Beyond goes by the boxes alone: some point of the surface is no further than the one looked at, so the
    /// foot is in a leaf that comes as near as that, or on a side that does. It isn't said where many leaves come that near,
    /// as round a center of curvature, since there `search` can run out of its budget and settle for less than the distance.
    pub(crate) fn reach(&self, p: Vec3, reach: f64, near: (f64, f64)) -> (Reach, (f64, f64)) {
        const FEW: usize = 8;
        const MANY: usize = 64;
        if self.offset != 0.0 || !(reach > TOL) {
            return (Reach::Unclear, near);
        }
        let ((u0, u1), (v0, v1)) = self.domain();
        let (mut u, mut v) = near;
        let mut nearest = self.base_point(u, v).dist(p);
        for _ in 0..4 {
            let (cell, s, t) = self.cell_at(u, v);
            let (q, ds, dt) = cell.first(s, t);
            // Each step to the nearest point of the tangent plane, which needs no second derivatives.
            let r = p - q;
            let (e, f, g) = (ds.dot(ds), ds.dot(dt), dt.dot(dt));
            let (a, b) = (r.dot(ds), r.dot(dt));
            let det = e * g - f * f;
            if !(det > 0.0) {
                break;
            }
            let next_u = (u + (a * g - b * f) / det * (cell.u.1 - cell.u.0)).clamp(u0, u1);
            let next_v = (v + (e * b - f * a) / det * (cell.v.1 - cell.v.0)).clamp(v0, v1);
            let d = self.base_point(next_u, next_v).dist(p);
            if !(d < nearest) {
                break;
            }
            let settled = nearest - d < 1e-3 * d;
            (nearest, u, v) = (d, next_u, next_v);
            if settled {
                break;
            }
        }
        if nearest < reach * (1.0 - 1e-9) {
            return (Reach::Within, (u, v));
        }
        let beyond = reach * (1.0 + 1e-9);
        if !(nearest > beyond) {
            return (Reach::Unclear, (u, v));
        }
        let mut open: Vec<(&BezierCell, Arc<Leaves>, usize)> = Vec::new();
        let mut near_side = [false; 4];
        for cell in &self.cells {
            if box_distance(p, cell.lo, cell.hi) > nearest {
                continue;
            }
            let nothing = cell.clearly_no_root(p);
            let leaves = cell.leaves();
            for (i, leaf) in leaves.iter().enumerate() {
                if !leaf.could_be_within(p, nearest * (1.0 + 1e-9)) {
                    continue;
                }
                if leaf.could_be_within(p, beyond) {
                    return (Reach::Unclear, (u, v));
                }
                near_side[0] |= leaf.t.0 == 0.0 && cell.v.0 == v0;
                near_side[1] |= leaf.s.1 == 1.0 && cell.u.1 == u1;
                near_side[2] |= leaf.t.1 == 1.0 && cell.v.1 == v1;
                near_side[3] |= leaf.s.0 == 0.0 && cell.u.0 == u0;
                // A search leaves these alone too, once it has found something as near.
                if !nothing && leaf.middle.dist(p) - leaf.moves < nearest * (1.0 + 1e-9) && !leaf.lean.iter().any(|l| l.one_sign(p)) {
                    open.push((cell, leaves.clone(), i));
                    if open.len() > MANY {
                        return (Reach::Unclear, (u, v));
                    }
                }
            }
        }
        // Many of them often have nothing to search in after all, which takes a closer look to tell.
        if open.len() > FEW && open.iter().filter(|(cell, leaves, i)| !cell.tables(&leaves.whole, &leaves[*i]).iter().any(|t| t.one_sign(p))).nth(FEW).is_some() {
            return (Reach::Unclear, (u, v));
        }
        // With a side as near as that, the foot may be on it, and then it's the height that counts, which could be anything.
        for (k, entry) in self.sides.iter().enumerate() {
            let Some((side, lo, hi)) = entry else { continue };
            if near_side[k] && box_distance(p, *lo, *hi) <= nearest * (1.0 + 1e-9) {
                if !self.side_is_beyond(k, side, p, nearest * (1.0 + 1e-9)) && !(self.on_side(k, side, p).1 > nearest * (1.0 + 1e-9)) {
                    return (Reach::Unclear, (u, v));
                }
            }
        }
        (Reach::Beyond, (u, v))
    }

    /// The nearest point of side `k`, `side`, to a point: its parameter and how far it is. The last one found for each side is
    /// kept, as `reach` often finds it just before a search wants the same.
    fn on_side(&self, k: usize, side: &Spline, p: Vec3) -> (f64, f64) {
        let asked = (self.id, [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]);
        BESIDE.with(|last| match last[k].get() {
            Some((had, found)) if had == asked => found,
            _ => {
                let (a, b) = side.domain();
                let found = side.closest(p, a, b);
                last[k].set(Some((asked, found)));
                found
            }
        })
    }

    /// True only if all of side `k`, `side`, is clearly further from a point than `reach`, by far more than rounding, so that
    /// `on_side` would come to more than that as well.
    fn side_is_beyond(&self, k: usize, side: &Spline, p: Vec3, reach: f64) -> bool {
        let reach = reach + 1e-9 * (1.0 + reach + p.norm());
        let SidePieces(pieces, last) = self.side_pieces[k].get_or_init(|| SidePieces(Reachable::along(side), AtomicUsize::new(0)));
        if !pieces[last.load(Ordering::Relaxed)].is_beyond(p, reach) {
            return false;
        }
        match pieces.iter().position(|x| !x.is_beyond(p, reach)) {
            Some(near) => {
                last.store(near, Ordering::Relaxed);
                false
            }
            None => true,
        }
    }

    fn search(&self, p: Vec3) -> PatchFoot {
        crate::breaking::look();
        let mut best = (f64::INFINITY, 0.0, 0.0);
        let mut budget = SEARCH_BUDGET;
        // What a search that ran out of budget can still prove.
        let mut proven = f64::INFINITY;
        // Most queries are points on the surface: along a face's own edges, or checking what was just built. So first Newton
        // from a few places in the cells that could hold it, which needs nothing built, and a helix's or a fine loft's hundreds
        // of cells then only ever build their search structures if something needs them.
        let mut root = None;
        let mut minimum = false;
        // A point on the surface is in its own cell's box, so only those are worth trying, the nearest first.
        let mut first: Option<(&BezierCell, f64)> = None;
        let mut holding: Vec<(&BezierCell, f64)> = Vec::new();
        for cell in &self.cells {
            let d = cell.center.dist(p);
            if first.is_none_or(|x| d < x.1) {
                first = Some((cell, d));
            }
            if box_distance(p, cell.lo, cell.hi) <= TOL + self.offset.abs() {
                holding.push((cell, d));
            }
        }
        holding.sort_by(|a, b| a.1.total_cmp(&b.1));
        for &(cell, _) in holding.iter().take(4) {
            let (mut near, mut at) = (f64::INFINITY, (0.5, 0.5));
            for (k, q) in cell.nine().iter().enumerate() {
                let (s, t) = (NINE[k / 3], NINE[k % 3]);
                let d = consider_at(cell, *q, s, t, p, &mut best);
                if d < near {
                    near = d;
                    at = (s, t);
                }
            }
            if let Some((s, t)) = cell.newton(at.0, at.1, p) {
                consider(cell, s, t, p, &mut best);
                root = Some((std::ptr::from_ref(cell), s, t));
                minimum = cell.is_minimum(s, t, p);
                if best.0 < TOL {
                    break;
                }
            }
        }
        if !(best.0 < TOL) && !(root.is_some() && self.offset != 0.0 && (best.0 - self.offset.abs()).abs() < TOL && minimum) {
            // A close first answer rules most of the patch out straight away: the nearest cell's nearest leaf, by
            // its center, and Newton from there.
            if let Some((cell, _)) = first {
                if let Some(leaf) = cell.leaves().nearest(p) {
                    let (s, t) = ((leaf.s.0 + leaf.s.1) / 2.0, (leaf.t.0 + leaf.t.1) / 2.0);
                    consider_at(cell, leaf.middle, s, t, p, &mut best);
                    if let Some((s, t)) = cell.newton(s, t, p) {
                        consider(cell, s, t, p, &mut best);
                        root = Some((std::ptr::from_ref(cell), s, t));
                        minimum = cell.is_minimum(s, t, p);
                    }
                }
            }
        }
        // Within tolerance, nothing else can be closer in any way that counts, since two sheets of one surface
        // that close aren't something this kernel can have. This is how every point on the surface goes, such as
        // those along a face's own edges, and it's most queries while building something.
        if root.is_some() && best.0 < TOL {
            let (at, normal) = self.point_and_normal(best.1, best.2);
            return PatchFoot { u: best.1, v: best.2, at, normal, distance: best.0, boundary: false };
        }
        // The same for a surface moved by a distance: a point on it is that far straight off the unmoved one. A nearer part
        // of the unmoved surface would mean the moved one had run into itself.
        if root.is_some() && self.offset != 0.0 && (best.0 - self.offset.abs()).abs() < TOL {
            let (at, normal) = self.point_and_normal(best.1, best.2);
            // Close to a pole, every direction around it is about the same distance away, so only a true minimum will do.
            if minimum && (p - at).dot(normal) * self.offset > 0.0 {
                return PatchFoot { u: best.1, v: best.2, at, normal, distance: best.0, boundary: false };
            }
        }
        // A boundary point closer than the best so far is in a leaf on that side whose box is closer too.
        let ((u0, u1), (v0, v1)) = self.domain();
        let mut near_side = [false; 4];
        let mut waiting = Waiting::default();
        for cell in &self.cells {
            if box_distance(p, cell.lo, cell.hi) < best.0 {
                let sides = [cell.v.0 == v0, cell.u.1 == u1, cell.v.1 == v1, cell.u.0 == u0];
                // With nothing to search in it, all that counts is whether it says a side is worth looking along.
                let nothing = cell.clearly_no_root(p);
                if nothing && (0..4).all(|k| near_side[k] || !sides[k]) {
                    continue;
                }
                let known = root.filter(|r| std::ptr::eq(r.0, cell)).map(|r| (r.1, r.2));
                let leaves = cell.leaves();
                for group in 0..leaves.groups.len() {
                    for leaf in leaves.group(group, p, best.0) {
                        if leaf.could_be_within(p, best.0) {
                            near_side[0] |= leaf.t.0 == 0.0 && sides[0];
                            near_side[1] |= leaf.s.1 == 1.0 && sides[1];
                            near_side[2] |= leaf.t.1 == 1.0 && sides[2];
                            near_side[3] |= leaf.s.0 == 0.0 && sides[3];
                            if !nothing && !leaf.lean.iter().any(|l| l.one_sign(p)) {
                                self.search_leaf(cell, &leaves.whole, leaf, p, known, &mut waiting, &mut best, &mut budget, &mut proven);
                            }
                        }
                    }
                }
            }
        }
        for (k, entry) in self.sides.iter().enumerate() {
            let Some((side, lo, hi)) = entry else { continue };
            if near_side[k] && box_distance(p, *lo, *hi) < best.0 && !self.side_is_beyond(k, side, p, best.0) {
                let (t, d) = self.on_side(k, side, p);
                // A stationary point right on the boundary is the same point, and better conditioned.
                if d < best.0 * (1.0 - 1e-12) - 1e-15 {
                    let (u, v) = match k {
                        0 => (t, v0),
                        1 => (u1, t),
                        2 => (t, v1),
                        _ => (u0, t),
                    };
                    best = (d, u, v);
                }
            }
        }
        let at = self.base_point(best.1, best.2);
        let normal = self.normal_at(best.1, best.2);
        // Where the surface is stationary, the offset is along the normal. Anything else is a boundary point,
        // whichever way it was reached, and there the height above the tangent plane is what's used.
        let r = p - at;
        let boundary = (r - normal * r.dot(normal)).norm() > 1e-8 * (1.0 + r.norm());
        // What a search cut short could prove is a lower bound, and nothing at all where that's no more than nothing: close
        // to the surface, next to an edge, the boxes it stopped at can be bigger than the distance itself.
        let distance = if proven > 0.0 { best.0.min(proven) } else { best.0 };
        PatchFoot { u: best.1, v: best.2, at, normal, distance, boundary }
    }

    #[allow(clippy::too_many_arguments)]
    fn search_leaf(&self, cell: &BezierCell, whole: &[Table; 2], leaf: &Leaf, p: Vec3, known: Option<(f64, f64)>, waiting: &mut Waiting, best: &mut (f64, f64, f64), budget: &mut usize, proven: &mut f64) {
        // Too far off for its first box to be looked into. Its polynomials would only say the same, and they take far longer.
        if leaf.middle.dist(p) - leaf.moves >= best.0 {
            return;
        }
        let [along_s, along_t] = cell.tables(whole, leaf);
        if along_s.one_sign(p) || along_t.one_sign(p) {
            return;
        }
        // Each box's grid along `s` and then its grid along `t`.
        let shapes = ((along_s.r, along_s.c), (along_t.r, along_t.c));
        let (first, both) = (along_s.len(), along_s.len() + along_t.len());
        let Waiting { boxes, coefficients } = waiting;
        boxes.clear();
        coefficients.clear();
        along_s.put(p, coefficients);
        along_t.put(p, coefficients);
        boxes.push((leaf.s.0, leaf.s.1, leaf.t.0, leaf.t.1, 0));
        while let Some((s0, s1, t0, t1, depth)) = boxes.pop() {
            // This box's coefficients are the last ones on the list. They come off it, unless its halves take their place.
            let start = boxes.len() * both;
            coefficients.truncate(start + both);
            let (gs, gt) = coefficients[start..].split_at(first);
            let (gs, gt) = (View { r: shapes.0 .0, c: shapes.0 .1, a: gs }, View { r: shapes.1 .0, c: shapes.1 .1, a: gt });
            let (s, t) = ((s0 + s1) / 2.0, (t0 + t1) / 2.0);
            let d = if depth == 0 { consider_at(cell, leaf.middle, s, t, p, best) } else { consider(cell, s, t, p, best) };
            // Nothing in the box is closer than this, given how fast the surface can move.
            let reach = cell.speed.0 * (s1 - s0) / 2.0 + cell.speed.1 * (t1 - t0) / 2.0;
            if d - reach >= best.0 || gs.one_sign() || gt.one_sign() {
                continue;
            }
            if *budget == 0 {
                *proven = proven.min(d - reach);
                continue;
            }
            *budget -= 1;
            let slopes = Slopes::of(gs, gt);
            // If it's to be halved, it's the way that moves the surface further.
            let across_s = cell.speed.0 * (s1 - s0) >= cell.speed.1 * (t1 - t0);
            // Halving it in `t` finds each row's middle on the way, which is most of what its value at the center takes, and
            // hardly any box is settled by that value. So it's halved first then.
            let nowhere = if across_s {
                slopes.no_root(|| (gs.center_value(), gt.center_value()))
            } else {
                coefficients.resize(start + 2 * both, 0.0);
                let (lower, upper) = coefficients[start..].split_at_mut(both);
                halve(&mut lower[..first], &mut upper[..first], shapes.0, true);
                halve(&mut lower[first..], &mut upper[first..], shapes.1, true);
                slopes.no_root(|| (middle_at_end(&lower[..first], shapes.0), middle_at_end(&lower[first..], shapes.1)))
            };
            if nowhere {
                continue;
            }
            // At most one root in here. If Newton finds one in the box, that's it.
            if slopes.regular() {
                if known.is_some_and(|(a, b)| a >= s0 && a <= s1 && b >= t0 && b <= t1) {
                    continue;
                }
                if let Some((a, b)) = cell.newton(s, t, p) {
                    consider(cell, a, b, p, best);
                    if a >= s0 && a <= s1 && b >= t0 && b <= t1 {
                        continue;
                    }
                }
            }
            if depth >= SEARCH_DEPTH {
                *proven = proven.min(d - reach);
                continue;
            }
            if across_s {
                coefficients.resize(start + 2 * both, 0.0);
                let (lower, upper) = coefficients[start..].split_at_mut(both);
                halve(&mut lower[..first], &mut upper[..first], shapes.0, false);
                halve(&mut lower[first..], &mut upper[first..], shapes.1, false);
                boxes.push((s0, s, t0, t1, depth + 1));
                boxes.push((s, s1, t0, t1, depth + 1));
            } else {
                boxes.push((s0, s1, t0, t, depth + 1));
                boxes.push((s0, s1, t, t1, depth + 1));
            }
        }
    }

    /// Signed distance, positive on the side the normal points to. Past the boundary, the height above the
    /// tangent plane at the nearest boundary point, which is what carries the surface on smoothly.
    pub fn signed_distance(&self, p: Vec3) -> f64 {
        self.signed_distance_at(p, &self.foot(p))
    }

    /// The same for a point whose foot is known.
    pub(crate) fn signed_distance_at(&self, p: Vec3, foot: &PatchFoot) -> f64 {
        let height = (p - foot.at).dot(foot.normal);
        if foot.boundary {
            height
        } else if height < 0.0 {
            -foot.distance
        } else {
            foot.distance
        }
    }

    pub fn normal(&self, p: Vec3) -> Vec3 {
        self.foot(p).normal
    }

    /// The point at a chart position, or at the nearest one in the domain.
    pub(crate) fn at_chart(&self, uv: Vec2) -> Vec3 {
        let ((u0, u1), (v0, v1)) = self.domain();
        self.eval((uv.x / self.scale.0).clamp(u0, u1), (uv.y / self.scale.1).clamp(v0, v1))
    }

    /// How far a point near the surface is from it, by Newton's method from a chart position that's already
    /// close. No proof that it's the nearest part of the surface, which a mesh checking its own sag doesn't
    /// need, and it's a good deal faster than one.
    pub fn distance_near(&self, uv: Vec2, p: Vec3) -> f64 {
        let ((u0, u1), (v0, v1)) = self.domain();
        let (mut u, mut v) = ((uv.x / self.scale.0).clamp(u0, u1), (uv.y / self.scale.1).clamp(v0, v1));
        // Newton over the whole patch, so that a point just over a knot line carries on into the next cell.
        for _ in 0..16 {
            let (cell, s, t) = self.cell_at(u, v);
            let q = cell.local(s, t);
            let r = q.p - p;
            let (g1, g2) = (r.dot(q.ds), r.dot(q.dt));
            let (a, b, d) = (q.ds.dot(q.ds) + r.dot(q.dss), q.ds.dot(q.dt) + r.dot(q.dst), q.dt.dot(q.dt) + r.dot(q.dtt));
            let det = a * d - b * b;
            if det == 0.0 || !det.is_finite() {
                break;
            }
            let (dx, dy) = ((d * g1 - b * g2) / det, (a * g2 - b * g1) / det);
            let (nu, nv) = ((u - dx * (cell.u.1 - cell.u.0)).clamp(u0, u1), (v - dy * (cell.v.1 - cell.v.0)).clamp(v0, v1));
            let moved = (nu - u).abs() / (u1 - u0) + (nv - v).abs() / (v1 - v0);
            (u, v) = (nu, nv);
            if moved < 1e-13 {
                let (cell, s, t) = self.cell_at(u, v);
                let q = cell.point(s, t);
                if self.offset == 0.0 {
                    return q.dist(p);
                }
                let (_, ds, dt) = cell.first(s, t);
                let n = ds.cross(dt);
                if n.norm() > 1e-12 * ds.norm() * dt.norm() {
                    return ((p - q).dot(n.normalized()) - self.offset).abs();
                }
                break;
            }
        }
        self.signed_distance(p).abs()
    }

    /// The foot of a point near the surface by Newton's method from the parameters `(u, v)`, which should be a foot of a
    /// point close by: with no search over the patch, and so no proof that it's the nearest. For walking a point onto
    /// the surface from somewhere close, where what it ends at gets checked. Gives nothing where Newton doesn't settle
    /// inside the domain, on a moved surface, or near a pole, for a search to do instead.
    pub fn foot_from(&self, p: Vec3, u: f64, v: f64) -> Option<PatchFoot> {
        if self.offset != 0.0 {
            return None;
        }
        self.unmoved_foot_from(p, u, v)
    }

    /// The same for a point that's on the surface, moved or not, to within `TOL`, or nothing. A point on a moved one is the
    /// offset away from the unmoved one, straight above its foot there, and that's where Newton's method takes it. It only
    /// ends where the unmoved surface curves away less than that far off, and anything nearer to the point than this foot
    /// would have the moved surface run through itself. Past a side of a moved surface it's nothing too, and on any moved
    /// surface unless that way of measuring is chosen.
    pub(crate) fn foot_on(&self, p: Vec3, u: f64, v: f64) -> Option<PatchFoot> {
        if self.offset != 0.0 && crate::measuring::now() == Measuring::AsBefore {
            return None;
        }
        let foot = self.unmoved_foot_from(p, u, v)?;
        let foot = if self.offset == 0.0 { foot } else { self.moved_foot(p, foot) };
        (foot.distance < TOL).then_some(foot)
    }

    fn unmoved_foot_from(&self, p: Vec3, u: f64, v: f64) -> Option<PatchFoot> {
        let ((u0, u1), (v0, v1)) = self.domain();
        let (mut u, mut v) = (u.clamp(u0, u1), v.clamp(v0, v1));
        for _ in 0..24 {
            let (cell, s, t) = self.cell_at(u, v);
            let q = cell.local(s, t);
            let r = q.p - p;
            let (g1, g2) = (r.dot(q.ds), r.dot(q.dt));
            let (a, b, d) = (q.ds.dot(q.ds) + r.dot(q.dss), q.ds.dot(q.dt) + r.dot(q.dst), q.dt.dot(q.dt) + r.dot(q.dtt));
            let det = a * d - b * b;
            if det <= 0.0 || !det.is_finite() || a <= 0.0 {
                return None;
            }
            let (du, dv) = (cell.u.1 - cell.u.0, cell.v.1 - cell.v.0);
            let (dx, dy) = ((d * g1 - b * g2) / det, (a * g2 - b * g1) / det);
            let (mut nu, mut nv) = (u - dx * du, v - dy * dv);
            // Held to a side of the domain, it goes on along that side only. Where the nearest point is on the boundary, a
            // point off to one side is measured by its height over the tangent plane there, as `search` does.
            let (held_u, held_v) = (nu < u0 || nu > u1, nv < v0 || nv > v1);
            if held_u && !held_v {
                nu = nu.clamp(u0, u1);
                nv = (v - g2 / d * dv).clamp(v0, v1);
            } else if held_v && !held_u {
                nv = nv.clamp(v0, v1);
                nu = (u - g1 / a * du).clamp(u0, u1);
            } else if held_u && held_v {
                (nu, nv) = (nu.clamp(u0, u1), nv.clamp(v0, v1));
            }
            let moved = (nu - u).abs() / (u1 - u0) + (nv - v).abs() / (v1 - v0);
            (u, v) = (nu, nv);
            if moved < 1e-12 {
                let (at, normal) = self.point_and_normal(u, v);
                if self.base_at_pole(at) {
                    return None;
                }
                let r = p - at;
                // A foot has the point straight off the surface, or else it's at a side, off to one side of it.
                let boundary = (r - normal * r.dot(normal)).norm() > 1e-9 * (1.0 + r.norm());
                let at_side = u == u0 || u == u1 || v == v0 || v == v1;
                if boundary && !at_side {
                    return None;
                }
                return Some(PatchFoot { u, v, at, normal, distance: r.norm(), boundary });
            }
        }
        None
    }

    /// The normal at a chart position in the domain.
    pub fn normal_at_chart(&self, uv: Vec2) -> Vec3 {
        let ((u0, u1), (v0, v1)) = self.domain();
        self.normal_at((uv.x / self.scale.0).clamp(u0, u1), (uv.y / self.scale.1).clamp(v0, v1))
    }

    /// How many Gauss points integrate one chart direction of a flux or area exactly, or nearly.
    pub fn quadrature_points(&self) -> usize {
        if self.is_polynomial() && self.offset == 0.0 {
            // A flux density is a polynomial of three times the degree here, and an n-point rule is exact to 2n - 1.
            (3 * self.degree.0 + 2) / 2 + 1
        } else {
            16
        }
    }

    /// Chart position: `u` and `v` in units that keep 3D distance at or below chart distance. Past the
    /// boundary, by the tangent plane.
    pub fn to_chart(&self, p: Vec3) -> Vec2 {
        self.to_chart_at(p, &self.foot(p))
    }

    /// The same for a point whose foot is known.
    pub(crate) fn to_chart_at(&self, p: Vec3, foot: &PatchFoot) -> Vec2 {
        let (mut u, mut v) = (foot.u, foot.v);
        if foot.boundary {
            let r = p - foot.at;
            let (wu, wv) = self.carries_on(u, v);
            let (e, f, g) = (wu.dot(wu), wu.dot(wv), wv.dot(wv));
            let (a, b) = (r.dot(wu), r.dot(wv));
            // At a pole a side is all one place, and there's only the other way to go.
            match self.vanished(e, g) {
                (false, false) => {
                    let det = e * g - f * f;
                    u += (a * g - b * f) / det;
                    v += (e * b - f * a) / det;
                }
                (true, false) => v += b / g,
                (false, true) => u += a / e,
                (true, true) => {}
            }
        }
        v2(u * self.scale.0, v * self.scale.1)
    }

    /// The ways straight out of a side where `u` is held and of one where `v` is, in the tangent plane at a point: what's
    /// left of each slope square to the other. They're the unmoved surface's, as that's whose nearest point says where on a
    /// moved one a point is.
    pub(crate) fn ways_out(&self, u: f64, v: f64) -> (Vec3, Vec3) {
        let (du, dv) = self.base_derivs(u, v);
        let (e, f, g) = (du.dot(du), du.dot(dv), dv.dot(dv));
        let (no_u, no_v) = self.vanished(e, g);
        (if no_v { du } else { du - dv * (f / g) }, if no_u { dv } else { dv - du * (f / e) })
    }

    /// The ways the surface carries on past a side where `u` is held and one where `v` is. An unmoved one goes on along its own
    /// slopes, so that its chart runs smoothly over the side, which an edge traced along that side needs. A moved one goes
    /// straight out, as its points are found from the unmoved one's nearest.
    fn carries_on(&self, u: f64, v: f64) -> (Vec3, Vec3) {
        if self.offset() == 0.0 {
            let (_, du, dv) = self.derivs(u, v);
            (du, dv)
        } else {
            self.ways_out(u, v)
        }
    }

    /// Whether a slope along `u` or `v`, given squared, is nothing next to the other but rounding, as at a pole, where it
    /// has no direction.
    fn vanished(&self, along_u: f64, along_v: f64) -> (bool, bool) {
        let ((u0, u1), (v0, v1)) = self.domain();
        let (e, g) = (along_u * (u1 - u0) * (u1 - u0), along_v * (v1 - v0) * (v1 - v0));
        (e <= 1e-20 * g, g <= 1e-20 * e)
    }

    /// The point at a chart position and its derivatives along chart x and y. Past the boundary the surface
    /// carries on along its tangent plane there, the way `carries_on` says. A moved one goes square to the side it's past, so
    /// that a point's nearest point on the patch is the one it carries on from. Past a corner, that's any mix of the two ways.
    pub fn from_chart(&self, uv: Vec2) -> (Vec3, Vec3, Vec3) {
        let ((u0, u1), (v0, v1)) = self.domain();
        let (u, v) = (uv.x / self.scale.0, uv.y / self.scale.1);
        let (cu, cv) = (u.clamp(u0, u1), v.clamp(v0, v1));
        let (q, du, dv) = self.derivs(cu, cv);
        let (over_u, over_v) = (u - cu, v - cv);
        if over_u == 0.0 && over_v == 0.0 {
            return (q, du / self.scale.0, dv / self.scale.1);
        }
        let (wu, wv) = self.carries_on(cu, cv);
        let at = q + wu * over_u + wv * over_v;
        // Past one side, the way it carries on turns as you go along that side, which is a real part of the surface's slope
        // there. Past a corner, the tangent plane is flat.
        let (mut along_u, mut along_v) = (wu, wv);
        if over_u == 0.0 {
            let h = 1e-5 * (u1 - u0);
            let (a, b) = ((cu - h).max(u0), (cu + h).min(u1));
            along_u = du + (self.carries_on(b, cv).1 - self.carries_on(a, cv).1) / (b - a) * over_v;
        } else if over_v == 0.0 {
            let h = 1e-5 * (v1 - v0);
            let (a, b) = ((cv - h).max(v0), (cv + h).min(v1));
            along_v = dv + (self.carries_on(cu, b).0 - self.carries_on(cu, a).0) / (b - a) * over_u;
        }
        (at, along_u / self.scale.0, along_v / self.scale.1)
    }

    /// What `from_chart` needs to know about a chart position's x, or its y, on its own. Nothing past the boundary or on a
    /// moved surface, where the two don't come apart.
    pub(crate) fn chart_place(&self, x: f64, is_x: bool) -> Option<ChartPlace> {
        let (domain, breaks, scale, degree) = if is_x {
            (self.domain().0, &self.breaks.0, self.scale.0, self.degree.0)
        } else {
            (self.domain().1, &self.breaks.1, self.scale.1, self.degree.1)
        };
        let u = x / scale;
        if self.offset != 0.0 || u - u.clamp(domain.0, domain.1) != 0.0 {
            return None;
        }
        let u = u.clamp(domain.0, domain.1);
        let cell = breaks.partition_point(|b| *b <= u).clamp(1, breaks.len() - 1) - 1;
        let width = breaks[cell + 1] - breaks[cell];
        Some(ChartPlace { cell, width, basis: bernstein_first(degree, (u - breaks[cell]) / width) })
    }

    /// `from_chart` of the position with this x and this y, to the last bit. A sum over a grid of positions saves working each
    /// row's and each column's share out again.
    pub(crate) fn from_places(&self, x: &ChartPlace, y: &ChartPlace) -> (Vec3, Vec3, Vec3) {
        let (q, ds, dt) = self.cells[x.cell * (self.breaks.1.len() - 1) + y.cell].first_by(&x.basis, &y.basis);
        (q, ds / x.width / self.scale.0, dt / y.width / self.scale.1)
    }

    /// The knots strictly inside the range, along `u` and along `v`.
    pub fn interior_knots(&self) -> [&[f64]; 2] {
        let inner = |list: &'_ Vec<f64>| -> std::ops::Range<usize> { 1..list.len() - 1 };
        [&self.breaks.0[inner(&self.breaks.0)], &self.breaks.1[inner(&self.breaks.1)]]
    }

    /// Whether a point, in the patch's own coordinates, is inside the box of any of its cells, with this much room.
    pub fn boxes_hold(&self, p: Vec3, room: f64) -> bool {
        let room = room + self.offset.abs();
        self.cells.iter().any(|c| p.x >= c.lo.x - room && p.x <= c.hi.x + room && p.y >= c.lo.y - room && p.y <= c.hi.y + room && p.z >= c.lo.z - room && p.z <= c.hi.z + room)
    }

    /// The stretches of a ray, in the patch's own coordinates, that pass through the boxes of its cells, in order and
    /// apart. A long face's cells can leave most of a ray with nothing to search.
    pub fn ray_spans(&self, p: Vec3, d: Vec3, room: f64) -> Vec<(f64, f64)> {
        let room = room + self.offset.abs();
        let mut spans: Vec<(f64, f64)> = Vec::new();
        for c in &self.cells {
            let (mut enter, mut leave) = (f64::NEG_INFINITY, f64::INFINITY);
            let mut hit = true;
            for (o, v, lo, hi) in [(p.x, d.x, c.lo.x - room, c.hi.x + room), (p.y, d.y, c.lo.y - room, c.hi.y + room), (p.z, d.z, c.lo.z - room, c.hi.z + room)] {
                if v.abs() < 1e-300 {
                    if o < lo || o > hi {
                        hit = false;
                        break;
                    }
                } else {
                    let (a, b) = ((lo - o) / v, (hi - o) / v);
                    enter = enter.max(a.min(b));
                    leave = leave.min(a.max(b));
                }
            }
            if hit && enter <= leave {
                spans.push((enter, leave));
            }
        }
        merged_spans(spans)
    }

    /// Where a ray from `p` along the unit vector `d`, in the patch's own coordinates, crosses this surface, by distance. It's
    /// the same kind of problem as the closest point, and certified the same way: two planes through the ray meet the
    /// surface where two polynomials vanish together, so a box with either one of one sign has no crossing, and a box whose
    /// Jacobian is regular has at most one, which Newton finds. `None` means it can't tell here, as where a ray runs along the
    /// surface or through a pole, and then a different ray will do. A moved surface isn't a polynomial, and also gets `None`.
    pub fn ray_crossings(&self, p: Vec3, d: Vec3, reach: f64) -> Option<Vec<f64>> {
        if self.offset != 0.0 {
            return None;
        }
        const DEPTH: u32 = 22;
        let e1 = d.any_perpendicular().normalized();
        let e2 = d.cross(e1);
        let mut found: Vec<f64> = Vec::new();
        for cell in &self.cells {
            // A quick look at the cell's box first.
            let (mut enter, mut leave) = (0.0f64, reach);
            let mut hit = true;
            for (o, v, lo, hi) in [(p.x, d.x, cell.lo.x, cell.hi.x), (p.y, d.y, cell.lo.y, cell.hi.y), (p.z, d.z, cell.lo.z, cell.hi.z)] {
                if v.abs() < 1e-300 {
                    if o < lo - TOL || o > hi + TOL {
                        hit = false;
                        break;
                    }
                } else {
                    let (a, b) = ((lo - TOL - o) / v, (hi + TOL - o) / v);
                    enter = enter.max(a.min(b));
                    leave = leave.min(a.max(b));
                }
            }
            if !hit || enter > leave {
                continue;
            }
            let shape = (cell.m + 1, cell.n + 1);
            let grid = |e: Vec3| Grid { r: shape.0, c: shape.1, a: cell.h.iter().map(|q| (q.a - p * q.w).dot(e)).collect() };
            let mut stack = vec![((0.0f64, 1.0f64), (0.0f64, 1.0f64), grid(e1), grid(e2), 0u32)];
            while let Some(((s0, s1), (t0, t1), g1, g2, depth)) = stack.pop() {
                if g1.view().one_sign() || g2.view().one_sign() {
                    continue;
                }
                let slopes = Slopes::of(g1.view(), g2.view());
                if slopes.no_root(|| (g1.view().center_value(), g2.view().center_value())) {
                    continue;
                }
                if slopes.regular() {
                    if let Some((s, t)) = cell.crossing(p, e1, e2, (s0 + s1) / 2.0, (t0 + t1) / 2.0) {
                        // Past the box isn't this box's to report, as that's a neighbour's root, if it's anyone's.
                        const EDGE: f64 = 1e-11;
                        if s >= s0 - EDGE && s <= s1 + EDGE && t >= t0 - EDGE && t <= t1 + EDGE {
                            let along = (cell.point(s, t) - p).dot(d);
                            if along >= 0.0 && along <= reach {
                                found.push(along);
                            }
                        }
                        continue;
                    }
                }
                if depth >= DEPTH {
                    return None;
                }
                let along_t = cell.speed.1 * (t1 - t0) > cell.speed.0 * (s1 - s0);
                let ((a0, a1), (b0, b1)) = (g1.halves(along_t), g2.halves(along_t));
                if along_t {
                    let m = (t0 + t1) / 2.0;
                    stack.push(((s0, s1), (t0, m), a0, b0, depth + 1));
                    stack.push(((s0, s1), (m, t1), a1, b1, depth + 1));
                } else {
                    let m = (s0 + s1) / 2.0;
                    stack.push(((s0, m), (t0, t1), a0, b0, depth + 1));
                    stack.push(((m, s1), (t0, t1), a1, b1, depth + 1));
                }
            }
        }
        // A crossing right on a line between two boxes or cells gets reported from both.
        found.sort_by(f64::total_cmp);
        found.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        Some(found)
    }

    /// The stretches of a curve's range whose points could be in the box of one of this patch's cells, with this much room.
    /// `at` gives a point of the curve in the patch's own coordinates, and `speed` bounds how fast it moves there.
    pub fn curve_spans(&self, at: &dyn Fn(f64) -> Vec3, t0: f64, t1: f64, speed: f64, room: f64) -> Vec<(f64, f64)> {
        const PIECES: usize = 48;
        let room = room + self.offset.abs();
        let step = (t1 - t0) / PIECES as f64;
        let reach = speed * step / 2.0 + room;
        let mut spans: Vec<(f64, f64)> = Vec::new();
        for k in 0..PIECES {
            let (a, b) = (t0 + step * k as f64, t0 + step * (k + 1) as f64);
            let m = at((a + b) / 2.0);
            let near = self.cells.iter().any(|c| box_distance(m, c.lo, c.hi) <= reach);
            if near {
                spans.push((a, b));
            }
        }
        merged_spans(spans)
    }

    /// The chart position of these parameters.
    pub fn chart_of(&self, u: f64, v: f64) -> Vec2 {
        v2(u * self.scale.0, v * self.scale.1)
    }

    /// The parameters at a chart position.
    pub fn parameters_at(&self, uv: Vec2) -> (f64, f64) {
        (uv.x / self.scale.0, uv.y / self.scale.1)
    }

    /// The chart x positions of the knots, where a smooth rule of integration has to stop.
    pub fn chart_breaks_x(&self) -> Vec<f64> {
        self.breaks.0.iter().map(|u| u * self.scale.0).collect()
    }

    pub fn chart_breaks_y(&self) -> Vec<f64> {
        self.breaks.1.iter().map(|v| v * self.scale.1).collect()
    }

    /// Whether a whole side of the surface is one point.
    pub fn has_poles(&self) -> bool {
        !self.poles.is_empty()
    }
}

/// Sorted, with any that touch or overlap made one.
fn merged_spans(mut spans: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    spans.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(spans.len());
    for s in spans {
        match out.last_mut() {
            Some(last) if s.0 <= last.1 => last.1 = last.1.max(s.1),
            _ => out.push(s),
        }
    }
    out
}

fn consider(cell: &BezierCell, s: f64, t: f64, p: Vec3, best: &mut (f64, f64, f64)) -> f64 {
    consider_at(cell, cell.point(s, t), s, t, p, best)
}

/// The same for a place whose point is known already, as `BezierCell::point` works it out.
fn consider_at(cell: &BezierCell, at: Vec3, s: f64, t: f64, p: Vec3, best: &mut (f64, f64, f64)) -> f64 {
    let d = at.dist(p);
    if d < best.0 {
        *best = (d, cell.u.0 + (cell.u.1 - cell.u.0) * s, cell.v.0 + (cell.v.1 - cell.v.0) * t);
    }
    d
}

/// Control points and knots for an interpolation through values at these parameters: cubic where there are
/// enough, and with knots by averaging, as `Spline::through` does.
pub(crate) fn interpolation_knots(params: &[f64]) -> (usize, Vec<f64>) {
    let n = params.len();
    let degree = 3.min(n - 1);
    let mut knots = vec![params[0]; degree + 1];
    for j in 1..n - degree {
        let sum: f64 = params[j..j + degree].iter().sum();
        knots.push(sum / degree as f64);
    }
    knots.extend(vec![params[n - 1]; degree + 1]);
    (degree, knots)
}

/// Solves for the control points of interpolations through many lines of values at one set of parameters. The
/// matrix is banded and totally positive, so elimination needs no pivoting and each line costs little.
pub(crate) struct Collocation {
    n: usize,
    band: usize,
    rows: Vec<Vec<f64>>,
    multipliers: Vec<Vec<f64>>,
}

impl Collocation {
    pub(crate) fn new(params: &[f64], degree: usize, knots: &[f64]) -> Option<Collocation> {
        let n = params.len();
        let band = degree;
        let mut rows = vec![vec![0.0; 2 * band + 1]; n];
        for (k, row) in rows.iter_mut().enumerate() {
            let span = find_knot_span(knots, degree, params[k], n);
            for (b, value) in basis_functions(knots, degree, span, params[k]).iter().enumerate() {
                let column = span - degree + b;
                row[column + band - k] = *value;
            }
        }
        let mut multipliers = vec![vec![0.0; band]; n];
        for k in 0..n {
            let pivot = rows[k][band];
            if pivot.abs() < 1e-14 {
                return None;
            }
            for below in k + 1..(k + band + 1).min(n) {
                let offset = below - k;
                let f = rows[below][band - offset] / pivot;
                multipliers[k][offset - 1] = f;
                if f != 0.0 {
                    for c in 0..=band {
                        let value = rows[k][band + c];
                        rows[below][band - offset + c] -= f * value;
                    }
                }
            }
        }
        Some(Collocation { n, band, rows, multipliers })
    }

    pub(crate) fn solve(&self, values: &[Hom]) -> Vec<Hom> {
        let (n, band) = (self.n, self.band);
        let mut rhs = values.to_vec();
        for k in 0..n {
            for below in k + 1..(k + band + 1).min(n) {
                let f = self.multipliers[k][below - k - 1];
                let q = rhs[k];
                rhs[below].a -= q.a * f;
                rhs[below].w -= q.w * f;
            }
        }
        let mut out = vec![Hom::ZERO; n];
        for k in (0..n).rev() {
            let mut sum = rhs[k];
            for c in 1..=band {
                if k + c < n {
                    sum.a -= out[k + c].a * self.rows[k][band + c];
                    sum.w -= out[k + c].w * self.rows[k][band + c];
                }
            }
            let d = self.rows[k][band];
            out[k] = Hom { a: sum.a / d, w: sum.w / d };
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::spline::binomial;

    /// A bicubic B-spline over a wavy height field, with several knot intervals each way.
    fn wavy() -> Patch {
        let (nu, nv) = (6, 5);
        let mut points = Vec::new();
        for i in 0..nu {
            for j in 0..nv {
                let (x, y) = (i as f64 * 8.0, j as f64 * 8.0);
                points.push(v3(x, y, 3.0 * (x * 0.31).sin() + 2.0 * (y * 0.4 + x * 0.1).cos()));
            }
        }
        let weights = vec![1.0; nu * nv];
        let knots_u = vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.5, 4.0, 4.0, 4.0, 4.0];
        let knots_v = vec![0.0, 0.0, 0.0, 0.0, 1.5, 3.0, 3.0, 3.0, 3.0];
        Patch::new((3, 3), (knots_u, knots_v), (nu, nv), points, weights).unwrap()
    }

    /// The same shape with uneven weights.
    fn wavy_rational() -> Patch {
        let p = wavy();
        let weights: Vec<f64> = (0..p.points.len()).map(|k| 1.0 + 0.7 * ((k as f64) * 1.3).sin().abs()).collect();
        Patch::new(p.degree, p.knots.clone(), p.count, p.points.clone(), weights).unwrap()
    }

    /// An exact piece of a torus, as a product of two rational quadratic arcs: major radius `r` over a
    /// quarter turn around z, minor radius `a` over a quarter turn around the tube.
    fn torus_piece(r: f64, a: f64) -> Patch {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        // The tube section's control points, as distance from the axis and height.
        let tube = [(r + a, 0.0, 1.0), (r + a, a, w), (r, a, 1.0)];
        // The sweep's control points on the unit circle.
        let sweep = [(1.0, 0.0, 1.0), (1.0, 1.0, w), (0.0, 1.0, 1.0)];
        let (mut points, mut weights) = (Vec::new(), Vec::new());
        // u runs around the axis and v around the tube, which puts the normal outward from the tube.
        for &(x, y, wb) in &sweep {
            for &(rho, h, wa) in &tube {
                points.push(v3(rho * x, rho * y, h));
                weights.push(wa * wb);
            }
        }
        let knots = vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0];
        Patch::new((2, 2), (knots.clone(), knots), (3, 3), points, weights).unwrap()
    }

    /// De Boor's algorithm over both directions, written apart from the Bezier cells, so that it checks them.
    fn de_boor(p: &Patch, u: f64, v: f64) -> Vec3 {
        let (nu, nv) = p.count;
        let (du, dv) = p.degree;
        let (su, sv) = (find_knot_span(&p.knots.0, du, u, nu), find_knot_span(&p.knots.1, dv, v, nv));
        let (bu, bv) = (basis_functions(&p.knots.0, du, su, u), basis_functions(&p.knots.1, dv, sv, v));
        let (mut a, mut w) = (Vec3::ZERO, 0.0);
        for (i, x) in bu.iter().enumerate() {
            for (j, y) in bv.iter().enumerate() {
                let k = (su - du + i) * nv + sv - dv + j;
                let f = x * y * p.weights[k];
                a += p.points[k] * f;
                w += f;
            }
        }
        a / w
    }

    /// The true nearest point by brute force, without any of the search: a fine grid, then a shrinking one.
    fn brute(p: &Patch, q: Vec3) -> f64 {
        let ((u0, u1), (v0, v1)) = p.domain();
        let mut best = (f64::INFINITY, u0, v0);
        let n = 240;
        for i in 0..=n {
            for j in 0..=n {
                let (u, v) = (u0 + (u1 - u0) * i as f64 / n as f64, v0 + (v1 - v0) * j as f64 / n as f64);
                let d = de_boor(p, u, v).dist(q);
                if d < best.0 {
                    best = (d, u, v);
                }
            }
        }
        let (mut hu, mut hv) = ((u1 - u0) / n as f64, (v1 - v0) / n as f64);
        for _ in 0..40 {
            let (cu, cv) = (best.1, best.2);
            for i in -3i32..=3 {
                for j in -3i32..=3 {
                    let (u, v) = ((cu + hu * i as f64).clamp(u0, u1), (cv + hv * j as f64).clamp(v0, v1));
                    let d = de_boor(p, u, v).dist(q);
                    if d < best.0 {
                        best = (d, u, v);
                    }
                }
            }
            hu *= 0.5;
            hv *= 0.5;
        }
        best.0
    }

    #[test]
    fn the_bezier_cells_are_the_same_surface_as_the_b_spline() {
        for p in [wavy(), wavy_rational()] {
            let ((u0, u1), (v0, v1)) = p.domain();
            for i in 0..=23 {
                for j in 0..=19 {
                    let (u, v) = (u0 + (u1 - u0) * i as f64 / 23.0, v0 + (v1 - v0) * j as f64 / 19.0);
                    assert!(p.eval(u, v).dist(de_boor(&p, u, v)) < 1e-11, "{u} {v}");
                }
            }
        }
    }

    #[test]
    fn derivatives_match_differences() {
        let p = wavy_rational();
        let cell = &p.cells[3];
        let h = 1e-5;
        for (s, t) in [(0.3, 0.2), (0.77, 0.5), (0.1, 0.9)] {
            let q = cell.local(s, t);
            let a = cell.local(s + h, t);
            let b = cell.local(s, t + h);
            let (m, n) = (cell.local(s - h, t), cell.local(s, t - h));
            assert!((q.ds - (a.p - m.p) / (2.0 * h)).norm() < 1e-6);
            assert!((q.dt - (b.p - n.p) / (2.0 * h)).norm() < 1e-6);
            assert!((q.dss - (a.ds - m.ds) / (2.0 * h)).norm() < 1e-5);
            assert!((q.dst - (a.dt - m.dt) / (2.0 * h)).norm() < 1e-5);
            assert!((q.dtt - (b.dt - n.dt) / (2.0 * h)).norm() < 1e-5);
        }
    }

    #[test]
    fn the_stationary_polynomials_are_what_they_say() {
        // Evaluated directly, each should be (S - p) . S_s, up to a positive power of the weight.
        let p = wavy_rational();
        let cell = &p.cells[1];
        let poly = cell.stationary();
        let q = v3(7.0, 3.0, 5.0);
        let (s, t) = (0.37, 0.61);
        let value = |c: &[f64], v: &[Vec3], (r, n): (usize, usize)| {
            let (bs, _) = (basis(r - 1, s), 0);
            let bt = basis(n - 1, t);
            let mut sum = 0.0;
            for i in 0..r {
                for j in 0..n {
                    sum += (c[i * n + j] - q.dot(v[i * n + j])) * bs[i] * bt[j];
                }
            }
            sum
        };
        let local = cell.local(s, t);
        let w: f64 = {
            let (bs, bt) = (basis(cell.m, s), basis(cell.n, t));
            (0..=cell.m).flat_map(|i| (0..=cell.n).map(move |j| (i, j))).map(|(i, j)| cell.h[i * (cell.n + 1) + j].w * bs[i] * bt[j]).sum()
        };
        let expected_s = (local.p - q).dot(local.ds) * w * w * w;
        let expected_t = (local.p - q).dot(local.dt) * w * w * w;
        assert!((value(&poly.cs, &poly.vs, poly.s) - expected_s).abs() < 1e-8 * expected_s.abs().max(1.0));
        assert!((value(&poly.ct, &poly.vt, poly.t) - expected_t).abs() < 1e-8 * expected_t.abs().max(1.0));
    }

    fn basis(degree: usize, s: f64) -> Vec<f64> {
        (0..=degree).map(|i| binomial(degree, i) * s.powi(i as i32) * (1.0 - s).powi((degree - i) as i32)).collect()
    }

    #[test]
    fn a_grid_halves_into_the_same_polynomial() {
        let g: Grid = Grid { r: 3, c: 4, a: (0..12).map(|k| ((k * k) as f64 * 0.37).sin()).collect() };
        let value = |g: &Grid, s: f64, t: f64| {
            let (bs, bt) = (basis(g.r - 1, s), basis(g.c - 1, t));
            let mut sum = 0.0;
            for i in 0..g.r {
                for j in 0..g.c {
                    sum += g.a[i * g.c + j] * bs[i] * bt[j];
                }
            }
            sum
        };
        let (a, b) = g.clone().halves(false);
        let (c, d) = g.clone().halves(true);
        for (s, t) in [(0.2, 0.3), (0.7, 0.9), (0.45, 0.05)] {
            assert!((value(&a, s, t) - value(&g, s / 2.0, t)).abs() < 1e-12);
            assert!((value(&b, s, t) - value(&g, 0.5 + s / 2.0, t)).abs() < 1e-12);
            assert!((value(&c, s, t) - value(&g, s, t / 2.0)).abs() < 1e-12);
            assert!((value(&d, s, t) - value(&g, s, 0.5 + t / 2.0)).abs() < 1e-12);
        }
    }

    #[test]
    fn a_point_on_the_surface_is_at_distance_zero_wherever_the_search_halves() {
        for p in [wavy(), wavy_rational()] {
            let ((u0, u1), (v0, v1)) = p.domain();
            for i in 0..=32 {
                for j in 0..=32 {
                    let q = p.eval(u0 + (u1 - u0) * i as f64 / 32.0, v0 + (v1 - v0) * j as f64 / 32.0);
                    let d = p.foot(q).distance;
                    assert!(d < 1e-10, "{d} off at {i}, {j}");
                    assert!(p.signed_distance(q).abs() < 1e-10);
                }
            }
        }
    }

    #[test]
    fn the_closest_point_agrees_with_brute_force() {
        let mut rng = Rng::new(11);
        for p in [wavy(), wavy_rational()] {
            let (lo, hi) = p.bounds();
            let mid = (lo + hi) * 0.5;
            for _ in 0..50 {
                let q = mid + v3((hi.x - lo.x) * rng.range(-0.8, 0.8), (hi.y - lo.y) * rng.range(-0.8, 0.8), rng.range(-14.0, 14.0));
                let (got, want) = (p.foot(q).distance, brute(&p, q));
                assert!((got - want).abs() < 1e-6, "{q:?}: found {got}, brute force {want}");
            }
        }
    }

    #[test]
    fn the_closest_point_is_right_when_a_point_is_near_the_surface_too() {
        // These are the queries where boxes beside the answer get ruled out in one step, so they're the ones
        // that would show a box wrongly discarded.
        let mut rng = Rng::new(21);
        for p in [wavy(), wavy_rational(), torus_piece(20.0, 5.0)] {
            let ((u0, u1), (v0, v1)) = p.domain();
            for _ in 0..80 {
                let on = p.eval(rng.range(u0, u1), rng.range(v0, v1));
                let q = on + rng.unit_vector() * rng.range(0.0, 0.05) * if rng.int(0, 1) == 0 { 1.0 } else { 0.02 };
                let (got, want) = (p.foot(q).distance, brute(&p, q));
                assert!((got - want).abs() < 1e-7, "{q:?}: found {got}, brute force {want}");
            }
        }
    }

    #[test]
    fn a_torus_written_as_a_patch_has_a_torus_distance() {
        let (r, a) = (20.0, 5.0);
        let p = torus_piece(r, a);
        let torus = crate::surface::Surface::Torus { frame: Frame::WORLD, major: r, minor: a };
        let mut rng = Rng::new(5);
        let mut interior = 0;
        for _ in 0..400 {
            // Around the quarter of the torus the patch covers.
            let (phi, theta, off) = (rng.range(0.0, 1.0) * PI / 2.0, rng.range(0.0, 1.0) * PI / 2.0, rng.range(-3.0, 3.0));
            let rho = r + (a + off) * theta.cos();
            let q = v3(rho * phi.cos(), rho * phi.sin(), (a + off) * theta.sin());
            let foot = p.foot(q);
            if foot.boundary {
                continue;
            }
            interior += 1;
            assert!((p.signed_distance(q) - torus.sdf(q)).abs() < 1e-9, "{q:?}");
            assert!(p.normal(q).dist(torus.normal(q)) < 1e-9);
            let on = foot.at;
            assert!(torus.sdf(on).abs() < 1e-11);
        }
        assert!(interior > 300, "{interior}");
    }

    #[test]
    fn the_value_never_overstates_the_distance_to_the_patch() {
        let mut rng = Rng::new(3);
        for p in [wavy(), wavy_rational(), torus_piece(20.0, 5.0)] {
            let (lo, hi) = p.bounds();
            let size = lo.dist(hi);
            for _ in 0..40 {
                let q = (lo + hi) * 0.5 + rng.unit_vector() * rng.range(0.0, size);
                let g = p.signed_distance(q);
                assert!(g.abs() <= brute(&p, q) + 1e-6, "{q:?}");
            }
        }
    }

    #[test]
    fn the_value_changes_no_faster_than_the_point_moves_near_the_surface() {
        // With a gentle surface this holds everywhere. Past the boundary it's the height above a tangent plane
        // that twists along the edge, so it gets a little room, and faces are never out there.
        let mut rng = Rng::new(8);
        let p = wavy();
        let (lo, hi) = p.bounds();
        for _ in 0..3000 {
            let a = (lo + hi) * 0.5 + v3((hi.x - lo.x) * rng.range(-0.45, 0.45), (hi.y - lo.y) * rng.range(-0.45, 0.45), rng.range(-2.0, 2.0));
            let b = a + rng.unit_vector() * rng.range(0.0, 1.5);
            let (ga, gb) = (p.signed_distance(a), p.signed_distance(b));
            assert!((ga - gb).abs() <= a.dist(b) * 1.001 + 1e-9, "{a:?} {b:?}: {ga} {gb}");
        }
    }

    #[test]
    fn a_point_over_a_slight_crease_is_over_the_patch() {
        // Two flat pieces that meet at y = 1, the second going down by 4 millionths, as pieces of a fitted patch can.
        let rows = [(0.0, 0.0), (1.0, 0.0), (2.0, -4e-6)];
        let points = rows.iter().flat_map(|&(y, z)| [v3(0.0, y, z), v3(1.0, y, z)]).collect::<Vec<_>>();
        let by_v = Patch::new((1, 1), (vec![0.0, 0.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 2.0, 2.0]), (2, 3), {
            // They're listed along v first.
            (0..2).flat_map(|i| (0..3).map(move |j| i + 2 * j)).map(|k| points[k]).collect()
        }, vec![1.0; 6]).unwrap();
        // Straight off the line where they meet, and so past the end of both pieces.
        let over = v3(0.5, 1.0 + 3e-6, 1.5);
        let foot = by_v.foot(over);
        assert!(foot.boundary && by_v.holds_foot(&foot), "{foot:?}");
        // Off to the side it isn't over the patch.
        let beside = by_v.foot(v3(0.5, 2.5, 1.5));
        assert!(!by_v.holds_foot(&beside), "{beside:?}");
    }

    #[test]
    fn the_surface_carries_on_smoothly_past_its_boundary() {
        // Walking straight along a tangent plane out of the patch, the value stays near zero and has no jump.
        let p = wavy();
        let ((_, u1), (v0, v1)) = p.domain();
        let v = (v0 + v1) / 2.0;
        let (at, du, dv) = p.derivs(u1, v);
        let n = du.cross(dv).normalized();
        let conormal = dv.cross(n).normalized();
        let out = if conormal.dot(du) > 0.0 { conormal } else { -conormal };
        let at_step = |step: f64| p.signed_distance(at + out * step + n * 0.25);
        assert!((at_step(0.0) - 0.25).abs() < 1e-9);
        // Each small step changes it by no more than the step, so there's no jump where the foot reaches the edge.
        for k in 0..100 {
            let (a, b) = (0.01 * k as f64, 0.01 * (k + 1) as f64);
            assert!((at_step(b) - at_step(a)).abs() <= 0.01 * 1.01, "{a}: {} then {}", at_step(a), at_step(b));
        }
        // And it stays close to the height it started at, as the tangent plane changes along the edge.
        assert!((at_step(1.0) - 0.25).abs() < 0.1, "{}", at_step(1.0));
    }

    #[test]
    fn the_chart_never_understates_distance_and_comes_back() {
        let mut rng = Rng::new(4);
        for p in [wavy(), wavy_rational(), torus_piece(20.0, 5.0)] {
            let ((u0, u1), (v0, v1)) = p.domain();
            for _ in 0..500 {
                let a = v2(rng.range(u0, u1) * p.scale.0, rng.range(v0, v1) * p.scale.1);
                let b = v2(rng.range(u0, u1) * p.scale.0, rng.range(v0, v1) * p.scale.1);
                assert!(p.from_chart(a).0.dist(p.from_chart(b).0) <= a.dist(b) * (1.0 + 1e-12));
                let back = p.to_chart(p.from_chart(a).0);
                assert!(p.from_chart(back).0.dist(p.from_chart(a).0) < 1e-8);
            }
        }
    }

    #[test]
    fn a_chart_position_by_its_places_is_the_same_to_the_last_bit() {
        let mut rng = Rng::new(31);
        for p in [wavy(), wavy_rational()] {
            let ((u0, u1), (v0, v1)) = p.domain();
            for k in 0..500 {
                // At the ends and on knots too.
                let along = |rng: &mut Rng, a: f64, b: f64, knots: &[f64]| match k % 5 {
                    0 => a,
                    1 => b,
                    2 if !knots.is_empty() => knots[k % knots.len()],
                    _ => rng.range(a, b),
                };
                let [ku, kv] = p.interior_knots();
                let at = p.chart_of(along(&mut rng, u0, u1, ku), rng.range(v0, v1));
                let at = if k % 2 == 0 { at } else { p.chart_of(rng.range(u0, u1), along(&mut rng, v0, v1, kv)) };
                // Rounding can put an end a hair past itself, and that's for `from_chart`.
                if let (Some(x), Some(y)) = (p.chart_place(at.x, true), p.chart_place(at.y, false)) {
                    assert_eq!(p.from_places(&x, &y), p.from_chart(at));
                } else {
                    assert!(k % 5 < 2, "{at:?}");
                }
            }
            assert!(p.chart_place(p.chart_of(u1 + 0.1, v0).x, true).is_none());
        }
    }

    /// What a search leaves out unseen has to be what it would have looked at for nothing, or its answers would change.
    #[test]
    fn a_search_only_passes_over_what_cannot_matter() {
        let mut rng = Rng::new(77);
        let (mut groups, mut sides) = (0, 0);
        for patch in [wavy(), wavy_rational(), torus_piece(20.0, 5.0)] {
            let center = (patch.lo + patch.hi) / 2.0;
            let size = (patch.hi - patch.lo).norm();
            for _ in 0..300 {
                let p = center + v3(rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0)) * size;
                let reach = p.dist(center) * rng.range(0.0, 1.2);
                for cell in &patch.cells {
                    let leaves = cell.leaves();
                    assert_eq!(leaves.groups.len(), leaves.len().div_ceil(IN_A_GROUP));
                    for k in 0..leaves.groups.len() {
                        if leaves.group(k, p, reach).is_empty() {
                            groups += 1;
                            assert!(leaves.iter().skip(k * IN_A_GROUP).take(IN_A_GROUP).all(|l| !l.could_be_within(p, reach)));
                        }
                    }
                    for (k, at) in cell.nine().iter().enumerate() {
                        assert_eq!(at.dist(cell.point(0.5 * (k / 3) as f64, 0.5 * (k % 3) as f64)), 0.0);
                    }
                }
                for (k, entry) in patch.sides.iter().enumerate() {
                    let Some((side, ..)) = entry else { continue };
                    if patch.side_is_beyond(k, side, p, reach) {
                        sides += 1;
                        let (a, b) = side.domain();
                        assert!(side.closest(p, a, b).1 > reach);
                    }
                }
            }
        }
        assert!(groups > 1000 && sides > 100, "{groups} {sides}");
    }

    #[test]
    fn a_reflected_patch_has_the_reflected_normal() {
        let p = wavy_rational();
        let m = p.reflected_y().unwrap();
        for (x, y, z) in [(10.0, 9.0, 1.0), (22.0, 15.0, -3.0), (31.0, 4.0, 2.0)] {
            let q = v3(x, y, z);
            let image = v3(x, -y, z);
            assert!((m.signed_distance(image) - p.signed_distance(q)).abs() < 1e-9);
            let (a, b) = (p.normal(q), m.normal(image));
            assert!(v3(a.x, -a.y, a.z).dist(b) < 1e-9);
        }
    }

    #[test]
    fn a_restricted_patch_and_an_iso_curve_are_the_same_surface() {
        for p in [wavy(), wavy_rational(), torus_piece(20.0, 5.0)] {
            let ((u0, u1), (v0, v1)) = p.domain();
            let (ua, ub) = (u0 + (u1 - u0) * 0.23, u0 + (u1 - u0) * 0.8);
            let (va, vb) = (v0 + (v1 - v0) * 0.4, v1);
            let part = p.restricted((ua, ub), (va, vb)).unwrap();
            assert_eq!(part.domain(), ((ua, ub), (va, vb)));
            for i in 0..=9 {
                for j in 0..=9 {
                    let (u, v) = (ua + (ub - ua) * i as f64 / 9.0, va + (vb - va) * j as f64 / 9.0);
                    assert!(part.eval(u, v).dist(de_boor(&p, u, v)) < 1e-10, "{u} {v}");
                }
            }
            let at_u = p.iso_curve(ua, true).unwrap();
            let at_v = p.iso_curve(va, false).unwrap();
            for k in 0..=12 {
                let f = k as f64 / 12.0;
                let (u, v) = (u0 + (u1 - u0) * f, v0 + (v1 - v0) * f);
                assert!(at_u.eval(v).dist(de_boor(&p, ua, v)) < 1e-10);
                assert!(at_v.eval(u).dist(de_boor(&p, u, va)) < 1e-10);
            }
        }
    }

    #[test]
    fn a_surface_folded_over_itself_is_refused() {
        // A sheet that runs out along x, doubles back, and runs out again, like a letter z seen from the side,
        // so its normal turns over along two narrow lines without being zero at any sample.
        let row = [(0.0, 0.0), (14.0, 0.02), (-4.0, 0.04), (10.0, 0.06)];
        let mut points = Vec::new();
        for (x, z) in row {
            for j in 0..4 {
                points.push(v3(x, j as f64 * 3.0, z));
            }
        }
        let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let error = Patch::new((3, 3), (knots.clone(), knots), (4, 4), points, vec![1.0; 16]).err().expect("refused").to_string();
        assert!(error.contains("fold"), "{error}");
    }

    /// A piece of a true cone with its apex as a pole: a quarter turn, as a rational patch.
    fn cone_piece(radius: f64, height: f64) -> Patch {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let around = [(1.0, 0.0, 1.0), (1.0, 1.0, w), (0.0, 1.0, 1.0)];
        let (mut points, mut weights) = (Vec::new(), Vec::new());
        // u around the axis and v from the rim up to the apex, where every control point is one point.
        for &(x, y, wa) in &around {
            points.push(v3(x * radius, y * radius, 0.0));
            weights.push(wa);
            points.push(v3(0.0, 0.0, height));
            weights.push(wa);
        }
        Patch::new((2, 1), (vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0]), (3, 2), points, weights).unwrap()
    }

    #[test]
    fn a_pole_is_a_point_with_a_surface_around_it() {
        let (r, h) = (8.0f64, 6.0f64);
        let p = cone_piece(r, h);
        let apex = v3(0.0, 0.0, h);
        assert!(p.at_pole(apex));
        assert!(!p.at_pole(v3(1.0, 1.0, h - 1.0)));
        // Points on it, right up to the pole, are at no distance from it.
        for v in [0.0, 0.3, 0.9, 0.999, 1.0] {
            for u in [0.1, 0.5, 0.9] {
                let q = p.eval(u, v);
                assert!(p.foot(q).distance < 1e-8, "{u} {v}");
            }
        }
        // Off it, the distance is the true cone's, and the side it's on is right.
        let cone = crate::surface::Surface::Cone { frame: Frame { origin: apex, x: -Vec3::X, y: Vec3::Y, z: -Vec3::Z }, radius: 0.0, half_angle: (r / h).atan() };
        let _ = cone;
        let slant = r.hypotenuse(h);
        let outward = v3(h / slant * std::f64::consts::FRAC_1_SQRT_2, h / slant * std::f64::consts::FRAC_1_SQRT_2, r / slant);
        for t in [0.2, 0.5, 0.8] {
            let on = p.eval(0.5, t);
            let q = on + outward * 0.05;
            assert!((p.foot(q).distance - 0.05).abs() < 1e-6, "{t}: {}", p.foot(q).distance);
            assert!(p.normal(q).dist(outward) < 1e-6 || p.normal(q).dist(-outward) < 1e-6);
        }
        // Right at the pole it still has a normal to give.
        assert!(p.normal(apex).is_finite() && (p.normal(apex).norm() - 1.0).abs() < 1e-9);
        assert!(!p.closes_up(false) && !p.closes_up(true));
    }

    #[test]
    fn interpolation_passes_through_its_values() {
        let params = [0.0, 1.0, 2.5, 3.0, 4.5];
        let (degree, knots) = interpolation_knots(&params);
        let values: Vec<Hom> = params.iter().map(|t| Hom { a: v3(t * t, t.sin(), 1.0 - t), w: 1.0 + 0.1 * t }).collect();
        let solved = Collocation::new(&params, degree, &knots).unwrap().solve(&values);
        for (k, t) in params.iter().enumerate() {
            let span = find_knot_span(&knots, degree, *t, params.len());
            let (mut a, mut w) = (Vec3::ZERO, 0.0);
            for (b, f) in basis_functions(&knots, degree, span, *t).iter().enumerate() {
                let q = solved[span - degree + b];
                a += q.a * *f;
                w += q.w * f;
            }
            assert!((a - values[k].a).norm() < 1e-11 && (w - values[k].w).abs() < 1e-11);
        }
    }

    /// Every coefficient worked out for a point, which is what the quick look at a piece's signs stands in for.
    #[test]
    fn a_quick_look_at_signs_never_says_more_than_the_coefficients() {
        let patch = wavy();
        let mut rng = Rng::new(5);
        let (mut said, mut asked) = (0, 0);
        for _ in 0..200 {
            let p = v3(rng.range(-30.0, 70.0), rng.range(-30.0, 62.0), rng.range(-40.0, 40.0));
            for cell in &patch.cells {
                let whole = cell.clearly_no_root(p);
                for leaf in cell.leaves().iter() {
                    let plain = cell.tables(&cell.leaves().whole, leaf).iter().any(|x| x.one_sign(p));
                    let quick = leaf.lean.iter().any(|l| l.one_sign(p));
                    assert!(plain || !(quick || whole));
                    asked += plain as usize;
                    said += quick as usize;
                }
            }
        }
        assert!(said * 2 > asked, "{said} of {asked}");
    }

    /// Being clearly in or out of reach means just that by the full search too, wherever the look round starts, off the sides,
    /// and also close to where many places on the surface are about as near.
    #[test]
    fn within_and_beyond_agree_with_the_full_search() {
        let patch = wavy();
        let ((u0, u1), (v0, v1)) = patch.domain();
        let mut rng = Rng::new(6);
        let (mut asked, mut within, mut beyond) = (0, 0, 0);
        for k in 0..4000 {
            let (u, v) = (rng.range(u0, u1), rng.range(v0, v1));
            let away = rng.range(-1.0, 1.0) * [1.0, 12.0, 60.0][k % 3];
            let (at, normal) = patch.point_and_normal(u, v);
            let p = at + normal * away + v3(rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), 0.0) * [1.0, 9.0][k / 7 % 2];
            let near = if k % 2 == 0 { (u, v) } else { (rng.range(u0, u1), rng.range(v0, v1)) };
            let d = patch.signed_distance(p).abs();
            for share in [0.2, 0.9, 0.999999, 1.0, 1.000001, 1.5] {
                let reach = d * share;
                asked += 1;
                match patch.reach(p, reach, near).0 {
                    Reach::Within => within += 1,
                    Reach::Beyond => beyond += 1,
                    Reach::Unclear => continue,
                }
                let says = patch.reach(p, reach, near).0;
                assert_eq!(says == Reach::Beyond, d > reach, "{p:?} is {d} away, not {says:?} {reach}");
            }
        }
        assert!(within * 10 > asked && beyond * 10 > asked, "{within} and {beyond} of {asked}");
    }

    /// On a moved surface too, a point near the last one is found from there where a full search finds it.
    #[test]
    fn a_point_on_a_moved_surface_is_found_from_one_close_by() {
        let base = wavy();
        let mut rng = Rng::new(8);
        for offset in [-0.4 * base.min_radius(), 0.0, 0.4 * base.min_radius()] {
            let patch = if offset == 0.0 { wavy() } else { base.moved_by(offset).unwrap() };
            let ((u0, u1), (v0, v1)) = patch.domain();
            let mut found = 0;
            for _ in 0..500 {
                let (u, v) = (rng.range(u0, u1), rng.range(v0, v1));
                let near = ((u + rng.range(-0.02, 0.02) * (u1 - u0)).clamp(u0, u1), (v + rng.range(-0.02, 0.02) * (v1 - v0)).clamp(v0, v1));
                let p = patch.eval(u, v);
                let foot = |p: Vec3| crate::measuring::measured(Measuring::Quick, || patch.foot_on(p, near.0, near.1));
                assert!(offset == 0.0 || patch.foot_on(p, near.0, near.1).is_none(), "only when it's chosen");
                let Some(quick) = foot(p) else { continue };
                found += 1;
                let full = patch.search(p);
                assert!((quick.u - full.u).abs() < 1e-9 * (u1 - u0) && (quick.v - full.v).abs() < 1e-9 * (v1 - v0), "{quick:?} and {full:?}");
                assert!(quick.at.dist(p) < 1e-9 && quick.normal.dist(full.normal) < 1e-9);
                // Off the surface it's not for this to say.
                assert!(foot(p + quick.normal * 1e-6).is_none());
            }
            assert!(found > 450, "{found} of 500 at {offset}");
        }
    }

    /// Knots put in one after the other in place come out as they do by copying whole lines, bit for bit: saved imports and
    /// every fitted face depend on them.
    #[test]
    fn knots_go_in_as_by_the_plain_formula() {
        fn plain(degree: usize, knots: &mut Vec<f64>, x: f64, line: &mut Vec<Hom>) {
            let mut multiplicity = knots.iter().filter(|k| **k == x).count();
            while multiplicity < degree {
                let k = knots.iter().rposition(|u| *u <= x).unwrap();
                *line = (0..=line.len())
                    .map(|i| {
                        if i + degree <= k {
                            line[i]
                        } else if i + multiplicity > k {
                            line[i - 1]
                        } else {
                            line[i - 1].lerp(line[i], (x - knots[i]) / (knots[i + degree] - knots[i]))
                        }
                    })
                    .collect();
                knots.insert(k + 1, x);
                multiplicity += 1;
            }
        }
        let mut rng = Rng::new(11);
        for degree in 1..=5 {
            for case in 0..60 {
                // Knots some of which are there more than once, up to as often as the degree.
                let mut knots = vec![0.0; degree + 1];
                let mut at = 0.0;
                for _ in 0..case % 9 {
                    at += rng.range(0.1, 2.0);
                    let times = 1 + (rng.range(0.0, degree as f64) as usize).min(degree - 1);
                    knots.extend(vec![at; times]);
                }
                let last = at + 1.0;
                knots.extend(vec![last; degree + 1]);
                let mut point = || Hom { a: v3(rng.range(-9.0, 9.0), rng.range(-9.0, 9.0), rng.range(-9.0, 9.0)), w: rng.range(0.2, 2.0) };
                let mut lines: Vec<Vec<Hom>> = (0..2).map(|_| (0..knots.len() - degree - 1).map(|_| point()).collect()).collect();
                let mut want = lines.clone();
                // At every knot inside, and at a place between knots.
                let mut places: Vec<f64> = knots.iter().copied().filter(|k| *k > 0.0 && *k < last).collect();
                places.dedup();
                places.push(last * 0.37);
                let (mut here, mut there) = (knots.clone(), knots);
                for x in places {
                    let before = there.clone();
                    raise_knot(degree, &mut here, x, &mut lines);
                    for line in &mut want {
                        there = before.clone();
                        plain(degree, &mut there, x, line);
                    }
                }
                assert_eq!(here, there);
                assert_eq!(lines, want, "degree {degree}, case {case}");
            }
        }
    }

    /// The nearest leaf is the one that looking at every leaf gives, and a point said to be beyond a patch's reach is.
    #[test]
    fn the_nearest_leaf_is_found_without_looking_at_all_of_them() {
        let mut rng = Rng::new(23);
        let mut beyond = 0;
        for p in [wavy(), wavy_rational()] {
            for k in 0..2000 {
                let q = v3(rng.range(-30.0, 70.0), rng.range(-30.0, 70.0), rng.range(-40.0, 40.0));
                // Some of them right on a center, where several boxes touch.
                let q = if k % 4 == 0 { p.cells[k % p.cells.len()].leaves()[k % 7].center } else { q };
                for cell in &p.cells {
                    let leaves = cell.leaves();
                    let plainly = leaves.iter().min_by(|a, b| a.center.dist(q).total_cmp(&b.center.dist(q)));
                    assert!(std::ptr::eq(plainly.unwrap(), leaves.nearest(q).unwrap()));
                }
                if p.is_beyond(q, 8.0) {
                    beyond += 1;
                    assert!(p.foot(q).distance > 8.0);
                }
            }
        }
        assert!(beyond > 500, "{beyond}");
    }

    /// What makes a search quicker can be let go of at any time, by one thread while others search, and the answers are the
    /// same to the last bit.
    #[test]
    fn letting_go_of_leaves_changes_no_answer() {
        let bits = |p: &Patch, at: Vec3| {
            let f = p.foot(at);
            [f.u, f.v, f.at.x, f.at.y, f.at.z].map(f64::to_bits)
        };
        let points: Vec<Vec3> = (0..400).map(|k| k as f64).map(|k| v3((k * 7.3) % 44.0 - 2.0, (k * 3.7) % 36.0 - 2.0, (k * 1.9) % 24.0 - 12.0)).collect();
        for make in [wavy, wavy_rational] {
            let kept = make();
            let want: Vec<_> = points.iter().map(|&p| bits(&kept, p)).collect();
            let shared = make();
            let searching = AtomicUsize::new(3);
            std::thread::scope(|scope| {
                for _ in 0..3 {
                    scope.spawn(|| {
                        let same = points.iter().zip(&want).all(|(&p, w)| bits(&shared, p) == *w);
                        searching.fetch_sub(1, Ordering::Relaxed);
                        assert!(same);
                    });
                }
                while searching.load(Ordering::Relaxed) > 0 {
                    KEPT.let_go(0);
                    std::thread::yield_now();
                }
            });
        }
    }

    /// An answer that's kept is the one a search gives, to the last bit, also once others have taken its place, on patches one
    /// after another and on one that's moved off itself.
    #[test]
    fn kept_feet_are_what_a_search_finds() {
        let bits = |f: PatchFoot| [f.u, f.v, f.at.x, f.at.y, f.at.z, f.distance].map(f64::to_bits);
        let patches = [wavy(), wavy_rational(), wavy().moved_by(0.7).unwrap()];
        // More than there's room for, so that some push others out.
        let points: Vec<Vec3> = (0..crate::kept::RECENT_AT_MOST / 2).map(|k| k as f64).map(|k| v3((k * 7.3) % 44.0 - 2.0, (k * 3.7) % 36.0 - 2.0, (k * 1.9) % 24.0 - 12.0)).collect();
        let found: Vec<_> = patches.iter().flat_map(|p| points.iter().map(|&q| bits(p.foot(q)))).collect();
        let mut kept = 0;
        for (i, p) in patches.iter().enumerate() {
            for (k, &q) in points.iter().enumerate().step_by(7) {
                let key = [q.x.to_bits(), q.y.to_bits(), q.z.to_bits()];
                kept += usize::from(FEET.with(|f| f.borrow().get(p.id, key)).is_some());
                let plain = p.search(q);
                let plain = if p.offset == 0.0 { plain } else { p.moved_foot(q, plain) };
                assert!(bits(p.foot(q)) == bits(plain) && found[i * points.len() + k] == bits(plain), "patch {i} at {q:?}");
            }
        }
        assert!(kept > 100, "{kept}");
        // A foot another way gave is for the very next question only, and isn't kept as a search's.
        let (p, q) = (&patches[0], points[0]);
        let own = p.foot(q);
        p.remember(q, PatchFoot { u: own.u + 0.25, ..own });
        p.foot(points[1]);
        assert_eq!(bits(p.foot(q)), bits(own));
    }

    /// Grids worked on several rows at once come out as they do number by number, to the last bit.
    #[test]
    fn grids_come_out_the_same_a_row_at_a_time() {
        for r in 1..=MOST_LINES {
            for c in 1..=MOST_LINES {
                let a: Vec<f64> = (0..r * c).map(|k| ((k * 7919 + r * 31 + c) as f64).sin() * 10f64.powi((k % 9) as i32 - 4)).collect();
                let middle = |list: &[f64]| {
                    let mut w = list.to_vec();
                    while w.len() > 1 {
                        w = w.windows(2).map(|x| (x[0] + x[1]) / 2.0).collect();
                    }
                    w[0]
                };
                let want = middle(&a.chunks(c).map(middle).collect::<Vec<_>>());
                assert_eq!(View { r, c, a: &a }.center_value().to_bits(), want.to_bits(), "{r} by {c}");
                let (mut left, mut right) = (a.clone(), vec![0.0; a.len()]);
                halve(&mut left, &mut right, (r, c), true);
                assert_eq!(middle_at_end(&left, (r, c)).to_bits(), want.to_bits(), "{r} by {c}");
                for (i, row) in a.chunks(c).enumerate() {
                    for k in 0..c {
                        assert_eq!(left[i * c + k].to_bits(), middle(&row[..=k]).to_bits());
                        assert_eq!(right[i * c + k].to_bits(), middle(&row[k..]).to_bits());
                    }
                }
            }
        }
    }

    /// Which leaves were wanted last goes on changing while it's worked out which to let go of, and that has to be no trouble.
    #[test]
    fn leaves_can_be_wanted_while_others_are_let_go_of() {
        let patches: Vec<Patch> = (0..40).map(|_| wavy()).collect();
        let cells: Vec<&BezierCell> = patches.iter().flat_map(|p| &p.cells).collect();
        for c in &cells {
            c.leaves();
        }
        let done = std::sync::atomic::AtomicBool::new(false);
        std::thread::scope(|scope| {
            for k in 0..3 {
                let (cells, done) = (&cells, &done);
                scope.spawn(move || {
                    let mut i = k;
                    while !done.load(Ordering::Relaxed) {
                        i = (i * 7 + 3) % cells.len();
                        KEPT.made.fetch_add(1, Ordering::Relaxed);
                        cells[i].leaves();
                    }
                });
            }
            let went = std::panic::catch_unwind(|| (0..3000).for_each(|_| KEPT.let_go(usize::MAX)));
            done.store(true, Ordering::Relaxed);
            assert!(went.is_ok());
        });
    }
}
