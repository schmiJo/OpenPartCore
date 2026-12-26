//! A view on the sheet: how the model's points go onto it and back, what a break leaves out of it, and what a detail's
//! circle keeps.

use crate::hlr::{Circle, ViewFrame, ViewLines};
use crate::View;
use coreshape::error::{Error, Result};
use coreshape::math::*;
use std::rc::Rc;

/// How far apart a break leaves the two sides of what it takes out, in millimetres on the sheet.
pub const BREAK_GAP: f64 = 3.0;

/// One direction across a view, with the stretches that breaks leave out of it, in the model's units.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Axis {
    pub lo: f64,
    pub hi: f64,
    /// What's left out, from and to, in order, none touching the next.
    pub breaks: Vec<(f64, f64)>,
}

impl Axis {
    /// How long it is on the sheet, at a scale.
    pub fn length(&self, scale: f64) -> f64 {
        (self.hi - self.lo) * scale - self.breaks.iter().map(|b| (b.1 - b.0) * scale - BREAK_GAP).sum::<f64>()
    }

    /// Where a place on it goes on the sheet, from the view's middle there.
    fn out(&self, x: f64, scale: f64) -> f64 {
        if self.breaks.is_empty() {
            return (x - (self.lo + self.hi) * 0.5) * scale;
        }
        let mut at = (x - self.lo) * scale;
        for &(a, b) in &self.breaks {
            if x >= b {
                at += BREAK_GAP - (b - a) * scale;
            } else if x > a {
                at += (x - a) * (BREAK_GAP / (b - a) - scale);
            }
        }
        at - self.length(scale) * 0.5
    }

    /// The place on it that goes this far from the view's middle, or nothing in a break's gap.
    fn back(&self, d: f64, scale: f64) -> Option<f64> {
        if self.breaks.is_empty() {
            return Some(d / scale + (self.lo + self.hi) * 0.5);
        }
        let mut x = (d + self.length(scale) * 0.5) / scale + self.lo;
        for &(a, b) in &self.breaks {
            if x <= a {
                break;
            }
            if x < a + BREAK_GAP / scale {
                return None;
            }
            x += (b - a) - BREAK_GAP / scale;
        }
        Some(x)
    }

    /// Which of the stretches between breaks a place is on, counted from the low end, or nothing if it's left out.
    pub fn piece(&self, x: f64) -> Option<usize> {
        let tol = 1e-9 * (self.hi - self.lo).abs().max(1e-9);
        if self.breaks.iter().any(|b| x > b.0 + tol && x < b.1 - tol) {
            return None;
        }
        Some(self.breaks.iter().filter(|b| x >= b.1 - tol).count())
    }

    /// The stretches that are drawn, the first and last without end.
    fn pieces(&self) -> Vec<(f64, f64)> {
        let mut out = Vec::with_capacity(self.breaks.len() + 1);
        let mut from = f64::NEG_INFINITY;
        for b in &self.breaks {
            out.push((from, b.0));
            from = b.1;
        }
        out.push((from, f64::INFINITY));
        out
    }
}

/// Where a view went on the sheet, for an app to turn a place on the sheet into one in the model and back.
#[derive(Clone, Debug, PartialEq)]
pub struct PlacedView {
    pub id: u32,
    /// What it is, as its `type` says: `front`, `section` and so on.
    pub kind: &'static str,
    /// Its middle on the sheet, in millimetres from the bottom left: what a view's `at` sets.
    pub at: Vec2,
    /// Millimetres on the sheet to one in the model: the sheet's scale times the view's.
    pub scale: f64,
    pub frame: ViewFrame,
    /// The model point at its middle, as deep as the middle of the part, or on a section's plane. Where breaks leave
    /// something out, it's the middle of the whole, which may be in what's left out.
    pub center: Vec3,
    /// Its corners on the sheet, bottom left and top right, without its dimensions and labels.
    pub lo: Vec2,
    pub hi: Vec2,
    /// Across it and up it, in the model's units along `frame.right` and `frame.up`, with what its breaks leave out.
    pub across: Axis,
    pub upward: Axis,
    /// A detail's circle: its radius on the sheet, about the middle.
    pub circle: Option<f64>,
}

impl PlacedView {
    /// Where a model point goes on the sheet. One that a break leaves out goes in the break's gap.
    pub fn to_sheet(&self, p: Vec3) -> Vec2 {
        let q = self.frame.flat(p);
        self.at + v2(self.across.out(q.x, self.scale), self.upward.out(q.y, self.scale))
    }

    /// The model point under a place on the sheet, as deep as `center`. Nothing in the gap of a break.
    pub fn to_model(&self, at: Vec2) -> Option<Vec3> {
        let d = at - self.at;
        let q = v2(self.across.back(d.x, self.scale)?, self.upward.back(d.y, self.scale)?);
        Some(self.frame.right * q.x + self.frame.up * q.y + self.frame.toward * self.center.dot(self.frame.toward))
    }
}

/// A view placed on the sheet, with what it shows.
#[derive(Clone)]
pub(crate) struct Placed<'a> {
    pub view: &'a View,
    pub frame: ViewFrame,
    pub lines: Rc<ViewLines>,
    pub center: Vec3,
    pub across: Axis,
    pub upward: Axis,
    /// A detail's circle, in the view's plane.
    pub circle: Option<(Vec2, f64)>,
    pub at: Vec2,
    pub scale: f64,
    /// Where a section's plane is, along the frame's `toward`: what's in front of it is taken away.
    pub cut: Option<f64>,
    /// How far a curve's drawn line may be from it, in the model's units.
    pub chord: f64,
    /// Whether it has hidden lines.
    pub hidden: bool,
    /// The flat part it's of, if it is of one.
    pub flat: Option<Rc<coreshape_document::FlatPattern>>,
}

impl Placed<'_> {
    /// What a section leaves of a line in the model, in the view's plane.
    pub fn kept(&self, line: &[Vec3]) -> Vec<Vec<Vec2>> {
        let flat = |p: Vec3| self.frame.flat(p);
        let Some(plane) = self.cut else { return vec![line.iter().map(|p| flat(*p)).collect()] };
        // Right on the plane counts as left.
        let tol = 1e-9 * plane.abs().max((self.lines.hi - self.lines.lo).norm());
        let behind = |p: Vec3| plane - p.dot(self.frame.toward) + tol;
        let mut out: Vec<Vec<Vec2>> = Vec::new();
        let mut run: Vec<Vec2> = Vec::new();
        for (i, &p) in line.iter().enumerate() {
            let here = behind(p);
            if i > 0 {
                let before = behind(line[i - 1]);
                if (before >= 0.0) != (here >= 0.0) {
                    run.push(flat(line[i - 1].lerp(p, before / (before - here))));
                    if here < 0.0 {
                        out.push(std::mem::take(&mut run));
                    }
                }
            }
            if here >= 0.0 {
                run.push(flat(p));
            }
        }
        if !run.is_empty() {
            out.push(run);
        }
        out
    }

    /// The stretch of a line in the view that a detail's circle keeps, or all of it.
    pub fn in_detail(&self, a: Vec2, b: Vec2) -> Option<(Vec2, Vec2)> {
        match self.circle {
            None => Some((a, b)),
            Some((o, r)) => in_circle(a, b, o, r).map(|(s, t)| (a.lerp(b, s), a.lerp(b, t))),
        }
    }

    pub fn sheet(&self, q: Vec2) -> Vec2 {
        self.at + v2(self.across.out(q.x, self.scale), self.upward.out(q.y, self.scale))
    }

    /// Half its width and height on the sheet.
    pub fn half(&self) -> Vec2 {
        v2(self.across.length(self.scale), self.upward.length(self.scale)) * 0.5
    }

    /// Its extent on the sheet.
    pub fn bounds(&self) -> (Vec2, Vec2) {
        (self.at - self.half(), self.at + self.half())
    }

    pub fn broken(&self) -> bool {
        !self.across.breaks.is_empty() || !self.upward.breaks.is_empty()
    }

    /// Which piece of a broken view a place is on, or nothing if it's left out.
    pub fn piece(&self, q: Vec2) -> Option<(usize, usize)> {
        Some((self.across.piece(q.x)?, self.upward.piece(q.y)?))
    }

    /// Refuses a place that a break or a detail's circle leaves out.
    pub fn shows(&self, q: Vec2) -> Result<()> {
        if self.piece(q).is_none() {
            return Err(Error::InvalidInput("a point it measures is in what the view's break leaves out".into()));
        }
        match self.circle {
            Some((o, r)) if q.dist(o) > r * (1.0 + 1e-9) => Err(Error::InvalidInput("a point it measures is outside the detail's circle".into())),
            _ => Ok(()),
        }
    }

    /// Whether a circle is drawn as one: not split by a break, and with some of its rim in a detail.
    pub fn shows_circle(&self, c: &Circle) -> bool {
        let r = v2(c.radius, c.radius);
        let whole = match (self.piece(c.center - r), self.piece(c.center + r), self.piece(c.center)) {
            (Some(a), Some(b), Some(_)) => a == b,
            _ => false,
        };
        whole && self.circle.map_or(true, |(o, far)| (c.center.dist(o) - c.radius).abs() < far)
    }

    /// Refuses a circle that isn't drawn as one.
    pub fn shows_round(&self, c: &Circle) -> Result<()> {
        if self.shows_circle(c) {
            return Ok(());
        }
        Err(Error::InvalidInput(if self.circle.is_some() { "its circle is outside the detail" } else { "its circle is cut by the view's break" }.into()))
    }

    /// The stretches of the view between breaks, as boxes in its plane.
    fn boxes(&self) -> Vec<(Vec2, Vec2)> {
        let ups = self.upward.pieces();
        self.across.pieces().iter().flat_map(|x| ups.iter().map(move |y| (v2(x.0, y.0), v2(x.1, y.1)))).collect()
    }

    /// A line of the view as it goes on the sheet: in pieces, where there are breaks or a detail's circle.
    pub fn run(&self, points: &[Vec2]) -> Vec<Vec<Vec2>> {
        let map = |run: &[Vec2]| run.iter().map(|q| self.sheet(*q)).collect::<Vec<_>>();
        if self.broken() {
            return self.boxes().iter().flat_map(|(lo, hi)| clip(points, |a, b| in_box(a, b, *lo, *hi))).map(|r| map(&r)).collect();
        }
        self.keep(map(points))
    }

    /// A line on the sheet, or what a detail's circle keeps of it.
    pub fn keep(&self, line: Vec<Vec2>) -> Vec<Vec<Vec2>> {
        match self.circle {
            Some((_, r)) => clip(&line, |a, b| in_circle(a, b, self.at, r * self.scale)),
            None => vec![line],
        }
    }

    /// What's left of a straight line on the sheet that lies in a section's plane, where nothing stands in front of it.
    pub fn uncovered(&self, line: &[Vec2]) -> Vec<Vec<Vec2>> {
        let (Some(plane), [a, b]) = (self.cut, line) else { return vec![line.to_vec()] };
        let under = |t: f64| {
            let d = *a + (*b - *a) * t - self.at;
            match (self.across.back(d.x, self.scale), self.upward.back(d.y, self.scale)) {
                (Some(x), Some(y)) => self.lines.covered(v2(x, y), plane),
                _ => false,
            }
        };
        // Looked at every fifth of a millimetre, and halved to where it changes.
        let n = (a.dist(*b) / 0.2).ceil().clamp(1.0, 5000.0) as usize;
        let mut out = Vec::new();
        let (mut last, mut was) = (0.0, under(0.0));
        let mut from = (!was).then_some(0.0);
        for k in 1..=n {
            let t = k as f64 / n as f64;
            let now = under(t);
            if now != was {
                let (mut lo, mut hi) = (last, t);
                for _ in 0..20 {
                    let m = (lo + hi) * 0.5;
                    if under(m) == was {
                        lo = m;
                    } else {
                        hi = m;
                    }
                }
                match from.take() {
                    Some(f) => out.push((f, lo)),
                    None => from = Some(hi),
                }
            }
            (last, was) = (t, now);
        }
        out.extend(from.map(|f| (f, 1.0)));
        out.into_iter().filter(|(f, t)| t > f).map(|(f, t)| vec![*a + (*b - *a) * f, *a + (*b - *a) * t]).collect()
    }

    /// The cut faces' triangles on the sheet that get this kind of hatching, split where breaks take something out.
    pub fn cut(&self, kind: u8) -> Vec<[Vec2; 3]> {
        let ours = || self.lines.cut.iter().zip(&self.lines.hatching).filter(move |(_, k)| **k == kind).map(|(t, _)| t);
        let map = |t: [Vec2; 3]| [self.sheet(t[0]), self.sheet(t[1]), self.sheet(t[2])];
        if !self.broken() {
            return ours().map(|t| map(*t)).collect();
        }
        let mut out = Vec::new();
        for (lo, hi) in self.boxes() {
            for t in ours() {
                let p = polygon_in_box(t, lo, hi);
                for k in 2..p.len() {
                    out.push(map([p[0], p[k - 1], p[k]]));
                }
            }
        }
        out
    }

    pub fn told(&self) -> PlacedView {
        let (lo, hi) = self.bounds();
        PlacedView {
            id: self.view.id,
            kind: self.view.kind.name(),
            at: self.at,
            scale: self.scale,
            frame: self.frame,
            center: self.center,
            lo,
            hi,
            across: self.across.clone(),
            upward: self.upward.clone(),
            circle: self.circle.map(|c| c.1 * self.scale),
        }
    }
}

/// What's inside a convex shape of a line, given how far along each piece of it is inside, from 0 to 1.
fn clip(points: &[Vec2], inside: impl Fn(Vec2, Vec2) -> Option<(f64, f64)>) -> Vec<Vec<Vec2>> {
    let mut out: Vec<Vec<Vec2>> = Vec::new();
    let mut open = false;
    for w in points.windows(2) {
        let Some((t0, t1)) = inside(w[0], w[1]).filter(|t| t.1 > t.0) else {
            open = false;
            continue;
        };
        let (a, b) = (w[0].lerp(w[1], t0), w[0].lerp(w[1], t1));
        match out.last_mut() {
            Some(run) if open && t0 <= 0.0 => run.push(b),
            _ => out.push(vec![a, b]),
        }
        open = t1 >= 1.0;
    }
    // A closed line's last piece goes on into its first, where neither is cut off there.
    let ends = (points.first(), points.last());
    if let (Some(a), Some(b), true) = (ends.0, ends.1, out.len() > 1) {
        if a.dist(*b) < 1e-9 && out[0][0] == *a && open {
            let mut last = out.pop().unwrap();
            last.extend(out[0].drain(1..));
            out[0] = last;
        }
    }
    out
}

fn in_box(a: Vec2, b: Vec2, lo: Vec2, hi: Vec2) -> Option<(f64, f64)> {
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for (p, q, l, h) in [(a.x, b.x, lo.x, hi.x), (a.y, b.y, lo.y, hi.y)] {
        let d = q - p;
        if d == 0.0 {
            if p < l || p > h {
                return None;
            }
            continue;
        }
        let (u, v) = ((l - p) / d, (h - p) / d);
        t0 = t0.max(u.min(v));
        t1 = t1.min(u.max(v));
    }
    (t1 > t0).then_some((t0, t1))
}

fn in_circle(a: Vec2, b: Vec2, o: Vec2, r: f64) -> Option<(f64, f64)> {
    let (d, f) = (b - a, a - o);
    let (qa, qb, qc) = (d.dot(d), f.dot(d), f.dot(f) - r * r);
    let disc = qb * qb - qa * qc;
    if qa <= 0.0 || disc <= 0.0 {
        return None;
    }
    let s = disc.sqrt();
    let (t0, t1) = (((-qb - s) / qa).max(0.0), ((-qb + s) / qa).min(1.0));
    (t1 > t0).then_some((t0, t1))
}

fn polygon_in_box(t: &[Vec2; 3], lo: Vec2, hi: Vec2) -> Vec<Vec2> {
    let mut p = t.to_vec();
    // How far inside each of the four sides a point is. Sides without end keep everything.
    let sides: [&dyn Fn(Vec2) -> f64; 4] = [&|q| q.x - lo.x, &|q| hi.x - q.x, &|q| q.y - lo.y, &|q| hi.y - q.y];
    for side in sides {
        let mut next = Vec::with_capacity(p.len() + 1);
        for i in 0..p.len() {
            let (a, b) = (p[i], p[(i + 1) % p.len()]);
            let (da, db) = (side(a), side(b));
            if da >= 0.0 {
                next.push(a);
            }
            if (da >= 0.0) != (db >= 0.0) {
                next.push(a.lerp(b, da / (da - db)));
            }
        }
        p = next;
    }
    p
}

/// How far a view's dimensions, marks and labels go past it on each side, on the sheet: left, right, down and up.
pub(crate) type Overhang = [f64; 4];

/// Room between views, and half as much between them and the border, at least.
pub(crate) const GAP: f64 = 22.0;
/// Room between one view's dimensions and labels and the next's.
const CLEAR: f64 = 4.0;

/// The grid the views are laid out on, at a scale: its size, and the middle of each view's cell from its top left corner.
/// Views in a column have their middles above each other, and in a row beside each other. Columns and rows are `GAP`
/// apart, or as far as what hangs over the views in them needs.
pub(crate) fn grid(halves: &[Vec2], over: &[Overhang], cells: &[(i32, i32)]) -> (Vec2, Vec<Vec2>) {
    // Along one direction: each line's place, half its widest view, and how far that and its overhangs go each way.
    let along = |key: &dyn Fn(usize) -> i32, half: &dyn Fn(usize) -> f64, low: &dyn Fn(usize) -> f64, high: &dyn Fn(usize) -> f64| -> (f64, Vec<(i32, f64)>) {
        let mut lines: Vec<(i32, f64, f64, f64)> = Vec::new();
        for i in 0..cells.len() {
            let (h, l, r) = (half(i), half(i) + low(i), half(i) + high(i));
            match lines.iter_mut().find(|x| x.0 == key(i)) {
                Some(x) => *x = (x.0, x.1.max(h), x.2.max(l), x.3.max(r)),
                None => lines.push((key(i), h, l, r)),
            }
        }
        lines.sort_by_key(|x| x.0);
        let mut places = Vec::with_capacity(lines.len());
        let mut end = 0.0;
        for (k, x) in lines.iter().enumerate() {
            let at = match k {
                0 => (x.1 + GAP / 2.0).max(x.2 + 1.0),
                _ => {
                    let (last, before): (&(i32, f64, f64, f64), f64) = (&lines[k - 1], places.last().map_or(0.0, |p: &(i32, f64)| p.1));
                    before + (last.1 + x.1 + GAP).max(last.3 + x.2 + CLEAR)
                }
            };
            places.push((x.0, at));
            end = at + (x.1 + GAP / 2.0).max(x.3 + 1.0);
        }
        (end, places)
    };
    let (w, cols) = along(&|i| cells[i].0, &|i| halves[i].x, &|i| over[i][0], &|i| over[i][1]);
    // Down the rows, up comes first.
    let (h, rows) = along(&|i| cells[i].1, &|i| halves[i].y, &|i| over[i][3], &|i| over[i][2]);
    let find = |list: &[(i32, f64)], k: i32| list.iter().find(|x| x.0 == k).map_or(0.0, |x| x.1);
    (v2(w, h), cells.iter().map(|c| v2(find(&cols, c.0), -find(&rows, c.1))).collect())
}

/// The grid's top left corner with it in the middle of the space there is.
pub(crate) fn centered(area: (Vec2, Vec2), size: Vec2) -> Vec2 {
    v2((area.0.x + area.1.x - size.x) / 2.0, (area.0.y + area.1.y + size.y) / 2.0)
}

/// Where the grid's top left corner goes for it to be in the space there is and no view on a box that's to be kept clear, as
/// near to the middle as that can be. `taken` is what each view takes up, from the corner. Nothing if there's no such place.
pub(crate) fn corner_clear_of(area: (Vec2, Vec2), size: Vec2, taken: &[(Vec2, Vec2)], keep: &[[f64; 4]]) -> Option<Vec2> {
    let room = (area.1 - area.0) - size;
    if room.x < 0.0 || room.y < 0.0 {
        return None;
    }
    let middle = centered(area, size);
    let clear = |c: Vec2| taken.iter().all(|(lo, hi)| keep.iter().all(|k| c.x + hi.x + CLEAR <= k[0] || c.x + lo.x - CLEAR >= k[2] || c.y + hi.y + CLEAR <= k[1] || c.y + lo.y - CLEAR >= k[3]));
    if clear(middle) {
        return Some(middle);
    }
    // The nearest place is in the middle one way or up against a box or the border, for each way.
    let (mut xs, mut ys) = (vec![middle.x, area.0.x, area.1.x - size.x], vec![middle.y, area.0.y + size.y, area.1.y]);
    for (lo, hi) in taken {
        for k in keep {
            xs.extend([k[0] - CLEAR - hi.x, k[2] + CLEAR - lo.x]);
            ys.extend([k[1] - CLEAR - hi.y, k[3] + CLEAR - lo.y]);
        }
    }
    // A hair further off than touching, so that rounding doesn't count against it.
    let near = |list: Vec<f64>, lo: f64, hi: f64| -> Vec<f64> { list.into_iter().flat_map(|x| [x - 1e-9, x, x + 1e-9]).filter(|x| *x >= lo - 1e-6 && *x <= hi + 1e-6).collect() };
    let xs = near(xs, area.0.x, area.1.x - size.x);
    let ys = near(ys, area.0.y + size.y, area.1.y);
    let mut best: Option<Vec2> = None;
    for &x in &xs {
        for &y in &ys {
            let c = v2(x, y);
            if best.map_or(true, |b| c.dist(middle) < b.dist(middle)) && clear(c) {
                best = Some(c);
            }
        }
    }
    best
}
