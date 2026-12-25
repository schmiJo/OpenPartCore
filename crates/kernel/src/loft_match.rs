//! What goes with what in a loft: where each section's outline is cut into pieces, so that the pieces, one of each section,
//! make its sides.
//!
//! Outlines with corners go corner to corner, by the turn that fits best. A circle or an ellipse has nothing for a corner to
//! go to, and it's the same curve wherever it's cut, so it's cut where the neighbouring outline's corners come to when they
//! don't turn at all: straight out from its middle, at the angle they're at round their own. Another smooth outline, such as
//! a rounded rectangle, is made of lines and arcs whose joints have to stay edges, or the sides would crease there. It's cut
//! where the corners come to as well as at its joints, and the outline with the corners is cut where those joints come to.
//!
//! Angles are measured in each section's own plane, from a direction that's carried from plane to plane by the smallest turn
//! that takes one to the next. A guide, or a start the user gave, is an edge that's already settled. Between two of them, the
//! rest is shared out in proportion. An outline that turns back on itself, seen from its middle, as an L does, goes by how far
//! round it things are instead.

use crate::loft::*;
use crate::math::*;
use crate::spline::Hom;

/// How far off the best place an edge may be before a loft is matched again, in radians: well above rounding, and well
/// below anything that shows.
const SAME_ANGLE: f64 = 1e-7;
/// Two edges closer than this share of what each would have, if they were spaced evenly, are made one, or spread to it.
const CLOSE: f64 = 0.02;
/// The longest turn made as one span, whose weights come near nothing toward a whole turn.
const LONGEST: f64 = 1.7 * PI;

/// A whole ellipse or circle: `center + a cos t + b sin t`.
#[derive(Clone, Copy)]
struct Conic {
    center: Vec3,
    a: Vec3,
    b: Vec3,
}

impl Conic {
    /// The one ellipse all of an outline is on, if there is one and it's all one curve by name.
    fn of(wire: &[Chain]) -> Option<Conic> {
        let one = |h: &[Hom]| -> Option<Conic> {
            if h.len() != 3 {
                return None;
            }
            let (p0, p1, p2) = (h[0].point(), h[1].point(), h[2].point());
            // The middle weight is the cosine of half the angle the piece takes, once its ends' are 1.
            let w = h[1].w / (h[0].w * h[2].w).sqrt();
            if !(w > 1e-3 && w < 1.0 - 1e-9) {
                return None;
            }
            let middle = (p0 + p2) * 0.5;
            let center = middle - (p1 - middle) * (w * w / (1.0 - w * w));
            let (cos, sin) = (2.0 * w * w - 1.0, 2.0 * w * (1.0 - w * w).sqrt());
            let a = p0 - center;
            Some(Conic { center, a, b: (p2 - center - a * cos) / sin })
        };
        if wire.iter().any(|c| c.id != wire[0].id) {
            return None;
        }
        let first = one(&wire[0].spans[0])?;
        let z = first.a.cross(first.b);
        let (size, area) = (first.a.norm().max(first.b.norm()), z.norm2());
        if !(area > 0.0) {
            return None;
        }
        for h in wire.iter().flat_map(|c| &c.spans) {
            let this = one(h)?;
            let on = |v: Vec3| {
                let (x, y) = (v.cross(first.b).dot(z) / area, first.a.cross(v).dot(z) / area);
                (x * x + y * y - 1.0).abs() < 1e-9
            };
            if this.center.dist(first.center) > 1e-9 * size || !on(this.a) || !on(this.b) || !on(h[2].point() - first.center) {
                return None;
            }
        }
        Some(first)
    }

    fn is_circle(&self) -> bool {
        let size = self.a.norm2().max(self.b.norm2());
        (self.a.norm2() - self.b.norm2()).abs() < 1e-9 * size && self.a.dot(self.b).abs() < 1e-9 * size
    }

    /// Where the ray from its center in a direction in its plane meets it.
    fn toward(&self, d: Vec3) -> f64 {
        let z = self.a.cross(self.b);
        let t = (-d.cross(self.a).dot(z)).atan2(d.cross(self.b).dot(z));
        let out = self.a * t.cos() + self.b * t.sin();
        if out.dot(d) < 0.0 { t + std::f64::consts::PI } else { t }
    }

    /// The piece from one place to another as one span of the fourth degree: a quadratic one of half the turn, squared as
    /// complex numbers are, which doubles its angles.
    ///
    /// More than a quarter turn as several spans has a kink in its weights where they meet. The side's curvature jumps there,
    /// and where a loft bends on its way through its sections, the side creases.
    fn arc(&self, t0: f64, t1: f64, ends: (Vec3, Vec3), id: u32) -> Chain {
        let quarter = (t1 - t0) / 4.0;
        let weights = [1.0, quarter.cos(), (2.0 + (2.0 * quarter).cos()) / 3.0, quarter.cos(), 1.0];
        let inner = (1..4).map(|j| {
            let t = t0 + quarter * j as f64;
            Hom { a: self.center * weights[j] + self.a * t.cos() + self.b * t.sin(), w: weights[j] }
        });
        let span = std::iter::once(Hom::of(ends.0, 1.0)).chain(inner).chain(std::iter::once(Hom::of(ends.1, 1.0))).collect();
        Chain { spans: vec![span], breaks: vec![0.0, 1.0], id }
    }

    /// The pieces between these places, in order and once round.
    fn cut(&self, at: &[f64], id: u32) -> Vec<Chain> {
        let on = |t: f64| self.center + self.a * t.cos() + self.b * t.sin();
        let ends: Vec<Vec3> = at.iter().map(|t| on(*t)).collect();
        let n = at.len();
        (0..n)
            .map(|i| {
                let (t0, mut t1) = (at[i], at[(i + 1) % n]);
                while t1 <= t0 {
                    t1 += TAU;
                }
                let count = (((t1 - t0) / (PI / 2.0)) - 1e-9).ceil().max(1.0) as usize;
                if count > 1 && t1 - t0 < LONGEST {
                    return self.arc(t0, t1, (ends[i], ends[(i + 1) % n]), id);
                }
                let step = (t1 - t0) / count as f64;
                let w = (step / 2.0).cos();
                let joint = |j: usize| if j == 0 { ends[i] } else if j == count { ends[(i + 1) % n] } else { on(t0 + step * j as f64) };
                let spans = (0..count)
                    .map(|j| {
                        let m = t0 + step * (j as f64 + 0.5);
                        let peak = self.center + (self.a * m.cos() + self.b * m.sin()) / w;
                        vec![Hom::of(joint(j), 1.0), Hom::of(peak, w), Hom::of(joint(j + 1), 1.0)]
                    })
                    .collect();
                Chain { spans, breaks: (0..=count).map(|j| j as f64 / count as f64).collect(), id }
            })
            .collect()
    }
}

/// An outline's own piece, as one span if it's one arc of several: see `Conic::arc`.
fn smoothed(c: Chain) -> Chain {
    if c.spans.len() < 2 {
        return c;
    }
    let Some(conic) = Conic::of(std::slice::from_ref(&c)) else { return c };
    let turn: f64 = c.spans.iter().map(|h| 2.0 * (h[1].w / (h[0].w * h[2].w).sqrt()).acos()).sum();
    if turn < LONGEST { conic.arc(0.0, turn, (c.start(), c.spans[c.spans.len() - 1][2].point()), c.id) } else { c }
}

/// Points along a wire, close enough together to follow it round.
fn samples(wire: &[Chain]) -> impl Iterator<Item = Vec3> + '_ {
    wire.iter().flat_map(|c| c.spans.iter()).flat_map(|h| {
        let count = if h.len() == 2 { 1 } else { 16 };
        (0..count).map(move |i| bezier_at(h, i as f64 / count as f64).point())
    })
}

/// The middle of an outline, by area.
fn middle(wire: &[Chain], z: Vec3) -> Vec3 {
    let points: Vec<Vec3> = samples(wire).collect();
    let o = points[0];
    let (mut area, mut sum) = (0.0, Vec3::ZERO);
    for i in 1..points.len() - 1 {
        let (a, b) = (points[i] - o, points[i + 1] - o);
        let part = a.cross(b).dot(z);
        area += part;
        sum += (a + b) * (part / 3.0);
    }
    o + sum / area
}

fn wrapped(a: f64) -> f64 {
    let a = a.rem_euclid(TAU);
    if a > PI { a - TAU } else { a }
}

/// Where angles are measured from in a section: its outline's middle, and two directions in its plane.
#[derive(Clone, Copy)]
struct Dial {
    center: Vec3,
    x: Vec3,
    y: Vec3,
}

impl Dial {
    fn angle(&self, p: Vec3) -> f64 {
        let v = p - self.center;
        v.dot(self.y).atan2(v.dot(self.x))
    }

    fn direction(&self, a: f64) -> Vec3 {
        self.x * a.cos() + self.y * a.sin()
    }

    /// Where a chain goes round it, from the angle its start is given as: parameters and angles.
    fn along(&self, c: &Chain, from: f64) -> Vec<(f64, f64)> {
        let mut out = vec![(0.0, from)];
        for (k, h) in c.spans.iter().enumerate() {
            let steps = 32;
            for i in 1..=steps {
                let s = i as f64 / steps as f64;
                let last = out[out.len() - 1].1;
                out.push((c.breaks[k] + (c.breaks[k + 1] - c.breaks[k]) * s, last + wrapped(self.angle(bezier_at(h, s).point()) - last)));
            }
        }
        out
    }

    /// The angle each piece of a wire starts at, going on up from the first's.
    fn starts(&self, wire: &[Chain]) -> Vec<f64> {
        let mut at = self.angle(wire[0].start());
        let mut out = Vec::with_capacity(wire.len());
        for c in wire {
            out.push(at);
            at = self.along(c, at).last().unwrap().1;
        }
        out
    }

    /// Cuts a piece where it comes to these angles, in order, from the angle it starts at.
    fn cut(&self, c: &Chain, from: f64, at: &[f64]) -> Vec<Chain> {
        let table = self.along(c, from);
        let to = table[table.len() - 1].1;
        let mut places: Vec<f64> = Vec::with_capacity(at.len());
        for (i, &a) in at.iter().enumerate() {
            let last = places.last().copied().unwrap_or(0.0);
            let found = table.windows(2).find(|w| w[1].0 > last && w[0].1 <= a && w[1].1 >= a).map(|w| {
                let (mut lo, mut hi) = (w[0].0, w[1].0);
                for _ in 0..60 {
                    let mid = 0.5 * (lo + hi);
                    if wrapped(self.angle(c.at(mid)) - a) < 0.0 { lo = mid } else { hi = mid }
                }
                0.5 * (lo + hi)
            });
            let room = 1.0 - last;
            let left = (at.len() - i) as f64;
            // An outline that turns back on itself, seen from its middle, may not come to an angle in order: then by its share.
            let good = |x: &f64| *x > last + 1e-6 * room && *x < 1.0 - 1e-6 * room * left;
            let share = |lo: f64| last + room * ((a - lo) / (to - lo)).clamp(1e-3, 1.0);
            let lo = if i == 0 { from } else { at[i - 1] };
            places.push(found.filter(good).or_else(|| Some(share(lo)).filter(|x| x.is_finite()).filter(good)).unwrap_or(last + room / (left + 1.0)));
        }
        let (mut out, mut rest, mut done) = (Vec::with_capacity(at.len() + 1), c.clone(), 0.0);
        for x in places {
            let (a, b) = rest.split_at((x - done) / (1.0 - done));
            out.push(a);
            (rest, done) = (b, x);
        }
        out.push(rest);
        out
    }
}

/// One section's outline: where its angles are measured from, and what kind it is.
struct Outline {
    k: usize,
    dial: Dial,
    conic: Option<Conic>,
    corners: bool,
}

/// A section's outline in pieces, with the places that are settled already, each a piece's number, and the angles of its
/// pieces' starts. For an outline that turns back on itself, seen from its middle, those are by how far round it they are.
#[derive(Clone)]
struct Row {
    pieces: Vec<Chain>,
    marks: Vec<usize>,
    angles: Vec<f64>,
    by_angle: bool,
}

impl Row {
    /// `held` is whether its first mark has to stay where it is, as one that was given does.
    fn of(pieces: Vec<Chain>, marks: Vec<usize>, dial: &Dial, held: bool) -> Row {
        let angles = dial.starts(&pieces);
        let n = pieces.len();
        let round = dial.along(&pieces[n - 1], angles[n - 1]).last().unwrap().1 - angles[0];
        let by_angle = (round - TAU).abs() < 1e-6 && (0..n).all(|i| if i + 1 < n { angles[i + 1] } else { angles[0] + TAU } > angles[i]);
        let mut row = Row { pieces, marks, angles, by_angle };
        if by_angle {
            return row;
        }
        let whole: f64 = row.pieces.iter().map(|c| c.length()).sum();
        let mut run = 0.0;
        let along: Vec<f64> = row.pieces.iter().map(|c| { run += c.length(); (run - c.length()) / whole * TAU }).collect();
        // Turned so that as much of it as can be is where it would be on a circle.
        let (mut x, mut y) = (0.0, 0.0);
        for i in 0..n {
            let (far, a) = (row.pieces[i].start().dist(dial.center), row.angles[i] - along[i]);
            x += far * a.cos();
            y += far * a.sin();
        }
        let from = if held { row.angles[0] } else { y.atan2(x) };
        let marks: Vec<f64> = row.marks.iter().map(|&m| row.angles[0] + (row.angles[m] - row.angles[0]).rem_euclid(TAU)).collect();
        if marks.len() > 1 && marks.windows(2).all(|w| w[1] > w[0]) {
            let groups: Vec<(std::ops::Range<usize>, Vec<f64>)> = (0..marks.len()).map(|g| (row.group(g), row.by_length(g))).collect();
            for (g, (range, shares)) in groups.into_iter().enumerate() {
                let hi = marks.get(g + 1).copied().unwrap_or(marks[0] + TAU);
                for (i, s) in range.zip(std::iter::once(0.0).chain(shares)) {
                    row.angles[i] = marks[g] + s * (hi - marks[g]);
                }
            }
        } else {
            row.angles = along.iter().map(|a| from + a).collect();
        }
        row
    }

    /// Cuts one of its pieces at these shares of the way from its angle to the next piece's.
    fn cut(&self, c: usize, shares: &[f64], dial: &Dial) -> Vec<Chain> {
        let (from, to) = (self.angles[c], self.angles.get(c + 1).copied().unwrap_or(self.angles[0] + TAU));
        if self.by_angle {
            let start = dial.angle(self.pieces[c].start());
            let angles: Vec<f64> = shares.iter().map(|s| start + s * (to - from)).collect();
            return dial.cut(&self.pieces[c], start, &angles);
        }
        let (mut out, mut rest, mut done) = (Vec::with_capacity(shares.len() + 1), self.pieces[c].clone(), 0.0);
        for x in shares {
            let (a, b) = rest.split_at((x - done) / (1.0 - done));
            out.push(a);
            (rest, done) = (b, *x);
        }
        out.push(rest);
        out
    }

    /// The piece that comes to an angle, and how far through it that is.
    fn comes_to(&self, a: f64) -> (usize, f64) {
        let end = |j: usize| self.angles.get(j + 1).copied().unwrap_or(self.angles[0] + TAU);
        let turned = |j: usize| self.angles[j] + (a - self.angles[j]).rem_euclid(TAU);
        let c = (0..self.pieces.len()).find(|&j| turned(j) < end(j)).unwrap_or(0);
        (c, ((turned(c) - self.angles[c]) / (end(c) - self.angles[c])).clamp(1e-6, 1.0 - 1e-6))
    }

    /// The pieces between one mark and the next.
    fn group(&self, g: usize) -> std::ops::Range<usize> {
        self.marks[g]..self.marks.get(g + 1).copied().unwrap_or(self.pieces.len())
    }

    /// The angles of a mark and the next.
    fn between(&self, g: usize) -> (f64, f64) {
        (self.angles[self.marks[g]], self.marks.get(g + 1).map_or(self.angles[0] + TAU, |m| self.angles[*m]))
    }

    /// Where the pieces after a mark start, as shares of the way to the next.
    fn shares(&self, g: usize) -> Vec<f64> {
        let (lo, hi) = self.between(g);
        self.group(g).skip(1).map(|i| (self.angles[i] - lo) / (hi - lo)).collect()
    }

    /// The same by length, which always goes up.
    fn by_length(&self, g: usize) -> Vec<f64> {
        let lengths: Vec<f64> = self.group(g).map(|i| self.pieces[i].length()).collect();
        let whole: f64 = lengths.iter().sum();
        let mut run = 0.0;
        lengths[..lengths.len() - 1].iter().map(|l| { run += l / whole; run }).collect()
    }
}

/// Spreads places between 0 and 1 so that none are out of order or on top of one another: as far toward `even` as it takes.
fn settle(want: &mut [f64], even: &[f64]) {
    let n = want.len();
    let gap = |v: &[f64], i: usize| if i < n { v[i] } else { 1.0 } - if i > 0 { v[i - 1] } else { 0.0 };
    let t = (0..=n)
        .map(|i| {
            let (is, would) = (gap(want, i), gap(even, i));
            let least = CLOSE * would.min(1.0 / (n + 1) as f64);
            if is >= least { 0.0 } else { (least - is) / (would - is) }
        })
        .fold(0.0, f64::max);
    if t > 0.0 {
        for (w, e) in want.iter_mut().zip(even) {
            *w += (e - *w) * t;
        }
    }
}

/// Cuts the longest pieces of each wire in half until all have as many between each two marks, and says where the marks are.
pub(crate) fn even_up(wires: &mut [(Vec<Chain>, Vec<usize>)]) -> Vec<usize> {
    let groups = wires[0].1.len();
    let mut split: Vec<Vec<Vec<Chain>>> = wires
        .iter()
        .map(|(wire, at)| (0..groups).map(|g| wire[at[g]..if g + 1 < groups { at[g + 1] } else { wire.len() }].to_vec()).collect())
        .collect();
    let mut marks = Vec::with_capacity(groups);
    let mut start = 0;
    for g in 0..groups {
        let count = split.iter().map(|s| s[g].len()).max().unwrap_or(1);
        for s in &mut split {
            cut_longest(&mut s[g], count);
        }
        marks.push(start);
        start += count;
    }
    for ((wire, at), s) in wires.iter_mut().zip(split) {
        *wire = s.into_iter().flatten().collect();
        *at = marks.clone();
    }
    marks
}

/// Cuts the longest pieces in half until there are `count`.
fn cut_longest(wire: &mut Vec<Chain>, count: usize) {
    while wire.len() < count {
        let longest = (0..wire.len()).max_by(|&a, &b| wire[a].length().total_cmp(&wire[b].length())).unwrap();
        let (a, b) = wire[longest].halves();
        wire[longest] = a;
        wire.insert(longest + 1, b);
    }
}

/// How far one outline turns to the next, piece by piece, on average.
pub(crate) fn twist_of(last: &[Chain], this: &[Chain], axis: Vec3, r: usize) -> f64 {
    let count = last.len();
    let (ca, cb) = (wire_centroid(last), wire_centroid(this));
    let flat = |v: Vec3| v - axis * v.dot(axis);
    let sum: f64 = (0..count)
        .map(|i| {
            let (a, b) = (flat(last[i].start() - ca), flat(this[(i + r) % count].start() - cb));
            axis.dot(a.cross(b)).atan2(a.dot(b))
        })
        .sum();
    sum / count as f64
}

/// Outlines cut to the same number of pieces, each starting at the piece that fits the one before best, so that the sides
/// don't twist. `centers` are the sections' places. A hole turns by as near as it can to what it's given to `follow` for each.
/// Gives how far each turns from the one before.
pub(crate) fn line_up(wires: &mut [Vec<Chain>], centers: &[Vec3], follow: Option<&[f64]>) -> Vec<f64> {
    // The same number of pieces in every section, by cutting the longest.
    let count = wires.iter().map(|w| w.len()).max().unwrap_or(0);
    for wire in wires.iter_mut() {
        cut_longest(wire, count);
    }
    let mut twists = vec![0.0; wires.len()];
    // Each section starts at the piece closest to where the last one started, so the sides don't twist.
    for k in 1..wires.len() {
        let axis = (centers[k] - centers[k - 1]).normalized();
        let (before, after) = wires.split_at_mut(k);
        let (last, this) = (&before[k - 1], &mut after[0]);
        let (ca, cb) = (wire_centroid(last), wire_centroid(this));
        let cost = |r: usize| -> f64 { (0..count).map(|i| ((this[(i + r) % count].start() - cb) - (last[i].start() - ca)).norm2()).sum() };
        let costs: Vec<f64> = (0..count).map(cost).collect();
        let turns: Vec<f64> = (0..count).map(|r| twist_of(last, this, axis, r)).collect();
        // The smaller twist, or the clockwise one where they're the same size, as a square's going to one turned by half a
        // corner are. Either would do; clockwise is what rounding happened to choose for the lofts this kernel's demos and
        // tests had.
        let by_twist = |a: f64, b: f64| if (a.abs() - b.abs()).abs() <= 1e-9 { a.total_cmp(&b) } else { a.abs().total_cmp(&b.abs()) };
        let best = match follow {
            None => {
                // Starts that fit as well as each other can't be told apart by how well they fit, and rounding would choose.
                // They go by their twist, so that outlines lofted side by side, as a thin loft's are, twist alike.
                let least = costs.iter().copied().fold(f64::INFINITY, f64::min);
                let scale = costs.iter().copied().fold(0.0, f64::max);
                (0..count).filter(|&r| costs[r] <= least + 1e-9 * scale).min_by(|&a, &b| by_twist(turns[a], turns[b])).unwrap_or(0)
            }
            // A hole twists as the outline does, so that the wall between them doesn't.
            Some(f) => (0..count).min_by(|&a, &b| by_twist(turns[a] - f[k], turns[b] - f[k]).then(costs[a].total_cmp(&costs[b]))).unwrap_or(0),
        };
        twists[k] = turns[best];
        this.rotate_left(best);
    }
    twists
}

/// Cuts a wire at these points on it, unless they're corners already, and starts it at the first. Gives which piece starts at
/// each, or `None` if they aren't in order round it.
pub(crate) fn cut_at(wire: &mut Vec<Chain>, points: &[Vec3], tol: f64) -> Option<Vec<usize>> {
    let mut corners = Vec::with_capacity(points.len());
    for &p in points {
        let (c, (x, q, _)) = wire.iter().map(|c| c.closest(p)).enumerate().min_by(|a, b| a.1 .2.total_cmp(&b.1 .2)).unwrap();
        let len = wire.len();
        if q.dist(wire[c].start()) <= tol || x <= 1e-9 {
            corners.push(wire[c].start());
        } else if q.dist(wire[(c + 1) % len].start()) <= tol || x >= 1.0 - 1e-9 {
            corners.push(wire[(c + 1) % len].start());
        } else {
            let (a, b) = wire[c].split_at(x);
            corners.push(b.start());
            wire[c] = a;
            wire.insert(c + 1, b);
        }
    }
    let index = |wire: &[Chain], p: Vec3| (0..wire.len()).min_by(|&a, &b| wire[a].start().dist(p).total_cmp(&wire[b].start().dist(p))).unwrap();
    let first = index(wire, corners[0]);
    wire.rotate_left(first);
    let at: Vec<usize> = corners.iter().map(|c| index(wire, *c)).collect();
    (!at.windows(2).any(|w| w[1] <= w[0])).then_some(at)
}

/// Where a loft's sections are along it, for matching one wire of each: the first, or the hole of one number.
pub(crate) struct Course<'a> {
    /// The sections that are outlines and not points.
    pub(crate) outlines: &'a [usize],
    /// Each section's plane's normal, along the loft.
    pub(crate) normals: &'a [Vec3],
    pub(crate) centers: &'a [Vec3],
    /// Each section's parameter along the loft, and for a ring the first's again at its end.
    pub(crate) params: &'a [f64],
    pub(crate) closed: bool,
    pub(crate) tol: f64,
}

/// One wire of every section, matched: its pieces, and which of them start at the places that were given.
pub(crate) struct Matched {
    pub(crate) wires: Vec<Vec<Chain>>,
    pub(crate) marks: Vec<usize>,
}

/// What `matched` is asked: each list has an entry for each section, empty for a point.
pub(crate) struct Asked<'a> {
    /// The wire as it's cut for faces, and uncut.
    pub(crate) wires: &'a [Vec<Chain>],
    pub(crate) whole: &'a [Vec<Chain>],
    /// Places that go together, as guides and given starts do: points on each section's wire.
    pub(crate) places: Option<&'a [Vec<Vec3>]>,
    /// How pieces are matched without any of this, which stays if it's as good, and which of them start at the places.
    pub(crate) plain: Option<(&'a [Vec<Chain>], &'a [usize])>,
    /// For a hole: how far the outline turns at each section from the one before it, how far it was made to turn in all by
    /// given starts, and the outline, as it's cut and uncut.
    pub(crate) follow: Option<(&'a [f64], &'a [f64], [&'a [Vec<Chain>]; 2])>,
}

impl Course<'_> {
    /// Each outline's place to measure angles from, with its directions carried along from the first's.
    fn outlines(&self, whole: &[Vec<Chain>], sign: f64) -> (Vec<Outline>, f64) {
        let carried = |x: Vec3, from: Vec3, to: Vec3| {
            let (axis, cos) = (from.cross(to), from.dot(to));
            let x = if cos > -1.0 + 1e-9 { x + axis.cross(x) + axis.cross(axis.cross(x)) / (1.0 + cos) } else { x };
            (x - to * x.dot(to)).normalized()
        };
        let first = self.normals[self.outlines[0]] * sign;
        let start = first.any_perpendicular();
        let (mut x, mut z) = (start, first);
        let list = self
            .outlines
            .iter()
            .map(|&k| {
                let wire = &whole[k];
                let own = self.normals[k] * sign;
                x = carried(x, z, own);
                z = own;
                let conic = Conic::of(wire);
                let center = conic.map_or_else(|| middle(wire, z), |c| c.center);
                let n = wire.len();
                let corners = (0..n).any(|i| turns(heading(&wire[(i + n - 1) % n], false), heading(&wire[i], true)));
                Outline { k, dial: Dial { center, x, y: z.cross(x) }, conic, corners }
            })
            .collect();
        // Round a ring, the first's direction comes back turned by this much.
        let back = carried(x, z, first);
        let around = if self.closed { back.dot(first.cross(start)).atan2(back.dot(start)) } else { 0.0 };
        (list, around)
    }

    /// The outlines of a set nearest to one, before and after it, and how far it is between them. Round a ring, how many times
    /// round it is to each.
    fn beside(&self, i: usize, set: &[usize]) -> ((usize, f64), (usize, f64), f64) {
        let at = |j: usize| self.params[self.outlines[j]];
        let before = set.iter().rev().find(|&&j| j < i).map(|&j| (j, 0.0)).or_else(|| self.closed.then(|| (set[set.len() - 1], -1.0)));
        let after = set.iter().find(|&&j| j > i).map(|&j| (j, 0.0)).or_else(|| self.closed.then(|| (set[0], 1.0)));
        let (a, b) = match (before, after) {
            (Some(a), Some(b)) => (a, b),
            (Some(a), None) | (None, Some(a)) => (a, a),
            (None, None) => ((set[0], 0.0), (set[0], 0.0)),
        };
        let (ta, tb) = (at(a.0) + a.1, at(b.0) + b.1);
        (a, b, if tb > ta { (at(i) - ta) / (tb - ta) } else { 0.0 })
    }

    /// The pieces of one wire of every section, matched as the top of this file says, or `None` if the plain match does.
    pub(crate) fn matched(&self, asked: &Asked) -> Option<Matched> {
        // A hole's wire runs the other way round, and so it's looked at from the other side.
        let sign = if asked.follow.is_some() { -1.0 } else { 1.0 };
        let (list, around) = self.outlines(asked.whole, sign);
        let count = list.len();
        let made_to = |i: usize| asked.follow.map_or(0.0, |f| sign * f.1[list[i].k]);
        // Whose pieces stay as they are, and which are cut to suit them.
        let any = |f: &dyn Fn(&Outline) -> bool| list.iter().any(f);
        let round = |o: &Outline| o.conic.is_some_and(|c| c.is_circle());
        let kinds: Vec<u8> = if any(&|o| o.corners) {
            list.iter().map(|o| if o.corners { 0 } else if o.conic.is_some() { 2 } else { 1 }).collect()
        } else if any(&|o| o.conic.is_none()) {
            list.iter().map(|o| if o.conic.is_none() { 0 } else { 2 }).collect()
        } else if any(&|o| !round(o)) {
            list.iter().map(|o| if round(o) { 2 } else { 0 }).collect()
        } else {
            (0..count).map(|i| if i == 0 { 0 } else { 2 }).collect()
        };
        let of_kind = |kinds: &[u8], kind: u8| -> Vec<usize> { (0..count).filter(|&i| kinds[i] == kind).collect() };

        // A wire's pieces and its marks: cut at the places, or starting anywhere for now.
        let cut = |i: usize, wire: &[Chain]| -> Option<(Vec<Chain>, Vec<usize>)> {
            let mut wire = wire.to_vec();
            let marks = match asked.places {
                Some(p) => cut_at(&mut wire, &p[list[i].k], self.tol)?,
                None => vec![0],
            };
            Some((wire, marks))
        };
        let held = asked.places.is_some();
        let mut kinds = kinds;
        // A smooth outline with as many joints as the others have corners goes joint to corner, as a slot does to a rectangle.
        {
            let (fixed, joined) = (of_kind(&kinds, 0), of_kind(&kinds, 1));
            let counts = |i: usize, wires: &[Vec<Chain>]| -> Option<Vec<usize>> {
                let (wire, marks) = cut(i, &wires[list[i].k])?;
                Some((0..marks.len()).map(|g| marks.get(g + 1).copied().unwrap_or(wire.len()) - marks[g]).collect())
            };
            let most = |set: &[usize], wires: &[Vec<Chain>]| -> Option<Vec<usize>> {
                let all = set.iter().map(|&i| counts(i, wires)).collect::<Option<Vec<_>>>()?;
                Some((0..all.first().map_or(0, |a| a.len())).map(|g| all.iter().map(|a| a[g]).max().unwrap_or(0)).collect())
            };
            if !joined.is_empty() && most(&fixed, asked.wires)? == most(&joined, asked.whole)? {
                joined.iter().for_each(|&i| kinds[i] = 0);
            }
        }
        let (fixed, joined, free) = (of_kind(&kinds, 0), of_kind(&kinds, 1), of_kind(&kinds, 2));
        if joined.is_empty() && free.is_empty() && asked.plain.is_some() {
            return None;
        }

        // Turned by whole turns so that each row's angles go on from the row's before it.
        let unwound = |rows: &mut [Option<Row>]| {
            let mut last: Option<(usize, Vec<f64>)> = None;
            for (i, row) in rows.iter_mut().enumerate() {
                let Some(row) = row else { continue };
                if let Some((j, before)) = &last {
                    let off = row.angles.iter().zip(before).map(|(a, b)| a - b).sum::<f64>() / before.len() as f64 - (made_to(i) - made_to(*j));
                    let by = (off / TAU).round() * TAU;
                    row.angles.iter_mut().for_each(|a| *a -= by);
                }
                last = Some((i, row.angles.clone()));
            }
        };
        // Where a section's first mark is, going by the rows there are, and where the pieces after each mark are.
        let start_at = |rows: &[Option<Row>], set: &[usize], i: usize| -> f64 {
            let ((a, ra), (b, rb), s) = self.beside(i, set);
            let of = |j: usize, r: f64| rows[j].as_ref().unwrap().angles[0] - made_to(j) - r * around;
            of(a, ra) * (1.0 - s) + of(b, rb) * s + made_to(i)
        };
        let shares_at = |rows: &[Option<Row>], set: &[usize], i: usize, g: usize| -> (Vec<f64>, Vec<f64>) {
            let ((a, _), (b, _), s) = self.beside(i, set);
            let mix = |x: Vec<f64>, y: Vec<f64>| x.iter().zip(&y).map(|(x, y)| x * (1.0 - s) + y * s).collect::<Vec<_>>();
            let (a, b) = (rows[a].as_ref().unwrap(), rows[b].as_ref().unwrap());
            (mix(a.shares(g), b.shares(g)), mix(a.by_length(g), b.by_length(g)))
        };

        // The ones that stay, matched with each other.
        let mut rows: Vec<Option<Row>> = vec![None; count];
        let lay = |rows: &mut Vec<Option<Row>>, set: &[usize], mut cuts: Vec<(Vec<Chain>, Vec<usize>)>| {
            even_up(&mut cuts);
            for (&i, (pieces, marks)) in set.iter().zip(cuts) {
                rows[i] = Some(Row::of(pieces, marks, &list[i].dial, held));
            }
        };
        if asked.places.is_some() {
            let cuts = fixed.iter().map(|&i| cut(i, &asked.wires[list[i].k])).collect::<Option<Vec<_>>>()?;
            lay(&mut rows, &fixed, cuts);
        } else {
            let mut wires: Vec<Vec<Chain>> = fixed.iter().map(|&i| asked.wires[list[i].k].clone()).collect();
            let centers: Vec<Vec3> = fixed.iter().map(|&i| self.centers[list[i].k]).collect();
            let follow: Option<Vec<f64>> = asked.follow.map(|(twists, ..)| {
                (0..fixed.len()).map(|n| if n == 0 { 0.0 } else { (list[fixed[n - 1]].k + 1..=list[fixed[n]].k).map(|k| twists[k]).sum() }).collect()
            });
            line_up(&mut wires, &centers, follow.as_deref());
            for (&i, wire) in fixed.iter().zip(wires) {
                rows[i] = Some(Row::of(wire, vec![0], &list[i].dial, held));
            }
        }
        unwound(&mut rows);

        // Whether the plain match has every edge where this would put it.
        if let Some((plain, marks)) = asked.plain {
            // The ones that stay, as they'd be matched with each other, from whichever of their pieces.
            let own = |i: usize| (rows[i].as_ref().unwrap(), &plain[list[i].k]);
            let (first, there) = own(fixed[0]);
            let count = there.len();
            let near = |a: &Chain, b: &Chain| a.start().dist(b.start()) <= self.tol;
            let r = (0..count).find(|&r| near(&first.pieces[0], &there[r]));
            let as_matched = r.is_some_and(|r| fixed.iter().all(|&i| {
                let (row, there) = own(i);
                row.pieces.len() == count && (0..count).all(|c| near(&row.pieces[c], &there[(c + r) % count]))
            }));
            let mut rows: Vec<Option<Row>> = list.iter().map(|o| Some(Row::of(plain[o.k].clone(), marks.to_vec(), &o.dial, held))).collect();
            unwound(&mut rows);
            let same = as_matched && joined.iter().chain(&free).all(|&i| {
                let row = rows[i].as_ref().unwrap();
                (asked.places.is_some() || wrapped(start_at(&rows, &fixed, i) - row.angles[0]).abs() < SAME_ANGLE)
                    && (0..marks.len()).all(|g| {
                        let (mut want, even) = shares_at(&rows, &fixed, i, g);
                        settle(&mut want, &even);
                        let (lo, hi) = row.between(g);
                        want.iter().zip(row.shares(g)).all(|(w, s)| ((w - s) * (hi - lo)).abs() < SAME_ANGLE)
                    })
            });
            if same {
                return None;
            }
        }

        // Smooth outlines with joints of their own, and those with corners, each cut where the other's come to.
        if !joined.is_empty() {
            let mut cuts = Vec::with_capacity(joined.len());
            for &i in &joined {
                if asked.places.is_some() {
                    cuts.push(cut(i, &asked.whole[list[i].k])?);
                    continue;
                }
                let row = Row::of(asked.whole[list[i].k].clone(), vec![0], &list[i].dial, false);
                let mut wire = row.pieces.clone();
                let at = start_at(&rows, &fixed, i);
                let near = CLOSE * TAU / wire.len() as f64;
                let off = |j: usize| wrapped(row.angles[j] - at).abs();
                let best = (0..wire.len()).min_by(|&a, &b| off(a).total_cmp(&off(b))).unwrap();
                if off(best) <= near {
                    wire.rotate_left(best);
                } else {
                    let (c, s) = row.comes_to(at);
                    wire.splice(c..=c, row.cut(c, &[s], &list[i].dial));
                    wire.rotate_left(c + 1);
                }
                cuts.push((wire, vec![0]));
            }
            lay(&mut rows, &joined, cuts);
            let groups = rows[fixed[0]].as_ref().unwrap().marks.len();
            let mean = |set: &[usize], g: usize| -> Vec<f64> {
                let all: Vec<Vec<f64>> = set.iter().map(|&i| rows[i].as_ref().unwrap().shares(g)).collect();
                (0..all[0].len()).map(|c| all.iter().map(|a| a[c]).sum::<f64>() / all.len() as f64).collect()
            };
            // Each edge between two marks: which of the one kind's it is, and which of the other's.
            let mut merged: Vec<Vec<[Option<usize>; 2]>> = Vec::with_capacity(groups);
            for g in 0..groups {
                let (a, b) = (mean(&fixed, g), mean(&joined, g));
                let near = CLOSE / (a.len().max(b.len()) + 1) as f64;
                let (mut i, mut j, mut order) = (0, 0, Vec::new());
                while i < a.len() || j < b.len() {
                    let (x, y) = (a.get(i).copied().unwrap_or(f64::INFINITY), b.get(j).copied().unwrap_or(f64::INFINITY));
                    if i < a.len() && j < b.len() && (x - y).abs() <= near && !b.get(j + 1).is_some_and(|z| (x - z).abs() < (x - y).abs()) && !a.get(i + 1).is_some_and(|z| (z - y).abs() < (x - y).abs()) {
                        order.push([Some(i), Some(j)]);
                        i += 1;
                        j += 1;
                    } else if x <= y {
                        order.push([Some(i), None]);
                        i += 1;
                    } else {
                        order.push([None, Some(j)]);
                        j += 1;
                    }
                }
                merged.push(order);
            }
            let before = rows.clone();
            for (side, (set, other)) in [(&fixed, &joined), (&joined, &fixed)].into_iter().enumerate() {
                for &i in set.iter() {
                    let row = before[i].as_ref().unwrap();
                    let (mut pieces, mut marks) = (Vec::new(), Vec::new());
                    for (g, order) in merged.iter().enumerate() {
                        marks.push(pieces.len());
                        let (lo, hi) = row.between(g);
                        let (want, _) = shares_at(&before, other, i, g);
                        let own = row.group(g);
                        // The other's edges that come within each of its own pieces.
                        let mut within: Vec<Vec<f64>> = vec![Vec::new(); own.len()];
                        let mut at = 0;
                        for edge in order {
                            match (edge[side], edge[1 - side]) {
                                (Some(c), _) => at = c + 1,
                                (None, Some(c)) => within[at].push(lo + want[c] * (hi - lo)),
                                (None, None) => {}
                            }
                        }
                        for (n, mut inside) in within.into_iter().enumerate() {
                            let c = own.start + n;
                            let (from, to) = (row.angles[c], if c + 1 < own.end { row.angles[c + 1] } else { hi });
                            for a in &mut inside {
                                *a = (*a - from) / (to - from);
                            }
                            let count = inside.len();
                            let even: Vec<f64> = (1..=count).map(|e| e as f64 / (count + 1) as f64).collect();
                            settle(&mut inside, &even);
                            pieces.extend(row.cut(c, &inside, &list[i].dial));
                        }
                    }
                    rows[i] = Some(Row::of(pieces, marks, &list[i].dial, held));
                }
            }
            unwound(&mut rows);
        }

        // Circles and ellipses, cut where the edges come to.
        let mut set: Vec<usize> = fixed.iter().chain(&joined).copied().collect();
        set.sort_unstable();
        let marks = rows[set[0]].as_ref().unwrap().marks.clone();
        for &i in &free {
            let (o, conic) = (&list[i], list[i].conic?);
            let mut at: Vec<f64> = match asked.places {
                Some(places) => {
                    let mut at: Vec<f64> = places[o.k].iter().map(|p| o.dial.angle(*p)).collect();
                    for g in 1..at.len() {
                        at[g] = at[g - 1] + (at[g] - at[g - 1]).rem_euclid(TAU);
                    }
                    at
                }
                None => vec![start_at(&rows, &set, i)],
            };
            at.push(at[0] + TAU);
            let mut angles = Vec::new();
            for g in 0..marks.len() {
                let (mut want, even) = shares_at(&rows, &set, i, g);
                settle(&mut want, &even);
                angles.push(at[g]);
                angles.extend(want.iter().map(|s| at[g] + s * (at[g + 1] - at[g])));
            }
            // A round hole in the middle of a round outline is cut where that is, so that the wall between them has no twist.
            if let Some((_, _, [outer, uncut])) = asked.follow {
                let outer = &outer[o.k];
                let middle = Conic::of(&uncut[o.k]).filter(|c| c.center.dist(conic.center) <= self.tol && outer.len() == angles.len());
                if middle.is_some() && asked.places.is_none() {
                    let theirs: Vec<f64> = outer.iter().rev().map(|c| o.dial.angle(c.start())).collect();
                    let near = 0.1 * TAU / angles.len() as f64;
                    let off = |r: usize| (0..angles.len()).map(|i| wrapped(theirs[(i + r) % theirs.len()] - angles[i]).abs()).fold(0.0, f64::max);
                    let r = (0..theirs.len()).min_by(|&a, &b| off(a).total_cmp(&off(b))).unwrap();
                    if off(r) <= near {
                        angles = (0..angles.len()).map(|i| theirs[(i + r) % theirs.len()]).collect();
                    }
                }
            }
            let turns: Vec<f64> = angles.iter().map(|a| conic.toward(o.dial.direction(*a))).collect();
            let pieces = conic.cut(&turns, asked.whole[o.k][0].id);
            rows[i] = Some(Row { pieces, marks: marks.clone(), angles, by_angle: true });
        }

        let mut wires = vec![Vec::new(); asked.wires.len()];
        for (o, row) in list.iter().zip(rows) {
            wires[o.k] = row?.pieces.into_iter().map(smoothed).collect();
        }
        Some(Matched { wires, marks })
    }

    /// Where the line of starts runs through each outline: where it's given, and otherwise the corner that turns least from
    /// the given ones beside it, or on a smooth outline the place that does. Also the angle it's at in each section.
    pub(crate) fn starts(&self, whole: &[Vec<Chain>], given: &[Option<Vec3>]) -> (Vec<Vec<Vec3>>, Vec<f64>) {
        let (list, around) = self.outlines(whole, 1.0);
        let set: Vec<usize> = (0..list.len()).filter(|&i| given[list[i].k].is_some()).collect();
        let mut at: Vec<f64> = vec![0.0; list.len()];
        let mut last: Option<f64> = None;
        for &i in &set {
            let a = list[i].dial.angle(given[list[i].k].unwrap());
            at[i] = last.map_or(a, |l| l + wrapped(a - l));
            last = Some(at[i]);
        }
        let mut places = vec![Vec::new(); whole.len()];
        for (i, o) in list.iter().enumerate() {
            let wire = &whole[o.k];
            if let Some(p) = given[o.k] {
                places[o.k] = vec![p];
                continue;
            }
            let ((a, ra), (b, rb), s) = self.beside(i, &set);
            let want = (at[a] - ra * around) * (1.0 - s) + (at[b] - rb * around) * s;
            let p = if let Some(c) = o.conic {
                let t = c.toward(o.dial.direction(want));
                c.center + c.a * t.cos() + c.b * t.sin()
            } else {
                let n = wire.len();
                let near = CLOSE * TAU / n as f64;
                let off = |j: usize| wrapped(o.dial.angle(wire[j].start()) - want);
                let sharp = |j: usize| turns(heading(&wire[(j + n - 1) % n], false), heading(&wire[j], true));
                let less = |a: &usize, b: &usize| {
                    let (a, b) = (off(*a), off(*b));
                    if (a.abs() - b.abs()).abs() <= 1e-9 { a.total_cmp(&b) } else { a.abs().total_cmp(&b.abs()) }
                };
                match (0..n).filter(|&j| sharp(j) || (!o.corners && off(j).abs() <= near)).min_by(less) {
                    Some(j) => wire[j].start(),
                    None => {
                        let row = Row::of(wire.clone(), vec![0], &o.dial, false);
                        let (c, s) = row.comes_to(want);
                        row.cut(c, &[s], &o.dial)[1].start()
                    }
                }
            };
            at[i] = want + wrapped(o.dial.angle(p) - want);
            places[o.k] = vec![p];
        }
        let mut turned = vec![0.0; whole.len()];
        for (i, o) in list.iter().enumerate() {
            turned[o.k] = at[i] - at[0];
        }
        (places, turned)
    }
}
