//! Where a spline is nearest a point, and the equation that puts a point on one.
//!
//! The equation's value is the point's distance from the curve, with a sign for the side it's on, and the curve is only
//! what's between its ends. So it takes one freedom as a circle does, with no unknown for the place along the curve that
//! everything else would have to know about. The nearest place is found anew at each evaluation, among every span, and where
//! it is the distance doesn't change to first order as that place slides, so the gradient needs nothing from it either.

use crate::model::P2;
use crate::spline::{SplineShape, MAX_DEGREE};

/// A control point times its weight, and the weight, about the point that's being looked for.
type H = [f64; 3];

/// Part of one span as a Bezier curve, with the span's parameters it runs between.
#[derive(Clone, Copy)]
struct Piece {
    b: [H; MAX_DEGREE + 1],
    t: [f64; 2],
    depth: u32,
}

/// Pieces are halved at most this often, which is as far as a parameter's digits go.
const DEEPEST: u32 = 48;

fn flat(h: H) -> P2 {
    [h[0] / h[2], h[1] / h[2]]
}

fn square(a: P2) -> f64 {
    a[0] * a[0] + a[1] * a[1]
}

fn middle(a: H, b: H, s: f64) -> H {
    [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s]
}

/// The square of the distance from the origin to a box round these points, which hold the curve they control.
fn at_least(points: impl Iterator<Item = P2>) -> f64 {
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for q in points {
        for k in 0..2 {
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
        }
    }
    square([lo[0].max(-hi[0]).max(0.0), lo[1].max(-hi[1]).max(0.0)])
}

/// What's nearest so far.
struct Best {
    square: f64,
    t: f64,
}

impl Best {
    fn see(&mut self, at: P2, t: f64) {
        let d = square(at);
        if d < self.square {
            *self = Best { square: d, t };
        }
    }
}

impl Piece {
    /// Knot span `k` of the curve, by its polar form: a Bezier point is the form at so many of the span's start and the rest
    /// its end.
    fn of(curve: &Curve, k: usize, from: P2) -> Piece {
        let (p, knots) = (curve.shape.degree, &curve.shape.knots);
        let t = [knots[k], knots[k + 1]];
        let mut b = [[0.0; 3]; MAX_DEGREE + 1];
        for (ends, out) in b.iter_mut().enumerate().take(p + 1) {
            let mut d = [[0.0; 3]; MAX_DEGREE + 1];
            for (i, q) in d.iter_mut().enumerate().take(p + 1) {
                let (at, w) = (curve.point(k - p + i), curve.shape.weights[k - p + i]);
                *q = [(at[0] - from[0]) * w, (at[1] - from[1]) * w, w];
            }
            for r in 1..=p {
                let u = if r <= ends { t[1] } else { t[0] };
                for j in (r..=p).rev() {
                    let (lo, hi) = (knots[k - p + j], knots[k + 1 + j - r]);
                    d[j] = middle(d[j - 1], d[j], (u - lo) / (hi - lo));
                }
            }
            *out = d[p];
        }
        Piece { b, t, depth: 0 }
    }

    fn halves(&self, p: usize) -> [Piece; 2] {
        let mid = (self.t[0] + self.t[1]) / 2.0;
        let mut d = self.b;
        let mut out = [Piece { t: [self.t[0], mid], depth: self.depth + 1, ..*self }, Piece { t: [mid, self.t[1]], depth: self.depth + 1, ..*self }];
        for r in 0..=p {
            out[0].b[r] = d[0];
            out[1].b[p - r] = d[p - r];
            for j in 0..p - r {
                d[j] = middle(d[j], d[j + 1], 0.5);
            }
        }
        out
    }

    /// Whether it runs so nearly straight and evenly that a step by its slope can be trusted.
    fn is_even(&self, p: usize) -> bool {
        let (a, z) = (flat(self.b[0]), flat(self.b[p]));
        let chord = [z[0] - a[0], z[1] - a[1]];
        let most = 0.01 * square(chord);
        (1..p).all(|j| {
            let (q, f) = (flat(self.b[j]), j as f64 / p as f64);
            square([q[0] - a[0] - chord[0] * f, q[1] - a[1] - chord[1] * f]) <= most
        }) && (1..=p).all(|j| (self.b[j][2] / self.b[0][2] - 1.0).abs() < 0.2)
    }

    /// Where it is at `s` from 0 to 1, and its first two derivatives there.
    fn at(&self, p: usize, s: f64) -> [P2; 3] {
        let mut d = self.b;
        let (mut first, mut second) = ([0.0; 3], [0.0; 3]);
        for r in 1..=p {
            if r + 1 == p {
                let k = (p * (p - 1)) as f64;
                second = std::array::from_fn(|c| (d[2][c] - 2.0 * d[1][c] + d[0][c]) * k);
            }
            if r == p {
                first = std::array::from_fn(|c| (d[1][c] - d[0][c]) * p as f64);
            }
            for j in 0..=p - r {
                d[j] = middle(d[j], d[j + 1], s);
            }
        }
        let w = d[0][2];
        let at = flat(d[0]);
        let v: P2 = std::array::from_fn(|c| (first[c] - at[c] * first[2]) / w);
        let a: P2 = std::array::from_fn(|c| (second[c] - 2.0 * v[c] * first[2] - at[c] * second[2]) / w);
        [at, v, a]
    }

    /// Goes to the nearest place in an even piece.
    fn settle(&self, p: usize, best: &mut Best) {
        let (a, z) = (flat(self.b[0]), flat(self.b[p]));
        let chord = [z[0] - a[0], z[1] - a[1]];
        let mut s = (-(a[0] * chord[0] + a[1] * chord[1]) / square(chord).max(1e-300)).clamp(0.0, 1.0);
        for _ in 0..30 {
            let [at, v, bend] = self.at(p, s);
            let t = if s == 0.0 {
                self.t[0]
            } else if s == 1.0 {
                self.t[1]
            } else {
                self.t[0] + (self.t[1] - self.t[0]) * s
            };
            best.see(at, t);
            let (slope, speed) = (at[0] * v[0] + at[1] * v[1], square(v));
            let curved = speed + at[0] * bend[0] + at[1] * bend[1];
            let next = (s - slope / if curved > 0.1 * speed { curved } else { speed.max(1e-300) }).clamp(0.0, 1.0);
            if (next - s).abs() <= 1e-16 {
                break;
            }
            s = next;
        }
    }
}

/// A spline with its control points taken from the solver's variables.
pub(crate) struct Curve<'a> {
    pub shape: &'a SplineShape,
    /// The control points, x then y of each.
    pub coords: &'a [f64],
}

/// A place on the curve that a point is held against.
pub(crate) struct Foot {
    pub t: f64,
    pub at: P2,
    /// The way the curve goes there, as a unit.
    pub along: P2,
}

impl Curve<'_> {
    fn point(&self, i: usize) -> P2 {
        [self.coords[2 * i], self.coords[2 * i + 1]]
    }

    fn eval(&self, k: usize, t: f64) -> (P2, P2) {
        self.shape.eval_in(k, t, |i| self.point(i))
    }

    /// The parameter of the nearest place to `from`, of the whole curve and not only of the part near some start.
    pub fn nearest(&self, from: P2) -> f64 {
        let (p, n) = (self.shape.degree, self.shape.points.len());
        let ends = self.shape.domain();
        let away = |i: usize| {
            let q = self.point(i);
            [q[0] - from[0], q[1] - from[1]]
        };
        let mut best = Best { square: square(away(0)), t: ends.0 };
        best.see(away(n - 1), ends.1);
        // A span lies within its own control points, so one whose box is further off than what's found needn't be looked at.
        let mut spans: Vec<(f64, usize)> =
            (p..n).filter(|&k| self.shape.knots[k + 1] > self.shape.knots[k]).map(|k| (at_least((k - p..=k).map(away)), k)).collect();
        spans.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut left: Vec<Piece> = Vec::new();
        for (bound, k) in spans {
            if bound >= best.square {
                break;
            }
            left.push(Piece::of(self, k, from));
            while let Some(piece) = left.pop() {
                let points = &piece.b[..=p];
                if at_least(points.iter().map(|h| flat(*h))) >= best.square {
                    continue;
                }
                best.see(flat(points[0]), piece.t[0]);
                best.see(flat(points[p]), piece.t[1]);
                if piece.is_even(p) {
                    piece.settle(p, &mut best);
                } else if piece.depth < DEEPEST {
                    let [a, b] = piece.halves(p);
                    let near = |x: &Piece| at_least(x.b[..=p].iter().map(|h| flat(*h)));
                    let (first, second) = if near(&a) <= near(&b) { (a, b) } else { (b, a) };
                    left.push(second);
                    left.push(first);
                }
            }
        }
        best.t
    }

    /// Whether going along the curve from one parameter to another gets nearer `to` all the way: directly, or over the ends if
    /// they meet.
    pub fn gets_nearer_all_the_way(&self, from: f64, until: f64, to: P2) -> bool {
        const LOOKS: usize = 40;
        let (t0, t1) = self.shape.domain();
        let slides = |stretches: &[[f64; 2]]| {
            let mut last = f64::INFINITY;
            stretches.iter().all(|[a, b]| {
                (0..=LOOKS).all(|i| {
                    let t = a + (b - a) * i as f64 / LOOKS as f64;
                    let q = self.eval(self.shape.span_of(t), t).0;
                    let d = (q[0] - to[0]).hypot(q[1] - to[1]);
                    let nearer = d <= last * (1.0 + 1e-12);
                    last = d;
                    nearer
                })
            })
        };
        let (first, last) = (self.point(0), self.point(self.shape.points.len() - 1));
        let over_the_ends = if until < from { [[from, t1], [t0, until]] } else { [[from, t0], [t1, until]] };
        slides(&[[from, until]]) || (first[0] - last[0]).hypot(first[1] - last[1]) < 1e-9 && slides(&over_the_ends)
    }

    /// The way the curve goes at `t`, as part of span `k`, which `t` is in or at an end of.
    fn along(&self, k: usize, t: f64) -> P2 {
        let (at, v) = self.eval(k, t);
        let (a, b) = (self.shape.knots[k], self.shape.knots[k + 1]);
        let mut extent = 0.0f64;
        for i in k - self.shape.degree..=k {
            let q = self.point(i);
            extent = extent.max((q[0] - at[0]).abs()).max((q[1] - at[1]).abs());
        }
        let mut way = v;
        if square(v).sqrt() * (b - a) <= 1e-10 * extent {
            // The curve stands still for a moment, as where control points are in one place. Go by where it is a little on.
            let step = (b - a) * 1e-4;
            let (from, to) = if t + step <= b { (at, self.eval(k, t + step).0) } else { (self.eval(k, t - step).0, at) };
            way = [to[0] - from[0], to[1] - from[1]];
        }
        let l = square(way).sqrt();
        if l > 0.0 {
            [way[0] / l, way[1] / l]
        } else {
            [1.0, 0.0]
        }
    }

    pub fn foot(&self, t: f64) -> Foot {
        let k = self.shape.span_of(t);
        Foot { t, at: self.eval(k, t).0, along: self.along(k, t) }
    }

    /// How far `from` is off the curve, on the left if it's more than nothing. `g` gets the gradient: by the point first,
    /// then by each control point.
    pub fn off(&self, from: P2, tolerance: f64, g: &mut [f64]) -> f64 {
        let foot = self.foot(self.nearest(from));
        let along = foot.along;
        let d = [from[0] - foot.at[0], from[1] - foot.at[1]];
        let (past, side) = (d[0] * along[0] + d[1] * along[1], d[1] * along[0] - d[0] * along[1]);
        let away = square(d).sqrt();
        let (value, u) = if past.abs() <= (0.5 * tolerance).max(1e-7 * away) {
            (side, [-along[1], along[0]])
        } else {
            // Past an end, or outside a corner, the way back is straight to it.
            let s = if side < 0.0 { -1.0 } else { 1.0 };
            (s * away, [s * d[0] / away, s * d[1] / away])
        };
        g[..2].copy_from_slice(&u);
        if g.len() > 2 {
            g[2..].fill(0.0);
            let (p, k) = (self.shape.degree, self.shape.span_of(foot.t));
            let basis = self.shape.basis(k, foot.t);
            let weight = |j: usize| basis[j] * self.shape.weights[k - p + j];
            let total: f64 = (0..=p).map(weight).sum();
            for j in 0..=p {
                let share = weight(j) / total;
                g[2 + 2 * (k - p + j)] = -share * u[0];
                g[3 + 2 * (k - p + j)] = -share * u[1];
            }
        }
        value
    }
}

impl SplineShape {
    /// The parameter where the curve is nearest a point, and the place itself. Of several as near, it's one of them.
    pub fn nearest(&self, from: P2) -> (f64, P2) {
        let coords: Vec<f64> = self.points.iter().flatten().copied().collect();
        let t = Curve { shape: self, coords: &coords }.nearest(from);
        (t, self.eval(t).0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Rng;

    fn coords(s: &SplineShape) -> Vec<f64> {
        s.points.iter().flatten().copied().collect()
    }

    /// Splines of every degree: some rational with very uneven weights, some with repeated knots, some closed.
    fn random(rng: &mut Rng) -> SplineShape {
        let degree = rng.int(1, 7) as usize;
        let spans = rng.int(1, 6) as usize;
        let mut inner = Vec::new();
        for i in 1..spans {
            let times = if rng.chance(0.3) { rng.int(1, degree as i64) as usize } else { 1 };
            inner.extend(vec![i as f64 + rng.range(-0.4, 0.4); times]);
        }
        let mut knots = vec![0.0; degree + 1];
        knots.extend(&inner);
        knots.extend(vec![spans as f64; degree + 1]);
        let n = knots.len() - degree - 1;
        let mut points: Vec<P2> = (0..n).map(|_| [rng.range(-10.0, 10.0), rng.range(-10.0, 10.0)]).collect();
        if rng.chance(0.3) {
            points[n - 1] = points[0];
        }
        let weights = (0..n).map(|_| if rng.chance(0.5) { 1.0 } else { 10f64.powf(rng.range(-2.0, 2.0)) }).collect();
        SplineShape::new(degree, knots, points, weights).unwrap()
    }

    /// No sample of the curve is nearer than what `nearest` finds.
    #[test]
    fn nothing_on_the_curve_is_nearer() {
        let mut rng = Rng::new(77);
        for round in 0..3000 {
            let s = random(&mut rng);
            let from = [rng.range(-15.0, 15.0), rng.range(-15.0, 15.0)];
            let (_, at) = s.nearest(from);
            let found = (at[0] - from[0]).hypot(at[1] - from[1]);
            let (t0, t1) = s.domain();
            for i in 0..=2000 {
                let q = s.eval(t0 + (t1 - t0) * i as f64 / 2000.0).0;
                let d = (q[0] - from[0]).hypot(q[1] - from[1]);
                assert!(d >= found - 1e-9, "{round}: {d} is nearer than {found}: {s:?} {from:?}");
            }
            // And a point of the curve is on it.
            let on = s.eval(t0 + (t1 - t0) * rng.range(0.0, 1.0)).0;
            let back = s.nearest(on).1;
            assert!((on[0] - back[0]).hypot(on[1] - back[1]) < 1e-10, "{round}: {on:?} {back:?} {s:?}");
        }
    }

    #[test]
    fn its_gradient_matches_central_differences() {
        let mut rng = Rng::new(78);
        let mut creases = 0;
        for round in 0..1500 {
            let s = random(&mut rng);
            let mut x = vec![rng.range(-12.0, 12.0), rng.range(-12.0, 12.0)];
            x.extend(coords(&s));
            let value = |x: &[f64], g: &mut [f64]| Curve { shape: &s, coords: &x[2..] }.off([x[0], x[1]], 1e-9, g);
            let mut g = vec![0.0; x.len()];
            let mut scratch = g.clone();
            let v = value(&x, &mut g);
            for i in 0..x.len() {
                let h = 1e-6;
                let keep = x[i];
                x[i] = keep + h;
                let up = value(&x, &mut scratch);
                x[i] = keep - h;
                let down = value(&x, &mut scratch);
                x[i] = keep;
                // Where two places are about as near, or on the line out from an end, the distance has a crease, and its slope
                // is between those on the two sides.
                let (ahead, behind) = ((up - v) / h, (v - down) / h);
                let sharp = (ahead - behind).abs() > 1e-3;
                creases += usize::from(sharp);
                let (lo, hi) = if sharp { (ahead.min(behind), ahead.max(behind)) } else { ((ahead + behind) / 2.0, (ahead + behind) / 2.0) };
                assert!(g[i] > lo - 1e-5 && g[i] < hi + 1e-5, "{round}, variable {i}: analytic {} numeric {lo} to {hi}", g[i]);
            }
        }
        assert!(creases < 300, "{creases}");
    }
}
