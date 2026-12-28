//! A rational B-spline in a sketch: control points the solver can move, with weights and knots that stay
//! put. This crate has no dependencies, so it evaluates these for itself, and the kernel's own spline
//! takes over once a sketch becomes a profile.

use crate::model::P2;
use std::sync::OnceLock;

/// The highest degree a sketch spline can have, which is the kernel's limit too.
pub const MAX_DEGREE: usize = 7;

#[derive(Clone, Debug, PartialEq)]
pub struct SplineShape {
    pub degree: usize,
    /// Clamped: the first and last repeat `degree + 1` times, so the curve starts and ends on its end
    /// control points. Never decreasing.
    pub knots: Vec<f64>,
    pub points: Vec<P2>,
    pub weights: Vec<f64>,
    /// The parameters of the points it was drawn through, as many as control points, from one end to the other. The curve's
    /// places there are points of the sketch, `7.t0`, `7.t1` and on, and what stays put when it's solved is those and not
    /// the control points. Empty if it wasn't drawn through points, or they aren't to be kept.
    pub through_at: Vec<f64>,
}

/// The least say a control point can have at its own through-point. With none, the points wouldn't settle the curve, and
/// with next to none, a small move of one would throw the curve a long way.
const LEAST_SAY: f64 = 1e-4;

fn gauss_16() -> &'static [(f64, f64)] {
    static RULE: OnceLock<Vec<(f64, f64)>> = OnceLock::new();
    RULE.get_or_init(|| {
        let n = 16;
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let mut x = (std::f64::consts::PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
            let mut dp = 0.0;
            for _ in 0..100 {
                let (mut p0, mut p1) = (1.0, x);
                for k in 2..=n {
                    let k = k as f64;
                    let p2 = ((2.0 * k - 1.0) * x * p1 - (k - 1.0) * p0) / k;
                    p0 = p1;
                    p1 = p2;
                }
                dp = n as f64 * (x * p1 - p0) / (x * x - 1.0);
                let dx = p1 / dp;
                x -= dx;
                if dx.abs() < 1e-16 {
                    break;
                }
            }
            out.push((x, 2.0 / ((1.0 - x * x) * dp * dp)));
        }
        out
    })
}

impl SplineShape {
    /// A spline from its control data, checked.
    pub fn new(degree: usize, knots: Vec<f64>, points: Vec<P2>, weights: Vec<f64>) -> Result<SplineShape, String> {
        let shape = SplineShape { degree, knots, points, weights, through_at: Vec::new() };
        shape.check()?;
        Ok(shape)
    }

    /// Whether the numbers make a spline.
    pub fn check(&self) -> Result<(), String> {
        let (p, n) = (self.degree, self.points.len());
        if !(1..=MAX_DEGREE).contains(&p) {
            return Err(format!("a spline's degree must be from 1 to {MAX_DEGREE}, not {p}"));
        }
        if n < p + 1 {
            return Err(format!("a spline of degree {p} needs at least {} control points, not {n}", p + 1));
        }
        if self.weights.len() != n {
            return Err(format!("a spline has {} weights for {n} control points", self.weights.len()));
        }
        if self.knots.len() != n + p + 1 {
            return Err(format!("a spline with {n} control points of degree {p} needs {} knots, not {}", n + p + 1, self.knots.len()));
        }
        if !self.points.iter().flatten().all(|v| v.is_finite()) {
            return Err("a spline has a control point that isn't a finite number".to_string());
        }
        if !self.weights.iter().all(|w| w.is_finite() && *w > 0.0) {
            return Err("a spline's weights must all be positive".to_string());
        }
        if !self.knots.iter().all(|k| k.is_finite()) || self.knots.windows(2).any(|w| w[1] < w[0]) {
            return Err("a spline's knots must be finite and never decrease".to_string());
        }
        let (first, last) = (self.knots[0], self.knots[self.knots.len() - 1]);
        if !(last > first) || self.knots[p] != first || self.knots[self.knots.len() - 1 - p] != last {
            return Err(format!("a spline's first and last knots must each repeat {} times", p + 1));
        }
        let mut run = 1;
        for w in self.knots[p..=self.knots.len() - 1 - p].windows(2) {
            run = if w[0] == w[1] { run + 1 } else { 1 };
            if run > p && w[1] != last && w[0] != first {
                return Err(format!("a spline's interior knot repeats more than {p} times"));
            }
        }
        self.check_through()
    }

    fn check_through(&self) -> Result<(), String> {
        let (at, n) = (&self.through_at, self.points.len());
        if at.is_empty() {
            return Ok(());
        }
        if at.len() != n {
            return Err(format!("a spline has {} through-points for {n} control points, and needs as many", at.len()));
        }
        if !at.iter().all(|t| t.is_finite()) || at.windows(2).any(|w| !(w[1] > w[0])) {
            return Err("the parameters of a spline's through-points must be finite and rise".to_string());
        }
        if (at[0], at[n - 1]) != self.domain() {
            return Err("the first and last of a spline's through-points must be at its ends, on its first and last knots".to_string());
        }
        for k in 0..n {
            let (first, say) = self.say_at(at[k]);
            if !(k >= first && k < first + say.len() && say[k - first] >= LEAST_SAY) {
                return Err(format!("a spline's through-points don't settle its shape: control point {k} has no say, or next to none, at through-point {k}"));
            }
        }
        Ok(())
    }

    /// This spline with its points at these parameters kept. See `through_at`.
    pub fn keeping(mut self, through_at: Vec<f64>) -> Result<SplineShape, String> {
        self.through_at = through_at;
        self.check()?;
        Ok(self)
    }

    /// The curve's place at through-point `i`, if it has one.
    pub fn through_point(&self, i: usize) -> Option<P2> {
        self.through_at.get(i).map(|t| self.eval(*t).0)
    }

    /// The share each control point has in the curve's place at `t`, from the first that has any. They add up to 1.
    pub(crate) fn say_at(&self, t: f64) -> (usize, Vec<f64>) {
        let span = self.span_of(t);
        let first = span - self.degree;
        let mut say = self.basis(span, t);
        for (b, w) in say.iter_mut().zip(&self.weights[first..]) {
            *b *= w;
        }
        let all: f64 = say.iter().sum();
        say.iter_mut().for_each(|b| *b /= all);
        (first, say)
    }

    /// A polynomial spline with evenly spaced knots, in units of its control polygon's length.
    pub fn uniform(degree: usize, points: Vec<P2>) -> Result<SplineShape, String> {
        let n = points.len();
        if degree < 1 || n < degree + 1 {
            return Err(format!("a spline of degree {degree} needs at least {} control points, not {n}", degree + 1));
        }
        let total: f64 = points.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum();
        let intervals = n - degree;
        let step = total.max(1e-12) / intervals as f64;
        let mut knots = vec![0.0; degree + 1];
        for i in 1..intervals {
            knots.push(step * i as f64);
        }
        knots.extend(vec![step * intervals as f64; degree + 1]);
        let weights = vec![1.0; n];
        SplineShape::new(degree, knots, points, weights)
    }

    /// The smooth curve through these points: cubic if there are at least four, spaced by the chords
    /// between them. Only its control points stay in the sketch, so moving one later won't keep the curve
    /// on these points.
    pub fn through(points: &[P2]) -> Result<SplineShape, String> {
        let n = points.len();
        if n < 2 {
            return Err("a curve through points needs at least two of them".to_string());
        }
        let degree = 3.min(n - 1);
        let mut u = vec![0.0; n];
        for i in 1..n {
            let chord = (points[i][0] - points[i - 1][0]).hypot(points[i][1] - points[i - 1][1]);
            if !(chord > 1e-9) {
                return Err(format!("through-points {} and {i} are in one place", i - 1));
            }
            u[i] = u[i - 1] + chord;
        }
        let mut knots = vec![0.0; degree + 1];
        for j in 1..n - degree {
            knots.push(u[j..j + degree].iter().sum::<f64>() / degree as f64);
        }
        knots.extend(vec![u[n - 1]; degree + 1]);
        // Banded and totally positive, so elimination without pivoting is stable.
        let band = degree;
        let mut rows = vec![vec![0.0; 2 * band + 1]; n];
        let shape = SplineShape { degree, knots: knots.clone(), points: vec![[0.0, 0.0]; n], weights: vec![1.0; n], through_at: Vec::new() };
        for (k, row) in rows.iter_mut().enumerate() {
            let span = shape.span_of(u[k]);
            let basis = shape.basis(span, u[k]);
            for (b, value) in basis.iter().enumerate() {
                row[span - degree + b + band - k] = *value;
            }
        }
        let mut rhs = points.to_vec();
        for k in 0..n {
            let pivot = rows[k][band];
            for below in k + 1..(k + band + 1).min(n) {
                let offset = below - k;
                let f = rows[below][band - offset] / pivot;
                if f == 0.0 {
                    continue;
                }
                for c in 0..=band {
                    let value = rows[k][band + c];
                    rows[below][band - offset + c] -= f * value;
                }
                let r = rhs[k];
                rhs[below] = [rhs[below][0] - r[0] * f, rhs[below][1] - r[1] * f];
            }
        }
        let mut solved = vec![[0.0; 2]; n];
        for k in (0..n).rev() {
            let mut sum = rhs[k];
            for c in 1..=band {
                if k + c < n {
                    sum = [sum[0] - solved[k + c][0] * rows[k][band + c], sum[1] - solved[k + c][1] * rows[k][band + c]];
                }
            }
            solved[k] = [sum[0] / rows[k][band], sum[1] / rows[k][band]];
        }
        SplineShape::new(degree, knots, solved, vec![1.0; n])
    }

    pub fn domain(&self) -> (f64, f64) {
        (self.knots[0], self.knots[self.knots.len() - 1])
    }

    /// The knot interval holding `t`.
    pub(crate) fn span_of(&self, t: f64) -> usize {
        let (p, n) = (self.degree, self.points.len());
        let mut k = if t >= self.knots[n] { n - 1 } else { self.knots.partition_point(|&u| u <= t).saturating_sub(1).clamp(p, n - 1) };
        while k > p && self.knots[k + 1] <= self.knots[k] {
            k -= 1;
        }
        k
    }

    pub(crate) fn basis(&self, span: usize, t: f64) -> Vec<f64> {
        let p = self.degree;
        let mut out = vec![0.0; p + 1];
        out[0] = 1.0;
        let (mut left, mut right) = (vec![0.0; p + 1], vec![0.0; p + 1]);
        for j in 1..=p {
            left[j] = t - self.knots[span + 1 - j];
            right[j] = self.knots[span + j] - t;
            let mut saved = 0.0;
            for r in 0..j {
                let temp = out[r] / (right[r + 1] + left[j - r]);
                out[r] = saved + right[r + 1] * temp;
                saved = left[j - r] * temp;
            }
            out[j] = saved;
        }
        out
    }

    /// The point and its derivative with respect to `t`, by de Boor's algorithm in homogeneous form.
    pub fn eval(&self, t: f64) -> (P2, P2) {
        let (u0, u1) = self.domain();
        let t = t.clamp(u0, u1);
        self.eval_in(self.span_of(t), t, |i| self.points[i])
    }

    /// As `eval`, as part of knot span `k`, which `t` is in or at an end of, with control points from elsewhere.
    pub(crate) fn eval_in(&self, k: usize, t: f64, point: impl Fn(usize) -> P2) -> (P2, P2) {
        let p = self.degree;
        let mut d = [[0.0f64; 3]; MAX_DEGREE + 1];
        for i in 0..=p {
            let (q, w) = (point(k - p + i), self.weights[k - p + i]);
            d[i] = [q[0] * w, q[1] * w, w];
        }
        let mut last_difference = [0.0; 3];
        for r in 1..=p {
            for j in (r..=p).rev() {
                let (lo, hi) = (self.knots[k - p + j], self.knots[k + 1 + j - r]);
                let alpha = (t - lo) / (hi - lo);
                if r == p {
                    let scale = p as f64 / (hi - lo);
                    last_difference = [(d[j][0] - d[j - 1][0]) * scale, (d[j][1] - d[j - 1][1]) * scale, (d[j][2] - d[j - 1][2]) * scale];
                }
                for c in 0..3 {
                    d[j][c] = d[j - 1][c] + (d[j][c] - d[j - 1][c]) * alpha;
                }
            }
        }
        let [x, y, w] = d[p];
        let at = [x / w, y / w];
        let [dx, dy, dw] = last_difference;
        (at, [(dx - at[0] * dw) / w, (dy - at[1] * dw) / w])
    }

    /// The parameters where the curve has a knot, from first to last, each once.
    pub fn breaks(&self) -> Vec<f64> {
        let mut out = self.knots.clone();
        out.dedup();
        out
    }

    /// Twice the area this piece sweeps about the origin: the integral of `x dy - y dx`. It's exact to
    /// rounding for a polynomial spline, and very nearly so for a rational one.
    pub fn twice_area(&self, t0: f64, t1: f64) -> f64 {
        let (lo, hi) = (t0.min(t1), t0.max(t1));
        let mut stops = vec![lo];
        stops.extend(self.breaks().into_iter().filter(|&k| k > lo && k < hi));
        stops.push(hi);
        let mut sum = 0.0;
        for w in stops.windows(2) {
            let (mid, half) = ((w[0] + w[1]) / 2.0, (w[1] - w[0]) / 2.0);
            for &(x, weight) in gauss_16() {
                let (p, d) = self.eval(mid + half * x);
                sum += (p[0] * d[1] - p[1] * d[0]) * weight * half;
            }
        }
        if t1 >= t0 {
            sum
        } else {
            -sum
        }
    }

    /// The bounds of the control points behind each knot interval, which hold that piece of the curve.
    pub(crate) fn hulls(&self) -> Vec<[f64; 4]> {
        let (p, n) = (self.degree, self.points.len());
        let held = |k: usize| self.points[k - p..=k].iter().fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], |b, q| [b[0].min(q[0]), b[1].min(q[1]), b[2].max(q[0]), b[3].max(q[1])]);
        (p..n).filter(|&k| self.knots[k + 1] > self.knots[k]).map(held).collect()
    }

    /// Whether it's certain that no two places at least `step` apart by parameter are within `gap` of each other. It says no
    /// where that can't be told this way, as for one with different weights, or one that closes on itself.
    ///
    /// Two knot intervals whose control points are apart are apart themselves. For two that are nearer, it goes by how the
    /// curve moves from one to the other: its derivative is always a mean of the derivative's own control vectors there, so if
    /// all of those go forward along one direction by at least some speed, so does the curve.
    pub(crate) fn keeps_apart(&self, step: f64, gap: f64) -> bool {
        let (p, n) = (self.degree, self.points.len());
        if self.weights.iter().any(|w| *w != self.weights[0]) {
            return false;
        }
        // One vector between each two control points. Where the curve could jump there's none.
        let mut speeds = Vec::with_capacity(n - 1);
        for i in 0..n - 1 {
            let over = self.knots[i + p + 1] - self.knots[i + 1];
            if !(over > 0.0) {
                return false;
            }
            let (a, b) = (self.points[i], self.points[i + 1]);
            speeds.push([(b[0] - a[0]) * p as f64 / over, (b[1] - a[1]) * p as f64 / over]);
        }
        let intervals: Vec<usize> = (p..n).filter(|&k| self.knots[k + 1] > self.knots[k]).collect();
        let hulls = self.hulls();
        let size = self.points.iter().flatten().fold(0.0f64, |m, v| m.max(v.abs()));
        let clear = gap + 1e-9 * (1.0 + size);
        for (i, &from) in intervals.iter().enumerate() {
            for (j, &to) in intervals.iter().enumerate().skip(i) {
                let (a, b) = (&hulls[i], &hulls[j]);
                if a[2] + clear < b[0] || b[2] + clear < a[0] || a[3] + clear < b[1] || b[3] + clear < a[1] {
                    continue;
                }
                let (first, last) = (self.points[from - p], self.points[to]);
                let way = [last[0] - first[0], last[1] - first[1]];
                let long = way[0].hypot(way[1]);
                let slowest = speeds[from - p..to].iter().map(|v| (v[0] * way[0] + v[1] * way[1]) / long).fold(f64::INFINITY, f64::min);
                if !(slowest * step > clear) {
                    return false;
                }
            }
        }
        true
    }

    /// The bounds of its control points, which hold the curve.
    pub fn bounds(&self) -> [f64; 4] {
        let mut b = [f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY];
        for q in &self.points {
            b = [b[0].min(q[0]), b[1].min(q[1]), b[2].max(q[0]), b[3].max(q[1])];
        }
        b
    }
}
