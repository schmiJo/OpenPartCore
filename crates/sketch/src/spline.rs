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
    /// the control points. One or two fewer leave an end room to turn while they all stay: see `room`. Empty if it wasn't drawn through points, or they aren't to be kept. A closed spline's has each
    /// point once, the one where it closes first: its inner knots, and the first.
    pub through_at: Vec<f64>,
    /// It ends where it starts, and goes on there with the same direction and speed, and from degree 3 with the same bend. The
    /// sketch holds it to that when it's solved.
    pub closed: bool,
}

/// One condition for a spline to close smoothly: these shares of these control points add up to nothing.
pub(crate) type Seam = Vec<(usize, f64)>;

/// What an end's direction costs to turn where it has room to, against what the points cost. It's there to say where the end
/// goes, and little enough that the points don't give way for it.
pub(crate) const TURNING: f64 = 1e-6;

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
        let shape = SplineShape { degree, knots, points, weights, through_at: Vec::new(), closed: false };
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
        if self.closed {
            if p < 2 || n < p + 3 {
                return Err(format!("a closed spline needs degree 2 or more and at least {} control points, not degree {p} and {n}", p.max(2) + 3));
            }
            if self.weights.iter().any(|w| *w != self.weights[0]) {
                return Err("a closed spline's weights must all be the same".to_string());
            }
            if !(self.knots[p + 1] > first && self.knots[n - 1] < last) {
                return Err(format!("a closed spline's first and last knots must each repeat {} times and no more", p + 1));
            }
        }
        self.check_through()
    }

    /// What holds a closed spline together: that it ends where it starts, and that its slope and its bend are the same there.
    /// Each is scaled to be about as large as what it's off by. The first is always the two ends.
    pub(crate) fn seam(&self) -> Vec<Seam> {
        if !self.closed {
            return Vec::new();
        }
        let (p, n) = (self.degree, self.points.len());
        let (first, last) = self.domain();
        let (a, b) = (self.knots[p + 1] - first, self.knots[p + 2] - first);
        let (c, d) = (last - self.knots[n - 1], last - self.knots[n - 2]);
        let mut out = vec![vec![(0, 1.0), (n - 1, -1.0)], vec![(0, 1.0), (1, -c / (a + c)), (n - 2, -a / (a + c))]];
        if p >= 3 {
            let bend = [(0, 1.0 / (a * a)), (1, -1.0 / (a * b) - 1.0 / (a * a)), (2, 1.0 / (a * b)), (n - 3, -1.0 / (c * d)), (n - 2, 1.0 / (c * d) + 1.0 / (c * c)), (n - 1, -1.0 / (c * c))];
            // The largest first, which the rest are measured by.
            let lead = if bend[1].1.abs() >= bend[4].1.abs() { 1 } else { 4 };
            let mut row = vec![(bend[lead].0, 1.0)];
            row.extend((0..6).filter(|i| *i != lead).map(|i| (bend[i].0, bend[i].1 / bend[lead].1)));
            out.push(row);
        }
        out
    }

    fn check_through(&self) -> Result<(), String> {
        let (at, n) = (&self.through_at, self.points.len());
        if at.is_empty() {
            return Ok(());
        }
        if self.closed {
            // The curve through points at its knots is settled whatever they are.
            if self.degree != 3 || at.len() != n - 3 || at[..] != self.knots[3..n] || at.windows(2).any(|w| !(w[1] > w[0])) {
                return Err(format!(
                    "a closed spline can be kept through points if its degree is 3, and then its through-points are its first knot and its inner ones, {} of them, each once",
                    n - 3
                ));
            }
            return Ok(());
        }
        if at.len() > n || at.len() + 2 < n || at.len() < 2 {
            return Err(format!("a spline has {} through-points for {n} control points, and needs as many, or one fewer for each end that has room to turn", at.len()));
        }
        if at.len() < n && self.degree < 2 {
            return Err("a spline of degree 1 has no room for an end to turn, and needs as many through-points as control points".to_string());
        }
        if !at.iter().all(|t| t.is_finite()) || at.windows(2).any(|w| !(w[1] > w[0])) {
            return Err("the parameters of a spline's through-points must be finite and rise".to_string());
        }
        if (at[0], at[at.len() - 1]) != self.domain() {
            return Err("the first and last of a spline's through-points must be at its ends, on its first and last knots".to_string());
        }
        let shift = self.room()[0] as usize;
        for k in 0..at.len() {
            let own = self.settled_by(k, shift);
            if self.say_of(own, at[k]) < LEAST_SAY {
                return Err(format!("a spline's through-points don't settle its shape: control point {own} has no say, or next to none, at through-point {k}"));
            }
        }
        Ok(())
    }

    /// The control point that through-point `k` settles, the rest being settled by the others. `shift` is 1 if the start has room.
    fn settled_by(&self, k: usize, shift: usize) -> usize {
        match k {
            0 => 0,
            k if k + 1 == self.through_at.len() => self.points.len() - 1,
            k => k + shift,
        }
    }

    /// The share control point `i` has in the curve's place at `t`.
    fn say_of(&self, i: usize, t: f64) -> f64 {
        let (first, say) = self.say_at(t);
        i.checked_sub(first).and_then(|j| say.get(j)).copied().unwrap_or(0.0)
    }

    /// Whether the start and the end have room to turn while the curve stays on its through-points: with two fewer of those than
    /// control points both do, and with one fewer the end where the points settle the rest best, by the least share any has.
    pub fn room(&self) -> [bool; 2] {
        let (n, m) = (self.points.len(), self.through_at.len());
        if self.closed || m == 0 || m >= n {
            return [false, false];
        }
        if m + 2 <= n {
            return [true, true];
        }
        let least = |shift: usize| (1..m - 1).map(|k| self.say_of(k + shift, self.through_at[k])).fold(1.0, f64::min);
        let start = least(1) >= least(0);
        [start, !start]
    }

    /// The same curve with room for its ends to turn, with one control point more for each: see `room`. It has to be kept
    /// through as many points as it has control points.
    pub fn with_room(&self, start: bool, end: bool) -> Result<SplineShape, String> {
        if self.closed || self.through_at.len() != self.points.len() {
            return Err("room to turn is given to an open spline kept through as many points as it has control points".to_string());
        }
        let mut out = self.clone();
        let p = self.degree;
        let breaks = self.breaks();
        let mid = |a: f64, b: f64| 0.5 * (a + b);
        let last = breaks.len() - 1;
        let at = match (start, end, last) {
            (true, true, 1) => vec![breaks[0] + (breaks[1] - breaks[0]) / 3.0, breaks[0] + (breaks[1] - breaks[0]) * 2.0 / 3.0],
            _ => [start.then(|| mid(breaks[0], breaks[1])), end.then(|| mid(breaks[last - 1], breaks[last]))].into_iter().flatten().collect(),
        };
        for t in at {
            // Boehm's way to put in a knot, with the weights as a third coordinate.
            let span = out.span_of(t);
            let h: Vec<[f64; 3]> = out.points.iter().zip(&out.weights).map(|(q, w)| [q[0] * w, q[1] * w, *w]).collect();
            let new: Vec<[f64; 3]> = (0..=h.len())
                .map(|i| {
                    if i + p <= span {
                        h[i]
                    } else if i > span {
                        h[i - 1]
                    } else {
                        let a = (t - out.knots[i]) / (out.knots[i + p] - out.knots[i]);
                        [0, 1, 2].map(|k| h[i - 1][k] * (1.0 - a) + h[i][k] * a)
                    }
                })
                .collect();
            out.points = new.iter().map(|q| [q[0] / q[2], q[1] / q[2]]).collect();
            out.weights = new.iter().map(|q| q[2]).collect();
            out.knots.insert(span + 1, t);
        }
        out.check()?;
        Ok(out)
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
        let shape = SplineShape { degree, knots: knots.clone(), points: vec![[0.0, 0.0]; n], weights: vec![1.0; n], through_at: Vec::new(), closed: false };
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

    /// The smooth closed cubic through these points and back to the first, spaced by the chords between them, and kept on them.
    /// Give the first point once.
    pub fn through_closed(points: &[P2]) -> Result<SplineShape, String> {
        let m = points.len();
        if m < 3 {
            return Err("a closed curve through points needs at least three of them".to_string());
        }
        let mut u = vec![0.0; m + 1];
        let mut h = vec![0.0; m];
        for i in 0..m {
            let (p, q) = (points[i], points[(i + 1) % m]);
            h[i] = (q[0] - p[0]).hypot(q[1] - p[1]);
            if !(h[i] > 1e-9) {
                return Err(format!("through-points {i} and {} of a closed curve are in one place. It goes back to the first by itself", (i + 1) % m));
            }
            u[i + 1] = u[i] + h[i];
        }
        // The second derivatives at the points: a ring of equations, each with its two neighbours. It's solved as a chain, with
        // the link between its ends put back afterwards.
        let slope = |i: usize| [0, 1].map(|k| (points[(i + 1) % m][k] - points[i][k]) / h[i]);
        let before = |i: usize| (i + m - 1) % m;
        let link = h[m - 1];
        let mut diagonal: Vec<f64> = (0..m).map(|i| 2.0 * (h[before(i)] + h[i])).collect();
        let g = -diagonal[0];
        diagonal[0] -= g;
        diagonal[m - 1] -= link * link / g;
        // Three right-hand sides: across, up, and the link.
        let mut rhs: Vec<[f64; 3]> = (0..m)
            .map(|i| {
                let (s, t) = (slope(before(i)), slope(i));
                [6.0 * (t[0] - s[0]), 6.0 * (t[1] - s[1]), if i == 0 { g } else if i == m - 1 { link } else { 0.0 }]
            })
            .collect();
        for i in 1..m {
            let f = h[i - 1] / diagonal[i - 1];
            diagonal[i] -= f * h[i - 1];
            for k in 0..3 {
                rhs[i][k] -= f * rhs[i - 1][k];
            }
        }
        for i in (0..m).rev() {
            for k in 0..3 {
                let next = if i + 1 < m { h[i] * rhs[i + 1][k] } else { 0.0 };
                rhs[i][k] = (rhs[i][k] - next) / diagonal[i];
            }
        }
        let through = |k: usize| rhs[0][k] + link / g * rhs[m - 1][k];
        let bend: Vec<P2> = (0..m).map(|i| [0, 1].map(|k| rhs[i][k] - rhs[i][2] * through(k) / (1.0 + through(2)))).collect();
        let mut knots = vec![0.0; 3];
        knots.extend_from_slice(&u);
        knots.extend([u[m]; 3]);
        // A control point is the blossom of the cubic between the middle two of its knots, at the three inner ones.
        let control = (0..m + 3)
            .map(|j| {
                let i = (j + 1).clamp(3, m + 2) - 3;
                let [a, b, c] = [1, 2, 3].map(|k| knots[j + k] - u[i]);
                let (now, next, d) = (bend[i], bend[(i + 1) % m], slope(i));
                [0, 1].map(|k| {
                    let first = d[k] - h[i] * (2.0 * now[k] + next[k]) / 6.0;
                    points[i][k] + first * (a + b + c) / 3.0 + now[k] / 2.0 * (a * b + b * c + c * a) / 3.0 + (next[k] - now[k]) / (6.0 * h[i]) * a * b * c
                })
            })
            .collect();
        let shape = SplineShape { degree: 3, knots, points: control, weights: vec![1.0; m + 3], through_at: u[..m].to_vec(), closed: true };
        shape.check()?;
        Ok(shape)
    }

    /// This spline held closed. See `closed`.
    pub fn closing(mut self) -> Result<SplineShape, String> {
        self.closed = true;
        self.check()?;
        Ok(self)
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
