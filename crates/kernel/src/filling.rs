//! Fills a hole with any number of sides with a smooth surface, tangent to what's around it. It's used where blends meet at a
//! corner no ball fits: convex ones with concave ones, or ones of different radii.
//!
//! The hole gets one four-sided patch for each of its corners, all meeting at a point in the middle. The patches' outer sides
//! are the hole's own, and the surface is a height over a plane the whole hole faces, which makes everything asked of it
//! linear: tangent to what's around it, smooth from one patch to the next, and otherwise bending as little as it can.

use crate::error::{Error, Result};
use crate::math::*;
use crate::patch::Patch;
use crate::spline::{basis_functions, find_knot_span};

/// One side of a hole: a point on it and the outward normal there, by how far along it from 0 to 1. The sides go round the
/// hole counter-clockwise, seen from outside.
pub(crate) struct Side<'a>(pub Box<dyn Fn(f64) -> (Vec3, Vec3) + 'a>);

const DEGREE: usize = 5;

/// How much being tangent counts for against bending little.
const TANGENT: f64 = 1e7;

/// The most the surface may turn at an edge that's meant to be smooth, in radians. It's under what makes an edge sharp to
/// the next fillet.
const KINK: f64 = 5e-5;

/// The patches filling a hole. Patch `j` has the corner where side `j` starts at `u = v = 0`, with side `j`'s first half
/// along `v = 0` and the last half of the side before it along `u = 0`. The sides `u = 1` and `v = 1` run from the middles of
/// those two to the middle of the hole. With `smooth` false, it only has to meet what's around it. With `near`, its rim has to be
/// that near to the sides, too, as far as finer patches can bring it.
pub(crate) fn fill_hole(sides: &[Side], smooth: bool, near: Option<f64>) -> Result<Vec<Patch>> {
    let n = sides.len();
    if n < 3 {
        return Err(Error::Internal(format!("a hole with {n} sides")));
    }
    let up = facing(sides)?;
    let mut centre = Vec3::ZERO;
    let mut count = 0.0;
    for s in sides {
        for k in 0..8 {
            centre += (s.0)(k as f64 / 8.0).0;
            count += 1.0;
        }
    }
    let frame = Frame::new(centre / count, up, up.any_perpendicular());
    let mut last = f64::INFINITY;
    for spans in [4, 6, 9] {
        let (patches, kink) = Grid::new(spans).solve(sides, &frame, smooth)?;
        if kink <= KINK && near.is_none_or(|near| spans == 9 || off_sides(&patches, sides) <= near) {
            return Ok(patches);
        }
        last = kink;
    }
    Err(Error::NearDegenerate(format!("the patch filling a corner turns by {last:.1e} radians where it should be smooth")))
}

/// The most the patches' rims are away from the sides they stand for.
fn off_sides(patches: &[Patch], sides: &[Side]) -> f64 {
    let mut off = 0.0f64;
    for (j, p) in patches.iter().enumerate() {
        let before = &sides[(j + sides.len() - 1) % sides.len()];
        for k in 0..=48 {
            let t = k as f64 / 48.0;
            off = off.max(p.eval(t, 0.0).dist((sides[j].0)(t / 2.0).0)).max(p.eval(0.0, t).dist((before.0)(1.0 - t / 2.0).0));
        }
    }
    off
}

/// The direction that's most nearly square to the surface all the way round the hole.
fn facing(sides: &[Side]) -> Result<Vec3> {
    let normals: Vec<Vec3> = sides.iter().flat_map(|s| (0..=8).map(|k| (s.0)(k as f64 / 8.0).1)).collect();
    let worst = |d: Vec3| normals.iter().copied().min_by(|a, b| a.dot(d).total_cmp(&b.dot(d))).unwrap_or(d);
    let mut d = normals.iter().fold(Vec3::ZERO, |s, m| s + *m).normalized();
    if !d.is_finite() {
        d = normals[0];
    }
    let mut best = (worst(d).dot(d), d);
    for k in 0..2000 {
        d = (d + worst(d) * (1.0 / (k as f64 + 2.0))).normalized();
        let w = worst(d).dot(d);
        if w > best.0 {
            best = (w, d);
        }
    }
    if best.0 < 0.1 {
        return Err(Error::Unsupported("a corner whose faces turn too far round for one smooth patch to fill it".into()));
    }
    Ok(best.1)
}

/// What a height depends on: what's given, or an unknown.
#[derive(Clone, Copy)]
enum Height {
    Given(f64),
    Unknown(usize),
}

/// The basis functions at one parameter, from `first` on: each one's value and its first two derivatives.
struct Basis {
    first: usize,
    at: Vec<[f64; 3]>,
}

/// The knots and basis all the patches share.
struct Grid {
    spans: usize,
    knots: Vec<f64>,
    /// Control points each way.
    n: usize,
    greville: Vec<f64>,
}

/// The unknown heights' equations, as `matrix * heights = rhs`.
struct Equations {
    size: usize,
    matrix: Vec<f64>,
    rhs: Vec<f64>,
}

impl Equations {
    fn add(&mut self, row: &[(Height, f64)], target: f64, weight: f64) {
        let mut target = target;
        for (h, c) in row {
            if let Height::Given(z) = h {
                target -= z * c;
            }
        }
        for (a, ca) in row {
            let Height::Unknown(i) = a else { continue };
            self.rhs[*i] += weight * ca * target;
            for (b, cb) in row {
                if let Height::Unknown(j) = b {
                    if j <= i {
                        self.matrix[i * self.size + j] += weight * ca * cb;
                    }
                }
            }
        }
    }

    /// By Cholesky's method, as it's symmetric and positive.
    fn solve(mut self) -> Option<Vec<f64>> {
        let n = self.size;
        let m = &mut self.matrix;
        for i in 0..n {
            for j in 0..=i {
                let (head, tail) = m.split_at_mut(i * n);
                let sum: f64 = if i == j {
                    tail[..j].iter().map(|x| x * x).sum()
                } else {
                    head[j * n..j * n + j].iter().zip(&tail[..j]).map(|(x, y)| x * y).sum()
                };
                let left = tail[j] - sum;
                tail[j] = if i == j {
                    if !(left > 0.0) {
                        return None;
                    }
                    left.sqrt()
                } else {
                    left / head[j * n + j]
                };
            }
        }
        let mut x = self.rhs;
        for i in 0..n {
            let sum: f64 = (0..i).map(|j| m[i * n + j] * x[j]).sum();
            x[i] = (x[i] - sum) / m[i * n + i];
        }
        for i in (0..n).rev() {
            let sum: f64 = (i + 1..n).map(|j| m[j * n + i] * x[j]).sum();
            x[i] = (x[i] - sum) / m[i * n + i];
        }
        Some(x)
    }
}

/// One patch: where its control points are in the plane, and their heights.
struct Quad {
    plane: Vec<Vec2>,
    heights: Vec<Height>,
}

/// A point of a patch: where it is in the plane, how that moves with `u` and `v`, and the control points it depends on, by
/// their index, with their basis' value and derivatives by `u`, `v`, `uu`, `uv` and `vv`.
struct Spot {
    du: Vec2,
    dv: Vec2,
    second: [Vec2; 3],
    parts: Vec<(usize, [f64; 6])>,
}

impl Spot {
    /// How much of the plane a step in `u` and `v` covers.
    fn area(&self) -> f64 {
        self.du.x * self.dv.y - self.du.y * self.dv.x
    }

    /// For each control point, what it adds to the slope at the spot.
    fn slopes(&self) -> Vec<(usize, Vec2)> {
        let area = self.area();
        self.parts.iter().map(|(k, b)| (*k, v2((b[1] * self.dv.y - b[2] * self.du.y) / area, (b[2] * self.du.x - b[1] * self.dv.x) / area))).collect()
    }
}

impl Grid {
    fn new(spans: usize) -> Grid {
        let mut knots = vec![0.0; DEGREE + 1];
        knots.extend((1..spans).map(|k| k as f64 / spans as f64));
        knots.extend(vec![1.0; DEGREE + 1]);
        let n = spans + DEGREE;
        let greville = (0..n).map(|i| knots[i + 1..=i + DEGREE].iter().sum::<f64>() / DEGREE as f64).collect();
        Grid { spans, knots, n, greville }
    }

    fn basis(&self, t: f64) -> Basis {
        let span = find_knot_span(&self.knots, DEGREE, t, self.n);
        let first = span - DEGREE;
        // Each derivative comes from the basis a degree lower, which starts one later.
        let lower = |p: usize, below: &[f64]| -> Vec<f64> {
            (0..=p).map(|k| {
                let i = span - p + k;
                let left = if k > 0 { below[k - 1] / (self.knots[i + p] - self.knots[i]) } else { 0.0 };
                let right = if k < p { below[k] / (self.knots[i + p + 1] - self.knots[i + 1]) } else { 0.0 };
                p as f64 * (left - right)
            }).collect()
        };
        let value = basis_functions(&self.knots, DEGREE, span, t);
        let slope = lower(DEGREE, &basis_functions(&self.knots, DEGREE - 1, span, t));
        let bend = lower(DEGREE, &lower(DEGREE - 1, &basis_functions(&self.knots, DEGREE - 2, span, t)));
        Basis { first, at: (0..=DEGREE).map(|k| [value[k], slope[k], bend[k]]).collect() }
    }

    /// The control points of the spline that goes through these, one at each control point's own parameter.
    fn through(&self, points: Vec<Vec3>) -> Option<Vec<Vec3>> {
        let n = self.n;
        let mut rows: Vec<Vec<f64>> = self.greville.iter().map(|t| {
            let b = self.basis(*t);
            let mut row = vec![0.0; n];
            for (k, x) in b.at.iter().enumerate() {
                row[b.first + k] = x[0];
            }
            row
        }).collect();
        // The matrix is totally positive, so elimination needs no pivoting.
        let mut out = points;
        for k in 0..n {
            for i in k + 1..n {
                let f = rows[i][k] / rows[k][k];
                if f == 0.0 {
                    continue;
                }
                for c in k..n {
                    let x = rows[k][c];
                    rows[i][c] -= f * x;
                }
                let x = out[k];
                out[i] -= x * f;
            }
        }
        for k in (0..n).rev() {
            let sum = (k + 1..n).fold(Vec3::ZERO, |s, c| s + out[c] * rows[k][c]);
            out[k] = (out[k] - sum) / rows[k][k];
        }
        out.iter().all(|p| p.is_finite()).then_some(out)
    }

    fn spot(&self, quad: &Quad, u: &Basis, v: &Basis) -> Spot {
        let mut s = Spot { du: v2(0.0, 0.0), dv: v2(0.0, 0.0), second: [v2(0.0, 0.0); 3], parts: Vec::with_capacity((DEGREE + 1) * (DEGREE + 1)) };
        for (i, a) in u.at.iter().enumerate() {
            for (k, b) in v.at.iter().enumerate() {
                let at = (u.first + i) * self.n + v.first + k;
                let part = [a[0] * b[0], a[1] * b[0], a[0] * b[1], a[2] * b[0], a[1] * b[1], a[0] * b[2]];
                let p = quad.plane[at];
                s.du += p * part[1];
                s.dv += p * part[2];
                for (sum, x) in s.second.iter_mut().zip(&part[3..]) {
                    *sum += p * *x;
                }
                s.parts.push((at, part));
            }
        }
        s
    }

    /// The patches, and the most they turn anywhere along an edge that's meant to be smooth.
    fn solve(&self, sides: &[Side], frame: &Frame, smooth: bool) -> Result<(Vec<Patch>, f64)> {
        let (n, count) = (self.n, sides.len());
        let failed = || Error::NearDegenerate("a corner's hole can't be filled".into());
        let local = |j: usize, s: f64| frame.to_local((sides[j].0)(s).0);
        // Each side's two halves, from its ends to its middle.
        let mut halves: Vec<[Vec<Vec3>; 2]> = Vec::with_capacity(count);
        for j in 0..count {
            let first = self.through(self.greville.iter().map(|g| local(j, g / 2.0)).collect()).ok_or_else(failed)?;
            let last = self.through(self.greville.iter().map(|g| local(j, 1.0 - g / 2.0)).collect()).ok_or_else(failed)?;
            halves.push([first, last]);
        }
        let flat = |p: Vec3| v2(p.x, p.y);
        // The middle of the hole, as its outline in the plane has it.
        let outline: Vec<Vec2> = (0..count).flat_map(|j| (0..16).map(move |k| (j, k as f64 / 16.0))).map(|(j, s)| flat(local(j, s))).collect();
        let (mut area, mut middle) = (0.0, v2(0.0, 0.0));
        for (k, a) in outline.iter().enumerate() {
            let b = outline[(k + 1) % outline.len()];
            let w = a.x * b.y - a.y * b.x;
            area += w;
            middle += (*a + b) * w;
        }
        let middle = middle / (3.0 * area);
        if !(area > 0.0) {
            return Err(failed());
        }
        let size = area.sqrt();
        // Unknown heights: each patch's inside, the spokes between them, and the middle.
        let mut unknowns = 1;
        let inside: Vec<usize> = (0..count).map(|_| {
            let first = unknowns;
            unknowns += (n - 2) * (n - 2);
            first
        }).collect();
        let spokes: Vec<usize> = (0..count).map(|_| {
            let first = unknowns;
            unknowns += n - 2;
            first
        }).collect();
        let quads: Vec<Quad> = (0..count).map(|j| {
            let before = (j + count - 1) % count;
            let (a, b) = (&halves[j][0], &halves[before][1]);
            let (corner, ma, mb) = (flat(a[0]), flat(a[n - 1]), flat(b[n - 1]));
            let mut plane = Vec::with_capacity(n * n);
            let mut heights = Vec::with_capacity(n * n);
            for i in 0..n {
                for k in 0..n {
                    let (u, v) = (self.greville[i], self.greville[k]);
                    let (e, f) = (mb + (middle - mb) * u, ma + (middle - ma) * v);
                    let corners = corner * ((1.0 - u) * (1.0 - v)) + ma * (u * (1.0 - v)) + mb * ((1.0 - u) * v) + middle * (u * v);
                    plane.push(flat(a[i]) * (1.0 - v) + e * v + flat(b[k]) * (1.0 - u) + f * u - corners);
                    heights.push(match (i, k) {
                        (i, 0) => Height::Given(a[i].z),
                        (0, k) => Height::Given(b[k].z),
                        (i, k) if i == n - 1 && k == n - 1 => Height::Unknown(0),
                        (i, k) if i == n - 1 => Height::Unknown(spokes[j] + k - 1),
                        (i, k) if k == n - 1 => Height::Unknown(spokes[before] + i - 1),
                        (i, k) => Height::Unknown(inside[j] + (i - 1) * (n - 2) + k - 1),
                    });
                }
            }
            Quad { plane, heights }
        }).collect();

        let mut eq = Equations { size: unknowns, matrix: vec![0.0; unknowns * unknowns], rhs: vec![0.0; unknowns] };
        let gauss = gauss_legendre(DEGREE);
        let mut stops: Vec<(f64, f64)> = Vec::new();
        for s in 0..self.spans {
            stops.extend(gauss.iter().map(|(x, w)| ((s as f64 + 0.5 + x / 2.0) / self.spans as f64, w / 2.0 / self.spans as f64)));
        }
        let bases: Vec<Basis> = stops.iter().map(|s| self.basis(s.0)).collect();
        let (start, end) = (self.basis(0.0), self.basis(1.0));
        // Bending little.
        for quad in &quads {
            for (u, (_, wu)) in bases.iter().zip(&stops) {
                for (v, (_, wv)) in bases.iter().zip(&stops) {
                    let s = self.spot(quad, u, v);
                    let area = s.area();
                    if !(area > 1e-6 * size * size) {
                        return Err(Error::Unsupported("a corner whose hole is the wrong shape for a smooth patch".into()));
                    }
                    let slopes = s.slopes();
                    // The bend by u and v, less what comes of the plane's own, turned back into x and y.
                    let bends: Vec<[f64; 3]> = s.parts.iter().zip(&slopes).map(|((_, b), (_, g))| {
                        let c = [0, 1, 2].map(|k| b[3 + k] - g.x * s.second[k].x - g.y * s.second[k].y);
                        let (ux, uy, vx, vy) = (s.dv.y / area, -s.dv.x / area, -s.du.y / area, s.du.x / area);
                        [c[0] * ux * ux + 2.0 * c[1] * ux * vx + c[2] * vx * vx, c[0] * ux * uy + c[1] * (ux * vy + uy * vx) + c[2] * vx * vy, c[0] * uy * uy + 2.0 * c[1] * uy * vy + c[2] * vy * vy]
                    }).collect();
                    for (k, times) in [(0, 1.0), (1, 2.0), (2, 1.0)] {
                        let row: Vec<(Height, f64)> = s.parts.iter().zip(&bends).map(|((at, _), b)| (quad.heights[*at], b[k])).collect();
                        eq.add(&row, 0.0, times * wu * wv * area);
                    }
                }
            }
        }
        // Tangent to what's around it: the slope across the edge is the one that makes the normal.
        let across = |s: &Spot, along: Vec2| -> Vec2 {
            let d = v2(-along.y, along.x) / along.norm();
            if d.dot(if along == s.du { s.dv } else { s.du }) > 0.0 { d } else { -d }
        };
        let side_at = |j: usize, which: usize, t: f64| -> Vec3 {
            let m = (sides[j].0)(if which == 0 { t / 2.0 } else { 1.0 - t / 2.0 }).1;
            v3(m.dot(frame.x), m.dot(frame.y), m.dot(frame.z))
        };
        if smooth {
            for (j, quad) in quads.iter().enumerate() {
                let before = (j + count - 1) % count;
                for (b, (t, w)) in bases.iter().zip(&stops) {
                    for which in 0..2 {
                        let s = if which == 0 { self.spot(quad, b, &start) } else { self.spot(quad, &start, b) };
                        let along = if which == 0 { s.du } else { s.dv };
                        let d = across(&s, along);
                        let m = side_at(if which == 0 { j } else { before }, which, *t);
                        let row: Vec<(Height, f64)> = s.slopes().iter().map(|(at, g)| (quad.heights[*at], g.dot(d))).collect();
                        eq.add(&row, -(m.x * d.x + m.y * d.y) / m.z, TANGENT * w);
                    }
                }
            }
        }
        // Smooth across the spokes.
        let spoke_row = |j: usize, b: &Basis| -> Vec<(Height, f64)> {
            let next = (j + 1) % count;
            let (a, c) = (self.spot(&quads[j], &end, b), self.spot(&quads[next], b, &end));
            let d = v2(-a.dv.y, a.dv.x) / a.dv.norm();
            let mut row: Vec<(Height, f64)> = a.slopes().iter().map(|(at, g)| (quads[j].heights[*at], g.dot(d))).collect();
            row.extend(c.slopes().iter().map(|(at, g)| (quads[next].heights[*at], -g.dot(d))));
            row
        };
        for j in 0..count {
            for (b, (_, w)) in bases.iter().zip(&stops) {
                eq.add(&spoke_row(j, b), 0.0, TANGENT * w);
            }
        }
        let found = eq.solve().ok_or_else(failed)?;
        let height = |h: &Height| match h {
            Height::Given(z) => *z,
            Height::Unknown(i) => found[*i],
        };

        // How far off smooth it is, between where it was asked to be.
        let mut kink = 0.0f64;
        let checks: Vec<(f64, Basis)> = (0..=6 * self.spans).map(|k| k as f64 / (6 * self.spans) as f64).map(|t| (t, self.basis(t))).collect();
        let slope = |quad: &Quad, s: &Spot| s.slopes().iter().fold(v2(0.0, 0.0), |sum, (at, g)| sum + *g * height(&quad.heights[*at]));
        for (j, quad) in quads.iter().enumerate() {
            let (before, next) = ((j + count - 1) % count, (j + 1) % count);
            for (t, b) in &checks {
                if smooth {
                    for which in 0..2 {
                        let s = if which == 0 { self.spot(quad, b, &start) } else { self.spot(quad, &start, b) };
                        let g = slope(quad, &s);
                        let m = side_at(if which == 0 { j } else { before }, which, *t);
                        kink = kink.max(v3(-g.x, -g.y, 1.0).normalized().cross(m.normalized()).norm());
                    }
                }
                let (g, h) = (slope(quad, &self.spot(quad, &end, b)), slope(&quads[next], &self.spot(&quads[next], b, &end)));
                kink = kink.max(v3(-g.x, -g.y, 1.0).normalized().cross(v3(-h.x, -h.y, 1.0).normalized()).norm());
            }
        }
        let patches = quads.iter().map(|q| {
            let points = q.plane.iter().zip(&q.heights).map(|(p, h)| frame.to_world(v3(p.x, p.y, height(h)))).collect();
            Patch::new((DEGREE, DEGREE), (self.knots.clone(), self.knots.clone()), (n, n), points, vec![1.0; n * n])
        }).collect::<Result<_>>()?;
        Ok((patches, kink))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Sides of a hole in z = f(x, y) over a polygon, with its normals.
    fn over<'a>(corners: &'a [Vec2], f: &'a dyn Fn(f64, f64) -> (f64, f64, f64)) -> Vec<Side<'a>> {
        (0..corners.len()).map(|j| {
            Side(Box::new(move |s| {
                let (a, b) = (corners[j], corners[(j + 1) % corners.len()]);
                let p = a + (b - a) * s;
                let (z, zx, zy) = f(p.x, p.y);
                (v3(p.x, p.y, z), v3(-zx, -zy, 1.0).normalized())
            }) as Box<dyn Fn(f64) -> (Vec3, Vec3)>)
        }).collect()
    }

    #[test]
    fn a_hole_in_a_surface_that_bends_least_is_filled_with_the_surface() {
        // x^3 - 3 x y^2 is biharmonic, so as a height over z = 0 it's what bends least with these edges and slopes. The plane
        // `fill_hole` would take is tilted by up to 2 degrees to it, over which something else does, up to 3e-4 away.
        let f = |x: f64, y: f64| (0.1 * (x * x * x - 3.0 * x * y * y), 0.3 * (x * x - y * y), -0.6 * x * y);
        for n in [3, 4, 5, 6, 8, 12] {
            let corners: Vec<Vec2> = (0..n).map(|k| {
                let a = TAU * k as f64 / n as f64;
                v2(a.cos() + 0.2, 1.2 * a.sin())
            }).collect();
            let sides = over(&corners, &f);
            let (patches, kink) = Grid::new(4).solve(&sides, &Frame::translation(v3(0.2, 0.0, 0.0)), true).unwrap();
            assert_eq!(patches.len(), n);
            assert!(kink < 1e-6, "{n} sides: turns by {kink:.1e}");
            for p in &patches {
                for i in 0..=10 {
                    for k in 0..=10 {
                        let q = p.eval(i as f64 / 10.0, k as f64 / 10.0);
                        let want = f(q.x, q.y).0;
                        assert!((q.z - want).abs() < 2e-7, "{n} sides: {q:?} against {want}");
                    }
                }
            }
        }
    }

    #[test]
    fn a_hole_is_filled_smoothly_over_the_plane_it_faces() {
        let f = |x: f64, y: f64| (0.1 * (x * x * x - 3.0 * x * y * y), 0.3 * (x * x - y * y), -0.6 * x * y);
        let corners: Vec<Vec2> = (0..5).map(|k| v2((TAU * k as f64 / 5.0).cos() + 0.2, 1.2 * (TAU * k as f64 / 5.0).sin())).collect();
        let sides = over(&corners, &f);
        let patches = fill_hole(&sides, true, None).unwrap();
        for (j, p) in patches.iter().enumerate() {
            for i in 0..=20 {
                // Along the side's first half, both where the side is and the way it faces.
                let t = i as f64 / 20.0;
                let (at, up) = (sides[j].0)(t / 2.0);
                assert!(p.eval(t, 0.0).dist(at) < 1e-9, "side {j} at {t}");
                let n = p.normal_at_chart(p.to_chart(at));
                assert!(n.cross(up).norm() < KINK, "side {j} at {t} turns by {:.1e}", n.cross(up).norm());
            }
        }
    }
}
