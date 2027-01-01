//! Tessellation for display and STL.
//!
//! Each edge is sampled once, and both faces using it share those points exactly,
//! so meshes are watertight without welding by tolerance. Faces are triangulated
//! in their charts, then refined until the mesh is within the chord tolerance.

pub mod cdt;

use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::math::*;
use crate::surface::Surface;
use crate::topo::{Body, Edge};
use cdt::{Cdt, GRID};
use crate::hash::HashMap;

#[derive(Clone, Copy, Debug)]
pub struct TessParams {
    /// Maximum distance between the mesh and the true surface, in model units.
    pub chord: f64,
    /// Maximum turning between neighbouring samples, in radians.
    pub angle: f64,
}

impl TessParams {
    /// Sensible display settings for a model of the given size.
    pub fn for_size(size: f64) -> TessParams {
        TessParams { chord: (size * 4e-4).max(1e-4), angle: 18f64.to_radians() }
    }

    /// For showing on a screen, where a part a few hundred pixels across can't show anything finer than this:
    /// the chord is under half a pixel at 400 pixels. A quarter to a half of the triangles of `for_size`,
    /// which is for files that leave the program.
    pub fn display_for_size(size: f64) -> TessParams {
        TessParams { chord: (size * 1e-3).max(1e-4), angle: 24f64.to_radians() }
    }

    /// A lighter mesh, for following a dimension as it's dragged: a circle has eight sides, which is enough
    /// to see while it's moving, and it's quick to make.
    pub fn draft_for_size(size: f64) -> TessParams {
        TessParams { chord: (size * 4e-3).max(3e-4), angle: 45f64.to_radians() }
    }
}

/// A triangle mesh. Vertices are not shared between faces, so each face keeps its
/// own normals and creases stay sharp.
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
    /// Source face of each triangle.
    pub face_of_triangle: Vec<u32>,
    /// One polyline per B-rep edge, for drawing crisp edges.
    pub edge_lines: Vec<Vec<Vec3>>,
}

impl Mesh {
    /// Signed volume enclosed by the mesh.
    pub fn volume(&self) -> f64 {
        let c = self.bounds().center();
        let mut v = 0.0;
        for t in &self.triangles {
            let (a, b, d) = (
                self.positions[t[0] as usize] - c,
                self.positions[t[1] as usize] - c,
                self.positions[t[2] as usize] - c,
            );
            v += a.dot(b.cross(d));
        }
        v / 6.0
    }

    pub fn area(&self) -> f64 {
        let mut s = 0.0;
        for t in &self.triangles {
            let (a, b, d) =
                (self.positions[t[0] as usize], self.positions[t[1] as usize], self.positions[t[2] as usize]);
            s += (b - a).cross(d - a).norm() / 2.0;
        }
        s
    }

    pub fn bounds(&self) -> Aabb {
        let mut b = Aabb::EMPTY;
        for &p in &self.positions {
            b.add(p);
        }
        b
    }

    /// Mesh edges that do not pair up exactly once in each direction, after
    /// matching vertices by exact coordinates. A watertight mesh has none.
    pub fn open_edge_count(&self) -> usize {
        self.open_edges().len()
    }

    /// The endpoints of every mesh edge that fails to pair up.
    pub fn open_edges(&self) -> Vec<(Vec3, Vec3)> {
        let mut ids: HashMap<[u64; 3], u32> = HashMap::default();
        let key = |p: Vec3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        let mut canon = Vec::with_capacity(self.positions.len());
        for &p in &self.positions {
            let n = ids.len() as u32;
            canon.push(*ids.entry(key(p)).or_insert(n));
        }
        let mut count: HashMap<(u32, u32), i64> = HashMap::default();
        for t in &self.triangles {
            for i in 0..3 {
                let (a, b) = (canon[t[i] as usize], canon[t[(i + 1) % 3] as usize]);
                if a == b {
                    continue;
                }
                if a < b {
                    *count.entry((a, b)).or_insert(0) += 1;
                } else {
                    *count.entry((b, a)).or_insert(0) -= 1;
                }
            }
        }
        let mut position = vec![Vec3::ZERO; ids.len()];
        for (i, &c) in canon.iter().enumerate() {
            position[c as usize] = self.positions[i];
        }
        let mut open: Vec<(Vec3, Vec3)> = count
            .iter()
            .filter(|(_, &c)| c != 0)
            .map(|(&(a, b), _)| (position[a as usize], position[b as usize]))
            .collect();
        open.sort_by(|p, q| p.0.x.total_cmp(&q.0.x));
        open
    }
}

/// Samples an edge. The first and last points are exactly its vertices. `density`
/// multiplies the number of samples.
///
/// `graded` adds samples at power-of-two distances from each end. Two curves leaving a
/// vertex tangentially can have chords that cross however dense they are, if their
/// samples fall at different distances. Sampled at the same distances, the chords keep
/// the same order as the curves, and these distances mean the same on every edge.
///
/// No sample lands closer than `min_gap` to either end. Tangent curves separate with the
/// square of the distance from their shared vertex, so below about the square root of
/// the mesher's grid they can't be told apart, and rounding could put them in the wrong
/// order. Leaving those samples out moves the mesh far less than the chord tolerance.
/// Where to sample a spline: closer together where it bends, so that both the chord and the turning
/// between samples stay within their limits. Spaced by accumulating how many samples each stretch needs.
fn spline_params(s: &crate::spline::Spline, t0: f64, t1: f64, params: &TessParams, density: usize) -> Vec<f64> {
    let mut breaks = vec![t0];
    breaks.extend(s.breaks_between(t0, t1));
    breaks.push(t1);
    const PER_SPAN: usize = 24;
    let mut stations: Vec<(f64, f64)> = vec![(t0, 0.0)];
    let mut total = 0.0;
    for w in breaks.windows(2) {
        let dt = (w[1] - w[0]) / PER_SPAN as f64;
        for i in 0..PER_SPAN {
            let t = w[0] + dt * (i as f64 + 0.5);
            let (_, d1, d2) = s.derivs(t);
            let speed = d1.norm().max(1e-12);
            let curvature = d1.cross(d2).norm() / (speed * speed * speed);
            let per_length = (curvature / params.angle).max((curvature / (8.0 * params.chord)).sqrt());
            total += per_length * speed * dt;
            stations.push((w[0] + dt * (i + 1) as f64, total));
        }
    }
    let steps = (total.ceil() as usize).max(2) * density;
    let mut out = Vec::with_capacity(steps);
    let mut k = 1;
    for i in 1..steps {
        let want = total * i as f64 / steps as f64;
        while k + 1 < stations.len() && stations[k].1 < want {
            k += 1;
        }
        let ((ta, a), (tb, b)) = (stations[k - 1], stations[k]);
        let f = if b > a { (want - a) / (b - a) } else { 0.5 };
        out.push(ta + (tb - ta) * f);
    }
    // Where the curve bends only at one end of a stretch, as where a straight part runs into an arc, the chord over it is up to
    // four times as far off as over an even bend.
    let mut close = Vec::with_capacity(out.len());
    let mut from = (t0, s.eval(t0));
    for t in out.into_iter().chain([t1]) {
        let to = (t, s.eval(t));
        keep_close(s, from, to, 1.5 * params.chord, 6, &mut close);
        if t < t1 {
            close.push(t);
        }
        from = to;
    }
    close
}

/// Adds parameters between two on a curve until no chord is further from it than `most`.
fn keep_close(s: &crate::spline::Spline, a: (f64, Vec3), b: (f64, Vec3), most: f64, depth: usize, out: &mut Vec<f64>) {
    let d = b.1 - a.1;
    let mut worst = (most, None);
    for k in 1..8 {
        let t = a.0 + (b.0 - a.0) * k as f64 / 8.0;
        let p = s.eval(t);
        let off = p.dist(a.1 + d * ((p - a.1).dot(d) / d.dot(d).max(1e-300)).clamp(0.0, 1.0));
        if off > worst.0 {
            worst = (off, Some((t, p)));
        }
    }
    if let (Some(m), true) = (worst.1, depth > 0) {
        keep_close(s, a, m, most, depth - 1, out);
        out.push(m.0);
        keep_close(s, m, b, most, depth - 1, out);
    }
}

pub fn edge_polyline(
    e: &Edge,
    vertices: &[Vec3],
    params: &TessParams,
    density: usize,
    graded: bool,
    min_gap: f64,
) -> Vec<Vec3> {
    let dt = e.t1 - e.t0;
    let base = match &e.curve {
        Curve::Line { .. } => 1,
        Curve::Circle { radius, .. } => {
            let by_chord = 2.0 * (1.0 - (params.chord / radius).min(1.0)).acos();
            ((dt / by_chord.min(params.angle).max(1e-3)).ceil() as usize).max(2)
        }
        Curve::Ellipse { major, minor, .. } => {
            let by_chord = (8.0 * params.chord / major).sqrt();
            let by_angle = params.angle * minor / major;
            ((dt / by_chord.min(by_angle).max(1e-3)).ceil() as usize).max(2)
        }
        Curve::Sampled(_) => (dt.ceil() as usize).max(2),
        Curve::Spline(_) => 0,
    };
    let steps = base * density;
    let mut params_on_curve: Vec<f64> = if let Curve::Spline(s) = &e.curve {
        spline_params(s, e.t0, e.t1, params, density)
    } else {
        (1..steps).map(|i| e.t0 + dt * i as f64 / steps as f64).collect()
    };
    if graded {
        let length_guess = dt * e.curve.derivative(e.t0 + dt / 2.0).norm();
        let (speed0, speed1) = (e.curve.derivative(e.t0).norm().max(1e-12), e.curve.derivative(e.t1).norm().max(1e-12));
        let mut distance = 2f64.powi((length_guess / 2.0).max(1e-300).log2().floor() as i32);
        for _ in 0..24 {
            let (a, b) = (e.t0 + distance / speed0, e.t1 - distance / speed1);
            if a > e.t0 && a < e.t1 {
                params_on_curve.push(a);
            }
            if b > e.t0 && b < e.t1 {
                params_on_curve.push(b);
            }
            distance /= 2.0;
        }
        params_on_curve.sort_by(f64::total_cmp);
        params_on_curve.dedup_by(|a, b| (*a - *b).abs() < dt * 1e-9);
    }
    let (first, last) = (vertices[e.v0], vertices[e.v1]);
    let mut pts = Vec::with_capacity(params_on_curve.len() + 2);
    pts.push(first);
    for &t in &params_on_curve {
        let p = e.curve.eval(t);
        if p.dist(first) > min_gap && p.dist(last) > min_gap {
            pts.push(p);
        }
    }
    // A curved edge keeps at least one interior point, so that two arcs between the
    // same vertices never collapse onto one chord.
    if pts.len() == 1 && !params_on_curve.is_empty() {
        pts.push(e.curve.eval(e.t0 + dt / 2.0));
    }
    pts.push(last);
    pts
}

/// The sampling floor for a body of this size. See `edge_polyline`.
pub fn min_sample_gap(size: f64) -> f64 {
    size / 16384.0
}

/// Whether a sheet's mesh is torn nowhere but its boundary: the mesh edges left open are exactly the segments of the edges
/// that only one face uses. On a solid, which has none, that's the same as being watertight.
pub fn open_only_at_boundary(body: &Body, mesh: &Mesh) -> bool {
    let key = |p: Vec3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
    let pair = |a: Vec3, b: Vec3| {
        let (x, y) = (key(a), key(b));
        if x <= y {
            (x, y)
        } else {
            (y, x)
        }
    };
    let mut wanted: HashMap<([u64; 3], [u64; 3]), i64> = HashMap::default();
    for e in body.boundary_edges() {
        for w in mesh.edge_lines[e].windows(2) {
            *wanted.entry(pair(w[0], w[1])).or_insert(0) += 1;
        }
    }
    let total: i64 = wanted.values().sum();
    let open = mesh.open_edges();
    if open.len() as i64 != total {
        return false;
    }
    open.iter().all(|&(a, b)| {
        let k = pair(a, b);
        wanted.get(&k).is_some_and(|n| *n > 0) && {
            *wanted.get_mut(&k).unwrap() -= 1;
            true
        }
    })
}

/// How many times a mesh is tried, with twice the samples each time along the edges of the faces that failed.
const TRIES: usize = 8;

/// Tessellates a body into a watertight mesh.
///
/// Two edges leaving a vertex at a small angle can have chords that cross even
/// though the curves do not. When that happens the affected face's edges get more
/// samples and everything starts again. Both faces of an edge must use the same
/// points, so a partial redo could tear the mesh.
///
/// All that can go wrong with a face is that its boundary crosses itself, which shows before its inside is filled with points.
/// That's most of the work on a curved face, so from the second try on it waits until no face's boundary crosses itself.
pub fn tessellate(body: &Body, params: &TessParams) -> Result<Mesh> {
    let mut density = vec![1usize; body.edges.len()];
    let mut graded = vec![false; body.edges.len()];
    let mut needs_more = vec![false; body.edges.len()];
    let mut bounds = Aabb::EMPTY;
    for &p in &body.vertices {
        bounds.add(p);
    }
    let min_gap = min_sample_gap(bounds.diagonal());
    let mut last_error = None;
    let line = |i: usize, density: &[usize], graded: &[bool]| edge_polyline(&body.edges[i], &body.vertices, params, density[i], graded[i], min_gap);
    let mut polylines: Vec<Vec<Vec3>> = (0..body.edges.len()).map(|i| line(i, &density, &graded)).collect();
    // Each face's own triangles, so that another try only does again the faces whose edges it changed. A face depends on
    // nothing but its own edges, so the rest would come out the same, and with hundreds of parts one face that needs
    // more samples would otherwise mean meshing them all again.
    let mut pieces: Vec<Option<Mesh>> = vec![None; body.faces.len()];
    let mut faces_of: Vec<Vec<usize>> = vec![Vec::new(); body.edges.len()];
    for (f, face) in body.faces.iter().enumerate() {
        for c in face.loops.iter().flatten() {
            faces_of[c.edge].push(f);
        }
    }
    // Whether each face's boundary has been found not to cross itself, with its edges as they are now.
    let mut fits = vec![false; body.faces.len()];
    // A face on a plane, a cylinder or the like meshes in microseconds, so it takes many before sharing them out pays.
    let shared = |todo: &[usize]| {
        let slow = todo.iter().filter(|&&f| matches!(body.faces[f].surface, Surface::Free { .. } | Surface::Revolved { .. } | Surface::Extruded { .. })).count();
        todo.len() >= 256 || (slow >= 16 && todo.len() >= 32)
    };
    for attempt in 0..TRIES {
        // Every face that fails gets its more samples at once, or a part with many thin faces runs out of tries.
        let mut crossed = false;
        // Each face meshes on its own from its edges' polylines, so with many to do, they're shared among the cores, and
        // what comes of each is taken in the faces' order, as one after another would.
        let todo: Vec<usize> = (0..body.faces.len()).filter(|&f| !fits[f]).collect();
        let mesh_of = |f: &usize| -> Result<Option<Mesh>> {
            if attempt > 0 {
                return build_face(body, *f, &polylines, params, &mut Mesh::default(), Build::Boundary, None).map(|()| None);
            }
            let mut piece = Mesh::default();
            tessellate_face(body, *f, &polylines, params, &mut piece).map(|()| Some(piece))
        };
        let made: Vec<Result<Option<Mesh>>> = if shared(&todo) { crate::par::map(&todo, mesh_of, |_| {}) } else { todo.iter().map(mesh_of).collect() };
        for (&f, result) in todo.iter().zip(made) {
            match result {
                Ok(piece) => {
                    fits[f] = true;
                    pieces[f] = piece;
                }
                Err(e) => {
                    crossed = true;
                    last_error = Some(e);
                    for c in body.faces[f].loops.iter().flatten() {
                        graded[c.edge] = true;
                        needs_more[c.edge] = true;
                    }
                }
            }
        }
        if !crossed {
            let left: Vec<usize> = (0..body.faces.len()).filter(|&f| pieces[f].is_none()).collect();
            let fill = |f: &usize| {
                let mut piece = Mesh::default();
                tessellate_face(body, *f, &polylines, params, &mut piece).map(|()| piece)
            };
            let filled: Vec<Result<Mesh>> = if shared(&left) { crate::par::map(&left, fill, |_| {}) } else { left.iter().map(fill).collect() };
            for (&f, piece) in left.iter().zip(filled) {
                pieces[f] = Some(piece?);
            }
            let mut mesh = Mesh::default();
            for piece in pieces.into_iter().flatten() {
                let base = mesh.positions.len() as u32;
                mesh.positions.extend(piece.positions);
                mesh.normals.extend(piece.normals);
                mesh.triangles.extend(piece.triangles.iter().map(|t| t.map(|v| v + base)));
                mesh.face_of_triangle.extend(piece.face_of_triangle);
            }
            mesh.edge_lines = polylines;
            return Ok(mesh);
        }
        // One flat face can be enough to say that the whole won't mesh, and is far quicker to try than the faces round it.
        if attempt == 0 {
            let flat = |f: &usize| !fits[*f] && matches!(body.faces[*f].surface, Surface::Plane(_));
            if let Some(why) = (0..body.faces.len()).rev().filter(flat).find_map(|f| never_meshes(body, f, params)) {
                return Err(why);
            }
        }
        for e in 0..body.edges.len() {
            if std::mem::take(&mut needs_more[e]) {
                density[e] *= 2;
                polylines[e] = line(e, &density, &graded);
                // The faces on both sides of it have to agree with it.
                for &f in &faces_of[e] {
                    pieces[f] = None;
                    fits[f] = false;
                }
            }
        }
    }
    Err(last_error.unwrap())
}

/// Why `tessellate` would give up on a body for the sake of this one face, or nothing if the face comes right. Each try
/// doubles the samples of a face's edges if it failed, and none can be doubled twice, so how a face that fails every time
/// goes depends on no other face, and trying it alone says the same as meshing them all does, for much less work.
pub(crate) fn never_meshes(body: &Body, f: usize, params: &TessParams) -> Option<Error> {
    let mut bounds = Aabb::EMPTY;
    for &p in &body.vertices {
        bounds.add(p);
    }
    let min_gap = min_sample_gap(bounds.diagonal());
    let mut polylines: Vec<Vec<Vec3>> = vec![Vec::new(); body.edges.len()];
    let mut why = None;
    for attempt in 0..TRIES {
        for c in body.faces[f].loops.iter().flatten() {
            polylines[c.edge] = edge_polyline(&body.edges[c.edge], &body.vertices, params, 1 << attempt, attempt > 0, min_gap);
        }
        match build_face(body, f, &polylines, params, &mut Mesh::default(), Build::Boundary, None) {
            Ok(()) => return None,
            Err(e) => why = Some(e),
        }
    }
    why
}

/// Points on a body that reach as far in every direction as a mesh of it with these settings does, for its bounds in any
/// frame, at a fraction of the cost: every edge's polyline, and points of each face that can bulge past its edges, on a
/// sphere, a torus, or a turned or free-form surface. Any other surface is ruled, and a face on it reaches its extremes along
/// every direction on its edges: along the line through any point of it, its height goes one way, to an edge each side.
///
/// A bulging face is meshed four times coarser than `params`, without its angle, and wherever that mesh is farthest along an
/// axis at a point inside the face, the surface is followed from there to where it turns back. Each edge's farthest points
/// along the axes are added too, worked out on a circle or an ellipse and narrowed down on another curve. So along the
/// body's own axes its box is at least a mesh's, and as close to the true one as `params.chord` or closer; along others,
/// as for a copy turned some other way, it's within four times the chord. A face that won't mesh gives its box's corners in
/// place of its mesh, which are beyond it.
pub fn reach_points(body: &Body, params: &TessParams) -> Vec<Vec3> {
    let mut bounds = Aabb::EMPTY;
    for &p in &body.vertices {
        bounds.add(p);
    }
    let min_gap = min_sample_gap(bounds.diagonal());
    let polylines: Vec<Vec<Vec3>> = body.edges.iter().map(|e| edge_polyline(e, &body.vertices, params, 1, false, min_gap)).collect();
    let bulging: Vec<usize> = (0..body.faces.len())
        .filter(|&f| matches!(body.faces[f].surface, Surface::Sphere { .. } | Surface::Torus { .. } | Surface::Revolved { .. } | Surface::Free { .. }))
        .collect();
    let coarse = TessParams { chord: params.chord * 4.0, angle: params.angle.max(1.0) };
    let mesh_of = |f: &usize| {
        let mut piece = Mesh::default();
        if tessellate_face(body, *f, &polylines, &coarse, &mut piece).is_err() {
            let b = body.face_aabb(*f);
            return (0..8).map(|k| v3([b.min.x, b.max.x][k & 1], [b.min.y, b.max.y][(k >> 1) & 1], [b.min.z, b.max.z][k >> 2])).collect();
        }
        let face = &body.faces[*f];
        let on_edge: std::collections::HashSet<[u64; 3]> = face.loops.iter().flatten().flat_map(|c| polylines[c.edge].iter()).map(|p| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]).collect();
        let mut out = piece.positions.clone();
        for d in [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z] {
            let Some(k) = (0..piece.positions.len()).max_by(|&a, &b| d.dot(piece.positions[a]).total_cmp(&d.dot(piece.positions[b]))) else { continue };
            let p = piece.positions[k];
            if on_edge.contains(&[p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]) {
                continue;
            }
            // No farther than the triangles round it: the surface is past them by no more than the chord.
            let reach = piece.triangles.iter().filter(|t| t.contains(&(k as u32))).flat_map(|t| t.iter().map(|&v| piece.positions[v as usize].dist(p))).fold(0.0, f64::max);
            if let Some(q) = climb(&face.surface, &face.chart, p, d, reach, coarse.chord) {
                out.push(q);
            }
        }
        out
    };
    let slow = bulging.iter().filter(|&&f| matches!(body.faces[f].surface, Surface::Free { .. } | Surface::Revolved { .. })).count();
    let made: Vec<Vec<Vec3>> = if slow >= 16 { crate::par::map(&bulging, mesh_of, |_| {}) } else { bulging.iter().map(mesh_of).collect() };
    let mut out: Vec<Vec3> = polylines.into_iter().flatten().collect();
    out.extend(made.into_iter().flatten());
    // Each edge's farthest points along the axes, which its polyline can fall short of: a circle's and an ellipse's
    // worked out, and another curve's found by sampling it and narrowing down on the farthest sample, if that isn't an end.
    for e in &body.edges {
        let (frame, a, b) = match &e.curve {
            Curve::Circle { frame, radius } => (frame, *radius, *radius),
            Curve::Ellipse { frame, major, minor } => (frame, *major, *minor),
            Curve::Line { .. } => continue,
            _ => {
                let n = 32;
                let ts: Vec<f64> = (0..=n).map(|i| e.t0 + (e.t1 - e.t0) * i as f64 / n as f64).collect();
                let ps: Vec<Vec3> = ts.iter().map(|&t| e.curve.eval(t)).collect();
                for d in [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z] {
                    let k = (0..=n).max_by(|&i, &j| d.dot(ps[i]).total_cmp(&d.dot(ps[j]))).unwrap();
                    if k == 0 || k == n {
                        continue;
                    }
                    let height = |t: f64| d.dot(e.curve.eval(t));
                    let (mut lo, mut hi) = (ts[k - 1], ts[k + 1]);
                    let golden = 0.5 * (5f64.sqrt() - 1.0);
                    let (mut x1, mut x2) = (hi - golden * (hi - lo), lo + golden * (hi - lo));
                    let (mut f1, mut f2) = (height(x1), height(x2));
                    for _ in 0..48 {
                        if f1 < f2 {
                            lo = x1;
                            (x1, f1) = (x2, f2);
                            x2 = lo + golden * (hi - lo);
                            f2 = height(x2);
                        } else {
                            hi = x2;
                            (x2, f2) = (x1, f1);
                            x1 = hi - golden * (hi - lo);
                            f1 = height(x1);
                        }
                    }
                    out.push(e.curve.eval(0.5 * (lo + hi)));
                }
                continue;
            }
        };
        for (x, y) in [(frame.x.x, frame.y.x), (frame.x.y, frame.y.y), (frame.x.z, frame.y.z)] {
            let peak = (b * y).atan2(a * x);
            let first = ((e.t0 - peak) / std::f64::consts::PI).ceil() as i64;
            let last = ((e.t1 - peak) / std::f64::consts::PI).floor() as i64;
            for k in first..=last.min(first + 4) {
                out.push(e.curve.eval(peak + k as f64 * std::f64::consts::PI));
            }
        }
    }
    out
}

/// From `start`, a point on a surface, to where the surface is farthest along `d` near it, by Newton's method on the
/// height over the chart, with derivatives by differences. Nothing if that isn't a top within `reach` of `start`, or would be
/// higher than `start` by more than `most`.
fn climb(surface: &Surface, chart: &crate::surface::Chart, start: Vec3, d: Vec3, reach: f64, most: f64) -> Option<Vec3> {
    let at = |uv: Vec2| surface.from_chart(chart, uv);
    let mut uv = surface.to_chart(chart, start);
    if at(uv).dist(start) > 1e-6 * reach.max(1.0) {
        return None;
    }
    // A step in the chart that moves about a ten-thousandth of `reach` on the surface.
    let probe = |uv: Vec2, e: Vec2| at(uv + e).dist(at(uv - e)) / 2.0;
    let unit = |e: Vec2| {
        let m = probe(uv, e * 1e-4);
        if m > 0.0 { 1e-4 * reach * 1e-4 / m } else { 0.0 }
    };
    let (hu, hv) = (unit(v2(1.0, 0.0)), unit(v2(0.0, 1.0)));
    if !(hu > 0.0 && hv > 0.0) {
        return None;
    }
    let (eu, ev) = (v2(hu, 0.0), v2(0.0, hv));
    let height = |uv: Vec2| d.dot(at(uv));
    for _ in 0..12 {
        let f0 = height(uv);
        let (fp, fm, gp, gm) = (height(uv + eu), height(uv - eu), height(uv + ev), height(uv - ev));
        let (gu, gv) = ((fp - fm) / (2.0 * hu), (gp - gm) / (2.0 * hv));
        let fuu = (fp - 2.0 * f0 + fm) / (hu * hu);
        let fvv = (gp - 2.0 * f0 + gm) / (hv * hv);
        let fuv = (height(uv + eu + ev) - height(uv + eu - ev) - height(uv - eu + ev) + height(uv - eu - ev)) / (4.0 * hu * hv);
        let det = fuu * fvv - fuv * fuv;
        // Only a top is worth going to.
        if !(fuu < 0.0 && det > 0.0) {
            break;
        }
        let step = v2(-(fvv * gu - fuv * gv) / det, -(fuu * gv - fuv * gu) / det);
        let next = uv + step;
        if at(next).dist(start) > reach || height(next) <= f0 {
            break;
        }
        uv = next;
        if at(uv + step).dist(at(uv)) < 1e-9 * reach.max(1.0) {
            break;
        }
    }
    let q = at(uv);
    (q.dist(start) <= reach && d.dot(q) > d.dot(start) && d.dot(q) - d.dot(start) <= most).then_some(q)
}

/// Whether the part of a face around its new edges triangulates with its boundary intact:
/// no crossing edges, and every boundary segment appearing as a mesh edge with nothing
/// else left open. This is the part of meshing that can fail, since refinement only adds
/// interior points. Only loops near the new edges can conflict with them, so a plate with
/// hundreds of holes costs no more than its one new hole.
pub fn face_meshes_cleanly(body: &Body, f: usize, is_new: &[bool], params: &TessParams) -> bool {
    let face = &body.faces[f];
    let mut bounds = Aabb::EMPTY;
    for &p in &body.vertices {
        bounds.add(p);
    }
    let min_gap = min_sample_gap(bounds.diagonal());
    let mut polylines: Vec<Vec<Vec3>> = vec![Vec::new(); body.edges.len()];
    for &c in face.loops.iter().flatten() {
        if polylines[c.edge].is_empty() {
            polylines[c.edge] = edge_polyline(&body.edges[c.edge], &body.vertices, params, 1, false, min_gap);
        }
    }
    // Chart bounds of each edge, and of everything new on this face.
    let edge_box = |e: usize| {
        let (mut lo, mut hi) = (v2(f64::INFINITY, f64::INFINITY), v2(f64::NEG_INFINITY, f64::NEG_INFINITY));
        for &p in &polylines[e] {
            let uv = face.surface.to_chart(&face.chart, p);
            lo = v2(lo.x.min(uv.x), lo.y.min(uv.y));
            hi = v2(hi.x.max(uv.x), hi.y.max(uv.y));
        }
        (lo, hi)
    };
    let (mut new_lo, mut new_hi) = (v2(f64::INFINITY, f64::INFINITY), v2(f64::NEG_INFINITY, f64::NEG_INFINITY));
    for &c in face.loops.iter().flatten() {
        if is_new[c.edge] {
            let (lo, hi) = edge_box(c.edge);
            new_lo = v2(new_lo.x.min(lo.x), new_lo.y.min(lo.y));
            new_hi = v2(new_hi.x.max(hi.x), new_hi.y.max(hi.y));
        }
    }
    let margin = (new_hi - new_lo).norm() * 0.05 + 1e-9;
    let chosen: Vec<usize> = (0..face.loops.len())
        .filter(|&l| {
            face.loops[l].iter().any(|c| {
                if is_new[c.edge] {
                    return true;
                }
                let (lo, hi) = edge_box(c.edge);
                lo.x <= new_hi.x + margin
                    && hi.x >= new_lo.x - margin
                    && lo.y <= new_hi.y + margin
                    && hi.y >= new_lo.y - margin
            })
        })
        .collect();

    // Directed segments cancel where a loop runs both ways along a slit. What remains,
    // ignoring direction because a subset of loops can enclose the opposite side, should
    // be exactly the mesh's open edges.
    let key = |p: Vec3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
    let net = |list: &mut HashMap<[[u64; 3]; 2], i32>, a: [u64; 3], b: [u64; 3]| {
        if a < b {
            *list.entry([a, b]).or_insert(0) += 1;
        } else if b < a {
            *list.entry([b, a]).or_insert(0) -= 1;
        }
    };
    let mut expected: HashMap<[[u64; 3]; 2], i32> = HashMap::default();
    for &l in &chosen {
        for &c in &face.loops[l] {
            for w in polylines[c.edge].windows(2) {
                let (a, b) = if c.reversed { (w[1], w[0]) } else { (w[0], w[1]) };
                net(&mut expected, key(a), key(b));
            }
        }
    }
    expected.retain(|_, v| *v != 0);
    let mut mesh = Mesh::default();
    if build_face(body, f, &polylines, params, &mut mesh, Build::Unrefined, Some(&chosen)).is_err() {
        return false;
    }
    let mut open: HashMap<[[u64; 3]; 2], i32> = HashMap::default();
    for t in &mesh.triangles {
        for i in 0..3 {
            net(&mut open, key(mesh.positions[t[i] as usize]), key(mesh.positions[t[(i + 1) % 3] as usize]));
        }
    }
    open.retain(|_, v| *v != 0);
    open.len() == expected.len() && open.keys().all(|k| expected.contains_key(k))
}

struct FaceFrame {
    lo: Vec2,
    scale: (f64, f64),
}

impl FaceFrame {
    fn to_grid(&self, uv: Vec2) -> [i64; 2] {
        [((uv.x - self.lo.x) * self.scale.0).round() as i64, ((uv.y - self.lo.y) * self.scale.1).round() as i64]
    }

    fn from_grid(&self, q: [i64; 2]) -> Vec2 {
        v2(q[0] as f64 / self.scale.0 + self.lo.x, q[1] as f64 / self.scale.1 + self.lo.y)
    }
}

/// How many mesh steps a free-form face needs along each chart direction, from how far its normal turns and how long it is.
/// A triangulation is even in whatever coordinates it's given, so a thin tube triangulated as it stands in its chart gets as
/// many points along it as around it, which it has no use for. Stretching the chart so that one step is about the same size
/// both ways gives long triangles along it instead. That's only a change of coordinates, so it can't cross a boundary.
fn steps_needed(surface: &Surface, chart: &crate::surface::Chart, lo: Vec2, hi: Vec2, params: &TessParams) -> (f64, f64) {
    const N: usize = 6;
    let at = |i: usize, j: usize| {
        let uv = v2(lo.x + (hi.x - lo.x) * i as f64 / N as f64, lo.y + (hi.y - lo.y) * j as f64 / N as f64);
        let (p, a, b) = surface.chart_derivs(chart, uv);
        (p, a.cross(b).normalized())
    };
    let grid: Vec<Vec<(Vec3, Vec3)>> = (0..=N).map(|i| (0..=N).map(|j| at(i, j)).collect()).collect();
    let need = |turn: f64, length: f64| (turn / params.angle).max((length * turn / (8.0 * params.chord)).max(0.0).sqrt()).max(1.0);
    let line = |points: &[(Vec3, Vec3)]| {
        let (mut turn, mut length) = (0.0, 0.0);
        for w in points.windows(2) {
            if w[0].1.is_finite() && w[1].1.is_finite() {
                turn += w[0].1.dot(w[1].1).clamp(-1.0, 1.0).acos();
            }
            length += w[0].0.dist(w[1].0);
        }
        need(turn, length)
    };
    let along_x = (0..=N).map(|j| line(&grid.iter().map(|c| c[j]).collect::<Vec<_>>())).fold(1.0f64, f64::max);
    let along_y = (0..=N).map(|i| line(&grid[i])).fold(1.0f64, f64::max);
    (along_x, along_y)
}

fn tessellate_face(
    body: &Body,
    f: usize,
    polylines: &[Vec<Vec3>],
    params: &TessParams,
    mesh: &mut Mesh,
) -> Result<()> {
    build_face(body, f, polylines, params, mesh, Build::Whole, None)
}

/// How far `build_face` goes.
#[derive(Clone, Copy, PartialEq)]
enum Build {
    /// Only to where it's known that the boundary doesn't cross itself, with no triangles.
    Boundary,
    /// With triangles between the boundary's points alone.
    Unrefined,
    Whole,
}

fn build_face(
    body: &Body,
    f: usize,
    polylines: &[Vec<Vec3>],
    params: &TessParams,
    mesh: &mut Mesh,
    how: Build,
    only_loops: Option<&[usize]>,
) -> Result<()> {
    let face = &body.faces[f];
    let (surface, chart) = (&face.surface, &face.chart);

    // Collect each loop as a closed chain of 3D points.
    let chains: Vec<Vec<Vec3>> = face
        .loops
        .iter()
        .enumerate()
        .filter(|(l, _)| only_loops.is_none_or(|chosen| chosen.contains(l)))
        .map(|(_, lp)| {
            let mut chain = Vec::new();
            for &c in lp {
                let line = &polylines[c.edge];
                if c.reversed {
                    chain.extend(line.iter().rev().take(line.len() - 1).copied());
                } else {
                    chain.extend(line.iter().take(line.len() - 1).copied());
                }
            }
            chain
        })
        .collect();

    // Each loop's points in the chart. A point at a free-form surface's pole, where a whole side of the chart shrinks
    // to one point, has no one place there: it goes in as the stretch of that side from where the loop comes in to
    // where it goes out, two places for one point, or the loop would cut the corner and leave part of the face out.
    let placed: Vec<Vec<(Vec2, Vec3)>> = chains
        .iter()
        .map(|chain| {
            let at = |p: Vec3| surface.to_chart(chart, p);
            let pole = |p: Vec3| match surface {
                Surface::Free { frame, patch } => patch.pole_side(frame.to_local(p)),
                _ => None,
            };
            let n = chain.len();
            let mut near = None;
            let mut out = Vec::with_capacity(n + 2);
            for i in 0..n {
                let p = chain[i];
                match pole(p) {
                    Some((along_u, c)) if n > 2 => {
                        let (before, after) = (at(chain[(i + n - 1) % n]), at(chain[(i + 1) % n]));
                        let (a, b) = if along_u { (v2(before.x, c), v2(after.x, c)) } else { (v2(c, before.y), v2(c, after.y)) };
                        out.push((a, p));
                        if (a - b).norm() > 1e-9 * (1.0 + a.norm()) {
                            out.push((b, p));
                        }
                    }
                    _ => out.push((surface.to_chart_near(chart, p, &mut near), p)),
                }
            }
            out
        })
        .collect();
    let (mut lo, mut hi) = (v2(f64::INFINITY, f64::INFINITY), v2(f64::NEG_INFINITY, f64::NEG_INFINITY));
    for &(uv, _) in placed.iter().flatten() {
        lo = v2(lo.x.min(uv.x), lo.y.min(uv.y));
        hi = v2(hi.x.max(uv.x), hi.y.max(uv.y));
    }
    let extent = (hi.x - lo.x).max(hi.y - lo.y).max(1e-9);
    let even = (GRID - 2) as f64 / extent;
    let scale = if !matches!(surface, Surface::Plane(_)) && hi.x > lo.x && hi.y > lo.y {
        // Per step along each way, as evenly as the grid will allow, and neither axis squeezed too far.
        let (nx, ny) = steps_needed(surface, chart, lo, hi, params);
        let (mut sx, mut sy) = (nx / (hi.x - lo.x), ny / (hi.y - lo.y));
        let ratio = (sx / sy).clamp(1.0 / 64.0, 64.0);
        if sx > sy {
            sx = ratio;
            sy = 1.0;
        } else {
            sx = 1.0;
            sy = 1.0 / ratio;
        }
        let top = (sx * (hi.x - lo.x)).max(sy * (hi.y - lo.y));
        let fit = (GRID - 2) as f64 / top;
        (sx * fit, sy * fit)
    } else {
        (even, even)
    };
    let frame = FaceFrame { lo, scale };

    let crosses = || Error::Internal(format!("face {f} ({}): boundary crosses itself at tessellation resolution", surface.name()));
    if how == Build::Boundary && cdt::surely_cross(&placed.iter().map(|chain| chain.iter().map(|&(uv, _)| frame.to_grid(uv)).collect()).collect::<Vec<_>>()) {
        return Err(crosses());
    }
    let mut cdt = Cdt::new();
    let mut point_of: HashMap<u32, Vec3> = HashMap::default();
    let mut loop_ids = Vec::with_capacity(chains.len());
    for chain in &placed {
        let mut ids = Vec::with_capacity(chain.len());
        for &(uv, p) in chain {
            let q = frame.to_grid(uv);
            let id = cdt.insert(q, true).expect("boundary insertion always succeeds");
            point_of.entry(id).or_insert(p);
            ids.push(id);
        }
        loop_ids.push(ids);
    }
    for ids in &loop_ids {
        for i in 0..ids.len() {
            cdt.constrain(ids[i], ids[(i + 1) % ids.len()]).map_err(|_| crosses())?;
        }
    }
    if how == Build::Boundary {
        return Ok(());
    }
    cdt.mark_inside(&loop_ids);

    if how == Build::Whole && !matches!(surface, Surface::Plane(_)) {
        refine(&mut cdt, &frame, surface, chart, &mut point_of, params);
    }

    // Emit the triangles.
    let sign = if face.flipped { -1.0 } else { 1.0 };
    let base = mesh.positions.len() as u32;
    let mut remap: HashMap<u32, u32> = HashMap::default();
    let triangles: Vec<[u32; 3]> = cdt.inside_triangles().map(|(v, _)| v).collect();
    for tri in triangles {
        let mut out = [0u32; 3];
        for (k, &v) in tri.iter().enumerate() {
            out[k] = *remap.entry(v).or_insert_with(|| {
                let p = point_of[&v];
                mesh.positions.push(p);
                // Its place in the chart says which way the surface faces there, except at a pole, where it has no one place.
                let n = surface.normal_near(chart, frame.from_grid(cdt.pts[v as usize]), p);
                mesh.normals.push(if n.is_finite() && n.norm2() > 0.5 { n } else { surface.normal(p) } * sign);
                base + (mesh.positions.len() as u32 - 1 - base)
            });
        }
        if face.flipped {
            out.swap(1, 2);
        }
        mesh.triangles.push(out);
        mesh.face_of_triangle.push(f as u32);
    }
    Ok(())
}

/// Adds interior points until the mesh follows the surface.
fn refine(
    cdt: &mut Cdt,
    frame: &FaceFrame,
    surface: &Surface,
    chart: &crate::surface::Chart,
    point_of: &mut HashMap<u32, Vec3>,
    params: &TessParams,
) {
    const MAX_POINTS: usize = 40_000;
    // A side shorter than this can't be off the surface by what the chord allows, however far it turns. Where a blend narrows
    // to a point, it turns as far as ever however thin it gets.
    let least = params.chord / 8.0;
    // A triangle that needed nothing last pass needs nothing this pass, if it's still there. On a surface
    // where each distance costs a search, looking again at every triangle on every pass was most of the time.
    let mut settled: crate::hash::HashSet<[u32; 3]> = crate::hash::HashSet::default();
    let mut normals: HashMap<u32, Vec3> = HashMap::default();
    for _pass in 0..24 {
        let tris: Vec<([u32; 3], [bool; 3])> = cdt.inside_triangles().collect();
        let mut wanted: Vec<[i64; 2]> = Vec::new();
        for (v, constrained) in &tris {
            let mut key = *v;
            key.sort_unstable();
            if settled.contains(&key) {
                continue;
            }
            let grid = [cdt.pts[v[0] as usize], cdt.pts[v[1] as usize], cdt.pts[v[2] as usize]];
            let world = [point_of[&v[0]], point_of[&v[1]], point_of[&v[2]]];
            if (0..3).all(|i| world[i].dist(world[(i + 1) % 3]) < least) {
                settled.insert(key);
                continue;
            }
            let mut worst = 0.0;
            let mut candidate = None;
            // Interior edges: split one when its midpoint leaves the surface or
            // its normals turn too far.
            for i in 0..3 {
                if constrained[i] {
                    continue;
                }
                let (a, b) = ((i + 1) % 3, (i + 2) % 3);
                let (ga, gb) = (grid[a], grid[b]);
                let m = [(ga[0] + gb[0]) / 2, (ga[1] + gb[1]) / 2];
                if m == ga || m == gb || world[a].dist(world[b]) < least {
                    continue;
                }
                // Distance from the chord to the surface. This is the mesh error;
                // comparing against the chart midpoint would also count sliding
                // along the surface, which is not an error at all.
                let sag = surface.distance_over(chart, frame.from_grid(m), (world[a] + world[b]) * 0.5, params.chord);
                let na = *normals.entry(v[a]).or_insert_with(|| surface.normal_near(chart, frame.from_grid(ga), world[a]));
                let nb = *normals.entry(v[b]).or_insert_with(|| surface.normal_near(chart, frame.from_grid(gb), world[b]));
                let turn = na.dot(nb).clamp(-1.0, 1.0).acos();
                let score = (sag / params.chord).max(turn / params.angle);
                if score > 1.0 && score > worst {
                    worst = score;
                    candidate = Some(m);
                }
            }
            // The triangle's middle catches bulges with no interior edge to split.
            let c = [(grid[0][0] + grid[1][0] + grid[2][0]) / 3, (grid[0][1] + grid[1][1] + grid[2][1]) / 3];
            if c != grid[0] && c != grid[1] && c != grid[2] {
                let flat = (world[0] + world[1] + world[2]) / 3.0;
                let score = surface.distance_over(chart, frame.from_grid(c), flat, params.chord) / params.chord;
                if score > 1.0 && score > worst {
                    candidate = Some(c);
                }
            }
            match candidate {
                Some(q) => wanted.push(q),
                // Which edges are constrained can't change, so this result holds as long as the triangle does.
                None => {
                    settled.insert(key);
                }
            }
        }
        if wanted.is_empty() || cdt.pts.len() > MAX_POINTS {
            break;
        }
        let mut added = false;
        for q in wanted {
            let before = cdt.pts.len();
            if let Some(id) = cdt.insert(q, false) {
                if cdt.pts.len() > before {
                    point_of.insert(id, surface.from_chart(chart, frame.from_grid(q)));
                    added = true;
                }
            }
        }
        if !added {
            break;
        }
    }
}
