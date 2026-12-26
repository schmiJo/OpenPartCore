//! Rebuilding a sheet whose faces or boundary have moved, which is what extending one, offsetting one and tapering one come to.
//!
//! A solid's edge is where two faces meet, so moving the faces says where it goes. A sheet's boundary edge has only one face,
//! so here it's given a **wall**: a surface that crosses the face along that edge. With those, every vertex is again where
//! surfaces meet, and every edge is where two do. Moving a wall moves the boundary, and a wall left alone says how the
//! boundary carries on past its ends when a corner moves along it.
//!
//! Where two faces meet at the boundary, each has a corner of its own there, and moving can part them: a face that grows
//! next to one that doesn't, say. The edge between them then goes as far as both faces do, and the face that goes further
//! gets a boundary edge for the rest.

use crate::boolean::classify::{FaceLoc, Index};
use crate::boolean::simplify::{simplify, within_half_turn};
use crate::boolean::ssi;
use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::math::*;
use crate::spline::Spline;
use crate::surface::Surface;
use crate::tess::{open_only_at_boundary, tessellate, TessParams};
use crate::topo::{Body, Coedge, Edge};
use crate::tweak::{curve_between, fitted, point_on_surfaces, sampled_as_spline};
use crate::validate::validate;
use std::sync::Arc;

/// Two faces whose normals differ by no more than this along an edge meet smoothly there.
const SMOOTH: f64 = 1e-6;

pub(crate) type Uses = Vec<Vec<(usize, usize, usize, bool)>>;

pub(crate) fn at(p: Vec3) -> String {
    format!("near ({:.4}, {:.4}, {:.4})", p.x, p.y, p.z)
}

/// Why a rebuild didn't come to anything.
pub(crate) enum Stuck {
    Why(Error),
    /// A face would go more than half way round its surface, which takes more than one face. True if that's round a torus's
    /// tube.
    Wide(usize, bool),
}

impl From<Error> for Stuck {
    fn from(why: Error) -> Stuck {
        Stuck::Why(why)
    }
}

/// Where an edge goes.
pub(crate) struct Path {
    /// The surface that crosses its face along it. Every boundary edge has one, and so does an edge where two faces meet
    /// smoothly, which their crossing can't place. One where they meet at an angle has none.
    pub wall: Option<Surface>,
    /// Its curve, if that's already known. It's used wherever it reaches the edge's new ends.
    pub curve: Option<(Curve, f64, f64)>,
    /// About where its points go, in the direction of the old edge.
    pub track: Vec<Vec3>,
    /// That nothing about it has changed but where it ends.
    pub still: bool,
}

/// What a sheet's faces and edges turn into, with its faces' surfaces in the same order as the faces.
pub(crate) struct Move<'a> {
    pub body: &'a Body,
    pub surfaces: Vec<Surface>,
    /// Which of them go somewhere else. A surface that's only carried on past its ends doesn't.
    pub moved: Vec<bool>,
    pub paths: Vec<Path>,
    /// About where each vertex goes, or where it is if it stays.
    pub starts: Vec<Vec3>,
    /// What's being done, for saying why it can't be.
    pub what: &'a str,
}

/// Whether the two faces at an edge meet smoothly all along it. Refused if they do in some places and not in others.
pub(crate) fn meets_smoothly(body: &Body, uses: &Uses, e: usize) -> Result<bool> {
    let (f, g) = (&body.faces[uses[e][0].0], &body.faces[uses[e][1].0]);
    let edge = &body.edges[e];
    let turn = |s: f64| {
        let p = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * s);
        f.outward_normal(p).dist(g.outward_normal(p))
    };
    let all = [0.03, 0.27, 0.5, 0.77, 0.97].map(turn);
    let smooth = all.iter().filter(|x| **x < SMOOTH).count();
    if smooth != 0 && smooth != all.len() {
        return Err(Error::Unsupported(format!("two faces meet smoothly along part of an edge and at an angle along the rest, {}", at(edge.eval_mid()))));
    }
    Ok(smooth != 0)
}

pub(crate) fn samples(edge: &Edge, n: usize) -> Vec<Vec3> {
    (0..=n).map(|i| edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * i as f64 / n as f64)).collect()
}

/// A track cut or carried on straight to go from `a` to `b`, without its ends.
fn between(track: &[Vec3], a: Vec3, b: Vec3) -> Vec<Vec3> {
    // How far along the track a point is, in segments, and how far off.
    let along = |p: Vec3| -> f64 {
        let mut best = (f64::INFINITY, 0.0);
        for (i, w) in track.windows(2).enumerate() {
            let d = w[1] - w[0];
            let s = if d.norm2() > 0.0 { ((p - w[0]).dot(d) / d.norm2()).clamp(0.0, 1.0) } else { 0.0 };
            let off = p.dist(w[0] + d * s);
            if off < best.0 {
                best = (off, i as f64 + s);
            }
        }
        best.1
    };
    let (ia, ib) = (along(a), along(b));
    let last = track.len() - 1;
    let mut out: Vec<Vec3> = Vec::new();
    let join = |from: Vec3, to: Vec3, out: &mut Vec<Vec3>| {
        for k in 1..6 {
            out.push(from.lerp(to, k as f64 / 6.0));
        }
    };
    if ia <= 0.0 {
        join(a, track[0], &mut out);
    }
    out.extend(track.iter().enumerate().filter(|(i, _)| *i as f64 >= ia && *i as f64 <= ib).map(|(_, p)| *p));
    if ib >= last as f64 {
        join(track[last], b, &mut out);
    }
    if out.is_empty() {
        join(a, b, &mut out);
    }
    // Points too close together to give a direction between them.
    let step = (a.dist(b) / 400.0).max(2e-6);
    let mut kept: Vec<Vec3> = Vec::with_capacity(out.len());
    for p in out {
        if p.dist(a) > step && p.dist(b) > step && kept.last().is_none_or(|q| q.dist(p) > step) {
            kept.push(p);
        }
    }
    kept
}

/// What's at one of a sheet's vertices.
struct Corner {
    /// Edges only one face uses, with that face.
    open: Vec<(usize, usize)>,
    inner: Vec<usize>,
}

/// Where a corner went.
#[derive(Clone, Copy)]
enum Place {
    One(Vec3),
    /// The two faces' corners parted. `a` and `b` are its two boundary edges, `inner` the edge between their faces, and
    /// `a_further` whether the first one's face goes further along it.
    Two { a: usize, b: usize, pa: Vec3, pb: Vec3, inner: usize, a_further: bool },
}

impl Move<'_> {
    fn refuse(&self, why: String) -> Stuck {
        Stuck::Why(Error::InvalidInput(format!("{}: {why}", self.what)))
    }

    /// The surfaces an edge is where they cross.
    fn pair(&self, uses: &Uses, e: usize) -> (Surface, Surface) {
        let first = self.surfaces[uses[e][0].0].clone();
        let second = match &self.paths[e].wall {
            Some(w) => w.clone(),
            None => self.surfaces[uses[e][1].0].clone(),
        };
        (first, second)
    }

    /// Where all of these surfaces meet, near `start`.
    fn meet(&self, list: &[Surface], start: Vec3) -> Option<Vec3> {
        // What's nearest to square first: a surface almost along another says little about where they meet.
        point_on_surfaces(list, start).filter(|p| list.iter().all(|s| s.sdf(*p).abs() <= TOL))
    }

    fn place(&self, uses: &Uses, v: usize, corner: &Corner) -> std::result::Result<Place, Stuck> {
        let (body, start) = (self.body, self.starts[v]);
        let mut faces: Vec<usize> = corner.open.iter().map(|x| x.1).chain(corner.inner.iter().flat_map(|e| uses[*e].iter().map(|u| u.0))).collect();
        faces.sort_unstable();
        faces.dedup();
        let edges: Vec<usize> = corner.open.iter().map(|x| x.0).chain(corner.inner.iter().copied()).collect();
        // Nothing about it has changed, so it's exactly where it was.
        if edges.iter().all(|e| self.paths[*e].still) && faces.iter().all(|f| !self.moved[*f]) {
            return Ok(Place::One(body.vertices[v]));
        }
        let mut list: Vec<Surface> = faces.iter().map(|f| self.surfaces[*f].clone()).collect();
        list.extend(edges.iter().filter_map(|e| self.paths[*e].wall.clone()));
        let far = 40.0 * (start.dist(body.vertices[v]) + self.reach());
        if let Some(p) = self.meet(&list, start).filter(|p| p.dist(start) <= far) {
            return Ok(Place::One(p));
        }
        let lost = || self.refuse(format!("what meets at the corner {} no longer meets at a point. If a boundary runs smoothly on from an edge that moves, that has to move as well", at(body.vertices[v])));
        let ([(a, fa), (b, fb)], [inner]) = (corner.open.as_slice(), corner.inner.as_slice()) else { return Err(lost()) };
        let wall = |e: usize| self.paths[e].wall.clone();
        let of = |e: usize, f: usize, other: usize| -> Option<Vec3> {
            let mut list = vec![self.surfaces[f].clone()];
            list.push(wall(*inner).unwrap_or_else(|| self.surfaces[other].clone()));
            list.extend(wall(e));
            // A corner whose own edge and faces haven't changed is where it was.
            if self.paths[e].still && list.iter().all(|s| s.sdf(body.vertices[v]).abs() <= TOL) {
                return Some(body.vertices[v]);
            }
            self.meet(&list, start).or_else(|| self.meet(&list, body.vertices[v])).filter(|p| p.dist(start) <= far)
        };
        let (pa, pb) = (of(*a, *fa, *fb).ok_or_else(lost)?, of(*b, *fb, *fa).ok_or_else(lost)?);
        if pa.dist(pb) <= 4.0 * TOL {
            return Ok(Place::One(pa.lerp(pb, 0.5)));
        }
        if pa.dist(pb) < MIN_FEATURE {
            return Err(self.refuse(format!("two faces' corners {} would be too close together to tell apart", at(body.vertices[v]))));
        }
        // Outward along the edge between them.
        let edge = &body.edges[*inner];
        let outward = if edge.v0 == v { -edge.curve.derivative(edge.t0) } else { edge.curve.derivative(edge.t1) };
        Ok(Place::Two { a: *a, b: *b, pa, pb, inner: *inner, a_further: (pa - pb).dot(outward) > 0.0 })
    }

    fn reach(&self) -> f64 {
        // With no corner said to move, they go wherever the faces meet.
        let most = self.starts.iter().zip(&self.body.vertices).map(|(p, q)| p.dist(*q)).fold(0.0, f64::max);
        if most > 0.0 { most } else { self.body.rough_size() / 10.0 }
    }

    /// An edge's curve between its new ends.
    fn curve(&self, uses: &Uses, e: usize, a: Vec3, b: Vec3) -> std::result::Result<(Curve, f64, f64), Stuck> {
        let (edge, path) = (&self.body.edges[e], &self.paths[e]);
        let track = &path.track;
        let hints = between(track, a, b);
        let middle = hints.get(hints.len() / 2).copied().unwrap_or(a.lerp(b, 0.5));
        let (s, t) = self.pair(uses, e);
        // One that was fitted along its wall is on the face to what it was fitted to, and nothing found again would be closer.
        let off = if path.wall.is_some() { 2.0 * TOL } else { TOL };
        let on_both = |c: &(Curve, f64, f64)| (0..=8).all(|i| {
            let p = c.0.eval(c.1 + (c.2 - c.1) * i as f64 / 8.0);
            s.sdf(p).abs() <= off && (path.wall.is_some() || t.sdf(p).abs() <= TOL)
        });
        if let Some((curve, _, _)) = &path.curve {
            if let Some(found) = fitted(curve, a, b, middle).filter(on_both) {
                return Ok(found);
            }
            // A spline carries on straight past its ends, as the swept surfaces it's on do.
            if let Curve::Spline(c) = curve {
                let by = |t: f64, p: Vec3| 1.5 * p.dist(c.eval(t)) / c.derivative(t).norm();
                let (t0, t1) = c.domain();
                let (near, far) = if c.start().dist(a) + c.end().dist(b) <= c.start().dist(b) + c.end().dist(a) { (a, b) } else { (b, a) };
                if let Ok(grown) = longer(c, t0 - by(t0, near), t1 + by(t1, far)) {
                    if let Some(found) = fitted(&Curve::Spline(Arc::new(grown)), a, b, middle).filter(on_both) {
                        return Ok(found);
                    }
                }
            }
        }
        if let (Some((known, _, _)), Some(_)) = (&path.curve, &path.wall) {
            if let Some(found) = longer_by_ends(known, &s, &t, a, b).filter(on_both) {
                return Ok(found);
            }
        }
        let straight = matches!(edge.curve, Curve::Line { .. });
        let made = curve_between(&s, &t, a, b, middle, straight, &hints).map_err(|why| self.refuse(format!("the edge {} can't be followed to its new ends: {why}", at(edge.eval_mid()))))?;
        Ok(sampled_as_spline(&made.0, made.1, made.2).unwrap_or(made))
    }

    /// The sheet, rebuilt. It's checked for being valid, for a mesh torn nowhere but its boundary, and for not crossing itself.
    pub fn rebuilt(&self) -> std::result::Result<Body, Stuck> {
        let out = simplify(on_whole_curves(self.in_place()?.0)?)?;
        finished(&out, self.body).map_err(|why| self.refuse(why))?;
        Ok(out)
    }

    /// The sheet with nothing merged and nothing checked, so that its faces and edges are in the order they had, and whether
    /// each vertex still is too, as it is unless some corner parted.
    pub fn in_place(&self) -> std::result::Result<(Body, bool), Stuck> {
        let body = self.body;
        let uses = body.edge_uses();
        let mut corners: Vec<Corner> = (0..body.vertices.len()).map(|_| Corner { open: Vec::new(), inner: Vec::new() }).collect();
        for (e, edge) in body.edges.iter().enumerate() {
            for v in [edge.v0, edge.v1] {
                match uses[e].as_slice() {
                    [one] => corners[v].open.push((e, one.0)),
                    [_, _] => corners[v].inner.push(e),
                    _ => return Err(Error::Internal("a sheet's edge has no faces, or too many".into()).into()),
                }
            }
        }
        let mut out = Body { tolerance: body.tolerance, sheet: true, ..Body::default() };
        // The vertex at each end of each edge.
        let mut ends: Vec<[usize; 2]> = vec![[usize::MAX; 2]; body.edges.len()];
        // The new edges where corners parted: the edge between the two faces there, the boundary edge it leads to, and itself,
        // running outward.
        let mut added: Vec<(usize, usize, usize, usize)> = Vec::new();
        for (v, corner) in corners.iter().enumerate() {
            if corner.open.is_empty() && corner.inner.is_empty() {
                out.add_vertex(body.vertices[v]);
                continue;
            }
            let place = self.place(&uses, v, corner)?;
            let mut set = |e: usize, id: usize| {
                let edge = &body.edges[e];
                ends[e][usize::from(edge.v0 != v)] = id;
            };
            match place {
                Place::One(p) => {
                    let id = out.add_vertex(p);
                    for e in corner.open.iter().map(|x| x.0).chain(corner.inner.iter().copied()) {
                        set(e, id);
                    }
                }
                Place::Two { a, b, pa, pb, inner, a_further } => {
                    let (ia, ib) = (out.add_vertex(pa), out.add_vertex(pb));
                    set(a, ia);
                    set(b, ib);
                    set(inner, if a_further { ib } else { ia });
                    added.push(if a_further { (inner, a, ib, ia) } else { (inner, b, ia, ib) });
                }
            }
        }
        for (e, edge) in body.edges.iter().enumerate() {
            let [v0, v1] = ends[e];
            if v0 == usize::MAX || v1 == usize::MAX {
                return Err(Error::Internal("an edge of a sheet has no end".into()).into());
            }
            let (a, b) = (out.vertices[v0], out.vertices[v1]);
            if self.paths[e].still && a == body.vertices[edge.v0] && b == body.vertices[edge.v1] && uses[e].iter().all(|u| !self.moved[u.0]) {
                out.edges.push(Edge { v0, v1, ..edge.clone() });
                continue;
            }
            let track = &self.paths[e].track;
            let (was, now) = (track[track.len() - 1] - track[0], b - a);
            if now.norm() < MIN_FEATURE || (was.norm() > 1e-9 && was.dot(now) <= 0.0) {
                return Err(self.refuse(format!("the edge {} would shrink away or turn round, so this is too far for the sheet's shape", at(edge.eval_mid()))));
            }
            let (curve, t0, t1) = self.curve(&uses, e, a, b)?;
            out.edges.push(Edge { curve, t0, t1, v0, v1 });
        }
        let whole = added.is_empty();
        // The rest of an edge between two faces, along the one that goes further.
        let mut extra: Vec<(usize, usize, Coedge)> = Vec::new();
        for (inner, open, near, far) in added {
            let (a, b) = (out.vertices[near], out.vertices[far]);
            let (s, t) = self.pair(&uses, inner);
            let hints: Vec<Vec3> = (1..12).map(|k| a.lerp(b, k as f64 / 12.0)).collect();
            let own = &body.edges[inner].curve;
            let found = if matches!(own, Curve::Sampled(_)) { None } else { fitted(own, a, b, a.lerp(b, 0.5)).filter(|c| [0.25, 0.5, 0.75].iter().all(|x| {
                let p = c.0.eval(c.1 + (c.2 - c.1) * x);
                s.sdf(p).abs() <= TOL && t.sdf(p).abs() <= TOL
            })) };
            let (curve, t0, t1) = match found {
                Some(c) => c,
                None => {
                    let made = curve_between(&s, &t, a, b, a.lerp(b, 0.5), true, &hints).map_err(|why| self.refuse(format!("the edge between two faces can't be carried on {}: {why}", at(a))))?;
                    sampled_as_spline(&made.0, made.1, made.2).unwrap_or(made)
                }
            };
            out.edges.push(Edge { curve, t0, t1, v0: near, v1: far });
            extra.push((inner, open, Coedge { edge: out.edges.len() - 1, reversed: false }));
        }
        for (f, face) in body.faces.iter().enumerate() {
            let mut loops = Vec::with_capacity(face.loops.len());
            for lp in &face.loops {
                let mut now = Vec::with_capacity(lp.len());
                for (i, c) in lp.iter().enumerate() {
                    now.push(*c);
                    let next = lp[(i + 1) % lp.len()];
                    for (inner, open, x) in &extra {
                        let v = out.edges[x.edge].clone();
                        // Only at the end of the two edges where they parted.
                        if (c.edge, next.edge) == (*inner, *open) && out.end_vertex(*c) == v.v0 && out.start_vertex(next) == v.v1 {
                            now.push(*x);
                        }
                        if (c.edge, next.edge) == (*open, *inner) && out.end_vertex(*c) == v.v1 && out.start_vertex(next) == v.v0 {
                            now.push(x.flipped());
                        }
                    }
                }
                loops.push(now);
            }
            let surface = self.surfaces[f].clone();
            let points: Vec<Vec3> = loops.iter().flatten().flat_map(|c| (0..8).map(|i| out.coedge_point(*c, i as f64 / 8.0)).collect::<Vec<_>>()).collect();
            if !within_half_turn(&surface, &points) {
                let tube = match &surface {
                    // Whether it still would with the tube's turns taken out: every point moved to the tube's outside.
                    Surface::Torus { frame, major, minor } => {
                        let flat: Vec<Vec3> = points
                            .iter()
                            .map(|p| {
                                let l = frame.to_local(*p);
                                let rho = l.x.hypotenuse(l.y).max(1e-12);
                                frame.point(l.x / rho * (major + minor), l.y / rho * (major + minor), 0.0)
                            })
                            .collect();
                        within_half_turn(&surface, &flat)
                    }
                    _ => false,
                };
                return Err(Stuck::Wide(f, tube));
            }
            let i = out.add_face(surface, face.flipped, loops, face.tag);
            out.faces[i].origin = face.origin.clone();
        }
        Ok((out, whole))
    }
}

/// A spline that's known part of the way from `a` to `b`, with what's missing at its ends found where the two surfaces cross
/// and joined on at a knot. Fitted all in one, it would lose where the known part's own bends are.
fn longer_by_ends(known: &Curve, s: &Surface, t: &Surface, a: Vec3, b: Vec3) -> Option<(Curve, f64, f64)> {
    let Curve::Spline(c) = known else { return None };
    let cubic = |c: &Spline| c.degree() == 3 && c.is_polynomial();
    let (d0, d1) = c.domain();
    let reach = |p: Vec3| Some(known.closest(p, d0, d1)).filter(|x| x.1 <= 2.0 * TOL).map(|x| x.0);
    let (at_a, at_b) = (reach(a), reach(b));
    if !cubic(c) || (at_a.is_some() && at_b.is_some()) || at_a.is_none() && a.dist(c.start()) > a.dist(c.end()) || at_b.is_none() && b.dist(c.end()) > b.dist(c.start()) {
        return None;
    }
    // The known part is where the surfaces cross only to what it was fitted to, so a piece starts from where they truly do.
    let true_end = |p: Vec3| point_on_surfaces(&[s.clone(), t.clone()], p).filter(|q| q.dist(p) <= 4.0 * TOL);
    let piece = |from: Vec3, to: Vec3| -> Option<Spline> {
        let hints: Vec<Vec3> = (1..12).map(|k| from.lerp(to, k as f64 / 12.0)).collect();
        let made = curve_between(s, t, from, to, from.lerp(to, 0.5), false, &hints).ok()?;
        match sampled_as_spline(&made.0, made.1, made.2)?.0 {
            Curve::Spline(p) if cubic(&p) => Some((*p).clone()),
            _ => None,
        }
    };
    let (mut knots, mut points) = (c.knots().to_vec(), c.points().to_vec());
    if at_a.is_none() {
        let p = piece(a, true_end(c.start())?)?;
        let by = d0 - p.domain().1;
        let mut k: Vec<f64> = p.knots()[..p.knots().len() - 1].iter().map(|x| x + by).collect();
        k.extend_from_slice(&knots[4..]);
        knots = k;
        let mut q = p.points()[..p.points().len() - 1].to_vec();
        q.append(&mut points);
        points = q;
    }
    if at_b.is_none() {
        let p = piece(true_end(c.end())?, b)?;
        let by = d1 - p.domain().0;
        knots.pop();
        knots.extend(p.knots()[4..].iter().map(|x| x + by));
        points.extend_from_slice(&p.points()[1..]);
    }
    let whole = Spline::new(3, knots, points.clone(), vec![1.0; points.len()]).ok()?;
    let (e0, e1) = whole.domain();
    let (t0, t1) = (at_a.unwrap_or(e0), at_b.unwrap_or(e1));
    (t1 > t0).then(|| (Curve::Spline(Arc::new(whole)), t0, t1))
}

/// Everything a rebuilt sheet has to pass, with why it doesn't.
pub(crate) fn finished(out: &Body, was: &Body) -> std::result::Result<(), String> {
    validate(out).map_err(|why| format!("the result isn't a valid sheet: {}", why.join("; ")))?;
    if let Some(p) = holes_stray(out) {
        return Err(format!("an edge {} would cross its own face's outline", at(p)));
    }
    let mesh = tessellate(out, &TessParams::for_size(out.aabb().diagonal())).map_err(|why| format!("the result doesn't mesh, as a face's edges cross each other: {why}"))?;
    if !open_only_at_boundary(out, &mesh) {
        return Err("the result's mesh is torn somewhere other than its boundary".into());
    }
    // One that already crossed itself, as nothing stops a sketch's curve doing, isn't this one's to put right.
    if let Some(p) = crosses_itself(out, &mesh) {
        let before = tessellate(was, &TessParams::for_size(was.aabb().diagonal())).ok().and_then(|m| crosses_itself(was, &m));
        if before.is_none() {
            return Err(format!("the sheet would run into itself {}", at(p)));
        }
    }
    Ok(())
}

/// Where one of a face's holes isn't inside its outline, or is in another hole, or a loop runs the wrong way round. A mesh
/// doesn't always show it: a hole grown past everything around it meshes like any other.
fn holes_stray(body: &Body) -> Option<Vec3> {
    for face in &body.faces {
        const N: usize = 24;
        let points: Vec<Vec<Vec3>> = face.loops.iter().map(|lp| lp.iter().flat_map(|c| (0..N).map(|i| body.coedge_point(*c, i as f64 / N as f64)).collect::<Vec<_>>()).collect()).collect();
        let flat: Vec<Vec<Vec2>> = points.iter().map(|l| l.iter().map(|p| face.surface.to_chart(&face.chart, *p)).collect()).collect();
        let area = |l: &[Vec2]| (0..l.len()).map(|i| l[i].cross(l[(i + 1) % l.len()])).sum::<f64>() / 2.0;
        let inside = |l: &[Vec2], p: Vec2| {
            let mut odd = false;
            for i in 0..l.len() {
                let (a, b) = (l[i], l[(i + 1) % l.len()]);
                if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y) {
                    odd = !odd;
                }
            }
            odd
        };
        let sign = if face.flipped { -1.0 } else { 1.0 };
        for (k, l) in flat.iter().enumerate() {
            if area(l) * sign * if k == 0 { 1.0 } else { -1.0 } <= 0.0 {
                return Some(body.edges[face.loops[k][0].edge].eval_mid());
            }
            for (m, other) in flat.iter().enumerate().skip(1) {
                // Their outlines are only drawn as straight pieces here, so one that nearly touches is left to the mesh.
                if k != m && l.iter().filter(|p| inside(other, **p)).count() > l.len() / 8 {
                    return Some(body.edges[face.loops[m][0].edge].eval_mid());
                }
            }
            if k > 0 {
                let out = l.iter().filter(|p| !inside(&flat[0], **p)).count();
                if out > l.len() / 8 {
                    return Some(body.edges[face.loops[k][0].edge].eval_mid());
                }
            }
        }
    }
    None
}

/// Where a sheet runs into itself, if it does: an edge of one face's mesh going through another face, or a stretch of one
/// lying on another. It's found to the size of the mesh, so two faces that only graze each other can get by.
pub(crate) fn crosses_itself(body: &Body, mesh: &crate::tess::Mesh) -> Option<Vec3> {
    let index = Index::new(body);
    let size = body.rough_size();
    let mut on_face: Vec<Vec<[u32; 3]>> = vec![Vec::new(); body.faces.len()];
    for (t, tri) in mesh.triangles.iter().enumerate() {
        on_face[mesh.face_of_triangle[t] as usize].push(*tri);
    }
    let clear = 1e-6 * size.max(1.0);
    for f in 0..body.faces.len() {
        for g in 0..body.faces.len() {
            if f == g || !index.face_box_overlaps(g, &index.face_box(f)) {
                continue;
            }
            let theirs = &body.faces[g].surface;
            let same = ssi::coincident(&body.faces[f].surface, theirs, size).is_some();
            let box_g = index.face_box(g).inflated(clear);
            let near = |p: Vec3| box_g.contains(p);
            let mut known: crate::hash::HashMap<u32, f64> = crate::hash::HashMap::default();
            for tri in &on_face[f] {
                let p = tri.map(|i| mesh.positions[i as usize]);
                if same {
                    let m = (p[0] + p[1] + p[2]) / 3.0;
                    // Its middle, on the surface.
                    let q = theirs.project(m);
                    let inside = |x: Vec3| index.locate_on_face(g, x, 4.0 * TOL) == FaceLoc::Inside && index.locate_on_face(f, x, 4.0 * TOL) == FaceLoc::Inside;
                    if near(m) && inside(q) {
                        return Some(q);
                    }
                    continue;
                }
                let mut tri_box = Aabb::EMPTY;
                p.iter().for_each(|x| tri_box.add(*x));
                if !tri_box.overlaps(&box_g) {
                    continue;
                }
                let d = [0, 1, 2].map(|k| *known.entry(tri[k]).or_insert_with(|| theirs.sdf(p[k])));
                for k in 0..3 {
                    let (i, j) = (k, (k + 1) % 3);
                    if tri[i] > tri[j] || d[i].abs() <= clear || d[j].abs() <= clear || d[i] * d[j] > 0.0 {
                        continue;
                    }
                    let (mut lo, mut hi) = (0.0f64, 1.0f64);
                    for _ in 0..40 {
                        let m = (lo + hi) / 2.0;
                        if theirs.sdf(p[i].lerp(p[j], m)) * d[i] > 0.0 {
                            lo = m;
                        } else {
                            hi = m;
                        }
                    }
                    let x = p[i].lerp(p[j], (lo + hi) / 2.0);
                    // Off the true surface by the mesh's sag, so only what's clear of the other face's edges by that much.
                    let sag = body.faces[f].surface.sdf(x).abs();
                    let q = theirs.project(x);
                    if q.dist(x) <= clear && index.locate_on_face(g, q, (4.0 * TOL).max(4.0 * sag)) == FaceLoc::Inside {
                        return Some(q);
                    }
                }
            }
        }
    }
    None
}

// ----- Surfaces and curves carried on -----

/// A spline carried on straight past its ends to cover these parameters, as `Spline::derivs` already has it go.
pub(crate) fn longer(c: &Spline, t0: f64, t1: f64) -> Result<Spline> {
    let mut out = c.clone();
    for end in [false, true] {
        let (u0, u1) = out.domain();
        let by = if end { t1 - u1 } else { u0 - t0 };
        if by <= 0.0 {
            continue;
        }
        let turned = if end { out } else { out.reversed() };
        let grown = longer_at_end(&turned, by)?;
        out = if end {
            grown
        } else {
            // Turned back, with its parameters meaning what they did.
            let back = grown.reversed();
            Spline::new(back.degree(), back.knots().iter().map(|k| k - by).collect(), back.points().to_vec(), back.weights().to_vec())?
        };
    }
    Ok(out)
}

fn longer_at_end(c: &Spline, by: f64) -> Result<Spline> {
    let p = c.degree();
    let (_, u1) = c.domain();
    let (end, d) = (c.end(), c.derivative(u1));
    let w = *c.weights().last().unwrap();
    let mut points = c.points().to_vec();
    let mut weights = c.weights().to_vec();
    let n = points.len();
    let mut knots = c.knots()[..n].to_vec();
    // Where the weights are one, what's before and after goes on with one derivative, so the joint takes one knot less than
    // a corner would, and has no control point of its own.
    let plain = c.is_polynomial();
    if plain {
        points.pop();
        weights.pop();
        knots.extend(vec![u1; p - 1]);
    } else {
        knots.extend(vec![u1; p]);
    }
    for k in 1..=p {
        points.push(end + d * (by * k as f64 / p as f64));
        weights.push(w);
    }
    knots.extend(vec![u1 + by; p + 1]);
    Spline::new(p, knots, points, weights)
}

/// Replaces swept curves that a face now goes past the end of by the same curves carried on, so that nothing lies beyond
/// where a surface is written down.
fn on_whole_curves(mut body: Body) -> Result<Body> {
    let mut wanted: Vec<(Surface, f64, f64, Vec<usize>)> = Vec::new();
    for f in 0..body.faces.len() {
        let surface = &body.faces[f].surface;
        let (frame, curve, turned) = match surface {
            Surface::Extruded { frame, curve } => (frame, curve, false),
            Surface::Revolved { frame, curve } => (frame, curve, true),
            _ => continue,
        };
        let (mut lo, mut hi) = curve.spline.domain();
        for c in body.faces[f].loops.iter().flatten() {
            for i in 0..=16 {
                let l = frame.to_local(body.coedge_point(*c, i as f64 / 16.0));
                let t = curve.foot(if turned { v2(l.x.hypotenuse(l.y), l.z) } else { v2(l.x, l.y) }).t;
                lo = lo.min(t);
                hi = hi.max(t);
            }
        }
        match wanted.iter_mut().find(|w| w.0 == *surface) {
            Some(w) => {
                w.1 = w.1.min(lo);
                w.2 = w.2.max(hi);
                w.3.push(f);
            }
            None => wanted.push((surface.clone(), lo, hi, vec![f])),
        }
    }
    for (surface, lo, hi, faces) in wanted {
        let (Surface::Extruded { frame, curve } | Surface::Revolved { frame, curve }) = &surface else { continue };
        let (t0, t1) = curve.spline.domain();
        let hair = 1e-9 * (t1 - t0);
        if lo >= t0 - hair && hi <= t1 + hair {
            continue;
        }
        let grown = longer(&curve.spline, if lo < t0 - hair { lo } else { t0 }, if hi > t1 + hair { hi } else { t1 })?;
        let turned = matches!(surface, Surface::Revolved { .. });
        if turned && (grown.start().x < -TOL || grown.end().x < -TOL) {
            return Err(Error::InvalidInput("a turned face would be carried on across its axis".into()));
        }
        let curve = Arc::new(crate::spline::PlaneCurve::new(grown));
        let surface = if turned { Surface::Revolved { frame: *frame, curve } } else { Surface::Extruded { frame: *frame, curve } };
        for f in faces {
            let loops = body.faces[f].loops.clone();
            body.faces[f].chart = body.fit_face_chart(&surface, body.faces[f].flipped, &loops);
            body.faces[f].surface = surface.clone();
        }
    }
    Ok(body)
}
