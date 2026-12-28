//! Moving a rounded edge by rounding it again.
//!
//! A fillet moved along with the two walls it joins is the fillet of the moved walls: the ball that rolled along the edge
//! rolls along the same path, bigger or smaller by how far they moved. Where the walls run smooth into each other, as a
//! loft's do at its round end, a fillet narrows to nothing, and moving faces where they are can't follow that. The moved
//! walls run smooth somewhere else, so the fillet ends in the middle of an edge, or at a face with some of its width left.
//!
//! So here the fillet is taken off, the part without it is moved, and the edge that leaves is rounded again, as far as it's
//! sharp. The radius is measured on the fillet, against both its walls, and one that isn't the same all along is left alone.

use crate::blend::{fillet_once, BlendOptions};
use crate::boolean::classify::{FaceLoc, Index};
use crate::boolean::intersect;
use crate::build::box_solid;
use crate::delete::delete_faces_mapped;
use crate::error::{Error, Result};
use crate::math::*;
use crate::surface::Surface;
use crate::topo::{Body, Edge};

/// What a rounded edge's new face is tagged with until it has the old one's name, and a block that cuts off an end.
const AGAIN: u32 = u32::MAX - 44;
/// How different two measurements of a fillet's radius can be: well above how closely one is fitted.
const SAME_RADIUS: f64 = 1e-5;
/// How far two faces turn, as a sine, where they count as smooth: well within what lets a blend narrow to a point.
const SMOOTH: f64 = 1e-9;

fn refuse(why: &str) -> Error {
    Error::InvalidInput(format!("a fillet can't be moved by rounding its edge again: {why}"))
}

/// A face that rounds an edge between two others: which, and its radius, counted below zero for one that fills a corner in.
pub(crate) struct Round {
    pub(crate) face: usize,
    walls: [usize; 2],
    pub(crate) radius: f64,
}

/// How far a point is off a face's surface, on the outside.
fn outside(body: &Body, f: usize, p: Vec3) -> f64 {
    let s = body.faces[f].surface.sdf(p);
    if body.faces[f].flipped { -s } else { s }
}

/// Those of some faces that round an edge between two walls with one radius all along.
pub(crate) fn rounds(body: &Body, faces: &[usize]) -> Vec<Round> {
    let uses = body.edge_uses();
    let index = Index::new(body);
    faces
        .iter()
        .filter_map(|&f| {
            let mut walls: Vec<usize> = Vec::new();
            for c in body.faces[f].loops.iter().flatten() {
                let edge = &body.edges[c.edge];
                let g = uses[c.edge].iter().find(|u| u.0 != f)?.0;
                let smooth = [0.2, 0.5, 0.8].iter().all(|s| {
                    let p = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * s);
                    let (m, n) = (body.faces[f].outward_normal(p), body.faces[g].outward_normal(p));
                    m.cross(n).norm() < 1e-5 && m.dot(n) > 0.0
                });
                if smooth && !walls.contains(&g) {
                    walls.push(g);
                }
            }
            let &[a, b] = walls.as_slice() else { return None };
            // From a point on it, the middle of the ball is square in, as far from each wall as from the point.
            let (lo, hi) = body.face_chart_bounds(f);
            let mut found: Vec<f64> = Vec::new();
            for i in 1..6 {
                for j in 1..6 {
                    let uv = v2(lo.x + (hi.x - lo.x) * i as f64 / 6.0, lo.y + (hi.y - lo.y) * j as f64 / 6.0);
                    let p = body.faces[f].surface.from_chart(&body.faces[f].chart, uv);
                    if index.locate_on_face(f, p, 1e-6) != FaceLoc::Inside {
                        continue;
                    }
                    let n = body.faces[f].outward_normal(p);
                    for g in [a, b] {
                        let gap = outside(body, g, p);
                        let mut r = 0.0;
                        for _ in 0..20 {
                            let c = p - n * r;
                            let lean = 1.0 - n.dot(body.faces[g].outward_normal(c));
                            if lean < 0.02 {
                                r = f64::NAN;
                                break;
                            }
                            let by = (outside(body, g, c) + r) / lean;
                            r -= by;
                            if by.abs() < 1e-12 {
                                break;
                            }
                        }
                        // Too nearly level with the wall there to tell.
                        if r.is_finite() && gap.abs() > 1e-6 {
                            found.push(r);
                        }
                    }
                }
            }
            if found.len() < 4 {
                return None;
            }
            let radius = found.iter().sum::<f64>() / found.len() as f64;
            let same = found.iter().all(|r| (r - radius).abs() < SAME_RADIUS * radius.abs().max(1.0));
            (same && radius.abs() > MIN_FEATURE).then_some(Round { face: f, walls: [a, b], radius })
        })
        .collect()
}

/// Moves a part with a rounded edge, as the top of this file says: one of the faces `among`, if there are any to go by.
/// `offset` moves the part without it.
pub(crate) fn offset(body: &Body, distances: &[f64], among: Option<&[usize]>, offset: &dyn Fn(&Body, &[f64]) -> Result<Body>) -> Result<Body> {
    let moves_as_one = |r: &Round| r.walls.iter().all(|&g| (distances[g] - distances[r.face]).abs() < TOL);
    let mut last = refuse("there's none in the way with the same radius all along that moves with both its walls");
    let faces: Vec<usize> = (0..body.faces.len()).filter(|f| among.is_none_or(|a| a.contains(f))).collect();
    for round in rounds(body, &faces).iter().filter(|r| distances[r.face] != 0.0 && moves_as_one(r)).take(2) {
        match one(body, distances, round, offset) {
            Ok(done) => return Ok(done),
            Err(why) => last = why,
        }
    }
    Err(last)
}

fn one(body: &Body, distances: &[f64], round: &Round, offset: &dyn Fn(&Body, &[f64]) -> Result<Body>) -> Result<Body> {
    let d = distances[round.face];
    // Moving out grows a rounded corner and shrinks a filled one.
    let radius = round.radius + d;
    if !(radius * round.radius > 0.0 && radius.abs() > MIN_FEATURE) {
        return Err(refuse("it's used up"));
    }
    let (plain, from) = delete_faces_mapped(body, &[round.face])?;
    let on = |f: usize| from.iter().position(|&g| g == f);
    let (Some(a), Some(b)) = (on(round.walls[0]), on(round.walls[1])) else { return Err(refuse("a wall went with it")) };
    // The edge it was on, now sharp: one between the walls that isn't on the part.
    let uses = plain.edge_uses();
    let index = Index::new(body);
    let sharp: Vec<usize> = (0..plain.edges.len())
        .filter(|&e| uses[e].iter().any(|u| u.0 == a) && uses[e].iter().any(|u| u.0 == b))
        .filter(|&e| {
            let p = plain.edges[e].eval_mid();
            (0..body.faces.len()).all(|f| index.locate_on_face(f, p, 1e-6) == FaceLoc::Outside || body.faces[f].surface.sdf(p).abs() > 1e-6)
        })
        .collect();
    let &[old] = sharp.as_slice() else { return Err(refuse("its walls don't meet in one edge")) };
    let middle = plain.edges[old].eval_mid();

    // Where the walls run smooth into each other at a flat face that moves the other way from what leaves the edge room, the
    // part is moved with that face out of the way, and cut off where it should be.
    let mut moves: Vec<f64> = from.iter().map(|&f| distances[f]).collect();
    let mut cut: Vec<usize> = Vec::new();
    for v in [plain.edges[old].v0, plain.edges[old].v1] {
        let p = plain.vertices[v];
        if turn(&plain, a, b, p) > 0.1 {
            continue;
        }
        for e in (0..plain.edges.len()).filter(|&e| plain.edges[e].v0 == v || plain.edges[e].v1 == v) {
            for g in uses[e].iter().map(|u| u.0).filter(|&g| g != a && g != b) {
                if !cut.contains(&g) && moves[g] < 0.0 && matches!(plain.faces[g].surface, Surface::Plane(_)) {
                    cut.push(g);
                }
            }
        }
    }
    let ends: Vec<f64> = cut.iter().map(|&g| moves[g]).collect();
    cut.iter().for_each(|&g| moves[g] = moves[g].abs());
    let mut moved = offset(&plain, &moves)?;

    // The moved edge: between the moved walls, and the nearest such to the one before.
    let uses = moved.edge_uses();
    let off = |f: usize, p: Vec3| (outside(&plain, f, p) - d).abs() < 1e-5;
    let edge = (0..moved.edges.len())
        .filter(|&e| uses[e].len() == 2 && uses[e].iter().all(|u| [a, b].iter().any(|&w| moved.faces[u.0].tag == plain.faces[w].tag)))
        .filter(|&e| {
            let m = &moved.edges[e];
            [0.3, 0.5, 0.7].iter().map(|s| m.curve.eval(m.t0 + (m.t1 - m.t0) * s)).all(|p| off(a, p) && off(b, p))
        })
        .min_by(|&x, &y| moved.edges[x].eval_mid().dist(middle).total_cmp(&moved.edges[y].eval_mid().dist(middle)))
        .ok_or_else(|| refuse("the moved walls don't meet in an edge"))?;
    let edge = as_far_as_sharp(&mut moved, edge, uses[edge][0].0, uses[edge][1].0)?;
    let mut done = fillet_once(&moved, &[edge], radius.abs(), BlendOptions { propagate: true }, AGAIN)?;
    let old = &body.faces[round.face];
    for f in &mut done.faces {
        if f.tag.feature == AGAIN {
            f.tag = old.tag;
            f.origin = old.origin.clone();
        }
    }
    for (&g, &by) in cut.iter().zip(&ends) {
        let face = &plain.faces[g];
        let Surface::Plane(at) = face.surface else { continue };
        let out = if face.flipped { -at.z } else { at.z };
        let size = 4.0 * (done.aabb().diagonal() + body.aabb().diagonal());
        let x = out.any_perpendicular();
        let y = (-out).cross(x);
        let corner = at.origin + out * by;
        let near = corner + (done.aabb().center() - corner) - out * (done.aabb().center() - corner).dot(out);
        let block = box_solid(&Frame { origin: near - (x + y) * (size / 2.0), x, y, z: -out }, size, size, size, AGAIN)?;
        done = intersect(&done, &block)?;
        for f in &mut done.faces {
            if f.tag.feature == AGAIN {
                f.tag = face.tag;
                f.origin = face.origin.clone();
            }
        }
    }
    Ok(done)
}

/// How far two faces turn from one to the other at a point, as a sine.
fn turn(body: &Body, a: usize, b: usize, p: Vec3) -> f64 {
    body.faces[a].outward_normal(p).cross(body.faces[b].outward_normal(p)).norm()
}

/// Cuts an edge where its faces come to run smooth into each other, if they do toward one of its ends, and gives the piece
/// that's sharp.
fn as_far_as_sharp(body: &mut Body, e: usize, a: usize, b: usize) -> Result<usize> {
    let edge = body.edges[e].clone();
    let sharp = |t: f64| turn(body, a, b, edge.curve.eval(t)) > SMOOTH;
    let middle = (edge.t0 + edge.t1) / 2.0;
    let (first, last) = (sharp(edge.t0), sharp(edge.t1));
    if !sharp(middle) || (!first && !last) {
        return Err(refuse("the moved walls aren't sharp in the middle of its edge"));
    }
    if first && last {
        return Ok(e);
    }
    let (mut on, mut out) = (middle, if first { edge.t1 } else { edge.t0 });
    for _ in 0..60 {
        let t = (on + out) / 2.0;
        if sharp(t) { on = t } else { out = t }
    }
    let v = body.add_vertex(edge.curve.eval(on));
    let n = body.edges.len();
    body.edges[e] = Edge { curve: edge.curve.clone(), t0: edge.t0, t1: on, v0: edge.v0, v1: v };
    body.edges.push(Edge { curve: edge.curve.clone(), t0: on, t1: edge.t1, v0: v, v1: edge.v1 });
    for l in body.faces.iter_mut().flat_map(|f| &mut f.loops) {
        if let Some(i) = l.iter().position(|c| c.edge == e) {
            let mut second = l[i];
            second.edge = n;
            l.insert(if second.reversed { i } else { i + 1 }, second);
        }
    }
    Ok(if first { e } else { n })
}
