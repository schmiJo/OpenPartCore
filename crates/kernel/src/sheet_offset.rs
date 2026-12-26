//! A sheet moved a distance off itself, along its faces' outward normals, or against them if the distance is negative.
//!
//! Each face goes to the surface that far from its own. Faces that meet at an angle meet again where their moved surfaces do,
//! so a fold stays sharp, and those that meet smoothly still do. The boundary goes straight along the normals, so a flat
//! panel's outline keeps its size. Where two faces at a fold have boundaries that this takes to different places, each keeps
//! its own, and the face that ends up reaching further has a boundary edge along the rest of the fold.
//!
//! Exact on planes, cylinders, cones, spheres and tori, and a free-form surface is kept as itself moved, which is exact as well.
//! An extruded or turned curve becomes the free-form surface it already is, moved. A boundary that isn't a line or a circle is
//! fitted, within 1.5e-7.

use crate::boolean::simplify::simplify;
use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::math::*;
use crate::sheet::sew;
use crate::sheet_extend::{cut_across, Patches};
use crate::sheet_move::{at, finished, longer, meets_smoothly, samples, Move, Path, Stuck, Uses};
use crate::spline::PlaneCurve;
use crate::surface::Surface;
use crate::thicken::{lift, Wall};
use crate::tess::{tessellate, TessParams};
use crate::topo::{Body, Coedge, Edge, FaceTag};
use crate::tweak::{boundary_samples, moved_surface};
use crate::validate::validate;
use std::sync::Arc;

const WHAT: &str = "offsetting a sheet";

fn refuse(why: String) -> Error {
    Error::InvalidInput(format!("{WHAT}: {why}"))
}

/// The smallest move that takes something `d` along each of these normals.
fn shift(normals: &[Vec3], d: f64) -> Vec3 {
    let mut x = Vec3::ZERO;
    for _ in 0..400 {
        let was = x;
        for n in normals {
            x += *n * (d - n.dot(x));
        }
        if x.dist(was) < 1e-12 * d.abs() {
            break;
        }
    }
    x
}

/// Moves a sheet `distance` off itself. See the module's notes for what its edges do.
pub fn offset_sheet(sheet: &Body, distance: f64) -> Result<Body> {
    if !sheet.sheet {
        return Err(Error::InvalidInput("this offset takes a sheet, and this is a solid".into()));
    }
    if !(distance.is_finite() && distance.abs() >= MIN_FEATURE && distance.abs() <= MAX_COORD) {
        return Err(refuse(format!("a distance of {distance} isn't a sensible one")));
    }
    whole_or_halved(sheet, distance, 0)
}

/// Moves a sheet, cut in two first where a face would go more than half way round, which is as far as one can.
fn whole_or_halved(sheet: &Body, d: f64, depth: usize) -> Result<Body> {
    let wide = match moved_off(sheet, d) {
        Ok(done) => return Ok(done),
        Err(Stuck::Why(why)) => return Err(why),
        Err(Stuck::Wide(f, tube)) => (f, tube),
    };
    let mut last = refuse("a face would go too far round its own surface".into());
    if depth < 3 {
        for halves in cut_across(sheet, wide.0, wide.1) {
            match halves.and_then(|(a, b)| sew(&[&whole_or_halved(&a, d, depth + 1)?, &whole_or_halved(&b, d, depth + 1)?], 1e-6)) {
                Ok(done) if done.sheet => {
                    finished(&done, sheet).map_err(refuse)?;
                    return Ok(done);
                }
                Ok(_) => last = refuse("it would close up on itself".into()),
                Err(why) => last = why,
            }
        }
    }
    Err(last)
}

fn moved_off(sheet: &Body, d: f64) -> std::result::Result<Body, Stuck> {
    let mut last = None;
    for reach in reaches(sheet, d)? {
        let done = moving(sheet, d, reach, false).and_then(|m| m.rebuilt());
        match done {
            Ok(done) if Patches::of(&done, 1.0).enough(&done) => return Ok(done),
            Ok(_) => last = last.or(Some(refuse("a face would have to be carried on further than it can be".into()))),
            Err(Stuck::Why(why)) => last = last.or(Some(why)),
            Err(wide) => return Err(wide),
        }
    }
    Err(last.unwrap_or_else(|| refuse("nothing was tried".into())).into())
}

/// How far to carry faces on past where their curves and patches end, for each try. Only a fold can ask for that.
fn reaches(sheet: &Body, d: f64) -> Result<Vec<Option<f64>>> {
    let uses = sheet.edge_uses();
    for e in 0..sheet.edges.len() {
        if uses[e].len() == 2 && !meets_smoothly(sheet, &uses, e)? {
            return Ok(vec![None, Some(4.0 * d.abs()), Some(16.0 * d.abs())]);
        }
    }
    Ok(vec![None])
}

/// A solid from a whole sheet: the space between it and itself moved `d` off, closed by walls standing on its boundary. Its
/// near faces keep their names. The far ones are `(feature, face)`, and the walls after them, in the order of the edges.
///
/// Where the boundary crosses a fold, the two walls there have to meet along one line from the old corner to the new one. They
/// follow the faces' normals if that does, and otherwise they lie in the plane that both edges there are in, if they are.
pub(crate) fn slab(sheet: &Body, d: f64, feature: u32) -> Result<Body> {
    let mut last = None;
    for flat in [false, true] {
        for reach in reaches(sheet, d)? {
            match slab_once(sheet, d, feature, reach, flat) {
                Ok(done) => return Ok(done),
                Err(Stuck::Why(why)) => last = last.or(Some(why)),
                Err(Stuck::Wide(..)) => last = last.or(Some(refuse("a face would go more than half way round its surface. Split the sheet across it first".into()))),
            }
        }
    }
    Err(last.unwrap_or_else(|| refuse("nothing was tried".into())))
}

fn slab_once(sheet: &Body, d: f64, feature: u32, reach: Option<f64>, flat: bool) -> std::result::Result<Body, Stuck> {
    let going = moving(sheet, d, reach, flat)?;
    let (far, whole) = going.in_place()?;
    if !whole {
        return Err(refuse("the walls standing on the sheet's boundary don't meet at a fold".into()).into());
    }
    if !Patches::of(&far, 1.0).enough(&far) {
        return Err(refuse("a face would have to be carried on further than it can be".into()).into());
    }
    let uses = sheet.edge_uses();
    let (nv, ne) = (sheet.vertices.len(), sheet.edges.len());
    let mut out = Body { tolerance: sheet.tolerance, ..Body::default() };
    out.vertices = sheet.vertices.iter().chain(&far.vertices).copied().collect();
    out.edges = sheet.edges.clone();
    out.edges.extend(far.edges.iter().map(|e| Edge { v0: e.v0 + nv, v1: e.v1 + nv, ..e.clone() }));
    // In front of the sheet, the solid is on the side its faces look to, so they look into it and have to turn round.
    let front = d > 0.0;
    let turned = |lp: &[Coedge], by: usize, turn: bool| -> Vec<Coedge> {
        let moved = lp.iter().map(|c| Coedge { edge: c.edge + by, reversed: c.reversed });
        if turn { moved.rev().map(|c| c.flipped()).collect() } else { moved.collect() }
    };
    for face in &sheet.faces {
        let i = out.add_face(face.surface.clone(), face.flipped != front, face.loops.iter().map(|lp| turned(lp, 0, front)).collect(), face.tag);
        out.faces[i].origin = face.origin.clone();
    }
    for (f, face) in far.faces.iter().enumerate() {
        out.add_face(face.surface.clone(), face.flipped == front, face.loops.iter().map(|lp| turned(lp, ne, !front)).collect(), FaceTag { feature, slot: f as u32 });
    }
    // A line up from each corner of the boundary.
    let mut riser: Vec<Option<Coedge>> = vec![None; nv];
    let mut slot = sheet.faces.len() as u32;
    for (e, edge) in sheet.edges.iter().enumerate() {
        let [(f, _, _, reversed)] = uses[e][..] else { continue };
        let wall = going.paths[e].wall.clone().expect("a boundary edge has a wall");
        for v in [edge.v0, edge.v1] {
            if riser[v].is_some() {
                continue;
            }
            let (a, b) = (out.vertices[v], out.vertices[v + nv]);
            let around: Vec<Surface> = (0..ne).filter(|x| uses[*x].len() == 1 && (sheet.edges[*x].v0 == v || sheet.edges[*x].v1 == v)).filter_map(|x| going.paths[x].wall.clone()).collect();
            if (0..=8).any(|k| around.iter().any(|w| w.sdf(a.lerp(b, k as f64 / 8.0)).abs() > TOL)) {
                return Err(refuse(format!("the walls standing on the sheet's boundary don't meet along a line at the fold {}", at(a))).into());
            }
            riser[v] = Some(out.add_edge(Curve::line_through(a, b), 0.0, a.dist(b), v, v + nv));
        }
        let (from, to) = if reversed { (edge.v1, edge.v0) } else { (edge.v0, edge.v1) };
        let (near, over) = (Coedge { edge: e, reversed }, Coedge { edge: e + ne, reversed });
        let (up, down) = (riser[to].unwrap(), riser[from].unwrap().flipped());
        // Going round it as seen from outside the solid.
        let ring = vec![near, up, over.flipped(), down];
        let ring = if front { ring } else { ring.into_iter().rev().map(|c| c.flipped()).collect() };
        let face = &sheet.faces[f];
        let p = edge.eval_mid();
        let run = edge.curve.derivative((edge.t0 + edge.t1) / 2.0) * if reversed { -1.0 } else { 1.0 };
        let outward = run.cross(face.outward_normal(p));
        let probe = p.lerp(far.edges[e].eval_mid(), 0.5);
        let flipped = wall.normal(wall.project(probe)).dot(outward) < 0.0;
        let k = out.add_face(wall, flipped, vec![ring], FaceTag { feature, slot });
        out.faces[k].origin.between = vec![face.tag];
        slot += 1;
    }
    out.compute_shells();
    let out = simplify(out)?;
    validate(&out).map_err(|why| refuse(format!("with a thickness it isn't a valid solid: {}", why.join("; "))))?;
    let mesh = tessellate(&out, &TessParams::draft_for_size(out.aabb().diagonal()))?;
    if mesh.open_edge_count() > 0 {
        return Err(refuse("with a thickness it doesn't mesh into a closed surface".into()).into());
    }
    let volume = crate::mass::mass_properties(&out).volume;
    if !(volume > 0.0) {
        return Err(refuse(format!("with a thickness it has a volume of {volume}, so it has turned inside out")).into());
    }
    if let Some(p) = crate::sheet_move::crosses_itself(&out, &mesh) {
        return Err(refuse(format!("with a thickness it would run into itself {}", at(p))).into());
    }
    Ok(out)
}

/// Where everything goes. With `flat`, boundary edges on the two sides of a fold that lie in one plane stay in it.
fn moving(sheet: &Body, d: f64, reach: Option<f64>, flat: bool) -> std::result::Result<Move<'_>, Stuck> {
    let uses = sheet.edge_uses();
    let mut base: Vec<Surface> = sheet.faces.iter().map(|f| f.surface.clone()).collect();
    if let Some(reach) = reach {
        let mut patches = Patches::of(sheet, reach);
        patches.everything();
        base = patches.surfaces(sheet)?;
        for s in &mut base {
            let (Surface::Extruded { frame, curve } | Surface::Revolved { frame, curve }) = &*s else { continue };
            let c = &curve.spline;
            if c.start().dist(c.end()) < TOL {
                continue;
            }
            let (t0, t1) = c.domain();
            let turned = matches!(s, Surface::Revolved { .. });
            let by = |t: f64| reach / c.derivative(t).norm();
            let mut grown = longer(c, t0 - by(t0), t1 + by(t1))?;
            if turned && (grown.start().x < MIN_FEATURE || grown.end().x < MIN_FEATURE) {
                grown = c.clone();
            }
            let curve = Arc::new(PlaneCurve::new(grown));
            let frame = *frame;
            *s = if turned { Surface::Revolved { frame, curve } } else { Surface::Extruded { frame, curve } };
        }
    }
    // Faces on one surface stay on one, so that a seam between them still is.
    let mut made: Vec<(Surface, f64, Surface)> = Vec::new();
    let mut surfaces = Vec::with_capacity(base.len());
    for (f, face) in sheet.faces.iter().enumerate() {
        let by = if face.flipped { -d } else { d };
        let known = made.iter().find(|m| m.0 == base[f] && m.1 == by).map(|m| m.2.clone());
        surfaces.push(match known {
            Some(s) => s,
            None => {
                let points: Vec<Vec3> = (0..sheet.faces.len()).filter(|g| base[*g] == base[f]).flat_map(|g| boundary_samples(sheet, g)).collect();
                let s = moved_surface(&base[f], by, &points).map_err(|why| refuse(why.to_string()))?;
                made.push((base[f].clone(), by, s.clone()));
                s
            }
        });
    }
    let mut around: Vec<Vec<Vec3>> = vec![Vec::new(); sheet.vertices.len()];
    for face in &sheet.faces {
        for c in face.loops.iter().flatten() {
            let v = sheet.start_vertex(*c);
            around[v].push(face.outward_normal(sheet.vertices[v]));
        }
    }
    let starts: Vec<Vec3> = sheet.vertices.iter().zip(&around).map(|(p, n)| *p + shift(n, d)).collect();
    let mut paths = Vec::with_capacity(sheet.edges.len());
    for (e, edge) in sheet.edges.iter().enumerate() {
        let faces: Vec<usize> = uses[e].iter().map(|u| u.0).collect();
        let track: Vec<Vec3> = samples(edge, 16).into_iter().map(|p| p + shift(&faces.iter().map(|f| sheet.faces[*f].outward_normal(p)).collect::<Vec<_>>(), d)).collect();
        if faces.len() == 2 && !meets_smoothly(sheet, &uses, e)? {
            // A line that only moves over stays that line, which is worth knowing.
            let curve = match &edge.curve {
                Curve::Line { dir, .. } => Some((Curve::Line { origin: track[8], dir: *dir }, -1.0, 1.0)),
                _ => None,
            };
            paths.push(Path { wall: None, curve, track, still: false });
            continue;
        }
        let face = &sheet.faces[faces[0]];
        let n = |p: Vec3| face.outward_normal(p);
        let tangent = edge.curve.derivative((edge.t0 + edge.t1) / 2.0);
        let up = lift(edge, &n, d, tangent.cross(n(edge.eval_mid())).normalized()).map_err(|why| refuse(format!("the edge {}: {why}", at(edge.eval_mid()))))?;
        let wall = match up.wall {
            Wall::Exact(s) => s,
            Wall::Fitted(patch) => Surface::Free { frame: Frame::WORLD, patch },
        };
        paths.push(Path { wall: Some(wall), curve: Some(up.top), track, still: false });
    }
    if flat {
        for (v, _) in sheet.vertices.iter().enumerate() {
            let here: Vec<usize> = (0..sheet.edges.len()).filter(|e| sheet.edges[*e].v0 == v || sheet.edges[*e].v1 == v).collect();
            let open: Vec<usize> = here.iter().copied().filter(|e| uses[*e].len() == 1).collect();
            let [a, b] = open[..] else { continue };
            if here.len() < 3 {
                continue;
            }
            if let Some(w) = shared_plane(sheet, &uses, a, b) {
                for e in [a, b] {
                    for e in straight_on(sheet, &uses, v, e) {
                        paths[e].wall = Some(w.clone());
                        paths[e].curve = None;
                    }
                }
            }
        }
    }
    let moved = vec![true; sheet.faces.len()];
    Ok(Move { body: sheet, surfaces, moved, paths, starts, what: WHAT })
}

/// A boundary edge that starts at `v`, and those that carry on from it along the same line: a straight boundary can be in
/// pieces, where something else meets it, and they all stand on one wall.
fn straight_on(sheet: &Body, uses: &Uses, v: usize, e: usize) -> Vec<usize> {
    let mut run = vec![e];
    let Curve::Line { origin, dir } = sheet.edges[e].curve else { return run };
    let (mut v, mut e) = (v, e);
    loop {
        let edge = &sheet.edges[e];
        v = if edge.v0 == v { edge.v1 } else { edge.v0 };
        let here: Vec<usize> = (0..sheet.edges.len()).filter(|x| *x != e && (sheet.edges[*x].v0 == v || sheet.edges[*x].v1 == v)).collect();
        let [next] = here[..] else { return run };
        let on_line = |p: Vec3| (p - origin).cross(dir).norm() <= TOL * dir.norm();
        let more = &sheet.edges[next];
        if run.contains(&next) || uses[next].len() != 1 || !matches!(more.curve, Curve::Line { .. }) || !on_line(sheet.vertices[more.v0]) || !on_line(sheet.vertices[more.v1]) {
            return run;
        }
        run.push(next);
        e = next;
    }
}

/// The plane that two edges are both in, if there's one and it crosses the faces they bound.
fn shared_plane(sheet: &Body, uses: &Uses, a: usize, b: usize) -> Option<Surface> {
    let points: Vec<Vec3> = [a, b].iter().flat_map(|e| samples(&sheet.edges[*e], 8)).collect();
    let far = points.iter().copied().max_by(|p, q| p.dist(points[0]).total_cmp(&q.dist(points[0])))?;
    let way = (far - points[0]).normalized();
    let off = |p: Vec3| (p - points[0]) - way * (p - points[0]).dot(way);
    let side = points.iter().copied().max_by(|p, q| off(*p).norm().total_cmp(&off(*q).norm()))?;
    if off(side).norm() < 1e-6 {
        return None;
    }
    let n = way.cross(off(side)).normalized();
    if points.iter().any(|p| (*p - points[0]).dot(n).abs() > 1e-9 * (1.0 + points[0].norm())) {
        return None;
    }
    let crosses = [a, b].iter().all(|e| samples(&sheet.edges[*e], 4).iter().all(|p| sheet.faces[uses[*e][0].0].surface.normal(*p).cross(n).norm() > 0.1));
    crosses.then(|| Surface::Plane(Frame::from_z(points[0], n)))
}
