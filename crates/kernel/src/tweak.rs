//! Offset, shell and draft, which all change a body's surfaces.
//!
//! Each face gets a new surface. Then every vertex is found again where its new surfaces meet, and
//! every edge is rebuilt between its new vertices. All five surface types offset to their own kind, and
//! a drafted cylinder is a cone, so the result is as exact as the original.
//!
//! A change can be too big for a face to survive: a fillet smaller than the distance, a hole that closes, a chamfer that
//! gets used up. Such a face is redundant by then, as its neighbours have moved past it, so it's deleted, with `delete`,
//! and the change is tried again without it, which comes to the same result. That finds a chain of them in turn.
//!
//! Walls can also cross each other, where the part would split in two or two parts of it would join. A surface crossing
//! itself isn't untangled here. It's avoided, by taking the part apart: moving in, a part with a pocket is the pocket's
//! surroundings moved in, less the pocket moved out, since a point is that far inside the first if and only if it's that far
//! inside the block and that far from the pocket. Moving out, a part with a boss is the part without it moved out, together
//! with the boss moved out. Those pieces don't cross themselves, and a Boolean settles what they do to each other, including
//! any splitting or joining. `delete` finds the pieces, so this takes what it takes: pockets, bosses, slots and the like.
//!
//! What parts at a neck and isn't made of such pieces is cut across it, or has the neck cut out, by `necks`, or is moved by
//! its outline, by `turned`.

use crate::boolean::classify::{BodyLoc, FaceLoc, Index};
use crate::boolean::roots::{curve_surface_contact, Contact};
use crate::boolean::simplify::simplify;
use crate::boolean::ssi::{self, Ssi};
use crate::boolean::{subtract, union};
use crate::delete::delete_faces_mapped;
use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::math::*;
use crate::necks::{self, Along, Given};
use crate::patch::Patch;
use crate::rail::{near_tangent, Rail};
use crate::spline::Spline;
use crate::surface::{refine_on_two, Surface};
use crate::tess::{tessellate, TessParams};
use crate::topo::{Body, Edge, FaceOrigin, FaceTag};
use crate::validate::validate;
use std::sync::Arc;

/// How much two faces' normals can differ along an edge and still count as tangent.
const TANGENT: f64 = 1e-7;

fn refuse(what: String) -> Error {
    Error::InvalidInput(what)
}

/// What stopped a change, and which faces or edges it came down to, if any, for `heal` to take off. `at` is the faces at the
/// place it stopped at, where that's known, whether or not taking them off would help.
struct Stuck {
    why: Error,
    faces: Vec<usize>,
    edges: Vec<usize>,
    at: Vec<usize>,
}

impl From<Error> for Stuck {
    fn from(why: Error) -> Stuck {
        Stuck { why, faces: Vec::new(), edges: Vec::new(), at: Vec::new() }
    }
}

impl Stuck {
    /// Something that went wrong at an edge, which its message gets to say, if it doesn't say where already.
    fn at_edge(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], e: usize, why: Error) -> Stuck {
        let at: Vec<usize> = uses[e].iter().map(|u| u.0).collect();
        let kinds: Vec<&str> = at.iter().map(|&f| body.faces[f].surface.name()).collect();
        let place = format!("at the edge {} between a {}", near(body.edges[e].eval_mid()), kinds.join(" and a "));
        Stuck { why: placed(why, &place), at, ..Stuck::from(Error::Internal(String::new())) }
    }
}

/// A place, for a refusal to name.
fn near(p: Vec3) -> String {
    format!("near ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z)
}

/// A refusal with the place it's about added, unless it names one already.
fn placed(why: Error, place: &str) -> Error {
    let add = |s: String| if s.contains("near (") { s } else { format!("{s}, {place}") };
    match why {
        Error::InvalidInput(s) => Error::InvalidInput(add(s)),
        Error::Unsupported(s) => Error::Unsupported(add(s)),
        Error::NearDegenerate(s) => Error::NearDegenerate(add(s)),
        Error::Internal(s) => Error::Internal(add(s)),
        other => other,
    }
}

/// Why a part couldn't be changed by moving its faces where they are, and which of its faces that came down to: those at
/// the place it stopped, and any that had been taken off by then. None if it isn't known.
struct Stopped {
    why: Error,
    at: Option<Vec<usize>>,
}

impl From<Error> for Stopped {
    fn from(why: Error) -> Stopped {
        Stopped { why, at: None }
    }
}

impl From<Stopped> for Error {
    fn from(stopped: Stopped) -> Error {
        stopped.why
    }
}

impl From<Stopped> for Stuck {
    fn from(stopped: Stopped) -> Stuck {
        Stuck { at: stopped.at.unwrap_or_default(), ..Stuck::from(stopped.why) }
    }
}

/// A point of a face, about the middle of it, or on its edge if the middle is off it.
fn middle_of(body: &Body, f: usize) -> Vec3 {
    let around = boundary_samples(body, f);
    let mean = around.iter().fold(Vec3::ZERO, |sum, p| sum + *p) / around.len().max(1) as f64;
    let on = body.faces[f].surface.project(mean);
    if Index::new(body).locate_on_face(f, on, 1e-6) == FaceLoc::Inside { on } else { around.first().copied().unwrap_or(mean) }
}

/// What a check of a body found wrong with it, with the place and the faces there. The checks name a face or an edge by its
/// number, which says nothing to whoever asked for the change.
fn unsound(body: &Body, what: &str, found: &str) -> Stopped {
    let numbered = |kind: &str, count: usize| {
        let i = found.find(kind)? + kind.len();
        found[i..].chars().take_while(char::is_ascii_digit).collect::<String>().parse::<usize>().ok().filter(|&n| n < count)
    };
    let (edge, face) = (numbered("edge ", body.edges.len()), numbered("face ", body.faces.len()));
    let (at, place) = match (edge, face) {
        (Some(e), _) => (body.edge_uses()[e].iter().map(|u| u.0).collect(), body.edges[e].eval_mid()),
        (None, Some(f)) => (vec![f], middle_of(body, f)),
        (None, None) => return refuse(format!("{what}: {found}")).into(),
    };
    Stopped { why: refuse(format!("{what} {}: {found}", near(place))), at: Some(at) }
}

/// That a changed body is a valid solid.
fn sound(body: &Body) -> std::result::Result<(), Stopped> {
    validate(body).map(|_| ()).map_err(|defects| unsound(body, "the result isn't a valid solid", &defects.join("; ")))
}

/// Whether two faces meet convex, concave or smoothly along an edge, by its middle.
fn edge_kind(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], e: usize) -> Option<bool> {
    let [a, b] = uses[e].as_slice() else { return None };
    let p = body.edges[e].eval_mid();
    let (fa, fb) = (&body.faces[a.0], &body.faces[b.0]);
    let (na, nb) = (fa.outward_normal(p), fb.outward_normal(p));
    if na.cross(nb).norm() < TANGENT * 10.0 {
        return None;
    }
    let edge = &body.edges[e];
    let t = edge.curve.derivative((edge.t0 + edge.t1) / 2.0) * if a.3 { -1.0 } else { 1.0 };
    // Away from the first face, across the edge. A convex edge has the second face's normal leaning that way.
    Some(t.cross(na).dot(nb) > 0.0)
}

/// Deletes the faces that something has gone wrong for, from those named, or those with the most of their edges turned
/// round. If they can't go alone, it takes those joined to them by the kind of edge that closes up under this change.
fn heal(body: &Body, stuck: &Stuck, closes: &dyn Fn(usize, bool) -> bool) -> Option<(Body, Vec<usize>)> {
    let uses = body.edge_uses();
    let mut group: Vec<usize> = stuck.faces.clone();
    let mut alone: Option<usize> = None;
    if group.is_empty() {
        if stuck.edges.is_empty() {
            return None;
        }
        let mut count = vec![0usize; body.faces.len()];
        for &e in &stuck.edges {
            for u in &uses[e] {
                count[u.0] += 1;
            }
        }
        let score = |f: usize| count[f] as f64 / body.faces[f].loops.iter().map(Vec::len).sum::<usize>().max(1) as f64;
        let best = (0..body.faces.len()).map(score).fold(0.0f64, f64::max);
        group = (0..body.faces.len()).filter(|&f| score(f) >= best - 1e-9).collect();
        alone = group.iter().copied().min_by(|&a, &b| body.face_aabb(a).diagonal().total_cmp(&body.face_aabb(b).diagonal()));
    }
    // Separate groups go one at a time, as one of them failing says nothing about the others, and the next try finds
    // what's left.
    let joined = |a: usize, b: usize| {
        body.faces[a].loops.iter().flatten().any(|c| uses[c.edge].iter().any(|u| u.0 == b))
    };
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for &f in &group {
        let (mut touching, rest): (Vec<Vec<usize>>, Vec<Vec<usize>>) = groups.into_iter().partition(|g| g.iter().any(|&h| joined(f, h)));
        let mut merged: Vec<usize> = touching.drain(..).flatten().collect();
        merged.push(f);
        groups = rest;
        groups.push(merged);
    }
    let size = ssi_size(body);
    for start in groups {
        let mut group = start;
        for _ in 0..8 {
            if group.len() >= body.faces.len() {
                break;
            }
            if let Ok(done) = delete_faces_mapped(body, &group) {
                return Some(done);
            }
            if let Some(f) = alone.take() {
                if group.len() > 1 {
                    if let Ok(done) = delete_faces_mapped(body, &[f]) {
                        return Some(done);
                    }
                }
            }
            let before = group.len();
            for f in group.clone() {
                for c in body.faces[f].loops.iter().flatten() {
                    for u in &uses[c.edge] {
                        if u.0 == f || group.contains(&u.0) {
                            continue;
                        }
                        // Pieces of one surface go together. Otherwise it's the kind of edge that closes up.
                        let seam = ssi::coincident(&body.faces[f].surface, &body.faces[u.0].surface, size).is_some();
                        if seam || edge_kind(body, &uses, c.edge).is_some_and(|convex| closes(f, convex)) {
                            group.push(u.0);
                        }
                    }
                }
            }
            if group.len() == before {
                break;
            }
        }
    }
    None
}

fn ssi_size(body: &Body) -> f64 {
    body.rough_size()
}

/// Tries a change, deleting what doesn't survive it and trying again. `attempt` gets the body as it now stands, with the
/// face each of its faces started as. `closes` says which edges close up, and `went` checks the result against points of
/// the faces that went, by the face each started as, since a face that only partly gave way mustn't go at all.
fn surviving(
    body: &Body,
    attempt: &mut dyn FnMut(&Body, &[usize]) -> std::result::Result<Body, Stuck>,
    closes: &dyn Fn(usize, bool) -> bool,
    went: &dyn Fn(&Body, usize, &[Vec3]) -> Result<()>,
) -> std::result::Result<Body, Stopped> {
    let mut current = body.clone();
    let mut from: Vec<usize> = (0..body.faces.len()).collect();
    let mut healed = false;
    let mut removed: Vec<(usize, Vec<Vec3>)> = Vec::new();
    for _ in 0..=body.faces.len() {
        match attempt(&current, &from) {
            Ok(done) => {
                if !healed {
                    return Ok(done);
                }
                for (f, points) in &removed {
                    went(&done, *f, points).map_err(|why| Stopped { why, at: Some(removed.iter().map(|r| r.0).collect()) })?;
                }
                let tidy = simplify(done)?;
                sound(&tidy)?;
                return Ok(tidy);
            }
            Err(stuck) => {
                let closes_here = |f: usize, convex: bool| closes(from[f], convex);
                let Some((next, kept)) = heal(&current, &stuck, &closes_here) else {
                    let uses = current.edge_uses();
                    let mut at = stuck.at;
                    at.extend(&stuck.faces);
                    at.extend(stuck.edges.iter().flat_map(|&e| uses[e].iter().map(|u| u.0)));
                    let known = !at.is_empty();
                    let at = at.into_iter().map(|f| from[f]).chain(removed.iter().map(|r| r.0)).collect();
                    return Err(Stopped { why: stuck.why, at: known.then_some(at) });
                };
                let index = Index::new(&current);
                for f in 0..current.faces.len() {
                    if !kept.contains(&f) {
                        removed.push((from[f], samples_across(&current, &index, f)));
                    }
                }
                from = kept.iter().map(|&k| from[k]).collect();
                current = next;
                healed = true;
            }
        }
    }
    let place = removed.last().and_then(|r| r.1.first()).map_or(String::new(), |p| format!(", the last of them {}", near(*p)));
    Err(refuse(format!("too many faces gave way one after the other{place}")).into())
}

/// Refuses walls that have crossed: a point of a moved face that has ended up nearer another face of the part than that
/// face has moved. A real offset can't do that, since the moved copy of the other face would be in its way. It's checked
/// around each face's edges, which works when crossed walls won't mesh, and at up to 24 points of it when they will. So a
/// crossing smaller than those could get through. `of` says which of the part's faces each moved one is.
fn walls_clear(base: &Body, moved: &Body, of: &[usize], distance: &dyn Fn(usize) -> f64) -> Result<()> {
    let mut points: Vec<Vec<Vec3>> = vec![Vec::new(); moved.faces.len()];
    for (f, face) in moved.faces.iter().enumerate() {
        for c in face.loops.iter().flatten() {
            points[f].extend([0.0, 0.25, 0.5, 0.75].iter().map(|s| moved.coedge_point(*c, *s)));
        }
    }
    if let Ok(mesh) = crate::tess::tessellate(moved, &crate::tess::TessParams::draft_for_size(moved.aabb().diagonal())) {
        let mut on_face: Vec<Vec<u32>> = vec![Vec::new(); moved.faces.len()];
        for (t, tri) in mesh.triangles.iter().enumerate() {
            on_face[mesh.face_of_triangle[t] as usize].extend_from_slice(tri);
        }
        for (f, list) in on_face.iter_mut().enumerate() {
            list.sort_unstable();
            list.dedup();
            let stride = (list.len() / 24).max(1);
            points[f].extend(list.iter().step_by(stride).map(|v| mesh.positions[*v as usize]));
        }
    }
    let index = Index::new(base);
    let boxes: Vec<Aabb> = (0..base.faces.len()).map(|f| base.face_aabb(f)).collect();
    let uses = base.edge_uses();
    let beside = |f: usize, g: usize| uses.iter().any(|u| u.iter().any(|x| x.0 == f) && u.iter().any(|x| x.0 == g));
    for (f, list) in points.iter().enumerate() {
        let f = of[f];
        for &q in list {
            for (g, face) in base.faces.iter().enumerate() {
                // A wall moving in passes a face moving out quite properly, as a shell's do at an open face.
                let reach = distance(g).abs();
                // Nor does one moving pass a neighbour that stays put, which only reaches further, as the ball around a hole
                // does when the hole gets smaller.
                if distance(f) == 0.0 && beside(f, g) {
                    continue;
                }
                if g == f || reach == 0.0 || distance(g) * distance(f) < 0.0 || !boxes[g].inflated(reach).contains(q) {
                    continue;
                }
                let short = reach - face.surface.sdf(q).abs();
                // The edge between a fitted fillet and the face it runs into is only on both to within that much.
                if short <= 1e-6 || (short <= FITTED_EDGE && beside(f, g) && matches!((&base.faces[f].surface, &face.surface), (Surface::Free { .. }, _) | (_, Surface::Free { .. }))) {
                    continue;
                }
                let foot = face.surface.project(q);
                if index.locate_on_face(g, foot, 1e-6) == FaceLoc::Inside {
                    return Err(refuse(format!(
                        "walls cross near ({:.3}, {:.3}, {:.3}): at this distance the part would split in two or two parts of it would join, which this can't do yet",
                        q.x, q.y, q.z
                    )));
                }
            }
        }
    }
    Ok(())
}

/// That no edge of a result runs through one of its faces, as two corners' do that have only just moved past each other. That's
/// too small a crossing for the points `walls_clear` looks at.
fn crosses_nowhere(result: &Body) -> Result<()> {
    let index = Index::new(result);
    for (e, (edge, used)) in result.edges.iter().zip(result.edge_uses()).enumerate() {
        let around = index.edge_boxes[e];
        for (f, face) in result.faces.iter().enumerate() {
            if used.iter().any(|u| u.0 == f) || !index.face_box(f).overlaps(&around) {
                continue;
            }
            let Contact::Roots(at) = curve_surface_contact(&edge.curve, edge.t0, edge.t1, &face.surface, TOL) else { continue };
            for t in at {
                let p = edge.curve.eval(t);
                // Right at the edge's end, or only touching, they can meet as they should.
                let ends = [edge.t0, edge.t1].iter().any(|end| edge.curve.eval(*end).dist(p) < 1e-4);
                let steep = edge.curve.derivative(t).normalized().dot(face.outward_normal(p)).abs() > 1e-3;
                if !ends && steep && index.locate_on_face(f, p, 1e-4) == FaceLoc::Inside {
                    return Err(refuse(format!("walls cross {}: at this distance two parts of it would just join, which this can't do yet", near(p))));
                }
            }
        }
    }
    Ok(())
}

/// Points across a face, and not just around it: every point of a face's edge is on a neighbour too, which says nothing
/// about the face itself.
pub(crate) fn samples_across(body: &Body, index: &Index, f: usize) -> Vec<Vec3> {
    let face = &body.faces[f];
    let (lo, hi) = body.face_chart_bounds(f);
    let mut out = boundary_samples(body, f);
    const N: usize = 12;
    for i in 1..N {
        for j in 1..N {
            let uv = v2(lo.x + (hi.x - lo.x) * i as f64 / N as f64, lo.y + (hi.y - lo.y) * j as f64 / N as f64);
            let p = face.surface.from_chart(&face.chart, uv);
            if index.locate_on_face(f, p, 1e-6) == FaceLoc::Inside {
                out.push(p);
            }
        }
    }
    out
}

/// Points of a face a little way in from its edges, by a part of `reach`. A face mostly used up can have no more left than a
/// strip along one of them, which points across the whole of it miss, as they do the spike a neck's wall leaves in a lobe.
fn just_inside(body: &Body, f: usize, reach: f64) -> Vec<Vec3> {
    let face = &body.faces[f];
    let mut out = Vec::new();
    for c in face.loops.iter().flatten() {
        for k in 0..8 {
            let s = (k as f64 + 0.5) / 8.0;
            let p = body.coedge_point(*c, s);
            // A loop runs with its face on the left, seen from outside.
            let along = body.coedge_point(*c, s + 1e-3) - body.coedge_point(*c, s - 1e-3);
            let way = face.outward_normal(p).cross(along);
            if way.norm() > 0.0 {
                out.extend([0.03, 0.1].iter().map(|k| face.surface.project(p + way.normalized() * (k * reach))));
            }
        }
    }
    out
}

/// The distance from a point to the surface of a body, faces and edges both.
fn distance_to_surface(body: &Body, index: &Index, p: Vec3) -> f64 {
    let mut best = f64::INFINITY;
    for f in 0..body.faces.len() {
        let s = &body.faces[f].surface;
        let d = s.sdf(p).abs();
        if d < best && index.locate_on_face(f, s.project(p), 1e-6) != FaceLoc::Outside {
            best = d;
        }
    }
    for e in &body.edges {
        best = best.min(e.curve.closest(p, e.t0, e.t1).1);
    }
    best
}

/// That a face which went was really redundant, as its neighbours had moved past it: every point of it has to be as far
/// from the result as it moved, on the right side. If some of it should still be there, as when a tapered chamfer has only
/// used up its narrow end, then this isn't the right shape, and it says so.
fn redundant(result: &Body, d: f64, points: &[Vec3]) -> Result<()> {
    let index = Index::new(result);
    for &p in points {
        let inside = index.locate_in_body(p) == BodyLoc::Inside;
        if inside != (d > 0.0) || distance_to_surface(result, &index, p) < d.abs() - 1e-6 {
            return Err(refuse(format!(
                "a face only partly gives way near ({:.3}, {:.3}, {:.3}): what's left of it would need the part's faces rearranged, which this can't do yet",
                p.x, p.y, p.z
            )));
        }
    }
    Ok(())
}

/// A surface moved `d` along its own normal: the one it defines, not the face's outward one. `reach` is where the
/// surface has to go on existing, which only a swept spline needs to know.
pub(crate) fn moved_surface(s: &Surface, d: f64, reach: &[Vec3]) -> Result<Surface> {
    let positive = |r: f64| -> Result<f64> {
        if r > MIN_FEATURE {
            Ok(r)
        } else {
            Err(refuse(format!("offsetting by {d} shrinks a curved face away to nothing")))
        }
    };
    Ok(match *s {
        // A swept spline's offset is no spline, so it becomes the free-form surface it already is, moved.
        Surface::Extruded { .. } | Surface::Revolved { .. } => {
            let (frame, patch) = swept_as_patch(s, reach)?;
            Surface::Free { frame, patch: Arc::new(patch.moved_by(d)?) }
        }
        Surface::Free { frame, ref patch } => Surface::Free { frame, patch: Arc::new(patch.moved_by(d)?) },
        Surface::Plane(f) => Surface::Plane(Frame { origin: f.origin + f.z * d, ..f }),
        Surface::Cylinder { frame, radius } => Surface::Cylinder { frame, radius: positive(radius + d)? },
        // Moving along a cone's slanted normal shifts it sideways by more than d.
        Surface::Cone { frame, radius, half_angle } => Surface::Cone { frame, radius: radius + d / half_angle.cos(), half_angle },
        Surface::Sphere { frame, radius } => Surface::Sphere { frame, radius: positive(radius + d)? },
        Surface::Torus { frame, major, minor } => Surface::Torus { frame, major, minor: positive(minor + d)? },
    })
}

/// A free-form or swept face's surface, moved, over no more of it than the face covers.
fn moved_where_it_is(body: &Body, f: usize, d: f64) -> Result<Surface> {
    let reach = boundary_samples(body, f);
    let (frame, patch) = match &body.faces[f].surface {
        Surface::Free { frame, patch } => (*frame, patch.clone()),
        s => {
            let (frame, patch) = swept_as_patch(s, &reach)?;
            (frame, Arc::new(patch))
        }
    };
    let ((u0, u1), (v0, v1)) = patch.domain();
    let (mut lo, mut hi) = (v2(u1, v1), v2(u0, v0));
    for p in &reach {
        let at = patch.foot(frame.to_local(*p));
        lo = v2(lo.x.min(at.u), lo.y.min(at.v));
        hi = v2(hi.x.max(at.u), hi.y.max(at.v));
    }
    // With as much more as there can be, since what's left of a wall can end up off a part of it that's been cut away.
    let mut why = refuse("a face covers none of its surface".to_string());
    for room in [0.3, 0.1, 0.03, 1e-3] {
        let room = v2(room * (hi.x - lo.x), room * (hi.y - lo.y));
        match patch.restricted(((lo.x - room.x).max(u0), (hi.x + room.x).min(u1)), ((lo.y - room.y).max(v0), (hi.y + room.y).min(v1))).and_then(|part| part.moved_by(d)) {
            Ok(part) => return Ok(Surface::Free { frame, patch: Arc::new(part) }),
            Err(e) => why = e,
        }
    }
    Err(why)
}

/// An extruded or revolved spline as the rational patch it exactly is, over as much of it as `reach` calls for, with
/// the normal it had.
fn swept_as_patch(s: &Surface, reach: &[Vec3]) -> Result<(Frame, Patch)> {
    match s {
        Surface::Extruded { frame, curve } => {
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for p in reach {
                let z = frame.to_local(*p).z;
                lo = lo.min(z);
                hi = hi.max(z);
            }
            let room = (hi - lo).max(1.0);
            let (z0, z1) = (lo - room, hi + room);
            let c = &curve.spline;
            let (mut points, mut weights) = (Vec::with_capacity(c.points().len() * 2), Vec::with_capacity(c.points().len() * 2));
            for (q, w) in c.points().iter().zip(c.weights()) {
                points.push(v3(q.x, q.y, z0));
                points.push(v3(q.x, q.y, z1));
                weights.push(*w);
                weights.push(*w);
            }
            let patch = Patch::new((c.degree(), 1), (c.knots().to_vec(), vec![z0, z0, z1, z1]), (c.points().len(), 2), points, weights)?;
            Ok((*frame, patch))
        }
        Surface::Revolved { frame, curve } => {
            // The angles it covers, measured from the middle of them, as a face is at most half a turn and a measure from
            // one of its ends could land on either side of the half turn away.
            let locals: Vec<Vec3> = reach.iter().map(|p| frame.to_local(*p)).filter(|l| l.x.hypotenuse(l.y) > 1e-9).collect();
            let sum = locals.iter().fold((0.0f64, 0.0f64), |m, l| {
                let r = l.x.hypotenuse(l.y);
                (m.0 + l.y / r, m.1 + l.x / r)
            });
            let middle = sum.0.atan2(sum.1);
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for l in &locals {
                let mut r = l.y.atan2(l.x) - middle;
                while r > PI {
                    r -= TAU;
                }
                while r <= -PI {
                    r += TAU;
                }
                lo = lo.min(r + middle);
                hi = hi.max(r + middle);
            }
            if !(hi > lo) {
                return Err(Error::Unsupported("a revolved face with no width can't be offset".into()));
            }
            let room = 0.05;
            let (a0, a1) = (lo - room, (hi + room).min(lo - room + TAU));
            let spans = ((a1 - a0) / (PI / 2.0) - 1e-9).ceil().max(1.0) as usize;
            let step = (a1 - a0) / spans as f64;
            let half = (step / 2.0).cos();
            let mut around: Vec<(f64, f64, f64)> = Vec::with_capacity(2 * spans + 1);
            for k in 0..spans {
                let a = a0 + step * k as f64;
                around.push((a.cos(), a.sin(), 1.0));
                around.push(((a + step / 2.0).cos() / half, (a + step / 2.0).sin() / half, half));
            }
            around.push((a1.cos(), a1.sin(), 1.0));
            let mut knots_u = vec![a0; 3];
            for k in 1..spans {
                knots_u.extend(vec![a0 + step * k as f64; 2]);
            }
            knots_u.extend(vec![a1; 3]);
            let c = &curve.spline;
            let (mut points, mut weights) = (Vec::with_capacity(around.len() * c.points().len()), Vec::with_capacity(around.len() * c.points().len()));
            for (x, y, w) in &around {
                for (q, cw) in c.points().iter().zip(c.weights()) {
                    points.push(v3(q.x * x, q.x * y, q.y));
                    weights.push(cw * w);
                }
            }
            let patch = Patch::new((2, c.degree()), (knots_u, c.knots().to_vec()), (around.len(), c.points().len()), points, weights)?;
            Ok((*frame, patch))
        }
        _ => Err(Error::Internal("only a swept surface is converted".into())),
    }
}

/// Points on a face's boundary.
pub(crate) fn boundary_samples(body: &Body, f: usize) -> Vec<Vec3> {
    let mut out = Vec::new();
    for c in body.faces[f].loops.iter().flatten() {
        for i in 0..=8 {
            out.push(body.coedge_point(*c, i as f64 / 8.0));
        }
    }
    out
}

/// The new position of a vertex: nearest to where it was, on all the surfaces given. Each pass
/// takes the smallest step that meets all of them to first order, skipping any whose normal adds nothing,
/// as a tangent neighbour's doesn't.
pub(crate) fn point_on_surfaces(surfaces: &[Surface], start: Vec3) -> Option<Vec3> {
    let mut p = start;
    for _ in 0..40 {
        // Gram-Schmidt on the normals, carrying the right-hand sides along.
        let mut basis: Vec<(Vec3, f64)> = Vec::with_capacity(3);
        let mut largest = 0.0f64;
        for s in surfaces {
            let f = s.sdf(p);
            largest = largest.max(f.abs());
            let (mut n, mut rhs) = (s.normal(p), -f);
            for (b, r) in &basis {
                let c = n.dot(*b);
                n = n - *b * c;
                rhs -= c * r;
            }
            let len = n.norm();
            if len > 1e-5 {
                basis.push((n * (1.0 / len), rhs / len));
            }
        }
        if largest < 1e-12 {
            return Some(p);
        }
        let step = basis.iter().fold(Vec3::ZERO, |sum, (b, r)| sum + *b * *r);
        p = p + step;
    }
    let worst = surfaces.iter().fold(0.0f64, |m, s| m.max(s.sdf(p).abs()));
    (worst < TOL * 0.1).then_some(p)
}

/// Where a curve meets the surfaces given, starting near `start`. A tangent edge fixes a vertex to its curve, leaving
/// only where along it, which the other surfaces settle. A spline carries on past its ends along its tangent there, as a
/// free-form surface does, for when a neighbour has moved away from where the curve stops.
pub(crate) fn point_along(c: &Curve, start: Vec3, others: &[Surface]) -> Vec3 {
    let domain = if let Curve::Spline(s) = c { Some(s.domain()) } else { None };
    let eval = |t: f64| -> (Vec3, Vec3) {
        if let Some((d0, d1)) = domain {
            let inside = t.clamp(d0, d1);
            let d = c.derivative(inside);
            return (c.eval(inside) + d * (t - inside), d);
        }
        (c.eval(t), c.derivative(t))
    };
    let (mut t, _) = match domain {
        Some((d0, d1)) => c.closest(start, d0, d1),
        None => c.closest(start, -1e9f64.min(0.0), 1e9),
    };
    if matches!(c, Curve::Circle { .. }) {
        t = c.closest(start, 0.0, TAU).0;
    }
    let (mut p, _) = eval(t);
    for _ in 0..40 {
        let (_, d) = eval(t);
        let Some(s) = others.iter().find(|s| s.normal(p).dot(d).abs() > 1e-6 * d.norm()) else {
            break;
        };
        let f = s.sdf(p);
        if f.abs() < 1e-13 {
            break;
        }
        t -= f / s.normal(p).dot(d);
        p = eval(t).0;
    }
    p
}

/// A spline from `a` to `b` along another one, carrying on straight past its ends if they're further. Those straight pieces
/// are joined at a knot and not smoothed in, since that's the shape of the surface there, which carries on along its tangent.
pub(crate) fn spliced(c: &Curve, a: Vec3, b: Vec3) -> Option<(Curve, f64, f64)> {
    let Curve::Spline(old) = c else { return None };
    if old.degree() != 3 || !old.is_polynomial() {
        return None;
    }
    let (d0, d1) = old.domain();
    let reach = |p: Vec3| {
        let (t, off) = c.closest(p, d0, d1);
        (off <= 2.0 * TOL).then_some(t)
    };
    let (mut at_a, mut at_b) = (reach(a), reach(b));
    // An end this close is the same end, and it's the fit that's a little out, as it can be at a pole.
    let mut own = old.points().to_vec();
    if at_a.is_none() && a.dist(own[0]) <= 1e-5 {
        own[0] = a;
        at_a = Some(d0);
    }
    let last_own = own.len() - 1;
    if at_b.is_none() && b.dist(own[last_own]) <= 1e-5 {
        own[last_own] = b;
        at_b = Some(d1);
    }
    let mut points: Vec<Vec3> = Vec::new();
    let mut knots: Vec<f64> = Vec::new();
    if at_a.is_none() {
        let first = own[0];
        let length = a.dist(first);
        if !(length > MIN_FEATURE) {
            return None;
        }
        points.extend([a, a + (first - a) / 3.0, a + (first - a) * (2.0 / 3.0)]);
        knots.extend(vec![d0 - length; 4]);
        knots.extend(vec![d0; 3]);
        knots.extend_from_slice(&old.knots()[4..]);
    } else {
        knots.extend_from_slice(old.knots());
    }
    points.extend_from_slice(&own);
    if at_b.is_none() {
        let last = own[last_own];
        let length = b.dist(last);
        if !(length > MIN_FEATURE) {
            return None;
        }
        points.extend([last + (b - last) / 3.0, last + (b - last) * (2.0 / 3.0), b]);
        knots.truncate(knots.len() - 1);
        knots.extend(vec![d1 + length; 4]);
    }
    let weights = vec![1.0; points.len()];
    let joined = Spline::new(3, knots, points, weights).ok()?;
    let (e0, e1) = joined.domain();
    let (t0, t1) = (at_a.unwrap_or(e0), at_b.unwrap_or(e1));
    (t1 > t0).then(|| (Curve::Spline(Arc::new(joined)), t0, t1))
}

/// The parameter range taking a curve from `a` to `b` by the way nearest `middle`, with the curve
/// turned round if need be so that the parameter increases along it.
pub(crate) fn fitted(curve: &Curve, a: Vec3, b: Vec3, middle: Vec3) -> Option<(Curve, f64, f64)> {
    let tol = TOL * 10.0;
    match curve {
        Curve::Line { origin, dir } => {
            let (t0, t1) = ((a - *origin).dot(*dir), (b - *origin).dot(*dir));
            let (c, s0, s1) = if t1 > t0 { (curve.clone(), t0, t1) } else { (Curve::Line { origin: *origin, dir: -*dir }, -t0, -t1) };
            (c.eval(s0).dist(a) < tol && c.eval(s1).dist(b) < tol).then_some((c, s0, s1))
        }
        Curve::Circle { .. } | Curve::Ellipse { .. } => {
            let frame = match curve {
                Curve::Circle { frame, .. } | Curve::Ellipse { frame, .. } => *frame,
                _ => unreachable!(),
            };
            let flipped_frame = Frame { z: -frame.z, y: -frame.y, ..frame };
            let with = |f: Frame| match *curve {
                Curve::Circle { radius, .. } => Curve::Circle { frame: f, radius },
                Curve::Ellipse { major, minor, .. } => Curve::Ellipse { frame: f, major, minor },
                _ => unreachable!(),
            };
            let mut best: Option<(f64, (Curve, f64, f64))> = None;
            for f in [frame, flipped_frame] {
                let c = with(f);
                let (t0, _) = c.closest(a, 0.0, TAU);
                let (t1, _) = c.closest(b, 0.0, TAU);
                let mut end = t1;
                while end <= t0 {
                    end += TAU;
                }
                if c.eval(t0).dist(a) > tol || c.eval(end).dist(b) > tol {
                    continue;
                }
                let off = c.eval((t0 + end) / 2.0).dist(middle);
                if best.as_ref().is_none_or(|x| off < x.0) {
                    best = Some((off, (c, t0, end)));
                }
            }
            best.map(|b| b.1)
        }
        // A curve with ends of its own has to reach its corners well inside what the validator allows.
        Curve::Spline(c) => {
            let (d0, d1) = c.domain();
            let ((t0, off0), (t1, off1)) = (curve.closest(a, d0, d1), curve.closest(b, d0, d1));
            (off0 < 2.0 * TOL && off1 < 2.0 * TOL && t1 > t0).then(|| (curve.clone(), t0, t1))
        }
        Curve::Sampled(c) => {
            let last = (c.points.len() - 1) as f64;
            let ((t0, off0), (t1, off1)) = (curve.closest(a, 0.0, last), curve.closest(b, 0.0, last));
            (off0 < 2.0 * TOL && off1 < 2.0 * TOL && t1 > t0).then(|| (curve.clone(), t0, t1))
        }
    }
}

/// The plane a seam lies in. Seams run along a surface's axis or around it, so a change that keeps the
/// axis keeps this plane too, and it stays true of the new surface.
fn seam_plane(edge: &Edge, on: &Surface) -> Surface {
    let middle = edge.eval_mid();
    let n = match &edge.curve {
        Curve::Circle { frame, .. } | Curve::Ellipse { frame, .. } => frame.z,
        _ => (edge.curve.eval(edge.t1) - edge.curve.eval(edge.t0)).cross(on.normal(on.project(middle))).normalized(),
    };
    Surface::Plane(Frame::from_z(middle, n))
}

/// The new curve for an edge between surfaces `s` and `t`, from `a` to `b`.
fn rebuilt_curve(edge: &Edge, s: &Surface, t: &Surface, same_surface: bool, a: Vec3, b: Vec3) -> Result<(Curve, f64, f64)> {
    let n = 24;
    // The points between go along with the ends. A corner can slide further along its edge than the first of them is from
    // it, and one left behind there would double the curve back on itself.
    let (from, to) = (a - edge.curve.eval(edge.t0), b - edge.curve.eval(edge.t1));
    let samples: Vec<Vec3> = (1..n)
        .map(|i| {
            let f = i as f64 / n as f64;
            edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * f) + from.lerp(to, f)
        })
        .collect();
    let cutter = same_surface.then(|| seam_plane(edge, s));
    let other = cutter.as_ref().unwrap_or(t);
    let straight = matches!(edge.curve, Curve::Line { .. });
    let found = curve_between(s, other, a, b, edge.eval_mid(), straight, &samples);
    let doubles_back = |c: &Curve| matches!(c, Curve::Sampled(c) if c.points.windows(3).any(|w| (w[1] - w[0]).dot(w[2] - w[1]) < 0.0));
    if !found.as_ref().is_ok_and(|f| doubles_back(&f.0)) {
        return found;
    }
    // An arc that shrinks a lot keeps its old bulge that way, and starts off backwards from its ends. Shrunk and turned as
    // its ends are, it doesn't.
    let (p, q) = (edge.curve.eval(edge.t0), edge.curve.eval(edge.t1));
    let (old, new) = (q - p, b - a);
    let axis = old.cross(new);
    let turned = |v: Vec3| {
        let v = v * (new.norm() / old.norm());
        if axis.norm() < 1e-12 * old.norm() * new.norm() { v } else { Frame::rotation(Vec3::ZERO, axis, axis.norm().atan2(old.dot(new))).dir_to_world(v) }
    };
    let samples: Vec<Vec3> = (1..n).map(|i| a + turned(edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * i as f64 / n as f64) - p)).collect();
    curve_between(s, other, a, b, a + turned(edge.eval_mid() - p), straight, &samples)
}

/// A curve where two surfaces meet, from `a` to `b`, by the way nearest `middle`. It's exact if the two have a closed form
/// there, and otherwise it follows `samples`, moved onto both surfaces.
pub(crate) fn curve_between(s: &Surface, other: &Surface, a: Vec3, b: Vec3, middle: Vec3, try_straight: bool, samples: &[Vec3]) -> Result<(Curve, f64, f64)> {
    let on_both = |p: Vec3, tol: f64| s.sdf(p).abs() < tol && other.sdf(p).abs() < tol;
    // A straight edge often stays straight: rulings, and edges between planes. Checking is cheaper
    // than intersecting, and works where the surfaces are tangent, which intersection doesn't.
    if try_straight && a.dist(b) > MIN_FEATURE {
        let straight = Curve::line_through(a, b);
        if [0.25, 0.5, 0.75].iter().all(|f| on_both(a + (b - a) * *f, TOL)) {
            return fitted(&straight, a, b, middle).ok_or_else(|| Error::Internal("a straight edge didn't fit its ends".into()));
        }
    }
    let mut region = Aabb::EMPTY;
    region.add(a);
    region.add(b);
    region.add(middle);
    let region = region.inflated(a.dist(b).max(a.dist(middle)) + 1.0);
    if let Ssi::Curves { curves, .. } = ssi::intersect(s, other, &region) {
        let mut best: Option<(f64, (Curve, f64, f64))> = None;
        for c in &curves {
            if let Some(found) = fitted(&c.curve, a, b, middle) {
                let off = found.0.eval((found.1 + found.2) / 2.0).dist(middle);
                if best.as_ref().is_none_or(|x| off < x.0) {
                    best = Some((off, found));
                }
            }
        }
        if let Some((_, found)) = best {
            return Ok(found);
        }
    }
    // No closed form: follow the samples, moving them onto both new surfaces.
    let mut points = Vec::with_capacity(samples.len() + 2);
    points.push(a);
    for p in samples {
        points.push(refine_on_two(s, other, *p).ok_or_else(|| refuse(format!("an edge can't be followed onto the new surfaces {}: they may have stopped meeting there", near(*p))))?);
    }
    points.push(b);
    let curve = ssi::sampled_from_points(points, s, other)?;
    let last = match &curve {
        Curve::Sampled(c) => (c.points.len() - 1) as f64,
        _ => unreachable!(),
    };
    Ok((curve, 0.0, last))
}

/// A tangent edge's new curve, from what happens to its points.
fn mapped_tangent_edge(edge: &Edge, map: &mut dyn FnMut(Vec3) -> Vec3) -> Option<Curve> {
    match &edge.curve {
        Curve::Line { origin, dir } => {
            let a = map(*origin + *dir * edge.t0);
            let b = map(*origin + *dir * edge.t1);
            (a.dist(b) > MIN_FEATURE).then(|| Curve::line_through(a, b))
        }
        Curve::Circle { frame, radius } => {
            // The map keeps a rim round its axis, so one point tells where the rim went.
            let p = map(frame.origin + frame.x * *radius);
            let local = p - frame.origin;
            let r = local.dot(frame.x);
            (r > MIN_FEATURE).then(|| Curve::Circle { frame: Frame { origin: frame.origin + frame.z * local.dot(frame.z), ..*frame }, radius: r })
        }
        _ => {
            // Anything else goes through points that follow the old curve, as many as it takes to be within `FIT`.
            let whole = through_mapped(edge, map).or_else(|| through_closer(edge, map));
            whole.map(|s| Curve::Spline(Arc::new(s)))
        }
    }
}

/// A spline within `FIT` of where an edge's points go.
fn through_mapped(edge: &Edge, map: &mut dyn FnMut(Vec3) -> Vec3) -> Option<Spline> {
    let (t0, t1) = (edge.t0, edge.t1);
    let mut at = |t: f64| map(edge.curve.eval(t));
    let mut n = 16usize;
    loop {
        let points: Vec<Vec3> = (0..=n).map(|i| at(t0 + (t1 - t0) * i as f64 / n as f64)).collect();
        let spline = Spline::through(&points).ok()?;
        let (d0, d1) = spline.domain();
        let worst = (0..n)
            .map(|i| {
                let want = at(t0 + (t1 - t0) * (i as f64 + 0.5) / n as f64);
                spline.closest(want, d0, d1).1
            })
            .fold(0.0f64, f64::max);
        if worst <= crate::rolling::FIT || n >= 1024 {
            return (worst <= crate::rolling::FIT).then_some(spline);
        }
        n *= 2;
    }
}

/// The same with points close together only where that takes them, as where the edge crosses a line that its face changes how
/// it bends at, or was joined from pieces when it was moved before. Points as close as that all along would be thousands.
fn through_closer(edge: &Edge, map: &mut dyn FnMut(Vec3) -> Vec3) -> Option<Spline> {
    const MOST_ROUNDS: usize = 10;
    let (t0, t1) = (edge.t0, edge.t1);
    let mut at = |t: f64| map(edge.curve.eval(t));
    let mut times: Vec<f64> = (0..=128).map(|i| t0 + (t1 - t0) * i as f64 / 128.0).collect();
    let mut points: Vec<Vec3> = times.iter().map(|t| at(*t)).collect();
    for _ in 0..MOST_ROUNDS {
        let spline = Spline::through(&points).ok()?;
        let (d0, d1) = spline.domain();
        let middles: Vec<(f64, Vec3)> = times.windows(2).map(|w| (w[0] + w[1]) / 2.0).map(|t| (t, at(t))).collect();
        let off: Vec<bool> = middles.iter().map(|(_, p)| spline.closest(*p, d0, d1).1 > crate::rolling::FIT).collect();
        if !off.contains(&true) {
            return Some(spline);
        }
        // With the stretches beside them, so that the lengths of neighbours don't differ by much.
        let (mut finer, mut there) = (vec![times[0]], vec![points[0]]);
        for (i, &(t, p)) in middles.iter().enumerate() {
            if off[i.saturating_sub(2)..(i + 3).min(off.len())].contains(&true) {
                finer.push(t);
                there.push(p);
            }
            finer.push(times[i + 1]);
            there.push(points[i + 1]);
        }
        (times, points) = (finer, there);
    }
    None
}

/// A traced curve as a spline, within `FIT`.
pub(crate) fn sampled_as_spline(curve: &Curve, t0: f64, t1: f64) -> Option<(Curve, f64, f64)> {
    if !matches!(curve, Curve::Sampled(_)) {
        return None;
    }
    let mut n = 16usize;
    while n <= 512 {
        let points: Vec<Vec3> = (0..=n).map(|i| curve.eval(t0 + (t1 - t0) * i as f64 / n as f64)).collect();
        let fitted = Spline::through(&points).ok()?;
        let (d0, d1) = fitted.domain();
        let new_curve = Curve::Spline(Arc::new(fitted));
        let worst = (0..n).map(|i| new_curve.closest(curve.eval(t0 + (t1 - t0) * (i as f64 + 0.5) / n as f64), d0, d1).1).fold(0.0f64, f64::max);
        if worst <= crate::rolling::FIT {
            return Some((new_curve, d0, d1));
        }
        n *= 2;
    }
    None
}

/// The sine of the angle two faces that are to meet smoothly may still meet at, where one of them is fitted, as a fillet is:
/// its sides are on its walls to within its fit, and level with them to about this. Moved by a distance, a point of such an
/// edge comes as near to both moved faces as it was to both before, but for the distance times half this squared.
const FITTED_TANGENT: f64 = 1e-5;

/// How far the edge between a fitted face and its neighbour may be from either, once both have moved.
const FITTED_EDGE: f64 = 1e-5;

/// How a change treats a tangent edge: its faces stay tangent to each other, so their intersection is
/// ill-conditioned, and the new edge has to come from where the old one's points go.
type TangentMap<'a> = &'a dyn Fn(usize, Vec3) -> Result<Vec3>;

/// The body with each face on a new surface and the same topology. `moves` says how far each face has moved along its
/// outward normal, for a change that's nothing but that. `given` is what's known already about where a cut closed.
fn with_surfaces(body: &Body, surfaces: &[Surface], tangent_map: TangentMap<'_>, moves: Option<&dyn Fn(usize) -> f64>, given: &Given) -> std::result::Result<Body, Stuck> {
    let uses = body.edge_uses();
    // What each edge is between.
    let mut tangent = vec![false; body.edges.len()];
    let mut same = vec![false; body.edges.len()];
    let mut rails: Vec<Option<Rail>> = (0..body.edges.len()).map(|_| None).collect();
    let rail_along = |e: usize, distance: f64| {
        let (f, g) = (uses[e][0].0, uses[e][1].0);
        let old = [f, g].map(|h| (&body.faces[h].surface, body.faces[h].flipped));
        Rail::new(&body.edges[e], old, [&surfaces[f], &surfaces[g]], distance)
    };
    let size = body.rough_size();
    for (e, edge) in body.edges.iter().enumerate() {
        if uses[e].len() != 2 {
            return Err(Stuck::at_edge(body, &uses, e, Error::Unsupported("an edge used by other than two faces can't be moved".into())));
        }
        if given.ridges.contains(&e) || matches!(given.along.get(&e), Some(Along::On(_))) {
            continue;
        }
        let (f, g) = (uses[e][0].0, uses[e][1].0);
        same[e] = ssi::coincident(&body.faces[f].surface, &body.faces[g].surface, size).is_some();
        if !same[e] {
            let p = edge.eval_mid();
            let (a, b) = (body.faces[f].surface.normal(p), body.faces[g].surface.normal(p));
            tangent[e] = a.cross(b).norm() < TANGENT;
            // Faces can also come near tangent along part of an edge only, and that takes more care.
            let bent = |s: &Surface| matches!(s, Surface::Free { .. });
            if let Some(moves) = moves.filter(|_| bent(&surfaces[f]) || bent(&surfaces[g])) {
                let (near, all) = near_tangent(edge, &body.faces[f].surface, &body.faces[g].surface, FITTED_TANGENT);
                if near && (moves(f) - moves(g)).abs() > TOL {
                    let how = if all { "meet smoothly" } else { "come near tangent along an edge" };
                    return Err(Stuck::at_edge(body, &uses, e, refuse(format!("two faces that {how} can't move by different distances"))));
                }
                if near {
                    tangent[e] = all;
                    rails[e] = (!all).then(|| rail_along(e, moves(f)));
                }
            }
        } else if matches!(surfaces[f], Surface::Free { .. }) && !matches!(body.faces[f].surface, Surface::Plane(_)) {
            // A seam on a moved free-form surface goes where its points go, which is much cheaper to use from then on
            // than a curve found by solving onto that surface at every point.
            tangent[e] = true;
        }
    }
    let curve_for_tangent = |e: usize| -> Result<Curve> {
        let edge = &body.edges[e];
        let mut failed = None;
        let mut map = |p: Vec3| match tangent_map(e, p) {
            Ok(q) => q,
            Err(why) => {
                failed.get_or_insert(why);
                p
            }
        };
        let c = mapped_tangent_edge(edge, &mut map);
        if let Some(why) = failed {
            return Err(why);
        }
        c.ok_or_else(|| Error::Unsupported("a smooth edge of this kind can't be moved to within the tolerance here".into()))
    };
    let mut tangent_curves: Vec<Option<Curve>> = vec![None; body.edges.len()];
    for e in 0..body.edges.len() {
        if tangent[e] {
            tangent_curves[e] = Some(curve_for_tangent(e).map_err(|why| Stuck::at_edge(body, &uses, e, why))?);
        }
    }
    // Vertices.
    let no_corner = |v: usize, edges: &[usize]| Stuck { edges: edges.to_vec(), ..Stuck::from(refuse(format!("the new surfaces no longer meet at the corner {}", near(body.vertices[v])))) };
    let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for (e, edge) in body.edges.iter().enumerate() {
        at_vertex[edge.v0].push(e);
        at_vertex[edge.v1].push(e);
    }
    // The other faces at a smooth edge's end, moved, that say where along it the end is. One that's level with the edge's own,
    // as a fillet is that a seam runs into, doesn't: how far along it's met comes from nothing but the fit's last digits.
    let crossing = |e: usize, faces: &[usize], p: Vec3| -> Vec<Surface> {
        let (f, g) = (uses[e][0].0, uses[e][1].0);
        let n = body.faces[f].surface.normal(p);
        faces.iter().filter(|&&h| h != f && h != g && body.faces[h].surface.normal(p).cross(n).norm() > FITTED_TANGENT).map(|&h| surfaces[h].clone()).collect()
    };
    let mut vertices = body.vertices.clone();
    for (v, edges) in at_vertex.iter().enumerate() {
        if edges.is_empty() {
            continue;
        }
        if let Some(p) = given.points.get(&v) {
            vertices[v] = *p;
            continue;
        }
        let mut faces: Vec<usize> = edges.iter().flat_map(|&e| uses[e].iter().map(|u| u.0)).collect();
        faces.sort_unstable();
        faces.dedup();
        // The other end of an edge whose curve is known is where that meets the rest.
        let known = edges.iter().find_map(|e| match given.along.get(e) {
            Some(Along::On(c)) => Some((*e, c)),
            _ => None,
        });
        if let Some((e, c)) = known {
            let others: Vec<Surface> = faces.iter().filter(|&&f| f != uses[e][0].0 && f != uses[e][1].0).map(|&f| surfaces[f].clone()).collect();
            let p = point_along(c, tangent_map(e, body.vertices[v])?, &others);
            if faces.iter().any(|&f| surfaces[f].sdf(p).abs() > 10.0 * TOL) {
                return Err(no_corner(v, edges));
            }
            vertices[v] = p;
            continue;
        }
        let mut list: Vec<Surface> = faces.iter().map(|&f| surfaces[f].clone()).collect();
        // A vertex on a seam has to stay in the seam's plane, or the seam couldn't reach it.
        for &e in edges {
            if same[e] {
                list.push(seam_plane(&body.edges[e], &body.faces[uses[e][0].0].surface));
            }
        }
        // A tangent edge fixes the vertex to a curve, leaving only where along it, which the other
        // surfaces settle. Tangent surfaces alone would pin it only to about the square root of the tolerance.
        let along = edges.iter().find_map(|&e| tangent_curves[e].as_ref().map(|c| (e, c)));
        let start = body.vertices[v];
        // Faces that come tangent at a corner itself, though not all along, leave it to be found along the edge too.
        let by_rail = edges.iter().find_map(|&e| {
            let (rail, edge) = (rails[e].as_ref()?, &body.edges[e]);
            let t = if edge.v0 == v { edge.t0 } else { edge.t1 };
            let others: Vec<Surface> = faces.iter().filter(|&&f| f != uses[e][0].0 && f != uses[e][1].0).map(|&f| surfaces[f].clone()).collect();
            if along.is_some() || others.is_empty() || !rail.tangent_at(t) {
                return None;
            }
            rail.corner(t, &others)
        });
        if let Some(p) = by_rail {
            vertices[v] = p;
            continue;
        }
        vertices[v] = match along {
            Some((e, c)) => {
                let others = crossing(e, &faces, start);
                let p = point_along(c, tangent_map(e, start)?, &others);
                // A fitted curve's end tangent is only so good, which shows over a long stretch past its end. The surfaces
                // settle it from there.
                if matches!(c, Curve::Spline(_)) {
                    point_on_surfaces(&list, p).filter(|q| q.dist(p) < 1e-3).unwrap_or(p)
                } else {
                    p
                }
            }
            None => match point_on_surfaces(&list, start) {
                Some(p) => p,
                None => return Err(no_corner(v, edges)),
            },
        };
        let off = |p: Vec3| list.iter().any(|s| s.sdf(p).abs() > 10.0 * TOL);
        // Straight on from a smooth edge's end is only right close by. Where the corner has gone further than that, as past
        // where a curved seam was cut off, the faces themselves have more of the edge to follow.
        if let Some(moves) = moves.filter(|_| off(vertices[v])) {
            let further = edges.iter().filter(|&&e| tangent_curves[e].is_some() && !same[e]).find_map(|&e| {
                let f = uses[e][0].0;
                let rail = rail_along(e, moves(f));
                let others = crossing(e, &faces, start);
                let t = if body.edges[e].v0 == v { body.edges[e].t0 } else { body.edges[e].t1 };
                let p = if others.is_empty() { None } else { rail.corner(t, &others) }?;
                (!off(p)).then_some((e, rail, p))
            });
            if let Some((e, rail, p)) = further {
                vertices[v] = p;
                rails[e] = Some(rail);
            }
        }
        if off(vertices[v]) {
            return Err(no_corner(v, edges));
        }
    }
    // An edge that has shrunk away or turned round means a face has gone.
    let turned: Vec<usize> = (0..body.edges.len())
        .filter(|&e| {
            let edge = &body.edges[e];
            // One to where a neck closes goes the way it did to the cut, as where it closes is no place on the part.
            let old = if given.points.contains_key(&edge.v0) || given.points.contains_key(&edge.v1) {
                edge.curve.eval(edge.t1) - edge.curve.eval(edge.t0)
            } else {
                body.vertices[edge.v1] - body.vertices[edge.v0]
            };
            let new = vertices[edge.v1] - vertices[edge.v0];
            !uses[e].is_empty() && (new.norm() < MIN_FEATURE || (old.norm() > 1e-9 && old.dot(new) <= 0.0))
        })
        .collect();
    if !turned.is_empty() {
        let place = near(body.edges[turned[0]].eval_mid());
        return Err(Stuck { edges: turned, ..Stuck::from(refuse(format!("the edge {place} shrinks away or turns round: the change is too big for the part's shape"))) });
    }
    // Edges.
    let mut out = Body { vertices, ..Body::default() };
    for (e, edge) in body.edges.iter().enumerate() {
        let (f, g) = (uses[e][0].0, uses[e][1].0);
        let (a, b) = (out.vertices[edge.v0], out.vertices[edge.v1]);
        if let Some(rail) = &rails[e] {
            let (curve, t0, t1) = rail.curve(a, b).map_err(|why| Stuck::at_edge(body, &uses, e, why))?;
            out.edges.push(Edge { curve, t0, t1, v0: edge.v0, v1: edge.v1 });
            continue;
        }
        if let Some(along) = given.along.get(&e) {
            let middle = edge.eval_mid();
            let found = match along {
                Along::Straight => fitted(&Curve::line_through(a, b), a, b, middle),
                // Past its end it goes on straight, as the face does.
                Along::On(c) => match c {
                    Curve::Spline(s) => {
                        let back = Curve::Spline(Arc::new(s.reversed()));
                        fitted(c, a, b, middle).or_else(|| fitted(&back, a, b, middle)).or_else(|| spliced(c, a, b)).or_else(|| spliced(&back, a, b))
                    }
                    _ => fitted(c, a, b, middle),
                },
            };
            let (curve, t0, t1) = found.ok_or_else(|| Stuck::at_edge(body, &uses, e, refuse("an edge that runs to where a neck closes doesn't reach its other end".to_string())))?;
            out.edges.push(Edge { curve, t0, t1, v0: edge.v0, v1: edge.v1 });
            continue;
        }
        let (curve, t0, t1) = match &tangent_curves[e] {
            Some(c) => fitted(c, a, b, tangent_map(e, edge.eval_mid())?).filter(|f| f.0.eval(f.1).dist(a) <= TOL && f.0.eval(f.2).dist(b) <= TOL).or_else(|| spliced(c, a, b)).ok_or_else(|| Stuck::at_edge(body, &uses, e, refuse("a smooth edge didn't fit its new corners".to_string())))?,
            None => {
                let (c, t0, t1) = rebuilt_curve(edge, &surfaces[f], &surfaces[g], same[e], a, b).map_err(|why| Stuck::at_edge(body, &uses, e, why))?;
                // The same goes for a curve traced on a moved surface: fitted once, within the tolerance, if it can be.
                let moved = [f, g].iter().any(|&h| matches!(&surfaces[h], Surface::Free { patch, .. } if patch.offset() != 0.0));
                if moved { sampled_as_spline(&c, t0, t1).unwrap_or((c, t0, t1)) } else { (c, t0, t1) }
            }
        };
        out.edges.push(Edge { curve, t0, t1, v0: edge.v0, v1: edge.v1 });
    }
    for (f, face) in body.faces.iter().enumerate() {
        let i = out.add_face(surfaces[f].clone(), face.flipped, face.loops.clone(), face.tag);
        out.faces[i].origin = face.origin.clone();
    }
    out.shells = body.shells.clone();
    sound(&out)?;
    Ok(out)
}

/// Whether a result meshes into a closed surface, which a change too big for the part's shape often doesn't.
fn meshes_closed(body: &Body) -> std::result::Result<(), Stopped> {
    let check = crate::tess::tessellate(body, &crate::tess::TessParams::for_size(body.aabb().diagonal()))
        .map_err(|why| unsound(body, "the result doesn't mesh, as a face's edges cross each other, so the change is too big for the part's shape", &why.to_string()))?;
    if let Some((p, _)) = check.open_edges().first() {
        let at = (0..body.faces.len()).filter(|&f| body.face_aabb(f).inflated(1e-3).contains(*p) && body.faces[f].surface.sdf(*p).abs() < 1e-3).collect();
        return Err(Stopped { why: refuse(format!("the result doesn't mesh into a closed surface {}: the change is too big for the part's shape", near(*p))), at: Some(at) });
    }
    Ok(())
}

/// Moves each face outward by its own distance, negative for inward. Sharp edges stay sharp: neighbouring
/// faces simply meet further out or in. Faces that share a smooth edge must move by the same distance.
pub fn offset_faces(body: &Body, distances: &[f64]) -> Result<Body> {
    body.needs_solid("an offset")?;
    if distances.len() != body.faces.len() {
        return Err(refuse(format!("{} distances for {} faces", distances.len(), body.faces.len())));
    }
    if distances.iter().any(|d| !d.is_finite() || d.abs() > MAX_COORD) {
        return Err(refuse("an offset distance must be a sensible number".to_string()));
    }
    offset_in_tries(body, distances).0
}

/// An offset, and how many parts and pieces it moved to get there.
fn offset_in_tries(body: &Body, distances: &[f64]) -> (Result<Body>, usize) {
    // A budget of cuts across necks and of tries for this whole offset, however deep it goes, kept apart from any offset this
    // is inside.
    let before = NECK_CUTS_LEFT.with(|left| left.replace(MOST_NECK_CUTS));
    let tries = TRIES_LEFT.with(|left| left.replace(MOST_TRIES));
    let refused = REFUSED.with(|list| list.take());
    STRAY.with(|stray| stray.set(None));
    let out = offset_within(body, distances, 0);
    NECK_CUTS_LEFT.with(|left| left.set(before));
    let left = TRIES_LEFT.with(|left| left.replace(tries));
    REFUSED.with(|list| list.replace(refused));
    (out, MOST_TRIES - left)
}

/// How many cuts across a neck one offset may try in all: each moves both sides again, and on a curved part with a
/// feature, unlimited, they took over ten minutes to be refused, where without them it's refused in twenty seconds.
const MOST_NECK_CUTS: usize = 4;

/// How many parts and pieces one offset may move in all. Every way of getting past a refusal moves simpler parts, and each of
/// those can be refused and have ways of its own, so without this the tries multiply with every feature a part has.
const MOST_TRIES: usize = 40;

thread_local! {
    static NECK_CUTS_LEFT: std::cell::Cell<usize> = const { std::cell::Cell::new(MOST_NECK_CUTS) };
    static TRIES_LEFT: std::cell::Cell<usize> = const { std::cell::Cell::new(MOST_TRIES) };
    /// The pieces this offset has been refused for.
    static REFUSED: std::cell::RefCell<Vec<Refused>> = const { std::cell::RefCell::new(Vec::new()) };
    /// Where the last offset would have left a wall that doesn't belong. What it's refused for can be what stopped another way of
    /// making it, which says less.
    static STRAY: std::cell::Cell<Option<Vec3>> = const { std::cell::Cell::new(None) };
}

/// A piece of a part that couldn't be moved, and how deep in it was, as one further in has fewer ways left to try. The same
/// piece comes up again and again: two features taken off in either order leave the same part, and one that isn't what's in
/// the way leaves what is.
struct Refused {
    piece: Body,
    distances: Vec<f64>,
    depth: usize,
    why: Error,
}

/// Whether two parts are the same and move the same, whatever order their faces, edges and corners are in.
fn same_move(a: &Body, da: &[f64], b: &Body, db: &[f64]) -> bool {
    if (a.faces.len(), a.edges.len(), a.vertices.len()) != (b.faces.len(), b.edges.len(), b.vertices.len()) {
        return false;
    }
    let outline = |body: &Body, f: usize| -> Vec<Vec3> { body.faces[f].loops.iter().flatten().flat_map(|c| [0.0, 0.25, 0.5, 0.75].map(|s| body.coedge_point(*c, s))).collect() };
    let same_face = |f: usize, g: usize| {
        let (x, y) = (&a.faces[f], &b.faces[g]);
        if x.tag != y.tag || x.flipped != y.flipped || da[f] != db[g] || x.loops.iter().map(Vec::len).ne(y.loops.iter().map(Vec::len)) || !same_surface(&x.surface, &y.surface) {
            return false;
        }
        let (p, q) = (outline(a, f), outline(b, g));
        p.iter().all(|p| q.iter().any(|q| p.dist(*q) <= TOL)) && q.iter().all(|q| p.iter().any(|p| p.dist(*q) <= TOL))
    };
    let mut free = vec![true; b.faces.len()];
    (0..a.faces.len()).all(|f| match (0..b.faces.len()).find(|&g| free[g] && same_face(f, g)) {
        Some(g) => {
            free[g] = false;
            true
        }
        None => false,
    })
}

fn same_surface(a: &Surface, b: &Surface) -> bool {
    a == b || ssi::coincident(a, b, 1.0).is_some()
}

/// How many times over a part gets taken apart, and how many ways of doing that get tried each time.
const MOST_DEPTH: usize = 6;
const MOST_FEATURES: usize = 6;
/// Cuts across a neck are only tried this near the top, and only at the closest few, as each one moves both sides again
/// and the tries multiply: on a block with many pockets, trying them all the way down never finished.
const MOST_NECK_DEPTH: usize = 2;
const MOST_NECKS: usize = 2;

fn offset_within(body: &Body, distances: &[f64], depth: usize) -> Result<Body> {
    let known = REFUSED.with(|list| list.borrow().iter().find(|r| r.depth <= depth && same_move(&r.piece, &r.distances, body, distances)).map(|r| r.why.clone()));
    if let Some(why) = known {
        return Err(why);
    }
    let left = TRIES_LEFT.with(|left| left.get());
    if left == 0 {
        return Err(refuse("as many ways of moving it in pieces have been tried as it's worth".to_string()));
    }
    TRIES_LEFT.with(|cell| cell.set(left - 1));
    let out = offset_or_apart(body, distances, depth);
    if let Err(why) = &out {
        // Out of tries, it's what's left of them that refused it.
        if depth > 0 && TRIES_LEFT.with(|left| left.get()) > 0 {
            REFUSED.with(|list| list.borrow_mut().push(Refused { piece: body.clone(), distances: distances.to_vec(), depth, why: why.clone() }));
        }
    }
    out
}

fn offset_or_apart(body: &Body, distances: &[f64], depth: usize) -> Result<Body> {
    // Walls exactly as far apart as they move in would meet, and moving them straight there leaves the two sides touching
    // along a face. Cut across them first, if they're a neck.
    if depth < MOST_NECK_DEPTH && touching_walls(body, distances) {
        if let Ok(done) = through_the_neck(body, distances, depth) {
            return Ok(done);
        }
    }
    // Partway through taking a part apart, a piece's caps move other ways than its walls, and what they do past the part is
    // nobody's business: the whole is checked when it's put together again.
    let check = depth == 0 || !both_ways(distances);
    match offset_directly(body, distances, check) {
        Ok(done) => Ok(done),
        Err(Stopped { why, at }) => {
            if depth >= MOST_DEPTH {
                return Err(why);
            }
            // A cut across a neck only helps where walls cross, as at a neck: where the offset fails for another reason,
            // each side would fail the same way, after all that work.
            // A round neck's own wall shrinks away before anything crosses.
            let crossing = ["walls cross", "shrinks a curved face away"].iter().any(|s| why.to_string().contains(s));
            // Nor does taking a part apart help a fillet that has run out of walls to join.
            if !crossing {
                if let Ok(done) = rounded_again(body, distances, depth, at.as_deref()) {
                    return Ok(done);
                }
            }
            if let Ok(done) = taken_apart(body, distances, depth) {
                return Ok(done);
            }
            if let Ok(done) = by_its_outline(body, distances) {
                return Ok(done);
            }
            if depth >= MOST_NECK_DEPTH {
                return Err(why);
            }
            let there = match past_its_necks(body, distances, depth) {
                Ok(done) => return Ok(done),
                Err(there) => there.to_string(),
            };
            if crossing {
                if let Ok(done) = through_the_neck(body, distances, depth) {
                    return Ok(done);
                }
            }
            // Which neck, if that's what it came down to.
            match (&why, there.find(AT_A_NECK)) {
                (Error::InvalidInput(first), Some(i)) if !first.contains(AT_A_NECK) => Err(refuse(format!("{first}; {}", &there[i..]))),
                _ => Err(why),
            }
        }
    }
}

/// How a refusal that names a neck starts.
const AT_A_NECK: &str = "the neck near ";

/// Moves a part without one of its fillets, and rounds that edge again: see `reblend`. That's only for a fillet that's in
/// the way, one of the faces `at` the place moving the part stopped, if that's known. Without any other, it would stop there
/// just the same.
fn rounded_again(body: &Body, distances: &[f64], depth: usize, at: Option<&[usize]>) -> Result<Body> {
    let done = crate::reblend::offset(body, distances, at, &|plain, moves| offset_within(plain, moves, depth + 1))?;
    sound(&done)?;
    meshes_closed(&done)?;
    just_as_far(body, &done, distances)?;
    // The part without its rounds is only checked for walls that don't belong if it's the whole.
    if depth == 0 {
        no_farther(body, &done, distances)?;
    }
    Ok(done)
}

/// Moves a part turned about one axis by moving its outline, which gets it past where its walls cross at the axis.
fn by_its_outline(body: &Body, distances: &[f64]) -> Result<Body> {
    let done = crate::turned::offset(body, distances)?;
    meshes_closed(&done)?;
    just_as_far(body, &done, distances)?;
    Ok(done)
}

/// That a result made otherwise than by moving faces where they are is the one that moving them would give: nowhere nearer
/// one of the part's faces than that face moves, and with nothing missing. Each point of a face, moved as far as the face
/// is, is on the result unless something else of the part is nearer there.
fn just_as_far(base: &Body, result: &Body, distances: &[f64]) -> std::result::Result<(), Stopped> {
    let near = 1e-5;
    let index = Index::new(base);
    let boxes: Vec<Aabb> = (0..base.faces.len()).map(|f| base.face_aabb(f)).collect();
    let moves_out = |q: Vec3| (0..base.faces.len()).any(|h| distances[h] > 0.0 && (base.faces[h].surface.sdf(q).abs() - distances[h]).abs() < near);
    let moves_in = |q: Vec3| (0..base.faces.len()).any(|h| distances[h] < 0.0 && (base.faces[h].surface.sdf(q).abs() + distances[h]).abs() < near);
    let one_way = !both_ways(distances);
    let too_near_any = |q: Vec3, but: usize, least: f64, only_in: bool| {
        (0..base.faces.len()).any(|g| {
            let s = &base.faces[g].surface;
            g != but && !(only_in && distances[g] > 0.0) && distances[g] != 0.0 && base.faces[g].tag.feature != necks::CUT && boxes[g].inflated(distances[g].abs()).contains(q) && s.sdf(q).abs() < distances[g].abs() - least && index.locate_on_face(g, s.project(q), 1e-6) == FaceLoc::Inside
        })
    };
    let too_near = |q: Vec3, but: usize, least: f64| too_near_any(q, but, least, false);
    let mesh = crate::tess::tessellate(result, &crate::tess::TessParams::draft_for_size(result.aabb().diagonal()))?;
    let stride = (mesh.positions.len() / 400).max(1);
    for q in mesh.positions.iter().step_by(stride) {
        // A wall moving in passes one moving out quite properly, as a cavity's walls pass the face it opens through. So a
        // place on one that moved in still has to be far enough from all the others that did, but not from one moving out.
        if too_near(*q, usize::MAX, near) && (one_way || !(moves_out(*q) || (moves_in(*q) && !too_near_any(*q, usize::MAX, near, true)))) {
            return Err(refuse(format!("part of the result came out too near ({:.3}, {:.3}, {:.3})", q.x, q.y, q.z)).into());
        }
    }
    let moved = Index::new(result);
    // Past an edge that the change opens up, the moved faces carry on to a sharp corner, which takes in places that are far
    // enough from the part itself.
    let uses = base.edge_uses();
    let corners: Vec<(usize, usize, usize)> = (0..base.edges.len())
        .filter_map(|e| {
            let convex = edge_kind(base, &uses, e)?;
            let (f, g) = (uses[e][0].0, uses[e][1].0);
            (convex == (distances[f] > 0.0) && convex == (distances[g] > 0.0)).then_some((e, f, g))
        })
        .collect();
    let past_a_corner = |q: Vec3, from: Vec3| {
        corners.iter().any(|&(e, f, g)| {
            // Just as far counts too: moved by half a wall's thickness, a place can be level with where both sides end up. But
            // not from where the place comes from, which is always just as far, on its own face or another half of it.
            let short = |h: usize| {
                let s = &base.faces[h].surface;
                let far = s.sdf(q).abs() - distances[h].abs();
                far < -near || (far < near && s.project(q).dist(from) > 1e-3 * distances[h].abs())
            };
            let edge = &base.edges[e];
            short(f) && short(g) && edge.curve.closest(q, edge.t0, edge.t1).1 < 4.0 * distances[f].abs().max(distances[g].abs())
        })
    };
    let at_face = |g: usize, why: String| Stopped { why: refuse(why), at: Some(vec![g]) };
    let farthest = distances.iter().fold(0.0f64, |m, d| m.max(d.abs()));
    for g in 0..base.faces.len() {
        let d = distances[g];
        let side = if d < 0.0 { BodyLoc::Inside } else { BodyLoc::Outside };
        if d == 0.0 || base.faces[g].tag.feature == necks::CUT {
            continue;
        }
        for p in samples_across(base, &index, g).into_iter().chain(just_inside(base, g, d.abs())) {
            if index.locate_on_face(g, p, 1e-6) != FaceLoc::Inside {
                continue;
            }
            // A place on a face moving out, with every wall moving in further off than it moves, is well within the result.
            // That's the walls' whole surfaces, as a wall leaning over the face carries on past where it ends. A cavity
            // stopping short of the face it opens through has its corners where they belong, on its walls.
            if d > 0.0
                && !one_way
                && (0..base.faces.len()).all(|h| distances[h] >= 0.0 || base.faces[h].surface.sdf(p).abs() > near - distances[h])
                && !base.edges.iter().any(|e| e.curve.closest(p, e.t0, e.t1).1 < farthest + near)
                && !past_a_corner(p, p)
                && moved.locate_in_body(p) != BodyLoc::Inside
            {
                return Err(at_face(g, format!("the result stops short of a face it should reach past, near ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z)));
            }
            let q = p + base.faces[g].outward_normal(p) * d;
            // Only plain cases: nothing else near it, and no wall moving the other way that might cut it off.
            // Nor its own other side, which a ball or a hole smaller than it moves comes out nearer.
            let plain = !too_near(q, g, -near)
                && !(base.faces[g].surface.sdf(q).abs() < d.abs() - near && index.locate_on_face(g, base.faces[g].surface.project(q), 1e-6) != FaceLoc::Outside)
                && !base.edges.iter().any(|e| e.curve.closest(q, e.t0, e.t1).1 < d.abs() + near)
                && (0..base.faces.len()).all(|h| distances[h] * d >= 0.0 || !boxes[h].inflated(distances[h].abs() + near).contains(q))
                && !past_a_corner(q, p)
                && index.locate_in_body(q) == side;
            if plain && distance_to_surface(result, &moved, q) > near {
                // A round dimple's mouth can close over before the rest of it has.
                if d > 0.0 && moved.locate_in_body(q) == BodyLoc::Inside {
                    return Err(at_face(g, format!("a hollow near ({:.3}, {:.3}, {:.3}) isn't used up at this distance, and would be filled in", q.x, q.y, q.z)));
                }
                return Err(at_face(g, format!("part of the result went missing near ({:.3}, {:.3}, {:.3})", q.x, q.y, q.z)));
            }
        }
    }
    Ok(())
}

/// Moves a part whose necks are narrower than its walls move between them, by cutting out every stretch of a neck that goes
/// altogether, for the walls either side to close up in front of the cuts. Moving out, it's the gaps that close, which are
/// the necks of what's around the part.
fn past_its_necks(body: &Body, distances: &[f64], depth: usize) -> Result<Body> {
    let result = if distances.iter().all(|d| *d >= 0.0) {
        let most = distances.iter().copied().fold(0.0f64, f64::max);
        let around = body.aabb().inflated(4.0 * most + 1.0);
        let size = around.max - around.min;
        let room = crate::build::box_solid(&Frame { origin: around.min, ..Frame::WORLD }, size.x, size.y, size.z, ROOM)?;
        let rest = subtract(&room, body)?;
        let moves = moves_of(&rest, body, distances, |tag| (tag.feature == ROOM).then_some(0.0))?.iter().map(|d| -d).collect::<Vec<f64>>();
        let done = subtract(&room, &necks_cut(&rest, &moves, depth)?)?;
        if done.faces.iter().any(|f| f.tag.feature == ROOM) {
            return Err(refuse("the part reached too far".to_string()));
        }
        done
    } else {
        necks_cut(body, distances, depth)?
    };
    sound(&result)?;
    meshes_closed(&result)?;
    let d = distances[0];
    if distances.iter().all(|x| *x == d) {
        stays_clear(body, &result, d.abs())?;
    }
    just_as_far(body, &result, distances)?;
    deep_stays(body, &result, distances)?;
    Ok(result)
}

/// What the box around a part tags its faces with, when it's what's around the part that moves.
const ROOM: u32 = u32::MAX - 43;

fn necks_cut(body: &Body, distances: &[f64], depth: usize) -> Result<Body> {
    let found = necks::find(body, distances)?;
    if found.is_empty() {
        return Err(refuse("there's no neck here to cut out".to_string()));
    }
    cut_out(body, distances, depth, &found).map_err(|why| {
        let p = found[0].middle();
        let why = why.to_string();
        refuse(format!("{AT_A_NECK}({:.3}, {:.3}, {:.3}) can't be parted: {}", p.x, p.y, p.z, why.strip_prefix("invalid input: ").unwrap_or(&why)))
    })
}

/// Moves a part with these necks cut out of it.
fn cut_out(body: &Body, distances: &[f64], depth: usize, found: &[necks::Neck]) -> Result<Body> {
    let inmost = distances.iter().copied().fold(0.0f64, f64::min);
    // Of the places to cut, the one whose walls are surest to close, and of those the deepest. Only that one is moved, as
    // that's what takes the time.
    let mut best: Option<(usize, Body, Vec<f64>)> = None;
    let mut last = refuse("the walls of a neck don't close over where it's cut".to_string());
    for attempt in (0..necks::MOST_TRIES).take_while(|&n| n == 0 || found.iter().any(|f| f.has_more(n))) {
        let made = necks::without(body, found, attempt).and_then(|apart| {
            let moves = moves_of(&apart, body, distances, |tag| (tag.feature == necks::CUT).then_some(inmost))?;
            Ok((apart, moves))
        });
        match made {
            Ok((apart, moves)) => {
                let sure = necks::can_close(&apart, &|f| moves[f], &mut moved_faces(&apart, &|f| moves[f]));
                if let Some(sure) = sure.filter(|n| best.as_ref().is_none_or(|b| *n < b.0)) {
                    best = Some((sure, apart, moves));
                }
            }
            Err(why) => last = why,
        }
        if best.as_ref().is_some_and(|b| b.0 == 0) {
            break;
        }
    }
    let Some((_, apart, moves)) = best else { return Err(last) };
    let left = NECK_CUTS_LEFT.with(|left| left.get());
    if left == 0 {
        return Err(refuse("cutting across necks has been tried as many times as it's worth".to_string()));
    }
    NECK_CUTS_LEFT.with(|cell| cell.set(left - 1));
    // One level of taking apart, as for a cut across a neck.
    let done = offset_within(&apart, &moves, (depth + 1).max(MOST_DEPTH - 1))?;
    if done.faces.iter().any(|f| f.tag.feature == necks::CUT) {
        return Err(refuse("the cut across the neck would shape the result".to_string()));
    }
    Ok(done)
}

/// How far each face of a piece of a part moves: as the part's face it's on does, found by name and surface, but for those
/// `own` says.
fn moves_of(piece: &Body, body: &Body, distances: &[f64], own: impl Fn(FaceTag) -> Option<f64>) -> Result<Vec<f64>> {
    let size = body.rough_size().max(1.0);
    piece
        .faces
        .iter()
        .map(|f| {
            own(f.tag)
                .or_else(|| (0..body.faces.len()).find(|&g| body.faces[g].tag == f.tag && ssi::coincident(&body.faces[g].surface, &f.surface, size).is_some()).map(|g| distances[g]))
                .ok_or_else(|| refuse("a side's face couldn't be told from the part's".to_string()))
        })
        .collect()
}

/// That what's well inside a part, moving in, is still there, and what's well outside it, moving out, is still outside: a
/// point twice as far from every wall as that wall moves. A lobe that went missing whole would show here.
fn deep_stays(base: &Body, result: &Body, distances: &[f64]) -> Result<()> {
    const N: usize = 12;
    let (index, moved) = (Index::new(base), Index::new(result));
    let most = distances.iter().fold(0.0f64, |m, d| m.max(d.abs()));
    let around = base.aabb().inflated(if distances.iter().all(|d| *d <= 0.0) { 0.0 } else { 2.5 * most });
    let size = around.max - around.min;
    for k in 0..N * N * N {
        let s = v3(((k % N) as f64 + 0.47) / N as f64, ((k / N % N) as f64 + 0.53) / N as f64, ((k / N / N) as f64 + 0.51) / N as f64);
        let p = around.min + v3(size.x * s.x, size.y * s.y, size.z * s.z);
        let there = index.locate_in_body(p);
        let deep = || {
            (0..base.faces.len()).all(|f| {
                let far = 2.0 * distances[f].abs();
                let surface = &base.faces[f].surface;
                !base.face_aabb(f).inflated(far).contains(p) || surface.sdf(p).abs() >= far || index.locate_on_face(f, surface.project(p), 1e-6) == FaceLoc::Outside
            }) && base.edges.iter().all(|e| e.curve.closest(p, e.t0, e.t1).1 >= 2.0 * most)
        };
        let now = moved.locate_in_body(p);
        if !matches!((there, now), (BodyLoc::OnFace(_), _) | (_, BodyLoc::OnFace(_))) && now != there && deep() {
            return Err(refuse(format!("part of the result came out wrong near ({:.3}, {:.3}, {:.3})", p.x, p.y, p.z)));
        }
    }
    Ok(())
}

/// Whether two flat walls of a part, both moving in, face each other exactly as far apart as they move together, where
/// they'd meet.
fn touching_walls(body: &Body, distances: &[f64]) -> bool {
    let planes: Vec<(usize, Frame)> = (0..body.faces.len())
        .filter(|&f| distances[f] < 0.0)
        .filter_map(|f| match body.faces[f].surface {
            Surface::Plane(frame) => Some((f, if body.faces[f].flipped { Frame { origin: frame.origin, x: frame.x, y: -frame.y, z: -frame.z } } else { frame })),
            _ => None,
        })
        .collect();
    planes.iter().enumerate().any(|(i, (a, fa))| {
        planes[i + 1..].iter().any(|(b, fb)| {
            let reach = -(distances[*a] + distances[*b]);
            fa.z.dot(fb.z) < -1.0 + 1e-9 && ((fb.origin - fa.origin).dot(fb.z) - reach).abs() <= 1e-9 * (1.0 + reach)
        })
    })
}

/// What a cut across a neck tags its faces with, so that a result they'd shaped can be told.
const NECK_CUT: u32 = u32::MAX - 41;

/// Moving in past half a neck's width parts a part in two, and a neck needn't be a pocket or a boss of anything to take
/// apart, as a dumbbell's isn't. Cut across the neck, each side moves in on its own and they stand apart. That's the same
/// as moving the whole in as long as the cut's own faces are gone from both results by then, or the cut would have shaped
/// them; and every point of the result has to be the distance clear of the part. A neck is two flat walls facing each
/// other closer than twice the distance, and the cut goes across the middle of where they face each other, one way across
/// them or the other. Or it's a wall that runs straight along an axis, as a cylinder's does, narrower than that all told,
/// and the cut goes square to it halfway along.
fn through_the_neck(body: &Body, distances: &[f64], depth: usize) -> Result<Body> {
    let outward = |f: usize| -> Option<Frame> {
        match body.faces[f].surface {
            Surface::Plane(frame) => Some(if body.faces[f].flipped { Frame { origin: frame.origin, x: frame.x, y: -frame.y, z: -frame.z } } else { frame }),
            _ => None,
        }
    };
    let mut necks: Vec<(f64, Vec3, Vec3, Vec3)> = Vec::new();
    for a in 0..body.faces.len() {
        let Some(fa) = outward(a) else { continue };
        if distances[a] >= 0.0 {
            continue;
        }
        for b in a + 1..body.faces.len() {
            let Some(fb) = outward(b) else { continue };
            if distances[b] >= 0.0 {
                continue;
            }
            // Between them, how far they move together.
            let reach = -(distances[a] + distances[b]) / 2.0;
            if fa.z.dot(fb.z) > -1.0 + 1e-9 {
                continue;
            }
            // The material between them: b beyond a against a's normal.
            let gap = (fb.origin - fa.origin).dot(fb.z);
            // Closer than twice the distance, or exactly that, where moving in would leave the two sides touching along a
            // face, which is no solid.
            if !(gap > MIN_FEATURE && gap < 2.0 * reach + 1e-9 * (1.0 + reach)) {
                continue;
            }
            // Where they face each other: their boxes, flattened onto a's plane, overlapping.
            let (x, y) = (fa.x, fa.y);
            let flat = |f: usize| {
                let pts = boundary_samples(body, f);
                let (mut lo, mut hi) = (v2(f64::INFINITY, f64::INFINITY), v2(f64::NEG_INFINITY, f64::NEG_INFINITY));
                for p in pts {
                    let q = v2((p - fa.origin).dot(x), (p - fa.origin).dot(y));
                    lo = v2(lo.x.min(q.x), lo.y.min(q.y));
                    hi = v2(hi.x.max(q.x), hi.y.max(q.y));
                }
                (lo, hi)
            };
            let ((la, ha), (lb, hb)) = (flat(a), flat(b));
            let (lo, hi) = (v2(la.x.max(lb.x), la.y.max(lb.y)), v2(ha.x.min(hb.x), ha.y.min(hb.y)));
            if !(hi.x - lo.x > MIN_FEATURE && hi.y - lo.y > MIN_FEATURE) {
                continue;
            }
            let middle = fa.origin + x * ((lo.x + hi.x) / 2.0) + y * ((lo.y + hi.y) / 2.0) + fb.z * (gap / 2.0);
            necks.push((gap, middle, x, y));
        }
    }
    for (f, face) in body.faces.iter().enumerate() {
        let frame = match &face.surface {
            Surface::Cylinder { frame, .. } | Surface::Extruded { frame, .. } if distances[f] < 0.0 => *frame,
            _ => continue,
        };
        // The faces that go on round from this one, such as its other half.
        let points: Vec<Vec3> = (0..body.faces.len())
            .filter(|&g| match &body.faces[g].surface {
                Surface::Cylinder { frame: o, .. } | Surface::Extruded { frame: o, .. } => o.z.cross(frame.z).norm() < 1e-9 && body.faces[g].tag.feature == face.tag.feature && body.face_aabb(g).inflated(TOL).overlaps(&body.face_aabb(f)),
                _ => false,
            })
            .flat_map(|g| boundary_samples(body, g))
            .map(|p| frame.to_local(p))
            .collect();
        let span = |of: &dyn Fn(&Vec3) -> f64| points.iter().map(of).fold((f64::INFINITY, f64::NEG_INFINITY), |m, x| (m.0.min(x), m.1.max(x)));
        let wide = (0..16).map(|k| (k as f64 * std::f64::consts::PI / 16.0).sin_cos()).map(|(s, c)| span(&|p| p.x * c + p.y * s)).map(|(lo, hi)| hi - lo).fold(f64::INFINITY, f64::min);
        let middle = |(lo, hi): (f64, f64)| (lo + hi) / 2.0;
        // Material has to be inside it, or it's a hole.
        let centre = frame.to_world(v3(middle(span(&|p| p.x)), middle(span(&|p| p.y)), middle(span(&|p| p.z))));
        if wide <= -2.0 * distances[f] + 1e-9 && !necks.iter().any(|n| n.1.dist(centre) < 1e-6) && Index::new(body).locate_in_body(centre) == BodyLoc::Inside {
            necks.push((wide, centre, frame.z, frame.z));
        }
    }
    necks.sort_by(|p, q| p.0.total_cmp(&q.0));
    let size = body.rough_size().max(1.0);
    let mut last = refuse("there's no neck here to cut across".to_string());
    for (_, middle, x, y) in necks.into_iter().take(MOST_NECKS) {
        for across in if x == y { vec![x] } else { vec![x, y] } {
            match apart_at(body, distances, depth, middle, across, size) {
                Ok(done) => return Ok(done),
                Err(why) => last = why,
            }
        }
    }
    Err(last)
}

/// Cuts a part by the plane through `point` square to `normal`, moves each side's faces as the part's own move, and the
/// cut's faces in, on its own, and puts them together, if the cut shaped neither.
fn apart_at(body: &Body, distances: &[f64], depth: usize, point: Vec3, normal: Vec3, size: f64) -> Result<Body> {
    let left = NECK_CUTS_LEFT.with(|left| left.get());
    if left == 0 {
        return Err(refuse("cutting across necks has been tried as many times as it's worth".to_string()));
    }
    NECK_CUTS_LEFT.with(|cell| cell.set(left - 1));
    let n = normal.normalized();
    let x = n.any_perpendicular();
    let y = n.cross(x);
    let r = 4.0 * size;
    let block = crate::build::box_solid(&Frame { origin: point - x * r - y * r, x, y, z: n }, 2.0 * r, 2.0 * r, r, NECK_CUT)?;
    let one = crate::boolean::intersect(body, &block)?;
    let other = subtract(body, &block)?;
    if one.faces.is_empty() || other.faces.is_empty() {
        return Err(refuse("the cut across the neck misses the part".to_string()));
    }
    // A side's faces move as the part's they're on, found by name and surface; the cut's faces move in as far as the part's
    // inmost face does, which they never reach in the end if the cut is to be fair.
    let inmost = distances.iter().copied().fold(0.0f64, f64::min);
    let mut moved = Vec::new();
    for side in [&one, &other] {
        // Each side gets one level of taking apart, as for a stub of the neck left on it, and no more.
        let m = offset_within(side, &moves_of(side, body, distances, |tag| (tag.feature == NECK_CUT).then_some(inmost))?, (depth + 1).max(MOST_DEPTH - 1))?;
        if m.faces.iter().any(|f| f.tag.feature == NECK_CUT) {
            return Err(refuse("the cut across the neck would shape the result".to_string()));
        }
        if !m.faces.is_empty() {
            moved.push(m);
        }
    }
    let result = match moved.as_slice() {
        [] => return Err(refuse("moving this far leaves nothing of the part".to_string())),
        [only] => only.clone(),
        [a, b] => crate::boolean::union(a, b)?,
        _ => unreachable!(),
    };
    sound(&result)?;
    meshes_closed(&result)?;
    let d = distances[0];
    if distances.iter().all(|x| *x == d) {
        stays_clear(body, &result, -d)?;
        just_as_far(body, &result, distances)?;
    }
    Ok(result)
}

/// The faces joined to one by edges of one kind, convex or concave, and by seams and smooth edges: a pocket's faces by the
/// concave edges among them, and a boss's by the convex ones.
fn feature_from(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], start: usize, convex: bool) -> Vec<usize> {
    let mut group = vec![start];
    let mut k = 0;
    while k < group.len() {
        let f = group[k];
        k += 1;
        for c in body.faces[f].loops.iter().flatten() {
            for u in &uses[c.edge] {
                if u.0 != f && !group.contains(&u.0) && edge_kind(body, uses, c.edge).is_none_or(|kind| kind == convex) {
                    group.push(u.0);
                }
            }
        }
    }
    group.sort_unstable();
    group
}

/// Offsets a part by offsetting two simpler parts and combining them, as the module's notes describe.
fn taken_apart(body: &Body, distances: &[f64], depth: usize) -> Result<Body> {
    let uses = body.edge_uses();
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for f in 0..body.faces.len() {
        for convex in [false, true] {
            let group = feature_from(body, &uses, f, convex);
            if group.len() < body.faces.len() && !groups.contains(&group) {
                groups.push(group);
            }
        }
    }
    // The smallest first, as a small feature is the likeliest to be what's crossing, and the cheapest to try.
    let size = |g: &Vec<usize>| g.iter().map(|&f| body.face_aabb(f).diagonal()).fold(0.0f64, f64::max);
    groups.sort_by(|a, b| size(a).total_cmp(&size(b)));
    let mut tried = 0;
    let mut last = None;
    for group in &groups {
        // Whether this is a feature at all is for delete face to say.
        let Ok((plain, from)) = delete_faces_mapped(body, group) else { continue };
        tried += 1;
        if tried > MOST_FEATURES {
            break;
        }
        match with_feature_apart(body, distances, depth, group, &plain, &from) {
            Ok(done) => return Ok(done),
            Err(why) => last = Some(why),
        }
    }
    Err(last.unwrap_or_else(|| refuse("nothing in this part can be taken apart to get past where its walls cross".to_string())))
}

fn with_feature_apart(body: &Body, distances: &[f64], depth: usize, group: &[usize], plain: &Body, from: &[usize]) -> Result<Body> {
    let (with, without) = (crate::mass::mass_properties(body).volume, crate::mass::mass_properties(plain).volume);
    // Filling it in made the part bigger, so it's a pocket. Otherwise it's a boss.
    let pocket = without > with;
    let feature = if pocket { subtract(plain, body)? } else { subtract(body, plain)? };
    let index = Index::new(body);
    let plain_index = Index::new(plain);
    let feature_index = Index::new(&feature);
    let tol = 1e-6;
    // Each face of the feature is one of the faces that went, or a cap across where it meets the rest of the part.
    let mut moves = Vec::with_capacity(feature.faces.len());
    for f in 0..feature.faces.len() {
        let samples = samples_across(&feature, &feature_index, f);
        let middle = samples.iter().rev().copied().find(|q| feature_index.locate_on_face(f, *q, tol) == FaceLoc::Inside).or(samples.first().copied());
        let Some(q) = middle else {
            return Err(refuse("a feature's face has no points to tell it by".to_string()));
        };
        let wall = group.iter().copied().find(|&g| index.locate_on_face(g, q, tol) != FaceLoc::Outside);
        moves.push(match wall {
            // It faces the other way from the part's, so what moves the part's out moves this in, for a pocket.
            Some(g) => {
                if pocket {
                    -distances[g]
                } else {
                    distances[g]
                }
            }
            // A cap stays out of the way of the plain part as that moves, flush with it if it comes that way.
            None => {
                let on = (0..plain.faces.len()).find(|&h| plain_index.locate_on_face(h, q, tol) != FaceLoc::Outside);
                let d = on.map_or(0.0, |h| distances[from[h]]);
                if pocket {
                    d.max(0.0)
                } else {
                    (-d).max(0.0)
                }
            }
        });
    }
    let plain_moves: Vec<f64> = from.iter().map(|&f| distances[f]).collect();
    let moved_plain = offset_within(plain, &plain_moves, depth + 1)?;
    let moved_feature = offset_within(&feature, &moves, depth + 1)?;
    let result = if pocket { subtract(&moved_plain, &moved_feature)? } else { crate::boolean::union(&moved_plain, &moved_feature)? };
    if result.faces.is_empty() {
        return Err(refuse("moving this far leaves nothing of the part".to_string()));
    }
    sound(&result)?;
    meshes_closed(&result)?;
    // Every point of the result's surface is still at least the distance from the part's, if everything moved one way.
    let d0 = distances[0];
    if distances.iter().all(|d| *d == d0) && d0 != 0.0 {
        stays_clear(body, &result, d0.abs())?;
    }
    if depth == 0 || !both_ways(distances) {
        just_as_far(body, &result, distances)?;
    }
    if depth == 0 {
        no_farther(body, &result, distances)?;
    }
    Ok(result)
}

/// That a result put together from pieces has its walls only where the part has a face to move there. A pocket's floor that
/// moves out past the mouth it opens in, or a boss's top that moves in past its foot, leaves a sheet standing between two rooms
/// or a gap open between two walls, which each piece is right about and the two together aren't. Every place on a moved face is
/// straight out from one of the part's faces, or by an edge past which the moved faces carry on to where they meet.
/// Only places among flat faces square to each other are refused, by `square_around`.
fn no_farther(base: &Body, result: &Body, distances: &[f64]) -> Result<()> {
    let (near, at) = (1e-5, near);
    let (index, moved, uses) = (Index::new(base), Index::new(result), base.edge_uses());
    let both = both_ways(distances);
    let farthest = distances.iter().fold(0.0f64, |m, d| m.max(d.abs()));
    let sdf = |f: usize, q: Vec3| base.faces[f].surface.sdf(q).abs();
    // The edges past which moved faces carry on, which one that sticks out isn't when both its faces move in.
    let carries_on = |e: &usize| {
        let [a, b] = uses[*e].as_slice() else { return false };
        let (da, db) = (distances[a.0], distances[b.0]);
        edge_kind(base, &uses, *e).is_some_and(|convex| da * db <= 0.0 || convex == (da > 0.0))
    };
    let edges: Vec<usize> = (0..base.edges.len()).filter(carries_on).collect();
    let mut at_corner: Vec<Vec<usize>> = vec![Vec::new(); base.vertices.len()];
    for (e, used) in uses.iter().enumerate() {
        for v in [base.edges[e].v0, base.edges[e].v1] {
            at_corner[v].extend(used.iter().map(|u| u.0));
        }
    }
    for faces in &mut at_corner {
        faces.sort_unstable();
        faces.dedup();
    }
    let by_an_edge = |q: Vec3, e: usize| {
        let (edge, f, g) = (&base.edges[e], uses[e][0].0, uses[e][1].0);
        let (t, away) = edge.curve.closest(q, edge.t0, edge.t1);
        let p = edge.curve.eval(t);
        // From straight out from the edge, on either moved face, to where the two meet. That's any way across a face that stays.
        let out = |f: usize, q: Vec3| {
            let on = base.faces[f].surface.project(q);
            (q - on).dot(base.faces[f].outward_normal(on))
        };
        let straight = |f: usize| p + base.faces[f].outward_normal(base.faces[f].surface.project(p)) * distances[f];
        let between = |f: usize, g: usize| {
            let (own, others, at) = (distances[f], out(f, straight(g)), out(f, q));
            at >= own.min(others).min(0.0) - near && at <= own.max(others).max(0.0) + near
        };
        if !between(f, g) || !between(g, f) {
            return false;
        }
        let past = [edge.v0, edge.v1].into_iter().find(|&v| base.vertices[v].dist(p) <= near);
        let ahead = |f: usize, g: usize| {
            let d = if distances[f] == 0.0 { distances[g] } else { distances[f] };
            base.faces[f].outward_normal(base.faces[f].surface.project(q)) * d.signum()
        };
        let Some(met) = where_moved_faces_meet(base, [f, g], [distances[f], distances[g]], p, edge.curve.derivative(t)) else {
            // Two bosses that hardly overlap have rooms that don't, and then the walls from the notches either side run into one.
            // It goes on for as long as its two sides draw nearer each other, and past the edge's end as far as the others there
            // move. A wall that goes on from there isn't between the two any more.
            return (q - p).dot(ahead(f, g) + ahead(g, f)) > -near && past.is_none_or(|v| at_corner[v].iter().all(|&h| sdf(h, q) <= distances[h].abs() + near));
        };
        let meet = met.dist(p);
        let Some(v) = past else { return away <= meet * 1.02 };
        // Past the edge's end they carry on to the corner where they meet the others there, which can lie well along from it.
        let others: Vec<(usize, Option<f64>)> = at_corner[v].iter().filter(|h| ![f, g].contains(h)).map(|&h| (h, moved_corner(base, [f, g, h], distances, base.vertices[v]))).collect();
        if away <= others.iter().filter_map(|h| h.1).fold(meet.hypot(farthest), f64::max) * 1.02 {
            return true;
        }
        // One that has shrunk away from them, such as a bite's ball, has no such corner left. They go on past it then, for as
        // long as it draws nearer. The other half of a round face they're on has none either, but it doesn't end them.
        let normal = |h: usize| base.faces[h].outward_normal(base.faces[h].surface.project(base.vertices[v]));
        let gone: Vec<usize> = others.iter().filter(|h| h.1.is_none() && normal(f).cross(normal(g)).dot(normal(h.0)).abs() > TANGENT).map(|h| h.0).collect();
        !gone.is_empty() && gone.iter().all(|&h| (q - met).dot(ahead(h, f)) > -near) && at_corner[v].iter().all(|&h| sdf(h, q) <= distances[h].abs() + near)
    };
    let mut pieces: Option<Pieces> = None;
    for (m, face) in result.faces.iter().enumerate() {
        // One can be no more than a strip along another's edge, which points across the whole of it miss.
        for q in samples_across(result, &moved, m).into_iter().chain(just_inside(result, m, farthest)).chain(just_inside(result, m, 0.05 * farthest)) {
            if moved.locate_on_face(m, q, 1e-6) != FaceLoc::Inside {
                continue;
            }
            // With faces moving both ways it's the walls that count, and not how far the others reach past them.
            let from = |f: &usize| base.faces[*f].tag == face.tag && distances[*f] != 0.0 && (sdf(*f, q) - distances[*f].abs()).abs() < near;
            let own: Vec<usize> = (0..base.faces.len()).filter(from).collect();
            if own.is_empty() || both && own.iter().any(|&f| distances[f] > 0.0) {
                continue;
            }
            // What a cavity's walls do beyond the face it opens through doesn't matter.
            if index.locate_in_body(q) != if distances[own[0]] < 0.0 { BodyLoc::Inside } else { BodyLoc::Outside } {
                continue;
            }
            let straight_out = |f: usize| distances[f] != 0.0 && sdf(f, q) <= distances[f].abs() + near && index.locate_on_face(f, base.faces[f].surface.project(q), 1e-6) != FaceLoc::Outside;
            if (0..base.faces.len()).any(straight_out) || edges.iter().any(|&e| by_an_edge(q, e)) {
                continue;
            }
            let mut in_no_piece = || pieces.get_or_insert_with(|| Pieces::of(base, &index, farthest)).none_reaches(base, &index, distances, q, distances[own[0]] < 0.0);
            if square_around(&[(base, &index), (result, &moved)], q, farthest) || in_no_piece() {
                STRAY.with(|stray| stray.set(Some(q)));
                return Err(refuse(format!("taking the part apart to move it left a wall where the part has no face {}", at(q))));
            }
        }
    }
    Ok(())
}

/// Whether every face near this place is flat, and parallel or square to the others there. There every wall that's too far off is
/// wrong, in a part whose faces have moved by up to `farthest`: on round and leaning ones a wall can rightly carry on where a
/// bite, a pocket or a boss no longer reaches it, so `Pieces` has to rule it out. What's near takes in the closest of the first
/// body's faces, however far off.
fn square_around(bodies: &[(&Body, &Index)], q: Vec3, farthest: f64) -> bool {
    let reach = distance_to_surface(bodies[0].0, bodies[0].1, q) + 3.0 * farthest;
    let mut normals: Vec<Vec3> = Vec::new();
    for (body, index) in bodies {
        for face in (0..body.faces.len()).filter(|&f| index.face_box(f).inflated(reach).contains(q)).map(|f| &body.faces[f]) {
            if !matches!(face.surface, Surface::Plane(_)) {
                return false;
            }
            normals.push(face.outward_normal(q));
        }
    }
    normals.iter().enumerate().all(|(i, a)| normals[..i].iter().all(|b| a.dot(*b).abs() < TANGENT || a.cross(*b).norm() < TANGENT))
}

/// Places in and around a part whose faces move in, for proving where no wall belongs. All that's outside the part can be put
/// together from pieces, each of them bounded by some of the faces' surfaces, and a wall is where a place is within all of one
/// piece's surfaces once they've moved.
struct Pieces {
    /// How far out from each face's surface each place is.
    outside: Vec<(Vec3, Vec<f64>)>,
    inside: Vec<(Vec3, Vec<f64>)>,
    /// The faces whose surfaces can't be followed far from themselves. In a part with any, only what's around each place counts,
    /// and nothing is said about places near one.
    fitted: Vec<usize>,
    /// The edges two faces meet smoothly at, and what divides their pieces there.
    smooth: Vec<(usize, Option<Divide>)>,
    /// What came out for each set of surfaces that reach a place, of edges that divide pieces near it, and which side of them it's
    /// on, as many places share one.
    known: std::collections::BTreeMap<(Vec<usize>, Vec<usize>, Vec<bool>), bool>,
}

/// Where a round's piece ends and the next face's begins: straight out from the edge between them, and straight in. No face lies
/// there, so it never moves, and pieces can be on either side of it.
#[derive(Clone, Copy)]
enum Divide {
    /// Along a straight edge, by a place on it and what's square to the divide.
    Flat(Vec3, Vec3),
    /// Around a circle, by its middle, its axis, its radius, and how far the normal along it points away from and along the axis.
    Turned(Vec3, Vec3, f64, f64, f64),
}

impl Divide {
    /// None along an edge that's neither straight nor round.
    fn of(base: &Body, e: usize, f: usize) -> Option<Divide> {
        let edge = &base.edges[e];
        let p = edge.eval_mid();
        let normal = base.faces[f].outward_normal(p);
        match &edge.curve {
            Curve::Line { dir, .. } => Some(Divide::Flat(p, dir.cross(normal))),
            Curve::Circle { frame, radius } => {
                let up = frame.z * (p - frame.origin).dot(frame.z);
                Some(Divide::Turned(frame.origin, frame.z, *radius, normal.dot((p - frame.origin - up).normalized()), normal.dot(frame.z)))
            }
            _ => None,
        }
    }

    fn past(&self, p: Vec3) -> bool {
        match *self {
            Divide::Flat(at, across) => (p - at).dot(across) > 0.0,
            Divide::Turned(middle, axis, r, away, along) => {
                let up = (p - middle).dot(axis);
                ((p - middle - axis * up).norm() - r) * along - up * away > 0.0
            }
        }
    }
}

impl Pieces {
    fn of(base: &Body, index: &Index, thickness: f64) -> Pieces {
        let uses = base.edge_uses();
        let smooth = |e: &usize| crate::blend::edge_is_smooth(base, &uses, *e) && ssi::coincident(&base.faces[uses[*e][0].0].surface, &base.faces[uses[*e][1].0].surface, 1.0).is_none();
        let mut pieces = Pieces { outside: Vec::new(), inside: Vec::new(), fitted: (0..base.faces.len()).filter(|&f| !known_all_over(&base.faces[f].surface)).collect(), known: Default::default(), smooth: (0..base.edges.len()).filter(smooth).map(|e| (e, Divide::of(base, e, uses[e][0].0))).collect() };
        if !pieces.fitted.is_empty() {
            return pieces;
        }
        let mut places: Vec<Vec3> = Vec::new();
        // Just off every face, and all around the ends and middles of the edges, for the thin ones.
        for f in 0..base.faces.len() {
            for p in samples_across(base, index, f) {
                let out = base.faces[f].outward_normal(p) * (0.01 * thickness);
                places.extend([p + out, p - out]);
            }
        }
        let corners = [-1.0, 1.0].iter().flat_map(|x| [-1.0, 1.0].iter().flat_map(move |y| [-1.0, 1.0].map(|z| v3(*x, y * 0.83, z * 0.71))));
        for e in &base.edges {
            for p in [e.curve.eval(e.t0), e.eval_mid(), e.curve.eval(e.t1)] {
                places.extend(corners.clone().map(|c| p + c * (0.01 * thickness)));
            }
        }
        let around = base.aabb().inflated(3.0 * thickness);
        let size = around.max - around.min;
        let steps = [size.x, size.y, size.z].map(|s| (s / thickness).ceil().clamp(4.0, 24.0));
        for i in 0..(steps[0] * steps[1] * steps[2]) as usize {
            let (x, y, z) = (i % steps[0] as usize, i / steps[0] as usize % steps[1] as usize, i / (steps[0] * steps[1]) as usize);
            places.push(around.min + v3(size.x * (x as f64 + 0.5) / steps[0], size.y * (y as f64 + 0.5) / steps[1], size.z * (z as f64 + 0.5) / steps[2]));
        }
        pieces.add(base, index, places);
        pieces
    }

    fn add(&mut self, base: &Body, index: &Index, places: impl IntoIterator<Item = Vec3>) {
        for p in places {
            let all = match index.locate_in_body(p) {
                BodyLoc::Inside => &mut self.inside,
                BodyLoc::Outside => &mut self.outside,
                _ => continue,
            };
            all.push((p, (0..base.faces.len()).map(|f| out_of(base, f, p)).collect()));
        }
    }

    /// Whether no wall belongs at a place in the part, or with its faces moving out, at one around it, where it's what's inside
    /// that is put together from pieces. The piece it would belong to is bounded only by surfaces that reach the place, and has
    /// something in it. Whatever that is, all that's on the outer side of the same ones of those surfaces, and on the same sides
    /// of what divides the pieces, is in the piece as well. So where that takes in some of the part's material, it's no piece of
    /// the outside.
    fn none_reaches(&mut self, base: &Body, index: &Index, distances: &[f64], q: Vec3, inward: bool) -> bool {
        let way = if inward { 1.0 } else { -1.0 };
        let farthest = distances.iter().fold(0.0f64, |m, d| m.max(-d * way));
        let near = distance_to_surface(base, index, q) + if self.fitted.is_empty() { 3.0 } else { 5.0 } * farthest;
        if self.fitted.iter().any(|&f| index.face_box(f).inflated(near).contains(q)) {
            return false;
        }
        let beside: Vec<usize> = (0..self.smooth.len()).filter(|&i| base.edges[self.smooth[i].0].curve.closest(q, base.edges[self.smooth[i].0].t0, base.edges[self.smooth[i].0].t1).1 < near).collect();
        let Some(divides) = beside.iter().map(|&i| self.smooth[i].1).collect::<Option<Vec<Divide>>>() else { return false };
        let reaching: Vec<usize> = (0..base.faces.len()).filter(|&f| !self.fitted.contains(&f) && out_of(base, f, q) * way >= distances[f] * way - 1e-5).collect();
        let key = (reaching, beside, divides.iter().map(|d| d.past(q)).collect::<Vec<bool>>());
        if let Some(known) = self.known.get(&key) {
            return *known;
        }
        let alone = !self.fitted.is_empty();
        let everywhere = (self.outside.len(), self.inside.len());
        if alone || !divides.is_empty() {
            // What's between the divides of a small round is easily missed by places all over the part.
            let mut rng = crate::math::Rng::new(1);
            let around: Vec<Vec3> = (0..4000).map(|_| q + v3(rng.range(-near, near), rng.range(-near, near), rng.range(-near, near))).collect();
            self.add(base, index, around);
        }
        type Sides = std::collections::BTreeSet<(Vec<bool>, Vec<bool>)>;
        let sides = |places: &[(Vec3, Vec<f64>)], clear: f64| -> Sides { places.iter().map(|(p, out)| (divides.iter().map(|d| d.past(*p)).collect(), key.0.iter().map(|&f| out[f] * way > clear).collect())).collect() };
        let (hollow, full) = if inward { (&self.outside, &self.inside) } else { (&self.inside, &self.outside) };
        let (hollow, full) = (sides(hollow, 0.0), sides(full, 1e-3 * farthest));
        // A piece that ends at a divide has its walls on its own side, so one all on the other side from the place would have to
        // go on past it.
        let none = hollow.iter().all(|x| full.iter().any(|y| x.0.iter().zip(&y.0).zip(&key.2).all(|((x, y), q)| x == y || x != q) && x.1.iter().zip(&y.1).all(|(x, y)| *y || !*x)));
        self.outside.truncate(everywhere.0);
        self.inside.truncate(everywhere.1);
        if !alone {
            self.known.insert(key, none);
        }
        none
    }
}

/// Whether how far out a place is from a surface can be told all over, not only near the face that's on it.
fn known_all_over(surface: &Surface) -> bool {
    match surface {
        Surface::Plane(_) | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } => true,
        Surface::Torus { major, minor, .. } => major > minor,
        _ => false,
    }
}

/// How far a place is out from a face's surface, less than nothing on the material's side.
fn out_of(body: &Body, f: usize, p: Vec3) -> f64 {
    let face = &body.faces[f];
    face.surface.sdf(p) * if face.flipped { -1.0 } else { 1.0 }
}

/// Where the two faces of an edge meet once they've moved, straight across it from this place, if they do.
fn where_moved_faces_meet(body: &Body, faces: [usize; 2], distances: [f64; 2], p: Vec3, along: Vec3) -> Option<Vec3> {
    let reach = [0, 1].map(|i| distances[i].abs().max(body.faces[faces[i]].surface.sdf(p).abs())).into_iter().fold(0.0, f64::max);
    let mut q = p;
    for _ in 0..30 {
        let [a, b] = [0, 1].map(|i| {
            let face = &body.faces[faces[i]];
            let on = face.surface.project(q);
            let normal = face.outward_normal(on);
            (normal, distances[i] - (q - on).dot(normal))
        });
        if a.1.abs().max(b.1.abs()) < 1e-9 {
            return Some(q);
        }
        // Across the edge, by what's still missing from each of the two.
        let (u, v) = (b.0.cross(along), along.cross(a.0));
        let det = a.0.dot(u);
        if det.abs() < 1e-9 * along.norm() {
            return None;
        }
        q += (u * a.1 + v * b.1) / det;
        if !(q.dist(p) < 100.0 * reach) {
            return None;
        }
    }
    None
}

/// How far from a corner three of its faces meet once they've moved, if they do.
fn moved_corner(body: &Body, faces: [usize; 3], distances: &[f64], corner: Vec3) -> Option<f64> {
    let farthest = faces.iter().fold(0.0f64, |m, &f| m.max(distances[f].abs()));
    let mut q = corner;
    for _ in 0..30 {
        let [a, b, c] = faces.map(|f| {
            let on = body.faces[f].surface.project(q);
            let normal = body.faces[f].outward_normal(on);
            (normal, distances[f] - (q - on).dot(normal))
        });
        if a.1.abs().max(b.1.abs()).max(c.1.abs()) < 1e-9 {
            return Some(q.dist(corner));
        }
        let det = a.0.dot(b.0.cross(c.0));
        if det.abs() < 1e-9 {
            return None;
        }
        q += (b.0.cross(c.0) * a.1 + c.0.cross(a.0) * b.1 + a.0.cross(b.0) * c.1) / det;
        if !(q.dist(corner) < 100.0 * farthest) {
            return None;
        }
    }
    None
}

/// Whether some faces move out and some in.
fn both_ways(distances: &[f64]) -> bool {
    distances.iter().any(|d| *d > 0.0) && distances.iter().any(|d| *d < 0.0)
}

/// That a result is nowhere nearer a part's surface than this.
fn stays_clear(base: &Body, result: &Body, reach: f64) -> Result<()> {
    let Ok(mesh) = crate::tess::tessellate(result, &crate::tess::TessParams::draft_for_size(result.aabb().diagonal())) else {
        return Ok(());
    };
    let index = Index::new(base);
    let stride = (mesh.positions.len() / 400).max(1);
    for q in mesh.positions.iter().step_by(stride) {
        if distance_to_surface(base, &index, *q) < reach - 1e-5 {
            return Err(refuse(format!("taking it apart left part of the result too near ({:.3}, {:.3}, {:.3})", q.x, q.y, q.z)));
        }
    }
    Ok(())
}

/// Each face's surface, moved, where it can be.
fn moved_faces(body: &Body, distance: &dyn Fn(usize) -> f64) -> Vec<Result<Surface>> {
    let cut = body.faces.iter().any(|f| f.tag.feature == necks::CUT);
    let one = |(i, f): (usize, &crate::topo::Face)| {
        let d = distance(i);
        let reach = if matches!(f.surface, Surface::Extruded { .. } | Surface::Revolved { .. }) { boundary_samples(body, i) } else { Vec::new() };
        let by = if f.flipped { -d } else { d };
        let whole = moved_surface(&f.surface, by, &reach);
        // What's been cut out of a neck may be all of a free-form face that folds, moved.
        if cut && whole.is_err() { moved_where_it_is(body, i, by).or(whole) } else { whole }
    };
    body.faces.iter().enumerate().map(one).collect()
}

/// One way through, moving faces where they are, which is exact and keeps the most names.
fn offset_directly(body: &Body, distances: &[f64], check: bool) -> std::result::Result<Body, Stopped> {
    // Moving out closes up what's concave, and moving in closes up what's convex.
    let closes = |f: usize, convex: bool| convex == (distances[f] < 0.0);
    let went = std::cell::RefCell::new(Vec::new());
    let done = surviving(
        body,
        &mut |current: &Body, from: &[usize]| {
            let distance = |f: usize| distances[from[f]];
            let mut moved = moved_faces(current, &distance);
            // Where a neck was cut out, its walls meet in front of the cut.
            let closed = necks::close(current, &distance, &mut moved);
            let (mut gone, mut first) = (Vec::new(), None);
            let mut surfaces: Vec<Option<Surface>> = Vec::with_capacity(moved.len());
            for (i, s) in moved.into_iter().enumerate() {
                match s {
                    Ok(s) => surfaces.push(Some(s)),
                    Err(why) => {
                        gone.push(i);
                        first.get_or_insert_with(|| placed(why, &format!("at the {} {}", current.faces[i].surface.name(), near(middle_of(current, i)))));
                        surfaces.push(None);
                    }
                }
            }
            if let Some(why) = first {
                return Err(Stuck { faces: gone, ..Stuck::from(why) });
            }
            let mut surfaces: Vec<Surface> = surfaces.into_iter().flatten().collect();
            let none = Given::default();
            let every: Vec<usize> = (0..current.faces.len()).collect();
            let (now, given, of) = match &closed {
                Some(c) => {
                    surfaces = c.faces.iter().map(|&f| surfaces[f].clone()).collect();
                    (&c.body, &c.given, &c.faces)
                }
                None => (current, &none, &every),
            };
            let distance_now = |f: usize| distance(of[f]);
            let uses = now.edge_uses();
            let map = |e: usize, p: Vec3| -> Result<Vec3> {
                let (f, g) = (uses[e][0].0, uses[e][1].0);
                if (distance_now(f) - distance_now(g)).abs() > TOL {
                    return Err(refuse("two faces that meet smoothly can't move by different distances".to_string()));
                }
                Ok(p + now.faces[f].outward_normal(p) * distance_now(f))
            };
            let done = with_surfaces(now, &surfaces, &map, Some(&distance_now), given).map_err(|stuck| match &closed {
                Some(c) => Stuck {
                    why: stuck.why,
                    faces: stuck.faces.iter().map(|&f| c.faces[f]).collect(),
                    edges: stuck.edges.iter().filter_map(|&e| c.edges[e]).collect(),
                    at: stuck.at.iter().map(|&f| c.faces[f]).collect(),
                },
                None => stuck,
            })?;
            // A cut is no wall, and nothing has to be clear of it.
            walls_clear(current, &done, of, &|f| if current.faces[f].tag.feature == necks::CUT { 0.0 } else { distance(f) })?;
            meshes_closed(&done).map_err(|stopped| Stopped { at: stopped.at.map(|at| at.iter().map(|&f| of[f]).collect()), ..stopped })?;
            if check {
                crosses_nowhere(&done)?;
            }
            Ok(done)
        },
        &closes,
        &|result: &Body, f: usize, points: &[Vec3]| {
            went.borrow_mut().push(f);
            redundant(result, distances[f], points)
        },
    )?;
    // A face that went may have left a gap where some of it should still be, as well as standing in the way: a cone on a
    // block, whose narrow end goes, was taken off whole.
    let went = went.into_inner();
    if !went.is_empty() && check {
        just_as_far(body, &done, distances).map_err(|stopped| Stopped { at: stopped.at.map(|at| at.into_iter().chain(went).collect()), ..stopped })?;
    }
    Ok(done)
}

/// Moves every face outward by `distance`, or inward if negative.
pub fn offset(body: &Body, distance: f64) -> Result<Body> {
    if distance.abs() < MIN_FEATURE {
        return Err(refuse(format!("an offset of {distance} is too small")));
    }
    offset_faces(body, &vec![distance; body.faces.len()])
}

/// Where an open face runs smoothly into one that stays, as a flat face does into a fillet along its rim.
fn rounded_into_open(body: &Body, open: &[usize]) -> Option<Vec3> {
    let uses = body.edge_uses();
    (0..body.edges.len()).find_map(|e| {
        let [a, b] = uses[e].as_slice() else { return None };
        let p = body.edges[e].eval_mid();
        let (m, n) = (body.faces[a.0].outward_normal(p), body.faces[b.0].outward_normal(p));
        (open.contains(&a.0) != open.contains(&b.0) && m.dot(n) > 0.0 && m.cross(n).norm() < 1e-4).then_some(p)
    })
}

/// The open faces that meet one that stays at an inside corner, as the top of a foot does the side of an upright on it.
fn walled_open(body: &Body, open: &[usize]) -> Vec<usize> {
    let uses = body.edge_uses();
    let mut out = Vec::new();
    for (e, used) in uses.iter().enumerate() {
        let [a, b] = used.as_slice() else { continue };
        let (f, stays) = if open.contains(&a.0) { (a.0, b.0) } else { (b.0, a.0) };
        if open.contains(&f) && !open.contains(&stays) && !out.contains(&f) && edge_kind(body, &uses, e) == Some(false) {
            out.push(f);
        }
    }
    out
}

/// A place where a cavity comes too near the outside because it carries on, level with an open face that stays where it is, into
/// the foot of a step beside that face. The step's own side stands on the open face and has the wall behind it. What's at the
/// step's other end, less than a wall's thickness on, is only as far from the cavity as the step is high.
fn thin_beside_a_step(body: &Body, open: &[usize], walled: &[usize], inner: &Body, thickness: f64) -> Option<Vec3> {
    if walled.is_empty() {
        return None;
    }
    let (index, cavity, uses) = (Index::new(body), Index::new(inner), body.edge_uses());
    let boxes: Vec<Aabb> = (0..body.faces.len()).map(|f| body.face_aabb(f).inflated(thickness)).collect();
    walled.iter().find_map(|&f| {
        let beside = |g: usize| uses.iter().any(|u| u.iter().any(|a| a.0 == f) && u.iter().any(|a| a.0 == g));
        let others: Vec<usize> = (0..body.faces.len()).filter(|g| !open.contains(g) && !beside(*g)).collect();
        let too_near = |q: Vec3| {
            others.iter().any(|&g| {
                let face = &body.faces[g];
                let on = face.surface.project(q);
                boxes[g].contains(q) && on.dist(q) < thickness - 1e-5 && (q - on).dot(face.outward_normal(on)) < 0.0 && index.locate_on_face(g, on, 1e-6) == FaceLoc::Inside
            })
        };
        let level = |m: &usize| inner.faces[*m].tag == body.faces[f].tag;
        (0..inner.faces.len()).filter(level).flat_map(|m| samples_across(inner, &cavity, m).into_iter().chain(just_inside(inner, m, thickness)).map(move |q| (m, q))).find_map(|(m, q)| {
            let under = cavity.locate_on_face(m, q, 1e-6) == FaceLoc::Inside && index.locate_on_face(f, q, 1e-6) == FaceLoc::Outside && index.locate_in_body(q) == BodyLoc::Inside;
            (under && too_near(q) && square_around(&[(body, &index), (inner, &cavity)], q, thickness)).then_some(q)
        })
    })
}

/// Hollows a body to walls of `thickness`, inward from every face, leaving the listed faces open.
/// Inner faces are named for feature `feature`, with the slot of the face they follow.
pub fn shell(body: &Body, open: &[usize], thickness: f64, feature: u32) -> Result<Body> {
    // Only once it's refused, so that every shell that can be made at once is made the same way as ever.
    shell_at_once(body, open, thickness, feature).or_else(|why| {
        // Then each opening is cut, and if one of them can't be, only those that a round runs smoothly into.
        let rounded: Vec<usize> = open.iter().copied().filter(|&f| rounded_into_open(body, &[f]).is_some()).collect();
        let both = !rounded.is_empty() && rounded.len() < open.len();
        let cut = |these: &[usize]| shell_cut_open(body, open, these, thickness, feature);
        cut(open).or_else(|second| if both { cut(&rounded) } else { Err(second) }).map_err(|_| why)
    })
}

/// A shell made in two goes: hollowed with no face open, and then each opening cut down into the hollow. That way no face has
/// to move differently from one it meets smoothly, as the open face and a round at its rim would. The opening ends where the
/// walls' inner sides come up to it. Along a rim where the open face runs smoothly into one that stays there's no such place,
/// and it ends as far in from the rim as the walls are thick, which leaves all of the round as thick as that.
/// Only the faces in `cut` are opened that way. The hollow goes out through the other open ones from the start.
fn shell_cut_open(body: &Body, open: &[usize], cut: &[usize], thickness: f64, feature: u32) -> Result<Body> {
    body.needs_solid("a shell")?;
    if !(thickness >= MIN_FEATURE) || open.is_empty() || open.iter().any(|&f| f >= body.faces.len()) {
        return Err(refuse("there's nothing to cut open".into()));
    }
    let uses = body.edge_uses();
    let through: Vec<usize> = open.iter().copied().filter(|f| !cut.contains(f)).collect();
    let mut inner = hollow(body, &through, thickness)?;
    for f in &mut inner.faces {
        if f.origin.between.is_empty() {
            f.origin.between = vec![f.tag];
        }
    }
    for &f in cut {
        inner = union(&inner, &opening(body, &uses, open, f, thickness)?)?;
    }
    no_ledge_past(body, open, &inner, thickness)?;
    for f in &mut inner.faces {
        f.tag.feature = feature;
    }
    let result = subtract(body, &inner)?;
    let quick = !body.faces.iter().any(|f| matches!(f.surface, Surface::Free { .. } | Surface::Extruded { .. } | Surface::Revolved { .. }));
    if quick {
        let volume = |b: &Body| crate::mass::mass_properties(b).volume;
        let (whole, cavity, left) = (volume(body), volume(&inner), volume(&result));
        if (whole - cavity - left).abs() > 1e-6 * whole.abs().max(1.0) {
            return Err(Error::Internal(format!("the shell's volume doesn't add up: {whole} - {cavity} isn't {left}")));
        }
    }
    Ok(result)
}

/// What's cut out of a wall where an open face was: from that face, down by the thickness. Beside a round it goes straight down,
/// and beside any other face it's as far from that as the walls are thick.
fn opening(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], open: &[usize], f: usize, thickness: f64) -> Result<Body> {
    let face = &body.faces[f];
    let Surface::Plane(_) = face.surface else {
        return Err(refuse("an opening that isn't flat can't be cut".into()));
    };
    let mut cut = crate::thicken::thicken(body, &[f], -thickness, 0)?;
    // Its near side and its far side, and then a wall for each edge round it, in the loops' order.
    let mut moves = vec![0.0, 0.0];
    let mut names = vec![(face.tag, vec![face.tag]); 2];
    let (mut stood_on, mut walls, mut square) = (Vec::new(), Vec::new(), true);
    for c in face.loops.iter().flatten() {
        let [a, b] = uses[c.edge].as_slice() else {
            return Err(refuse("an open face has an edge that isn't between two faces".into()));
        };
        let g = if a.0 == f { b.0 } else { a.0 };
        let kind = edge_kind(body, uses, c.edge);
        let edge = &body.edges[c.edge];
        square &= kind.is_none() || (0..=8).all(|k| {
            let p = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 8.0);
            face.outward_normal(p).dot(body.faces[g].outward_normal(p)).abs() < 1e-7
        });
        walls.push((g, kind));
        if kind == Some(false) {
            stood_on.push(g);
        }
        moves.push(match kind {
            Some(false) => thickness,
            _ if open.contains(&g) => 0.0,
            _ => -thickness,
        });
        // As the wall's own inner side is named, which it carries on. Beside a round it's a face of its own. One fillet's
        // rounds all have one tag, and are told apart by what they're between, so that goes into its name as well.
        let beside = &body.faces[g];
        let own = if beside.origin.between.is_empty() { vec![beside.tag] } else { beside.origin.between.clone() };
        let mut between = own;
        if kind.is_none() {
            between.extend([face.tag, beside.tag]);
            between.sort_unstable();
            between.dedup();
        }
        names.push((beside.tag, between));
    }
    if moves.len() != cut.faces.len() {
        return Err(Error::Internal("an opening's walls aren't one for each of its edges".into()));
    }
    // Faces can go along the way, so what each follows is told by its slot.
    for (k, face) in cut.faces.iter_mut().enumerate() {
        face.tag = FaceTag { feature: 0, slot: k as u32 };
    }
    let mut cut = if square { offset_faces(&cut, &moves)? } else { leaning(body, open, &cut, &walls, &moves, thickness)? };
    for face in &mut cut.faces {
        let (tag, between) = names[face.tag.slot as usize].clone();
        face.tag = tag;
        face.origin = FaceOrigin { copies: Vec::new(), between, also: Vec::new() };
    }
    // Straight down can come too near a face that isn't beside this one, as the far side of thin material is. A wall that
    // stands on the open face is meant to be cut under, so its distance is only what it is straight out from it.
    let too_near = |p: Vec3| Err(refuse(format!("walls of {thickness} don't fit round the opening: they'd be thinner {}", near(p))));
    let slack = 1e-6 * (1.0 + thickness);
    let stays: Vec<usize> = (0..body.faces.len()).filter(|g| !open.contains(g) && !stood_on.contains(g)).collect();
    if !stays.is_empty() {
        let stays = crate::sheet::sheet_from_faces(body, &stays)?;
        if let Some(n) = crate::distance::nearest(&cut, &stays, Some(thickness - slack))? {
            return too_near(n.a);
        }
    }
    let index = Index::new(body);
    let down = face.outward_normal(body.edges[face.loops[0][0].edge].eval_mid()) * -thickness;
    let mesh = tessellate(&cut, &TessParams::draft_for_size(cut.aabb().diagonal()))?;
    for t in &mesh.triangles {
        let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
        for p in [a, b, c, (a + b + c) * (1.0 / 3.0)] {
            // Not right at the opening, where such a wall's foot is.
            let depth = (p - face.surface.project(p)).dot(down) / thickness;
            let under = |g: &usize| {
                let surface = &body.faces[*g].surface;
                surface.sdf(p).abs() < thickness - slack && index.locate_on_face(*g, surface.project(p), 1e-6) == FaceLoc::Inside
            };
            if depth > slack && stood_on.iter().any(under) {
                return too_near(p);
            }
        }
    }
    Ok(cut)
}

/// An opening's cut whose walls lean as the faces beside it do: each on that face's own surface, moved in, which is where the
/// finished wall's inner side is. `walls` says which face each of the cut's walls is beside, and how the two meet there.
fn leaning(body: &Body, open: &[usize], cut: &Body, walls: &[(usize, Option<bool>)], moves: &[f64], thickness: f64) -> Result<Body> {
    let mut surfaces: Vec<Surface> = cut.faces.iter().map(|f| f.surface.clone()).collect();
    for (k, &(g, kind)) in walls.iter().enumerate() {
        let (beside, wall) = (&body.faces[g], &cut.faces[k + 2]);
        let Some(convex) = kind else {
            surfaces[k + 2] = moved_surface(&wall.surface, if wall.flipped { -moves[k + 2] } else { moves[k + 2] }, &[])?;
            continue;
        };
        if matches!(beside.surface, Surface::Free { .. } | Surface::Extruded { .. } | Surface::Revolved { .. }) {
            return Err(refuse("an opening can't be cut beside a free-form face that leans".into()));
        }
        let by = if convex && open.contains(&g) { 0.0 } else { thickness };
        let moved = moved_surface(&beside.surface, if beside.flipped { by } else { -by }, &[])?;
        // The cut's walls keep the way they face, so a plane has to have its front where the straight wall's was.
        let p = cut.edges[wall.loops[0][0].edge].eval_mid();
        surfaces[k + 2] = match moved {
            Surface::Plane(at) if at.z.dot(wall.surface.normal(p)) < 0.0 => Surface::Plane(Frame::new(at.origin, -at.z, at.x)),
            moved => moved,
        };
    }
    let uses = cut.edge_uses();
    // Where two of the walls meet smoothly, the edge between them stays at its height and goes to where both now are.
    let map = |e: usize, p: Vec3| -> Result<Vec3> {
        let (f, g) = (uses[e][0].0, uses[e][1].0);
        let way = cut.faces[f].outward_normal(p);
        let mut q = p;
        for _ in 0..50 {
            let off = surfaces[f].sdf(q);
            let steep = surfaces[f].normal(q).dot(way);
            if off.abs() < 1e-13 || steep.abs() < 0.1 {
                break;
            }
            q = q - way * (off / steep);
        }
        if surfaces[f].sdf(q).abs() > 1e-9 || surfaces[g].sdf(q).abs() > 1e-7 {
            return Err(refuse(format!("the sides of the opening don't meet smoothly any more {}", near(p))));
        }
        Ok(q)
    };
    let done = with_surfaces(cut, &surfaces, &map, None, &Given::default()).map_err(|stuck| stuck.why)?;
    validate(&done).map_err(|_| refuse("the opening's cut doesn't come out whole".into()))?;
    meshes_closed(&done)?;
    Ok(done)
}

/// Refuses a hollow with a ledge left in it where an open face's own inner side went on past that face, round an inside corner.
/// With the face open there's nothing for it to be the inner side of. Under the face itself, beside a round, it's right.
fn no_ledge_past(body: &Body, open: &[usize], inner: &Body, thickness: f64) -> Result<()> {
    let index = Index::new(body);
    for &f in open {
        let face = &body.faces[f];
        let up = face.outward_normal(body.edges[face.loops[0][0].edge].eval_mid()) * thickness;
        for g in 0..inner.faces.len() {
            // What faces the open one from inside, at the walls' thickness from it.
            let p = inner.edges[inner.faces[g].loops[0][0].edge].eval_mid();
            let level = matches!(inner.faces[g].surface, Surface::Plane(_)) && inner.faces[g].outward_normal(p).dot(up) > (1.0 - 1e-9) * thickness;
            if !level || face.surface.sdf(p + up).abs() > 1e-6 {
                continue;
            }
            let alone = crate::sheet::sheet_from_faces(inner, &[g])?;
            let mesh = tessellate(&alone, &TessParams::draft_for_size(alone.aabb().diagonal()))?;
            for t in &mesh.triangles {
                let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
                for p in [a, b, c, (a + b + c) * (1.0 / 3.0)] {
                    let above = face.surface.project(p + up);
                    // Another face can lie in the same plane, and have this for its inner side.
                    let has = |k: usize| k == f || !open.contains(&k) && body.faces[k].surface.sdf(above).abs() < 1e-6;
                    if !(0..body.faces.len()).any(|k| has(k) && index.locate_on_face(k, above, 1e-5) != FaceLoc::Outside) {
                        return Err(refuse(format!("opening it would leave a ledge {}", near(p))));
                    }
                }
            }
        }
    }
    Ok(())
}

/// The corners a body's edges run between. A part turned all the way round also has a point on its axis for each flat end that
/// goes across it. No edge runs to that, so it's nowhere on the outline, and it stays where it was when the faces move.
fn corners(body: &Body) -> impl Iterator<Item = (usize, Vec3)> + '_ {
    let mut used = vec![false; body.vertices.len()];
    for edge in &body.edges {
        used[edge.v0] = true;
        used[edge.v1] = true;
    }
    body.vertices.iter().copied().enumerate().filter(move |(v, _)| used[*v])
}

/// The shell in one go: every face moved to where the cavity's is, with the open ones moved out of the way.
fn shell_at_once(body: &Body, open: &[usize], thickness: f64, feature: u32) -> Result<Body> {
    body.needs_solid("a shell")?;
    if !(thickness >= MIN_FEATURE) {
        return Err(refuse(format!("a wall thickness of {thickness} is too small")));
    }
    if let Some(&bad) = open.iter().find(|&&f| f >= body.faces.len()) {
        return Err(refuse(format!("there is no face {bad}")));
    }
    let mut inner = hollow(body, open, thickness)?;
    for f in &mut inner.faces {
        // The slot alone can't say which face this follows, since two features can use the same slot.
        if f.origin.between.is_empty() {
            f.origin.between = vec![f.tag];
        }
        f.tag.feature = feature;
    }
    // A closed cavity's walls are all the thickness away from the outside. Seeing that on meshes takes far less than looking
    // for where every two free-form faces that near each other might meet.
    let free = body.faces.iter().any(|f| matches!(f.surface, Surface::Free { .. }));
    let result = if free && open.is_empty() && crate::distance::surfaces_apart(body, &inner, thickness).unwrap_or(false) {
        crate::boolean::subtract_apart(body, &inner)?
    } else {
        subtract(body, &inner)?
    };
    // A closed shell's volume has to add up, which is worth checking on what's quick to check. Free-form faces take
    // integrating three times over for it, and those have the Boolean's own checks behind them.
    let quick = !body.faces.iter().any(|f| matches!(f.surface, Surface::Free { .. } | Surface::Extruded { .. } | Surface::Revolved { .. }));
    if open.is_empty() && quick {
        let (whole, cavity, left) = (crate::mass::mass_properties(body).volume, crate::mass::mass_properties(&inner).volume, crate::mass::mass_properties(&result).volume);
        if (whole - cavity - left).abs() > 1e-6 * whole.abs().max(1.0) {
            return Err(Error::Internal(format!("the shell's volume doesn't add up: {whole} - {cavity} isn't {left}")));
        }
    }
    Ok(result)
}

/// What a shell takes out: the body with every face moved in, and with the open ones moved out of the way.
fn hollow(body: &Body, open: &[usize], thickness: f64) -> Result<Body> {
    // Open faces move out, so that the cavity passes cleanly through them. One that a wall stands on stays where it is, or
    // the cavity would go on up into the foot of that wall.
    let walled = walled_open(body, open);
    let distances: Vec<f64> = (0..body.faces.len()).map(|f| if walled.contains(&f) { 0.0 } else if open.contains(&f) { thickness } else { -thickness }).collect();
    let inner = offset_faces(body, &distances).map_err(|why| match (why, rounded_into_open(body, open)) {
        (Error::InvalidInput(_), None) if STRAY.with(|stray| stray.get()).is_some() => {
            let uses = body.edge_uses();
            let rounded = (0..body.edges.len()).any(|e| crate::blend::edge_is_smooth(body, &uses, e) && ssi::coincident(&body.faces[uses[e][0].0].surface, &body.faces[uses[e][1].0].surface, 1.0).is_none());
            refuse(format!(
                "walls of {thickness} don't come out right here: a piece of wall would be left standing in the hollow {}. Hollow the part before adding what overlaps there{}, or try another thickness",
                near(STRAY.with(|stray| stray.get()).unwrap_or(Vec3::ZERO)),
                if rounded { " and before rounding its edges" } else { "" }
            ))
        }
        (Error::InvalidInput(why), Some(p)) => Error::InvalidInput(format!(
            "{why}. The open face runs smoothly into a rounded one near ({:.3}, {:.3}, {:.3}), which leaves no edge for the wall to end at: shell the part first, and round that edge afterwards, by less than the wall's thickness",
            p.x, p.y, p.z
        )),
        (why, _) => why,
    })?;
    // The cavity has to be inside the part wherever it's closed. Faces can have gone along the way, so it's by name.
    let open_names: Vec<FaceTag> = open.iter().map(|&f| body.faces[f].tag).collect();
    let index = Index::new(body);
    for (v, p) in corners(&inner) {
        let touches_open = inner.faces.iter().any(|face| open_names.contains(&face.tag) && face.loops.iter().flatten().any(|c| {
            let e = &inner.edges[c.edge];
            e.v0 == v || e.v1 == v
        }));
        if !touches_open && index.locate_in_body(p) != BodyLoc::Inside {
            return Err(refuse(format!("walls of {thickness} don't fit: the cavity would reach outside the part {}", near(p))));
        }
    }
    if let Some(p) = thin_beside_a_step(body, open, &walled, &inner, thickness) {
        return Err(refuse(format!("walls of {thickness} don't fit round the opening: they'd be thinner behind the low step beside it, {}", near(p))));
    }
    Ok(inner)
}

/// Tapers faces along a pull direction: planes parallel to it tilt about their line on the neutral plane,
/// and cylinders along it become cones. A positive angle makes the part narrower going along the pull, and
/// a hole wider, so that it releases from a mould drawn that way.
pub fn draft(body: &Body, faces: &[usize], pull: Vec3, neutral: Vec3, angle: f64) -> Result<Body> {
    body.needs_solid("a draft")?;
    if !(pull.norm() > 1e-12) {
        return Err(refuse("a pull direction must have a non-zero length".to_string()));
    }
    if !(angle.abs() > 1e-9 && angle.abs() < 80f64.to_radians()) {
        return Err(refuse(format!("a draft of {:.3} degrees is out of range", angle.to_degrees())));
    }
    let pull = pull.normalized();
    for &i in faces {
        if i >= body.faces.len() {
            return Err(refuse(format!("there is no face {i}")));
        }
    }
    // A fillet touching a drafted face smoothly can't stay as it is, as its radius would have to change along it. So it
    // comes off, the draft goes ahead, and it goes back on at the same radius between the same two faces.
    let uses = body.edge_uses();
    let mut in_the_way: Vec<usize> = Vec::new();
    for &f in faces {
        for c in body.faces[f].loops.iter().flatten() {
            let [a, b] = uses[c.edge].as_slice() else { continue };
            let other = if a.0 == f { b.0 } else { a.0 };
            let g = &body.faces[other];
            if faces.contains(&other) || g.origin.between.len() != 2 || blend_radius(&g.surface).is_none() || edge_kind(body, &uses, c.edge).is_some() {
                continue;
            }
            // All of that blend.
            for (h, face) in body.faces.iter().enumerate() {
                if face.tag.feature == g.tag.feature && !faces.contains(&h) && !in_the_way.contains(&h) && blend_radius(&face.surface).is_some() {
                    in_the_way.push(h);
                }
            }
        }
    }
    if in_the_way.is_empty() {
        let from: Vec<usize> = (0..body.faces.len()).collect();
        return draft_once(body, &from, faces, pull, neutral, angle).map_err(|stuck| stuck.why);
    }
    let blends: Vec<(u32, f64, Vec<FaceTag>)> = in_the_way.iter().map(|&h| (body.faces[h].tag.feature, blend_radius(&body.faces[h].surface).unwrap_or(0.0), body.faces[h].origin.between.clone())).collect();
    let (bare, from) = delete_faces_mapped(body, &in_the_way)?;
    let drafted = draft_once(&bare, &from, faces, pull, neutral, angle).map_err(|stuck| stuck.why)?;
    let mut done = drafted;
    let mut todo = blends;
    todo.sort_by(|x, y| (x.0, x.1).partial_cmp(&(y.0, y.1)).unwrap_or(std::cmp::Ordering::Equal));
    let mut k = 0;
    while k < todo.len() {
        let (feature, radius) = (todo[k].0, todo[k].1);
        let uses = done.edge_uses();
        let pairs: Vec<&Vec<FaceTag>> = todo.iter().filter(|t| t.0 == feature && (t.1 - radius).abs() < 1e-9 && t.2.len() == 2).map(|t| &t.2).collect();
        let edges: Vec<usize> = (0..done.edges.len())
            .filter(|&e| {
                let [a, b] = uses[e].as_slice() else { return false };
                let (x, y) = (done.faces[a.0].tag, done.faces[b.0].tag);
                pairs.iter().any(|p| (p[0] == x && p[1] == y) || (p[0] == y && p[1] == x))
            })
            .collect();
        if !edges.is_empty() {
            done = crate::blend::fillet_with(&done, &edges, radius, crate::blend::BlendOptions { propagate: false }, feature)?;
        }
        while k < todo.len() && todo[k].0 == feature && (todo[k].1 - radius).abs() < 1e-9 {
            k += 1;
        }
    }
    Ok(done)
}

/// A blend's radius, if this is a surface a fillet makes with one.
pub(crate) fn blend_radius(s: &Surface) -> Option<f64> {
    match *s {
        Surface::Cylinder { radius, .. } | Surface::Sphere { radius, .. } => Some(radius),
        Surface::Torus { minor, .. } => Some(minor),
        _ => None,
    }
}

/// One try at a draft, with `from` saying which face each of these started as.
fn draft_once(body: &Body, from: &[usize], faces: &[usize], pull: Vec3, neutral: Vec3, angle: f64) -> std::result::Result<Body, Stuck> {
    let drafted: Vec<bool> = from.iter().map(|f| faces.contains(f)).collect();
    let mut surfaces: Vec<Surface> = body.faces.iter().map(|f| f.surface.clone()).collect();
    for (i, face) in body.faces.iter().enumerate() {
        if !drafted[i] {
            continue;
        }
        surfaces[i] = match face.surface {
            Surface::Plane(frame) => {
                let out = if face.flipped { -frame.z } else { frame.z };
                if out.dot(pull).abs() > 1e-9 {
                    return Err(refuse("a planar face can only be drafted if it runs along the pull direction".to_string()).into());
                }
                // On the neutral plane the face stays put: it turns about the line it meets that plane in.
                let on_neutral = frame.origin - pull * (frame.origin - neutral).dot(pull);
                let axis = pull.cross(out);
                // Going along the pull, a positive angle moves the outward-facing plane inward.
                let spin = Frame::rotation(on_neutral, axis, -angle);
                let z = spin.dir_to_world(frame.z);
                Surface::Plane(Frame::new(on_neutral, z, frame.x))
            }
            Surface::Cylinder { frame, radius } => {
                if frame.z.cross(pull).norm() > 1e-9 {
                    return Err(refuse("a cylindrical face can only be drafted along its axis".to_string()).into());
                }
                let origin = frame.origin + frame.z * (neutral - frame.origin).dot(frame.z);
                // A cone widens along its z, so a part's wall narrowing along the pull has z against it.
                let z = if face.flipped == (angle > 0.0) { pull } else { -pull };
                let half_angle = angle.abs();
                Surface::Cone { frame: Frame::new(origin, z, frame.x), radius, half_angle }
            }
            Surface::Extruded { frame, ref curve } => {
                if frame.z.cross(pull).norm() > 1e-9 {
                    return Err(refuse("a face extruded from a curve can only be drafted along the way it was extruded".to_string()).into());
                }
                let c = &curve.spline;
                let (t0, t1) = c.domain();
                let height = (neutral - frame.origin).dot(frame.z);
                let on = move |s: f64| -> Option<(Vec3, Vec3)> {
                    let q = c.eval(t0 + (t1 - t0) * s);
                    let p = frame.to_world(v3(q.x, q.y, height));
                    Some((p, face.outward_normal(p)))
                };
                let reach = boundary_samples(body, i);
                Surface::Free { frame: Frame::WORLD, patch: Arc::new(ruled_draft(&face.surface, &on, pull, neutral, angle, &reach)?) }
            }
            Surface::Revolved { frame, ref curve } => {
                if frame.z.cross(pull).norm() > 1e-9 {
                    return Err(refuse("a turned face can only be drafted along its axis".to_string()).into());
                }
                // Where its curve crosses the neutral plane, as its radius there: the drafted face is a cone through that
                // circle, over the angles the face covers.
                let height = (neutral - frame.origin).dot(frame.z);
                let c = &curve.spline;
                let (t0, t1) = c.domain();
                let along = |t: f64| c.eval(t).y - height;
                let steps = 256;
                let mut roots = Vec::new();
                for k in 0..steps {
                    let (a, b) = (t0 + (t1 - t0) * k as f64 / steps as f64, t0 + (t1 - t0) * (k + 1) as f64 / steps as f64);
                    if along(a) == 0.0 || along(a) * along(b) < 0.0 {
                        let (mut lo, mut hi) = (a, b);
                        for _ in 0..80 {
                            let m = (lo + hi) / 2.0;
                            if along(lo) * along(m) <= 0.0 {
                                hi = m;
                            } else {
                                lo = m;
                            }
                        }
                        roots.push((lo + hi) / 2.0);
                    }
                }
                if roots.len() != 1 {
                    return Err(refuse(format!("a turned face is drafted from where it crosses the neutral plane, and this one crosses it {} times", roots.len())).into());
                }
                let radius = c.eval(roots[0]).x;
                let reach = boundary_samples(body, i);
                // The angles it covers, from the middle of them, with a little to spare.
                let angle_of = |p: Vec3| {
                    let l = frame.to_local(p);
                    l.y.atan2(l.x)
                };
                let mid = {
                    let sum = reach.iter().fold(Vec3::ZERO, |m, p| m + (frame.to_local(*p) - v3(0.0, 0.0, frame.to_local(*p).z)).normalized());
                    sum.y.atan2(sum.x)
                };
                let wrap = |a: f64| (a - mid + PI).rem_euclid(TAU) - PI;
                let (lo, hi) = reach.iter().map(|p| wrap(angle_of(*p))).fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), a| (l.min(a), h.max(a)));
                let (lo, hi) = ((lo - 0.2).max(-PI + 1e-3), (hi + 0.2).min(PI - 1e-3));
                let on = move |s: f64| -> Option<(Vec3, Vec3)> {
                    let a = mid + lo + (hi - lo) * s;
                    let p = frame.to_world(v3(radius * a.cos(), radius * a.sin(), height));
                    Some((p, face.outward_normal(p)))
                };
                Surface::Free { frame: Frame::WORLD, patch: Arc::new(ruled_draft(&face.surface, &on, pull, neutral, angle, &reach)?) }
            }
            Surface::Free { frame, ref patch } => {
                // Its curve on the neutral plane, along whichever way across it crosses that plane once.
                let ((u0, u1), (v0, v1)) = patch.domain();
                let height = |u: f64, v: f64| (frame.to_world(patch.eval(u, v)) - neutral).dot(pull);
                let crossing = |along_u: bool, s: f64| -> Option<(f64, f64)> {
                    let at = |t: f64| if along_u { (u0 + (u1 - u0) * s, v0 + (v1 - v0) * t) } else { (u0 + (u1 - u0) * t, v0 + (v1 - v0) * s) };
                    let h = |t: f64| {
                        let (u, v) = at(t);
                        height(u, v)
                    };
                    let steps = 64;
                    let mut found = None;
                    for k in 0..steps {
                        let (a, b) = (k as f64 / steps as f64, (k + 1) as f64 / steps as f64);
                        if h(a) == 0.0 || h(a) * h(b) < 0.0 {
                            if found.is_some() {
                                return None;
                            }
                            let (mut lo, mut hi) = (a, b);
                            for _ in 0..80 {
                                let m = (lo + hi) / 2.0;
                                if h(lo) * h(m) <= 0.0 {
                                    hi = m;
                                } else {
                                    lo = m;
                                }
                            }
                            found = Some(at((lo + hi) / 2.0));
                        }
                    }
                    found
                };
                let along_u = (0..=16).all(|k| crossing(true, k as f64 / 16.0).is_some());
                if !along_u && !(0..=16).all(|k| crossing(false, k as f64 / 16.0).is_some()) {
                    return Err(refuse("a free-form face is drafted from where it crosses the neutral plane, once all the way across it, and this one doesn't".to_string()).into());
                }
                let on = move |s: f64| -> Option<(Vec3, Vec3)> {
                    let (u, v) = crossing(along_u, s)?;
                    let p = frame.to_world(patch.eval(u, v));
                    Some((p, face.outward_normal(p)))
                };
                let reach = boundary_samples(body, i);
                Surface::Free { frame: Frame::WORLD, patch: Arc::new(ruled_draft(&face.surface, &on, pull, neutral, angle, &reach)?) }
            }
            _ => return Err(Error::Unsupported("only planes, cylinders, extruded and turned curves and free-form faces can be drafted".into()).into()),
        };
    }
    // A smooth edge between drafted faces is a straight ruling. It keeps its point on the neutral plane and
    // tilts the way its faces do.
    let uses = body.edge_uses();
    let map = |e: usize, p: Vec3| -> Result<Vec3> {
        let (f, g) = (uses[e][0].0, uses[e][1].0);
        let (fd, gd) = (drafted[f], drafted[g]);
        if fd != gd {
            return Err(refuse("a face can't be drafted while a face it meets smoothly isn't: select them both".to_string()));
        }
        if !fd {
            return Ok(p);
        }
        let out = body.faces[f].outward_normal(p);
        let along = (p - neutral).dot(pull);
        let moved = p - out * (along * angle.tan());
        if matches!(body.edges[e].curve, Curve::Line { .. }) {
            return Ok(moved);
        }
        // A curved one, as where a turned face's two halves meet, becomes the ruling through where it crossed the neutral
        // plane: that point moved in, then onto the drafted face, which keeps it in the plane through the axis.
        match surfaces[f] {
            Surface::Free { .. } => Ok(surfaces[f].project(moved)),
            _ => Err(Error::Unsupported("a curved smooth edge between drafted faces must be on a free-form, extruded or turned face".into())),
        }
    };
    let done = with_surfaces(body, &surfaces, &map, None, &Given::default())?;
    meshes_closed(&done)?;
    Ok(done)
}

/// A drafted face's new surface: the ruled surface through its curve on the neutral plane, each ruling leaning in from
/// the pull by the draft angle, against the face's outward normal there, so that a point `h` along the pull from the
/// neutral plane moves in by `h tan(angle)`, as on a drafted plane. `on` gives the curve's point and the face's outward
/// normal there for a share of the way along it. That's exact along each ruling; across, the face's normal along a
/// spline is no spline, so the two ends of the rulings are fitted, as cubics through the same parameters, more of them
/// until both are within `FIT` at every point halfway between. It covers the face's heights with as much again to spare,
/// for its edges to be found on, and its normal points the way the old surface's did.
fn ruled_draft(old: &Surface, on: &dyn Fn(f64) -> Option<(Vec3, Vec3)>, pull: Vec3, neutral: Vec3, angle: f64, reach: &[Vec3]) -> Result<Patch> {
    let lost = || refuse("the face's curve on the neutral plane couldn't be followed all the way along it".to_string());
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in reach {
        let h = (*p - neutral).dot(pull);
        lo = lo.min(h);
        hi = hi.max(h);
    }
    // Past the face, only far enough for its edges to be found on: leaning in all the way, a long reach could fold
    // where the face itself doesn't.
    let room = 0.25 * (hi - lo) + 1e-3 * (hi - lo).max(1.0);
    let (z0, z1) = (lo - room, hi + room);
    let tan = angle.tan();
    // The ruling's direction at a point of the curve, square to the pull.
    let lean = |n: Vec3| -> Option<Vec3> {
        let flat = n - pull * n.dot(pull);
        (flat.norm() > 1e-6).then(|| pull - flat.normalized() * tan)
    };
    let row = |s: f64, z: f64| -> Option<Vec3> {
        let (p, n) = on(s)?;
        Some(p + lean(n)? * z)
    };
    // Which way round, so that the normal stays as it was.
    let (p, n) = on(0.5).ok_or_else(lost)?;
    let (q, _) = on(0.5 + 1e-4).ok_or_else(lost)?;
    let reversed = (q - p).cross(pull).dot(old.normal(p)) < 0.0;
    let at = |s: f64| if reversed { 1.0 - s } else { s };
    if lean(n).is_none() {
        return Err(refuse("a face that's nearly square to the pull can't be drafted".to_string()));
    }
    let mut count = 16usize;
    loop {
        let params: Vec<f64> = (0..=count).map(|k| k as f64 / count as f64).collect();
        let (degree, knots) = crate::patch::interpolation_knots(&params);
        let solver = crate::patch::Collocation::new(&params, degree, &knots).ok_or_else(lost)?;
        let mut rows = Vec::with_capacity(2);
        for z in [z0, z1] {
            let values: Vec<crate::spline::Hom> = params.iter().map(|&s| row(at(s), z).map(|p| crate::spline::Hom::of(p, 1.0))).collect::<Option<_>>().ok_or_else(lost)?;
            let controls: Vec<Vec3> = solver.solve(&values).iter().map(|h| h.point()).collect();
            rows.push(Spline::new(degree, knots.clone(), controls, vec![1.0; params.len()])?);
        }
        let worst = (0..count)
            .flat_map(|k| [(k, z0, 0), (k, z1, 1)])
            .map(|(k, z, r)| {
                let s = (k as f64 + 0.5) / count as f64;
                row(at(s), z).map_or(f64::INFINITY, |want| rows[r].eval(s).dist(want))
            })
            .fold(0.0f64, f64::max);
        if worst <= crate::rolling::FIT {
            let n = rows[0].points().len();
            let mut points = Vec::with_capacity(2 * n);
            for i in 0..n {
                points.push(rows[0].points()[i]);
                points.push(rows[1].points()[i]);
            }
            return Patch::new((degree, 1), (knots, vec![z0, z0, z1, z1]), (n, 2), points, vec![1.0; 2 * n]);
        }
        if count >= 4096 {
            return Err(refuse(format!("the drafted face couldn't be fitted within {:e}: it comes to {worst:e}", crate::rolling::FIT)));
        }
        count *= 2;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Blocks with boxes and discs put on them and cut out of them, some with their uprights rounded, and one or two flat faces to
    /// open: hollowed closed and then cut open, they come to the same as in one go where both can be done, and where they
    /// don't, or only this can, what's cut open is right by distances.
    #[test]
    fn a_shell_cut_open_is_the_one_made_at_once() {
        use crate::build::{box_solid, cone_frustum, cylinder};
        let volume = |b: &Body| crate::mass::mass_properties(b).volume;
        let cases = std::env::var("SHELL_CASES").ok().and_then(|n| n.parse().ok()).unwrap_or(60);
        let (mut both, mut only_cut, mut only_at_once, mut neither, mut differ, mut wrong) = (0, 0, 0, 0, 0, Vec::new());
        for case in 0..cases {
            let mut rng = Rng::new(7700 + case);
            let mut b = box_solid(&Frame::WORLD, 60.0, 40.0, 8.0, 1).unwrap();
            for k in 0..1 + rng.range(0.0, 3.0) as u32 {
                let f = Frame { origin: v3(rng.range(-4.0, 50.0), rng.range(-4.0, 32.0), rng.range(0.0, 5.0)), ..Frame::WORLD };
                let tool = match rng.range(0.0, 4.0) as usize {
                    0 | 1 => box_solid(&f, rng.range(5.0, 25.0), rng.range(5.0, 20.0), rng.range(6.0, 30.0), 2 + k),
                    2 => cylinder(&f, rng.range(4.0, 10.0), rng.range(6.0, 30.0), 2 + k),
                    _ => cone_frustum(&f, rng.range(6.0, 10.0), rng.range(4.0, 10.0), rng.range(8.0, 30.0), 2 + k),
                }
                .unwrap();
                let made = if rng.range(0.0, 4.0) < 1.0 { subtract(&b, &tool) } else { union(&b, &tool) };
                if let Some(made) = made.ok().filter(|x| x.solid_count() == 1) {
                    b = made;
                }
            }
            if rng.range(0.0, 3.0) < 1.0 {
                let up: Vec<usize> = (0..b.edges.len()).filter(|&e| (b.vertices[b.edges[e].v0] - b.vertices[b.edges[e].v1]).z.abs() > 4.0).collect();
                let r = rng.range(1.0, 4.0);
                if let Some(made) = (!up.is_empty()).then(|| crate::blend::fillet(&b, &up, r, 8).ok()).flatten() {
                    b = made;
                }
            }
            let flat: Vec<usize> = (0..b.faces.len()).filter(|&f| matches!(b.faces[f].surface, Surface::Plane(_))).collect();
            let mut open = vec![flat[rng.range(0.0, flat.len() as f64) as usize]];
            if rng.range(0.0, 3.0) < 1.0 {
                let g = flat[rng.range(0.0, flat.len() as f64) as usize];
                if g != open[0] {
                    open.push(g);
                }
            }
            let t = rng.range(0.6, 2.2);
            let (one, two) = (shell_at_once(&b, &open, t, 9), shell_cut_open(&b, &open, &open, t, 9));
            // A wrong wall that both ways share is only refused among flat faces square to each other, so other parts are held to
            // distances only where cutting open made something else. One made alike both ways only has to be looked at once.
            let square = b.faces.iter().all(|f| matches!(f.surface, Surface::Plane(_)));
            let made = match (one, two) {
                (Ok(x), Ok(y)) => {
                    both += 1;
                    if (volume(&x) - volume(&y)).abs() <= 1e-6 * volume(&x) && x.faces.len() == y.faces.len() {
                        if square { vec![x] } else { vec![] }
                    } else {
                        differ += 1;
                        if square { vec![x, y] } else { vec![y] }
                    }
                }
                (Err(_), Ok(y)) => {
                    only_cut += 1;
                    vec![y]
                }
                (Ok(x), Err(_)) => {
                    only_at_once += 1;
                    if square { vec![x] } else { vec![] }
                }
                (Err(_), Err(_)) => {
                    neither += 1;
                    continue;
                }
            };
            for y in &made {
                validate(y).unwrap();
            }
            // Both ways can be wrong alike, so each is held to distances: solid wherever a face that stays is nearer than the walls are
            // thick, straight out from the face, and hollow where nothing of them is. Two places are solid
            // a little farther, up to the thickness times the root of three at a corner: round an edge that goes in, where the
            // inner sides go on flat to where they meet, and at an opening's rim, where they go on flat up to it, and the lip
            // beside a round is cut square. A wall standing on an opening is cut under, so that one doesn't count just below it.
            let uses = b.edge_uses();
            let stays = |f: &usize| !open.contains(f);
            let farther: Vec<usize> = (0..b.edges.len())
                .filter(|&e| match edge_kind(&b, &uses, e) {
                    Some(false) => true,
                    _ => uses[e].iter().any(|u| !stays(&u.0)),
                })
                .collect();
            let stands: Vec<(usize, usize)> = (0..b.edges.len())
                .filter(|&e| edge_kind(&b, &uses, e) == Some(false))
                .flat_map(|e| [(uses[e][0].0, uses[e][1].0), (uses[e][1].0, uses[e][0].0)])
                .filter(|(g, o)| stays(g) && !stays(o))
                .collect();
            let rims: Vec<usize> = (0..b.faces.len()).filter(stays).flat_map(|f| b.faces[f].loops.iter().flatten().map(|c| c.edge)).collect();
            let (index, around) = (Index::new(&b), b.aabb());
            let left: Vec<Index> = made.iter().map(Index::new).collect();
            let size = around.max - around.min;
            for _ in 0..4000 {
                let p = around.min + v3(size.x * rng.range(0.0, 1.0), size.y * rng.range(0.0, 1.0), size.z * rng.range(0.0, 1.0));
                if index.locate_in_body(p) != BodyLoc::Inside {
                    continue;
                }
                let under = |g: usize| {
                    stands.iter().any(|&(h, o)| {
                        let q = b.faces[o].surface.project(p);
                        let depth = (q - p).dot(b.faces[o].outward_normal(q));
                        h == g && depth > 0.0 && depth < t + 1e-6
                    })
                };
                let straight = (0..b.faces.len()).filter(stays).filter_map(|f| {
                    let q = b.faces[f].surface.project(p);
                    (index.locate_on_face(f, q, 1e-6) != FaceLoc::Outside).then(|| (f, q.dist(p)))
                });
                let straight: Vec<(usize, f64)> = straight.collect();
                let nearest = |list: &mut dyn Iterator<Item = &(usize, f64)>| list.map(|x| x.1).fold(f64::INFINITY, f64::min);
                let (any, meant) = (nearest(&mut straight.iter()), nearest(&mut straight.iter().filter(|x| !under(x.0))));
                let to = |e: usize| b.edges[e].curve.closest(p, b.edges[e].t0, b.edges[e].t1).1;
                let any = rims.iter().map(|&e| to(e)).fold(any, f64::min);
                let is_solid = |left: &Index| left.locate_in_body(p) == BodyLoc::Inside;
                let (must, may) = (meant < t - 1e-6, any <= t + 1e-6 || farther.iter().any(|&e| to(e) < 1.8 * t));
                if must && !left.iter().all(is_solid) || !may && left.iter().any(is_solid) {
                    wrong.push(format!("case {case}, walls of {t}: {any} from a wall, should be solid {must}, at {p:?}"));
                    break;
                }
            }
        }
        println!("both {both}, differing {differ}, only cut open {only_cut}, only at once {only_at_once}, neither {neither}");
        assert!(wrong.is_empty(), "{wrong:#?}");
        assert!(both > 20 && only_cut > 0 && differ * 50 <= both, "both {both}, only cut open {only_cut}");
    }

    /// Boxes put together or taken away one after another, and where the result is solid.
    struct Boxes(Vec<(Vec3, Vec3, bool)>);

    impl Boxes {
        fn random(rng: &mut Rng) -> (Boxes, Body) {
            let mut boxes = Boxes(vec![(Vec3::ZERO, v3(60.0, 40.0, 8.0), true)]);
            let mut b = crate::build::box_solid(&Frame::WORLD, 60.0, 40.0, 8.0, 1).unwrap();
            for k in 0..2 + rng.range(0.0, 2.0) as u32 {
                let at = v3(rng.range(-4.0, 50.0), rng.range(-4.0, 32.0), rng.range(0.0, 5.0));
                let size = v3(rng.range(5.0, 25.0), rng.range(5.0, 20.0), rng.range(6.0, 30.0));
                let adds = rng.range(0.0, 4.0) > 1.0;
                let tool = crate::build::box_solid(&Frame { origin: at, ..Frame::WORLD }, size.x, size.y, size.z, 2 + k).unwrap();
                let made = if adds { union(&b, &tool) } else { subtract(&b, &tool) };
                if let Some(made) = made.ok().filter(|x| x.solid_count() == 1) {
                    b = made;
                    boxes.0.push((at, at + size, adds));
                }
            }
            (boxes, b)
        }

        fn solid(&self, p: Vec3) -> bool {
            let within = |b: &&(Vec3, Vec3, bool)| (p - b.0).x.min((p - b.0).y).min((p - b.0).z) > 0.0 && (b.1 - p).x.min((b.1 - p).y).min((b.1 - p).z) > 0.0;
            self.0.iter().rev().find(within).is_some_and(|b| b.2)
        }

        /// The volume of the places a cube reaching `t` to every side fits in around, which is what's left of upright boxes when
        /// each of their faces moves in by `t`. With its middle under an open side, the cube can stick out through it. That's an
        /// axis, where along it the side is, and which way it faces.
        fn left_by_a_cube(&self, t: f64, open: Option<(usize, f64, f64)>) -> f64 {
            const FAR: f64 = 5.0;
            let through = |p: Vec3| {
                open.is_some_and(|(axis, at, out)| {
                    let along = [Vec3::X, Vec3::Y, Vec3::Z][axis];
                    let past = (p.dot(along) - at) * out;
                    let on = p - along * (past * out);
                    past > 0.0 && past < FAR && self.solid(on - along * (1e-6 * out)) && !self.solid(on + along * (1e-6 * out))
                })
            };
            let lines = |shifts: &[f64]| -> [Vec<f64>; 3] {
                [0, 1, 2].map(|axis| {
                    let of = |p: Vec3| [p.x, p.y, p.z][axis];
                    let mut all: Vec<f64> = self.0.iter().flat_map(|b| [of(b.0), of(b.1)]).chain(open.filter(|o| o.0 == axis).map(|o| o.1 + o.2 * FAR)).flat_map(|x| shifts.iter().map(move |s| x + s)).collect();
                    all.sort_by(f64::total_cmp);
                    all.dedup();
                    all
                })
            };
            let middles = |l: &[f64]| -> Vec<f64> { l.windows(2).map(|w| (w[0] + w[1]) / 2.0).collect() };
            let cells = lines(&[0.0]).map(|l| (middles(&l), l));
            // Whether each cell between the boxes' own sides is solid, and past them all nothing is.
            let (nx, ny, nz) = (cells[0].0.len(), cells[1].0.len(), cells[2].0.len());
            let cell = |i: usize| v3(cells[0].0[i / (ny * nz)], cells[1].0[i / nz % ny], cells[2].0[i % nz]);
            let full: Vec<bool> = (0..nx * ny * nz).map(|i| self.solid(cell(i))).collect();
            let with_open: Vec<bool> = (0..nx * ny * nz).map(|i| full[i] || through(cell(i))).collect();
            let reached = |axis: usize, c: f64| {
                let l = &cells[axis].1;
                (c - t > l[0] && c + t < l[l.len() - 1]).then(|| (l.partition_point(|x| *x <= c - t) - 1)..l.partition_point(|x| *x < c + t))
            };
            let fine = lines(&[-t, 0.0, t]);
            let spans = [0, 1, 2].map(|axis| fine[axis].windows(2).filter_map(|w| {
                let c = (w[0] + w[1]) / 2.0;
                Some((reached(axis, c)?, w[1] - w[0], c))
            }).collect::<Vec<_>>());
            let mut sum = 0.0;
            for (x, dx, cx) in &spans[0] {
                for (y, dy, cy) in &spans[1] {
                    for (z, dz, cz) in &spans[2] {
                        let middle = v3(*cx, *cy, *cz);
                        let under = open.is_some_and(|(axis, at, out)| (middle.dot([Vec3::X, Vec3::Y, Vec3::Z][axis]) - at) * out < 0.0);
                        let free = if under { &with_open } else { &full };
                        if x.clone().all(|i| y.clone().all(|j| z.clone().all(|k| free[(i * ny + j) * nz + k]))) && self.solid(middle) {
                            sum += dx * dy * dz;
                        }
                    }
                }
            }
            sum
        }

        /// The volume of the places a cube reaching `t` to every side touches them from, which is upright boxes with each of their
        /// faces moved out by `t`. Seen from outside, that's all around them moved in.
        fn grown_by_a_cube(&self, t: f64) -> f64 {
            let (low, high) = self.0.iter().fold((self.0[0].0, self.0[0].1), |(a, b), x| (a.min(x.0), b.max(x.1)));
            let all = |d: f64| v3(d, d, d);
            let (low, high) = (low - all(10.0), high + all(10.0));
            let around = std::iter::once((low, high, true)).chain(self.0.iter().map(|b| (b.0, b.1, !b.2))).collect();
            let size = high - low - all(2.0 * t);
            size.x * size.y * size.z - Boxes(around).left_by_a_cube(t, None)
        }

        /// A place in the room a shell of these has where the outside is less than `t` away straight along an axis, other than
        /// out through the open side.
        fn thin(&self, t: f64, (axis, at, out): (usize, f64, f64), room: impl Fn(Vec3) -> bool) -> Option<Vec3> {
            let axes = [Vec3::X, Vec3::Y, Vec3::Z];
            let sides = axes.map(|a| self.0.iter().flat_map(|b| [b.0.dot(a), b.1.dot(a)]).collect::<Vec<f64>>());
            let middles = [0, 1, 2].map(|i| {
                let mut all: Vec<f64> = sides[i].iter().flat_map(|x| [x - t, *x, x + t]).collect();
                all.sort_by(f64::total_cmp);
                all.windows(2).filter(|w| w[1] - w[0] > 1e-3).map(|w| (w[0] + w[1]) / 2.0).collect::<Vec<f64>>()
            });
            let short = |p: Vec3| {
                (0..6).any(|k| {
                    let (i, way) = (k / 2, if k % 2 == 0 { 1.0 } else { -1.0 });
                    let far = |x: &f64| (x - p.dot(axes[i])) * way;
                    let first = sides[i].iter().filter(|x| far(x) > 0.0 && far(x) < t - 1e-9 && !self.solid(p + axes[i] * (way * (far(x) + 1e-6)))).min_by(|a, b| far(a).total_cmp(&far(b)));
                    first.is_some_and(|x| !(i == axis && way == out && (x - at).abs() < 1e-9))
                })
            };
            let all = middles[0].iter().flat_map(|x| middles[1].iter().flat_map(|y| middles[2].iter().map(|z| v3(*x, *y, *z))).collect::<Vec<_>>());
            all.into_iter().find(|p| self.solid(*p) && short(*p) && room(*p))
        }
    }

    /// Parts of upright boxes moved in or out are refused or exactly what a cube leaves or makes of them. Where two boxes that
    /// overlap were taken off one after the other, a sheet used to be left standing between their rooms.
    #[test]
    fn boxes_moved_in_or_out_are_what_a_cube_makes_of_them() {
        let cases = std::env::var("BOX_CASES").ok().and_then(|n| n.parse().ok()).unwrap_or(150);
        let (mut right, mut refused, mut wrong) = (0, 0, Vec::new());
        for (case, out) in (0..cases).flat_map(|c| [(c, false), (c, true)]) {
            let mut rng = Rng::new(9100 + case);
            let (boxes, b) = Boxes::random(&mut rng);
            let t = rng.range(0.6, 2.3);
            let Ok(moved) = offset_faces(&b, &vec![if out { t } else { -t }; b.faces.len()]) else {
                refused += 1;
                continue;
            };
            let (volume, wanted) = (crate::mass::mass_properties(&moved).volume, if out { boxes.grown_by_a_cube(t) } else { boxes.left_by_a_cube(t, None) });
            if (volume - wanted).abs() > 1e-7 * wanted {
                wrong.push(format!("case {case}, moved {} by {t}: {volume} for {wanted}", if out { "out" } else { "in" }));
            }
            right += 1;
        }
        println!("{right} moved, {refused} refused, {} wrong", wrong.len());
        assert!(wrong.is_empty(), "{wrong:#?}");
        assert!(right > 2 * refused, "{right} moved, {refused} refused");
    }

    /// Two bosses whose corners end up a few hundredths of a millimetre inside each other, which no point looked at along the
    /// walls notices. What the result's volume counted twice has to be gone.
    #[test]
    fn corners_that_only_just_pass_each_other_are_noticed() {
        let mut rng = Rng::new(9100 + 7782);
        let (boxes, b) = Boxes::random(&mut rng);
        let t = rng.range(0.6, 2.3);
        let moved = offset_faces(&b, &vec![t; b.faces.len()]).unwrap();
        let (volume, wanted) = (crate::mass::mass_properties(&moved).volume, boxes.grown_by_a_cube(t));
        assert!((volume - wanted).abs() < 1e-7 * wanted, "{volume} for {wanted}");
    }

    /// The same for shells of them with one side open.
    #[test]
    fn a_shell_of_boxes_leaves_room_for_a_cube() {
        let cases = std::env::var("BOX_CASES").ok().and_then(|n| n.parse().ok()).unwrap_or(100);
        let (mut right, mut refused, mut wrong) = (0, 0, Vec::new());
        for case in 0..cases {
            let mut rng = Rng::new(5300 + case);
            let (boxes, b) = Boxes::random(&mut rng);
            let t = rng.range(0.6, 2.1);
            let f = rng.range(0.0, b.faces.len() as f64) as usize;
            let (at, out) = (b.face_aabb(f).min, b.faces[f].outward_normal(b.face_aabb(f).min));
            let axis = (0..3).find(|&i| [out.x, out.y, out.z][i].abs() > 0.5).unwrap();
            let side = (axis, [at.x, at.y, at.z][axis], [out.x, out.y, out.z][axis].signum());
            // The measure opens all that lies in the side's plane, so there may be no other face in it.
            if (0..b.faces.len()).any(|g| g != f && b.faces[g].outward_normal(b.face_aabb(g).min).dot(out) > 0.5 && (b.face_aabb(g).min - at).dot(out).abs() < 1e-6) {
                continue;
            }
            let Ok(made) = shell(&b, &[f], t, 9) else {
                refused += 1;
                continue;
            };
            right += 1;
            let index = Index::new(&made);
            if let Some(p) = boxes.thin(t, side, |p| index.locate_in_body(p) == BodyLoc::Outside) {
                wrong.push(format!("case {case}, walls of {t}: thinner near {p:?}"));
                continue;
            }
            // A step lower than the wall is thick ends the wall behind it flush with the opening, and round that end the cube
            // would run into the outside.
            let step = |g: usize| b.faces[g].outward_normal(b.face_aabb(g).min).dot(out) > 0.5 && (1e-6..t).contains(&(b.face_aabb(g).min - at).dot(out));
            let low_step = (0..b.faces.len()).any(step);
            let volume = |b: &Body| crate::mass::mass_properties(b).volume;
            let (room, wanted) = (volume(&b) - volume(&made), boxes.left_by_a_cube(t, Some(side)));
            if low_step && room > wanted {
                continue;
            }
            if (room - wanted).abs() > 1e-7 * volume(&b) {
                wrong.push(format!("case {case}, walls of {t}: room for {room}, not {wanted}"));
            }
        }
        println!("{right} made, {refused} refused, {} wrong", wrong.len());
        assert!(wrong.is_empty(), "{wrong:#?}");
        assert!(right > refused, "{right} made, {refused} refused");
    }

    /// A tall round boss that runs a little way into a plate's side. Their rooms overlap up to the thickness at which the boss's
    /// only touches the plate's. Past it there's a wall right across between them, and nothing's wrong with that.
    #[test]
    fn rooms_that_hardly_overlap_part() {
        let plate = crate::build::box_solid(&Frame::WORLD, 60.0, 40.0, 8.0, 1).unwrap();
        let boss = crate::build::cylinder(&Frame { origin: v3(-7.0, 20.0, 1.0), ..Frame::WORLD }, 9.0, 18.0, 2).unwrap();
        let part = union(&plate, &boss).unwrap();
        for thickness in [0.5, 0.9, 0.97, 1.03, 1.1, 1.6] {
            let made = shell(&part, &[], thickness, 9).unwrap_or_else(|why| panic!("walls of {thickness}: {why}"));
            let (r, off) = (9.0 - thickness, 7.0 + thickness);
            let shared = if r > off { r * r * (off / r).acos() - off * (r * r - off * off).sqrt() } else { 0.0 };
            let disc = std::f64::consts::PI * r * r * (18.0 - 2.0 * thickness) - shared * (7.0 - 2.0 * thickness);
            let room = (60.0 - 2.0 * thickness) * (40.0 - 2.0 * thickness) * (8.0 - 2.0 * thickness) + disc;
            let volume = |b: &Body| crate::mass::mass_properties(b).volume;
            let got = volume(&part) - volume(&made);
            assert!((got - room).abs() < 1e-7 * room, "walls of {thickness}: room for {got}, not {room}");
        }
    }

    /// What's refused goes by the faces at the place: a hole elsewhere in the plate changes nothing.
    #[test]
    fn a_hole_elsewhere_doesnt_let_a_wrong_wall_through() {
        use crate::build::{box_solid, cylinder};
        let at = |x, y, z| Frame { origin: v3(x, y, z), ..Frame::WORLD };
        let plate = box_solid(&Frame::WORLD, 60.0, 40.0, 8.0, 1).unwrap();
        let part = union(&plate, &box_solid(&at(48.0, 3.0, 5.0), 17.0, 7.0, 25.0, 2).unwrap()).unwrap();
        let part = union(&part, &box_solid(&at(28.0, 11.0, 3.5), 16.0, 16.0, 28.0, 3).unwrap()).unwrap();
        let drilled = subtract(&part, &cylinder(&at(8.0, 32.0, -1.0), 2.0, 10.0, 4).unwrap()).unwrap();
        for b in [part, drilled] {
            let moved = offset_faces(&b, &vec![-1.7; b.faces.len()]);
            assert!(moved.is_err(), "{} faces came out", moved.unwrap().faces.len());
        }
    }

    /// Moved out, a plate's edge closes again where a cone only just stuck out through it, as the cone doesn't get that far any
    /// more.
    #[test]
    fn an_edge_carries_on_where_a_boss_no_longer_reaches_it() {
        let part = |d: f64| {
            let plate = crate::build::box_solid(&Frame { origin: v3(-d, -d, -d), ..Frame::WORLD }, 60.0 + 2.0 * d, 40.0 + 2.0 * d, 8.0 + 2.0 * d, 1).unwrap();
            let r = |up: f64| 8.7 - 0.3 * up + d * 0.3f64.hypot(1.0);
            let cone = crate::build::cone_frustum(&Frame { origin: v3(6.3, 16.0, 0.75 - d), ..Frame::WORLD }, r(-d), r(14.8 + d), 14.8 + 2.0 * d, 2).unwrap();
            union(&plate, &cone).unwrap()
        };
        let volume = |b: &Body| crate::mass::mass_properties(b).volume;
        let before = part(0.0);
        let (moved, wanted) = (volume(&offset_faces(&before, &vec![1.03; before.faces.len()]).unwrap()), volume(&part(1.03)));
        assert!((moved - wanted).abs() < 1e-7 * wanted, "{moved} for {wanted}");
    }

    /// A plate with a round or leaning boss that starts inside it and sticks out past one side. What's outside is what's past one
    /// of the plate's sides and one of the boss's, and there's nothing both over the plate and under the boss. So no wall belongs
    /// between those two. With the side open and thick walls one used to be left there.
    #[test]
    fn a_round_boss_that_overlaps_a_plate_leaves_no_wall_between_them() {
        for (top, thickness, opened) in [(5.3, 1.5, false), (5.3, 2.04, false), (4.2, 1.5, false), (4.2, 2.04, false), (5.3, 1.5, true), (5.3, 2.04, true), (4.2, 1.5, true), (4.2, 2.04, true)] {
            let b = crate::build::box_solid(&Frame::WORLD, 60.0, 40.0, 8.0, 1).unwrap();
            let at = Frame { origin: v3(-1.4, 15.2, 4.4), ..Frame::WORLD };
            let boss = if top == 5.3 { crate::build::cylinder(&at, 5.3, 16.0, 2) } else { crate::build::cone_frustum(&at, 5.3, top, 16.0, 2) };
            let b = union(&b, &boss.unwrap()).unwrap();
            let lean = (top - 5.3) / 16.0;
            // How deep a place is below each of the sides.
            let plate = |p: Vec3| [8.0 - p.z, p.z, p.x, 60.0 - p.x, p.y, 40.0 - p.y];
            let round = |p: Vec3| [p.z - 4.4, 20.4 - p.z, (5.3 + lean * (p.z - 4.4) - (p.x + 1.4).hypot(p.y - 15.2)) / 1.0f64.hypot(lean)];
            let room = |p: Vec3| {
                let (plate, round) = (plate(p), round(p));
                (0..6).all(|i| (0..3).all(|j| (i, j) == (0, 0) || plate[i] > if opened && i == 2 { 0.0 } else { thickness } || round[j] > thickness))
            };
            let side: Vec<usize> = (0..b.faces.len()).filter(|&f| opened && b.faces[f].outward_normal(Vec3::ZERO).x < -0.99 && b.faces[f].surface.sdf(Vec3::ZERO).abs() < 1e-9).collect();
            assert_eq!(side.len(), opened as usize);
            let made = shell(&b, &side, thickness, 9);
            // With thick walls and the side open they can't be made right yet. Whatever comes out is held to the drawing.
            assert!(made.is_ok() || thickness == 2.04 && opened, "{top} at the top, walls of {thickness}, open {opened}: {:?}", made.err());
            let Ok(made) = made else { continue };
            let index = Index::new(&made);
            let mut rng = Rng::new(3);
            for k in 0..8000 {
                // Half of them all over, and half where the plate's and the boss's rooms run into each other.
                let p = if k % 2 == 0 { v3(rng.range(-7.0, 12.0), rng.range(8.0, 24.0), rng.range(0.0, 21.0)) } else { v3(rng.range(0.0, 3.0), rng.range(10.0, 20.0), rng.range(5.8, 6.6)) };
                // The wall's end at the open side is as near as this to what's under the boss.
                if opened && p.x > 0.0 && p.x.hypot((p.z - 4.4).max(0.0)) < thickness {
                    continue;
                }
                if plate(p).iter().all(|d| *d > 0.01) || round(p).iter().all(|d| *d > 0.01) {
                    let near = |d: &f64| (d - thickness).abs() < 1e-3;
                    if !plate(p).iter().any(near) && !round(p).iter().any(near) {
                        assert_eq!(index.locate_in_body(p) == BodyLoc::Outside, room(p), "{top} at the top, walls of {thickness}, open {opened}, at {p:?}");
                    }
                }
            }
        }
    }

    /// A block with a boss on it that sticks out a little past one side, and that side open. The hollow goes on level with the
    /// open side under the boss, whose own front is only as far from there as it sticks out.
    #[test]
    fn a_low_step_beside_an_opening_is_no_wall() {
        for (out, thickness, fits) in [(0.6, 1.8, false), (1.7, 1.8, false), (0.6, 0.5, true)] {
            let boxes = Boxes(vec![(Vec3::ZERO, v3(60.0, 40.0, 8.0), true), (v3(30.0, -out, 4.8), v3(50.0, 12.0, 28.0), true)]);
            let b = crate::build::box_solid(&Frame::WORLD, 60.0, 40.0, 8.0, 1).unwrap();
            let boss = crate::build::box_solid(&Frame { origin: v3(30.0, -out, 4.8), ..Frame::WORLD }, 20.0, 12.0 + out, 23.2, 2).unwrap();
            let b = union(&b, &boss).unwrap();
            let front = (0..b.faces.len()).find(|&f| b.face_aabb(f).max.y.abs() < 1e-9 && b.face_aabb(f).min.y.abs() < 1e-9).unwrap();
            let made = shell(&b, &[front], thickness, 9);
            assert_eq!(made.is_ok(), fits, "sticking out {out}, walls of {thickness}: {:?}", made.err());
            let Ok(made) = made else { continue };
            let index = Index::new(&made);
            let thin = boxes.thin(thickness, (1, 0.0, -1.0), |p| index.locate_in_body(p) == BodyLoc::Outside);
            assert!(thin.is_none(), "sticking out {out}, walls of {thickness}: thinner near {thin:?}");
        }
    }

    #[test]
    fn moved_surfaces_are_distance_d_away() {
        let f = Frame::new(v3(1.0, 2.0, 3.0), v3(0.3, 0.2, 1.0), Vec3::X);
        let list = [
            Surface::Plane(f),
            Surface::Cylinder { frame: f, radius: 7.0 },
            Surface::Cone { frame: f, radius: 7.0, half_angle: 0.4 },
            Surface::Sphere { frame: f, radius: 7.0 },
            Surface::Torus { frame: f, major: 12.0, minor: 3.0 },
        ];
        let mut rng = Rng::new(5);
        for s in &list {
            for d in [1.5, -1.5] {
                let t = moved_surface(s, d, &[]).unwrap();
                for _ in 0..200 {
                    let raw = f.to_world(v3(rng.range(-9.0, 9.0), rng.range(-9.0, 9.0), rng.range(1.0, 9.0)));
                    let p = s.project(raw);
                    if s.sdf(p).abs() > 1e-9 {
                        continue;
                    }
                    let moved = p + s.normal(p) * d;
                    assert!(t.sdf(moved).abs() < 1e-9, "{s:?} by {d}: {}", t.sdf(moved));
                }
            }
        }
    }

    /// A square tube's outside whose top is `lean` further along x than its bottom, a part leaning over on its side.
    fn leaning(lean: f64) -> Body {
        use crate::profile::{Profile, Wire};
        let square = Profile::new(Wire::rect_centered(20.0, 20.0));
        let top = Frame { origin: v3(lean, 0.0, 40.0), ..Frame::WORLD };
        crate::loft::loft(&[(&square, Frame::WORLD), (&square, top)], 1).unwrap()
    }

    fn oval(a: f64, b: f64) -> crate::profile::Profile {
        let round = Spline::ellipse_arc(Vec3::ZERO, Vec3::X, Vec3::Y, a, b, 0.0, TAU).unwrap();
        crate::profile::Profile::new(crate::profile::PathBuilder::new(v2(a, 0.0)).spline_to(round).close())
    }

    /// A grip too flat to be moved in, on a foot with rounded corners. Those have nothing to do with it, so the refusal comes
    /// without taking them off one after the other, in every order.
    #[test]
    fn a_refusal_does_not_try_every_fillet_in_every_order() {
        let mut foot = box_of(60.0, 50.0, 20.0);
        let corners: Vec<usize> = (0..foot.edges.len()).filter(|&e| (foot.edges[e].eval_mid().z - 10.0).abs() < 1e-9).collect();
        foot = crate::blend::fillet(&foot, &corners, 8.0, 2).unwrap();
        let up = |z: f64| Frame { origin: v3(30.0, 25.0, z), ..Frame::WORLD };
        let grip = crate::loft::loft(&[(&oval(12.0, 4.0), up(15.0)), (&oval(11.0, 4.0), up(40.0)), (&oval(12.0, 4.5), up(70.0))], 3).unwrap();
        let part = crate::boolean::union(&foot, &grip).unwrap();
        let (done, tries) = offset_in_tries(&part, &vec![-2.0; part.faces.len()]);
        let why = done.unwrap_err().to_string();
        assert!(why.contains("near ("), "{why}");
        assert!(tries < 8, "{tries} tries for: {why}");
    }

    /// However many ways there are to try, they come to an end, and a piece that's been refused isn't tried again.
    #[test]
    fn tries_are_counted_and_none_is_made_twice() {
        let part = box_of(20.0, 20.0, 20.0);
        let mut turned = part.clone();
        turned.faces.reverse();
        let (in_by_one, mut uneven) = (vec![-1.0; 6], vec![-1.0; 6]);
        assert!(same_move(&part, &in_by_one, &turned, &in_by_one));
        uneven[2] = -2.0;
        assert!(!same_move(&part, &in_by_one, &turned, &uneven));
        assert!(!same_move(&part, &in_by_one, &box_of(20.0, 20.0, 20.001), &in_by_one));
        TRIES_LEFT.with(|left| left.set(0));
        let why = offset_within(&part, &in_by_one, 1).unwrap_err().to_string();
        assert!(why.contains("as many ways"), "{why}");
        TRIES_LEFT.with(|left| left.set(1));
        assert!(offset_within(&part, &in_by_one, 1).is_ok());
        assert!(offset_faces(&part, &in_by_one).is_ok(), "an offset has tries of its own");
        TRIES_LEFT.with(|left| left.set(MOST_TRIES));
    }

    fn box_of(x: f64, y: f64, z: f64) -> Body {
        crate::build::box_solid(&Frame::WORLD, x, y, z, 1).unwrap()
    }

    /// Cavities made wrong on purpose. The right one passes its open face nearer to it than that moves, which is allowed,
    /// but one breaking through a wall, leaving it thin, or stopping short of the open face isn't.
    #[test]
    fn a_cavity_that_is_wrong_is_still_refused() {
        let upright = leaning(0.0);
        // Far enough over that the walls' boxes take in all of the open face.
        let over = leaning(40.0);
        let rail = (0..upright.edges.len()).find(|&e| { let m = upright.edges[e].eval_mid(); m.x > 9.0 && m.y > 9.0 && (m.z - 20.0).abs() < 1.0 }).unwrap();
        let rounded = crate::blend::fillet(&upright, &[rail], 1.0, 2).unwrap();
        for (name, part) in [("upright", upright), ("leaning", over), ("rounded", rounded)] {
            let t = 3.0;
            let top = v3(0.0, 0.0, 1.0);
            let open: Vec<usize> = (0..part.faces.len()).filter(|&f| part.faces[f].tag.slot == crate::build::SLOT_END_CAP && part.faces[f].tag.feature == 1).collect();
            assert_eq!(open.len(), 1);
            assert!(part.faces[open[0]].outward_normal(part.aabb().max).dot(top) > 0.99);
            let distances: Vec<f64> = (0..part.faces.len()).map(|f| if open.contains(&f) { t } else { -t }).collect();
            let right = offset_faces(&part, &distances).unwrap();
            assert_eq!(just_as_far(&part, &right, &distances).err().map(|e| e.why.to_string()), None, "{name}: the right cavity");
            let refused = |wrong: &Body, what: &str, says: &str| {
                let why = just_as_far(&part, wrong, &distances).err().unwrap_or_else(|| panic!("{name}: {what}")).why.to_string();
                assert!(why.contains(says), "{name}: {what}: {why}");
            };
            for (by, what) in [(1.0, "a wall left thin"), (2.99, "a wall all but gone"), (5.0, "a wall broken through")] {
                for along in [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, -Vec3::Z] {
                    refused(&right.transformed(&Frame::translation(along * by)), what, "too near");
                }
            }
            // Through one wall by a hole of its own, with the rest right.
            let drill = crate::build::box_solid(&Frame::translation(v3(-1.0, 0.0, 6.0)), 2.0, 30.0, 2.0, 9).unwrap();
            let through = crate::boolean::union(&right, &drill).unwrap();
            refused(&through, "a hole through a wall", "part of the result");
            for lid in [20.0, 38.0, 39.9] {
                let around = right.aabb().inflated(5.0);
                let below = crate::build::box_solid(&Frame::translation(around.min), around.max.x - around.min.x, around.max.y - around.min.y, lid - around.min.z, 9).unwrap();
                let short = crate::boolean::intersect(&right, &below).unwrap();
                refused(&short, "a cavity stopping short", "the result");
            }
        }
    }
}
