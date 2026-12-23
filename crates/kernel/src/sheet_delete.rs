//! Deleting faces of a sheet: leaving the gap open, or closing it by letting the faces around it grow.
//!
//! Left open, what's left is the faces that weren't deleted, as they were, and that works on a solid too, which comes out as a
//! sheet. Closed, a group of faces with other faces all round it heals as it would on a solid. One that reaches the sheet's
//! boundary closes if it lies between two faces, as a fillet or chamfer across a sheet does: they grow until they meet, and
//! the boundary beside them carries on as it was. Anything else at the boundary, as a flap at the end, has nothing on its far
//! side to grow toward, so it's refused, with leaving it open as what to do.

use crate::boolean::classify::{FaceLoc, Index};
use crate::boolean::simplify::simplify;
use crate::curve::Curve;
use crate::delete::delete_faces_mapped;
use crate::error::{Error, Result};
use crate::math::*;
use crate::sheet::sheet_from_faces;
use crate::sheet_extend::still_paths;
use crate::sheet_move::{at, finished, Move, Path, Stuck, Uses};
use crate::topo::{Body, Coedge, Edge};

const WHAT: &str = "deleting faces of a sheet";

fn refuse(why: String) -> Error {
    Error::InvalidInput(format!("{WHAT}: {why}"))
}

fn sensible(body: &Body, faces: &[usize]) -> Result<()> {
    if faces.is_empty() {
        return Err(refuse("it takes at least one face".into()));
    }
    if let Some(bad) = faces.iter().find(|f| **f >= body.faces.len()) {
        return Err(refuse(format!("there is no face {bad}")));
    }
    if (0..body.faces.len()).all(|f| faces.contains(&f)) {
        return Err(refuse("deleting every face would leave nothing".into()));
    }
    Ok(())
}

/// What's left without some faces of a sheet or a solid, as a sheet, with a gap where they were.
pub fn remove_faces(body: &Body, faces: &[usize]) -> Result<Body> {
    sensible(body, faces)?;
    let rest: Vec<usize> = (0..body.faces.len()).filter(|f| !faces.contains(f)).collect();
    sheet_from_faces(body, &rest)
}

/// A stretch of the outline of the faces going: one face's edges along it, or the sheet's boundary.
struct Side {
    owner: Option<usize>,
    /// As the faces going have them.
    coedges: Vec<Coedge>,
}

/// Goes round the outside of a group of faces, from edge to edge. Nothing if there's more than one way round it.
fn outline(body: &Body, uses: &Uses, group: &[usize]) -> Option<Vec<Side>> {
    let mut border: Vec<(Coedge, Option<usize>)> = Vec::new();
    for &f in group {
        for c in body.faces[f].loops.iter().flatten() {
            match uses[c.edge].iter().map(|u| u.0).find(|g| *g != f) {
                Some(g) if group.contains(&g) => {}
                other => border.push((*c, other)),
            }
        }
    }
    let mut ring = vec![border.pop()?];
    while !border.is_empty() {
        let end = body.end_vertex(ring[ring.len() - 1].0);
        let mut next = (0..border.len()).filter(|i| body.start_vertex(border[*i].0) == end);
        let k = next.next()?;
        if next.next().is_some() {
            return None;
        }
        ring.push(border.remove(k));
    }
    if body.end_vertex(ring[ring.len() - 1].0) != body.start_vertex(ring[0].0) {
        return None;
    }
    let start = (0..ring.len()).find(|i| ring[*i].1 != ring[(*i + ring.len() - 1) % ring.len()].1)?;
    ring.rotate_left(start);
    let mut sides: Vec<Side> = Vec::new();
    for (c, owner) in ring {
        match sides.last_mut() {
            Some(s) if s.owner == owner => s.coedges.push(c),
            _ => sides.push(Side { owner, coedges: vec![c] }),
        }
    }
    Some(sides)
}

fn along(body: &Body, side: &Side, s: f64) -> Vec3 {
    let n = side.coedges.len() as f64;
    let i = ((s * n).floor() as usize).min(side.coedges.len() - 1);
    body.coedge_point(side.coedges[i], s * n - i as f64)
}

/// Closes a strip that runs from boundary to boundary between two faces.
fn close_strip(body: &Body, uses: &Uses, group: &[usize]) -> Result<Body> {
    let mid = body.edges[body.faces[group[0]].loops[0][0].edge].eval_mid();
    let nothing = || refuse(format!("the faces {} reach the sheet's boundary and don't lie between two others that could grow until they meet. Delete them leaving the gap open", at(mid)));
    let sides = outline(body, uses, group).ok_or_else(nothing)?;
    let owned: Vec<&Side> = sides.iter().filter(|s| s.owner.is_some()).collect();
    let [one, two] = owned.as_slice() else { return Err(nothing()) };
    if sides.len() != 4 || sides[0].owner.is_some() == sides[1].owner.is_some() || one.owner == two.owner {
        return Err(nothing());
    }
    let (fa, fb) = (one.owner.unwrap(), two.owner.unwrap());
    // The ends of each long side, going the way the first runs.
    let ends = |s: &Side| (body.start_vertex(s.coedges[0]), body.end_vertex(s.coedges[s.coedges.len() - 1]));
    let ((a0, a1), (b1, b0)) = (ends(one), ends(two));
    if a0 == a1 || b0 == b1 {
        return Err(nothing());
    }
    let track: Vec<Vec3> = (0..=16).map(|i| {
        let s = i as f64 / 16.0;
        along(body, one, s).lerp(along(body, two, 1.0 - s), 0.5)
    }).collect();
    // The sheet as it'll be, with a stand-in for the new edge, and its corners halfway across the gap.
    let mut next = Body { tolerance: body.tolerance, sheet: true, ..Body::default() };
    let mut vertex = vec![usize::MAX; body.vertices.len()];
    let start = next.add_vertex(track[0]);
    let end = next.add_vertex(track[16]);
    (vertex[a0], vertex[b0], vertex[a1], vertex[b1]) = (start, start, end, end);
    let gone: Vec<usize> = sides.iter().flat_map(|s| s.coedges.iter().map(|c| c.edge)).collect();
    let mut edge_of = vec![usize::MAX; body.edges.len()];
    let kept: Vec<usize> = (0..body.faces.len()).filter(|f| !group.contains(f)).collect();
    for c in kept.iter().flat_map(|f| body.faces[*f].loops.iter().flatten()) {
        if gone.contains(&c.edge) || edge_of[c.edge] != usize::MAX {
            continue;
        }
        let e = &body.edges[c.edge];
        for v in [e.v0, e.v1] {
            if vertex[v] == usize::MAX {
                vertex[v] = next.add_vertex(body.vertices[v]);
            }
        }
        edge_of[c.edge] = next.edges.len();
        next.edges.push(Edge { v0: vertex[e.v0], v1: vertex[e.v1], ..e.clone() });
    }
    let fresh = next.edges.len();
    let length = track[0].dist(track[16]);
    if length < MIN_FEATURE {
        return Err(nothing());
    }
    next.edges.push(Edge { curve: Curve::line_through(track[0], track[16]), t0: 0.0, t1: length, v0: start, v1: end });
    for &f in &kept {
        let face = &body.faces[f];
        let mut loops = Vec::new();
        for lp in &face.loops {
            let mut now: Vec<Coedge> = Vec::new();
            let mut done = false;
            for c in lp {
                if gone.contains(&c.edge) {
                    // All of a long side is one edge now. The first face has it the other way from the strip.
                    if !done {
                        now.push(Coedge { edge: fresh, reversed: f == fa });
                        done = true;
                    }
                } else {
                    now.push(Coedge { edge: edge_of[c.edge], reversed: c.reversed });
                }
            }
            loops.push(now);
        }
        // A face on both sides of the gap apart from these two would have it twice.
        if f != fa && f != fb && loops.iter().flatten().any(|c| c.edge == fresh) {
            return Err(nothing());
        }
        next.faces.push(crate::topo::Face { loops, ..face.clone() });
    }
    next.compute_shells();
    let uses = next.edge_uses();
    if uses.iter().any(|u| u.is_empty() || u.len() > 2) || next.faces.iter().flat_map(|f| &f.loops).any(|lp| (0..lp.len()).any(|i| next.end_vertex(lp[i]) != next.start_vertex(lp[(i + 1) % lp.len()]))) {
        return Err(nothing());
    }
    let surfaces: Vec<_> = next.faces.iter().map(|f| f.surface.clone()).collect();
    // The new edge is where the two meet, so it needs no wall, and it's the one that isn't still.
    let mut paths = {
        // Asked for before the new edge is looked at, as its curve is only a stand-in.
        let mut plain = next.clone();
        plain.edges[fresh].curve = Curve::line_through(track[0], track[16]);
        still_paths(&plain, &uses, &surfaces, &|v| v == start || v == end)?
    };
    paths[fresh] = Path { wall: None, curve: None, track, still: false };
    let starts = next.vertices.clone();
    let count = next.faces.len();
    Move { body: &next, surfaces, moved: vec![false; count], paths, starts, what: WHAT }.rebuilt().map_err(|why| match why {
        Stuck::Why(why) => why,
        Stuck::Wide(..) => refuse("a face would go more than half way round its surface".into()),
    })
}

/// A point inside a face.
fn point_on(body: &Body, f: usize) -> Result<Vec3> {
    let index = Index::new(body);
    let face = &body.faces[f];
    let (lo, hi) = body.face_chart_bounds(f);
    for n in [5usize, 17, 61] {
        for k in 0..n * n {
            let uv = v2(lo.x + (hi.x - lo.x) * ((k % n) as f64 + 0.47) / n as f64, lo.y + (hi.y - lo.y) * ((k / n) as f64 + 0.53) / n as f64);
            let p = face.surface.from_chart(&face.chart, uv);
            if index.locate_on_face(f, p, 1e-5) == FaceLoc::Inside {
                return Ok(p);
            }
        }
    }
    Err(refuse(format!("a face {} is too thin to find a point inside", at(body.edges[face.loops[0][0].edge].eval_mid()))))
}

/// Deletes faces of a sheet and closes the gaps by letting the faces around them grow, or refuses and says why.
pub fn delete_sheet_faces(sheet: &Body, faces: &[usize]) -> Result<Body> {
    if !sheet.sheet {
        return Err(refuse("this is a solid".into()));
    }
    sensible(sheet, faces)?;
    let mut now = sheet.clone();
    let mut left: Vec<bool> = (0..sheet.faces.len()).map(|f| faces.contains(&f)).collect();
    while let Some(first) = left.iter().position(|x| *x) {
        let uses = now.edge_uses();
        let mut group = vec![first];
        let mut k = 0;
        while k < group.len() {
            for c in now.faces[group[k]].loops.iter().flatten() {
                for u in &uses[c.edge] {
                    if left[u.0] && !group.contains(&u.0) {
                        group.push(u.0);
                    }
                }
            }
            k += 1;
        }
        let open = group.iter().flat_map(|f| now.faces[*f].loops.iter().flatten()).any(|c| uses[c.edge].len() == 1);
        if open {
            // Rebuilding tidies up, which can merge faces, so what's still to go is found again by a point on it.
            let rest: Vec<Vec3> = (0..now.faces.len()).filter(|f| left[*f] && !group.contains(f)).map(|f| point_on(&now, f)).collect::<Result<_>>()?;
            now = close_strip(&now, &uses, &group)?;
            let index = Index::new(&now);
            left = vec![false; now.faces.len()];
            for p in rest {
                let f = (0..now.faces.len()).find(|f| index.locate_on_face(*f, p, 1e-6) == FaceLoc::Inside);
                left[f.ok_or_else(|| refuse("a face it names can't be found again once the first are gone".into()))?] = true;
            }
        } else {
            let (next, from) = delete_faces_mapped(&now, &group)?;
            left = from.iter().map(|f| left[*f]).collect();
            now = next;
        }
    }
    let now = simplify(now)?;
    finished(&now, sheet).map_err(refuse)?;
    Ok(now)
}
