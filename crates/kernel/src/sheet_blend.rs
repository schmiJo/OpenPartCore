//! Fillets, chamfers and drafts on a sheet, by way of a solid.
//!
//! The sheet is given a thickness on the side where the picked edges are inside corners, so the blend fills a corner and never
//! reaches the far side however thin the solid is. The solid's edge is then blended as any solid's is, and the sheet's own side
//! of it, with the blend, is taken back. So a blend on a sheet has the same shape and exactness as on a solid. At the sheet's
//! boundary it ends on the wall that stands there: a flat one, where the two edges of the boundary that meet at the fold lie in
//! one plane, so a panel cut off square stays cut off square.

use crate::blend::{chamfer_two, chamfer_with, first_faces, first_sides, fillet_once, fillet_shaped_once, BlendOptions, FilletShape, TwoDistances};
use crate::boolean::ssi;
use crate::error::{Error, Result};
use crate::math::*;
use crate::radii::{fillet_radii, fillet_width_by, Radius};
use crate::sheet::{sheet_from_faces, turned_over};
use crate::sheet_move::{at, finished, meets_smoothly, samples};
use crate::sheet_offset::slab;
use crate::surface::Surface;
use crate::topo::{Body, FaceTag};
use crate::tweak::draft;

/// What a slab's far faces and walls are named for while it's there. No feature has it.
pub(crate) const FAR: u32 = u32::MAX - 11;

fn refuse(what: &str, why: String) -> Error {
    Error::InvalidInput(format!("{what} on a sheet: {why}"))
}

/// The edges of a body between two faces of its own that lie along these edges of a sheet.
fn along(sheet: &Body, edges: &[usize], body: &Body) -> Vec<usize> {
    let uses = body.edge_uses();
    (0..body.edges.len())
        .filter(|&e| uses[e].len() == 2 && uses[e].iter().all(|u| body.faces[u.0].tag.feature != FAR))
        .filter(|&e| {
            let points = samples(&body.edges[e], 4);
            edges.iter().any(|&w| {
                let o = &sheet.edges[w];
                points.iter().all(|p| o.curve.closest(*p, o.t0, o.t1).1 <= 1e-6)
            })
        })
        .collect()
}

/// Which side of the sheet has less than half a turn at a fold: true if it's the side its faces face.
fn hollow_in_front(sheet: &Body, e: usize, what: &str) -> Result<bool> {
    let uses = sheet.edge_uses();
    let Some(list) = uses.get(e) else { return Err(refuse(what, format!("there is no edge {e}"))) };
    let edge = &sheet.edges[e];
    if list.len() != 2 {
        return Err(refuse(what, format!("the edge {} is on the sheet's boundary, with a face on one side only. It takes an edge between two faces", at(edge.eval_mid()))));
    }
    if meets_smoothly(sheet, &uses, e)? {
        return Err(refuse(what, format!("the two faces at the edge {} already meet smoothly", at(edge.eval_mid()))));
    }
    let (f, _, _, reversed) = list[0];
    let g = list[1].0;
    let p = edge.eval_mid();
    let run = edge.curve.derivative((edge.t0 + edge.t1) / 2.0) * if reversed { -1.0 } else { 1.0 };
    // Into the first face, square to the edge.
    let into = sheet.faces[f].outward_normal(p).cross(run);
    Ok(sheet.faces[g].outward_normal(p).dot(into) > 0.0)
}

/// Runs something on a solid made of a sheet with a thickness, a share of its size, and takes the sheet's own side of it back.
/// The thickness goes behind its faces, or in front of them.
fn with_slab(sheet: &Body, behind: bool, share: f64, what: &str, work: &dyn Fn(&Body) -> Result<Body>) -> Result<Body> {
    let size = sheet.aabb().diagonal();
    let t = share * size;
    let thick = slab(sheet, if behind { -t } else { t }, FAR)?;
    let solid = work(&thick)?;
    // A blend can give the wall it ends on a name of its own, so what's on a wall or the far side goes by where it is.
    let known = |t: FaceTag| sheet.faces.iter().any(|g| g.tag == t);
    let far: Vec<&Surface> = thick.faces.iter().filter(|g| g.tag.feature == FAR).map(|g| &g.surface).collect();
    let own: Vec<usize> = (0..solid.faces.len())
        .filter(|f| {
            let face = &solid.faces[*f];
            face.tag.feature != FAR && (known(face.tag) || !far.iter().any(|s| ssi::coincident(s, &face.surface, size).is_some()))
        })
        .collect();
    let taken = sheet_from_faces(&solid, &own)?;
    // A solid's faces look out of it, so where it went in front of the sheet's, they've turned round.
    let taken = if behind { taken } else { turned_over(&taken) };
    finished(&taken, sheet).map_err(|why| refuse(what, why))?;
    if let Some(p) = runs_off(sheet, &taken) {
        return Err(refuse(what, format!("it's too big for the sheet: it would run off a side of it {}", at(p))));
    }
    Ok(taken)
}

/// Where a new face reaches a part of the sheet's boundary that no fold leads to, if one does. A blend ends at the boundary at
/// the ends of its edge. Anywhere else it has used up the face it should run into, and only the thickness, which isn't the
/// sheet's, is left to meet it.
fn runs_off(sheet: &Body, taken: &Body) -> Option<Vec3> {
    let uses = sheet.edge_uses();
    let folds: Vec<usize> = (0..sheet.edges.len()).filter(|e| uses[*e].len() == 2).flat_map(|e| [sheet.edges[e].v0, sheet.edges[e].v1]).collect();
    let beside: Vec<usize> = sheet.boundary_edges().into_iter().filter(|e| !folds.contains(&sheet.edges[*e].v0) && !folds.contains(&sheet.edges[*e].v1)).collect();
    let after = taken.edge_uses();
    taken.boundary_edges().into_iter().find_map(|e| {
        let new = &taken.faces[after[e][0].0];
        if sheet.faces.iter().any(|f| f.tag == new.tag) {
            return None;
        }
        let p = taken.edges[e].eval_mid();
        // Off the sheet itself, as the walls stand square to it, by no more than a blend can be.
        let far = beside.iter().any(|b| {
            let o = &sheet.edges[*b];
            let (t, _) = o.curve.closest(p, o.t0, o.t1);
            let (q, run) = (o.curve.eval(t), o.curve.derivative(t).normalized());
            let n = sheet.faces[uses[*b][0].0].outward_normal(q);
            (p - q).dot(run.cross(n)).abs() <= 1e-6 && (p - q).dot(run).abs() <= 1e-6
        });
        far.then_some(p)
    })
}

fn by_slab(sheet: &Body, behind: bool, what: &str, work: &dyn Fn(&Body) -> Result<Body>) -> Result<Body> {
    let mut first = None;
    for share in [0.03, 0.006, 0.15] {
        match with_slab(sheet, behind, share, what, work) {
            Ok(body) => return Ok(body),
            Err(why) => first = first.or(Some(why)),
        }
    }
    Err(first.unwrap_or_else(|| refuse(what, "nothing was tried".into())))
}

/// The picked edges in two lots, by which side they're hollow on. The solid goes on the other side.
fn by_side(sheet: &Body, edges: &[usize], what: &str) -> Result<[Vec<usize>; 2]> {
    if !sheet.sheet {
        return Err(refuse(what, "this is a solid".into()));
    }
    if edges.is_empty() {
        return Err(refuse(what, "it takes at least one edge".into()));
    }
    let mut out = [Vec::new(), Vec::new()];
    for &e in edges {
        out[usize::from(hollow_in_front(sheet, e, what)?)].push(e);
    }
    Ok(out)
}

fn blended(sheet: &Body, edges: &[usize], what: &str, work: &dyn Fn(&Body, &[usize]) -> Result<Body>) -> Result<Body> {
    let mut now = sheet.clone();
    for (side, list) in by_side(sheet, edges, what)?.iter().enumerate() {
        if list.is_empty() {
            continue;
        }
        now = by_slab(&now, side == 1, what, &|solid| {
            let picked = along(sheet, list, solid);
            if picked.is_empty() {
                return Err(refuse(what, "the edges it picks can't be found again on the sheet with a thickness".into()));
            }
            work(solid, &picked)
        })?;
    }
    Ok(now)
}

/// Rounds edges between a sheet's faces with one radius. Where the blend reaches the sheet's boundary it ends there.
pub fn fillet_sheet(sheet: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Result<Body> {
    blended(sheet, edges, "a fillet", &|solid, list| fillet_once(solid, list, radius, options, feature))
}

/// The same by how wide the round is from rim to rim.
pub fn fillet_sheet_width(sheet: &Body, edges: &[usize], width: f64, options: BlendOptions, feature: u32) -> Result<Body> {
    blended(sheet, edges, "a fillet", &|solid, list| fillet_width_by(solid, list, width, options, fillet_once, feature))
}

/// Cuts edges between a sheet's faces off flat, `distance` back along each face.
pub fn chamfer_sheet(sheet: &Body, edges: &[usize], distance: f64, options: BlendOptions, feature: u32) -> Result<Body> {
    blended(sheet, edges, "a chamfer", &|solid, list| chamfer_with(solid, list, distance, options, feature))
}

/// The same with a distance of its own along the face on either side.
pub fn chamfer_sheet_two(sheet: &Body, edges: &[usize], by: &TwoDistances, options: BlendOptions, feature: u32) -> Result<Body> {
    // Whether every edge that's to go the other way round is one of these, as each lot below only knows of its own.
    first_faces(sheet, edges, &by.turned)?;
    blended(sheet, edges, "a chamfer", &|solid, list| chamfer_two(solid, list, &TwoDistances { turned: turned_on(sheet, &by.turned, solid, list)?, ..by.clone() }, options, feature))
}

/// Of a sheet's edges that go the other way round, those on the chains these edges of the solid are in.
fn turned_on(sheet: &Body, turned: &[usize], solid: &Body, list: &[usize]) -> Result<Vec<usize>> {
    let known: Vec<usize> = first_faces(solid, list, &[])?.into_iter().map(|x| x.0).collect();
    Ok(along(sheet, turned, solid).into_iter().filter(|e| known.contains(e)).collect())
}

/// Rounds edges between a sheet's faces with a section other than one circle's arc.
pub fn fillet_sheet_shaped(sheet: &Body, edges: &[usize], shape: &FilletShape, options: BlendOptions, feature: u32) -> Result<Body> {
    if shape.first == shape.second {
        return blended(sheet, edges, "a fillet", &|solid, list| fillet_shaped_once(solid, list, &FilletShape { turned: Vec::new(), ..shape.clone() }, options, feature));
    }
    first_sides(sheet, edges, &shape.turned, "fillet", "radii")?;
    blended(sheet, edges, "a fillet", &|solid, list| fillet_shaped_once(solid, list, &FilletShape { turned: turned_on(sheet, &shape.turned, solid, list)?, ..shape.clone() }, options, feature))
}

/// Rounds edges between a sheet's faces with radii that differ from edge to edge, or vary along them.
pub fn fillet_sheet_radii(sheet: &Body, sets: &[(Vec<usize>, Radius)], feature: u32) -> Result<Body> {
    let what = "a fillet";
    let all: Vec<usize> = sets.iter().flat_map(|s| s.0.iter().copied()).collect();
    let mut now = sheet.clone();
    for (side, list) in by_side(sheet, &all, what)?.iter().enumerate() {
        if list.is_empty() {
            continue;
        }
        now = by_slab(&now, side == 1, what, &|solid| {
            let here: Vec<(Vec<usize>, Radius)> = sets
                .iter()
                .map(|(edges, r)| (along(sheet, &edges.iter().copied().filter(|e| list.contains(e)).collect::<Vec<_>>(), solid), r.clone()))
                .filter(|s| !s.0.is_empty())
                .collect();
            fillet_radii(solid, &here, feature)
        })?;
    }
    Ok(now)
}

/// Tapers faces of a sheet, as `draft` does a solid's: each turns about where it meets the neutral plane, and its neighbours
/// meet it where it's gone. The boundary stays on the walls that stand on it.
pub fn draft_sheet(sheet: &Body, faces: &[usize], pull: Vec3, neutral: Vec3, angle: f64) -> Result<Body> {
    let what = "a draft";
    if !sheet.sheet {
        return Err(refuse(what, "this is a solid".into()));
    }
    if faces.is_empty() || faces.iter().any(|f| *f >= sheet.faces.len()) {
        return Err(refuse(what, "it takes faces of the sheet".into()));
    }
    let mut first = None;
    // Only the sheet's own faces turn, so the solid has to be thicker than they lean. On a side where the sheet is hollow it
    // can't be thick, so both are tried.
    for behind in [true, false] {
        for share in [0.1, 0.3, 0.9] {
            let done = with_slab(sheet, behind, share, what, &|solid| {
                let picked: Vec<usize> = (0..solid.faces.len())
                    .filter(|&f| {
                        let face = &solid.faces[f];
                        faces.iter().any(|&g| face.tag == sheet.faces[g].tag && face.surface == sheet.faces[g].surface)
                    })
                    .collect();
                // In front of the sheet, the solid's faces look the other way.
                draft(solid, &picked, pull, neutral, if behind { angle } else { -angle })
            });
            match done {
                Ok(body) => return Ok(body),
                Err(why) => first = first.or(Some(why)),
            }
        }
    }
    Err(first.unwrap_or_else(|| refuse(what, "nothing was tried".into())))
}
