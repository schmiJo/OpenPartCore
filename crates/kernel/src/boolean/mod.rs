//! Boolean operations.
//!
//! The principle: every contact between the two bodies becomes one shared vertex
//! or one shared edge, created once and used by both sides. Faces are then cut
//! along those shared edges, the pieces are classified, and the kept pieces close
//! up because they literally refer to the same edges. Nothing is stitched back
//! together by tolerance at the end, and any failure to close is reported.
//!
//! The steps:
//!
//! 1. Pool the vertices of both bodies, merging coincident ones.
//! 2. Find where each edge meets the other body: its vertices and its faces.
//! 3. Cut every edge at those points.
//! 4. Intersect overlapping face pairs. Curve pieces lying in both faces become
//!    new edges. On coincident faces, each side's edges imprint onto the other.
//! 5. Trace each face's new regions.
//! 6. Classify each region against the other body and keep what the operation asks.
//! 7. Assemble shells, separate non-manifold contacts, simplify and validate.

mod apart;
pub mod again;
pub mod classify;
mod near_touch;
pub mod roots;
mod settle;
mod sewn;
mod sheets;
pub mod simplify;
pub mod ssi;
pub mod trace;
mod winding;

use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::math::*;
use crate::surface::{Chart, Surface};
use crate::topo::{Body, Coedge, Edge, Face, FaceOrigin, FaceTag};
use crate::validate::validate;
use classify::{BodyLoc, FaceLoc, Index};
use roots::Contact;
use ssi::{Ssi, SsiCurve};
use crate::hash::{HashMap, HashSet};
pub use settle::{settle, Settled};
pub(crate) use sewn::sewn;
pub use sheets::{mutual_trim, overlap_of_sheets, subtract_sheet, unite_sheets};
use trace::{interior_points, trace_faces, FaceChart};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoolOp {
    Union,
    Subtract,
    Intersect,
}

pub fn union(a: &Body, b: &Body) -> Result<Body> {
    boolean(a, b, BoolOp::Union)
}

/// Whether two solids clearly overlap: by a ball inside both that's more than 1e-8 of the volume of a cube round either. It's
/// far quicker than comparing volumes before and after, which on free-form faces takes longer than the Boolean itself.
/// `false` says only that no such ball was found.
pub fn clearly_overlap(a: &Body, b: &Body) -> bool {
    if a.sheet || b.sheet {
        return false;
    }
    let index = [Index::new(a), Index::new(b)];
    let [p, q] = [&index[0].bounds, &index[1].bounds];
    let lo = v3(p.min.x.max(q.min.x), p.min.y.max(q.min.y), p.min.z.max(q.min.z));
    let hi = v3(p.max.x.min(q.max.x), p.max.y.min(q.max.y), p.max.z.min(q.max.z));
    // A ball of a radius r has more than 4 r^3 in it.
    let room = (1e-8 / 4.0f64).cbrt() * p.diagonal().max(q.diagonal()).max(1.0);
    if !(lo.x + 2.0 * room < hi.x && lo.y + 2.0 * room < hi.y && lo.z + 2.0 * room < hi.z) {
        return false;
    }
    let deep = |at: Vec3| index[1].is_deep_inside(at, room) && index[0].is_deep_inside(at, room);
    let mut rng = Rng::new(0xBA11);
    if (0..60).any(|_| deep(v3(rng.range(lo.x, hi.x), rng.range(lo.y, hi.y), rng.range(lo.z, hi.z)))) {
        return true;
    }
    // Places taken at random seldom fall into a thin wall. Just inside its edges is always in it.
    let both = Aabb { min: lo, max: hi };
    [b, a].into_iter().any(|body| {
        let uses = body.edge_uses();
        body.edges.iter().zip(&uses).any(|(e, used)| {
            let [f, g] = used.as_slice() else { return false };
            let p = e.eval_mid();
            let into = body.faces[f.0].outward_normal(p) + body.faces[g.0].outward_normal(p);
            let at = p - into * (1.5 * room);
            both.contains(at) && deep(at)
        })
    })
}

/// Two solids as one, or `None` if that leaves more than one, as where they don't touch. It's `union` with all its checks, and
/// refuses what that refuses. Only counting what came out is left out where nothing of one met anything of the other.
pub fn union_if_one(a: &Body, b: &Body) -> Result<Option<Body>> {
    a.needs_solid("a Boolean")?;
    b.needs_solid("a Boolean")?;
    let mut touched = true;
    let made = run_from(a, b, Plan::Solids(BoolOp::Union, Checks::Full), Meeting::Anywhere, &mut touched).map_err(|why| explained(a, b, why))?;
    Ok((touched && made.solid_count() <= 1).then_some(made))
}

pub fn subtract(a: &Body, b: &Body) -> Result<Body> {
    boolean(a, b, BoolOp::Subtract)
}

pub fn intersect(a: &Body, b: &Body) -> Result<Body> {
    boolean(a, b, BoolOp::Intersect)
}

/// What two solids share, to measure it: as `intersect`, and also where they lie flush and their rounds touch, so that the
/// curves they meet in cross. `intersect` refuses that.
pub fn common(a: &Body, b: &Body) -> Result<Body> {
    a.needs_solid("a Boolean")?;
    b.needs_solid("a Boolean")?;
    run_through(a, b, Plan::Solids(BoolOp::Intersect, Checks::Full), Meeting::Anywhere, true, &mut true).map_err(|why| explained(a, b, why))
}

/// Points this close are one vertex.
const MERGE: f64 = TOL * 1.5;

/// The shared vertices and edges of the arrangement.
#[derive(Default)]
struct Arrangement {
    vertices: Vec<Vec3>,
    grid: HashMap<(i64, i64, i64), Vec<usize>>,
    edges: Vec<Edge>,
    by_ends: HashMap<(usize, usize), Vec<usize>>,
}

impl Arrangement {
    fn cell(p: Vec3) -> (i64, i64, i64) {
        let s = 4.0 * MERGE;
        ((p.x / s).floor() as i64, (p.y / s).floor() as i64, (p.z / s).floor() as i64)
    }

    fn vertex(&mut self, p: Vec3) -> usize {
        // Only the cells that a point close enough could be in, which is nearly always the one.
        let (from, to) = (Self::cell(p - Vec3::splat(1.25 * MERGE)), Self::cell(p + Vec3::splat(1.25 * MERGE)));
        for i in from.0..=to.0 {
            for j in from.1..=to.1 {
                for k in from.2..=to.2 {
                    if let Some(list) = self.grid.get(&(i, j, k)) {
                        for &v in list {
                            if self.vertices[v].dist(p) <= MERGE {
                                return v;
                            }
                        }
                    }
                }
            }
        }
        self.vertices.push(p);
        let id = self.vertices.len() - 1;
        self.grid.entry(Self::cell(p)).or_default().push(id);
        id
    }

    /// The edge running from `a` at `ta` to `b` at `tb`. If this piece of geometry
    /// already exists between these vertices, returns the existing edge.
    fn edge(&mut self, curve: &Curve, ta: f64, tb: f64, a: usize, b: usize) -> Coedge {
        let key = (a.min(b), a.max(b));
        let probe = [0.25, 0.5, 0.8].map(|f| curve.eval(ta + (tb - ta) * f));
        if let Some(list) = self.by_ends.get(&key) {
            for &id in list {
                let e = &self.edges[id];
                if probe.iter().all(|&p| e.curve.closest(p, e.t0, e.t1).1 <= 8.0 * TOL) {
                    return Coedge { edge: id, reversed: e.v0 != a };
                }
            }
        }
        let reversed = ta > tb;
        let (t0, t1, v0, v1) = if reversed { (tb, ta, b, a) } else { (ta, tb, a, b) };
        self.edges.push(Edge { curve: curve.clone(), t0, t1, v0, v1 });
        let id = self.edges.len() - 1;
        self.by_ends.entry(key).or_default().push(id);
        Coedge { edge: id, reversed }
    }
}

/// A region of an input face after cutting.
struct Piece {
    source: usize, // 0 or 1
    face: usize,
    loops: Vec<Vec<Coedge>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Class {
    In,
    Out,
    OnSame,
    OnOpposite,
}

/// How much a Boolean verifies its own result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Checks {
    /// Everything: topology, a watertight mesh and point membership.
    Full,
    /// For a step inside a longer operation whose final result gets `Full`: topology
    /// and a smaller membership sample, but no mesh.
    Interim,
}

pub fn boolean(a: &Body, b: &Body, op: BoolOp) -> Result<Body> {
    boolean_with(a, b, op, Checks::Full)
}

pub fn boolean_with(a: &Body, b: &Body, op: BoolOp, checks: Checks) -> Result<Body> {
    a.needs_solid("a Boolean")?;
    b.needs_solid("a Boolean")?;
    run(a, b, Plan::Solids(op, checks)).map_err(|why| explained(a, b, why))
}

fn explained(a: &Body, b: &Body, why: Error) -> Error {
    near_touch::explained(a, b, why).unwrap_or_else(|why| settle::explained(a, b, why))
}

/// Subtracts a body whose surface comes nowhere near the other's, as is known already, so that no face or edge has to be
/// looked for on the other body's faces. Everything after that is the same, and so is what comes out.
pub(crate) fn subtract_apart(a: &Body, b: &Body) -> Result<Body> {
    a.needs_solid("a Boolean")?;
    b.needs_solid("a Boolean")?;
    run_from(a, b, Plan::Solids(BoolOp::Subtract, Checks::Full), Meeting::Nowhere, &mut true)
}

/// Subtracts what a body was before from what one operation on it made of it, or the other way round, where most faces and
/// edges are in both to the last bit. An edge or a face that's in both meets the faces of the other body where it meets those
/// of its own, which is along its own ends and sides, so that isn't looked for. Everything after that is the same.
pub(crate) fn subtract_alike(a: &Body, b: &Body) -> Result<Body> {
    a.needs_solid("a Boolean")?;
    b.needs_solid("a Boolean")?;
    run_from(a, b, Plan::Solids(BoolOp::Subtract, Checks::Full), Meeting::WhereTheyDiffer, &mut true)
}

/// Where two bodies' surfaces are looked at for whether they meet.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Meeting {
    Anywhere,
    /// Everywhere but at an edge or a face that both have.
    WhereTheyDiffer,
    /// They're known not to meet.
    Nowhere,
}

/// Which edges and which faces of each body the other has as well.
fn in_both(bodies: [&Body; 2]) -> [(Vec<bool>, Vec<bool>); 2] {
    [0, 1].map(|s| {
        let (own, other) = (bodies[s], bodies[1 - s]);
        let mut edges: HashMap<u64, Vec<usize>> = HashMap::default();
        for e in 0..other.edges.len() {
            edges.entry(edge_signature(other, e)).or_default().push(e);
        }
        let mut faces: HashMap<FaceTag, Vec<usize>> = HashMap::default();
        for (f, face) in other.faces.iter().enumerate() {
            faces.entry(face.tag).or_default().push(f);
        }
        let forward = |edge: usize| Coedge { edge, reversed: false };
        let same_edge = |e: usize| edges.get(&edge_signature(own, e)).into_iter().flatten().any(|&g| crate::mass::same_coedge((own, &forward(e)), (other, &forward(g))));
        let same_face = |f: &Face| faces.get(&f.tag).into_iter().flatten().any(|&g| crate::mass::same_region((own, f), (other, &other.faces[g])));
        ((0..own.edges.len()).map(same_edge).collect(), own.faces.iter().map(same_face).collect())
    })
}

/// Which part of a sheet a trim keeps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Keep {
    /// What's outside the solid.
    Outside,
    /// What's inside the solid.
    Inside,
}

/// Cuts a sheet where a solid's surface crosses it, and keeps the part outside the solid or the part inside. Whatever lies
/// exactly on the solid's surface isn't inside it, so the two parts always make up the sheet, with nothing counted twice. The
/// result can be several pieces, as shells of one body.
pub fn trim_sheet(sheet: &Body, solid: &Body, keep: Keep) -> Result<Body> {
    if !sheet.sheet {
        return Err(Error::InvalidInput("a trim cuts a sheet, and this is a solid. A Boolean cuts a solid".into()));
    }
    if solid.sheet {
        return Err(Error::Unsupported(
            "cutting a sheet with another sheet isn't built, as a sheet has no inside to tell the two sides apart by, and a cut can stop partway across a face. A solid, a plane or a sketch's outline can cut one".into(),
        ));
    }
    run(sheet, solid, Plan::Trim(keep))
}

/// Cuts a sheet along a plane. `Outside` keeps the side the normal points to, with anything on the plane, and `Inside` the other.
pub fn trim_sheet_by_plane(sheet: &Body, point: Vec3, normal: Vec3, keep: Keep) -> Result<Body> {
    if !(normal.norm() >= 1e-12 && normal.norm() <= 1e150) {
        return Err(Error::InvalidInput("a plane's normal must have a sensible, non-zero length".into()));
    }
    let up = normal.normalized();
    let bounds = sheet.aabb();
    // A block behind the plane, reaching well past the sheet on all sides, so that only its face on the plane can touch it.
    let reach = 2.0 * bounds.diagonal() + 10.0;
    let centre = bounds.center();
    let on_plane = centre - up * (centre - point).dot(up);
    let (x, y) = {
        let x = up.any_perpendicular();
        (x, up.cross(x))
    };
    let frame = Frame { origin: on_plane - x * reach - y * reach, x: y, y: x, z: -up };
    let behind = crate::build::box_solid(&frame, 2.0 * reach, 2.0 * reach, reach + (centre - point).dot(up).abs(), 0)?;
    trim_sheet(sheet, &behind, keep)
}

/// Cuts a solid along a sheet that runs right through it: what's in front of the sheet, the way its faces face, and what's
/// behind it, each as one body of however many solids. The sheet's faces inside the solid become faces of both, facing out
/// of each, and keep their names. Nothing in front and the whole solid behind means the sheet doesn't reach it. A sheet that
/// ends inside the solid, which would only slit it, is refused, and so is one that leaves it in one piece.
pub fn split_by_sheet(solid: &Body, sheet: &Body) -> Result<(Body, Body)> {
    solid.needs_solid("splitting along a sheet")?;
    if !sheet.sheet {
        return Err(Error::InvalidInput("splitting along a sheet takes a sheet, and this is a solid: a Boolean splits by a solid".into()));
    }
    let cut = run(solid, sheet, Plan::Split)?;
    let pieces = cut.solids();
    // A piece is in front of the sheet if the copies of the sheet's faces it has face back at it.
    let side = |piece: &Body| -> Option<bool> {
        let mut found = None;
        for f in &piece.faces {
            for g in &sheet.faces {
                if f.tag == g.tag && f.surface == g.surface {
                    let front = f.flipped != g.flipped;
                    if found.is_some_and(|x| x != front) {
                        return Some(false);
                    }
                    found = Some(front);
                }
            }
        }
        found
    };
    let (mut front, mut back): (Vec<&Body>, Vec<&Body>) = (Vec::new(), Vec::new());
    let sides: Vec<Option<bool>> = pieces.iter().map(side).collect();
    if sides.iter().all(Option::is_none) {
        return Ok((Body::default(), solid.clone()));
    }
    if pieces.len() < 2 {
        return Err(Error::InvalidInput("the sheet cuts into the part but leaves it in one piece, so it would only slit it".into()));
    }
    for (piece, s) in pieces.iter().zip(&sides) {
        match s {
            Some(true) => front.push(piece),
            Some(false) => back.push(piece),
            None => return Err(Error::Internal("a piece of a split touches nothing of the sheet".into())),
        }
    }
    let (front, back) = (Body::side_by_side(&front), Body::side_by_side(&back));
    verify_split(solid, &front, &back)?;
    Ok((front, back))
}

/// Checks a split against what it is: every point of the solid in one piece or the other, and none outside it in either, and
/// the pieces' volumes adding up to the solid's.
fn verify_split(solid: &Body, front: &Body, back: &Body) -> Result<()> {
    let whole = crate::mass::mass_properties(solid).volume;
    let parts = crate::mass::mass_properties(front).volume + crate::mass::mass_properties(back).volume;
    if (whole - parts).abs() > 1e-6 * whole.abs().max(1.0) {
        return Err(Error::NearDegenerate(format!("the pieces of a split come to a volume of {parts}, and the part's is {whole}")));
    }
    let (of_solid, of_front, of_back) = (Index::new(solid), Index::new(front), Index::new(back));
    let within = |of: &Index, body: &Body, p: Vec3| if body.faces.is_empty() { BodyLoc::Outside } else { of.locate_in_body(p) };
    let bx = of_solid.bounds;
    let mut rng = Rng::new(0x5EED);
    let inside = |loc: BodyLoc| match loc {
        BodyLoc::Inside => Some(true),
        BodyLoc::Outside => Some(false),
        BodyLoc::OnFace(_) => None,
    };
    for _ in 0..60 {
        let p = v3(rng.range(bx.min.x, bx.max.x), rng.range(bx.min.y, bx.max.y), rng.range(bx.min.z, bx.max.z));
        let (Some(a), Some(f), Some(b)) = (inside(of_solid.locate_in_body(p)), inside(within(&of_front, front, p)), inside(within(&of_back, back, p))) else {
            continue;
        };
        if a != (f || b) || (f && b) {
            return Err(Error::NearDegenerate(format!("a split's pieces are wrong at ({:.4}, {:.4}, {:.4}): an intersection was probably missed at a tangency", p.x, p.y, p.z)));
        }
    }
    Ok(())
}

/// What a run through the arrangement is for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Plan {
    /// A Boolean between two solids.
    Solids(BoolOp, Checks),
    /// The first is a sheet, cut by the second, a solid. Only the sheet's pieces are traced, classified or kept.
    Trim(Keep),
    /// The first is a solid, cut along the second, a sheet: all of the solid is kept, and each piece of the sheet inside it
    /// twice, once facing each way, so that the solid comes apart into pieces on either side.
    Split,
    /// The first is a sheet, cut along the second, also a sheet: the pieces of the first in front of the second, the way
    /// its faces face, if true, or behind it. Each piece's side is found next to the cut, and carried across the edges it
    /// shares with others that aren't the cut.
    SplitSheet(bool),
    /// Two sheets, each cut along the other, with the part of each in front of the other kept if true, and joined.
    Mutual([bool; 2]),
    /// A union, intersection or difference of two sheets, by where they lie on each other.
    Sheets(BoolOp),
}

fn run(a: &Body, b: &Body, plan: Plan) -> Result<Body> {
    run_from(a, b, plan, Meeting::Anywhere, &mut true)
}

fn run_from(a: &Body, b: &Body, plan: Plan, meeting: Meeting, touched: &mut bool) -> Result<Body> {
    run_through(a, b, plan, meeting, false, touched)
}

/// `crossings` as in `ssi::contour`.
fn run_through(a: &Body, b: &Body, plan: Plan, meeting: Meeting, crossings: bool, touched: &mut bool) -> Result<Body> {
    for p in a.vertices.iter().chain(&b.vertices) {
        // Written so that a NaN fails too.
        if !(p.x.abs().max(p.y.abs()).max(p.z.abs()) <= MAX_COORD) {
            return Err(Error::InvalidInput(format!("a body reaches beyond the {MAX_COORD} mm this kernel works within")));
        }
    }
    let index = [Index::new(a), Index::new(b)];
    let bodies = [a, b];
    let shared = if meeting == Meeting::WhereTheyDiffer { in_both(bodies) } else { Default::default() };
    let is_shared = |list: &[bool], i: usize| list.get(i) == Some(&true);

    let mut arr = Arrangement::default();

    // Step 1: pool the vertices.
    let mut vertex_map: [Vec<usize>; 2] = [Vec::new(), Vec::new()];
    for s in 0..2 {
        vertex_map[s] = bodies[s].vertices.iter().map(|&p| arr.vertex(p)).collect();
    }

    // Step 2: where each edge meets the other body.
    let mut splits: [Vec<Vec<(f64, usize)>>; 2] = [Vec::new(), Vec::new()];
    for s in 0..2 {
        splits[s] =
            bodies[s].edges.iter().map(|e| vec![(e.t0, vertex_map[s][e.v0]), (e.t1, vertex_map[s][e.v1])]).collect();
    }
    let mut pairs: Vec<(usize, usize, usize)> = Vec::new(); // (body, edge, face of the other)
    for s in if meeting == Meeting::Nowhere { 0..0 } else { 0..2 } {
        let other = 1 - s;
        for i in (0..bodies[s].edges.len()).filter(|&i| !is_shared(&shared[s].0, i)) {
            let bx = index[s].edge_boxes[i].inflated(2.0 * TOL);
            pairs.extend((0..bodies[other].faces.len()).filter(|&g| index[other].face_box_overlaps(g, &bx)).map(|g| (s, i, g)));
        }
    }
    // Where each edge meets each face, found for many at once.
    let on_face = |&(s, i, g): &(usize, usize, usize)| -> Result<Vec<(f64, Vec3)>> {
        let (e, other) = (&bodies[s].edges[i], 1 - s);
        let Contact::Roots(found) = index[other].edge_meets_face(g, &e.curve, e.t0, e.t1, TOL) else {
            return Ok(Vec::new());
        };
        Ok(found.into_iter().map(|t| (t, e.curve.eval(t))).filter(|&(_, p)| index[other].locate_on_face(g, p, 2.0 * TOL) != FaceLoc::Outside).collect())
    };
    let slow = pairs.iter().filter(|&&(s, _, g)| is_slow(&bodies[1 - s].faces[g].surface)).count();
    let mut found = crate::par::ahead(&pairs, slow >= 2, on_face);
    for (k, pair) in pairs.iter().enumerate() {
        let &(s, i, g) = pair;
        let e = &bodies[s].edges[i];
        let surf = &bodies[1 - s].faces[g].surface;
        for (t, p) in found.take(k, || on_face(pair))? {
            // A shallow crossing can land a little way from a split that
            // already represents this contact. Don't make a second vertex.
            let speed = e.curve.speed_bound();
            let merged = splits[s][i].iter().any(|&(u, _)| {
                (u - t).abs() * speed < 1e4 * TOL
                    && surf.sdf(e.curve.eval(u)).abs() <= TOL
                    && surf.sdf(e.curve.eval((u + t) / 2.0)).abs() <= TOL
            });
            if !merged {
                splits[s][i].push((t, arr.vertex(p)));
            }
        }
    }

    if a.sheet && b.sheet {
        sheets::outlines_cross(bodies, &index, &mut arr, &mut splits)?;
    }

    // A new vertex on one edge may lie on other edges too, of either body. Only where the bodies' boxes overlap can a
    // vertex be on the other body's edges, or be new, so only the vertices and edges there are looked at: a small
    // tool against a big part looks at a few of each, not every vertex against every edge.
    let room = 4.0 * MERGE;
    let overlap = Aabb {
        min: index[0].bounds.min.max(index[1].bounds.min) - Vec3::splat(room),
        max: index[0].bounds.max.min(index[1].bounds.max) + Vec3::splat(room),
    };
    let near: [Vec<usize>; 2] = [0, 1].map(|s| (0..bodies[s].edges.len()).filter(|&i| index[s].edge_boxes[i].inflated(2.0 * MERGE).overlaps(&overlap)).collect());
    for v in 0..arr.vertices.len() {
        crate::breaking::look();
        let p = arr.vertices[v];
        if !overlap.contains(p) {
            continue;
        }
        for s in 0..2 {
            for &i in &near[s] {
                let e = &bodies[s].edges[i];
                if index[s].edge_boxes[i].inflated(2.0 * MERGE).contains(p) && e.curve.could_be_within(p, e.t0, e.t1, MERGE) {
                    let (t, d) = e.curve.closest(p, e.t0, e.t1);
                    if d <= MERGE {
                        splits[s][i].push((t, v));
                    }
                }
            }
        }
    }

    // Step 3: cut every edge.
    let mut sub_edges: [Vec<Vec<Coedge>>; 2] = [Vec::new(), Vec::new()];
    for s in 0..2 {
        for (i, e) in bodies[s].edges.iter().enumerate() {
            let list = &mut splits[s][i];
            list.sort_by(|x, y| x.0.total_cmp(&y.0));
            // Keep each vertex once. The two end vertices keep their ends.
            let (first, last) = (vertex_map[s][e.v0], vertex_map[s][e.v1]);
            let mut order: Vec<(f64, usize)> = vec![(e.t0, first)];
            for &(t, v) in list.iter() {
                if v != first && v != last && !order.iter().any(|o| o.1 == v) {
                    order.push((t, v));
                }
            }
            if first == last {
                return Err(Error::NearDegenerate(format!(
                    "an edge of length {:e} collapsed to a point in the other body's tolerance",
                    (e.t1 - e.t0) * e.curve.speed_bound()
                )));
            }
            order.push((e.t1, last));
            let mut pieces = Vec::with_capacity(order.len() - 1);
            for w in order.windows(2) {
                pieces.push(arr.edge(&e.curve, w[0].0, w[1].0, w[0].1, w[1].1));
            }
            sub_edges[s].push(pieces);
        }
    }

    // The cut boundary of each face, loop by loop, in loop order.
    let mut boundaries: [Vec<Vec<Vec<Coedge>>>; 2] = [Vec::new(), Vec::new()];
    for s in 0..2 {
        for face in &bodies[s].faces {
            let mut loops = Vec::with_capacity(face.loops.len());
            for lp in &face.loops {
                let mut out = Vec::new();
                for c in lp {
                    let pieces = &sub_edges[s][c.edge];
                    if c.reversed {
                        out.extend(pieces.iter().rev().map(|x| x.flipped()));
                    } else {
                        out.extend(pieces.iter().copied());
                    }
                }
                loops.push(out);
            }
            boundaries[s].push(loops);
        }
    }

    // Step 4: intersect faces.
    let mut extras: [Vec<Vec<usize>>; 2] = [vec![Vec::new(); a.faces.len()], vec![Vec::new(); b.faces.len()]];
    let near_b = index[1].bounds.inflated(4.0 * TOL);
    let mut pairs: Vec<(usize, usize)> = Vec::new();
    for fa in 0..a.faces.len() {
        crate::breaking::look();
        // Each face's quick box first, so a face far from the other body is never bounded closely.
        if meeting == Meeting::Nowhere || is_shared(&shared[0].1, fa) || !index[0].face_box_overlaps(fa, &near_b) {
            continue;
        }
        let ba = index[0].face_box(fa).inflated(4.0 * TOL);
        for fb in 0..b.faces.len() {
            crate::breaking::look();
            if is_shared(&shared[1].1, fb) || !index[1].face_box_overlaps(fb, &ba) {
                continue;
            }
            pairs.push((fa, fb));
        }
    }
    // Where the surfaces meet is found for many pairs at once, and what's made of it one pair after another, in order.
    let slow = pairs.iter().filter(|&&(fa, fb)| is_slow(&a.faces[fa].surface) || is_slow(&b.faces[fb].surface)).count();
    let meet = |&(fa, fb): &(usize, usize)| surfaces_meet(a, b, &index, fa, fb, crossings);
    let mut met = crate::par::ahead(&pairs, slow >= 2, meet);
    for (i, pair) in pairs.iter().enumerate() {
        crate::breaking::look();
        let met = met.take(i, || meet(pair))?;
        intersect_faces(a, b, &index, pair.0, pair.1, met, &mut arr, &boundaries, &mut extras)?;
    }

    // Step 5: cut each face into regions.
    let mut pieces: Vec<Piece> = Vec::new();
    for s in 0..2 {
        if s == 1 && matches!(plan, Plan::Trim(_) | Plan::SplitSheet(_)) {
            continue;
        }
        for f in 0..bodies[s].faces.len() {
            crate::breaking::look();
            let face = &bodies[s].faces[f];
            let boundary = &boundaries[s][f];
            let on_boundary: HashSet<usize> = boundary.iter().flatten().map(|c| c.edge).collect();
            let inner: Vec<usize> = {
                let mut seen = HashSet::default();
                extras[s][f].iter().copied().filter(|e| !on_boundary.contains(e) && seen.insert(*e)).collect()
            };
            if inner.is_empty() {
                pieces.push(Piece { source: s, face: f, loops: boundary.clone() });
                continue;
            }
            let mut half: Vec<Coedge> = boundary.iter().flatten().copied().collect();
            for &e in &inner {
                half.push(Coedge { edge: e, reversed: false });
                half.push(Coedge { edge: e, reversed: true });
            }
            let fc = FaceChart { surface: &face.surface, chart: &face.chart, flipped: face.flipped };
            for loops in trace_faces(&fc, &arr.edges, &arr.vertices, &half)? {
                pieces.push(Piece { source: s, face: f, loops });
            }
        }
    }

    // Step 6: classify and select.
    let mut selected: Vec<(usize, bool)> = Vec::new(); // (piece, flip)
    match plan {
        Plan::Mutual(front) => return sheets::mutual(pieces, bodies, &index, &arr, &extras, front),
        Plan::Sheets(op) => return sheets::combined(pieces, bodies, &index, &arr, &extras, op),
        _ => {}
    }
    if let Plan::SplitSheet(front) = plan {
        let cut: HashSet<usize> = extras[0].iter().flatten().copied().collect();
        // A cut that ends inside a face parts nothing there, and tracing the face's pieces leaves it out.
        let used: HashSet<usize> = pieces.iter().flat_map(|p| p.loops.iter().flatten().map(|c| c.edge)).collect();
        if cut.iter().any(|e| !used.contains(e)) {
            return Err(Error::InvalidInput("the cutting sheet ends partway across the sheet, which would only slit it: it has to reach right across".into()));
        }
        let sides = sheet_sides(&pieces, a, b, &index[1], &arr, &cut)?;
        for (i, side) in sides.iter().enumerate() {
            if *side == Some(front) || (side.is_none() && !front) {
                selected.push((i, false));
            }
        }
        let body = assemble(&pieces, &selected, bodies, &arr, true)?;
        let body = simplify::simplify(body)?;
        validate(&body).map_err(Error::InvalidBody)?;
        if !body.faces.is_empty() {
            verify_meshable(&body, bodies)?;
        }
        return Ok(body);
    }
    let numbers: Vec<usize> = (0..pieces.len()).filter(|&i| plan != Plan::Split || pieces[i].source == 1).collect();
    let classify = |&i: &usize| classify_piece(&pieces[i], bodies, &index, &arr);
    let slow = bodies.iter().any(|b| b.faces.iter().any(|f| is_slow(&f.surface)));
    // Many plain pieces against many plain faces, as with a plate full of holes, add up as well.
    let many = numbers.len() * (a.faces.len() + b.faces.len()) >= 1_000_000;
    let mut classes = crate::par::ahead(&numbers, slow || many, classify);
    let mut classes = numbers.iter().enumerate().map(|(k, i)| classes.take(k, || classify(i)));
    let mut class_of_next = || classes.next().unwrap_or_else(|| Err(Error::Internal("a region was not classified".into())));
    for (i, piece) in pieces.iter().enumerate() {
        if plan == Plan::Split {
            // A sheet has no inside to sort the solid's pieces by: they all stay.
            if piece.source == 0 || class_of_next()? == Class::In {
                selected.push((i, false));
            }
            if piece.source == 1 && selected.last() == Some(&(i, false)) {
                selected.push((i, true));
            }
            continue;
        }
        let class = class_of_next()?;
        let keep = match plan {
            Plan::Solids(op, _) => match (op, piece.source, class) {
                (BoolOp::Union, 0, Class::Out | Class::OnSame) => Some(false),
                (BoolOp::Union, 1, Class::Out) => Some(false),
                (BoolOp::Intersect, 0, Class::In | Class::OnSame) => Some(false),
                (BoolOp::Intersect, 1, Class::In) => Some(false),
                (BoolOp::Subtract, 0, Class::Out | Class::OnOpposite) => Some(false),
                (BoolOp::Subtract, 1, Class::In) => Some(true),
                _ => None,
            },
            Plan::Trim(side) => match (side, class) {
                (Keep::Outside, Class::Out | Class::OnSame | Class::OnOpposite) => Some(false),
                (Keep::Inside, Class::In) => Some(false),
                _ => None,
            },
            Plan::Split | Plan::SplitSheet(_) | Plan::Mutual(_) | Plan::Sheets(_) => unreachable!("chosen above"),
        };
        if let Some(flip) = keep {
            selected.push((i, flip));
        }
    }

    if plan == Plan::Split {
        sheet_reaches_through(&pieces, &selected, &arr)?;
    }

    // Two solids with every edge whole, no corner shared, no face cut and every face outside the other are left as they were.
    if matches!(plan, Plan::Solids(BoolOp::Union, _)) {
        let corners: HashSet<usize> = vertex_map[0].iter().copied().collect();
        *touched = vertex_map[1].iter().any(|v| corners.contains(v))
            || sub_edges.iter().flatten().any(|pieces| pieces.len() > 1)
            || extras.iter().flatten().any(|e| !e.is_empty())
            || selected.len() != a.faces.len() + b.faces.len();
    }

    // Step 7: assemble.
    let body = assemble(&pieces, &selected, bodies, &arr, matches!(plan, Plan::Trim(_)))?;
    let body = simplify::simplify(body)?;
    validate(&body).map_err(Error::InvalidBody)?;
    match plan {
        Plan::Solids(op, Checks::Full) => {
            verify_meshable(&body, bodies)?;
            verify_membership(&index, &body, op, 40)?;
        }
        Plan::Solids(op, Checks::Interim) => verify_membership(&index, &body, op, 12)?,
        Plan::Trim(side) => {
            verify_meshable(&body, bodies)?;
            verify_trim(a, &index[1], &body, side)?;
        }
        // The pieces are checked against the solid once they're apart.
        Plan::Split => verify_meshable(&body, bodies)?,
        Plan::SplitSheet(_) | Plan::Mutual(_) | Plan::Sheets(_) => unreachable!("returned above"),
    }
    Ok(body)
}

/// Which side of the cutting sheet each piece of a sheet is on: true in front, the way the cutting sheet's faces face.
/// Next to a stretch of the cut, a point just into the piece says, by which side of the cutting face it's on there; across
/// the piece's other edges, its neighbours are on the same side. A piece the cut doesn't reach, nor anything joined to it,
/// has no side. One found on both sides is a slit, where the cutting sheet ends partway across, and is refused.
fn sheet_sides(pieces: &[Piece], a: &Body, b: &Body, index_b: &Index, arr: &Arrangement, cut: &HashSet<usize>) -> Result<Vec<Option<bool>>> {
    let size = a.rough_size().max(b.rough_size()).max(1.0);
    let mut side: Vec<Option<bool>> = vec![None; pieces.len()];
    let mut queue: Vec<usize> = Vec::new();
    let slit = || Error::InvalidInput("the cutting sheet ends partway across the sheet, which would only slit it: it has to reach right across".into());
    for (i, piece) in pieces.iter().enumerate() {
        let face = &a.faces[piece.face];
        for c in piece.loops.iter().flatten() {
            if !cut.contains(&c.edge) {
                continue;
            }
            let edge = &arr.edges[c.edge];
            let t = (edge.t0 + edge.t1) / 2.0;
            let mid = edge.curve.eval(t);
            let along = edge.curve.derivative(t).normalized() * if c.reversed { -1.0 } else { 1.0 };
            // A face's loops go round it anticlockwise about its outward normal, so it's on the left.
            let into = face.outward_normal(mid).cross(along).normalized();
            let probe = face.surface.project(mid + into * (1e-5 * size));
            // The cutting face through the cut there.
            let Some(g) = (0..b.faces.len()).filter(|&g| index_b.face_box_holds(g, mid, 1e-6 * size)).min_by(|&x, &y| b.faces[x].surface.sdf(mid).abs().total_cmp(&b.faces[y].surface.sdf(mid).abs())) else {
                continue;
            };
            let front = (probe - mid).dot(b.faces[g].outward_normal(mid)) > 0.0;
            match side[i] {
                None => {
                    side[i] = Some(front);
                    queue.push(i);
                }
                Some(s) if s != front => return Err(slit()),
                _ => {}
            }
        }
    }
    // Across the edges that aren't the cut.
    let mut by_edge: HashMap<usize, Vec<usize>> = HashMap::default();
    for (i, piece) in pieces.iter().enumerate() {
        for c in piece.loops.iter().flatten() {
            if !cut.contains(&c.edge) {
                by_edge.entry(c.edge).or_default().push(i);
            }
        }
    }
    while let Some(i) = queue.pop() {
        let here = side[i];
        for c in pieces[i].loops.iter().flatten() {
            let Some(next) = by_edge.get(&c.edge) else { continue };
            for &j in next {
                match side[j] {
                    None => {
                        side[j] = here;
                        queue.push(j);
                    }
                    s if s != here => return Err(slit()),
                    _ => {}
                }
            }
        }
    }
    Ok(side)
}

/// Cuts a sheet along another sheet that runs right across it: what's in front of the cutting sheet, the way its faces
/// face, and what's behind it, each as one body of however many sheets. A cutting sheet that ends partway across, which
/// would only slit it, is refused. Nothing in front and the whole sheet behind means the cutting sheet doesn't reach it.
pub fn split_sheet_by_sheet(sheet: &Body, cutter: &Body) -> Result<(Body, Body)> {
    if !sheet.sheet || !cutter.sheet {
        return Err(Error::InvalidInput("splitting a sheet along a sheet takes two sheets".into()));
    }
    let front = run(sheet, cutter, Plan::SplitSheet(true))?;
    if front.faces.is_empty() {
        return Ok((Body { sheet: true, ..Body::default() }, sheet.clone()));
    }
    let back = run(sheet, cutter, Plan::SplitSheet(false))?;
    Ok((front, back))
}

/// Refuses a split along a sheet that ends inside the solid. Where it does, the edge it ends at has only the sheet's piece
/// there, its two sides, and no face of the solid: the solid would be slit, not cut.
fn sheet_reaches_through(pieces: &[Piece], selected: &[(usize, bool)], arr: &Arrangement) -> Result<()> {
    let mut uses: HashMap<usize, (usize, usize)> = HashMap::default();
    for &(i, _) in selected {
        for c in pieces[i].loops.iter().flatten() {
            let entry = uses.entry(c.edge).or_default();
            if pieces[i].source == 0 {
                entry.0 += 1;
            } else {
                entry.1 += 1;
            }
        }
    }
    let mut ends: Vec<usize> = uses.iter().filter(|(_, &(solid, sheet))| solid == 0 && sheet == 2).map(|(&e, _)| e).collect();
    ends.sort_unstable();
    if let Some(&e) = ends.first() {
        let edge = &arr.edges[e];
        let p = edge.curve.eval((edge.t0 + edge.t1) / 2.0);
        return Err(Error::InvalidInput(format!(
            "the sheet ends inside the part, near ({:.4}, {:.4}, {:.4}), so it would only slit it: a split needs one that runs right through",
            p.x, p.y, p.z
        )));
    }
    Ok(())
}

/// Checks a cut sheet against what a cut is, by points on the original: one on the side kept has to be on the result, and one
/// that isn't must not be. This looks only at the original, the solid and the result, and so doesn't depend on how pieces
/// were found.
fn verify_trim(sheet: &Body, solid: &Index, result: &Body, side: Keep) -> Result<()> {
    let out = Index::new(result);
    let on_result = |p: Vec3| (0..result.faces.len()).any(|f| out.face_box_holds(f, p, 4.0 * TOL) && out.locate_on_face(f, p, 4.0 * TOL) != FaceLoc::Outside);
    let of_sheet = Index::new(sheet);
    for f in 0..sheet.faces.len() {
        let face = &sheet.faces[f];
        let (lo, hi) = sheet.face_chart_bounds(f);
        const GRID: usize = 7;
        for i in 0..GRID {
            for j in 0..GRID {
                let uv = v2(lo.x + (hi.x - lo.x) * (i as f64 + 0.5) / GRID as f64, lo.y + (hi.y - lo.y) * (j as f64 + 0.5) / GRID as f64);
                let p = face.surface.from_chart(&face.chart, uv);
                if of_sheet.locate_on_face(f, p, TOL) != FaceLoc::Inside {
                    continue;
                }
                let kept = match solid.locate_in_body(p) {
                    BodyLoc::Inside => side == Keep::Inside,
                    BodyLoc::Outside => side == Keep::Outside,
                    BodyLoc::OnFace(_) => continue,
                };
                if kept != on_result(p) {
                    return Err(Error::NearDegenerate(format!(
                        "the cut sheet is wrong at ({:.4}, {:.4}, {:.4}): a cut was probably missed at a tangency",
                        p.x, p.y, p.z
                    )));
                }
            }
        }
    }
    Ok(())
}

/// Identifies an edge by its geometry, so that an edge can be recognised across a
/// Boolean that renumbered it.
fn edge_signature(body: &Body, e: usize) -> u64 {
    let edge = &body.edges[e];
    let kind: u64 = match edge.curve {
        Curve::Line { .. } => 1,
        Curve::Circle { .. } => 2,
        Curve::Ellipse { .. } => 3,
        Curve::Sampled(_) => 4,
        Curve::Spline(_) => 5,
    };
    let (p, q) = (body.vertices[edge.v0], body.vertices[edge.v1]);
    let mut h: u64 = 0xcbf29ce484222325 ^ kind;
    for x in [p.x, p.y, p.z, q.x, q.y, q.z, edge.t1 - edge.t0] {
        h = (h ^ x.to_bits()).wrapping_mul(0x100000001b3);
        h ^= h >> 29;
    }
    h
}

/// A result can pass every topological check and still hold two edges that run
/// within tolerance of each other, for instance an intersection curve tangent to
/// a face boundary. Such a body can't be meshed or machined reliably, so it is
/// refused here rather than discovered later.
///
/// Meshing the whole body after every operation made long chains quadratic. A face with
/// no new edges was checked when it was made, so this triangulates only the faces that
/// have new ones. Only if one of those fails does it mesh the whole body for the final
/// verdict, since the mesher can often resolve a conflict with denser sampling.
pub(crate) fn verify_meshable(result: &Body, inputs: [&Body; 2]) -> Result<()> {
    if result.faces.is_empty() {
        return Ok(());
    }
    let mut known = HashSet::default();
    for body in inputs {
        for e in 0..body.edges.len() {
            known.insert(edge_signature(body, e));
        }
    }
    let is_new: Vec<bool> = (0..result.edges.len()).map(|e| !known.contains(&edge_signature(result, e))).collect();
    let mut bounds = Aabb::EMPTY;
    for &p in &result.vertices {
        bounds.add(p);
    }
    let params = crate::tess::TessParams::for_size(bounds.diagonal().max(1e-9));
    let changed_faces_mesh = (0..result.faces.len()).all(|f| {
        !result.faces[f].loops.iter().flatten().any(|c| is_new[c.edge])
            || crate::tess::face_meshes_cleanly(result, f, &is_new, &params)
    });
    if !changed_faces_mesh {
        // One flat face can be enough to say that the whole won't mesh, and is far quicker than meshing free-form ones.
        for f in (0..result.faces.len()).filter(|&f| matches!(result.faces[f].surface, Surface::Plane(_)) && result.faces[f].loops.iter().flatten().any(|c| is_new[c.edge])) {
            if let Some(e) = crate::tess::never_meshes(result, f, &params) {
                return Err(Error::NearDegenerate(format!("the result has edges too close to tell apart: {e}")));
            }
        }
        verify_by_meshing(result, &params)?;
    }
    Ok(())
}

fn verify_by_meshing(body: &Body, params: &crate::tess::TessParams) -> Result<()> {
    let mesh = crate::tess::tessellate(body, params)
        .map_err(|e| Error::NearDegenerate(format!("the result has edges too close to tell apart: {e}")))?;
    let open = if body.sheet && crate::tess::open_only_at_boundary(body, &mesh) { 0 } else { mesh.open_edge_count() };
    if open != 0 {
        let (p, _) = mesh.open_edges()[0];
        return Err(Error::NearDegenerate(format!(
            "the result has edges too close to tell apart near ({:.4}, {:.4}, {:.4}) ({open} mesh gaps)",
            p.x, p.y, p.z
        )));
    }
    Ok(())
}

/// Where the surfaces of two faces meet, near both faces, with a curve that has no closed form traced. This is the costly part
/// of cutting two faces along each other, and depends on nothing but the two, so it can be done for many pairs at once.
fn surfaces_meet(a: &Body, b: &Body, index: &[Index; 2], fa: usize, fb: usize, crossings: bool) -> Result<Ssi> {
    let (face_a, face_b) = (&a.faces[fa], &b.faces[fb]);
    let (ba, bb) = (&index[0].face_box(fa), &index[1].face_box(fb));
    let mut region = Aabb {
        min: v3(ba.min.x.max(bb.min.x), ba.min.y.max(bb.min.y), ba.min.z.max(bb.min.z)),
        max: v3(ba.max.x.min(bb.max.x), ba.max.y.min(bb.max.y), ba.max.z.min(bb.max.z)),
    };
    // A touching overlap can come out empty on some axis; give it a little depth.
    for (lo, hi) in [
        (&mut region.min.x, &mut region.max.x),
        (&mut region.min.y, &mut region.max.y),
        (&mut region.min.z, &mut region.max.z),
    ] {
        if *lo > *hi {
            let m = (*lo + *hi) / 2.0;
            *lo = m;
            *hi = m;
        }
    }
    let region = region.inflated(1e-6);

    let met = ssi::intersect(&face_a.surface, &face_b.surface, &region);
    if !matches!(met, Ssi::General) {
        return Ok(met);
    }
    // Trace over whichever face has the smaller chart window.
    let (la, ha) = a.face_chart_bounds(fa);
    let (lb, hb) = b.face_chart_bounds(fb);
    let area_a = (ha.x - la.x) * (ha.y - la.y);
    let area_b = (hb.x - lb.x) * (hb.y - lb.y);
    // A point matters if it is on or near both faces. The tolerance here is
    // generous because a suspect point need not lie exactly on the surfaces.
    let relevant = |p: Vec3| {
        let reach = (region.diagonal() * 1e-3).clamp(1e-4, 1e-2);
        let near = reach / 2.0;
        let qa = face_a.surface.project(p);
        let qb = face_b.surface.project(p);
        let (la, lb) = (index[0].locate_on_face(fa, qa, near), index[1].locate_on_face(fb, qb, near));
        if la == FaceLoc::Outside || lb == FaceLoc::Outside {
            return false;
        }
        if la == FaceLoc::Inside || lb == FaceLoc::Inside {
            return true;
        }
        // On the boundary of both. If the faces lie on opposite sides there,
        // they only touch at this point and no curve runs between them. Look
        // around the point for anywhere that is inside both.
        let n = face_a.surface.normal(qa);
        let e1 = n.any_perpendicular();
        let e2 = n.cross(e1);
        (0..24).any(|k| {
            let (s, c) = (k as f64 * TAU / 24.0).sine_cosine();
            let q = qa + (e1 * c + e2 * s) * reach;
            index[0].locate_on_face(fa, face_a.surface.project(q), 2.0 * TOL) == FaceLoc::Inside
                && index[1].locate_on_face(fb, face_b.surface.project(q), 2.0 * TOL) == FaceLoc::Inside
        })
    };
    // A free-form surface's distance takes a search and its chart doesn't, so its chart is the one to
    // trace over against anything else.
    let use_a = match (&face_a.surface, &face_b.surface) {
        (Surface::Free { .. }, Surface::Free { .. }) => area_a <= area_b,
        (Surface::Free { .. }, _) => true,
        (_, Surface::Free { .. }) => false,
        _ => area_a <= area_b,
    };
    let (one, two) = ((a, &index[0], fa), (b, &index[1], fb));
    let curves = if use_a { again::contour(one, two, (la, ha), &region, &relevant, crossings)? } else { again::contour(two, one, (lb, hb), &region, &relevant, crossings)? };
    Ok(Ssi::Curves { curves, crossings: Vec::new() })
}

/// Whether finding a point on a surface takes a search, so that work on it is worth sharing among the cores.
fn is_slow(surface: &Surface) -> bool {
    matches!(surface, Surface::Extruded { .. } | Surface::Revolved { .. } | Surface::Free { .. })
}

#[allow(clippy::too_many_arguments)]
fn intersect_faces(
    a: &Body,
    b: &Body,
    index: &[Index; 2],
    fa: usize,
    fb: usize,
    met: Ssi,
    arr: &mut Arrangement,
    boundaries: &[Vec<Vec<Vec<Coedge>>>; 2],
    extras: &mut [Vec<Vec<usize>>; 2],
) -> Result<()> {
    let (face_a, face_b) = (&a.faces[fa], &b.faces[fb]);
    let curves: Vec<SsiCurve>;
    let crossings: Vec<Vec3>;
    match met {
        Ssi::PartlyCoincident { at } => {
            // Only a problem where both faces actually are.
            let there = |s: usize, f: usize, face: &Face| index[s].locate_on_face(f, face.surface.project(at), 4.0 * TOL) != FaceLoc::Outside;
            if there(0, fa, face_a) && there(1, fb, face_b) {
                return Err(Error::NearDegenerate(format!(
                    "a {} and a {} run together over part of their width near ({:.4}, {:.4}, {:.4}), which isn't handled yet",
                    face_a.surface.name(),
                    face_b.surface.name(),
                    at.x,
                    at.y,
                    at.z
                )));
            }
            return Ok(());
        }
        Ssi::Coincident { .. } => {
            // Coincident surfaces: each face's edges imprint onto the other.
            for (s, f, other, g) in [(0usize, fa, 1usize, fb), (1, fb, 0, fa)] {
                for &c in boundaries[s][f].iter().flatten() {
                    let e = &arr.edges[c.edge];
                    let mid = e.curve.eval((e.t0 + e.t1) / 2.0);
                    if index[other].locate_on_face(g, mid, 2.0 * TOL) == FaceLoc::Inside {
                        extras[other][g].push(c.edge);
                    }
                }
            }
            return Ok(());
        }
        Ssi::Curves { curves: c, crossings: x } => {
            curves = c;
            crossings = x;
        }
        Ssi::General => unreachable!("traced by `surfaces_meet`"),
    }
    if curves.is_empty() {
        return Ok(());
    }

    // Vertices on either face's boundary that lie on both surfaces.
    let mut candidates: Vec<usize> = Vec::new();
    for &(s, f) in &[(0usize, fa), (1usize, fb)] {
        for c in boundaries[s][f].iter().flatten() {
            for v in [arr.edges[c.edge].v0, arr.edges[c.edge].v1] {
                let p = arr.vertices[v];
                if face_a.surface.sdf(p).abs() <= 2.0 * MERGE
                    && face_b.surface.sdf(p).abs() <= 2.0 * MERGE
                    && !candidates.contains(&v)
                {
                    candidates.push(v);
                }
            }
        }
    }
    // A curve is cut where it crosses another, wherever that is. Where the surfaces just touch, no piece can run through it,
    // and if it's off these faces, nothing uses the vertex.
    for x in crossings {
        let v = arr.vertex(x);
        if !candidates.contains(&v) {
            candidates.push(v);
        }
    }

    for sc in &curves {
        let mut on_curve: Vec<(f64, usize)> = Vec::new();
        for &v in &candidates {
            if !sc.curve.could_be_within(arr.vertices[v], sc.t0, sc.t1, 3.0 * MERGE) {
                continue;
            }
            let (t, d) = sc.curve.closest(arr.vertices[v], sc.t0, sc.t1);
            if d <= 3.0 * MERGE {
                on_curve.push((t, v));
            }
        }
        on_curve.sort_by(|x, y| x.0.total_cmp(&y.0));
        on_curve.dedup_by_key(|x| x.1);

        let pieces = curve_pieces(sc, &on_curve, arr, face_a, face_b)?;
        for (curve, ta, tb, va, vb) in pieces {
            if va == vb {
                continue;
            }
            // Keep the piece only where it lies in both faces.
            let inside = |f: f64| {
                let p = curve.eval(ta + (tb - ta) * f);
                (index[0].locate_on_face(fa, p, 2.0 * TOL), index[1].locate_on_face(fb, p, 2.0 * TOL))
            };
            let (la, lb) = inside(0.5);
            if la == FaceLoc::Outside || lb == FaceLoc::Outside {
                continue;
            }
            let c = arr.edge(&curve, ta, tb, va, vb);
            extras[0][fa].push(c.edge);
            extras[1][fb].push(c.edge);
        }
    }
    Ok(())
}

type RawPiece = (Curve, f64, f64, usize, usize);

/// Splits an intersection curve at the vertices on it.
fn curve_pieces(
    sc: &SsiCurve,
    on_curve: &[(f64, usize)],
    arr: &mut Arrangement,
    fa: &Face,
    fb: &Face,
) -> Result<Vec<RawPiece>> {
    if let Curve::Sampled(s) = &sc.curve {
        return sampled_pieces(s, sc.closed, on_curve, arr, fa, fb);
    }
    let mut out = Vec::new();
    if sc.closed {
        let mut stops: Vec<(f64, usize)> = on_curve.to_vec();
        match stops.len() {
            0 => {
                // A loop that crosses no boundary. It needs vertices of its own,
                // but only if it actually lies in both faces, which the caller
                // tests per piece. Two pieces, because no edge is a closed loop.
                let (p, q) = (sc.curve.eval(0.0), sc.curve.eval(PI));
                let (v, w) = (arr.vertex(p), arr.vertex(q));
                stops.push((0.0, v));
                stops.push((PI, w));
            }
            1 => {
                let t = stops[0].0;
                let q = sc.curve.eval(t + PI);
                let w = arr.vertex(q);
                stops.push((t + PI, w));
            }
            _ => {}
        }
        for i in 0..stops.len() {
            let (ta, va) = stops[i];
            let (tb, vb) = if i + 1 < stops.len() { stops[i + 1] } else { (stops[0].0 + TAU, stops[0].1) };
            out.push((sc.curve.clone(), ta, tb, va, vb));
        }
    } else {
        for w in on_curve.windows(2) {
            out.push((sc.curve.clone(), w[0].0, w[1].0, w[0].1, w[1].1));
        }
    }
    Ok(out)
}

/// Cuts a sampled curve at vertices. Each piece becomes its own sampled curve that
/// starts and ends exactly at its vertices.
fn sampled_pieces(
    s: &crate::curve::SampledCurve,
    closed: bool,
    on_curve: &[(f64, usize)],
    arr: &mut Arrangement,
    fa: &Face,
    fb: &Face,
) -> Result<Vec<RawPiece>> {
    let n = s.points.len();
    let mut stops: Vec<(f64, usize)> = on_curve.to_vec();
    if closed {
        if stops.is_empty() {
            let (v, w) = (arr.vertex(s.points[0]), arr.vertex(s.points[n / 2]));
            stops.push((0.0, v));
            stops.push(((n / 2) as f64, w));
        } else if stops.len() == 1 {
            let t = (stops[0].0 + (n as f64 - 1.0) / 2.0).rem_euclid(n as f64 - 1.0);
            let w = arr.vertex(s.eval(t));
            stops.push((t, w));
            stops.sort_by(|x, y| x.0.total_cmp(&y.0));
        }
    }
    let build = |ta: f64, tb: f64, va: usize, vb: usize, arr: &Arrangement| -> Result<Curve> {
        let mut pts = vec![arr.vertices[va]];
        // Walk samples from ta to tb, wrapping past the end on a closed curve.
        let period = (n - 1) as f64;
        let end = if tb >= ta { tb } else { tb + period };
        let mut k = ta.floor() + 1.0;
        while k < end - 1e-6 {
            if k > ta + 1e-6 {
                let idx = (k as usize) % (n - 1).max(1);
                pts.push(s.points[if closed { idx } else { k as usize }]);
            }
            k += 1.0;
        }
        pts.push(arr.vertices[vb]);
        // Drop near-duplicate neighbours from snapping onto vertices.
        let mut clean: Vec<Vec3> = Vec::with_capacity(pts.len());
        for (i, p) in pts.iter().enumerate() {
            let last = i + 1 == pts.len();
            if clean.last().is_some_and(|q: &Vec3| q.dist(*p) < 4.0 * TOL) {
                if last {
                    *clean.last_mut().unwrap() = *p;
                }
                continue;
            }
            clean.push(*p);
        }
        if clean.len() < 2 {
            let p = arr.vertices[vb];
            return Err(Error::NearDegenerate(format!("two points along an intersection are too close together to tell apart near ({:.4}, {:.4}, {:.4})", p.x, p.y, p.z)));
        }
        if clean.len() == 2 {
            let m = crate::surface::refine_on_two(&fa.surface, &fb.surface, clean[0].lerp(clean[1], 0.5))
                .unwrap_or_else(|| clean[0].lerp(clean[1], 0.5));
            clean.insert(1, m);
        }
        ssi::sampled_from_points(clean, &s.surfaces.0, &s.surfaces.1)
    };
    let mut out = Vec::new();
    let count = stops.len();
    let pairs = if closed { count } else { count.saturating_sub(1) };
    for i in 0..pairs {
        let (ta, va) = stops[i];
        let (tb, vb) = stops[(i + 1) % count];
        if va == vb {
            continue;
        }
        let curve = build(ta, tb, va, vb, arr)?;
        let last = match &curve {
            Curve::Sampled(c) => (c.points.len() - 1) as f64,
            _ => 1.0,
        };
        out.push((curve, 0.0, last, va, vb));
    }
    Ok(out)
}

fn classify_piece(piece: &Piece, bodies: [&Body; 2], index: &[Index; 2], arr: &Arrangement) -> Result<Class> {
    crate::breaking::look();
    let face = &bodies[piece.source].faces[piece.face];
    let other = 1 - piece.source;
    // A face entirely outside the other body's bounding box needs no testing. In a
    // chain of local operations this is most faces.
    if !index[piece.source].face_box_overlaps(piece.face, &index[other].bounds.inflated(4.0 * TOL)) {
        return Ok(Class::Out);
    }
    let size = index[0].bounds.diagonal().max(index[1].bounds.diagonal());
    // A few well-placed points settle most regions. If they don't all agree, or there are too few, the
    // thorough search decides, so choosing quickly can't cause a refusal the thorough way wouldn't.
    let quick = interior_points(&face.surface, &face.chart, &arr.edges, &piece.loops, 4, true);
    if quick.len() >= 4 {
        if let Some(class) = unanimous(&quick, face, bodies, index, other, size) {
            return Ok(class);
        }
    }
    let mut answer: Option<Class> = None;
    let mut clean_samples = 0;
    let mut touching = None;
    // Every clean sample must agree. A region that is partly inside and partly
    // outside means an intersection curve was missed, and the region should have
    // been cut, so that is an error however plausible the rest looks.
    let samples = interior_points(&face.surface, &face.chart, &arr.edges, &piece.loops, 8, false);
    if samples.is_empty() {
        return Err(Error::Internal("a face region has no interior point".into()));
    }
    for uv in samples {
        let p = face.surface.from_chart(&face.chart, uv);
        let class = match index[other].locate_in_body(p) {
            BodyLoc::Inside => Class::In,
            BodyLoc::Outside => Class::Out,
            BodyLoc::OnFace(g) => {
                let of = &bodies[other].faces[g];
                if ssi::coincident(&face.surface, &of.surface, size).is_none() {
                    // A point of contact, not the region's real relation.
                    touching = Some((p, g));
                    continue;
                }
                if face.outward_normal(p).dot(of.outward_normal(p)) > 0.0 {
                    Class::OnSame
                } else {
                    Class::OnOpposite
                }
            }
        };
        match answer {
            None => answer = Some(class),
            Some(a) if a != class => {
                return Err(Error::NearDegenerate(format!(
                    "a region of the {} crosses the other body but was not cut there, near ({:.4}, {:.4}, {:.4}). The surfaces are probably tangent",
                    face.surface.name(),
                    p.x,
                    p.y,
                    p.z
                )));
            }
            Some(_) => {}
        }
        clean_samples += 1;
        if clean_samples == 4 {
            break;
        }
    }
    if let Some(a) = answer {
        return Ok(a);
    }
    let (p, g) = touching.unwrap_or((Vec3::ZERO, 0));
    Err(Error::NearDegenerate(format!(
        "a region of {} {} ({}) touches {} of the other body at ({:.6}, {:.6}, {:.6}) wherever it was sampled",
        if piece.source == 0 { "A" } else { "B" },
        piece.face,
        face.surface.name(),
        g,
        p.x,
        p.y,
        p.z,
    )))
}

/// Checks the result against its definition at sampled points: a point is in A+B
/// exactly when it is in A or in B, and so on. This doesn't depend on anything the
/// Boolean computed, so it catches errors the topology checks can't see. Half the
/// points go where the two bodies overlap, since that is where mistakes happen.
/// The class all of these chart points give, if they all give one cleanly.
fn unanimous(samples: &[Vec2], face: &Face, bodies: [&Body; 2], index: &[Index; 2], other: usize, size: f64) -> Option<Class> {
    let mut answer = None;
    for &uv in samples {
        let p = face.surface.from_chart(&face.chart, uv);
        let class = match index[other].locate_in_body(p) {
            BodyLoc::Inside => Class::In,
            BodyLoc::Outside => Class::Out,
            BodyLoc::OnFace(g) => {
                let of = &bodies[other].faces[g];
                ssi::coincident(&face.surface, &of.surface, size)?;
                if face.outward_normal(p).dot(of.outward_normal(p)) > 0.0 {
                    Class::OnSame
                } else {
                    Class::OnOpposite
                }
            }
        };
        match answer {
            None => answer = Some(class),
            Some(a) if a != class => return None,
            Some(_) => {}
        }
    }
    answer
}

fn verify_membership(index: &[Index; 2], result: &Body, op: BoolOp, points: usize) -> Result<()> {
    let out = Index::new(result);
    let mut all = index[0].bounds;
    all.union(&index[1].bounds);
    let (a, b) = (&index[0].bounds, &index[1].bounds);
    let overlap = Aabb {
        min: v3(a.min.x.max(b.min.x), a.min.y.max(b.min.y), a.min.z.max(b.min.z)),
        max: v3(a.max.x.min(b.max.x), a.max.y.min(b.max.y), a.max.z.min(b.max.z)),
    };
    let usable = overlap.min.x < overlap.max.x && overlap.min.y < overlap.max.y && overlap.min.z < overlap.max.z;
    let mut rng = Rng::new(0xC0FFEE);
    let points: Vec<Vec3> = (0..points)
        .map(|i| {
            let bx = if usable && i % 2 == 0 { &overlap } else { &all };
            v3(rng.range(bx.min.x, bx.max.x), rng.range(bx.min.y, bx.max.y), rng.range(bx.min.z, bx.max.z))
        })
        .collect();
    let check = |&p: &Vec3| -> Result<()> {
        let inside = |loc: BodyLoc| match loc {
            BodyLoc::Inside => Some(true),
            BodyLoc::Outside => Some(false),
            BodyLoc::OnFace(_) => None,
        };
        let (Some(ina), Some(inb), Some(got)) =
            (inside(index[0].locate_in_body(p)), inside(index[1].locate_in_body(p)), inside(out.locate_in_body(p)))
        else {
            return Ok(());
        };
        let want = match op {
            BoolOp::Union => ina || inb,
            BoolOp::Subtract => ina && !inb,
            BoolOp::Intersect => ina && inb,
        };
        if got != want {
            return Err(Error::NearDegenerate(format!(
                "the result is wrong at ({:.4}, {:.4}, {:.4}): an intersection was probably missed at a tangency",
                p.x, p.y, p.z
            )));
        }
        Ok(())
    };
    let slow = result.faces.iter().any(|f| is_slow(&f.surface));
    let mut checked = crate::par::ahead(&points, slow, check);
    for (i, p) in points.iter().enumerate() {
        checked.take(i, || check(p))?;
    }
    Ok(())
}

/// Builds the result body from the selected regions.
fn assemble(pieces: &[Piece], selected: &[(usize, bool)], bodies: [&Body; 2], arr: &Arrangement, open: bool) -> Result<Body> {
    // Final loops per selected region.
    struct Out {
        surface: Surface,
        flipped: bool,
        chart: Chart,
        tag: FaceTag,
        origin: FaceOrigin,
        loops: Vec<Vec<Coedge>>,
    }
    let mut faces: Vec<Out> = Vec::with_capacity(selected.len());
    for &(i, flip) in selected {
        let piece = &pieces[i];
        let f = &bodies[piece.source].faces[piece.face];
        let loops = if flip {
            piece.loops.iter().map(|l| l.iter().rev().map(|c| c.flipped()).collect()).collect()
        } else {
            piece.loops.clone()
        };
        faces.push(Out { surface: f.surface.clone(), flipped: f.flipped != flip, chart: f.chart, tag: f.tag, origin: f.origin.clone(), loops });
    }

    // Each use of an arrangement edge: (face, loop, position, reversed).
    let mut uses: HashMap<usize, Vec<(usize, usize, usize, bool)>> = HashMap::default();
    for (fi, f) in faces.iter().enumerate() {
        for (li, l) in f.loops.iter().enumerate() {
            for (k, c) in l.iter().enumerate() {
                uses.entry(c.edge).or_default().push((fi, li, k, c.reversed));
            }
        }
    }

    let mut body = Body { tolerance: bodies[0].tolerance.max(bodies[1].tolerance), sheet: open, ..Body::default() };
    // Build edges. Normally one per arrangement edge. Where several faces meet at
    // an edge, pair them around it so each wedge of material gets its own copy.
    let mut assign: HashMap<(usize, usize, usize), usize> = HashMap::default();
    let mut edge_ids: Vec<usize> = uses.keys().copied().collect();
    edge_ids.sort_unstable();
    for ae in edge_ids {
        let list = &uses[&ae];
        let e = &arr.edges[ae];
        let pairs: Vec<Vec<(usize, usize, usize, bool)>> = if list.len() == 2 || (open && list.len() == 1) {
            vec![list.clone()]
        } else if list.len().is_multiple_of(2) && list.len() >= 4 {
            let mid = e.curve.eval((e.t0 + e.t1) / 2.0);
            let tangent = e.curve.derivative((e.t0 + e.t1) / 2.0).normalized();
            let u = tangent.any_perpendicular();
            let v = tangent.cross(u);
            let mut around: Vec<(f64, bool, (usize, usize, usize, bool))> = Vec::with_capacity(list.len());
            for &entry in list {
                let f = &faces[entry.0];
                let n = if f.flipped { -f.surface.normal(mid) } else { f.surface.normal(mid) };
                let dir = if entry.3 { -tangent } else { tangent };
                // The face lies to the left of its loop direction, seen from outside.
                let into = n.cross(dir);
                // Sort by where the face actually goes a short way from the edge, so
                // that faces tangent along the edge still sort by their curvature.
                let reach = (e.t1 - e.t0) * e.curve.speed_bound() * 1e-3;
                let away = f.surface.project(mid + into * reach) - mid;
                let angle = away.dot(v).atan2(away.dot(u));
                // Does material lie on the increasing-angle side of this face?
                let material_ahead = tangent.cross(into).dot(-n) > 0.0;
                around.push((angle, material_ahead, entry));
            }
            // Two faces leaving the edge the same way, as a sheet's two sides do when a split keeps both, have no material
            // between them: the one with material behind it comes first, so that each pairs with its neighbour beyond.
            around.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)));
            let n = around.len();
            let start = around
                .iter()
                .position(|x| x.1)
                .ok_or_else(|| Error::Internal("non-manifold edge with no material between its faces".into()))?;
            let mut groups = Vec::new();
            for k in 0..n / 2 {
                let x = around[(start + 2 * k) % n];
                let y = around[(start + 2 * k + 1) % n];
                if !x.1 || y.1 {
                    return Err(Error::Internal("faces around a non-manifold edge do not alternate".into()));
                }
                groups.push(vec![x.2, y.2]);
            }
            groups
        } else {
            return Err(Error::Internal(format!("the result does not close: an edge is used by {} faces", list.len())));
        };
        for group in pairs {
            // Vertices are placeholders here; they are resolved below.
            body.edges.push(e.clone());
            let id = body.edges.len() - 1;
            for entry in group {
                assign.insert((entry.0, entry.1, entry.2), id);
            }
        }
    }

    // Separate pinches. Each edge end belongs to a fan of faces at its vertex, and
    // consecutive coedges of a loop share a fan. A vertex with several fans becomes
    // several vertices, one per fan.
    let mut parent: Vec<usize> = (0..body.edges.len() * 2).collect();
    fn find(p: &mut [usize], x: usize) -> usize {
        let mut r = x;
        while p[r] != r {
            p[r] = p[p[r]];
            r = p[r];
        }
        r
    }
    let end_node = |edge: usize, c_rev: bool, at_end: bool| -> usize {
        // Node 2e is the edge's v0 end, node 2e + 1 its v1 end.
        let is_v1 = c_rev != at_end;
        edge * 2 + usize::from(is_v1)
    };
    for (fi, f) in faces.iter().enumerate() {
        for (li, l) in f.loops.iter().enumerate() {
            for k in 0..l.len() {
                let k2 = (k + 1) % l.len();
                let (e1, e2) = (assign[&(fi, li, k)], assign[&(fi, li, k2)]);
                let n1 = end_node(e1, l[k].reversed, true);
                let n2 = end_node(e2, l[k2].reversed, false);
                let (r1, r2) = (find(&mut parent, n1), find(&mut parent, n2));
                if r1 != r2 {
                    parent[r1] = r2;
                }
            }
        }
    }
    let mut vertex_of_fan: HashMap<usize, usize> = HashMap::default();
    for e in 0..body.edges.len() {
        for (end, node) in [(0, e * 2), (1, e * 2 + 1)] {
            let r = find(&mut parent, node);
            let av = if end == 0 { body.edges[e].v0 } else { body.edges[e].v1 };
            let id = *vertex_of_fan.entry(r).or_insert_with(|| {
                body.vertices.push(arr.vertices[av]);
                body.vertices.len() - 1
            });
            if end == 0 {
                body.edges[e].v0 = id;
            } else {
                body.edges[e].v1 = id;
            }
        }
    }

    for (fi, f) in faces.into_iter().enumerate() {
        let loops = f
            .loops
            .iter()
            .enumerate()
            .map(|(li, l)| {
                l.iter().enumerate().map(|(k, c)| Coedge { edge: assign[&(fi, li, k)], reversed: c.reversed }).collect()
            })
            .collect();
        body.faces.push(Face { surface: f.surface, flipped: f.flipped, chart: f.chart, loops, tag: f.tag, origin: f.origin });
    }
    body.compute_shells();
    Ok(body)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Where most of two bodies is the same, not looking there leaves the result as it is, to the last bit.
    #[test]
    fn subtracting_what_is_alike_gives_what_subtracting_does() {
        let up = crate::build::cylinder(&Frame::WORLD, 10.0, 40.0, 1).unwrap();
        let across = crate::build::cylinder(&Frame::new(v3(0.0, -30.0, 0.0), Vec3::Y, Vec3::X), 14.0, 60.0, 2).unwrap();
        let tee = union(&up, &across).unwrap();
        let at = |x: f64, y: f64, z: f64| crate::build::box_solid(&Frame { origin: v3(x, y, z), ..Frame::WORLD }, 4.0, 4.0, 4.0, 3).unwrap();
        // On an edge, on the traced one where the two meet, and on two at once.
        let tools = [at(8.0, -2.0, 38.0), at(8.0, -2.0, 8.0), union(&at(-2.0, -31.0, 11.0), &at(-2.0, 27.0, 11.0)).unwrap()];
        for tool in &tools {
            let cut = subtract(&tee, tool).unwrap();
            let shared = in_both([&tee, &cut]);
            assert!(shared[0].0.iter().any(|s| *s) && shared[0].1.iter().any(|s| *s) && shared[1].1.iter().any(|s| !*s));
            let (piece, quick) = (subtract(&tee, &cut).unwrap(), subtract_alike(&tee, &cut).unwrap());
            assert!(!piece.faces.is_empty());
            assert_eq!(format!("{quick:?}"), format!("{piece:?}"));
        }
    }
}
