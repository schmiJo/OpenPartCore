//! Sheet metal from what isn't it yet, and changes to how a sheet hangs together: turning an ordinary part into sheet
//! metal, joining two walls with a bend, and ripping a wall along a line.
//!
//! A part is turned into sheet metal by its faces. Each flat face kept becomes a wall, the face with a thickness put
//! behind it, so its holes and notches come with it. Where two kept faces meet at an edge, that edge is a bend, and both
//! walls are cut back for it, or a rip, and one of them is cut back clear of the other. A round face kept between flat ones
//! it goes smoothly into is a bend already. Everything else of the part goes.

use crate::sheet_metal::{add_new, at3, relief_beside, Fold, Past, Piece, Relief, ReliefKind};
use crate::*;
use coreshape::boolean::{intersect, subtract, union};
use coreshape::build::{box_solid, extrude, SLOT_END_CAP, SLOT_SEG_BASE, SLOT_START_CAP};
use coreshape::curve::Curve;
use coreshape::flat::flat_face_profile;
use coreshape::mass::mass_properties;
use coreshape::profile::{PathBuilder, Profile, Seg};
use coreshape::surface::Surface;
use coreshape::topo::{Coedge, FaceTag};

/// The sizes a part is turned into sheet metal with. `radius` gives each bend's.
pub(crate) struct ConvertSizes<'a> {
    pub t: f64,
    pub gap: f64,
    /// Put the thickness outside the faces, rather than behind them.
    pub flip: bool,
    /// What's cut out beside a bend's end where the wall goes on past it.
    pub relief: Relief,
    pub radius: &'a dyn Fn(u32) -> Result<f64>,
}

/// A kept face: its place in the list it was picked in, and in the part.
#[derive(Clone, Copy)]
struct Kept {
    entry: u32,
    face: usize,
}

/// What a kept face's edge is to the face across it.
#[derive(Clone, Copy)]
enum Joint {
    /// The face across isn't kept.
    Free,
    /// The sheet goes on smoothly.
    Smooth,
    /// A bend by `angle`, with this face on its outside or its inside.
    Bend { angle: f64, outside: bool },
    /// A rip, `angle` between the walls' normals. `over` says this wall keeps its edge.
    Rip { angle: f64, outside: bool, over: bool },
}

/// One bend between two kept flat faces: the edges they share.
struct Fold2 {
    a: usize,
    b: usize,
    edges: Vec<usize>,
}

/// A stretch of a line.
type Stretch = (f64, f64);

fn overlap(a: &[Stretch], b: &[Stretch]) -> Vec<Stretch> {
    let mut out = Vec::new();
    for x in a {
        for y in b {
            let s = (x.0.max(y.0), x.1.min(y.1));
            if s.1 - s.0 > MIN_FEATURE {
                out.push(s);
            }
        }
    }
    out.sort_by(|x, y| x.0.total_cmp(&y.0));
    out
}

/// Turns the faces `kept` of a part into sheet metal, with a bend at each of `bend_edges` and a rip at every other edge
/// two of them share. Gives the sheet and how many bends it has: those at edges first, by the places of their two
/// faces in the list, and then the round faces kept, by theirs.
pub(crate) fn convert(body: &Body, picked: &[(u32, usize)], bend_edges: &[usize], sizes: &ConvertSizes, tag: u32) -> Result<(Body, u32)> {
    let (t, gap) = (sizes.t, sizes.gap);
    let uses = body.edge_uses();
    let size = body.aabb().diagonal().max(1.0);
    let tol = 1e-7 * size;
    let kept: Vec<Kept> = picked.iter().map(|&(entry, face)| Kept { entry, face }).collect();
    let of_face = |f: usize| kept.iter().position(|k| k.face == f);
    let middle = |e: usize| body.edges[e].eval_mid();
    let normal = |f: usize, e: usize| body.faces[f].outward_normal(middle(e));
    for k in &kept {
        if !matches!(body.faces[k.face].surface, Surface::Plane(_) | Surface::Cylinder { .. }) {
            return Err(Error::Unsupported(format!(
                "the face at {} is neither flat nor round, and sheet metal is made of flat walls and round bends",
                at3(body.face_aabb(k.face).center())
            )));
        }
    }
    if !kept.iter().any(|k| matches!(body.faces[k.face].surface, Surface::Plane(_))) {
        return Err(Error::InvalidInput("sheet metal needs a flat face to keep, which it's laid flat from".into()));
    }
    let past_walls = kept.iter().map(|k| k.entry + 1).max().unwrap_or(0);
    if past_walls as usize + 2 * (bend_edges.len() + kept.len()) > MAX_EXTRUDED_FACES {
        return Err(Error::Unsupported("that's more faces and bends than a part can be turned into sheet metal with".into()));
    }
    // What each edge of a kept face is.
    let is_flat = |f: usize| matches!(body.faces[f].surface, Surface::Plane(_));
    let joint = |at: usize, c: &Coedge| -> Result<Joint> {
        let f = kept[at].face;
        let Some(g) = uses[c.edge].iter().map(|u| u.0).find(|&g| g != f) else { return Ok(Joint::Free) };
        let Some(other) = of_face(g) else { return Ok(Joint::Free) };
        let (n, m) = (normal(f, c.edge), normal(g, c.edge));
        if n.dot(m) > 1.0 - 1e-9 {
            return Ok(Joint::Smooth);
        }
        let where_ = at3(middle(c.edge));
        if !is_flat(f) || !is_flat(g) {
            return Err(Error::Unsupported(format!("the round face kept at {where_} doesn't go smoothly into the face beside it, so it isn't a bend")));
        }
        let angle = n.cross(m).norm().atan2(n.dot(m));
        if angle > PI - 1e-6 {
            return Err(Error::Unsupported(format!("the two faces at {where_} fold right back on each other, which leaves no room for a sheet")));
        }
        let along = body.vertices[body.end_vertex(*c)] - body.vertices[body.start_vertex(*c)];
        let convex = m.dot(n.cross(along)) < 0.0;
        // The sheet is behind the faces, so at an outside corner they're the outside of the bend.
        let outside = convex != sizes.flip;
        Ok(if bend_edges.contains(&c.edge) { Joint::Bend { angle, outside } } else { Joint::Rip { angle, outside, over: at < other } })
    };
    // The bends at edges, by their faces, so that one with a notch in it is still one.
    let mut folds: Vec<Fold2> = Vec::new();
    for &e in bend_edges {
        let faces: Vec<usize> = uses[e].iter().filter_map(|u| of_face(u.0)).collect();
        let [a, b] = faces.as_slice() else {
            return Err(Error::InvalidInput(format!("the edge to bend at {} isn't between two of the faces kept", at3(middle(e)))));
        };
        let (a, b) = (*a.min(b), *a.max(b));
        if !is_flat(kept[a].face) || !is_flat(kept[b].face) || normal(kept[a].face, e).dot(normal(kept[b].face, e)) > 1.0 - 1e-9 {
            return Err(Error::InvalidInput(format!("the edge at {} is smooth, so there's nothing to bend there", at3(middle(e)))));
        }
        match folds.iter_mut().find(|f| (f.a, f.b) == (a, b)) {
            Some(f) => f.edges.push(e),
            None => folds.push(Fold2 { a, b, edges: vec![e] }),
        }
    }
    folds.sort_by_key(|f| (kept[f.a].entry, kept[f.b].entry, f.a, f.b));
    let radius_of: Vec<f64> = (0..folds.len() as u32).map(|n| (sizes.radius)(n)).collect::<Result<_>>()?;
    if let Some(r) = radius_of.iter().find(|r| !(**r >= MIN_FEATURE)) {
        return Err(Error::InvalidInput(format!("a bend radius has to be more than 0, not {r}")));
    }
    let fold_at = |e: usize| folds.iter().position(|f| f.edges.contains(&e));
    // How far back from its edge a wall is cut, there.
    let loss = |c: &Coedge, j: Joint| -> f64 {
        match j {
            Joint::Free | Joint::Smooth => 0.0,
            Joint::Bend { angle, outside } => {
                let r = radius_of[fold_at(c.edge).expect("found above")];
                (r + if outside { t } else { 0.0 }) * (angle / 2.0).tan()
            }
            Joint::Rip { over: true, .. } => 0.0,
            // The gap clear of the other wall at its nearest: its inside corner, or its inside where they fold back sharply.
            Joint::Rip { angle, outside: true, .. } if angle <= PI / 2.0 => t * angle.sin() + gap,
            Joint::Rip { angle, outside: true, .. } => (t + gap - t * angle.cos()) / angle.sin(),
            // They lean apart from the edge they share.
            Joint::Rip { angle, outside: false, .. } => gap / angle.sin().max(if angle > PI / 2.0 { 0.0 } else { 1.0 }),
        }
    };
    let name = |mut b: Body, tag: &dyn Fn(u32) -> (FaceTag, Vec<FaceTag>)| {
        for f in &mut b.faces {
            (f.tag, f.origin.between) = tag(f.tag.slot);
        }
        b
    };
    let slot = |slot: u32| FaceTag { feature: tag, slot };
    // The walls.
    let mut walls: Vec<Option<Body>> = Vec::with_capacity(kept.len());
    for (at, k) in kept.iter().enumerate() {
        if !is_flat(k.face) {
            walls.push(None);
            continue;
        }
        let face = &body.faces[k.face];
        let (frame, profile, coedges) = flat_face_profile(body, k.face)?;
        let across = |c: &Coedge| uses[c.edge].iter().map(|u| body.faces[u.0].tag).zip(uses[c.edge].iter()).find(|(_, u)| u.0 != k.face).map(|(t, _)| t);
        let made = extrude(&profile, &frame, if sizes.flip { t } else { -t }, tag)?;
        let wall_tag = FeatureId(tag).wall(k.entry).tag();
        let mut wall = name(made, &|s| {
            if s >= SLOT_SEG_BASE {
                (wall_tag, across(&coedges[(s - SLOT_SEG_BASE) as usize]).into_iter().collect())
            } else {
                // `start` is the face that was kept, whichever way the thickness goes, and an extrusion that goes backwards
                // starts at its far end.
                let s = match (sizes.flip, s) {
                    (false, SLOT_START_CAP) => SLOT_END_CAP,
                    (false, SLOT_END_CAP) => SLOT_START_CAP,
                    _ => s,
                };
                (slot(s), vec![face.tag])
            }
        });
        for lp in &face.loops {
            let joints: Vec<Joint> = lp.iter().map(|c| joint(at, c)).collect::<Result<_>>()?;
            for (i, c) in lp.iter().enumerate() {
                let cut = loss(c, joints[i]);
                if cut <= 0.0 {
                    continue;
                }
                if !matches!(body.edges[c.edge].curve, Curve::Line { .. }) {
                    return Err(Error::Unsupported(format!("two of the faces kept meet along a curve at {}, which can be neither a bend nor a rip", at3(middle(c.edge)))));
                }
                let (p, q) = (body.vertices[body.start_vertex(*c)], body.vertices[body.end_vertex(*c)]);
                let along = (q - p).normalized();
                let n = normal(k.face, c.edge);
                let inward = n.cross(along);
                let bent = matches!(joints[i], Joint::Bend { .. });
                // Past an end where the wall goes on, it's cut back too, so that nothing of it stands against the end of the
                // bend, or of the wall it's ripped from. Gives how far past, and for a relief,
                // how far out from the edge it goes: beside a corner turning in, all the way along what's past it, as laid flat
                // the wall that's bent lies beside that.
                let past = |next: usize, fwd: Vec3| -> (f64, Option<f64>) {
                    let d = lp[next];
                    let Some(beyond) = Past::of(body, &d, if fwd.dot(along) > 0.0 { q } else { p }, fwd, inward) else { return (0.0, None) };
                    let left = beyond.left(cut);
                    if bent && !matches!(joints[next], Joint::Bend { .. }) {
                        // All there is past the end, if it's no more than a relief would take.
                        return if left <= sizes.relief.width { (left, None) } else { (0.0, Some(beyond.out())) };
                    }
                    // Where the lines the two edges are cut back to meet, at a corner turning in.
                    let theirs = loss(&d, joints[next]);
                    let mitre = if beyond.into < 0.0 && theirs > 0.0 {
                        ((theirs * beyond.on.hypot(beyond.into) - cut * beyond.on) / -beyond.into).clamp(0.0, 2.0 * cut.max(theirs))
                    } else {
                        0.0
                    };
                    (mitre.max(gap), None)
                };
                let (before, after) = (past((i + lp.len() - 1) % lp.len(), -along), past((i + 1) % lp.len(), along));
                let margin = 0.1 * t;
                let behind = if sizes.flip { n } else { -n };
                let beside: Vec<FaceTag> = across(c).into_iter().collect();
                for (relief, end, fwd) in [(before.1, p, -along), (after.1, q, along)] {
                    if let Some(beyond) = relief {
                        let Relief { kind, width, depth } = sizes.relief;
                        let tool = relief_beside((end + inward * cut, fwd, -inward), behind, t, cut + beyond, (width, depth, kind == ReliefKind::Obround), tag)?;
                        wall = subtract(&wall, &name(tool, &|_| (wall_tag, beside.clone())))?;
                    }
                }
                let (before, after) = (before.0, after.0);
                let origin = p - along * before - inward * margin - behind * margin;
                let z = inward.cross(along);
                let origin = if z.dot(behind) > 0.0 { origin } else { origin + behind * (t + 2.0 * margin) };
                let tool = box_solid(&Frame { origin, x: inward, y: along, z }, cut + margin, p.dist(q) + before + after, t + 2.0 * margin, tag)?;
                wall = subtract(&wall, &name(tool, &|_| (wall_tag, beside.clone())))?;
            }
        }
        if wall.faces.is_empty() {
            return Err(Error::InvalidInput(format!("the face at {} is all taken up by its bends at this radius and thickness", at3(body.face_aabb(k.face).center()))));
        }
        walls.push(Some(wall));
    }
    // Where a wall ends along the line `cut` back from an edge, as stretches along it.
    let ends_at = |at: usize, p: Vec3, along: Vec3, inward: Vec3, cut: f64| -> Vec<Stretch> {
        let wall = walls[at].as_ref().expect("a flat face's wall");
        let mut out: Vec<Stretch> = Vec::new();
        for f in &wall.faces {
            let Surface::Plane(plane) = f.surface else { continue };
            if f.outward_normal(plane.origin).dot(inward) > -1.0 + 1e-9 || ((plane.origin - p).dot(inward) - cut).abs() > tol {
                continue;
            }
            let on = f.loops.iter().flatten().map(|c| (wall.vertices[wall.start_vertex(*c)] - p).dot(along));
            out.push(on.fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(x), hi.max(x))));
        }
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        out
    };
    let mut pieces: Vec<Piece> = Vec::new();
    // Walls that go on smoothly into others are joined along their edges, once both are there.
    for (at, wall) in walls.iter().enumerate() {
        let Some(wall) = wall else { continue };
        let mut contact = 0.0;
        for c in body.faces[kept[at].face].loops.iter().flatten() {
            let g = uses[c.edge].iter().map(|u| u.0).find(|&g| g != kept[at].face);
            if let (Joint::Smooth, Some(other)) = (joint(at, c)?, g.and_then(of_face)) {
                if other < at && is_flat(kept[other].face) {
                    contact += t * seg_length(body, c.edge);
                }
            }
        }
        pieces.push(Piece { body: wall.clone(), contact });
    }
    for (n, f) in folds.iter().enumerate() {
        let r = radius_of[n];
        let (fa, fb) = (kept[f.a].face, kept[f.b].face);
        let mut width = 0.0;
        for &e in &f.edges {
            let c = body.faces[fa].loops.iter().flatten().find(|c| c.edge == e).expect("its edge");
            let Joint::Bend { angle, outside } = joint(f.a, c)? else { return Err(Error::Internal("a bend that isn't one".into())) };
            let cut = loss(c, Joint::Bend { angle, outside });
            let (p, q) = (body.vertices[body.start_vertex(*c)], body.vertices[body.end_vertex(*c)]);
            let along = (q - p).normalized();
            let (na, nb) = (normal(fa, e), normal(fb, e));
            let (ia, ib) = (na.cross(along), along.cross(nb));
            let whole = [(0.0, p.dist(q))];
            let on = overlap(&whole, &overlap(&ends_at(f.a, p, along, ia, cut), &ends_at(f.b, p, along, ib, cut)));
            // Toward the side the other wall goes, with the sheet's inside there.
            let up = if ib.dot(na) > 0.0 { na } else { -na };
            let behind = if sizes.flip { na } else { -na };
            let inner = p + ia * cut + if up.dot(behind) > 0.0 { behind * t } else { Vec3::ZERO };
            let x = -ia;
            let z = x.cross(up);
            for (z0, z1) in on {
                let origin = inner + along * if z.dot(along) > 0.0 { z0 } else { z1 };
                let bend = extrude(&Fold { start: 0.0, radius: r, angle, wall: 0.0, thickness: t }.profile(), &Frame { origin, x, y: up, z }, z1 - z0, tag)?;
                pieces.push(Piece { body: bend_faces(bend, n as u32, past_walls), contact: 2.0 * t * (z1 - z0) });
                width += z1 - z0;
            }
        }
        if width <= 0.0 {
            return Err(Error::InvalidInput(format!(
                "the bend at {} has no wall left on both its sides at this radius and thickness",
                at3(middle(f.edges[0]))
            )));
        }
    }
    // The round faces, each a bend at the radius it has.
    let mut entries: Vec<u32> = kept.iter().filter(|k| !is_flat(k.face)).map(|k| k.entry).collect();
    entries.sort_unstable();
    entries.dedup();
    let mut done: Vec<usize> = Vec::new();
    for (at, k) in kept.iter().enumerate().filter(|(_, k)| !is_flat(k.face)) {
        let n = folds.len() as u32 + entries.iter().position(|e| *e == k.entry).expect("it's in there") as u32;
        let face = &body.faces[k.face];
        let Surface::Cylinder { frame: axis, radius } = face.surface else { unreachable!("flat or round") };
        let rim: Vec<Coedge> = face.loops.iter().flatten().copied().collect();
        let where_ = at3(body.face_aabb(k.face).center());
        let lines: Vec<&Coedge> = rim.iter().filter(|c| matches!(body.edges[c.edge].curve, Curve::Line { .. })).collect();
        let arc = rim.iter().find_map(|c| match &body.edges[c.edge].curve {
            Curve::Circle { frame, .. } if frame.z.cross(axis.z).norm() < 1e-9 => Some((frame, body.edges[c.edge].t0, body.edges[c.edge].t1)),
            _ => None,
        });
        let (Some((around, t0, t1)), [l0, l1], 1, 4) = (arc, lines.as_slice(), face.loops.len(), rim.len()) else {
            return Err(Error::Unsupported(format!("the round face at {where_} has something cut into it, and one kept as a bend has to be a whole strip so far")));
        };
        // Along the axis from the arc, as far as both walls beside it go.
        let height = |p: Vec3| (p - around.origin).dot(axis.z);
        let mut on: Vec<Stretch> = vec![(f64::MIN, f64::MAX)];
        let mut contact_edges = 0;
        for l in [l0, l1] {
            let (p, q) = (body.vertices[body.start_vertex(**l)], body.vertices[body.end_vertex(**l)]);
            on = overlap(&on, &[(height(p).min(height(q)), height(p).max(height(q)))]);
            let Some(g) = uses[l.edge].iter().map(|u| u.0).find(|&g| g != k.face).and_then(of_face) else { continue };
            if !matches!(joint(at, l)?, Joint::Smooth) {
                continue;
            }
            if is_flat(kept[g].face) {
                let d = body.faces[kept[g].face].loops.iter().flatten().find(|c| c.edge == l.edge).expect("they share it");
                let (p, q) = (body.vertices[body.start_vertex(*d)], body.vertices[body.end_vertex(*d)]);
                let along = (q - p).normalized();
                let there = ends_at(g, p, along, normal(kept[g].face, l.edge).cross(along), 0.0);
                let there: Vec<Stretch> = there
                    .iter()
                    .map(|s| {
                        let (a, b) = (height(p + along * s.0), height(p + along * s.1));
                        (a.min(b), a.max(b))
                    })
                    .collect();
                on = overlap(&on, &there);
                contact_edges += 1;
            } else if done.contains(&g) {
                contact_edges += 1;
            }
        }
        done.push(at);
        let outward = !face.flipped;
        let other = if outward != sizes.flip { radius - t } else { radius + t };
        if other < MIN_FEATURE {
            return Err(Error::InvalidInput(format!("the round face at {where_} has a radius of {radius:.4}, which leaves no inside for a sheet {t} thick")));
        }
        let point = |r: f64, a: f64| v2(r * a.cos(), r * a.sin());
        let arc_seg = |r: f64, a0: f64, a1: f64, id: u32| Seg { geom: SegGeom::Arc { center: v2(0.0, 0.0), radius: r, a0, a1 }, id };
        let line = |a: Vec2, b: Vec2, id: u32| Seg { geom: SegGeom::Line { a, b }, id };
        let wire = Wire {
            segs: vec![
                arc_seg(radius, t0, t1, 0),
                line(point(radius, t1), point(other, t1), 1),
                arc_seg(other, t1, t0, 4),
                line(point(other, t0), point(radius, t0), 5),
            ],
        };
        if on.is_empty() {
            return Err(Error::InvalidInput(format!("the bend at {where_} has no wall left on both its sides")));
        }
        for (z0, z1) in on {
            let origin = around.origin + axis.z * if around.z.dot(axis.z) > 0.0 { z0 } else { z1 };
            let bend = extrude(&Profile::new(wire.clone()), &Frame { origin, ..*around }, z1 - z0, tag)?;
            pieces.push(Piece { body: bend_faces(bend, n, past_walls), contact: contact_edges as f64 * t * (z1 - z0) });
        }
    }
    let mut out: Option<Body> = None;
    for piece in &pieces {
        out = Some(match out {
            None => piece.body.clone(),
            Some(so_far) => add_new(&so_far, piece, "sheet metal wall or bend")?,
        });
    }
    let out = out.expect("at least one flat face");
    let n = out.solids().len();
    if n != 1 {
        return Err(Error::InvalidInput(format!(
            "the faces kept make {n} pieces that no bend joins: pick more edges to bend, or keep only the faces that hang together"
        )));
    }
    Ok((out, (folds.len() + entries.len()) as u32))
}

/// A bend's faces, named for its number, and its ends as walls numbered after all those kept, from `walls`. Where an end is
/// in line with a wall's side they're one face, and the lower number names it, the wall's.
fn bend_faces(bend: Body, n: u32, walls: u32) -> Body {
    let mut bend = with_region(bend, n);
    for f in &mut bend.faces {
        f.tag = match f.tag.slot {
            SLOT_START_CAP => FeatureId(f.tag.feature).wall(walls + 2 * n).tag(),
            SLOT_END_CAP => FeatureId(f.tag.feature).wall(walls + 2 * n + 1).tag(),
            _ => f.tag,
        };
    }
    bend
}

fn seg_length(body: &Body, e: usize) -> f64 {
    let edge = &body.edges[e];
    match &edge.curve {
        Curve::Line { .. } => body.vertices[edge.v0].dist(body.vertices[edge.v1]),
        Curve::Circle { radius, .. } => radius * (edge.t1 - edge.t0),
        Curve::Spline(s) => s.length(edge.t0, edge.t1),
        other => {
            let at = |i: usize| other.eval(edge.t0 + (edge.t1 - edge.t0) * i as f64 / 4096.0);
            (0..4096).map(|i| at(i).dist(at(i + 1))).sum()
        }
    }
}

/// One wall's end, as a join sees it: on the edge picked, the way out of the wall, and the outward normal of the face the
/// edge is on.
pub(crate) struct WallEnd {
    pub p: Vec3,
    pub q: Vec3,
    pub out: Vec3,
    pub up: Vec3,
}

/// The end of a wall at edge `e`, between one of its faces and its side.
pub(crate) fn wall_end(body: &Body, e: usize, t: f64) -> Result<WallEnd> {
    let seat = sheet_metal::wall_end(body, e, t, "a join")?;
    let edge = &body.edges[e];
    Ok(WallEnd { p: body.vertices[edge.v0], q: body.vertices[edge.v1], out: seat.0, up: seat.1 })
}

/// Joins two walls' ends: each is carried on, or cut back, to where a bend of inner radius `r` between them starts, and in
/// line with each other, they're joined flat. The pieces go on `body`, which already has both walls in it.
pub(crate) fn join(body: &Body, ends: &[WallEnd; 2], t: f64, r: f64, tag: u32) -> Result<Body> {
    let [a, b] = ends;
    let where_ = at3(a.p.lerp(a.q, 0.5));
    let z = (a.q - a.p).normalized();
    let size = body.aabb().diagonal().max(1.0);
    let tol = 1e-7 * size;
    if (b.q - b.p).normalized().cross(z).norm() > 1e-9 {
        return Err(Error::InvalidInput(format!("the edge at {where_} and the one it's to be joined to aren't parallel, so one bend can't join them")));
    }
    let go = -b.out;
    let angle = a.out.cross(go).norm().atan2(a.out.dot(go));
    if angle > PI - 1e-6 {
        return Err(Error::InvalidInput(format!("the walls at {where_} end the same way, side by side, so a bend between them would be a hem")));
    }
    // Where both run, along the edge.
    let at = |p: Vec3| (p - a.p).dot(z);
    let span = |w: &WallEnd| (at(w.p).min(at(w.q)), at(w.p).max(at(w.q)));
    let (sa, sb) = (span(a), span(b));
    let (z0, z1) = (sa.0.max(sb.0), sa.1.min(sb.1));
    if z1 - z0 < MIN_FEATURE {
        return Err(Error::InvalidInput(format!("the edge at {where_} and the one it's to be joined to don't run beside each other")));
    }
    // How far one wall is carried on, as a box on its end, over where both run, or how far it's cut back.
    let mut out = body.clone();
    let mut carry = |w: &WallEnd, by: f64, region: u32| -> Result<Option<Body>> {
        let whole = span(w);
        if by.abs() <= tol {
            return Ok(None);
        }
        let on_end = |lo: f64, from: f64, margin: f64| {
            let p = w.p + z * (lo - at(w.p)) + w.out * from;
            let y = w.up;
            let zz = w.out.cross(y);
            (p - w.up * (t + margin), Frame { origin: Vec3::ZERO, x: w.out, y, z: zz }, zz.dot(z) > 0.0)
        };
        if by > 0.0 {
            let (p, f, with) = on_end(z0, 0.0, 0.0);
            let origin = if with { p } else { p + z * (z1 - z0) };
            return Ok(Some(with_region(box_solid(&Frame { origin, ..f }, by, t, z1 - z0, tag)?, region)));
        }
        if whole.0 < z0 - tol || whole.1 > z1 + tol {
            return Err(Error::InvalidInput(format!(
                "the wall at {} has to be cut back {:.4} for the bend, and it's wider than the one it's joined to: make them the same width, or leave more between them",
                at3(w.p.lerp(w.q, 0.5)),
                -by
            )));
        }
        let margin = 0.1 * t;
        let (p, f, with) = on_end(whole.0, by, margin);
        let origin = if with { p } else { p + z * (whole.1 - whole.0) };
        let tool = box_solid(&Frame { origin, ..f }, -by + margin, t + 2.0 * margin, whole.1 - whole.0, tag)?;
        let solids = out.solids().len();
        out = subtract(&out, &tool)?;
        if out.solids().len() > solids || out.faces.is_empty() {
            return Err(Error::InvalidInput(format!("there isn't room at {} for a bend of this radius", at3(w.p.lerp(w.q, 0.5)))));
        }
        Ok(None)
    };
    let mut pieces: Vec<Piece> = Vec::new();
    let width = z1 - z0;
    if angle < 1e-9 {
        // In line: a flat piece between them, if they're in one plane.
        let apart = (b.p - a.p).dot(a.out);
        let off = (b.p - a.p).dot(a.up);
        let level = if a.up.dot(b.up) > 0.0 { off.abs() <= tol } else { (off + t).abs() <= tol };
        if !level || apart <= tol {
            return Err(Error::InvalidInput(format!("the walls at {where_} are parallel but not in line with a gap between them, so nothing flat joins them")));
        }
        pieces.extend(carry(a, apart, 1)?.map(|body| Piece { body, contact: 2.0 * t * width }));
    } else {
        // The side the bend's axis is on, and each wall's face there.
        let up = (go - a.out * a.out.dot(go)).normalized();
        let up_b = (a.out * -angle.sin() + up * angle.cos()).normalized();
        let face = |w: &WallEnd, up: Vec3| if w.up.dot(up) > 0.0 { w.p } else { w.p - w.up * t };
        if a.up.cross(up).norm() > 1e-7 || b.up.cross(up_b).norm() > 1e-7 {
            return Err(Error::Internal("a join's walls don't face across it".into()));
        }
        let (pa, pb) = (face(a, up), face(b, up_b));
        // Where the two faces' lines meet: pa + x out_a = pb + y out_b, across the edge.
        let d = pb - pa;
        let y = -d.dot(up) / b.out.dot(up);
        let x = (d + b.out * y).dot(a.out);
        let back = r * (angle / 2.0).tan();
        for (w, by, region) in [(a, x - back, 1), (b, y - back, 2)] {
            pieces.extend(carry(w, by, region)?.map(|body| Piece { body, contact: t * width }));
        }
        let start = pa + a.out * (x - back) + z * (z0 - at(pa));
        let zz = a.out.cross(up);
        let origin = if zz.dot(z) > 0.0 { start } else { start + z * width };
        let bend = extrude(&Fold { start: 0.0, radius: r, angle, wall: 0.0, thickness: t }.profile(), &Frame { origin, x: a.out, y: up, z: zz }, width, tag)?;
        pieces.push(Piece { body: bend, contact: 2.0 * t * width });
    }
    for piece in &pieces {
        out = add_new(&out, piece, "join")?;
    }
    Ok(out)
}

/// A sheet metal part ripped along the line from `a` to `b` on the plane of one of its walls: a slit `gap` wide with the
/// line down its middle, through the sheet. None if no wall of the part is on the plane, or the line misses it.
pub(crate) fn rip(body: &Body, frame: &Frame, a: Vec2, b: Vec2, t: f64, gap: f64, tag: u32) -> Result<Option<Body>> {
    let Some(way) = sheet_metal::wall_on(body, frame, "a rip")? else { return Ok(None) };
    let len = a.dist(b);
    if len < MIN_FEATURE {
        return Err(Error::InvalidInput("a line to rip along has no length".into()));
    }
    let d = (b - a) * (1.0 / len);
    let side = v2(-d.y, d.x) * (gap / 2.0);
    let wire = PathBuilder::new(a - side).line_to(b - side).line_to(b + side).line_to(a + side).close();
    let slab = extrude(&Profile::new(wire), frame, way * t, tag)?;
    let cut = intersect(body, &slab)?;
    if cut.faces.is_empty() {
        return Ok(None);
    }
    let where_ = at3(frame.to_world(v3((a.x + b.x) / 2.0, (a.y + b.y) / 2.0, 0.0)));
    if sheet_metal::not_square(&cut, frame).is_some() {
        return Err(Error::InvalidInput(format!("the line to rip along at {where_} runs into something that isn't flat wall square through the sheet, such as a bend: a rip is in one wall")));
    }
    let pieces = body.solids().len();
    // The slab's own faces lie on the sheet's, so it's taken away a little thicker.
    let margin = 0.1 * t;
    let thick = Frame { origin: frame.origin - frame.z * (way * margin), ..*frame };
    let wire = PathBuilder::new(a - side).line_to(b - side).line_to(b + side).line_to(a + side).close();
    let out = subtract(body, &extrude(&Profile::new(wire), &thick, way * (t + 2.0 * margin), tag)?)?;
    let gone = mass_properties(body).volume - mass_properties(&out).volume;
    if (gone - mass_properties(&cut).volume).abs() > 1e-7 * gone.max(1.0) {
        return Err(Error::InvalidInput(format!("there's something standing on the wall where the line at {where_} would rip it")));
    }
    if out.solids().len() > pieces {
        return Err(Error::InvalidInput(format!("ripping along the line at {where_} cuts the part in two: split it instead, if that's what's wanted")));
    }
    Ok(Some(out))
}

impl Document {
    /// Turns a part into sheet metal, by its faces.
    pub(crate) fn run_convert(&self, feature: &Feature, all: &[Held], scope: &[(BodyId, Arc<Body>)], env: &Env) -> Result<RunResult> {
        let Op::Convert { faces, bend_edges, flip, .. } = feature.op.plain() else { return Err(Error::Internal("not a conversion".into())) };
        let tag = feature.id.0;
        let own = feature.op.choices();
        let sheet = sheet_settings(&feature.op, feature.id, env)?;
        let everything = whole_of(all).ok_or_else(|| Error::InvalidInput("turning a part into sheet metal needs a part".into()))?;
        let mut picked: Vec<(u32, usize)> = Vec::new();
        for (entry, key) in faces.iter().enumerate() {
            for f in keys::find_one(&everything, key)? {
                if picked.iter().any(|p| p.1 == f) {
                    return Err(Error::InvalidInput(format!("the face {} is in the list of faces to keep twice", key.text())));
                }
                picked.push((entry as u32, f));
            }
        }
        if let Some(ask) = feature.op.asked_faces() {
            picked.extend(self.found_faces(ask, feature, &everything, all, env)?.into_iter().map(|f| (0, f)));
        }
        if picked.is_empty() {
            return Err(Error::InvalidInput("turning a part into sheet metal needs the faces to keep".into()));
        }
        // A query for them looks on the part the faces are on, which is told below.
        let asking = bend_edges.as_ref().filter(|e| e.is_asking());
        let mut edges = match bend_edges {
            Some(e) if asking.is_none() => select_edges(e, &everything, env)?,
            _ => Vec::new(),
        };
        let list: Vec<usize> = picked.iter().map(|p| p.1).collect();
        let on = by_body(all, scope, &list, |b| b.faces.len());
        let [(at, _)] = on.as_slice() else {
            return Err(Error::InvalidInput("the faces to keep are on several parts, and one part is turned into sheet metal at a time".into()));
        };
        let (id, body) = &scope[*at];
        if let Some(e) = asking {
            edges = self.picked_edges_on(e, *id, &everything, all, env)?;
        }
        // Its own places for its faces and edges.
        let before = all.iter().take_while(|h| h.id != *id);
        let (first_face, first_edge) = before.fold((0, 0), |(f, e), h| (f + h.body.faces.len(), e + h.body.edges.len()));
        let mine: Vec<(u32, usize)> = picked.iter().map(|(n, f)| (*n, f - first_face)).collect();
        if edges.iter().any(|e| *e < first_edge || *e >= first_edge + body.edges.len()) {
            return Err(Error::InvalidInput("an edge to bend is on another part".into()));
        }
        let edges: Vec<usize> = edges.iter().map(|e| e - first_edge).collect();
        let radius = |n: u32| own.radius(n, sheet.r, env);
        let relief = own.relief.as_ref().map_or(Ok(Relief { kind: ReliefKind::Rectangle, width: sheet.t, depth: sheet.t }), |r| r.sizes(sheet.t, sheet.gap, env))?;
        let (made, bends) = convert(body, &mine, &edges, &ConvertSizes { t: sheet.t, gap: sheet.gap, flip: *flip, relief, radius: &radius }, tag)?;
        own.check_bends(bends)?;
        let mut out = Changes::default();
        out.settle(*id, made, tag);
        Ok(out.done(None))
    }

    /// Joins two walls, of one part or two, which then are one.
    pub(crate) fn run_join(&self, feature: &Feature, all: &[Held], scope: &[(BodyId, Arc<Body>)], env: &Env) -> Result<RunResult> {
        let Op::Join { edges, bend_radius } = feature.op.plain() else { return Err(Error::Internal("not a join".into())) };
        let own = feature.op.choices();
        own.check_bends(1)?;
        let everything = whole_of(all).ok_or_else(|| Error::InvalidInput("a join needs sheet metal walls to join".into()))?;
        let mut picked = self.picked_edges(edges, feature, &everything, all, env)?;
        // In the order they're listed, if they're a list.
        if let EdgeSelect::Any(list) = edges {
            let order: Vec<Vec<usize>> = list.iter().map(|e| self.picked_edges(e, feature, &everything, all, env)).collect::<Result<_>>()?;
            picked.sort_by_key(|e| order.iter().position(|l| l.contains(e)));
        }
        let [e0, e1] = picked.as_slice() else {
            return Err(Error::InvalidInput(format!("a join is between two walls, by one edge at the end of each, and {} edges are picked", picked.len())));
        };
        let mut found = Vec::new();
        for e in [e0, e1] {
            let on = by_body(all, scope, &[*e], |b| b.edges.len());
            let [(at, list)] = on.as_slice() else { return Err(Error::InvalidInput("an edge to join is on a part this feature doesn't act on".into())) };
            found.push((*at, list[0]));
        }
        let (a, b) = (&scope[found[0].0], &scope[found[1].0]);
        let sheet = self.sheet_of(&a.1, env)?;
        let other = self.sheet_of(&b.1, env)?;
        if (sheet.t - other.t).abs() > 1e-9 {
            return Err(Error::InvalidInput(format!("the two parts are sheets of different thickness, {} and {}", sheet.t, other.t)));
        }
        let ends = [wall_end(&a.1, found[0].1, sheet.t)?, wall_end(&b.1, found[1].1, sheet.t)?];
        let r = own.radius(0, bend_radius.as_ref().map_or(Ok(sheet.r), |e| num(e, env))?, env)?;
        if !(r >= MIN_FEATURE) {
            return Err(Error::InvalidInput(format!("a bend radius has to be more than 0, not {r}")));
        }
        let one = a.0 == b.0;
        let both = if one { (*a.1).clone() } else { union(&a.1, &b.1)? };
        let sum = mass_properties(&a.1).volume + if one { 0.0 } else { mass_properties(&b.1).volume };
        if (mass_properties(&both).volume - sum).abs() > 1e-7 * sum.max(1.0) {
            return Err(Error::InvalidInput("the two parts run into each other before they're joined".into()));
        }
        let made = join(&both, &ends, sheet.t, r, feature.id.0)?;
        if made.solids().len() != 1 {
            return Err(Error::InvalidInput("the walls don't come together into one part".into()));
        }
        let mut out = Changes::default();
        out.settle(a.0, made, feature.id.0);
        if !one {
            out.changed.push((b.0, None));
        }
        Ok(out.done(None))
    }

    /// Rips walls along the lines of a sketch.
    pub(crate) fn run_rip(&self, feature: &Feature, scope: &[(BodyId, Arc<Body>)], env: &Env) -> Result<RunResult> {
        let Op::Rip { sketch, gap } = feature.op.plain() else { return Err(Error::Internal("not a rip".into())) };
        let drawn = self.sketch_output(*sketch)?;
        let mut parts: Vec<(BodyId, Body, Sheet, bool)> = scope.iter().filter_map(|(id, b)| self.sheet_of(b, env).ok().map(|s| (*id, (**b).clone(), s, false))).collect();
        if parts.is_empty() {
            return Err(Error::InvalidInput("a rip needs a sheet metal part".into()));
        }
        let segs: Vec<&Seg> = drawn.open.iter().flat_map(|w| &w.segs).collect();
        if segs.is_empty() || !drawn.profiles.is_empty() {
            return Err(Error::InvalidInput("a rip goes along the lines of its sketch, which closes no region".into()));
        }
        for seg in segs {
            let SegGeom::Line { a, b } = seg.geom else { return Err(Error::Unsupported("a rip goes along straight lines only so far".into())) };
            let mut took = false;
            for (id, body, sheet, touched) in parts.iter_mut() {
                let gap = gap.as_ref().map_or(Ok(sheet.gap), |e| num(e, env))?;
                if !(gap >= MIN_FEATURE) {
                    return Err(Error::InvalidInput(format!("a rip's gap has to be more than 0, not {gap}")));
                }
                if let Some(ripped) = rip(body, &drawn.frame, a, b, sheet.t, gap, feature.id.0).map_err(|e| on_body(e, *id, scope.len() > 1))? {
                    (*body, *touched, took) = (ripped, true, true);
                    break;
                }
            }
            if !took {
                return Err(Error::InvalidInput("a line to rip along doesn't lie on a sheet metal wall: draw it on the plane of a wall's face, across the wall".into()));
            }
        }
        let mut out = Changes::default();
        for (id, body, _, touched) in parts {
            if touched {
                out.settle(id, body, feature.id.0);
            }
        }
        Ok(out.done(None))
    }
}
