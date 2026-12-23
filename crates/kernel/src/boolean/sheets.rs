//! Sheets against sheets, through the same arrangement a Boolean uses: trimming each by the other, and what a union, an
//! intersection and a difference of two of them are.
//!
//! **What they mean.** A sheet is the points on it, with an area and no volume, and a result has to be one too. So:
//!
//! * **Union:** everything on either, once. Where the two lie on each other, the first's stays. Where the boundary of one
//!   meets the boundary of the other, they're sewn into one. Two that don't meet are two pieces side by side.
//! * **Intersection:** the area where they lie on each other, as part of the first. Two that only cross or touch have a curve
//!   in common, which is no sheet, so that's refused.
//! * **Difference:** the first without the area where the second lies on it. Taking a curve out of a sheet leaves the same
//!   sheet, so two that only cross are refused, with what does cut one by the other.
//!
//! **Refused:** a union that would put more than two faces on an edge, as where two sheets cross or one ends partway across
//! the other. A body's edges have two faces at most. Trimming the two by each other first says which parts to keep.

use super::roots::{curve_surface_contact, Contact};
use super::*;
use crate::sheet::sew;
use crate::sheet_extend::natural_wall;

fn middle(arr: &Arrangement, e: usize) -> Vec3 {
    let edge = &arr.edges[e];
    edge.curve.eval((edge.t0 + edge.t1) / 2.0)
}

fn at(p: Vec3) -> String {
    format!("near ({:.4}, {:.4}, {:.4})", p.x, p.y, p.z)
}

/// Where an edge of one sheet lies on a face of the other and crosses its outline. A solid has another face there, which the
/// edge meets, but past a sheet's boundary there's nothing. So the outline's edge is given a wall for the other to meet.
pub(super) fn outlines_cross(bodies: [&Body; 2], index: &[Index; 2], arr: &mut Arrangement, splits: &mut [Vec<Vec<(f64, usize)>>; 2]) -> Result<()> {
    for s in 0..2 {
        let (own, other) = (bodies[s], bodies[1 - s]);
        for (i, e) in own.edges.iter().enumerate() {
            let near = index[s].edge_boxes[i].inflated(2.0 * TOL);
            for (g, face) in other.faces.iter().enumerate() {
                if !index[1 - s].face_box_overlaps(g, &near) || !matches!(curve_surface_contact(&e.curve, e.t0, e.t1, &face.surface, TOL), Contact::OnSurface) {
                    continue;
                }
                for c in face.loops.iter().flatten() {
                    let edge = &other.edges[c.edge];
                    if !index[1 - s].edge_boxes[c.edge].inflated(2.0 * TOL).overlaps(&near) {
                        continue;
                    }
                    let wall = natural_wall(&face.surface, edge, index[1 - s].bounds.diagonal())?;
                    // Along the wall, they run together, and their ends are found as vertices on each other.
                    let Contact::Roots(found) = curve_surface_contact(&e.curve, e.t0, e.t1, &wall, TOL) else { continue };
                    for t in found {
                        let p = e.curve.eval(t);
                        if edge.curve.closest(p, edge.t0, edge.t1).1 <= 2.0 * TOL {
                            splits[s][i].push((t, arr.vertex(p)));
                        }
                    }
                }
            }
        }
    }
    Ok(())
}

fn open_body(pieces: &[Piece], selected: &[usize], bodies: [&Body; 2], arr: &Arrangement) -> Result<Body> {
    let selected: Vec<(usize, bool)> = selected.iter().map(|i| (*i, false)).collect();
    let body = simplify::simplify(assemble(pieces, &selected, bodies, arr, true)?)?;
    validate(&body).map_err(Error::InvalidBody)?;
    Ok(body)
}

/// Splits what was traced into each sheet's own, as the sides of each are found by its own.
fn by_source(pieces: Vec<Piece>) -> [Vec<Piece>; 2] {
    let (a, b) = pieces.into_iter().partition(|p| p.source == 0);
    [a, b]
}

/// Whether a piece of one sheet lies on the other.
fn lies_on(piece: &Piece, bodies: [&Body; 2], index: &[Index; 2], arr: &Arrangement, size: f64) -> Result<bool> {
    let other = 1 - piece.source;
    let face = &bodies[piece.source].faces[piece.face];
    let faces: Vec<usize> = (0..bodies[other].faces.len()).filter(|&g| ssi::coincident(&face.surface, &bodies[other].faces[g].surface, size).is_some()).collect();
    if faces.is_empty() {
        return Ok(false);
    }
    let points = interior_points(&face.surface, &face.chart, &arr.edges, &piece.loops, 6, false);
    let found: Vec<(Vec3, bool)> = points
        .iter()
        .map(|uv| {
            let p = face.surface.from_chart(&face.chart, *uv);
            (p, faces.iter().any(|&g| index[other].locate_on_face(g, p, 2.0 * TOL) != FaceLoc::Outside))
        })
        .collect();
    let on = found.iter().filter(|x| x.1).count();
    if found.is_empty() {
        return Err(Error::Internal("a region of a sheet has no interior point".into()));
    }
    if on != 0 && on != found.len() {
        return Err(Error::NearDegenerate(format!("a region of one sheet lies partly on the other but wasn't cut there, {}", at(found[0].0))));
    }
    Ok(on != 0)
}

/// Trims two sheets by each other. `front` says for each which part stays: in front of the other, the way its faces face, or
/// behind it. The two parts are joined along where the sheets cross.
pub(super) fn mutual(pieces: Vec<Piece>, bodies: [&Body; 2], index: &[Index; 2], arr: &Arrangement, extras: &[Vec<Vec<usize>>; 2], front: [bool; 2]) -> Result<Body> {
    let size = index[0].bounds.diagonal().max(index[1].bounds.diagonal());
    let parts = by_source(pieces);
    let mut kept: Vec<Body> = Vec::new();
    for s in 0..2 {
        let cut: HashSet<usize> = extras[s].iter().flatten().copied().collect();
        if cut.is_empty() {
            return Err(Error::InvalidInput("the two sheets don't meet, so neither can be trimmed by the other".into()));
        }
        for piece in &parts[s] {
            if lies_on(piece, bodies, index, arr, size)? {
                return Err(Error::InvalidInput("the two sheets lie on each other over an area, so neither has a side of the other there: a union joins them".into()));
            }
        }
        let used: HashSet<usize> = parts[s].iter().flat_map(|p| p.loops.iter().flatten().map(|c| c.edge)).collect();
        if let Some(e) = cut.iter().filter(|e| !used.contains(e)).min() {
            return Err(slit(middle(arr, *e)));
        }
        let sides = sheet_sides(&parts[s], bodies[s], bodies[1 - s], &index[1 - s], arr, &cut)?;
        // A piece that nothing cut, and that isn't joined to one that was, isn't on either side, and stays.
        let selected: Vec<usize> = (0..parts[s].len()).filter(|i| sides[*i].is_none_or(|x| x == front[s])).collect();
        if selected.is_empty() {
            let which = if s == 0 { "first" } else { "second" };
            let side = if front[s] { "in front of" } else { "behind" };
            return Err(Error::InvalidInput(format!("nothing of the {which} sheet is {side} the other, so there'd be nothing left of it")));
        }
        kept.push(open_body(&parts[s], &selected, bodies, arr)?);
    }
    sew(&[&kept[0], &kept[1]], 1e-6)
}

fn slit(p: Vec3) -> Error {
    Error::InvalidInput(format!("one sheet ends partway across the other, {}, so it would only slit it: it has to reach right across, or be extended until it does", at(p)))
}

/// A union, intersection or difference of two sheets, as the module's notes have them.
pub(super) fn combined(pieces: Vec<Piece>, bodies: [&Body; 2], index: &[Index; 2], arr: &Arrangement, extras: &[Vec<Vec<usize>>; 2], op: BoolOp) -> Result<Body> {
    let size = index[0].bounds.diagonal().max(index[1].bounds.diagonal());
    let on: Vec<bool> = pieces.iter().map(|p| lies_on(p, bodies, index, arr, size)).collect::<Result<_>>()?;
    let overlap = on.iter().any(|x| *x);
    // Where they cross: an edge in the middle of a face of either. An overlap's outline is one too, but then it's an overlap.
    let boundary: [HashSet<usize>; 2] = [0, 1].map(|s| {
        let mut count: HashMap<usize, usize> = HashMap::default();
        for c in pieces.iter().filter(|p| p.source == s).flat_map(|p| p.loops.iter().flatten()) {
            *count.entry(c.edge).or_insert(0) += 1;
        }
        count.into_iter().filter(|x| x.1 == 1).map(|x| x.0).collect()
    });
    let crossing = {
        let mut list: Vec<usize> = (0..2).flat_map(|s| extras[s].iter().flatten().copied().filter(|e| !boundary[s].contains(e)).collect::<Vec<_>>()).collect();
        list.sort_unstable();
        list.first().copied()
    };
    if op != BoolOp::Union && !overlap {
        if let Some(e) = crossing {
            let what = if op == BoolOp::Intersect { "have only a curve in common there, which isn't a sheet" } else { "only cross, and taking a curve out of a sheet leaves the same sheet" };
            return Err(Error::InvalidInput(format!("the two sheets {what}, {}. A trim, a split or a mutual trim cuts one along the other", at(middle(arr, e)))));
        }
    }
    let select = |s: usize, want: Option<bool>| -> Vec<usize> { (0..pieces.len()).filter(|&i| pieces[i].source == s && want.is_none_or(|w| on[i] == w)).collect() };
    let result = match op {
        BoolOp::Intersect => open_body(&pieces, &select(0, Some(true)), bodies, arr)?,
        BoolOp::Subtract => open_body(&pieces, &select(0, Some(false)), bodies, arr)?,
        BoolOp::Union => {
            let (first, second) = (select(0, None), select(1, Some(false)));
            // How many faces meet along each edge. One that ends partway across a face was left out of its pieces, and has that
            // face on both sides of it.
            let mut count: HashMap<usize, usize> = HashMap::default();
            for c in first.iter().chain(&second).flat_map(|i| pieces[*i].loops.iter().flatten()) {
                *count.entry(c.edge).or_insert(0) += 1;
            }
            for s in 0..2 {
                let used: HashSet<usize> = pieces.iter().filter(|p| p.source == s).flat_map(|p| p.loops.iter().flatten().map(|c| c.edge)).collect();
                let slits: HashSet<usize> = extras[s].iter().flatten().copied().filter(|e| !used.contains(e)).collect();
                for e in slits {
                    *count.entry(e).or_insert(0) += 2;
                }
            }
            if let Some(e) = count.iter().filter(|x| *x.1 > 2).map(|x| *x.0).min() {
                return Err(Error::InvalidInput(format!(
                    "joined, these would have {} faces along one edge, {}, and a sheet's edge has two at most. Trim them by each other first, keeping a side of each",
                    count[&e],
                    at(middle(arr, e))
                )));
            }
            let one = open_body(&pieces, &first, bodies, arr)?;
            if second.is_empty() {
                one
            } else {
                let two = open_body(&pieces, &second, bodies, arr)?;
                let edges = |list: &[usize]| -> HashSet<usize> { list.iter().flat_map(|i| pieces[*i].loops.iter().flatten().map(|c| c.edge)).collect() };
                if edges(&first).is_disjoint(&edges(&second)) {
                    let mut both = Body::side_by_side(&[&one, &two]);
                    both.sheet = true;
                    both
                } else {
                    sew(&[&one, &two], 1e-6)?
                }
            }
        }
    };
    if !result.faces.is_empty() {
        verify_meshable(&result, bodies)?;
    }
    verify(bodies, index, &result, op)?;
    Ok(result)
}

/// Checks a result against what it is, by points on both sheets: each is on the result just when it ought to be. It looks only
/// at the two and the result.
fn verify(bodies: [&Body; 2], index: &[Index; 2], result: &Body, op: BoolOp) -> Result<()> {
    let out = Index::new(result);
    let on = |of: &Index, body: &Body, p: Vec3| (0..body.faces.len()).any(|f| of.face_box_holds(f, p, 4.0 * TOL) && of.locate_on_face(f, p, 4.0 * TOL) != FaceLoc::Outside);
    const GRID: usize = 7;
    for s in 0..2 {
        for (f, face) in bodies[s].faces.iter().enumerate() {
            let (lo, hi) = bodies[s].face_chart_bounds(f);
            for k in 0..GRID * GRID {
                let uv = v2(lo.x + (hi.x - lo.x) * ((k % GRID) as f64 + 0.5) / GRID as f64, lo.y + (hi.y - lo.y) * ((k / GRID) as f64 + 0.5) / GRID as f64);
                let p = face.surface.from_chart(&face.chart, uv);
                if index[s].locate_on_face(f, p, TOL) != FaceLoc::Inside {
                    continue;
                }
                // On the other's outline, it's on both and on the edge of what's left of either.
                if (0..bodies[1 - s].faces.len()).any(|g| index[1 - s].face_box_holds(g, p, 4.0 * TOL) && index[1 - s].locate_on_face(g, p, 4.0 * TOL) == FaceLoc::Boundary) {
                    continue;
                }
                let both = on(&index[1 - s], bodies[1 - s], p);
                // A point where the two only cross belongs to a curve, and says nothing.
                let crossing = both && !(0..bodies[1 - s].faces.len()).any(|g| ssi::coincident(&face.surface, &bodies[1 - s].faces[g].surface, index[s].bounds.diagonal()).is_some());
                let want = match op {
                    BoolOp::Union => true,
                    BoolOp::Intersect => both,
                    BoolOp::Subtract => s == 0 && !both,
                };
                if !crossing && want != on(&out, result, p) {
                    return Err(Error::NearDegenerate(format!("the sheets' result is wrong {}: a cut was probably missed at a tangency", at(p))));
                }
            }
        }
    }
    Ok(())
}

fn two_sheets(a: &Body, b: &Body, what: &str) -> Result<()> {
    if !a.sheet || !b.sheet {
        return Err(Error::InvalidInput(format!("{what} takes two sheets, and one of these is a solid")));
    }
    Ok(())
}

/// Everything on either of two sheets, sewn where they join. See the module's notes for what's refused. It's a solid if that
/// leaves nothing open.
pub fn unite_sheets(a: &Body, b: &Body) -> Result<Body> {
    two_sheets(a, b, "joining sheets")?;
    run(a, b, Plan::Sheets(BoolOp::Union))
}

/// The part of a sheet that lies on another, as part of the first. Nothing at all, if they don't meet.
pub fn overlap_of_sheets(a: &Body, b: &Body) -> Result<Body> {
    two_sheets(a, b, "an intersection of sheets")?;
    run(a, b, Plan::Sheets(BoolOp::Intersect))
}

/// A sheet without what lies on another.
pub fn subtract_sheet(a: &Body, b: &Body) -> Result<Body> {
    two_sheets(a, b, "taking one sheet from another")?;
    run(a, b, Plan::Sheets(BoolOp::Subtract))
}

/// Trims two sheets by each other and joins what's left along where they cross. `front` says for each which part stays: in
/// front of the other, the way that one's faces face, or behind it. Each has to run right across the other.
pub fn mutual_trim(a: &Body, b: &Body, front: [bool; 2]) -> Result<Body> {
    two_sheets(a, b, "a mutual trim")?;
    let out = run(a, b, Plan::Mutual(front))?;
    verify_meshable(&out, [a, b])?;
    Ok(out)
}
