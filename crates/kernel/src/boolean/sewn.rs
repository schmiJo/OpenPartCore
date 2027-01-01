//! Joining two solids at one flat face that both have whole, where they're known to meet nowhere else, as the pieces of a
//! sweep do: nothing has to be looked for, as what they share is that face's outline. What comes out is what a union makes,
//! to the last bit, and it goes through the same checks.

use super::*;

/// The union of two solids that meet at a whole flat face lying in `joint`'s plane, `a` behind it and `b` in front, and
/// nowhere else, which the caller knows. `None` where the two faces don't match edge for edge, or a check says no: then a
/// Boolean has to find out.
pub(crate) fn sewn(a: &Body, b: &Body, joint: &Frame, checks: Checks) -> Option<Body> {
    if a.sheet || b.sheet || a.vertices.iter().chain(&b.vertices).any(|p| !(p.x.abs().max(p.y.abs()).max(p.z.abs()) <= MAX_COORD)) {
        return None;
    }
    let (end, start) = (face_in(a, joint.origin, joint.z)?, face_in(b, joint.origin, -joint.z)?);
    let outline = |body: &Body, f: usize| -> Vec<usize> { body.faces[f].loops.iter().flatten().map(|c| c.edge).collect() };
    let (ends, starts) = (outline(a, end), outline(b, start));
    if ends.len() != starts.len() {
        return None;
    }

    let mut body = Body { tolerance: a.tolerance.max(b.tolerance), ..Body::default() };
    let mut vertices = a.vertices.clone();
    body.edges = a.edges.clone();
    // Each of b's edges as one of the result's, and whether that one runs the other way.
    let mut edge_of: Vec<Option<(usize, bool)>> = vec![None; b.edges.len()];
    let mut vertex_of: Vec<Option<usize>> = vec![None; b.vertices.len()];
    let mut taken = vec![false; a.edges.len()];
    for e in starts {
        let g = &b.edges[e];
        let (p, q, mid) = (b.vertices[g.v0], b.vertices[g.v1], g.eval_mid());
        let near = |v: usize, p: Vec3| a.vertices[v].dist(p) <= TOL;
        let same = |h: &Edge| std::mem::discriminant(&h.curve) == std::mem::discriminant(&g.curve) && h.v0 != h.v1 && h.eval_mid().dist(mid) <= TOL;
        let (i, turned) = ends.iter().filter(|&&i| !taken[i] && same(&a.edges[i])).find_map(|&i| {
            let h = &a.edges[i];
            if near(h.v0, p) && near(h.v1, q) {
                Some((i, false))
            } else if near(h.v0, q) && near(h.v1, p) {
                Some((i, true))
            } else {
                None
            }
        })?;
        taken[i] = true;
        edge_of[e] = Some((i, turned));
        let h = &a.edges[i];
        for (v, w) in [(g.v0, if turned { h.v1 } else { h.v0 }), (g.v1, if turned { h.v0 } else { h.v1 })] {
            if vertex_of[v].replace(w).is_some_and(|before| before != w) {
                return None;
            }
        }
    }
    for (e, g) in b.edges.iter().enumerate() {
        if edge_of[e].is_none() {
            let [v0, v1] = [g.v0, g.v1].map(|v| {
                *vertex_of[v].get_or_insert_with(|| {
                    vertices.push(b.vertices[v]);
                    vertices.len() - 1
                })
            });
            edge_of[e] = Some((body.edges.len(), false));
            body.edges.push(Edge { v0, v1, ..g.clone() });
        }
    }
    // Corners are numbered as the edges come to them, as a Boolean's are.
    let mut number: Vec<Option<usize>> = vec![None; vertices.len()];
    for e in &mut body.edges {
        for v in [&mut e.v0, &mut e.v1] {
            *v = *number[*v].get_or_insert_with(|| {
                body.vertices.push(vertices[*v]);
                body.vertices.len() - 1
            });
        }
    }
    body.faces.extend(a.faces.iter().enumerate().filter(|(f, _)| *f != end).map(|(_, f)| f.clone()));
    for (_, face) in b.faces.iter().enumerate().filter(|(f, _)| *f != start) {
        let mut face = face.clone();
        for c in face.loops.iter_mut().flatten() {
            let (edge, turned) = edge_of[c.edge]?;
            *c = Coedge { edge, reversed: c.reversed != turned };
        }
        body.faces.push(face);
    }
    body.compute_shells();

    let body = simplify::simplify(body).ok()?;
    validate(&body).ok()?;
    let index = [Index::new(a), Index::new(b)];
    let points = match checks {
        Checks::Full => {
            verify_meshable(&body, [a, b]).ok()?;
            40
        }
        Checks::Interim => 12,
    };
    verify_membership(&index, &body, BoolOp::Union, points).ok()?;
    Some(body)
}

/// The one flat face lying in a plane and facing `out`.
fn face_in(body: &Body, origin: Vec3, out: Vec3) -> Option<usize> {
    let lies_there = |f: &Face| {
        matches!(f.surface, Surface::Plane(_))
            && f.outward_normal(origin).dot(out) > 1.0 - 1e-12
            && f.loops.iter().flatten().all(|c| [body.start_vertex(*c), body.end_vertex(*c)].iter().all(|&v| (body.vertices[v] - origin).dot(out).abs() <= TOL))
    };
    let mut found = (0..body.faces.len()).filter(|&f| lies_there(&body.faces[f]));
    found.next().filter(|_| found.next().is_none())
}
