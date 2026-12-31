//! Seams that only cut one surface into several faces: where they can't be merged away, they can move out of the way.

use crate::boolean::simplify::{same_curve, simplify};
use crate::boolean::ssi::coincident;
use crate::curve::Curve;
use crate::math::*;
use crate::surface::Surface;
use crate::topo::Body;

/// The part with no seams a surface doesn't need, and with those a round wall has to keep, as it goes round by more than half a
/// turn, moved to the middle of its two faces where one of these edges ends at the narrower one. Also where those edges are
/// then. `None` where that leaves it as it was.
pub(crate) fn out_of_the_way(body: &Body, edges: &[usize]) -> Option<(Body, Vec<usize>)> {
    let tidy = simplify(body.clone()).ok()?;
    let mut picked = same_places(body, edges, &tidy)?;
    let merged = tidy.faces.len() < body.faces.len();
    let mut moved = tidy;
    let ends: Vec<usize> = picked.iter().flat_map(|&e| [moved.edges[e].v0, moved.edges[e].v1]).collect();
    let near = |b: &Body, f: usize| b.faces[f].loops.iter().flatten().any(|c| ends.contains(&b.start_vertex(*c)));
    let size = moved.rough_aabb().diagonal();
    let mut any = false;
    for (seam, list) in moved.edge_uses().iter().enumerate() {
        let [a, b] = list.as_slice() else { continue };
        if a.0 != b.0 && (near(&moved, a.0) || near(&moved, b.0)) && coincident(&moved.faces[a.0].surface, &moved.faces[b.0].surface, size).is_some() {
            any |= to_the_middle(&mut moved, seam, a.0, b.0, &|b, f| near(b, f)).is_some();
        }
    }
    if any {
        let again = simplify(moved.clone()).ok()?;
        picked = same_places(&moved, &picked, &again)?;
        moved = again;
    }
    (merged || any).then_some((moved, picked))
}

/// Where these edges of one body are in another of the same shape, each once.
fn same_places(old: &Body, edges: &[usize], new: &Body) -> Option<Vec<usize>> {
    let mut out: Vec<usize> = Vec::new();
    for &e in edges {
        let mid = old.edges[e].eval_mid();
        let g = new.edges.iter().position(|x| x.curve.could_be_within(mid, x.t0, x.t1, 1e-7) && x.curve.closest(mid, x.t0, x.t1).1 < 1e-7)?;
        if !out.contains(&g) {
            out.push(g);
        }
    }
    Some(out)
}

/// Moves a straight seam between two faces of one cylinder to halfway round both, where the narrower one is `near`. Only where
/// it runs from one circle to another and nothing is in its way.
fn to_the_middle(body: &mut Body, seam: usize, f: usize, g: usize, near: &dyn Fn(&Body, usize) -> bool) -> Option<()> {
    let Surface::Cylinder { frame, .. } = body.faces[f].surface else { return None };
    let line = body.edges[seam].clone();
    if !matches!(line.curve, Curve::Line { .. }) {
        return None;
    }
    let angle = |p: Vec3| {
        let l = frame.to_local(p);
        l.y.atan2(l.x)
    };
    let from = angle(line.eval_mid());
    // How far round from the seam each point of an edge is, on this face.
    let round = |body: &Body, face: usize| -> Vec<(usize, f64)> {
        let at: Vec<(usize, f64)> = body.faces[face].loops.iter().flatten().flat_map(|c| (0..=8).map(|k| (c.edge, wrap_pi(angle(body.coedge_point(*c, k as f64 / 8.0)) - from))).collect::<Vec<_>>()).collect();
        let middle = wrap_pi(angular_center(&at.iter().map(|x| x.1).collect::<Vec<_>>()));
        at.into_iter().map(|(e, a)| (e, middle + wrap_pi(a - middle))).collect()
    };
    let far = |at: &[(usize, f64)]| at.iter().map(|x| x.1).fold(0.0, |m: f64, a| if a.abs() > m.abs() { a } else { m });
    let (on_f, on_g) = (round(body, f), round(body, g));
    let (a, b) = (far(&on_f), far(&on_g));
    let by = (a + b) / 2.0;
    let (narrow, wide, at) = if a.abs() < b.abs() { (f, g, &on_g) } else { (g, f, &on_f) };
    if a * b >= 0.0 || by.abs() < 0.05 || !near(body, narrow) {
        return None;
    }
    // The two edges it ends at either side, all on one circle at each end.
    let uses = body.edge_uses();
    let mut turned: Vec<(usize, bool, f64)> = Vec::new();
    let mut across: Vec<usize> = Vec::new();
    for v in [line.v0, line.v1] {
        let here: Vec<usize> = (0..body.edges.len()).filter(|&e| e != seam && !uses[e].is_empty() && (body.edges[e].v0 == v || body.edges[e].v1 == v)).collect();
        let &[x, y] = here.as_slice() else { return None };
        if !same_curve(&body.edges[x], &body.edges[y]) {
            return None;
        }
        for e in [x, y] {
            let edge = &body.edges[e];
            let Curve::Circle { frame: circle, .. } = &edge.curve else { return None };
            if edge.v0 == edge.v1 || circle.z.cross(frame.z).norm() > 1e-9 {
                return None;
            }
            let shift = by * circle.z.dot(frame.z).signum();
            let start = edge.v0 == v;
            let left = if start { edge.t1 - edge.t0 - shift } else { edge.t1 + shift - edge.t0 };
            if left < 1e-3 {
                return None;
            }
            turned.push((e, start, shift));
            if uses[e].iter().any(|u| u.0 == wide) {
                across.push(e);
            }
        }
    }
    // Nothing else of the wider face may be on this side of where the seam goes.
    if at.iter().any(|(e, x)| *e != seam && !across.contains(e) && x * by.signum() < by.abs() + 1e-3) {
        return None;
    }
    for (e, start, shift) in turned {
        let edge = &mut body.edges[e];
        if start {
            edge.t0 += shift;
        } else {
            edge.t1 += shift;
        }
        let (p, v) = if start { (edge.curve.eval(edge.t0), edge.v0) } else { (edge.curve.eval(edge.t1), edge.v1) };
        body.vertices[v] = p;
    }
    let (p, q) = (body.vertices[line.v0], body.vertices[line.v1]);
    let length = p.dist(q);
    let edge = &mut body.edges[seam];
    (edge.curve, edge.t0, edge.t1) = (Curve::Line { origin: p, dir: (q - p) / length }, 0.0, length);
    for face in [f, g] {
        let loops = body.faces[face].loops.clone();
        let chart = body.fit_face_chart(&body.faces[face].surface, body.faces[face].flipped, &loops);
        body.faces[face].chart = chart;
    }
    Some(())
}
