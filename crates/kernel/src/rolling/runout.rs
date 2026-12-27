//! Corners where only some of the edges are blended, and what's blended can't meet in mitres. There the blend runs out along
//! the edges left sharp, getting smaller until there's nothing of it a few radii from the corner, so that the corner itself
//! is one where every edge is blended.

use super::*;

/// Each edge's radius, or a chamfer's distance, at fractions along it as it runs.
type Spans = Vec<(usize, Vec<(f64, f64)>)>;

/// How many times the radius a blend runs out over.
const REACH: f64 = 5.0;

/// Whether a convex blend and a concave one meet on a face, at a corner of four or more edges. Neither can be made as if alone
/// there, and neither can run on round the other's end.
pub(crate) fn opposites_meet(body: &Body, selected: &[usize]) -> bool {
    let uses = body.edge_uses();
    let mut at_vertex: Vec<Vec<(usize, bool)>> = vec![Vec::new(); body.vertices.len()];
    for (e, edge) in body.edges.iter().enumerate() {
        if let Some(convex) = crate::blend::edge_is_convex(body, &uses, e) {
            at_vertex[edge.v0].push((e, convex));
            at_vertex[edge.v1].push((e, convex));
        }
    }
    let picked = |x: &&(usize, bool)| selected.contains(&x.0);
    let touch = |a: usize, b: usize| uses[a].iter().any(|u| uses[b].iter().any(|w| w.0 == u.0));
    at_vertex.iter().filter(|list| list.len() >= 4).any(|list| list.iter().filter(picked).any(|a| list.iter().filter(picked).any(|b| a.1 != b.1 && touch(a.0, b.0))))
}

/// Blends edges by this route, running out along the ones left sharp at corners it couldn't make otherwise. `None` where
/// there's no such corner.
pub(crate) fn blend_running_out(body: &Body, selected: &[usize], kind: Kind, feature: u32) -> Option<Result<Body>> {
    let size = kind.size();
    let spans: Spans = selected.iter().map(|e| (*e, vec![(0.0, size), (1.0, size)])).collect();
    let (split, spans) = match running_out(body, spans) {
        Ok(Some(x)) => x,
        Ok(None) => return None,
        Err(e) => return Some(Err(e)),
    };
    let picked: Vec<usize> = spans.iter().filter(|x| x.1.iter().any(|p| p.1 > 0.0)).map(|x| x.0).collect();
    Some(blend_with(&split, &picked, kind, &Firsts::default(), Some(&Varying::Spans(spans)), feature))
}

/// The same for fillets whose radii vary, given for every edge there is to blend. Nothing runs out where nothing has to.
pub(crate) fn fillet_running_out(body: &Body, spans: Spans, feature: u32) -> Result<Body> {
    let (split, spans) = match running_out(body, spans.clone())? {
        Some(x) => x,
        None => (body.clone(), spans),
    };
    let picked: Vec<usize> = spans.iter().filter(|x| x.1.iter().any(|p| p.1 > 0.0)).map(|x| x.0).collect();
    blend_varying(&split, &picked, &Varying::Spans(spans), feature)
}

/// The body with the edges left sharp at such corners split where the blend running out along them ends, and radii for those
/// too.
fn running_out(body: &Body, mut spans: Spans) -> Result<Option<(Body, Spans)>> {
    let uses = body.edge_uses();
    let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for (e, edge) in body.edges.iter().enumerate() {
        if crate::blend::edge_is_convex(body, &uses, e).is_some() {
            at_vertex[edge.v0].push(e);
            at_vertex[edge.v1].push(e);
        }
    }
    let mut work = body.clone();
    // What's left of an edge split near its start, for splitting it near its end as well.
    let mut rest: Vec<(usize, usize)> = Vec::new();
    let mut any = false;
    for (v, list) in at_vertex.iter().enumerate() {
        let radius_at = |e: usize| -> Option<f64> {
            let points = &spans.iter().find(|x| x.0 == e)?.1;
            Some(if body.edges[e].v0 == v { points[0].1 } else { points[points.len() - 1].1 })
        };
        let picked: Vec<(usize, f64)> = list.iter().filter_map(|e| Some((*e, radius_at(*e)?))).collect();
        let sharp: Vec<usize> = list.iter().copied().filter(|e| !picked.iter().any(|p| p.0 == *e)).collect();
        if picked.is_empty() || sharp.is_empty() {
            continue;
        }
        let convex: Vec<Option<bool>> = picked.iter().map(|p| crate::blend::edge_is_convex(body, &uses, p.0)).collect();
        let mixed = convex.iter().any(|c| *c != convex[0]);
        if list.len() < 4 && !mixed {
            continue;
        }
        any = true;
        let radius = picked.iter().map(|p| p.1).fold(0.0, f64::max);
        for e in sharp {
            let edge = &body.edges[e];
            if edge.v0 == edge.v1 {
                return Err(Error::Unsupported("a blend running out along an edge that comes back to its own corner".into()).at(body.vertices[v]));
            }
            let from_start = edge.v0 == v;
            let length: f64 = (0..32).map(|k| {
                let at = |k: usize| edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 32.0);
                at(k).dist(at(k + 1))
            }).sum();
            let part = (REACH * radius / length).min(0.45);
            let t = if from_start { edge.t0 + (edge.t1 - edge.t0) * part } else { edge.t1 - (edge.t1 - edge.t0) * part };
            // The piece of it that's there now with that in it.
            let piece = rest.iter().find(|x| x.0 == e).map_or(e, |x| x.1);
            let after = split_edge(&mut work, piece, t);
            let (runs, plain) = if from_start { (piece, after) } else { (after, piece) };
            if from_start {
                rest.push((e, after));
            }
            spans.retain(|x| x.0 != plain && x.0 != runs);
            spans.push((runs, if from_start { vec![(0.0, radius), (1.0, 0.0)] } else { vec![(0.0, 0.0), (1.0, radius)] }));
            spans.push((plain, vec![(0.0, 0.0), (1.0, 0.0)]));
        }
    }
    Ok(any.then_some((work, spans)))
}

/// Splits an edge at a parameter. It keeps the part before, and the part after is a new edge.
fn split_edge(body: &mut Body, e: usize, t: f64) -> usize {
    let old = body.edges[e].clone();
    let middle = body.add_vertex(old.curve.eval(t));
    let after = body.add_edge(old.curve, t, old.t1, middle, old.v1).edge;
    body.edges[e].t1 = t;
    body.edges[e].v1 = middle;
    for face in &mut body.faces {
        for lp in &mut face.loops {
            while let Some(i) = (0..lp.len()).find(|&i| lp[i].edge == e && !(lp[(i + 1) % lp.len()].edge == after && !lp[i].reversed) && !(lp[(i + lp.len() - 1) % lp.len()].edge == after && lp[i].reversed)) {
                let c = lp[i];
                let new = Coedge { edge: after, reversed: c.reversed };
                lp.insert(if c.reversed { i } else { i + 1 }, new);
            }
        }
    }
    after
}
