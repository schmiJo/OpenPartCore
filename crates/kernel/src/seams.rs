//! Seams that only cut one surface into several faces: where they can't be merged away, they can move out of the way.

use crate::boolean::simplify::{same_curve, simplify, within_half_turn};
use crate::boolean::ssi::coincident;
use crate::curve::Curve;
use crate::math::*;
use crate::surface::Surface;
use crate::topo::{Body, Coedge};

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

/// The same as `out_of_the_way`, going further: the seams of a round or tapered wall that end where one of these edges does are
/// moved to where nothing else ends, whatever edges the wall has there, as on a bolt's head, where they end at its corners.
pub(crate) fn further_out_of_the_way(body: &Body, edges: &[usize]) -> Option<(Body, Vec<usize>)> {
    let tidy = simplify(body.clone()).ok()?;
    let picked = covered(body, edges, &tidy);
    let mut moved = tidy.clone();
    let mut any = false;
    let ends: Vec<Vec3> = picked.iter().flat_map(|&e| [tidy.vertices[tidy.edges[e].v0], tidy.vertices[tidy.edges[e].v1]]).collect();
    let size = moved.rough_aabb().diagonal();
    for f in 0..moved.faces.len() {
        for g in f + 1..moved.faces.len() {
            let (a, b) = (&moved.faces[f], &moved.faces[g]);
            if !matches!(a.surface, Surface::Cylinder { .. } | Surface::Cone { .. }) || a.flipped != b.flipped || a.loops.len() != 1 || b.loops.len() != 1 {
                continue;
            }
            if coincident(&a.surface, &b.surface, size).is_none() {
                continue;
            }
            if let Some(out) = turned_seams(&moved, f, g, &ends) {
                moved = out;
                any = true;
            }
        }
    }
    let again = any.then(|| simplify(moved).ok()).flatten()?;
    let picked = covered(&tidy, &picked, &again);
    (!picked.is_empty()).then_some((again, picked))
}

/// All the edges of one body that run along these edges of another of the same shape, which may be cut elsewhere.
fn covered(old: &Body, edges: &[usize], new: &Body) -> Vec<usize> {
    // Whether an edge goes the way another does halfway along that one. One that only ends there doesn't.
    let along = |b: &Body, e: usize, other: &Body, g: usize| {
        let (x, y) = (&b.edges[e], &other.edges[g]);
        let p = y.eval_mid();
        if !x.curve.could_be_within(p, x.t0, x.t1, 1e-7) {
            return false;
        }
        let (t, off) = x.curve.closest(p, x.t0, x.t1);
        off < 1e-7 && x.curve.derivative(t).normalized().cross(y.curve.derivative((y.t0 + y.t1) / 2.0).normalized()).norm() < 1e-3
    };
    (0..new.edges.len()).filter(|&g| edges.iter().any(|&e| along(old, e, new, g) || along(new, g, old, e))).collect()
}

/// Where a loop has turned far enough round its wall's axis from a seam.
struct Crossed {
    /// How many of its edges are passed altogether, and where on the next one it is.
    passed: usize,
    t: f64,
}

/// Turns the seams between two faces of one wall by the same angle, to where none of its other edges end.
fn turned_seams(body: &Body, f: usize, g: usize, ends: &[Vec3]) -> Option<Body> {
    let uses = body.edge_uses();
    let seams: Vec<usize> = (0..uses.len()).filter(|&e| matches!(uses[e].as_slice(), [a, b] if (a.0, b.0) == (f, g) || (a.0, b.0) == (g, f))).collect();
    if seams.is_empty() || seams.len() > 2 || !seams.iter().all(|&s| matches!(body.edges[s].curve, Curve::Line { .. })) {
        return None;
    }
    let at_end = |s: usize| [body.edges[s].v0, body.edges[s].v1].iter().any(|&v| ends.iter().any(|p| p.dist(body.vertices[v]) < 1e-7));
    if !seams.iter().any(|&s| at_end(s)) {
        return None;
    }
    let frame = *body.faces[f].surface.frame();
    let angle = |p: Vec3| {
        let l = frame.to_local(p);
        l.y.atan2(l.x)
    };
    // Every angle something ends at, which a seam has to stay clear of.
    let taken: Vec<f64> = [f, g].iter().flat_map(|&x| body.faces[x].loops[0].iter()).map(|c| angle(body.coedge_point(*c, 0.0))).collect();
    let clear = |by: f64| seams.iter().map(|&s| angle(body.edges[s].eval_mid()) + by).flat_map(|a| taken.iter().map(move |t| wrap_pi(a - t).abs())).fold(f64::INFINITY, f64::min);
    // By every degree up to a quarter turn, either way. The clearest, and the nearest of those.
    let mut choices: Vec<(f64, f64)> = (1..=90).flat_map(|k| [k as f64, -(k as f64)]).map(|k| k.to_radians()).map(|by| (clear(by), by)).filter(|c| c.0 > 0.05).collect();
    choices.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.abs().total_cmp(&b.1.abs())));
    choices.iter().take(6).find_map(|&(_, by)| {
        let mut out = body.clone();
        for &s in &seams {
            turn_seam(&mut out, s, by, &angle)?;
        }
        for x in [f, g] {
            let loops = out.faces[x].loops.clone();
            let round: Vec<Vec3> = loops[0].iter().flat_map(|c| (0..8).map(|k| (*c, k as f64 / 8.0))).map(|(c, k)| out.coedge_point(c, k)).collect();
            if !within_half_turn(&out.faces[x].surface, &round) {
                return None;
            }
            let chart = out.fit_face_chart(&out.faces[x].surface, out.faces[x].flipped, &loops);
            out.faces[x].chart = chart;
        }
        Some(out)
    })
}

/// Turns one seam by an angle about its wall's axis, cutting the edges it then ends on in two. What's passed goes from the face it
/// turns into to the other.
fn turn_seam(body: &mut Body, seam: usize, by: f64, angle: &dyn Fn(Vec3) -> f64) -> Option<()> {
    let uses = body.edge_uses();
    let [a, b] = uses[seam].as_slice() else { return None };
    let (a, b) = (a.0, b.0);
    let from = angle(body.edges[seam].eval_mid());
    // The loop of a face from just after the seam on, the seam last.
    let after = |body: &Body, face: usize| -> Option<Vec<Coedge>> {
        let lp = &body.faces[face].loops[0];
        let k = lp.iter().position(|c| c.edge == seam)?;
        Some(lp[k + 1..].iter().chain(&lp[..=k]).copied().collect())
    };
    // Along a chain away from the seam, where it has turned by that much. `None` if it goes the other way or back.
    let goes_past = |body: &Body, chain: &mut dyn Iterator<Item = (Coedge, bool)>| -> Option<Crossed> {
        const LOOKS: usize = 32;
        let mut so_far = 0.0;
        for (passed, (c, backward)) in chain.enumerate() {
            if c.edge == seam {
                return None;
            }
            let at = |k: f64| body.coedge_point(c, if backward { 1.0 - k } else { k });
            let mut last = angle(at(0.0));
            for k in 1..=LOOKS {
                let (lo, hi) = ((k - 1) as f64 / LOOKS as f64, k as f64 / LOOKS as f64);
                let now = angle(at(hi));
                let step = wrap_pi(now - last);
                if step * by < -1e-9 {
                    return None;
                }
                if (so_far + step).abs() >= by.abs() {
                    let (mut x, mut y) = (lo, hi);
                    for _ in 0..60 {
                        let m = (x + y) / 2.0;
                        if (so_far + wrap_pi(angle(at(m)) - last)).abs() < by.abs() { x = m } else { y = m }
                    }
                    let k = (x + y) / 2.0;
                    let e = &body.edges[c.edge];
                    return Some(Crossed { passed, t: e.t0 + (e.t1 - e.t0) * if backward == c.reversed { k } else { 1.0 - k } });
                }
                so_far += step;
                last = now;
            }
        }
        None
    };
    for (wide, narrow) in [(a, b), (b, a)] {
        let chain = after(body, wide)?;
        let n = chain.len() - 1;
        let (Some(ahead), Some(behind)) = (goes_past(body, &mut chain[..n].iter().map(|c| (*c, false))), goes_past(body, &mut chain[..n].iter().rev().map(|c| (*c, true)))) else { continue };
        // The two ends are on different edges, with some of the face left between.
        if ahead.passed + behind.passed + 2 > n {
            continue;
        }
        let (first, last) = (chain[ahead.passed], chain[n - 1 - behind.passed]);
        let (near_a, far_a, va) = cut(body, first, ahead.t)?;
        let (far_b, near_b, vb) = cut(body, last, behind.t)?;
        let seam_w = chain[n];
        let mut wide_loop = vec![far_a];
        wide_loop.extend(&chain[ahead.passed + 1..n - 1 - behind.passed]);
        wide_loop.extend([far_b, seam_w]);
        let mut to_narrow = after(body, narrow)?;
        let seam_n = to_narrow.pop()?;
        // On to where the seam was, along what was ahead of it, the seam, and back along what was behind.
        to_narrow.extend(&chain[..ahead.passed]);
        to_narrow.extend([near_a, seam_n, near_b]);
        to_narrow.extend(&chain[n - behind.passed..n]);
        body.faces[wide].loops[0] = wide_loop;
        body.faces[narrow].loops[0] = to_narrow;
        // The seam ends the wider face's loop at where that starts.
        let (v0, v1) = if seam_w.reversed { (va, vb) } else { (vb, va) };
        let (p, q) = (body.vertices[v0], body.vertices[v1]);
        let length = p.dist(q);
        if length < 1e-6 {
            return None;
        }
        let edge = &mut body.edges[seam];
        (edge.curve, edge.t0, edge.t1, edge.v0, edge.v1) = (Curve::Line { origin: p, dir: (q - p) / length }, 0.0, length, v0, v1);
        let on = angle(edge.eval_mid());
        return (wrap_pi(on - from - by).abs() < 1e-6 && body.faces[wide].surface.sdf(body.edges[seam].eval_mid()).abs() < 1e-7).then_some(());
    }
    None
}

/// Cuts an edge in two at a parameter, in every loop it's in: the two pieces in the way this coedge goes, and the new vertex.
fn cut(body: &mut Body, c: Coedge, t: f64) -> Option<(Coedge, Coedge, usize)> {
    let edge = body.edges[c.edge].clone();
    let room = 1e-4 * (edge.t1 - edge.t0);
    if !(t > edge.t0 + room && t < edge.t1 - room) {
        return None;
    }
    let (v, later) = (body.vertices.len(), body.edges.len());
    body.vertices.push(edge.curve.eval(t));
    let mut second = edge;
    (second.t0, second.v0) = (t, v);
    body.edges.push(second);
    (body.edges[c.edge].t1, body.edges[c.edge].v1) = (t, v);
    for lp in body.faces.iter_mut().flat_map(|f| f.loops.iter_mut()) {
        let mut k = 0;
        while k < lp.len() {
            if lp[k].edge == c.edge {
                let other = Coedge { edge: later, reversed: lp[k].reversed };
                lp.insert(if lp[k].reversed { k } else { k + 1 }, other);
                k += 1;
            }
            k += 1;
        }
    }
    let (one, two) = (Coedge { edge: c.edge, reversed: c.reversed }, Coedge { edge: later, reversed: c.reversed });
    Some(if c.reversed { (two, one, v) } else { (one, two, v) })
}
