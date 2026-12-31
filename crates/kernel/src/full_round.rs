//! Fillets that take the place of a whole face, tangent to it and to the faces either side of it: the round top of a rib, or
//! the round floor of a slot.
//!
//! The ball that touches all three faces at once touches the middle one along a single line. So the two halves either side
//! of that line are plain fillets, on the middle face's edges with either side, and what's to be found is their radius.

use crate::blend::{edge_is_convex, fillet_unrolled, propagate_tangents, BlendOptions};
use crate::boolean::classify::{FaceLoc, Index};
use crate::boolean::ssi::coincident;
use crate::error::{Error, Result};
use crate::math::*;
use crate::rolling::ball_between;
use crate::topo::Body;

/// Where along an edge the ball is looked at, as shares of its length.
const PLACES: [f64; 7] = [0.1, 0.25, 0.4, 0.5, 0.6, 0.75, 0.9];

/// By how much of itself the radius is made smaller, one after the other, where the two rounds can't be told apart.
const SHORT: [f64; 3] = [1e-14, 1e-13, 1e-12];

/// Rounds a face off completely: `middle` gives way to a round that's tangent to it and to the faces on either side.
pub fn full_round(body: &Body, side1: &[usize], middle: &[usize], side2: &[usize], feature: u32) -> Result<Body> {
    body.needs_solid("a full round")?;
    for (list, what) in [(side1, "on its first side"), (middle, "in the middle"), (side2, "on its second side")] {
        if list.is_empty() {
            return Err(Error::InvalidInput(format!("a full round needs a face {what}")));
        }
        if let Some(f) = list.iter().find(|f| **f >= body.faces.len()) {
            return Err(Error::InvalidInput(format!("there is no face {f}")));
        }
    }
    if side1.iter().any(|f| middle.contains(f) || side2.contains(f)) || side2.iter().any(|f| middle.contains(f)) {
        return Err(Error::InvalidInput("a full round has the same face in two of its three places".into()));
    }
    let uses = body.edge_uses();
    // The face on the far side of each edge the middle ends at, if it is one.
    let beyond = |e: usize| -> Option<usize> {
        match uses[e].as_slice() {
            [a, b] if middle.contains(&a.0) != middle.contains(&b.0) => Some(if middle.contains(&a.0) { b.0 } else { a.0 }),
            _ => None,
        }
    };
    let along = |side: &[usize], what: &str| -> Result<Vec<usize>> {
        let picked: Vec<usize> = (0..body.edges.len()).filter(|e| beyond(*e).is_some_and(|f| side.contains(&f))).collect();
        if picked.is_empty() {
            return Err(Error::InvalidInput(format!("a full round's middle face doesn't meet the face on its {what} side")));
        }
        let all = propagate_tangents(body, &picked)?;
        match all.iter().find(|e| beyond(**e).is_none()) {
            Some(e) => Err(Error::Unsupported("a full round where the middle face's edge goes on smoothly past the end of that face isn't available yet".into()).at(body.edges[*e].eval_mid())),
            None => Ok(all),
        }
    };
    let edges = [along(side1, "first")?, along(side2, "second")?];
    if let Some(e) = edges[0].iter().find(|e| edges[1].contains(e)) {
        return Err(Error::InvalidInput("a full round's two sides run smoothly into each other, so they're one side".into()).at(body.edges[*e].eval_mid()));
    }
    let both: Vec<usize> = edges.concat();
    let convex = edge_is_convex(body, &uses, both[0]);
    if let Some(e) = both.iter().find(|e| edge_is_convex(body, &uses, **e) != convex || convex.is_none()) {
        return Err(Error::InvalidInput("a full round's middle face has to stick out from both sides, or be sunk between them, all along".into()).at(body.edges[*e].eval_mid()));
    }
    let side = if convex == Some(true) { -1.0 } else { 1.0 };

    let index = Index::new(body);
    let size = index.bounds.diagonal();
    let mut radii: Vec<(f64, Vec3)> = Vec::new();
    for (near, far) in [(&edges[0], &edges[1]), (&edges[1], &edges[0])] {
        for &e in near {
            let edge = &body.edges[e];
            for s in PLACES {
                let t = edge.t0 + (edge.t1 - edge.t0) * s;
                let (p, along) = (edge.curve.eval(t), edge.curve.derivative(t).normalized());
                // Across the middle, square to this edge, is its edge on the other side.
                let across = far.iter().flat_map(|g| crossings(body, *g, p, along)).min_by(|a, b| a.1.dist(p).total_cmp(&b.1.dist(p)));
                // Past the end of the other side, as by a slanted end or round a sharp corner, there's nothing to touch.
                let Some((g, q)) = across else { continue };
                let faces = [beyond(e), uses[e].iter().map(|u| u.0).find(|f| middle.contains(f)), beyond(g)];
                let [Some(a), Some(m), Some(b)] = faces else { continue };
                let unfit = || Error::InvalidInput("no ball touches all three of a full round's faces here".into()).at(p);
                let (center, r) = ball_between(body, [a, m, b], (p + q) / 2.0, along, p.dist(q) / 2.0, side).ok_or_else(unfit)?;
                for (f, which) in [(a, "a side"), (m, "the middle"), (b, "a side")] {
                    let face = &body.faces[f];
                    let at = center - face.outward_normal(center) * (side * r);
                    let on = (0..body.faces.len()).filter(|k| coincident(&body.faces[*k].surface, &face.surface, size).is_some()).any(|k| index.locate_on_face(k, at, 1e-6) != FaceLoc::Outside);
                    if !on {
                        return Err(Error::InvalidInput(format!("a full round here has a radius of {r:.4}, and would touch {which} past where that face ends")).at(p));
                    }
                }
                radii.push((r, p));
            }
        }
    }
    let by_size = |a: &&(f64, Vec3), b: &&(f64, Vec3)| a.0.total_cmp(&b.0);
    let (Some(least), Some(most)) = (radii.iter().min_by(by_size), radii.iter().max_by(by_size)) else {
        return Err(Error::InvalidInput("a full round's two sides aren't across from each other anywhere".into()));
    };
    if most.0 - least.0 > 1e-6 {
        return Err(Error::Unsupported(format!("a full round of a face whose width changes isn't available yet: its radius would go from {:.4} to {:.4}", least.0, most.0)).at(most.1));
    }
    let mut sorted: Vec<f64> = radii.iter().map(|x| x.0).collect();
    sorted.sort_unstable_by(f64::total_cmp);
    let radius = sorted[sorted.len() / 2];
    let round = |radius: f64| fillet_unrolled(body, &both, radius, BlendOptions { propagate: true }, feature);
    // The two rounds just touch, along the middle. When rounding has made the radius the least bit too big, they cross instead,
    // and as slowly as they part there, that's far enough off the middle to be neither one line nor two. A hair less, far
    // below what a point's place is good for, and they just miss each other. A ball rolled along one side after the other would
    // take the first of these as it is, and leave a sliver of the middle.
    let out = round(radius).or_else(|why| SHORT.iter().find_map(|by| round(radius * (1.0 - by)).ok()).ok_or(why))?;

    // All of the middle has to be gone. What's left of it would be a face between the same names.
    for &m in middle {
        let tag = body.faces[m].tag;
        let count = |b: &Body| b.faces.iter().filter(|f| f.tag == tag).count();
        let going = middle.iter().filter(|k| body.faces[**k].tag == tag).count();
        if count(&out) + going > count(body) {
            let at = body.edges[both[0]].eval_mid();
            return Err(Error::InvalidInput("a full round doesn't take up all of its middle face, which goes on past where the two sides are across from each other".into()).at(at));
        }
    }
    Ok(out)
}

/// Where an edge crosses the plane through `p` square to `along`.
fn crossings(body: &Body, e: usize, p: Vec3, along: Vec3) -> Vec<(usize, Vec3)> {
    const STEPS: usize = 64;
    let edge = &body.edges[e];
    let off = |t: f64| (edge.curve.eval(t) - p).dot(along);
    let at = |k: usize| edge.t0 + (edge.t1 - edge.t0) * k as f64 / STEPS as f64;
    let mut out = Vec::new();
    for k in 0..STEPS {
        let (mut a, mut b) = (at(k), at(k + 1));
        let (fa, fb) = (off(a), off(b));
        // Running along in the plane isn't crossing it.
        if fa.abs() < 1e-9 && fb.abs() < 1e-9 {
            continue;
        }
        if fa == 0.0 || fa * fb < 0.0 || (k + 1 == STEPS && fb == 0.0) {
            for _ in 0..80 {
                let m = (a + b) / 2.0;
                if (off(m) > 0.0) == (fa > 0.0) { a = m } else { b = m }
            }
            out.push((e, edge.curve.eval(if fa == 0.0 { at(k) } else { (a + b) / 2.0 })));
        }
    }
    out
}
