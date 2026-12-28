//! Fillets with more than one radius: different radii on different edges, which can meet at a corner, and a radius that
//! varies along a chain of edges.
//!
//! Where edges of different radii meet at a corner, the corner comes out of doing them in the right order. The largest goes
//! first, and whichever edges then run smoothly around it become one chain. If those have different radii, the radius goes
//! smoothly from one to the other around the piece between them, so no extra patch is needed and nothing is left sharp. The
//! exception is an edge that's the odd one out at a corner, convex among concave or the other way round, which always goes
//! first, as nothing else can run around a corner like that.

use crate::blend::{edge_is_convex, edges_left_in, fillet_route, fillet_with, BlendOptions, odd_ones_at_corners, propagate_tangents, same_edges_in};
use crate::error::{Error, Result};
use crate::math::*;
use crate::rolling::{along_spans, blend_varying, fillet_running_out, opposites_meet, radii_for_width, Varying};
use crate::topo::Body;

/// What radius a set of edges has.
#[derive(Clone, Debug, PartialEq)]
pub enum Radius {
    /// The same all along.
    Constant(f64),
    /// By how far along the chain of edges, from 0 to 1, in straight lines between these. It's measured from the end nearest
    /// `start`, or without one, from the end with the lowest x, then y, then z.
    Along { stations: Vec<(f64, f64)>, start: Option<Vec3> },
}

impl Radius {
    fn largest(&self) -> f64 {
        match self {
            Radius::Constant(r) => *r,
            Radius::Along { stations, .. } => stations.iter().map(|s| s.1).fold(0.0, f64::max),
        }
    }

    fn check(&self) -> Result<()> {
        let fine = |r: f64| r.is_finite() && r >= MIN_FEATURE;
        match self {
            Radius::Constant(r) if !fine(*r) => Err(Error::InvalidInput(format!("fillet radius {r} is too small"))),
            Radius::Constant(_) => Ok(()),
            Radius::Along { stations, .. } => {
                if stations.is_empty() {
                    return Err(Error::InvalidInput("a radius along a chain of edges needs at least one station".into()));
                }
                for (at, r) in stations {
                    if !at.is_finite() || !(0.0..=1.0).contains(at) {
                        return Err(Error::InvalidInput(format!("a radius's place along its edges has to be from 0 to 1, and this is {at}")));
                    }
                    if !fine(*r) {
                        return Err(Error::InvalidInput(format!("fillet radius {r} is too small")));
                    }
                }
                if stations.windows(2).any(|w| !(w[1].0 > w[0].0)) {
                    return Err(Error::InvalidInput("a radius's places along its edges have to go up in order".into()));
                }
                Ok(())
            }
        }
    }
}

/// Each edge's radii at fractions along it, from its start to its end as it runs.
type Spans = Vec<(usize, Vec<(f64, f64)>)>;

/// A set of edges and its radius, while they're being worked through.
struct Set {
    edges: Vec<usize>,
    radius: Radius,
    /// Each edge's own radii, where they've been worked out along a chain that's since been taken apart.
    spans: Option<Spans>,
}

impl Set {
    fn spans_on(&self, body: &Body) -> Result<Spans> {
        if let Some(spans) = &self.spans {
            return Ok(spans.iter().filter(|x| self.edges.contains(&x.0)).cloned().collect());
        }
        match &self.radius {
            Radius::Constant(r) => Ok(self.edges.iter().map(|e| (*e, vec![(0.0, *r), (1.0, *r)])).collect()),
            Radius::Along { stations, start } => along_spans(body, &self.edges, stations, *start),
        }
    }

    fn constant(&self) -> Option<f64> {
        match (&self.radius, &self.spans) {
            (Radius::Constant(r), None) => Some(*r),
            _ => None,
        }
    }

    /// The same set on a body made from the one it was on.
    fn moved_to(&self, old: &Body, new: &Body) -> Set {
        let Some(spans) = &self.spans else {
            return Set { edges: same_edges_in(old, &self.edges, new), radius: self.radius.clone(), spans: None };
        };
        let mut moved = Spans::new();
        for (e, points) in spans.iter().filter(|x| self.edges.contains(&x.0)) {
            // What's left of an edge keeps the radii it had from end to end, whichever way round it runs now.
            let o = &old.edges[*e];
            for g in same_edges_in(old, &[*e], new) {
                let n = &new.edges[g];
                let at = |t: f64| o.curve.closest(n.curve.eval(t), o.t0, o.t1).0;
                let backward = at(n.t0) > at(n.t1);
                moved.push((g, if backward { points.iter().rev().map(|(f, r)| (1.0 - f, *r)).collect() } else { points.clone() }));
            }
        }
        Set { edges: moved.iter().map(|x| x.0).collect(), radius: self.radius.clone(), spans: Some(moved) }
    }
}

/// Fillets sets of edges, each with its own radius. Faces are named as a plain fillet's are.
pub fn fillet_radii(body: &Body, sets: &[(Vec<usize>, Radius)], feature: u32) -> Result<Body> {
    body.needs_solid("a fillet")?;
    let mut seen: Vec<usize> = Vec::new();
    for (edges, radius) in sets {
        radius.check()?;
        for &e in edges {
            if e >= body.edges.len() {
                return Err(Error::InvalidInput(format!("there is no edge {e}")));
            }
            if seen.contains(&e) {
                return Err(Error::InvalidInput(format!("edge {e} has been given two radii")));
            }
            seen.push(e);
        }
    }
    if let Some(done) = all_at_once(body, sets, feature) {
        return done;
    }
    let mut work = body.clone();
    let mut left: Vec<Set> = sets.iter().filter(|s| !s.0.is_empty()).map(|s| Set { edges: s.0.clone(), radius: s.1.clone(), spans: None }).collect();
    while !left.is_empty() {
        let this = next_group(&work, &mut left)?;
        let next = &this.edges;
        let chain = propagate_tangents(&work, next)?;
        let others: Vec<Set> = left
            .iter()
            .map(|s| Set { edges: s.edges.iter().copied().filter(|e| chain.contains(e)).collect(), radius: s.radius.clone(), spans: s.spans.clone() })
            .filter(|x| !x.edges.is_empty())
            .collect();
        let done = match (this.constant(), others.is_empty()) {
            (Some(r), true) => fillet_route(&work, &chain, next, r, feature)?,
            (Some(r), false) if others.iter().all(|o| o.constant().is_some()) => {
                // They run into each other smoothly, so they're one chain with its radius going from one to the other.
                let mut by_edge: Vec<(usize, f64)> = next.iter().map(|e| (*e, r)).collect();
                for o in &others {
                    by_edge.extend(o.edges.iter().filter_map(|e| Some((*e, o.constant()?))));
                }
                let picked: Vec<usize> = by_edge.iter().map(|x| x.0).collect();
                for s in &mut left {
                    s.edges.retain(|e| !picked.contains(e));
                }
                blend_varying(&work, &picked, &Varying::ByEdge(by_edge), feature)?
            }
            _ => match (&this.radius, &this.spans, others.is_empty()) {
                (Radius::Along { stations, start }, None, true) => blend_varying(&work, next, &Varying::Along { stations: stations.clone(), start: *start }, feature)?,
                _ => {
                    // A radius along some of them runs smoothly into edges with radii of their own: one chain, each edge
                    // with its own radius from its start to its end, and those with none in between going from one to the
                    // other.
                    let mut spans = this.spans_on(&work)?;
                    for o in &others {
                        spans.extend(o.spans_on(&work)?);
                    }
                    let picked: Vec<usize> = spans.iter().map(|x| x.0).collect();
                    for s in &mut left {
                        s.edges.retain(|e| !picked.contains(e));
                    }
                    blend_varying(&work, &picked, &Varying::Spans(spans), feature)?
                }
            },
        };
        // What's left keeps the radii it has along the edges as they were picked, as these can have been cut back and run on
        // into each other now.
        for s in left.iter_mut().filter(|s| matches!(s.radius, Radius::Along { .. }) && s.spans.is_none()) {
            s.spans = Some(s.spans_on(&work)?);
        }
        for s in &left {
            edges_left_in(&work, &s.edges, &done, s.radius.largest())?;
        }
        left = left.iter().map(|s| s.moved_to(&work, &done)).filter(|s| !s.edges.is_empty()).collect();
        work = done;
    }
    Ok(work)
}

/// Fillets edges so that the round is as wide as this from one of its rims to the other, measured straight across, wherever
/// along an edge that is. Between faces at one angle all along that's one radius, and otherwise the radius changes with it.
pub fn fillet_width(body: &Body, edges: &[usize], width: f64, options: BlendOptions, feature: u32) -> Result<Body> {
    fillet_width_by(body, edges, width, options, fillet_with, feature)
}

/// The same, where it comes to one radius made by `plain`.
pub(crate) fn fillet_width_by(body: &Body, edges: &[usize], width: f64, options: BlendOptions, plain: fn(&Body, &[usize], f64, BlendOptions, u32) -> Result<Body>, feature: u32) -> Result<Body> {
    body.needs_solid("a fillet")?;
    if !(width.is_finite() && width >= MIN_FEATURE) {
        return Err(Error::InvalidInput(format!("fillet width {width} is too small")));
    }
    if edges.is_empty() {
        return Ok(body.clone());
    }
    let radii = radii_for_width(body, edges, width)?;
    let level: Option<Vec<(usize, f64)>> = radii.iter().map(|(e, table)| Some((*e, table.level()?))).collect();
    if let Some(((_, first), rest)) = level.as_deref().and_then(|l| l.split_first()) {
        if rest.iter().all(|x| (x.1 - first).abs() <= 1e-9 * first) {
            return plain(body, edges, *first, options, feature);
        }
    }
    if !options.propagate {
        if let Some((e, _)) = radii.iter().find(|x| !edges.contains(&x.0)) {
            return Err(Error::Unsupported("a fillet given by its width, with a radius that isn't the same everywhere, only goes along whole smooth chains of edges, so it has to follow tangent neighbours".into()).at(body.edges[*e].eval_mid()));
        }
    }
    let Some(level) = level else {
        let all: Vec<usize> = radii.iter().map(|x| x.0).collect();
        return blend_varying(body, &all, &Varying::Tables(radii), feature);
    };
    let mut sets: Vec<(Vec<usize>, Radius)> = Vec::new();
    for (e, r) in level {
        let same = sets.iter_mut().find(|s| (s.1.largest() - r).abs() <= 1e-9 * r);
        match same {
            Some(set) => set.0.push(e),
            None => sets.push((vec![e], Radius::Constant(r))),
        }
    }
    fillet_radii(body, &sets, feature)
}

/// Where convex blends meet concave ones at a corner of four or more edges, no order of doing them works, so they're all done
/// together, whatever radii they come with.
fn all_at_once(body: &Body, sets: &[(Vec<usize>, Radius)], feature: u32) -> Option<Result<Body>> {
    let mut whole: Vec<(Vec<usize>, &Radius)> = Vec::new();
    let mut taken: Vec<usize> = sets.iter().flat_map(|s| s.0.iter().copied()).collect();
    for (edges, radius) in sets {
        // Each with what carries on smoothly from it.
        let more: Vec<usize> = match radius {
            Radius::Constant(_) => propagate_tangents(body, edges).ok()?.into_iter().filter(|e| !taken.contains(e)).collect(),
            Radius::Along { .. } => Vec::new(),
        };
        taken.extend(&more);
        whole.push((edges.iter().copied().chain(more).collect(), radius));
    }
    if !opposites_meet(body, &taken) {
        return None;
    }
    if let [(edges, Radius::Constant(r))] = whole.as_slice() {
        return Some(crate::blend::fillet(body, edges, *r, feature));
    }
    let mut spans = Spans::new();
    for (edges, radius) in whole {
        match (Set { edges, radius: radius.clone(), spans: None }).spans_on(body) {
            Ok(s) => spans.extend(s),
            Err(e) => return Some(Err(e)),
        }
    }
    Some(fillet_running_out(body, spans, feature))
}

/// Takes the edges to do next out of what's left, with their radius: the odd ones out at corners first, then the largest.
/// Where a radius that varies comes to a corner with every edge there blended, and the others there don't come to it with
/// the same, no ball fits them all, so whichever comes to it with less waits for the rest, to run round it afterwards.
fn next_group(work: &Body, left: &mut Vec<Set>) -> Result<Set> {
    let all: Vec<usize> = left.iter().flat_map(|s| s.edges.iter().copied()).collect();
    let largest = left.iter().map(|s| s.radius.largest()).fold(0.0, f64::max);
    let odd = odd_ones_at_corners(work, &all, largest);
    let waiting = if odd.is_empty() { smaller_at_corners(work, left)? } else { Vec::new() };
    // The set to take from: one with an odd one out, or the largest one that isn't all waiting.
    let by_size = |list: &[Set], any: bool| -> Option<usize> {
        (0..list.len()).filter(|&i| any || list[i].edges.iter().any(|e| !waiting.contains(e))).max_by(|a, b| list[*a].radius.largest().total_cmp(&list[*b].radius.largest()))
    };
    let pick = left.iter().position(|s| s.edges.iter().any(|e| odd.contains(e))).or_else(|| by_size(left, false)).or_else(|| by_size(left, true)).unwrap_or(0);
    if !waiting.is_empty() && left[pick].edges.iter().any(|e| waiting.contains(e)) && !left[pick].edges.iter().all(|e| waiting.contains(e)) {
        // Worked out along the whole chain now, as it's about to be taken apart.
        let spans = left[pick].spans_on(work)?;
        let (wait, go): (Vec<usize>, Vec<usize>) = left[pick].edges.iter().partition(|e| waiting.contains(e));
        let radius = left[pick].radius.clone();
        left[pick] = Set { edges: wait, radius: radius.clone(), spans: Some(spans.clone()) };
        return Ok(Set { edges: go, radius, spans: Some(spans) });
    }
    let radius = left[pick].radius.clone();
    let mut next = Vec::new();
    let mut spans: Option<Spans> = None;
    for s in left.iter_mut().filter(|s| s.radius == radius) {
        let any_odd = s.edges.iter().any(|e| odd.contains(e));
        if s.spans.is_some() {
            spans.get_or_insert_with(Spans::new).extend(s.spans_on(work)?);
        }
        s.edges.retain(|e| {
            let take = !any_odd || odd.contains(e);
            if take {
                next.push(*e);
            }
            !take
        });
    }
    left.retain(|s| !s.edges.is_empty());
    Ok(Set { edges: next, radius, spans })
}

/// Edges that come to a corner with less of a radius than another does, where every sharp edge at the corner is blended and
/// one of them has a radius that varies. With constant ones alone, the largest first sees to it.
fn smaller_at_corners(work: &Body, left: &[Set]) -> Result<Vec<usize>> {
    if left.iter().all(|s| s.constant().is_some()) {
        return Ok(Vec::new());
    }
    let uses = work.edge_uses();
    let mut spans = Spans::new();
    for s in left {
        spans.extend(s.spans_on(work)?);
    }
    let mut here: Vec<Vec<(usize, f64)>> = vec![Vec::new(); work.vertices.len()];
    for (e, points) in &spans {
        here[work.edges[*e].v0].push((*e, points[0].1));
        here[work.edges[*e].v1].push((*e, points[points.len() - 1].1));
    }
    let mut sharp = vec![0usize; work.vertices.len()];
    for (e, edge) in work.edges.iter().enumerate() {
        if edge_is_convex(work, &uses, e).is_some() {
            sharp[edge.v0] += 1;
            sharp[edge.v1] += 1;
        }
    }
    let mut out = Vec::new();
    for (_, list) in here.iter().enumerate().filter(|(v, list)| list.len() >= 3 && list.len() == sharp[*v]) {
        let most = list.iter().map(|x| x.1).fold(0.0, f64::max);
        out.extend(list.iter().filter(|x| x.1 < most * (1.0 - 1e-9)).map(|x| x.0));
    }
    out.sort_unstable();
    out.dedup();
    Ok(out)
}
