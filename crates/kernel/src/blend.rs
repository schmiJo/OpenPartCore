//! Constant-radius fillets and chamfers on straight and circular edges.
//!
//! Both reduce to a 2D problem. Cut the two faces across the edge: each becomes a line
//! or an arc through the corner point. A fillet is the circle tangent to both, and a
//! chamfer is the line joining two points. The sliver between that and the corner,
//! swept along the edge, is a tool solid. Subtract it from a convex edge, or add it to
//! a concave one, and the Boolean does all the trimming against neighbouring faces.
//!
//! That keeps this module small and means it can't produce an invalid body without
//! the Boolean's checks refusing it. The price is that it only handles what a swept
//! tool can express, as listed in `docs/KNOWN_LIMITS.md`.

mod direct;

use crate::boolean::classify::{BodyLoc, FaceLoc, Index};
use crate::boolean::ssi::coincident;
use crate::boolean::{boolean_with, BoolOp, Checks};
use crate::multi::boolean_many_with;
use crate::build::{box_solid, extrude, revolve, sphere};
use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::hash::HashMap;
use crate::math::*;
use crate::profile::{PathBuilder, Profile, Wire};
use crate::surface::Surface;
use crate::topo::{Body, Coedge, Edge, FaceOrigin, FaceTag};
use crate::tried;
use std::cell::Cell;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Kind {
    Fillet(f64),
    Chamfer(f64),
    /// The same, but where a wall is lower than that, it's flatter and ends on the wall's far edge.
    Ramp(f64),
    /// A chamfer with two distances: on the first side of each edge, which `Firsts` has, and on the second.
    Bevel(f64, f64),
    /// A fillet with a radius for either side, as with `Bevel`, how far its section bulges toward the edge, as `Bulge` has it, and
    /// whether its corners are filled with one smooth surface in place of a ball.
    Shaped(f64, f64, Bulge, bool),
}

/// How a shaped fillet's section goes between where it touches the two faces, always tangent to both.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Bulge {
    /// The circle's arc where the two radii are the same, and between flat faces that arc drawn out to one side otherwise.
    Round,
    /// By rho: how far of the way the arc's middle is from the line between its ends to where its tangents meet.
    Conic(f64),
    /// As curved as each face where it touches it, so that light runs over the join without a break, by a magnitude from 0 to
    /// just under 1: the more, the nearer the middle comes to where the tangents meet.
    Curved(f64),
}

/// For each edge of a body, the face a chamfer's first distance is on, for the edges that are asked about.
pub(crate) type Firsts = HashMap<usize, usize>;

impl Kind {
    /// The radius, or the chamfer's distance, the larger of two.
    pub(crate) fn size(self) -> f64 {
        match self {
            Kind::Fillet(r) | Kind::Chamfer(r) | Kind::Ramp(r) => r,
            Kind::Bevel(a, b) | Kind::Shaped(a, b, ..) => a.max(b),
        }
    }

    /// The same kind of blend, of another size.
    pub(crate) fn sized(self, size: f64) -> Kind {
        match self {
            Kind::Fillet(_) => Kind::Fillet(size),
            Kind::Chamfer(_) => Kind::Chamfer(size),
            Kind::Ramp(_) => Kind::Ramp(size),
            Kind::Bevel(a, b) => {
                let k = size / a.max(b);
                Kind::Bevel(a * k, b * k)
            }
            Kind::Shaped(a, b, bulge, smooth) => {
                let k = size / a.max(b);
                Kind::Shaped(a * k, b * k, bulge, smooth)
            }
        }
    }

    pub(crate) fn name(self) -> &'static str {
        match self {
            Kind::Fillet(_) | Kind::Shaped(..) => "fillet",
            Kind::Chamfer(_) | Kind::Ramp(_) | Kind::Bevel(..) => "chamfer",
        }
    }

    /// Whether its two sides differ, so that it matters which of an edge's faces is the first.
    pub(crate) fn has_first_side(&self) -> bool {
        match self {
            Kind::Bevel(..) => true,
            Kind::Shaped(a, b, ..) => a != b,
            Kind::Fillet(_) | Kind::Chamfer(_) | Kind::Ramp(_) => false,
        }
    }

    pub(crate) fn is_fillet(self) -> bool {
        matches!(self, Kind::Fillet(_) | Kind::Shaped(..))
    }
}

/// Why the usual route leaves a blend to [`blend_meeting`].
const PAST_ITS_WALL: &str = "a blend is past the slanted wall its edge ends at, all along that edge";
/// How a refusal starts where the wall at the end of a circular edge is too nearly in line with it to end on.
const IN_LINE: &str = "the wall where this edge ends";

/// A face's trace in the cross-section plane, near the corner.
#[derive(Clone, Copy, Debug)]
enum Trace {
    Line,
    Arc { centre: Vec2, radius: f64 },
}

#[derive(Clone, Copy, Debug)]
struct Side {
    trace: Trace,
    /// Unit direction from the corner into the face.
    into: Vec2,
    /// Outward normal of the face at the corner.
    normal: Vec2,
    face: usize,
    /// How far a chamfer goes along it.
    cut: f64,
}

/// The end of a run that stops part of the way along its edge, where there's no vertex.
const NO_VERTEX: usize = usize::MAX;

/// One logical edge: body edges on the same curve, end to end.
#[derive(Clone, Debug)]
struct Run {
    curve: Curve,
    t0: f64,
    t1: f64,
    v0: usize,
    v1: usize,
    closed: bool,
    faces: [usize; 2],
    /// Body edges making up the run.
    members: Vec<usize>,
    /// The plane its tool is to end on exactly at either end, where that isn't its own square end: see `ending_on_arcs`.
    caps: [Option<Frame>; 2],
}

/// How a swept tool should finish at one end of its edge.
#[derive(Clone, Copy, Debug)]
enum End {
    /// Stop exactly at the end of the edge.
    Flush,
    /// Run past the end by this far: there is nothing there to damage.
    Extend(f64),
    /// Run past the end and then trim to this plane, keeping the side `keep` is on. On a circular run, only what's within
    /// `back` (an angle) of the end, or past it, is trimmed, as further round the run can be on either side of the plane.
    Clip { plane: Frame, keep: Vec3, reach: f64, back: f64 },
}

impl End {
    /// How far it runs on with nothing to trim it.
    fn past(&self) -> f64 {
        match self {
            End::Extend(x) => *x,
            _ => 0.0,
        }
    }
}

/// What stands on a wall, for blending its edges that end at the wall: the tools run on past it, and what they take out of the
/// wall is put back.
struct Standing {
    /// The body without it.
    base: Body,
    /// The room it takes up.
    room: Aabb,
    /// How far past the wall the edges ending at these vertices meet each other, where they do.
    meets: Vec<(usize, f64)>,
}

/// How a blend treats the edges it was given.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BlendOptions {
    /// Follow tangent neighbours of the selected edges. Without this, a blend on one
    /// edge of a smooth chain stops flush at the end of that edge and leaves a step.
    pub propagate: bool,
}

/// Which edges of the body a fillet or chamfer refused is about, by the place its message names: those of `picked` through
/// that place, or any others there, where it carried on along them. More than one where that's a corner, and none where it
/// names no place or one that isn't on an edge.
pub fn refused_edges(body: &Body, picked: &[usize], why: &Error) -> Vec<usize> {
    // The place is written to four decimals.
    const NEAR: f64 = 2e-4;
    let Some(p) = why.place() else { return Vec::new() };
    let there = |e: usize| {
        let edge = &body.edges[e];
        edge.curve.could_be_within(p, edge.t0, edge.t1, NEAR) && edge.curve.closest(p, edge.t0, edge.t1).1 <= NEAR
    };
    let found: Vec<usize> = picked.iter().copied().filter(|&e| e < body.edges.len() && there(e)).collect();
    if found.is_empty() {
        (0..body.edges.len()).filter(|&e| there(e)).collect()
    } else {
        found
    }
}

/// Rounds the given edges to a radius, following them around tangent corners.
pub fn fillet(body: &Body, edges: &[usize], radius: f64, feature: u32) -> Result<Body> {
    fillet_with(body, edges, radius, BlendOptions { propagate: true }, feature)
}

/// Rounds edges to a radius, with control over tangent propagation. Where an edge meets one that was rounded to the same radius
/// before, they're all made at once, which is what they'd be if they had been picked together: at a square corner always, and
/// at others where it can't be done on its own.
pub fn fillet_with(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Result<Body> {
    let all_ways = |body: &Body, edges: &[usize]| fillet_unrolled(body, edges, radius, options, feature).or_else(|why| by_rolling(body, edges, radius, options, feature).ok_or(why));
    all_ways(body, edges)
        .or_else(|why| without_seams(body, edges, options, "fillet", all_ways).ok_or(why))
        .or_else(|why| last_ways(body, edges, Kind::Fillet(radius), options, feature).ok_or(why))
        .or_else(|why| with_other_seams(body, edges, options, "fillet", crate::seams::further_out_of_the_way, all_ways).ok_or(why))
}

/// The very last things to try: see `rolling::blend_nearly_round`, `rolling::blend_afresh_at_each` and
/// `rolling::blend_ending_on_two`.
fn last_ways(body: &Body, edges: &[usize], kind: Kind, options: BlendOptions, feature: u32) -> Option<Body> {
    if !(kind.size().is_finite() && kind.size() >= MIN_FEATURE) || edges.iter().any(|&e| e >= body.edges.len()) {
        return None;
    }
    let all = propagate_tangents(body, edges).ok()?;
    if !options.propagate && all.len() > edges.len() {
        return None;
    }
    let round = crate::rolling::blend_nearly_round(body, &all, kind, feature).ok();
    let each = round.or_else(|| beside_free_form(body, &all).then(|| crate::rolling::blend_afresh_at_each(body, &all, kind, feature).ok()).flatten());
    // Bevels between flat faces stop square at such an end, so one that ran on between others would be a second way.
    each.or_else(|| matches!(kind, Kind::Fillet(_)).then(|| crate::rolling::blend_ending_on_two(body, &all, kind, feature).ok()).flatten())
}

/// Blends a refused one on the same part without the seams that only cut one surface in pieces, as beside a corner whose next
/// face is narrower than the ball. A Boolean leaves none of those either, and the faces keep all their names. One that has to
/// stay, on a wall that goes round by more than half a turn, moves further from the corner.
fn without_seams(body: &Body, edges: &[usize], options: BlendOptions, name: &str, make: impl Fn(&Body, &[usize]) -> Result<Body>) -> Option<Body> {
    with_other_seams(body, edges, options, name, crate::seams::out_of_the_way, make)
}

/// The same with the seams moved as `tidied` does it. `further_out_of_the_way` is only for fillets, and only when everything else has
/// refused: bevels stop square at such a corner, and one that ran on over it would be a second way.
fn with_other_seams(body: &Body, edges: &[usize], options: BlendOptions, name: &str, tidied: fn(&Body, &[usize]) -> Option<(Body, Vec<usize>)>, make: impl Fn(&Body, &[usize]) -> Result<Body>) -> Option<Body> {
    if edges.iter().any(|&e| e >= body.edges.len()) {
        return None;
    }
    let selected = if options.propagate { propagate_tangents(body, edges).ok()? } else { edges.to_vec() };
    // Only where a face at the edges, or at their ends, goes on over a seam.
    let ends: Vec<usize> = selected.iter().flat_map(|&e| [body.edges[e].v0, body.edges[e].v1]).collect();
    let near: Vec<usize> = (0..body.faces.len()).filter(|&f| body.faces[f].loops.iter().flatten().any(|c| ends.contains(&body.start_vertex(*c)))).collect();
    let uses = body.edge_uses();
    let size = body.rough_aabb().diagonal();
    let seam = |list: &[(usize, usize, usize, bool)]| matches!(list, [a, b] if (near.contains(&a.0) || near.contains(&b.0)) && coincident(&body.faces[a.0].surface, &body.faces[b.0].surface, size).is_some());
    if !uses.iter().any(|list| seam(list)) {
        return None;
    }
    let (tidy, picked) = tidied(body, &selected)?;
    let lies_on = |p: Vec3, e: &Edge| e.curve.could_be_within(p, e.t0, e.t1, 1e-7) && e.curve.closest(p, e.t0, e.t1).1 < 1e-7;
    // An edge that wasn't picked can have become one with a picked one, which goes on into it.
    if !options.propagate && (0..body.edges.len()).any(|e| !selected.contains(&e) && picked.iter().any(|&g| lies_on(body.edges[e].eval_mid(), &tidy.edges[g]))) {
        return None;
    }
    let out = make(&tidy, &picked).ok()?;
    let along: Vec<(Vec3, bool, bool)> = selected.iter().filter_map(|&e| Some((body.edges[e].eval_mid(), edge_is_convex(body, &uses, e)?, true))).collect();
    check_blend(body, &out, &along, name).ok()?;
    Some(out)
}

/// The same without the rolling ball at the end, for what tries another radius when one is refused.
pub(crate) fn fillet_unrolled(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Result<Body> {
    fillet_once(body, edges, radius, options, feature).or_else(|why| {
        let again = fillet_again(body, edges, radius, options, feature);
        again.or_else(|| touches_twice(&why).then(|| fillet_alone(body, edges, radius, options, Fit::Twice, feature).ok()).flatten()).ok_or(why)
    })
}

/// Which of the fitted route's ways a blend takes where it comes to that.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Fit {
    Plain,
    /// As `rolling::blend_afresh`.
    Afresh,
    /// As `rolling::blend_touching_twice`.
    Twice,
}

/// Whether a blend was refused because one of its chains touches a face in more than one place.
fn touches_twice(why: &Error) -> bool {
    matches!(why, Error::Unsupported(text) if text.contains(crate::rolling::TWICE))
}

/// What's left to try for a fillet that was refused. Only then, so that every fillet that can be made without it is made the
/// same way as ever, and the refusal that's told of is the first one.
fn fillet_again(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Option<Body> {
    if !(radius.is_finite() && radius >= MIN_FEATURE) || edges.iter().any(|&e| e >= body.edges.len()) {
        return None;
    }
    let afresh = beside_free_form(body, edges).then(|| fillet_alone(body, edges, radius, options, Fit::Afresh, feature).ok()).flatten();
    afresh.or_else(|| inside_first(body, edges, radius, options, feature)).or_else(|| over_a_narrow_gap(body, edges, radius, options, feature)).or_else(|| outside_first(body, edges, radius, options, feature)).or_else(|| over_a_ridge(body, edges, radius, options, feature)).or_else(|| over_smaller_rounds(body, edges, radius, options, feature)).or_else(|| onto_the_floor(body, edges, radius, options, feature)).or_else(|| round_the_foot(body, edges, radius, options, feature))
}

/// The last things to try: a ball rolled along each chain by itself, over whatever it comes to, and one that stops where a side
/// comes down smoothly to the face across the end. Chains that the other ways can
/// round alone are left to them.
fn by_rolling(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Option<Body> {
    if !(radius.is_finite() && radius >= MIN_FEATURE) || edges.iter().any(|&e| e >= body.edges.len()) {
        return None;
    }
    let all = propagate_tangents(body, edges).ok()?;
    if !options.propagate && all.len() > edges.len() {
        return None;
    }
    let uses = body.edge_uses();
    let mut left = all.clone();
    let mut chains: Vec<Vec<usize>> = Vec::new();
    while let Some(&e) = left.first() {
        let chain = propagate_tangents(body, &[e]).ok()?;
        left.retain(|x| !chain.contains(x));
        chains.push(chain);
    }
    // Where two of them meet is a corner, which one ball after another doesn't make.
    let ends = |c: &[usize]| -> Vec<usize> { c.iter().flat_map(|&e| [body.edges[e].v0, body.edges[e].v1]).collect() };
    for (k, a) in chains.iter().enumerate() {
        let of_a = ends(a);
        if chains[k + 1..].iter().any(|b| ends(b).iter().any(|v| of_a.contains(v))) {
            return None;
        }
    }
    let sharp: Vec<usize> = (0..body.edges.len()).filter(|e| !all.contains(e)).collect();
    let mut done = body.clone();
    for chain in &chains {
        let now = edges_left_in(body, chain, &done, radius).ok()?;
        let on = propagate_tangents(&done, &now).ok()?;
        if same_edges_in(body, &sharp, &done).iter().any(|e| on.contains(e)) {
            return None;
        }
        let alone = if chains.len() > 1 { fillet_alone(&done, &on, radius, BlendOptions { propagate: true }, Fit::Plain, feature).ok() } else { None };
        done = match alone {
            Some(x) => x,
            // Then with its ends settling onto what they come down to smoothly, as where a wall's rounded corner turns into the
            // side the chain ends at.
            None => crate::rolling::blend_rolling(&done, &on, radius, feature).or_else(|_| crate::rolling::blend_settling(&done, &on, Kind::Fillet(radius), feature)).ok()?,
        };
    }
    let along: Vec<(Vec3, bool, bool)> = all.iter().filter_map(|&e| Some((body.edges[e].eval_mid(), edge_is_convex(body, &uses, e)?, true))).collect();
    check_blend(body, &done, &along, "fillet").ok()?;
    Some(done)
}

/// Rounds the edges round a side that go in, and those that stick out and come down to them at a slant, as round one side of a
/// stiffening rib. The round of the slanted edge goes on round the end of the foot's at its full radius, down into the floor,
/// which cuts it, as it does with an upright edge.
fn onto_the_floor(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Option<Body> {
    let selected = propagate_tangents(body, edges).ok()?;
    if !options.propagate && selected.len() > edges.len() {
        return None;
    }
    let uses = body.edge_uses();
    let (inside, rest): (Vec<usize>, Vec<usize>) = selected.iter().partition(|&&e| edge_is_convex(body, &uses, e) == Some(false));
    let ends = |e: usize| [body.edges[e].v0, body.edges[e].v1];
    if !rest.iter().any(|&e| inside.iter().any(|&i| ends(i).iter().any(|v| ends(e).contains(v)))) {
        return None;
    }
    let done = fillet_alone(body, &inside, radius, BlendOptions { propagate: true }, Fit::Plain, feature).ok()?;
    let left = edges_left_in(body, &rest, &done, radius).ok()?;
    let chain = propagate_tangents(&done, &left).ok()?;
    // As in `inside_first`: not on along an edge that's to stay sharp. Where the end of a foot's round goes smoothly on into one, as
    // where the rib stands flush with the edge of its plate, the round gets smaller along that end until there's nothing of it, as
    // in `mixed_corners`.
    let sharp: Vec<usize> = (0..body.edges.len()).filter(|e| !selected.contains(e)).collect();
    let stay: Vec<usize> = same_edges_in(body, &sharp, &done).into_iter().filter(|e| chain.contains(e)).collect();
    let out = if stay.is_empty() {
        crate::rolling::blend_settling(&done, &chain, Kind::Fillet(radius), feature).or_else(|_| crate::rolling::blend_settling_beside(&done, &chain, Kind::Fillet(radius), feature)).ok()?
    } else {
        let ends_of = |e: usize| [done.edges[e].v0, done.edges[e].v1];
        let touches = |v: usize, list: &[usize]| list.iter().any(|&e| ends_of(e).contains(&v));
        // The ends of the feet's rounds, and nothing else that wasn't picked.
        let made: Vec<usize> = chain.iter().copied().filter(|e| !left.contains(e) && ends_of(*e).iter().any(|v| touches(*v, &left)) && !stay.contains(e)).collect();
        let mut spans: Vec<(usize, Vec<(f64, f64)>)> = left.iter().map(|&e| (e, vec![(0.0, radius), (1.0, radius)])).collect();
        for &e in &made {
            let ([v0, v1], full) = (ends_of(e), vec![(0.0, radius), (1.0, radius)]);
            spans.push((e, if touches(v1, &stay) { vec![(0.0, radius), (1.0, 0.0)] } else if touches(v0, &stay) { vec![(0.0, 0.0), (1.0, radius)] } else { full }));
        }
        let picked: Vec<usize> = spans.iter().map(|x| x.0).collect();
        crate::rolling::blend_varying_settling(&done, &picked, &crate::rolling::Varying::Spans(spans), feature).ok()?
    };
    let along: Vec<(Vec3, bool, bool)> = selected.iter().map(|&e| (body.edges[e].eval_mid(), !inside.contains(&e), true)).collect();
    check_blend(body, &out, &along, "fillet").ok()?;
    Some(out)
}

/// `mixed_corners` turned inside out: an edge that sticks out comes down to a corner where two go in, of which one is to stay
/// sharp, as an upright edge of a block on a plate with the foot of only one side picked. The upright goes first, and the foot's
/// round runs on round its end, along the arc where it stands on the plate, and comes to nothing where that meets the sharp edge.
fn round_the_foot(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Option<Body> {
    let selected = propagate_tangents(body, edges).ok()?;
    if !options.propagate && selected.len() > edges.len() {
        return None;
    }
    let uses = body.edge_uses();
    let convex: Vec<Option<bool>> = (0..body.edges.len()).map(|e| edge_is_convex(body, &uses, e)).collect();
    let mut first: Vec<usize> = Vec::new();
    for v in 0..body.vertices.len() {
        let here: Vec<usize> = (0..body.edges.len()).filter(|&e| body.edges[e].v0 == v || body.edges[e].v1 == v).collect();
        let picked = |e: &&usize| selected.contains(*e);
        if here.len() == 3 && here.iter().filter(picked).count() == 2 && here.iter().filter(|&&e| convex[e] == Some(false)).count() == 2 {
            first.extend(here.iter().filter(picked).filter(|&&e| convex[e] == Some(true)));
        }
    }
    if first.is_empty() {
        return None;
    }
    let first: Vec<usize> = propagate_tangents(body, &first).ok()?.into_iter().filter(|e| selected.contains(e)).collect();
    let mut done = fillet_alone(body, &first, radius, BlendOptions { propagate: true }, Fit::Plain, feature).ok()?;
    // Then what goes in, and then the rest of what sticks out, round the ends of that in turn.
    for way in [false, true] {
        let next: Vec<usize> = selected.iter().copied().filter(|&e| !first.contains(&e) && convex[e] == Some(way)).collect();
        if !next.is_empty() {
            let made = fading_out(body, &done, &next, radius, Fit::Plain, feature);
            done = made.or_else(|why| if touches_twice(&why) { fading_out(body, &done, &next, radius, Fit::Twice, feature) } else { Err(why) }).ok()?;
        }
    }
    let along: Vec<(Vec3, bool, bool)> = selected.iter().filter_map(|&e| Some((body.edges[e].eval_mid(), convex[e]?, true))).collect();
    check_blend(body, &done, &along, "fillet").ok()?;
    Some(done)
}

/// Rounds edges that run smoothly round earlier rounds of a smaller radius, which a ball this size doesn't fit into. They're
/// taken off, and all of it is made again with each edge's own radius, as if picked together: the largest first, and then the
/// smaller ones up to it. Only where putting the smaller ones back alone gives the body as it is.
fn over_smaller_rounds(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Option<Body> {
    let chain = propagate_tangents(body, edges).ok()?;
    if !options.propagate && chain.len() > edges.len() {
        return None;
    }
    let uses = body.edge_uses();
    let size_of = |f: usize| {
        let face = &body.faces[f];
        crate::tweak::blend_radius(&face.surface).filter(|r| face.origin.between.len() >= 2 && *r < radius - 1e-9)
    };
    let mut rounds: Vec<usize> = chain.iter().flat_map(|&e| uses[e].iter().map(|u| u.0)).filter(|&f| size_of(f).is_some()).collect();
    if rounds.is_empty() {
        return None;
    }
    rounds.sort_unstable();
    rounds.dedup();
    // The edges asked for that aren't just the ends of those rounds.
    let own: Vec<usize> = chain.iter().copied().filter(|&e| !uses[e].iter().any(|u| rounds.contains(&u.0))).collect();
    // Going in or sticking out, all of it alike, so that it's known which side of the body the result has to be on.
    let convex = edge_is_convex(body, &uses, *own.first()?)?;
    if chain.iter().any(|&e| edge_is_convex(body, &uses, e) != Some(convex)) {
        return None;
    }
    // With what they join up with, as at the corners of a rim.
    let mut k = 0;
    while k < rounds.len() {
        for c in body.faces[rounds[k]].loops.iter().flatten() {
            for u in &uses[c.edge] {
                if !rounds.contains(&u.0) && (size_of(u.0).is_some() || body.faces[u.0].tag.feature == body.faces[rounds[k]].tag.feature) {
                    rounds.push(u.0);
                }
            }
        }
        k += 1;
    }
    let bare = crate::delete::delete_faces(body, &rounds).ok()?;
    let bare_uses = bare.edge_uses();
    rounds.retain(|&f| size_of(f).is_some());
    let mut sets: Vec<(Vec<usize>, crate::radii::Radius)> = Vec::new();
    let mut earlier: Vec<usize> = Vec::new();
    for (g, list) in bare_uses.iter().enumerate() {
        let between = sides(&bare, list);
        let Some(r) = rounds.iter().find(|&&f| in_order(body.faces[f].origin.between.clone()) == between).and_then(|&f| size_of(f)) else { continue };
        // Faces of one name can be in several places, as either side of a groove. An edge that's still there wasn't rounded.
        let mid = bare.edges[g].eval_mid();
        if body.edges.iter().any(|x| x.curve.could_be_within(mid, x.t0, x.t1, 1e-7) && x.curve.closest(mid, x.t0, x.t1).1 < 1e-7) {
            continue;
        }
        earlier.push(g);
        match sets.iter_mut().find(|s| matches!(s.1, crate::radii::Radius::Constant(x) if (x - r).abs() < 1e-9)) {
            Some(set) => set.0.push(g),
            None => sets.push((vec![g], crate::radii::Radius::Constant(r))),
        }
    }
    let mut picked = Vec::new();
    for &e in &own {
        let (old, between) = (&body.edges[e], sides(body, &uses[e]));
        let on = |a: &Edge, b: &Edge| b.curve.closest(a.eval_mid(), b.t0, b.t1).1 < 1e-7;
        let now: Vec<usize> = (0..bare.edges.len()).filter(|&g| sides(&bare, &bare_uses[g]) == between && (on(old, &bare.edges[g]) || on(&bare.edges[g], old))).collect();
        if now.is_empty() {
            return None;
        }
        picked.extend(now);
    }
    picked.sort_unstable();
    picked.dedup();
    if earlier.is_empty() || picked.iter().any(|g| earlier.contains(g)) {
        return None;
    }
    let again = crate::radii::fillet_radii(&bare, &sets, feature).ok()?;
    if again.faces.len() != body.faces.len() || !crate::mass::volumes_agree(&[&again], &[body], body) {
        return None;
    }
    sets.push((picked, crate::radii::Radius::Constant(radius)));
    let mut out = crate::radii::fillet_radii(&bare, &sets, feature).ok()?;
    if out.solid_count() != body.solid_count() {
        return None;
    }
    // Nothing of what came off with the smaller rounds may be left over.
    let index = Index::new(body);
    let wrong = if convex { BodyLoc::Outside } else { BodyLoc::Inside };
    for face in out.faces.iter().filter(|f| f.tag.feature == feature) {
        let inside = crate::boolean::trace::interior_points(&face.surface, &face.chart, &out.edges, &face.loops, 3, false);
        if inside.is_empty() || inside.iter().any(|q| index.locate_in_body(face.surface.from_chart(&face.chart, *q)) == wrong) {
            return None;
        }
    }
    keep_names(body, &rounds, &mut out, feature);
    // One that goes on over the crease between the wide ones can be fitted all along. It's still the same round where it lies
    // on what was there.
    let there = Index::new(&out);
    let mut same: Vec<(usize, usize)> = Vec::new();
    for g in (0..out.faces.len()).filter(|&g| out.faces[g].tag.feature == feature && matches!(out.faces[g].surface, Surface::Free { .. })) {
        let on_it = |f: &usize| {
            let face = &body.faces[*f];
            let inside = crate::boolean::trace::interior_points(&face.surface, &face.chart, &body.edges, &face.loops, 5, false);
            inside.iter().any(|q| there.locate_on_face(g, face.surface.from_chart(&face.chart, *q), 1e-5) == crate::boolean::classify::FaceLoc::Inside)
        };
        same.extend(rounds.iter().copied().find(on_it).map(|f| (g, f)));
    }
    drop(there);
    for (g, f) in same {
        out.faces[g].tag = body.faces[f].tag;
        out.faces[g].origin = body.faces[f].origin.clone();
    }
    let along: Vec<(Vec3, bool, bool)> = own.iter().map(|&e| (body.edges[e].eval_mid(), convex, true)).collect();
    check_blend(body, &out, &along, "fillet").ok()?;
    Some(out)
}

/// Gives rounds made again the names they had: what's on the same surface in the same place is the same round.
fn keep_names(body: &Body, rounds: &[usize], done: &mut Body, feature: u32) {
    let size = body.aabb().diagonal();
    let was: Vec<(usize, Aabb)> = rounds.iter().map(|&f| (f, body.face_aabb(f))).collect();
    for g in 0..done.faces.len() {
        if done.faces[g].tag.feature != feature {
            continue;
        }
        let here = done.face_aabb(g);
        let same = was.iter().find(|(f, there)| crate::boolean::ssi::coincident(&body.faces[*f].surface, &done.faces[g].surface, size).is_some() && here.overlaps(there));
        if let Some(&(f, _)) = same {
            done.faces[g].tag = body.faces[f].tag;
            done.faces[g].origin = body.faces[f].origin.clone();
        }
    }
}

/// Rounds edges of a face with a slight ridge across it, such as a chamfer's along a slanted rim: where its wall turns from flat
/// to round the chamfer bends all at once, by a tenth of a degree or so.
fn over_a_ridge(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Option<Body> {
    if !(radius.is_finite() && radius >= MIN_FEATURE) || edges.iter().any(|&e| e >= body.edges.len()) {
        return None;
    }
    // This route follows edges that carry on smoothly, picked or not.
    if !beside_free_form(body, edges) || !options.propagate && propagate_tangents(body, edges).ok()?.len() > edges.len() {
        return None;
    }
    crate::rolling::blend_over_ridges(body, edges, Kind::Fillet(radius), feature).ok()
}

/// The widest gap `over_a_narrow_gap` goes over, as the angle between the faces either side of it. A wider one is a place of
/// its own, and closing it off at the side isn't something to do unasked.
const NARROW_GAP: f64 = PI / 18.0;

/// The faces that start at an end of one of these edges that goes in, and lean back along one of the edge's own, all but
/// touching it: those `over_a_narrow_gap` is about.
fn leaning_back(body: &Body, selected: &[usize]) -> Vec<usize> {
    let uses = body.edge_uses();
    let walls: Vec<usize> = selected.iter().flat_map(|&e| uses[e].iter().map(|u| u.0)).collect();
    let mut across: Vec<usize> = Vec::new();
    for &e in selected {
        if edge_is_convex(body, &uses, e) != Some(false) {
            continue;
        }
        for v in [body.edges[e].v0, body.edges[e].v1] {
            let p = body.vertices[v];
            for f in (0..body.faces.len()).filter(|f| !walls.contains(f) && !across.contains(f)).collect::<Vec<_>>() {
                let leans_back = |c: &Coedge| {
                    let edge = &body.edges[c.edge];
                    (edge.v0 == v || edge.v1 == v)
                        && edge_is_convex(body, &uses, c.edge) == Some(false)
                        && uses[c.edge].iter().any(|u| uses[e].iter().any(|w| w.0 == u.0) && body.faces[f].outward_normal(p).dot(body.faces[u.0].outward_normal(p)) < -NARROW_GAP.cos())
                };
                if body.faces[f].loops.iter().flatten().any(leans_back) {
                    across.push(f);
                }
            }
        }
    }
    across
}

/// Rounds edges that end where a face starts that leans back along one of theirs, such as an ear's slanted underside against
/// the round part it's on. The gap between the two is so narrow there that the ball never gets into it: it touches the ear's
/// side further out than the gap reaches, and rolls on past it. So the gap is filled first, by taking that face off, and
/// opened again under the fillet once that's made. What closes the gap at the side then is the fillet's own back.
fn over_a_narrow_gap(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Option<Body> {
    let selected = if options.propagate { propagate_tangents(body, edges).ok()? } else { edges.to_vec() };
    let uses = body.edge_uses();
    let walls: Vec<usize> = selected.iter().flat_map(|&e| uses[e].iter().map(|u| u.0)).collect();
    let across = leaning_back(body, &selected);
    if across.is_empty() {
        return None;
    }
    // Where the ear's rim was rounded first, the gap is among faces that meet smoothly, which takes more to close.
    let (filled, among_rounds) = match crate::delete::delete_faces(body, &across) {
        Ok(filled) => (filled, false),
        Err(_) => (crate::delete::delete_among_rounds(body, &across).ok()?, true),
    };
    // Taking the faces off may only have added something, or opening the gap again wouldn't give back what was there.
    let adds_up = |gap: &Body| crate::mass::volumes_agree(&[&filled], &[body, gap], body);
    let gap = match crate::boolean::subtract_alike(&filled, body) {
        Ok(gap) if adds_up(&gap) => gap,
        _ => crate::boolean::subtract(&filled, body).ok().filter(|gap| adds_up(gap))?,
    };
    let filled_uses = filled.edge_uses();
    let mut picked = Vec::new();
    for &e in &selected {
        let (old, own) = (&body.edges[e], sides(body, &uses[e]));
        let on = |a: &Edge, b: &Edge| b.curve.closest(a.eval_mid(), b.t0, b.t1).1 < 1e-7;
        let now: Vec<usize> = (0..filled.edges.len()).filter(|&g| sides(&filled, &filled_uses[g]) == own && (on(old, &filled.edges[g]) || on(&filled.edges[g], old))).collect();
        if now.is_empty() {
            return None;
        }
        picked.extend(now);
    }
    picked.sort_unstable();
    picked.dedup();
    // Without the gap in its way, the edge can go on smoothly round a rounded rim, and all the way round the ear.
    if among_rounds && options.propagate {
        picked = propagate_tangents(&filled, &picked).ok()?;
    }
    let rounded = match fillet_alone(&filled, &picked, radius, options, Fit::Plain, feature) {
        Ok(rounded) => rounded,
        Err(_) if among_rounds => crate::rolling::blend_touching_twice(&filled, &picked, Kind::Fillet(radius), &Firsts::default(), feature).ok()?,
        Err(_) => return None,
    };
    let index = Index::new(body);
    // The ball has to touch the part itself all the way, and not what the gap was filled with.
    let mut own: Vec<FaceTag> = walls.iter().map(|&f| body.faces[f].tag).collect();
    if among_rounds {
        own.extend(picked.iter().flat_map(|&e| filled_uses[e].iter().map(|u| filled.faces[u.0].tag)));
    }
    for (g, list) in rounded.edge_uses().iter().enumerate() {
        let is_new = |f: usize| rounded.faces[f].tag.feature == feature;
        if !(list.iter().any(|u| is_new(u.0)) && list.iter().any(|u| !is_new(u.0) && own.contains(&rounded.faces[u.0].tag))) {
            continue;
        }
        let edge = &rounded.edges[g];
        if (0..=16).any(|k| index.locate_in_body(edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 16.0)) == BodyLoc::Outside) {
            return None;
        }
    }
    let mut out = crate::boolean::subtract(&rounded, &gap).ok()?;
    if out.solid_count() != body.solid_count() || !crate::mass::volumes_agree(&[&out, &filled], &[body, &rounded], body) {
        return None;
    }
    // A fillet that goes all the way round the gap shuts it in. The ball can't get in there from any side, so it's filled, like
    // everything else the ball can't get to, and not left as a hollow that nothing leads to.
    let shells = |b: &Body| {
        let mut b = b.clone();
        b.compute_shells();
        b.shells.len()
    };
    if among_rounds && shells(&out) > shells(body) {
        if shells(&out) != shells(&rounded) + shells(&gap) {
            return None;
        }
        out = rounded;
    }
    // Where the fillet covers the gap its back is in line with the wall it touches, and has that wall's name from the filling.
    // It isn't part of the wall, so it's named as the fillet's.
    let rounds: Vec<FaceOrigin> = out.faces.iter().filter(|f| f.tag.feature == feature).map(|f| f.origin.clone()).collect();
    for f in 0..out.faces.len() {
        let face = &out.faces[f];
        if face.tag.feature == feature {
            continue;
        }
        let inside = crate::boolean::trace::interior_points(&face.surface, &face.chart, &out.edges, &face.loops, 1, false);
        if index.locate_in_body(face.surface.from_chart(&face.chart, *inside.first()?)) == BodyLoc::Outside {
            let round = rounds.iter().find(|r| r.between.contains(&face.tag))?.clone();
            out.faces[f].tag = FaceTag { feature, slot: crate::build::SLOT_START_CAP };
            out.faces[f].origin = round;
        }
    }
    let along: Vec<(Vec3, bool, bool)> = selected.iter().map(|&e| (body.edges[e].eval_mid(), edge_is_convex(body, &uses, e) == Some(true), true)).collect();
    check_blend(body, &out, &along, "fillet").ok()?;
    Some(out)
}

/// Rounds the edges that go in before the ones that stick out, as one would do a pocket by hand: its floor and uprights, and
/// then its mouth, which runs smoothly round what's there by then. `odd_ones_at_corners` does only the uprights first, and where
/// the walls lean, the floor's round can't get from a wall on to an upright's: they cross at a slant, and it takes a ball in
/// the corner, which they get when they're made together.
fn inside_first(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Option<Body> {
    let selected = propagate_tangents(body, edges).ok()?;
    // What's done second follows on smoothly round what's done first, so only where it was to follow on at all.
    if !options.propagate && selected.iter().any(|e| !edges.contains(e)) {
        return None;
    }
    let uses = body.edge_uses();
    let (inside, rest): (Vec<usize>, Vec<usize>) = selected.iter().partition(|&&e| edge_is_convex(body, &uses, e) == Some(false));
    if inside.is_empty() || rest.is_empty() {
        return None;
    }
    let follow_on = BlendOptions { propagate: true };
    let done = fillet_alone(body, &inside, radius, follow_on, Fit::Plain, feature).ok()?;
    let left = edges_left_in(body, &rest, &done, radius).ok()?;
    // Round the end of a first one it can come to an edge that's to stay sharp, which isn't for it to go on along.
    let sharp: Vec<usize> = (0..body.edges.len()).filter(|e| !selected.contains(e)).collect();
    let chain = propagate_tangents(&done, &left).ok()?;
    if same_edges_in(body, &sharp, &done).iter().any(|e| chain.contains(e)) {
        return None;
    }
    let out = fillet_alone(&done, &left, radius, follow_on, Fit::Plain, feature).ok()?;
    // Each step was checked against what it started from. All of it against the part itself, too, as if done at once.
    let along: Vec<(Vec3, bool, bool)> = selected.iter().map(|&e| (body.edges[e].eval_mid(), !inside.contains(&e), true)).collect();
    check_blend(body, &out, &along, "fillet").ok()?;
    Some(out)
}

/// Rounds an ear's rim and then its foot, where the foot ends at a gap that `over_a_narrow_gap` goes over. With the gap closed
/// the foot goes on round the ear, and it can only do that smoothly once the rim is round.
fn outside_first(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Option<Body> {
    let selected = propagate_tangents(body, edges).ok()?;
    if !options.propagate || leaning_back(body, &selected).is_empty() {
        return None;
    }
    let uses = body.edge_uses();
    let (inside, rest): (Vec<usize>, Vec<usize>) = selected.iter().partition(|&&e| edge_is_convex(body, &uses, e) == Some(false));
    if inside.is_empty() || rest.is_empty() {
        return None;
    }
    let done = fillet_alone(body, &rest, radius, options, Fit::Plain, feature).ok()?;
    let left = edges_left_in(body, &inside, &done, radius).ok()?;
    let out = over_a_narrow_gap(&done, &left, radius, options, feature)?;
    let along: Vec<(Vec3, bool, bool)> = selected.iter().map(|&e| (body.edges[e].eval_mid(), !inside.contains(&e), true)).collect();
    check_blend(body, &out, &along, "fillet").ok()?;
    Some(out)
}

/// Whether one of these edges, or one carrying on from them, is on a face whose surface has edges or knot lines, which are
/// all that a fit can start afresh at.
fn beside_free_form(body: &Body, edges: &[usize]) -> bool {
    let Ok(all) = propagate_tangents(body, edges) else {
        return false;
    };
    let uses = body.edge_uses();
    let exact = |s: &Surface| matches!(s, Surface::Plane(_) | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. });
    all.iter().flat_map(|&e| &uses[e]).any(|u| !exact(&body.faces[u.0].surface))
}

/// A fillet without the second tries `fillet_with` has once this is refused. It's for what goes on to something else after a
/// refusal, which would otherwise come out another way than it did.
pub(crate) fn fillet_once(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, feature: u32) -> Result<Body> {
    let earlier = Earlier::at(body, edges, radius);
    let joined = || earlier.as_ref().and_then(|e| e.joined(body, radius, options, feature));
    if earlier.as_ref().is_some_and(Earlier::meets_squarely) {
        if let Some(done) = joined() {
            return Ok(done);
        }
    }
    fillet_alone(body, edges, radius, options, Fit::Plain, feature).or_else(|why| joined().ok_or(why))
}

/// Rounds of one radius that picked edges end at, taken off again.
struct Earlier {
    /// The body without them.
    bare: Body,
    /// The edges they were on, there.
    edges: Vec<usize>,
    /// The picked edges, which are longer without the rounds they ended at.
    picked: Vec<usize>,
    /// The round faces themselves, as they were.
    rounds: Vec<usize>,
}

impl Earlier {
    /// `None` where the picked edges end at no such rounds, or it can't be told what they'd be without them.
    fn at(body: &Body, edges: &[usize], radius: f64) -> Option<Earlier> {
        if edges.iter().any(|&e| e >= body.edges.len()) {
            return None;
        }
        let is_round = |f: usize| {
            let face = &body.faces[f];
            // A fitted one, as over a slight kink, doesn't say what its radius is: putting it back tells.
            face.origin.between.len() >= 2 && (matches!(face.surface, Surface::Free { .. }) || crate::tweak::blend_radius(&face.surface).is_some_and(|r| (r - radius).abs() < 1e-9))
        };
        let ends: Vec<usize> = edges.iter().flat_map(|&e| [body.edges[e].v0, body.edges[e].v1]).collect();
        let at_an_end = |f: usize| body.faces[f].loops.iter().flatten().any(|c| ends.contains(&body.start_vertex(*c)));
        let mut rounds: Vec<usize> = (0..body.faces.len()).filter(|&f| is_round(f) && at_an_end(f)).collect();
        if rounds.is_empty() {
            return None;
        }
        // And those they join up with, as at the corners of a rim, and what else the same fillet made there, such as the step
        // where one stops part of the way along a smooth outline.
        let uses = body.edge_uses();
        let mut k = 0;
        while k < rounds.len() {
            for c in body.faces[rounds[k]].loops.iter().flatten() {
                for u in &uses[c.edge] {
                    if !rounds.contains(&u.0) && (is_round(u.0) || body.faces[u.0].tag.feature == body.faces[rounds[k]].tag.feature) {
                        rounds.push(u.0);
                    }
                }
            }
            k += 1;
        }
        let bare = crate::delete::delete_faces(body, &rounds).ok()?;
        let bare_uses = bare.edge_uses();
        rounds.retain(|&f| is_round(f));
        let lay_between: Vec<Vec<FaceTag>> = rounds.iter().map(|&f| in_order(body.faces[f].origin.between.clone())).collect();
        let earlier: Vec<usize> = (0..bare.edges.len())
            .filter(|&g| {
                let own = sides(&bare, &bare_uses[g]);
                lay_between.contains(&own)
            })
            .collect();
        let mut picked = Vec::new();
        for &e in edges {
            let (old, own) = (&body.edges[e], sides(body, &uses[e]));
            let on = |a: &Edge, b: &Edge| b.curve.closest(a.eval_mid(), b.t0, b.t1).1 < 1e-7;
            let now: Vec<usize> = (0..bare.edges.len()).filter(|&g| sides(&bare, &bare_uses[g]) == own && (on(old, &bare.edges[g]) || on(&bare.edges[g], old))).collect();
            if now.is_empty() {
                return None;
            }
            picked.extend(now.into_iter().filter(|g| !earlier.contains(g)));
        }
        picked.sort_unstable();
        picked.dedup();
        (!earlier.is_empty() && !picked.is_empty()).then_some(Earlier { bare, edges: earlier, picked, rounds })
    }

    /// Whether a picked edge meets an earlier one at a corner of three edges, each square to the others.
    fn meets_squarely(&self) -> bool {
        let body = &self.bare;
        let leaving = |e: usize, v: usize| -> Vec3 {
            let edge = &body.edges[e];
            edge.curve.derivative(if edge.v0 == v { edge.t0 } else { edge.t1 }).normalized()
        };
        (0..body.vertices.len()).any(|v| {
            let here: Vec<usize> = (0..body.edges.len()).filter(|&e| body.edges[e].v0 == v || body.edges[e].v1 == v).collect();
            let [a, b, c] = here[..] else { return false };
            here.iter().any(|e| self.edges.contains(e))
                && here.iter().any(|e| self.picked.contains(e))
                && [(a, b), (b, c), (c, a)].iter().all(|&(x, y)| leaving(x, v).dot(leaving(y, v)).abs() < 1e-6)
        })
    }

    /// All of them rounded together. `None` where that doesn't work, or where putting the earlier ones back alone doesn't give
    /// the body as it is, so that it isn't known what they were.
    fn joined(&self, body: &Body, radius: f64, options: BlendOptions, feature: u32) -> Option<Body> {
        let bare = &self.bare;
        let as_it_is = |again: &Body| again.faces.len() == body.faces.len() && crate::mass::volumes_agree(&[again], &[body], body);
        if ![false, true].iter().any(|&propagate| fillet_alone(bare, &self.edges, radius, BlendOptions { propagate }, Fit::Plain, feature).is_ok_and(|again| as_it_is(&again))) {
            return None;
        }
        // As far as a blend that follows on goes from these edges.
        let reach = |edges: &[usize]| over_slight_kinks(bare, edges, BlendOptions { propagate: true }).or_else(|| propagate_tangents(bare, edges).ok());
        let both = |picked: Vec<usize>| {
            let mut all = [self.edges.clone(), picked].concat();
            all.sort_unstable();
            all.dedup();
            all
        };
        let mut done = if options.propagate && reach(&self.edges)?.len() > self.edges.len() {
            // Earlier ones that stopped where they could have followed on still do.
            let stop = |all: Vec<usize>| fillet_alone(bare, &all, radius, BlendOptions { propagate: false }, Fit::Plain, feature).ok();
            stop(both(reach(&self.picked)?)).or_else(|| stop(both(propagate_tangents(bare, &self.picked).ok()?)))?
        } else {
            fillet_alone(bare, &both(self.picked.clone()), radius, options, Fit::Plain, feature).ok()?
        };
        keep_names(body, &self.rounds, &mut done, feature);
        Some(done)
    }
}

fn in_order(mut tags: Vec<FaceTag>) -> Vec<FaceTag> {
    tags.sort_unstable();
    tags
}

/// The names of the faces an edge is between.
fn sides(body: &Body, uses: &[(usize, usize, usize, bool)]) -> Vec<FaceTag> {
    in_order(uses.iter().map(|u| body.faces[u.0].tag).collect())
}

/// Which part of each smooth chain of edges a blend is on, between two places along it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Part {
    pub from: Place,
    pub to: Place,
    /// The chain's end nearest this is the one it's measured from. Without one that's the end with the lowest x, then y, then
    /// z. Round a closed chain it's from the point nearest this, or the lowest, the way the chain runs.
    pub start: Option<Vec3>,
}

/// A place along a chain of edges.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Place {
    /// As a share of its length, from 0 at the end it's measured from to 1 at the other.
    Share(f64),
    /// This far from the end it's measured from.
    FromStart(f64),
    /// This far back from the other end.
    FromEnd(f64),
}

impl Part {
    fn between(&self, total: f64) -> Result<(f64, f64)> {
        let at = |p: Place| match p {
            Place::Share(s) => s * total,
            Place::FromStart(d) => d,
            Place::FromEnd(d) => total - d,
        };
        let (a, b) = (at(self.from), at(self.to));
        if !(a.is_finite() && b.is_finite() && a >= -TOL && b <= total + TOL) {
            return Err(Error::InvalidInput(format!("part of an edge from {a:.4} to {b:.4} along it, which goes past its ends: it's {total:.4} long")));
        }
        if b - a < MIN_FEATURE {
            return Err(Error::InvalidInput(format!("part of an edge from {a:.4} to {b:.4} along it, where there's nothing between the two")));
        }
        Ok((a.max(0.0), b.min(total)))
    }
}

/// Rounds part of each smooth chain these edges are in. It stops square where the part ends, and at an end of the chain as a
/// fillet of all of it does.
pub fn fillet_part(body: &Body, edges: &[usize], radius: f64, part: &Part, feature: u32) -> Result<Body> {
    body.needs_solid("a fillet")?;
    if !(radius.is_finite() && radius >= MIN_FEATURE) {
        return Err(Error::InvalidInput(format!("fillet radius {radius} is too small")));
    }
    let stretches = crate::rolling::stretches(body, edges, part.start, &|total| part.between(total))?;
    let all = propagate_tangents(body, edges)?;
    if all.iter().all(|e| stretches.iter().any(|s| s.0 == *e && s.1 == 0.0 && s.2 == 1.0)) {
        return fillet(body, edges, radius, feature);
    }
    let uses = body.edge_uses();
    let mut runs = Vec::with_capacity(stretches.len());
    for (e, from, to) in stretches {
        let edge = &body.edges[e];
        if !matches!(edge.curve, Curve::Line { .. } | Curve::Circle { .. }) {
            return Err(Error::Unsupported("a fillet on part of an edge that's neither straight nor round isn't available yet".into()).at(edge.eval_mid()));
        }
        let at = |s: f64| edge.t0 + (edge.t1 - edge.t0) * s;
        let faces = [uses[e][0].0, uses[e][1].0];
        let (v0, v1) = (if from == 0.0 { edge.v0 } else { NO_VERTEX }, if to == 1.0 { edge.v1 } else { NO_VERTEX });
        runs.push(Run { curve: edge.curve.clone(), t0: at(from), t1: at(to), v0, v1, closed: false, faces, members: vec![e], caps: [None; 2] });
    }
    blend_along(body, runs, Kind::Fillet(radius), &Firsts::default(), feature, false).map_err(|why| match why {
        Error::Unsupported(s) => Error::Unsupported(format!("a fillet on part of an edge needs an exact surface there: {s}")),
        other => other,
    })
}

/// Rounds edges on their own, whatever rounds they end at.
fn fillet_alone(body: &Body, edges: &[usize], radius: f64, options: BlendOptions, fit: Fit, feature: u32) -> Result<Body> {
    body.needs_solid("a fillet")?;
    if !(radius.is_finite() && radius >= MIN_FEATURE) {
        return Err(Error::InvalidInput(format!("fillet radius {radius} is too small")));
    }
    // Over a slight kink whichever side of it was picked. Where that can't be, it goes as far as it's smooth.
    if let Some(all) = over_slight_kinks(body, edges, options) {
        if let Ok(done) = fillet_alone(body, &all, radius, options, fit, feature) {
            return Ok(done);
        }
    }
    let selected = if options.propagate { propagate_tangents(body, edges)? } else { edges.to_vec() };
    if let Some(done) = opposite_corners(body, &selected, Kind::Fillet(radius), feature) {
        return done;
    }
    if let Some(done) = mixed_corners(body, &selected, radius, fit, feature)? {
        return Ok(done);
    }
    // A corner where convex edges and concave ones meet has no ball that touches them all. It does once the odd one out
    // is done first, as the others then run smoothly around it.
    let first = odd_ones_at_corners(body, &selected, radius);
    if !first.is_empty() && first.len() < selected.len() {
        let rest: Vec<usize> = selected.iter().copied().filter(|e| !first.contains(e)).collect();
        let done = route(body, &first, &first, radius, fit, feature)?;
        let left = edges_left_in(body, &rest, &done, radius)?;
        // They now run around what was just done, whether or not this was asked to follow tangents.
        let chain = propagate_tangents(&done, &left)?;
        return route(&done, &chain, &left, radius, fit, feature);
    }
    if let Some(done) = stopping_there(body, &selected, Kind::Fillet(radius), &Firsts::default(), options, feature) {
        return Ok(done);
    }
    route(body, &selected, edges, radius, fit, feature)
}

/// What a fillet does where it runs into an edge of a face beside the one it's on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Overflow {
    /// Those edges stay where they are, and the ball rolls along them where it would run past.
    Keep,
    /// The fillet keeps its round section, and those edges give way: cut into, or moved to where the next face meets it.
    Move,
}

/// Rounds edges to one radius, with neighbouring edges kept or giving way all over. A plain fillet does whichever comes with
/// the way it's made: it keeps the far edge of a wall too short for it, and cuts into a hole. Where what's asked can't be
/// done, it's refused.
pub fn fillet_overflow(body: &Body, edges: &[usize], radius: f64, overflow: Overflow, options: BlendOptions, feature: u32) -> Result<Body> {
    let _noting = (overflow == Overflow::Move).then(|| tried::Noting::start(body));
    let plain = fillet_once(body, edges, radius, options, feature);
    overflowing(body, edges, Kind::Fillet(radius), &Firsts::default(), plain, overflow, options, feature).or_else(|why| {
        let as_asked = |out: &Body| -> Result<bool> {
            let selected = if options.propagate { propagate_tangents(body, edges)? } else { edges.to_vec() };
            Ok(edges_beside(body, &selected).into_iter().all(|e| match overflow {
                Overflow::Keep => is_still_there(body, e, out, None),
                Overflow::Move => !is_still_there(body, e, out, Some(feature)),
            }))
        };
        over_a_ridge(body, edges, radius, options, feature).filter(|out| as_asked(out).unwrap_or(false)).ok_or(why)
    })
}

/// Bevels edges with one distance, with neighbouring edges kept or giving way all over, as [`fillet_overflow`] rounds them.
/// Kept, a wall lower than the distance leaves a flatter or steeper bevel that ends on its far edge; giving way, the bevel
/// keeps its angle, and the face past that edge is carried on to meet it, as with a plain chamfer.
pub fn chamfer_overflow(body: &Body, edges: &[usize], distance: f64, overflow: Overflow, options: BlendOptions, feature: u32) -> Result<Body> {
    let kind = match overflow {
        Overflow::Keep => Kind::Ramp(distance),
        Overflow::Move => Kind::Chamfer(distance),
    };
    let _noting = (overflow == Overflow::Move).then(|| tried::Noting::start(body));
    overflowing(body, edges, kind, &Firsts::default(), chamfer_as(body, edges, kind, options, Fit::Plain, feature), overflow, options, feature)
}

/// Bevels edges with a distance along the face on either side, as [`chamfer_two`] does, with neighbouring edges giving way. Where
/// a wall is lower than its distance, the two distances still say how the bevel leans, and the face past the wall is carried on to
/// meet it.
pub fn chamfer_two_moving(body: &Body, edges: &[usize], by: &TwoDistances, options: BlendOptions, feature: u32) -> Result<Body> {
    if by.first == by.second {
        first_faces(body, edges, &by.turned)?;
        return chamfer_overflow(body, edges, by.first, Overflow::Move, options, feature);
    }
    let _noting = tried::Noting::start(body);
    let plain = chamfer_two(body, edges, by, options, feature);
    for d in [by.first, by.second] {
        if !(d.is_finite() && d >= MIN_FEATURE) {
            return plain;
        }
    }
    let firsts: Firsts = first_faces(body, edges, &by.turned)?.into_iter().collect();
    overflowing(body, edges, Kind::Bevel(by.first, by.second), &firsts, plain, Overflow::Move, options, feature)
}

#[allow(clippy::too_many_arguments)]
fn overflowing(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, plain: Result<Body>, overflow: Overflow, options: BlendOptions, feature: u32) -> Result<Body> {
    let (what, size) = match kind {
        Kind::Fillet(r) => (format!("a fillet of radius {r}"), r),
        Kind::Chamfer(d) | Kind::Ramp(d) => (format!("a chamfer of {d}"), d),
        Kind::Bevel(a, b) if overflow == Overflow::Move => (format!("a chamfer of {a} by {b}"), a.max(b)),
        _ => return Err(Error::Internal("only a fillet or a chamfer of one size can be told what to do with edges in its way".into())),
    };
    let selected = if options.propagate { propagate_tangents(body, edges)? } else { edges.to_vec() };
    let beside = edges_beside(body, &selected);
    let place = |why: Error, e: usize| Error::InvalidInput(format!("{what} runs into an edge that's to stay as it is, and can't be made to run along it: {why}")).at(body.edges[e].eval_mid());
    match overflow {
        Overflow::Keep => {
            let changed = |out: &Body| beside.iter().copied().find(|&e| !is_still_there(body, e, out, None));
            match &plain {
                Ok(out) if changed(out).is_none() => return plain,
                _ => {}
            }
            match crate::rolling::blend(body, &selected, kind, &Firsts::default(), feature) {
                Ok(out) => match changed(&out) {
                    None => Ok(out),
                    Some(e) => Err(Error::InvalidInput(format!("{what} can't keep an edge beside it that's to stay as it is")).at(body.edges[e].eval_mid())),
                },
                // One that can't be made at all says why itself.
                Err(why) => match plain.as_ref().map(changed) {
                    Ok(Some(e)) => Err(place(why, e)),
                    _ => plain,
                },
            }
        }
        Overflow::Move => {
            let held = |out: &Body| beside.iter().copied().find(|&e| is_still_there(body, e, out, Some(feature)));
            match &plain {
                Ok(out) if held(out).is_none() => return plain,
                _ => {}
            }
            let refused = |why: String| {
                let at = plain.as_ref().ok().and_then(held).map(|e| body.edges[e].eval_mid());
                let e = Error::InvalidInput(format!("{what} runs into an edge that's to give way, and that can't be done here: {why}"));
                at.map_or(e.clone(), |p| e.at(p))
            };
            if !odd_ones_at_corners(body, &selected, size).is_empty() {
                return Err(refused("convex and concave edges meet at a corner".into()));
            }
            if matches!(kind, Kind::Bevel(..)) && !going_in_at_opposites(body, &selected).is_empty() {
                return Err(if plain.is_err() { Error::Unsupported("a chamfer with two distances can't have edges give way where one that goes in meets one that sticks out. Do them one after the other".into()) } else { refused("convex and concave edges meet at a corner".into()) });
            }
            let with = |runs: Vec<Run>, capped: bool| tried::known(body, &selected, kind, firsts, feature, capped).unwrap_or_else(|| blend_told(body, runs, kind, firsts, feature, false, true, None, &Cell::new(false)));
            let runs = build_runs(body, &selected)?;
            // Where a line ends a hair off square to its arc, as in `exact_then_fitted`.
            let capped = ending_on_arcs(&runs);
            with(runs, false).or_else(|why| capped.and_then(|runs| with(runs, true).ok()).ok_or(why)).map_err(|why| if plain.is_err() { why } else { refused(why.to_string()) })
        }
    }
}

/// The edges of the faces beside these, but for those that end at them, which a blend always shortens.
fn edges_beside(body: &Body, selected: &[usize]) -> Vec<usize> {
    let ends: Vec<usize> = selected.iter().flat_map(|&e| [body.edges[e].v0, body.edges[e].v1]).collect();
    let mut out: Vec<usize> = body
        .faces
        .iter()
        .filter(|f| f.loops.iter().flatten().any(|c| selected.contains(&c.edge)))
        .flat_map(|f| f.loops.iter().flatten().map(|c| c.edge))
        .filter(|e| !selected.contains(e) && !ends.contains(&body.edges[*e].v0) && !ends.contains(&body.edges[*e].v1))
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// Whether all of an edge is still an edge of `out`. With a feature, whether a stretch of it is an edge of one of that
/// feature's faces there, as one is that a fillet was kept to.
fn is_still_there(body: &Body, e: usize, out: &Body, feature: Option<u32>) -> bool {
    const LOOKS: usize = 32;
    let edge = &body.edges[e];
    let near = 10.0 * TOL.max(body.tolerance).max(out.tolerance);
    let mut wanted = vec![feature.is_none(); out.edges.len()];
    if let Some(feature) = feature {
        for c in out.faces.iter().filter(|f| f.tag.feature == feature).flat_map(|f| f.loops.iter().flatten()) {
            wanted[c.edge] = true;
        }
    }
    let there = |k: usize| {
        let p = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * (k as f64 + 0.5) / LOOKS as f64);
        out.edges.iter().zip(&wanted).any(|(x, w)| *w && x.curve.could_be_within(p, x.t0, x.t1, near) && x.curve.closest(p, x.t0, x.t1).1 <= near)
    };
    match feature {
        None => (0..LOOKS).all(there),
        Some(_) => (1..LOOKS).any(|k| there(k - 1) && there(k)),
    }
}

/// A blend that isn't to follow on, where the fitted route would go round a slight kink at its end: it stops square there.
fn stopping_there(body: &Body, selected: &[usize], kind: Kind, firsts: &Firsts, options: BlendOptions, feature: u32) -> Option<Body> {
    if options.propagate {
        return None;
    }
    match blend(body, selected, kind, firsts, feature, false) {
        Err(why) if ends_in_line(&why) => blend(body, selected, kind, firsts, feature, true).ok(),
        _ => None,
    }
}

/// A convex blend and a concave one meeting at a corner with the third edge there left sharp, as an L's inside corner and
/// the edge of its end along the floor. The two never meet: one is above the face they share and the other below it, so
/// there's no mitre, and each as if alone leaves the concave one overhanging the other's groove. So the concave ones go
/// first; then each convex chain runs on round the end of the concave blend, along the arc where that meets the face
/// across, which carries on smoothly into the edge left sharp. Along that arc its radius goes smoothly to nothing, so it
/// ends at the point where the arc meets that edge, and the edge stays sharp.
fn mixed_corners(body: &Body, selected: &[usize], radius: f64, fit: Fit, feature: u32) -> Result<Option<Body>> {
    let uses = body.edge_uses();
    let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for (i, e) in body.edges.iter().enumerate() {
        at_vertex[e.v0].push(i);
        at_vertex[e.v1].push(i);
    }
    let mut concave: Vec<usize> = Vec::new();
    for list in &at_vertex {
        if list.len() != 3 {
            continue;
        }
        let picked: Vec<usize> = list.iter().copied().filter(|e| selected.contains(e)).collect();
        let [x, y] = picked.as_slice() else {
            continue;
        };
        let (Some(cx), Some(cy)) = (edge_is_convex(body, &uses, *x), edge_is_convex(body, &uses, *y)) else {
            continue;
        };
        if cx == cy {
            continue;
        }
        let c = if cx { *y } else { *x };
        if !concave.contains(&c) {
            concave.push(c);
        }
    }
    if concave.is_empty() {
        return Ok(None);
    }
    let chain = propagate_tangents(body, &concave)?;
    let first: Vec<usize> = chain.iter().copied().filter(|e| selected.contains(e)).collect();
    let done = route(body, &chain, &first, radius, fit, feature)?;
    let others: Vec<usize> = selected.iter().copied().filter(|e| !first.contains(e)).collect();
    if others.is_empty() {
        return Ok(Some(done));
    }
    fading_out(body, &done, &others, radius, fit, feature).map(Some)
}

/// Rounds `others`, edges of `body`, in what it became when the edges they meet were rounded. Where that takes them on along
/// arcs at those rounds' ends, their radius goes to nothing there: see `mixed_corners`.
fn fading_out(body: &Body, done: &Body, others: &[usize], radius: f64, fit: Fit, feature: u32) -> Result<Body> {
    let rest = edges_left_in(body, others, done, radius)?;
    // The arcs at the concave blends' ends that the rest runs on into: edges of a face that blend made, smooth with them.
    let reach = propagate_tangents(done, &rest)?;
    let new_uses = done.edge_uses();
    let made = |e: usize| new_uses[e].iter().any(|u| done.faces[u.0].tag.feature == feature && !body.faces.iter().any(|f| f.tag == done.faces[u.0].tag));
    let arcs: Vec<usize> = reach.iter().copied().filter(|e| !rest.contains(e) && made(*e)).collect();
    if arcs.is_empty() {
        let chain = propagate_tangents(done, &rest)?;
        return route(done, &chain, &rest, radius, fit, feature);
    }
    // The rest at the radius; each arc from the radius where it meets them to nothing at its other end, smoothly.
    let mut spans: Vec<(usize, Vec<(f64, f64)>)> = rest.iter().map(|e| (*e, vec![(0.0, radius), (1.0, radius)])).collect();
    let ends_of = |e: usize| [done.edges[e].v0, done.edges[e].v1];
    for &a in &arcs {
        let [v0, v1] = ends_of(a);
        let touches = |v: usize| rest.iter().chain(arcs.iter().filter(|x| **x != a)).any(|e| ends_of(*e).contains(&v));
        let from_start = match (touches(v0), touches(v1)) {
            (true, false) => true,
            (false, true) => false,
            // At the far end of an edge that stays sharp.
            (false, false) => continue,
            _ => return Err(Error::Unsupported("a convex blend running on round the end of a concave one meets it in a way this can't follow".into()).at(done.edges[a].eval_mid())),
        };
        spans.push((a, if from_start { vec![(0.0, radius), (1.0, 0.0)] } else { vec![(0.0, 0.0), (1.0, radius)] }));
    }
    let picked: Vec<usize> = spans.iter().map(|x| x.0).collect();
    let varying = if fit == Fit::Twice { crate::rolling::blend_varying_touching_twice } else { crate::rolling::blend_varying };
    varying(done, &picked, &crate::rolling::Varying::Spans(spans), feature)
}

/// An exact surface where there is one. Where there isn't, a fitted one, held to a stated tolerance.
/// The exact route's Booleans can also fail on a tangency between their tools, which the fitted route never meets, so a
/// failure like that gets the fitted route's try too, keeping the exact route's reason if that fails as well.
pub(crate) fn fillet_route(body: &Body, selected: &[usize], asked: &[usize], radius: f64, feature: u32) -> Result<Body> {
    route(body, selected, asked, radius, Fit::Plain, feature)
}

fn route(body: &Body, selected: &[usize], asked: &[usize], radius: f64, fit: Fit, feature: u32) -> Result<Body> {
    exact_then_fitted(body, selected, asked, Kind::Fillet(radius), &Firsts::default(), fit, feature)
}

/// A round that stops square at an edge's end leaves a flat ledge there, where the wall it comes to leans away, as at the corner
/// of a bolt's head whose top is turned off. A ball rolled on over that wall leaves none. Only where there is such a ledge, and
/// only if the ball takes more than what's there now, and leaves no ledge itself.
fn without_ledges(body: &Body, selected: &[usize], kind: Kind, feature: u32, done: Body) -> Body {
    let Kind::Fillet(radius) = kind else { return done };
    let uses = body.edge_uses();
    if !selected.iter().all(|&e| edge_is_convex(body, &uses, e) == Some(true)) {
        return done;
    }
    // Where each edge ends, and which way it goes there.
    let ends: Vec<(Vec3, Vec3)> = selected
        .iter()
        .flat_map(|&e| {
            let x = &body.edges[e];
            [(x.v0, x.t0), (x.v1, x.t1)].map(|(v, t)| (body.vertices[v], x.curve.derivative(t).normalized()))
        })
        .collect();
    let ledge = |b: &Body| {
        b.faces.iter().any(|f| match &f.surface {
            Surface::Plane(at) if f.tag.feature == feature && !body.faces.iter().any(|g| g.tag == f.tag) => ends.iter().any(|(p, way)| at.z.cross(*way).norm() < 1e-9 && at.z.dot(*p - at.origin).abs() < TOL),
            _ => false,
        })
    };
    if !ledge(&done) {
        return done;
    }
    let volume = |b: &Body| crate::mass::mass_properties(b).volume;
    match by_rolling(body, selected, radius, BlendOptions { propagate: true }, feature) {
        Some(rolled) if !ledge(&rolled) && volume(&rolled) < volume(&done) => rolled,
        _ => done,
    }
}

/// The exact route, and the fitted one where that can't. An end on a curved wall goes to the fitted route, which cuts the
/// blend by the wall; where that can't either, the exact tools run on past the wall, and where that's no wall something
/// stands on, the exact route stops square there, as it always did.
fn exact_then_fitted(body: &Body, selected: &[usize], asked: &[usize], kind: Kind, firsts: &Firsts, fit: Fit, feature: u32) -> Result<Body> {
    let fitted = match fit {
        Fit::Plain => crate::rolling::blend,
        Fit::Afresh => crate::rolling::blend_afresh,
        Fit::Twice => crate::rolling::blend_touching_twice,
    };
    let mut in_line = false;
    let kept = Cell::new(false);
    let exact = build_runs(body, selected).and_then(|runs| tried::noted(body, selected, kind, firsts, feature, false, || blend_told(body, runs, kind, firsts, feature, false, false, None, &kept)));
    let why = match exact {
        // Kept to what's over a face that ends at a curved wall, it leaves a cliff along the foot there.
        // Where it left none, it stays as it is, as its faces come in another order from the other way.
        Ok(done) if kept.get() => return Ok(past_the_wall(body, selected, kind, firsts, feature).filter(|past| !as_large(past, &done)).unwrap_or(done)),
        Ok(done) => return Ok(done),
        // Neither of the two ways after this one has an end for that. What does comes last, below.
        Err(why @ Error::Unsupported(_)) if ends_in_line(&why) => {
            in_line = true;
            why
        }
        // The fitted route follows edges that carry on smoothly, and here there are some that weren't picked.
        Err(Error::Unsupported(_)) if propagate_tangents(body, selected)?.len() > selected.len() => match past_the_wall(body, selected, kind, firsts, feature).map_or_else(|| fitted(body, asked, kind, firsts, feature), Ok).or_else(|why| blend(body, selected, kind, firsts, feature, true).map_err(|_| why)) {
            Ok(done) => return Ok(done),
            Err(why) => why,
        },
        Err(Error::Unsupported(_)) => match fitted(body, asked, kind, firsts, feature) {
            Ok(done) => return Ok(done),
            Err(why) => match past_the_wall(body, selected, kind, firsts, feature).map_or_else(|| blend(body, selected, kind, firsts, feature, true).map(|done| without_ledges(body, selected, kind, feature, done)), Ok) {
                // Stopping square leaves a bit of the edge sharp at its end. If only a seam kept it from running out there, it does.
                Ok(done) if matches!(kind, Kind::Chamfer(_) | Kind::Fillet(_)) => {
                    let ran_out = without_seams(body, selected, BlendOptions { propagate: true }, kind.name(), |tidy, picked| fitted(tidy, picked, kind, firsts, feature));
                    return Ok(ran_out.filter(|out| !crate::mass::volumes_agree(&[out], &[&done], body)).unwrap_or(done));
                }
                Ok(done) => return Ok(done),
                Err(_) => why,
            },
        },
        Err(why @ (Error::NearDegenerate(_) | Error::Internal(_))) => match fitted(body, asked, kind, firsts, feature) {
            Ok(done) => return Ok(done),
            Err(_) => match past_the_wall(body, selected, kind, firsts, feature) {
                Some(done) => return Ok(done),
                None => why,
            },
        },
        Err(why) => why,
    };
    if let Some(done) = build_runs(body, selected).ok().and_then(|runs| ending_on_arcs(&runs)).and_then(|runs| tried::noted(body, selected, kind, firsts, feature, true, || blend_told(body, runs, kind, firsts, feature, false, false, None, &Cell::new(false))).ok()) {
        return Ok(done);
    }
    // At a corner of four or more edges with some left sharp, where they can't just end, they run out along those.
    // Two distances don't, as they'd have to come to nothing together.
    match (!matches!(kind, Kind::Bevel(..))).then(|| crate::rolling::blend_running_out(body, selected, kind, feature)).flatten() {
        Some(Ok(done)) => return Ok(done),
        _ => {}
    }
    // Round a slight kink, and where that can't be, stopping square at it.
    if let Ok(done) = crate::rolling::blend_round_slight_corners(body, asked, kind, firsts, feature) {
        return Ok(done);
    }
    if let Some(done) = running_out_with_a_wall(body, selected, kind, feature) {
        return Ok(done);
    }
    let last = if in_line { blend(body, selected, kind, firsts, feature, true).ok() } else { joined_behind_a_wall(body, selected, kind, firsts, feature).or_else(|| blend_meeting(body, selected, kind, firsts, feature)) };
    last.or_else(|| down_to_the_floor(body, selected, kind, feature)).ok_or(why)
}

/// Chamfers a chain whose walls stand on a flat floor and are lower than the chamfer in places, also where a smooth edge crosses
/// them, as on a shallow ramp or round a slot's end. On a copy, a narrow trench along the foot of the walls carries them on down,
/// so the chamfer fits there. What it takes off above the floor is what comes off here, so it ends on the floor and keeps its
/// angle. Where the walls are lower all along, that isn't a chamfer running out, and it's left alone.
fn down_to_the_floor(body: &Body, selected: &[usize], kind: Kind, feature: u32) -> Option<Body> {
    let Kind::Chamfer(d) = kind else { return None };
    let uses = body.edge_uses();
    if selected.iter().any(|&e| edge_is_convex(body, &uses, e) != Some(true)) {
        return None;
    }
    let points = |e: usize| { let x = &body.edges[e]; (0..=32).map(move |k| x.curve.eval(x.t0 + (x.t1 - x.t0) * k as f64 / 32.0)) };
    // The feet of the walls, where any is nearer than the chamfer is wide, all on one plane, facing up from it.
    let mut feet: Vec<usize> = Vec::new();
    let mut floor: Option<(Vec3, Vec3)> = None;
    let mut walls: Vec<usize> = selected.iter().flat_map(|e| uses[*e].iter().map(|u| u.0)).collect();
    walls.sort_unstable();
    walls.dedup();
    let edges_of = |f: usize| body.faces[f].loops.iter().flatten().map(|c| c.edge).collect::<Vec<_>>();
    let beyond = |f: usize, g: usize| match uses[g].as_slice() {
        [a, b] if a.0 != b.0 && !selected.contains(&g) && edge_is_convex(body, &uses, g) == Some(false) => {
            let o = if a.0 == f { b.0 } else { a.0 };
            matches!(body.faces[o].surface, Surface::Plane(_)).then(|| (body.edges[g].eval_mid(), body.faces[o].outward_normal(body.edges[g].eval_mid())))
        }
        _ => None,
    };
    // How the chamfer comes down each: from places along its edges, square to them.
    let legs = |f: usize| -> Vec<Vec3> {
        let mut out = Vec::new();
        for (&e, u) in selected.iter().flat_map(|e| uses[*e].iter().filter(|u| u.0 == f).map(move |u| (e, u))) {
            let x = &body.edges[e];
            for k in 0..=32 {
                let t = x.t0 + (x.t1 - x.t0) * k as f64 / 32.0;
                let (p, run) = (x.curve.eval(t), x.curve.derivative(t).normalized());
                out.push(p + body.faces[f].outward_normal(p).cross(if u.3 { -run } else { run }).normalized() * d);
            }
        }
        out
    };
    let mut low = Vec::new();
    for &f in &walls {
        let ends = legs(f);
        for g in edges_of(f) {
            let Some((at, up)) = beyond(f, g) else { continue };
            if !ends.iter().any(|p| (*p - at).dot(up) < -TOL) {
                continue;
            }
            low.push(f);
            match floor {
                None => floor = Some((at, up)),
                Some((o, n)) if n.dist(up) < 1e-9 && (at - o).dot(n).abs() < TOL => {}
                _ => return None,
            }
        }
    }
    let (origin, up) = floor?;
    let height = |p: Vec3| (p - origin).dot(up);
    if selected.iter().any(|&e| points(e).any(|p| height(p) < -TOL)) {
        return None;
    }
    let feet_of = |f: usize| edges_of(f).into_iter().filter(|&g| beyond(f, g).is_some_and(|(at, n)| n.dist(up) < 1e-9 && height(at).abs() < TOL)).collect::<Vec<_>>();
    feet.extend(low.iter().flat_map(|f| feet_of(*f)));
    // How an edge heads away from a vertex it ends at.
    let heading = |g: usize, v: usize| {
        let x = &body.edges[g];
        if x.v0 == v { x.curve.derivative(x.t0).normalized() } else { -x.curve.derivative(x.t1).normalized() }
    };
    // And those they turn into smoothly, since a trench that ends at such a place would nick the wall.
    let others: Vec<usize> = walls.iter().flat_map(|f| feet_of(*f)).collect();
    let smooth = |a: usize, b: usize| {
        let (x, y) = (&body.edges[a], &body.edges[b]);
        [x.v0, x.v1].into_iter().any(|v| (y.v0 == v || y.v1 == v) && heading(a, v).dot(heading(b, v)) < -0.99)
    };
    while let Some(&g) = others.iter().find(|g| !feet.contains(g) && feet.iter().any(|f| smooth(*f, **g))) {
        feet.push(g);
    }
    feet.sort_unstable();
    feet.dedup();
    let index = Index::new(body);
    let (deep, wide) = (2.0 * d, 0.1 * d);
    let base = Frame::new(origin - up * deep, up, up.any_perpendicular());
    let flat = |p: Vec3| v2((p - base.origin).dot(base.x), (p - base.origin).dot(base.y));
    let mut copy = body.clone();
    for &g in &feet {
        let edge = &body.edges[g];
        let mid = edge.eval_mid();
        let open = |p: Vec3| index.locate_in_body(p + up * (1e-3 * d)) == BodyLoc::Outside;
        let along = edge.curve.derivative((edge.t0 + edge.t1) / 2.0).normalized();
        let side = up.cross(along);
        let away = if open(mid + side * (0.5 * wide)) { side } else { -side };
        let outline = match &edge.curve {
            Curve::Line { .. } => {
                // On past an end that nothing stands at, so that the walls end where the chamfer has run out.
                let on = |v: usize, way: Vec3| {
                    let p = body.vertices[v];
                    let loose = !feet.iter().any(|&o| o != g && (body.edges[o].v0 == v || body.edges[o].v1 == v));
                    // Not where the foot goes on smoothly into the next one, which bends away.
                    let goes_on = feet.iter().any(|&o| o != g && [body.edges[o].v0, body.edges[o].v1].contains(&v) && heading(o, v).dot(way) > 0.99);
                    if !goes_on && open(p + way * (0.5 * wide) + away * (0.5 * wide)) { p + way * if loose { 3.0 * d } else { wide } } else { p }
                };
                let (a, b) = (on(edge.v0, -along), on(edge.v1, along));
                let mut list = [a, b, b + away * wide, a + away * wide].map(flat);
                if (list[1] - list[0]).cross(list[2] - list[1]) < 0.0 {
                    list.reverse();
                }
                Profile::new(Wire::polygon(&list))
            }
            Curve::Circle { frame, radius } if frame.z.cross(up).norm() < 1e-9 => {
                let c = flat(frame.origin);
                let far = radius + wide * (mid - frame.origin).normalized().dot(away).signum();
                if far <= TOL {
                    return None;
                }
                if edge.v0 == edge.v1 {
                    let (small, large) = (radius.min(far), radius.max(far));
                    let mut ring = Profile::new(Wire::circle(c, large));
                    ring.holes.push(Wire::circle(c, small));
                    ring
                } else {
                    let ccw = frame.z.dot(up) > 0.0;
                    let (a, b) = (flat(edge.curve.eval(edge.t0)), flat(edge.curve.eval(edge.t1)));
                    let out = |p: Vec2| c + (p - c) * (far / radius);
                    Profile::new(PathBuilder::new(a).arc_to(b, c, ccw).line_to(out(b)).arc_to(out(a), c, !ccw).close())
                }
            }
            _ => return None,
        };
        // Under a name of its own, as the chamfer's faces are told by theirs.
        let trench = extrude(&outline, &base, deep, u32::MAX).ok()?;
        copy = boolean_with(&copy, &trench, BoolOp::Subtract, Checks::Interim).ok()?;
    }
    // Where the chain comes down to the floor at a slant, it goes on a little under it, to an end square to it. Where it runs
    // into the floor smoothly, it ends right there.
    let ends: Vec<usize> = selected.iter().flat_map(|&e| [body.edges[e].v0, body.edges[e].v1]).collect();
    for &e in selected {
        let edge = &body.edges[e];
        for v in [edge.v0, edge.v1] {
            let (at, on) = (body.vertices[v], -heading(e, v));
            if height(at).abs() > TOL || ends.iter().filter(|x| **x == v).count() > 1 {
                continue;
            }
            let Some(top) = uses[e].iter().map(|u| u.0).find(|f| !low.contains(f)) else { continue };
            let n = body.faces[top].outward_normal(at);
            let flat = on.dot(up).abs() < 1e-6;
            if !flat && !matches!((&edge.curve, &body.faces[top].surface), (Curve::Line { .. }, Surface::Plane(_))) {
                continue;
            }
            let across = on.cross(n);
            let outline: &[Vec2] = if flat { &[v2(0.0, -1.5), v2(4.0, -1.5), v2(4.0, 4.0), v2(0.0, 4.0)] } else { &[v2(-3.0, 0.0), v2(0.5, 0.0), v2(0.5, -1.5), v2(4.0, -1.5), v2(4.0, 4.0), v2(-3.0, 4.0)] };
            let outline = Profile::new(Wire::polygon(&outline.iter().map(|p| *p * d).collect::<Vec<_>>()));
            // Both ways from the wall: as far as the chamfer goes on the one side, and the trench on the other.
            let back = edge.curve.eval(if v == edge.v0 { edge.t0 + 0.2 * (edge.t1 - edge.t0) } else { edge.t1 - 0.2 * (edge.t1 - edge.t0) });
            let away = if index.locate_in_body(back - up * (0.5 * height(back)) + across * (0.1 * wide)) == BodyLoc::Outside { (wide, 2.5 * d) } else { (2.5 * d, wide) };
            let pit = extrude(&outline, &Frame { origin: at - across * away.1, x: on, y: n, z: across }, away.0 + away.1, u32::MAX).ok()?;
            let under = half_space(&Frame { origin, ..base }, origin - up, at, 20.0 * d, u32::MAX).ok()?;
            let pit = boolean_with(&pit, &under, BoolOp::Intersect, Checks::Interim).ok()?;
            copy = boolean_with(&copy, &pit, BoolOp::Subtract, Checks::Interim).ok()?;
        }
    }
    // The same edges there, and none that carries on from them above the floor.
    let there = |e: usize| {
        let mid = body.edges[e].eval_mid();
        copy.edges.iter().position(|n| n.curve.closest(mid, n.t0, n.t1).1 < TOL)
    };
    let picked: Vec<usize> = selected.iter().map(|&e| there(e)).collect::<Option<_>>()?;
    let more = propagate_tangents(&copy, &picked).ok()?;
    let below = |e: usize| height(copy.edges[e].eval_mid()) < TOL;
    let propagate = more.iter().all(|&e| picked.contains(&e) || below(e));
    // Along the trench's own rim it can run into itself. It may as well stop at the floor, square to the edge.
    let on = |propagate: bool| chamfer_as(&copy, &picked, kind, BlendOptions { propagate }, Fit::Plain, feature).ok();
    let whole = if propagate { on(true).or_else(|| on(false))? } else { on(false)? };
    // Somewhere it fits above the floor.
    let bevel = |f: usize| whole.faces[f].tag.feature == feature && !copy.faces.iter().any(|x| x.tag == whole.faces[f].tag);
    let fits = whole.edge_uses().iter().enumerate().any(|(i, u)| {
        let x = &whole.edges[i];
        let on_a_wall = |f: usize| walls.iter().any(|&w| body.faces[w].tag == whole.faces[f].tag && feet.iter().any(|g| edges_of(w).contains(g)));
        matches!(u.as_slice(), [a, b] if bevel(a.0) && on_a_wall(b.0) || bevel(b.0) && on_a_wall(a.0)) && (1..8).any(|k| height(x.curve.eval(x.t0 + (x.t1 - x.t0) * k as f64 / 8.0)) > TOL)
    });
    if !fits {
        return None;
    }
    let gone = crate::boolean::subtract(&copy, &whole).ok()?;
    let above = half_space(&Frame { origin, ..base }, origin + up, origin, 4.0 * body.aabb().diagonal(), feature).ok()?;
    let gone = boolean_with(&gone, &above, BoolOp::Intersect, Checks::Interim).ok()?;
    let out = crate::boolean::subtract(body, &gone).ok()?;
    crate::mass::volumes_agree(&[&out, &gone], &[body], body).then_some(out)
}

/// Chamfers a chain where the wall beside some of its edges gets lower than the chamfer part of the way along, down to nothing
/// maybe, as round a slot in a floor that rises to a ramp, with other edges in it that only the fitted route takes. That has no
/// way to end a chamfer on the floor below a wall. So those edges are done on their own, each kept to what's behind its wall,
/// and what the others lose is worked out on a copy with a block taken away where they join, for them to end at.
fn running_out_with_a_wall(body: &Body, selected: &[usize], kind: Kind, feature: u32) -> Option<Body> {
    let (Kind::Chamfer(d) | Kind::Ramp(d)) = kind else { return None };
    let (mut low, mut rest) = (Vec::new(), Vec::new());
    for &e in selected {
        match runs_off_a_wall(body, e, d) {
            [true, false] => low.push(e),
            // Done on its own it would leave what's past the smooth edge.
            [true, true] => return None,
            _ => rest.push(e),
        }
    }
    if low.is_empty() || rest.is_empty() {
        return None;
    }
    let alone = BlendOptions { propagate: false };
    let first = chamfer_as(body, &low, kind, alone, Fit::Plain, feature).ok()?;
    let mut copy = body.clone();
    for &e in &low {
        let edge = &body.edges[e];
        for (v, t, way) in [(edge.v0, edge.t0, 1.0), (edge.v1, edge.t1, -1.0)] {
            if !rest.iter().any(|&o| body.edges[o].v0 == v || body.edges[o].v1 == v) {
                continue;
            }
            // Towards the low edge, from where they join.
            let (at, on) = (body.vertices[v], edge.curve.derivative(t).normalized() * way);
            let near = rest.iter().flat_map(|&o| { let o = &body.edges[o]; (0..=256).map(move |k| o.curve.eval(o.t0 + (o.t1 - o.t0) * k as f64 / 256.0)) }).filter(|p| p.dist(at) < 4.0 * d);
            if near.into_iter().any(|p| (p - at).dot(on) > TOL) {
                return None;
            }
            let f = Frame::new(at, on, on.any_perpendicular());
            let wide = 1.4 * d;
            let block = box_solid(&Frame { origin: at - (f.x + f.y) * wide, ..f }, 2.0 * wide, 2.0 * wide, wide, feature).ok()?;
            copy = boolean_with(&copy, &block, BoolOp::Subtract, Checks::Interim).ok()?;
        }
    }
    let there = |part: &Body, e: usize| {
        let (old, mid) = (&body.edges[e], body.edges[e].eval_mid());
        let ends = [body.vertices[old.v0], body.vertices[old.v1]];
        part.edges.iter().position(|n| {
            let now = [part.vertices[n.v0], part.vertices[n.v1]];
            n.curve.closest(mid, n.t0, n.t1).1 < TOL && (0..2).all(|i| now.iter().any(|p| p.dist(ends[i]) < 10.0 * TOL))
        })
    };
    let picked: Vec<usize> = rest.iter().map(|&e| there(&copy, e)).collect::<Option<_>>()?;
    let done = chamfer_as(&copy, &picked, kind, alone, Fit::Plain, feature).ok()?;
    let gone = crate::boolean::subtract(&copy, &done).ok()?;
    let out = crate::boolean::subtract(&first, &gone).ok()?;
    // Each took off something of its own, and nothing was missed.
    crate::mass::volumes_agree(&[&out, &gone], &[&first], body).then_some(out)
}

/// Whether a straight or round edge's chamfer comes down past the far edge of a face beside it along part of the way, and not
/// all of it: over an edge that's sharp, and over a smooth one, as where a slot's side turns into its round end.
fn runs_off_a_wall(body: &Body, e: usize, d: f64) -> [bool; 2] {
    let size = body.aabb().diagonal();
    let index = Index::new(body);
    let uses = body.edge_uses();
    let ask = || -> Result<[bool; 2]> {
        let [run] = &build_runs(body, &[e])?[..] else { return Ok([false; 2]) };
        let section = section_of(run, size)?;
        let mut corner = corner_of(body, run, &section, size)?;
        corner.sides.iter_mut().for_each(|side| side.cut = d);
        let (_, points) = profile_of(&corner, Kind::Chamfer(d), section.circular, [None, None])?;
        let stations = stations_of(run, &section);
        let mut over = [false; 2];
        for s in (0..2).filter(|_| corner.convex) {
            let along = faces_along(body, run, &corner.sides[s], size);
            let on = |st: &f64| along.iter().any(|f| index.locate_on_face(*f, section.lift(points[s + 1], *st), 2.0 * TOL) != FaceLoc::Outside);
            let past = |st: &f64| {
                let to = |k: f64| section.lift(corner.p + (points[s + 1] - corner.p) * k, *st);
                let still = |k: f64| along.iter().any(|f| index.locate_on_face(*f, to(k), 2.0 * TOL) != FaceLoc::Outside);
                let (mut a, mut b) = (0.0, 1.0);
                for _ in 0..40 {
                    let k = (a + b) / 2.0;
                    if still(k) { a = k } else { b = k }
                }
                // Next to a corner it can be more than one edge, and one that's sharp will do.
                let there = to(a);
                body.edges.iter().enumerate().filter(|(i, x)| *i != e && along.iter().any(|f| body.faces[*f].loops.iter().flatten().any(|c| c.edge == *i)) && x.curve.closest(there, x.t0, x.t1).1 < 1e-5).any(|(i, _)| {
                    let n: Vec<Vec3> = uses[i].iter().map(|u| body.faces[u.0].outward_normal(there)).collect();
                    n.len() != 2 || n[0].cross(n[1]).norm() > 1e-6 || n[0].dot(n[1]) < 0.0
                })
            };
            if stations.iter().any(on) {
                stations.iter().filter(|st| !on(st)).for_each(|st| over[usize::from(!past(st))] = true);
            }
        }
        Ok(over)
    };
    ask().unwrap_or([false; 2])
}

/// Blends a chain of edges that sticks out of a flat wall and goes back into it, where its two ends, carried on, run smoothly
/// into each other a little way behind the wall, as where a belt's outline is partly buried in a block. Each of the tools
/// stops at the wall on its own otherwise, and what one leaves there the other touches. Here they go on to where they meet,
/// as if all of the outline had been blended before the block was put there, and what they take out of the block is put back.
fn joined_behind_a_wall(body: &Body, selected: &[usize], kind: Kind, firsts: &Firsts, feature: u32) -> Option<Body> {
    let uses = body.edge_uses();
    if selected.iter().any(|&e| edge_is_convex(body, &uses, e) != Some(true)) {
        return None;
    }
    let runs = build_runs(body, selected).ok()?;
    // The chain's two loose ends: the run, whether it's its far end, and the vertex.
    let all: Vec<(usize, bool, usize)> = runs.iter().enumerate().filter(|(_, r)| !r.closed).flat_map(|(i, r)| [(i, false, r.v0), (i, true, r.v1)]).collect();
    let loose: Vec<_> = all.iter().filter(|x| all.iter().filter(|y| y.2 == x.2).count() == 1).copied().collect();
    let [a, b] = loose.as_slice() else { return None };
    if a.2 == NO_VERTEX || b.2 == NO_VERTEX {
        return None;
    }
    // The wall is a flat face at both of them.
    let ends = [body.vertices[a.2], body.vertices[b.2]];
    let has = |f: usize, v: usize| body.faces[f].loops.iter().flatten().any(|c| body.start_vertex(*c) == v);
    let beside = |f: usize| runs.iter().any(|r| r.faces.contains(&f));
    let plane = (0..body.faces.len()).filter(|&f| !beside(f) && has(f, a.2)).find_map(|f| match body.faces[f].surface {
        Surface::Plane(frame) if ends.iter().all(|p| (*p - frame.origin).dot(frame.z).abs() < TOL) => Some(frame),
        _ => None,
    })?;
    let size = body.aabb().diagonal();
    let height = |p: Vec3| (p - plane.origin).dot(plane.z);
    let middle = runs[a.0].curve.eval((runs[a.0].t0 + runs[a.0].t1) / 2.0);
    let side = height(middle).signum();
    // All of what's blended is on this side of the wall, further from it than the blend is wide but for next to the two ends.
    let wide = match kind {
        Kind::Fillet(r) | Kind::Chamfer(r) | Kind::Ramp(r) => r,
        Kind::Bevel(r, q) | Kind::Shaped(r, q, ..) => r.max(q),
    };
    let clear = runs.iter().all(|r| {
        (0..=64).all(|i| {
            let p = r.curve.eval(r.t0 + (r.t1 - r.t0) * i as f64 / 64.0);
            let far = if ends.iter().any(|e| e.dist(p) < 4.0 * wide) { -TOL } else { wide };
            height(p) * side >= far
        })
    });
    if !clear {
        return None;
    }
    let (at, on) = meeting_past(&runs[a.0], a.1, &runs[b.0], b.1)?;
    // The way there is all behind the wall, and it's the same two sides that are beside it.
    let behind = |run: &Run, far: bool, on: f64| {
        let per = if let Curve::Circle { radius, .. } = run.curve { on / radius } else { on };
        (1..=16).all(|i| height(run.curve.eval(if far { run.t1 + per * i as f64 / 16.0 } else { run.t0 - per * i as f64 / 16.0 })) * side < 0.0)
    };
    if !behind(&runs[a.0], a.1, on[0]) || !behind(&runs[b.0], b.1, on[1]) {
        return None;
    }
    let normals = |r: usize| runs[r].faces.map(|f| body.faces[f].outward_normal(at));
    let ([p, q], [s, t]) = (normals(a.0), normals(b.0));
    let same = |x: Vec3, y: Vec3| x.dist(y) < 1e-6;
    if !(same(p, s) && same(q, t) || same(p, t) && same(q, s)) {
        return None;
    }
    let beyond = half_space(&plane, plane.origin - plane.z * side, middle, 4.0 * size, feature).ok()?;
    let base = boolean_with(body, &beyond, BoolOp::Intersect, Checks::Interim).ok()?;
    let standing = Standing { base, room: body.aabb(), meets: vec![(a.2, on[0]), (b.2, on[1])] };
    let out = blend_told(body, runs, kind, firsts, feature, false, false, Some(&standing), &Cell::new(false)).ok()?;
    // One piece is gone, and nothing has been added.
    let gone = crate::boolean::subtract(body, &out).ok()?;
    (gone.solid_count() == 1 && crate::mass::volumes_agree(&[&out, &gone], &[body], body)).then_some(out)
}

/// Where two runs, each carried on past one of its ends, come to each other going the same way, and how far that is from
/// each. `far` is whether it's the run's far end that's carried on.
fn meeting_past(a: &Run, a_far: bool, b: &Run, b_far: bool) -> Option<(Vec3, [f64; 2])> {
    // Along which way, and how far, each gets to a point on it.
    let way = |run: &Run, far: bool, p: Vec3| -> Option<(f64, Vec3)> {
        let (end, sign) = if far { (run.t1, 1.0) } else { (run.t0, -1.0) };
        let (t, on) = match &run.curve {
            Curve::Line { origin, dir } => {
                let t = (p - *origin).dot(*dir);
                (t, (t - end) * sign)
            }
            Curve::Circle { frame, radius } => {
                let l = frame.to_local(p);
                let t = l.y.atan2(l.x);
                (t, ((t - end) * sign).rem_euclid(TAU) * radius)
            }
            _ => return None,
        };
        (run.curve.eval(t).dist(p) < TOL && on > TOL).then(|| (on, run.curve.derivative(t).normalized() * sign))
    };
    let candidates: Vec<Vec3> = match (&a.curve, &b.curve) {
        (Curve::Line { origin, dir }, Curve::Circle { frame, .. }) | (Curve::Circle { frame, .. }, Curve::Line { origin, dir }) => vec![*origin + *dir * (frame.origin - *origin).dot(*dir)],
        (Curve::Circle { frame: f, radius: r }, Curve::Circle { frame: g, .. }) => {
            let between = g.origin - f.origin;
            if between.norm() < TOL {
                // One circle: halfway round what's left of it.
                let (end, sign) = if a_far { (a.t1, 1.0) } else { (a.t0, -1.0) };
                let other = b.curve.eval(if b_far { b.t1 } else { b.t0 });
                let l = f.to_local(other);
                let left = ((l.y.atan2(l.x) - end) * sign).rem_euclid(TAU);
                vec![a.curve.eval(end + sign * left / 2.0)]
            } else {
                let to = between.normalized() * *r;
                vec![f.origin + to, f.origin - to]
            }
        }
        _ => return None,
    };
    candidates.into_iter().find_map(|p| {
        let ((x, u), (y, w)) = (way(a, a_far, p)?, way(b, b_far, p)?);
        (u.dist(-w) < 1e-6).then_some((p, [x, y]))
    })
}

/// Blends edges that stick out and end at a curved wall that what they're on stands on, such as an ear's on a bell. The exact
/// tools run on past the wall, and what they take out of it is put back, which leaves just what they'd leave of the ear had it
/// been blended before it was put there. That works too where the blend is so wide, or the wall leans over the edge so closely,
/// that the blend takes the foot of a whole side with it and comes out at the far one, which the fitted route can't follow.
fn past_the_wall(body: &Body, selected: &[usize], kind: Kind, firsts: &Firsts, feature: u32) -> Option<Body> {
    let uses = body.edge_uses();
    if selected.iter().any(|&e| edge_is_convex(body, &uses, e) != Some(true)) {
        return None;
    }
    let mut own: Vec<usize> = selected.iter().flat_map(|&e| uses[e].iter().map(|u| u.0)).collect();
    own.sort_unstable();
    own.dedup();
    // What they stand on meets the faces beside them at an edge that goes in.
    let goes_in = |c: &Coedge| edge_is_convex(body, &uses, c.edge) == Some(false) && uses[c.edge].iter().any(|u| own.contains(&u.0));
    let curved = |f: &usize| !own.contains(f) && !matches!(body.faces[*f].surface, Surface::Plane(_)) && body.faces[*f].loops.iter().flatten().any(goes_in);
    let walls: Vec<usize> = (0..body.faces.len()).filter(curved).collect();
    if walls.is_empty() {
        return None;
    }
    let size = body.aabb().diagonal();
    let same = |f: usize| walls.iter().any(|&w| w == f || coincident(&body.faces[w].surface, &body.faces[f].surface, size).is_some());
    // All that's joined to these faces without going over the wall, which can be in pieces, as the halves of something turned are.
    let mut k = 0;
    while k < own.len() {
        for c in body.faces[own[k]].loops.iter().flatten() {
            for u in &uses[c.edge] {
                if !own.contains(&u.0) && !same(u.0) {
                    own.push(u.0);
                }
            }
        }
        k += 1;
    }
    let base = crate::delete::delete_faces(body, &own).or_else(|_| crate::delete::delete_among_rounds(body, &own)).ok()?;
    let room = own.iter().map(|&f| body.face_aabb(f)).reduce(|mut a, b| {
        a.union(&b);
        a
    })?;
    let standing = Standing { base, room, meets: Vec::new() };
    let out = blend_told(body, build_runs(body, selected).ok()?, kind, firsts, feature, false, false, Some(&standing), &Cell::new(false)).ok()?;
    // A tool that runs on could come to something else standing there. What's gone is next to one of the edges.
    let gone = crate::boolean::subtract(body, &out).ok()?;
    if gone.solid_count() > selected.len() {
        return None;
    }
    // And nothing has been added. The part's own foot can be traced half a millionth beside where it's traced now, which is as
    // much as its volume can be out by, over the skin of what's gone.
    let volume = |b: &Body| crate::mass::mass_properties(b).volume;
    let adds_up = || (volume(&out) + volume(&gone) - volume(body)).abs() <= 2e-6 * crate::mass::mass_properties(&gone).area;
    (crate::mass::volumes_agree(&[&out, &gone], &[body], body) || adds_up()).then_some(out)
}

/// Whether two bodies have as many faces, edges and vertices as each other, and the same volume, as near as each is known.
fn as_large(a: &Body, b: &Body) -> bool {
    if [a.faces.len(), a.edges.len(), a.vertices.len()] != [b.faces.len(), b.edges.len(), b.vertices.len()] {
        return false;
    }
    let (a, b) = (crate::mass::mass_properties(a), crate::mass::mass_properties(b));
    (a.volume - b.volume).abs() <= a.volume_error + b.volume_error
}

/// Whether a refusal is for a wall at the edge's end too nearly in line with it to end on.
fn ends_in_line(why: &Error) -> bool {
    matches!(why, Error::Unsupported(text) if text.contains(IN_LINE))
}

/// Whether an edge is convex, with the material inside the angle its faces make, going by its middle. Nothing for an edge
/// that's smooth there or has one face only. `uses` is the body's `edge_uses`.
pub fn edge_is_convex(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], e: usize) -> Option<bool> {
    let [a, b] = uses[e].as_slice() else {
        return None;
    };
    let edge = &body.edges[e];
    let p = edge.eval_mid();
    let t = edge.curve.derivative((edge.t0 + edge.t1) / 2.0).normalized();
    let (na, nb) = (body.faces[a.0].outward_normal(p), body.faces[b.0].outward_normal(p));
    if na.cross(nb).norm() < 1e-6 {
        return None;
    }
    // Going into the second face takes you below the first, if it's convex.
    let along = if b.3 { -t } else { t };
    Some(nb.cross(along).dot(na) < 0.0)
}

/// Whether an edge's two faces are tangent all along it, as at the seam of a smooth loft, so that there's no corner for a
/// blend to go on. One that's smooth in some places only isn't, and nor is one with a single face. `uses` is the body's
/// `edge_uses`.
pub fn edge_is_smooth(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], e: usize) -> bool {
    let [a, b] = uses[e].as_slice() else {
        return false;
    };
    let edge = &body.edges[e];
    // Not right at the ends, where a face can come to a point. As fine as what the blends themselves refuse, so that this
    // takes in no edge that one could go on.
    (0..9).all(|i| {
        let p = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * (i as f64 + 0.5) / 9.0);
        body.faces[a.0].outward_normal(p).dist(body.faces[b.0].outward_normal(p)) < 1e-6
    })
}

/// At each vertex where three selected edges meet that aren't all convex or all concave, the one that's different. The same
/// goes for one too short to be a wall for the others, as on a thin plate: rounded first, the others run around it.
/// Whether the ball touching the three faces round a corner where `edges` meet keeps clear of the faces at the other end of
/// the short one of them. On a plate thinner than the ball, it doesn't, and the short edge is a wall too short for the
/// others to run along; where corners are merely close together, as on a slanted solid, it does, and all three can go at
/// once.
fn ball_fits_by(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], edges: [usize; 3], short: usize, radius: f64, convex: bool) -> bool {
    let e = &body.edges[short];
    let at = |e: usize| [body.edges[e].v0, body.edges[e].v1];
    let Some(&corner) = at(edges[0]).iter().find(|v| at(edges[1]).contains(v) && at(edges[2]).contains(v)) else {
        return false;
    };
    let far = if e.v0 == corner { e.v1 } else { e.v0 };
    let mut faces: Vec<usize> = Vec::new();
    for &g in &edges {
        for u in &uses[g] {
            if !faces.contains(&u.0) {
                faces.push(u.0);
            }
        }
    }
    let [f1, f2, f3] = faces.as_slice() else {
        return false;
    };
    let side = if convex { -1.0 } else { 1.0 };
    let Some(centre) = crate::rolling::ball_touching(body, [*f1, *f2, *f3], body.vertices[corner], radius, side) else {
        return false;
    };
    // Every face at the far end that isn't one of the three.
    let mut others: Vec<usize> = Vec::new();
    for (g, edge) in body.edges.iter().enumerate() {
        if edge.v0 == far || edge.v1 == far {
            for u in &uses[g] {
                if !faces.contains(&u.0) && !others.contains(&u.0) {
                    others.push(u.0);
                }
            }
        }
    }
    let tol = 1e-9 * (1.0 + radius);
    others.iter().all(|&f| (crate::rolling::out_sdf(&body.faces[f], centre) - side * radius) * side >= -tol)
}

pub(crate) fn odd_ones_at_corners(body: &Body, selected: &[usize], radius: f64) -> Vec<usize> {
    let uses = body.edge_uses();
    let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for &e in selected {
        if e < body.edges.len() {
            at_vertex[body.edges[e].v0].push(e);
            at_vertex[body.edges[e].v1].push(e);
        }
    }
    let mut odd = Vec::new();
    for list in &at_vertex {
        let [x, y, z] = list.as_slice() else {
            continue;
        };
        let (Some(a), Some(b), Some(c)) = (edge_is_convex(body, &uses, *x), edge_is_convex(body, &uses, *y), edge_is_convex(body, &uses, *z)) else {
            continue;
        };
        let length = |e: usize| -> f64 {
            let edge = &body.edges[e];
            edge.curve.eval(edge.t0).dist(edge.curve.eval(edge.t1))
        };
        let shortest = [*x, *y, *z].into_iter().min_by(|p, q| length(*p).total_cmp(&length(*q))).unwrap_or(*x);
        let pick = if a == b && b != c {
            *z
        } else if a == c && b != c {
            *y
        } else if b == c && a != b {
            *x
        } else if length(shortest) < radius * (1.0 - 1e-9) && !ball_fits_by(body, &uses, [*x, *y, *z], shortest, radius, a) {
            shortest
        } else {
            continue;
        };
        if !odd.contains(&pick) {
            odd.push(pick);
        }
    }
    odd
}

/// Where the edges still to be filleted have got to once those that go first are done. One there's nothing left of was asked for
/// like the others, and can't be left out without a word: the radius is too big for it.
pub(crate) fn edges_left_in(body: &Body, rest: &[usize], done: &Body, radius: f64) -> Result<Vec<usize>> {
    let mut left = Vec::new();
    for &e in rest {
        let pieces = same_edges_in(body, &[e], done);
        if pieces.is_empty() {
            let p = body.edges[e].eval_mid();
            return Err(Error::InvalidInput(format!(
                "a fillet of radius {radius} doesn't fit: rounding the edges at its corners first leaves nothing of the edge at ({:.4}, {:.4}, {:.4})",
                p.x, p.y, p.z
            )));
        }
        left.extend(pieces.into_iter().filter(|g| !left.contains(g)).collect::<Vec<_>>());
    }
    left.sort_unstable();
    Ok(left)
}

/// Where edges of one body have got to in another made from it: whatever lies along them, between the same faces.
pub(crate) fn same_edges_in(old: &Body, edges: &[usize], new: &Body) -> Vec<usize> {
    let (old_uses, new_uses) = (old.edge_uses(), new.edge_uses());
    let tags = |b: &Body, list: &[(usize, usize, usize, bool)]| -> Vec<FaceTag> {
        let mut out: Vec<FaceTag> = list.iter().map(|u| b.faces[u.0].tag).collect();
        out.sort_unstable();
        out
    };
    let mut found = Vec::new();
    for (g, list) in new_uses.iter().enumerate() {
        let edge = &new.edges[g];
        let m = edge.eval_mid();
        for &e in edges {
            let o = &old.edges[e];
            if o.curve.closest(m, o.t0, o.t1).1 < 1e-7 && tags(new, list) == tags(old, &old_uses[e]) {
                found.push(g);
                break;
            }
        }
    }
    found
}

/// Adds every edge reachable from the selection through tangent continuation. An edge
/// that is itself smooth, or that can't be blended, ends the chain.
pub fn propagate_tangents(body: &Body, selected: &[usize]) -> Result<Vec<usize>> {
    follow(body, selected, 1.0 - 1e-9)
}

/// The most an outline can turn at a kink that a blend still goes round when it's to follow on, in degrees.
const SLIGHT_KINK: f64 = 0.8;

/// The edges a blend goes on to over slight kinks as well, or `None` if there are no more of them that way.
fn over_slight_kinks(body: &Body, edges: &[usize], options: BlendOptions) -> Option<Vec<usize>> {
    if !options.propagate {
        return None;
    }
    let all = follow(body, edges, SLIGHT_KINK.to_radians().cos()).ok()?;
    (all.len() > propagate_tangents(body, edges).ok()?.len()).then_some(all)
}

/// Adds every edge that carries on from the selection, where the cosine of the turn is over `straight`.
fn follow(body: &Body, selected: &[usize], straight: f64) -> Result<Vec<usize>> {
    let mut out = Vec::new();
    for &e in selected {
        if e >= body.edges.len() {
            return Err(Error::InvalidInput(format!("there is no edge {e}")));
        }
    }
    out.extend_from_slice(selected);
    walk_on(body, selected, straight, |_, g, _| out.push(g));
    Ok(out)
}

/// Goes on from the selected edges to every edge that carries on from one, where the cosine of the turn is over `straight`,
/// each once. `found` gets the edge it came from, the one it came to and the vertex between them.
fn walk_on(body: &Body, selected: &[usize], straight: f64, mut found: impl FnMut(usize, usize, usize)) {
    let uses = body.edge_uses();
    let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for (i, e) in body.edges.iter().enumerate() {
        at_vertex[e.v0].push(i);
        at_vertex[e.v1].push(i);
    }
    let is_corner = |e: usize| -> bool {
        let edge = &body.edges[e];
        let [a, b] = uses[e].as_slice() else {
            return false;
        };
        let mid = edge.eval_mid();
        let (fa, fb) = (&body.faces[a.0], &body.faces[b.0]);
        fa.outward_normal(mid).cross(fb.outward_normal(mid)).norm() > 1e-6
    };
    // Unit direction leaving vertex `v` along edge `e`.
    let leaving = |e: usize, v: usize| -> Vec3 {
        let edge = &body.edges[e];
        if edge.v0 == v {
            edge.curve.derivative(edge.t0).normalized()
        } else {
            -edge.curve.derivative(edge.t1).normalized()
        }
    };
    let mut seen = vec![false; body.edges.len()];
    let mut stack = Vec::new();
    for &e in selected {
        if !seen[e] {
            seen[e] = true;
            stack.push(e);
        }
    }
    while let Some(e) = stack.pop() {
        let edge = &body.edges[e];
        for v in [edge.v0, edge.v1] {
            let out_dir = -leaving(e, v);
            for &g in &at_vertex[v] {
                // Continuing means leaving the vertex in the direction we arrived, and being convex if that was: where steps
                // of one height meet at a corner, a convex edge has a concave one straight on from it.
                if !seen[g] && leaving(g, v).dot(out_dir) > straight && is_corner(g) && edge_is_convex(body, &uses, g) == edge_is_convex(body, &uses, e) {
                    seen[g] = true;
                    found(e, g, v);
                    stack.push(g);
                }
            }
        }
    }
}

/// Bevels the given edges, cutting back by a distance along each face, following them around
/// tangent corners.
pub fn chamfer(body: &Body, edges: &[usize], distance: f64, feature: u32) -> Result<Body> {
    chamfer_with(body, edges, distance, BlendOptions { propagate: true }, feature)
}

/// Bevels edges, with control over tangent propagation. Where a wall is lower than the distance, the bevel keeps its angle and
/// the face past the wall is carried on to it: see [`chamfer_overflow`] for one that keeps the wall's far edge instead.
pub fn chamfer_with(body: &Body, edges: &[usize], distance: f64, options: BlendOptions, feature: u32) -> Result<Body> {
    let kind = Kind::Chamfer(distance);
    let all_ways = |body: &Body, edges: &[usize]| chamfer_as(body, edges, kind, options, Fit::Plain, feature).or_else(|why| if touches_twice(&why) { chamfer_as(body, edges, kind, options, Fit::Twice, feature).map_err(|_| why) } else { Err(why) });
    all_ways(body, edges)
        .or_else(|why| without_seams(body, edges, options, "chamfer", all_ways).ok_or(why))
        .or_else(|why| last_ways(body, edges, kind, options, feature).ok_or(why))
}

/// A chamfer with one distance: `Kind::Chamfer`, or `Kind::Ramp`.
fn chamfer_as(body: &Body, edges: &[usize], kind: Kind, options: BlendOptions, fit: Fit, feature: u32) -> Result<Body> {
    let distance = kind.size();
    body.needs_solid("a chamfer")?;
    if !(distance.is_finite() && distance >= MIN_FEATURE) {
        return Err(Error::InvalidInput(format!("chamfer distance {distance} is too small")));
    }
    if let Some(all) = over_slight_kinks(body, edges, options) {
        if let Ok(done) = chamfer_as(body, &all, kind, options, fit, feature) {
            return Ok(done);
        }
    }
    let selected = if options.propagate { propagate_tangents(body, edges)? } else { edges.to_vec() };
    if let Some(done) = opposite_corners(body, &selected, kind, feature) {
        return done;
    }
    if let Some(done) = stopping_there(body, &selected, kind, &Firsts::default(), options, feature) {
        return Ok(done);
    }
    exact_then_fitted(body, &selected, edges, kind, &Firsts::default(), fit, feature)
}

/// How a chamfer with two distances goes: `first` along the first side of each edge and `second` along the other. Which side
/// is first is as `first_faces` says, and the chains any of the `turned` edges are in go the other way round.
#[derive(Clone, Debug, PartialEq)]
pub struct TwoDistances {
    pub first: f64,
    pub second: f64,
    pub turned: Vec<usize>,
}

/// For each of the edges and what carries on from it, the face on its first side, sorted by edge. It's the face whose name
/// comes first: made by the earlier feature, and among one feature's by its slot, with an extrusion's caps before its sides.
/// All along a chain it's the same side: the one with the lowest name on it that the other side hasn't. Where the names on
/// both are the same, it's the side that runs further up from the edge, along z, then y, then x. None of that depends on the
/// order of the edges or on how much of a chain is picked. A chain with any of the `turned` edges in it goes the other way.
pub fn first_faces(body: &Body, edges: &[usize], turned: &[usize]) -> Result<Vec<(usize, usize)>> {
    first_sides(body, edges, turned, "chamfer", "distances")
}

/// The same for a blend of this name, with two of these.
pub(crate) fn first_sides(body: &Body, edges: &[usize], turned: &[usize], name: &str, two: &str) -> Result<Vec<(usize, usize)>> {
    let uses = body.edge_uses();
    let straight = SLIGHT_KINK.to_radians().cos();
    let mut out = Firsts::default();
    let mut turns_used = 0;
    for &start in edges {
        if start >= body.edges.len() {
            return Err(Error::InvalidInput(format!("there is no edge {start}")));
        }
        if out.contains_key(&start) {
            continue;
        }
        // Each edge of the chain, with whether it runs along it.
        let mut way: Vec<(usize, bool)> = vec![(start, true)];
        walk_on(body, &[start], straight, |e, g, v| {
            let along = way.iter().find(|x| x.0 == e).is_none_or(|x| x.1);
            let ends_there = body.edges[e].v1 == v;
            way.push((g, if (body.edges[g].v0 == v) == ends_there { along } else { !along }));
        });
        way.sort_unstable();
        let mut sides: Vec<(usize, [usize; 2])> = Vec::with_capacity(way.len());
        for &(e, along) in &way {
            let [p, q] = uses[e].as_slice() else {
                return Err(Error::InvalidInput(format!("a {name} goes on an edge between two faces")).at(body.edges[e].eval_mid()));
            };
            // A loop that runs along the edge has its face on the left.
            sides.push((e, if p.3 != along { [p.0, q.0] } else { [q.0, p.0] }));
        }
        let tags = |s: usize| -> Vec<FaceTag> {
            let mut list: Vec<FaceTag> = sides.iter().map(|x| body.faces[x.1[s]].tag).collect();
            list.sort_unstable();
            list.dedup();
            list
        };
        let (left, right) = (tags(0), tags(1));
        let only = |a: &[FaceTag], b: &[FaceTag]| a.iter().find(|t| !b.contains(t)).copied();
        let left_first = match (only(&left, &right), only(&right, &left)) {
            (Some(a), Some(b)) => a < b,
            (Some(_), None) => true,
            (None, Some(_)) => false,
            (None, None) => {
                let mut up = Vec3::ZERO;
                for &(e, [l, r]) in &sides {
                    let edge = &body.edges[e];
                    let p = edge.eval_mid();
                    let run = edge.curve.derivative((edge.t0 + edge.t1) / 2.0).normalized();
                    // Square to the edge along a face, on its own side of it.
                    let into = |f: usize| {
                        let back = uses[e].iter().find(|u| u.0 == f).is_some_and(|u| u.3);
                        body.faces[f].outward_normal(p).cross(if back { -run } else { run })
                    };
                    up += (into(l) - into(r)) * edge.curve.eval(edge.t0).dist(edge.curve.eval(edge.t1)).max(edge.curve.eval(edge.t0).dist(p));
                }
                let size = up.norm().max(1e-300);
                match [up.z, up.y, up.x].into_iter().find(|d| d.abs() > 1e-6 * size) {
                    Some(d) => d > 0.0,
                    None => return Err(Error::InvalidInput(format!("a {name} with two {two} can't tell this edge's two sides apart, by the names of its faces or by where they run")).at(body.edges[start].eval_mid())),
                }
            }
        };
        let here = turned.iter().filter(|t| sides.iter().any(|s| s.0 == **t)).count();
        turns_used += here;
        let s = usize::from(left_first == (here > 0));
        out.extend(sides.iter().map(|x| (x.0, x.1[s])));
    }
    if turns_used < turned.len() {
        let stray = turned.iter().copied().find(|t| !out.contains_key(t));
        let why = Error::InvalidInput(format!("an edge picked to go the other way round isn't one this {name} is on"));
        return Err(match stray {
            Some(e) if e < body.edges.len() => why.at(body.edges[e].eval_mid()),
            _ => why,
        });
    }
    let mut list: Vec<(usize, usize)> = out.into_iter().collect();
    list.sort_unstable();
    Ok(list)
}

/// Bevels edges with a distance of its own along the face on either side.
pub fn chamfer_two(body: &Body, edges: &[usize], by: &TwoDistances, options: BlendOptions, feature: u32) -> Result<Body> {
    body.needs_solid("a chamfer")?;
    for d in [by.first, by.second] {
        if !(d.is_finite() && d >= MIN_FEATURE) {
            return Err(Error::InvalidInput(format!("chamfer distance {d} is too small")));
        }
    }
    let firsts: Firsts = first_faces(body, edges, &by.turned)?.into_iter().collect();
    if by.first == by.second {
        return chamfer_with(body, edges, by.first, options, feature);
    }
    let kind = Kind::Bevel(by.first, by.second);
    let made = |selected: &[usize], asked: &[usize]| -> Result<Body> {
        let go = |body: &Body, selected: &[usize], asked: &[usize], firsts: &Firsts| match stopping_there(body, selected, kind, firsts, options, feature) {
            Some(done) => Ok(done),
            None => exact_then_fitted(body, selected, asked, kind, firsts, Fit::Plain, feature),
        };
        let inward = going_in_at_opposites(body, selected);
        if inward.is_empty() {
            return go(body, selected, asked, &firsts);
        }
        // Where one that goes in meets one that sticks out, those that go in come first, and the others run on to what that
        // leaves there, each the way round it was to go.
        let first: Vec<usize> = propagate_tangents(body, &inward)?.into_iter().filter(|e| selected.contains(e)).collect();
        let done = go(body, &first, &first, &firsts)?;
        let (uses, new_uses) = (body.edge_uses(), done.edge_uses());
        let (mut rest, mut firsts_left) = (Vec::new(), Firsts::default());
        for &e in selected.iter().filter(|e| !first.contains(e)) {
            let pieces = same_edges_in(body, &[e], &done);
            let side = firsts.get(&e).map(|f| body.faces[*f].tag).ok_or_else(|| Error::Internal("a chamfer's edge without a first side".into()))?;
            if pieces.is_empty() {
                return Err(Error::InvalidInput("a chamfer of these distances doesn't fit: the ones on the edges that go in come first, and leave nothing of this edge".into()).at(body.edges[e].eval_mid()));
            }
            // Two faces of one name can't say which is which.
            if uses[e].iter().filter(|u| body.faces[u.0].tag == side).count() != 1 {
                return Err(Error::Unsupported("a chamfer with two distances can't tell this edge's sides apart once the edges that go in are done. Do them one after the other".into()).at(body.edges[e].eval_mid()));
            }
            for g in pieces {
                let face = new_uses[g].iter().map(|u| u.0).find(|f| done.faces[*f].tag == side).ok_or_else(|| Error::Internal("an edge found again without its first side".into()))?;
                if firsts_left.insert(g, face).is_none() {
                    rest.push(g);
                }
            }
        }
        if rest.is_empty() {
            return Ok(done);
        }
        rest.sort_unstable();
        opposites_apart(&done, &rest, "a chamfer with two distances")?;
        go(&done, &rest, &rest, &firsts_left)
    };
    if let Some(all) = over_slight_kinks(body, edges, options) {
        if let Ok(done) = made(&propagate_tangents(body, &all)?, &all) {
            return Ok(done);
        }
    }
    let selected = if options.propagate { propagate_tangents(body, edges)? } else { edges.to_vec() };
    made(&selected, edges)
}

/// A fillet whose section isn't one circle's arc: with a radius for either side, or a conic's, or both.
#[derive(Clone, Debug, PartialEq)]
pub struct FilletShape {
    /// The radius on the first side of each edge, as `first_faces` says which that is, and on the other. On either side the
    /// fillet touches the face where a plain one of that radius would.
    pub first: f64,
    pub second: f64,
    /// Edges whose chains go the other way round.
    pub turned: Vec<usize>,
    /// The section as a conic: how far of the way its middle is from the line between its two ends to where its tangents
    /// meet, between 0 and 1. Half is a parabola, less an ellipse and more a hyperbola.
    pub rho: Option<f64>,
    /// The section as curved at its ends as the faces are there, in place of a conic, which leaves flat faces with a jump: from 0,
    /// flattest, to 0.999, sharpest.
    pub curvature: Option<f64>,
    /// Whether a corner where all the edges are rounded is filled with one surface that runs smoothly into every fillet, which stop
    /// a little further back for it. Without, it's a ball's, or for any but plain fillets refused.
    pub smooth_corners: bool,
}

/// Rounds edges with a section other than one circle's arc. These are fitted surfaces on every edge.
pub fn fillet_shaped(body: &Body, edges: &[usize], shape: &FilletShape, options: BlendOptions, feature: u32) -> Result<Body> {
    shaped(body, edges, shape, options, true, feature)
}

/// The same without the second try for a refused one, as `fillet_once` is.
pub(crate) fn fillet_shaped_once(body: &Body, edges: &[usize], shape: &FilletShape, options: BlendOptions, feature: u32) -> Result<Body> {
    shaped(body, edges, shape, options, false, feature)
}

fn shaped(body: &Body, edges: &[usize], shape: &FilletShape, options: BlendOptions, again: bool, feature: u32) -> Result<Body> {
    body.needs_solid("a fillet")?;
    for r in [shape.first, shape.second] {
        if !(r.is_finite() && r >= MIN_FEATURE) {
            return Err(Error::InvalidInput(format!("fillet radius {r} is too small")));
        }
    }
    if let Some(rho) = shape.rho.filter(|rho| !(0.05..=0.95).contains(rho)) {
        return Err(Error::InvalidInput(format!("a fillet's rho has to be from 0.05, nearly flat, to 0.95, nearly sharp, and this is {rho}")));
    }
    if let Some(m) = shape.curvature.filter(|m| !(0.0..=0.999).contains(m)) {
        return Err(Error::InvalidInput(format!("a fillet's curvature has a magnitude from 0, flattest, to 0.999, sharpest, and this is {m}")));
    }
    if shape.rho.is_some() && shape.curvature.is_some() {
        return Err(Error::InvalidInput("a fillet's section is a conic, by its rho, or matches the curvature of its faces, not both".into()));
    }
    if shape.first == shape.second && shape.rho.is_none() && shape.curvature.is_none() && !shape.smooth_corners {
        let plain = if again { fillet_with } else { fillet_once };
        return plain(body, edges, shape.first, options, feature);
    }
    let one = shape.first == shape.second;
    let firsts: Firsts = if one { Firsts::default() } else { first_sides(body, edges, &shape.turned, "fillet", "radii")?.into_iter().collect() };
    if edges.is_empty() {
        return Ok(body.clone());
    }
    let selected = propagate_tangents(body, edges)?;
    if let (false, Some(e)) = (options.propagate, selected.iter().find(|e| !edges.contains(e))) {
        return Err(Error::Unsupported("a fillet with two radii, a conic one, or one with smooth corners only goes along whole smooth chains of edges, so it has to follow tangent neighbours".into()).at(body.edges[*e].eval_mid()));
    }
    let kind = Kind::Shaped(shape.first, shape.second, match (shape.rho, shape.curvature) {
        (_, Some(m)) => Bulge::Curved(m),
        (Some(rho), _) => Bulge::Conic(rho),
        _ => Bulge::Round,
    }, shape.smooth_corners);
    if !shape.smooth_corners {
        opposites_apart(body, &selected, "a fillet with two radii, or a conic one,")?;
    }
    crate::rolling::blend(body, edges, kind, &firsts, feature).or_else(|why| {
        if let Ok(done) = crate::rolling::blend_round_slight_corners(body, edges, kind, &firsts, feature) {
            return Ok(done);
        }
        if !again || !beside_free_form(body, edges) {
            return Err(why);
        }
        crate::rolling::blend_afresh(body, edges, kind, &firsts, feature).map_err(|_| why)
    })
}

/// The concave ones of these edges that meet a convex one of them at a vertex.
fn going_in_at_opposites(body: &Body, selected: &[usize]) -> Vec<usize> {
    let uses = body.edge_uses();
    let ends = |e: usize| [body.edges[e].v0, body.edges[e].v1];
    let way: Vec<(usize, bool)> = selected.iter().filter_map(|&e| Some((e, edge_is_convex(body, &uses, e)?))).collect();
    way.iter().filter(|(e, convex)| !convex && way.iter().any(|(g, out)| *out && ends(*g).iter().any(|v| ends(*e).contains(v)))).map(|x| x.0).collect()
}

/// Refuses a convex edge and a concave one that meet at a vertex, for what this is.
fn opposites_apart(body: &Body, selected: &[usize], what: &str) -> Result<()> {
    let uses = body.edge_uses();
    let mut at: HashMap<usize, bool> = HashMap::default();
    for &e in selected {
        let Some(convex) = edge_is_convex(body, &uses, e) else { continue };
        for v in [body.edges[e].v0, body.edges[e].v1] {
            if *at.entry(v).or_insert(convex) != convex {
                return Err(Error::Unsupported(format!("{what} where an edge that sticks out meets one that goes in, at one corner, isn't available yet. Do them one after the other")).at(body.vertices[v]));
            }
        }
    }
    Ok(())
}

/// Corners of four or more edges where convex blends meet concave ones, which have their own surface. If every edge there is
/// blended, that's all; otherwise they run out along the others.
fn opposite_corners(body: &Body, selected: &[usize], kind: Kind, feature: u32) -> Option<Result<Body>> {
    if !crate::rolling::opposites_meet(body, selected) {
        return None;
    }
    Some(crate::rolling::blend_running_out(body, selected, kind, feature).unwrap_or_else(|| crate::rolling::blend(body, selected, kind, &Firsts::default(), feature)))
}

fn same_curve(a: &Curve, b: &Curve) -> bool {
    match (a, b) {
        (Curve::Line { origin, dir }, Curve::Line { origin: o, dir: d }) => {
            let g = *o - *origin;
            dir.cross(*d).norm() < 1e-9 && (g - *dir * g.dot(*dir)).norm() <= TOL
        }
        (Curve::Circle { frame: f, radius: r }, Curve::Circle { frame: g, radius: s }) => {
            (r - s).abs() <= TOL && f.origin.dist(g.origin) <= TOL && f.z.cross(g.z).norm() < 1e-9
        }
        _ => false,
    }
}

/// Groups selected edges into runs and adds the rest of each logical edge: a circle
/// is split at seams, and picking one piece of a rim means picking the whole rim.
fn build_runs(body: &Body, selected: &[usize]) -> Result<Vec<Run>> {
    let uses = body.edge_uses();
    let size = body.rough_aabb().diagonal();
    let faces_of = |e: usize| -> Result<[usize; 2]> {
        match uses[e].as_slice() {
            [a, b] => Ok([a.0, b.0]),
            _ => Err(Error::InvalidBody(vec![format!("edge {e} is not used by two faces")])),
        }
    };
    let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for (i, e) in body.edges.iter().enumerate() {
        at_vertex[e.v0].push(i);
        at_vertex[e.v1].push(i);
    }
    // Whether edge `f` continues edge `e`: same curve, between the same two surfaces.
    let continues = |e: usize, f: usize| -> bool {
        let (a, b) = (&body.edges[e], &body.edges[f]);
        if !same_curve(&a.curve, &b.curve) {
            return false;
        }
        let (Ok(fa), Ok(fb)) = (faces_of(e), faces_of(f)) else {
            return false;
        };
        let surf = |i: usize| &body.faces[i].surface;
        let same = |x: usize, y: usize| coincident(surf(x), surf(y), size).is_some();
        // Where steps of one height meet at a corner, a convex edge and a concave one are in line, between the same planes.
        ((same(fa[0], fb[0]) && same(fa[1], fb[1])) || (same(fa[0], fb[1]) && same(fa[1], fb[0]))) && edge_is_convex(body, &uses, e) == edge_is_convex(body, &uses, f)
    };

    let mut done = vec![false; body.edges.len()];
    let mut runs = Vec::new();
    for &start in selected {
        if start >= body.edges.len() {
            return Err(Error::InvalidInput(format!("there is no edge {start}")));
        }
        if done[start] {
            continue;
        }
        let e = &body.edges[start];
        if !matches!(e.curve, Curve::Line { .. } | Curve::Circle { .. }) {
            return Err(Error::Unsupported("fillets and chamfers work on straight and circular edges only".into()));
        }
        done[start] = true;
        let mut members = vec![start];
        let (mut t0, mut t1, mut v0, mut v1) = (e.t0, e.t1, e.v0, e.v1);
        // Grow in both directions along the curve.
        for forward in [true, false] {
            let mut guard = 0;
            loop {
                guard += 1;
                if guard > 64 {
                    break;
                }
                let v = if forward { v1 } else { v0 };
                let next = at_vertex[v].iter().copied().find(|&f| !done[f] && continues(start, f));
                let Some(f) = next else {
                    break;
                };
                let g = &body.edges[f];
                done[f] = true;
                members.push(f);
                let span = g.t1 - g.t0;
                let far = if g.v0 == v { g.v1 } else { g.v0 };
                if forward {
                    t1 += span;
                    v1 = far;
                } else {
                    t0 -= span;
                    v0 = far;
                }
            }
        }
        let closed = v0 == v1;
        runs.push(Run { curve: e.curve.clone(), t0, t1, v0, v1, closed, faces: faces_of(start)?, members, caps: [None; 2] });
    }
    Ok(runs)
}

/// Maps between 3D and the cross-section plane of a run.
struct Section {
    /// Sweep direction is `frame.z`. In 2D, x and y map to `frame.x` and `frame.y` for
    /// a straight run, or to radius and height about `frame.z` for a circular one.
    frame: Frame,
    circular: bool,
    /// Station of the cross-section where the corner was measured.
    station: f64,
}

impl Section {
    /// 3D point of a 2D section point at a station (distance or angle along the run).
    fn lift(&self, q: Vec2, station: f64) -> Vec3 {
        if self.circular {
            let (s, c) = station.sine_cosine();
            self.frame.origin + (self.frame.x * c + self.frame.y * s) * q.x + self.frame.z * q.y
        } else {
            self.frame.to_world(v3(q.x, q.y, station))
        }
    }

    fn project(&self, p: Vec3) -> Vec2 {
        let l = self.frame.to_local(p);
        if self.circular {
            v2(l.x.hypotenuse(l.y), l.z)
        } else {
            v2(l.x, l.y)
        }
    }

    /// 2D form of a 3D direction at the measuring station.
    fn project_dir(&self, d: Vec3) -> Vec2 {
        if self.circular {
            let (s, c) = self.station.sine_cosine();
            let r = self.frame.x * c + self.frame.y * s;
            v2(d.dot(r), d.dot(self.frame.z))
        } else {
            v2(d.dot(self.frame.x), d.dot(self.frame.y))
        }
    }
}

fn section_of(run: &Run, size: f64) -> Result<Section> {
    match &run.curve {
        Curve::Line { origin, dir } => {
            let frame = Frame::new(*origin + *dir * run.t0, *dir, dir.any_perpendicular());
            Ok(Section { frame, circular: false, station: (run.t1 - run.t0) / 2.0 })
        }
        Curve::Circle { frame, .. } => {
            let _ = size;
            Ok(Section { frame: *frame, circular: true, station: (run.t0 + run.t1) / 2.0 })
        }
        _ => Err(Error::Unsupported("only straight and circular edges".into())),
    }
}

/// How a face appears in the cross-section, or an error if it can't be swept.
fn trace_of(surface: &Surface, section: &Section, size: f64) -> Result<Trace> {
    let f = &section.frame;
    let unsupported =
        || Error::Unsupported(format!("this edge lies on a {} that doesn't sweep along the edge", surface.name()));
    let parallel = |a: Vec3, b: Vec3| a.cross(b).norm() * size.max(1.0) <= 1e-5;
    let on_axis = |q: Vec3| {
        let d = q - f.origin;
        (d - f.z * d.dot(f.z)).norm() <= 1e-5
    };
    if matches!(surface, Surface::Extruded { .. } | Surface::Revolved { .. } | Surface::Free { .. }) {
        return Err(Error::Unsupported("fillets and chamfers on spline faces aren't available yet: their exact shape isn't a spline, and this kernel gives an exact answer or none".into()));
    }
    if section.circular {
        match *surface {
            Surface::Extruded { .. } | Surface::Revolved { .. } | Surface::Free { .. } => unreachable!(),
            Surface::Plane(p) => {
                if parallel(p.z, f.z) {
                    Ok(Trace::Line)
                } else {
                    Err(unsupported())
                }
            }
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                if parallel(frame.z, f.z) && on_axis(frame.origin) {
                    Ok(Trace::Line)
                } else {
                    Err(unsupported())
                }
            }
            Surface::Sphere { frame, radius } => {
                if on_axis(frame.origin) {
                    Ok(Trace::Arc { centre: section.project(frame.origin), radius })
                } else {
                    Err(unsupported())
                }
            }
            Surface::Torus { frame, major, minor } => {
                if parallel(frame.z, f.z) && on_axis(frame.origin) {
                    Ok(Trace::Arc { centre: v2(major, (frame.origin - f.origin).dot(f.z)), radius: minor })
                } else {
                    Err(unsupported())
                }
            }
        }
    } else {
        match *surface {
            Surface::Plane(_) => Ok(Trace::Line),
            Surface::Cylinder { frame, radius } => {
                if parallel(frame.z, f.z) {
                    Ok(Trace::Arc { centre: section.project(frame.origin), radius })
                } else {
                    Err(unsupported())
                }
            }
            _ => Err(unsupported()),
        }
    }
}

/// Cross-section geometry of one run.
struct Corner {
    p: Vec2,
    sides: [Side; 2],
    convex: bool,
    /// One side's wall is too short for the ball, which takes this blend through its far edge instead.
    through_edge: bool,
}

fn corner_of(body: &Body, run: &Run, section: &Section, size: f64) -> Result<Corner> {
    let station = section.station;
    let (p3, tangent) = if section.circular {
        let t = station;
        (run.curve.eval(t), run.curve.derivative(t).normalized())
    } else {
        let t = run.t0 + station;
        (run.curve.eval(t), run.curve.derivative(t))
    };
    // Coedge direction on each face tells which side of the edge the face lies on.
    let edge = run.members[0];
    let mut sides = Vec::with_capacity(2);
    for &f in &run.faces {
        let face = &body.faces[f];
        let reversed = face
            .loops
            .iter()
            .flatten()
            .find(|c| c.edge == edge)
            .map(|c| c.reversed)
            .ok_or_else(|| Error::Internal("edge is missing from its own face".into()))?;
        let n3 = face.outward_normal(p3);
        let dir = if reversed { -tangent } else { tangent };
        let into3 = n3.cross(dir);
        sides.push(Side {
            trace: trace_of(&face.surface, section, size)?,
            into: section.project_dir(into3).normalized(),
            normal: section.project_dir(n3).normalized(),
            face: f,
            cut: 0.0,
        });
    }
    let sides = [sides[0], sides[1]];
    let cross = sides[0].normal.cross(sides[1].normal).abs();
    if cross < 1e-6 {
        return Err(Error::InvalidInput(
            "this edge is smooth: its two faces are already tangent, so there is no corner to blend".into(),
        ));
    }
    // Convex if going into one face takes you below the other.
    let convex = sides[1].into.dot(sides[0].normal) < 0.0;
    Ok(Corner { p: section.project(p3), sides, convex, through_edge: false })
}

/// The swept profile for a corner, and the points used to judge its reach.
fn profile_of(corner: &Corner, kind: Kind, circular: bool, far: [Option<Vec2>; 2]) -> Result<(Profile, Vec<Vec2>)> {
    let p = corner.p;
    let [a, b] = corner.sides;
    match kind {
        Kind::Fillet(r) => {
            let (c, t1, t2) = fillet_circle(p, &a, &b, r, corner.convex)?;
            let (c, t1, t2) = match far {
                [None, Some(e)] => {
                    let (c, t) = circle_through(p, &a, e, r, corner.convex, c)?;
                    (c, t, e)
                }
                [Some(e), None] => {
                    let (c, t) = circle_through(p, &b, e, r, corner.convex, c)?;
                    (c, e, t)
                }
                _ => (c, t1, t2),
            };
            let arc_ccw = (t1 - c).cross(t2 - c) > 0.0;
            if circular && c.x < -TOL {
                if far != [None, None] {
                    return Err(Error::InvalidInput(format!("a fillet of radius {r} going through the far edge of its wall crosses this edge's axis")));
                }
                return clipped_at_axis(p, &a, &b, c, r, t1, t2);
            }
            let mut path = PathBuilder::new(p);
            path = match a.trace {
                Trace::Line => path.line_to(t1),
                Trace::Arc { centre, .. } => path.arc_to(t1, centre, (p - centre).cross(t1 - centre) > 0.0),
            };
            path = path.arc_to(t2, c, arc_ccw);
            path = match b.trace {
                Trace::Line => path.line_to(p),
                Trace::Arc { centre, .. } => path.arc_to(p, centre, (t2 - centre).cross(p - centre) > 0.0),
            };
            let mid = c + (((t1 - c) + (t2 - c)).normalized()) * r;
            Ok((Profile::new(path.close()), vec![p, t1, t2, mid]))
        }
        Kind::Shaped(..) => Err(Error::Internal("a shaped fillet on the exact route".into())),
        Kind::Chamfer(_) | Kind::Ramp(_) | Kind::Bevel(..) => {
            let walk = |side: &Side| -> Vec2 {
                let d = side.cut;
                match side.trace {
                    Trace::Line => p + side.into * d,
                    Trace::Arc { centre, radius } => {
                        let angle = d / radius;
                        let u = p - centre;
                        // Turn the way `into` points.
                        let sign = if u.cross(side.into) > 0.0 { 1.0 } else { -1.0 };
                        let (s, co) = (angle * sign).sine_cosine();
                        centre + v2(u.x * co - u.y * s, u.x * s + u.y * co)
                    }
                }
            };
            let (t1, t2) = (far[0].unwrap_or_else(|| walk(&a)), far[1].unwrap_or_else(|| walk(&b)));
            let mut path = PathBuilder::new(p);
            path = match a.trace {
                Trace::Line => path.line_to(t1),
                Trace::Arc { centre, .. } => path.arc_to(t1, centre, (p - centre).cross(t1 - centre) > 0.0),
            };
            path = path.line_to(t2);
            path = match b.trace {
                Trace::Line => path.line_to(p),
                Trace::Arc { centre, .. } => path.arc_to(p, centre, (t2 - centre).cross(p - centre) > 0.0),
            };
            Ok((Profile::new(path.close()), vec![p, t1, t2]))
        }
    }
}

/// A fillet's section where the wall on side `s` ends at `e`, before the ball touches it, and gives way: the ball's own, as if
/// the wall went on, as far as the face beyond the wall, which runs along `next` from `e` and is carried on to it.
fn profile_past(corner: &Corner, circular: bool, r: f64, s: usize, e: Vec2, next: Vec2) -> Result<(Profile, Vec<Vec2>)> {
    let p = corner.p;
    let [a, b] = corner.sides;
    let (c, t1, t2) = fillet_circle(p, &a, &b, r, corner.convex)?;
    if circular && c.x < -TOL {
        return Err(Error::InvalidInput(format!("a fillet of radius {r} that moves the far edge of its wall crosses this edge's axis")));
    }
    let turn = (t1 - c).cross(t2 - c);
    // Where the face beyond, carried on, meets the arc.
    let d = next.normalized();
    let m = (e - c).dot(d);
    let left = m * m - ((e - c).dot(e - c) - r * r);
    let on_arc = |q: Vec2| (t1 - c).cross(q - c) * turn > 0.0 && (q - c).cross(t2 - c) * turn > 0.0;
    let x = (left > 0.0)
        .then(|| [-m - left.sqrt(), -m + left.sqrt()].map(|k| e + d * k))
        .and_then(|both| both.into_iter().filter(|q| on_arc(*q)).min_by(|u, v| u.dist(e).total_cmp(&v.dist(e))))
        .filter(|x| x.dist(e) > MIN_FEATURE)
        .ok_or_else(|| Error::InvalidInput(format!("a fillet of radius {r} is wider than a face beside this edge, and the next face, carried on, doesn't meet it")))?;
    let along = |path: PathBuilder, side: &Side, from: Vec2, to: Vec2| match side.trace {
        Trace::Line => path.line_to(to),
        Trace::Arc { centre, .. } => path.arc_to(to, centre, (from - centre).cross(to - centre) > 0.0),
    };
    let path = PathBuilder::new(p);
    let path = if s == 1 {
        along(path, &a, p, t1).arc_to(x, c, turn > 0.0).line_to(e)
    } else {
        along(path, &a, p, e).line_to(x).arc_to(t2, c, turn > 0.0)
    };
    let last = if s == 1 { e } else { t2 };
    let path = along(path, &b, last, p);
    let points = if s == 1 { vec![p, t1, e, x] } else { vec![p, e, t2, x] };
    Ok((Profile::new(path.close()), points))
}

/// A chamfer's section where the wall on side `s` ends at `e`, short of where the bevel from `t1` to `t2` would meet it, and gives
/// way: the bevel as if the wall went on, as far as the face beyond the wall, carried on along `next` from `e`.
/// With `behind`, what's added also takes in that much of the material behind the wall, which changes nothing it's joined to: where
/// the side of the face it stands on runs tangent into the wall, it would end in a knife's edge there otherwise.
fn bevel_past(corner: &Corner, t1: Vec2, t2: Vec2, s: usize, e: Vec2, next: Vec2, behind: f64) -> Result<(Profile, Vec<Vec2>)> {
    let p = corner.p;
    let [a, b] = corner.sides;
    let along = t2 - t1;
    let cross = next.cross(along);
    let x = (cross.abs() > 1e-9 * along.norm() * next.norm())
        .then(|| e + next * ((t1 - e).cross(along) / cross))
        .filter(|x| x.dist(e) > MIN_FEATURE && (*x - t1).dot(along) > MIN_FEATURE * along.norm() && (t2 - *x).dot(along) > MIN_FEATURE * along.norm())
        .ok_or_else(|| Error::InvalidInput("the chamfer is wider than a face beside this edge, and the next face, carried on, doesn't meet it".into()))?;
    let run = |path: PathBuilder, side: &Side, from: Vec2, to: Vec2| match side.trace {
        Trace::Line => path.line_to(to),
        Trace::Arc { centre, .. } => path.arc_to(to, centre, (from - centre).cross(to - centre) > 0.0),
    };
    let points = if s == 1 { vec![p, t1, e, x] } else { vec![p, e, t2, x] };
    if behind > 0.0 {
        let (back, stands) = (corner.sides[s].normal * -behind, if s == 1 { &a } else { &b });
        let t = if s == 1 { t1 } else { t2 };
        // Without a corner where it goes straight on, so that the wall's edges aren't on the added piece as well.
        let straight = |u: Vec2, v: Vec2| u.normalized().cross(v.normalized()).abs() < 1e-12;
        let from_behind = matches!(stands.trace, Trace::Line) && straight(back, t - p);
        let mut path = run(PathBuilder::new(if from_behind { p + back } else { p }), stands, p, t).line_to(x);
        if !straight(back, e - x) {
            path = path.line_to(e);
        }
        path = path.line_to(e + back).line_to(p + back);
        if !from_behind {
            path = path.line_to(p);
        }
        return Ok((Profile::new(path.close()), points));
    }
    let path = PathBuilder::new(p);
    let (path, last) = if s == 1 {
        (run(path, &a, p, t1).line_to(x).line_to(e), e)
    } else {
        (run(path, &a, p, e).line_to(x).line_to(t2), t2)
    };
    Ok((Profile::new(run(path, &b, last, p).close()), points))
}

/// What fills in along an edge, kept to what's over the flat face it stands on. Where it ends at a slant, on a wall it meets at a
/// flat angle, its toe goes on far past the end of its edge, and the face can end before that: then it ends in the plane of the
/// face past that one's rim. `foot` is on the edge.
#[allow(clippy::too_many_arguments)]
fn kept_over(body: &Body, index: &Index, mut tool: Body, stands_on: &[usize], foot: Vec3, height: f64, name: &str, feature: u32) -> Result<Body> {
    const LOOKS: usize = 8;
    let Some(&first) = stands_on.first() else { return Ok(tool) };
    let Surface::Plane(floor) = body.faces[first].surface else { return Ok(tool) };
    let up = body.faces[first].outward_normal(foot);
    let size = index.bounds.diagonal();
    // The furthest of it on the face's plane that has nothing under it.
    let hangs = |tool: &Body| -> Option<Vec3> {
        let points = tool.edges.iter().flat_map(|e| (0..=LOOKS).map(|k| e.curve.eval(e.t0 + (e.t1 - e.t0) * k as f64 / LOOKS as f64)));
        points
            .filter(|p| (*p - floor.origin).dot(floor.z).abs() < TOL)
            .filter(|p| stands_on.iter().all(|f| index.locate_on_face(*f, *p, 2.0 * TOL) == FaceLoc::Outside))
            .filter(|p| index.locate_in_body(*p - up * (1e-3 * size.min(1.0))) == BodyLoc::Outside)
            .max_by(|a, b| a.dist(foot).total_cmp(&b.dist(foot)))
    };
    // A face has only so many sides to run off.
    for _ in 0..4 {
        let Some(at) = hangs(&tool) else { return Ok(tool) };
        let uses = body.edge_uses();
        let plane = stands_on.iter().flat_map(|f| body.faces[*f].loops.iter().flatten()).find_map(|c| {
            let e = &body.edges[c.edge];
            let other = uses[c.edge].iter().map(|u| u.0).find(|f| !stands_on.contains(f))?;
            let Surface::Plane(plane) = body.faces[other].surface else { return None };
            let out = body.faces[other].outward_normal(e.eval_mid());
            let (from, to) = ((foot - plane.origin).dot(out), (at - plane.origin).dot(out));
            if !(from < -TOL && to > TOL) || edge_is_convex(body, &uses, c.edge) != Some(true) {
                return None;
            }
            // Where the way there goes over the rim.
            let over = foot + (at - foot) * (from / (from - to));
            (e.curve.closest(over, e.t0, e.t1).1 < 10.0 * TOL).then_some(plane)
        });
        let cut = match plane {
            Some(plane) => half_space(&plane, foot, foot, 4.0 * size + 4.0 * tool.aabb().diagonal(), feature)?,
            None => crate::thicken::thicken(body, stands_on, height, feature)?,
        };
        tool = boolean_with(&tool, &cut, BoolOp::Intersect, Checks::Interim)?;
    }
    match hangs(&tool) {
        None => Ok(tool),
        Some(at) => Err(Error::Unsupported(format!("a {name} that runs off the face it stands on past the end of its edge")).at(at)),
    }
}

/// The planes past the edges where a face beside a run ends within `limit` of it, each with a point on the side of the face. The
/// ball's contacts that are on the face, `standing`, have to be there too, all of them: past a slot, say, the round goes on.
#[allow(clippy::too_many_arguments)]
fn planes_past(body: &Body, run: &Run, section: &Section, corner: &Corner, s: usize, wall: &[usize], limit: f64, standing: &[Vec3]) -> Result<Vec<(Frame, Vec3)>> {
    const LOOKS: usize = 32;
    let mut out: Vec<(Frame, Vec3)> = Vec::new();
    for c in wall.iter().flat_map(|f| body.faces[*f].loops.iter().flatten()).filter(|c| !run.members.contains(&c.edge)) {
        let e = &body.edges[c.edge];
        let close = (0..=LOOKS).map(|k| e.curve.eval(e.t0 + (e.t1 - e.t0) * k as f64 / LOOKS as f64)).find(|p| {
            along_trace(&corner.sides[s], corner.p, section.project(*p)).is_some_and(|d| d > MIN_FEATURE && d < limit - TOL)
        });
        let Some(at) = close else { continue };
        for face in body.faces.iter().enumerate().filter(|(f, x)| !wall.contains(f) && x.loops.iter().flatten().any(|x| x.edge == c.edge)).map(|x| x.1) {
            let Surface::Plane(plane) = face.surface else {
                return Err(Error::Unsupported(format!("a face that ends part of the way along a fillet can only give way to a flat face, and this is a {}", face.surface.name())).at(at));
            };
            let height = |p: Vec3| (p - plane.origin).dot(plane.z);
            let Some(keep) = standing.iter().copied().max_by(|a, b| height(*a).abs().total_cmp(&height(*b).abs())) else {
                return Err(Error::Unsupported("the ball never touches this face, so its edges can't give way".into()).at(at));
            };
            let side = height(keep).signum();
            let foot = section.lift(corner.p, section.station);
            if standing.iter().any(|p| height(*p) * side < -TOL) || height(foot) * side < -TOL {
                return Err(Error::Unsupported("a face that ends part of the way along a fillet can only give way where it's all on one side of the next face".into()).at(at));
            }
            if !out.iter().any(|(q, _)| q.z.cross(plane.z).norm() < 1e-12 && height(q.origin).abs() < TOL) {
                out.push((plane, keep));
            }
        }
    }
    Ok(out)
}

/// Which way the face past a wall's far edge runs in the section, where that's straight and the same all along.
fn next_face_trace(body: &Body, run: &Run, section: &Section, wall: &[usize], e: Vec2, stations: &[f64], size: f64) -> Result<Vec2> {
    let mut found: Option<Vec2> = None;
    for st in stations {
        let at = section.lift(e, *st);
        let next = body.faces.iter().enumerate().find(|(f, face)| {
            !wall.contains(f) && !run.faces.contains(f) && face.loops.iter().flatten().any(|c| {
                let edge = &body.edges[c.edge];
                edge.curve.could_be_within(at, edge.t0, edge.t1, 1e-7) && edge.curve.closest(at, edge.t0, edge.t1).1 < 1e-7
                    && body.faces.iter().enumerate().any(|(g, w)| wall.contains(&g) && w.loops.iter().flatten().any(|x| x.edge == c.edge))
            })
        });
        let straight = next.filter(|(_, face)| matches!(trace_of(&face.surface, section, size), Ok(Trace::Line)));
        let Some((_, face)) = straight else {
            return Err(Error::Unsupported("the edge past a wall lower than the blend can only move where the next face runs straight out from it, all along the edge".into()).at(at));
        };
        // Its normal at a station is in that station's own plane.
        let base = section.lift(e, *st);
        let n = face.surface.normal(at);
        let n = section.project(base + n) - e;
        let way = v2(-n.y, n.x).normalized();
        match found {
            None => found = Some(way),
            Some(w) if w.cross(way).abs() < 1e-9 => {}
            Some(_) => return Err(Error::Unsupported("the edge past a wall lower than the blend can only move where there's one face beyond it".into()).at(at)),
        }
    }
    found.ok_or_else(|| Error::Internal("a wall's far edge with no stations".into()))
}

/// The face past a wall's far edge `e`, where a flat or straight wall runs on into it smoothly and it's round in the section all
/// along the run, as the wall's side for the ball to stand on, and the faces it's made of: a tip's round past the flat sides
/// of an ear. Nobody sees an edge there, so the ball rolls on over it.
#[allow(clippy::too_many_arguments)]
fn smooth_next(body: &Body, run: &Run, section: &Section, wall_side: &Side, wall: &[usize], e: Vec2, stations: &[f64], size: f64) -> Option<(Side, Vec<usize>)> {
    if !matches!(wall_side.trace, Trace::Line) {
        return None;
    }
    let mut found: Option<(Trace, Vec<usize>)> = None;
    for st in stations {
        let at = section.lift(e, *st);
        let (f, face) = body.faces.iter().enumerate().find(|(f, face)| {
            !wall.contains(f) && !run.faces.contains(f) && face.loops.iter().flatten().any(|c| {
                let edge = &body.edges[c.edge];
                edge.curve.could_be_within(at, edge.t0, edge.t1, 1e-7) && edge.curve.closest(at, edge.t0, edge.t1).1 < 1e-7
                    && wall.iter().any(|w| body.faces[*w].loops.iter().flatten().any(|x| x.edge == c.edge))
            })
        })?;
        let trace @ Trace::Arc { centre, radius } = trace_of(&face.surface, section, size).ok()? else { return None };
        if face.outward_normal(at).cross(body.faces[wall_side.face].outward_normal(at)).norm() > 1e-6 || face.outward_normal(at).dot(body.faces[wall_side.face].outward_normal(at)) < 0.0 {
            return None;
        }
        match &mut found {
            None => found = Some((trace, vec![f])),
            Some((Trace::Arc { centre: c, radius: r }, faces)) if c.dist(centre) < TOL && (*r - radius).abs() < TOL => {
                if !faces.contains(&f) {
                    faces.push(f);
                }
            }
            _ => return None,
        }
    }
    found.map(|(trace, faces)| (Side { trace, ..*wall_side }, faces))
}

/// A fillet's section where the ball rolls on over a smooth edge at `e` on side `s` and touches the round face past it, `next`.
fn profile_onto(corner: &Corner, circular: bool, r: f64, s: usize, e: Vec2, next: &Side) -> Result<(Profile, Vec<Vec2>)> {
    let p = corner.p;
    let mut sides = corner.sides;
    sides[s] = *next;
    let (c, t1, t2) = fillet_circle(p, &sides[0], &sides[1], r, corner.convex)?;
    if circular && c.x < -TOL {
        return Err(Error::InvalidInput(format!("a fillet of radius {r} that rolls on over a smooth edge crosses this edge's axis")));
    }
    let Trace::Arc { centre, .. } = next.trace else { return Err(Error::Internal("a round face without a round section".into())) };
    let touch = if s == 1 { t2 } else { t1 };
    if (touch - e).dot(next.into) <= MIN_FEATURE {
        return Err(Error::InvalidInput(format!("a fillet of radius {r} touches neither the wall beside this edge nor the round face past it")));
    }
    let along = |path: PathBuilder, side: &Side, from: Vec2, to: Vec2| match side.trace {
        Trace::Line => path.line_to(to),
        Trace::Arc { centre, .. } => path.arc_to(to, centre, (from - centre).cross(to - centre) > 0.0),
    };
    let round = |path: PathBuilder, from: Vec2, to: Vec2| path.arc_to(to, centre, (from - centre).cross(to - centre) > 0.0);
    let turn = (t1 - c).cross(t2 - c) > 0.0;
    let path = PathBuilder::new(p);
    let path = if s == 1 {
        round(along(path, &corner.sides[0], p, t1).arc_to(t2, c, turn), t2, e).line_to(p)
    } else {
        along(round(path.line_to(e), e, t1).arc_to(t2, c, turn), &corner.sides[1], t2, p)
    };
    let mid = c + (((t1 - c) + (t2 - c)).normalized()) * r;
    Ok((Profile::new(path.close()), vec![p, t1, t2, mid, e]))
}

/// The section of a circular blend whose radius exceeds the rim's. The rolling ball's
/// centre lies across the axis, and a revolved section can't cross its axis, so the section
/// stops there: from the corner along one trace to the axis, up the axis to where the arc
/// reaches it, then along the arc to the other contact. The arc sweeps out a lemon.
fn clipped_at_axis(p: Vec2, a: &Side, b: &Side, c: Vec2, r: f64, t1: Vec2, t2: Vec2) -> Result<(Profile, Vec<Vec2>)> {
    // Which trace runs through the axis? It must be straight to be swept this way.
    let (first, far, near) = if t1.x < t2.x { (a, t1, t2) } else { (b, t2, t1) };
    if !matches!(first.trace, Trace::Line) {
        return Err(Error::Unsupported(
            "a blend larger than its rim is only supported where one face is flat across the rim".into(),
        ));
    }
    if first.into.x >= -1e-12 {
        return Err(Error::InvalidInput(format!("a fillet of radius {r} does not fit this corner")));
    }
    let on_trace = p + first.into * (-p.x / first.into.x);
    let on_trace = v2(0.0, on_trace.y);
    // Where the arc meets the axis, on the side the arc actually runs.
    let h = (r * r - c.x * c.x).sqrt();
    let candidates = [v2(0.0, c.y + h), v2(0.0, c.y - h)];
    let toward = (far - c) + (near - c);
    let on_arc =
        if (candidates[0] - c).dot(toward) >= (candidates[1] - c).dot(toward) { candidates[0] } else { candidates[1] };
    let other = if std::ptr::eq(first, a) { b } else { a };
    let arc_ccw = (on_arc - c).cross(near - c) > 0.0;
    let mut path = PathBuilder::new(p).line_to(on_trace);
    if on_trace.dist(on_arc) > MIN_FEATURE {
        path = path.line_to(on_arc);
    }
    path = path.arc_to(near, c, arc_ccw);
    path = match other.trace {
        Trace::Line => path.line_to(p),
        Trace::Arc { centre, .. } => path.arc_to(p, centre, (near - centre).cross(p - centre) > 0.0),
    };
    // Contacts in the same order as the corner's sides.
    let contacts = if std::ptr::eq(first, a) { [on_trace, near] } else { [near, on_trace] };
    Ok((Profile::new(path.close()), vec![p, contacts[0], contacts[1], on_arc]))
}

/// The circle of radius `r` tangent to both traces: the ball rolling along the edge.
/// It sits inside the material on a convex corner, and outside on a concave one.
fn fillet_circle(p: Vec2, a: &Side, b: &Side, r: f64, convex: bool) -> Result<(Vec2, Vec2, Vec2)> {
    let side = if convex { -1.0 } else { 1.0 };
    // Each trace's offset curve, as a line or a circle.
    enum Off {
        Line { q: Vec2, d: Vec2 },
        Circle { c: Vec2, r: f64 },
    }
    let offset = |s: &Side| -> Option<Off> {
        match s.trace {
            Trace::Line => Some(Off::Line { q: p + s.normal * (side * r), d: s.into }),
            Trace::Arc { centre, radius } => {
                // The normal points away from the arc's centre on a convex surface.
                let bulging = s.normal.dot(p - centre) > 0.0;
                let new = if bulging { radius + side * r } else { radius - side * r };
                (new > TOL).then_some(Off::Circle { c: centre, r: new })
            }
        }
    };
    let too_big = || Error::InvalidInput(format!("a fillet of radius {r} does not fit this corner"));
    let (oa, ob) = (offset(a).ok_or_else(too_big)?, offset(b).ok_or_else(too_big)?);
    let line_circle = |q: Vec2, d: Vec2, c: Vec2, rr: f64| -> Vec<Vec2> {
        let foot = q + d * (c - q).dot(d);
        let dist = foot.dist(c);
        if dist > rr + TOL {
            return Vec::new();
        }
        let h = (rr * rr - dist * dist).max(0.0).sqrt();
        vec![foot + d * h, foot - d * h]
    };
    let solutions: Vec<Vec2> = match (&oa, &ob) {
        (Off::Line { q, d }, Off::Line { q: q2, d: d2 }) => {
            let det = d.cross(*d2);
            if det.abs() < 1e-12 {
                Vec::new()
            } else {
                vec![*q + *d * ((*q2 - *q).cross(*d2) / det)]
            }
        }
        (Off::Line { q, d }, Off::Circle { c, r: rr }) | (Off::Circle { c, r: rr }, Off::Line { q, d }) => {
            line_circle(*q, *d, *c, *rr)
        }
        (Off::Circle { c, r: rr }, Off::Circle { c: c2, r: rs }) => {
            let dist = c.dist(*c2);
            if dist > rr + rs + TOL || dist < (rr - rs).abs() - TOL || dist < 1e-12 {
                Vec::new()
            } else {
                let u = (*c2 - *c) / dist;
                let x = (dist * dist + rr * rr - rs * rs) / (2.0 * dist);
                let h = (rr * rr - x * x).max(0.0).sqrt();
                let w = v2(-u.y, u.x);
                vec![*c + u * x + w * h, *c + u * x - w * h]
            }
        }
    };
    let contact = |s: &Side, c: Vec2| -> Vec2 {
        match s.trace {
            Trace::Line => p + s.into * (c - p).dot(s.into),
            Trace::Arc { centre, radius } => centre + (c - centre).normalized() * radius,
        }
    };
    // The right solution is near the corner, with both contacts ahead along the faces.
    let mut best: Option<(f64, Vec2, Vec2, Vec2)> = None;
    for c in solutions {
        let (t1, t2) = (contact(a, c), contact(b, c));
        let ahead = (t1 - p).dot(a.into) > 0.0 && (t2 - p).dot(b.into) > 0.0;
        let score = c.dist(p);
        if ahead && best.is_none_or(|x| score < x.0) {
            best = Some((score, c, t1, t2));
        }
    }
    let (_, c, t1, t2) = best.ok_or_else(too_big)?;
    Ok((c, t1, t2))
}

/// The circle of radius `r` tangent to one trace and through a point, for a wall too short for the ball to touch: the ball
/// rides on the wall's far edge instead. Of the two, it's the one nearer where the ball would have been. Gives its center,
/// and where it touches.
fn circle_through(p: Vec2, s: &Side, e: Vec2, r: f64, convex: bool, usual: Vec2) -> Result<(Vec2, Vec2)> {
    let side = if convex { -1.0 } else { 1.0 };
    let too_big = || Error::InvalidInput(format!("a fillet of radius {r} doesn't fit between its face and the far edge of its wall"));
    let centers: Vec<Vec2> = match s.trace {
        Trace::Line => {
            let (q, d) = (p + s.normal * (side * r), s.into);
            let foot = q + d * (e - q).dot(d);
            let off = foot.dist(e);
            if off > r + TOL {
                return Err(too_big());
            }
            let h = (r * r - off * off).max(0.0).sqrt();
            vec![foot + d * h, foot - d * h]
        }
        Trace::Arc { centre, radius } => {
            let bulging = s.normal.dot(p - centre) > 0.0;
            let around = if bulging { radius + side * r } else { radius - side * r };
            let dist = centre.dist(e);
            if around <= TOL || dist < 1e-12 || dist > around + r + TOL || dist < (around - r).abs() - TOL {
                return Err(too_big());
            }
            let u = (e - centre) / dist;
            let x = (dist * dist + around * around - r * r) / (2.0 * dist);
            let h = (around * around - x * x).max(0.0).sqrt();
            let w = v2(-u.y, u.x);
            vec![centre + u * x + w * h, centre + u * x - w * h]
        }
    };
    let touching = |c: Vec2| -> Vec2 {
        match s.trace {
            Trace::Line => p + s.into * (c - p).dot(s.into),
            Trace::Arc { centre, radius } => centre + (c - centre).normalized() * radius,
        }
    };
    let c = centers.into_iter().filter(|c| (touching(*c) - p).dot(s.into) > 0.0).min_by(|x, y| x.dist(usual).total_cmp(&y.dist(usual))).ok_or_else(too_big)?;
    Ok((c, touching(c)))
}

/// Where along a run to look: between its ends, since those are shared with whatever is there.
fn stations_of(run: &Run, section: &Section) -> Vec<f64> {
    let (from, to) = if section.circular { (run.t0, run.t1) } else { (0.0, run.t1 - run.t0) };
    [0.01, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 0.99].iter().map(|k| from + (to - from) * k).collect()
}

/// The stretch of a run where a contact lands on its face, if it runs off only near the ends, found to well within what
/// matters. Gives where it starts and stops, in the same terms as the stations.
fn on_face_span(stations: &[f64], clear: f64, landed: impl Fn(f64) -> bool) -> Option<(f64, f64)> {
    let (lo, hi) = (*stations.first()?, *stations.last()?);
    let first = stations.iter().position(|st| landed(*st))?;
    let last = stations.iter().rposition(|st| landed(*st))?;
    if first >= last || (first..=last).any(|i| !landed(stations[i])) {
        return None;
    }
    let settle = |mut off: f64, mut on: f64| -> f64 {
        for _ in 0..40 {
            let m = (off + on) / 2.0;
            if landed(m) {
                on = m;
            } else {
                off = m;
            }
        }
        on
    };
    let a = if first == 0 { lo } else { settle(stations[first - 1], stations[first]) + clear };
    let b = if last + 1 == stations.len() { hi } else { settle(stations[last + 1], stations[last]) - clear };
    (b > a).then_some((a, b))
}

/// How far along a side's trace from the corner a point is, if it's on the trace at all.
fn along_trace(s: &Side, p: Vec2, q: Vec2) -> Option<f64> {
    match s.trace {
        Trace::Line => {
            let d = q - p;
            (d.cross(s.into).abs() < 1e-6).then(|| d.dot(s.into))
        }
        Trace::Arc { centre, radius } => {
            if (q.dist(centre) - radius).abs() > 1e-6 {
                return None;
            }
            let (u, w) = (p - centre, q - centre);
            let sense = if u.cross(s.into) > 0.0 { 1.0 } else { -1.0 };
            let turn = (u.cross(w) * sense).atan2(u.dot(w));
            Some(turn * radius)
        }
    }
}

/// The faces along one side of a run: a rim's wall can be two halves.
fn faces_along(body: &Body, run: &Run, side: &Side, size: f64) -> Vec<usize> {
    let uses = body.edge_uses();
    let mut out = vec![side.face];
    for &m in &run.members {
        for u in &uses[m] {
            if !out.contains(&u.0) && coincident(&body.faces[u.0].surface, &body.faces[side.face].surface, size).is_some() {
                out.push(u.0);
            }
        }
    }
    out
}

/// The far edge of a side's faces, if they're too short for what's asked of them all along this run: the nearest edge
/// that's one point in section, on the trace before the contact, and that's there at every station.
#[allow(clippy::too_many_arguments)]
fn far_edge_of(body: &Body, run: &Run, section: &Section, s: &Side, faces: &[usize], p: Vec2, contact: Vec2, stations: &[f64]) -> Option<Vec2> {
    let limit = along_trace(s, p, contact)?;
    let mut found: Vec<(f64, Vec2)> = Vec::new();
    // Not the seams between those faces, which are inside the wall.
    let around: Vec<usize> = {
        let all: Vec<usize> = faces.iter().flat_map(|f| body.faces[*f].loops.iter().flatten()).map(|c| c.edge).collect();
        all.iter().copied().filter(|e| !run.members.contains(e) && all.iter().filter(|x| *x == e).count() == 1).collect()
    };
    for &edge in &around {
        let e = &body.edges[edge];
        let q = section.project(e.curve.eval(e.t0));
        let one_point = [0.25, 0.5, 0.75, 1.0].iter().all(|k| section.project(e.curve.eval(e.t0 + (e.t1 - e.t0) * k)).dist(q) < 1e-7);
        if !one_point {
            continue;
        }
        let Some(d) = along_trace(s, p, q) else {
            continue;
        };
        if d > MIN_FEATURE && d < limit - TOL {
            found.push((d, q));
        }
    }
    found.sort_by(|a, b| a.0.total_cmp(&b.0));
    // All along, on that same line: a window in the wall has edges like this too, for part of the way.
    let there = |q: Vec2, st: f64| -> bool {
        let at = section.lift(q, st);
        around.iter().map(|e| &body.edges[*e]).any(|e| e.curve.closest(at, e.t0, e.t1).1 < 1e-7)
    };
    found.into_iter().map(|x| x.1).find(|q| stations.iter().all(|st| there(*q, *st)))
}

/// The faces that carry a side's faces on past the edge at `e` in the section on the same surface, as where a round wall comes
/// in two pieces.
fn same_wall_past(body: &Body, section: &Section, faces: &[usize], e: Vec2, size: f64) -> Vec<usize> {
    let uses = body.edge_uses();
    let mut out: Vec<usize> = Vec::new();
    for c in faces.iter().flat_map(|f| body.faces[*f].loops.iter().flatten()) {
        if section.project(body.edges[c.edge].eval_mid()).dist(e) > 1e-7 {
            continue;
        }
        for u in &uses[c.edge] {
            if !faces.contains(&u.0) && !out.contains(&u.0) && coincident(&body.faces[u.0].surface, &body.faces[faces[0]].surface, size).is_some() {
                out.push(u.0);
            }
        }
    }
    out
}

/// Region centre for probing what lies past the end of an edge.
fn centroid(points: &[Vec2]) -> Vec2 {
    let mut c = Vec2::default();
    for &q in points {
        c += q;
    }
    c / points.len() as f64
}

/// Decides how a tool should finish at vertex `v`, going in direction `dir`.
#[allow(clippy::too_many_arguments)]
fn end_condition(
    body: &Body,
    index: &Index,
    run: &Run,
    runs: &[Run],
    section: &Section,
    points: &[Vec2],
    convex: bool,
    v: usize,
    dir: Vec3,
    station: f64,
    square_on_curves: bool,
    standing: Option<&Standing>,
    meeting: bool,
) -> Result<End> {
    if v == NO_VERTEX {
        return Ok(End::Flush);
    }
    if let Some((_, on)) = standing.and_then(|s| s.meets.iter().find(|m| m.0 == v)) {
        return Ok(End::Extend(*on));
    }
    let reach_section = points.iter().flat_map(|a| points.iter().map(move |b| a.dist(*b))).fold(0.0, f64::max);
    let margin = (reach_section * 0.05).max(1e-3);

    // Continuing smoothly into another blended edge: both tools meet at this section.
    let vertex = body.vertices[v];
    for other in runs {
        if std::ptr::eq(other, run) || (other.v0 != v && other.v1 != v) {
            continue;
        }
        let (t, sign) = if other.v0 == v { (other.t0, 1.0) } else { (other.t1, -1.0) };
        let away = other.curve.derivative(t).normalized() * sign;
        if away.dot(dir) > 1.0 - 1e-9 {
            return Ok(End::Flush);
        }
    }

    // What lies just past the end of the edge, in the middle of the section?
    let c = centroid(points);
    let step = (reach_section * 0.02).max(1e-3);
    let probe = if section.circular {
        let radius = c.x.max(1e-6);
        let sense = if (station - run.t0).abs() < (station - run.t1).abs() { -1.0 } else { 1.0 };
        section.lift(c, station + sense * step / radius)
    } else {
        section.lift(c, station) + dir * step
    };
    let harmless = match index.locate_in_body(probe) {
        BodyLoc::Inside => !convex,
        BodyLoc::Outside => convex,
        BodyLoc::OnFace(_) => false,
    };

    // The faces that bound the edge's end, other than the two it runs between.
    let mut blockers: Vec<usize> = Vec::new();
    for (f, face) in body.faces.iter().enumerate() {
        if run.faces.contains(&f) {
            continue;
        }
        let touches = face.loops.iter().flatten().any(|c| body.start_vertex(*c) == v);
        if touches {
            blockers.push(f);
        }
    }
    let size = index.bounds.diagonal();
    // A face on the same surface as one the edge runs between, like the other half of a boss's side, is no wall.
    blockers.retain(|f| !run.faces.iter().any(|g| coincident(&body.faces[*f].surface, &body.faces[*g].surface, size).is_some()));
    blockers.dedup_by(|a, b| coincident(&body.faces[*a].surface, &body.faces[*b].surface, size).is_some());

    // Whether the edge carries on smoothly into one that isn't being blended, as with propagation turned off: stopping square
    // at the end of the edge is what that asks for.
    let carries_on = body.edges.iter().enumerate().any(|(g, e)| {
        if run.members.contains(&g) || (e.v0 != v && e.v1 != v) {
            return false;
        }
        let away = if e.v0 == v { e.curve.derivative(e.t0) } else { -e.curve.derivative(e.t1) };
        away.normalized().dot(dir) > 1.0 - 1e-6
    });

    let plane_of = |f: usize| match body.faces[f].surface {
        Surface::Plane(frame) => Some(frame),
        _ => None,
    };
    if let (Some(standing), [only]) = (standing, blockers.as_slice()) {
        if plane_of(*only).is_none() && !carries_on && !section.circular {
            // Past all that stands there.
            let (a, b) = (standing.room.min, standing.room.max);
            let past = (0..8).map(|i| (v3(if i & 1 == 0 { a.x } else { b.x }, if i & 2 == 0 { a.y } else { b.y }, if i & 4 == 0 { a.z } else { b.z }) - vertex).dot(dir)).fold(0.0, f64::max);
            return Ok(End::Extend(past + reach_section + margin));
        }
    }
    if harmless {
        // Far enough to clear the end face across the whole section.
        let mut ext = reach_section * 1.5;
        if let [only] = blockers.as_slice() {
            if let Some(plane) = plane_of(*only) {
                let denom = dir.dot(plane.z);
                if denom.abs() > 1e-6 {
                    ext = points
                        .iter()
                        .map(|&q| (vertex - section.lift(q, station)).dot(plane.z) / denom)
                        .fold(0.0, f64::max);
                }
            }
        }
        return Ok(End::Extend(ext + margin));
    }
    if let [only] = blockers.as_slice() {
        if let Some(plane) = plane_of(*only) {
            if plane.z.cross(dir).norm() > 1e-6 {
                // The edge itself is all on one side of a wall it ends at. The section's middle isn't always: a blend that's wide
                // for how long its edge is can have it past a slanted wall all along.
                let on_edge = section.lift(points[0], section.station);
                // Kept on the middle's side, it would go on past the wall without the edge. `blend_meeting` makes those.
                let keeps = |on_edge: Vec3| {
                    let side = |p: Vec3| (p - plane.origin).dot(plane.z);
                    if !meeting && side(section.lift(c, section.station)) * side(on_edge) < 0.0 {
                        return Err(Error::NearDegenerate(PAST_ITS_WALL.into()));
                    }
                    Ok(on_edge)
                };
                // At a flat angle it's a long way until all of it is past the wall.
                let reach = {
                    let usual = reach_section * 3.0 + margin;
                    let wide = points.iter().map(|q| (*q - points[0]).norm()).fold(0.0, f64::max);
                    let slant = plane.z.dot(dir).abs().max(1e-6);
                    if meeting { usual.max((1.1 * wide / slant).min(4.0 * index.bounds.diagonal())) } else { usual }
                };
                // An oblique wall that another blend runs along from here: the two meet in a mitre, not on each other's walls,
                // which would leave a notch between them. Two straight ones stop square, and what's between them is made of
                // both going on. Where one goes round a circle, the fitted route cuts them by each other.
                let square_on = plane.z.cross(dir).norm() < 1e-6;
                let others: Vec<&Run> = runs.iter().filter(|other| !std::ptr::eq(*other, run) && !other.closed && (other.v0 == v || other.v1 == v)).collect();
                if let (false, [other], 3) = (square_on, others.as_slice(), body.edges.iter().filter(|e| e.v0 == v || e.v1 == v).count()) {
                    let uses = body.edge_uses();
                    if edge_is_convex(body, &uses, other.members[0]) == Some(convex) {
                        if matches!((&run.curve, &other.curve), (Curve::Line { .. }, Curve::Line { .. })) {
                            // Round a corner sharper than a right angle there's more of each past its square end, up to the
                            // other's wall, where only its own height counts.
                            let inward = keeps(on_edge)?;
                            let side = |p: Vec3| (p - plane.origin).dot(plane.z) * (inward - plane.origin).dot(plane.z).signum();
                            if points.iter().all(|&q| side(section.lift(q, station)) >= -TOL) {
                                return Ok(End::Clip { plane, keep: inward, reach, back: 0.0 });
                            }
                            return Ok(End::Flush);
                        }
                        return Err(Error::Unsupported(format!("{IN_LINE}, at ({:.4}, {:.4}, {:.4}), has another blend along it, at a slant", vertex.x, vertex.y, vertex.z)));
                    }
                }
                // Otherwise the tool has to end along it, not square across. Which side of it to keep is the side the
                // middle of the run is on. Right at the end, the section can already be on the other side of a slanted wall.
                let Curve::Circle { radius, .. } = run.curve else {
                    let inward = keeps(on_edge)?;
                    return Ok(End::Clip { plane, keep: inward, reach, back: 0.0 });
                };
                // Round a circle, though, the middle of a run that goes most of the way round, from one wall of a rib to the
                // other, say, is on the other side of either wall. The edge's circle meets the wall's plane here and at most
                // once more: where it's at a signed distance a + b cos t + c sin t, it's at that distance 0 at angles
                // phi +- w. Back from here as far as the other one, it's on the side to keep. A wall the circle only touches,
                // as where a web runs tangent into a boss, it never crosses.
                let sense = if v == run.v1 { 1.0 } else { -1.0 };
                let other = other_crossing(&section.frame, radius, &plane, station, sense);
                if other.is_none() && (carries_on || !convex) {
                    // Going on round past where it only touches the wall would cut into what's behind it, or fill in beside it,
                    // on the same side of the wall as before.
                    return Ok(End::Flush);
                }
                let back = other.unwrap_or(TAU).min(run.t1 - run.t0) / 2.0;
                let keep = section.lift(v2(radius, 0.0), station - sense * back);
                // Where trimming starts, all of the section has to be on that side, or the trim would notch the tool there.
                let side = |p: Vec3| (p - plane.origin).dot(plane.z);
                let on = side(keep).signum();
                if points.iter().any(|&q| side(section.lift(q, station - sense * back)) * on <= 0.0) {
                    // A wall nearly in line with the edge, as at a slight kink, can't be what a blend ends on. One that takes
                    // material away can stop square there, as it does coming the other way, unless another blend goes on from there.
                    if square_on_curves && convex && others.is_empty() {
                        return Ok(End::Flush);
                    }
                    return Err(Error::Unsupported(format!("{IN_LINE}, at ({:.4}, {:.4}, {:.4}), crosses the blend's way before the edge gets there", vertex.x, vertex.y, vertex.z)));
                }
                // Going on round far enough would bring the tool back to the side it came from, past where this trim acts.
                let reach = other.map_or(reach, |o| reach.min(0.9 * (TAU - o) * radius));
                return Ok(End::Clip { plane, keep, reach, back });
            }
        }
    }
    // One curved wall across the end: a swept tool can't follow it, and stopping square would leave a step. The fitted route
    // cuts its blend by the wall itself. Where more than one face is across it, as where a rib's slope comes down to the
    // plate, stopping square is what's wanted.
    if let [only] = blockers.as_slice() {
        if plane_of(*only).is_none() && !carries_on && !square_on_curves {
            return Err(Error::Unsupported(format!("a blend ending on a {} isn't something a swept tool can follow", body.faces[*only].surface.name())));
        }
    }
    Ok(End::Flush)
}

/// Where what fills in along two straight edges meets, at a corner `v` where both go in and stand on one flat face, for the one along
/// the first: the plane they meet in, and the plane square to the other edge past which nothing of the first is needed beyond that.
/// Each is run on up to the other's wall. That's right as long as the other is there and thicker all the way, but where the other's
/// edge is short, the first one's toe goes on past the end of that and stands alone. None where it isn't that long.
///
/// Two rounds of one radius over one plane have axes that cross, so they meet in the plane halfway between them. Where the walls don't
/// lean alike they start up their walls at different heights, and beside the corner a little of the higher one shows past that plane.
fn meeting_of(body: &Body, kind: Kind, v: usize, one: (&Run, &[Vec2], &Corner, &Section), other: (&Run, &[Vec2], &Corner, &Section)) -> Option<(Frame, Option<Frame>)> {
    let shared = *one.0.faces.iter().find(|f| other.0.faces.contains(f))?;
    let Surface::Plane(_) = body.faces[shared].surface else { return None };
    let vertex = body.vertices[v];
    let up = body.faces[shared].outward_normal(vertex);
    // Which way the edge goes from here, which way over the face, how far that is, and how high up the wall.
    let measured = |(run, points, corner, section): (&Run, &[Vec2], &Corner, &Section)| -> Option<(Vec3, Vec3, f64, f64)> {
        let Curve::Line { dir, .. } = run.curve else { return None };
        let s = corner.sides.iter().position(|side| side.face == shared)?;
        if corner.through_edge || !matches!(body.faces[corner.sides[1 - s].face].surface, Surface::Plane(_)) {
            return None;
        }
        let at = |q: Vec2| section.lift(q, section.station) - section.lift(corner.p, section.station);
        let toe = at(points[s + 1]);
        Some((if run.v0 == v { dir } else { -dir }, toe.normalized(), toe.norm(), at(points[2 - s]).dot(up)))
    };
    let ((a, over_a, width_a, high_a), (b, over_b, width_b, high_b)) = (measured(one)?, measured(other)?);
    let sine = a.cross(b).norm();
    let length = |run: &Run| run.t1 - run.t0;
    if width_a.max(width_b) <= (length(one.0).min(length(other.0)) + TOL) * sine {
        return None;
    }
    // Where their toes cross.
    let on = a * ((width_b - width_a * over_a.dot(over_b)) / a.dot(over_b)) + over_a * width_a;
    let normal = match kind {
        Kind::Fillet(_) => (a - b).normalized(),
        _ => {
            let n = up.cross(on).normalized();
            if n.dot(a) > n.dot(b) { n } else { -n }
        }
    };
    let plane = Frame::new(vertex + on, normal, up);
    // How far over the face the higher one is at the height where the lower one ends.
    let (high, low, width) = if high_a > high_b { (high_a, high_b, width_a) } else { (high_b, high_a, width_b) };
    let beside = match kind {
        _ if high - low < TOL => return Some((plane, None)),
        Kind::Fillet(r) => width - (r * r - (r - low) * (r - low)).max(0.0).sqrt(),
        _ => width * (1.0 - low / high),
    };
    Some((plane, Some(Frame::new(vertex + b * (1.5 * beside / sine), b, up))))
}

/// How far back from angle `station`, going against `sense`, a circle meets a plane again that it meets at `station`: at a
/// signed distance a + b cos t + c sin t from the plane, it's on the plane at angles phi +- w. None if it only touches it.
fn other_crossing(circle: &Frame, radius: f64, plane: &Frame, station: f64, sense: f64) -> Option<f64> {
    let (a, b, c) = ((circle.origin - plane.origin).dot(plane.z), radius * circle.x.dot(plane.z), radius * circle.y.dot(plane.z));
    let m = b.hypotenuse(c);
    if m <= 1e-12 {
        return None;
    }
    let (phi, w) = (c.atan2(b), (-a / m).clamp(-1.0, 1.0).acos());
    [phi + w, phi - w].iter().map(|root| (sense * (station - root)).rem_euclid(TAU)).filter(|d| *d > 1e-6 && *d < TAU - 1e-6).reduce(f64::min)
}

/// Large box covering one side of a plane, around a region.
fn half_space(plane: &Frame, keep: Vec3, centre: Vec3, reach: f64, feature: u32) -> Result<Body> {
    let up = if (keep - plane.origin).dot(plane.z) >= 0.0 { plane.z } else { -plane.z };
    let f = Frame::new(plane.origin + plane.z * (centre - plane.origin).dot(plane.z) * 0.0, up, plane.x);
    let c = f.to_local(centre);
    let origin = f.to_world(v3(c.x - reach, c.y - reach, 0.0));
    box_solid(&Frame { origin, ..f }, 2.0 * reach, 2.0 * reach, reach, feature)
}

/// Where a tool that runs on past an end of its edge would reach over a gap to something else, as from one tooth to the next, the
/// ends that keep it in the gap. `None` where it reaches nothing. Refused where what it does there is all one piece, as below a gap's floor.
fn short_of_neighbours(body: &Body, index: &Index, run: &Run, section: &Section, points: &[Vec2], convex: bool, ends: [End; 2], tool: &Body) -> Result<Option<[End; 2]>> {
    if run.closed {
        return Ok(None);
    }
    let (radius, from, to) = match (section.circular, &run.curve) {
        (true, Curve::Circle { radius, .. }) => (*radius, run.t0, run.t1),
        (true, _) => return Ok(None),
        _ => (1.0, 0.0, run.t1 - run.t0),
    };
    // Whether anything is there at all but what the edge ends at.
    let near = |end: usize| -> bool {
        let past = ends[end].past();
        let v = if end == 0 { run.v0 } else { run.v1 };
        if past <= 0.0 || v == NO_VERTEX {
            return false;
        }
        let mut around = Aabb::EMPTY;
        for k in 0..=8 {
            let on = past / radius * k as f64 / 8.0;
            points.iter().for_each(|q| around.add(section.lift(*q, if end == 0 { from - on } else { to + on })));
        }
        let around = around.inflated(0.05 * past);
        body.faces.iter().enumerate().any(|(f, face)| !run.faces.contains(&f) && !face.loops.iter().flatten().any(|c| body.start_vertex(*c) == v) && body.face_aabb(f).overlaps(&around))
    };
    let look = [near(0), near(1)];
    if look == [false, false] {
        return Ok(None);
    }
    let Ok(does) = boolean_with(tool, body, if convex { BoolOp::Intersect } else { BoolOp::Subtract }, Checks::Interim) else { return Ok(None) };
    let pieces = does.solids();
    // Just beside the edge, on the side the tool acts on, going on past each end: how far on that side is come to again.
    let beside = points[0] + (points.iter().fold(Vec2::default(), |a, q| a + *q) * (1.0 / points.len() as f64) - points[0]) * 0.02;
    let there = |on: f64, end: usize| index.locate_in_body(section.lift(beside, if end == 0 { from - on } else { to + on })) == if convex { BodyLoc::Inside } else { BodyLoc::Outside };
    let again = |end: usize| -> Option<f64> {
        let past = ends[end].past() / radius;
        let mut left = false;
        (1..=64).map(|k| past * k as f64 / 64.0).find(|on| {
            let there = there(*on, end);
            left |= !there;
            left && there
        })
    };
    let middle = (from + to) / 2.0;
    let start = section.lift(Vec2::default(), 0.0);
    let station = |p: Vec3| {
        if section.circular {
            let l = section.frame.to_local(p);
            middle + wrap_pi(l.y.atan2(l.x) - middle)
        } else {
            (p - start).dot(section.frame.z)
        }
    };
    let mut kept = ends;
    let mut any = false;
    for end in (0..2).filter(|e| look[*e]) {
        // How far past the end each piece starts and stops.
        let spans: Vec<(f64, f64)> = pieces
            .iter()
            .map(|piece| {
                let at = piece.edges.iter().flat_map(|x| (0..=16).map(move |k| x.curve.eval(x.t0 + (x.t1 - x.t0) * k as f64 / 16.0)));
                at.map(|p| if end == 0 { from - station(p) } else { station(p) - to }).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)))
            })
            .collect();
        let beyond = spans.iter().map(|s| s.0).filter(|a| *a > 1e-6).fold(f64::INFINITY, f64::min);
        let own = spans.iter().filter(|s| s.0 <= 1e-6).map(|s| s.1).fold(0.0, f64::max);
        let joined = again(end).is_some_and(|on| on < own);
        if !joined && !beyond.is_finite() {
            continue;
        }
        if joined || (beyond - own) * radius < 2.0 * MIN_FEATURE {
            let at = section.lift(points[0], if end == 0 { from } else { to });
            return Err(Error::Unsupported("a blend that runs on past its end into what's next to it isn't something a swept tool can do".into()).at(at));
        }
        kept[end] = End::Extend((own + beyond) / 2.0 * radius);
        any = true;
    }
    Ok(any.then_some(kept))
}

/// Sweeps a profile along a run to make the tool solid.
fn sweep(profile: &Profile, run: &Run, section: &Section, ends: [End; 2], feature: u32) -> Result<Body> {
    let extension = |e: &End| match e {
        End::Flush => 0.0,
        End::Extend(x) => *x,
        End::Clip { reach, .. } => *reach,
    };
    let (e0, e1) = (extension(&ends[0]), extension(&ends[1]));
    let mut tool = if section.circular {
        let f = section.frame;
        if run.closed {
            revolve(profile, &f, TAU, feature)?
        } else {
            // Convert distance past each end into angle at the section's outer radius.
            let radius = match run.curve {
                Curve::Circle { radius, .. } => radius,
                _ => 1.0,
            };
            let (a0, a1) = (e0 / radius, e1 / radius);
            let start = run.t0 - a0;
            let sweep_angle = ((run.t1 + a1) - start).min(TAU - 1e-3);
            let (s, c) = start.sine_cosine();
            let x = f.x * c + f.y * s;
            let frame = Frame { origin: f.origin, x, y: f.z.cross(x), z: f.z };
            revolve(profile, &frame, sweep_angle, feature)?
        }
    } else {
        let length = run.t1 - run.t0;
        let f = section.frame;
        let frame = Frame { origin: f.origin - f.z * e0, ..f };
        extrude(profile, &frame, length + e0 + e1, feature)?
    };
    for (i, end) in ends.iter().enumerate() {
        let End::Clip { plane, keep, reach, back } = end else {
            continue;
        };
        // Big enough for all of the tool, however long its run.
        let big = reach * 4.0 + tool.aabb().diagonal() * 2.0;
        match run.curve {
            Curve::Circle { radius, .. } if section.circular && !run.closed => {
                // Only around this end: what's past the wall and within a wedge from `back` before the end to a little
                // past where the tool stops, short of the other end's.
                let left = TAU - (run.t1 - run.t0) - (e0 + e1) / radius;
                if left < 1e-6 {
                    return Err(Error::InvalidInput("the two ends of this blend meet each other going round".into()));
                }
                let (from, to) = if i == 0 { (run.t0 - e0 / radius - left / 4.0, run.t0 + back) } else { (run.t1 - back, run.t1 + e1 / radius + left / 4.0) };
                let far_side = *keep - plane.z * (2.0 * (*keep - plane.origin).dot(plane.z));
                let past = half_space(plane, far_side, *keep, big, feature)?;
                let around = wedge(&section.frame, from, to, radius + big, big, feature)?;
                let cutter = boolean_with(&around, &past, BoolOp::Intersect, Checks::Interim)?;
                tool = boolean_with(&tool, &cutter, BoolOp::Subtract, Checks::Interim)?;
            }
            _ => {
                let keep_side = half_space(plane, *keep, *keep, big, feature)?;
                tool = boolean_with(&tool, &keep_side, BoolOp::Intersect, Checks::Interim)?;
            }
        }
    }
    if !section.circular {
        for (cap, _) in run.caps.iter().zip(&ends).filter(|(_, end)| matches!(end, End::Flush)) {
            if let Some(plane) = cap {
                end_in(&mut tool, plane, section.frame.z)?;
            }
        }
    }
    Ok(tool)
}

/// Sets the end of a tool swept along `dir` that is nearest a plane into that plane, which is square to `dir` but for less than
/// 1e-6. Its corners go along `dir` onto it. Its round edges stay round: they'd be ellipses longer than wide by less than a
/// trillionth.
fn end_in(tool: &mut Body, plane: &Frame, dir: Vec3) -> Result<()> {
    let onto = |p: Vec3| p + dir * ((plane.origin - p).dot(plane.z) / dir.dot(plane.z));
    let end = tool.faces.iter().position(|f| match &f.surface {
        Surface::Plane(frame) => frame.z.cross(dir).norm() < 1e-9 && (frame.origin - plane.origin).dot(dir).abs() < 1e-5,
        _ => false,
    });
    let Some(end) = end else { return Err(Error::Internal("a blend's tool without a flat end".into())) };
    let rim: Vec<usize> = tool.faces[end].loops.iter().flatten().map(|c| c.edge).collect();
    let corners: Vec<usize> = rim.iter().flat_map(|e| [tool.edges[*e].v0, tool.edges[*e].v1]).collect();
    if let Surface::Plane(frame) = &mut tool.faces[end].surface {
        *frame = Frame::new(onto(frame.origin), if frame.z.dot(plane.z) > 0.0 { plane.z } else { -plane.z }, frame.x);
    }
    for v in &corners {
        tool.vertices[*v] = onto(tool.vertices[*v]);
    }
    for (i, edge) in tool.edges.iter_mut().enumerate() {
        if !corners.contains(&edge.v0) && !corners.contains(&edge.v1) {
            continue;
        }
        match &mut edge.curve {
            Curve::Line { origin, dir: along } => {
                let (a, b) = (tool.vertices[edge.v0], tool.vertices[edge.v1]);
                (*origin, *along) = (a, (b - a).normalized());
                (edge.t0, edge.t1) = (0.0, a.dist(b));
            }
            Curve::Circle { frame, .. } if rim.contains(&i) => {
                *frame = Frame::new(onto(frame.origin), if frame.z.dot(plane.z) > 0.0 { plane.z } else { -plane.z }, frame.x);
            }
            _ => return Err(Error::Unsupported("a tool of this section can't end in a plane given to it".into())),
        }
    }
    Ok(())
}

/// The part of space at angles `from` to `to` about `frame.z`, out to `radius` and `height` either side of `frame.origin`.
fn wedge(frame: &Frame, from: f64, to: f64, radius: f64, height: f64, feature: u32) -> Result<Body> {
    let n = ((to - from) / (PI / 8.0)).ceil().max(1.0) as usize;
    let step = (to - from) / n as f64;
    // Chords this far out stay outside `radius`.
    let r = radius / (step / 2.0).cos();
    let mut points = vec![v2(0.0, 0.0)];
    points.extend((0..=n).map(|k| {
        let (s, c) = (from + step * k as f64).sine_cosine();
        v2(r * c, r * s)
    }));
    let base = Frame { origin: frame.origin - frame.z * height, ..*frame };
    extrude(&Profile::new(Wire::polygon(&points)), &base, 2.0 * height, feature)
}

/// On a circular run, a trimmed end goes on round only as far as leaves room for the other end. Held back like that, it
/// still has to get past its wall all across the section, or it wouldn't end on the wall.
fn fit_ends(run: &Run, section: &Section, points: &[Vec2], mut ends: [End; 2]) -> Result<[End; 2]> {
    let Curve::Circle { radius, .. } = run.curve else {
        return Ok(ends);
    };
    let clips = ends.iter().filter(|e| matches!(e, End::Clip { .. })).count();
    if run.closed || !section.circular || clips == 0 {
        return Ok(ends);
    }
    let fixed: f64 = ends
        .iter()
        .map(|e| match e {
            End::Extend(x) => x / radius,
            _ => 0.0,
        })
        .sum();
    let share = (0.8 * (TAU - (run.t1 - run.t0)) - fixed) / clips as f64;
    for (i, end) in ends.iter_mut().enumerate() {
        let End::Clip { plane, keep, reach, .. } = end else {
            continue;
        };
        if *reach <= share * radius {
            continue;
        }
        *reach = share.max(0.0) * radius;
        let at = if i == 0 { run.t0 - *reach / radius } else { run.t1 + *reach / radius };
        let side = |p: Vec3| (p - plane.origin).dot(plane.z);
        let on = side(*keep);
        if points.iter().any(|&q| side(section.lift(q, at)) * on >= 0.0) {
            let corner = section.lift(points[0], if i == 0 { run.t0 } else { run.t1 });
            return Err(Error::InvalidInput(format!(
                "there isn't room for this blend to end on the wall at ({:.4}, {:.4}, {:.4}): it would run into its own other end",
                corner.x, corner.y, corner.z
            )));
        }
    }
    Ok(ends)
}

/// Records which faces a blend's tool stands in for, and which copy it's in. A neighbour merged across a
/// mirror plane has lost its copy step, so the one with the most specific steps says.
fn mark_source(tool: &mut Body, body: &Body, faces: &[usize]) {
    let origin = origin_between(body, faces);
    for f in &mut tool.faces {
        f.origin = origin.clone();
    }
}

fn origin_between(body: &Body, faces: &[usize]) -> FaceOrigin {
    let mut between: Vec<FaceTag> = faces.iter().map(|&f| body.faces[f].tag).collect();
    between.sort_unstable();
    between.dedup();
    let copies = faces.iter().map(|&f| &body.faces[f].origin.copies).max().cloned().unwrap_or_default();
    FaceOrigin { copies, between, also: Vec::new() }
}

/// `square_on_curves` stops a tool square at an end on a curved wall, where otherwise that's left to the fitted route.
fn blend(body: &Body, edges: &[usize], kind: Kind, firsts: &Firsts, feature: u32, square_on_curves: bool) -> Result<Body> {
    blend_along(body, build_runs(body, edges)?, kind, firsts, feature, square_on_curves)
}

fn blend_along(body: &Body, runs: Vec<Run>, kind: Kind, firsts: &Firsts, feature: u32, square_on_curves: bool) -> Result<Body> {
    blend_told(body, runs, kind, firsts, feature, square_on_curves, false, None, &Cell::new(false))
}

/// The same, told whether a wall too short for the ball gives way: see [`Overflow::Move`]. `kept` is as for `blend_runs`.
fn blend_told(body: &Body, runs: Vec<Run>, kind: Kind, firsts: &Firsts, feature: u32, square_on_curves: bool, gives_way: bool, standing: Option<&Standing>, kept: &Cell<bool>) -> Result<Body> {
    let working = Cell::new(None);
    blend_runs(body, runs, kind, firsts, feature, square_on_curves, gives_way, standing, false, kept, &working).map_err(|why| match working.get() {
        Some(p) => why.at(p),
        None => why,
    })
}

/// The exact route for what fills in along straight edges shorter than it's wide, where the usual one refuses: each ends on its own
/// side of a slanted wall, meets the one it joins where they're equally thick, and is kept to what's over the face it stands on.
fn blend_meeting(body: &Body, selected: &[usize], kind: Kind, firsts: &Firsts, feature: u32) -> Option<Body> {
    let runs = build_runs(body, selected).ok()?;
    let uses = body.edge_uses();
    let fills_in = |e: &usize| matches!(body.edges[*e].curve, Curve::Line { .. }) && edge_is_convex(body, &uses, *e) == Some(false);
    if !selected.iter().all(fills_in) {
        return None;
    }
    blend_runs(body, runs, kind, firsts, feature, false, false, None, true, &Cell::new(false), &Cell::new(None)).ok()
}

/// The same runs with each straight one that carries on into an arc told to end in the plane the arc's tool ends in. Both
/// stop square, which is the same plane if the line touches the arc's circle exactly. If it's a little off, as where the arc's
/// center was rounded, the two ends are too close to tell apart and not the same, and one can't be cut after the other. None
/// if there's no such place.
fn ending_on_arcs(runs: &[Run]) -> Option<Vec<Run>> {
    let mut out = runs.to_vec();
    let mut any = false;
    for run in out.iter_mut().filter(|r| !r.closed) {
        let Curve::Line { dir, .. } = run.curve else { continue };
        for (end, v) in [run.v0, run.v1].into_iter().enumerate() {
            let arc = runs.iter().filter(|r| !r.closed && v != NO_VERTEX && (r.v0 == v || r.v1 == v)).find_map(|r| match &r.curve {
                Curve::Circle { frame, .. } => Some((*frame, r.curve.eval(if r.v0 == v { r.t0 } else { r.t1 }), r.curve.derivative(if r.v0 == v { r.t0 } else { r.t1 }).normalized())),
                _ => None,
            });
            let Some((frame, at, along)) = arc else { continue };
            let off = along.cross(dir).norm();
            if off > 1e-12 && off < 1e-6 {
                run.caps[end] = Some(Frame::new(at, along, frame.z));
                any = true;
            }
        }
    }
    any.then_some(out)
}

/// `working` is a point on the edge being worked on, or the corner, while it's one of them alone, for a refusal to say
/// where it is. `kept` is set where a blend that takes material off is kept to what's over a face it runs off.
fn blend_runs(body: &Body, runs: Vec<Run>, kind: Kind, firsts: &Firsts, feature: u32, square_on_curves: bool, gives_way: bool, standing: Option<&Standing>, meeting: bool, kept: &Cell<bool>, working: &Cell<Option<Vec3>>) -> Result<Body> {
    if runs.is_empty() {
        return Ok(body.clone());
    }
    let index = Index::new(body);
    let size = index.bounds.diagonal();
    let wall_index = standing.map(|s| Index::new(&s.base));

    let mut cuts = Vec::new();
    let mut adds = Vec::new();
    // Where each of those is, to say so if it's the one that fails.
    let (mut cut_at, mut add_at): (Vec<Vec3>, Vec<Vec3>) = (Vec::new(), Vec::new());
    let mut corners: Vec<(usize, Vec<Vec2>, Corner, Section)> = Vec::new();
    // What each run's tool was made from, to make it again running further.
    let mut made: Vec<(Profile, [End; 2], f64)> = Vec::new();
    // For each run, at each of its stations, whether the ball has its faces to stand on there, so that the edge certainly
    // has to go. Where it runs off a face it may not, near the ends.
    let mut certain: Vec<Vec<bool>> = Vec::new();
    let name = kind.name();
    let middle = |run: &Run| run.curve.eval((run.t0 + run.t1) / 2.0);
    for (i, run) in runs.iter().enumerate() {
        working.set(Some(middle(run)));
        let section = section_of(run, size)?;
        let mut corner = corner_of(body, run, &section, size)?;
        for side in &mut corner.sides {
            side.cut = match kind {
                Kind::Fillet(_) | Kind::Shaped(..) => 0.0,
                Kind::Chamfer(d) | Kind::Ramp(d) => d,
                Kind::Bevel(first, second) => match firsts.get(&run.members[0]) {
                    Some(f) if *f == side.face => first,
                    Some(_) => second,
                    None => return Err(Error::Internal("a chamfer's edge without a first side".into())),
                },
            };
        }
        let (mut profile, mut points) = profile_of(&corner, kind, section.circular, [None, None])?;
        let stations = stations_of(run, &section);
        let mut along = [faces_along(body, run, &corner.sides[0], size), faces_along(body, run, &corner.sides[1], size)];
        // A wall too short for the ball all along the run: it rides on the wall's far edge.
        let far_of = |s: usize, along: &[usize]| -> Option<Vec2> {
            let q = points[s + 1];
            if stations.iter().any(|st| along.iter().any(|f| index.locate_on_face(*f, section.lift(q, *st), 2.0 * TOL) != FaceLoc::Outside)) {
                return None;
            }
            far_edge_of(body, run, &section, &corner.sides[s], along, corner.p, q, &stations)
        };
        let mut far = [None, None];
        for s in [0, 1] {
            far[s] = far_of(s, &along[s]);
            // Where the same surface goes on past that, the wall was only cut in two there, and it isn't its end.
            while let Some(e) = far[s] {
                let more = same_wall_past(body, &section, &along[s], e, size);
                if more.is_empty() {
                    break;
                }
                along[s].extend(more);
                far[s] = far_of(s, &along[s]);
            }
        }
        let landed = |s: usize, q: Vec2, st: f64| along[s].iter().any(|f| index.locate_on_face(*f, section.lift(q, st), 2.0 * TOL) != FaceLoc::Outside);
        if far[0].is_some() && far[1].is_some() {
            return Err(Error::InvalidInput(format!("a {name} of this size doesn't fit: both of the faces beside this edge are too short for it")));
        }
        let through_edge = far != [None, None];
        if through_edge && !matches!(kind, Kind::Chamfer(_)) {
            tried::either_way_differs();
        }
        if let (true, false, Kind::Bevel(..)) = (through_edge, gives_way, kind) {
            let s = usize::from(far[1].is_some());
            return Err(Error::InvalidInput(format!("a chamfer goes {} along a {} beside this edge that isn't that wide. With two distances both are kept, so it doesn't fit", corner.sides[s].cut, body.faces[corner.sides[s].face].surface.name())));
        }
        if let (true, true, Kind::Fillet(_) | Kind::Chamfer(_) | Kind::Bevel(..)) = (through_edge, gives_way || matches!(kind, Kind::Chamfer(_)), kind) {
            let s = usize::from(far[1].is_some());
            let e = far[s].unwrap_or(corner.p);
            let next = || next_face_trace(body, run, &section, &along[s], e, &stations, size);
            (profile, points) = match kind {
                Kind::Fillet(r) => match smooth_next(body, run, &section, &corner.sides[s], &along[s], e, &stations, size) {
                    Some((side, on)) => {
                        let (profile, points) = profile_onto(&corner, section.circular, r, s, e, &side)?;
                        if let Some(st) = stations.iter().find(|st| !on.iter().any(|f| index.locate_on_face(*f, section.lift(points[s + 1], **st), 2.0 * TOL) != FaceLoc::Outside)) {
                            return Err(Error::Unsupported("a ball that rolls on over a smooth edge runs off the face past it as well".into()).at(section.lift(points[s + 1], *st)));
                        }
                        (profile, points)
                    }
                    None => profile_past(&corner, section.circular, r, s, e, next()?)?,
                },
                _ => {
                    let back = corner.sides[s].normal * -1.0;
                    let within = |d: f64| stations.iter().all(|st| [0.1, 0.5, 0.9].iter().all(|k| index.locate_in_body(section.lift(corner.p + (e - corner.p) * *k + back * d, *st)) == BodyLoc::Inside));
                    let straight = matches!(corner.sides[s].trace, Trace::Line);
                    let behind = if corner.convex || !straight { 0.0 } else { [0.5, 0.2, 0.05].iter().map(|k| k * corner.p.dist(e)).find(|d| within(*d) && within(0.5 * d) && (!section.circular || (corner.p + back * *d).x > TOL)).unwrap_or(0.0) };
                    next().and_then(|next| bevel_past(&corner, points[1], points[2], s, e, next, behind)).map_err(|why| {
                        let why = match why {
                            Error::Unsupported(why) | Error::InvalidInput(why) => why,
                            other => return other,
                        };
                        let instead = if matches!(kind, Kind::Bevel(..)) { "" } else { ". One told to keep the wall's far edge is flatter and ends there" };
                        Error::InvalidInput(format!("a chamfer wider than the wall beside it is high can't keep its angle here: {why}{instead}"))
                    })?
                }
            };
        } else if through_edge {
            (profile, points) = profile_of(&corner, kind, section.circular, far)?;
        }
        corner.through_edge = through_edge;
        if section.circular && points.iter().any(|q| q.x < -TOL) {
            return Err(Error::InvalidInput("the blend crosses the axis of this circular edge".into()));
        }
        // Where an end can't be fitted to its wall, that's handled as a tool that couldn't be made: it can still stop short.
        let ends: Result<[End; 2]> = if run.closed {
            Ok([End::Flush, End::Flush])
        } else {
            let (d0, d1, s0, s1) = if section.circular {
                (-run.curve.derivative(run.t0).normalized(), run.curve.derivative(run.t1).normalized(), run.t0, run.t1)
            } else {
                let d = section.frame.z;
                (-d, d, 0.0, run.t1 - run.t0)
            };
            end_condition(body, &index, run, &runs, &section, &points, corner.convex, run.v0, d0, s0, square_on_curves, standing, meeting)
                .and_then(|e0| Ok([e0, end_condition(body, &index, run, &runs, &section, &points, corner.convex, run.v1, d1, s1, square_on_curves, standing, meeting)?]))
        };
        // An end the fitted route has to take, as one on a curved wall: all of this goes there.
        if let Err(Error::Unsupported(why)) = &ends {
            return Err(Error::Unsupported(why.clone()));
        }
        // Stopping short wouldn't put this right.
        if matches!(&ends, Err(Error::NearDegenerate(why)) if why == PAST_ITS_WALL) {
            return Err(Error::NearDegenerate(PAST_ITS_WALL.into()));
        }
        // Where a contact has nothing to land on, part of the way along, it's only wrong if the tool would then do damage:
        // cut into material beyond the wall, or stick out with nothing under it. Otherwise there's a hole there, say, and
        // the Boolean finishes the job.
        let mut hold_to: Vec<usize> = Vec::new();
        // Whether that's further from the run's ends than the ball reaches: nearer, the fitted route leaves it to the end's
        // cut too, which comes to the same as keeping it to the face.
        let mut rolls = false;
        let away = |st: f64| run.closed || { let p = section.lift(corner.p, st); [run.v0, run.v1].iter().all(|v| body.vertices.get(*v).is_none_or(|v| p.dist(*v) > 2.0 * size)) };
        for s in 0..2 {
            if far[s].is_some() {
                continue;
            }
            let q = points[s + 1];
            for st in &stations {
                if landed(s, q, *st) {
                    continue;
                }
                let at = section.lift(q, *st);
                let n = body.faces[corner.sides[s].face].outward_normal(at);
                // What's taken out of the wall it stands on is put back.
                let put_back = wall_index.as_ref().is_some_and(|wall| wall.locate_in_body(at) == BodyLoc::Inside);
                let damage = if corner.convex { !put_back && index.locate_in_body(at) == BodyLoc::Inside } else { index.locate_in_body(at - n * (1e-3 * size.min(1.0))) == BodyLoc::Outside };
                if damage {
                    if !hold_to.contains(&s) {
                        hold_to.push(s);
                    }
                    if away(*st) {
                        rolls = true;
                        break;
                    }
                }
            }
        }
        // A ball running off a face part of the way along rolls over its edge, which the fitted route does; kept to the
        // face, as below, leaves a crease where the blend meets the face's side. That's only the last resort.
        if rolls && !square_on_curves || !hold_to.is_empty() {
            tried::either_way_differs();
        }
        if rolls && !square_on_curves && !gives_way {
            return Err(Error::Unsupported(format!("a {name} that runs off a neighbouring face part of the way along rolls over its edge")));
        }
        // What it does past the end of a face is kept to what's over or under that face.
        let reach_section = points.iter().flat_map(|a| points.iter().map(move |b| a.dist(*b))).fold(0.0, f64::max);
        // The face's edge can be exactly where it can't be cut, as where a web runs tangent into a boss. If it's only near the
        // ends that it runs off, the blend can stop where it does, a little short of that, or it ends right on the face's edge,
        // which is just as hard to cut.
        let stopped_short = |sides: &[usize]| -> Option<Result<Body>> {
            let (mut from, mut to) = (f64::MIN, f64::MAX);
            for &s in sides {
                let q = points[s + 1];
                let clear = 0.02 * reach_section / if section.circular { q.x.max(1e-9) } else { 1.0 };
                let (a, b) = on_face_span(&stations, clear, |st| landed(s, q, st))?;
                from = from.max(a);
                to = to.min(b);
            }
            if !(to > from) {
                return None;
            }
            let (from, to) = if section.circular { (from, to) } else { (run.t0 + from, run.t0 + to) };
            let short = Run { t0: from, t1: to, ..run.clone() };
            Some(section_of(&short, size).and_then(|place| sweep(&profile, &short, &place, [End::Flush, End::Flush], feature)))
        };
        let (ends, swept) = match ends.and_then(|ends| fit_ends(run, &section, &points, ends)) {
            Ok(ends) => match sweep(&profile, run, &section, ends, feature) {
                Ok(tool) if standing.is_none() => match short_of_neighbours(body, &index, run, &section, &points, corner.convex, ends, &tool)? {
                    Some(ends) => (ends, sweep(&profile, run, &section, ends, feature)),
                    None => (ends, Ok(tool)),
                },
                swept => (ends, swept),
            },
            // Not flush, so no mitre is made at these ends, as none was for a trimmed end that couldn't be made.
            Err(why) => ([End::Extend(0.0), End::Extend(0.0)], Err(why)),
        };
        let mut short = false;
        let mut tool = match swept {
            Ok(tool) => tool,
            Err(why) => {
                let off: Vec<usize> = (0..2).filter(|s| far[*s].is_none() && stations.iter().any(|st| !landed(*s, points[*s + 1], *st))).collect();
                if off.is_empty() {
                    return Err(why);
                }
                match stopped_short(&off) {
                    Some(Ok(tool)) => {
                        short = true;
                        tool
                    }
                    _ => return Err(why),
                }
            }
        };
        if gives_way {
            for &s in &hold_to {
                let limit = along_trace(&corner.sides[s], corner.p, points[s + 1]).unwrap_or(reach_section);
                let standing: Vec<Vec3> = stations.iter().filter(|st| landed(s, points[s + 1], **st)).map(|st| section.lift(points[s + 1], *st)).collect();
                for (plane, keep) in planes_past(body, run, &section, &corner, s, &along[s], limit, &standing)? {
                    let room = half_space(&plane, keep, middle(run), 4.0 * size, feature)?;
                    tool = boolean_with(&tool, &room, BoolOp::Intersect, Checks::Interim)?;
                }
            }
            hold_to.clear();
        }
        // `kept_over` does that below, along the rim of the face and not square to it.
        if meeting && !corner.convex {
            hold_to.clear();
        }
        kept.set(kept.get() || corner.convex && !hold_to.is_empty());
        for s in hold_to {
            let thickness = 2.0 * reach_section * if corner.convex { -1.0 } else { 1.0 };
            let kept = crate::thicken::thicken(body, &along[s], thickness, feature).and_then(|over| boolean_with(&tool, &over, BoolOp::Intersect, Checks::Interim));
            tool = match kept {
                Ok(kept) => kept,
                Err(why) => match stopped_short(&[s]) {
                    Some(Ok(stopped)) => {
                        short = true;
                        stopped
                    }
                    _ => return Err(Error::InvalidInput(format!("a {name} of this size runs off the neighbouring {}, part of the way along, and can't be kept to it: {why}", body.faces[corner.sides[s].face].surface.name()))),
                },
            };
        }
        if meeting && !corner.convex {
            for s in (0..2).filter(|s| far[*s].is_none()) {
                tool = kept_over(body, &index, tool, &along[s], section.lift(corner.p, section.station), 2.0 * reach_section, name, feature)?;
            }
        }
        mark_source(&mut tool, body, &run.faces);
        if corner.convex {
            cuts.push(tool);
            cut_at.push(middle(run));
        } else {
            adds.push(tool);
            add_at.push(middle(run));
        }
        certain.push(stations.iter().map(|st| !short && (0..2).all(|s| far[s].is_some() || landed(s, points[s + 1], *st))).collect());
        made.push((profile, ends, reach_section));
        corners.push((i, points, corner, section));
    }

    // The simple ones need none of what follows.
    if let (Kind::Fillet(r), None, false, false, false) = (kind, standing, meeting, kept.get(), WITH_TOOLS.get()) {
        let (mut cutting, mut adding) = (cuts.iter(), adds.iter());
        let tools: Vec<&Body> = corners.iter().filter_map(|c| if c.2.convex { cutting.next() } else { adding.next() }).collect();
        let ends: Vec<[End; 2]> = made.iter().map(|m| m.1).collect();
        if certain.iter().flatten().all(|sure| *sure) {
            if let Some(done) = direct::fillet(body, &index, &runs, &corners, &ends, &tools, r) {
                check_blend(body, &done, &stations_along(&runs, &corners, &certain), name)?;
                return Ok(done);
            }
        }
    }

    // Those that go in meet where they're equally thick. What's past that of each, to take off a piece at its other end too.
    let mut pasts: Vec<(usize, usize, Body)> = Vec::new();
    let going_in: Vec<usize> = (0..runs.len()).filter(|i| meeting && !corners[*i].2.convex).collect();
    for (k, &i) in going_in.iter().enumerate() {
        for v in [runs[i].v0, runs[i].v1] {
            let others: Vec<usize> = (0..runs.len()).filter(|j| *j != i && !runs[*j].closed && (runs[*j].v0 == v || runs[*j].v1 == v)).collect();
            let ([j], false, 3) = (others.as_slice(), runs[i].closed || v == NO_VERTEX, body.edges.iter().filter(|e| e.v0 == v || e.v1 == v).count()) else { continue };
            let [one, other] = [i, *j].map(|i| (&runs[i], corners[i].1.as_slice(), &corners[i].2, &corners[i].3));
            // Round an outer corner they don't get to each other's walls.
            let away = |run: &Run| if run.v0 == v { run.curve.derivative(run.t0) } else { -run.curve.derivative(run.t1) };
            let toward = body.faces.get(*other.0.faces.iter().find(|f| !one.0.faces.contains(f)).unwrap_or(&usize::MAX)).map(|f| f.outward_normal(body.vertices[v]).dot(away(one.0)));
            if other.2.convex || !toward.is_some_and(|d| d > 0.0) {
                continue;
            }
            let Some((plane, from)) = meeting_of(body, kind, v, one, other) else { continue };
            working.set(Some(body.vertices[v]));
            let middle = middle(&runs[i]);
            let big = 4.0 * (size + adds[k].aabb().diagonal());
            let there = middle - plane.z * (2.0 * (middle - plane.origin).dot(plane.z));
            let mut past = half_space(&plane, there, middle, big, feature)?;
            if let Some(from) = from {
                past = boolean_with(&past, &half_space(&from, from.origin + from.z, middle, big, feature)?, BoolOp::Intersect, Checks::Interim)?;
            }
            adds[k] = boolean_with(&adds[k], &past, BoolOp::Subtract, Checks::Interim)?;
            mark_source(&mut adds[k], body, &runs[i].faces);
            pasts.push((i, v, past));
        }
    }

    // What fails from here on is about all of them together, or a corner.
    let alone = match runs.as_slice() {
        [run] => Some(middle(run)),
        _ => None,
    };
    working.set(alone);

    // Two blended edges that meet at an angle with their tools stopped short: in a reflex corner, say, where going on would
    // cut what the other doesn't. Where the tools would both have gone, they meet in a mitre.
    let stops = |e: &End| matches!(e, End::Flush | End::Clip { .. });
    for v in 0..body.vertices.len() {
        let here: Vec<(usize, usize)> = runs.iter().enumerate().filter(|(_, run)| !run.closed).flat_map(|(i, run)| [(i, 0, run.v0), (i, 1, run.v1)]).filter(|x| x.2 == v).map(|x| (x.0, x.1)).collect();
        let [(a, ea), (b, eb)] = here.as_slice() else {
            continue;
        };
        let valence = body.edges.iter().filter(|e| e.v0 == v || e.v1 == v).count();
        if a == b || valence != 3 || corners[*a].2.convex != corners[*b].2.convex || !stops(&made[*a].1[*ea]) || !stops(&made[*b].1[*eb]) {
            continue;
        }
        let leaving = |i: usize, end: usize| -> Vec3 {
            let run = &runs[i];
            if end == 0 {
                run.curve.derivative(run.t0).normalized()
            } else {
                -run.curve.derivative(run.t1).normalized()
            }
        };
        let sine = leaving(*a, *ea).cross(leaving(*b, *eb)).norm();
        if sine < 1e-6 {
            continue;
        }
        let on_past = |i: usize, end: usize| -> Result<Body> {
            let (profile, ends, reach) = &made[i];
            let mut ends = *ends;
            ends[end] = End::Extend(3.0 * reach / sine);
            sweep(profile, &runs[i], &corners[i].3, ends, feature)
        };
        let piece = on_past(*a, *ea).and_then(|x| on_past(*b, *eb).and_then(|y| boolean_with(&x, &y, BoolOp::Intersect, Checks::Interim)));
        if let Ok(mut piece) = piece {
            if !piece.faces.is_empty() {
                let theirs: Vec<usize> = [*a, *b].iter().flat_map(|i| runs[*i].faces).collect();
                let (_, _, corner, section) = &corners[*a];
                if meeting && !corner.convex {
                    for side in corner.sides.iter().filter(|side| corners[*b].2.sides.iter().any(|other| other.face == side.face)) {
                        let along = faces_along(body, &runs[*a], side, size);
                        piece = kept_over(body, &index, piece, &along, section.lift(corner.p, section.station), 2.0 * made[*a].2, name, feature)?;
                    }
                }
                for (_, _, past) in pasts.iter().filter(|(i, at, _)| (i == a || i == b) && *at != v) {
                    piece = boolean_with(&piece, past, BoolOp::Subtract, Checks::Interim)?;
                }
                mark_source(&mut piece, body, &theirs);
                if corners[*a].2.convex {
                    cuts.push(piece);
                    cut_at.push(body.vertices[v]);
                } else {
                    adds.push(piece);
                    add_at.push(body.vertices[v]);
                }
            }
        }
    }

    // Corners where three edges meet, every one blended, all convex or all concave, get a sphere, the shape a
    // rolling ball actually makes. The tools alone would leave a sharp peak there. Where four or more meet, every one
    // blended, no one ball touches all their faces, and the fitted route splits the corner into balls of three joined by
    // short blends. Where an edge there is left sharp, the tools meet in mitres, which is right.
    if let Kind::Fillet(r) = kind {
        let mut centres: Vec<Option<Vec3>> = vec![None; body.vertices.len()];
        let uses = body.edge_uses();
        let mut sharp = vec![0usize; body.vertices.len()];
        for (e, edge) in body.edges.iter().enumerate() {
            if edge_is_convex(body, &uses, e).is_some() {
                sharp[edge.v0] += 1;
                sharp[edge.v1] += 1;
            }
        }
        for v in 0..body.vertices.len() {
            let here = runs.iter().filter(|run| !run.closed && (run.v0 == v || run.v1 == v)).count();
            if here < sharp[v] {
                continue;
            }
            if here > 0 {
                working.set(Some(body.vertices[v]));
            }
            if here >= 4 {
                return Err(Error::Unsupported("four or more fillets meeting at a corner go by the fitted route".into()));
            }
            if let Some((mut tool, convex, centre)) = sphere_corner(body, &runs, &corners, v, r, feature)? {
                centres[v] = Some(centre);
                let meeting: Vec<usize> =
                    runs.iter().filter(|run| !run.closed && (run.v0 == v || run.v1 == v)).flat_map(|run| run.faces).collect();
                mark_source(&mut tool, body, &meeting);
                if convex {
                    cuts.push(tool);
                    cut_at.push(body.vertices[v]);
                } else {
                    adds.push(tool);
                    add_at.push(body.vertices[v]);
                }
            }
        }
        // An edge with a ball corner at each end needs the first ball's plane before the second's along it, or the two
        // corners' blocks overlap.
        for run in &runs {
            if let (Curve::Line { origin, dir }, Some(a), Some(b)) = (&run.curve, centres.get(run.v0).copied().flatten(), centres.get(run.v1).copied().flatten()) {
                working.set(Some(middle(run)));
                if (a - *origin).dot(*dir) >= (b - *origin).dot(*dir) {
                    return Err(Error::Unsupported("ball corners at both ends of an edge too short for them go by the fitted route".into()));
                }
            }
        }
    }

    working.set(alone);

    // Tools that don't touch can go in together, which is far cheaper than cutting a growing body again
    // for each. A blend's tools can meet each other at corners, so if that refuses, one at a time still
    // gets its chance.
    let at_once = (|| -> Result<Body> {
        let then = if adds.is_empty() && standing.is_none() { Checks::Full } else { Checks::Interim };
        let cut = boolean_many_with(body, &cuts, BoolOp::Subtract, then)?;
        boolean_many_with(&cut, &adds, BoolOp::Union, Checks::Full)
    })();
    let out = match at_once {
        Ok(out) => out,
        Err(_) => {
            // Only the last step needs the full checks, and they apply to the final result.
            let total = cuts.len() + adds.len();
            let mut out = body.clone();
            let steps = cuts.iter().map(|t| (t, BoolOp::Subtract)).chain(adds.iter().map(|t| (t, BoolOp::Union)));
            for ((i, (tool, op)), at) in steps.enumerate().zip(cut_at.iter().chain(&add_at)) {
                working.set(Some(*at));
                let checks = if i + 1 == total && standing.is_none() { Checks::Full } else { Checks::Interim };
                out = boolean_with(&out, tool, op, checks)?;
            }
            out
        }
    };
    working.set(alone);
    let out = match standing {
        Some(standing) => boolean_with(&out, &standing.base, BoolOp::Union, Checks::Full)?,
        None => out,
    };
    check_blend(body, &out, &stations_along(&runs, &corners, &certain), name)?;
    Ok(out)
}

/// Points along the edges asked for, as `check_blend` takes them.
fn stations_along(runs: &[Run], corners: &[(usize, Vec<Vec2>, Corner, Section)], certain: &[Vec<bool>]) -> Vec<(Vec3, bool, bool)> {
    let mut along = Vec::new();
    for ((run, (_, _, corner, section)), sure) in runs.iter().zip(corners).zip(certain) {
        for (st, sure) in stations_of(run, section).into_iter().zip(sure) {
            let t = if section.circular { st } else { run.t0 + st };
            along.push((run.curve.eval(t), corner.convex, *sure));
        }
    }
    along
}

thread_local! {
    /// Set while a fillet is to be made with tools even where it could be made in place, to compare the two.
    static WITH_TOOLS: Cell<bool> = const { Cell::new(false) };
}

/// A fillet made with tools and Booleans only, never in place, for tests to compare with.
#[doc(hidden)]
pub fn fillet_with_tools(body: &Body, edges: &[usize], radius: f64, feature: u32) -> Result<Body> {
    WITH_TOOLS.set(true);
    let done = fillet(body, edges, radius, feature);
    WITH_TOOLS.set(false);
    done
}

/// Checks a blend's result in ways that don't depend on how it was made. A fillet or chamfer only ever lies between points
/// on the part's own faces, so it can't reach past the part's bounds. And where it was asked for, the edge has to go:
/// taken off a convex edge, and filled in on a concave one. `along` is points along the edges asked for, each with
/// whether its edge is convex, and whether the ball certainly has its faces to stand on there. Where it does, the edge has
/// to go. A blend that runs off a face can leave a little of an edge sharp near its ends, so elsewhere it's most of them
/// that have to go. None can go the wrong way.
pub(crate) fn check_blend(original: &Body, result: &Body, along: &[(Vec3, bool, bool)], name: &str) -> Result<()> {
    let bounds = original.aabb();
    let slack = 10.0 * TOL + 1e-9 * bounds.diagonal();
    let inside = |p: Vec3| {
        p.x >= bounds.min.x - slack && p.y >= bounds.min.y - slack && p.z >= bounds.min.z - slack && p.x <= bounds.max.x + slack && p.y <= bounds.max.y + slack && p.z <= bounds.max.z + slack
    };
    for e in &result.edges {
        for k in 0..=8 {
            let p = e.curve.eval(e.t0 + (e.t1 - e.t0) * k as f64 / 8.0);
            if !inside(p) {
                return Err(Error::NearDegenerate(format!(
                    "a {name} came out reaching past the part itself, to ({:.4}, {:.4}, {:.4}), which a blend can't do",
                    p.x, p.y, p.z
                )));
            }
        }
    }
    if along.is_empty() {
        return Ok(());
    }
    let index = Index::new(result);
    let mut gone = 0;
    for &(p, convex, sure) in along {
        match (index.locate_in_body(p), convex) {
            (BodyLoc::Outside, true) | (BodyLoc::Inside, false) => gone += 1,
            (BodyLoc::Inside, true) | (BodyLoc::Outside, false) => {
                return Err(Error::NearDegenerate(format!(
                    "a {name} came out with material on the wrong side of its edge, at ({:.4}, {:.4}, {:.4})",
                    p.x, p.y, p.z
                )))
            }
            (BodyLoc::OnFace(_), _) if sure => {
                return Err(Error::NearDegenerate(format!(
                    "a {name} left its edge as it was at ({:.4}, {:.4}, {:.4}), where it had room",
                    p.x, p.y, p.z
                )))
            }
            (BodyLoc::OnFace(_), _) => {}
        }
    }
    if 2 * gone < along.len() {
        return Err(Error::NearDegenerate(format!("a {name} left most of its edges as they were, which means it didn't happen")));
    }
    Ok(())
}

/// The piece of corner outside the rolling ball, where three blended straight edges between planes meet at a vertex, all
/// convex or all concave. Which of those it is comes with it: it's cut from a convex corner and added to a concave one.
fn sphere_corner(
    body: &Body,
    runs: &[Run],
    corners: &[(usize, Vec<Vec2>, Corner, Section)],
    v: usize,
    r: f64,
    feature: u32,
) -> Result<Option<(Body, bool, Vec3)>> {
    let here: Vec<usize> = runs
        .iter()
        .enumerate()
        .filter(|(_, run)| !run.closed && (run.v0 == v || run.v1 == v))
        .map(|(i, _)| i)
        .collect();
    let [a, b, c] = here.as_slice() else {
        return Ok(None);
    };
    let mut planes: Vec<Frame> = Vec::new();
    let convex = corners[*a].2.convex;
    for &i in &[*a, *b, *c] {
        let (_, _, corner, section) = &corners[i];
        if corner.convex != convex || corner.through_edge || section.circular {
            return Ok(None);
        }
        for s in &corner.sides {
            let Surface::Plane(mut frame) = body.faces[s.face].surface else {
                return Ok(None);
            };
            if body.faces[s.face].flipped {
                frame.z = -frame.z;
                frame.y = -frame.y;
            }
            if !planes.iter().any(|p| p.z.dot(frame.z) > 1.0 - 1e-9) {
                planes.push(frame);
            }
        }
    }
    let [p1, p2, p3] = planes.as_slice() else {
        return Ok(None);
    };
    // The ball's centre is `r` under each of the three planes, or over them in a concave corner.
    let (n1, n2, n3) = (p1.z, p2.z, p3.z);
    let det = n1.dot(n2.cross(n3));
    if det.abs() < 1e-9 {
        return Ok(None);
    }
    let off = if convex { -r } else { r };
    let (d1, d2, d3) = (n1.dot(p1.origin) + off, n2.dot(p2.origin) + off, n3.dot(p3.origin) + off);
    let centre = (n2.cross(n3) * d1 + n3.cross(n1) * d2 + n1.cross(n2) * d3) / det;
    let corner_point = body.vertices[v];
    // The block below runs from the corner to the plane through the centre square to each edge. Where that's past the
    // edge's other end, as where corners are close together on a slant, it would cut into the next corner: the fitted
    // route takes those, running the blend along the edge's line.
    for &i in &[*a, *b, *c] {
        let run = &runs[i];
        if let Curve::Line { origin, dir } = run.curve {
            let foot = (centre - origin).dot(dir);
            let span = run.t1 - run.t0;
            if foot <= run.t0 + 1e-9 * span.max(1.0) || foot >= run.t1 - 1e-9 * span.max(1.0) {
                return Err(Error::Unsupported("a ball corner reaching past the end of one of its edges goes by the fitted route".into()));
            }
        }
    }

    // A block between the three face planes and the three planes through the centre
    // perpendicular to each edge. Outside the ball within it is what must go.
    let mut block: Option<Body> = None;
    let span = corner_point.dist(centre) * 2.0 + r;
    let mut clip = Vec::new();
    for p in [p1, p2, p3] {
        clip.push((*p, centre));
    }
    for &i in &[*a, *b, *c] {
        let run = &runs[i];
        let Curve::Line { dir, .. } = run.curve else {
            return Ok(None);
        };
        // Keep the side of the plane through the centre that holds the vertex.
        let toward = (corner_point - centre).dot(dir);
        let normal = if toward >= 0.0 { dir } else { -dir };
        let plane = Frame::new(centre, normal, normal.any_perpendicular());
        clip.push((plane, corner_point));
    }
    for (plane, keep) in clip {
        let piece = half_space(&plane, keep, centre, span, feature)?;
        block = Some(match block {
            None => piece,
            Some(b) => boolean_with(&b, &piece, BoolOp::Intersect, Checks::Interim)?,
        });
    }
    let block = block.unwrap();
    let ball = sphere(&Frame::new(centre, (corner_point - centre).normalized(), Vec3::X), r, feature)?;
    Ok(Some((boolean_with(&block, &ball, BoolOp::Subtract, Checks::Interim)?, convex, centre)))
}

// ----- Picking edges -----

impl Body {
    /// Indices of edges that satisfy a predicate.
    pub fn edges_where(&self, mut pred: impl FnMut(usize, &Edge) -> bool) -> Vec<usize> {
        self.edges.iter().enumerate().filter(|(i, e)| pred(*i, e)).map(|(i, _)| i).collect()
    }

    /// Whether the edge is a straight line parallel to a direction.
    pub fn edge_is_parallel(&self, e: usize, dir: Vec3) -> bool {
        matches!(self.edges[e].curve, Curve::Line { dir: d, .. } if d.cross(dir).norm() < 1e-9)
    }

    /// Whether the edge is a circular arc of this radius, within tolerance.
    pub fn edge_is_arc_of_radius(&self, e: usize, radius: f64) -> bool {
        matches!(self.edges[e].curve, Curve::Circle { radius: r, .. } if (r - radius).abs() <= TOL)
    }

    /// Midpoint of an edge.
    pub fn edge_midpoint(&self, e: usize) -> Vec3 {
        self.edges[e].eval_mid()
    }

    /// Edges lying between faces with these two tags.
    pub fn edges_between_tags(&self, a: crate::topo::FaceTag, b: crate::topo::FaceTag) -> Vec<usize> {
        let uses = self.edge_uses();
        let mut out = Vec::new();
        for (e, list) in uses.iter().enumerate() {
            if let [x, y] = list.as_slice() {
                let (tx, ty) = (self.faces[x.0].tag, self.faces[y.0].tag);
                if (tx == a && ty == b) || (tx == b && ty == a) {
                    out.push(e);
                }
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::union;

    fn block() -> Body {
        box_solid(&Frame::WORLD, 20.0, 10.0, 6.0, 1).unwrap()
    }

    /// Where a tool kept to what's over an ear's underside leaves no step, the body is the exact way's own to the last bit. Going
    /// past the wall gives the same shape with its faces in another order, and a saved document can go by their order.
    #[test]
    fn a_line_a_hair_off_its_arc_ends_where_the_arc_does() {
        // Both ends round, and one line's end turned a little round the big one, so that it isn't quite square to the radius
        // there. The two tools' ends are the same plane but for that.
        for (r, q, l, off) in [(4.0, 3.55, 15.7, 2.4e-8), (4.0, 3.0, 14.0, -2.4e-8), (5.0, 3.0, 17.0, 2.4e-8), (3.0, 4.5, 16.0, -2.4e-8), (3.5, 2.5, 13.0, 3e-8)] {
            let turn = f64::acos((r - q) / l);
            let on = |c: f64, r: f64, a: f64| v2(c + r * a.cos(), r * a.sin());
            let path = PathBuilder::new(on(0.0, r, off - turn)).line_to(on(l, q, -turn)).arc_to(on(l, q, turn), v2(l, 0.0), true);
            let path = path.line_to(on(0.0, r, turn)).arc_to(on(0.0, r, off - turn), v2(0.0, 0.0), true);
            let outline = path.close();
            let part = crate::build::extrude(&Profile::new(outline.clone()), &Frame::WORLD, 5.0, 1).unwrap();
            let rim = part.edges_where(|i, _| (part.edge_midpoint(i).z - 5.0).abs() < 1e-9);
            // What the round takes off: along the lines, and round the ends by its area at each height.
            let bent = |r: f64, angle: f64| (0..2000).map(|k| {
                let z = (k as f64 + 0.5) / 2000.0;
                let back = 1.0 - (1.0 - z * z).sqrt();
                angle * (r * r - (r - back) * (r - back)) / 2000.0
            }).sum::<f64>();
            let want = 2.0 * (l * l - (r - q) * (r - q)).sqrt() * (1.0 - PI / 4.0) + bent(r, PI - turn) + bent(q, turn);
            let with = |runs: Vec<Run>| blend_told(&part, runs, Kind::Fillet(1.0), &Firsts::default(), 9, false, false, None, &Cell::new(false));
            let runs = build_runs(&part, &rim).unwrap();
            let capped = ending_on_arcs(&runs).unwrap();
            assert!(matches!(with(runs), Err(e) if e.to_string().contains("near-degenerate")), "{r} {q} {l}: no need for this here");
            let out = with(capped).unwrap();
            crate::validate::validate(&out).unwrap();
            let volume = |b: &Body| crate::mass::mass_properties(b).volume;
            assert!((volume(&part) - volume(&out) - want).abs() < 1e-4);

            // The same where the wall is lower than the ball, and its far edge is to give way.
            let low = crate::build::extrude(&Profile::new(outline.clone()), &Frame::WORLD, 0.9, 1).unwrap();
            let rim = low.edges_where(|i, _| (low.edge_midpoint(i).z - 0.9).abs() < 1e-9);
            let giving = |runs: Vec<Run>| blend_told(&low, runs, Kind::Fillet(1.0), &Firsts::default(), 9, false, true, None, &Cell::new(false));
            assert!(giving(build_runs(&low, &rim).unwrap()).is_err(), "{r} {q} {l}: no need for this here");
            let out = fillet_overflow(&low, &rim, 1.0, Overflow::Move, BlendOptions { propagate: false }, 9).unwrap();
            crate::validate::validate(&out).unwrap();
            // How far the ball's section is back from the wall, a height of z above its middle, from 0.1 up.
            let back = |z: f64| 1.0 - (1.0 - z * z).sqrt();
            let straight = 2.0 * (l * l - (r - q) * (r - q)).sqrt();
            let want = (0..4000).map(|k| back(0.1 + 0.9 * (k as f64 + 0.5) / 4000.0)).map(|x| {
                (straight * x + (PI - turn) * (r * r - (r - x) * (r - x)) + turn * (q * q - (q - x) * (q - x))) * 0.9 / 4000.0
            }).sum::<f64>();
            assert!((volume(&low) - volume(&out) - want).abs() < 1e-3, "{} {want}", volume(&low) - volume(&out));
        }
    }

    #[test]
    fn a_kept_tool_that_leaves_no_step_gives_the_same_body() {
        let points = [(44.9, 0.0), (43.8, 15.0), (24.9, 30.0), (11.3, 45.0), (12.0, 60.0)].map(|(x, z)| v3(x, z, 0.0));
        let side = crate::spline::Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], points.to_vec(), vec![1.0; 5]).unwrap();
        let bell = PathBuilder::new(v2(44.9, 0.0)).spline_to(side).line_to(v2(0.0, 60.0)).line_to(v2(0.0, 0.0)).close();
        let bell = crate::build::revolve(&Profile::new(bell), &Frame::WORLD, TAU, 1).unwrap();
        let ear = PathBuilder::new(v2(26.076, 30.1)).line_to(v2(39.9, 17.3)).line_to(v2(52.5, 17.3)).arc_to(v2(52.5, 30.1), v2(52.5, 23.7), true).close();
        let ear = extrude(&Profile::new(ear), &Frame::new(v3(0.0, 5.5, 0.0), -Vec3::Y, Vec3::X), 11.0, 2).unwrap();
        let part = union(&bell, &ear).unwrap();
        let uses = part.edge_uses();
        let on_the_side = |e: &usize| {
            let edge = &part.edges[*e];
            edge_is_convex(&part, &uses, *e) == Some(true) && (0..=4).all(|k| (edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 4.0).y - 5.5).abs() < 1e-7)
        };
        let edges: Vec<usize> = (0..part.edges.len()).filter(on_the_side).collect();
        assert_eq!(edges.len(), 4);
        let bits = crate::saved::body_bits;
        for kind in [Kind::Fillet(2.3), Kind::Chamfer(2.3)] {
            let kept = Cell::new(false);
            let exact = blend_told(&part, build_runs(&part, &edges).unwrap(), kind, &Firsts::default(), 9, false, false, None, &kept).unwrap();
            let past = past_the_wall(&part, &edges, kind, &Firsts::default(), 9).unwrap();
            assert!(kept.get() && as_large(&past, &exact) && bits(&past) != bits(&exact), "this no longer comes out two ways");
            let done = exact_then_fitted(&part, &edges, &edges, kind, &Firsts::default(), Fit::Plain, 9).unwrap();
            assert!(bits(&done) == bits(&exact), "the body has changed");
        }
    }

    /// A circle of radius 10, cut by planes 6 above its centre in y and 8 beside it in x, and touched by one 10 above it.
    /// An ear on a flat wall, with an underside that comes out of the wall at a height of 10 and is `gap` away from it at the
    /// foot, 5 further down. The fillet runs from the foot to the ear's top at 20, as a plain cylinder.
    #[test]
    fn a_fillet_over_a_narrow_gap_needs_the_ball_to_touch_the_part() {
        let part = |gap: f64| {
            let wall = box_solid(&Frame { origin: v3(-5.0, -20.0, -10.0), ..Frame::WORLD }, 5.0, 40.0, 50.0, 1).unwrap();
            let path = PathBuilder::new(v2(-gap / 5.0, 11.0)).line_to(v2(gap, 5.0)).line_to(v2(12.0, 5.0)).line_to(v2(12.0, 20.0)).line_to(v2(-2.0, 20.0)).line_to(v2(-2.0, 11.0)).close();
            let ear = extrude(&Profile::new(path), &Frame::new(v3(0.0, 3.0, 0.0), -Vec3::Y, Vec3::X), 6.0, 2).unwrap();
            crate::boolean::union(&wall, &ear).unwrap()
        };
        let volume = |b: &Body| crate::mass::mass_properties(b).volume;
        let over = |b: &Body, r: f64| {
            let e = (0..b.edges.len()).find(|&e| b.edges[e].eval_mid().dist(v3(0.0, 3.0, 15.0)) < 1e-9).unwrap();
            over_a_narrow_gap(b, &[e], r, BlendOptions { propagate: true }, 9)
        };
        for (gap, r) in [(0.4, 0.5), (0.4, 1.0), (0.4, 2.0), (0.8, 1.0)] {
            let b = part(gap);
            let done = over(&b, r).unwrap();
            let (added, expected) = (volume(&done) - volume(&b), (1.0 - PI / 4.0) * r * r * 15.0);
            assert!((added - expected).abs() < 1e-8, "{gap} {r}: {added} instead of {expected}");
        }
        // Here the ball would come down on what isn't there, or the gap is no narrow one.
        for (gap, r) in [(0.4, 0.3), (0.8, 0.5), (0.8, 0.75), (1.0, 2.0)] {
            assert!(over(&part(gap), r).is_none(), "{gap} {r}");
        }
    }

    #[test]
    fn where_a_circle_meets_a_wall_again() {
        let circle = Frame::new(v3(5.0, -3.0, 2.0), Vec3::Z, Vec3::X);
        let across = |p: Vec3, n: Vec3| Frame::new(p, n, n.any_perpendicular());
        let (s, c) = (0.6f64.asin(), 0.8f64.acos());
        // The first is met at s and at pi - s. Going back from pi - s, as at the far end of a run, s is pi - 2s back.
        let y6 = across(v3(0.0, 3.0, 0.0), Vec3::Y);
        let back = other_crossing(&circle, 10.0, &y6, PI - s, 1.0).unwrap();
        assert!((back - (PI - 2.0 * s)).abs() < 1e-12, "{back}");
        // From s, going back the other way, the same.
        let back = other_crossing(&circle, 10.0, &y6, s, -1.0).unwrap();
        assert!((back - (PI - 2.0 * s)).abs() < 1e-12, "{back}");
        // At the far end of a run that goes the long way round from pi - s to s + 2 pi, the other crossing is pi + 2s back.
        let back = other_crossing(&circle, 10.0, &y6, s, 1.0).unwrap();
        assert!((back - (PI + 2.0 * s)).abs() < 1e-12, "{back}");
        // The second, facing the other way: met at -c and c.
        let back = other_crossing(&circle, 10.0, &across(v3(13.0, 0.0, 0.0), -Vec3::X), c, 1.0).unwrap();
        assert!((back - 2.0 * c).abs() < 1e-12, "{back}");
        // Touched, at pi / 2 and nowhere else, and a plane it lies in.
        assert_eq!(other_crossing(&circle, 10.0, &across(v3(0.0, 7.0, 0.0), Vec3::Y), PI / 2.0, 1.0), None);
        assert_eq!(other_crossing(&circle, 10.0, &across(v3(0.0, 0.0, 2.0), Vec3::Z), 0.3, 1.0), None);
    }

    /// Points along the top edge at y = 0, which is convex.
    fn along_top(certain: bool) -> Vec<(Vec3, bool, bool)> {
        (1..10).map(|k| (v3(2.0 * k as f64, 0.0, 6.0), true, certain)).collect()
    }

    fn rounded() -> (Body, Body) {
        let b = block();
        let e = b.edges_where(|i, _| b.edge_midpoint(i).dist(v3(10.0, 0.0, 6.0)) < 1e-9)[0];
        let f = fillet(&b, &[e], 2.0, 9).unwrap();
        (b, f)
    }

    #[test]
    fn a_blend_that_did_nothing_is_refused() {
        let b = block();
        // Its edge is just where it was: where it certainly had room, and even where it might have run off.
        let why = check_blend(&b, &b, &along_top(true), "fillet").unwrap_err().to_string();
        assert!(why.contains("left its edge as it was"), "{why}");
        let why = check_blend(&b, &b, &along_top(false), "fillet").unwrap_err().to_string();
        assert!(why.contains("didn't happen"), "{why}");
        // Done, it passes.
        let (b, f) = rounded();
        check_blend(&b, &f, &along_top(true), "fillet").unwrap();
    }

    #[test]
    fn a_blend_stopped_short_where_it_had_room_is_refused() {
        // Rounded for only the first 15 of its 20.
        let b = block();
        let short = Run { t0: 0.0, t1: 15.0, ..build_runs(&b, &b.edges_where(|i, _| b.edge_midpoint(i).dist(v3(10.0, 0.0, 6.0)) < 1e-9)).unwrap().remove(0) };
        let section = section_of(&short, 20.0).unwrap();
        let corner = corner_of(&b, &short, &section, 20.0).unwrap();
        let (profile, _) = profile_of(&corner, Kind::Fillet(2.0), false, [None, None]).unwrap();
        let tool = sweep(&profile, &short, &section, [End::Flush, End::Flush], 9).unwrap();
        let stopped = boolean_with(&b, &tool, BoolOp::Subtract, Checks::Full).unwrap();
        let why = check_blend(&b, &stopped, &along_top(true), "fillet").unwrap_err().to_string();
        assert!(why.contains("left its edge as it was"), "{why}");
        // Where it might have run off, that's let through.
        check_blend(&b, &stopped, &along_top(false), "fillet").unwrap();
    }

    #[test]
    fn a_blend_that_reaches_past_the_part_is_refused() {
        let (b, f) = rounded();
        // A strip sticking out past the end, as once came out of a rib's fillet.
        let strip = box_solid(&Frame::translation(v3(19.0, 3.0, 3.0)), 3.0, 1.0, 1.0, 2).unwrap();
        let wrong = union(&f, &strip).unwrap();
        let why = check_blend(&b, &wrong, &along_top(true), "fillet").unwrap_err().to_string();
        assert!(why.contains("reaching past the part"), "{why}");
    }

    #[test]
    fn material_on_the_wrong_side_of_an_edge_is_refused() {
        let b = block();
        let lump = box_solid(&Frame::translation(v3(-1.0, -1.0, 5.0)), 22.0, 2.0, 2.0, 2).unwrap();
        let wrong = union(&b, &lump).unwrap();
        let bigger = box_solid(&Frame::translation(v3(-2.0, -2.0, -2.0)), 30.0, 20.0, 20.0, 3).unwrap();
        let why = check_blend(&bigger, &wrong, &along_top(false), "fillet").unwrap_err().to_string();
        assert!(why.contains("wrong side"), "{why}");
    }
}
