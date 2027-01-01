//! Turns a set of directed edges on one surface into face loops.
//!
//! Each vertex's outgoing edges are ordered by angle in the face's chart. Leaving
//! each arriving edge by its clockwise neighbour keeps the region on the left,
//! which traces every region's boundary exactly once.

use crate::error::{Error, Result};
use crate::math::*;
use crate::surface::{Chart, Surface};
use crate::topo::{Coedge, Edge};
use crate::validate::polygon_area;

/// What the tracer needs to know about the face being built.
pub struct FaceChart<'a> {
    pub surface: &'a Surface,
    pub chart: &'a Chart,
    pub flipped: bool,
}

impl FaceChart<'_> {
    /// Chart position, mirrored on flipped faces so loops always wind
    /// counter-clockwise when seen from outside the body.
    fn view(&self, p: Vec3) -> Vec2 {
        let uv = self.surface.to_chart(self.chart, p);
        if self.flipped {
            v2(uv.x, -uv.y)
        } else {
            uv
        }
    }
}

fn start_of(edges: &[Edge], c: Coedge) -> usize {
    if c.reversed {
        edges[c.edge].v1
    } else {
        edges[c.edge].v0
    }
}

fn end_of(edges: &[Edge], c: Coedge) -> usize {
    if c.reversed {
        edges[c.edge].v0
    } else {
        edges[c.edge].v1
    }
}

fn edge_length(e: &Edge) -> f64 {
    (e.t1 - e.t0) * e.curve.speed_bound()
}

/// Point on a coedge at about `dist` of travel from its start.
fn near_start(e: &Edge, c: Coedge, dist: f64) -> Vec3 {
    let dt = (e.curve.param_step_for_distance(dist)).min((e.t1 - e.t0) * 0.5);
    if c.reversed {
        e.curve.eval(e.t1 - dt)
    } else {
        e.curve.eval(e.t0 + dt)
    }
}

/// Edges leaving a vertex within this angle of each other are compared again at one distance from it. How far along each was
/// looked at can differ, and on a bend that's enough to put two that start out nearly together the wrong way round.
const CLOSE: f64 = 0.1;

/// How far apart two edges have to come for which side each is on to mean anything: past what either can be off by.
const TOLD_APART: f64 = 4.0 * TOL;

/// The first point along a coedge at `dist` from the vertex it leaves, if it gets that far.
fn at_distance(e: &Edge, c: Coedge, from: Vec3, dist: f64) -> Option<Vec3> {
    let at = |s: f64| e.curve.eval(if c.reversed { e.t1 - s * (e.t1 - e.t0) } else { e.t0 + s * (e.t1 - e.t0) });
    // Never further along than the distance still to go.
    let step = (e.curve.param_step_for_distance(dist) / (e.t1 - e.t0)).min(1.0);
    let (mut lo, mut hi) = (0.0, step);
    while at(hi).dist(from) < dist {
        if hi >= 1.0 {
            return None;
        }
        (lo, hi) = (hi, (hi + step * 0.25).min(1.0));
    }
    for _ in 0..50 {
        let m = (lo + hi) / 2.0;
        if at(m).dist(from) < dist {
            lo = m;
        } else {
            hi = m;
        }
    }
    Some(at(hi))
}

/// The angles of coedges leaving a vertex, given as first found, put right where some leave nearly together. Two edges only
/// cross at vertices, so whichever is on one side of the other further out is on that side all along: those are compared at
/// one distance, as far out as it takes them to come apart. False if some never do, and those keep the angles they had.
fn set_apart(fc: &FaceChart, edges: &[Edge], from: Vec3, leaving: &mut [(Coedge, f64)], reach: f64) -> bool {
    let near = |a: f64, b: f64| wrap_pi(a - b).abs() < CLOSE;
    let v = fc.view(from);
    let mut all = true;
    let mut done = vec![false; leaving.len()];
    for first in 0..leaving.len() {
        if done[first] {
            continue;
        }
        // Everything within reach of this one's angle, or of another's that is.
        let mut close = vec![first];
        let mut k = 0;
        while k < close.len() {
            for j in 0..leaving.len() {
                if !close.contains(&j) && near(leaving[close[k]].1, leaving[j].1) {
                    close.push(j);
                }
            }
            k += 1;
        }
        for &i in &close {
            done[i] = true;
        }
        if close.len() < 2 {
            continue;
        }
        let mut dist = reach * 0.25;
        let found = loop {
            let points: Option<Vec<Vec2>> = close.iter().map(|&i| at_distance(&edges[leaving[i].0.edge], leaving[i].0, from, dist).map(|p| fc.view(p) - v)).collect();
            let Some(points) = points else { break None };
            if (0..points.len()).all(|i| (0..i).all(|j| points[i].dist(points[j]) > TOLD_APART)) {
                break Some(points);
            }
            dist *= 1.5;
        };
        let Some(points) = found else {
            all = false;
            continue;
        };
        // Set against the first, so that a bend they all share further out doesn't turn them against the rest.
        let base = leaving[first].1;
        for (&i, p) in close.iter().zip(&points) {
            leaving[i].1 = base + points[0].cross(*p).atan2(points[0].dot(*p));
        }
    }
    all
}

fn polygon_of(fc: &FaceChart, edges: &[Edge], lp: &[Coedge]) -> Vec<Vec2> {
    polygon_with(fc, edges, lp, 32)
}

fn polygon_with(fc: &FaceChart, edges: &[Edge], lp: &[Coedge], per_curve: usize) -> Vec<Vec2> {
    let mut pts = Vec::with_capacity(lp.len() * per_curve);
    for &c in lp {
        let e = &edges[c.edge];
        let n = match &e.curve {
            crate::curve::Curve::Line { .. } if matches!(fc.surface, Surface::Plane(_)) => 1,
            crate::curve::Curve::Sampled(_) => ((e.t1 - e.t0).ceil() as usize).clamp(4, 512),
            _ => per_curve,
        };
        for i in 0..n {
            let s = i as f64 / n as f64;
            let s = if c.reversed { 1.0 - s } else { s };
            pts.push(fc.view(e.curve.eval(e.t0 + (e.t1 - e.t0) * s)));
        }
    }
    pts
}

fn winding_of(poly: &[Vec2], p: Vec2) -> f64 {
    let mut w = 0.0;
    for i in 0..poly.len() {
        let (u, v) = (poly[i] - p, poly[(i + 1) % poly.len()] - p);
        w += u.cross(v).atan2(u.dot(v));
    }
    w / TAU
}

/// Removes interior edges that dangle: those with an end no other edge reaches.
/// They divide nothing, so they only arise from touching contacts.
fn prune_dangling(edges: &[Edge], half: &mut Vec<Coedge>) {
    loop {
        // Each edge once, by the vertices it has ends at.
        let mut once: Vec<usize> = half.iter().map(|c| c.edge).collect();
        once.sort_unstable();
        once.dedup();
        let mut ends: Vec<usize> = once.iter().flat_map(|&e| [edges[e].v0, edges[e].v1]).collect();
        ends.sort_unstable();
        let alone = |v: usize| {
            let k = ends.partition_point(|x| *x < v);
            ends.get(k + 1) != Some(&v)
        };
        let before = half.len();
        half.retain(|c| !alone(edges[c.edge].v0) && !alone(edges[c.edge].v1));
        if half.len() == before {
            return;
        }
    }
}

/// Traces directed edges into faces. Returns one list of loops per face, with the
/// outer loop first.
pub fn trace_faces(
    fc: &FaceChart,
    edges: &[Edge],
    vertices: &[Vec3],
    half_edges: &[Coedge],
) -> Result<Vec<Vec<Vec<Coedge>>>> {
    let mut half: Vec<Coedge> = half_edges.to_vec();
    prune_dangling(edges, &mut half);
    if half.is_empty() {
        return Ok(Vec::new());
    }

    // The vertices these edges run between, and which of them each one leaves and arrives at.
    let mut ends: Vec<usize> = half.iter().flat_map(|c| [edges[c.edge].v0, edges[c.edge].v1]).collect();
    ends.sort_unstable();
    ends.dedup();
    let place = |v: usize| ends.partition_point(|x| *x < v);
    let (starts, stops): (Vec<usize>, Vec<usize>) = half.iter().map(|&c| (place(start_of(edges, c)), place(end_of(edges, c)))).unzip();

    // The sampling distance at each vertex is a fraction of its shortest edge, so
    // that samples land before anything else happens along any edge.
    let mut reach: Vec<f64> = vec![f64::INFINITY; ends.len()];
    for (i, &c) in half.iter().enumerate() {
        let l = edge_length(&edges[c.edge]);
        // Two vertices with nothing between them: both were taken to be on a curve, and are nearest to it at one place.
        // There's no telling which way such an edge leaves either, and looking for how far out it does would never end.
        if !(l > 0.0) {
            let p = vertices[edges[c.edge].v0];
            return Err(Error::NearDegenerate(format!(
                "two points on the outlines of one {} are too close together to tell apart near ({:.4}, {:.4}, {:.4})",
                fc.surface.name(), p.x, p.y, p.z
            )));
        }
        for v in [starts[i], stops[i]] {
            reach[v] = reach[v].min(l);
        }
    }
    let middles: Vec<Vec2> = ends.iter().map(|&v| fc.view(vertices[v])).collect();
    let angle_leaving = |c: Coedge, v: usize| -> f64 {
        let q = near_start(&edges[c.edge], c, reach[v] * 0.25);
        let d = fc.view(q) - middles[v];
        d.y.atan2(d.x)
    };

    // Every coedge leaving each vertex, including the way back along each that arrives, with its angle.
    let mut around: Vec<Vec<(Coedge, f64)>> = vec![Vec::new(); ends.len()];
    for (i, &c) in half.iter().enumerate() {
        for (c, v) in [(c, starts[i]), (c.flipped(), stops[i])] {
            if !around[v].iter().any(|(d, _)| *d == c) {
                around[v].push((c, angle_leaving(c, v)));
            }
        }
    }
    let mut together: Vec<usize> = Vec::new();
    for (v, here) in around.iter_mut().enumerate() {
        if !set_apart(fc, edges, vertices[ends[v]], here, reach[v]) {
            together.push(v);
        }
    }
    let angle_of = |c: Coedge, v: usize| around[v].iter().find(|(d, _)| *d == c).map_or(f64::NAN, |x| x.1);

    let mut leaving: Vec<Vec<(usize, f64)>> = vec![Vec::new(); ends.len()];
    for (i, &c) in half.iter().enumerate() {
        leaving[starts[i]].push((i, angle_of(c, starts[i])));
    }

    // For each arriving edge, leave by the nearest edge clockwise from its reverse.
    let mut next = vec![usize::MAX; half.len()];
    let mut claimed = vec![false; half.len()];
    for (i, &c) in half.iter().enumerate() {
        let v = stops[i];
        let back = angle_of(c.flipped(), v);
        let options = &leaving[v];
        if options.is_empty() {
            return Err(Error::Internal(format!("edge {} ends at a vertex with no way out", c.edge)));
        }
        let mut best = None;
        let mut best_turn = f64::INFINITY;
        for &(j, angle) in options {
            let twin = half[j].edge == c.edge;
            if twin && options.len() > 1 {
                continue;
            }
            let mut turn = (back - angle).rem_euclid(TAU);
            if turn <= 1e-12 {
                turn = TAU;
            }
            if turn < best_turn {
                best_turn = turn;
                best = Some(j);
            }
        }
        let j = best.unwrap();
        if claimed[j] {
            let p = vertices[ends[v]];
            if together.contains(&v) {
                return Err(Error::NearDegenerate(format!(
                    "two outlines on one {} nearly touch at ({:.4}, {:.4}, {:.4}): they leave it so close together that which is on which side can't be told",
                    fc.surface.name(), p.x, p.y, p.z
                )));
            }
            let angles: Vec<String> = options.iter().map(|&(k, a)| format!("{}{:+.4}", half[k].edge, a)).collect();
            return Err(Error::Internal(format!(
                "two edges claim the same continuation at ({:.5}, {:.5}, {:.5}) on this {}: arriving {} back angle {:.4}, options {:?}",
                p.x, p.y, p.z, fc.surface.name(), c.edge, back, angles
            )));
        }
        claimed[j] = true;
        next[i] = j;
    }

    // Follow `next` into cycles.
    let mut visited = vec![false; half.len()];
    let mut outers: Vec<(Vec<Coedge>, Vec<Vec2>, f64)> = Vec::new();
    let mut holes: Vec<(Vec<Coedge>, Vec<Vec2>)> = Vec::new();
    for start in 0..half.len() {
        if visited[start] {
            continue;
        }
        let mut cycle = Vec::new();
        let mut i = start;
        while !visited[i] {
            visited[i] = true;
            cycle.push(half[i]);
            i = next[i];
        }
        let poly = polygon_of(fc, edges, &cycle);
        let area = polygon_area(&poly);
        if area > 0.0 {
            outers.push((cycle, poly, area));
        } else {
            holes.push((cycle, poly));
        }
    }

    outers.sort_by(|a, b| a.2.total_cmp(&b.2));
    let mut faces: Vec<Vec<Vec<Coedge>>> = outers.iter().map(|o| vec![o.0.clone()]).collect();
    // A point outside a polygon's box is outside the polygon, which spares winding round every hole's own region for every
    // other hole.
    let boxes: Vec<(Vec2, Vec2)> = outers
        .iter()
        .map(|(_, poly, _)| poly.iter().fold((v2(f64::INFINITY, f64::INFINITY), v2(f64::NEG_INFINITY, f64::NEG_INFINITY)), |(lo, hi), p| (v2(lo.x.min(p.x), lo.y.min(p.y)), v2(hi.x.max(p.x), hi.y.max(p.y)))))
        .collect();
    let outside = |(lo, hi): &(Vec2, Vec2), p: Vec2| p.x < lo.x || p.x > hi.x || p.y < lo.y || p.y > hi.y;
    for (cycle, _) in holes {
        crate::breaking::look();
        // Test from the middle of an edge: holes may touch outer loops at vertices.
        let c = cycle[0];
        let e = &edges[c.edge];
        let probe = fc.view(e.curve.eval((e.t0 + e.t1) / 2.0));
        // A region holding the other side of this edge is inside the hole, and the
        // probe lies exactly on its boundary, so the winding test says nothing there.
        let home = outers.iter().zip(&boxes).position(|((loop_edges, poly, _), bounds)| {
            !outside(bounds, probe) && !loop_edges.iter().any(|o| o.edge == c.edge) && winding_of(poly, probe).abs() > 0.5
        });
        match home {
            Some(f) => faces[f].push(cycle),
            None => {
                // A clockwise cycle with no region around it is the outside of a
                // slit or sliver with no area. Anything larger is a real defect.
                let poly = polygon_of(fc, edges, &cycle);
                if polygon_area(&poly).abs() > 1e-9 {
                    return Err(Error::Internal(format!(
                        "a hole on this {} has no enclosing boundary",
                        fc.surface.name()
                    )));
                }
            }
        }
    }
    Ok(faces)
}

/// Points inside a set of loops, in chart coordinates, spread out and well away from
/// the boundary. The boundary here is a polygon that cuts corners on curved edges, so
/// a point close to it could be on the wrong side of the true curve. Candidates come
/// from scanning across the region, and the ones with the most clearance win.
///
/// With `quick`, a few well-spread scan lines are tried and only points with real clearance are
/// returned, possibly none. Measuring clearance is the costly part of classifying a region, so a caller
/// tries this first and comes back for the thorough search if it gets too few, or if they disagree.
pub fn interior_points(
    surface: &Surface,
    chart: &Chart,
    edges: &[Edge],
    loops: &[Vec<Coedge>],
    wanted: usize,
    quick: bool,
) -> Vec<Vec2> {
    let found = points_at_resolution(surface, chart, edges, loops, wanted, quick, 16);
    let points = || found.iter().map(|f| f.1).collect::<Vec<_>>();
    // The polygon can stray further from a large arc than a thin wall is thick, and then a point well inside the polygons can
    // be nowhere near the region. So where that can happen, each point is checked against the true curves, and if too few
    // of them were really inside, the polygons get finer. A free-form surface's chart costs too much to do this on, and its
    // edges are short by comparison with what they bound.
    let curved = !matches!(surface, Surface::Free { .. }) && loops.iter().flatten().any(|c| !matches!(edges[c.edge].curve, crate::curve::Curve::Line { .. }) || !matches!(surface, Surface::Plane(_)));
    if !curved {
        return points();
    }
    // A point further from the polygons than they stray from the curves is on the same side of both, and it has an odd number of
    // their sides to its left, so it's inside. The hundredth is for the edges of imported parts, which can be a little off their faces.
    if strays(surface, edges, loops, 16).is_some_and(|off| found.iter().all(|f| f.0 > 2.0 * off + 0.01)) {
        return points();
    }
    let outlines: Option<Vec<super::winding::Outline>> = loops.iter().map(|l| super::winding::Outline::new(surface, chart, edges, l)).collect();
    let inside = |q: &Vec2| {
        let counted: Option<i32> = outlines.as_ref().and_then(|all| all.iter().map(|o| o.turns(surface, chart, edges, *q, &|_| false, &mut |_, t, exact| exact(t))).sum());
        if let Some(turns) = counted {
            return turns != 0;
        }
        let mut memo = |t: f64, exact: &dyn Fn(f64) -> Vec2| {
            let _ = t;
            exact(t)
        };
        let turns: f64 = loops.iter().flatten().map(|c| super::classify::edge_winding(surface, chart, &edges[c.edge], c.reversed, *q, &mut memo)).sum::<f64>() / TAU;
        turns.abs() > 0.5
    };
    let mut kept: Vec<Vec2> = found.iter().map(|f| f.1).filter(|q| inside(q)).collect();
    if kept.len() == found.len() {
        return kept;
    }
    if !quick {
        for finer in [64, 256, 1024] {
            kept = points_at_resolution(surface, chart, edges, loops, wanted, quick, finer).into_iter().map(|f| f.1).filter(|q| inside(q)).collect();
            if kept.len() >= wanted.min(2) {
                break;
            }
        }
    }
    if kept.is_empty() && !quick {
        return points();
    }
    kept
}

/// How far the polygons of so many steps to an edge can be from the edges themselves in the face's chart, where that's plain
/// from what they are.
fn strays(surface: &Surface, edges: &[Edge], loops: &[Vec<Coedge>], samples: usize) -> Option<f64> {
    use crate::curve::Curve;
    let mut most = 0.0f64;
    for c in loops.iter().flatten() {
        let e = &edges[c.edge];
        let step = (e.t1 - e.t0) / samples as f64;
        // A chord is off its curve by an eighth of the step squared times the most the curve bends by.
        most = most.max(match (surface, &e.curve) {
            (Surface::Plane(_), Curve::Line { .. }) => 0.0,
            (Surface::Plane(_), Curve::Circle { radius, .. }) => radius.abs() * step * step / 8.0,
            (Surface::Plane(_), Curve::Ellipse { major, minor, .. }) => major.abs().max(minor.abs()) * step * step / 8.0,
            // Along a cylinder or straight round it, which are both straight once it's unrolled.
            (Surface::Cylinder { .. }, Curve::Line { .. } | Curve::Circle { .. }) => 0.0,
            _ => return None,
        });
    }
    Some(most)
}

#[allow(clippy::too_many_arguments)]
fn points_at_resolution(
    surface: &Surface,
    chart: &Chart,
    edges: &[Edge],
    loops: &[Vec<Coedge>],
    wanted: usize,
    quick: bool,
    samples: usize,
) -> Vec<(f64, Vec2)> {
    let fc = FaceChart { surface, chart, flipped: false };
    // Each loop with its bounds, so that far-away loops cost one comparison, and so do far-away stretches of a near one.
    let grow = |(lo, hi): (Vec2, Vec2), p: &Vec2| (v2(lo.x.min(p.x), lo.y.min(p.y)), v2(hi.x.max(p.x), hi.y.max(p.y)));
    let nothing = (v2(f64::INFINITY, f64::INFINITY), v2(f64::NEG_INFINITY, f64::NEG_INFINITY));
    const STRETCH: usize = 8;
    #[allow(clippy::type_complexity)]
    let polys: Vec<(Vec<Vec2>, Vec2, Vec2, Vec<(Vec2, Vec2)>)> = loops
        .iter()
        .map(|l| {
            let poly = polygon_with(&fc, edges, l, samples);
            let (lo, hi) = poly.iter().fold(nothing, grow);
            // The box of each stretch of sides, up to the point the next one starts from.
            let stretches = (0..poly.len()).step_by(STRETCH).map(|i| (i..=(i + STRETCH).min(poly.len())).map(|k| &poly[k % poly.len()]).fold(nothing, grow)).collect();
            (poly, lo, hi, stretches)
        })
        .collect();
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for (_, a, b, _) in &polys {
        lo = lo.min(a.y);
        hi = hi.max(b.y);
    }
    let nearest = std::cell::Cell::new((0, 0));
    let clearance = |q: Vec2| {
        // Only a step that might be nearer than the nearest so far has its distance worked out exactly, as its square says
        // so for less.
        let (mut best, mut near2) = (f64::INFINITY, f64::INFINITY);
        let further = |a: &Vec2, b: &Vec2, near2: f64| {
            let dx = (a.x - q.x).max(q.x - b.x).max(0.0);
            let dy = (a.y - q.y).max(q.y - b.y).max(0.0);
            dx * dx + dy * dy > near2
        };
        let mut look = |poly: &[Vec2], k: usize, near2: &mut f64| {
            for i in k * STRETCH..((k + 1) * STRETCH).min(poly.len()) {
                let (p0, p1) = (poly[i], poly[if i + 1 < poly.len() { i + 1 } else { 0 }]);
                let d = p1 - p0;
                let len2 = d.dot(d);
                let t = if len2 > 0.0 { ((q - p0).dot(d) / len2).clamp(0.0, 1.0) } else { 0.0 };
                let off = q - (p0 + d * t);
                if !(off.dot(off) > *near2) {
                    best = best.min(off.norm());
                    *near2 = best * best * (1.0 + 1e-12);
                }
            }
        };
        // First the stretch that was the nearest to the last point, as it's often near this one too and then rules out the rest.
        let was = nearest.get();
        if let Some((poly, ..)) = polys.get(was.0) {
            look(poly, was.1, &mut near2);
        }
        for (l, (poly, a, b, stretches)) in polys.iter().enumerate() {
            if further(a, b, near2) {
                continue;
            }
            for (k, (a, b)) in stretches.iter().enumerate() {
                if (l, k) == was || further(a, b, near2) {
                    continue;
                }
                let before = near2;
                look(poly, k, &mut near2);
                if near2 < before {
                    nearest.set((l, k));
                }
            }
        }
        best
    };
    let search = |scans: usize, widest: usize, alongs: &[f64]| -> Vec<(f64, Vec2)> {
        let mut candidates: Vec<(f64, Vec2)> = Vec::new();
        for k in 0..scans {
            crate::breaking::look();
            // The offset keeps scan lines off vertices and symmetry planes.
            let y = lo + (hi - lo) * ((k as f64 + 0.5) / scans as f64) + (hi - lo) * 1.37e-5;
            let mut xs = Vec::new();
            for (poly, a, b, _) in &polys {
                if y < a.y || y > b.y {
                    continue;
                }
                for i in 0..poly.len() {
                    let (p0, p1) = (poly[i], poly[(i + 1) % poly.len()]);
                    if (p0.y > y) != (p1.y > y) {
                        xs.push(p0.x + (y - p0.y) / (p1.y - p0.y) * (p1.x - p0.x));
                    }
                }
            }
            xs.sort_by(f64::total_cmp);
            // Only the widest few spans on each scan line: a plate with hundreds of holes
            // has hundreds of spans per line, and the point only needs room around it.
            let mut spans: Vec<(f64, f64)> = xs.chunks_exact(2).map(|p| (p[0], p[1])).collect();
            spans.sort_by(|p, q| (q.1 - q.0).total_cmp(&(p.1 - p.0)));
            spans.truncate(widest);
            for (x0, x1) in spans {
                // Not only span middles: a dangling contact edge can run right along a
                // line of symmetry, where every middle would land on it.
                for along in alongs {
                    let q = v2(x0 + (x1 - x0) * along, y);
                    candidates.push((clearance(q), q));
                }
            }
        }
        candidates
    };
    let mut candidates = if quick { search(5, 2, &[0.381966, 0.618034, 0.271]) } else { search(15, 3, &[0.5, 0.381966, 0.618034, 0.271, 0.729]) };
    candidates.sort_by(|a, b| b.0.total_cmp(&a.0));
    let Some(&(best, _)) = candidates.first() else {
        return Vec::new();
    };
    let mut picked: Vec<(f64, Vec2)> = Vec::with_capacity(wanted);
    for &(c, q) in &candidates {
        if picked.len() == wanted || c < best * 0.15 {
            break;
        }
        if picked.iter().all(|p| p.1.dist(q) > best * 0.5) {
            picked.push((c, q));
        }
    }
    if quick {
        return picked;
    }
    // A narrow region may not have room for spread-out points. Use what exists.
    for &(c, q) in &candidates {
        if picked.len() == wanted {
            break;
        }
        if !picked.iter().any(|p| p.1 == q) {
            picked.push((c, q));
        }
    }
    picked
}
