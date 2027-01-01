//! Simple fillets made in place: the new round faces are worked out, and the faces beside them trimmed to where they start,
//! with no tool to cut with and no Boolean.
//!
//! It takes straight edges between flat faces. At each end, where three edges meet, the fillet runs out on the third flat
//! face, meets another in a mitre, or all three meet in a ball. Anything else is left to the tools, and so is anything that
//! could be in the way: what's returned is `None` then, never a refusal. What comes out is the shape the tools would leave,
//! with its faces in the same order and under the same names.

use super::*;
use crate::boolean::ssi::{self, Ssi};
use crate::multi::rounds_of_boxes;
use crate::topo::Face;
use crate::validate::validate;

/// Nearer than this, whether things touch is for a Boolean to find out.
const CLEAR: f64 = 1e-3;
/// How well points worked out in two ways have to agree.
const AGREE: f64 = 0.1 * TOL;

/// What a fillet does at one end of its edge.
#[derive(Clone, Copy, PartialEq)]
enum Finish {
    /// Runs out on the flat face across the end.
    Wall,
    /// Meets another fillet.
    Mitre,
    Ball,
}

/// One end of a fillet: the plane its round face stops in, where it leaves the two faces beside it, and the edge there.
struct Stop {
    finish: Finish,
    plane: (Vec3, Vec3),
    /// Corners of the result, on the first and the second side.
    at: [usize; 2],
    arc: usize,
    /// Whether the tool already ended with this arc, which then stays in its outline. A cut's only does where it stands on the wall.
    tools: bool,
}

/// A corner of three blended edges, which gets a ball.
struct Cap {
    v: usize,
    centre: Vec3,
    runs: [usize; 3],
    planes: [Frame; 3],
}

fn ball_of(body: &Body, cap: &Cap, r: f64) -> Surface {
    Surface::Sphere { frame: Frame::new(cap.centre, (body.vertices[cap.v] - cap.centre).normalized(), Vec3::X), radius: r }
}

/// A piece of space that's taken off or filled in: points whose hull holds it, and directions it may be told apart from others along.
struct Piece {
    hull: Vec<Vec3>,
    dirs: Vec<Vec3>,
    bounds: Aabb,
}

impl Piece {
    fn new(hull: Vec<Vec3>, dirs: Vec<Vec3>) -> Piece {
        let mut bounds = Aabb::EMPTY;
        hull.iter().for_each(|p| bounds.add(*p));
        Piece { hull, dirs, bounds }
    }

    /// Whether a plane square to one of these directions has this on one side and those points on the other, `gap` apart.
    fn apart_from(&self, points: &[Vec3], dirs: &[Vec3], gap: f64) -> bool {
        let reach = |points: &[Vec3], d: Vec3| points.iter().map(|p| p.dot(d)).fold((f64::MAX, f64::MIN), |(lo, hi), h| (lo.min(h), hi.max(h)));
        self.dirs.iter().chain(dirs).any(|&d| {
            let ((a0, a1), (b0, b1)) = (reach(&self.hull, d), reach(points, d));
            a1 + gap < b0 || b1 + gap < a0
        })
    }
}

fn corners_of_box(b: &Aabb) -> Vec<Vec3> {
    (0..8).map(|k| v3(if k & 1 == 0 { b.min.x } else { b.max.x }, if k & 2 == 0 { b.min.y } else { b.max.y }, if k & 4 == 0 { b.min.z } else { b.max.z })).collect()
}

/// Points whose hull holds a face.
fn points_round(body: &Body, index: &Index, f: usize) -> Vec<Vec3> {
    let face = &body.faces[f];
    let coedges = || face.loops.iter().flatten();
    if matches!(face.surface, Surface::Plane(_)) && coedges().all(|c| matches!(body.edges[c.edge].curve, Curve::Line { .. })) {
        return coedges().map(|c| body.vertices[body.start_vertex(*c)]).collect();
    }
    corners_of_box(&index.face_box(f))
}

/// Where a point is on a circle or an ellipse, from 0 to a full turn.
fn angle_on(curve: &Curve, p: Vec3) -> Option<f64> {
    let (frame, a, b) = match curve {
        Curve::Circle { frame, radius } => (frame, *radius, *radius),
        Curve::Ellipse { frame, major, minor } => (frame, *major, *minor),
        _ => return None,
    };
    let l = frame.to_local(p);
    let t = (l.y / b).atan2(l.x / a).rem_euclid(TAU);
    (curve.eval(t).dist(p) <= AGREE).then_some(t)
}

/// Whether two pieces of curves certainly stay `CLEAR` apart.
fn clear(a: (&Edge, f64, f64), b: (&Edge, f64, f64), depth: usize) -> bool {
    let ball = |(e, t0, t1): (&Edge, f64, f64)| (e.curve.eval((t0 + t1) / 2.0), e.curve.speed_bound() * (t1 - t0) / 2.0);
    let ((p, r), (q, s)) = (ball(a), ball(b));
    if p.dist(q) > r + s + CLEAR {
        return true;
    }
    if depth == 0 {
        return false;
    }
    let halves = |(_, t0, t1): (&Edge, f64, f64)| {
        let m = (t0 + t1) / 2.0;
        [(t0, m), (m, t1)]
    };
    if r >= s {
        halves(a).iter().all(|h| clear((a.0, h.0, h.1), b, depth - 1))
    } else {
        halves(b).iter().all(|h| clear(a, (b.0, h.0, h.1), depth - 1))
    }
}

/// Whether a point in the plane of this flat outline is inside it, or nearly.
fn within(outline: &[Vec3], normal: Vec3, p: Vec3) -> bool {
    let mut turned = 0.0;
    for (i, &a) in outline.iter().enumerate() {
        let b = outline[(i + 1) % outline.len()];
        let along = b - a;
        let s = ((p - a).dot(along) / along.norm2().max(1e-300)).clamp(0.0, 1.0);
        if (a + along * s).dist(p) <= CLEAR {
            return true;
        }
        let (u, v) = (a - p, b - p);
        turned += u.cross(v).dot(normal).atan2(u.dot(v));
    }
    turned.abs() > PI
}

/// The body with these edges rounded at `r`. `corners` has each run's section, `ends` how its tool was made to end, and `tools` are
/// those tools, which the round faces are taken from.
pub(super) fn fillet(body: &Body, index: &Index, runs: &[Run], corners: &[(usize, Vec<Vec2>, Corner, Section)], ends: &[[End; 2]], tools: &[&Body], r: f64) -> Option<Body> {
    if body.sheet {
        return None;
    }
    let plane_of = |f: usize| match body.faces[f].surface {
        Surface::Plane(frame) => Some(frame),
        _ => None,
    };
    for (run, (_, _, corner, section)) in runs.iter().zip(corners) {
        let [only] = run.members.as_slice() else { return None };
        let e = &body.edges[*only];
        if run.closed || section.circular || corner.through_edge || run.caps != [None, None] || (run.v0, run.v1) != (e.v0, e.v1) || run.faces[0] == run.faces[1] {
            return None;
        }
        if run.faces.iter().any(|f| plane_of(*f).is_none()) || corner.sides.iter().zip(run.faces).any(|(s, f)| s.face != f) {
            return None;
        }
    }
    let uses = body.edge_uses();
    let mut edges_at: HashMap<usize, Vec<usize>> = HashMap::default();
    for run in runs {
        for v in [run.v0, run.v1] {
            edges_at.entry(v).or_default();
        }
    }
    for (e, edge) in body.edges.iter().enumerate() {
        for v in [edge.v0, edge.v1] {
            if let Some(list) = edges_at.get_mut(&v) {
                list.push(e);
            }
        }
    }
    let run_of: HashMap<usize, usize> = runs.iter().enumerate().map(|(i, run)| (run.members[0], i)).collect();
    if run_of.len() != runs.len() {
        return None;
    }

    // The round face of each tool, with the edges along it where it touches the two faces.
    struct Round {
        face: Face,
        lines: [Edge; 2],
        /// Which side's line comes first round it.
        first: usize,
    }
    let mut rounds: Vec<Round> = Vec::with_capacity(runs.len());
    for (i, tool) in tools.iter().enumerate() {
        let (_, points, corner, section) = &corners[i];
        let mut round = tool.faces.iter().filter(|f| matches!(f.surface, Surface::Cylinder { .. }));
        let (face, None) = (round.next()?, round.next()) else { return None };
        let [outline] = face.loops.as_slice() else { return None };
        let on = |c: &Coedge, s: usize| {
            let e = &tool.edges[c.edge];
            matches!(e.curve, Curve::Line { dir, .. } if dir.dot(section.frame.z) > 1.0 - 1e-12) && [e.v0, e.v1].iter().all(|v| section.project(tool.vertices[*v]).dist(points[s + 1]) <= AGREE)
        };
        let [a, b] = [0, 1].map(|s| outline.iter().position(|c| on(c, s)));
        let (a, b) = (a?, b?);
        let mut face = face.clone();
        face.flipped = face.flipped != corner.convex;
        rounds.push(Round { face, lines: [a, b].map(|k| tool.edges[outline[k].edge].clone()), first: usize::from(b < a) });
    }

    let mut vertices = body.vertices.clone();
    let mut edges = body.edges.clone();
    // Both of a fillet's lines, as edges of the result: their ends are set with what's there.
    let lines: Vec<[usize; 2]> = rounds
        .iter()
        .map(|round| {
            [0, 1].map(|s| {
                edges.push(round.lines[s].clone());
                edges.len() - 1
            })
        })
        .collect();
    let along = |i: usize, s: usize| (corners[i].3.lift(corners[i].1[s + 1], 0.0), corners[i].3.frame.z);
    let meets = |(p, d): (Vec3, Vec3), o: Vec3, n: Vec3| {
        let slope = d.dot(n);
        (slope.abs() > 1e-6).then(|| p + d * ((o - p).dot(n) / slope))
    };
    let side_of = |i: usize, f: usize| runs[i].faces.iter().position(|g| *g == f);
    let convex = |i: usize| corners[i].2.convex;
    let away = |e: usize, v: usize| match body.edges[e].curve {
        Curve::Line { dir, .. } => Some(if body.edges[e].v0 == v { dir } else { -dir }),
        _ => None,
    };

    // A corner's new edge between two points, going the way a cut's does.
    let arc_between = |edges: &mut Vec<Edge>, vertices: &[Vec3], curve: &Curve, a: usize, b: usize| -> Option<usize> {
        let (ta, tb) = (angle_on(curve, vertices[a])?, angle_on(curve, vertices[b])?);
        let (t0, t1, v0, v1) = if (tb - ta).rem_euclid(TAU) < PI { (ta, tb, a, b) } else { (tb, ta, b, a) };
        let t1 = if t1 < t0 { t1 + TAU } else { t1 };
        edges.push(Edge { curve: curve.clone(), t0, t1, v0, v1 });
        Some(edges.len() - 1)
    };

    let mut stops: Vec<[Option<Stop>; 2]> = runs.iter().map(|_| [None, None]).collect();
    let mut caps: Vec<Cap> = Vec::new();
    // Where each corner of an outline is replaced by an edge: the corner, the face, and the edge.
    let mut arcs_in: HashMap<(usize, usize), usize> = HashMap::default();
    // An old edge's end moved along it.
    let mut shortened: Vec<(usize, usize, usize, Vec3)> = Vec::new();
    let mut pieces: Vec<Piece> = Vec::new();
    let mut places: Vec<usize> = edges_at.keys().copied().collect();
    places.sort_unstable();
    for &v in &places {
        let here = &edges_at[&v];
        let [_, _, _] = here.as_slice() else { return None };
        if here.iter().any(|e| body.edges[*e].v0 == body.edges[*e].v1 || uses[*e].as_slice().len() != 2) {
            return None;
        }
        let between = |f: usize, g: usize| here.iter().copied().find(|e| uses[*e].as_slice().iter().all(|u| u.0 == f || u.0 == g));
        let mut round: Vec<usize> = here.iter().filter_map(|e| run_of.get(e).copied()).collect();
        round.sort_unstable();
        let end_of = |i: usize| usize::from(runs[i].v1 == v);
        let corner = body.vertices[v];
        match round.as_slice() {
            &[i] => {
                let mut others = here.iter().flat_map(|e| uses[*e].as_slice().iter().map(|u| u.0)).filter(|f| !runs[i].faces.contains(f));
                let wall = others.next()?;
                if others.any(|f| f != wall) {
                    return None;
                }
                let plane = plane_of(wall)?;
                // A tool that stops square does so at a wall that's square to the edge, or for reasons of its own.
                if matches!(ends[i][end_of(i)], End::Flush) && plane.z.cross(corners[i].3.frame.z).norm() > 1e-9 {
                    return None;
                }
                let mut at = [0; 2];
                for s in 0..2 {
                    let p = meets(along(i, s), plane.origin, plane.z)?;
                    vertices.push(p);
                    at[s] = vertices.len() - 1;
                    shortened.push((between(runs[i].faces[s], wall)?, v, at[s], p));
                }
                let stands = (away(runs[i].members[0], v)?.dot(plane.z) > 0.0) != body.faces[wall].flipped;
                // Where the tool was made to end in this plane, it has the curve already.
                let in_plane = |v: usize| (tools[i].vertices[v] - plane.origin).dot(plane.z).abs() <= AGREE;
                let there = tools[i].edges.iter().find(|e| matches!(e.curve, Curve::Circle { .. } | Curve::Ellipse { .. }) && in_plane(e.v0) && in_plane(e.v1));
                let arc = match there {
                    Some(e) => arc_between(&mut edges, &vertices, &e.curve, at[0], at[1])?,
                    None => {
                        let Ssi::Curves { curves, .. } = ssi::intersect(&body.faces[wall].surface, &rounds[i].face.surface, &index.bounds) else { return None };
                        let [curve] = curves.as_slice() else { return None };
                        arc_between(&mut edges, &vertices, &curve.curve, at[0], at[1])?
                    }
                };
                arcs_in.insert((v, wall), arc);
                stops[i][end_of(i)] = Some(Stop { finish: Finish::Wall, plane: (plane.origin, plane.z), at, arc, tools: there.is_some() && (!convex(i) || stands) });
            }
            &[i, j] => {
                // Where both would stop short, as at a reflex corner, what's between them is a piece of its own, with its own name.
                let stops_short = |i: usize| !matches!(ends[i][end_of(i)], End::Extend(_));
                if convex(i) != convex(j) || stops_short(i) && stops_short(j) {
                    return None;
                }
                let shared = *runs[i].faces.iter().find(|f| runs[j].faces.contains(f))?;
                let [si, sj] = [side_of(i, shared)?, side_of(j, shared)?];
                let sharp = between(runs[i].faces[1 - si], runs[j].faces[1 - sj])?;
                // On the edge that stays sharp, and on the face they share.
                let other = plane_of(runs[j].faces[1 - sj])?;
                let out = meets(along(i, 1 - si), other.origin, other.z)?;
                let (q, d) = along(j, 1 - sj);
                let line = along(j, sj);
                let across = line.1.cross(plane_of(shared)?.z);
                let inner = meets(along(i, si), line.0, across)?;
                if (out - q - d * (out - q).dot(d)).norm() > AGREE || (inner - line.0 - line.1 * (inner - line.0).dot(line.1)).norm() > AGREE {
                    return None;
                }
                vertices.extend([out, inner]);
                let (out_at, inner_at) = (vertices.len() - 2, vertices.len() - 1);
                shortened.push((sharp, v, out_at, out));
                let Ssi::Curves { curves, .. } = ssi::intersect(&rounds[i].face.surface, &rounds[j].face.surface, &index.bounds) else { return None };
                let (a, b) = (away(runs[i].members[0], v)?, away(runs[j].members[0], v)?);
                // Halfway between them, square to what leads from one to the other.
                let curve = curves.iter().find(|c| matches!(c.curve, Curve::Ellipse { frame, .. } if frame.z.cross((a - b).normalized()).norm() < 1e-9))?;
                let arc = arc_between(&mut edges, &vertices, &curve.curve, out_at, inner_at)?;
                let plane = (corner, (a - b).normalized());
                for (i, s) in [(i, si), (j, sj)] {
                    let at = if s == 0 { [inner_at, out_at] } else { [out_at, inner_at] };
                    stops[i][end_of(i)] = Some(Stop { finish: Finish::Mitre, plane, at, arc, tools: false });
                }
            }
            &[a, b, c] => {
                let of = [a, b, c];
                if of.iter().any(|i| convex(*i) != convex(a)) {
                    return None;
                }
                let mut faces: Vec<usize> = Vec::new();
                for f in of.iter().flat_map(|i| runs[*i].faces) {
                    if !faces.contains(&f) {
                        faces.push(f);
                    }
                }
                let [f1, f2, f3] = faces.as_slice() else { return None };
                let mut planes = [plane_of(*f1)?, plane_of(*f2)?, plane_of(*f3)?];
                for (plane, f) in planes.iter_mut().zip(&faces) {
                    if body.faces[*f].flipped {
                        (plane.y, plane.z) = (-plane.y, -plane.z);
                    }
                }
                let [n1, n2, n3] = planes.map(|p| p.z);
                let det = n1.dot(n2.cross(n3));
                if det.abs() < 1e-6 {
                    return None;
                }
                let off = if convex(a) { -r } else { r };
                let [d1, d2, d3] = planes.map(|p| p.z.dot(p.origin) + off);
                let centre = (n2.cross(n3) * d1 + n3.cross(n1) * d2 + n1.cross(n2) * d3) / det;
                let touching = planes.map(|p| centre - p.z * off);
                let at = touching.map(|p| {
                    vertices.push(p);
                    vertices.len() - 1
                });
                let mut hull = vec![corner];
                hull.extend(touching);
                let mut dirs: Vec<Vec3> = planes.iter().map(|p| p.z).collect();
                dirs.push((corner - centre).normalized());
                for i in of {
                    let out = away(runs[i].members[0], v)?;
                    // Its plane across the edge lies between the edge's two ends.
                    let foot = (centre - corner).dot(out);
                    if foot <= CLEAR || foot >= runs[i].t1 - runs[i].t0 - CLEAR {
                        return None;
                    }
                    hull.push(corner + out * foot);
                    dirs.push(out);
                    let mut mine = [0; 2];
                    for s in 0..2 {
                        let k = faces.iter().position(|f| *f == runs[i].faces[s])?;
                        let (p, d) = along(i, s);
                        if (touching[k] - p - d * (touching[k] - p).dot(d)).norm() > AGREE {
                            return None;
                        }
                        mine[s] = at[k];
                    }
                    let normal = -out;
                    let curve = Curve::Circle { frame: Frame::new(centre, normal, normal.any_perpendicular()), radius: r };
                    let arc = arc_between(&mut edges, &vertices, &curve, mine[0], mine[1])?;
                    stops[i][end_of(i)] = Some(Stop { finish: Finish::Ball, plane: (centre, out), at: mine, arc, tools: false });
                }
                pieces.push(Piece::new(hull, dirs));
                caps.push(Cap { v, centre, runs: of, planes });
            }
            _ => return None,
        }
    }
    let stops: Vec<[Stop; 2]> = stops.into_iter().map(|[a, b]| Some([a?, b?])).collect::<Option<_>>()?;

    // Old edges end earlier, and the fillets' own lines where they stop. Each has to be left with some length.
    for (e, v, w, p) in shortened {
        let edge = &mut edges[e];
        let Curve::Line { origin, dir } = edge.curve else { return None };
        let t = (p - origin).dot(dir);
        if edge.curve.eval(t).dist(p) > AGREE {
            return None;
        }
        let was = if body.edges[e].v0 == v { body.edges[e].t0 } else { body.edges[e].t1 };
        if (t - was).abs() < CLEAR || (t - was) * if body.edges[e].v0 == v { 1.0 } else { -1.0 } < 0.0 {
            return None;
        }
        if body.edges[e].v0 == v {
            (edge.t0, edge.v0) = (t, w);
        } else {
            (edge.t1, edge.v1) = (t, w);
        }
        if edge.t1 - edge.t0 < CLEAR {
            return None;
        }
    }
    for (i, both) in lines.iter().enumerate() {
        for (s, &e) in both.iter().enumerate() {
            let edge = &mut edges[e];
            let Curve::Line { origin, dir } = edge.curve else { return None };
            [edge.v0, edge.v1] = [stops[i][0].at[s], stops[i][1].at[s]];
            [edge.t0, edge.t1] = [edge.v0, edge.v1].map(|v| (vertices[v] - origin).dot(dir));
            if edge.t1 - edge.t0 < CLEAR || runs[i].t1 - runs[i].t0 < CLEAR || [(edge.t0, edge.v0), (edge.t1, edge.v1)].iter().any(|(t, v)| edge.curve.eval(*t).dist(vertices[*v]) > AGREE) {
                return None;
            }
        }
    }

    // Which round of cuts, or of additions after those, each would have been made in.
    // A ball's tool is as big as its corner's block, and as its round face is taken to be.
    let mut balls: Vec<Aabb> = Vec::with_capacity(caps.len());
    for (cap, piece) in caps.iter().zip(&pieces) {
        let mut round = Body::default();
        let mut left: Vec<Edge> = cap.runs.iter().map(|i| edges[stops[*i][usize::from(runs[*i].v1 == cap.v)].arc].clone()).collect();
        let first = left.remove(0);
        let start = round.add_vertex(vertices[first.v0]);
        let (mut at, mut here) = (first.v1, round.add_vertex(vertices[first.v1]));
        let mut outline = vec![round.add_edge(first.curve, first.t0, first.t1, start, here)];
        while let Some(k) = left.iter().position(|e| e.v0 == at || e.v1 == at) {
            let e = left.remove(k);
            let ahead = e.v0 == at;
            at = if ahead { e.v1 } else { e.v0 };
            let next = if left.is_empty() { start } else { round.add_vertex(vertices[at]) };
            let (v0, v1) = if ahead { (here, next) } else { (next, here) };
            outline.push(Coedge { reversed: !ahead, ..round.add_edge(e.curve, e.t0, e.t1, v0, v1) });
            here = next;
        }
        let f = round.add_face(ball_of(body, cap, r), false, vec![outline], FaceTag { feature: 0, slot: 0 });
        let mut bounds = round.face_aabb(f);
        bounds.union(&piece.bounds);
        balls.push(bounds);
    }
    let mut round_of_run = vec![0; runs.len()];
    let mut round_of_ball = vec![0; caps.len()];
    let mut order: Vec<(bool, usize)> = Vec::new();
    let mut total = 0;
    for cutting in [true, false] {
        let mut these: Vec<(bool, usize)> = (0..runs.len()).filter(|i| convex(*i) == cutting).map(|i| (false, i)).collect();
        these.extend((0..caps.len()).filter(|k| convex(caps[*k].runs[0]) == cutting).map(|k| (true, k)));
        let boxes: Vec<Aabb> = these.iter().map(|&(ball, k)| if ball { balls[k] } else { tools[k].aabb() }).collect();
        for round in rounds_of_boxes(&boxes) {
            for t in round {
                let (ball, k) = these[t];
                if ball {
                    round_of_ball[k] = total;
                } else {
                    round_of_run[k] = total;
                }
                order.push((ball, k));
            }
            total += 1;
        }
    }

    // The old faces, with their outlines along the new lines and round the new ends.
    let mut made = Body { vertices, edges, tolerance: body.tolerance, ..Body::default() };
    let mut changed: Vec<usize> = Vec::new();
    // Each outline's edges, with the round each came in and the round it's replaced in, and where the outline starts.
    type Item = (Coedge, Option<usize>, Option<usize>);
    let mut outlines: Vec<Vec<(Vec<Item>, usize)>> = Vec::with_capacity(body.faces.len());
    for (f, face) in body.faces.iter().enumerate() {
        let mut of_face = Vec::with_capacity(face.loops.len());
        let mut touched = false;
        for outline in &face.loops {
            let mut items: Vec<Item> = Vec::with_capacity(outline.len() + 2);
            for &c in outline {
                match run_of.get(&c.edge) {
                    Some(&i) => {
                        items.push((Coedge { edge: lines[i][side_of(i, f)?], reversed: c.reversed }, None, Some(round_of_run[i])));
                        touched = true;
                    }
                    None => items.push((c, None, None)),
                }
                let v = body.end_vertex(c);
                if let Some(&arc) = arcs_in.get(&(v, f)) {
                    let i = edges_at[&v].iter().find_map(|e| run_of.get(e))?;
                    let from = made.end_vertex(c);
                    items.push((Coedge { edge: arc, reversed: made.edges[arc].v0 != from }, Some(round_of_run[*i]), None));
                    touched = true;
                }
            }
            of_face.push((items, 0));
        }
        if touched {
            changed.push(f);
        }
        outlines.push(of_face);
    }
    // The faces in the order the rounds would leave them in.
    #[derive(Clone, Copy, PartialEq)]
    enum Of {
        Old(usize),
        Run(usize),
        Ball(usize),
    }
    let mut sequence: Vec<Of> = (0..body.faces.len()).map(Of::Old).collect();
    for round in 0..total {
        let these: Vec<Of> = order.iter().filter(|(ball, k)| if *ball { round_of_ball[*k] } else { round_of_run[*k] } == round).map(|&(ball, k)| if ball { Of::Ball(k) } else { Of::Run(k) }).collect();
        // A wall that what's filled in ends flush with becomes one face with its end, as does one that what's taken off stood on. That one takes the place of
        // the last of those ends to be joined, which goes by the order of the edges beside them.
        let mut widened: Vec<(usize, usize, usize)> = Vec::new();
        let flush: Vec<(usize, usize, usize)> = these
            .iter()
            .filter_map(|x| if let Of::Run(i) = *x { Some(i) } else { None })
            .flat_map(|i| [(i, 0, runs[i].v0), (i, 1, runs[i].v1)])
            .collect();
        if !flush.is_empty() {
            let mut number: HashMap<usize, usize> = HashMap::default();
            if round > 0 {
                for x in &sequence {
                    let Of::Old(f) = *x else { continue };
                    for (items, start) in &outlines[f] {
                        for k in 0..items.len() {
                            let (c, born, _) = items[(start + k) % items.len()];
                            if born.is_none_or(|b| b < round) {
                                let next = number.len();
                                number.entry(c.edge).or_insert(next);
                            }
                        }
                    }
                }
            }
            let mut last: HashMap<usize, ((usize, bool), usize, usize)> = HashMap::default();
            for (i, end, v) in flush {
                let wall = edges_at[&v].iter().flat_map(|e| uses[*e].as_slice()).map(|u| u.0).find(|f| arcs_in.contains_key(&(v, *f)));
                let Some(f) = wall else { continue };
                let mut normal = plane_of(f)?.z;
                if body.faces[f].flipped {
                    normal = -normal;
                }
                if (away(runs[i].members[0], v)?.dot(normal) > 0.0) != convex(i) {
                    continue;
                }
                let beside = edges_at[&v].iter().filter(|e| uses[**e].as_slice().iter().any(|u| u.0 == f));
                let key = beside.map(|e| (if round > 0 { number.get(e).copied().unwrap_or(usize::MAX) } else { *e }, body.edges[*e].v1 == v)).min()?;
                if last.get(&f).is_none_or(|l| l.0 < key) {
                    last.insert(f, (key, i, end));
                }
            }
            widened = last.into_iter().map(|(f, (_, i, end))| (i, end, f)).collect();
            widened.sort_unstable();
        }
        sequence.retain(|x| !matches!(x, Of::Old(f) if widened.iter().any(|w| w.2 == *f)));
        for x in these {
            sequence.push(x);
            if let Of::Run(i) = x {
                sequence.extend(widened.iter().filter(|w| w.0 == i).map(|w| Of::Old(w.2)));
            }
        }
        // Each round has an outline start at the first edge that was there before and still is.
        for (items, start) in outlines.iter_mut().flatten() {
            let n = items.len();
            if let Some(k) = (0..n).map(|k| (*start + k) % n).find(|k| items[*k].1.is_none_or(|born| born < round) && items[*k].2 != Some(round)) {
                *start = k;
            }
        }
    }
    for (face, of_face) in body.faces.iter().zip(outlines) {
        let loops = of_face
            .into_iter()
            .map(|(mut items, start)| {
                items.rotate_left(start);
                items.into_iter().map(|x| x.0).collect()
            })
            .collect();
        made.faces.push(Face { loops, ..face.clone() });
    }
    // The round faces.
    for &(ball, k) in &order {
        if ball {
            continue;
        }
        let way = |s: usize| -> Option<bool> { Some(!body.faces[runs[k].faces[s]].loops.iter().flatten().find(|c| c.edge == runs[k].members[0])?.reversed) };
        let along = |s: usize| Some(Coedge { edge: lines[k][s], reversed: way(s)? });
        let round = &rounds[k];
        let x = along(round.first)?;
        let y = along(1 - round.first)?;
        let joining = |from: Coedge| {
            let end = usize::from(!from.reversed);
            let arc = stops[k][end].arc;
            (Coedge { edge: arc, reversed: made.edges[arc].v0 != made.end_vertex(from) }, end)
        };
        let ((after_x, _), (after_y, last)) = (joining(x), joining(y));
        // The tool's own outline starts with an end and goes on with `x`. Where that end isn't cut off, the outline still does.
        // A cut turns the tool's face over and its outline round, and then it starts where it's next cut.
        let outline = if convex(k) {
            let end = usize::from(!x.reversed);
            let stop = &stops[k][end];
            let later = match stop.finish {
                Finish::Wall => stop.tools,
                Finish::Ball => true,
                Finish::Mitre => stops.iter().enumerate().any(|(j, s)| j != k && round_of_run[j] > round_of_run[k] && s.iter().any(|s| s.arc == stop.arc)),
            };
            if later { vec![y, after_y, x, after_x] } else { vec![after_x, y, after_y, x] }
        } else if stops[k][last].tools {
            vec![after_y, x, after_x, y]
        } else {
            vec![x, after_x, y, after_y]
        };
        made.faces.push(Face { loops: vec![outline], ..round.face.clone() });
    }
    let mut whose_face: Vec<Of> = (0..body.faces.len()).map(Of::Old).chain(order.iter().filter(|x| !x.0).map(|x| Of::Run(x.1))).collect();
    for &(ball, k) in &order {
        if !ball {
            continue;
        }
        let cap = &caps[k];
        let mut left: Vec<Coedge> = Vec::with_capacity(3);
        for i in cap.runs {
            let end = usize::from(runs[i].v1 == cap.v);
            let arc = stops[i][end].arc;
            // The other way from the fillet's own.
            let used = made.faces.iter().flat_map(|f| f.loops.iter().flatten()).find(|c| c.edge == arc)?;
            left.push(used.flipped());
        }
        let mut outline = vec![left.remove(0)];
        while !left.is_empty() {
            let at = made.end_vertex(*outline.last()?);
            let next = left.iter().position(|c| made.start_vertex(*c) == at)?;
            outline.push(left.remove(next));
        }
        let lead = &tools[cap.runs[0]].faces.iter().find(|f| matches!(f.surface, Surface::Cylinder { .. }))?.tag;
        let f = made.add_face(ball_of(body, cap, r), !convex(cap.runs[0]), vec![outline], FaceTag { feature: lead.feature, slot: crate::build::SLOT_SEG_BASE });
        let meeting: Vec<usize> = cap.runs.iter().flat_map(|i| runs[*i].faces).collect();
        made.faces[f].origin = origin_between(body, &meeting);
        whose_face.push(Of::Ball(k));
    }

    // What's taken off and filled in along the edges, and whether anything else is near.
    for (i, run) in runs.iter().enumerate() {
        let (_, points, _, section) = &corners[i];
        let mut hull = vec![body.vertices[run.v0], body.vertices[run.v1]];
        hull.extend(stops[i].iter().flat_map(|s| s.at).map(|v| made.vertices[v]));
        let across = points[2] - points[1];
        let chord = section.lift(v2(-across.y, across.x), 0.0) - section.lift(v2(0.0, 0.0), 0.0);
        let [a, b] = [plane_of(run.faces[0])?.z, plane_of(run.faces[1])?.z];
        pieces.push(Piece::new(hull, vec![a, b, chord.normalized(), section.frame.z]));
    }
    let axes = [Vec3::X, Vec3::Y, Vec3::Z];
    let whose = |k: usize| -> (Vec<usize>, Vec<usize>) {
        match caps.get(k) {
            Some(cap) => (cap.runs.iter().flat_map(|i| runs[*i].faces).collect(), vec![cap.v]),
            None => (runs[k - caps.len()].faces.to_vec(), vec![runs[k - caps.len()].v0, runs[k - caps.len()].v1]),
        }
    };
    for (k, piece) in pieces.iter().enumerate() {
        let (own, at) = whose(k);
        let roomy = piece.bounds.inflated(CLEAR);
        for f in (0..body.faces.len()).filter(|f| !own.contains(f) && index.face_box_overlaps(*f, &roomy)) {
            let points = points_round(body, index, f);
            let normal = plane_of(f).map(|p| p.z);
            let ends_there = at.iter().any(|v| edges_at[v].iter().any(|e| uses[*e].as_slice().iter().any(|u| u.0 == f)));
            let apart = if ends_there {
                // It touches the face it runs out on, and the one beside a fillet it meets, but doesn't go through.
                let mut dirs: Vec<Vec3> = vec![normal?];
                if k >= caps.len() {
                    dirs.extend(stops[k - caps.len()].iter().map(|s| s.plane.1));
                }
                let flat = Piece { hull: piece.hull.clone(), dirs: Vec::new(), bounds: piece.bounds };
                let points = match normal {
                    // All of a flat face is at one height.
                    Some(n) if flat.apart_from(&points[..1], &[n], -TOL) => points[..1].to_vec(),
                    _ => points,
                };
                flat.apart_from(&points, &dirs, -TOL)
            } else {
                piece.apart_from(&points, &[normal.unwrap_or(Vec3::X), Vec3::X, Vec3::Y, Vec3::Z], CLEAR)
            };
            if !apart {
                return None;
            }
        }
        for (j, other) in pieces.iter().enumerate().take(k) {
            if whose(j).1.iter().any(|v| at.contains(v)) || !other.bounds.overlaps(&roomy) {
                continue;
            }
            let dirs: Vec<Vec3> = other.dirs.iter().copied().chain(axes).collect();
            if !piece.apart_from(&other.hull, &dirs, CLEAR) {
                return None;
            }
        }
    }

    // On each flat face that changed, the new edges keep clear of the others, and nothing is where it was trimmed.
    let first_new = body.edges.len();
    for &f in &changed {
        let normal = plane_of(f)?.z;
        let all: Vec<usize> = made.faces[f].loops.iter().flatten().map(|c| c.edge).collect();
        for &e in all.iter().filter(|e| **e >= first_new) {
            let a = &made.edges[e];
            for &g in &all {
                let b = &made.edges[g];
                if g == e || [b.v0, b.v1].iter().any(|v| *v == a.v0 || *v == a.v1) {
                    continue;
                }
                if !clear((a, a.t0, a.t1), (b, b.t0, b.t1), 24) {
                    return None;
                }
            }
        }
        let mut strips: Vec<([usize; 2], Vec<Vec3>)> = Vec::new();
        for (i, run) in runs.iter().enumerate() {
            if let Some(s) = side_of(i, f) {
                let at = [stops[i][0].at[s], stops[i][1].at[s]];
                strips.push((at, vec![body.vertices[run.v0], body.vertices[run.v1], made.vertices[at[1]], made.vertices[at[0]]]));
            }
        }
        for (&(v, _), &arc) in arcs_in.iter().filter(|x| x.0 .1 == f) {
            let at = [made.edges[arc].v0, made.edges[arc].v1];
            strips.push((at, vec![body.vertices[v], made.vertices[at[0]], made.vertices[at[1]]]));
        }
        for c in made.faces[f].loops.iter().flatten() {
            let v = made.start_vertex(*c);
            if strips.iter().any(|(own, strip)| !own.contains(&v) && within(strip, normal, made.vertices[v])) {
                return None;
            }
        }
    }

    let mut faces = Vec::with_capacity(made.faces.len());
    for x in &sequence {
        faces.push(made.faces[whose_face.iter().position(|w| w == x)?].clone());
    }
    made.faces = faces;
    made.compute_shells();
    let made = crate::boolean::simplify::simplify(made).ok()?;
    validate(&made).ok()?;
    crate::boolean::verify_meshable(&made, [body, body]).ok()?;

    // Whether a point is in what's taken off or filled in, and which. `Err` where it's too close to tell.
    let changed_at = |p: Vec3| -> std::result::Result<Option<bool>, ()> {
        let over = |h: f64| if h.abs() < 10.0 * TOL { Err(()) } else { Ok(h > 0.0) };
        for cap in &caps {
            let out = if convex(cap.runs[0]) { -1.0 } else { 1.0 };
            let mut inside = over(p.dist(cap.centre) - r)?;
            for plane in &cap.planes {
                inside &= over((p - plane.origin).dot(plane.z) * out)?;
            }
            for &i in &cap.runs {
                let (o, n) = stops[i][usize::from(runs[i].v1 == cap.v)].plane;
                inside &= over((o - p).dot(n))?;
            }
            if inside {
                return Ok(Some(convex(cap.runs[0])));
            }
        }
        for (i, run) in runs.iter().enumerate() {
            let (_, points, corner, section) = &corners[i];
            let Surface::Cylinder { frame, .. } = &rounds[i].face.surface else { return Err(()) };
            let (q, c) = (section.project(p), section.project(frame.origin));
            let out = if corner.convex { -1.0 } else { 1.0 };
            let across = points[2] - points[1];
            let chord = v2(-across.y, across.x).normalized();
            let chord = if chord.dot(points[0] - points[1]) > 0.0 { chord } else { chord * -1.0 };
            let mut inside = over(q.dist(c) - r)? & over((q - points[1]).dot(chord))?;
            for side in &corner.sides {
                inside &= over((q - corner.p).dot(side.normal) * out)?;
            }
            let middle = run.curve.eval((run.t0 + run.t1) / 2.0);
            for stop in &stops[i] {
                let (o, n) = stop.plane;
                inside &= over((p - o).dot(n) * (middle - o).dot(n).signum())?;
            }
            if inside {
                return Ok(Some(corner.convex));
            }
        }
        Ok(None)
    };
    let out = Index::new(&made);
    let mut rng = Rng::new(0xC0FFEE);
    for k in 0..40 {
        let p = if k % 2 == 0 {
            let b = &index.bounds;
            v3(rng.range(b.min.x, b.max.x), rng.range(b.min.y, b.max.y), rng.range(b.min.z, b.max.z))
        } else {
            // Somewhere in one of the pieces, or just beside it.
            let piece = &pieces[(k / 2) % pieces.len()];
            let weights: Vec<f64> = piece.hull.iter().map(|_| rng.range(0.0, 1.0)).collect();
            piece.hull.iter().zip(&weights).fold(Vec3::ZERO, |sum, (q, w)| sum + *q * *w) / weights.iter().sum::<f64>()
        };
        let want = match (changed_at(p), index.locate_in_body(p)) {
            (Err(()), _) | (_, BodyLoc::OnFace(_)) => continue,
            (Ok(Some(gone)), was) => {
                if gone != (was == BodyLoc::Inside) {
                    return None;
                }
                !gone
            }
            (Ok(None), was) => was == BodyLoc::Inside,
        };
        match out.locate_in_body(p) {
            BodyLoc::OnFace(_) => {}
            loc if (loc == BodyLoc::Inside) == want => {}
            _ => return None,
        }
    }
    Some(made)
}
