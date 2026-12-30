//! Laying a sheet metal part out flat.
//!
//! The part is walked from one wall's face, on one side of the sheet, across each bend to the walls beyond. Each wall is
//! laid down where it would be with the bends before it undone, and each bend as its own face rolled out: a point `s`
//! round it from where it starts and `z` along its axis goes to its neutral line's length for that angle, and `z`. So a
//! bend can have notches and slots cut into it, as long as every edge of it runs along the axis or square round it,
//! which are the cuts that are square through the sheet and so are the same on both its sides.
//!
//! Two checks hold the result, neither of which knows how the walk went. By volume, the flat has to come to the part's own
//! volume and what the neutral lines add. By the area of its sides, the pieces have to meet only along the bend lines
//! they're joined at: two parts of the sheet that would lie against each other in the flat would otherwise run together
//! into one outline without a word.

use crate::sheet_metal::at3;
use coreshape::boolean::union;
use coreshape::build::extrude;
use coreshape::curve::Curve;
use coreshape::error::{Error, Result};
use coreshape::flat::flat_face_profile;
use coreshape::mass::mass_properties;
use coreshape::math::*;
use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::surface::Surface;
use coreshape::topo::{Body, Coedge, Face};
use std::collections::{HashMap, HashSet};

/// A sheet metal part laid out flat.
#[derive(Clone, Debug)]
pub struct FlatPattern {
    /// The flat part. It lies in `frame`, from z = 0 to the thickness.
    pub body: Body,
    /// Where the flat lies: on the plane of the face it was unfolded from, which stays where it is, with z into the sheet.
    pub frame: Frame,
    /// Its outline and holes on the side at z = 0, in `frame`'s x and y.
    pub outline: Vec<FlatEdge>,
    /// Where each bend is.
    pub bends: Vec<FlatBend>,
    pub thickness: f64,
    pub k_factor: f64,
}

/// A piece of a flat pattern's outline, in its frame's x and y.
#[derive(Clone, Debug, PartialEq)]
pub enum FlatEdge {
    Line { a: Vec2, b: Vec2 },
    /// From `a` to `b` about `center`, counter-clockwise seen from +z if `ccw`.
    Arc { center: Vec2, radius: f64, a: Vec2, b: Vec2, ccw: bool },
    /// Any other curve, as points along it.
    Points(Vec<Vec2>),
}

/// One bend in a flat pattern: its middle line, from `a` to `b` in the frame's x and y. A bend with something cut right
/// across it comes as several of these, under one name.
#[derive(Clone, Debug, PartialEq)]
pub struct FlatBend {
    /// The bend's name, `f3:bend.0`, which stays the same when dimensions change.
    pub name: String,
    pub a: Vec2,
    pub b: Vec2,
    /// How far it bends.
    pub degrees: f64,
    /// Its inner radius, 0 for a hem folded shut.
    pub radius: f64,
    /// Whether what's beyond it goes up, toward +z, when it's bent.
    pub up: bool,
    /// How wide its strip is in the flat: the length of its neutral line.
    pub width: f64,
    /// Where its neutral line is, as a fraction of the thickness from the inside.
    pub k_factor: f64,
}

/// A bend's name and k-factor, from a face of it.
pub(crate) type About<'a> = &'a dyn Fn(&Face) -> (String, f64);

/// Lays a sheet metal part out flat, from `seed`, a flat face on one side of its sheet, which stays where it is. A hem
/// folded shut covers the wall it's folded over, so if one stands on that side, it's laid out from the other.
pub(crate) fn flat_pattern(body: &Body, seed: usize, t: f64, k: f64, about: About, tag: u32) -> Result<FlatPattern> {
    if !(t > 0.0) {
        return Err(Error::InvalidInput(format!("a sheet's thickness has to be more than 0, not {t}")));
    }
    let Some(Surface::Plane(plane)) = body.faces.get(seed).map(|f| &f.surface) else {
        return Err(Error::InvalidInput("a flat pattern starts from a flat face".into()));
    };
    let laid = match lay(body, seed, t, about, tag) {
        Err(why) if has_shut_hem(body, t) => {
            let n = body.faces[seed].outward_normal(plane.origin);
            let tol = 1e-7 * body.aabb().diagonal().max(1.0);
            let behind = (0..body.faces.len()).filter(|&f| match &body.faces[f].surface {
                Surface::Plane(q) => body.faces[f].outward_normal(q.origin).dot(n) < -1.0 + 1e-9 && ((q.origin - plane.origin).dot(n) + t).abs() <= tol,
                _ => false,
            });
            let mut found = Err(match why {
                Error::Unsupported(text) => Error::Unsupported(format!("{text} (a hem folded shut covers the wall under it, so a part with some on both sides of a wall can't be laid flat)")),
                other => other,
            });
            for f in behind {
                if let Ok(laid) = lay(body, f, t, about, tag) {
                    found = Ok(Laid { bends: laid.bends.into_iter().map(|(a, b, bend)| (a, b, FlatBend { up: !bend.up, ..bend })).collect(), ..laid });
                    break;
                }
            }
            found
        }
        other => other,
    }?;
    // The flat's frame: on the starting face's plane, z into the sheet.
    let (start, _, _) = flat_face_profile(body, seed)?;
    let frame = Frame { origin: start.origin, x: start.x, y: -start.y, z: -start.z };
    let local = |p: Vec3| {
        let l = frame.to_local(p);
        v2(l.x, l.y)
    };
    let outline = outline_of(&laid.flat, &frame, 1e-7 * body.aabb().diagonal().max(1.0));
    let bends = laid.bends.into_iter().map(|(a, b, bend)| FlatBend { a: local(a), b: local(b), ..bend }).collect();
    Ok(FlatPattern { body: laid.flat, frame, outline, bends, thickness: t, k_factor: k })
}

/// The edges round the flat's side at z = 0 of its frame.
fn outline_of(flat: &Body, frame: &Frame, tol: f64) -> Vec<FlatEdge> {
    let local = |p: Vec3| {
        let l = frame.to_local(p);
        v2(l.x, l.y)
    };
    let on_bottom = |f: usize| match flat.faces[f].surface {
        Surface::Plane(pl) => pl.z.cross(frame.z).norm() < 1e-9 && (pl.origin - frame.origin).dot(frame.z).abs() <= tol,
        _ => false,
    };
    let mut outline = Vec::new();
    for (e, list) in flat.edge_uses().iter().enumerate() {
        if list.iter().filter(|u| on_bottom(u.0)).count() != 1 {
            continue;
        }
        let edge = &flat.edges[e];
        let (a, b) = (local(flat.vertices[edge.v0]), local(flat.vertices[edge.v1]));
        outline.push(match &edge.curve {
            Curve::Line { .. } => FlatEdge::Line { a, b },
            Curve::Circle { frame: around, radius } => FlatEdge::Arc { center: local(around.origin), radius: *radius, a, b, ccw: around.z.dot(frame.z) > 0.0 },
            other => {
                // Enough points that the lines between them stay within 0.005 of it.
                let at = |i: usize, n: usize| local(other.eval(edge.t0 + (edge.t1 - edge.t0) * i as f64 / n as f64));
                let mut n = 32;
                while n < 4096 && (0..n).any(|i| at(2 * i + 1, 2 * n).dist(at(i, n).lerp(at(i + 1, n), 0.5)) > 0.004) {
                    n *= 2;
                }
                FlatEdge::Points((0..=n).map(|i| at(i, n)).collect())
            }
        });
    }
    outline
}

/// Whether the part has a bend with no inside, as a hem folded shut has: half a turn at the sheet's thickness, with no
/// round face a thickness further in or out on the same axis.
fn has_shut_hem(body: &Body, t: f64) -> bool {
    let tol = 1e-7 * body.aabb().diagonal().max(1.0);
    body.faces.iter().any(|f| matches!(f.surface, Surface::Cylinder { radius, .. } if !f.flipped && (radius - t).abs() <= tol))
}

/// A part laid flat in its own space, and its bends' middle lines there.
struct Laid {
    flat: Body,
    bends: Vec<(Vec3, Vec3, FlatBend)>,
}

/// A bend that's been laid down.
struct Rolled {
    /// The motion that lays down what's beyond each of its edges along the axis.
    beyond: HashMap<usize, Frame>,
}

/// Somewhere to go on from: across `coedge` of face `from`, which `here` lays down.
struct Crossing {
    coedge: Coedge,
    from: usize,
    here: Frame,
}

fn lay(body: &Body, seed: usize, t: f64, about: About, tag: u32) -> Result<Laid> {
    let uses = body.edge_uses();
    let size = body.aabb().diagonal().max(1.0);
    let tol = 1e-7 * size;
    let other = |e: usize, f: usize| uses[e].iter().map(|u| u.0).find(|&g| g != f);
    let smooth = |e: usize, f: usize, g: usize| {
        let m = body.edges[e].eval_mid();
        body.faces[f].outward_normal(m).dot(body.faces[g].outward_normal(m)) > 1.0 - 1e-9
    };
    let same_motion = |a: &Frame, b: &Frame| {
        [v3(0.0, 0.0, 0.0), v3(size, 0.0, 0.0), v3(0.0, size, 0.0), v3(0.0, 0.0, size)].iter().all(|p| a.to_world(*p).dist(b.to_world(*p)) <= 1e-6 * size)
    };
    let closes = || Error::Unsupported("this sheet closes on itself, so laying it flat needs a rip somewhere: rip a wall, or make one of its bends a rip".into());
    let mut walls: HashMap<usize, Frame> = HashMap::new();
    let mut order = vec![seed];
    let mut rolled: Vec<Rolled> = Vec::new();
    let mut in_bend: HashMap<usize, usize> = HashMap::new();
    let mut queue: Vec<Crossing> = Vec::new();
    let cross_from = |f: usize, here: Frame, queue: &mut Vec<Crossing>| {
        for c in body.faces[f].loops.iter().flatten() {
            queue.push(Crossing { coedge: *c, from: f, here });
        }
    };
    walls.insert(seed, Frame::WORLD);
    cross_from(seed, Frame::WORLD, &mut queue);
    // The pieces laid down, and what the neutral lines add to the volume, on top of the part's own.
    let mut pieces: Vec<Body> = Vec::new();
    let mut around = 0.0;
    let mut bends: Vec<(Vec3, Vec3, FlatBend)> = Vec::new();
    let mut extra = 0.0;
    // The edges pieces are joined along, each once, with how long it is in the flat.
    let mut joints: HashMap<usize, f64> = HashMap::new();
    while let Some(Crossing { coedge: c, from: f, here }) = queue.pop() {
        let Some(g) = other(c.edge, f) else { continue };
        if !smooth(c.edge, f, g) {
            continue;
        }
        let mid = body.edges[c.edge].eval_mid();
        match &body.faces[g].surface {
            Surface::Plane(_) => {
                joints.insert(c.edge, edge_length(body, c.edge));
                match walls.get(&g) {
                    Some(already) if same_motion(already, &here) => {}
                    Some(_) => return Err(closes()),
                    None => {
                        walls.insert(g, here);
                        order.push(g);
                        cross_from(g, here, &mut queue);
                    }
                }
            }
            Surface::Cylinder { frame: axis, radius } => {
                if let Some(&at) = in_bend.get(&g) {
                    // Entered from another side: what's beyond it there has to be where this is.
                    if let Some(there) = rolled[at].beyond.get(&c.edge) {
                        if !same_motion(there, &here) {
                            return Err(closes());
                        }
                        joints.insert(c.edge, edge_length(body, c.edge));
                    }
                    continue;
                }
                if !matches!(body.edges[c.edge].curve, Curve::Line { .. }) {
                    return Err(Error::Unsupported(format!("the round face at {} goes on smoothly from a wall along a curve, so it isn't a bend", at3(mid))));
                }
                let (o, a) = (axis.origin, axis.z);
                let convex = !body.faces[g].flipped;
                // Its other side, round the same axis a thickness further in or out, unless it's folded shut.
                let partner = if convex { radius - t } else { radius + t };
                let paired = body.faces.iter().any(|h| match h.surface {
                    Surface::Cylinder { frame: ax, radius: rr } => {
                        (rr - partner).abs() <= tol && ax.z.cross(a).norm() < 1e-9 && (ax.origin - o).cross(a).norm() <= tol
                    }
                    _ => false,
                });
                if !paired && partner.abs() > tol {
                    return Err(Error::Unsupported(format!(
                        "the round face at {} isn't a bend, with the sheet's other side round the same axis: rounded edges can't be laid flat",
                        at3(mid)
                    )));
                }
                let inner = if convex { (radius - t).max(0.0) } else { *radius };
                let (name, k) = about(&body.faces[g]);
                let rho = inner + k * t;
                // From here, out of the face it's entered from, along the sheet, and the way round the axis that goes.
                let n = body.faces[f].outward_normal(mid);
                let (p, q) = (body.vertices[body.start_vertex(c)], body.vertices[body.end_vertex(c)]);
                let along = (q - p).normalized();
                let out = -n.cross(along).normalized();
                let radial = |p: Vec3| {
                    let d = p - o;
                    d - a * d.dot(a)
                };
                let sense = if a.cross(radial(p)).dot(out) > 0.0 { 1.0 } else { -1.0 };
                // The flat's y goes with x out of the face and z into the sheet.
                let y = (-n).cross(out);
                let roll = roll_out(body, &uses, g, (body.start_vertex(c), body.end_vertex(c)), (o, a * sense), (p, y), tol, &smooth)?;
                let mut beyond = HashMap::new();
                let mut width_at = 0.0f64;
                for (at, &h) in roll.faces.iter().enumerate() {
                    in_bend.insert(h, rolled.len());
                    // Its strip: each face's outline with angles made lengths.
                    let wire = |pts: &[Vec2]| -> Wire {
                        let q: Vec<Vec2> = pts.iter().map(|p| v2(p.x * rho, p.y)).collect();
                        let mut path = PathBuilder::new(q[0]);
                        for p in &q[1..] {
                            path = path.line_to(*p);
                        }
                        path.close()
                    };
                    let mut profile = Profile::new(wire(&roll.loops[at][0]));
                    for hole in &roll.loops[at][1..] {
                        profile = profile.with_hole(wire(hole));
                    }
                    profile.validate()?;
                    let strip = extrude(&profile, &Frame { origin: p, x: out, y, z: -n }, t, tag)?;
                    pieces.push(strip.transformed(&here));
                    around += length_round(&profile);
                    extra += profile.area() / rho * (rho - (inner + t / 2.0)) * t;
                    width_at = roll.loops[at][0].iter().map(|p| p.x).fold(width_at, f64::max);
                    // Where it goes on: past its edges along the axis, and across the ones square to it to more of itself.
                    let coedges = body.faces[h].loops.iter().flatten();
                    let points = roll.loops[at].iter().flat_map(|l| (0..l.len()).map(move |i| (l[i], l[(i + 1) % l.len()])));
                    for (d, (from, to)) in coedges.zip(points) {
                        let next = other(d.edge, h);
                        if (from.x - to.x).abs() > 1e-9 {
                            if next.is_some_and(|q| roll.faces.contains(&q)) {
                                joints.insert(d.edge, (from.x - to.x).abs() * rho);
                            }
                            continue;
                        }
                        let unbend = Frame::translation(out * (rho * from.x)).compose(&Frame::rotation(o, a * sense, -from.x));
                        let motion = here.compose(&unbend);
                        beyond.insert(d.edge, motion);
                        match next {
                            Some(q) if roll.faces.contains(&q) => {
                                joints.insert(d.edge, (from.y - to.y).abs());
                            }
                            Some(q) if smooth(d.edge, h, q) => {
                                joints.insert(d.edge, (from.y - to.y).abs());
                                queue.push(Crossing { coedge: *d, from: h, here: motion });
                            }
                            _ => {}
                        }
                    }
                }
                // Its middle line, wherever that's still in it, as pieces of several faces make one line.
                for (y0, y1) in across_at(&roll.loops, width_at / 2.0) {
                    let point = |v: f64| here.to_world(p + out * (rho * width_at / 2.0) + y * v);
                    bends.push((
                        point(y0),
                        point(y1),
                        FlatBend {
                            name: name.clone(),
                            a: v2(0.0, 0.0),
                            b: v2(0.0, 0.0),
                            degrees: width_at.to_degrees(),
                            radius: inner,
                            up: convex,
                            width: rho * width_at,
                            k_factor: k,
                        },
                    ));
                }
                rolled.push(Rolled { beyond });
            }
            _ => {
                return Err(Error::Unsupported(format!(
                    "the face at {} goes on smoothly from a wall but isn't flat or a bend, and only those can be laid flat so far",
                    at3(mid)
                )))
            }
        }
    }
    // Each wall, from its face on this side through the thickness, where it's laid down.
    let mut flat: Option<Body> = None;
    let mut put = |piece: &Body| -> Result<()> {
        flat = Some(match &flat {
            None => piece.clone(),
            Some(so_far) => union(so_far, piece)?,
        });
        Ok(())
    };
    for f in &order {
        let (frame, profile, _) = flat_face_profile(body, *f)?;
        let through = Frame { origin: frame.origin - frame.z * t, ..frame };
        around += length_round(&profile);
        put(&extrude(&profile, &walls[f].compose(&through), t, tag)?)?;
    }
    for piece in &pieces {
        put(piece)?;
    }
    let flat = flat.expect("the wall it starts from");
    let want = mass_properties(body).volume + extra;
    let mass = mass_properties(&flat);
    let got = mass.volume;
    if (got - want).abs() > 1e-6 * want.abs().max(1.0) {
        return Err(Error::Unsupported(format!(
            "laid flat this part comes to {got:.4}, where {want:.4} was expected: either not all of it is reached across bends from its first wall, two parts of it would lie over each other, or something isn't square through the sheet"
        )));
    }
    let sides = (around - 2.0 * joints.values().sum::<f64>()) * t;
    let area = 2.0 * got / t + sides;
    if (mass.area - area).abs() > 1e-6 * area.max(1.0) {
        return Err(Error::Unsupported(format!(
            "laid flat, two parts of this sheet would lie against each other along {:.4}, with no gap to cut between them",
            (area - mass.area) / (2.0 * t)
        )));
    }
    Ok(Laid { flat, bends })
}

/// How long a profile's outline and holes are together.
fn length_round(profile: &Profile) -> f64 {
    std::iter::once(&profile.outer).chain(&profile.holes).flat_map(|w| &w.segs).map(|s| s.length()).sum()
}

/// How long an edge is.
fn edge_length(body: &Body, e: usize) -> f64 {
    let edge = &body.edges[e];
    match &edge.curve {
        Curve::Line { .. } => body.vertices[edge.v0].dist(body.vertices[edge.v1]),
        Curve::Circle { radius, .. } => radius * (edge.t1 - edge.t0),
        Curve::Spline(s) => s.length(edge.t0, edge.t1),
        other => {
            let n = 4096;
            let at = |i: usize| other.eval(edge.t0 + (edge.t1 - edge.t0) * i as f64 / n as f64);
            (0..n).map(|i| at(i).dist(at(i + 1))).sum()
        }
    }
}

/// A bend's faces, and each one's outline and holes rolled out, as points: x the angle round from where the bend is
/// entered, y along the axis.
struct Roll {
    faces: Vec<usize>,
    loops: Vec<Vec<Vec<Vec2>>>,
}

/// Rolls out a bend from its face `g`, entered across the edge between vertices `near`: every face of it that's round the
/// same axis `(o, a)`, on the same side of the sheet and with the same name. Angles go round `a`, and lengths along
/// `y` from `origin`.
#[allow(clippy::too_many_arguments)]
fn roll_out(
    body: &Body,
    uses: &[Vec<(usize, usize, usize, bool)>],
    g: usize,
    near: (usize, usize),
    (o, a): (Vec3, Vec3),
    (origin, y): (Vec3, Vec3),
    tol: f64,
    smooth: &dyn Fn(usize, usize, usize) -> bool,
) -> Result<Roll> {
    let Surface::Cylinder { radius, .. } = body.faces[g].surface else { unreachable!("a bend is round") };
    let alike = |h: usize| {
        let f = &body.faces[h];
        f.tag == body.faces[g].tag
            && (&f.origin.copies, &f.origin.between) == (&body.faces[g].origin.copies, &body.faces[g].origin.between)
            && matches!(f.surface, Surface::Cylinder { frame: ax, radius: rr } if (rr - radius).abs() <= tol && ax.z.cross(a).norm() < 1e-9 && (ax.origin - o).cross(a).norm() <= tol)
    };
    // How far round each vertex is, from where the bend is entered.
    let mut angle: HashMap<usize, f64> = HashMap::from([(near.0, 0.0), (near.1, 0.0)]);
    let (mut faces, mut loops) = (Vec::new(), Vec::new());
    let mut seen = HashSet::from([g]);
    let mut queue = vec![g];
    while let Some(h) = queue.pop() {
        // Each edge as the angle it goes round by.
        let step = |c: &Coedge| -> Result<f64> {
            let edge = &body.edges[c.edge];
            let way = if c.reversed { -1.0 } else { 1.0 };
            match &edge.curve {
                Curve::Line { dir, .. } if dir.cross(a).norm() < 1e-9 => Ok(0.0),
                Curve::Circle { frame, .. } if frame.z.cross(a).norm() < 1e-9 && (frame.origin - o).cross(a).norm() <= tol => {
                    Ok(way * frame.z.dot(a).signum() * (edge.t1 - edge.t0))
                }
                _ => Err(Error::Unsupported(format!(
                    "the bend has something cut across it or into it at {} that isn't square through the sheet: only cuts along the bend's axis or square to it can be laid flat so far",
                    at3(edge.eval_mid())
                ))),
            }
        };
        for lp in &body.faces[h].loops {
            for c in lp {
                step(c)?;
            }
        }
        // Every loop has to be tied to what's known: the outline is, by the edge it was reached across, and a hole by a line
        // straight across from a corner of it.
        let mut laid = Vec::new();
        for lp in &body.faces[h].loops {
            let known = lp.iter().position(|c| angle.contains_key(&body.start_vertex(*c)));
            let first = known.unwrap_or(0);
            let mut at = match known {
                Some(i) => angle[&body.start_vertex(lp[i])],
                None => {
                    // A hole's corner, from any corner known on this face, which is no more than half a turn across.
                    let from = body.faces[h].loops[0].iter().map(|c| body.start_vertex(*c)).find(|v| angle.contains_key(v)).expect("the outline came first");
                    let radial = |v: usize| {
                        let d = body.vertices[v] - o;
                        d - a * d.dot(a)
                    };
                    let (u, v) = (radial(from), radial(body.start_vertex(lp[0])));
                    let turn = u.cross(v).dot(a).atan2(u.dot(v));
                    let (lo, hi) = body.faces[h].loops[0].iter().filter_map(|c| angle.get(&body.start_vertex(*c))).fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(*x), hi.max(*x)));
                    let whole = angle[&from] + turn;
                    [whole, whole + TAU, whole - TAU].into_iter().find(|x| *x >= lo - 1e-9 && *x <= hi + 1e-9).unwrap_or(whole)
                }
            };
            let mut points = vec![v2(0.0, 0.0); lp.len()];
            for i in 0..lp.len() {
                let j = (first + i) % lp.len();
                let v = body.start_vertex(lp[j]);
                points[j] = v2(at, (body.vertices[v] - origin).dot(y));
                angle.entry(v).or_insert(at);
                at += step(&lp[j])?;
            }
            laid.push(points);
        }
        for c in body.faces[h].loops.iter().flatten() {
            for u in &uses[c.edge] {
                if u.0 != h && alike(u.0) && smooth(c.edge, h, u.0) && seen.insert(u.0) {
                    queue.push(u.0);
                }
            }
        }
        faces.push(h);
        loops.push(laid);
    }
    Ok(Roll { faces, loops })
}

/// Where the line at angle `x` is inside any of the rolled out faces, as stretches along the axis, joined where they meet.
fn across_at(faces: &[Vec<Vec<Vec2>>], x: f64) -> Vec<(f64, f64)> {
    let mut out: Vec<(f64, f64)> = Vec::new();
    // Between two faces, the middle line is an edge of both, so it's looked at a little to one side.
    let x = x * (1.0 - 1e-6);
    for loops in faces {
        let mut cuts = Vec::new();
        for l in loops {
            for i in 0..l.len() {
                let (p, q) = (l[i], l[(i + 1) % l.len()]);
                if (p.x > x) != (q.x > x) {
                    cuts.push(p.y + (q.y - p.y) * (x - p.x) / (q.x - p.x));
                }
            }
        }
        cuts.sort_by(f64::total_cmp);
        out.extend(cuts.chunks_exact(2).map(|w| (w[0], w[1])));
    }
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut joined: Vec<(f64, f64)> = Vec::new();
    for (a, b) in out {
        match joined.last_mut() {
            Some(last) if a <= last.1 + 1e-8 => last.1 = last.1.max(b),
            _ => joined.push((a, b)),
        }
    }
    joined
}
