//! Corners no ball fits: where convex blends meet concave ones, where they come with different radii, or where more chamfers
//! meet than three. Each chain stops a little way back from the corner, and what's left open between them is filled with a
//! surface tangent to everything around it.

use super::*;
use crate::filling::{fill_hole, Side};

pub(super) struct Gap {
    /// How far from the corner each edge's chain stops.
    stops: Vec<(usize, f64)>,
    /// Round the corner, each face there with the edges it has there: the one its loop comes in on and the one it leaves by.
    sectors: Vec<(usize, usize, usize)>,
    /// Where the chains stopped, once they have.
    ends: Vec<Stop>,
    smooth: bool,
    /// Whether what's open is flat, and so are its edges.
    flat: bool,
}

/// The end of one chain, the way the corner's surface runs along it.
struct Stop {
    edge: usize,
    coedges: Vec<Coedge>,
    /// The face its far end is on.
    to: usize,
    patch: Arc<Patch>,
    v: f64,
    at_start: bool,
}

/// A side of the hole: its halves, or all of it where the hole is flat, and where it is.
struct Edging<'a> {
    coedges: Vec<Coedge>,
    side: Side<'a>,
}

/// The corner at a vertex where every edge is blended, each given as the end element of its chain, its radius or distance, and
/// how much of the element the corner may take. `level` is whether none of those sizes is changing as it gets there.
pub(super) fn gap_at(body: &Body, v: usize, here: &[(Element, f64, f64)], kind: Kind, level: bool) -> Result<Ball> {
    let refuse = |why: &str| Error::Unsupported(format!("blended edges meeting at a corner {why}, which needs a corner blend this kernel doesn't have yet")).at(body.vertices[v]);
    let point = body.vertices[v];
    let mut sectors = Vec::new();
    for (f, face) in body.faces.iter().enumerate() {
        for lp in &face.loops {
            for (i, a) in lp.iter().enumerate() {
                if body.start_vertex(a.flipped()) == v {
                    sectors.push((f, a.edge, lp[(i + 1) % lp.len()].edge));
                }
            }
        }
    }
    if sectors.len() != here.len() || sectors.iter().any(|s| s.1 == s.2 || ![s.1, s.2].iter().all(|e| here.iter().any(|x| x.0.edge == *e))) {
        return Err(refuse("in a way this can't follow"));
    }
    // How far from each edge its blend reaches on its faces, right at the corner, and how it bends across.
    let reach: Vec<(usize, f64, f64)> = here
        .iter()
        .map(|(e, size, _)| {
            let (a, b) = (out_normal(&body.faces[e.left], point), out_normal(&body.faces[e.right], point));
            let turn = a.cross(b).dot(leaving(body, e.edge, v)) * if e.start == v { 1.0 } else { -1.0 };
            match kind {
                Kind::Fillet(_) | Kind::Shaped(..) => (e.edge, size * (a.cross(b).norm().atan2(a.dot(b)) / 2.0).tan(), turn.signum() / size),
                Kind::Chamfer(_) | Kind::Ramp(_) | Kind::Bevel(..) => (e.edge, *size, 0.0),
            }
        })
        .collect();
    let reach_of = |e: usize| reach.iter().find(|x| x.0 == e).map_or((0.0, 0.0), |x| (x.1, x.2));
    // On each face, how far out along its two edges their blends' sides cross.
    let mut out: Vec<(usize, f64)> = Vec::new();
    // A smooth corner always has room to turn in.
    let mut exact = level && !matches!(kind, Kind::Shaped(..));
    for &(f, a, b) in &sectors {
        let (da, db) = (leaving(body, a, v), leaving(body, b, v));
        let n = out_normal(&body.faces[f], point);
        let angle = n.dot(db.cross(da)).atan2(db.dot(da)).rem_euclid(TAU);
        let ((ra, ka), (rb, kb)) = (reach_of(a), reach_of(b));
        // Where the sides are nearly in line, they hardly cross at all.
        let sin = if angle.sin().abs() < 0.2 { 0.2 * angle.sin().signum() } else { angle.sin() };
        out.push((a, (rb + ra * angle.cos()) / sin));
        out.push((b, (ra + rb * angle.cos()) / sin));
        let straight = |e: usize| matches!(body.edges[e].curve, Curve::Line { .. });
        // The chains can stop right where their sides cross, if the surfaces there can bend to suit both at once.
        exact &= sin == angle.sin() && sin > 0.0 && matches!(body.faces[f].surface, Surface::Plane(_)) && straight(a) && straight(b) && ((ka - kb) * angle.cos()).abs() <= 1e-9 * (ka.abs() + kb.abs());
        exact &= kind.is_fillet() || (ra - rb).abs() < 1e-12;
        exact &= sectors.iter().filter(|s| s.0 == f).count() == 1;
    }
    let largest = here.iter().map(|x| x.1).fold(0.0, f64::max);
    let mut stops = Vec::new();
    for (e, ..) in here {
        let list: Vec<f64> = out.iter().filter(|x| x.0 == e.edge).map(|x| x.1).collect();
        let (lo, hi) = list.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(*x), hi.max(*x)));
        exact &= hi - lo < 1e-9 * (1.0 + hi.abs()) && lo > 0.0;
        stops.push((e.edge, hi.max(0.0)));
    }
    let mut contacts = Vec::new();
    if exact {
        for &(f, _, b) in &sectors {
            let along = leaving(body, b, v);
            let inward = out_normal(&body.faces[f], point).cross(along);
            let t = stops.iter().find(|x| x.0 == b).map_or(0.0, |x| x.1);
            contacts.push((f, point + along * t + inward * reach_of(b).0, None));
        }
    } else {
        // Otherwise they stop further back, and the surface runs on from one side to the next over the face they share.
        for ((e, t), (_, _, share)) in stops.iter_mut().zip(here) {
            let edge = &body.edges[*e];
            let length = edge.curve.eval(edge.t0).dist(edge.curve.eval(edge.t1));
            let room = (share * length - *t).min(0.5 * largest);
            if room < 0.05 * largest {
                return Err(Error::InvalidInput(format!("{}: there's no room for its corner", too_big(kind))));
            }
            *t += room;
        }
    }
    // Chamfers stopping where their sides cross can leave a flat hole.
    let flat = exact && !kind.is_fillet() && {
        let c = contacts.iter().fold(Vec3::ZERO, |s, x| s + x.1) / contacts.len() as f64;
        let n = contacts.iter().enumerate().fold(Vec3::ZERO, |s, (i, x)| s + (x.1 - c).cross(contacts[(i + 1) % contacts.len()].1 - c));
        let m = contacts.iter().map(|x| (x.1 - c).cross(contacts[0].1 - c)).fold(n, |a, b| if b.norm() > a.norm() { b } else { a }).normalized();
        contacts.iter().all(|x| (x.1 - c).dot(m).abs() < 1e-9 * (1.0 + largest))
    };
    let mut between: Vec<FaceTag> = sectors.iter().map(|s| body.faces[s.0].tag).collect();
    between.sort_unstable();
    between.dedup();
    let copies = sectors.iter().map(|s| &body.faces[s.0].origin.copies).max().cloned().unwrap_or_default();
    Ok(Ball {
        center: point,
        radius: largest,
        side: 0.0,
        contacts,
        arcs: Vec::new(),
        between,
        copies,
        grooves: Vec::new(),
        also: Vec::new(),
        ends: Vec::new(),
        gap: Some(Gap { stops, sectors, ends: Vec::new(), smooth: kind.is_fillet(), flat }),
    })
}

impl Gap {
    /// Where along an element its chain stops, as a fraction, the corner being at its end or its start.
    pub(super) fn stop(&self, body: &Body, e: &Element, from_end: bool) -> Option<f64> {
        let d = self.stops.iter().find(|x| x.0 == e.edge)?.1;
        let corner = e.point(body, if from_end { 1.0 } else { 0.0 });
        let at = |s: f64| e.point(body, if from_end { 1.0 - s } else { s }).dist(corner);
        let mut hi = (1..=64).map(|k| k as f64 / 64.0).find(|s| at(*s) >= d)?;
        let mut lo = hi - 1.0 / 64.0;
        for _ in 0..60 {
            let m = (lo + hi) / 2.0;
            if at(m) < d {
                lo = m;
            } else {
                hi = m;
            }
        }
        let s = (lo + hi) / 2.0;
        Some(if from_end { 1.0 - s } else { s })
    }

    /// Takes the end of a chain, between its two sides' last vertices, and gives back how the chain's own face runs along it.
    pub(super) fn end_chain(&mut self, work: &mut Body, e: &Element, patch: Arc<Patch>, v: f64, at_start: bool, left: usize, right: usize) -> Result<Vec<Coedge>> {
        let curve = patch.iso_curve(v, false)?;
        let (t0, t1) = curve.domain();
        let shared = Curve::Spline(Arc::new(curve));
        let across = if self.flat {
            vec![work.add_edge(shared, t0, t1, left, right)]
        } else {
            let tm = (t0 + t1) / 2.0;
            let middle = work.add_vertex(shared.eval(tm));
            vec![work.add_edge(shared.clone(), t0, tm, left, middle), work.add_edge(shared, tm, t1, middle, right)]
        };
        let back: Vec<Coedge> = across.iter().rev().map(|c| c.flipped()).collect();
        // The chain's face runs across its start from left to right, and the corner's the other way. At its end it's reversed.
        let (own, corners, to) = if at_start { (across, back, e.left) } else { (back, across, e.right) };
        self.ends.push(Stop { edge: e.edge, coedges: corners, to, patch, v, at_start });
        Ok(own)
    }

    /// The faces that fill the hole, and the edges along the faces around it, which go into those.
    pub(super) fn fill(&self, work: &mut Body, body: &Body, index: &Index, ball: &Ball, kind: Kind, feature: u32) -> Result<Vec<Face>> {
        let lost = || Error::Internal("a corner's chains don't go round it".into());
        // The chains' ends in order round the hole.
        let mut order: Vec<usize> = vec![0];
        while order.len() <= self.ends.len() {
            let s = &self.ends[order[order.len() - 1]];
            let next = self.sectors.iter().find(|x| x.0 == s.to && x.2 == s.edge).ok_or_else(lost)?.1;
            order.push(self.ends.iter().position(|x| x.edge == next).ok_or_else(lost)?);
        }
        if order.pop() != Some(0) {
            return Err(lost());
        }
        let mut edging: Vec<Edging> = Vec::new();
        for (i, &k) in order.iter().enumerate() {
            let (s, next) = (&self.ends[k], &self.ends[order[(i + 1) % order.len()]]);
            let (patch, v, backward) = (s.patch.clone(), s.v, s.at_start);
            edging.push(Edging {
                coedges: s.coedges.clone(),
                side: Side(Box::new(move |x| {
                    let (p, du, dv) = patch.derivs(if backward { 1.0 - x } else { x }, v);
                    (p, du.cross(dv).normalized())
                })),
            });
            let (from, to) = (work.start_vertex(s.coedges[s.coedges.len() - 1].flipped()), work.start_vertex(next.coedges[0]));
            if from == to {
                continue;
            }
            // Over the face between, in line with both sides.
            let (p, q) = (work.vertices[from], work.vertices[to]);
            let heading = |s: &Stop, at_far_end: bool| -> Vec3 {
                let u = if at_far_end == s.at_start { 0.0 } else { 1.0 };
                let dv = s.patch.derivs(u, s.v).2.normalized();
                if s.at_start { -dv } else { dv }
            };
            let (a, b) = (heading(s, true), -heading(next, false));
            let turn = a.cross(b).norm().atan2(a.dot(b));
            let reach = p.dist(q) * if turn < 1e-3 { 1.0 / 3.0 } else { (2.0 / 3.0) * (turn / 4.0).tan() / (turn / 2.0).sin() };
            let mut curve = Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], vec![p, p + a * reach, q - b * reach, q], vec![1.0; 4])?;
            let face = &body.faces[s.to];
            if !matches!(face.surface, Surface::Plane(_)) {
                let points: Vec<Vec3> = (0..=64).map(|k| {
                    let mut x = curve.eval(k as f64 / 64.0);
                    for _ in 0..20 {
                        x -= out_normal(face, x) * out_sdf(face, x);
                    }
                    x
                }).collect();
                curve = Spline::through(&points)?;
            }
            let (t0, t1) = curve.domain();
            if (1..32).any(|k| index.locate_on_face(s.to, curve.eval(t0 + (t1 - t0) * k as f64 / 32.0), 5e-7) == FaceLoc::Outside) {
                return Err(Error::InvalidInput(format!("{}: there's no room for its corner", too_big(kind))));
            }
            let shared = Curve::Spline(Arc::new(curve.clone()));
            let tm = (t0 + t1) / 2.0;
            let middle = work.add_vertex(curve.eval(tm));
            let coedges = vec![work.add_edge(shared.clone(), t0, tm, from, middle), work.add_edge(shared, tm, t1, middle, to)];
            put_between(work, s.to, &coedges)?;
            edging.push(Edging {
                coedges,
                side: Side(Box::new(move |x| {
                    let p = curve.eval(t0 + (t1 - t0) * x);
                    (p, out_normal(face, p))
                })),
            });
        }
        let tag = FaceTag { feature, slot: SLOT_SEG_BASE + 1 };
        let origin = FaceOrigin { copies: ball.copies.clone(), between: ball.between.clone(), also: Vec::new() };
        let place = |work: &mut Body, surface: Surface, lp: Vec<Coedge>| -> Face {
            let chart = work.fit_face_chart(&surface, false, std::slice::from_ref(&lp));
            Face { surface, flipped: false, chart, loops: vec![lp], tag, origin: origin.clone() }
        };
        if self.flat {
            let lp: Vec<Coedge> = edging.iter().flat_map(|e| e.coedges.iter().copied()).collect();
            let corners: Vec<Vec3> = lp.iter().map(|c| work.vertices[work.start_vertex(*c)]).collect();
            let c = corners.iter().fold(Vec3::ZERO, |s, p| s + *p) / corners.len() as f64;
            let n = corners.iter().enumerate().fold(Vec3::ZERO, |s, (i, p)| s + (*p - c).cross(corners[(i + 1) % corners.len()] - c)).normalized();
            return Ok(vec![place(work, Surface::Plane(Frame::new(c, n, n.any_perpendicular())), lp)]);
        }
        let (coedges, sides): (Vec<Vec<Coedge>>, Vec<Side>) = edging.into_iter().map(|e| (e.coedges, e.side)).unzip();
        let patches = fill_hole(&sides, self.smooth, matches!(kind, Kind::Shaped(..)).then_some(0.5 * TOL))?;
        let n = patches.len();
        let centre = work.add_vertex(patches[0].eval(1.0, 1.0));
        let mut spokes = Vec::with_capacity(n);
        for (p, c) in patches.iter().zip(&coedges) {
            let curve = p.iso_curve(1.0, true)?;
            let (t0, t1) = curve.domain();
            let middle = work.start_vertex(c[1]);
            spokes.push(work.add_edge(Curve::Spline(Arc::new(curve)), t0, t1, middle, centre));
        }
        let mut faces = Vec::with_capacity(n);
        for (j, p) in patches.into_iter().enumerate() {
            let before = (j + n - 1) % n;
            let lp = vec![coedges[j][0], spokes[j], spokes[before].flipped(), coedges[before][1]];
            faces.push(place(work, Surface::Free { frame: Frame::WORLD, patch: Arc::new(p) }, lp));
        }
        Ok(faces)
    }
}
