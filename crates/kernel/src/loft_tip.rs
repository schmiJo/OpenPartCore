//! A thin loft to a point: the wall round an outline, taken to a point with the hollow stopping short of it.
//!
//! What's drawn, the outline and the point, is one side of the wall or runs through it. Each of the wall's two sides is a
//! loft of its own, through its own outlines to a point of its own. Near its tip a loft is a cone, and across that cone the
//! wall is as thick as it is across a section, so its inside comes to a point where the cone is only wide enough for the
//! wall: at the middle of the biggest circle that fits in it, with a radius of the thickness. The tip above that is solid.
//! An outside goes past the drawn point, by the same rule the other way. So a circle to a point is a cone inside a cone,
//! the wall as thick across all the way, and a rectangle a pyramid inside a pyramid. A tip rounded over is level there and
//! no cone, and its sides are straight above and below the drawn point, as far from it as the wall is thick there.

use crate::boolean::classify::{BodyLoc, Index};
use crate::build::{SLOT_END_CAP, SLOT_START_CAP};
use crate::error::{Error, Result};
use crate::loft::*;
use crate::math::*;
use crate::patch::Patch;
use crate::profile::{Profile, Wire};
use crate::spline::Hom;
use crate::topo::Body;
use crate::validate::validate;
use std::sync::Arc;

/// One section of a thin loft to a point: the outline that's drawn, the ring that's its wall, and their plane.
#[derive(Clone, Copy)]
pub struct WallSection<'a> {
    pub drawn: &'a Wire,
    pub ring: &'a Profile,
    pub frame: Frame,
}

fn bad<T>(why: String) -> Result<T> {
    Err(Error::InvalidProfile(format!("loft: {why}")))
}

/// The outline of the cone a loft makes at one of its points, seen from that point: how far its sides go from it in a set
/// step along the loft.
fn cone_at(sides: &[Arc<Patch>], tip: Vec3, at_end: bool) -> Vec<Chain> {
    sides
        .iter()
        .map(|patch| {
            let (degree, _) = patch.degree();
            let (columns, rows) = patch.count();
            let (last, next) = if at_end { (rows - 1, rows - 2) } else { (0, 1) };
            let row: Vec<Hom> = (0..columns)
                .map(|c| {
                    let (p, w) = (patch.points()[c * rows + next], patch.weights()[c * rows + next]);
                    Hom { a: (p - tip) * w, w: patch.weights()[c * rows + last] }
                })
                .collect();
            let spans: Vec<Vec<Hom>> = (0..(columns - 1) / degree).map(|s| row[s * degree..=(s + 1) * degree].to_vec()).collect();
            let breaks = (0..=spans.len()).map(|i| i as f64 / spans.len() as f64).collect();
            Chain { spans, breaks, id: 0 }
        })
        .collect()
}

/// The biggest circle inside an outline in the plane square to `z`: its middle and radius. Where several are as big, as
/// along a rectangle, it's the one nearest the outline's middle.
///
/// From a start inside, the nearest point of each of the outline's pieces bounds how far the circle can grow, as a line
/// square to the way there does. The best circle for those lines is found exactly, the outline looked at again from its
/// middle, and so on, which ends at once for straight sides and closes in quickly for round ones.
fn biggest_circle(outline: &[Chain], z: Vec3) -> Option<(Vec3, f64)> {
    let x = z.any_perpendicular();
    let y = z.cross(x);
    let flat = |p: Vec3| v2(p.dot(x), p.dot(y));
    let level: Vec<Chain> = outline
        .iter()
        .map(|c| Chain { spans: c.spans.iter().map(|h| h.iter().map(|q| Hom { a: q.a - z * q.a.dot(z), w: q.w }).collect()).collect(), breaks: c.breaks.clone(), id: c.id })
        .collect();
    let polygon: Vec<Vec2> = level.iter().flat_map(|c| c.spans.iter().flat_map(|h| (0..16).map(|i| flat(bezier_at(h, i as f64 / 16.0).point())))).collect();
    let count = polygon.len();
    let inside = |p: Vec2| {
        let mut odd = false;
        for i in 0..count {
            let (a, b) = (polygon[i], polygon[(i + 1) % count]);
            if (a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y - a.y) / (b.y - a.y) * (b.x - a.x) {
                odd = !odd;
            }
        }
        odd
    };
    let rough = |p: Vec2| if inside(p) { polygon.iter().map(|q| q.dist(p)).fold(f64::INFINITY, f64::min) } else { 0.0 };
    let (lo, hi) = polygon.iter().fold((polygon[0], polygon[0]), |(lo, hi), p| (v2(lo.x.min(p.x), lo.y.min(p.y)), v2(hi.x.max(p.x), hi.y.max(p.y))));
    let size = lo.dist(hi);
    // The middle, by area, or on a grid where there's a good deal more room elsewhere.
    let (mut area, mut middle) = (0.0, v2(0.0, 0.0));
    for i in 0..count {
        let (a, b) = (polygon[i] - polygon[0], polygon[(i + 1) % count] - polygon[0]);
        area += a.cross(b);
        middle = middle + (a + b) * (a.cross(b) / 3.0);
    }
    let mut at = polygon[0] + middle / area;
    let mut room = rough(at);
    let steps = 32;
    for i in 1..steps {
        for j in 1..steps {
            let p = v2(lo.x + (hi.x - lo.x) * i as f64 / steps as f64, lo.y + (hi.y - lo.y) * j as f64 / steps as f64);
            let r = rough(p);
            if r > 1.05 * room {
                (at, room) = (p, r);
            }
        }
    }
    if !(room > 0.0) {
        return None;
    }
    // Every line there so far: a point on it, and which way is in.
    let clearance = |p: Vec2| -> (f64, Vec<(Vec2, Vec2)>) {
        let from = x * p.x + y * p.y;
        let near: Vec<(Vec2, Vec2)> = level
            .iter()
            .flat_map(|c| c.spans.iter().map(|h| Chain { spans: vec![h.clone()], breaks: vec![0.0, 1.0], id: 0 }))
            .map(|c| flat(c.closest(from).1))
            .map(|q| (q, (p - q).normalized()))
            .collect();
        (near.iter().map(|n| n.0.dist(p)).fold(f64::INFINITY, f64::min), near)
    };
    let (mut best, mut lines) = clearance(at);
    let mut reach = 0.5 * room;
    for _ in 0..200 {
        // The most room those lines leave within reach, and of the places with that much, the one nearest here.
        let mut bounds = lines.clone();
        bounds.extend([v2(1.0, 0.0), v2(-1.0, 0.0), v2(0.0, 1.0), v2(0.0, -1.0)].map(|n| (at - n * reach, n)));
        let four = bounds.len() - 4;
        // A line that's a bound on where, and not on how much room: its room is counted from far behind it.
        let far = |i: usize| if i < four { 0.0 } else { 10.0 * size };
        let value = |p: Vec2| bounds.iter().enumerate().map(|(i, (q, n))| (p - *q).dot(*n) * if i < four { 1.0 } else { 1e6 } + far(i)).fold(f64::INFINITY, f64::min);
        let mut top = value(at);
        let n = bounds.len();
        for i in 0..n {
            for j in i + 1..n {
                for k in j + 1..n {
                    // Where three of them leave the same room r: n . p - r = n . q for each.
                    let rows = [i, j, k].map(|l| (bounds[l].1, if l < four { 1.0 } else { 0.0 }, bounds[l].1.dot(bounds[l].0)));
                    let det = |c: [[f64; 3]; 3]| c[0][0] * (c[1][1] * c[2][2] - c[1][2] * c[2][1]) - c[0][1] * (c[1][0] * c[2][2] - c[1][2] * c[2][0]) + c[0][2] * (c[1][0] * c[2][1] - c[1][1] * c[2][0]);
                    let m = rows.map(|(n, r, d)| [n.x, n.y, -r, d]);
                    let whole = det(m.map(|r| [r[0], r[1], r[2]]));
                    if whole.abs() < 1e-9 {
                        continue;
                    }
                    let p = v2(det(m.map(|r| [r[3], r[1], r[2]])) / whole, det(m.map(|r| [r[0], r[3], r[2]])) / whole);
                    top = top.max(value(p));
                }
            }
        }
        let slack = 1e-12 * size;
        let good = |p: Vec2| value(p) >= top - 4.0 * slack;
        let mut found: Option<Vec2> = good(at).then_some(at);
        let mut consider = |p: Vec2| {
            if p.x.is_finite() && p.y.is_finite() && good(p) && found.is_none_or(|f| p.dist(at) < f.dist(at)) {
                found = Some(p);
            }
        };
        let line = |i: usize| if i < four { (bounds[i].1, bounds[i].1.dot(bounds[i].0) + top - slack) } else { (bounds[i].1, bounds[i].1.dot(bounds[i].0)) };
        for i in 0..n {
            let (a, d) = line(i);
            consider(at + a * (d - a.dot(at)));
            for j in i + 1..n {
                let (b, e) = line(j);
                let c = a.cross(b);
                if c.abs() > 1e-9 {
                    consider(v2((d * b.y - e * a.y) / c, (a.x * e - b.x * d) / c));
                }
            }
        }
        let Some(p) = found else { break };
        let (r, more) = clearance(p);
        if inside(p) && r > best + 1e-13 * size {
            (at, best) = (p, r);
            lines = more;
        } else {
            // No better there, as an outline that bends away from its lines can leave it: look closer to here.
            reach *= 0.25;
            if reach < 1e-13 * size {
                break;
            }
        }
    }
    Some((x * at.x + y * at.y, best))
}

/// Lofts a thin wall round an outline to a point at either end, or both: see the top of this file for where its two sides
/// end. `inside` and `outside` are how far the wall reaches from what's drawn.
pub fn loft_walls_to_point(sections: &[WallSection], from: Option<Vec3>, to: Option<Vec3>, (inside, outside): (f64, f64), options: &LoftOptions, feature: u32) -> Result<Body> {
    if options.closed || !options.guides.is_empty() {
        return bad("a thin wall to a point can't go round in a ring or along guides".into());
    }
    if sections.is_empty() || (from.is_none() && to.is_none()) {
        return bad("a thin wall to a point needs an outline and a point".into());
    }
    if let Some(k) = sections.iter().position(|s| s.ring.holes.len() != 1) {
        return bad(format!("a wall along an open curve can't go to a point, as it's as thick there as anywhere: section {k} is one"));
    }
    if !options.starts.is_empty() && options.starts.len() != sections.len() {
        return bad(format!("it has {} sections and starts for {}", sections.len(), options.starts.len()));
    }
    // Where each outline starts, if that was given, on the side of the wall that's `by` inside what's drawn.
    let starts = |by: f64| -> Result<Vec<Option<Vec3>>> {
        if options.starts.iter().all(|s| s.is_none()) {
            return Ok(Vec::new());
        }
        let mut list = vec![None; usize::from(from.is_some())];
        for (k, (s, p)) in sections.iter().zip(&options.starts).enumerate() {
            let Some(p) = *p else {
                list.push(None);
                continue;
            };
            let line = s.drawn.segs.iter().map(|x| Chain::of(x, &s.frame)).collect::<Result<Vec<_>>>()?;
            let on = start_on(&line, p, k).or_else(bad)?;
            let inward = if s.drawn.signed_area() < 0.0 { -by } else { by };
            let size = line.iter().map(|c| c.length()).sum::<f64>().max(1.0);
            list.push(Some(on + beside_line(&line, on, s.frame.z, 1e-6 * size) * inward));
        }
        list.extend(to.map(|_| None));
        Ok(list)
    };
    let through = |outline: &dyn Fn(&WallSection) -> Profile, tips: [Option<Vec3>; 2], by: f64| -> Result<(Body, Vec<Arc<Patch>>)> {
        let options = LoftOptions { starts: starts(by)?, ..options.clone() };
        let outlines: Vec<Profile> = sections.iter().map(outline).collect();
        let mut list: Vec<Section> = tips[0].iter().map(|p| Section::Point(*p)).collect();
        list.extend(outlines.iter().zip(sections).map(|(p, s)| Section::Outline(p, s.frame)));
        list.extend(tips[1].iter().map(|p| Section::Point(*p)));
        loft_with(&list, &options, None, feature)
    };
    let tips = [from, to];
    let (_, drawn) = through(&|s| Profile::new(s.drawn.clone()), tips, 0.0)?;
    // Each side's own points, `by` inside what's drawn, or outside it if that's negative.
    let own = |by: f64| -> Result<[Option<Vec3>; 2]> {
        let mut out = [None, None];
        for (e, tip) in tips.iter().enumerate() {
            let Some(tip) = *tip else { continue };
            let next = if e == 0 { &sections[0] } else { &sections[sections.len() - 1] };
            let back = if (next.frame.origin - tip).dot(next.frame.z) >= 0.0 { next.frame.z } else { -next.frame.z };
            let round = matches!(if e == 0 { options.start } else { options.end }, LoftEnd::Round(_));
            let own = if by == 0.0 {
                tip
            } else if round {
                tip + back * by
            } else {
                let cone = cone_at(&drawn, tip, e == 1);
                let heights: Vec<f64> = cone.iter().map(|c| c.start().dot(back)).collect();
                let height = heights.iter().sum::<f64>() / heights.len() as f64;
                let Some((middle, room)) = biggest_circle(&cone, back).filter(|_| height > 0.0) else {
                    return bad("it comes to its point flat, so a wall has no way to end there: it can be rounded over instead".into());
                };
                tip + (middle + back * height) * (by / room)
            };
            if !((next.frame.origin - own).dot(back) > MIN_FEATURE) {
                return bad(format!("it's too slim near its point for a wall {by} thick: the hollow would end {:.4} past its last section, on the wrong side", (own - next.frame.origin).dot(back)));
            }
            out[e] = Some(own);
        }
        Ok(out)
    };
    let (inner, inner_sides) = through(&|s| Profile::new(s.ring.holes[0].reversed()), own(inside)?, inside)?;
    let (outer, _) = through(&|s| Profile::new(s.ring.outer.clone()), own(-outside)?, -outside)?;
    stays_inside(sections, &inner_sides, &outer)?;

    // The outer solid with the inner one turned inside out in it. Where both have a cap they have it on one plane, and it's
    // one face with a hole.
    let mut body = Body::side_by_side(&[&outer, &inner]);
    let own_faces = outer.faces.len();
    let is_cap = |slot: u32| slot == SLOT_START_CAP || slot == SLOT_END_CAP;
    let mut holes: Vec<(u32, Vec<_>)> = Vec::new();
    for f in &mut body.faces[own_faces..] {
        f.flipped = !f.flipped;
        for l in &mut f.loops {
            l.reverse();
            l.iter_mut().for_each(|c| *c = c.flipped());
        }
        if is_cap(f.tag.slot) {
            holes.push((f.tag.slot, std::mem::take(&mut f.loops)));
        }
    }
    let mut at = 0;
    body.faces.retain(|f| {
        at += 1;
        at <= own_faces || !is_cap(f.tag.slot)
    });
    for (slot, loops) in holes {
        let Some(cap) = body.faces[..own_faces].iter_mut().find(|f| f.tag.slot == slot) else {
            return bad("its two sides don't end on one plane".into());
        };
        cap.loops.extend(loops);
    }
    for f in 0..own_faces {
        if is_cap(body.faces[f].tag.slot) {
            let face = &body.faces[f];
            let chart = body.fit_face_chart(&face.surface, face.flipped, &face.loops);
            body.faces[f].chart = chart;
        }
    }
    body.compute_shells();
    validate(&body).map_err(Error::InvalidBody)?;
    Ok(body)
}

/// Refuses a hollow that comes out through its wall, or leaves less than half of it somewhere, which an outline with a
/// corner turned in can do, or sections far from in line: measured square to the wall's outside, against the least there is
/// at the sections, where it's as thick as it was asked to be.
fn stays_inside(sections: &[WallSection], inner: &[Arc<Patch>], outer: &Body) -> Result<()> {
    const ALONG: usize = 24;
    const ACROSS: usize = 12;
    let index = Index::new(outer);
    let sides: Vec<usize> = (0..outer.faces.len()).filter(|&f| outer.faces[f].tag.slot != SLOT_START_CAP && outer.faces[f].tag.slot != SLOT_END_CAP).collect();
    let to_wall = |p: Vec3| {
        sides
            .iter()
            .map(|&f| (outer.faces[f].surface.sdf(p).abs(), f))
            .filter(|&(d, f)| index.locate_on_face(f, outer.faces[f].surface.project(p), 1e-6 + 1e-6 * d) != crate::boolean::classify::FaceLoc::Outside)
            .map(|x| x.0)
            .fold(f64::INFINITY, f64::min)
    };
    let mut least = f64::INFINITY;
    for s in sections {
        for seg in &s.ring.holes[0].segs {
            for h in &Chain::of(seg, &s.frame)?.spans {
                least = (0..8).map(|i| to_wall(bezier_at(h, i as f64 / 8.0).point())).fold(least, f64::min);
            }
        }
    }
    let mut thinnest = (f64::INFINITY, Vec3::ZERO);
    for patch in inner {
        let ((u0, u1), (v0, v1)) = patch.domain();
        for i in 0..ACROSS {
            let u = u0 + (u1 - u0) * i as f64 / ACROSS as f64;
            for j in 0..=ALONG {
                let p = patch.eval(u, v0 + (v1 - v0) * j as f64 / ALONG as f64);
                // Its ends on the caps are on the outside's boundary, where the rings already keep them apart.
                let d = to_wall(p);
                if index.locate_in_body(p) == BodyLoc::Outside && d > 1e-7 {
                    return bad(format!("the hollow of its thin wall comes out through the wall at ({:.4}, {:.4}, {:.4})", p.x, p.y, p.z));
                }
                if d < thinnest.0 {
                    thinnest = (d, p);
                }
            }
        }
    }
    if thinnest.0 < 0.5 * least {
        let p = thinnest.1;
        return bad(format!("its thin wall is only {:.4} thick at ({:.4}, {:.4}, {:.4}), where it's {least:.4} or more at its sections", thinnest.0, p.x, p.y, p.z));
    }
    Ok(())
}
