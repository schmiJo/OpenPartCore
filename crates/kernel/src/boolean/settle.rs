//! Two bodies that ought to touch, but were put a few rounding errors away from it: a ring in a seat, placed by a mate whose
//! answer is right to a ten-millionth of a millimetre. Faces that far apart are neither the same surface nor clearly two,
//! and a Boolean refuses them. This finds the smallest motion of one body that lays such faces exactly on each other.
//!
//! It answers nothing by itself and a Boolean never does it unasked, as it moves a part. What makes it safe to use is that
//! it says how far the body went. Moving a body by no more than `d` anywhere sweeps no more than `d` times its area, so a
//! volume it shares with another changes by no more than that, whether or not the faces chosen here were the right ones.

use super::classify::{FaceLoc, Index};
use super::ssi::coincident;
use crate::error::Error;
use crate::math::*;
use crate::surface::Surface;
use crate::topo::{Body, Face};

/// A motion that lays nearly touching faces on each other.
#[derive(Clone, Copy, Debug)]
pub struct Settled {
    /// What to move the second body by.
    pub by: Frame,
    /// No point of the second body goes further than this.
    pub moved: f64,
}

/// Something that should be zero for two faces to lie on each other, and how it changes as the second body moves: by
/// `along` for each unit of translation, and by `about` for each radian about the centre.
struct Row {
    value: f64,
    along: Vec3,
    about: Vec3,
}

/// Where a motion is measured from: what the second body turns about, how far it reaches from there, and where the two
/// faces are.
#[derive(Clone, Copy)]
struct Place {
    centre: Vec3,
    reach: f64,
    near: Vec3,
}

impl Place {
    /// How far a point is along a direction from another point. `sign` is 1 if the first point is on the body that moves,
    /// and -1 if it's the direction and the other point that are.
    fn apart(&self, p: Vec3, from: Vec3, n: Vec3, less: f64, sign: f64) -> Row {
        Row { value: (p - from).dot(n) - less, along: n * sign, about: (p - self.centre).cross(n) * sign }
    }

    /// How far a direction is from being square to another, at the reach of the body. The same goes for `sign`.
    fn square(&self, d: Vec3, to: Vec3, sign: f64) -> Row {
        Row { value: d.dot(to) * self.reach, along: Vec3::ZERO, about: d.cross(to) * (sign * self.reach) }
    }

    /// For one direction to run along another.
    fn parallel(&self, fixed: Vec3, moving: Vec3) -> [Row; 2] {
        let e = fixed.any_perpendicular();
        [e, fixed.cross(e)].map(|e| self.square(moving, e, 1.0))
    }

    /// For one axis to lie on another.
    fn coaxial(&self, (o, z): (Vec3, Vec3), (p, w): (Vec3, Vec3)) -> Vec<Row> {
        let e = z.any_perpendicular();
        let here = p + w * (self.near - p).dot(w);
        let mut rows: Vec<Row> = self.parallel(z, w).into();
        rows.extend([e, z.cross(e)].map(|e| self.apart(here, o, e, 0.0, 1.0)));
        rows
    }

    fn same_point(&self, o: Vec3, p: Vec3) -> Vec<Row> {
        [Vec3::X, Vec3::Y, Vec3::Z].map(|e| self.apart(p, o, e, 0.0, 1.0)).into()
    }

    /// What has to be zero for two surfaces to be one, if they could be: they're of one kind and one size. Planes are
    /// left `ahead` apart, along the normal of the first.
    fn same(&self, fixed: &Surface, moving: &Surface, ahead: f64) -> Option<Vec<Row>> {
        let equal = |x: f64, y: f64| (x - y).abs() <= TOL;
        Some(match (fixed, moving) {
            (Surface::Plane(f), Surface::Plane(g)) => {
                let here = self.near - g.z * (self.near - g.origin).dot(g.z);
                let mut rows: Vec<Row> = self.parallel(f.z, g.z).into();
                rows.push(self.apart(here, f.origin, f.z, ahead, 1.0));
                rows
            }
            (Surface::Cylinder { frame: f, radius: r }, Surface::Cylinder { frame: g, radius: s }) if equal(*r, *s) => {
                self.coaxial((f.origin, f.z), (g.origin, g.z))
            }
            (Surface::Cone { frame: f, half_angle: x, .. }, Surface::Cone { frame: g, half_angle: y, .. }) if equal(x * self.reach, y * self.reach) && f.z.dot(g.z) > 0.0 => {
                let mut rows = self.same_point(fixed.apex()?, moving.apex()?);
                rows.extend(self.parallel(f.z, g.z));
                rows
            }
            (Surface::Sphere { frame: f, radius: r }, Surface::Sphere { frame: g, radius: s }) if equal(*r, *s) => self.same_point(f.origin, g.origin),
            (Surface::Torus { frame: f, major: m, minor: r }, Surface::Torus { frame: g, major: n, minor: s }) if equal(*m, *n) && equal(*r, *s) => {
                let mut rows = self.same_point(f.origin, g.origin);
                rows.extend(self.parallel(f.z, g.z));
                rows
            }
            _ => return None,
        })
    }

    /// What has to be zero for two surfaces to touch along a line or at a point, or to stop short of it by `gap`, if
    /// they're of kinds that can.
    fn tangent(&self, fixed: &Surface, moving: &Surface, gap: f64) -> Option<Vec<Row>> {
        let round = |plane: &Frame, o: Vec3, z: Option<Vec3>, r: f64, sign: f64| {
            let here = z.map_or(o, |z| o + z * (self.near - o).dot(z));
            let side = (here - plane.origin).dot(plane.z).signum();
            let mut rows = vec![self.apart(here, plane.origin, plane.z, side * (r + gap), sign)];
            rows.extend(z.map(|z| self.square(z, plane.z, sign)));
            rows
        };
        Some(match (fixed, moving) {
            (Surface::Plane(f), Surface::Cylinder { frame: g, radius }) => round(f, g.origin, Some(g.z), *radius, 1.0),
            (Surface::Cylinder { frame: g, radius }, Surface::Plane(f)) => round(f, g.origin, Some(g.z), *radius, -1.0),
            (Surface::Plane(f), Surface::Sphere { frame: g, radius }) => round(f, g.origin, None, *radius, 1.0),
            (Surface::Sphere { frame: g, radius }, Surface::Plane(f)) => round(f, g.origin, None, *radius, -1.0),
            (Surface::Cylinder { frame: f, radius: r }, Surface::Cylinder { frame: g, radius: s }) => {
                let here = g.origin + g.z * (self.near - g.origin).dot(g.z);
                let out = here - f.origin;
                let out = out - f.z * out.dot(f.z);
                // Side by side, or one inside the other, where less between the axes is more room.
                let apart = [r + s + gap, (r - s).abs() - gap].into_iter().min_by(|x, y| (out.norm() - x).abs().total_cmp(&(out.norm() - y).abs()))?;
                if apart <= TOL || out.norm() <= TOL {
                    return None;
                }
                let mut rows: Vec<Row> = self.parallel(f.z, g.z).into();
                rows.push(self.apart(here, f.origin, out.normalized(), apart, 1.0));
                rows
            }
            _ => return None,
        })
    }
}

fn worst(rows: &[Row]) -> f64 {
    rows.iter().fold(0.0, |m, r| r.value.abs().max(m))
}

/// The smallest translation and turn that brings all of these to zero, or as near as they'll go together. Ways to move that
/// make next to no difference to any are left alone.
fn step(rows: &[Row], reach: f64) -> Option<(Vec3, Vec3)> {
    let mut m = [[0.0f64; 7]; 6];
    for r in rows {
        // A turn counts as how far it takes the end of the body.
        let w = r.about / reach;
        let j = [r.along.x, r.along.y, r.along.z, w.x, w.y, w.z];
        for a in 0..6 {
            for b in 0..6 {
                m[a][b] += j[a] * j[b];
            }
            m[a][6] -= j[a] * r.value;
        }
    }
    let most = (0..6).map(|k| m[k][k]).fold(0.0, f64::max);
    for (k, row) in m.iter_mut().enumerate() {
        row[k] += 1e-9 * most;
    }
    // Symmetric and positive, so it needs no pivoting.
    for k in 0..6 {
        if !(m[k][k] > 0.0) {
            return None;
        }
        for i in 0..6 {
            if i != k {
                let f = m[i][k] / m[k][k];
                for j in k..7 {
                    m[i][j] -= f * m[k][j];
                }
            }
        }
    }
    let x: [f64; 6] = std::array::from_fn(|k| m[k][6] / m[k][k]);
    Some((v3(x[0], x[1], x[2]), v3(x[3], x[4], x[5]) / reach))
}

/// A small motion of `b` that lays its faces exactly on those of `a` that they nearly lie on or touch, where nearly is
/// within `most`. Nothing if no faces are that near, if they're all exactly there already, or if it would take some point
/// of `b` further than `most`.
///
/// Faces that face each other across a plane, or only touch along a line or at a point, as a rod lying on a plate does, are
/// left `gap` apart. That's zero to have them touch, which a Boolean can still refuse where an outline runs beside another.
pub fn settle(a: &Body, b: &Body, most: f64, gap: f64) -> Option<Settled> {
    let bounds = b.aabb();
    let (centre, reach) = (bounds.center(), (bounds.diagonal() / 2.0).max(1e-9));
    let boxes = |body: &Body| -> Vec<Aabb> { (0..body.faces.len()).map(|f| body.face_aabb(f)).collect() };
    let (of_a, of_b) = (boxes(a), boxes(b));
    // Flat faces that face each other touch from either side, and can be left a gap.
    let ahead = |i: usize, j: usize| match (&a.faces[i], &b.faces[j]) {
        (x @ Face { surface: Surface::Plane(f), .. }, y @ Face { surface: Surface::Plane(g), .. }) if (f.z.dot(g.z) > 0.0) == (x.flipped != y.flipped) => {
            if x.flipped { -gap } else { gap }
        }
        _ => 0.0,
    };
    let everywhere = bounds.inflated(2.0 * most);
    // Whether two faces alone could be laid on each other by going no further than this. How far off a direction is counts
    // at the reach of the body, which can be many times what turning it right takes any of the body. Faces square to each
    // other are ruled out first, as there a small turn seems to make no difference.
    let half = (bounds.max - bounds.min) / 2.0;
    let within = |rows: Vec<Row>| {
        worst(&rows) <= 1e3 * most && step(&rows, reach).is_some_and(|(along, turn)| {
            // Opposite corners go as far as each other, but for the translation.
            [v3(half.x, half.y, half.z), v3(-half.x, half.y, half.z), v3(half.x, -half.y, half.z), v3(half.x, half.y, -half.z)]
                .iter()
                .all(|&c| (along + turn.cross(c)).norm().max((along - turn.cross(c)).norm()) <= most)
        })
    };
    let mut pairs: Vec<(usize, usize, Place, bool)> = Vec::new();
    for (i, x) in of_a.iter().enumerate().filter(|(_, x)| x.overlaps(&everywhere)) {
        let room = x.inflated(2.0 * most);
        for (j, y) in of_b.iter().enumerate().filter(|(_, y)| y.overlaps(&room)) {
            let near = (room.min.max(y.min) + room.max.min(y.max)) / 2.0;
            let place = Place { centre, reach, near };
            let (f, g) = (&a.faces[i].surface, &b.faces[j].surface);
            if place.same(f, g, ahead(i, j)).is_some_and(within) {
                pairs.push((i, j, place, false));
            } else if place.tangent(f, g, gap).is_some_and(within) {
                pairs.push((i, j, place, true));
            }
        }
    }
    let mut by = Frame::WORLD;
    for _ in 0..8 {
        let rows: Vec<Row> = pairs
            .iter()
            .flat_map(|&(i, j, place, touching)| {
                let (f, g) = (&a.faces[i].surface, b.faces[j].surface.transformed(&by));
                if touching { place.tangent(f, &g, gap) } else { place.same(f, &g, ahead(i, j)) }.unwrap_or_default()
            })
            .collect();
        if rows.is_empty() {
            return None;
        }
        let (along, turn) = step(&rows, reach)?;
        let angle = turn.norm();
        if along.norm() + angle * reach < 1e-14 {
            break;
        }
        let turned = if angle > 0.0 { Frame::rotation(centre, turn, angle) } else { Frame::WORLD };
        by = Frame::translation(along).compose(&turned).compose(&by);
    }
    // How far a point goes is greatest at a corner of whatever box holds the body.
    let (lo, hi) = (bounds.min, bounds.max);
    let corners = [lo.x, hi.x].into_iter().flat_map(|x| [lo.y, hi.y].into_iter().flat_map(move |y| [lo.z, hi.z].map(|z| v3(x, y, z))));
    let moved = corners.map(|p| by.to_world(p).dist(p)).fold(0.0, f64::max);
    (moved > 1e-12 && moved <= most).then_some(Settled { by, moved })
}

/// Within this, two faces of one kind and size aren't clearly apart.
const NEAR: f64 = 1e-4;

/// The refusal, with its cause and its place if a face of one body runs along beside one of the other's, or goes on from it, without being the
/// same surface. This is only looked at once there's a refusal, and never makes one.
pub(super) fn explained(a: &Body, b: &Body, why: Error) -> Error {
    if !matches!(why, Error::NearDegenerate(_) | Error::Internal(_) | Error::InvalidBody(_)) {
        return why;
    }
    let index = [Index::new(a), Index::new(b)];
    let size = index[0].bounds.diagonal().max(index[1].bounds.diagonal());
    let mut found: Option<(f64, Vec3, &'static str)> = None;
    for i in 0..a.faces.len() {
        if !index[0].face_box_overlaps(i, &index[1].bounds.inflated(NEAR)) {
            continue;
        }
        let room = index[0].face_box(i).inflated(NEAR);
        for j in (0..b.faces.len()).filter(|&j| index[1].face_box_overlaps(j, &room)) {
            let (f, g) = (&a.faces[i].surface, &b.faces[j].surface);
            let other = index[1].face_box(j);
            let place = Place { centre: other.center(), reach: other.diagonal() / 2.0, near: (room.min.max(other.min) + room.max.min(other.max)) / 2.0 };
            let Some(gap) = place.same(f, g, 0.0).map(|rows| worst(&rows)).filter(|&gap| gap <= NEAR && found.is_none_or(|x| gap > x.0)) else { continue };
            if coincident(f, g, size).is_some() {
                continue;
            }
            // They run along together, or one goes on where the other ends, if somewhere along an edge of one is on the other.
            let on = |s: usize, face: usize, other: usize, onto: usize| {
                let body = [a, b][s];
                body.faces[face].loops.iter().flatten().find_map(|c| {
                    let e = &body.edges[c.edge];
                    (1..8).map(|k| e.curve.eval(e.t0 + (e.t1 - e.t0) * k as f64 / 8.0)).find(|&p| index[other].locate_on_face(onto, p, 2.0 * NEAR) != FaceLoc::Outside)
                })
            };
            if let Some(at) = on(0, i, 1, j).or_else(|| on(1, j, 0, i)) {
                found = Some((gap, at, f.name()));
            }
        }
    }
    let Some((gap, at, name)) = found else { return why };
    Error::NearDegenerate(format!(
        "a {name} of one part and a {name} of the other are nearly in line near ({:.4}, {:.4}, {:.4}) without being the same surface: they're up to {gap:.1e} mm apart, which is too close to tell them apart. Place one exactly on the other, or keep them clearly apart. What went wrong: {why}",
        at.x, at.y, at.z
    ))
}
