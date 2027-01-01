//! Why a Boolean was refused, where it's that two outlines in one plane nearly touch: they run along together a hair apart,
//! or meet at a tangency and part slowly, as a hole drawn at a wall's thickness does beside the opening a shell leaves. What
//! notices is whatever comes to grief first, an edge a few tolerances long or a mesh that crosses itself, and none of those
//! says what to change. This is only looked at once there's a refusal, and never makes one.

use super::ssi::coincident;
use crate::error::Error;
use crate::hash::HashMap;
use crate::math::*;
use crate::surface::Surface;
use crate::topo::{Body, Edge};

/// This near, two outlines aren't clearly apart.
const NEAR: f64 = 1e-3;
/// For this much further than they're apart.
const FOR: f64 = 1000.0 * NEAR;
/// Within this, a Boolean takes two edges for one.
const SAME: f64 = 8.0 * TOL;
/// How finely an edge is looked at to find such a stretch, and at how many places the stretch is then measured.
const STEPS: usize = 400;
const PLACES: usize = 16;

/// Where two edges run nearly together: the closest place, and for how far.
struct Beside {
    at: Vec3,
    gap: f64,
    along: f64,
}

/// Points along an edge, with a box round each run of the chords between them, a little larger than it has to be.
struct Chords {
    points: Vec<Vec3>,
    boxes: Vec<Aabb>,
}

impl Chords {
    /// How many chords have one box.
    const RUN: usize = 20;

    fn of(points: Vec<Vec3>) -> Chords {
        let round = |run: &[Vec3]| {
            let mut b = Aabb::EMPTY;
            run.iter().for_each(|&p| b.add(p));
            b.inflated(1.01 * NEAR)
        };
        let boxes = (0..points.len().saturating_sub(1)).step_by(Self::RUN).map(|i| round(&points[i..points.len().min(i + Self::RUN + 1)])).collect();
        Chords { points, boxes }
    }

    /// Whether a point is near any of the chords. Those it's outside the box of can't be.
    fn near(&self, p: Vec3) -> bool {
        self.boxes.iter().enumerate().filter(|(_, b)| b.contains(p)).any(|(k, _)| {
            let i = k * Self::RUN;
            from_chords(p, &self.points[i..self.points.len().min(i + Self::RUN + 1)]) <= NEAR
        })
    }
}

fn along(e: &Edge) -> Chords {
    Chords::of((0..=STEPS).map(|i| e.curve.eval(e.t0 + (e.t1 - e.t0) * i as f64 / STEPS as f64)).collect())
}

/// How far a point is from a run of chords.
fn from_chords(p: Vec3, chords: &[Vec3]) -> f64 {
    chords.windows(2).fold(f64::INFINITY, |least, w| {
        let d = w[1] - w[0];
        let s = if d.norm2() > 0.0 { ((p - w[0]).dot(d) / d.norm2()).clamp(0.0, 1.0) } else { 0.0 };
        least.min((w[0] + d * s).dist(p))
    })
}

/// The longest stretch of one edge near another, if it's near for long enough and isn't simply the same curve. Chords find
/// it, as a true distance to a traced edge costs far more, and that's only taken at a few places along it.
fn beside(a: &[Vec3], b: &Edge, chords: &Chords) -> Option<Beside> {
    let near: Vec<(Vec3, bool)> = a.iter().map(|&p| (p, chords.near(p))).collect();
    let length = |run: &[(Vec3, bool)]| run.windows(2).map(|w| w[0].0.dist(w[1].0)).sum::<f64>();
    let (run, along) = near.split(|(_, near)| !near).map(|run| (run, length(run))).max_by(|x, y| x.1.total_cmp(&y.1))?;
    if along < FOR {
        return None;
    }
    let places: Vec<(Vec3, f64)> = (0..=PLACES)
        .map(|k| {
            let p = run[(run.len() - 1) * k / PLACES].0;
            (p, b.curve.closest(p, b.t0, b.t1).1)
        })
        .collect();
    if places.iter().all(|(_, d)| *d <= SAME) {
        return None;
    }
    let (at, gap) = places.iter().copied().fold(places[0], |m, x| if x.1 < m.1 { x } else { m });
    Some(Beside { at, gap, along })
}

/// The refusal, with its cause and its place if two outlines in a plane the bodies share nearly touch. As it was, as an
/// error, if they don't.
pub(super) fn explained(a: &Body, b: &Body, why: Error) -> Result<Error, Error> {
    if !matches!(why, Error::NearDegenerate(_) | Error::Internal(_) | Error::InvalidBody(_)) {
        return Err(why);
    }
    let size = a.rough_size().max(b.rough_size());
    let mut found: Option<Beside> = None;
    let mut chords: [HashMap<usize, Chords>; 2] = Default::default();
    for (i, f) in a.faces.iter().enumerate().filter(|(_, f)| matches!(f.surface, Surface::Plane(_))) {
        let room = a.face_aabb(i).inflated(NEAR);
        for (j, g) in b.faces.iter().enumerate().filter(|(_, g)| matches!(g.surface, Surface::Plane(_))) {
            if coincident(&f.surface, &g.surface, size).is_none() || !b.face_aabb(j).overlaps(&room) {
                continue;
            }
            for c in f.loops.iter().flatten() {
                let e = &a.edges[c.edge];
                let near = e.aabb(&a.vertices).inflated(NEAR);
                for d in g.loops.iter().flatten() {
                    let other = &b.edges[d.edge];
                    if !other.aabb(&b.vertices).overlaps(&near) {
                        continue;
                    }
                    let [ours, theirs] = &mut chords;
                    let (points, others) = (ours.entry(c.edge).or_insert_with(|| along(e)), theirs.entry(d.edge).or_insert_with(|| along(other)));
                    if let Some(x) = beside(&points.points, other, others) {
                        if found.as_ref().is_none_or(|y| x.along > y.along) {
                            found = Some(x);
                        }
                    }
                }
            }
        }
    }
    let Some(Beside { at, gap, along }) = found else { return Err(why) };
    let gap = if gap <= TOL { "They touch there".to_string() } else { format!("They're {gap:.1e} mm apart there") };
    Ok(Error::NearDegenerate(format!(
        "the outlines of the two parts nearly touch near ({:.4}, {:.4}, {:.4}), in the plane they share. {gap}, and stay within {NEAR} mm of each other for {along:.1} mm without being the same line, which is too close to tell them apart. Have one follow the other's edge exactly, or keep them clearly apart. What went wrong: {why}",
        at.x, at.y, at.z
    )))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn looking_only_at_chords_in_reach_says_the_same_as_looking_at_all() {
        // A curve that comes back near itself, with points at all distances about the limit from it.
        let points: Vec<Vec3> = (0..=STEPS).map(|i| i as f64 * 0.05).map(|a| v3((3.0 + 1e-4 * a) * a.cos(), (3.0 + 1e-4 * a) * a.sin(), 1e-5 * a)).collect();
        let chords = Chords::of(points.clone());
        let (mut near, mut far) = (0, 0);
        for (i, p) in points.iter().enumerate() {
            for k in 0..40 {
                let q = *p * (1.0 + (k as f64 - 20.0) * 4e-5) + v3(0.0, 0.0, (i % 7) as f64 * 2e-4);
                let all = from_chords(q, &points) <= NEAR;
                assert_eq!(chords.near(q), all);
                *(if all { &mut near } else { &mut far }) += 1;
            }
        }
        assert!(near > 1000 && far > 1000, "{near} near, {far} far");
    }
}
