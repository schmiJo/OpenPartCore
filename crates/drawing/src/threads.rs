//! Threads as ISO 6410 draws them: seen end on, three quarters of a thin circle at the thread's major diameter round the
//! bore's thick one, and seen side on, a thin line either side of the bore as far as the thread goes, with a thick line across
//! where it stops short of the bore's end. Hidden ones are dashed. Seen at a slant, as in an iso view, there's none.

use crate::place::Placed;
use crate::{Page, Pen};
use coreshape::math::*;
use coreshape::{Body, Surface};
use coreshape_document::{HoleCallout, HoleFace};

/// A tapped hole's thread, where it is on the body that's drawn.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thread {
    /// On its axis, where it starts.
    pub start: Vec3,
    /// The way the hole goes in.
    pub along: Vec3,
    pub length: f64,
    /// The bore's radius, and the thread's at its start.
    pub minor: f64,
    pub major: f64,
    /// Whether it stops before the bore does.
    pub stops: bool,
    /// A pipe's taper thread, narrowing by 1 in 16 on its diameter as it goes in.
    pub tapered: bool,
}

impl Thread {
    /// The same thread on a body that's been moved.
    pub fn moved(&self, to: &Frame) -> Thread {
        Thread { start: to.to_world(self.start), along: to.dir_to_world(self.along), ..*self }
    }

    fn radius(&self, t: f64) -> f64 {
        if self.tapered { self.major - t / 32.0 } else { self.major }
    }
}

/// The threads of the holes that are on a body: one for each hole that has a thread and whose bore is still there, as long as
/// what's left of the bore.
pub fn threads_of(body: &Body, holes: &[HoleCallout]) -> Vec<Thread> {
    let tol = 1e-6 * body.rough_size();
    let mut out = Vec::new();
    for hole in holes {
        let Some(thread) = &hole.thread else { continue };
        let tag = hole.feature.hole_face(hole.number, HoleFace::Bore).tag();
        let (mut from, mut to, mut bore) = (f64::INFINITY, f64::NEG_INFINITY, None);
        for face in body.faces.iter().filter(|f| f.tag == tag) {
            let Surface::Cylinder { frame, radius } = &face.surface else { continue };
            let off = hole.start - frame.origin;
            if frame.z.cross(hole.direction).norm() > 1e-6 || (off - frame.z * off.dot(frame.z)).norm() > tol {
                continue;
            }
            bore = Some(*radius);
            for c in face.loops.iter().flatten() {
                for k in 0..=16 {
                    let t = (body.coedge_point(*c, k as f64 / 16.0) - hole.start).dot(hole.direction);
                    (from, to) = (from.min(t), to.max(t));
                }
            }
        }
        let Some(minor) = bore else { continue };
        let end = thread.depth.map_or(to, |d| d.min(to));
        if end > from + tol && thread.major / 2.0 > minor {
            out.push(Thread {
                start: hole.start + hole.direction * from,
                along: hole.direction,
                length: end - from,
                minor,
                major: thread.major / 2.0,
                stops: end < to - tol,
                tapered: thread.tapered(),
            });
        }
    }
    out
}

pub(crate) fn draw(page: &mut Page, p: &Placed, threads: &[Thread]) {
    for t in threads {
        let slope = t.along.dot(p.frame.toward);
        if slope.abs() > 1.0 - 1e-9 {
            end_on(page, p, t, slope > 0.0);
        } else if slope.abs() < 1e-9 {
            side_on(page, p, t);
        }
    }
}

fn put(page: &mut Page, p: &Placed, pen: Pen, line: &[Vec2]) {
    for piece in p.run(line) {
        page.line(pen, piece);
    }
}

/// `behind` is seeing it from its far end.
fn end_on(page: &mut Page, p: &Placed, t: &Thread, behind: bool) {
    // The stretch of it that's there, where a section takes some away.
    let (mut lo, mut hi) = (0.0f64, t.length);
    if let Some(plane) = p.cut {
        let at = (plane - t.start.dot(p.frame.toward)) * if behind { 1.0 } else { -1.0 };
        if behind { hi = hi.min(at) } else { lo = lo.max(at) }
    }
    if hi - lo < 1e-9 * t.length {
        return;
    }
    let near = if behind { hi } else { lo };
    let center = p.frame.flat(t.start);
    let depth = (t.start + t.along * near).dot(p.frame.toward);
    let ring = |r: f64, k: usize, n: usize, from: f64, to: f64| {
        let a = from + (to - from) * k as f64 / n as f64;
        center + v2(a.cos(), a.sin()) * r
    };
    // It's seen if its bore is, from the end it reaches.
    let open = (0..8).any(|k| !p.lines.covered(ring(0.9 * t.minor, k, 8, 0.0, TAU), depth));
    let short = behind && t.stops && hi == t.length;
    let pen = match (open && !short, p.hidden) {
        (true, _) => Pen::Thin,
        (false, true) => Pen::Hidden,
        (false, false) => return,
    };
    let r = t.radius(near);
    let line: Vec<Vec2> = (0..=72).map(|k| ring(r, k, 72, PI / 2.0, TAU)).collect();
    put(page, p, pen, &line);
}

fn side_on(page: &mut Page, p: &Placed, t: &Thread) {
    // Where a section's plane is beside the axis, it shows the thread as wide as the plane cuts it.
    let beside = p.cut.map_or(f64::NEG_INFINITY, |plane| t.start.dot(p.frame.toward) - plane);
    if beside >= t.minor {
        return;
    }
    let half = |r: f64| if beside.abs() < r { (r * r - beside * beside).sqrt() } else { r };
    let along = p.frame.flat(t.along).normalized();
    let side = v2(-along.y, along.x);
    let start = p.frame.flat(t.start);
    // The bore's far wall, which is what shows of a hole that's open to the viewer.
    let wall = t.start.dot(p.frame.toward) - t.minor;
    let n = 48;
    let seen: Vec<bool> = (0..n).map(|k| !p.lines.covered(start + along * (t.length * (k as f64 + 0.5) / n as f64), wall)).collect();
    let pen = |seen: bool| if seen { Some(Pen::Thin) } else { p.hidden.then_some(Pen::Hidden) };
    let mut from = 0;
    for k in 1..=n {
        if k < n && seen[k] == seen[from] {
            continue;
        }
        if let Some(pen) = pen(seen[from]) {
            let (a, b) = (t.length * from as f64 / n as f64, t.length * k as f64 / n as f64);
            for s in [1.0, -1.0] {
                put(page, p, pen, &[start + along * a + side * (s * half(t.radius(a))), start + along * b + side * (s * half(t.radius(b)))]);
            }
        }
        from = k;
    }
    if t.stops {
        let pen = match pen(seen[n - 1]) {
            Some(Pen::Thin) => Pen::Thick,
            Some(pen) => pen,
            None => return,
        };
        let (end, w) = (start + along * t.length, half(t.radius(t.length)));
        put(page, p, pen, &[end + side * w, end - side * w]);
    }
}
