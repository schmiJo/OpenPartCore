//! The edges of the face a sketch is on, taking part in its regions, as Onshape's imprinting has them.
//!
//! Lines drawn from edge to edge of a face close nothing by themselves. With the face's edges beside them they cut the face
//! into areas, and each of those is a region. Nothing is added to the sketch: the edges are given when the regions are asked
//! for.
//!
//! A region with one of the edges on its boundary is an imprinted one, with an id made from the curves round its outside, the
//! edges among them by name. One without is the region the sketch has by itself, and is given just as it is there, id and all.
//! Where a curve of the sketch runs along an edge, the curve counts and the edge doesn't.
//!
//! The arrangement is checked against the face before it's handed out, since curves that nearly touch can put the pieces round
//! a junction in the wrong order: each region has to have the face on one side of its boundary only, and those on the face have
//! to add up to the face's area. If they don't, it's refused.

use crate::fault::Reason;
use crate::json::Value;
use crate::model::*;
use crate::others::{Other, OtherCurve};
use crate::regions::*;
use crate::solve::SketchError;
use std::collections::{BTreeMap, BTreeSet};

/// Where the numbers of a face's edges start, among pieces of curves. No sketch gives out ids this high.
pub(crate) const FIRST_EDGE: u32 = 4_000_000_000;

/// How far a curve can be from the vertex it's said to end at.
const OFF_ITS_END: f64 = 1e-6;

/// One edge of the face a sketch is on, in the sketch's coordinates.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceEdge {
    /// A line, arc, circle, ellipse, elliptical arc or spline.
    pub geometry: Geometry,
    /// The vertices at its two ends, in either order. Edges that meet have the very same numbers here.
    pub ends: [P2; 2],
    /// Whether the face lies to the left of it and to the right, along `geometry` from its start to its end, and
    /// counter-clockwise round a circle. Both, for an edge between two faces the sketch is on.
    pub on: [bool; 2],
    /// Its name, from the faces on either side. Edges can share one, as where two faces meet more than once.
    pub name: String,
    /// What tells it from others of its name, if anything does: the faces at its ends.
    pub detail: String,
    /// A selection that picks it, for whoever shows it. It isn't looked at here.
    pub select: Value,
}

impl EntityId {
    pub(crate) fn of_face_edge(k: usize) -> EntityId {
        EntityId(FIRST_EDGE + k as u32)
    }

    /// Which of an arrangement's `edges` this is, if a piece with this id is of one rather than of the sketch's own curves.
    pub fn face_edge(self) -> Option<usize> {
        (self.0 >= FIRST_EDGE && self.other().is_none() && !self.is_reference()).then(|| (self.0 - FIRST_EDGE) as usize)
    }
}

impl FaceEdge {
    /// Its vertices in the order `along` runs, which is its own curve.
    pub(crate) fn ends_along(&self, along: &Seg) -> (P2, P2) {
        let [p, q] = self.ends;
        let (a, b) = (along.start(), along.end());
        if dist(a, p) + dist(b, q) <= dist(a, q) + dist(b, p) {
            (p, q)
        } else {
            (q, p)
        }
    }
}

/// A place in a sketch, without zeros at the end or a minus before a zero.
fn spot(p: P2) -> String {
    let [x, y] = p.map(|v| (v * 1e4).round() / 1e4 + 0.0);
    format!("({x}, {y})")
}

/// An id from words, in the same form as a sketch region's.
fn id_of(words: &[String]) -> u64 {
    let mut h: u64 = 0xcbf29ce484222325;
    for w in words {
        for b in w.bytes().chain([0]) {
            h ^= b as u64;
            h = h.wrapping_mul(0x100000001b3);
        }
    }
    (h ^ (h >> 48)) & 0xffff_ffff_ffff
}

/// The curves round a region, each with the side it's on: runs of one name once, and in no particular order.
fn words(steps: &[(u32, bool)], edges: &[FaceEdge], others: &[Other], detail: bool) -> Vec<String> {
    let mut out: Vec<String> = Vec::with_capacity(steps.len());
    for &(entity, forward) in steps {
        let side = if forward { '+' } else { '-' };
        let word = match EntityId(entity).face_edge() {
            None => match EntityId(entity).other() {
                Some(k) => format!("f{}.{}{side}", others[k].sketch, others[k].entity.0),
                None => format!("{entity}{side}"),
            },
            Some(k) if detail => format!("{}{{{}}}{side}", edges[k].name, edges[k].detail),
            Some(k) => format!("{}{side}", edges[k].name),
        };
        if out.last() != Some(&word) {
            out.push(word);
        }
    }
    while out.len() > 1 && out.first() == out.last() {
        out.pop();
    }
    out.sort_unstable();
    out
}

/// Whether two loops go round the same places.
fn same_loop(a: &Loop, b: &Loop) -> bool {
    let covers = |a: &Loop, b: &Loop| {
        a.segs.iter().all(|s| {
            let m = s.part_way(0.5);
            b.segs.iter().filter(|t| t.entity == s.entity).any(|t| {
                let (t0, t1) = t.range();
                let forward = if t1 >= t0 { t.kind.clone() } else { t.reversed().kind };
                dist(m, t.middle()) <= 10.0 * JOIN || param_on(&forward, m).is_some()
            })
        })
    };
    covers(a, b) && covers(b, a)
}

/// Moves a spline's ends onto its knots where they're as good as there. A crossing worked out a hair from one would leave a
/// piece of the spline too short to build with.
fn end_on_knots(l: &mut Loop) {
    const THERE: f64 = 1e-8;
    for s in &mut l.segs {
        if let SegKind::Spline { shape, t0, t1 } = &mut s.kind {
            for t in [t0, t1] {
                let here = shape.eval(*t).0;
                if let Some(k) = shape.breaks().into_iter().find(|&k| dist(shape.eval(k).0, here) <= THERE && (k - *t).abs() <= 1e-3 * (shape.domain().1 - shape.domain().0)) {
                    *t = k;
                }
            }
        }
    }
}

impl Sketch {
    /// Every closed region of the sketch's curves and the edges of the face it's on together, and the curves that make none.
    /// Refused if the curves run so close to the edges, without meeting them, that the areas can't be told for sure.
    pub fn arrangement_on(&self, edges: &[FaceEdge]) -> Result<Arrangement, SketchError> {
        self.arrangement_on_with(edges, &[])
    }

    /// The same with the curves of other sketches in the plane beside the sketch's own: see [`Sketch::arrangement_with`], which
    /// has the ids of the regions that no edge touches.
    pub fn arrangement_on_with(&self, edges: &[FaceEdge], others: &[OtherCurve]) -> Result<Arrangement, SketchError> {
        let others = self.in_order(others)?;
        let mut round: Vec<Seg> = Vec::new();
        for (k, e) in edges.iter().enumerate() {
            let Some((kind, closed)) = whole_curve(&e.geometry) else { continue };
            let seg = Seg { entity: EntityId::of_face_edge(k), kind };
            let (from, to) = e.ends_along(&seg);
            if !closed && dist(from, seg.start()).max(dist(to, seg.end())) > OFF_ITS_END {
                return Err(refusal(Reason::TooClose, format!("the face's edge {} doesn't end at its corners, near {}", e.name, spot(from)), Vec::new()));
            }
            match e.on {
                [true, false] => round.push(seg),
                [false, true] => round.push(seg.reversed()),
                _ => {}
            }
        }
        // All the way round the face with it on the left. Neither its area nor what's inside depends on the order.
        let round = Loop { segs: round };
        let plain = self.arrangement_with(&others)?;
        let (mut found, marks, length) = self.cells(edges, &others);

        // What the face's edges say of each region, against what they enclose.
        let mut covered = 0.0;
        for (r, m) in found.regions.iter_mut().zip(&marks) {
            let on = match m.on.first() {
                Some(&(on, _)) => {
                    if let Some(&(_, at)) = m.on.iter().find(|x| x.0 != on) {
                        return Err(refusal(
                            Reason::TooClose,
                            format!("which areas are on the face can't be told: near {} the sketch's curves and the face's edges run too close together without meeting", spot(at)),
                            Vec::new(),
                        ));
                    }
                    on
                }
                // Clear of every edge, so all of it is on the face or all of it beside it.
                None => {
                    let inside = r.outer.segs.iter().filter(|s| round.contains(s.middle())).count();
                    2 * inside > r.outer.segs.len()
                }
            };
            r.off_face = !on;
            if on {
                covered += r.area();
            }
        }
        let face = round.signed_area();
        let far = round.segs.iter().flat_map(|s| s.start()).fold(0.0, |m: f64, x| m.max(x.abs()));
        let slack = 1e-6 + 3e-6 * length + 4.0 * JOIN * far * (round.segs.len() + self.entities.len() + others.len()) as f64;
        if !((covered - face).abs() <= slack) {
            return Err(refusal(
                Reason::TooClose,
                format!("the areas the sketch and the face's edges make come to {covered:.6} on a face of {face:.6}, so some of its curves run too close to an edge, or to each other, without meeting"),
                Vec::new(),
            ));
        }

        // Those without an edge round them are the sketch's own.
        let kept: Vec<bool> = marks.iter().map(|m| !m.edges).collect();
        found.settle_ids(&plain, &marks, &kept, "imprint");
        for (r, m) in found.regions.iter_mut().zip(&marks) {
            // What isn't one of the sketch's own has an edge, or else is new because one is near.
            if !plain.regions.iter().any(|p| p.id == r.id) {
                r.imprint = true;
                r.face_only = !m.own;
            }
        }
        Ok(found)
    }
}

impl Arrangement {
    /// Gives each region its id. One that may be `kept`, and is one of `plain`, is given just as it is there. The others go by the
    /// curves round them, after the word `made`, and never by one of plain's ids.
    pub(crate) fn settle_ids(&mut self, plain: &Arrangement, marks: &[Marks], kept: &[bool], made: &str) {
        let Arrangement { regions, edges, others, .. } = self;
        let mut taken: BTreeSet<u64> = plain.regions.iter().map(|r| r.id.0).collect();
        let mut waiting: Vec<usize> = Vec::new();
        for (i, r) in regions.iter_mut().enumerate() {
            let own = plain.regions.iter().find(|p| kept[i] && p.holes.len() == r.holes.len() && same_loop(&p.outer, &r.outer));
            match own {
                Some(p) => *r = Region { off_face: r.off_face, ..p.clone() },
                None => {
                    std::iter::once(&mut r.outer).chain(&mut r.holes).for_each(end_on_knots);
                    waiting.push(i);
                }
            }
        }
        // By the names round them. Where several have the same, by what's at the ends of the edges among those too, and
        // last by where they come along the lowest-numbered of the sketch's curves, as the sketch's own regions do, or else
        // where they are. How many there are goes into those, so that one coming or going can't make an id mean another.
        let mut give = |mut words: Vec<String>, r: &mut Region| {
            words.insert(0, made.into());
            while !taken.insert(id_of(&words)) {
                words.push("again".into());
            }
            r.id = RegionId(id_of(&words));
        };
        for detail in [false, true] {
            let mut same: BTreeMap<Vec<String>, Vec<usize>> = BTreeMap::new();
            for &i in &waiting {
                let mut w = words(&marks[i].steps, edges, others, detail);
                if detail {
                    w.insert(0, "by ends".into());
                }
                same.entry(w).or_default().push(i);
            }
            waiting.clear();
            for (w, mut list) in same {
                if let [one] = list[..] {
                    give(w, &mut regions[one]);
                } else if !detail {
                    waiting.extend(list);
                } else {
                    let place = |i: usize| {
                        let segs = &regions[i].outer.segs;
                        let mean = |k: usize| segs.iter().map(|s| s.middle()[k]).sum::<f64>() / segs.len() as f64;
                        [mean(0), mean(1)].map(|x| (x * 1e5).round() as i64)
                    };
                    list.sort_by(|&a, &b| {
                        let along = |i: usize| marks[i].along.unwrap_or(0.0);
                        along(a).total_cmp(&along(b)).then_with(|| place(a).cmp(&place(b)))
                    });
                    for (k, &i) in list.iter().enumerate() {
                        let mut w = w.clone();
                        w.push(format!("{k} of {}", list.len()));
                        give(w, &mut regions[i]);
                    }
                }
            }
        }
    }
}
