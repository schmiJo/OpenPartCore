//! The curves of other sketches in the same plane, taking part in a sketch's regions.
//!
//! Someone looking at a plane sees the lines of every sketch on it, and an area between lines of two sketches is as much an area
//! as one between lines of one. Which sketches count is said each time, so an area never changes because a sketch is added. As
//! with a face's edges, nothing is added to the sketch: the curves are given when the regions are asked for.
//!
//! A region with one of those curves on its boundary has an id made from the curves round its outside, the others among them
//! by their sketch and entity. One without is the region the sketch has by itself, and is given just as it is there, id and
//! all. Where a curve of the sketch runs along one of another's, it's the sketch's own that counts.

use crate::fault::Reason;
use crate::imprint::FIRST_EDGE;
use crate::model::*;
use crate::regions::*;
use crate::solve::SketchError;
use crate::spline::SplineShape;
use std::sync::Arc;

/// Where the numbers of other sketches' curves start, among pieces of curves: past any that a sketch gives out or reads, and past
/// those of a face's edges.
const FIRST_OTHER: u32 = 4_200_000_000;

/// How many of them there's room for before the axes' ids.
const MOST: usize = 90_000_000;

/// Which curve of which other sketch something is of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Other {
    /// The number the sketch goes by where it's kept, which is a feature's id in a document.
    pub sketch: u32,
    /// The entity or text in that sketch.
    pub entity: EntityId,
}

impl Other {
    /// As it's put in a message: `entity 7 of sketch f19`.
    pub fn name(&self) -> String {
        format!("entity {} of sketch f{}", self.entity.0, self.sketch)
    }
}

/// One curve of another sketch in the same plane, in this sketch's coordinates. A text has several.
#[derive(Clone, Debug, PartialEq)]
pub struct OtherCurve {
    pub source: Other,
    pub geometry: Geometry,
}

/// How one sketch's coordinates go into those of another in the same plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneMove {
    /// Where its origin is.
    pub at: P2,
    /// Which way its x axis goes, of length 1.
    pub x: P2,
    /// Whether it faces the other way, so that what runs counter-clockwise in one runs clockwise in the other.
    pub mirrored: bool,
}

impl PlaneMove {
    pub fn point(&self, p: P2) -> P2 {
        let v = if self.mirrored { -p[1] } else { p[1] };
        [self.at[0] + p[0] * self.x[0] - v * self.x[1], self.at[1] + p[0] * self.x[1] + v * self.x[0]]
    }

    pub fn geometry(&self, g: &Geometry) -> Geometry {
        let p = |q: P2| self.point(q);
        // An arc is counter-clockwise from its start to its end in either.
        let ends = |start: P2, end: P2| if self.mirrored { (p(end), p(start)) } else { (p(start), p(end)) };
        match *g {
            Geometry::Point { at } => Geometry::Point { at: p(at) },
            Geometry::Line { start, end } => Geometry::Line { start: p(start), end: p(end) },
            Geometry::Circle { center, radius } => Geometry::Circle { center: p(center), radius },
            Geometry::Arc { center, radius, start, end } => {
                let (start, end) = ends(start, end);
                Geometry::Arc { center: p(center), radius, start, end }
            }
            Geometry::Ellipse { center, major, minor } => Geometry::Ellipse { center: p(center), major: p(major), minor },
            Geometry::EllipticalArc { center, major, minor, start, end } => {
                let (start, end) = ends(start, end);
                Geometry::EllipticalArc { center: p(center), major: p(major), minor, start, end }
            }
            Geometry::Spline(ref shape) => Geometry::Spline(Arc::new(SplineShape { points: shape.points.iter().map(|q| p(*q)).collect(), ..(**shape).clone() })),
        }
    }
}

impl EntityId {
    pub(crate) fn of_other(k: usize) -> EntityId {
        EntityId(FIRST_OTHER + k as u32)
    }

    /// Which of an arrangement's `others` this is, if a piece with this id is of another sketch rather than of its own.
    pub fn other(self) -> Option<usize> {
        (self.0 >= FIRST_OTHER && !self.is_reference()).then(|| (self.0 - FIRST_OTHER) as usize)
    }
}

impl Geometry {
    /// A box it can't leave, as the least x and y and the greatest. None for a point or what has no length, which bounds nothing.
    pub fn box_round(&self) -> Option<[f64; 4]> {
        whole_curve(self).map(|(kind, _)| bounds(&kind))
    }
}

impl Sketch {
    /// Its curves as they take part in another sketch's regions, where it goes by the number `sketch`: all that would make regions
    /// of its own, projected ones and the outlines of its texts among them, and no construction geometry. They're in its own
    /// coordinates.
    pub fn curves_for_others(&self, sketch: u32) -> Vec<OtherCurve> {
        let mut out: Vec<OtherCurve> = Vec::new();
        for e in self.entities.iter().filter(|e| !e.construction && !matches!(e.geometry, Geometry::Point { .. })) {
            out.push(OtherCurve { source: Other { sketch, entity: e.id }, geometry: e.geometry.clone() });
        }
        let (mut outlines, mut left_out) = (Vec::new(), Vec::new());
        for t in &self.texts {
            text_curves(self, t, &mut outlines, &mut left_out);
        }
        for (entity, kind, _) in outlines {
            let geometry = match kind {
                SegKind::Line { a, b } => Geometry::Line { start: a, end: b },
                SegKind::Spline { shape, .. } => Geometry::Spline(shape),
                SegKind::Arc { .. } | SegKind::Ellipse { .. } => unreachable!("a font's outlines are lines and splines"),
            };
            out.push(OtherCurve { source: Other { sketch, entity }, geometry });
        }
        out
    }

    /// Every closed region of the sketch's curves and those of other sketches together, and which of its own make none. The order
    /// the others are given in doesn't matter. Without any it's the sketch's own.
    pub fn arrangement_with(&self, others: &[OtherCurve]) -> Result<Arrangement, SketchError> {
        if others.is_empty() {
            return Ok(self.arrangement());
        }
        let others = self.in_order(others)?;
        let plain = self.arrangement();
        let (mut found, marks, _) = self.cells(&[], &others);
        let kept: Vec<bool> = marks.iter().map(|m| !m.others).collect();
        found.settle_ids(&plain, &marks, &kept, "with");
        // Those that are the sketch's own come in the order they have there.
        found.regions.sort_by_key(|r| (order_of(&r.outer), r.id));
        Ok(found)
    }

    /// The curves by sketch and entity, so that nothing depends on how they came. Refused if there's no telling them from the
    /// sketch's own.
    pub(crate) fn in_order(&self, others: &[OtherCurve]) -> Result<Vec<OtherCurve>, SketchError> {
        if others.is_empty() {
            return Ok(Vec::new());
        }
        if let Some(id) = self.entities.iter().map(|e| e.id).chain(self.texts.iter().map(|t| t.id)).find(|id| id.0 >= FIRST_EDGE) {
            return Err(refusal(Reason::BadNumber, format!("entity {} has too high a number for the sketch to be cut by others", id.0), vec![id]));
        }
        if others.len() > MOST {
            return Err(refusal(Reason::BadNumber, format!("{} curves of other sketches are more than can cut one", others.len()), Vec::new()));
        }
        let mut out = others.to_vec();
        out.sort_by_key(|c| c.source);
        Ok(out)
    }
}
