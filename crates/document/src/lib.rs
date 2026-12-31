//! The parametric layer: a document holding parameters and an ordered list of features,
//! all of it plain data. A document can be saved, loaded, edited, and driven by a person,
//! a program or an AI agent through the same operations.
//!
//! **Names.** A feature has an id that never changes and is never reused. A face is named
//! by the feature that made it and a slot in that feature, written `f2:end` or `f2:side.3`,
//! and Booleans preserve these names. So "the edge between `f2:end` and `f2:side.0`" still
//! means the same edge after a dimension change, even when the edge has been split or
//! renumbered by features in between.
//!
//! **Rebuilding.** Each step has a cache key: a hash of its own resolved inputs and the keys
//! of what it depends on. A step whose key is unchanged reuses its previous result. Because
//! the key covers everything a result depends on, this one rule is correct for dimension
//! changes, edits, suppression and reordering alike.

use coreshape::blend::{chamfer_two, chamfer_with, fillet_with, BlendOptions, TwoDistances};
use coreshape::boolean::{intersect, split_by_sheet, subtract, trim_sheet, trim_sheet_by_plane, union, union_if_one, BoolOp, Keep};
use coreshape::multi::{boolean_many, merged_tools, sweep, PathStep};
use coreshape::sweep_path::{path_of_steps, sweep_path, SweepOptions};
use coreshape::PathPiece;
use coreshape::build::{
    box_solid, cone_frustum, cylinder, extrude, revolve, sphere, torus, SLOT_END_CAP, SLOT_SEG_BASE, SLOT_START_CAP,
};
use coreshape::error::{Error, Result};
use coreshape::math::*;
use coreshape::profile::{PathBuilder, Profile, Seg, SegGeom, Wire};
use coreshape::spline::Spline;
use coreshape::surface::Surface;
use coreshape::curve::Curve;
use coreshape::saved::{SavedError, SavedImport};
use coreshape::topo::{Body, CopyStep, FaceTag};
use coreshape::delete::delete_faces;
use coreshape::helix::{helix, Helix};
use coreshape::sheet_extend::{extend_sheet, extend_sheet_to};
use coreshape::sheet::{extrude_open, fill, revolve_open, sew, sheet_from_faces, sides_of, turned_over};
use coreshape::flat::flat_face_profile;
use coreshape::thicken::thicken;
use coreshape::tweak::{draft, offset, shell};
pub use coreshape_sketch::expr::{self, Env, Expr};
pub use coreshape_sketch::json::{self, Value};
use coreshape_sketch::{EntityId, Fault, Reason, RegionBy, RegionId};
use std::cell::{OnceCell, RefCell};
use std::collections::{HashMap, HashSet};
use std::sync::Arc;

mod ahead;
mod earlier;
pub use earlier::EARLIER_LIMIT;
#[doc(hidden)]
pub mod follow;
pub mod faults;
mod file_text;
mod gear;
mod hole;
mod hole_tables;
mod imprint;
mod others;
mod keys;
mod known_parts;
mod look_up;
mod measure;
mod picks;
mod planes;
mod query;
pub mod sha256;
#[doc(hidden)]
pub mod trace;
mod rib;
mod saved_steps;
mod sheet_choices;
mod sheet_flat;
mod sheet_metal;
mod sheet_make;
mod sheet_table;
mod sweep;
mod thin;
mod unchanged;
mod up_to;
pub use sheet_choices::{BendChoice, BendRef, CornerChoice, CornerReliefChoice, ReliefChoice, SheetChoices, SpanChoice};
pub use sheet_flat::{FlatBend, FlatEdge, FlatPattern};
pub use sheet_metal::{Alignment, BendPosition, Corner, CornerRelief, HemKind, ReliefKind};
pub use sheet_table::BendRow;
pub use sweep::{SweepHow, SweepTurning};
use sweep::{how_items, path_from_sketch, path_of_curves, read_curves, read_how, surface_to_keep_to, HOW_FIELDS};
pub use imprint::Imprint;
use imprint::{face_edges, name_edge_walls, Imprinted};
use others::Beside;
pub use others::read_with;
use hole::{listed_on, CopyMove, HoleId, Listed};
use keys::Keys;
pub use faults::SketchFault;
use faults::{note_faults, noted, unsolved};
pub use file_text::FileText;
pub use rib::RibDirection;
pub use hole::{on_cylinder, Fit, HoleAt, HoleCallout, HoleEnd, HoleFace, HoleNumbers, HolePlace, HoleSize, HoleSpec, HoleStyle, Tapped, ThreadCallout};
pub use planes::{default_x, line_ref_value, plane_ref_value, point_ref_value, read_line_ref, read_plane_ref, read_point_ref, AlongEdge, LineRef, PlaneDef, PlaneRef, PointRef, TangentAt};
use planes::{Geo, Looker};
pub use hole_tables::hole_sizes;
pub use saved_steps::{set_clock, SavedStep, StepFrom, StepHeader, StepSource, STEP_VERSION};
use saved_steps::{Key, Parts, Written};
use unchanged::{KnownKeys, Watched};
pub use coreshape::gear::{GearBody, GearShape, GearSizes};
pub use gear::{GearCallout, GearRim, GearSpec, Hand};
pub use keys::{face_keys, find_faces, find_one, FaceKey};
pub use picks::{edge_picks, vertex_picks};
pub use look_up::{edge_length, Match, QueryFault};
use look_up::{fault_of, forget_fault, Answers, Finder};
pub use measure::{shown_areas, Facets};
pub use query::{curve_word, edge_ask_value, edge_query_value, face_ask_value, face_query_value, read_edge_ask, read_edge_query, read_face_ask, read_face_query, surface_word, Ask, EdgeQuery, FaceQuery};

/// The file format's name and the version this code writes.
pub const FORMAT: &str = "coreshape-document";
pub const FORMAT_VERSION: f64 = 1.0;

/// Slot offset per closed region of a sketch. Leaves room for 999 holes per region.
const REGION_SLOTS: u32 = 1_000_000;
/// The most regions one sketch may make, which keeps every slot within a `u32`.
const MAX_REGIONS: usize = 4000;
/// Slot offset per hole within a region, matching `Profile::with_hole`.
const HOLE_SLOTS: u32 = 1000;
/// The walls an extrude sweeps from a part's face, `f9:wall.0` for the first face it lists, come after every slot a
/// sketch's regions can use.
const SLOT_WALL_BASE: u32 = SLOT_SEG_BASE + MAX_REGIONS as u32 * REGION_SLOTS;
/// The most faces one extrude may list, which keeps its walls' slots within a `u32`.
const MAX_EXTRUDED_FACES: usize = 100_000;
/// A thin wall's faces on the left of the curves they follow, and the ends of a wall along an open curve, come after the
/// walls: `f9:inner.side.3`, `f9:region.1.inner.hole.0.side.2`, `f9:start_of.side.0`, laid out as the sides they follow.
const SLOT_THIN_BASE: u32 = SLOT_WALL_BASE + MAX_EXTRUDED_FACES as u32;
/// The most regions and open curves a thin extrude may take from one sketch, which keeps its slots within a `u32`.
const MAX_THIN_REGIONS: u32 = 200;
/// A hole feature's faces come after a thin wall's: `f9:bore.3`, `f9:cbore.3`, `f9:tip.3`, `HOLE_PARTS` to a hole.
const SLOT_HOLE_BASE: u32 = SLOT_THIN_BASE + MAX_THIN_REGIONS * REGION_SLOTS;
const _: () = assert!(SLOT_HOLE_BASE as u64 + hole::MAX_HOLE_NUMBER as u64 * hole::HOLE_PARTS as u64 <= u32::MAX as u64);
/// The walls swept from the edges of the face a sketch is on, for each sketch a feature takes regions from, come after a gear's
/// faces: `f9:edge_wall.0`, and after those a thin wall's on the left of such edges, `f9:inner.edge_wall.0`.
const SLOT_EDGE_BASE: u32 = 4_250_000_000;
const _: () = assert!(gear::SLOT_GEAR_BASE as u64 + 8 * (coreshape::gear::MAX_TEETH as u64 + 2) <= SLOT_EDGE_BASE as u64);
/// The walls swept from the curves of other sketches that cut a region, laid out as those are: `f9:sketch_wall.0`, and after
/// those `f9:inner.sketch_wall.0`.
const SLOT_OTHER_BASE: u32 = SLOT_EDGE_BASE + 2 * MAX_REGIONS as u32;

// ----- Names -----

/// A feature's permanent id.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FeatureId(pub u32);

/// A stable name for a face, or for all the pieces it was split into.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct FaceRef {
    pub feature: FeatureId,
    pub slot: u32,
}

impl FeatureId {
    pub fn start_cap(self) -> FaceRef {
        FaceRef { feature: self, slot: SLOT_START_CAP }
    }

    pub fn end_cap(self) -> FaceRef {
        FaceRef { feature: self, slot: SLOT_END_CAP }
    }

    /// The face swept from a segment of the sketch's outer wire.
    pub fn side(self, segment: u32) -> FaceRef {
        FaceRef { feature: self, slot: SLOT_SEG_BASE + segment }
    }

    /// The face swept from a segment of a hole in the sketch's first region.
    pub fn hole_side(self, hole: u32, segment: u32) -> FaceRef {
        FaceRef { feature: self, slot: SLOT_SEG_BASE + (hole + 1) * HOLE_SLOTS + segment }
    }

    /// The face swept from a segment of the outer wire of one region of the sketch.
    pub fn region_side(self, region: u32, segment: u32) -> FaceRef {
        FaceRef { feature: self, slot: SLOT_SEG_BASE + segment + region * REGION_SLOTS }
    }

    /// The walls an extrude swept from the edges of the faces its `faces` entry `entry` picked. Each wall's key also
    /// holds the face across the edge it came from: `f9:wall.0[f2:side.3]`.
    pub fn wall(self, entry: u32) -> FaceRef {
        FaceRef { feature: self, slot: SLOT_WALL_BASE + entry }
    }

    /// The walls swept from edges of the face a sketch is on, for the region picks with `imprint`. `sketch` is that sketch's
    /// place among those the feature takes regions from. Each wall's key also holds the faces its edge is between:
    /// `f9:edge_wall.0[f2:end|f2:side.3]`.
    pub fn edge_wall(self, sketch: u32) -> FaceRef {
        FaceRef { feature: self, slot: SLOT_EDGE_BASE + sketch }
    }

    /// The walls swept from curves of other sketches, for the region picks with some in `with`. `sketch` is the place of the
    /// picked region's sketch among those the feature takes regions from. Each wall's key also holds the sketch and the entity
    /// it follows, named as a wall swept from it would be: `f9:sketch_wall.0[f4:side.7]`.
    pub fn sketch_wall(self, sketch: u32) -> FaceRef {
        FaceRef { feature: self, slot: SLOT_OTHER_BASE + sketch }
    }

    /// A face of hole `number` of a hole feature: `f9:bore.3`.
    pub fn hole_face(self, number: u32, face: HoleFace) -> FaceRef {
        FaceRef { feature: self, slot: SLOT_HOLE_BASE + number * hole::HOLE_PARTS + face.part() }
    }
}

impl FaceRef {
    pub fn tag(self) -> FaceTag {
        FaceTag { feature: self.feature.0, slot: self.slot }
    }

    pub fn from_tag(tag: FaceTag) -> FaceRef {
        FaceRef { feature: FeatureId(tag.feature), slot: tag.slot }
    }

    /// The name as people read it in a message: "the end face of feature 9", or "the face side 7 of feature 1".
    pub(crate) fn in_words(self) -> String {
        let name = self.name();
        let feature = self.feature.0;
        match name.split_once(':').map_or("", |(_, face)| face) {
            "start" => format!("the start face of feature {feature}"),
            "end" => format!("the end face of feature {feature}"),
            face if face.is_empty() || face.starts_with("slot.") => format!("a face of feature {feature}"),
            face => format!("the face {} of feature {feature}", face.replace(['.', '_'], " ")),
        }
    }

    /// The name used in files and tools: `f2:end`, `f2:side.3`, `f2:hole.0.side.1`,
    /// `f2:region.1.side.0`, `f2:wall.0` for an extruded face's walls, and for a thin wall `f2:inner.side.3`,
    /// `f2:start_of.side.0` and `f2:end_of.side.4`. A gear's are `f2:tip`, `f2:bore`, `f2:rim`, and `f2:left.3`, `f2:right.3`,
    /// `f2:left_foot.3`, `f2:right_foot.3` and `f2:root.3` for its third tooth.
    /// `f2:edge_wall.0` is for the walls on the edges of a sketch's face, and `f2:sketch_wall.0` for those on other sketches' curves.
    pub fn name(self) -> String {
        let f = self.feature.0;
        match self.slot {
            SLOT_START_CAP => format!("f{f}:start"),
            SLOT_END_CAP => format!("f{f}:end"),
            slot if slot >= SLOT_EDGE_BASE => {
                let (sketch, wall) = match slot.checked_sub(SLOT_OTHER_BASE) {
                    Some(sketch) => (sketch, "sketch_wall"),
                    None => (slot - SLOT_EDGE_BASE, "edge_wall"),
                };
                match sketch.checked_sub(MAX_REGIONS as u32) {
                    None => format!("f{f}:{wall}.{sketch}"),
                    Some(inner) => format!("f{f}:inner.{wall}.{inner}"),
                }
            }
            slot if slot >= gear::SLOT_GEAR_BASE => match gear::face_name(slot - gear::SLOT_GEAR_BASE) {
                Some(name) => format!("f{f}:{name}"),
                None => format!("f{f}:slot.{slot}"),
            },
            slot if slot >= SLOT_HOLE_BASE => {
                let rest = slot - SLOT_HOLE_BASE;
                match HoleFace::from_part(rest % hole::HOLE_PARTS) {
                    Some(face) => format!("f{f}:{}.{}", face.name(), rest / hole::HOLE_PARTS),
                    None => format!("f{f}:slot.{slot}"),
                }
            }
            slot if slot >= SLOT_THIN_BASE => {
                let rest = slot - SLOT_THIN_BASE;
                let (region, within) = (rest / REGION_SLOTS, rest % REGION_SLOTS);
                let (hole, segment) = (within / HOLE_SLOTS, within % HOLE_SLOTS);
                let mut out = format!("f{f}:");
                if region > 0 {
                    out.push_str(&format!("region.{region}."));
                }
                match hole * HOLE_SLOTS {
                    thin::START_OF => out.push_str("start_of."),
                    thin::END_OF => out.push_str("end_of."),
                    _ => {
                        out.push_str("inner.");
                        if hole > 0 {
                            out.push_str(&format!("hole.{}.", hole - 1));
                        }
                    }
                }
                out.push_str(&format!("side.{segment}"));
                out
            }
            slot if slot >= SLOT_WALL_BASE => format!("f{f}:wall.{}", slot - SLOT_WALL_BASE),
            slot => {
                let rest = slot - SLOT_SEG_BASE;
                let region = rest / REGION_SLOTS;
                let hole = (rest % REGION_SLOTS) / HOLE_SLOTS;
                let segment = rest % HOLE_SLOTS;
                let mut out = format!("f{f}:");
                if region > 0 {
                    out.push_str(&format!("region.{region}."));
                }
                if hole > 0 {
                    out.push_str(&format!("hole.{}.", hole - 1));
                }
                out.push_str(&format!("side.{segment}"));
                out
            }
        }
    }

    pub fn parse(text: &str) -> Result<FaceRef> {
        let bad = || Error::InvalidInput(format!("\"{text}\" is not a face name; they look like f2:end or f2:side.3"));
        let (feature, slot) = text.split_once(':').ok_or_else(bad)?;
        let id: u32 = feature.strip_prefix('f').and_then(|n| n.parse().ok()).ok_or_else(bad)?;
        let feature = FeatureId(id);
        match slot {
            "start" => return Ok(feature.start_cap()),
            "end" => return Ok(feature.end_cap()),
            _ => {}
        }
        if let Some(entry) = slot.strip_prefix("wall.") {
            let entry: u32 = entry.parse().map_err(|_| bad())?;
            if entry as usize >= MAX_EXTRUDED_FACES {
                return Err(bad());
            }
            return Ok(feature.wall(entry));
        }
        let (inner, plain) = slot.strip_prefix("inner.").map_or((0, slot), |rest| (MAX_REGIONS as u32, rest));
        let of_others = plain.strip_prefix("sketch_wall.");
        if let Some(sketch) = of_others.or_else(|| plain.strip_prefix("edge_wall.")) {
            let sketch: u32 = sketch.parse().map_err(|_| bad())?;
            if sketch as usize >= MAX_REGIONS {
                return Err(bad());
            }
            return Ok(if of_others.is_some() { feature.sketch_wall(inner + sketch) } else { feature.edge_wall(inner + sketch) });
        }
        if let Some(slot) = gear::face_slot(slot) {
            return Ok(FaceRef { feature, slot });
        }
        if let Some((face, number)) = slot.split_once('.').and_then(|(a, b)| Some((HoleFace::parse(a)?, b))) {
            let number: u32 = number.parse().map_err(|_| bad())?;
            if number >= hole::MAX_HOLE_NUMBER {
                return Err(bad());
            }
            return Ok(feature.hole_face(number, face));
        }
        let parts: Vec<&str> = slot.split('.').collect();
        let (mut region, mut hole, mut segment, mut thin) = (0u32, 0u32, None, None);
        let mut i = 0;
        while i < parts.len() {
            // A thin wall's faces, which take no number of their own.
            let flag = match parts[i] {
                "inner" => Some(0),
                "start_of" => Some(thin::START_OF),
                "end_of" => Some(thin::END_OF),
                _ => None,
            };
            if let Some(code) = flag {
                if thin.replace(code).is_some() {
                    return Err(bad());
                }
                i += 1;
                continue;
            }
            let n: u32 = parts.get(i + 1).ok_or_else(bad)?.parse().map_err(|_| bad())?;
            match parts[i] {
                "region" => region = n,
                "hole" => hole = n.checked_add(1).ok_or_else(bad)?,
                "side" => segment = Some(n),
                _ => return Err(bad()),
            }
            i += 2;
        }
        let segment = segment.ok_or_else(bad)?;
        if segment >= HOLE_SLOTS || hole >= REGION_SLOTS / HOLE_SLOTS || region as usize >= MAX_REGIONS {
            return Err(bad());
        }
        match thin {
            None => Ok(FaceRef { feature, slot: SLOT_SEG_BASE + region * REGION_SLOTS + hole * HOLE_SLOTS + segment }),
            Some(code) => {
                if region >= MAX_THIN_REGIONS || (code != 0 && hole != 0) || hole * HOLE_SLOTS >= thin::START_OF {
                    return Err(bad());
                }
                Ok(FaceRef { feature, slot: SLOT_THIN_BASE + region * REGION_SLOTS + code + hole * HOLE_SLOTS + segment })
            }
        }
    }
}

// ----- Parameters -----

/// A named value. The expression may refer to other parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct Parameter {
    pub name: String,
    pub value: Expr,
}

// ----- Sketches -----

pub type Point2 = [Expr; 2];
pub type Point3 = [Expr; 3];

fn p2(x: impl Into<Expr>, y: impl Into<Expr>) -> Point2 {
    [x.into(), y.into()]
}

pub fn point(x: impl Into<Expr>, y: impl Into<Expr>) -> Point2 {
    p2(x, y)
}

pub fn point3(x: impl Into<Expr>, y: impl Into<Expr>, z: impl Into<Expr>) -> Point3 {
    [x.into(), y.into(), z.into()]
}

/// Where a sketch or solid sits in space.
#[derive(Clone, PartialEq)]
pub struct Placement {
    pub origin: Point3,
    /// Normal of the sketch plane, or the axis of a solid.
    pub z: Point3,
    /// Direction of the sketch's x axis. Made perpendicular to `z`.
    pub x: Point3,
    /// A flat face this follows, for a sketch: at each rebuild the plane is that face's plane, wherever it's got to. The
    /// origin keeps its place within the plane, as a sketch's position on a face is its own, and the normal keeps the
    /// side of the face it started on.
    pub on_face: Option<FaceKey>,
    /// A plane this sits on: at each rebuild its origin, normal and x are that plane's, wherever it's got to, and the
    /// numbers above aren't used.
    pub on_plane: Option<PlaneRef>,
    /// With `on_plane`, an origin in that plane other than its own: this point, dropped square onto the plane.
    pub plane_origin: Option<PointRef>,
    /// With `on_plane`, an x direction other than the plane's own, laid flat into it.
    pub plane_x: Option<Point3>,
}

/// What's built goes by this text, so one that takes everything from its plane reads as it did before it could do otherwise.
impl std::fmt::Debug for Placement {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let Placement { origin, z, x, on_face, on_plane, plane_origin, plane_x } = self;
        let mut out = f.debug_struct("Placement");
        out.field("origin", origin).field("z", z).field("x", x).field("on_face", on_face).field("on_plane", on_plane);
        if plane_origin.is_some() || plane_x.is_some() {
            out.field("plane_origin", plane_origin).field("plane_x", plane_x);
        }
        out.finish()
    }
}

impl Placement {
    /// The XY plane, offset along Z.
    pub fn xy(z: impl Into<Expr>) -> Placement {
        Placement { origin: point3(0.0, 0.0, z), z: point3(0.0, 0.0, 1.0), x: point3(1.0, 0.0, 0.0), on_face: None, on_plane: None, plane_origin: None, plane_x: None }
    }

    pub fn at(origin: Point3) -> Placement {
        Placement { origin, z: point3(0.0, 0.0, 1.0), x: point3(1.0, 0.0, 0.0), on_face: None, on_plane: None, plane_origin: None, plane_x: None }
    }

    /// Placed with the given axis and x direction.
    pub fn new(origin: Point3, z: Point3, x: Point3) -> Placement {
        Placement { origin, z, x, on_face: None, on_plane: None, plane_origin: None, plane_x: None }
    }

    /// The placement of a frame computed in code.
    pub fn from_frame(f: &Frame) -> Placement {
        Placement {
            origin: point3(f.origin.x, f.origin.y, f.origin.z),
            z: point3(f.z.x, f.z.y, f.z.z),
            x: point3(f.x.x, f.x.y, f.x.z),
            on_face: None,
            on_plane: None,
            plane_origin: None,
            plane_x: None,
        }
    }

    /// On a plane, following it: Top, Front, Right, a plane feature or a flat face.
    pub fn on_plane(plane: PlaneRef) -> Placement {
        Placement { on_plane: Some(plane), ..Placement::xy(0.0) }
    }

    /// On a plane, following it, with an origin other than the plane's: a point, dropped square onto it.
    pub fn on_plane_at(plane: PlaneRef, origin: PointRef) -> Placement {
        Placement { plane_origin: Some(origin), ..Placement::on_plane(plane) }
    }

    /// This placement, following a flat face from here on.
    pub fn following(mut self, face: FaceKey) -> Placement {
        self.on_face = Some(face);
        self
    }

    fn resolve(&self, env: &Env) -> Result<Frame> {
        let v = |p: &Point3| -> Result<Vec3> { Ok(v3(num(&p[0], env)?, num(&p[1], env)?, num(&p[2], env)?)) };
        let (o, z, x) = (v(&self.origin)?, v(&self.z)?, v(&self.x)?);
        for d in [z, x] {
            // Written so that a length that overflowed fails too.
            if !(d.norm() >= 1e-12 && d.norm() <= 1e150) {
                return Err(Error::InvalidInput("a placement direction must have a sensible, non-zero length".into()));
            }
        }
        if z.cross(x).norm() < 1e-9 * z.norm() * x.norm() {
            return Err(Error::InvalidInput("a placement's z and x directions are parallel; state an x that isn't".into()));
        }
        Ok(Frame::new(o, z, x))
    }
}

/// One step along a sketch path.
#[derive(Clone, Debug, PartialEq)]
pub enum Move {
    Line { to: Point2 },
    Arc { to: Point2, center: Point2, ccw: bool },
    /// A smooth curve from where the path is, through these points, ending on the last.
    Spline { through: Vec<Point2> },
}

/// A closed curve in a sketch. Segments are numbered in order, starting at 0. Rectangles
/// number bottom, right, top, left. A circle's two halves share the number 0.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    Rect { x: Expr, y: Expr, w: Expr, h: Expr },
    RoundedRect { cx: Expr, cy: Expr, w: Expr, h: Expr, r: Expr },
    Circle { cx: Expr, cy: Expr, r: Expr },
    Polygon { points: Vec<Point2> },
    Path { start: Point2, moves: Vec<Move> },
    /// A chain of moves that isn't closed, for a surface to sweep. It's in a region's `outer` with nothing else in the region.
    OpenPath { start: Point2, moves: Vec<Move> },
    /// An ellipse with radii along the sketch's axes, turned counter-clockwise by `degrees`.
    Ellipse { cx: Expr, cy: Expr, rx: Expr, ry: Expr, degrees: Expr },
}

impl Shape {
    pub fn rect(x: impl Into<Expr>, y: impl Into<Expr>, w: impl Into<Expr>, h: impl Into<Expr>) -> Shape {
        Shape::Rect { x: x.into(), y: y.into(), w: w.into(), h: h.into() }
    }

    /// A rectangle centred on the sketch origin.
    pub fn centered(w: &str, h: &str) -> Shape {
        Shape::Rect {
            x: format!("-({w}) / 2").as_str().into(),
            y: format!("-({h}) / 2").as_str().into(),
            w: w.into(),
            h: h.into(),
        }
    }

    pub fn circle(cx: impl Into<Expr>, cy: impl Into<Expr>, r: impl Into<Expr>) -> Shape {
        Shape::Circle { cx: cx.into(), cy: cy.into(), r: r.into() }
    }

    pub fn rounded(cx: impl Into<Expr>, cy: impl Into<Expr>, w: impl Into<Expr>, h: impl Into<Expr>, r: impl Into<Expr>) -> Shape {
        Shape::RoundedRect { cx: cx.into(), cy: cy.into(), w: w.into(), h: h.into(), r: r.into() }
    }

    pub fn polygon(points: Vec<Point2>) -> Shape {
        Shape::Polygon { points }
    }

    fn resolve(&self, env: &Env) -> Result<Wire> {
        let at = |p: &Point2| -> Result<Vec2> { Ok(v2(num(&p[0], env)?, num(&p[1], env)?)) };
        Ok(match self {
            Shape::Rect { x, y, w, h } => Wire::rect(num(x, env)?, num(y, env)?, num(w, env)?, num(h, env)?),
            Shape::RoundedRect { cx, cy, w, h, r } => {
                Wire::rounded_rect(num(w, env)?, num(h, env)?, num(r, env)?).translated(v2(num(cx, env)?, num(cy, env)?))
            }
            Shape::Circle { cx, cy, r } => Wire::circle(v2(num(cx, env)?, num(cy, env)?), num(r, env)?),
            Shape::Polygon { points } => {
                if points.len() < 3 {
                    return Err(Error::InvalidProfile("a polygon needs at least three points".into()));
                }
                let pts = points.iter().map(at).collect::<Result<Vec<Vec2>>>()?;
                Wire::polygon(&pts)
            }
            Shape::Path { start, moves } | Shape::OpenPath { start, moves } => {
                let mut path = PathBuilder::new(at(start)?);
                for m in moves {
                    path = match m {
                        Move::Line { to } => path.line_to(at(to)?),
                        Move::Arc { to, center, ccw } => path.arc_to(at(to)?, at(center)?, *ccw),
                        Move::Spline { through } => {
                            let here = path.cursor();
                            let mut points = vec![v3(here.x, here.y, 0.0)];
                            for p in through {
                                let q = at(p)?;
                                points.push(v3(q.x, q.y, 0.0));
                            }
                            path.spline_to(Spline::through(&points)?)
                        }
                    };
                }
                if matches!(self, Shape::OpenPath { .. }) {
                    path.open()
                } else {
                    path.close()
                }
            }
            Shape::Ellipse { cx, cy, rx, ry, degrees } => {
                let turn = num(degrees, env)?.to_radians();
                let (x, y) = (v3(turn.cos(), turn.sin(), 0.0), v3(-turn.sin(), turn.cos(), 0.0));
                let center = v3(num(cx, env)?, num(cy, env)?, 0.0);
                let spline = Spline::ellipse_arc(center, x, y, num(rx, env)?, num(ry, env)?, 0.0, TAU)?;
                Wire { segs: vec![Seg { geom: SegGeom::Spline(Arc::new(spline)), id: 0 }] }
            }
        })
    }
}

/// Repeats a region within a sketch.
#[derive(Clone, Debug, PartialEq)]
pub enum Repeat {
    /// Copies around a circle about the sketch origin, each moved out to `radius` at evenly
    /// spaced angles. The region is drawn as if centred on the sketch origin.
    Circular { count: Expr, radius: Expr, start_degrees: Expr },
    /// A grid of copies, starting where the region is drawn.
    Grid { nx: Expr, ny: Expr, dx: Expr, dy: Expr },
}

/// A closed area of a sketch: an outer wire, and any holes.
#[derive(Clone, Debug, PartialEq)]
pub struct Region {
    pub outer: Shape,
    pub holes: Vec<Shape>,
    pub repeat: Option<Repeat>,
}

impl Region {
    pub fn new(outer: Shape) -> Region {
        Region { outer, holes: Vec::new(), repeat: None }
    }

    pub fn hole(mut self, hole: Shape) -> Region {
        self.holes.push(hole);
        self
    }

    pub fn repeated(mut self, repeat: Repeat) -> Region {
        self.repeat = Some(repeat);
        self
    }
}

fn count_of(e: &Expr, env: &Env, what: &str) -> Result<usize> {
    let n = num(e, env)?.round();
    if !(1.0..=MAX_REGIONS as f64).contains(&n) {
        return Err(Error::InvalidInput(format!("{what} of {n} is out of range: it must be from 1 to {MAX_REGIONS}")));
    }
    Ok(n as usize)
}

/// The open paths among a sketch's regions, which no region is made from.
fn resolve_open(regions: &[Region], env: &Env) -> Result<Vec<Wire>> {
    let mut out = Vec::new();
    for region in regions {
        if !matches!(region.outer, Shape::OpenPath { .. }) {
            continue;
        }
        if !region.holes.is_empty() || region.repeat.is_some() {
            return Err(Error::InvalidProfile("an open path can't have holes or be repeated".into()));
        }
        let wire = region.outer.resolve(env)?;
        wire.check_open()?;
        out.push(wire);
    }
    Ok(out)
}

fn resolve_regions(regions: &[Region], env: &Env) -> Result<Vec<Profile>> {
    let mut out = Vec::new();
    for region in regions {
        if matches!(region.outer, Shape::OpenPath { .. }) {
            continue;
        }
        let mut base = Profile::new(region.outer.resolve(env)?);
        for h in &region.holes {
            base = base.with_hole(h.resolve(env)?);
        }
        let shift = |by: Vec2| Profile {
            outer: base.outer.translated(by),
            holes: base.holes.iter().map(|h| h.translated(by)).collect(),
        };
        match &region.repeat {
            None => out.push(base.clone()),
            Some(Repeat::Circular { count, radius, start_degrees }) => {
                let n = count_of(count, env, "a circular count")?;
                let (r, start) = (num(radius, env)?, num(start_degrees, env)?.to_radians());
                for i in 0..n {
                    let a = start + TAU * i as f64 / n as f64;
                    out.push(shift(v2(r * a.cos(), r * a.sin())));
                }
            }
            Some(Repeat::Grid { nx, ny, dx, dy }) => {
                let (nx, ny) = (count_of(nx, env, "a grid count")?, count_of(ny, env, "a grid count")?);
                if nx * ny > MAX_REGIONS {
                    return Err(Error::InvalidInput(format!("a grid of {nx} by {ny} is more than the {MAX_REGIONS} regions a sketch can make")));
                }
                let (dx, dy) = (num(dx, env)?, num(dy, env)?);
                for i in 0..nx {
                    for j in 0..ny {
                        out.push(shift(v2(dx * i as f64, dy * j as f64)));
                    }
                }
            }
        }
        if out.len() > MAX_REGIONS {
            return Err(Error::InvalidInput(format!("a sketch can make at most {MAX_REGIONS} regions")));
        }
    }
    Ok(out)
}

// ----- Edge selection -----

/// A place along a chain of edges.
#[derive(Clone, Debug, PartialEq)]
pub enum PartPlace {
    /// As a share of its length, from 0 to 1.
    Share(Expr),
    /// In mm from the end it's measured from.
    FromStart(Expr),
    /// In mm back from the other end.
    FromEnd(Expr),
}

impl PartPlace {
    fn expr(&self) -> &Expr {
        match self {
            PartPlace::Share(x) | PartPlace::FromStart(x) | PartPlace::FromEnd(x) => x,
        }
    }

    fn at(&self, env: &Env) -> Result<coreshape::Place> {
        let x = num(self.expr(), env)?;
        Ok(match self {
            PartPlace::Share(_) => coreshape::Place::Share(x),
            PartPlace::FromStart(_) => coreshape::Place::FromStart(x),
            PartPlace::FromEnd(_) => coreshape::Place::FromEnd(x),
        })
    }

    fn value(&self) -> Value {
        match self {
            PartPlace::Share(x) => expr_value(x),
            PartPlace::FromStart(x) => Value::obj(vec![("from_start", expr_value(x))]),
            PartPlace::FromEnd(x) => Value::obj(vec![("from_end", expr_value(x))]),
        }
    }

    fn read(v: &Value, key: &str) -> Result<PartPlace> {
        let place = field(v, key, "a fillet's \"part\"")?;
        let wrong = || Error::InvalidInput(format!("a fillet's part has \"{key}\" as a share of the length from 0 to 1, or in mm as {{\"from_start\": 5}} or {{\"from_end\": 5}}"));
        let Value::Obj(items) = place else { return expr_field(v, key, "a fillet's \"part\"").map(PartPlace::Share) };
        let [(word, _)] = items.as_slice() else { return Err(wrong()) };
        let x = |word: &str| expr_field(place, word, "a place along an edge");
        match word.as_str() {
            "from_start" => x("from_start").map(PartPlace::FromStart),
            "from_end" => x("from_end").map(PartPlace::FromEnd),
            _ => Err(wrong()),
        }
    }
}

/// Which edges a blend applies to, in terms that survive a rebuild.
#[derive(Clone, Debug, PartialEq)]
pub enum EdgeSelect {
    /// Every edge of the body.
    All,
    /// Edges between two named faces.
    Between(FaceRef, FaceRef),
    /// All edges bounding a named face.
    OnFace(FaceRef),
    /// All edges bounding the faces a key picks, which a plain name can't narrow to one copy.
    OnFaceKey(FaceKey),
    /// Edges between the faces two keys pick.
    BetweenKeys(FaceKey, FaceKey),
    /// One of the places where two faces meet more than once: a chain of edges between the faces two keys pick, which
    /// ends at faces `ends` picks, and is the `nth` of those by where it is, if even that doesn't tell. A chain is edges
    /// between the same two faces on one curve, meeting end to end, as the two halves of a rim do.
    Chain { between: (FaceKey, FaceKey), ends: Vec<FaceKey>, nth: Option<u32> },
    /// Edges whose midpoint is within a distance of a point.
    Near { point: Point3, tolerance: Expr },
    /// Edges whose midpoint lies in a box.
    InBox { min: Point3, max: Point3 },
    /// Straight edges parallel to a direction.
    Parallel(Point3),
    /// Circular edges of a radius.
    Radius(Expr),
    /// Edges matching any of these.
    Any(Vec<EdgeSelect>),
    /// Edges matching all of these.
    Both(Vec<EdgeSelect>),
    /// Whatever a query finds, looked up at every rebuild. See `EdgeQuery`.
    Query(Box<Ask<EdgeQuery>>),
}

impl EdgeSelect {
    fn matches(&self, body: &Body, e: usize, uses: &[Vec<(usize, usize, usize, bool)>], env: &Env, keys: &Keys, answers: &Answers) -> Result<bool> {
        let touches = |r: &FaceRef| uses[e].iter().any(|u| body.faces[u.0].tag == r.tag());
        let at = |p: &Point3| -> Result<Vec3> { Ok(v3(num(&p[0], env)?, num(&p[1], env)?, num(&p[2], env)?)) };
        Ok(match self {
            EdgeSelect::All => true,
            EdgeSelect::Between(a, b) => {
                if a == b {
                    uses[e].len() == 2 && uses[e].iter().all(|u| body.faces[u.0].tag == a.tag())
                } else {
                    touches(a) && touches(b)
                }
            }
            EdgeSelect::OnFace(f) => touches(f),
            EdgeSelect::OnFaceKey(k) => uses[e].iter().any(|u| keys.matches(body, u.0, k)),
            EdgeSelect::BetweenKeys(a, b) => match uses[e].as_slice() {
                [x, y] => {
                    (keys.matches(body, x.0, a) && keys.matches(body, y.0, b)) || (keys.matches(body, x.0, b) && keys.matches(body, y.0, a))
                }
                _ => false,
            },
            EdgeSelect::Chain { between: (a, b), ends, nth } => {
                let fits = |e: usize| {
                    let between = match uses[e].as_slice() {
                        [x, y] => {
                            (keys.matches(body, x.0, a) && keys.matches(body, y.0, b)) || (keys.matches(body, x.0, b) && keys.matches(body, y.0, a))
                        }
                        _ => false,
                    };
                    between && {
                        let chains = keys.chains(body);
                        let at = &chains.ends[chains.of[e]];
                        ends.iter().all(|k| at.iter().any(|&h| Keys::base_matches(body, h, k)))
                    }
                };
                if !fits(e) {
                    return Ok(false);
                }
                match nth {
                    None => true,
                    Some(n) => {
                        let order = keys.chain_order(body, &edge_select_value(self).to_text(), a, fits);
                        order.get(*n as usize) == Some(&keys.chains(body).of[e])
                    }
                }
            }
            EdgeSelect::Near { point, tolerance } => body.edge_midpoint(e).dist(at(point)?) <= num(tolerance, env)?,
            EdgeSelect::InBox { min, max } => {
                let (lo, hi, m) = (at(min)?, at(max)?, body.edge_midpoint(e));
                m.x >= lo.x && m.x <= hi.x && m.y >= lo.y && m.y <= hi.y && m.z >= lo.z && m.z <= hi.z
            }
            EdgeSelect::Parallel(d) => {
                let d = at(d)?;
                if d.norm() < 1e-12 {
                    return Err(Error::InvalidInput("an edge direction has zero length".into()));
                }
                body.edge_is_parallel(e, d.normalized())
            }
            EdgeSelect::Radius(r) => body.edge_is_arc_of_radius(e, num(r, env)?),
            EdgeSelect::Any(list) => {
                for q in list {
                    if q.matches(body, e, uses, env, keys, answers)? {
                        return Ok(true);
                    }
                }
                false
            }
            EdgeSelect::Both(list) => {
                for q in list {
                    if !q.matches(body, e, uses, env, keys, answers)? {
                        return Ok(false);
                    }
                }
                true
            }
            EdgeSelect::Query(ask) => answers.has(ask, e)?,
        })
    }

    /// Features this selection refers to by name.
    fn references(&self, out: &mut Vec<FeatureId>) {
        match self {
            EdgeSelect::Between(a, b) => {
                out.push(a.feature);
                out.push(b.feature);
            }
            EdgeSelect::OnFace(f) => out.push(f.feature),
            EdgeSelect::OnFaceKey(k) => k.references(out),
            EdgeSelect::BetweenKeys(a, b) => {
                a.references(out);
                b.references(out);
            }
            EdgeSelect::Chain { between: (a, b), ends, .. } => {
                for k in std::iter::once(a).chain([b]).chain(ends) {
                    k.references(out);
                }
            }
            EdgeSelect::Any(list) | EdgeSelect::Both(list) => {
                for q in list {
                    q.references(out);
                }
            }
            EdgeSelect::Query(ask) => ask.query.references(out),
            _ => {}
        }
    }

    /// Whether this names something in the model, as a click does, rather than asking for whatever fits, as a radius or a
    /// box does. A list of picks needs each one to still be there.
    fn is_pick(&self) -> bool {
        match self {
            EdgeSelect::Between(..) | EdgeSelect::OnFace(_) | EdgeSelect::OnFaceKey(_) | EdgeSelect::BetweenKeys(..) | EdgeSelect::Chain { .. } | EdgeSelect::Near { .. } => true,
            EdgeSelect::Both(list) => list.iter().any(EdgeSelect::is_pick),
            EdgeSelect::All | EdgeSelect::InBox { .. } | EdgeSelect::Parallel(_) | EdgeSelect::Radius(_) | EdgeSelect::Any(_) | EdgeSelect::Query(_) => false,
        }
    }

    /// The same pick with each name that nothing has any more as the face it's part of by now, if there is one: see
    /// `keys::merged_into`. None if that changes nothing, or if it's an edge between two faces that are one now.
    fn where_merged(&self, body: &Body) -> Option<EdgeSelect> {
        let now = |k: &FaceKey| keys::merged_into(body, k);
        let pair = |a: &FaceKey, b: &FaceKey| {
            let (x, y) = (now(a), now(b));
            if x.is_none() && y.is_none() {
                return None;
            }
            let (x, y) = (x.unwrap_or_else(|| a.clone()), y.unwrap_or_else(|| b.clone()));
            (keys::find_faces(body, &x) != keys::find_faces(body, &y)).then_some(EdgeSelect::BetweenKeys(x, y))
        };
        match self {
            EdgeSelect::Between(a, b) => pair(&FaceKey::plain(*a), &FaceKey::plain(*b)),
            EdgeSelect::BetweenKeys(a, b) => pair(a, b),
            EdgeSelect::OnFace(f) => now(&FaceKey::plain(*f)).map(EdgeSelect::OnFaceKey),
            EdgeSelect::OnFaceKey(k) => now(k).map(EdgeSelect::OnFaceKey),
            _ => None,
        }
    }

    /// The face keys in it.
    fn keys<'a>(&'a self, out: &mut Vec<&'a FaceKey>) {
        match self {
            EdgeSelect::OnFaceKey(k) => out.push(k),
            EdgeSelect::BetweenKeys(a, b) => out.extend([a, b]),
            EdgeSelect::Chain { between: (a, b), ends, .. } => {
                out.extend([a, b]);
                out.extend(ends);
            }
            EdgeSelect::Any(list) | EdgeSelect::Both(list) => list.iter().for_each(|q| q.keys(out)),
            _ => {}
        }
    }

    fn collect_exprs<'a>(&'a self, out: &mut Vec<&'a Expr>) {
        match self {
            EdgeSelect::Near { point, tolerance } => {
                out.extend(point.iter());
                out.push(tolerance);
            }
            EdgeSelect::InBox { min, max } => {
                out.extend(min.iter());
                out.extend(max.iter());
            }
            EdgeSelect::Parallel(d) => out.extend(d.iter()),
            EdgeSelect::Radius(r) => out.push(r),
            EdgeSelect::Any(list) | EdgeSelect::Both(list) => {
                for q in list {
                    q.collect_exprs(out);
                }
            }
            EdgeSelect::Query(ask) => ask.query.collect_exprs(out),
            _ => {}
        }
    }
}

// ----- Features -----

/// How a new solid combines with the bodies a feature acts on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Add,
    Remove,
    Intersect,
    /// Combines with nothing, and each connected solid becomes a body of its own, so that parts stay parts, and can touch
    /// or overlap. Joining them would lose that, and can fail where they meet.
    NewBody,
    /// Makes a sheet and not a solid: what an extrude, revolve, sweep, loft or helix would have made, without its caps, and
    /// an extrude or revolve can sweep a sketch's open curves as well. It combines with nothing, and each connected piece is a
    /// body of its own.
    Surface,
}

/// What cuts a sheet.
#[derive(Clone, Debug, PartialEq)]
pub enum TrimTool {
    /// A body: a solid, or a sheet that reaches right across. `Outside` of a sheet is in front of it, the way its faces face.
    Body(BodyId),
    /// A plane. `Outside` is the side its normal points to.
    Plane(PlaneRef),
    /// A sketch's regions, swept through the sheet along the sketch's normal, as a cookie cutter is.
    Sketch(FeatureId),
    /// A sheet, carried on past its boundary, as `ExtendSheet` would, as far as it takes to cut right across. The tool itself
    /// stays as it is.
    ExtendedBody(BodyId),
}

/// How far an extended sheet's edges go.
#[derive(Clone, Debug, PartialEq)]
pub enum SheetEnd {
    /// This far along the sheet's surface. Negative pulls them back in.
    Distance(Expr),
    /// To the whole surface a face is on, as far as it goes.
    UpToFace(FaceKey),
    UpToPlane(PlaneRef),
    /// To a part, solid or sheet, which all of each edge has to reach.
    UpToPart(BodyId),
}

/// What a split cuts with.
#[derive(Clone, Debug, PartialEq)]
pub enum SplitTool {
    /// A plane, facing the side whose piece keeps the part's name.
    Plane(PlaneRef),
    /// The whole surface a face is on, as far as it goes: a plane, facing out of its part as the face does, or a cylinder,
    /// cone, sphere or torus, whose inside keeps the part's name.
    Face(FaceKey),
    /// A solid part.
    Body(BodyId),
}

/// Which part of a cut sheet stays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrimKeep {
    Outside,
    Inside,
    /// Both, as bodies of their own.
    Both,
}

/// Which body of a document: the feature that made it, and which of that feature's bodies it is. Written `f3` for the
/// first or only one and `f3.2` for the others. A body is one connected solid, with any voids inside it. A cut that splits
/// one leaves the name on the piece that was there before, and the others are named for the feature that split it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct BodyId {
    pub feature: FeatureId,
    pub index: u32,
}

impl BodyId {
    pub fn text(self) -> String {
        if self.index == 0 {
            format!("f{}", self.feature.0)
        } else {
            format!("f{}.{}", self.feature.0, self.index)
        }
    }

    pub fn parse(text: &str) -> Result<BodyId> {
        let bad = || Error::InvalidInput(format!("\"{text}\" isn't the name of a body: they look like f3 or f3.2"));
        let rest = text.strip_prefix('f').ok_or_else(bad)?;
        let (feature, index) = rest.split_once('.').unwrap_or((rest, "0"));
        let digits = |t: &str| !t.is_empty() && t.bytes().all(|b| b.is_ascii_digit());
        if !digits(feature) || !digits(index) {
            return Err(bad());
        }
        Ok(BodyId { feature: FeatureId(feature.parse().map_err(|_| bad())?), index: index.parse().map_err(|_| bad())? })
    }
}

/// Some edges and their radius, in a fillet with more than one.
#[derive(Clone, Debug, PartialEq)]
pub struct RadiusSet {
    pub edges: EdgeSelect,
    pub radius: RadiusLaw,
}

/// What radius a set of edges has.
#[derive(Clone, Debug, PartialEq)]
pub enum RadiusLaw {
    Constant(Expr),
    /// By how far along the chain of edges, from 0 to 1, in straight lines between these. It's measured from the end nearest
    /// `start`, or without one, from the end with the lowest x, then y, then z.
    Along { stations: Vec<(Expr, Expr)>, start: Option<Point3> },
}

#[derive(Clone, Debug, PartialEq)]
pub enum Primitive {
    Box { dx: Expr, dy: Expr, dz: Expr },
    Cylinder { radius: Expr, height: Expr },
    Cone { r0: Expr, r1: Expr, height: Expr },
    Sphere { radius: Expr },
    Torus { major: Expr, minor: Expr },
}

/// What a feature does.
#[derive(Clone, Debug, PartialEq)]
pub enum Op {
    Sketch { plane: Placement, regions: Vec<Region> },
    /// A sketch drawn with constraints and dimensions, solved at each rebuild. Dimensions may be
    /// expressions over the document's parameters. A face swept from it is named by the entity it
    /// came from, `f3:side.7` for entity 7, so the name doesn't depend on drawing order.
    ConstrainedSketch { plane: Placement, sketch: coreshape_sketch::Sketch },
    /// Extrudes a sketch along its normal, from `start` for `length`.
    /// With `regions` it takes those, from any sketches, and otherwise whatever `sketch` gives. With `faces` it takes those
    /// flat faces of parts too, each along its own outward normal, holes and all. Its walls are named `f9:wall.0` for the
    /// first face listed, with the face across the edge in its key, and its ends are `start` and `end`, with the face they
    /// came from in their key. With an `end` other than `Blind`, `length` isn't used, and is only kept for going back to
    /// it. `opposite` goes the other way. With `thin` it extrudes a wall along the sketch's outlines and open curves in
    /// place of its regions: see `Thin`.
    Extrude { sketch: Option<FeatureId>, start: Expr, length: Expr, mode: Mode, regions: Vec<RegionPick>, faces: Vec<FaceKey>, end: ExtrudeEnd, opposite: bool, thin: Option<Thin> },
    /// Revolves a sketch. With an `axis`, about that line in the sketch's plane, as drawn, turning right-handed around its
    /// direction. Without one, about the sketch's Z axis, with profile x the distance from the axis and y the height along it.
    /// With `regions` it takes those, from any sketches, and otherwise whatever `sketch` gives. With an `axis`, a region from
    /// another sketch has to be in the same plane as `sketch`, and without one it goes around its own sketch's Z axis.
    /// With `thin` it turns a wall along the sketch's outlines and open curves in place of its regions: see `Thin`.
    Revolve { sketch: FeatureId, degrees: Expr, mode: Mode, axis: Option<RevolveAxis>, regions: Vec<RegionPick>, thin: Option<Thin> },
    Solid { primitive: Primitive, at: Placement, mode: Mode },
    /// The solids in a STEP file, kept here in full so that the document stands alone. Their faces are named by their
    /// place in the file: `f3:side.0` is the first. A piece cut from a wide face keeps that face's name.
    ImportStep { text: FileText, mode: Mode },
    /// Each distinct solid in a STEP file once, as a new body in its own coordinates, for an assembly to use.
    ImportStepParts { text: FileText },
    Fillet { edges: EdgeSelect, radius: Expr, propagate: bool },
    /// A fillet by how wide its round is from rim to rim, straight across, in place of its radius.
    FilletWidth { edges: EdgeSelect, width: Expr, propagate: bool },
    /// A fillet on part of each smooth chain of edges, between two places along it, measured from the end nearest `start`, or
    /// without one, from the end with the lowest x, then y, then z. It stops square there.
    FilletPart { edges: EdgeSelect, radius: Expr, from: PartPlace, to: PartPlace, start: Option<Point3> },
    /// A fillet that's told what to do where it runs into an edge of a face beside its own: keep that edge, or move it.
    FilletOverflow { edges: EdgeSelect, radius: Expr, overflow: coreshape::Overflow, propagate: bool },
    /// A fillet whose section isn't one circle's arc. With a `second` radius each side of an edge has its own, the first along
    /// the face a chamfer's first distance would be, `flip` and `flipped` turning that round as there. With `rho` it's a conic.
    FilletShaped { edges: EdgeSelect, radius: Expr, second: Option<Expr>, flip: bool, flipped: Option<EdgeSelect>, rho: Option<Expr>, propagate: bool },
    /// The same with a `magnitude` from 0 to 0.999, by which it's as curved at each of its sides as the face it ends on is there, or
    /// with `smooth_corners`, or both.
    FilletCurved { edges: EdgeSelect, radius: Expr, second: Option<Expr>, flip: bool, flipped: Option<EdgeSelect>, rho: Option<Expr>, magnitude: Option<Expr>, smooth_corners: bool, propagate: bool },
    /// A round in place of the `middle` faces, tangent to them and to the faces on either side.
    FullRound { side1: Vec<FaceKey>, middle: Vec<FaceKey>, side2: Vec<FaceKey> },
    /// A fillet with more than one radius: on different edges, which can meet at a corner, or varying along a chain.
    FilletRadii { sets: Vec<RadiusSet> },
    Chamfer { edges: EdgeSelect, distance: Expr, propagate: bool },
    /// A chamfer that's told what to do where it runs into an edge of a face beside its own, as `FilletOverflow` is.
    ChamferOverflow { edges: EdgeSelect, distance: Expr, overflow: coreshape::Overflow, propagate: bool },
    /// A chamfer with a distance of its own along the face on either side. `distance` is along the first side of each edge, as
    /// `coreshape::first_faces` says which that is, `flip` swaps the two everywhere, and the edges `flipped` picks, with what
    /// carries on from them, go the other way round from the rest.
    ChamferTwo { edges: EdgeSelect, distance: Expr, second: Expr, flip: bool, flipped: Option<EdgeSelect>, propagate: bool },
    /// A solid through sections in order, each a sketch holding one outline or one region of a sketch, with free-form sides.
    /// Straight between two sections, and a smooth cubic through three or more. Sides are named from the first section.
    /// With `thin` it lofts walls through the sections' outlines or open curves, each as thick as it says in its own
    /// section's plane: see `Thin`. As a surface, its sections can all be open curves, for a sheet between them.
    Loft { sections: Vec<LoftSection>, mode: Mode, thin: Option<Thin>, shape: LoftShape },
    /// Sweeps a sketch along a path: steps from the sketch plane, heading along its normal, or a sketch's curves, or a
    /// part's edges, of any kind and with corners, which are mitred. See `SweepPath`. With `thin` it sweeps a wall along the sketch's outlines and
    /// open curves in place of its regions: see `Thin`. With `regions` it takes those, from any sketches, and otherwise whatever
    /// `sketch` gives. Each goes from its own sketch's plane, as an extrude's do: along the steps from there, or along the
    /// curves of the path from their end in that plane.
    Sweep { sketch: FeatureId, path: SweepPath, mode: Mode, regions: Vec<RegionPick>, thin: Option<Thin> },
    /// Sweeps a sketch along a helix around an axis: a spring, a thread or a twisted bar. `pitch` is how far along the axis
    /// one turn goes. The axis can be given as numbers or name a line, which it then follows. The sides are named from
    /// the sketch, and the ends are the start and end caps.
    /// With `regions` it takes those, from any sketches, each from its own sketch's plane and about the one axis.
    Helix { sketch: FeatureId, axis: LineRef, pitch: Expr, turns: Expr, left_handed: bool, mode: Mode, regions: Vec<RegionPick> },
    /// Deletes faces, picked by name or key, and closes the gap by letting their neighbours grow. It adds no faces, and
    /// what's left keeps its names.
    DeleteFace { faces: Vec<FaceKey> },
    /// Deletes faces and leaves the gap open, so what's left is a sheet, whether the body was one or a solid.
    RemoveFaces { faces: Vec<FaceKey> },
    /// Moves edges of a sheet's boundary along its surface: out, which extends it, or in, if the distance is negative, or out to
    /// something. The edges picked that are between two faces don't count, so all of a sheet's can be picked at once. The
    /// surfaces and the edges beside them carry on as what they are. No face is added, and names stay.
    ExtendSheet { edges: EdgeSelect, end: SheetEnd },
    /// Trims two sheets by each other and joins them where they cross: the one it acts on, and `tool`, which becomes part of
    /// it. `keep` and `keep_tool` say which part of each stays: in front of the other, the way its faces face (`Outside`), or
    /// behind it (`Inside`).
    MutualTrim { tool: BodyId, keep: TrimKeep, keep_tool: TrimKeep },
    /// A solid between faces and a copy of them moved along their normals, `thickness` outward, or inward if negative.
    /// Named as this feature's start cap for the near faces, its end cap for the far ones, and sides for the walls.
    Thicken { faces: Vec<FaceKey>, thickness: Expr, mode: Mode },
    /// Repeats earlier features, or the whole body if `of` is empty. A copy keeps the names of what
    /// it copied, so a face's name covers the original and all its copies.
    Pattern { of: Vec<FeatureId>, along: PatternPath },
    /// Reflects earlier features, or the whole body if `of` is empty, across a plane, adding them to
    /// the originals. A reflection keeps names too.
    Mirror { of: Vec<FeatureId>, plane: PlaneRef },
    /// Moves every face outward by a distance, or inward if negative. Sharp edges stay sharp.
    Offset { distance: Expr },
    /// Hollows the body to walls of a thickness, leaving named faces open. An inner wall is named
    /// for this feature, with the slot of the face it follows: `f9:side.3` lies behind `f2:side.3`.
    Shell { open: Vec<FaceRef>, thickness: Expr },
    /// Tapers named faces, keeping them in place on the neutral plane, along a pull that is its normal. A positive angle
    /// narrows the part along the pull, and widens a hole.
    Draft { faces: Vec<FaceRef>, neutral: PlaneRef, degrees: Expr },
    /// Moves the bodies it acts on, or with `copy` leaves them and adds moved copies of them, as bodies of their own.
    Transform { motion: Motion, copy: bool },
    /// Deletes the bodies it names.
    DeleteBodies,
    /// A Boolean between bodies. `Union` and `Intersect` take the bodies the feature names along with the `tools`.
    /// `Subtract` cuts the `tools` from the bodies the feature names, its targets. Without `keep_tools` the tools go.
    BooleanBodies { operation: BodyBoolean, tools: Vec<BodyId>, keep_tools: bool },
    /// Flat sheets filling a sketch's regions, facing along its normal, and named as this feature's end cap.
    /// With `regions` it fills those, from any sketches, each in its own sketch's plane.
    Fill { sketch: FeatureId, regions: Vec<RegionPick> },
    /// Copies of faces, as a sheet. The bodies they're on stay as they are, and a copy keeps its face's name.
    CopyFaces { faces: Vec<FaceKey> },
    /// Joins sheets along the boundaries they have in common, those it names or all of them. If that closes them, it's a solid.
    /// `tolerance` is how far apart two boundaries can be and still be one.
    Sew { tolerance: Option<Expr> },
    /// Cuts sheets, those it names or all of them, and keeps a part of each.
    Trim { tool: TrimTool, keep: TrimKeep },
    /// Walls `thickness` thick along a sketch's open curves, each running until it meets the parts it acts on, and joined to
    /// them: across from each line in the sketch's plane, or along its normal, as `direction` says, and the other way with
    /// `flip`. With `extend` (the default) each curve's ends carry straight on until they meet the parts too. Faces are
    /// named as a thin wall's are.
    Rib { sketch: FeatureId, thickness: Expr, direction: RibDirection, flip: bool, extend: bool },
    /// Cuts parts, those it names or any it reaches, keeping every piece as a part of its own. The piece in front of the
    /// plane, or inside the surface or the part it cuts with, keeps the part's name, and the others are new parts named for
    /// this feature. A plane's cut faces are named as this feature's `start`. A part it names that it doesn't cut through is
    /// refused. A tool part stays unless `keep_tool` is false.
    Split { tool: SplitTool, keep_tool: bool },
    /// A plane, not a part, worked out again at every rebuild from what it names. `flip` turns its normal round, keeping
    /// its origin and x. Sketches can sit on it, and other features can name it.
    Plane { def: PlaneDef, flip: bool },
    /// Sheet metal, a part of one thickness that can be laid flat: a plate from a sketch's one region, or walls `depth`
    /// deep along its one chain of lines, with a bend of inner radius `bend_radius` (default the thickness) at each corner.
    /// The sheet is on the region's side of the sketch, along its normal, or on the chain's left; `flip` puts it on the
    /// other side. `k_factor` (default 0.45) says where the neutral line is, as a fraction of the thickness from the
    /// inside of a bend, for laying it flat. It's a new part.
    /// The part's defaults for what later features do to it: `minimal_gap` (default a tenth of the thickness) for closed
    /// corners and straight hems, and `corner`, how flanges of one feature meet.
    SheetMetal {
        sketch: FeatureId,
        thickness: Expr,
        bend_radius: Option<Expr>,
        k_factor: Option<Expr>,
        depth: Option<Expr>,
        flip: bool,
        minimal_gap: Option<Expr>,
        corner: Corner,
        /// The one region to make a plate from, of any sketch, where `sketch` has more in it than that. Empty for all of `sketch`.
        regions: Vec<RegionPick>,
    },
    /// A bend and a wall along each edge picked, where a sheet metal wall's face meets its side. It bends toward the face
    /// the edge is on, by `degrees` (default 90), or the other way with `flip`; `length` is from the outer virtual sharp;
    /// `alignment` says where the bend goes; `bend_radius` defaults to the part's. Where two of its edges meet at a corner,
    /// `corner` (default the part's) leaves it open or closes it, leaving `gap` (default the part's minimal gap).
    Flange {
        edges: EdgeSelect,
        length: Expr,
        degrees: Option<Expr>,
        alignment: Alignment,
        bend_radius: Option<Expr>,
        flip: bool,
        corner: Option<Corner>,
        gap: Option<Expr>,
    },
    /// An edge folded back over its wall, as `kind` says. `length` is for straight and rounded hems from the outside of
    /// the fold to the end, and for a teardrop the straight part after its fold; a roll has none. A straight hem leaves
    /// `gap` (default the part's minimal gap) between the wall and what comes back over it; the others turn at
    /// `bend_radius` (default the part's), and a teardrop or a roll by `degrees` (default 225 or 270).
    Hem {
        edges: EdgeSelect,
        kind: HemKind,
        length: Option<Expr>,
        gap: Option<Expr>,
        bend_radius: Option<Expr>,
        degrees: Option<Expr>,
        alignment: Alignment,
        flip: bool,
    },
    /// The regions of a sketch on the plane of a sheet metal wall, made the sheet's thickness and joined to it.
    Tab { sketch: FeatureId },
    /// A sheet metal part bent along the one line in a sketch on the plane of one of its walls, by `degrees` (default 90)
    /// at `bend_radius` (default the part's). The part on the line's left moves, seen from along the sketch's normal, or
    /// on its right with `right`; it bends toward the side the sketch's normal points to, or the other way with `flip`.
    /// `position` says where the bend is against the line.
    Bend { sketch: FeatureId, degrees: Option<Expr>, bend_radius: Option<Expr>, position: BendPosition, flip: bool, right: bool },
    /// A part turned into sheet metal: the faces kept become walls, `thickness` behind them, or outside them with `flip`,
    /// with a bend along each of `bend_edges` between two of them and a rip along every other edge two share, where the
    /// one listed first runs over the other. A round face kept is a bend already. The rest of the part goes.
    Convert {
        faces: Vec<FaceKey>,
        bend_edges: Option<EdgeSelect>,
        thickness: Expr,
        bend_radius: Option<Expr>,
        k_factor: Option<Expr>,
        minimal_gap: Option<Expr>,
        corner: Corner,
        flip: bool,
    },
    /// Two sheet metal walls, of one part or two, joined by a bend between the edges at their ends, or flat if they're in
    /// line. Each wall is carried on or cut back to where the bend starts.
    Join { edges: EdgeSelect, bend_radius: Option<Expr> },
    /// Slits through sheet metal walls, `gap` (default the part's minimal gap) wide, along the lines of a sketch on the
    /// plane of a wall.
    Rip { sketch: FeatureId, gap: Option<Expr> },
    /// One of the sheet metal features above, with choices beyond its plain sizes: how much of an edge it takes, reliefs,
    /// how each corner is made, and a radius and a k-factor for each bend. In a file it's the plain feature with more
    /// fields. Without any, it's the plain feature.
    SheetWith { op: Box<Op>, with: SheetChoices },
    /// One of the features that take a list of faces to work on, with a query in its place, looked up at every rebuild. The
    /// list in `op` is empty. In a file it's the plain feature with `{"faces": F}` where the list goes. See
    /// `Op::asking_faces`, which makes one.
    WithFaces { op: Box<Op>, faces: Box<Ask<FaceQuery>> },
    /// A `Pattern` or `Mirror` of whole parts with every copy a part of its own, whatever it touches or overlaps. In a file
    /// it's the plain feature with `"mode": "new_body"`. The parts it adds go copy by copy: with two parts copied, the first
    /// two are the first copy of each, so more copies leave the names of those before them.
    CopiesApart { op: Box<Op> },
    /// A `ChamferTwo` where the edges of faces beside it give way, as with `Overflow::Move`: where a wall is lower than its distance,
    /// the face past it is carried on to the chamfer. In a file it's the plain feature with `"overflow": "move"`.
    TwoMoving { op: Box<Op> },
    /// Holes at points of a sketch or a plane, cut from the parts it acts on: see `HoleSpec` for what each is like, and
    /// `HoleEnd` for how deep. Each goes in against the sketch's normal, or along it with `opposite`, and starts where
    /// its axis first meets the parts, or at the sketch's plane with `from_sketch`. Its faces are named for its hole:
    /// `f9:bore.3`, `f9:cbore.3`, `f9:cbore_floor.3`, `f9:csink.3`, `f9:tip.3` and `f9:floor.3`. The outcome's
    /// `holes` say what each is, with its thread.
    Hole { at: HoleAt, spec: HoleSpec, end: HoleEnd, from_sketch: bool, opposite: bool, numbers: HoleNumbers },
    /// A spur or helical gear, or a ring gear with its teeth inside: see `GearSpec`. Its faces are `start`, on its plane, `end`,
    /// `tip`, all its teeth's tips together, `bore` or a ring's `rim`, and by tooth `left.3`, `right.3` and `root.3`. The outcome's `gears`
    /// say what each is.
    Gear { spec: Box<GearSpec>, mode: Mode },
}

/// A thin feature's wall: `thickness` thick, along each outline of the regions it takes and each open curve of its
/// sketch, on the `side` it says. Extrudes, revolves, sweeps and lofts take one, and it's measured in the sketch's plane,
/// which for all but a loft is square to the wall.
#[derive(Clone, Debug, PartialEq)]
pub struct Thin {
    pub thickness: Expr,
    pub side: ThinSide,
}

/// Which side of a curve a wall goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThinSide {
    /// Into the region an outline goes round, or to the left of an open curve as it's drawn.
    Inside,
    /// The other way.
    Outside,
    /// Half each way.
    Both,
}

impl Thin {
    /// How far the wall goes to the left of a curve, and to its right.
    fn sides(&self, env: &Env) -> Result<(f64, f64)> {
        let t = num(&self.thickness, env)?;
        if !(t >= MIN_FEATURE && t <= MAX_COORD) {
            return Err(Error::InvalidInput(format!("a thin wall's thickness has to be at least {MIN_FEATURE}, and {t} isn't")));
        }
        Ok(match self.side {
            ThinSide::Inside => (t, 0.0),
            ThinSide::Outside => (0.0, t),
            ThinSide::Both => (t / 2.0, t / 2.0),
        })
    }
}

/// A line to revolve around.
#[derive(Clone, Debug, PartialEq)]
pub enum RevolveAxis {
    /// A line in the sketch's plane, as numbers in its coordinates.
    InSketch { point: Point2, direction: Point2 },
    /// A line named as other features name one: a line of a sketch, a straight edge or an axis. It has to lie in the
    /// sketch's plane, and the revolve follows it.
    Line(LineRef),
}

impl RevolveAxis {
    /// A line in the sketch's plane, as numbers in its coordinates.
    pub fn in_sketch(point: Point2, direction: Point2) -> RevolveAxis {
        RevolveAxis::InSketch { point, direction }
    }
}

/// How a `Transform` moves things.
#[derive(Clone, Debug, PartialEq)]
pub enum ExtrudeEnd {
    /// At its length.
    Blind,
    /// As far as the parts it acts on go.
    ThroughAll,
    /// At the next surface in the way: what it would run into, or for a cut, the far side of the material.
    UpToNext,
    /// The same, among all the parts there are, whichever it acts on. Not for a cut.
    UpToNextOfAll,
    /// At a face's surface, extended as far as it needs to be.
    UpToFace(FaceKey),
    /// At the first surface of this part in the way.
    UpToPart(BodyId),
    /// At a plane through a vertex, square to the direction.
    UpToVertex(VertexRef),
    /// At a plane: Top, Front, Right, a plane feature, or one given as numbers.
    UpToPlane(PlaneRef),
}

impl ExtrudeEnd {
    /// The features it names.
    fn references(&self, out: &mut Vec<FeatureId>) {
        match self {
            ExtrudeEnd::UpToFace(key) => key.references(out),
            ExtrudeEnd::UpToPart(part) => out.push(part.feature),
            ExtrudeEnd::UpToVertex(VertexRef::Faces { faces, .. }) => {
                for key in faces {
                    key.references(out);
                }
            }
            _ => {}
        }
    }

    fn exprs<'a>(&'a self, out: &mut Vec<&'a Expr>) {
        if let ExtrudeEnd::UpToVertex(VertexRef::Point(p)) | ExtrudeEnd::UpToVertex(VertexRef::Faces { near: Some(p), .. }) = self {
            out.extend(p.iter());
        }
    }
}

/// A vertex, as the end of an extrude.
#[derive(Clone, Debug, PartialEq)]
pub enum VertexRef {
    /// The vertex these faces share, so that it follows them. `near` says which, if they share several.
    Faces { faces: Vec<FaceKey>, near: Option<Point3> },
    /// A place.
    Point(Point3),
}

/// A region of a constrained sketch, by its id from `sketch_arrangement`, or by a point in it, which is looked up in the solved
/// sketch at each build.
#[derive(Clone, PartialEq)]
pub struct RegionPick {
    pub sketch: FeatureId,
    pub region: RegionBy,
    /// Whether it's a region of the sketch's curves and the edges of the face the sketch is on together, by its id from
    /// `sketch_arrangement` with `imprint`, and as which features leave that face.
    pub imprint: Imprint,
    /// Other constrained sketches in the same plane whose curves cut the regions too, in any order. They can come after the
    /// sketch in the history, and have to come before the feature that picks.
    pub with: Vec<FeatureId>,
}

/// Without other sketches it shows as it did before there could be any, since what's built goes by this text.
impl std::fmt::Debug for RegionPick {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut out = f.debug_struct("RegionPick");
        out.field("sketch", &self.sketch).field("region", &self.region).field("imprint", &self.imprint);
        if !self.with.is_empty() {
            out.field("with", &others::sorted(&self.with));
        }
        out.finish()
    }
}

/// How a loft goes besides through its sections in order. The default is a plain loft, written as one always was.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LoftShape {
    /// A point it starts at, before its first section, as a cone's tip is: a corner, a sketch's point or a place.
    pub from: Option<PointRef>,
    /// A point it ends at, after its last section.
    pub to: Option<PointRef>,
    /// On from the last section back round to the first, as a ring, with no caps.
    pub closed: bool,
    /// Sketches whose open curves its sides follow, each chain of curves one guide. Each has to run through every
    /// section's outline, and to the point if it has one.
    pub guides: Vec<FeatureId>,
    /// How it leaves its first section, or point.
    pub start: LoftEndSpec,
    /// How it comes into its last.
    pub end: LoftEndSpec,
}

/// How a loft leaves or comes into an end.
#[derive(Clone, Debug, Default, PartialEq)]
pub enum LoftEndSpec {
    /// However the sections take it.
    #[default]
    Free,
    /// Square to the end section's plane, pulling as hard as the number: 1 is as fast as going straight from end to end.
    Normal(Expr),
    /// Rounded over an end point, as a dome is, pulling as hard as the number.
    Round(Expr),
}

/// One section of a loft: a sketch, which has to hold one outline, or one region of a constrained sketch, so that a sketch
/// with several outlines can feed it. Or a flat face of a part, with its holes, and then there's no sketch.
///
/// `start` is a point on its outline that goes with the other sections' starts: an edge of the loft runs from each to the
/// next. A section without one takes the corner, or on a smooth outline the place, that turns least from its neighbours'. With
/// none at all, the loft matches its sections by itself.
#[derive(Clone, PartialEq)]
pub struct LoftSection {
    pub sketch: Option<FeatureId>,
    pub face: Option<FaceKey>,
    pub region: Option<RegionBy>,
    /// Whether that region is one of the sketch's curves and its face's edges together: see `RegionPick`.
    pub imprint: Imprint,
    /// Other sketches whose curves cut that region too: see `RegionPick`.
    pub with: Vec<FeatureId>,
    pub start: Option<PointRef>,
}

/// As for `RegionPick`.
impl std::fmt::Debug for LoftSection {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut out = f.debug_struct("LoftSection");
        if let Some(face) = &self.face {
            return out.field("face", face).field("start", &self.start).finish();
        }
        out.field("sketch", &self.sketch.unwrap_or(FeatureId(0))).field("region", &self.region).field("imprint", &self.imprint);
        if !self.with.is_empty() {
            out.field("with", &others::sorted(&self.with));
        }
        out.field("start", &self.start).finish()
    }
}

impl LoftSection {
    /// The section, starting at a point on its outline.
    pub fn starting_at(self, start: PointRef) -> LoftSection {
        LoftSection { start: Some(start), ..self }
    }

    /// The region it picks, if it picks one.
    fn pick(&self) -> Option<RegionPick> {
        self.region.zip(self.sketch).map(|(region, sketch)| RegionPick { sketch, region, imprint: self.imprint, with: self.with.clone() })
    }

    /// The whole sketch it goes through, if it picks no region of it.
    fn whole_sketch(&self) -> Option<FeatureId> {
        self.sketch.filter(|_| self.region.is_none())
    }

    /// What a refusal calls it.
    fn text(&self) -> String {
        match (&self.sketch, &self.face) {
            (Some(id), _) => format!("f{}", id.0),
            (None, Some(face)) => face.text(),
            (None, None) => "nothing".into(),
        }
    }
}

/// A flat face of a part as a section.
impl From<FaceKey> for LoftSection {
    fn from(face: FaceKey) -> LoftSection {
        LoftSection { sketch: None, face: Some(face), region: None, imprint: Imprint::No, with: Vec::new(), start: None }
    }
}

impl From<FeatureId> for LoftSection {
    fn from(sketch: FeatureId) -> LoftSection {
        LoftSection { sketch: Some(sketch), face: None, region: None, imprint: Imprint::No, with: Vec::new(), start: None }
    }
}

impl From<RegionPick> for LoftSection {
    fn from(pick: RegionPick) -> LoftSection {
        LoftSection { sketch: Some(pick.sketch), face: None, region: Some(pick.region), imprint: pick.imprint, with: pick.with, start: None }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Motion {
    Translate { by: Point3 },
    /// Turns about a line, right-handed about its direction.
    Rotate { axis: LineRef, degrees: Expr },
    /// Carries one placement onto another, as Onshape's transform by mate connectors does.
    Frames { from: Placement, to: Placement },
    /// Scales by `factor`, the same in every direction, about a point: 25.4 brings a part drawn in inches to millimetres.
    Scale { point: PointRef, factor: Expr },
    /// Stretches by `factor` along a line's direction only, about the plane through it square to it: what's on that plane
    /// stays, and the rest goes `factor` times as far from it. Three of them stretch x, y and z each its own way.
    Stretch { axis: LineRef, factor: Expr },
}

/// A Boolean between bodies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyBoolean {
    Union,
    Subtract,
    Intersect,
}

/// One step along a sweep's path. See `coreshape::PathStep`.
#[derive(Clone, Debug, PartialEq)]
pub enum SweepStep {
    Line { length: Expr },
    /// Bends through `degrees` around a center `radius` away from the path, in the direction
    /// `toward_degrees` counter-clockwise from the sketch's x axis.
    Arc { radius: Expr, degrees: Expr, toward_degrees: Expr },
}

/// What a sweep goes along.
#[derive(Clone, Debug, PartialEq)]
pub enum SweepPath {
    /// Steps from the sketch plane, heading along its normal, each carrying on from where the last ended.
    Steps(Vec<SweepStep>),
    /// The curves of a sketch, end to end: its open curves, or else the outline of its one region.
    Sketch(FeatureId),
    /// These curves of a constrained sketch, by their entities' ids, end to end, in any order. Each is taken whole, and can be
    /// construction geometry.
    Curves { sketch: FeatureId, curves: Vec<EntityId> },
    /// Edges of a part, end to end.
    Edges(EdgeSelect),
    /// One of those, with the profile turning along it other than by staying square to it.
    Turning(Box<SweepTurning>),
}

/// Where a pattern's copies go. `count` includes the original.
#[derive(Clone, Debug, PartialEq)]
pub enum PatternPath {
    /// Along a line's direction. Only its direction counts.
    Linear { direction: LineRef, count: Expr, spacing: Expr },
    /// Around a line. Copies are evenly spaced over `degrees`, right-handed about its direction. A full turn has no copy
    /// at the end, as that would be the original; anything less goes from the original to the end of the angle.
    Circular { axis: LineRef, count: Expr, degrees: Expr },
}

impl Op {
    pub fn sketch(plane: Placement, regions: Vec<Region>) -> Op {
        Op::Sketch { plane, regions }
    }

    pub fn extrude(sketch: FeatureId, start: impl Into<Expr>, length: impl Into<Expr>, mode: Mode) -> Op {
        Op::Extrude { sketch: Some(sketch), start: start.into(), length: length.into(), mode, regions: Vec::new(), faces: Vec::new(), end: ExtrudeEnd::Blind, opposite: false, thin: None }
    }

    /// Extrudes flat faces of parts, each along its own outward normal.
    pub fn extrude_faces(faces: Vec<FaceKey>, length: impl Into<Expr>, mode: Mode) -> Op {
        Op::Extrude { sketch: None, start: Expr::number(0.0), length: length.into(), mode, regions: Vec::new(), faces, end: ExtrudeEnd::Blind, opposite: false, thin: None }
    }

    pub fn revolve(sketch: FeatureId, degrees: impl Into<Expr>, mode: Mode) -> Op {
        Op::Revolve { sketch, degrees: degrees.into(), mode, axis: None, regions: Vec::new(), thin: None }
    }

    pub fn solid(primitive: Primitive, at: Placement, mode: Mode) -> Op {
        Op::Solid { primitive, at, mode }
    }

    /// A fillet that follows tangent neighbours, the default.
    pub fn fillet(edges: EdgeSelect, radius: impl Into<Expr>) -> Op {
        Op::Fillet { edges, radius: radius.into(), propagate: true }
    }

    /// A chamfer that follows tangent neighbours, the default.
    pub fn chamfer(edges: EdgeSelect, distance: impl Into<Expr>) -> Op {
        Op::Chamfer { edges, distance: distance.into(), propagate: true }
    }

    /// The feature itself, without the choices a sheet metal one may have beside it, or the query in place of its faces.
    pub fn plain(&self) -> &Op {
        match self {
            Op::SheetWith { op, .. } | Op::WithFaces { op, .. } | Op::CopiesApart { op } | Op::TwoMoving { op } => op.plain(),
            other => other,
        }
    }

    /// A sheet metal feature's choices beyond its plain sizes, or none.
    pub fn choices(&self) -> &SheetChoices {
        match self {
            Op::SheetWith { with, .. } => with,
            _ => &sheet_choices::NO_CHOICES,
        }
    }

    pub fn kind(&self) -> &'static str {
        match self.plain() {
            Op::SheetWith { .. } | Op::WithFaces { .. } | Op::CopiesApart { .. } | Op::TwoMoving { .. } => unreachable!("its plain feature"),
            Op::Sketch { .. } => "sketch",
            Op::ConstrainedSketch { .. } => "constrained_sketch",
            Op::Extrude { .. } => "extrude",
            Op::Revolve { .. } => "revolve",
            Op::Solid { .. } => "solid",
            Op::ImportStep { .. } => "import_step",
            Op::ImportStepParts { .. } => "import_step_parts",
            Op::Fill { .. } => "fill",
            Op::CopyFaces { .. } => "copy_faces",
            Op::Sew { .. } => "sew",
            Op::Trim { .. } => "trim",
            Op::Split { .. } => "split",
            Op::Rib { .. } => "rib",
            Op::Fillet { .. } | Op::FilletWidth { .. } | Op::FilletOverflow { .. } | Op::FilletPart { .. } | Op::FilletShaped { .. } | Op::FilletCurved { .. } => "fillet",
            Op::FilletRadii { .. } => "fillet_radii",
            Op::FullRound { .. } => "full_round",
            Op::Chamfer { .. } | Op::ChamferOverflow { .. } | Op::ChamferTwo { .. } => "chamfer",
            Op::Sweep { .. } => "sweep",
            Op::Helix { .. } => "helix",
            Op::DeleteFace { .. } | Op::RemoveFaces { .. } => "delete_face",
            Op::ExtendSheet { .. } => "extend",
            Op::MutualTrim { .. } => "mutual_trim",
            Op::Thicken { .. } => "thicken",
            Op::Loft { .. } => "loft",
            Op::Pattern { .. } => "pattern",
            Op::Mirror { .. } => "mirror",
            Op::Transform { .. } => "transform",
            Op::DeleteBodies => "delete_bodies",
            Op::BooleanBodies { .. } => "boolean",
            Op::Offset { .. } => "offset",
            Op::Shell { .. } => "shell",
            Op::Draft { .. } => "draft",
            Op::Plane { .. } => "plane",
            Op::SheetMetal { .. } => "sheet_metal",
            Op::Flange { .. } => "flange",
            Op::Hem { .. } => "hem",
            Op::Tab { .. } => "tab",
            Op::Bend { .. } => "bend",
            Op::Convert { .. } => "convert",
            Op::Join { .. } => "join",
            Op::Rip { .. } => "rip",
            Op::Hole { .. } => "hole",
            Op::Gear { .. } => "gear",
        }
    }

    /// Whether this makes profiles for later features, leaving the body alone.
    fn is_sketch(&self) -> bool {
        matches!(self, Op::Sketch { .. } | Op::ConstrainedSketch { .. })
    }

    /// Whether this makes something to build on, a sketch or a plane, and acts on no body.
    fn is_reference(&self) -> bool {
        self.is_sketch() || matches!(self, Op::Plane { .. })
    }

    /// What this places things by: placements that follow a face or a plane, and the planes, points and lines it names.
    fn geo(&self) -> Vec<Geo<'_>> {
        let following = |p: &Placement| p.on_face.is_some() || p.on_plane.is_some();
        match self.plain() {
            Op::Sketch { plane, .. } | Op::ConstrainedSketch { plane, .. } | Op::Solid { at: plane, .. } if following(plane) => vec![Geo::Place(plane)],
            Op::Transform { motion: Motion::Frames { from, to }, .. } => [from, to].into_iter().filter(|p| following(p)).map(Geo::Place).collect(),
            Op::Plane { def, flip } => vec![Geo::Def(def, *flip)],
            Op::Gear { spec, .. } => vec![Geo::Plane(&spec.plane)],
            Op::Mirror { plane, .. }
            | Op::Draft { neutral: plane, .. }
            | Op::Trim { tool: TrimTool::Plane(plane), .. }
            | Op::ExtendSheet { end: SheetEnd::UpToPlane(plane), .. }
            | Op::Split { tool: SplitTool::Plane(plane), .. }
            | Op::Extrude { end: ExtrudeEnd::UpToPlane(plane), .. } => vec![Geo::Plane(plane)],
            Op::Hole { at, end, .. } => {
                let mut out = Vec::new();
                if let HoleAt::Plane { plane, points } = at {
                    out.push(Geo::Plane(plane));
                    out.extend(points.iter().filter_map(|p| if let HolePlace::Middle(line) = p { Some(Geo::Line(line)) } else { None }));
                }
                if let HoleEnd::UpTo(ExtrudeEnd::UpToPlane(plane)) = end {
                    out.push(Geo::Plane(plane));
                }
                out
            }
            Op::Pattern { along: PatternPath::Linear { direction: line, .. } | PatternPath::Circular { axis: line, .. }, .. } => vec![Geo::Line(line)],
            Op::Helix { axis: line, .. } | Op::Transform { motion: Motion::Rotate { axis: line, .. }, .. } | Op::Revolve { axis: Some(RevolveAxis::Line(line)), .. } => vec![Geo::Line(line)],
            Op::Transform { motion: Motion::Scale { point, .. }, .. } => vec![Geo::Point(point)],
            Op::Loft { sections, shape, .. } => shape.from.iter().chain(shape.to.iter()).chain(sections.iter().filter_map(|s| s.start.as_ref())).map(Geo::Point).collect(),
            Op::Transform { motion: Motion::Stretch { axis: line, .. }, .. } => vec![Geo::Line(line)],
            _ => Vec::new(),
        }
    }

    /// How this combines with a body, for the features that make a solid.
    pub fn mode(&self) -> Option<Mode> {
        if matches!(self, Op::CopiesApart { .. }) {
            return Some(Mode::NewBody);
        }
        match self.plain() {
            Op::Extrude { mode, .. }
            | Op::Revolve { mode, .. }
            | Op::Solid { mode, .. }
            | Op::ImportStep { mode, .. }
            | Op::Loft { mode, .. }
            | Op::Sweep { mode, .. }
            | Op::Helix { mode, .. }
            | Op::Gear { mode, .. }
            | Op::Thicken { mode, .. } => Some(*mode),
            Op::Rib { .. } => Some(Mode::Add),
            Op::ImportStepParts { .. } => Some(Mode::NewBody),
            Op::Fill { .. } => Some(Mode::Surface),
            Op::SheetMetal { .. } => Some(Mode::NewBody),
            _ => None,
        }
    }

    /// Whether a feature with no list of bodies acts on sheets as well as solids. The rest only ever reach solids unless told.
    fn takes_sheets(&self) -> bool {
        matches!(self.plain(), Op::Transform { .. } | Op::Thicken { .. } | Op::CopyFaces { .. } | Op::Sew { .. } | Op::Trim { .. } | Op::Split { .. } | Op::ExtendSheet { .. } | Op::MutualTrim { .. })
            || self.picks_faces_or_edges()
    }

    /// Whether this works on the faces or edges it picks, which are on sheets as well as solids. If any of them are on a solid,
    /// those on sheets are left out unless the feature names the sheet.
    fn picks_faces_or_edges(&self) -> bool {
        matches!(self.plain(), Op::DeleteFace { .. } | Op::RemoveFaces { .. } | Op::Fillet { .. } | Op::FilletWidth { .. } | Op::FilletOverflow { .. } | Op::FilletPart { .. } | Op::FilletShaped { .. } | Op::FilletCurved { .. } | Op::FilletRadii { .. } | Op::FullRound { .. } | Op::Chamfer { .. } | Op::ChamferOverflow { .. } | Op::ChamferTwo { .. } | Op::Draft { .. })
    }

    /// Whether this uses a sketch's open curves: to make a surface from, or as a sweep's path.
    fn uses_open_curves_of(&self, id: FeatureId) -> bool {
        self.surface_from() == Some(id)
            || matches!(self.plain(), Op::Extrude { sketch: Some(sketch), regions, thin: Some(_), .. } | Op::Revolve { sketch, regions, thin: Some(_), .. } if *sketch == id && regions.is_empty())
            || matches!(self, Op::Sweep { sketch, regions, thin: Some(_), .. } if *sketch == id && regions.is_empty())
            || matches!(self, Op::Loft { sections, thin: Some(_), .. } if sections.iter().any(|s| s.whole_sketch() == Some(id)))
            || matches!(self, Op::Loft { sections, mode: Mode::Surface, .. } if sections.iter().any(|s| s.whole_sketch() == Some(id)))
            || matches!(self, Op::Loft { shape, .. } if shape.guides.contains(&id))
            || matches!(self, Op::Sweep { path, .. } if path.uses_open_curves_of(id))
            || matches!(self.plain(), Op::SheetMetal { sketch, regions, .. } if *sketch == id && regions.is_empty())
            || matches!(self.plain(), Op::Bend { sketch, .. } | Op::Rip { sketch, .. } | Op::Rib { sketch, .. } if *sketch == id)
    }

    /// The sketch this makes a surface from, whose open curves it can use.
    fn surface_from(&self) -> Option<FeatureId> {
        match self.plain() {
            Op::Extrude { sketch: Some(sketch), mode: Mode::Surface, .. } | Op::Revolve { sketch, mode: Mode::Surface, .. } => Some(*sketch),
            _ => None,
        }
    }

    fn label(&self) -> &'static str {
        match self.plain() {
            Op::SheetWith { .. } | Op::WithFaces { .. } | Op::CopiesApart { .. } | Op::TwoMoving { .. } => unreachable!("its plain feature"),
            Op::Sketch { .. } | Op::ConstrainedSketch { .. } => "Sketch",
            Op::Extrude { .. } => "Extrude",
            Op::Revolve { .. } => "Revolve",
            Op::Solid { .. } => "Solid",
            Op::ImportStep { .. } => "Imported STEP",
            Op::ImportStepParts { .. } => "Imported STEP parts",
            Op::Fill { .. } => "Fill",
            Op::CopyFaces { .. } => "Copied faces",
            Op::Sew { .. } => "Sew",
            Op::Trim { .. } => "Trim",
            Op::Split { .. } => "Split",
            Op::Rib { .. } => "Rib",
            Op::Fillet { .. } | Op::FilletWidth { .. } | Op::FilletOverflow { .. } | Op::FilletPart { .. } | Op::FilletShaped { .. } | Op::FilletCurved { .. } | Op::FilletRadii { .. } => "Fillet",
            Op::FullRound { .. } => "Full round",
            Op::Chamfer { .. } | Op::ChamferOverflow { .. } | Op::ChamferTwo { .. } => "Chamfer",
            Op::Sweep { .. } => "Sweep",
            Op::Helix { .. } => "Helix",
            Op::DeleteFace { .. } | Op::RemoveFaces { .. } => "Delete face",
            Op::ExtendSheet { .. } => "Extend",
            Op::MutualTrim { .. } => "Mutual trim",
            Op::Thicken { .. } => "Thicken",
            Op::Loft { .. } => "Loft",
            Op::Pattern { .. } => "Pattern",
            Op::Mirror { .. } => "Mirror",
            Op::Transform { .. } => "Transform",
            Op::DeleteBodies => "Delete bodies",
            Op::BooleanBodies { .. } => "Boolean",
            Op::Offset { .. } => "Offset",
            Op::Shell { .. } => "Shell",
            Op::Draft { .. } => "Draft",
            Op::Plane { .. } => "Plane",
            Op::SheetMetal { .. } => "Sheet metal",
            Op::Flange { .. } => "Flange",
            Op::Hem { .. } => "Hem",
            Op::Tab { .. } => "Tab",
            Op::Bend { .. } => "Bend",
            Op::Convert { .. } => "Convert to sheet metal",
            Op::Join { .. } => "Join",
            Op::Rip { .. } => "Rip",
            Op::Hole { .. } => "Hole",
            Op::Gear { .. } => "Gear",
        }
    }

    /// Features this one needs to come after.
    pub fn references(&self) -> Vec<FeatureId> {
        let mut out = Vec::new();
        self.choices().references(&mut out);
        if let Some(ask) = self.asked_faces() {
            ask.query.references(&mut out);
        }
        out.extend(self.sketches_beside());
        match self.plain() {
            Op::Extrude { sketch, regions, faces, end, .. } => {
                out.extend(*sketch);
                out.extend(regions.iter().map(|r| r.sketch));
                for key in faces {
                    key.references(&mut out);
                }
                end.references(&mut out);
            }
            Op::Revolve { sketch, regions, .. } | Op::Helix { sketch, regions, .. } | Op::Fill { sketch, regions } | Op::SheetMetal { sketch, regions, .. } => {
                out.push(*sketch);
                out.extend(regions.iter().map(|r| r.sketch));
            }
            Op::Sweep { sketch, path, regions, .. } => {
                out.push(*sketch);
                out.extend(regions.iter().map(|r| r.sketch));
                path.references(&mut out);
            }
            Op::Tab { sketch } | Op::Bend { sketch, .. } | Op::Rip { sketch, .. } | Op::Rib { sketch, .. } => out.push(*sketch),
            Op::Loft { sections, shape, .. } => {
                out.extend(sections.iter().filter_map(|s| s.sketch));
                sections.iter().filter_map(|s| s.face.as_ref()).for_each(|f| f.references(&mut out));
                out.extend(shape.guides.iter().copied());
            }
            Op::Hole { at, end, .. } => {
                match at {
                    HoleAt::Sketch { sketch, .. } => out.push(*sketch),
                    HoleAt::Cylinder { face, .. } => face.references(&mut out),
                    HoleAt::Plane { .. } => {}
                }
                if let HoleEnd::UpTo(end) = end {
                    end.references(&mut out);
                }
            }
            Op::BooleanBodies { tools, .. } => out.extend(tools.iter().map(|b| b.feature)),
            Op::Trim { tool: TrimTool::Body(body) | TrimTool::ExtendedBody(body), .. } | Op::MutualTrim { tool: body, .. } => out.push(body.feature),
            Op::ExtendSheet { edges, end } => {
                edges.references(&mut out);
                match end {
                    SheetEnd::UpToFace(key) => key.references(&mut out),
                    SheetEnd::UpToPart(part) => out.push(part.feature),
                    SheetEnd::Distance(_) | SheetEnd::UpToPlane(_) => {}
                }
            }
            Op::Trim { tool: TrimTool::Sketch(sketch), .. } => out.push(*sketch),
            Op::Split { tool: SplitTool::Body(body), .. } => out.push(body.feature),
            Op::Split { tool: SplitTool::Face(key), .. } => key.references(&mut out),
            Op::FullRound { side1, middle, side2 } => side1.iter().chain(middle).chain(side2).for_each(|key| key.references(&mut out)),
            Op::DeleteFace { faces } | Op::RemoveFaces { faces } | Op::Thicken { faces, .. } | Op::CopyFaces { faces } => {
                for key in faces {
                    key.references(&mut out);
                }
            }
            Op::Fillet { edges, .. } | Op::FilletWidth { edges, .. } | Op::FilletOverflow { edges, .. } | Op::FilletPart { edges, .. } | Op::Chamfer { edges, .. } | Op::ChamferOverflow { edges, .. } | Op::Flange { edges, .. } | Op::Hem { edges, .. } | Op::Join { edges, .. } => edges.references(&mut out),
            Op::ChamferTwo { edges, flipped, .. } | Op::FilletShaped { edges, flipped, .. } | Op::FilletCurved { edges, flipped, .. } => {
                edges.references(&mut out);
                flipped.iter().for_each(|f| f.references(&mut out));
            }
            Op::Convert { faces, bend_edges, .. } => {
                for key in faces {
                    key.references(&mut out);
                }
                if let Some(edges) = bend_edges {
                    edges.references(&mut out);
                }
            }
            Op::FilletRadii { sets } => {
                for set in sets {
                    set.edges.references(&mut out);
                }
            }
            Op::Pattern { of, .. } | Op::Mirror { of, .. } => out.extend_from_slice(of),
            Op::Shell { open: faces, .. } | Op::Draft { faces, .. } => out.extend(faces.iter().map(|f| f.feature)),
            // What its projected entities come from.
            Op::ConstrainedSketch { sketch, .. } => {
                for e in sketch.projected() {
                    if let Some(Ok(from)) = e.projection.as_ref().map(|p| read_projection(&p.from)) {
                        from.references(&mut out);
                    }
                }
            }
            _ => {}
        }
        for g in self.geo() {
            g.references(&mut out);
        }
        out.sort();
        out.dedup();
        out
    }

    fn exprs(&self) -> Vec<&Expr> {
        let mut out: Vec<&Expr> = Vec::new();
        fn place<'a>(p: &'a Placement, out: &mut Vec<&'a Expr>) {
            out.extend(p.origin.iter());
            out.extend(p.z.iter());
            out.extend(p.x.iter());
        }
        fn shape<'a>(s: &'a Shape, out: &mut Vec<&'a Expr>) {
            match s {
                Shape::Rect { x, y, w, h } => out.extend([x, y, w, h]),
                Shape::RoundedRect { cx, cy, w, h, r } => out.extend([cx, cy, w, h, r]),
                Shape::Circle { cx, cy, r } => out.extend([cx, cy, r]),
                Shape::Polygon { points } => out.extend(points.iter().flatten()),
                Shape::Path { start, moves } | Shape::OpenPath { start, moves } => {
                    out.extend(start.iter());
                    for m in moves {
                        match m {
                            Move::Line { to } => out.extend(to.iter()),
                            Move::Arc { to, center, .. } => {
                                out.extend(to.iter());
                                out.extend(center.iter());
                            }
                            Move::Spline { through } => out.extend(through.iter().flatten()),
                        }
                    }
                }
                Shape::Ellipse { cx, cy, rx, ry, degrees } => out.extend([cx, cy, rx, ry, degrees]),
            }
        }
        match self {
            Op::ImportStep { .. } | Op::ImportStepParts { .. } | Op::Fill { .. } | Op::CopyFaces { .. } | Op::Tab { .. } => {}
            Op::Sew { tolerance } => out.extend(tolerance.iter()),
            Op::Trim { .. } | Op::Split { .. } | Op::MutualTrim { .. } => {}
            Op::ExtendSheet { edges, end } => {
                edges.collect_exprs(&mut out);
                if let SheetEnd::Distance(d) = end {
                    out.push(d);
                }
            }
            Op::Rib { thickness, .. } => out.push(thickness),
            Op::Gear { spec, .. } => spec.exprs(&mut out),
            Op::Hole { at, spec, end, .. } => {
                match at {
                    HoleAt::Plane { points, .. } => out.extend(points.iter().flat_map(HolePlace::exprs)),
                    HoleAt::Cylinder { points, .. } => out.extend(points.iter().flatten()),
                    HoleAt::Sketch { .. } => {}
                }
                spec.exprs(&mut out);
                if let HoleEnd::Blind(depth) = end {
                    out.push(depth);
                }
                if let HoleEnd::UpTo(end) = end {
                    end.exprs(&mut out);
                }
            }
            Op::Sketch { plane, regions } => {
                place(plane, &mut out);
                for r in regions {
                    shape(&r.outer, &mut out);
                    for h in &r.holes {
                        shape(h, &mut out);
                    }
                    match &r.repeat {
                        Some(Repeat::Circular { count, radius, start_degrees }) => out.extend([count, radius, start_degrees]),
                        Some(Repeat::Grid { nx, ny, dx, dy }) => out.extend([nx, ny, dx, dy]),
                        None => {}
                    }
                }
            }
            Op::ConstrainedSketch { plane, sketch } => {
                place(plane, &mut out);
                out.extend(sketch.constraints.iter().filter_map(|c| c.rule.value()));
            }
            Op::Extrude { start, length, end, thin, .. } => {
                out.extend([start, length]);
                out.extend(thin.iter().map(|t| &t.thickness));
                end.exprs(&mut out);
            }
            Op::Revolve { degrees, axis, thin, .. } => {
                out.push(degrees);
                out.extend(thin.iter().map(|t| &t.thickness));
                if let Some(RevolveAxis::InSketch { point, direction }) = axis {
                    out.extend(point.iter());
                    out.extend(direction.iter());
                }
            }
            Op::Transform { motion, .. } => match motion {
                Motion::Translate { by } => out.extend(by.iter()),
                Motion::Rotate { degrees, .. } => out.push(degrees),
                Motion::Scale { factor, .. } | Motion::Stretch { factor, .. } => out.push(factor),
                Motion::Frames { from, to } => {
                    place(from, &mut out);
                    place(to, &mut out);
                }
            },
            Op::DeleteBodies | Op::BooleanBodies { .. } => {}
            Op::Solid { primitive, at, .. } => {
                place(at, &mut out);
                match primitive {
                    Primitive::Box { dx, dy, dz } => out.extend([dx, dy, dz]),
                    Primitive::Cylinder { radius, height } => out.extend([radius, height]),
                    Primitive::Cone { r0, r1, height } => out.extend([r0, r1, height]),
                    Primitive::Sphere { radius } => out.push(radius),
                    Primitive::Torus { major, minor } => out.extend([major, minor]),
                }
            }
            Op::Loft { thin, shape, .. } => {
                out.extend(thin.iter().map(|t| &t.thickness));
                for end in [&shape.start, &shape.end] {
                    if let LoftEndSpec::Normal(m) | LoftEndSpec::Round(m) = end {
                        out.push(m);
                    }
                }
            }
            Op::DeleteFace { .. } | Op::RemoveFaces { .. } | Op::FullRound { .. } => {}
            Op::Helix { pitch, turns, .. } => out.extend([pitch, turns]),
            Op::Thicken { thickness, .. } => out.push(thickness),
            Op::Sweep { path, thin, .. } => {
                out.extend(thin.iter().map(|t| &t.thickness));
                path.collect_exprs(&mut out);
            }
            Op::Pattern { along, .. } => match along {
                PatternPath::Linear { count, spacing, .. } => out.extend([count, spacing]),
                PatternPath::Circular { count, degrees, .. } => out.extend([count, degrees]),
            },
            Op::Mirror { .. } => {}
            Op::Offset { distance } => out.push(distance),
            Op::Shell { thickness, .. } => out.push(thickness),
            Op::Draft { degrees, .. } => out.push(degrees),
            Op::Fillet { edges, radius, .. } => {
                edges.collect_exprs(&mut out);
                out.push(radius);
            }
            Op::SheetMetal { thickness, bend_radius, k_factor, depth, minimal_gap, .. } => {
                out.push(thickness);
                out.extend(bend_radius.iter().chain(k_factor).chain(depth).chain(minimal_gap));
            }
            Op::Flange { edges, length, degrees, bend_radius, gap, .. } => {
                edges.collect_exprs(&mut out);
                out.push(length);
                out.extend(degrees.iter().chain(bend_radius).chain(gap));
            }
            Op::Hem { edges, length, gap, bend_radius, degrees, .. } => {
                edges.collect_exprs(&mut out);
                out.extend(length.iter().chain(gap).chain(bend_radius).chain(degrees));
            }
            Op::Bend { degrees, bend_radius, .. } => out.extend(degrees.iter().chain(bend_radius)),
            Op::Convert { bend_edges, thickness, bend_radius, k_factor, minimal_gap, .. } => {
                if let Some(edges) = bend_edges {
                    edges.collect_exprs(&mut out);
                }
                out.push(thickness);
                out.extend(bend_radius.iter().chain(k_factor).chain(minimal_gap));
            }
            Op::Join { edges, bend_radius } => {
                edges.collect_exprs(&mut out);
                out.extend(bend_radius);
            }
            Op::Rip { gap, .. } => out.extend(gap),
            Op::SheetWith { op, with } => {
                out.extend(op.exprs());
                with.exprs(&mut out);
                return out;
            }
            Op::CopiesApart { op } | Op::TwoMoving { op } => return op.exprs(),
            Op::WithFaces { op, faces } => {
                out.extend(op.exprs());
                faces.query.collect_exprs(&mut out);
                return out;
            }
            Op::FilletRadii { sets } => {
                for set in sets {
                    set.edges.collect_exprs(&mut out);
                    match &set.radius {
                        RadiusLaw::Constant(r) => out.push(r),
                        RadiusLaw::Along { stations, start } => {
                            for (at, r) in stations {
                                out.push(at);
                                out.push(r);
                            }
                            if let Some(p) = start {
                                out.extend(p.iter());
                            }
                        }
                    }
                }
            }
            Op::FilletPart { edges, radius, from, to, start } => {
                edges.collect_exprs(&mut out);
                out.extend([radius, from.expr(), to.expr()]);
                start.iter().for_each(|p| out.extend(p.iter()));
            }
            Op::FilletOverflow { edges, radius, .. } => {
                edges.collect_exprs(&mut out);
                out.push(radius);
            }
            Op::FilletWidth { edges, width, .. } => {
                edges.collect_exprs(&mut out);
                out.push(width);
            }
            Op::Chamfer { edges, distance, .. } | Op::ChamferOverflow { edges, distance, .. } => {
                edges.collect_exprs(&mut out);
                out.push(distance);
            }
            Op::FilletShaped { edges, radius, second, flipped, rho, .. } => {
                edges.collect_exprs(&mut out);
                out.push(radius);
                out.extend(second.iter().chain(rho));
                flipped.iter().for_each(|f| f.collect_exprs(&mut out));
            }
            Op::FilletCurved { edges, radius, second, flipped, rho, magnitude, .. } => {
                edges.collect_exprs(&mut out);
                out.push(radius);
                out.extend(second.iter().chain(rho).chain(magnitude));
                flipped.iter().for_each(|f| f.collect_exprs(&mut out));
            }
            Op::ChamferTwo { edges, distance, second, flipped, .. } => {
                edges.collect_exprs(&mut out);
                out.extend([distance, second]);
                flipped.iter().for_each(|f| f.collect_exprs(&mut out));
            }
            Op::Plane { .. } => {}
        }
        for g in self.geo() {
            g.exprs(&mut out);
        }
        out
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Feature {
    pub id: FeatureId,
    pub name: String,
    pub suppressed: bool,
    /// The bodies this acts on, which Onshape calls its merge scope. Empty means all of them, and a feature leaves alone
    /// any it doesn't reach.
    pub scope: Vec<BodyId>,
    /// Whatever an app wants kept with this feature, such as where a sketch's dimension labels sit. It's kept as it is and
    /// changes nothing in the model.
    pub app: Option<Value>,
    pub op: Op,
}

impl Feature {
    /// The features this one refers to.
    fn references(&self) -> Vec<FeatureId> {
        let mut out = self.op.references();
        out.extend(self.scope.iter().map(|b| b.feature));
        out
    }
}

// ----- Rebuild results -----

/// What became of one feature in a rebuild.
#[derive(Clone, Debug, PartialEq)]
pub enum StepState {
    /// Computed in this rebuild.
    Rebuilt,
    /// Inputs unchanged, so the previous result was reused.
    Reused,
    /// Turned off by the user.
    Suppressed,
    /// Past the rollback position.
    RolledBack,
    /// This feature failed.
    Failed(String),
    /// An earlier feature failed, so this one did not run.
    Blocked,
}

impl StepState {
    pub fn word(&self) -> &'static str {
        match self {
            StepState::Rebuilt => "rebuilt",
            StepState::Reused => "reused",
            StepState::Suppressed => "suppressed",
            StepState::RolledBack => "rolledback",
            StepState::Failed(_) => "failed",
            StepState::Blocked => "blocked",
        }
    }
}

#[derive(Clone, Debug)]
pub struct Step {
    pub id: FeatureId,
    pub name: String,
    pub kind: &'static str,
    pub state: StepState,
    /// What the feature had to say about what it did, though it built: such as the parts of a file it left out, and why.
    pub notes: Vec<String>,
    /// If it failed over a sketch, its own or one it uses, what in that sketch is at fault.
    pub faults: Vec<SketchFault>,
    /// What a query found, if the feature failed because that was nothing or not as many as it says.
    pub query_fault: Option<Arc<QueryFault>>,
}

/// The outcome of a rebuild.
#[derive(Clone, Debug)]
pub struct Outcome {
    pub steps: Vec<Step>,
    /// Everything there is at the rollback position, or at the last feature that succeeded. With one body, that's the
    /// body. With several, they're side by side in one `Body`, good for showing, measuring and exporting, where a volume
    /// counts twice wherever parts overlap. Its faces and edges come body by body: see `NamedBody`.
    pub body: Option<Arc<Body>>,
    /// Each body on its own, oldest first.
    pub bodies: Vec<NamedBody>,
    /// Index in `steps` of the failed feature, if any.
    pub failed: Option<usize>,
    /// Each plane feature that built, where it is now, in history order.
    pub planes: Vec<PlaneAt>,
    /// Each hole that hole features made, as they made it, in history order: where it is, what a drawing would say,
    /// and its thread. A later feature that moves or fills it doesn't change this.
    pub holes: Vec<HoleCallout>,
    /// Each gear that gear features made, and each copy of one, where it is now, in history order.
    pub gears: Vec<GearCallout>,
}

/// A plane feature, as a rebuild left it.
#[derive(Clone, Debug)]
pub struct PlaneAt {
    pub id: FeatureId,
    pub frame: Frame,
}

/// What a body is a rigid copy of: that body, moved by `at`. Every copy of a part in a STEP file is one of the same body,
/// so what's worked out of the part, such as its volume or a mesh, can be worked out once for them all and moved.
#[derive(Clone, Debug)]
pub struct CopyOf {
    pub body: Arc<Body>,
    pub at: Frame,
}

/// One of a document's bodies, as a rebuild left it.
#[derive(Clone, Debug)]
pub struct NamedBody {
    pub id: BodyId,
    /// What the body is called where it came from: a part's name in a STEP file.
    pub name: Option<String>,
    /// The body it's a copy of, moved, when that's known: its faces have names of their own, and nothing else differs.
    pub copy_of: Option<CopyOf>,
    pub body: Arc<Body>,
    /// Where its faces start in the outcome's `body`.
    pub first_face: usize,
    /// Where its edges start in the outcome's `body`.
    pub first_edge: usize,
}

impl Outcome {
    /// The body a face of the outcome's `body` belongs to.
    pub fn body_of_face(&self, face: usize) -> Option<&NamedBody> {
        let after = self.bodies.partition_point(|b| b.first_face <= face);
        self.bodies.get(after.checked_sub(1)?).filter(|b| face - b.first_face < b.body.faces.len())
    }

    /// The body an edge of the outcome's `body` belongs to.
    pub fn body_of_edge(&self, edge: usize) -> Option<&NamedBody> {
        let after = self.bodies.partition_point(|b| b.first_edge <= edge);
        self.bodies.get(after.checked_sub(1)?).filter(|b| edge - b.first_edge < b.body.edges.len())
    }

    /// A body by name.
    pub fn find_body(&self, id: BodyId) -> Option<&NamedBody> {
        self.bodies.iter().find(|b| b.id == id)
    }

    /// The key of each hole's bore, in the order of `holes`, picking out that one's alone: with copies there, the hole they
    /// were copied from is `f9:bore.0@f11.0`. Where a bore has gone and only what's round it is left, the key it would have.
    pub fn hole_keys(&self) -> Vec<FaceKey> {
        let Some(whole) = self.body.as_ref().filter(|_| !self.holes.is_empty()) else { return Vec::new() };
        let keys = face_keys(whole);
        let mut of: HashMap<(FaceTag, &[CopyStep]), &FaceKey> = HashMap::new();
        for (f, key) in whole.faces.iter().zip(&keys) {
            of.entry((f.tag, &f.origin.copies)).or_insert(key);
        }
        self.holes.iter().map(|h| of.get(&(h.feature.hole_face(h.number, HoleFace::Bore).tag(), &h.copies[..])).map_or_else(|| h.bore(), |k| (*k).clone())).collect()
    }

    /// The key of each gear's tips, in the order of `gears`, picking out that one's alone.
    pub fn gear_keys(&self) -> Vec<FaceKey> {
        gear::tip_keys(self.body.as_deref(), &self.gears)
    }

    /// Every body in one STEP file, each as its own solids.
    pub fn step_text(&self, name: &str) -> Option<String> {
        if self.bodies.is_empty() {
            return None;
        }
        let list: Vec<&Body> = self.bodies.iter().map(|b| b.body.as_ref()).collect();
        Some(coreshape::export::step::write_step_bodies(&list, name))
    }

    pub fn rebuilt_count(&self) -> usize {
        self.steps.iter().filter(|s| s.state == StepState::Rebuilt).count()
    }
}

/// The solids a feature applied, and how, for a pattern or mirror to use again. A new body it made is the same one here.
type Tools = Option<(Arc<Vec<Arc<Body>>>, Mode)>;

/// Solids, each shared.
fn shared(list: Vec<Body>) -> Arc<Vec<Arc<Body>>> {
    Arc::new(list.into_iter().map(Arc::new).collect())
}

#[derive(Clone)]
struct Cached {
    key: u64,
    /// The key for keeping it as bytes, of the same things as `key`, if it has been wanted: see `saved_steps`.
    strong: Option<[u8; 32]>,
    /// A hash of the feature's own inputs, without what it depends on: see `Document::keep_built_from`.
    own: u64,
    /// What it took to build, in milliseconds, if there was a clock. A result from bytes has what it took back then.
    ms: Option<f64>,
    /// Whether it was read from bytes that were offered.
    from_bytes: bool,
    /// Whether it was ever part of a build of the whole history, and not only of one up to some feature: see `earlier`.
    whole: bool,
    written: Written,
    notes: Vec<String>,
    names: Vec<Option<String>>,
    copies: Vec<Option<CopyOf>>,
    /// What became of the bodies it acted on: what each is now, or nothing if it's gone.
    changed: Vec<(BodyId, Option<Arc<Body>>)>,
    /// The bodies it made of their own.
    added: Vec<Arc<Body>>,
    /// A sketch's output, kept separately because a sketch doesn't touch the body.
    sketch: Option<SketchOutput>,
    /// The solids this feature applied, and how, for a pattern or mirror to use again.
    tools: Tools,
    /// A plane feature's plane.
    plane: Option<Frame>,
    /// The holes and gears it made or moved.
    listed: Listed,
    listed_gone: Vec<HoleId>,
    /// What an import brought in, for saving it.
    import: Option<Arc<Imported>>,
}

/// What an import brought in: each use's number in the file, its part, where it goes and its name.
struct Imported {
    uses: Vec<(u32, Arc<Body>, Frame, Option<String>)>,
    /// What's known of its parts, if it came from a saved import.
    facts: Option<Vec<(Arc<Body>, coreshape::saved::Facts)>>,
}

/// Where an imported file's parts came from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ImportSource {
    /// A saved import that was offered: see `Document::offer_import`.
    Saved,
    /// The file's text.
    Built,
    /// The file's text, and it can't be saved, for this reason.
    NotSaveable(String),
}

/// What running one feature produced.
#[derive(Clone, Default)]
struct RunResult {
    changed: Vec<(BodyId, Option<Arc<Body>>)>,
    added: Vec<Arc<Body>>,
    sketch: Option<SketchOutput>,
    tools: Tools,
    plane: Option<Frame>,
    /// The holes and gears it made or copied, and those it moved, where they are now.
    listed: Listed,
    /// The holes and gears that aren't where they were, or what they were, by now.
    listed_gone: Vec<HoleId>,
    /// What it has to say about what it did, such as what it left out of a file.
    notes: Vec<String>,
    /// Names for the bodies it added, from a file, by their place in `added`.
    names: Vec<Option<String>>,
    /// For each body it added, by its place in `added`, the body it's a copy of and where that's moved to, if it is one.
    copies: Vec<Option<CopyOf>>,
    import: Option<Arc<Imported>>,
}

impl RunResult {
    /// The same, as what's kept of a step.
    fn kept(self, key: u64, strong: Option<[u8; 32]>, own: u64, ms: Option<f64>) -> Cached {
        Cached {
            key,
            strong,
            own,
            ms,
            from_bytes: false,
            whole: false,
            written: Written::new(),
            notes: self.notes,
            names: self.names,
            copies: self.copies,
            changed: self.changed,
            added: self.added,
            sketch: self.sketch,
            tools: self.tools,
            plane: self.plane,
            listed: self.listed,
            listed_gone: self.listed_gone,
            import: self.import,
        }
    }
}

/// A body during a rebuild. Its key covers everything it depends on, so a change to one body doesn't rebuild another.
#[derive(Clone)]
struct Held {
    id: BodyId,
    body: Arc<Body>,
    /// Its step's keys, the short one with the body's id mixed in.
    key: Key,
    name: Option<String>,
    copy_of: Option<CopyOf>,
}

/// Which copies of a cut, counted from 1, are where there's no material, given what the parts were and came to. One that left
/// a face did something. One that didn't can still have cut flush, or where another did, so that's looked at.
fn copies_in_the_air(before: &[(BodyId, Arc<Body>)], step: &Changes, made: &[Arc<Body>], places: usize, feature: u32) -> Vec<usize> {
    let after = step.changed.iter().filter_map(|(_, b)| b.as_ref()).chain(&step.added);
    let left: HashSet<u32> = after.flat_map(|b| &b.faces).flat_map(|f| &f.origin.copies).filter(|c| c.feature == feature).map(|c| c.index).collect();
    let hits = |tool: &Body| {
        let bounds = tool.aabb();
        // Where a Boolean can't tell, nothing is said.
        before.iter().any(|(_, b)| b.aabb().overlaps(&bounds) && coreshape::boolean::intersect(b, tool).map_or(true, |both| !both.faces.is_empty()))
    };
    (0..places).filter(|k| !left.contains(&(*k as u32 + 1)) && !made.iter().skip(*k).step_by(places).any(|t| hits(t))).map(|k| k + 1).collect()
}

/// Whether a feature left a body as it was: with no face from it, and as many faces and edges as before, with the same corners.
fn as_it_was(before: &Body, after: &Body, feature: u32) -> bool {
    let corners = |b: &Body| {
        let mut at: Vec<[i64; 3]> = b.edges.iter().flat_map(|e| [e.v0, e.v1]).map(|v| b.vertices[v]).map(|p| [p.x, p.y, p.z].map(|c| (c * 1e6).round() as i64)).collect();
        at.sort_unstable();
        at
    };
    before.faces.len() == after.faces.len()
        && before.edges.len() == after.edges.len()
        && !after.faces.iter().any(|f| f.tag.feature == feature || f.origin.copies.iter().any(|c| c.feature == feature))
        && corners(before) == corners(after)
}

/// What to say about a feature that's meant to change the parts and didn't. It isn't an error, and it's easy to miss.
fn did_nothing(op: &Op, feature: FeatureId, held: &[Held], result: &RunResult) -> Option<String> {
    let why = match (op.plain(), op.mode()) {
        (Op::Pattern { .. } | Op::Mirror { .. }, _) => "its copies add only what was there already, or remove where there's nothing",
        (Op::Hole { .. }, _) | (_, Some(Mode::Remove)) => "there's nothing where it removes",
        (_, Some(Mode::Add)) => "what it adds was there already",
        (_, Some(Mode::Intersect)) => "everything is inside what it keeps",
        _ => return None,
    };
    let same = |(id, now): &(BodyId, Option<Arc<Body>>)| match (now, held.iter().find(|h| h.id == *id)) {
        (Some(now), Some(was)) => Arc::ptr_eq(now, &was.body) || as_it_was(&was.body, now, feature.0),
        _ => false,
    };
    (result.added.is_empty() && result.changed.iter().all(same)).then(|| format!("it changed nothing: {why}"))
}

/// What to say about an extrude up to the next thing that went through a part it doesn't act on, and so didn't stop at.
fn went_past(feature: &Feature, held: &[Held], result: &RunResult) -> Option<String> {
    let Op::Extrude { end: ExtrudeEnd::UpToNext, mode: Mode::Add | Mode::NewBody, .. } = feature.op.plain() else { return None };
    if feature.scope.is_empty() {
        return None;
    }
    let (tools, _) = result.tools.as_ref()?;
    let through = |h: &&Held| !h.body.sheet && !feature.scope.contains(&h.id) && tools.iter().any(|t| coreshape::boolean::clearly_overlap(t, &h.body));
    let past: Vec<String> = held.iter().filter(through).map(|h| h.id.text()).collect();
    (!past.is_empty()).then(|| format!("on its way to the next face it goes through {}, which it doesn't act on and so doesn't stop at. With \"among\": \"all\" it stops at any part", past.join(", ")))
}

/// Takes a step's result that's built already into what there is.
fn hand_on(c: &Cached, op: &Op, id: FeatureId, keyed: Key, held: &mut Vec<Held>, planes: &mut Vec<PlaneAt>, listed: &mut Listed) {
    if !op.is_sketch() {
        take_result(held, id, keyed, &c.changed, &c.added, &c.names, &c.copies);
    }
    if let Some(frame) = c.plane {
        planes.push(PlaneAt { id, frame });
    }
    listed.take(&c.listed_gone, &c.listed);
}

/// A feature's results, applied to the bodies so far. A body keeps its place in the list however it changes.
fn take_result(held: &mut Vec<Held>, feature: FeatureId, key: Key, changed: &[(BodyId, Option<Arc<Body>>)], added: &[Arc<Body>], names: &[Option<String>], copies: &[Option<CopyOf>]) {
    for (id, now) in changed {
        let Some(at) = held.iter().position(|h| h.id == *id) else { continue };
        match now {
            Some(body) => {
                // Changed, it's no copy of anything any more.
                held[at].copy_of = None;
                held[at].body = body.clone();
                held[at].key = Key { short: hash_text(key.short, &id.text()), ..key };
            }
            None => {
                held.remove(at);
            }
        }
    }
    for (k, body) in added.iter().enumerate() {
        held.push(Held {
            id: BodyId { feature, index: k as u32 },
            body: body.clone(),
            key: Key { short: hash_text(key.short, &format!("+{k}")), ..key },
            name: names.get(k).cloned().flatten(),
            copy_of: copies.get(k).cloned().flatten(),
        });
    }
}

/// What a step's result depends on, as far as the step itself knows: see `Document::head_of`.
struct Head {
    /// What the feature itself is, with every expression's value, and where what it's placed by is now.
    own: String,
    /// A hash of its own inputs alone.
    own_hash: u64,
    /// What only the words of a refusal depend on.
    said: String,
    /// The bodies it acts on.
    scope: Vec<(BodyId, Arc<Body>)>,
    bodies: Vec<(BodyId, Key)>,
    tools: Vec<(BodyId, Key)>,
    features: Vec<(FeatureId, Key)>,
}

impl Head {
    /// Whatever a result depends on goes in here, and both keys are made from it.
    fn parts<'a>(&'a self, feature: &'a Feature) -> Parts<'a> {
        let file = match &feature.op {
            Op::ImportStep { text, .. } | Op::ImportStepParts { text, .. } => Some(text),
            _ => None,
        };
        Parts { feature: feature.id, own: &self.own, file, bodies: self.bodies.clone(), tools: self.tools.clone(), features: self.features.clone() }
    }

    /// What a failure is kept under. What it says of why it failed can name any body, not only those that a result would
    /// depend on.
    fn failure_key(&self, key: u64, held: &[Held]) -> u64 {
        let key = if self.said.is_empty() { key } else { hash_text(key, &self.said) };
        held.iter().fold(key, |sum, h| hash_text(sum ^ h.key.short, &h.id.text()))
    }
}

/// The bodies a feature works with besides those it acts on.
fn body_tools(op: &Op) -> &[BodyId] {
    match op {
        Op::BooleanBodies { tools, .. } => tools,
        Op::Trim { tool: TrimTool::Body(id) | TrimTool::ExtendedBody(id), .. } | Op::Split { tool: SplitTool::Body(id), .. } | Op::MutualTrim { tool: id, .. } => std::slice::from_ref(id),
        _ => &[],
    }
}

/// Whether a feature is made from faces or edges, which can be on any part, or ends at one.
fn looks_around(op: &Op) -> bool {
    matches!(op.plain(), Op::Extrude { end, faces, .. } if *end != ExtrudeEnd::Blind || !faces.is_empty() || op.asked_faces().is_some())
        || matches!(op, Op::Sweep { path, .. } if path.looks_around())
        || matches!(op, Op::Loft { sections, .. } if sections.iter().any(|s| s.face.is_some()))
        || matches!(op, Op::Hole { end: HoleEnd::UpTo(_), .. } | Op::Hole { at: HoleAt::Cylinder { .. }, .. })
        || matches!(op, Op::Split { tool: SplitTool::Face(_), .. })
        || matches!(op, Op::ExtendSheet { .. })
}

/// Everything there is as one body, for finding faces and edges by name, whose counting takes in all of them.
fn whole_of(all: &[Held]) -> Option<Arc<Body>> {
    match all {
        [] => None,
        [only] => Some(only.body.clone()),
        many => {
            let list: Vec<&Body> = many.iter().map(|h| h.body.as_ref()).collect();
            Some(Arc::new(Body::side_by_side(&list)))
        }
    }
}

/// What a sketch's projected entity comes from.
enum ProjectFrom {
    Vertex(VertexRef),
    Edge(EdgeSelect),
    /// A curve or point of an earlier sketch.
    Sketch(FeatureId, coreshape_sketch::Ref),
}

impl ProjectFrom {
    fn references(&self, out: &mut Vec<FeatureId>) {
        match self {
            ProjectFrom::Vertex(VertexRef::Faces { faces, .. }) => {
                for key in faces {
                    key.references(out);
                }
            }
            ProjectFrom::Vertex(VertexRef::Point(_)) => {}
            ProjectFrom::Edge(edges) => edges.references(out),
            ProjectFrom::Sketch(id, _) => out.push(*id),
        }
    }
}

/// `{"vertex": <vertex>}`, as an extrude's up_to_vertex takes it, or `{"edge": <edge selection>}` picking one edge, or
/// `{"sketch": 1, "entity": 5}` for a curve or point of an earlier sketch, or `"entity": "5.start"` for a point of a curve.
fn read_projection(from: &Value) -> Result<ProjectFrom> {
    if let Some(v) = from.get("vertex") {
        known_keys(from, &["vertex"])?;
        Ok(ProjectFrom::Vertex(read_vertex_ref(v)?))
    } else if let Some(e) = from.get("edge") {
        known_keys(from, &["edge"])?;
        Ok(ProjectFrom::Edge(read_edge_select(e)?))
    } else if let Some(id) = from.get("sketch") {
        use coreshape_sketch::{model, Ref};
        known_keys(from, &["sketch", "entity"])?;
        let bad = || Error::InvalidInput("a sketch's curve or point is {\"sketch\": 1, \"entity\": 5}, and a point of one of its curves {\"sketch\": 1, \"entity\": \"5.start\"}".into());
        let of = match from.get("entity") {
            Some(Value::Num(n)) if n.fract() == 0.0 && *n >= 1.0 && *n < 4e9 => coreshape_sketch::EntityId(*n as u32).whole(),
            Some(Value::Str(text)) => Ref::parse(text).map_err(Error::InvalidInput)?,
            _ => return Err(bad()),
        };
        if of.entity == model::X_AXIS || of.entity == model::Y_AXIS {
            return Err(Error::InvalidInput(format!("\"{}\" isn't a curve or point of a sketch", of.name())));
        }
        Ok(ProjectFrom::Sketch(planes::feature_id(id, "\"sketch\"")?, of))
    } else {
        Err(Error::InvalidInput("a projection is from {\"vertex\": {\"faces\": [...], \"near\": [x, y, z]}}, {\"edge\": <edge selection>} or {\"sketch\": 1, \"entity\": 5}".into()))
    }
}

/// A curve or point of a solved sketch lying on `there`, seen along the normal of `frame`.
fn project_entity(sketch: &coreshape_sketch::Sketch, there: &Frame, of: coreshape_sketch::Ref, frame: &Frame) -> std::result::Result<coreshape_sketch::Geometry, String> {
    use coreshape_sketch::{Geometry as G, Part, SplineShape};
    let at = |p: [f64; 2]| there.origin + there.x * p[0] + there.y * p[1];
    let geometry = match sketch.entity(of.entity) {
        Some(e) if of.part == Part::Whole => e.geometry.clone(),
        None if sketch.texts.iter().any(|t| t.id == of.entity) => return Err(format!("{} is a text, which can't be projected", of.entity.0)),
        _ => G::Point { at: planes::sketch_point(sketch, of).map_err(|(why, _)| why)? },
    };
    // Its own shape, without what keeps it as it's solved.
    let plain = |s: &SplineShape| SplineShape::new(s.degree, s.knots.clone(), s.points.clone(), s.weights.clone());
    if (there.origin, there.x, there.y) == (frame.origin, frame.x, frame.y) {
        return Ok(match geometry {
            G::Spline(s) => G::Spline(Arc::new(plain(&s)?)),
            same => same,
        });
    }
    // How far apart the ends or the control points are, for what counts as nothing.
    let (curve, t0, t1, ends, size) = match &geometry {
        G::Point { at: p } => {
            let q = frame.to_local(at(*p));
            return Ok(G::Point { at: [q.x, q.y] });
        }
        G::Line { start, end } => {
            let (a, b) = (at(*start), at(*end));
            let long = a.dist(b);
            (Curve::Line { origin: a, dir: (b - a) * (1.0 / long) }, 0.0, long, [a, b], long)
        }
        G::Circle { center, radius } => {
            let around = Frame { origin: at(*center), ..there.clone() };
            let start = at([center[0] + radius, center[1]]);
            (Curve::Circle { frame: around, radius: *radius }, 0.0, TAU, [start, start], *radius)
        }
        G::Arc { center, radius, start, end } => {
            let angle = |p: &[f64; 2]| (p[1] - center[1]).atan2(p[0] - center[0]);
            let (t0, t1) = onwards(angle(start), angle(end));
            (Curve::Circle { frame: Frame { origin: at(*center), ..there.clone() }, radius: *radius }, t0, t1, [at(*start), at(*end)], *radius)
        }
        G::Ellipse { center, major, minor } | G::EllipticalArc { center, major, minor, .. } => {
            let long = (major[0] - center[0]).hypot(major[1] - center[1]);
            let u = [(major[0] - center[0]) / long, (major[1] - center[1]) / long];
            let (x, y) = (there.x * u[0] + there.y * u[1], there.y * u[0] - there.x * u[1]);
            let curve = Curve::Ellipse { frame: Frame { origin: at(*center), x, y, z: there.z }, major: long, minor: *minor };
            let angle = |p: &[f64; 2]| {
                let d = [p[0] - center[0], p[1] - center[1]];
                ((d[1] * u[0] - d[0] * u[1]) / minor).atan2((d[0] * u[0] + d[1] * u[1]) / long)
            };
            match &geometry {
                G::EllipticalArc { start, end, .. } => {
                    let (t0, t1) = onwards(angle(start), angle(end));
                    (curve, t0, t1, [at(*start), at(*end)], long)
                }
                _ => (curve, 0.0, TAU, [at(*major), at(*major)], long),
            }
        }
        G::Spline(s) => {
            let points: Vec<Vec3> = s.points.iter().map(|p| at(*p)).collect();
            let size = points.iter().map(|p| p.dist(points[0])).fold(0.0, f64::max);
            let ends = [points[0], points[points.len() - 1]];
            let (t0, t1) = s.domain();
            let curve = Spline::new(s.degree, s.knots.clone(), points, s.weights.clone()).map_err(|why| why.to_string())?;
            (Curve::Spline(Arc::new(curve)), t0, t1, ends, size)
        }
    };
    project_curve(&curve, t0, t1, ends, size, frame).map_err(|why| why.to_string())
}

/// From one angle counter-clockwise on to another.
fn onwards(from: f64, to: f64) -> (f64, f64) {
    (from, if to > from { to } else { to + TAU })
}

/// Whether a projected entity of a sketch has no place yet.
fn unplaced(sketch: &coreshape_sketch::Sketch) -> bool {
    sketch.projected().any(|e| e.projection.as_ref().is_some_and(|p| !p.placed))
}

/// A sketch with each projected entity put where the parts now put it, seen along the sketch's normal from `frame`.
fn placed_sketch(doc: &Document, sketch: &coreshape_sketch::Sketch, frame: &Frame, all: &[Held], env: &Env) -> Result<coreshape_sketch::Sketch> {
    let mut out = sketch.clone();
    let mut everything: Option<Arc<known_parts::KnownPart>> = None;
    for e in sketch.projected() {
        let from = &e.projection.as_ref().expect("projected").from;
        let fail = |why: String| Error::InvalidProfile(noted(format!("entity {} is projected from {}, and {why}", e.id.0, from.to_text()), None, Reason::ProjectionLost, &[e.id]));
        let geometry = match read_projection(from).map_err(|why| fail(why.to_string()))? {
            ProjectFrom::Vertex(vertex) => {
                let at = up_to::vertex_at(&vertex, all, env).map_err(|why| fail(why.to_string()))?;
                let q = frame.to_local(at);
                coreshape_sketch::Geometry::Point { at: [q.x, q.y] }
            }
            ProjectFrom::Edge(query) => {
                if everything.is_none() {
                    everything = doc.known_part(all);
                }
                let part = everything.as_ref().ok_or_else(|| fail("there's no part before the sketch".into()))?;
                let body = &part.whole;
                let edges = doc.placing_edges(&query, part, all, env).map_err(|why| fail(why.to_string()))?;
                let one = match edges.as_slice() {
                    [one] => body.edges[*one].clone(),
                    several => joined_pieces(body, several)
                        .ok_or_else(|| fail(format!("that picks {} edges, where a projection takes one, or the pieces of one line, circle or ellipse that meet end to end", edges.len())))?,
                };
                project_edge(body, part.size(), &one, frame).map_err(|why| fail(why.to_string()))?
            }
            ProjectFrom::Sketch(id, of) => {
                let (there, solved) = doc.solved_sketch(id).map_err(|why| fail(why.to_string()))?;
                project_entity(&solved, &there, of, frame).map_err(fail)?
            }
        };
        out.place_projected(e.id, geometry).map_err(Error::InvalidInput)?;
    }
    Ok(out)
}

/// Edges that are pieces of one line, circle or ellipse and meet end to end, as one edge. `None` if that isn't what they are.
fn joined_pieces(body: &Body, edges: &[usize]) -> Option<coreshape::Edge> {
    let (first, rest) = edges.split_first()?;
    let mut out = body.edges[*first].clone();
    let mut left = rest.to_vec();
    let on = |out: &coreshape::Edge, p: Vec3, t0: f64, t1: f64| out.curve.closest(p, t0, t1).1 <= TOL;
    while !left.is_empty() {
        // The next piece at either end, but not one that closes the ring while others are still to come.
        let (k, at_end) = [true, false].into_iter().find_map(|at_end| {
            let v = if at_end { out.v1 } else { out.v0 };
            left.iter().position(|&e| body.edges[e].v0 == v || body.edges[e].v1 == v).map(|k| (k, at_end))
        })?;
        let piece = &body.edges[left.remove(k)];
        let v = if at_end { out.v1 } else { out.v0 };
        let next = if piece.v0 == v { piece.v1 } else { piece.v0 };
        // On one curve, a piece takes up as much of it here as by its own reckoning.
        let long = match (&out.curve, &piece.curve) {
            (Curve::Line { dir, .. }, Curve::Line { .. }) => body.vertices[piece.v0].dist(body.vertices[piece.v1]) / dir.norm(),
            (Curve::Circle { radius: a, .. }, Curve::Circle { radius: b, .. }) if (a - b).abs() <= TOL => piece.t1 - piece.t0,
            (Curve::Ellipse { major: a, minor: b, .. }, Curve::Ellipse { major: c, minor: d, .. }) if (a - c).abs() <= TOL && (b - d).abs() <= TOL => piece.t1 - piece.t0,
            _ => return None,
        };
        let (from, to) = if at_end { (out.t1, out.t1 + long) } else { (out.t0 - long, out.t0) };
        let far = out.curve.eval(if at_end { to } else { from });
        if far.dist(body.vertices[next]) > 10.0 * TOL || !(1..4).all(|i| on(&out, piece.curve.eval(piece.t0 + long_part(piece, i)), from, to)) {
            return None;
        }
        if at_end {
            (out.t1, out.v1) = (to, next);
        } else {
            (out.t0, out.v0) = (from, next);
        }
        if out.v0 == out.v1 {
            // All the way round, and that has to be all of them.
            let round = !matches!(out.curve, Curve::Line { .. }) && (out.t1 - out.t0 - TAU).abs() <= 1e-6;
            if !left.is_empty() || !round {
                return None;
            }
            out.t1 = out.t0 + TAU;
        }
    }
    Some(out)
}

/// How far into an edge's own range `i` quarters of it are.
fn long_part(edge: &coreshape::Edge, i: usize) -> f64 {
    (edge.t1 - edge.t0) * i as f64 / 4.0
}

/// An edge seen along a plane's normal, in the plane's coordinates: a line, arc, circle, ellipse, elliptical arc or
/// spline, or a point if it's seen end on, or a line if a curve is seen edge on.
// `size` is the part's `rough_size`, which takes longer to work out than the rest of this.
fn project_edge(body: &Body, size: f64, edge: &coreshape::Edge, frame: &Frame) -> Result<coreshape_sketch::Geometry> {
    let ends = [body.vertices[edge.v0], body.vertices[edge.v1]];
    // A traced edge has no exact form, so the spline that keeps to it goes in its place.
    if let Curve::Sampled(_) = &edge.curve {
        let followed = coreshape::traced::follow_traced(edge, &body.vertices)?;
        let (t0, t1) = followed.domain();
        return project_curve(&Curve::Spline(Arc::new(followed)), t0, t1, ends, size, frame);
    }
    project_curve(&edge.curve, edge.t0, edge.t1, ends, size, frame)
}

/// A curve from `t0` to `t1`, with its `ends` there, seen along a plane's normal. See `project_edge`.
fn project_curve(curve: &Curve, t0: f64, t1: f64, ends: [Vec3; 2], size: f64, frame: &Frame) -> Result<coreshape_sketch::Geometry> {
    use coreshape_sketch::Geometry as G;
    let flat = |p: Vec3| {
        let q = frame.to_local(p);
        [q.x, q.y]
    };
    let flat_dir = |d: Vec3| v2(d.dot(frame.x), d.dot(frame.y));
    let tiny = 1e-9 * size;
    let gap = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]);
    // The ends are where the vertices are, so that they meet projected vertices exactly.
    let (start, end) = (flat(ends[0]), flat(ends[1]));
    // A circle or ellipse: center plus u cos t plus v sin t, from t0 to t1.
    let conic = |center: Vec3, u: Vec3, v: Vec3| -> Result<G> {
        let c = flat(center);
        let (pu, pv) = (flat_dir(u), flat_dir(v));
        // Its own axes: the longest and shortest of pu cos t + pv sin t, at t = t_major and a quarter turn on.
        let t_major = 0.5 * (2.0 * pu.dot(pv)).atan2(pu.dot(pu) - pv.dot(pv));
        let (s, k) = t_major.sin_cos();
        let major = pu * k + pv * s;
        let minor = pv * k - pu * s;
        let along = |t: f64| major.dot(major).sqrt() * (t - t_major).cos();
        let whole = t1 - t0 >= TAU - 1e-9;
        if minor.norm() <= tiny {
            // Seen edge on: a line over as far as it reaches either way.
            if major.norm() <= tiny {
                return Ok(G::Point { at: c });
            }
            let mut reach = vec![along(t0), along(t1)];
            for k in -2..=3 {
                let t = t_major + k as f64 * PI;
                if t > t0 && t < t1 {
                    reach.push(along(t));
                }
            }
            let (lo, hi) = reach.iter().fold((f64::MAX, f64::MIN), |(lo, hi), x| (lo.min(*x), hi.max(*x)));
            let d = major * (1.0 / major.norm());
            let (p, q) = ([c[0] + d.x * lo, c[1] + d.y * lo], [c[0] + d.x * hi, c[1] + d.y * hi]);
            return Ok(if gap(p, q) <= tiny { G::Point { at: p } } else { G::Line { start: p, end: q } });
        }
        // Counter-clockwise in the sketch as t grows, or the other way.
        let ccw = pu.x * pv.y - pu.y * pv.x > 0.0;
        let (from, to) = if ccw { (start, end) } else { (end, start) };
        if (major.norm() - minor.norm()).abs() <= 1e-9 * major.norm() {
            let radius = major.norm();
            return Ok(if whole { G::Circle { center: c, radius } } else { G::Arc { center: c, radius, start: from, end: to } });
        }
        let tip = [c[0] + major.x, c[1] + major.y];
        Ok(if whole { G::Ellipse { center: c, major: tip, minor: minor.norm() } } else { G::EllipticalArc { center: c, major: tip, minor: minor.norm(), start: from, end: to } })
    };
    match curve {
        Curve::Line { .. } => Ok(if gap(start, end) <= tiny { G::Point { at: start } } else { G::Line { start, end } }),
        Curve::Circle { frame: around, radius } => conic(around.origin, around.x * *radius, around.y * *radius),
        Curve::Ellipse { frame: around, major, minor } => conic(around.origin, around.x * *major, around.y * *minor),
        Curve::Spline(s) => {
            let (u0, u1) = s.domain();
            let part = if t0 > u0 || t1 < u1 { s.sub(t0.max(u0), t1.min(u1))? } else { (**s).clone() };
            let points: Vec<[f64; 2]> = part.points().iter().map(|p| flat(*p)).collect();
            if points.iter().all(|p| gap(*p, points[0]) <= tiny) {
                return Ok(G::Point { at: points[0] });
            }
            let shape = coreshape_sketch::SplineShape::new(part.degree(), part.knots().to_vec(), points, part.weights().to_vec())
                .map_err(|why| Error::InvalidInput(format!("its projection isn't a spline a sketch can hold: {why}")))?;
            Ok(G::Spline(Arc::new(shape)))
        }
        Curve::Sampled(_) => unreachable!("a spline that follows it goes in its place"),
    }
}

/// Indices into everything side by side, as a list for each body in scope that has any. Those outside it are dropped.
fn by_body(all: &[Held], scope: &[(BodyId, Arc<Body>)], picks: &[usize], size: impl Fn(&Body) -> usize) -> Vec<(usize, Vec<usize>)> {
    let mut out = Vec::new();
    let mut first = 0;
    for h in all {
        let n = size(&h.body);
        let mine: Vec<usize> = picks.iter().filter(|&&p| p >= first && p < first + n).map(|p| p - first).collect();
        if !mine.is_empty() {
            if let Some(at) = scope.iter().position(|(id, _)| *id == h.id) {
                out.push((at, mine));
            }
        }
        first += n;
    }
    out
}

/// A result as what stays under a body's name and any further pieces of it. The piece that keeps the name is the one with
/// the most faces from before this feature, and the larger of those if it comes to that.
fn pieces_of(made: Body, feature: u32) -> (Arc<Body>, Vec<Arc<Body>>) {
    if made.shells.len() < 2 {
        return (Arc::new(made), Vec::new());
    }
    let mut solids = made.solids();
    if solids.len() < 2 {
        return (Arc::new(solids.remove(0)), Vec::new());
    }
    let older = |b: &Body| b.faces.iter().filter(|f| f.tag.feature != feature && !f.origin.copies.iter().any(|c| c.feature == feature)).count();
    let counts: Vec<usize> = solids.iter().map(older).collect();
    let most = counts.iter().copied().max().unwrap_or(0);
    let level: Vec<usize> = (0..solids.len()).filter(|&i| counts[i] == most).collect();
    // Working out a volume can take longer than the whole feature did, so only where it decides.
    let keep = match level[..] {
        [one] => one,
        _ => {
            let volumes: Vec<f64> = level.iter().map(|&i| coreshape::mass_properties(&solids[i]).volume).collect();
            (0..level.len()).max_by(|&a, &b| volumes[a].total_cmp(&volumes[b])).map_or(0, |k| level[k])
        }
    };
    let first = solids.remove(keep);
    (Arc::new(first), solids.into_iter().map(Arc::new).collect())
}

/// Says which body a failure was on, when there are several it could have been.
fn on_body(e: Error, id: BodyId, several: bool) -> Error {
    if several {
        Error::InvalidInput(format!("on body {}: {e}", id.text()))
    } else {
        e
    }
}

/// Says which edge a fillet or chamfer refused is about, by the names of its faces, where its message gives a place on one.
/// Not at a corner, where it's about several, nor on a sheet's boundary.
fn on_edge(e: Error, body: &Body, picked: &[usize]) -> Error {
    let uses = body.edge_uses();
    let mut names: Vec<String> = coreshape::blend::refused_edges(body, picked, &e).into_iter().filter(|e| uses[*e].len() == 2).map(|e| edge_name(body, e, &uses)).collect();
    names.sort();
    names.dedup();
    let [name] = names.as_slice() else { return e };
    let mut e = e;
    if let Error::InvalidProfile(s) | Error::InvalidInput(s) | Error::NearDegenerate(s) | Error::Unsupported(s) | Error::Internal(s) = &mut e {
        s.push_str(&format!(", on the edge between {}", name.replace('|', " and ")));
    }
    e
}

/// What a feature did to bodies.
#[derive(Default)]
struct Changes {
    changed: Vec<(BodyId, Option<Arc<Body>>)>,
    added: Vec<Arc<Body>>,
}

impl Changes {
    /// A body is now this. It may have gone altogether, or come apart.
    fn settle(&mut self, id: BodyId, made: Body, feature: u32) {
        if made.faces.is_empty() {
            self.changed.push((id, None));
        } else {
            let (first, rest) = pieces_of(made, feature);
            self.changed.push((id, Some(first)));
            self.added.extend(rest);
        }
    }

    fn done(self, tools: Tools) -> RunResult {
        RunResult { changed: self.changed, added: self.added, tools, ..RunResult::default() }
    }
}

/// A Boolean with a sheet in it. What each comes to is in the kernel's `boolean::sheets`: between two sheets, the points on
/// either, on both, or on the first and not the second, where that's a sheet. A sheet with a solid can be intersected, which
/// leaves its part inside, or have the solid subtracted, which leaves its part outside.
fn boolean_with_sheets(feature: &Feature, scope: &[(BodyId, Arc<Body>)], tools: &[(BodyId, Arc<Body>)], operation: BodyBoolean, keep_tools: bool) -> Result<RunResult> {
    let tag = feature.id.0;
    let refuse = |why: &str| Err(Error::InvalidInput(why.into()));
    let mut out = Changes::default();
    if operation == BodyBoolean::Subtract {
        if feature.scope.is_empty() {
            return refuse("subtracting has to name its targets");
        }
        if tools.is_empty() {
            return refuse("subtracting needs at least one tool");
        }
        let mut reached = false;
        for (id, target) in scope {
            let mut left = (**target).clone();
            for (_, tool) in tools.iter().filter(|(t, b)| t != id && boxes_meet(target, b)) {
                if left.faces.is_empty() {
                    break;
                }
                left = match (left.sheet, tool.sheet) {
                    (true, true) => coreshape::subtract_sheet(&left, tool)?,
                    (true, false) => trim_sheet(&left, tool, Keep::Outside)?,
                    (false, true) => return refuse("a sheet has no volume to take out of a solid. A split cuts the solid along it"),
                    (false, false) => boolean_many(&left, &[(**tool).clone()], BoolOp::Subtract)?,
                };
            }
            let area = |b: &Body| coreshape::mass_properties(b).area;
            if left.faces.is_empty() || (area(&left) - area(target)).abs() > 1e-9 * area(target).max(1.0) {
                reached = true;
                out.settle(*id, left, tag);
            }
        }
        if !reached {
            return refuse("the tools don't reach the targets, so there's nothing to subtract");
        }
        if !keep_tools {
            for (id, _) in tools {
                if !out.changed.iter().any(|(c, _)| c == id) {
                    out.changed.push((*id, None));
                }
            }
        }
        return Ok(out.done(None));
    }
    let mut list: Vec<(BodyId, Arc<Body>)> = scope.to_vec();
    for t in tools {
        if !list.iter().any(|(id, _)| *id == t.0) {
            list.push(t.clone());
        }
    }
    if list.len() < 2 {
        return refuse("a Boolean needs at least two bodies");
    }
    let mut made = (*list[0].1).clone();
    for (_, next) in &list[1..] {
        made = match (operation, made.sheet, next.sheet) {
            (BodyBoolean::Union, true, true) => coreshape::unite_sheets(&made, next)?,
            (BodyBoolean::Union, ..) => return refuse("a union of a solid and a sheet would be neither. Thicken the sheet, or trim it by the solid"),
            (_, true, true) => coreshape::overlap_of_sheets(&made, next)?,
            (_, true, false) => trim_sheet(&made, next, Keep::Inside)?,
            (_, false, true) => trim_sheet(next, &made, Keep::Inside)?,
            (_, false, false) => intersect(&made, next)?,
        };
        if made.faces.is_empty() {
            return refuse("these bodies don't overlap, so nothing is left of them");
        }
    }
    if operation == BodyBoolean::Union && made.solid_count() >= list.iter().map(|(_, b)| b.solid_count()).sum::<usize>() {
        return refuse("these sheets don't meet, so there's nothing to join");
    }
    if keep_tools {
        out.added = made.solids().into_iter().map(Arc::new).collect();
    } else {
        out.settle(list[0].0, made, tag);
        for (id, _) in &list[1..] {
            out.changed.push((*id, None));
        }
    }
    Ok(out.done(None))
}

fn boxes_meet(a: &Body, b: &Body) -> bool {
    let (a, b) = (a.aabb().inflated(4.0 * TOL), b.aabb());
    a.min.x <= b.max.x && b.min.x <= a.max.x && a.min.y <= b.max.y && b.min.y <= a.max.y && a.min.z <= b.max.z && b.min.z <= a.max.z
}

/// New solids combined with the bodies in scope, as a mode says. A body the solids don't reach is left alone. With no
/// bodies yet, adding is all that makes sense, and what it makes are the first bodies.
fn combined(scope: &[(BodyId, Arc<Body>)], tools: Vec<Body>, mode: Mode, feature: u32) -> Result<Changes> {
    if tools.is_empty() {
        return Err(Error::InvalidInput("the sketch has no closed regions".into()));
    }
    let mut out = Changes::default();
    if mode == Mode::NewBody || (mode == Mode::Add && scope.is_empty()) {
        out.added = merged_tools(&tools)?.solids().into_iter().map(Arc::new).collect();
        return Ok(out);
    }
    if scope.is_empty() {
        return Err(Error::InvalidInput("there is no body yet to work on".into()));
    }
    match mode {
        Mode::Add if scope.len() == 1 => {
            let (id, current) = &scope[0];
            out.settle(*id, boolean_many(current, &tools, BoolOp::Union)?, feature);
        }
        Mode::Add => {
            // Each new solid joins whatever it touches, and those all become one, under the first one's name.
            let mut current: Vec<Option<Arc<Body>>> = scope.iter().map(|(_, b)| Some(b.clone())).collect();
            let mut touched = vec![false; scope.len()];
            for solid in merged_tools(&tools)?.solids() {
                let mut piece = solid;
                let mut home = None;
                for i in 0..current.len() {
                    let Some(body) = current[i].clone() else { continue };
                    if !boxes_meet(&body, &piece) {
                        continue;
                    }
                    let Some(made) = union_if_one(&body, &piece)? else { continue };
                    piece = made;
                    touched[i] = true;
                    if home.is_none() {
                        home = Some(i);
                    } else {
                        current[i] = None;
                    }
                }
                match home {
                    Some(i) => current[i] = Some(Arc::new(piece)),
                    None => out.added.push(Arc::new(piece)),
                }
            }
            for (i, (id, _)) in scope.iter().enumerate() {
                if touched[i] {
                    out.changed.push((*id, current[i].clone()));
                }
            }
        }
        Mode::Remove | Mode::Intersect => {
            let op = if mode == Mode::Remove { BoolOp::Subtract } else { BoolOp::Intersect };
            for (id, body) in scope {
                let near: Vec<Body> = tools.iter().filter(|t| boxes_meet(body, t)).cloned().collect();
                if near.is_empty() {
                    continue;
                }
                let made = boolean_many(body, &near, op)?;
                // A body that's outside what it's intersected with is one this didn't reach.
                if mode == Mode::Intersect && made.faces.is_empty() {
                    continue;
                }
                out.settle(*id, made, feature);
            }
        }
        Mode::NewBody => unreachable!("handled above"),
        Mode::Surface => unreachable!("a surface doesn't combine with anything"),
    }
    Ok(out)
}

/// What's left of a sheet after a cut: the part outside, and the part inside, as asked.
fn trim_parts(
    sheet: &Body,
    tool: &TrimTool,
    keep: TrimKeep,
    all: &[Held],
    plane_at: &dyn Fn(&PlaneRef) -> Result<Frame>,
    sketch_output: &dyn Fn(&FeatureId) -> Result<SketchOutput>,
) -> Result<(Option<Body>, Option<Body>)> {
    let (want_out, want_in) = (keep != TrimKeep::Inside, keep != TrimKeep::Outside);
    if !sheet.sheet {
        return Err(Error::InvalidInput("a trim cuts a sheet, and this is a solid. A Boolean cuts a solid".into()));
    }
    match tool {
        TrimTool::Body(id) => {
            let solid = all.iter().find(|h| h.id == *id).ok_or_else(|| Error::InvalidInput(format!("it cuts with body {}, which isn't there at this point", id.text())))?;
            if solid.body.sheet {
                let (front, back) = coreshape::split_sheet_by_sheet(sheet, &solid.body)?;
                // One the tool doesn't reach is on neither side of it, and isn't cut.
                if front.faces.is_empty() || back.faces.is_empty() {
                    return Ok((None, None));
                }
                return Ok((want_out.then_some(front), want_in.then_some(back)));
            }
            let outside = want_out.then(|| trim_sheet(sheet, &solid.body, Keep::Outside)).transpose()?;
            let inside = want_in.then(|| trim_sheet(sheet, &solid.body, Keep::Inside)).transpose()?;
            Ok((outside, inside))
        }
        TrimTool::ExtendedBody(id) => {
            let tool = all.iter().find(|h| h.id == *id).ok_or_else(|| Error::InvalidInput(format!("it cuts with body {}, which isn't there at this point", id.text())))?;
            if !tool.body.sheet {
                return Err(Error::InvalidInput(format!("body {} is a solid, and only a sheet can be extended to cut with", id.text())));
            }
            let (front, back) = coreshape::split_sheet_extending(sheet, &tool.body)?;
            Ok((want_out.then_some(front), want_in.then_some(back)))
        }
        TrimTool::Plane(plane) => {
            let f = plane_at(plane)?;
            let (p, n) = (f.origin, f.z);
            let outside = want_out.then(|| trim_sheet_by_plane(sheet, p, n, Keep::Outside)).transpose()?;
            let inside = want_in.then(|| trim_sheet_by_plane(sheet, p, n, Keep::Inside)).transpose()?;
            Ok((outside, inside))
        }
        TrimTool::Sketch(id) => {
            let out = sketch_output(id)?;
            let (frame, profiles) = (out.frame, out.closed(*id, "cutting with a sketch")?);
            // Each region swept far enough to go right through the sheet both ways.
            let bounds = sheet.aabb();
            let reach = bounds.diagonal() + (bounds.center() - frame.origin).norm() + 10.0;
            let below = Frame { origin: frame.origin - frame.z * reach, ..frame };
            let cutters = profiles.iter().map(|p| extrude(p, &below, 2.0 * reach, 0)).collect::<Result<Vec<Body>>>()?;
            let outside = if want_out {
                let mut left = sheet.clone();
                for c in &cutters {
                    if !left.faces.is_empty() {
                        left = trim_sheet(&left, c, Keep::Outside)?;
                    }
                }
                Some(left)
            } else {
                None
            };
            let inside = if want_in {
                let parts = cutters.iter().map(|c| trim_sheet(sheet, c, Keep::Inside)).collect::<Result<Vec<Body>>>()?;
                let list: Vec<&Body> = parts.iter().collect();
                let mut joined = Body::side_by_side(&list);
                joined.sheet = true;
                Some(joined)
            } else {
                None
            };
            Ok((outside, inside))
        }
    }
}

/// A box standing on a plane, on the side its normal points to, reaching well past `around` every way.
fn half_space(f: &Frame, around: &Aabb, tag: u32) -> Result<Body> {
    let c = around.center();
    let height = (c - f.origin).dot(f.z);
    let reach = around.diagonal() + height.abs() + 10.0;
    let origin = c - f.z * height - f.x * reach - f.y * reach;
    box_solid(&Frame { origin, ..*f }, 2.0 * reach, 2.0 * reach, reach, tag)
}

/// Whether a sheet extended up to `to`, a half space or the inside of a round surface, stopped at one of the flat faces that
/// are only there to close that solid far out: any but the one on `plane`, if it stands for a plane.
fn ends_on_a_makeshift_face(sheet: &Body, to: &Body, plane: Option<&Frame>) -> bool {
    if to.sheet {
        return false;
    }
    let makeshift: Vec<&Surface> = to
        .faces
        .iter()
        .map(|f| &f.surface)
        .filter(|s| match s {
            Surface::Plane(f) => !plane.is_some_and(|p| f.z.cross(p.z).norm() < 1e-9 && s.sdf(p.origin).abs() < 1e-6),
            _ => false,
        })
        .collect();
    let on = |s: &Surface, e: &coreshape::topo::Edge| [0.0, 0.3, 0.5, 0.8, 1.0].iter().all(|k| s.sdf(e.curve.eval(e.t0 + (e.t1 - e.t0) * k)).abs() <= 1e-6);
    sheet.boundary_edges().into_iter().any(|e| makeshift.iter().any(|s| on(s, &sheet.edges[e])))
}

/// What a split along a face cuts with: the solid in front of a plane or inside a round surface, or for an extruded or turned
/// curve or a free-form face, a sheet, with whether it's a sheet. A sheet faces as the face does, out of its part.
fn face_cutter(look: &Looker, key: &FaceKey, around: &Aabb, tag: u32) -> Result<(Body, bool)> {
    let (body, found) = look.picked_faces(key)?;
    let body = &body.whole;
    match &body.faces[found[0]].surface {
        Surface::Plane(_) => Ok((half_space(&look.plane(&PlaneRef::Face(key.clone()))?, around, tag)?, false)),
        Surface::Extruded { .. } | Surface::Revolved { .. } => Ok((curve_sheet(body, &found, around, tag)?, true)),
        Surface::Free { .. } => {
            // As far as the faces go: a free-form surface isn't carried on past its edges.
            let mut sheet = sheet_from_faces(body, &found)?;
            for (k, f) in sheet.faces.iter_mut().enumerate() {
                f.tag = FaceTag { feature: tag, slot: SLOT_SEG_BASE + k as u32 };
            }
            Ok((sheet, true))
        }
        _ => Ok((inside_of(&look.face_surface(key)?, around, tag)?, false)),
    }
}

/// The whole surface an extruded or turned curve's faces are on, as a sheet reaching past `around`: the curve, carried on
/// along its end tangents as the surface is, extruded along the surface's direction past `around` both ways, or turned
/// all the way round, stopping at the axis. Faces that a curve's turning split, or a cut parted, are one curve's pieces,
/// and go end to end. It faces as the first face does.
fn curve_sheet(body: &Body, found: &[usize], around: &Aabb, tag: u32) -> Result<Body> {
    let first = &body.faces[found[0]];
    let (frame, turned) = match &first.surface {
        Surface::Extruded { frame, .. } => (*frame, false),
        Surface::Revolved { frame, .. } => (*frame, true),
        _ => unreachable!("only an extruded or turned curve"),
    };
    let size = around.diagonal().max(1.0);
    // Each different curve among the faces, in the first one's terms.
    let mut pieces: Vec<Spline> = Vec::new();
    for &f in found {
        let (here, curve) = match &body.faces[f].surface {
            Surface::Extruded { frame, curve } if !turned => (frame, curve),
            Surface::Revolved { frame, curve } if turned => (frame, curve),
            _ => return Err(Error::InvalidInput("the faces it names aren't on one surface".into())),
        };
        let spline = if turned {
            if here.origin.dist(frame.origin) > 1e-9 * size || here.z.dot(frame.z) < 1.0 - 1e-12 {
                return Err(Error::InvalidInput("the faces it names are turned about different axes".into()));
            }
            // Distance from the axis and height along it stay as they are about the same axis.
            curve.spline.clone()
        } else {
            if here.z.dot(frame.z).abs() < 1.0 - 1e-12 {
                return Err(Error::InvalidInput("the faces it names run different ways".into()));
            }
            curve.spline.mapped(|q| {
                let l = frame.to_local(here.point(q.x, q.y, 0.0));
                v3(l.x, l.y, 0.0)
            })
        };
        if !pieces.contains(&spline) {
            pieces.push(spline);
        }
    }
    // End to end.
    let join = 1e-7 * size;
    let mut chain = vec![pieces.remove(0)];
    while !pieces.is_empty() {
        let (head, tail) = (chain[0].start(), chain[chain.len() - 1].end());
        let next = pieces.iter().position(|p| p.start().dist(tail) <= join || p.end().dist(tail) <= join || p.end().dist(head) <= join || p.start().dist(head) <= join);
        let Some(k) = next else {
            return Err(Error::InvalidInput("the faces it names aren't pieces of one curve end to end".into()));
        };
        let p = pieces.remove(k);
        if p.start().dist(tail) <= join {
            chain.push(p);
        } else if p.end().dist(tail) <= join {
            chain.push(p.reversed());
        } else if p.end().dist(head) <= join {
            chain.insert(0, p);
        } else {
            chain.insert(0, p.reversed());
        }
    }
    // Carried on straight from each end, far enough to leave `around`, or for a turned curve as far as the axis.
    let flat = |v: Vec3| v2(v.x, v.y);
    let reach = |at: Vec2| -> f64 {
        let world = if turned { frame.point(at.x, 0.0, at.y) } else { frame.point(at.x, at.y, 0.0) };
        around.diagonal() + world.dist(around.center()) + 1.0
    };
    let carried = |at: Vec2, way: Vec2| -> Option<Vec2> {
        let way = way.normalized();
        let mut length = reach(at);
        if turned {
            if at.x <= 1e-9 * size {
                return None;
            }
            if way.x < 0.0 {
                length = length.min(at.x / -way.x);
            }
        }
        (length > MIN_FEATURE).then(|| {
            let to = at + way * length;
            // Onto the axis exactly, where it stops there.
            if turned && to.x.abs() <= 1e-9 * size { v2(0.0, to.y) } else { to }
        })
    };
    let (a, b) = (chain[0].clone(), chain[chain.len() - 1].clone());
    let (start, end) = (flat(a.start()), flat(b.end()));
    let mut segs: Vec<Seg> = Vec::new();
    if let Some(before) = carried(start, -flat(a.derivative(a.domain().0))) {
        segs.push(Seg { geom: SegGeom::Line { a: before, b: start }, id: 0 });
    }
    for s in chain {
        segs.push(Seg { geom: SegGeom::Spline(Arc::new(s)), id: segs.len() as u32 });
    }
    if let Some(after) = carried(end, flat(b.derivative(b.domain().1))) {
        segs.push(Seg { geom: SegGeom::Line { a: end, b: after }, id: segs.len() as u32 });
    }
    let wire = Wire { segs };
    let sheet = if turned {
        revolve_open(&wire, &frame, TAU, tag)?
    } else {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for k in 0..8 {
            let p = v3(
                if k & 1 == 0 { around.min.x } else { around.max.x },
                if k & 2 == 0 { around.min.y } else { around.max.y },
                if k & 4 == 0 { around.min.z } else { around.max.z },
            );
            let h = (p - frame.origin).dot(frame.z);
            lo = lo.min(h);
            hi = hi.max(h);
        }
        extrude_open(&wire, &Frame { origin: frame.origin + frame.z * (lo - 1.0), ..frame }, hi - lo + 2.0, tag)?
    };
    // Facing as the face does, out of its part.
    let at = body.coedge_point(first.loops[0][0], 0.5);
    let theirs = sheet.faces.iter().find(|f| f.surface.sdf(at).abs() <= 1e-6 * size).ok_or_else(|| Error::Internal("the sheet along a face's surface misses the face".into()))?;
    Ok(if theirs.outward_normal(at).dot(first.outward_normal(at)) < 0.0 { turned_over(&sheet) } else { sheet })
}

/// The solid inside a round surface, as far as it reaches past `around`: a cylinder or cone running past it along the
/// axis, a sphere or a torus.
fn inside_of(surface: &Surface, around: &Aabb, tag: u32) -> Result<Body> {
    let along = |f: &Frame| {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for k in 0..8 {
            let p = v3(
                if k & 1 == 0 { around.min.x } else { around.max.x },
                if k & 2 == 0 { around.min.y } else { around.max.y },
                if k & 4 == 0 { around.min.z } else { around.max.z },
            );
            let h = (p - f.origin).dot(f.z);
            lo = lo.min(h);
            hi = hi.max(h);
        }
        (lo - 1.0, hi + 1.0)
    };
    match *surface {
        Surface::Cylinder { frame, radius } => {
            let (lo, hi) = along(&frame);
            cylinder(&Frame { origin: frame.origin + frame.z * lo, ..frame }, radius, hi - lo, tag)
        }
        Surface::Cone { frame, radius, half_angle } => {
            let t = half_angle.tan();
            let apex = -radius / t;
            let (lo, hi) = along(&frame);
            let lo = lo.max(apex);
            if hi <= lo {
                return Err(Error::InvalidInput("the cone doesn't reach the part".into()));
            }
            cone_frustum(&Frame { origin: frame.origin + frame.z * lo, ..frame }, (radius + lo * t).max(0.0), radius + hi * t, hi - lo, tag)
        }
        Surface::Sphere { frame, radius } => sphere(&frame, radius, tag),
        Surface::Torus { frame, major, minor } if major > minor => torus(&frame, major, minor, tag),
        _ => Err(Error::InvalidInput("a split goes along a torus's whole surface only where it's ring-shaped, and this one passes through its own axis".into())),
    }
}

/// Profiles and a frame for revolving about a line in a sketch's plane, in the terms the kernel's revolve takes: distance
/// from its frame's Z axis, and height along it. That's the same plane turned, with the profile on the +x side, so the
/// axis has to point whichever way leaves it there. Going the other way round needs starting from the far end.
/// Profiles drawn in `from`'s plane, in `to`'s coordinates. The planes have to be the same, facing either way.
fn into_plane(list: &[Profile], from: &Frame, to: &Frame) -> std::result::Result<Vec<Profile>, String> {
    let along = from.z.dot(to.z);
    let gap = (from.origin - to.origin).dot(to.z);
    let size = list.iter().flat_map(|p| p.outer.segs.iter().map(|s| s.start())).fold(1.0f64, |m, q| m.max(q.x.abs()).max(q.y.abs()));
    if (along.abs() - 1.0).abs() > 1e-9 || gap.abs() > 1e-9 * (size + (from.origin - to.origin).norm()) {
        return Err(format!("isn't in the plane ({:.3} degrees and {gap:.3e} off it)", along.abs().min(1.0).acos().to_degrees()));
    }
    let o = to.to_local(from.origin);
    let m = [[from.x.dot(to.x), from.y.dot(to.x)], [from.x.dot(to.y), from.y.dot(to.y)]];
    Ok(list.iter().map(|p| coreshape::multi::mapped_profile(p, m, v2(o.x, o.y))).collect())
}

/// A revolve's axis in its sketch's coordinates: a point on it and its direction.
fn axis_in_sketch(axis: &RevolveAxis, frame: &Frame, look: &Looker, env: &Env) -> Result<(Vec2, Vec2)> {
    match axis {
        RevolveAxis::InSketch { point, direction } => Ok((v2(num(&point[0], env)?, num(&point[1], env)?), v2(num(&direction[0], env)?, num(&direction[1], env)?))),
        RevolveAxis::Line(line) => {
            let (q, d) = look.line(line)?;
            let off = (q - frame.origin).dot(frame.z);
            if d.dot(frame.z).abs() > 1e-9 || off.abs() > 1e-6 * (1.0 + (q - frame.origin).norm()) {
                let how = if d.dot(frame.z).abs() > 1e-9 { "runs out of".to_string() } else { format!("is {:.6} off", off.abs()) };
                return Err(Error::InvalidInput(format!("a revolve's axis has to lie in its sketch's plane, and this one {how} it")));
            }
            let r = q - frame.origin;
            Ok((v2(r.dot(frame.x), r.dot(frame.y)), v2(d.dot(frame.x), d.dot(frame.y))))
        }
    }
}

fn revolve_frame((point, along): (Vec2, Vec2), frame: &Frame, list: &[Profile], angle: f64) -> Result<(Frame, Vec<Profile>)> {
    let length = along.x.hypot(along.y);
    if !(length >= 1e-12 && length <= 1e150) {
        return Err(Error::InvalidInput("a revolve's axis must have a sensible, non-zero direction".into()));
    }
    let d = v2(along.x / length, along.y / length);
    // Each side of it, by distance along its left.
    let (mut lowest, mut highest) = (f64::INFINITY, f64::NEG_INFINITY);
    for profile in list {
        for wire in std::iter::once(&profile.outer).chain(&profile.holes) {
            for seg in &wire.segs {
                for i in 0..=32 {
                    let q = seg.at(i as f64 / 32.0);
                    let side = -(q.x - point.x) * d.y + (q.y - point.y) * d.x;
                    lowest = lowest.min(side);
                    highest = highest.max(side);
                }
            }
        }
    }
    if lowest < -TOL && highest > TOL {
        return Err(Error::InvalidProfile("profile crosses the revolve axis".into()));
    }
    let on_left = highest > TOL;
    let up = if on_left { v2(-d.x, -d.y) } else { d };
    let turn = up.x.atan2(up.y);
    let (s, c) = turn.sin_cos();
    let by = v2(-(c * point.x - s * point.y), -(s * point.x + c * point.y));
    let moved: Vec<Profile> = list
        .iter()
        .map(|p| Profile { outer: p.outer.turned_and_moved(turn, by), holes: p.holes.iter().map(|h| h.turned_and_moved(turn, by)).collect() })
        .collect();
    let z = frame.x * up.x + frame.y * up.y;
    let x = frame.x * up.y - frame.y * up.x;
    let origin = frame.origin + frame.x * point.x + frame.y * point.y;
    let full = (angle - TAU).abs() < 1e-9;
    let start = if on_left && !full { -angle } else { 0.0 };
    let (ss, cs) = start.sin_cos();
    Ok((Frame::new(origin, z, x * cs + z.cross(x) * ss), moved))
}

/// What a rebuild hands back.
/// The bodies side by side, as the last rebuild put them together, and which bodies they were.
type Whole = Option<(Vec<Arc<Body>>, Arc<Body>)>;

fn finished(steps: Vec<Step>, held: &[Held], failed: Option<usize>, planes: Vec<PlaneAt>, mut listed: Listed, whole: &mut Whole) -> Outcome {
    // A hole there's nothing left of isn't one: on a body that was deleted, drilled out wider, or copied to where nothing is.
    if !listed.is_empty() {
        listed.keep(&held.iter().flat_map(|h| listed_on(&h.body)).collect());
    }
    let (mut first_face, mut first_edge) = (0, 0);
    let bodies: Vec<NamedBody> = held
        .iter()
        .map(|h| {
            let named = NamedBody { id: h.id, name: h.name.clone(), copy_of: h.copy_of.clone(), body: h.body.clone(), first_face, first_edge };
            first_face += h.body.faces.len();
            first_edge += h.body.edges.len();
            named
        })
        .collect();
    // With hundreds of parts, putting them side by side takes a while, and it's the same as last time if they are.
    let body = match held {
        [] => None,
        [only] => Some(only.body.clone()),
        many => match whole {
            Some((list, body)) if list.len() == many.len() && list.iter().zip(many).all(|(a, h)| Arc::ptr_eq(a, &h.body)) => Some(body.clone()),
            _ => {
                let list: Vec<&Body> = many.iter().map(|h| h.body.as_ref()).collect();
                let body = Arc::new(coreshape::breaking::allowed(|| Body::side_by_side(&list)));
                *whole = Some((many.iter().map(|h| h.body.clone()).collect(), body.clone()));
                Some(body)
            }
        },
    };
    Outcome { steps, body, bodies, failed, planes, holes: listed.holes, gears: listed.gears }
}

/// What a sketch hands to the features that use it.
#[derive(Clone)]
struct SketchOutput {
    frame: Frame,
    profiles: Arc<Vec<Profile>>,
    /// Faces are named by entity, which is unique across the sketch, so regions need no offset.
    by_entity: bool,
    /// The solved sketch, if it's a constrained one, for picking any of its regions.
    solved: Option<Arc<coreshape_sketch::Sketch>>,
    /// Chains of curves that close nothing, for a surface to sweep.
    open: Arc<Vec<Wire>>,
    /// Why it has no closed regions, when it has none. Such a sketch still builds, so that its points and lines can be
    /// named, and only what needs a region from it fails.
    no_regions: Option<(String, Vec<Fault>)>,
    /// The regions its curves make with the edges of the face it's on, if a feature picks any of those.
    imprint: Option<Arc<Imprinted>>,
    /// The same with the face as the feature that's being built finds it, if that one picks any of those.
    here: Option<Arc<Imprinted>>,
    /// The curves of the other sketches that cut the regions the feature being built picks from this one, if any do.
    beside: Option<Arc<Beside>>,
}

impl SketchOutput {
    /// Its closed regions, for a feature that needs one. With none, an error saying so, and why.
    fn closed(&self, id: FeatureId, what: &str) -> Result<Arc<Vec<Profile>>> {
        if self.profiles.is_empty() {
            let why = self.no_regions.as_ref().map_or("it has none", |(why, _)| why);
            note_faults(why, Some(id), self.no_regions.as_ref().map_or(&[], |(_, faults)| faults));
            return Err(Error::InvalidInput(format!("{what} needs a closed region, and the sketch f{} has none: {why}", id.0)));
        }
        Ok(self.profiles.clone())
    }
}

/// New sheets as what a feature made: a body for each connected piece of each, which a pattern can copy.
/// Why nothing at all came in from a file: what was wrong with each part, as far as a few go.
fn nothing_came_in(read: &coreshape::import::step::StepRead) -> Error {
    let notes = read.notes();
    let shown: Vec<&str> = notes.iter().take(5).map(String::as_str).collect();
    let more = if notes.len() > shown.len() { format!("; and {} more", notes.len() - shown.len()) } else { String::new() };
    let first = read.parts.iter().find_map(|p| p.as_ref().err().cloned());
    let why = format!("nothing in this file could be brought in: {}{more}", shown.join("; "));
    match first {
        Some(Error::Unsupported(_)) => Error::Unsupported(why),
        Some(Error::NearDegenerate(_)) => Error::NearDegenerate(why),
        _ => Error::InvalidInput(why),
    }
}

/// An imported file's parts, each use of each a body of its own where the file puts it.
fn placed_parts(import: Imported, notes: Vec<String>, tag: u32) -> Result<RunResult> {
    let names: Vec<Option<String>> = import.uses.iter().map(|(.., name)| name.clone()).collect();
    let copies: Vec<Option<CopyOf>> = import.uses.iter().map(|(_, part, at, _)| Some(CopyOf { body: part.clone(), at: *at })).collect();
    let solids: Vec<Body> = import
        .uses
        .iter()
        .map(|(k, part, at, _)| {
            let mut body = part.transformed(at);
            if *k > 0 {
                body.mark_copy(tag, *k);
            }
            body
        })
        .collect();
    let import = Some(Arc::new(import));
    // A file holding nothing but surfaces brings them in as they are, as there's nothing to merge them into.
    if solids.iter().all(|b| b.sheet) {
        return sheets(solids).map(|r| {
            // A sheet in pieces is several bodies, and then the names don't go one to one.
            let (names, copies) = if r.added.len() == names.len() { (names, copies) } else { (Vec::new(), Vec::new()) };
            RunResult { notes, names, copies, import, ..r }
        });
    }
    let solids = shared(solids);
    Ok(RunResult { added: solids.to_vec(), tools: Some((solids, Mode::NewBody)), notes, names, copies, import, ..RunResult::default() })
}

fn sheets(made: Vec<Body>) -> Result<RunResult> {
    if made.is_empty() {
        return Err(Error::InvalidInput("the sketch has no closed regions, and no open curves".into()));
    }
    let pieces = shared(made.iter().flat_map(Body::solids).collect());
    Ok(RunResult { added: pieces.to_vec(), tools: Some((pieces, Mode::NewBody)), ..RunResult::default() })
}

/// What regions and open curves made, each kept apart by its place in the sketch, as regions' faces are when they're not named
/// by entity. An open curve comes after every region.
fn named_by_region(closed: Vec<Body>, curves: Vec<Body>, by_entity: bool) -> Vec<Body> {
    let first_curve = closed.len() as u32;
    let closed = closed.into_iter().enumerate().map(|(k, b)| with_region(b, if by_entity { 0 } else { k as u32 }));
    let curves = curves.into_iter().enumerate().map(|(k, b)| with_region(b, if by_entity { 0 } else { first_curve + k as u32 }));
    closed.chain(curves).collect()
}

/// Refuses what was picked if it's all on sheets, which a feature needing a solid has nothing to do with. Picking everything
/// takes in sheets too, and simply leaves them out, as long as there's a solid among it.
/// The edges picked on a body that a blend can go on. A sheet's boundary edges have a face on one side only, so they don't count,
/// and a whole face or sheet can be picked, as long as there's an edge between two faces among them.
fn blendable(body: &Body, list: Vec<usize>, what: &str) -> Result<Vec<usize>> {
    if !body.sheet {
        return Ok(list);
    }
    let rim = body.boundary_edges();
    let left: Vec<usize> = list.into_iter().filter(|e| !rim.contains(e)).collect();
    if left.is_empty() {
        return Err(Error::InvalidInput(format!("{what} goes on an edge between two faces, and all it picks is on a sheet's boundary, where there's a face on one side only")));
    }
    Ok(left)
}

/// The bodies a feature that picks faces or edges works on: those it names, or whichever have what it picks, leaving out the
/// sheets if there's a solid among them.
fn reached(feature: &Feature, scope: &[(BodyId, Arc<Body>)], all: &[Held], picks: &[usize], size: impl Fn(&Body) -> usize) -> Vec<(BodyId, Arc<Body>)> {
    if !feature.scope.is_empty() || only_on_sheets(all, picks, size, "").is_err() {
        return scope.to_vec();
    }
    scope.iter().filter(|(_, b)| !b.sheet).cloned().collect()
}

fn no_shell() -> Error {
    Error::InvalidInput("a shell hollows a solid, and this is a sheet, which has no inside. To give a sheet walls of a thickness, thicken it".into())
}

fn only_on_sheets(all: &[Held], picks: &[usize], size: impl Fn(&Body) -> usize, what: &str) -> Result<()> {
    let mut first = 0;
    let mut on_sheet = None;
    for h in all {
        let n = size(&h.body);
        if picks.iter().any(|&p| p >= first && p < first + n) {
            if !h.body.sheet {
                return Ok(());
            }
            on_sheet = on_sheet.or(Some(h.id));
        }
        first += n;
    }
    match on_sheet {
        Some(id) => Err(Error::InvalidInput(format!("{what} needs a solid, and what it picks is on {}, which is a sheet", id.text()))),
        None => Ok(()),
    }
}

/// Chains of a sketch's curves that close nothing, each running the way its first curve does. A chain stops where curves
/// branch, so that each of its joins has just two faces.
fn open_chains(found: &coreshape_sketch::Arrangement) -> Vec<Wire> {
    use coreshape_sketch::{Seg as Piece, WhyIgnored};
    const JOIN: f64 = 1e-6;
    let close = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]) <= JOIN;
    let mut left: Vec<Piece> = found.ignored.iter().filter(|i| matches!(i.why, WhyIgnored::FreeEnd { .. })).flat_map(|i| i.pieces.iter().cloned()).collect();
    let everything = left.clone();
    let meeting = |p: [f64; 2]| everything.iter().filter(|s| close(s.start(), p) || close(s.end(), p)).count();
    let mut out = Vec::new();
    while !left.is_empty() {
        let mut chain = vec![left.remove(0)];
        loop {
            let end = chain[chain.len() - 1].end();
            if meeting(end) != 2 {
                break;
            }
            let Some(k) = left.iter().position(|s| close(s.start(), end) || close(s.end(), end)) else { break };
            let next = left.remove(k);
            chain.push(if close(next.start(), end) { next } else { next.reversed() });
        }
        loop {
            let start = chain[0].start();
            if meeting(start) != 2 {
                break;
            }
            let Some(k) = left.iter().position(|s| close(s.start(), start) || close(s.end(), start)) else { break };
            let next = left.remove(k);
            chain.insert(0, if close(next.end(), start) { next } else { next.reversed() });
        }
        out.push(wire_from_segs(&chain, false));
    }
    out
}

// ----- The document -----

/// Parameters and features. Everything saved is in here, and results are cached beside it.
#[derive(Clone, Default)]
pub struct Document {
    params: Watched<Vec<Parameter>>,
    features: Watched<Vec<Feature>>,
    /// The steps' keys, for as long as those two stay as they are: see `unchanged`.
    known: KnownKeys,
    /// What finding faces and edges takes, for the parts last asked about.
    parts: known_parts::KnownParts,
    next_id: u32,
    /// Whatever an app wants kept with the document. It changes nothing in the model.
    app: Option<Value>,
    cache: HashMap<FeatureId, Cached>,
    /// What deleted features built, latest last, for putting one back under its id: see `delete`.
    deleted: Vec<(FeatureId, Cached)>,
    /// Why features failed, each by its step's key and those of all the bodies there were, so that a failure that took long
    /// isn't worked out again until something it could depend on changes.
    failures: HashMap<FeatureId, (u64, String, Vec<SketchFault>, Option<Arc<QueryFault>>)>,
    /// The bodies side by side, as the last rebuild left them.
    whole: Whole,
    /// Saved imports the next rebuild can take in place of reading a file.
    offers: Vec<Arc<SavedImport>>,
    /// Saved steps that rebuilds can take in place of building them, each once.
    step_offers: Vec<Arc<SavedStep>>,
    /// Whether steps' keys are worked out for keeping them as bytes: see `keep_step_keys`.
    step_keys: bool,
    /// The features whose results are what the last rebuild that got to them left.
    standing: HashSet<FeatureId>,
    /// Results slow steps had before the ones they have now, in the order they were put away in: see `earlier`.
    earlier: Vec<earlier::Earlier>,
    /// How many bytes those may take, if it's been set.
    earlier_limit: Option<usize>,
    /// How many rebuilds there have been.
    turn: u64,
    /// Steps built ahead of their turn, which no rebuild has got to yet: see `ahead`.
    early: Vec<ahead::Early>,
}

/// How many deleted features' results are kept.
const KEEP_DELETED: usize = 8;

/// A sheet's thickness, bend radius (default the thickness) and k-factor (default 0.45), checked.
fn sheet_sizes(thickness: &Expr, bend_radius: Option<&Expr>, k_factor: Option<&Expr>, env: &Env) -> Result<(f64, f64, f64)> {
    let t = num(thickness, env)?;
    if !(t >= MIN_FEATURE) {
        return Err(Error::InvalidInput(format!("a sheet's thickness has to be more than 0, not {t}")));
    }
    let r = bend_radius.map_or(Ok(t), |e| num(e, env))?;
    if !(r >= MIN_FEATURE) {
        return Err(Error::InvalidInput(format!("a bend radius has to be more than 0, not {r}")));
    }
    let k = k_factor.map_or(Ok(0.45), |e| num(e, env))?;
    if !(0.0..=1.0).contains(&k) {
        return Err(Error::InvalidInput(format!("a k-factor is from 0 to 1, not {k}")));
    }
    Ok((t, r, k))
}

/// A sheet metal part's sizes and the defaults later features take, from the feature that made it.
#[derive(Clone, Copy, Debug)]
struct Sheet {
    t: f64,
    r: f64,
    k: f64,
    gap: f64,
    corner: Corner,
    feature: FeatureId,
}

/// The sizes and defaults a sheet metal feature sets, checked.
fn sheet_settings(op: &Op, feature: FeatureId, env: &Env) -> Result<Sheet> {
    let (Op::SheetMetal { thickness, bend_radius, k_factor, minimal_gap, corner, .. } | Op::Convert { thickness, bend_radius, k_factor, minimal_gap, corner, .. }) = op.plain() else {
        return Err(Error::InvalidInput("this isn't a sheet metal feature".into()));
    };
    let (t, r, k) = sheet_sizes(thickness, bend_radius.as_ref(), k_factor.as_ref(), env)?;
    let gap = minimal_gap.as_ref().map_or(Ok(t / 10.0), |e| num(e, env))?;
    if !(gap >= MIN_FEATURE) {
        return Err(Error::InvalidInput(format!("a minimal gap has to be more than 0, not {gap}")));
    }
    Ok(Sheet { t, r, k, gap, corner: *corner, feature })
}

/// Which fields a hem of each kind takes, as a reader and a rebuild both check.
fn check_hem_fields(kind: HemKind, length: bool, gap: bool, bend_radius: bool, degrees: bool) -> Result<()> {
    let name = kind.word();
    let (wants_length, takes_gap, takes_radius, takes_degrees) = match kind {
        HemKind::Straight => (true, true, false, false),
        HemKind::Rounded => (true, false, true, false),
        HemKind::Teardrop => (true, false, true, true),
        HemKind::Rolled => (false, false, true, true),
    };
    for (has, takes, field) in [(length, wants_length, "length"), (gap, takes_gap, "gap"), (bend_radius, takes_radius, "bend_radius"), (degrees, takes_degrees, "degrees")] {
        if has && !takes {
            return Err(Error::InvalidInput(format!("a {name} hem has no \"{field}\"")));
        }
    }
    if wants_length && !length {
        return Err(Error::InvalidInput(format!("a {name} hem needs a \"length\"")));
    }
    Ok(())
}

fn num(e: &Expr, env: &Env) -> Result<f64> {
    e.eval(env).map_err(Error::InvalidInput)
}

fn hash_text(seed: u64, text: &str) -> u64 {
    let mut h = seed ^ 0xcbf29ce484222325;
    for b in text.as_bytes() {
        h = (h ^ *b as u64).wrapping_mul(0x100000001b3);
    }
    h ^ (h >> 29)
}

fn valid_name(name: &str) -> bool {
    let mut chars = name.chars();
    chars.next().is_some_and(|c| c.is_alphabetic() || c == '_') && chars.all(|c| c.is_alphanumeric() || c == '_')
}

impl Document {
    pub fn new() -> Document {
        Document { next_id: 1, ..Document::default() }
    }

    pub fn parameters(&self) -> &[Parameter] {
        &self.params
    }

    pub fn features(&self) -> &[Feature] {
        &self.features
    }

    /// Every closed region a constrained sketch feature makes at its solved position, and the curves
    /// that make none. `Op::ConstrainedSketch` builds from the picked regions, or by default from every
    /// other level of nesting, and leaves the rest out without failing, so this is where to look.
    pub fn sketch_arrangement(&self, id: FeatureId) -> Result<coreshape_sketch::Arrangement> {
        let Some(Op::ConstrainedSketch { sketch, .. }) = self.feature(id).map(|f| &f.op) else {
            return Err(Error::InvalidInput(format!("f{} isn't a constrained sketch", id.0)));
        };
        let env = self.environment()?;
        let solved = self.as_last_placed(id, sketch).solve_with(&env).map_err(|e| unsolved(e, Some(id)))?;
        Ok(solved.sketch.arrangement())
    }

    /// A sketch with its projected entities where the last rebuild put them, if it got that far.
    fn as_last_placed(&self, id: FeatureId, sketch: &coreshape_sketch::Sketch) -> coreshape_sketch::Sketch {
        let mut out = sketch.clone();
        let last = self.cache.get(&id).and_then(|c| c.sketch.as_ref()).and_then(|s| s.solved.clone());
        if let Some(last) = last {
            for e in sketch.projected() {
                if let Some(there) = last.entity(e.id).filter(|t| t.projection.as_ref().is_some_and(|p| p.placed)) {
                    let _ = out.place_projected(e.id, there.geometry.clone());
                }
            }
        }
        out
    }

    /// Whether a sketch has a projected entity that no rebuild has put anywhere yet. The next one that gets to it does, and
    /// that's where it stays as the sketch was drawn, so what the document is then depends on when it's rebuilt.
    pub fn has_unplaced(&self) -> bool {
        self.features.iter().any(|f| matches!(&f.op, Op::ConstrainedSketch { sketch, .. } if unplaced(sketch)))
    }

    /// Gives a feature's projected entities that have no place yet the one they have now, for the sketch to keep as the one it
    /// was drawn with. One that can't be placed is for its build to complain of.
    fn place_at_first(&mut self, i: usize, env: &Env, held: &[Held]) {
        let Op::ConstrainedSketch { plane, sketch } = &self.features[i].op else { return };
        if !unplaced(sketch) {
            return;
        }
        let placed = Looker::new(self, env, held).placement(plane).and_then(|frame| placed_sketch(self, sketch, &frame, held, env));
        forget_fault();
        let Ok(placed) = placed else { return };
        if let Op::ConstrainedSketch { sketch, .. } = &mut self.features[i].op {
            let new: Vec<_> = sketch.projected().filter(|e| e.projection.as_ref().is_some_and(|p| !p.placed)).map(|e| e.id).collect();
            for id in new {
                if let Some(there) = placed.entity(id) {
                    let _ = sketch.place_projected(id, there.geometry.clone());
                }
            }
        }
    }

    /// A sketch with its projected entities put where the parts put them now, as the sketch tools need it to solve: on
    /// `plane`, and at `position` in the history, which is where the sketch is or will go. The parts are those the
    /// features before that position make.
    pub fn sketch_in_context(&mut self, sketch: &coreshape_sketch::Sketch, plane: &Placement, position: usize) -> Result<coreshape_sketch::Sketch> {
        let (env, held) = self.context_at(position)?;
        let frame = Looker::new(self, &env, &held).placement(plane)?;
        placed_sketch(self, sketch, &frame, &held, &env)
    }

    /// What there is at a position in the history: the parameters, and the parts the features before it make.
    fn context_at(&mut self, position: usize) -> Result<(Env, Vec<Held>)> {
        let env = self.environment()?;
        let held: Vec<Held> = if position == 0 {
            Vec::new()
        } else {
            let o = self.rebuild(Some(position - 1));
            o.bodies.iter().map(|b| Held { id: b.id, body: b.body.clone(), key: Key::default(), name: b.name.clone(), copy_of: b.copy_of.clone() }).collect()
        };
        Ok((env, held))
    }

    /// Where a plane feature's plane is, or a sketch's, as the last rebuild that reached it left it.
    pub fn frame_of(&self, id: FeatureId) -> Option<Frame> {
        let c = self.cache.get(&id)?;
        c.plane.or_else(|| c.sketch.as_ref().map(|s| s.frame))
    }

    /// A plane feature's plane, for what names it.
    fn plane_output(&self, id: FeatureId) -> Result<Frame> {
        if self.feature(id).is_some_and(|f| f.suppressed) {
            return Err(Error::InvalidInput(format!("plane f{} is suppressed", id.0)));
        }
        self.cache.get(&id).and_then(|c| c.plane).ok_or_else(|| Error::InvalidInput(format!("plane f{} did not build", id.0)))
    }

    /// What a sketch hands on, for what uses it.
    fn sketch_output(&self, id: FeatureId) -> Result<SketchOutput> {
        if self.feature(id).is_some_and(|f| f.suppressed) {
            return Err(Error::InvalidInput(format!("its sketch f{} is suppressed", id.0)));
        }
        self.cache.get(&id).and_then(|c| c.sketch.clone()).ok_or_else(|| Error::InvalidInput(format!("its sketch f{} did not build", id.0)))
    }

    /// A constrained sketch as solved, with its frame, for picking its points and lines.
    fn solved_sketch(&self, id: FeatureId) -> Result<(Frame, Arc<coreshape_sketch::Sketch>)> {
        let out = self.sketch_output(id)?;
        let solved = out.solved.ok_or_else(|| Error::InvalidInput(format!("points and curves are picked from a constrained sketch, and f{} is a sketch of shapes", id.0)))?;
        Ok((out.frame, solved))
    }

    /// Where everything a feature places things by now is, as text for its key, so that it's rebuilt when any of it moves.
    fn resolved_refs(&self, op: &Op, env: &Env, held: &[Held]) -> Result<String> {
        let geo = op.geo();
        if geo.is_empty() {
            return Ok(String::new());
        }
        let look = Looker::new(self, env, held);
        let mut out = String::new();
        for g in geo {
            let text = match g {
                Geo::Place(p) => format!("{:?}", look.placement(p)?),
                Geo::Plane(p) => format!("{:?}", look.plane(p)?),
                Geo::Line(l) => format!("{:?}", look.line(l)?),
                Geo::Point(p) => format!("{:?}", look.point(p)?),
                Geo::Def(d, flip) => format!("{:?}", look.def(d, flip)?),
            };
            out.push(' ');
            out.push_str(&text);
        }
        Ok(out)
    }

    pub fn feature(&self, id: FeatureId) -> Option<&Feature> {
        self.features.iter().find(|f| f.id == id)
    }

    fn position(&self, id: FeatureId) -> Result<usize> {
        self.features
            .iter()
            .position(|f| f.id == id)
            .ok_or_else(|| Error::InvalidInput(format!("there is no feature f{}", id.0)))
    }

    // ----- Parameters -----

    /// Sets a parameter, creating it if it doesn't exist. The value is a number or an
    /// expression over other parameters. Refused if it would make a cycle.
    pub fn set_parameter(&mut self, name: &str, value: impl Into<Expr>) -> Result<()> {
        if !valid_name(name) {
            return Err(Error::InvalidInput(format!("\"{name}\" can't be a parameter name: use letters, digits and _")));
        }
        let value = value.into();
        let previous = self.params.clone();
        match self.params.iter_mut().find(|p| p.name == name) {
            Some(p) => p.value = value,
            None => self.params.push(Parameter { name: name.to_string(), value }),
        }
        if let Err(e) = self.environment() {
            self.params = previous;
            return Err(e);
        }
        Ok(())
    }

    /// Creates or changes several parameters at once, all or none. They can use each other, in any order.
    pub fn set_parameters(&mut self, values: Vec<(String, Expr)>) -> Result<()> {
        let previous = self.params.clone();
        for (name, value) in values {
            if !valid_name(&name) {
                self.params = previous;
                return Err(Error::InvalidInput(format!("\"{name}\" can't be a parameter name: use letters, digits and _")));
            }
            match self.params.iter_mut().find(|p| p.name == name) {
                Some(p) => p.value = value,
                None => self.params.push(Parameter { name, value }),
            }
        }
        if let Err(e) = self.environment() {
            self.params = previous;
            return Err(e);
        }
        Ok(())
    }

    /// Whether a feature uses a sketch's open curves, as a rib, a sweep along them or a thin extrude does.
    pub fn open_curves_used(&self, sketch: FeatureId) -> bool {
        self.features.iter().any(|f| !f.suppressed && f.op.uses_open_curves_of(sketch))
    }

    /// Removes a parameter. Refused while another parameter uses it.
    pub fn remove_parameter(&mut self, name: &str) -> Result<()> {
        let at = self
            .params
            .iter()
            .position(|p| p.name == name)
            .ok_or_else(|| Error::InvalidInput(format!("there is no parameter named \"{name}\"")))?;
        if let Some(user) = self.params.iter().find(|p| p.name != name && p.value.names().iter().any(|n| n == name)) {
            return Err(Error::InvalidInput(format!("parameter \"{}\" uses \"{name}\"", user.name)));
        }
        if let Some(f) = self.features.iter().find(|f| f.op.exprs().iter().any(|e| e.names().iter().any(|n| n == name))) {
            return Err(Error::InvalidInput(format!("feature f{} ({}) uses \"{name}\"", f.id.0, f.name)));
        }
        self.params.remove(at);
        Ok(())
    }

    /// Every parameter's value, resolving references in dependency order.
    /// Where a point a feature could name is, on the model as it stands: a place, a sketch's point or a part's corner,
    /// for what isn't in the history, such as a drawing's dimension. It rebuilds first, which costs nothing if nothing
    /// has changed.
    pub fn locate_point(&mut self, r: &PointRef) -> Result<Vec3> {
        let outcome = self.rebuild(None);
        let held: Vec<Held> = outcome.bodies.iter().map(|b| Held { id: b.id, body: b.body.clone(), key: Key::default(), name: b.name.clone(), copy_of: b.copy_of.clone() }).collect();
        let env = self.environment()?;
        Looker::new(self, &env, &held).point(r)
    }

    pub fn environment(&self) -> Result<Env> {
        let mut env = Env::new();
        let mut remaining: Vec<&Parameter> = self.params.iter().collect();
        while !remaining.is_empty() {
            let before = remaining.len();
            let mut next = Vec::new();
            for p in remaining {
                let ready = p
                    .value
                    .names()
                    .iter()
                    .all(|n| env.contains_key(n) || (n == "pi" && !self.params.iter().any(|q| q.name == "pi")));
                if ready {
                    env.insert(p.name.clone(), num(&p.value, &env)?);
                } else {
                    next.push(p);
                }
            }
            if next.len() == before {
                let p = next[0];
                let unknown = p.value.names().into_iter().find(|n| n != "pi" && !self.params.iter().any(|q| &q.name == n));
                return Err(Error::InvalidInput(match unknown {
                    Some(n) => format!("parameter \"{}\" refers to \"{n}\", which doesn't exist", p.name),
                    None => format!("parameter \"{}\" is part of a cycle", p.name),
                }));
            }
            remaining = next;
        }
        Ok(env)
    }

    // ----- Features -----

    /// Adds a feature at the end of the history and returns its id. The feature must refer
    /// only to features that already exist.
    pub fn add(&mut self, op: Op) -> Result<FeatureId> {
        self.insert(op, None, self.features.len())
    }

    /// Adds a feature with a chosen name, at a position in the history.
    pub fn insert(&mut self, op: Op, name: Option<String>, at: usize) -> Result<FeatureId> {
        self.insert_as(op, name, at, None)
    }

    /// Adds a feature as `insert` does, and with `id`, under that id: for putting back a deleted feature as it was, as an
    /// undo does, so that whatever names it still does. Refused if a feature has that id. What the feature built when it
    /// was deleted comes back with it if its inputs are the same: see `delete`.
    pub fn insert_as(&mut self, op: Op, name: Option<String>, at: usize, id: Option<FeatureId>) -> Result<FeatureId> {
        if let Some(id) = id {
            if id.0 == 0 {
                return Err(Error::InvalidInput("a feature's id is from 1 up".into()));
            }
            if self.features.iter().any(|f| f.id == id) {
                return Err(Error::InvalidInput(format!("there's already a feature with the id {}, f{}", id.0, id.0)));
            }
        }
        let at = at.min(self.features.len());
        for r in op.references() {
            match self.features[..at].iter().find(|f| f.id == r) {
                Some(_) => {}
                None => return Err(Error::InvalidInput(format!("this feature refers to f{}, which doesn't come before it", r.0))),
            }
        }
        Self::check_sketch_refs(&op, &self.features[..at])?;
        let id = id.unwrap_or(FeatureId(self.next_id));
        self.next_id = self.next_id.max(id.0 + 1);
        let name = name.unwrap_or_else(|| {
            let label = op.label();
            let n = self.features.iter().filter(|f| f.op.label() == label).count();
            format!("{label} {}", n + 1)
        });
        let mut op = op;
        if let Op::Hole { at, numbers, .. } = &mut op {
            *numbers = HoleNumbers { given: false, ..std::mem::take(numbers) }.plainly(at);
        }
        self.features.insert(at, Feature { id, name, suppressed: false, scope: Vec::new(), app: None, op });
        Ok(id)
    }

    /// Chooses the bodies a feature acts on. Empty means all of them.
    pub fn set_scope(&mut self, id: FeatureId, scope: Vec<BodyId>) -> Result<()> {
        let at = self.position(id)?;
        if !scope.is_empty() && self.features[at].op.is_reference() {
            return Err(Error::InvalidInput(format!("a {} doesn't act on a body", self.features[at].op.label().to_lowercase())));
        }
        for b in &scope {
            if !self.features[..at].iter().any(|f| f.id == b.feature) {
                return Err(Error::InvalidInput(format!("this feature acts on body {}, whose feature doesn't come before it", b.text())));
            }
        }
        self.features[at].scope = scope;
        Ok(())
    }

    /// Keeps something for an app with a feature, or with the document if no feature is given. It changes nothing in the model.
    pub fn set_app(&mut self, id: Option<FeatureId>, app: Option<Value>) -> Result<()> {
        match id {
            Some(id) => {
                let at = self.position(id)?;
                self.features[at].app = app;
            }
            None => self.app = app,
        }
        Ok(())
    }

    /// What an app has kept with the document.
    pub fn app(&self) -> Option<&Value> {
        self.app.as_ref()
    }

    /// Adds a feature, panicking on a bad reference. For models written in code, where a
    /// bad reference is a programming error.
    pub fn with(&mut self, op: Op) -> FeatureId {
        self.add(op).expect("feature references must already exist")
    }

    fn check_sketch_refs(op: &Op, before: &[Feature]) -> Result<()> {
        let list: Vec<FeatureId> = match op.plain() {
            Op::Extrude { sketch, regions, .. } => sketch.iter().copied().chain(regions.iter().map(|r| r.sketch)).collect(),
            Op::Revolve { sketch, regions, .. } | Op::Helix { sketch, regions, .. } | Op::Fill { sketch, regions } | Op::SheetMetal { sketch, regions, .. } => {
                std::iter::once(*sketch).chain(regions.iter().map(|r| r.sketch)).collect()
            }
            Op::Sweep { sketch, path, regions, .. } => std::iter::once(*sketch).chain(regions.iter().map(|r| r.sketch)).chain(path.sketches()).collect(),
            Op::Trim { tool: TrimTool::Sketch(sketch), .. }
            | Op::Tab { sketch }
            | Op::Bend { sketch, .. }
            | Op::Rip { sketch, .. } => vec![*sketch],
            Op::Loft { sections, shape, .. } => sections.iter().filter_map(|s| s.sketch).chain(shape.guides.iter().copied()).collect(),
            _ => Vec::new(),
        };
        for sketch in &list {
            if let Some(f) = before.iter().find(|f| f.id == *sketch) {
                if !f.op.is_sketch() {
                    return Err(Error::InvalidInput(format!("f{} is a {}, not a sketch", sketch.0, f.op.kind())));
                }
            }
        }
        op.check_sketches_beside(before)?;
        let (mut planes, mut sketches) = (Vec::new(), Vec::new());
        if let Op::ConstrainedSketch { sketch, .. } = op {
            for e in sketch.projected() {
                if let Some(Ok(ProjectFrom::Sketch(id, _))) = e.projection.as_ref().map(|p| read_projection(&p.from)) {
                    sketches.push(id);
                }
            }
        }
        for g in op.geo() {
            g.planes(&mut planes);
            g.sketches(&mut sketches);
        }
        for id in planes {
            if let Some(f) = before.iter().find(|f| f.id == id) {
                if !matches!(f.op, Op::Plane { .. }) {
                    return Err(Error::InvalidInput(format!("f{} is a {}, not a plane", id.0, f.op.kind())));
                }
            }
        }
        for id in sketches {
            if let Some(f) = before.iter().find(|f| f.id == id) {
                if !matches!(f.op, Op::ConstrainedSketch { .. }) {
                    return Err(Error::InvalidInput(format!("points and curves are picked from a constrained sketch, and f{} is a {}", id.0, f.op.kind())));
                }
            }
        }
        Ok(())
    }

    /// The sheet metal feature that made a part, the first if several did, with its sizes and defaults.
    fn sheet_of(&self, body: &Body, env: &Env) -> Result<Sheet> {
        let mut first: Option<usize> = None;
        for face in &body.faces {
            if let Some(at) = self.features.iter().position(|f| f.id.0 == face.tag.feature && matches!(f.op.plain(), Op::SheetMetal { .. } | Op::Convert { .. })) {
                first = Some(first.map_or(at, |was| was.min(at)));
            }
        }
        let feature = &self.features[first.ok_or_else(|| Error::InvalidInput("this part isn't sheet metal: no sheet metal feature made it".into()))?];
        sheet_settings(&feature.op, feature.id, env)
    }

    /// A sheet metal part laid out flat, as `outcome` has it: the one named, or the only sheet metal part there is.
    /// It's unfolded from the first wall's face on the sketch's side, which stays where it is.
    pub fn flat_pattern(&self, outcome: &Outcome, body: Option<BodyId>) -> Result<FlatPattern> {
        let env = self.environment()?;
        let named = match body {
            Some(id) => outcome.find_body(id).ok_or_else(|| Error::InvalidInput(format!("there's no body {}", id.text())))?,
            None => {
                let sheet: Vec<&NamedBody> = outcome.bodies.iter().filter(|b| self.sheet_of(&b.body, &env).is_ok()).collect();
                match sheet.as_slice() {
                    [only] => *only,
                    [] => return Err(Error::InvalidInput("there's no sheet metal part to lay flat".into())),
                    many => {
                        let names: Vec<String> = many.iter().map(|b| b.id.text()).collect();
                        return Err(Error::InvalidInput(format!("there are several sheet metal parts, so say which: {}", names.join(", "))));
                    }
                }
            }
        };
        let Sheet { t, k, feature: id, .. } = self.sheet_of(&named.body, &env)?;
        let seed = self.flat_start(&named.body, id, &env)?;
        let bend = self.bends_of(&named.body, k, &env)?;
        sheet_flat::flat_pattern(&named.body, seed, t, k, &bend, id.0)
    }

    /// Replaces what a feature does, keeping its id, name and position.
    pub fn edit(&mut self, id: FeatureId, op: Op) -> Result<()> {
        let at = self.position(id)?;
        for r in op.references() {
            if !self.features[..at].iter().any(|f| f.id == r) {
                return Err(Error::InvalidInput(format!("this feature refers to f{}, which doesn't come before it", r.0)));
            }
        }
        Self::check_sketch_refs(&op, &self.features[..at])?;
        let mut op = op;
        // Holes that stay keep their numbers, which their faces are named by.
        if let (Op::Hole { at: was, numbers: had, .. }, Op::Hole { at: is, numbers, .. }) = (&self.features[at].op, &mut op) {
            *numbers = HoleNumbers::carried((was, had), (is, numbers))?;
        }
        self.features[at].op = op;
        Ok(())
    }

    pub fn rename(&mut self, id: FeatureId, name: &str) -> Result<()> {
        let at = self.position(id)?;
        self.features[at].name = name.to_string();
        Ok(())
    }

    /// Turns a feature off or on. A feature that needs a suppressed sketch fails with a
    /// clear message when rebuilt; other features simply carry on from the previous body.
    pub fn suppress(&mut self, id: FeatureId, suppressed: bool) -> Result<()> {
        let at = self.position(id)?;
        self.features[at].suppressed = suppressed;
        Ok(())
    }

    /// Features that refer to this one.
    pub fn dependents(&self, id: FeatureId) -> Vec<FeatureId> {
        self.features.iter().filter(|f| f.references().contains(&id)).map(|f| f.id).collect()
    }

    /// Deletes a feature. Refused while others refer to it.
    pub fn delete(&mut self, id: FeatureId) -> Result<()> {
        let at = self.position(id)?;
        let users = self.dependents(id);
        if !users.is_empty() {
            let names: Vec<String> = users.iter().map(|u| format!("f{}", u.0)).collect();
            return Err(Error::InvalidInput(format!(
                "f{} can't be deleted while {} refer to it",
                id.0,
                names.join(", ")
            )));
        }
        self.features.remove(at);
        self.failures.remove(&id);
        self.earlier.retain(|e| !e.is_of(id));
        // What it built is kept for a while, so that putting it back under its id, as an undo does, needn't build it again.
        if let Some(built) = self.cache.remove(&id) {
            self.deleted.retain(|(d, _)| *d != id);
            self.deleted.push((id, built));
            if self.deleted.len() > KEEP_DELETED {
                self.deleted.remove(0);
            }
        }
        Ok(())
    }

    /// Takes over what `old` built for the features this document has too, with the same ids and the same inputs of their
    /// own, so that opening a document in place of another, or of itself, builds only what differs, and a deleted feature
    /// that's back comes back as it was. If any of it is the same, `old` was this document in another state, and slow results
    /// of features that differ are kept for a while too, in case it goes back to that one. What else `old` built is let go of
    /// here, before anything is built. A rebuild still checks each result's key, which covers everything it depends on.
    pub fn keep_built_from(&mut self, old: Document) {
        self.earlier_limit = self.earlier_limit.or(old.earlier_limit);
        let Ok(env) = self.environment() else { return };
        let own: HashMap<FeatureId, u64> = self.features.iter().filter_map(|f| Self::own_text(f, &env).ok().map(|t| (f.id, hash_text(7, &t)))).collect();
        let Document { cache, deleted, earlier, turn, .. } = old;
        let (mut related, mut rest) = (false, Vec::new());
        for (id, built) in cache.into_iter().chain(deleted) {
            if own.get(&id) == Some(&built.own) && !self.cache.contains_key(&id) {
                self.cache.insert(id, built);
                related = true;
            } else {
                rest.push((id, built));
            }
        }
        if related {
            self.take_over(earlier, rest, turn);
        }
    }

    /// Lets the next rebuild take a saved import in place of reading the file, for a feature with the same id, the same text
    /// and the same mode. It's let go of after that rebuild, used or not.
    pub fn offer_import(&mut self, saved: Arc<SavedImport>) {
        self.offers.push(saved);
    }

    /// Each STEP import that's built as it is now, and where its parts came from.
    pub fn import_sources(&self) -> Vec<(FeatureId, ImportSource)> {
        let built = self.features.iter().filter(|f| matches!(f.op, Op::ImportStep { .. } | Op::ImportStepParts { .. }));
        built
            .filter_map(|f| match self.imported(f.id) {
                Ok((_, import, _)) => Some((f.id, if import.facts.is_some() { ImportSource::Saved } else { ImportSource::Built })),
                Err(_) if self.current(f).is_none() => None,
                Err(SavedError::NotSaveable(why)) => Some((f.id, ImportSource::NotSaveable(why))),
                Err(_) => None,
            })
            .collect()
    }

    /// What a feature built, if it's for the feature as it is now.
    fn current(&self, f: &Feature) -> Option<&Cached> {
        let own = Self::own_text(f, &self.environment().ok()?).ok()?;
        self.cache.get(&f.id).filter(|c| c.own == hash_text(7, &own) && !f.suppressed)
    }

    /// What a feature built, if it's for the feature as it is now, and the last rebuild got to it.
    fn standing(&self, f: &Feature, env: &Env) -> Option<&Cached> {
        let own = Self::own_text(f, env).ok()?;
        self.cache.get(&f.id).filter(|c| self.standing.contains(&f.id) && c.own == hash_text(7, &own) && !f.suppressed)
    }

    fn imported(&self, id: FeatureId) -> std::result::Result<(&FileText, &Imported, &Cached), SavedError> {
        let no = |why: &str| Err(SavedError::NotSaveable(why.to_string()));
        let Some(f) = self.feature(id) else { return no("there's no such feature") };
        let text = match &f.op {
            Op::ImportStep { text, mode: Mode::NewBody } => text,
            Op::ImportStep { .. } | Op::ImportStepParts { .. } => return no("only an import whose parts are each a body of their own can be saved so far"),
            _ => return no("this feature isn't an import"),
        };
        match self.current(f) {
            None => no("it isn't built"),
            Some(c) => c.import.as_ref().map_or_else(|| no("it isn't built"), |i| Ok((text, i, c))),
        }
    }

    /// What a built import has to be saved from, with what's known of each part from `part`: its measurements, or why it
    /// can't be saved, and a mesh for showing it if there is one.
    pub fn import_to_save(&self, id: FeatureId, part: &dyn Fn(&Arc<Body>) -> std::result::Result<coreshape::saved::Part, SavedError>) -> std::result::Result<SavedImport, SavedError> {
        let (text, import, built) = self.imported(id)?;
        let mut place: HashMap<usize, usize> = HashMap::new();
        let header = coreshape::saved::Header { sha256: text.sha256().to_string(), feature: id.0, mode: 0 };
        let mut out = SavedImport { header, parts: Vec::new(), uses: Vec::new(), notes: built.notes.clone() };
        for (index, body, at, name) in &import.uses {
            let k = match place.get(&(Arc::as_ptr(body) as usize)) {
                Some(k) => *k,
                None => {
                    out.parts.push(part(body)?);
                    place.insert(Arc::as_ptr(body) as usize, out.parts.len() - 1);
                    out.parts.len() - 1
                }
            };
            out.uses.push(coreshape::saved::Use { index: *index, part: k, at: *at, name: name.clone() });
        }
        Ok(out)
    }

    /// The parts that came from saved imports, with their measurements, so they needn't be measured again.
    pub fn saved_facts(&self) -> impl Iterator<Item = &(Arc<Body>, coreshape::saved::Facts)> {
        self.cache.values().filter_map(|c| c.import.as_ref()?.facts.as_ref()).flatten()
    }

    /// What a feature's key takes from the feature itself: what it is, with every expression's value, and the bodies it's on.
    fn own_text(feature: &Feature, env: &Env) -> Result<String> {
        Ok(format!("{} on {:?}", Self::signature(&feature.op, env)?, feature.scope))
    }

    /// Moves a feature to a position in the history. Refused if that would put it before
    /// something it refers to, or after something that refers to it.
    pub fn reorder(&mut self, id: FeatureId, to: usize) -> Result<()> {
        let from = self.position(id)?;
        let to = to.min(self.features.len() - 1);
        let mut moved = self.features.clone();
        let f = moved.remove(from);
        moved.insert(to, f);
        for (i, f) in moved.iter().enumerate() {
            for r in f.references() {
                if !moved[..i].iter().any(|g| g.id == r) {
                    return Err(Error::InvalidInput(format!(
                        "moving f{} there would put f{} before f{}, which it refers to",
                        id.0, f.id.0, r.0
                    )));
                }
            }
        }
        self.features = moved;
        Ok(())
    }

    // ----- Rebuilding -----

    /// Rebuilds through the feature at index `upto` (all of them when `None`), reusing every
    /// step whose inputs did not change. A failed feature keeps the last good body available
    /// and blocks the features after it.
    ///
    /// Inside `coreshape::breaking::watched` it can be broken off, and then gives nothing. Everything that was finished by
    /// then is kept for the next rebuild, nothing half done is, and no feature counts as failed for it.
    pub fn rebuild(&mut self, upto: Option<usize>) -> Outcome {
        // What's built never depends on how it's measured afterwards.
        coreshape::measured(coreshape::Measuring::AsBefore, || self.rebuild_steps(upto))
    }

    fn rebuild_steps(&mut self, upto: Option<usize>) -> Outcome {
        let n = self.features.len();
        let last = upto.map_or(n, |u| (u + 1).min(n));
        let mut steps: Vec<Step> = Vec::with_capacity(n);
        let mut held: Vec<Held> = Vec::new();
        let mut failed: Option<usize> = None;
        let mut planes: Vec<PlaneAt> = Vec::new();
        let mut listed = Listed::default();

        let env = match self.environment() {
            Ok(env) => env,
            Err(e) => {
                let why = e.to_string();
                for f in self.features.iter() {
                    steps.push(Step { id: f.id, name: f.name.clone(), kind: f.op.kind(), state: StepState::Blocked, notes: Vec::new(), faults: Vec::new(), query_fault: None });
                }
                if let Some(first) = steps.first_mut() {
                    first.state = StepState::Failed(why);
                    failed = Some(0);
                }
                return finished(steps, &held, failed, Vec::new(), Listed::default(), &mut self.whole);
            }
        };

        // Each feature's key, for what depends on it.
        let mut keys: HashMap<FeatureId, Key> = HashMap::new();
        // And all of them together, in order, for a step that was built ahead of its turn.
        let mut before = 0;
        // The first step from which it's worth building some ahead, if it still is.
        let mut ahead_from = 0;
        let mut pool = coreshape::streams::Pool::default();
        let strong_wanted = self.step_keys || !self.step_offers.is_empty();
        self.turn += 1;
        self.known.check((self.params.state(), self.features.state()));
        // How many steps have a key so far.
        let mut keyed_so_far = 0;
        for i in 0..n {
            if let Some((keyed, c)) = Some(i).filter(|i| *i < last && failed.is_none()).and_then(|i| self.known_step(i, keyed_so_far, strong_wanted)) {
                let f = &self.features[i];
                keys.insert(f.id, keyed);
                before = ahead::after(before, keyed.short);
                keyed_so_far += 1;
                hand_on(c, &f.op, f.id, keyed, &mut held, &mut planes, &mut listed);
                steps.push(Step { id: f.id, name: f.name.clone(), kind: f.op.kind(), state: StepState::Reused, notes: c.notes.clone(), faults: Vec::new(), query_fault: None });
                continue;
            }
            if i < last && failed.is_none() && !self.features[i].suppressed {
                self.place_at_first(i, &env, &held);
            }
            let feature = self.features[i].clone();
            let kind = feature.op.kind();
            forget_fault();
            let step = |state: StepState| {
                let query_fault = match &state {
                    StepState::Failed(why) => fault_of(why),
                    _ => None,
                };
                Step { id: feature.id, name: feature.name.clone(), kind, state, notes: Vec::new(), faults: Vec::new(), query_fault }
            };
            if i >= last {
                steps.push(step(StepState::RolledBack));
                continue;
            }
            if feature.suppressed {
                steps.push(step(StepState::Suppressed));
                continue;
            }
            if failed.is_some() {
                steps.push(step(StepState::Blocked));
                continue;
            }
            trace::feature(feature.id.0);
            faults::forget_faults();
            // A failure, with what's at fault in a sketch, which is this feature if nothing says otherwise.
            let failure = |why: String| {
                let faults = faults::faults_of(&why, &feature);
                Step { faults, ..step(StepState::Failed(why)) }
            };
            let head = match self.head_of(&feature, &env, &held, &keys) {
                Ok(head) => head,
                Err(why) => {
                    failed = Some(i);
                    steps.push(failure(why));
                    continue;
                }
            };
            let parts = head.parts(&feature);
            let key = parts.short();
            let mut cached = self.cache.get(&feature.id).filter(|c| c.key == key).cloned();
            // What it built when it was deleted is taken up if it's for the same key, and otherwise it never will be.
            if let Some(k) = self.deleted.iter().position(|(d, _)| *d == feature.id) {
                let (_, built) = self.deleted.remove(k);
                if cached.is_none() && built.key == key {
                    self.take_up(feature.id, built.clone());
                    cached = Some(built);
                }
            }
            if cached.is_none() {
                cached = self.bring_back(feature.id, key);
            }
            // It takes the SHA-256 of an import's whole text, so it's only worked out if it's wanted, and what's built already
            // keeps its own. When it's wanted, all the steps before have theirs by now, those built before that too.
            let strong = cached.as_ref().and_then(|c| c.strong).or_else(|| strong_wanted.then(|| parts.strong()));
            if let (Some(c), Some(strong)) = (self.cache.get_mut(&feature.id).filter(|_| cached.is_some()), strong) {
                c.strong = Some(strong);
            }
            if let (None, Some(strong)) = (&cached, &strong) {
                if let Some(c) = self.take_offered(feature.id, strong, &mut pool) {
                    let c = Cached { key, own: head.own_hash, ..c };
                    self.failures.remove(&feature.id);
                    self.take_up(feature.id, c.clone());
                    cached = Some(c);
                }
            }
            let keyed = Key { short: key, strong: strong.unwrap_or_default() };
            self.known.keep(keyed_so_far, feature.id, keyed);
            keyed_so_far += 1;
            if let Some(c) = cached {
                keys.insert(feature.id, keyed);
                before = ahead::after(before, key);
                hand_on(&c, &feature.op, feature.id, keyed, &mut held, &mut planes, &mut listed);
                steps.push(Step { notes: c.notes.clone(), ..step(StepState::Reused) });
                continue;
            }
            let failure_key = head.failure_key(key, &held);
            if let Some((_, why, faults, query_fault)) = self.failures.get(&feature.id).filter(|f| f.0 == failure_key) {
                failed = Some(i);
                steps.push(Step { faults: faults.clone(), query_fault: query_fault.clone(), ..step(StepState::Failed(why.clone())) });
                continue;
            }
            let mut early = self.take_early(feature.id, key, before);
            if early.is_none() && i >= ahead_from {
                ahead_from = self.work_ahead(i, last, &env, &held, &keys, &listed, before);
                early = self.take_early(feature.id, key, before);
            }
            let (ran, ms) = match early {
                Some(early) => (early.ran, early.ms),
                None => {
                    coreshape::progress::feature(Some(feature.id.0));
                    coreshape::progress::report("rebuild", i, last);
                    let start = saved_steps::now();
                    // Only here can it be broken off, where nothing has been changed for this feature yet.
                    let ran = coreshape::breaking::allowed(|| self.run(&feature, &env, &head.scope, &held, &listed));
                    coreshape::progress::feature(None);
                    let ran = ran.map_err(|e| {
                        let Step { faults, query_fault, .. } = failure(e.to_string());
                        ahead::Refused { why: e.to_string(), faults, query_fault }
                    });
                    (ran, saved_steps::since(start))
                }
            };
            match ran {
                Ok(mut result) => {
                    keys.insert(feature.id, keyed);
                    before = ahead::after(before, key);
                    self.failures.remove(&feature.id);
                    let nothing = did_nothing(&feature.op, feature.id, &held, &result);
                    result.notes.extend(nothing);
                    result.notes.extend(went_past(&feature, &held, &result));
                    if result.sketch.is_none() {
                        take_result(&mut held, feature.id, keyed, &result.changed, &result.added, &result.names, &result.copies);
                    }
                    if let Some(frame) = result.plane {
                        planes.push(PlaneAt { id: feature.id, frame });
                    }
                    listed.take(&result.listed_gone, &result.listed);
                    let notes = result.notes.clone();
                    self.take_up(
                        feature.id,
                        result.kept(key, strong, head.own_hash, ms),
                    );
                    steps.push(Step { notes, ..step(StepState::Rebuilt) });
                }
                // The previous result stays cached under its own key, so going back to the
                // earlier inputs reuses it.
                Err(ahead::Refused { why, faults, query_fault }) => {
                    failed = Some(i);
                    // An import can be offered what it needs by the next time.
                    if !matches!(feature.op.plain(), Op::ImportStep { .. } | Op::ImportStepParts { .. }) {
                        self.failures.insert(feature.id, (failure_key, why.clone(), faults.clone(), query_fault.clone()));
                    }
                    steps.push(Step { faults, query_fault, ..step(StepState::Failed(why)) });
                }
            }
        }
        coreshape::progress::report("rebuild", last, last);
        // Offers of imports are for this rebuild, and hold on to every part of a file.
        self.offers.clear();
        // What was built ahead and is still there was for something else. After a failure it can be for the steps past it.
        if failed.is_none() {
            self.early = Vec::new();
        }
        for s in &steps {
            if last == n && matches!(s.state, StepState::Rebuilt | StepState::Reused) {
                self.cache.entry(s.id).and_modify(|c| c.whole = true);
            }
            match s.state {
                StepState::Rebuilt | StepState::Reused => self.standing.insert(s.id),
                // Not got to this time, so nothing has changed about it.
                StepState::RolledBack => false,
                StepState::Suppressed | StepState::Failed(_) | StepState::Blocked => self.standing.remove(&s.id),
            };
        }
        finished(steps, &held, failed, planes, listed, &mut self.whole)
    }

    /// A step's key and what it built, if nothing in the document has changed since they were worked out, for one after
    /// `before` others with a key.
    fn known_step(&self, i: usize, before: usize, strong_wanted: bool) -> Option<(Key, &Cached)> {
        let f = &self.features[i];
        // What's recorded is what looking for them picks.
        if f.suppressed || trace::on() {
            return None;
        }
        let keyed = self.known.get(before, f.id)?;
        let c = self.cache.get(&f.id).filter(|c| c.key == keyed.short && (!strong_wanted || c.strong.is_some()))?;
        Some((Key { strong: c.strong.unwrap_or_default(), ..keyed }, c))
    }

    /// What a step goes by, with the bodies as they are when it's its turn, or why it can't be built.
    fn head_of(&self, feature: &Feature, env: &Env, held: &[Held], keys: &HashMap<FeatureId, Key>) -> std::result::Result<Head, String> {
        let mut own = Self::own_text(feature, env).map_err(|e| e.to_string())?;
        let own_hash = hash_text(7, &own);
        // A query depends on which features made holes of a size, and the words of its refusal on a little more. The bodies'
        // keys come from the holes' own and so change with them as well: this is so that a query needn't rely on that.
        let (asked, said) = self.asked_about(&feature.op, env);
        own.push_str(&asked);
        // Following a face or a plane, or naming planes, points or lines, it depends on where they've got to, and nothing
        // else about what they're on.
        own.push_str(&self.resolved_refs(&feature.op, env, held).map_err(|e| e.to_string())?);
        // Geometry projected from parts depends on where those parts are now, and on nothing else about the bodies.
        if let Op::ConstrainedSketch { plane, sketch } = &feature.op {
            if sketch.projected().next().is_some() {
                let placed = Looker::new(self, env, held).placement(plane).and_then(|frame| placed_sketch(self, sketch, &frame, held, env)).map_err(|e| e.to_string())?;
                for e in placed.projected() {
                    own.push_str(&format!(" {:?}", e.geometry));
                }
            }
        }
        // A constrained sketch's open curves are refused unless a surface is what they're for.
        if matches!(feature.op, Op::ConstrainedSketch { .. }) && self.features.iter().any(|f| f.op.uses_open_curves_of(feature.id)) {
            own.push_str(" for a surface");
        }
        // Regions made with the edges of the face it's on depend on those edges.
        if let Op::ConstrainedSketch { plane, .. } = &feature.op {
            if self.features.iter().any(|f| f.op.uses_imprint_of(feature.id)) {
                let look = Looker::new(self, env, held);
                match look.placement(plane).and_then(|frame| face_edges(plane, &frame, &look, false)) {
                    Ok(edges) => own.push_str(&edges.text()),
                    Err(why) => own.push_str(&format!(" with no edges: {why}")),
                }
            }
        }
        // So does a feature that picks such regions with the edges as it finds them, and on nothing else about that face.
        for (sketch, edges) in self.edges_here(&feature.op, &Looker::new(self, env, held)) {
            match edges {
                Ok(edges) => own.push_str(&format!(" f{}{}", sketch.0, edges.text())),
                Err(why) => own.push_str(&format!(" f{} with no edges: {why}", sketch.0)),
            }
        }
        // The bodies it acts on: those it names, or all of them. One that isn't there is for it to say so.
        let missing = feature.scope.iter().find(|id| !held.iter().any(|h| h.id == **id));
        if let (Some(id), false) = (missing, feature.op.is_reference()) {
            return Err(format!("it acts on body {}, which isn't there at this point", id.text()));
        }
        let scope: Vec<(BodyId, Arc<Body>)> = if feature.op.is_reference() {
            Vec::new()
        } else if feature.scope.is_empty() {
            // A sheet has no inside to cut or add to, and one lying around mustn't get in the way of what does.
            held.iter().filter(|h| feature.op.takes_sheets() || !h.body.sheet).map(|h| (h.id, h.body.clone())).collect()
        } else {
            feature.scope.iter().filter_map(|id| held.iter().find(|h| h.id == *id).map(|h| (h.id, h.body.clone()))).collect()
        };
        // Copies are refused with nothing there to copy, even those that go by nothing else about the bodies.
        if matches!(feature.op.plain(), Op::Pattern { .. } | Op::Mirror { .. }) && scope.is_empty() {
            own.push_str(" with nothing there");
        }
        // A sketch depends only on its own inputs. Everything else also depends on the bodies it acts on, and on its
        // sketch or what it copies when it has them. A new body needs nothing from the others, unless it's made
        // from their faces.
        let makes_its_own = |f: &FeatureId| self.feature(*f).is_some_and(|g| matches!(g.op.mode(), Some(Mode::NewBody | Mode::Surface)));
        let looks_around = looks_around(&feature.op);
        let independent = match feature.op.plain() {
            Op::Thicken { .. } => false,
            _ if looks_around => false,
            Op::Pattern { of, .. } | Op::Mirror { of, .. } => !of.is_empty() && of.iter().all(makes_its_own),
            op => matches!(op.mode(), Some(Mode::NewBody | Mode::Surface)),
        };
        let key_of = |id: &BodyId| (*id, held.iter().find(|h| h.id == *id).map_or(Key::default(), |h| h.key));
        let (mut bodies, mut tool_bodies): (Vec<(BodyId, Key)>, Vec<(BodyId, Key)>) = Default::default();
        if !independent {
            // Where it ends can be on any part, in the scope or not.
            if looks_around {
                bodies.extend(held.iter().map(|h| (h.id, h.key)));
            } else {
                bodies.extend(scope.iter().map(|(id, _)| key_of(id)));
            }
            tool_bodies.extend(body_tools(&feature.op).iter().map(key_of));
        }
        let mut used: Vec<FeatureId> = match feature.op.plain() {
            Op::Extrude { sketch, regions, .. } => sketch.iter().copied().chain(regions.iter().map(|r| r.sketch)).collect(),
            Op::Revolve { sketch, regions, .. } | Op::Helix { sketch, regions, .. } | Op::Fill { sketch, regions } | Op::SheetMetal { sketch, regions, .. } => {
                std::iter::once(*sketch).chain(regions.iter().map(|r| r.sketch)).collect()
            }
            Op::Sweep { sketch, path, regions, .. } => std::iter::once(*sketch).chain(regions.iter().map(|r| r.sketch)).chain(path.sketches()).collect(),
            Op::Trim { tool: TrimTool::Sketch(sketch), .. }
            | Op::Tab { sketch }
            | Op::Bend { sketch, .. }
            | Op::Rip { sketch, .. }
            | Op::Rib { sketch, .. }
            | Op::Hole { at: HoleAt::Sketch { sketch, .. }, .. } => vec![*sketch],
            Op::Loft { sections, shape, .. } => sections.iter().filter_map(|s| s.sketch).chain(shape.guides.iter().copied()).collect(),
            Op::Pattern { of, .. } | Op::Mirror { of, .. } => of.clone(),
            _ => Vec::new(),
        };
        used.extend(feature.op.sketches_beside());
        Ok(Head {
            own,
            own_hash,
            said,
            scope,
            bodies,
            tools: tool_bodies,
            features: used.iter().map(|id| (*id, keys.get(id).copied().unwrap_or_default())).collect(),
        })
    }

    /// Text covering everything a feature's result depends on: what it is, and the value
    /// of every expression in it, with exact bits.
    fn signature(op: &Op, env: &Env) -> Result<String> {
        let mut text = format!("{op:?}");
        for e in op.exprs() {
            text.push(' ');
            text.push_str(&format!("{:x}", num(e, env)?.to_bits()));
        }
        Ok(text)
    }

    fn run(&self, feature: &Feature, env: &Env, scope: &[(BodyId, Arc<Body>)], all: &[Held], listed: &Listed) -> Result<RunResult> {
        let tag = feature.id.0;
        let sketched = |output: SketchOutput| RunResult { sketch: Some(output), ..RunResult::default() };
        let applied = |tools: Vec<Body>, mode: Mode| -> Result<RunResult> {
            if mode == Mode::Surface {
                if matches!(feature.op.plain(), Op::Solid { .. } | Op::Thicken { .. } | Op::Gear { .. }) {
                    return Err(Error::InvalidInput(format!("the mode surface is for what sweeps a sketch, and a {} doesn't", feature.op.kind())));
                }
                return sheets(tools.iter().map(sides_of).collect::<Result<Vec<Body>>>()?);
            }
            let done = combined(scope, tools.clone(), mode, tag)?;
            Ok(done.done(Some((shared(tools), mode))))
        };
        // A feature that works on what's there, one body at a time.
        let each = |what: &str, work: &dyn Fn(&Body) -> Result<Body>| -> Result<RunResult> {
            if scope.is_empty() {
                return Err(Error::InvalidInput(format!("{what} needs a body to work on")));
            }
            let mut out = Changes::default();
            for (id, body) in scope {
                out.settle(*id, work(body).map_err(|e| on_body(e, *id, scope.len() > 1))?, tag);
            }
            Ok(out.done(None))
        };
        let whole = || -> Option<Arc<Body>> { whole_of(all) };
        // The faces a feature works on, by its list or its query.
        let listed_faces = |everything: &Body, list: &[FaceKey]| match feature.op.asked_faces() {
            Some(ask) => self.found_faces(ask, feature, everything, all, env),
            None => keyed_faces(everything, list),
        };
        let at_point = |p: &Point3| -> Result<Vec3> { Ok(v3(num(&p[0], env)?, num(&p[1], env)?, num(&p[2], env)?)) };
        let look = Looker::new(self, env, all);
        // A sketch as built, and for regions picked with the edges its face has here, what those make with it.
        let here: OnceCell<Vec<(FeatureId, Arc<Imprinted>)>> = OnceCell::new();
        // And for those that other sketches cut, the curves of those.
        let beside: RefCell<Vec<(FeatureId, Arc<Beside>)>> = RefCell::new(Vec::new());
        let sketch_output = |id: &FeatureId| -> Result<SketchOutput> {
            let mut out = self.sketch_output(*id)?;
            if feature.op.picks_here(*id) {
                let all = here.get_or_init(|| self.imprinted_here(&feature.op, &look));
                out.here = all.iter().find(|(s, _)| s == id).map(|(_, i)| i.clone());
            }
            if feature.op.picks_beside(*id) {
                let known = beside.borrow().iter().find(|(s, _)| s == id).map(|(_, b)| b.clone());
                let made = known.map_or_else(|| self.beside(&feature.op, *id, &out).map(Arc::new), Ok)?;
                beside.borrow_mut().push((*id, made.clone()));
                out.beside = Some(made);
            }
            Ok(out)
        };
        match feature.op.plain() {
            Op::SheetWith { .. } | Op::WithFaces { .. } | Op::CopiesApart { .. } | Op::TwoMoving { .. } => unreachable!("its plain feature"),
            Op::Sketch { plane, regions } => {
                let list = resolve_regions(regions, env)?;
                let open = resolve_open(regions, env)?;
                for p in &list {
                    p.validate()?;
                }
                let no_regions = list.is_empty().then(|| ("the sketch has no closed regions".to_string(), Vec::new()));
                Ok(sketched(SketchOutput { frame: look.placement(plane)?, profiles: Arc::new(list), by_entity: false, solved: None, open: Arc::new(open), no_regions, imprint: None, here: None, beside: None }))
            }
            Op::ConstrainedSketch { plane, sketch } => {
                let frame = look.placement(plane)?;
                let placed;
                let sketch = if sketch.projected().next().is_some() {
                    placed = placed_sketch(self, sketch, &frame, all, env)?;
                    &placed
                } else {
                    sketch
                };
                let solved = sketch.solve_with(env).map_err(|e| unsolved(e, Some(feature.id)))?;
                // Curves that close nothing are refused, unless a surface is going to sweep them.
                let open = if self.features.iter().any(|f| f.op.uses_open_curves_of(feature.id)) { open_chains(&solved.sketch.arrangement()) } else { Vec::new() };
                for wire in &open {
                    wire.check_open()?;
                }
                let (regions, no_regions) = match solved.sketch.regions() {
                    Ok(regions) => (regions, None),
                    Err(e) if solved.sketch.picked_regions().is_empty() => (Vec::new(), Some((e.message, e.faults))),
                    Err(e) => return Err(unsolved(e, Some(feature.id))),
                };
                let list = profiles_from_regions(&regions);
                for p in &list {
                    p.validate()?;
                }
                // Characters a text's font hasn't got are left out, and said.
                let mut notes = Vec::new();
                for t in &solved.sketch.texts {
                    let missing = coreshape_sketch::font::Font::named(&t.font).map(|f| f.set(&t.text).missing).unwrap_or_default();
                    if !missing.is_empty() {
                        let list: String = missing.iter().collect();
                        notes.push(format!("text {} has characters its font hasn't got, left out with a space's room: {list}", t.id.0));
                    }
                }
                // Without a face under it, it's for the features that pick such regions to say so.
                let imprint = self.features.iter().any(|f| f.op.uses_imprint_of(feature.id)).then(|| {
                    Arc::new(Imprinted::new(face_edges(plane, &frame, &look, false)))
                });
                let mut out = sketched(SketchOutput { frame, profiles: Arc::new(list), by_entity: true, solved: Some(Arc::new(solved.sketch)), open: Arc::new(open), no_regions, imprint, here: None, beside: None });
                out.notes = notes;
                Ok(out)
            }
            Op::Extrude { sketch, start, length, mode, regions, faces, end, opposite, thin } => {
                // Each sketch it takes from, in the order they first come up.
                let mut sketches: Vec<FeatureId> = Vec::new();
                for id in regions.iter().map(|r| r.sketch) {
                    if !sketches.contains(&id) {
                        sketches.push(id);
                    }
                }
                if sketches.is_empty() {
                    sketches.extend(*sketch);
                }
                if sketches.is_empty() && faces.is_empty() && feature.op.asked_faces().is_none() {
                    return Err(Error::InvalidInput("an extrude needs a sketch, regions or faces".into()));
                }
                let surface = *mode == Mode::Surface;
                if surface && *end != ExtrudeEnd::Blind {
                    return Err(Error::InvalidInput("a surface is extruded to a length: through all and up to something are only built for solids".into()));
                }
                if thin.is_some() && surface {
                    return Err(Error::InvalidInput("a thin extrude makes a wall with a thickness, and a surface has none".into()));
                }
                if thin.is_some() && (!faces.is_empty() || feature.op.asked_faces().is_some()) {
                    return Err(Error::InvalidInput("a thin wall follows a sketch's outlines and curves, and can't take a part's faces".into()));
                }
                let sides = thin.as_ref().map(|t| t.sides(env)).transpose()?;
                let plane = match end {
                    ExtrudeEnd::UpToPlane(p) => Some(look.plane(p)?),
                    _ => None,
                };
                let reach = up_to::Reach { all, scope, mode: *mode, env, tag, plane };
                let offset = num(start, env)?;
                // What one profile makes, going from a frame already moved by the start.
                let made_from = |p: &Profile, shifted: &Frame| -> Result<Vec<Body>> {
                    match end {
                        ExtrudeEnd::Blind => {
                            let h = num(length, env)?;
                            Ok(vec![extrude(p, shifted, if *opposite { -h } else { h }, tag)?])
                        }
                        other => up_to::tools_to(p, shifted, *opposite, other, &reach),
                    }
                };
                let mut tools = Vec::new();
                for (order, id) in sketches.iter().enumerate() {
                    let out = sketch_output(id)?;
                    if let Some((left, right)) = sides {
                        let shifted = Frame { origin: out.frame.origin + out.frame.z * offset, ..out.frame };
                        for (wall, region) in thin_walls(*id, order, &out, regions, left, right, "a thin extrude")? {
                            for b in made_from(&wall, &shifted)? {
                                tools.push(thin_tagged(name_edge_walls(b, tag, order, &out), region, tag));
                            }
                        }
                        continue;
                    }
                    let list = match (regions.is_empty(), surface) {
                        (true, true) => out.profiles.clone(),
                        (true, false) => out.closed(*id, "an extrude")?,
                        (false, _) => Arc::new(picked_profiles(*id, &out, regions)?),
                    };
                    let shifted = Frame { origin: out.frame.origin + out.frame.z * offset, ..out.frame };
                    if surface && regions.is_empty() {
                        // A whole sketch as a surface: its regions' walls, and its open curves after them.
                        let h = num(length, env)?;
                        let h = if *opposite { -h } else { h };
                        let closed = list.iter().map(|p| extrude(p, &shifted, h, tag).and_then(|b| sides_of(&b))).collect::<Result<Vec<Body>>>()?;
                        let curves = out.open.iter().map(|w| extrude_open(w, &shifted, h, tag)).collect::<Result<Vec<Body>>>()?;
                        tools.extend(named_by_region(closed, curves, out.by_entity));
                        continue;
                    }
                    for (k, p) in list.iter().enumerate() {
                        // Entities are unique within a sketch, so another sketch's faces need telling apart from these.
                        let region = if out.by_entity { order as u32 } else { k as u32 };
                        for b in made_from(p, &shifted)? {
                            let b = name_edge_walls(b, tag, order, &out);
                            tools.push(with_region(if surface { sides_of(&b)? } else { b }, region));
                        }
                    }
                }
                if !faces.is_empty() || feature.op.asked_faces().is_some() {
                    if faces.len() > MAX_EXTRUDED_FACES {
                        return Err(Error::InvalidInput(format!("an extrude can take at most {MAX_EXTRUDED_FACES} faces")));
                    }
                    let everything = whole().ok_or_else(|| Error::InvalidInput("extruding faces needs a part to take them from".into()))?;
                    let uses = everything.edge_uses();
                    let mut taken = vec![false; everything.faces.len()];
                    // A query is one entry, whatever it finds.
                    let asked = feature.op.asked_faces();
                    for (entry, key) in faces.iter().map(Some).chain(asked.map(|_| None)).enumerate() {
                        let found = match (key, asked) {
                            (Some(key), _) => keys::find_one(&everything, key)?,
                            (None, Some(ask)) => self.found_faces(ask, feature, &everything, all, env)?,
                            (None, None) => Vec::new(),
                        };
                        for f in found {
                            // A face two entries pick goes once, named for the first.
                            if std::mem::replace(&mut taken[f], true) {
                                continue;
                            }
                            let (frame, profile, coedges) = flat_face_profile(&everything, f).map_err(|e| {
                                let name = key.map_or_else(|| face_keys(&everything)[f].text(), FaceKey::text);
                                Error::InvalidInput(format!("the face {name} can't be extruded: {e}"))
                            })?;
                            let shifted = Frame { origin: frame.origin + frame.z * offset, ..frame };
                            for b in made_from(&profile, &shifted)? {
                                let b = named_for_face(b, tag, entry as u32, everything.faces[f].tag, |id| {
                                    let edge = coedges[id as usize].edge;
                                    uses[edge].iter().filter(|u| u.0 != f).map(|u| everything.faces[u.0].tag).collect()
                                });
                                tools.push(if surface { sides_of(&b)? } else { b });
                            }
                        }
                    }
                }
                if surface {
                    return sheets(tools);
                }
                applied(tools, *mode)
            }
            Op::Revolve { sketch, degrees, mode, axis, regions, thin } => {
                let a = num(degrees, env)?.to_radians();
                let surface = *mode == Mode::Surface;
                if thin.is_some() && surface {
                    return Err(Error::InvalidInput("a thin revolve makes a wall with a thickness, and a surface has none".into()));
                }
                let sides = thin.as_ref().map(|t| t.sides(env)).transpose()?;
                // Each sketch it takes from, in the order they first come up.
                let mut sketches: Vec<FeatureId> = Vec::new();
                for id in regions.iter().map(|r| r.sketch) {
                    if !sketches.contains(&id) {
                        sketches.push(id);
                    }
                }
                if sketches.is_empty() {
                    sketches.push(*sketch);
                }
                // An axis is drawn in the revolve's own sketch.
                let own = sketch_output(sketch)?;
                let mut tools = Vec::new();
                for (order, id) in sketches.iter().enumerate() {
                    let out = sketch_output(id)?;
                    // The axis frame, and the profiles moved into it from the sketch's plane.
                    let around = |list: Vec<Profile>| -> Result<(Frame, Vec<Profile>)> {
                        match axis {
                            Some(axis) => {
                                let here = if *id == *sketch { list } else { into_plane(&list, &out.frame, &own.frame).map_err(|why| Error::InvalidInput(format!("a region from sketch f{} {why} of f{}, whose axis it turns around", id.0, sketch.0)))? };
                                revolve_frame(axis_in_sketch(axis, &own.frame, &look, env)?, &own.frame, &here, a)
                            }
                            None => Ok((out.frame, list)),
                        }
                    };
                    if let Some((left, right)) = sides {
                        let walls = thin_walls(*id, order, &out, regions, left, right, "a thin revolve")?;
                        let (frame, moved) = around(walls.iter().map(|w| w.0.clone()).collect())?;
                        for (p, (_, region)) in moved.iter().zip(&walls) {
                            let made = revolve(p, &frame, a, tag).map_err(|e| thin_refused(e, "revolve"))?;
                            tools.push(thin_tagged(name_edge_walls(made, tag, order, &out), *region, tag));
                        }
                        continue;
                    }
                    let list: Vec<Profile> = match (regions.is_empty(), surface) {
                        (true, true) => out.profiles.to_vec(),
                        (true, false) => out.closed(*id, "a revolve")?.to_vec(),
                        (false, _) => picked_profiles(*id, &out, regions)?,
                    };
                    // A whole sketch as a surface takes its open curves too, which go around as a region's outline would.
                    let whole_surface = surface && regions.is_empty();
                    let mut all_curves = list;
                    let closed_count = all_curves.len();
                    if whole_surface {
                        all_curves.extend(out.open.iter().map(|w| Profile { outer: w.clone(), holes: Vec::new() }));
                    }
                    let (frame, moved) = around(all_curves)?;
                    let (closed, curves) = moved.split_at(closed_count);
                    if whole_surface {
                        let closed = closed.iter().map(|p| revolve(p, &frame, a, tag).and_then(|b| sides_of(&b))).collect::<Result<Vec<Body>>>()?;
                        let curves = curves.iter().map(|p| revolve_open(&p.outer, &frame, a, tag)).collect::<Result<Vec<Body>>>()?;
                        tools.extend(named_by_region(closed, curves, out.by_entity));
                        continue;
                    }
                    for (k, p) in closed.iter().enumerate() {
                        // Entities are unique within a sketch, so another sketch's faces need telling apart from these.
                        let region = if out.by_entity { order as u32 } else { k as u32 };
                        let made = name_edge_walls(revolve(p, &frame, a, tag)?, tag, order, &out);
                        tools.push(with_region(if surface { sides_of(&made)? } else { made }, region));
                    }
                }
                if surface {
                    return sheets(tools);
                }
                applied(tools, *mode)
            }
            Op::Loft { sections, mode, thin: Some(t), shape } => {
                if *mode == Mode::Surface {
                    return Err(Error::InvalidInput("a thin loft makes a wall with a thickness, and a surface has none".into()));
                }
                let drawn_on = |s: &LoftSection| {
                    s.sketch.ok_or_else(|| Error::InvalidInput(format!("a thin loft follows a sketch's outlines and curves, and can't take a part's face, {}, as a section", s.text())))
                };
                let guide_wires = shape.guides.iter().map(|id| Ok((guide_curves(*id, &sketch_output(id)?, shape.closed)?, sketch_output(id)?.frame))).collect::<Result<Vec<_>>>()?;
                let guides: Vec<(&Wire, Frame)> = guide_wires.iter().flat_map(|(wires, frame)| wires.iter().map(move |w| (w, *frame))).collect();
                let starts = loft_starts(sections, &look)?;
                let options = coreshape::LoftOptions { closed: shape.closed, guides, start: loft_end(&shape.start, env)?, end: loft_end(&shape.end, env)?, starts };
                let started = !options.starts.is_empty();
                let (left, right) = t.sides(env)?;
                // The walls are named by the first section's segments.
                let named_by = sketch_output(&drawn_on(&sections[0])?)?;
                // Each section's walls, in its own plane: the rings round its outlines and the strips along its open curves.
                let mut walls: Vec<(Vec<(Profile, u32)>, Frame)> = Vec::with_capacity(sections.len());
                // And what each follows, which is what the guides run through.
                let mut drawn: Vec<Vec<Wire>> = Vec::with_capacity(sections.len());
                for section in sections {
                    let id = drawn_on(section)?;
                    let out = sketch_output(&id)?;
                    let picked: Vec<RegionPick> = section.pick().into_iter().collect();
                    walls.push((thin_walls(id, 0, &out, &picked, left, right, "a thin loft's section")?, out.frame));
                    drawn.push(thin_follows(id, &out, &picked)?);
                }
                // They go through the sections in order, the first wall of each, then the second, and so on.
                let kinds = |list: &[(Profile, u32)]| list.iter().map(|w| if w.0.holes.is_empty() { "an open curve" } else { "an outline" }).collect::<Vec<_>>();
                let first = kinds(&walls[0].0);
                if let Some((k, _)) = walls.iter().enumerate().find(|(_, w)| kinds(&w.0) != first) {
                    return Err(Error::InvalidInput(format!(
                        "a thin loft's sections have to follow the same outlines and curves in the same order, and section {k} ({}) has {} where the first has {}",
                        sections[k].text(),
                        kinds(&walls[k].0).join(", "),
                        first.join(", ")
                    )));
                }
                if started && (first.len() > 1 || first[0] == "an open curve") {
                    return Err(Error::InvalidInput("a thin loft's sections can only say where they start with one outline each, and no open curves".into()));
                }
                if shape.from.is_some() || shape.to.is_some() {
                    if first.len() > 1 {
                        return Err(Error::InvalidInput(format!("a thin loft to a point goes through one outline, and its sections have {}", first.len())));
                    }
                    let (from, to) = (shape.from.as_ref().map(|p| look.point(p)).transpose()?, shape.to.as_ref().map(|p| look.point(p)).transpose()?);
                    let sections: Vec<coreshape::WallSection> = walls.iter().zip(&drawn).map(|((list, frame), d)| coreshape::WallSection { drawn: &d[0], ring: &list[0].0, frame: *frame }).collect();
                    let made = coreshape::loft_walls_to_point(&sections, from, to, (left, right), &options, tag).map_err(|e| thin_refused(e, "loft"))?;
                    return applied(vec![thin_tagged(name_edge_walls(made, tag, 0, &named_by), walls[0].0[0].1, tag)], *mode);
                }
                // Of several outlines and curves a sketch, a guide is along the one it meets, and bends only that one's wall.
                let lines: Vec<(&Wire, Frame)> = drawn[0].iter().map(|w| (w, walls[0].1)).collect();
                let own = options.guides.iter().map(|g| nearest_of(*g, &lines)).collect::<Result<Vec<usize>>>()?;
                let mut tools = Vec::with_capacity(first.len());
                for i in 0..first.len() {
                    let guides = options.guides.iter().zip(&own).filter(|(_, o)| **o == i).map(|(g, _)| *g).collect();
                    let options = coreshape::LoftOptions { guides, ..options.clone() };
                    let through: Vec<coreshape::Section> = walls.iter().map(|(list, frame)| coreshape::Section::Outline(&list[i].0, *frame)).collect();
                    let made = if options.guides.is_empty() && !started {
                        coreshape::loft::loft_through(&through, &options, tag)
                    } else {
                        let along = coreshape::Walls { drawn: drawn.iter().zip(&walls).map(|(d, w)| (&d[i], w.1)).collect(), left, right };
                        coreshape::loft::loft_walls(&through, &along, &options, tag)
                    }
                    .map_err(|e| thin_refused(e, "loft"))?;
                    tools.push(thin_tagged(name_edge_walls(made, tag, 0, &named_by), walls[0].0[i].1, tag));
                }
                applied(tools, *mode)
            }
            Op::Loft { sections, mode, thin: None, shape } => {
                // As a surface, it goes between open curves too, if that's what its sections hold.
                if *mode == Mode::Surface {
                    let mut curves: Vec<(Arc<Vec<Wire>>, Frame)> = Vec::new();
                    for id in sections.iter().filter_map(LoftSection::whole_sketch) {
                        let out = sketch_output(&id)?;
                        if !out.open.is_empty() && !out.profiles.is_empty() && out.by_entity {
                            return Err(Error::InvalidInput(format!("a loft's section f{} holds open curves as well as an outline, and it goes through one or the other", id.0)));
                        }
                        if !out.open.is_empty() && out.profiles.is_empty() {
                            curves.push((out.open.clone(), out.frame));
                        }
                    }
                    if !curves.is_empty() {
                        if curves.len() < sections.len() {
                            return Err(Error::InvalidInput("a loft's sections are all open curves or all outlines, and these are some of each".into()));
                        }
                        if sections.iter().any(|s| s.start.is_some()) {
                            return Err(Error::InvalidInput("a loft between open curves matches them by their ends, so its sections can't say where they start".into()));
                        }
                        let count = curves[0].0.len();
                        if let Some(k) = curves.iter().position(|c| c.0.len() != count) {
                            return Err(Error::InvalidInput(format!("a loft's section {} has {} open curves and the first has {count}: each needs the same", sections[k].text(), curves[k].0.len())));
                        }
                        let (from, to) = (shape.from.as_ref().map(|p| look.point(p)).transpose()?, shape.to.as_ref().map(|p| look.point(p)).transpose()?);
                        let mut guides: Vec<(Wire, Frame)> = Vec::new();
                        for id in &shape.guides {
                            let out = sketch_output(id)?;
                            guides.extend(guide_curves(*id, &out, shape.closed)?.into_iter().map(|w| (w, out.frame)));
                        }
                        // Of several curves a sketch, a guide is along the one it meets.
                        let first: Vec<(&Wire, Frame)> = curves[0].0.iter().map(|w| (w, curves[0].1)).collect();
                        let own = guides.iter().map(|(w, f)| nearest_of((w, *f), &first)).collect::<Result<Vec<usize>>>()?;
                        let mut made = Vec::with_capacity(count);
                        for i in 0..count {
                            let mut through: Vec<coreshape::OpenSection> = from.iter().map(|p| coreshape::OpenSection::Point(*p)).collect();
                            through.extend(curves.iter().map(|(wires, frame)| coreshape::OpenSection::Curve(&wires[i], *frame)));
                            through.extend(to.iter().map(|p| coreshape::OpenSection::Point(*p)));
                            let options = coreshape::LoftOptions {
                                closed: shape.closed,
                                guides: guides.iter().zip(&own).filter(|(_, o)| **o == i).map(|((w, f), _)| (w, *f)).collect(),
                                start: loft_end(&shape.start, env)?,
                                end: loft_end(&shape.end, env)?,
                                starts: Vec::new(),
                            };
                            made.push(coreshape::loft_open_through(&through, &options, tag)?);
                        }
                        return sheets(named_by_region(Vec::new(), made, sections[0].sketch.map(|id| sketch_output(&id)).transpose()?.is_some_and(|out| out.by_entity)));
                    }
                }
                let mut list: Vec<(Profile, Frame)> = Vec::with_capacity(sections.len());
                // The first section's sides, if it's a face: what's across each edge, by the number its side goes by.
                let mut first_face: Option<(FaceTag, Vec<Vec<FaceTag>>)> = None;
                for (k, section) in sections.iter().enumerate() {
                    let Some(id) = section.sketch else {
                        let key = section.face.as_ref().ok_or_else(|| Error::InvalidInput("a loft's section needs a sketch or a face".into()))?;
                        let everything = whole().ok_or_else(|| Error::InvalidInput("a face as a loft's section needs a part to take it from".into()))?;
                        let found = keys::find_one(&everything, key)?;
                        let [f] = found[..] else {
                            return Err(Error::InvalidInput(format!("a loft's section is one flat face, and {} are called {}: a face's key picks one of them", found.len(), key.text())));
                        };
                        let (frame, profile, coedges) = flat_face_profile(&everything, f).map_err(|e| Error::InvalidInput(format!("the face {} can't be a loft's section: {e}", key.text())))?;
                        if k == 0 {
                            let uses = everything.edge_uses();
                            let across = coedges.iter().map(|c| uses[c.edge].iter().filter(|u| u.0 != f).map(|u| everything.faces[u.0].tag).collect()).collect();
                            first_face = Some((everything.faces[f].tag, across));
                        }
                        list.push((profile, frame));
                        continue;
                    };
                    let out = sketch_output(&id)?;
                    let profile = match section.pick() {
                        Some(pick) => picked_profiles(id, &out, &[pick])?.remove(0),
                        None => match out.closed(id, "a loft's section")?.as_slice() {
                            [one] => one.clone(),
                            many => {
                                return Err(Error::InvalidInput(format!(
                                    "a loft's section f{} must hold one outline, not {}, or name one of its regions: {{\"sketch\": {}, \"region\": \"r...\"}}",
                                    id.0,
                                    many.len(),
                                    id.0
                                )))
                            }
                        },
                    };
                    list.push((profile, out.frame));
                }
                // The points it starts or ends at, and the guides: each open chain of curves in each guide sketch.
                let from = shape.from.as_ref().map(|p| look.point(p)).transpose()?;
                let to = shape.to.as_ref().map(|p| look.point(p)).transpose()?;
                let mut guide_wires: Vec<(Vec<Wire>, Frame)> = Vec::with_capacity(shape.guides.len());
                for id in &shape.guides {
                    let out = sketch_output(id)?;
                    guide_wires.push((guide_curves(*id, &out, shape.closed)?, out.frame));
                }
                let mut starts = loft_starts(sections, &look)?;
                if !starts.is_empty() {
                    from.iter().for_each(|_| starts.insert(0, None));
                    to.iter().for_each(|_| starts.push(None));
                }
                let mut through: Vec<coreshape::Section> = Vec::with_capacity(list.len() + 2);
                through.extend(from.map(coreshape::Section::Point));
                through.extend(list.iter().map(|(p, f)| coreshape::Section::Outline(p, *f)));
                through.extend(to.map(coreshape::Section::Point));
                let options = coreshape::LoftOptions {
                    closed: shape.closed,
                    guides: guide_wires.iter().flat_map(|(wires, frame)| wires.iter().map(move |w| (w, *frame))).collect(),
                    start: loft_end(&shape.start, env)?,
                    end: loft_end(&shape.end, env)?,
                    starts,
                };
                // Its sides are named by the first section's segments.
                let made = coreshape::loft::loft_through(&through, &options, tag)?;
                let named = match (sections[0].sketch, first_face) {
                    (Some(id), _) => name_edge_walls(made, tag, 0, &sketch_output(&id)?),
                    (None, Some((from, across))) => named_for_face(made, tag, 0, from, |id| across.get(id as usize).cloned().unwrap_or_default()),
                    (None, None) => made,
                };
                applied(vec![named], *mode)
            }
            Op::Sweep { sketch, path, mode, regions, thin } => {
                if thin.is_some() && *mode == Mode::Surface {
                    return Err(Error::InvalidInput("a thin sweep makes a wall with a thickness, and a surface has none".into()));
                }
                // From each sketch, what goes along the path and the number its faces are named by. With a thin wall, that's the
                // wall.
                let mut taken: Vec<(FeatureId, Frame, Vec<(Profile, u32)>)> = Vec::new();
                for (order, id) in sketches_of(*sketch, regions)?.iter().enumerate() {
                    let out = sketch_output(id)?;
                    let list = match thin {
                        Some(t) => {
                            let (left, right) = t.sides(env)?;
                            thin_walls(*id, order, &out, regions, left, right, "a thin sweep")?
                        }
                        None => profiles_taken(*id, order, &out, regions, *mode == Mode::Surface, "a sweep")?,
                    };
                    taken.push((*id, out.frame, list));
                }
                let (along, how) = path.parts();
                let from_sketch = |id: &FeatureId, what: &str| -> Result<Vec<PathPiece>> {
                    let out = sketch_output(id)?;
                    path_from_sketch(*id, &out.frame, &out.open, &out.profiles, what)
                };
                let everything = || whole().ok_or_else(|| Error::InvalidInput("a sweep along edges needs a part to take them from".into()));
                let steps = match along {
                    SweepPath::Steps(steps) => steps.as_slice(),
                    _ => &[],
                };
                let steps = steps
                    .iter()
                    .map(|step| {
                        Ok(match step {
                            SweepStep::Line { length } => PathStep::Line { length: num(length, env)? },
                            SweepStep::Arc { radius, degrees, toward_degrees } => PathStep::Arc {
                                radius: num(radius, env)?,
                                angle: num(degrees, env)?.to_radians(),
                                toward: num(toward_degrees, env)?.to_radians(),
                            },
                        })
                    })
                    .collect::<Result<Vec<PathStep>>>()?;
                // A path of curves is where it's drawn, and steps go from the plane of each sketch.
                let curves: Option<Vec<PathPiece>> = match along {
                    SweepPath::Steps(_) => None,
                    SweepPath::Sketch(id) => Some(from_sketch(id, "a sweep's path")?),
                    SweepPath::Curves { sketch: id, curves } => {
                        if taken.iter().any(|t| t.0 == *id) {
                            return Err(Error::InvalidInput(format!(
                                "the sweep's path is drawn in f{0}, and so is a region it takes, so the path runs along the region's plane and would sweep nothing. Take the regions from a sketch on a plane the path leaves",
                                id.0
                            )));
                        }
                        Some(path_of_curves(*id, &sketch_output(id)?, curves)?)
                    }
                    SweepPath::Edges(query) => {
                        let body = everything()?;
                        Some(self.picked_edges(query, feature, &body, all, env)?.into_iter().map(|e| PathPiece::of_edge(&body, e)).collect::<Result<_>>()?)
                    }
                    SweepPath::Turning(_) => return Err(Error::InvalidInput("a sweep's profile can turn in one way, not two".into())),
                };
                let paths = taken
                    .iter()
                    .map(|(_, frame, _)| match (&curves, how) {
                        (Some(curves), _) => Ok(Some(curves.clone())),
                        (None, None) => Ok(None),
                        (None, Some(_)) => path_of_steps(frame, &steps).map(Some),
                    })
                    .collect::<Result<Vec<Option<Vec<PathPiece>>>>>()?;
                let guide = match how {
                    Some(SweepHow::Guide(id)) => Some(from_sketch(id, "a sweep's guide")?),
                    _ => None,
                };
                let face = match how {
                    Some(SweepHow::Face(key)) => Some(surface_to_keep_to(&*everything()?, key)?),
                    _ => None,
                };
                let options = SweepOptions {
                    keep_orientation: matches!(how, Some(SweepHow::KeepOrientation)),
                    twist: match how {
                        Some(SweepHow::TwistDegrees(e)) => num(e, env)?.to_radians(),
                        Some(SweepHow::TwistTurns(e)) => num(e, env)? * std::f64::consts::TAU,
                        _ => 0.0,
                    },
                    guide: guide.as_deref(),
                    face: face.as_ref(),
                };
                let mut tools = Vec::new();
                for (order, ((id, frame, list), pieces)) in taken.iter().zip(&paths).enumerate() {
                    let out = sketch_output(id)?;
                    for (p, region) in list {
                        let made = match pieces {
                            Some(pieces) => sweep_path(p, frame, pieces, &options, tag),
                            None => sweep(p, frame, &steps, tag),
                        };
                        tools.push(if thin.is_some() {
                            let made = made.map_err(|e| thin_refused(e, "sweep")).map_err(|e| from_another(e, *id, *sketch))?;
                            thin_tagged(name_edge_walls(made, tag, order, &out), *region, tag)
                        } else {
                            with_region(name_edge_walls(made.map_err(|e| from_another(e, *id, *sketch))?, tag, order, &out), *region)
                        });
                    }
                }
                applied(tools, *mode)
            }
            Op::Helix { sketch, axis, pitch, turns, left_handed, mode, regions } => {
                let mut taken: Vec<(FeatureId, Frame, Vec<(Profile, u32)>)> = Vec::new();
                for (order, id) in sketches_of(*sketch, regions)?.iter().enumerate() {
                    let out = sketch_output(id)?;
                    taken.push((*id, out.frame, profiles_taken(*id, order, &out, regions, *mode == Mode::Surface, "a helix")?));
                }
                let (origin, axis) = look.line(axis)?;
                let motion = Helix { origin, axis, pitch: num(pitch, env)?, turns: num(turns, env)?, left_handed: *left_handed };
                let mut tools = Vec::new();
                for (order, (id, frame, list)) in taken.iter().enumerate() {
                    let out = sketch_output(id)?;
                    for (p, region) in list {
                        let made = helix(p, frame, &motion, tag).map_err(|e| from_another(e, *id, *sketch))?;
                        tools.push(with_region(name_edge_walls(made, tag, order, &out), *region));
                    }
                }
                applied(tools, *mode)
            }
            Op::FullRound { side1, middle, side2 } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("a full round needs a body to work on".into()))?;
                let mut lists = Vec::with_capacity(3);
                for (faces, key) in [(side1, "side1"), (middle, "middle"), (side2, "side2")] {
                    if faces.is_empty() {
                        return Err(Error::InvalidInput(format!("a full round's \"{key}\" has no faces")));
                    }
                    lists.push(listed_faces(&everything, faces)?);
                }
                let scope = &reached(feature, scope, all, &lists.concat(), |b| b.faces.len());
                let on: Vec<Vec<(usize, Vec<usize>)>> = lists.iter().map(|l| by_body(all, scope, l, |b| b.faces.len())).collect();
                if on[1].is_empty() {
                    return Err(Error::InvalidInput("this full round's middle face isn't on a body it works on".into()));
                }
                // The same names can be on several bodies, as after a pattern, and each is done.
                let mut out = Changes::default();
                for (at, middle) in &on[1] {
                    let of = |k: usize| on[k].iter().find(|x| x.0 == *at).map_or(&[][..], |x| &x.1);
                    let (id, body) = &scope[*at];
                    out.settle(*id, coreshape::full_round(body, of(0), middle, of(2), tag).map_err(|e| on_body(e, *id, scope.len() > 1))?, tag);
                }
                Ok(out.done(None))
            }
            Op::DeleteFace { faces } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("deleting faces needs a body to work on".into()))?;
                let picked = listed_faces(&everything, faces)?;
                let scope = &reached(feature, scope, all, &picked, |b| b.faces.len());
                let mut out = Changes::default();
                for (at, list) in by_body(all, scope, &picked, |b| b.faces.len()) {
                    let work = if scope[at].1.sheet { coreshape::delete_sheet_faces } else { delete_faces };
                    out.settle(scope[at].0, work(&scope[at].1, &list).map_err(|e| on_body(e, scope[at].0, scope.len() > 1))?, tag);
                }
                Ok(out.done(None))
            }
            Op::RemoveFaces { faces } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("deleting faces needs a body to work on".into()))?;
                let picked = listed_faces(&everything, faces)?;
                let scope = &reached(feature, scope, all, &picked, |b| b.faces.len());
                let mut out = Changes::default();
                for (at, list) in by_body(all, scope, &picked, |b| b.faces.len()) {
                    out.settle(scope[at].0, coreshape::remove_faces(&scope[at].1, &list).map_err(|e| on_body(e, scope[at].0, scope.len() > 1))?, tag);
                }
                Ok(out.done(None))
            }
            Op::ExtendSheet { edges, end } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("extending needs a sheet to work on".into()))?;
                let picked = self.picked_edges(edges, feature, &everything, all, env)?;
                let lists = by_body(all, scope, &picked, |b| b.edges.len());
                let mut out = Changes::default();
                for (at, list) in lists {
                    let (id, sheet) = &scope[at];
                    if !sheet.sheet {
                        return Err(Error::InvalidInput(format!("extending is for sheets, and body {} is a solid", id.text())));
                    }
                    let rim = sheet.boundary_edges();
                    let list: Vec<usize> = list.into_iter().filter(|e| rim.contains(e)).collect();
                    if list.is_empty() {
                        continue;
                    }
                    let made = match end {
                        SheetEnd::Distance(d) => extend_sheet(sheet, &list, num(d, env)?),
                        SheetEnd::UpToPart(part) => {
                            let to = all.iter().find(|h| h.id == *part).ok_or_else(|| Error::InvalidInput(format!("it goes up to body {}, which isn't there at this point", part.text())))?;
                            if part == id {
                                return Err(Error::InvalidInput("a sheet can't be extended up to itself".into()));
                            }
                            extend_sheet_to(sheet, &list, &to.body)
                        }
                        SheetEnd::UpToFace(_) | SheetEnd::UpToPlane(_) => {
                            // Room for the sheet to get to it, wherever that is.
                            let mut around = everything.aabb();
                            let more = around.diagonal();
                            around = around.inflated(more);
                            let (to, plane) = match end {
                                SheetEnd::UpToFace(key) => (face_cutter(&look, key, &around, tag)?.0, look.plane(&PlaneRef::Face(key.clone())).ok()),
                                SheetEnd::UpToPlane(plane) => {
                                    let f = look.plane(plane)?;
                                    (half_space(&f, &around, tag)?, Some(f))
                                }
                                _ => unreachable!("a face or a plane"),
                            };
                            extend_sheet_to(sheet, &list, &to).and_then(|long| if ends_on_a_makeshift_face(&long, &to, plane.as_ref()) {
                                Err(Error::InvalidInput("the sheet doesn't come to what it's extended up to: going on the way it does, it runs beside it or away from it".into()))
                            } else {
                                Ok(long)
                            })
                        }
                    };
                    out.settle(*id, made.map_err(|e| on_body(e, *id, scope.len() > 1))?, tag);
                }
                if out.changed.is_empty() {
                    return Err(Error::InvalidInput("none of the edges it picks is on a sheet's boundary".into()));
                }
                Ok(out.done(None))
            }
            Op::MutualTrim { tool, keep, keep_tool } => {
                let side = |k: &TrimKeep| match k {
                    TrimKeep::Outside => Ok(true),
                    TrimKeep::Inside => Ok(false),
                    TrimKeep::Both => Err(Error::InvalidInput("a mutual trim keeps one side of each sheet, outside or inside, as both of both would put four faces on an edge".into())),
                };
                let by = all.iter().find(|h| h.id == *tool).ok_or_else(|| Error::InvalidInput(format!("it trims with body {}, which isn't there at this point", tool.text())))?;
                let own: Vec<&(BodyId, Arc<Body>)> = scope.iter().filter(|(id, b)| id != tool && (b.sheet || !feature.scope.is_empty())).collect();
                let [(id, sheet)] = own[..] else {
                    return Err(Error::InvalidInput(format!("a mutual trim is between two sheets, and besides its tool this has {}. Name the one it acts on", own.len())));
                };
                let mut out = Changes::default();
                out.settle(*id, coreshape::mutual_trim(sheet, &by.body, [side(keep)?, side(keep_tool)?])?, tag);
                out.changed.push((*tool, None));
                Ok(out.done(None))
            }
            Op::Thicken { faces, thickness, mode } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("thickening needs a body to take faces from".into()))?;
                let t = num(thickness, env)?;
                let mut tools = Vec::new();
                if faces.is_empty() && !feature.scope.is_empty() && feature.op.asked_faces().is_none() {
                    // The whole of each sheet it names.
                    for (_, body) in scope {
                        if !body.sheet {
                            return Err(Error::InvalidInput("thickening has to name the faces of a solid. It can only take all the faces of a sheet".into()));
                        }
                        let list: Vec<usize> = (0..body.faces.len()).collect();
                        tools.push(thicken(body, &list, t, tag)?);
                    }
                    return applied(tools, *mode);
                }
                let picked = listed_faces(&everything, faces)?;
                for (at, list) in by_body(all, scope, &picked, |b| b.faces.len()) {
                    tools.push(thicken(&scope[at].1, &list, t, tag)?);
                }
                if tools.is_empty() {
                    return Err(Error::InvalidInput("the faces to thicken aren't on the bodies this acts on".into()));
                }
                applied(tools, *mode)
            }
            Op::Pattern { of, along } => {
                let moves: Vec<CopyMove> = pattern_moves(along, env, &look)?.into_iter().map(CopyMove::Moved).collect();
                self.copied(scope, !feature.scope.is_empty(), of, tag, &moves, listed, matches!(feature.op, Op::CopiesApart { .. }))
            }
            Op::Mirror { of, plane } => {
                let f = look.plane(plane)?;
                self.copied(scope, !feature.scope.is_empty(), of, tag, &[CopyMove::Mirrored(Mirror::new(f.origin, f.z))], listed, matches!(feature.op, Op::CopiesApart { .. }))
            }
            Op::ImportStep { text, mode: Mode::Surface } => sheets(coreshape::import::step::read_step_sheets(text, tag)?),
            Op::ImportStep { text, mode } => {
                if *mode == Mode::NewBody {
                    if let Some(saved) = self.offers.iter().find(|o| o.header.mode == 0 && o.header.feature == tag && o.header.sha256 == text.sha256()) {
                        let uses = saved.uses.iter().map(|u| (u.index, saved.parts[u.part].body.clone(), u.at, u.name.clone())).collect();
                        let facts = saved.parts.iter().map(|p| (p.body.clone(), p.facts.clone())).collect();
                        return placed_parts(Imported { uses, facts: Some(facts) }, saved.notes.clone(), tag);
                    }
                }
                // Whatever can come in does, and the feature says what didn't and why, as one bad part in an assembly of
                // hundreds mustn't keep out the rest.
                let read = coreshape::import::step::read_step_each(text, tag)?;
                let notes = read.notes();
                let uses = read.uses();
                if uses.is_empty() {
                    return Err(nothing_came_in(&read));
                }
                if *mode == Mode::NewBody || uses.iter().all(|(_, b, _)| b.sheet) {
                    let named = |k: usize| read.structure.names.get(read.structure.instances[k].0).cloned();
                    let uses = uses.into_iter().map(|(k, part, at)| (k as u32, part, at, named(k))).collect();
                    return placed_parts(Imported { uses, facts: None }, notes, tag);
                }
                // Merging is only for when that's asked for.
                let solids: Vec<Body> = read.placed(tag).into_iter().map(|(_, b)| b).collect();
                let count = solids.len();
                applied(solids, *mode)
                    .map(|r| RunResult { notes, ..r })
                    .map_err(|e| {
                        if count > 1 {
                            Error::InvalidInput(format!("this file has {count} solids, and merging them into one body failed: {e}. With the mode new_body each stays a body of its own"))
                        } else {
                            e
                        }
                    })
            }
            Op::ImportStepParts { text } => {
                let read = coreshape::import::step::read_step_each(text, tag)?;
                let kept: Vec<usize> = (0..read.parts.len()).filter(|&k| read.parts[k].is_ok()).collect();
                if kept.is_empty() {
                    return Err(nothing_came_in(&read));
                }
                // Each is one part, whether it's a solid or a sheet.
                let solids: Vec<Body> = kept.iter().filter_map(|&k| read.part(k, tag)).collect();
                let names = kept.iter().map(|&k| read.structure.names.get(k).cloned()).collect();
                // Parts that are the same in the file are one body there, each a copy of it where it is.
                let copies = kept.iter().map(|&k| read.parts[k].as_ref().ok().map(|b| CopyOf { body: b.clone(), at: Frame::WORLD })).collect();
                let solids = shared(solids);
                Ok(RunResult { added: solids.to_vec(), tools: Some((solids, Mode::NewBody)), notes: read.notes(), names, copies, ..RunResult::default() })
            }
            Op::Solid { primitive, at, mode } => {
                let frame = look.placement(at)?;
                let made = match primitive {
                    Primitive::Box { dx, dy, dz } => box_solid(&frame, num(dx, env)?, num(dy, env)?, num(dz, env)?, tag)?,
                    Primitive::Cylinder { radius, height } => cylinder(&frame, num(radius, env)?, num(height, env)?, tag)?,
                    Primitive::Cone { r0, r1, height } => cone_frustum(&frame, num(r0, env)?, num(r1, env)?, num(height, env)?, tag)?,
                    Primitive::Sphere { radius } => sphere(&frame, num(radius, env)?, tag)?,
                    Primitive::Torus { major, minor } => torus(&frame, num(major, env)?, num(minor, env)?, tag)?,
                };
                applied(vec![made], *mode)
            }
            Op::Offset { distance } => {
                let d = num(distance, env)?;
                each("an offset", &|b| if b.sheet { coreshape::offset_sheet(b, d) } else { offset(b, d) })
            }
            Op::Shell { open, thickness } => {
                let t = num(thickness, env)?;
                let everything = whole().ok_or_else(|| Error::InvalidInput("a shell needs a body to work on".into()))?;
                if open.is_empty() && feature.op.asked_faces().is_none() {
                    return each("a shell", &|b| if b.sheet { Err(no_shell()) } else { shell(b, &[], t, tag) });
                }
                let picked = match feature.op.asked_faces() {
                    Some(ask) => self.found_faces(ask, feature, &everything, all, env)?,
                    None => named_faces(&everything, open)?,
                };
                only_on_sheets(all, &picked, |b| b.faces.len(), "a shell").map_err(|_| no_shell())?;
                let mut out = Changes::default();
                for (at, list) in by_body(all, scope, &picked, |b| b.faces.len()) {
                    out.settle(scope[at].0, shell(&scope[at].1, &list, t, tag).map_err(|e| on_body(e, scope[at].0, scope.len() > 1))?, tag);
                }
                Ok(out.done(None))
            }
            Op::Draft { faces, neutral, degrees } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("a draft needs a body to work on".into()))?;
                let picked = match feature.op.asked_faces() {
                    Some(ask) => self.found_faces(ask, feature, &everything, all, env)?,
                    None => named_faces(&everything, faces)?,
                };
                if picked.is_empty() {
                    return Err(Error::InvalidInput("a draft needs at least one face".into()));
                }
                let scope = &reached(feature, scope, all, &picked, |b| b.faces.len());
                let plane = look.plane(neutral)?;
                let (p, n, a) = (plane.z, plane.origin, num(degrees, env)?.to_radians());
                let mut out = Changes::default();
                for (at, list) in by_body(all, scope, &picked, |b| b.faces.len()) {
                    let work = if scope[at].1.sheet { coreshape::draft_sheet } else { draft };
                    out.settle(scope[at].0, work(&scope[at].1, &list, p, n, a).map_err(|e| on_body(e, scope[at].0, scope.len() > 1))?, tag);
                }
                Ok(out.done(None))
            }
            Op::Fillet { edges, radius, propagate } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("a fillet needs a body to work on".into()))?;
                let mut notes = Vec::new();
                let picked = self.blended_edges(edges, feature, &everything, all, env, &mut notes)?;
                let scope = &reached(feature, scope, all, &picked, |b| b.edges.len());
                let options = BlendOptions { propagate: *propagate };
                let r = num(radius, env)?;
                let mut out = Changes::default();
                let lists = by_body(all, scope, &picked, |b| b.edges.len());
                // Nothing picked is for the blend to say what it says about that.
                if lists.is_empty() {
                    let first = scope.first().ok_or_else(|| Error::InvalidInput("a fillet needs a body to work on".into()))?;
                    out.settle(first.0, fillet_with(&first.1, &[], r, options, tag)?, tag);
                }
                for (at, list) in lists {
                    let work = if scope[at].1.sheet { coreshape::fillet_sheet } else { fillet_with };
                    let list = blendable(&scope[at].1, list, "a fillet")?;
                    out.settle(scope[at].0, work(&scope[at].1, &list, r, options, tag).map_err(|e| on_body(on_edge(e, &scope[at].1, &list), scope[at].0, scope.len() > 1))?, tag);
                }
                Ok(RunResult { notes, ..out.done(None) })
            }
            Op::FilletOverflow { edges, radius: size, overflow, propagate } | Op::ChamferOverflow { edges, distance: size, overflow, propagate } => {
                let chamfers = matches!(feature.op.plain(), Op::ChamferOverflow { .. });
                let what = if chamfers { "chamfer" } else { "fillet" };
                let work = if chamfers { coreshape::chamfer_overflow } else { coreshape::fillet_overflow };
                let everything = whole().ok_or_else(|| Error::InvalidInput(format!("a {what} needs a body to work on")))?;
                let mut notes = Vec::new();
                let picked = self.blended_edges(edges, feature, &everything, all, env, &mut notes)?;
                let scope = &reached(feature, scope, all, &picked, |b| b.edges.len());
                let r = num(size, env)?;
                let lists = by_body(all, scope, &picked, |b| b.edges.len());
                if lists.is_empty() {
                    return Err(Error::InvalidInput(format!("this {what}'s edges aren't on a body it works on")));
                }
                let mut out = Changes::default();
                for (at, list) in lists {
                    if scope[at].1.sheet {
                        return Err(on_body(Error::Unsupported(format!("a {what} on a sheet can't be told yet what to do where it runs into another edge")), scope[at].0, scope.len() > 1));
                    }
                    let list = blendable(&scope[at].1, list, &format!("a {what}"))?;
                    out.settle(scope[at].0, work(&scope[at].1, &list, r, *overflow, BlendOptions { propagate: *propagate }, tag).map_err(|e| on_body(on_edge(e, &scope[at].1, &list), scope[at].0, scope.len() > 1))?, tag);
                }
                Ok(RunResult { notes, ..out.done(None) })
            }
            Op::FilletWidth { edges, width, propagate } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("a fillet needs a body to work on".into()))?;
                let mut notes = Vec::new();
                let picked = self.blended_edges(edges, feature, &everything, all, env, &mut notes)?;
                let scope = &reached(feature, scope, all, &picked, |b| b.edges.len());
                let w = num(width, env)?;
                let lists = by_body(all, scope, &picked, |b| b.edges.len());
                if lists.is_empty() {
                    return Err(Error::InvalidInput("this fillet's edges aren't on a body it works on".into()));
                }
                let mut out = Changes::default();
                for (at, list) in lists {
                    let work = if scope[at].1.sheet { coreshape::fillet_sheet_width } else { coreshape::fillet_width };
                    let list = blendable(&scope[at].1, list, "a fillet")?;
                    out.settle(scope[at].0, work(&scope[at].1, &list, w, BlendOptions { propagate: *propagate }, tag).map_err(|e| on_body(on_edge(e, &scope[at].1, &list), scope[at].0, scope.len() > 1))?, tag);
                }
                Ok(RunResult { notes, ..out.done(None) })
            }
            Op::FilletPart { edges, radius, from, to, start } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("a fillet needs a body to work on".into()))?;
                let mut notes = Vec::new();
                let picked = self.blended_edges(edges, feature, &everything, all, env, &mut notes)?;
                let scope = &reached(feature, scope, all, &picked, |b| b.edges.len());
                let part = coreshape::Part { from: from.at(env)?, to: to.at(env)?, start: start.as_ref().map(at_point).transpose()? };
                let r = num(radius, env)?;
                let lists = by_body(all, scope, &picked, |b| b.edges.len());
                if lists.is_empty() {
                    return Err(Error::InvalidInput("this fillet's edges aren't on a body it works on".into()));
                }
                let mut out = Changes::default();
                for (at, list) in lists {
                    if scope[at].1.sheet {
                        return Err(Error::Unsupported("a fillet on part of an edge isn't available on a sheet yet".into()));
                    }
                    out.settle(scope[at].0, coreshape::fillet_part(&scope[at].1, &list, r, &part, tag).map_err(|e| on_body(on_edge(e, &scope[at].1, &list), scope[at].0, scope.len() > 1))?, tag);
                }
                Ok(RunResult { notes, ..out.done(None) })
            }
            Op::FilletRadii { sets } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("a fillet needs a body to work on".into()))?;
                // Each body's edges from each set, with the set's radius.
                let mut for_body: Vec<(usize, Vec<(Vec<usize>, coreshape::Radius)>)> = Vec::new();
                let mut notes = Vec::new();
                let picks = sets.iter().map(|set| self.blended_edges(&set.edges, feature, &everything, all, env, &mut notes)).collect::<Result<Vec<_>>>()?;
                let scope = &reached(feature, scope, all, &picks.concat(), |b| b.edges.len());
                for (set, picked) in sets.iter().zip(picks) {
                    if picked.is_empty() {
                        return Err(Error::InvalidInput("one of this fillet's sets of edges has nothing in it".into()));
                    }
                    let radius = match &set.radius {
                        RadiusLaw::Constant(r) => coreshape::Radius::Constant(num(r, env)?),
                        RadiusLaw::Along { stations, start } => {
                            let mut list = Vec::with_capacity(stations.len());
                            for (at, r) in stations {
                                list.push((num(at, env)?, num(r, env)?));
                            }
                            let start = match start {
                                Some(p) => Some(at_point(p)?),
                                None => None,
                            };
                            coreshape::Radius::Along { stations: list, start }
                        }
                    };
                    for (at, list) in by_body(all, scope, &picked, |b| b.edges.len()) {
                        let list = blendable(&scope[at].1, list, "a fillet")?;
                        match for_body.iter_mut().find(|x| x.0 == at) {
                            Some(entry) => entry.1.push((list, radius.clone())),
                            None => for_body.push((at, vec![(list, radius.clone())])),
                        }
                    }
                }
                let mut out = Changes::default();
                for (at, list) in for_body {
                    let work = if scope[at].1.sheet { coreshape::fillet_sheet_radii } else { coreshape::fillet_radii };
                    let picked: Vec<usize> = list.iter().flat_map(|x| x.0.iter().copied()).collect();
                    out.settle(scope[at].0, work(&scope[at].1, &list, tag).map_err(|e| on_body(on_edge(e, &scope[at].1, &picked), scope[at].0, scope.len() > 1))?, tag);
                }
                Ok(RunResult { notes, ..out.done(None) })
            }
            Op::Chamfer { edges, distance, propagate } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("a chamfer needs a body to work on".into()))?;
                let mut notes = Vec::new();
                let picked = self.blended_edges(edges, feature, &everything, all, env, &mut notes)?;
                let scope = &reached(feature, scope, all, &picked, |b| b.edges.len());
                let options = BlendOptions { propagate: *propagate };
                let d = num(distance, env)?;
                let mut out = Changes::default();
                let lists = by_body(all, scope, &picked, |b| b.edges.len());
                if lists.is_empty() {
                    let first = scope.first().ok_or_else(|| Error::InvalidInput("a chamfer needs a body to work on".into()))?;
                    out.settle(first.0, chamfer_with(&first.1, &[], d, options, tag)?, tag);
                }
                for (at, list) in lists {
                    let work = if scope[at].1.sheet { coreshape::chamfer_sheet } else { chamfer_with };
                    let list = blendable(&scope[at].1, list, "a chamfer")?;
                    out.settle(scope[at].0, work(&scope[at].1, &list, d, options, tag).map_err(|e| on_body(on_edge(e, &scope[at].1, &list), scope[at].0, scope.len() > 1))?, tag);
                }
                Ok(RunResult { notes, ..out.done(None) })
            }
            Op::ChamferTwo { edges, flipped, propagate, .. } | Op::FilletShaped { edges, flipped, propagate, .. } | Op::FilletCurved { edges, flipped, propagate, .. } => {
                let what = if let Op::ChamferTwo { .. } = feature.op.plain() { "chamfer" } else { "fillet" };
                let everything = whole().ok_or_else(|| Error::InvalidInput(format!("a {what} needs a body to work on")))?;
                let mut notes = Vec::new();
                let picked = self.blended_edges(edges, feature, &everything, all, env, &mut notes)?;
                let scope = &reached(feature, scope, all, &picked, |b| b.edges.len());
                let options = BlendOptions { propagate: *propagate };
                let lists = by_body(all, scope, &picked, |b| b.edges.len());
                if lists.is_empty() {
                    return Err(Error::InvalidInput(format!("this {what}'s edges aren't on a body it works on")));
                }
                let turned = match flipped {
                    // One that's smooth has been left out already, whichever way round it was to be.
                    Some(edges) => {
                        let uses = everything.edge_uses();
                        let mut turned = self.picked_edges(edges, feature, &everything, all, env)?;
                        turned.retain(|e| picked.contains(e) || !coreshape::edge_is_smooth(&everything, &uses, *e));
                        turned
                    }
                    None => Vec::new(),
                };
                let mut turned = by_body(all, scope, &turned, |b| b.edges.len());
                if let Some((at, _)) = turned.iter().find(|t| !lists.iter().any(|l| l.0 == t.0)) {
                    return Err(Error::InvalidInput(format!("\"flipped\" picks edges on {}, where this {what} has none", scope[*at].0.text())));
                }
                let (one, other, flip, rho, curvature, smooth_corners) = match feature.op.plain() {
                    Op::ChamferTwo { distance, second, flip, .. } => (num(distance, env)?, num(second, env)?, *flip, None, None, false),
                    Op::FilletShaped { radius, second, flip, rho, .. } => {
                        let r = num(radius, env)?;
                        (r, second.as_ref().map_or(Ok(r), |x| num(x, env))?, *flip, rho.as_ref().map(|x| num(x, env)).transpose()?, None, false)
                    }
                    Op::FilletCurved { radius, second, flip, rho, magnitude, smooth_corners, .. } => {
                        let r = num(radius, env)?;
                        (r, second.as_ref().map_or(Ok(r), |x| num(x, env))?, *flip, rho.as_ref().map(|x| num(x, env)).transpose()?, magnitude.as_ref().map(|x| num(x, env)).transpose()?, *smooth_corners)
                    }
                    _ => return Err(Error::Internal("a blend with two sides that isn't one".into())),
                };
                let (first, second) = if flip { (other, one) } else { (one, other) };
                let moving = matches!(feature.op, Op::TwoMoving { .. });
                let work = |body: &Body, list: &[usize], turned: Vec<usize>| match (what, body.sheet) {
                    ("chamfer", false) if moving => coreshape::chamfer_two_moving(body, list, &TwoDistances { first, second, turned }, options, tag),
                    ("chamfer", true) if moving => Err(Error::Unsupported("a chamfer on a sheet can't be told yet what to do where it runs into another edge".into())),
                    ("chamfer", false) => chamfer_two(body, list, &TwoDistances { first, second, turned }, options, tag),
                    ("chamfer", true) => coreshape::chamfer_sheet_two(body, list, &TwoDistances { first, second, turned }, options, tag),
                    (_, false) => coreshape::fillet_shaped(body, list, &coreshape::FilletShape { first, second, turned, rho, curvature, smooth_corners }, options, tag),
                    (_, true) => coreshape::fillet_sheet_shaped(body, list, &coreshape::FilletShape { first, second, turned, rho, curvature, smooth_corners }, options, tag),
                };
                let mut out = Changes::default();
                for (at, list) in lists {
                    let turned = turned.iter_mut().find(|t| t.0 == at).map(|t| std::mem::take(&mut t.1)).unwrap_or_default();
                    let list = blendable(&scope[at].1, list, &format!("a {what}"))?;
                    out.settle(scope[at].0, work(&scope[at].1, &list, turned).map_err(|e| on_body(on_edge(e, &scope[at].1, &list), scope[at].0, scope.len() > 1))?, tag);
                }
                Ok(RunResult { notes, ..out.done(None) })
            }
            Op::Transform { motion, copy } => {
                if scope.is_empty() {
                    return Err(Error::InvalidInput("there is no body to move".into()));
                }
                let m = match motion {
                    Motion::Translate { by } => Frame::translation(at_point(by)?),
                    Motion::Rotate { axis, degrees } => {
                        let (q, d) = look.line(axis)?;
                        Frame::rotation(q, d, num(degrees, env)?.to_radians())
                    }
                    Motion::Frames { from, to } => look.placement(to)?.compose(&look.placement(from)?.inverse()),
                    Motion::Scale { .. } | Motion::Stretch { .. } => {
                        let k = match motion {
                            Motion::Scale { factor, .. } | Motion::Stretch { factor, .. } => num(factor, env)?,
                            _ => unreachable!("a scale or a stretch"),
                        };
                        let resize: Box<dyn Fn(&Body) -> Result<Body>> = match motion {
                            Motion::Stretch { axis, .. } => {
                                let (q, d) = look.line(axis)?;
                                Box::new(move |b: &Body| b.stretched(q, d, k))
                            }
                            Motion::Scale { point, .. } => {
                                let c = look.point(point)?;
                                Box::new(move |b: &Body| b.scaled(c, k))
                            }
                            _ => unreachable!("a scale or a stretch"),
                        };
                        let mut out = Changes::default();
                        // A hole scaled isn't the one its callout describes.
                        let mut gone: Vec<HoleId> = Vec::new();
                        for (n, (id, body)) in scope.iter().enumerate() {
                            if !*copy {
                                gone.extend(listed_on(body));
                            }
                            let mut scaled = resize(body).map_err(|e| on_body(e, *id, scope.len() > 1))?;
                            if *copy {
                                scaled.mark_copy(tag, n as u32 + 1);
                                out.added.push(Arc::new(scaled));
                            } else {
                                out.changed.push((*id, Some(Arc::new(scaled))));
                            }
                        }
                        return Ok(RunResult { listed_gone: gone, ..out.done(None) });
                    }
                };
                let mut out = Changes::default();
                let place = CopyMove::Moved(m);
                let (mut once, mut gone): (Listed, Vec<HoleId>) = (Listed::default(), Vec::new());
                for (k, (id, body)) in scope.iter().enumerate() {
                    let mut moved = place.body(body);
                    let on = listed_on(body);
                    let step = copy.then_some(CopyStep { feature: tag, index: k as u32 + 1 });
                    once.extend(listed.placed(Some(&on), &place, step));
                    if *copy {
                        moved.mark_copy(tag, k as u32 + 1);
                        out.added.push(Arc::new(moved));
                    } else {
                        out.changed.push((*id, Some(Arc::new(moved))));
                        gone.extend(on);
                    }
                }
                // A hole through several parts that all moved is still one hole, and through one that stayed, it's in both places.
                if !*copy {
                    once.once();
                    let stayed: HashSet<HoleId> = all.iter().filter(|h| !scope.iter().any(|(id, _)| *id == h.id)).flat_map(|h| listed_on(&h.body)).collect();
                    gone.retain(|id| !stayed.contains(id));
                    gone.sort();
                    gone.dedup();
                }
                Ok(RunResult { listed: once, listed_gone: gone, ..out.done(None) })
            }
            Op::DeleteBodies => {
                if feature.scope.is_empty() {
                    return Err(Error::InvalidInput("deleting bodies has to name them".into()));
                }
                let mut out = Changes::default();
                out.changed = scope.iter().map(|(id, _)| (*id, None)).collect();
                Ok(out.done(None))
            }
            Op::BooleanBodies { operation, tools, keep_tools } => self.boolean_of_bodies(feature, scope, all, *operation, tools, *keep_tools),
            Op::Fill { sketch, regions } => {
                let mut made = Vec::new();
                for (order, id) in sketches_of(*sketch, regions)?.iter().enumerate() {
                    let out = sketch_output(id)?;
                    for (p, region) in profiles_taken(*id, order, &out, regions, false, "a fill")? {
                        made.push(with_region(fill(&p, &out.frame, tag).map_err(|e| from_another(e, *id, *sketch))?, region));
                    }
                }
                sheets(made)
            }
            Op::CopyFaces { faces } => {
                let everything = whole().ok_or_else(|| Error::InvalidInput("copying faces needs a body to take them from".into()))?;
                let picked = listed_faces(&everything, faces)?;
                let mut made = Vec::new();
                for (at, list) in by_body(all, scope, &picked, |b| b.faces.len()) {
                    let mut copy = sheet_from_faces(&scope[at].1, &list)?;
                    // A face's name covers its copies, and its key tells them apart.
                    copy.mark_copy(tag, 1);
                    made.push(copy);
                }
                sheets(made)
            }
            Op::Sew { tolerance } => {
                let tolerance = tolerance.as_ref().map_or(Ok(1e-6), |t| num(t, env))?;
                let list: Vec<&(BodyId, Arc<Body>)> = scope.iter().filter(|(_, b)| !feature.scope.is_empty() || b.sheet).collect();
                if list.is_empty() {
                    return Err(Error::InvalidInput("there's no sheet here to sew".into()));
                }
                let bodies: Vec<&Body> = list.iter().map(|(_, b)| b.as_ref()).collect();
                let made = sew(&bodies, tolerance)?;
                let mut out = Changes::default();
                out.settle(list[0].0, made, tag);
                for (id, _) in &list[1..] {
                    out.changed.push((*id, None));
                }
                Ok(out.done(None))
            }
            Op::Trim { tool, keep } => {
                let own = match tool {
                    TrimTool::Body(id) | TrimTool::ExtendedBody(id) => Some(*id),
                    _ => None,
                };
                let list: Vec<&(BodyId, Arc<Body>)> = scope.iter().filter(|(id, b)| !feature.scope.is_empty() || (b.sheet && own != Some(*id))).collect();
                if list.is_empty() {
                    return Err(Error::InvalidInput("there's no sheet here to trim".into()));
                }
                if list.iter().any(|(id, _)| own == Some(*id)) {
                    return Err(Error::InvalidInput("a sheet can't be trimmed by itself".into()));
                }
                let mut cut = false;
                let mut out = Changes::default();
                for (id, sheet) in list {
                    let (outside, inside) = trim_parts(sheet, tool, *keep, all, &|r| look.plane(r), &sketch_output).map_err(|e| on_body(e, *id, scope.len() > 1))?;
                    match (outside, inside) {
                        (Some(a), Some(b)) => {
                            out.settle(*id, a, tag);
                            out.added.extend(b.solids().into_iter().filter(|p| !p.faces.is_empty()).map(Arc::new));
                        }
                        (Some(a), None) | (None, Some(a)) => out.settle(*id, a, tag),
                        (None, None) if !feature.scope.is_empty() => {
                            return Err(Error::InvalidInput(format!("the cutting sheet doesn't reach across body {}, so it has no sides there to keep. \"extend\" carries it on until it does", id.text())));
                        }
                        (None, None) => continue,
                    }
                    cut = true;
                }
                if !cut {
                    return Err(Error::InvalidInput("the cutting sheet doesn't reach across any sheet here. \"extend\" carries it on until it does".into()));
                }
                Ok(out.done(None))
            }
            Op::Hole { at, spec, end, from_sketch, opposite, numbers } => {
                let drilled = hole::drill(self, &look, at, numbers, spec, end, *from_sketch, *opposite, scope, all, env, feature.id)?;
                let done = combined(scope, drilled.tools.clone(), Mode::Remove, tag)?;
                if done.changed.is_empty() {
                    return Err(Error::InvalidInput("the holes don't go into any part".into()));
                }
                // A hole from a sketch inside a part can stop short of every face, and leave a hollow nothing reaches.
                let voids = |b: &Body| b.shells.len().saturating_sub(b.solid_count());
                for (id, now) in &done.changed {
                    let before = scope.iter().find(|(s, _)| s == id).map_or(0, |(_, b)| voids(b));
                    if now.as_ref().is_some_and(|b| voids(b) > before) {
                        return Err(Error::InvalidInput(format!("a hole would leave a hollow inside part {}, as it starts inside it and doesn't come out: start it from the part, not the sketch", id.text())));
                    }
                }
                Ok(RunResult { listed: Listed { holes: drilled.callouts, ..Listed::default() }, notes: drilled.notes, ..done.done(Some((shared(drilled.tools), Mode::Remove))) })
            }
            Op::Gear { spec, mode } => {
                let made = gear::make(spec, &look, env, feature.id)?;
                let listed = Listed { gears: vec![made.callout], ..Listed::default() };
                Ok(RunResult { listed, notes: made.notes, ..applied(vec![made.body], *mode)? })
            }
            Op::Rib { sketch, thickness, direction, flip, extend } => {
                let out = sketch_output(sketch)?;
                let parts: Vec<Body> = scope.iter().filter(|(_, b)| !b.sheet).map(|(_, b)| (**b).clone()).collect();
                let made = rib::ribs(&out.open, &out.frame, &parts, num(thickness, env)?, *direction, *flip, *extend, tag)?;
                let region = |k: u32| if out.by_entity { 0 } else { k };
                applied(made.into_iter().map(|(b, k)| thin_tagged(b, region(k), tag)).collect(), Mode::Add)
            }
            Op::Split { tool, keep_tool } => {
                let by = match tool {
                    SplitTool::Plane(p) => p.describe(),
                    SplitTool::Face(key) => format!("the surface of {}", key.text()),
                    SplitTool::Body(id) => format!("body {}", id.text()),
                };
                let tool_body = match tool {
                    SplitTool::Body(id) => {
                        let h = all.iter().find(|h| h.id == *id).ok_or_else(|| Error::InvalidInput(format!("it splits with body {}, which isn't there at this point", id.text())))?;
                        Some((h.id, h.body.clone()))
                    }
                    _ => None,
                };
                let named = !feature.scope.is_empty();
                let mut out = Changes::default();
                for (id, body) in scope {
                    if tool_body.as_ref().is_some_and(|t| t.0 == *id) {
                        continue;
                    }
                    let bounds = body.aabb();
                    // A solid to cut by, whose inside is what keeps the part's name, or a sheet, whose front does.
                    let (cutter, along_sheet) = match tool {
                        SplitTool::Plane(p) => (half_space(&look.plane(p)?, &bounds, tag)?, false),
                        SplitTool::Face(key) => face_cutter(&look, key, &bounds, tag).map_err(|e| Error::InvalidInput(format!("splitting along {}: {e}", key.text())))?,
                        SplitTool::Body(_) => {
                            let b = &tool_body.as_ref().expect("a body").1;
                            ((**b).clone(), b.sheet)
                        }
                    };
                    let (inside, outside) = match (along_sheet, body.sheet) {
                        (false, true) => (trim_sheet(body, &cutter, Keep::Inside)?, trim_sheet(body, &cutter, Keep::Outside)?),
                        (false, false) => (intersect(body, &cutter).map_err(|e| on_body(e, *id, scope.len() > 1))?, subtract(body, &cutter).map_err(|e| on_body(e, *id, scope.len() > 1))?),
                        (true, false) => split_by_sheet(body, &cutter).map_err(|e| on_body(e, *id, scope.len() > 1))?,
                        (true, true) => coreshape::boolean::split_sheet_by_sheet(body, &cutter).map_err(|e| on_body(e, *id, scope.len() > 1))?,
                    };
                    if inside.faces.is_empty() || outside.faces.is_empty() {
                        if named {
                            return Err(Error::InvalidInput(format!("{by} doesn't cut through body {}: it's all on one side", id.text())));
                        }
                        continue;
                    }
                    out.settle(*id, inside, tag);
                    out.added.extend(outside.solids().into_iter().filter(|p| !p.faces.is_empty()).map(Arc::new));
                }
                if out.changed.is_empty() {
                    return Err(Error::InvalidInput(format!("{by} doesn't cut through any part")));
                }
                if !keep_tool {
                    if let Some((id, _)) = tool_body {
                        out.changed.push((id, None));
                    }
                }
                Ok(out.done(None))
            }
            Op::Plane { def, flip } => Ok(RunResult { plane: Some(look.def(def, *flip)?), ..RunResult::default() }),
            Op::SheetMetal { sketch, depth, flip, regions, .. } => {
                if let [pick, rest @ ..] = regions.as_slice() {
                    if !rest.is_empty() {
                        return Err(Error::InvalidInput(format!("sheet metal is made from one region, and {} are picked. Make a part from each, or add the others as tabs", regions.len())));
                    }
                    let out = sketch_output(&pick.sketch)?;
                    let Sheet { t, .. } = sheet_settings(&feature.op, feature.id, env)?;
                    let picked = picked_profiles(pick.sketch, &out, regions)?;
                    let plate = extrude(&picked[0], &out.frame, if *flip { -t } else { t }, tag)?;
                    return applied(vec![name_edge_walls(plate, tag, 0, &out)], Mode::NewBody);
                }
                let out = sketch_output(sketch)?;
                let Sheet { t, r, .. } = sheet_settings(&feature.op, feature.id, env)?;
                let body = match (out.profiles.as_slice(), out.open.as_slice()) {
                    ([region], []) => extrude(region, &out.frame, if *flip { -t } else { t }, tag)?,
                    ([], [chain]) => {
                        let depth = depth.as_ref().ok_or_else(|| {
                            Error::InvalidInput("sheet metal from a chain of lines needs a depth: how far its walls go along the sketch's normal".into())
                        })?;
                        let d = num(depth, env)?;
                        if !(d.abs() >= MIN_FEATURE) {
                            return Err(Error::InvalidInput(format!("a sheet metal chain's depth can't be {d}")));
                        }
                        let chain = self.chain_of(feature, chain, t, r, env)?;
                        feature.op.choices().check_bends(chain.bends())?;
                        extrude(&chain.profile, &out.frame, d, tag)?
                    }
                    ([], []) => return Err(Error::InvalidInput("the sketch has nothing to make sheet metal from".into())),
                    (regions, chains) => {
                        return Err(Error::InvalidInput(format!(
                            "sheet metal comes from one region or one chain of lines, and this sketch has {} regions and {} chains",
                            regions.len(),
                            chains.len()
                        )))
                    }
                };
                applied(vec![body], Mode::NewBody)
            }
            Op::Flange { .. } | Op::Hem { .. } => self.fold_edges(feature, all, scope, env, tag),
            Op::Convert { .. } => self.run_convert(feature, all, scope, env),
            Op::Join { .. } => self.run_join(feature, all, scope, env),
            Op::Rip { .. } => self.run_rip(feature, scope, env),
            Op::Tab { sketch } => {
                let drawn = sketch_output(sketch)?;
                let regions = drawn.closed(*sketch, "a tab")?;
                let several = scope.len() > 1;
                let mut parts: Vec<(BodyId, Body, Sheet, bool)> =
                    scope.iter().filter_map(|(id, b)| self.sheet_of(b, env).ok().map(|s| (*id, (**b).clone(), s, false))).collect();
                if parts.is_empty() {
                    return Err(Error::InvalidInput("a tab needs a sheet metal part to go on".into()));
                }
                for (i, region) in regions.iter().enumerate() {
                    let mut took = false;
                    for (id, body, sheet, touched) in parts.iter_mut() {
                        let joined = sheet_metal::tab(body, region, &drawn.frame, sheet.t, self.tab_relief(feature, sheet, env)?, tag, &|b| with_region(b, i as u32)).map_err(|e| on_body(e, *id, several))?;
                        if let Some(joined) = joined {
                            (*body, *touched, took) = (joined, true, true);
                            break;
                        }
                    }
                    if !took {
                        return Err(Error::InvalidInput(format!(
                            "region {i} of the tab doesn't reach a sheet metal wall in its plane: draw it on the plane of a wall's face, overlapping or meeting the wall"
                        )));
                    }
                }
                let mut out = Changes::default();
                for (id, body, _, touched) in parts {
                    if touched {
                        out.settle(id, body, tag);
                    }
                }
                Ok(out.done(None))
            }
            Op::Bend { sketch, degrees, bend_radius, position, flip, right } => {
                let drawn = sketch_output(sketch)?;
                let line = match (drawn.profiles.as_slice(), drawn.open.as_slice()) {
                    ([], [wire]) if wire.segs.len() == 1 => match wire.segs[0].geom {
                        SegGeom::Line { a, b } => Some((a, b)),
                        _ => None,
                    },
                    _ => None,
                };
                let Some((a, b)) = line else {
                    return Err(Error::InvalidInput(format!(
                        "a bend goes along the one line in its sketch, and this sketch has {} regions and {} chains of curves",
                        drawn.profiles.len(),
                        drawn.open.len()
                    )));
                };
                let angle = degrees.as_ref().map_or(Ok(90.0), |e| num(e, env))?.to_radians();
                let several = scope.len() > 1;
                let middle = drawn.frame.to_world(v3((a.x + b.x) / 2.0, (a.y + b.y) / 2.0, 0.0));
                let mut out = Changes::default();
                for (id, body) in scope {
                    let Ok(sheet) = self.sheet_of(body, env) else { continue };
                    if !body.aabb().inflated(4.0 * TOL).contains(middle) {
                        continue;
                    }
                    let radius = bend_radius.as_ref().map_or(Ok(sheet.r), |e| num(e, env))?;
                    let own = feature.op.choices();
                    own.check_bends(1)?;
                    let (radius, k_factor) = (own.radius(0, radius, env)?, own.k_factor(0, sheet.k, env)?);
                    let size = sheet_metal::LineBend { angle, radius, thickness: sheet.t, k_factor, position: *position, flip: *flip, right: *right };
                    if let Some(bent) = sheet_metal::bend_along(body, &drawn.frame, a, b, &size, tag).map_err(|e| on_body(e, *id, several))? {
                        out.settle(*id, bent, tag);
                    }
                }
                if out.changed.is_empty() {
                    return Err(Error::InvalidInput("the line to bend along isn't on the plane of a sheet metal wall".into()));
                }
                Ok(out.done(None))
            }
        }
    }

    /// A Boolean between bodies. As in Onshape, bodies that don't meet are refused, and without `keep_tools` the tools go.
    fn boolean_of_bodies(&self, feature: &Feature, scope: &[(BodyId, Arc<Body>)], all: &[Held], operation: BodyBoolean, tools: &[BodyId], keep_tools: bool) -> Result<RunResult> {
        let tag = feature.id.0;
        let mut tool_bodies: Vec<(BodyId, Arc<Body>)> = Vec::with_capacity(tools.len());
        for id in tools {
            let h = all.iter().find(|h| h.id == *id).ok_or_else(|| Error::InvalidInput(format!("it uses body {}, which isn't there at this point", id.text())))?;
            tool_bodies.push((h.id, h.body.clone()));
        }
        if scope.iter().chain(&tool_bodies).any(|(_, b)| b.sheet) {
            return boolean_with_sheets(feature, scope, &tool_bodies, operation, keep_tools);
        }
        let mut out = Changes::default();
        match operation {
            BodyBoolean::Subtract => {
                if feature.scope.is_empty() {
                    return Err(Error::InvalidInput("subtracting has to name its targets".into()));
                }
                if tool_bodies.is_empty() {
                    return Err(Error::InvalidInput("subtracting needs at least one tool".into()));
                }
                let mut reached = false;
                for (id, target) in scope {
                    let near: Vec<Body> = tool_bodies.iter().filter(|(t, b)| t != id && boxes_meet(target, b)).map(|(_, b)| (**b).clone()).collect();
                    if near.is_empty() {
                        continue;
                    }
                    let made = boolean_many(target, &near, BoolOp::Subtract)?;
                    // Most cuts are clear without a volume.
                    let cut = || near.iter().any(|tool| coreshape::boolean::clearly_overlap(target, tool));
                    if made.faces.is_empty() || cut() || coreshape::mass::volume_changed(target, &made, 1e-9) {
                        reached = true;
                        out.settle(*id, made, tag);
                    }
                }
                if !reached {
                    return Err(Error::InvalidInput("the tools don't reach the targets, so there's nothing to subtract".into()));
                }
                if !keep_tools {
                    for (id, _) in &tool_bodies {
                        if !out.changed.iter().any(|(c, _)| c == id) {
                            out.changed.push((*id, None));
                        }
                    }
                }
            }
            BodyBoolean::Union | BodyBoolean::Intersect => {
                let mut list: Vec<(BodyId, Arc<Body>)> = scope.to_vec();
                for t in &tool_bodies {
                    if !list.iter().any(|(id, _)| *id == t.0) {
                        list.push(t.clone());
                    }
                }
                if list.len() < 2 {
                    return Err(Error::InvalidInput("a Boolean needs at least two bodies".into()));
                }
                let mut made = (*list[0].1).clone();
                for (_, next) in &list[1..] {
                    made = match operation {
                        BodyBoolean::Union => union(&made, next)?,
                        _ => intersect(&made, next)?,
                    };
                }
                match operation {
                    BodyBoolean::Union if made.solid_count() >= list.len() => return Err(Error::InvalidInput("these bodies don't touch, so there's nothing to join".into())),
                    BodyBoolean::Intersect if made.faces.is_empty() => return Err(Error::InvalidInput("these bodies don't overlap, so nothing is left of them".into())),
                    _ => {}
                }
                if keep_tools {
                    out.added = made.solids().into_iter().map(Arc::new).collect();
                } else {
                    out.settle(list[0].0, made, tag);
                    for (id, _) in &list[1..] {
                        out.changed.push((*id, None));
                    }
                }
            }
        }
        Ok(out.done(None))
    }

    /// The bodies a feature acts on, if it says: for copies of others, those that they do, if that's the same for all of them.
    fn acts_on(&self, id: FeatureId) -> Result<Option<Vec<BodyId>>> {
        let Some(f) = self.feature(id) else { return Ok(None) };
        if !f.scope.is_empty() {
            return Ok(Some(f.scope.clone()));
        }
        let (Op::Pattern { of, .. } | Op::Mirror { of, .. }) = &f.op else { return Ok(None) };
        let mut each = of.iter().map(|o| self.acts_on(*o)).collect::<Result<Vec<_>>>()?;
        each.dedup();
        if each.len() > 1 {
            return Err(Error::InvalidInput(format!("f{} copies features that act on different parts, so its copies can't be copied as one: copy those features themselves, or say with \"bodies\" what the copies act on", id.0)));
        }
        Ok(each.pop().flatten())
    }

    /// Copies added: of listed features' solids, applied as they were, or of each body acted on if none are listed.
    /// `copies` makes the images of one solid. A copy that doesn't touch what it was copied from is a body of its own.
    /// Each feature's copies act on the bodies that one acts on, unless the feature that copies names its own (`named`).
    /// With `apart`, every copy of a body is one of its own, whatever it touches.
    #[allow(clippy::too_many_arguments)]
    fn copied(&self, scope: &[(BodyId, Arc<Body>)], named: bool, of: &[FeatureId], feature: u32, places: &[CopyMove], listed: &Listed, apart: bool) -> Result<RunResult> {
        if apart && !of.is_empty() {
            return Err(Error::InvalidInput("\"mode\" is for copies of whole parts, with no \"of\": copies of a feature do what that feature does, so give the feature itself \"new_body\" for copies that stay apart".into()));
        }
        // Copies of sheets come out as sheets, whatever else is there or isn't.
        let only_sheets = !of.is_empty() && of.iter().all(|id| self.cache.get(id).and_then(|c| c.tools.as_ref()).is_some_and(|(tools, _)| tools.iter().all(|b| b.sheet)));
        if scope.is_empty() && !only_sheets {
            return Err(Error::InvalidInput("there is no body yet to copy".into()));
        }
        // Numbered from 1, since the original is copy 0 and has no mark.
        let copies = |b: &Body| -> Vec<Body> {
            let mut made: Vec<Body> = places.iter().map(|p| p.body(b)).collect();
            for (k, copy) in made.iter_mut().enumerate() {
                copy.mark_copy(feature, k as u32 + 1);
            }
            made
        };
        // What was copied brings its holes and gears along.
        let mut copied = Listed::default();
        let mut bring = |list: &Listed, only: Option<&HashSet<HoleId>>| {
            for (k, p) in places.iter().enumerate() {
                copied.extend(list.placed(only, p, Some(CopyStep { feature, index: k as u32 + 1 })));
            }
        };
        let mut out = Changes::default();
        if apart {
            let each: Vec<Vec<Arc<Body>>> = scope.iter().map(|(_, body)| copies(body).into_iter().map(Arc::new).collect()).collect();
            // Copy by copy, so that one more copy leaves the names of those before it.
            out.added = (0..places.len()).flat_map(|k| each.iter().map(move |made| made[k].clone())).collect();
            for (_, body) in scope {
                bring(listed, Some(&listed_on(body)));
            }
            let tools = Some((Arc::new(out.added.clone()), Mode::NewBody));
            return Ok(RunResult { listed: copied, ..out.done(tools) });
        }
        if of.is_empty() {
            for (id, body) in scope {
                out.settle(*id, boolean_many(body, &copies(body), BoolOp::Union)?, feature);
                bring(listed, Some(&listed_on(body)));
            }
            return Ok(RunResult { listed: copied, ..out.done(None) });
        }
        // What each body is by now, as one listed feature's copies can land on what another's did.
        let mut current: Vec<(BodyId, Arc<Body>)> = scope.to_vec();
        let mut gone: Vec<BodyId> = Vec::new();
        let mut touched: Vec<BodyId> = Vec::new();
        let mut notes: Vec<String> = Vec::new();
        let mut missed: Vec<(FeatureId, usize)> = Vec::new();
        let (mut modes, mut all_made, mut mixed): (Vec<Mode>, Vec<Arc<Body>>, bool) = (Vec::new(), Vec::new(), false);
        for id in of {
            if self.feature(*id).is_some_and(|f| f.suppressed) {
                return Err(Error::InvalidInput(format!("f{} is suppressed, so it can't be copied", id.0)));
            }
            let (tools, mode) = self
                .cache
                .get(id)
                .and_then(|c| c.tools.clone())
                .ok_or_else(|| Error::InvalidInput(format!("f{} makes no solid to copy: it must be an extrude, revolve, sweep, solid, or a pattern or mirror of those", id.0)))?;
            let made: Vec<Arc<Body>> = tools.iter().flat_map(|b| copies(b)).map(Arc::new).collect();
            if let Some(c) = self.cache.get(id) {
                bring(&c.listed, None);
            }
            // Another pattern can copy these in turn, each doing what the feature it came from did.
            if modes.iter().all(|m| *m == mode) {
                modes.push(mode);
                all_made.extend(made.iter().cloned());
            } else {
                mixed = true;
            }
            if mode == Mode::NewBody {
                out.added.extend(made);
                continue;
            }
            let on = if named { None } else { self.acts_on(*id)? };
            let mut within = current.clone();
            if let Some(on) = &on {
                within.retain(|(c, _)| on.contains(c));
                if within.is_empty() {
                    // Joined into another by now, say. A document saved like that goes on as it did.
                    within = current.clone();
                    let gone = on.iter().map(|b| b.text()).collect::<Vec<_>>().join(", ");
                    notes.push(format!("f{} acts on {gone}, which isn't there any more, so its copies act on every part: \"bodies\" says which they should", id.0));
                }
            }
            let step = combined(&within, made.iter().map(|b| b.as_ref().clone()).collect(), mode, feature)?;
            if mode == Mode::Remove {
                missed.extend(copies_in_the_air(&within, &step, &made, places.len(), feature).into_iter().map(|k| (*id, k)));
            }
            for (changed, now) in step.changed {
                match now {
                    Some(body) => {
                        if let Some(entry) = current.iter_mut().find(|(c, _)| *c == changed) {
                            entry.1 = body;
                        }
                        if !touched.contains(&changed) {
                            touched.push(changed);
                        }
                    }
                    None => {
                        current.retain(|(c, _)| *c != changed);
                        gone.push(changed);
                    }
                }
            }
            out.added.extend(step.added);
        }
        for id in touched {
            if let Some((_, body)) = current.iter().find(|(c, _)| *c == id) {
                out.changed.push((id, Some(body.clone())));
            }
        }
        out.changed.extend(gone.into_iter().map(|id| (id, None)));
        for id in of {
            let which: Vec<String> = missed.iter().filter(|m| m.0 == *id).map(|m| m.1.to_string()).collect();
            // All of them missing is a feature that did nothing, if it has no other, and that's said anyway.
            if !which.is_empty() && (which.len() < places.len() || of.len() > 1) {
                let (s, they) = if which.len() == 1 { ("y", "it removes") } else { ("ies", "they remove") };
                notes.push(format!("cop{s} {} of f{}: there's nothing where {they}", which.join(", "), id.0));
            }
        }
        // Patterns of a cut and an add together can't be copied as one, and that's refused when something tries.
        let tools = modes.first().filter(|_| !mixed).map(|mode| (Arc::new(all_made), *mode));
        Ok(RunResult { listed: copied, notes, ..out.done(tools) })
    }

    // ----- Saving and loading -----

    /// The document as a JSON value.
    pub fn to_json(&self) -> Value {
        self.to_json_omitting(usize::MAX)
    }

    /// The document as `to_json` gives it, with the text of each file longer than `limit` bytes given as `{"bytes": n,
    /// "sha256": "..."}` in its place, for an app to keep apart from the document. The text keeps its SHA-256, so that's
    /// worked out once.
    pub fn to_json_omitting(&self, limit: usize) -> Value {
        let feature = |f: &Feature| {
            let mut saved = f.clone();
            let left_out = match &mut saved.op {
                Op::ImportStep { text, .. } | Op::ImportStepParts { text } if text.len() > limit => Some(std::mem::take(text)),
                _ => None,
            };
            let mut v = feature_value(&saved);
            if let (Some(text), Value::Obj(items)) = (left_out, &mut v) {
                if let Some((_, slot)) = items.iter_mut().find(|(k, _)| k == "text") {
                    *slot = Value::obj(vec![("bytes", Value::Num(text.len() as f64)), ("sha256", Value::str(text.sha256()))]);
                }
            }
            v
        };
        let doc = Value::obj(vec![
            ("format", Value::str(FORMAT)),
            ("version", Value::Num(FORMAT_VERSION)),
            ("units", Value::str("mm")),
            ("next_id", Value::Num(self.next_id as f64)),
            (
                "parameters",
                Value::Arr(
                    self.params
                        .iter()
                        .map(|p| Value::obj(vec![("name", Value::str(&p.name)), ("value", expr_value(&p.value))]))
                        .collect(),
                ),
            ),
            ("features", Value::Arr(self.features.iter().map(feature).collect())),
        ]);
        with_app(doc, self.app.as_ref())
    }

    /// The text of every file the features keep, such as imported STEP files'.
    pub fn file_texts(&self) -> impl Iterator<Item = &FileText> {
        self.features.iter().filter_map(|f| match &f.op {
            Op::ImportStep { text, .. } | Op::ImportStepParts { text } => Some(text),
            _ => None,
        })
    }

    /// The document as the text of a file.
    pub fn save_text(&self) -> String {
        self.to_json().to_pretty()
    }

    /// Reads a document from file text. Rejects anything it doesn't fully understand: an
    /// edit that silently dropped part of someone's model would be worse than an error.
    pub fn load_text(text: &str) -> Result<Document> {
        let v = json::parse(text).map_err(|e| Error::InvalidInput(format!("not valid JSON: {e}")))?;
        Document::from_json(&v)
    }

    pub fn from_json(v: &Value) -> Result<Document> {
        let bad = |what: &str| Error::InvalidInput(what.to_string());
        if v.get("format").and_then(Value::as_str) != Some(FORMAT) {
            return Err(bad("this is not a CoreShape document"));
        }
        let version = v.get("version").and_then(Value::as_f64).ok_or_else(|| bad("the document has no version"))?;
        if version != FORMAT_VERSION {
            return Err(Error::InvalidInput(format!(
                "this document is format version {version}, and this kernel reads version {FORMAT_VERSION}"
            )));
        }
        known_keys(v, &["format", "version", "units", "next_id", "parameters", "features", "app"])?;
        if let Some(units) = v.get("units").and_then(Value::as_str) {
            if units != "mm" {
                return Err(Error::InvalidInput(format!("units \"{units}\" are not supported")));
            }
        }
        let mut doc = Document::new();
        doc.app = v.get("app").cloned();
        for p in v.get("parameters").and_then(Value::as_array).unwrap_or(&[]) {
            known_keys(p, &["name", "value"])?;
            let name = p.get("name").and_then(Value::as_str).ok_or_else(|| bad("a parameter has no name"))?;
            if !valid_name(name) {
                return Err(Error::InvalidInput(format!("\"{name}\" can't be a parameter name")));
            }
            if doc.params.iter().any(|q| q.name == name) {
                return Err(Error::InvalidInput(format!("parameter \"{name}\" appears twice")));
            }
            let value = read_expr(p.get("value").ok_or_else(|| bad("a parameter has no value"))?)?;
            doc.params.push(Parameter { name: name.to_string(), value });
        }
        doc.environment()?;
        let mut max_id = 0;
        for f in v.get("features").and_then(Value::as_array).unwrap_or(&[]) {
            let feature = read_feature(f)?;
            if feature.id.0 == 0 {
                return Err(bad("feature ids start at 1"));
            }
            if doc.features.iter().any(|g| g.id == feature.id) {
                return Err(Error::InvalidInput(format!("feature id {} appears twice", feature.id.0)));
            }
            if !feature.scope.is_empty() && feature.op.is_reference() {
                return Err(Error::InvalidInput(format!("feature f{} is a {}, which doesn't act on a body", feature.id.0, feature.op.kind())));
            }
            for r in feature.references() {
                if !doc.features.iter().any(|g| g.id == r) {
                    return Err(Error::InvalidInput(format!(
                        "feature f{} refers to f{}, which doesn't come before it",
                        feature.id.0, r.0
                    )));
                }
            }
            Self::check_sketch_refs(&feature.op, &doc.features)?;
            max_id = max_id.max(feature.id.0);
            doc.features.push(feature);
        }
        let next = v.get("next_id").and_then(Value::as_f64).unwrap_or(0.0);
        // Ids are never reused, so this must stay above every id ever handed out.
        doc.next_id = (max_id + 1).max(if next.is_finite() && next >= 0.0 && next < u32::MAX as f64 { next as u32 } else { 0 });
        Ok(doc)
    }
}

/// Kernel profiles from a solved sketch's closed regions. Each segment's id is its entity's id, or for one along an edge of the
/// sketch's face, a number from 1,000,000,000 up, and for one of another sketch, from 2,000,000,000 up.
pub fn profiles_from_regions(regions: &[coreshape_sketch::Region]) -> Vec<Profile> {
    regions
        .iter()
        .map(|r| Profile { outer: wire_from_loop(&r.outer), holes: r.holes.iter().map(wire_from_loop).collect() })
        .collect()
}

/// The solver meets its equations to 1e-9 mm, so neighbouring ends can differ by that much. Here
/// each joint gets one position, taken from an arc where there is one, since an arc's ends follow
/// from its angles and can't be moved.
fn wire_from_loop(l: &coreshape_sketch::Loop) -> Wire {
    wire_from_segs(&l.segs, true)
}

/// A chain of a sketch's pieces as a kernel wire. Open, its two ends are where its pieces say.
fn wire_from_segs(pieces: &[coreshape_sketch::Seg], closed: bool) -> Wire {
    use coreshape_sketch::SegKind;
    let n = pieces.len();
    let joint = |i: usize| -> Vec2 {
        let (s, next) = (&pieces[i], &pieces[(i + 1) % n]);
        let p = match (&s.kind, &next.kind) {
            (SegKind::Arc { .. } | SegKind::Ellipse { .. } | SegKind::Spline { .. }, _) => s.end(),
            (_, SegKind::Arc { .. } | SegKind::Ellipse { .. } | SegKind::Spline { .. }) => next.start(),
            _ => s.end(),
        };
        v2(p[0], p[1])
    };
    let mut segs = Vec::with_capacity(n);
    for (i, s) in pieces.iter().enumerate() {
        let id = match (s.entity.face_edge(), s.entity.other()) {
            (Some(k), _) => imprint::EDGE_IDS + k as u32,
            (_, Some(k)) => others::OTHER_IDS + k as u32,
            _ => s.entity.0,
        };
        match s.kind {
            SegKind::Line { .. } => {
                let a = if !closed && i == 0 { v2(s.start()[0], s.start()[1]) } else { joint((i + n - 1) % n) };
                let b = if !closed && i + 1 == n { v2(s.end()[0], s.end()[1]) } else { joint(i) };
                segs.push(Seg { geom: SegGeom::Line { a, b }, id });
            }
            SegKind::Arc { center, radius, a0, a1 } => {
                let center = v2(center[0], center[1]);
                if (a1 - a0).abs() >= TAU - 1e-9 {
                    // A whole circle is two halves, as the kernel draws one.
                    let middle = (a0 + a1) / 2.0;
                    segs.push(Seg { geom: SegGeom::Arc { center, radius, a0, a1: middle }, id });
                    segs.push(Seg { geom: SegGeom::Arc { center, radius, a0: middle, a1 }, id });
                } else {
                    segs.push(Seg { geom: SegGeom::Arc { center, radius, a0, a1 }, id });
                }
            }
            SegKind::Spline { ref shape, t0, t1 } => {
                let points = shape.points.iter().map(|q| v3(q[0], q[1], 0.0)).collect();
                let whole = Spline::new(shape.degree, shape.knots.clone(), points, shape.weights.clone());
                let part = whole.and_then(|c| if t1 >= t0 { c.sub(t0, t1) } else { c.sub(t1, t0).map(|p| p.reversed()) });
                match part {
                    Ok(part) => segs.push(Seg { geom: SegGeom::Spline(Arc::new(part)), id }),
                    // A spline whose control points have come together. It's refused with a reason when it's used.
                    Err(_) => {
                        let (a, b) = (s.start(), s.end());
                        segs.push(Seg { geom: SegGeom::Line { a: v2(a[0], a[1]), b: v2(b[0], b[1]) }, id })
                    }
                }
            }
            // An ellipse is exactly a rational spline, which is how the kernel sweeps one.
            SegKind::Ellipse { center, x, major, minor, a0, a1 } => {
                let (at, along, across) = (v3(center[0], center[1], 0.0), v3(x[0], x[1], 0.0), v3(-x[1], x[0], 0.0));
                match Spline::ellipse_arc(at, along, across, major, minor, a0, a1) {
                    Ok(spline) => segs.push(Seg { geom: SegGeom::Spline(Arc::new(spline)), id }),
                    // Its numbers have already been through the solver, so this means something absurd
                    // like an overflow. An empty segment gets refused with a reason when it's used.
                    Err(_) => segs.push(Seg { geom: SegGeom::Line { a: v2(center[0], center[1]), b: v2(center[0], center[1]) }, id }),
                }
            }
        }
    }
    Wire { segs }
}

/// The profiles of the regions picked from one sketch. One that has gone is refused, saying what's there.
fn picked_profiles(id: FeatureId, out: &SketchOutput, regions: &[RegionPick]) -> Result<Vec<Profile>> {
    let solved = out.solved.as_ref().ok_or_else(|| Error::InvalidInput(format!("regions can only be picked from a constrained sketch, and f{} isn't one", id.0)))?;
    let mine = || regions.iter().filter(|r| r.sketch == id);
    let own = mine().any(|r| r.imprint == Imprint::No && r.with.is_empty()).then(|| solved.arrangement());
    let with_edges = |which: Imprint, there: &Option<Arc<Imprinted>>| -> Result<Option<Arc<Imprinted>>> {
        if !mine().any(|r| r.imprint == which) {
            return Ok(None);
        }
        let imprint = there.clone().ok_or_else(|| Error::Internal(format!("sketch f{} was built without the edges of its face", id.0)))?;
        if mine().any(|r| r.imprint == which && r.with.is_empty()) {
            imprint.found(solved).as_ref().map_err(|why| imprint::no_regions(id, &others::cut_by(which, &[]), why))?;
        }
        Ok(Some(imprint))
    };
    let on_face = with_edges(Imprint::AtSketch, &out.imprint)?;
    let here = with_edges(Imprint::Here, &out.here)?;
    let mut list: Vec<coreshape_sketch::Region> = Vec::new();
    let mut taken: Vec<&RegionPick> = Vec::new();
    // For each, the curves of other sketches it came from, by the numbers its pieces have.
    let mut from: Vec<&[coreshape_sketch::Other]> = Vec::new();
    for pick in mine() {
        let edges = match pick.imprint {
            Imprint::No => None,
            Imprint::AtSketch => on_face.as_ref(),
            Imprint::Here => here.as_ref(),
        };
        let found = if pick.with.is_empty() {
            edges.map_or(own.as_ref(), |i| i.found(solved).as_ref().ok()).expect("worked out above")
        } else {
            let beside = out.beside.as_ref().ok_or_else(|| Error::Internal(format!("the sketches that cut f{} weren't looked up", id.0)))?;
            beside.found(pick, solved, edges).map_err(|why| imprint::no_regions(id, &others::cut_by(pick.imprint, &pick.with), &why))?
        };
        let region = found.pick(&pick.region).map_err(|miss| {
            let with = match (pick.imprint, pick.with.is_empty()) {
                (Imprint::No, true) => "It".to_string(),
                _ => format!("With {} it", others::cut_by(pick.imprint, &pick.with)),
            };
            let why = format!("{}. {with} has: {}", miss.said(&pick.region, &format!("sketch f{}", id.0)), found.listed());
            // The curves of other sketches are at fault in those.
            for other in &miss.on_others {
                note_faults(&why, Some(FeatureId(other.sketch)), &[Fault::new(miss.reason, &[other.entity])]);
            }
            Error::InvalidProfile(noted(why, Some(id), miss.reason, &miss.on))
        })?;
        // Two ids that are the same have been refused by now, where they are. A point can come to any region.
        if let Some(k) = list.iter().position(|r| r.id == region.id).filter(|&k| [taken[k], pick].iter().any(|p| matches!(p.region, RegionBy::Inside(_)))) {
            let why = format!("region {} of sketch f{} is picked twice, by {} and by {}", region.id.name(), id.0, taken[k].region.name(), pick.region.name());
            return Err(Error::InvalidInput(noted(why, Some(id), Reason::PickedTwice, &[])));
        }
        list.push(region.clone());
        taken.push(pick);
        from.push(&found.others);
    }
    let mut list = profiles_from_regions(&list);
    // The edges here are numbered on from those at the sketch, so that a wall on either is named for its own, and the curves of
    // other sketches as they are among all that the feature takes any of.
    for ((p, pick), others) in list.iter_mut().zip(&taken).zip(&from) {
        for s in p.outer.segs.iter_mut().chain(p.holes.iter_mut().flat_map(|h| &mut h.segs)) {
            if pick.imprint == Imprint::Here {
                out.number_here(s);
            }
            if let (Some(beside), false) = (&out.beside, others.is_empty()) {
                beside.number(s, others);
            }
        }
    }
    for p in &list {
        p.validate()?;
    }
    Ok(list)
}

/// The sketches a feature takes its regions from, in the order they first come up: `sketch` alone if it picks none. A region
/// picked twice is refused, as the feature would make the same thing twice in one place.
fn sketches_of(sketch: FeatureId, regions: &[RegionPick]) -> Result<Vec<FeatureId>> {
    let mut sketches = Vec::new();
    for (i, pick) in regions.iter().enumerate() {
        // Which region a point is in is found when it's looked up, and so is whether that's picked already.
        let by_id = matches!(pick.region, RegionBy::Id(_));
        if by_id && regions[..i].iter().any(|r| (r.sketch, r.region) == (pick.sketch, pick.region)) {
            let why = format!("region {} of sketch f{} is picked twice", pick.region.name(), pick.sketch.0);
            return Err(Error::InvalidInput(noted(why, Some(pick.sketch), Reason::PickedTwice, &[])));
        }
        if !sketches.contains(&pick.sketch) {
            sketches.push(pick.sketch);
        }
    }
    if sketches.is_empty() {
        sketches.push(sketch);
    }
    Ok(sketches)
}

/// What a feature takes from one sketch, the regions it picks or all of them, each with the number its faces are named by:
/// the sketch's place among those it takes from, `order`, as entities tell a sketch's own regions apart. A `surface` can do
/// with a sketch that has none.
fn profiles_taken(id: FeatureId, order: usize, out: &SketchOutput, regions: &[RegionPick], surface: bool, what: &str) -> Result<Vec<(Profile, u32)>> {
    let list = match (regions.is_empty(), surface) {
        (true, true) => out.profiles.to_vec(),
        (true, false) => out.closed(id, what)?.to_vec(),
        (false, _) => picked_profiles(id, out, regions)?,
    };
    Ok(list.into_iter().enumerate().map(|(k, p)| (p, if out.by_entity { order as u32 } else { k as u32 })).collect())
}

/// A refusal of a region, saying which sketch it's from if that isn't the feature's own.
fn from_another(e: Error, id: FeatureId, own: FeatureId) -> Error {
    let say = |m: &str| format!("a region from sketch f{}: {m}", id.0);
    match e {
        _ if id == own => e,
        Error::InvalidProfile(m) => Error::InvalidProfile(say(&m)),
        Error::InvalidInput(m) => Error::InvalidInput(say(&m)),
        other => other,
    }
}

/// A thin wall's faces moved to the slots of the region or curve they follow: those on the left of it into the thin range.
/// Only the faces `feature` made move: a rib cut against a part has some of the part's faces too, and they keep theirs.
fn thin_tagged(mut body: Body, region: u32, feature: u32) -> Body {
    for f in &mut body.faces {
        if f.tag.feature == feature && (SLOT_SEG_BASE..SLOT_EDGE_BASE).contains(&f.tag.slot) {
            let id = f.tag.slot - SLOT_SEG_BASE;
            f.tag.slot = if id >= thin::INNER { SLOT_THIN_BASE + region * REGION_SLOTS + (id - thin::INNER) } else { SLOT_SEG_BASE + region * REGION_SLOTS + id };
        }
    }
    body
}

/// The walls along a sketch's outlines, those of the regions picked or of every region, and along a whole sketch's open
/// curves, in its plane, each with the number its faces are named by: the sketch's place among those a feature takes,
/// `order`, as entities tell a sketch's walls apart.
#[allow(clippy::too_many_arguments)]
fn thin_walls(id: FeatureId, order: usize, out: &SketchOutput, regions: &[RegionPick], left: f64, right: f64, what: &str) -> Result<Vec<(Profile, u32)>> {
    let list: Vec<Profile> = if regions.is_empty() { out.profiles.to_vec() } else { picked_profiles(id, out, regions)? };
    let open: &[Wire] = if regions.is_empty() { &out.open } else { &[] };
    if list.is_empty() && open.is_empty() {
        return Err(Error::InvalidInput(format!("{what} follows a sketch's outlines and curves, and f{} has none", id.0)));
    }
    let mut walls: Vec<(Profile, u32)> = Vec::new();
    for (k, p) in list.iter().enumerate() {
        let region = if out.by_entity { order } else { k };
        for ring in thin::rings(p, left, right)? {
            walls.push((ring, region as u32));
        }
    }
    for (j, w) in open.iter().enumerate() {
        let region = if out.by_entity { order } else { list.len() + j };
        walls.push((thin::strip(w, left, right)?, region as u32));
    }
    if walls.iter().any(|w| w.1 >= MAX_THIN_REGIONS) {
        return Err(Error::InvalidInput(format!("{what} can follow at most {MAX_THIN_REGIONS} outlines and curves of one sketch")));
    }
    Ok(walls)
}

/// The outlines and curves those walls follow, in the same order.
fn thin_follows(id: FeatureId, out: &SketchOutput, regions: &[RegionPick]) -> Result<Vec<Wire>> {
    let list: Vec<Profile> = if regions.is_empty() { out.profiles.to_vec() } else { picked_profiles(id, out, regions)? };
    let open: &[Wire] = if regions.is_empty() { &out.open } else { &[] };
    Ok(list.into_iter().flat_map(|p| std::iter::once(p.outer).chain(p.holes)).chain(open.iter().cloned()).collect())
}

/// The curves in a guide's sketch: each open chain, and for a loft that goes round, each closed one too.
fn guide_curves(id: FeatureId, out: &SketchOutput, closed: bool) -> Result<Vec<Wire>> {
    let mut list = out.open.to_vec();
    if closed {
        list.extend(out.profiles.iter().flat_map(|p| std::iter::once(&p.outer).chain(&p.holes)).cloned());
    }
    if list.is_empty() {
        return Err(Error::InvalidInput(format!("a loft's guide is {}, and the sketch f{} has none", if closed { "a curve" } else { "an open curve" }, id.0)));
    }
    Ok(list)
}

/// Which of several curves in one plane a guide is along: the one it comes nearest where it crosses that plane.
fn nearest_of(guide: (&Wire, Frame), curves: &[(&Wire, Frame)]) -> Result<usize> {
    let mut best = (0, f64::INFINITY);
    if curves.len() > 1 {
        for (i, c) in curves.iter().enumerate() {
            let off = coreshape::guide_misses(guide, *c)?.unwrap_or(f64::INFINITY);
            if off < best.1 {
                best = (i, off);
            }
        }
    }
    Ok(best.0)
}

/// A kernel's refusal of a thin wall, saying that it's the wall that was refused, as it isn't what was drawn.
fn thin_refused(e: Error, what: &str) -> Error {
    let say = |m: &str| format!("the thin wall can't {what}: {m}");
    match e {
        Error::InvalidProfile(m) => Error::InvalidProfile(say(&m)),
        Error::InvalidInput(m) => Error::InvalidInput(say(&m)),
        other => other,
    }
}

fn with_region(mut body: Body, region: u32) -> Body {
    if region > 0 {
        for f in &mut body.faces {
            if (SLOT_SEG_BASE..SLOT_EDGE_BASE).contains(&f.tag.slot) {
                f.tag.slot += region * REGION_SLOTS;
            }
        }
    }
    body
}

/// An extruded face's walls and ends, named for it. A wall swept from segment `id` is `wall.entry`, holding the faces
/// `across(id)` gives, those on the other side of the edge it came from, and the ends hold the face they came from.
fn named_for_face(mut body: Body, feature: u32, entry: u32, from: FaceTag, across: impl Fn(u32) -> Vec<FaceTag>) -> Body {
    for f in &mut body.faces {
        if f.tag.feature != feature {
            continue;
        }
        if f.tag.slot >= SLOT_SEG_BASE {
            let mut between = across(f.tag.slot - SLOT_SEG_BASE);
            between.sort();
            between.dedup();
            f.origin.between = between;
            f.tag.slot = SLOT_WALL_BASE + entry;
        } else {
            f.origin.between = vec![from];
        }
    }
    body
}

/// The rigid moves that take the original to each of a pattern's copies.
fn pattern_moves(along: &PatternPath, env: &Env, look: &Looker) -> Result<Vec<Frame>> {
    Ok(match along {
        PatternPath::Linear { direction, count, spacing } => {
            let (d, n, step) = (look.line(direction)?.1, count_of(count, env, "a pattern's count")?, num(spacing, env)?);
            (1..n).map(|k| Frame::translation(d * (step * k as f64))).collect()
        }
        PatternPath::Circular { axis, count, degrees } => {
            let ((c, a), n) = (look.line(axis)?, count_of(count, env, "a pattern's count")?);
            let total = num(degrees, env)?;
            let full = (total.abs() - 360.0).abs() < 1e-9;
            if !full && total.abs() > 360.0 {
                return Err(Error::InvalidInput(format!("a pattern's angle of {total} is over a full turn")));
            }
            let gaps = if full { n } else { n.saturating_sub(1).max(1) };
            let step = total.to_radians() / gaps as f64;
            (1..n).map(|k| Frame::rotation(c, a, step * k as f64)).collect()
        }
    })
}

/// The faces of a body that go by these names. A name with no faces is an error, since a change that
/// removed a face a later feature needs should say so.
fn named_faces(body: &Body, names: &[FaceRef]) -> Result<Vec<usize>> {
    let mut out = Vec::new();
    for name in names {
        let before = out.len();
        out.extend(body.faces.iter().enumerate().filter(|(_, f)| f.tag == name.tag()).map(|(i, _)| i));
        if out.len() == before {
            out.extend(keys::find_or_merged(body, &FaceKey::plain(*name)));
        }
        if out.len() == before {
            return Err(Error::InvalidInput(format!("{} no longer exists in the model: pick it again", name.in_words())));
        }
    }
    Ok(out)
}

/// The faces some keys pick out, each once, in face order.
fn keyed_faces(body: &Body, keys: &[FaceKey]) -> Result<Vec<usize>> {
    if keys.is_empty() {
        return Err(Error::InvalidInput("this needs at least one face".into()));
    }
    let mut out = Vec::new();
    for key in keys {
        out.extend(keys::find_one(body, key)?);
    }
    out.sort_unstable();
    out.dedup();
    Ok(out)
}

/// The edges of a body a selection picks out.
///
/// A query in it is looked up on this body alone. With only a body to go by, one that asks for a hole's size or a body's name is
/// refused: `Document::select_edges_on` knows those.
pub fn select_edges(query: &EdgeSelect, body: &Body, env: &Env) -> Result<Vec<usize>> {
    if query.is_asking() {
        return Finder::new(body, vec![(None, body)], None, env, None).select(query);
    }
    select_with(query, body, env, &Answers::default(), &Keys::default())
}

/// Refuses an edge picked by where two faces meet and what's at its ends, if by now that fits edges in several places.
fn one_place(body: &Body, q: &EdgeSelect, found: &[usize], keys: &Keys) -> Result<()> {
    let chains = keys.chains(body);
    let mut which: Vec<usize> = found.iter().map(|&e| chains.of[e]).collect();
    which.sort_unstable();
    which.dedup();
    if which.len() > 1 {
        return Err(Error::InvalidInput(format!(
            "{} was one edge, and it now fits {} edges, so which it meant can't be told: pick it again",
            edge_select_value(q).to_text(),
            which.len()
        )));
    }
    Ok(())
}

/// The edges a selection picks, with what the queries in it found.
fn select_with(query: &EdgeSelect, body: &Body, env: &Env, answers: &Answers, keys: &Keys) -> Result<Vec<usize>> {
    let uses = keys.uses(body);
    // A key made to pick one face that now fits several can't say which it meant.
    let mut named = Vec::new();
    query.keys(&mut named);
    for key in named.into_iter().filter(|k| k.is_narrowed()) {
        let found: Vec<usize> = (0..body.faces.len()).filter(|&f| keys.matches(body, f, key)).collect();
        keys.one_piece(body, key, &found)?;
    }
    // Each of a list's picks on its own, as each was made on its own, so that one that's gone isn't quietly left out.
    let parts: Vec<&EdgeSelect> = match query {
        EdgeSelect::Any(list) => list.iter().collect(),
        one => vec![one],
    };
    let mut list = Vec::new();
    for (i, q) in parts.iter().enumerate() {
        let mut found = Vec::new();
        for e in 0..body.edges.len() {
            if q.matches(body, e, uses, env, keys, answers)? {
                found.push(e);
            }
        }
        if found.is_empty() {
            if let Some(now) = q.where_merged(body) {
                for e in 0..body.edges.len() {
                    if now.matches(body, e, uses, env, keys, answers)? {
                        found.push(e);
                    }
                }
            }
        }
        // What a query finds is meant to change with the model, so it isn't a pick to follow.
        if !q.is_asking() {
            trace::record(body, trace::Kind::Edge, || edge_select_value(q).to_text(), &found);
        }
        if found.is_empty() && parts.len() > 1 && q.is_pick() {
            return Err(Error::InvalidInput(format!(
                "number {} of the {} edges picked no longer exists in the model, and leaving it out would change what this does without saying: pick it again, or take it off the list",
                i + 1,
                parts.len()
            )));
        }
        // Two places where the same faces meet, told apart by where they end, are one place each.
        if let EdgeSelect::Chain { .. } = q {
            one_place(body, q, &found, keys)?;
        }
        list.extend(found);
    }
    list.sort_unstable();
    list.dedup();
    if list.is_empty() {
        return Err(Error::InvalidInput("the edges this feature refers to no longer exist in the model".into()));
    }
    Ok(list)
}

/// The stable name of an edge: the faces on either side of it, sorted so that it doesn't
/// matter which side comes first. Two edges can share a name when faces meet more than once.
pub fn edge_name(body: &Body, e: usize, uses: &[Vec<(usize, usize, usize, bool)>]) -> String {
    let mut names: Vec<String> =
        uses[e].iter().map(|u| FaceRef::from_tag(body.faces[u.0].tag).name()).collect();
    names.sort();
    names.join("|")
}

// ----- Reading and writing JSON -----

fn known_keys(v: &Value, allowed: &[&str]) -> Result<()> {
    if let Value::Obj(items) = v {
        for (k, _) in items {
            if !allowed.contains(&k.as_str()) {
                return Err(Error::InvalidInput(format!("unknown field \"{k}\"; expected one of: {}", allowed.join(", "))));
            }
        }
        Ok(())
    } else {
        Err(Error::InvalidInput(format!("expected an object with fields: {}", allowed.join(", "))))
    }
}

fn expr_value(e: &Expr) -> Value {
    match e.as_number() {
        Some(n) => Value::Num(n),
        None => Value::str(e.text()),
    }
}

fn read_alignment(v: &Value, what: &str) -> Result<Alignment> {
    match v.get("alignment") {
        None => Ok(Alignment::Outer),
        Some(a) => a
            .as_str()
            .and_then(Alignment::from_word)
            .ok_or_else(|| Error::InvalidInput(format!("{what}'s \"alignment\" is \"outer\", \"inner\" or \"bend\""))),
    }
}

fn read_corner(v: &Value, what: &str) -> Result<Option<Corner>> {
    v.get("corner")
        .map(|c| c.as_str().and_then(Corner::from_word).ok_or_else(|| Error::InvalidInput(format!("{what}'s \"corner\" is \"open\" or \"closed\""))))
        .transpose()
}

/// A switch that's off unless it says otherwise.
fn read_yes(v: &Value, key: &str) -> Result<bool> {
    match v.get(key) {
        None => Ok(false),
        Some(b) => b.as_bool().ok_or_else(|| Error::InvalidInput(format!("\"{key}\" must be true or false"))),
    }
}

fn overflow_word(overflow: coreshape::Overflow) -> &'static str {
    match overflow {
        coreshape::Overflow::Keep => "keep",
        coreshape::Overflow::Move => "move",
    }
}

fn read_overflow(v: &Value, what: &str) -> Result<coreshape::Overflow> {
    match v.as_str() {
        Some("keep") => Ok(coreshape::Overflow::Keep),
        Some("move") => Ok(coreshape::Overflow::Move),
        _ => Err(Error::InvalidInput(format!("{what}'s \"overflow\" is \"keep\", for the edges it runs into to stay where they are, or \"move\", for them to give way"))),
    }
}

fn read_flip(v: &Value) -> Result<bool> {
    match v.get("flip") {
        None => Ok(false),
        Some(b) => b.as_bool().ok_or_else(|| Error::InvalidInput("\"flip\" must be true or false".into())),
    }
}

fn read_expr(v: &Value) -> Result<Expr> {
    match v {
        Value::Num(n) => Ok(Expr::number(*n)),
        Value::Str(s) => Expr::parse(s).map_err(Error::InvalidInput),
        _ => Err(Error::InvalidInput("a dimension must be a number or an expression in quotes".into())),
    }
}

fn field<'a>(v: &'a Value, key: &str, what: &str) -> Result<&'a Value> {
    v.get(key).ok_or_else(|| Error::InvalidInput(format!("{what} needs a \"{key}\"")))
}

fn keep_value(keep: &TrimKeep) -> Value {
    Value::str(match keep {
        TrimKeep::Outside => "outside",
        TrimKeep::Inside => "inside",
        TrimKeep::Both => "both",
    })
}

fn read_keep(v: &Value, key: &str) -> Result<TrimKeep> {
    match v.get(key).map(|k| k.as_str().unwrap_or("something that isn't text")) {
        None | Some("outside") => Ok(TrimKeep::Outside),
        Some("inside") => Ok(TrimKeep::Inside),
        Some("both") => Ok(TrimKeep::Both),
        Some(other) => Err(Error::InvalidInput(format!("unknown \"{key}\" of \"{other}\"; expected outside, inside or both"))),
    }
}

fn extrude_end_value(end: &ExtrudeEnd) -> Value {
    match end {
        ExtrudeEnd::Blind => Value::str("blind"),
        ExtrudeEnd::ThroughAll => Value::str("through_all"),
        ExtrudeEnd::UpToNext => Value::str("up_to_next"),
        ExtrudeEnd::UpToNextOfAll => Value::obj(vec![("type", Value::str("up_to_next")), ("among", Value::str("all"))]),
        ExtrudeEnd::UpToFace(key) => Value::obj(vec![("type", Value::str("up_to_face")), ("face", Value::str(key.text()))]),
        ExtrudeEnd::UpToPlane(plane) => Value::obj(vec![("type", Value::str("up_to_face")), ("face", plane_ref_value(plane))]),
        ExtrudeEnd::UpToPart(part) => Value::obj(vec![("type", Value::str("up_to_part")), ("part", Value::str(part.text()))]),
        ExtrudeEnd::UpToVertex(vertex) => {
            let on = vertex_ref_value(vertex);
            Value::obj(vec![("type", Value::str("up_to_vertex")), ("vertex", on)])
        }
    }
}

/// A vertex reference as JSON, as an extrude's up_to_vertex and a projection take it.
pub fn vertex_ref_value(vertex: &VertexRef) -> Value {
    match vertex {
        VertexRef::Point(p) => Value::obj(vec![("point", point3_value(p))]),
        VertexRef::Faces { faces, near } => {
            let mut items = vec![("faces", Value::Arr(faces.iter().map(|k| Value::str(k.text())).collect()))];
            if let Some(p) = near {
                items.push(("near", point3_value(p)));
            }
            Value::obj(items)
        }
    }
}

fn read_extrude_end(v: &Value) -> Result<ExtrudeEnd> {
    let Some(end) = v.get("end") else { return Ok(ExtrudeEnd::Blind) };
    let kind = end.as_str().or_else(|| end.get("type").and_then(Value::as_str)).unwrap_or("");
    let text = |key: &str| -> Result<&str> { end.get(key).and_then(Value::as_str).ok_or_else(|| Error::InvalidInput(format!("an extrude's or a hole's {kind} end needs \"{key}\""))) };
    Ok(match kind {
        "blind" => ExtrudeEnd::Blind,
        "through_all" => ExtrudeEnd::ThroughAll,
        "up_to_next" => match end.get("among").map(|a| a.as_str()) {
            None | Some(Some("scope")) => ExtrudeEnd::UpToNext,
            Some(Some("all")) => ExtrudeEnd::UpToNextOfAll,
            Some(_) => return Err(Error::InvalidInput("an up_to_next end's \"among\" is \"scope\", the parts the feature acts on, or \"all\", every part".into())),
        },
        // A face's name or key, or a plane: Top, Front, Right, a plane feature's id, or one given.
        "up_to_face" => {
            let face = end.get("face").ok_or_else(|| Error::InvalidInput("an extrude's or a hole's up_to_face end needs \"face\"".into()))?;
            match face.as_str() {
                Some(name) if !matches!(name, "top" | "front" | "right") => ExtrudeEnd::UpToFace(FaceKey::parse(name)?),
                _ => ExtrudeEnd::UpToPlane(read_plane_ref(face)?),
            }
        }
        "up_to_part" => ExtrudeEnd::UpToPart(BodyId::parse(text("part")?)?),
        "up_to_vertex" => {
            let on = end.get("vertex").ok_or_else(|| Error::InvalidInput("an extrude's or a hole's up_to_vertex end needs \"vertex\"".into()))?;
            ExtrudeEnd::UpToVertex(read_vertex_ref(on)?)
        }
        other => return Err(Error::InvalidInput(format!("unknown extrude end \"{other}\"; expected blind, through_all, up_to_next, up_to_face, up_to_part or up_to_vertex"))),
    })
}

/// A vertex: `{"faces": [...], "near": [x, y, z]}`, the one those faces share, nearest `near` if they share several, or
/// `{"point": [x, y, z]}`.
fn read_vertex_ref(on: &Value) -> Result<VertexRef> {
    if let Some(point) = on.get("point") {
        known_keys(on, &["point"])?;
        return Ok(VertexRef::Point(read_point3(point)?));
    }
    known_keys(on, &["faces", "near"])?;
    let list = on.get("faces").and_then(Value::as_array).filter(|l| !l.is_empty()).ok_or_else(|| Error::InvalidInput("a vertex is {\"faces\": [...]} with the faces it's on, or {\"point\": [x, y, z]}".into()))?;
    let faces = list.iter().map(|k| FaceKey::parse(k.as_str().ok_or_else(|| Error::InvalidInput("a vertex's \"faces\" are the names of faces".into()))?)).collect::<Result<Vec<_>>>()?;
    Ok(VertexRef::Faces { faces, near: on.get("near").map(read_point3).transpose()? })
}

/// The regions a feature picks: each a region's id, from `sketch`, or `{"sketch": 4, "region": "r..."}` or
/// `{"sketch": 4, "inside": [12, 4]}`. `what` is the feature, "an extrude".
fn read_region_picks(v: &Value, sketch: Option<FeatureId>, what: &str) -> Result<Vec<RegionPick>> {
    let Some(list) = v.get("regions") else { return Ok(Vec::new()) };
    let list = list.as_array().ok_or_else(|| Error::InvalidInput(format!("{what}'s \"regions\" must be a list of region ids")))?;
    let mut out = Vec::with_capacity(list.len());
    for item in list {
        out.push(match item.as_str() {
            Some(id) => {
                let sketch = sketch.ok_or_else(|| Error::InvalidInput(format!("a region named by its id alone needs {what}'s \"sketch\". From several sketches, each is {{\"sketch\": 4, \"region\": \"r...\"}}")))?;
                RegionPick { sketch, region: RegionId::parse(id).map_err(Error::InvalidInput)?.into(), imprint: Imprint::No, with: Vec::new() }
            }
            None => read_region_pick(item)?,
        });
    }
    Ok(out)
}

/// `{"sketch": 4, "region": "r..."}` or `{"sketch": 4, "inside": [12, 4]}`, with `"imprint": true` for one the edges of the
/// sketch's face make too, or `"here"` for the edges it has where the feature is, and `"with": [19]` for one that the curves of
/// those sketches cut too.
fn read_region_pick(item: &Value) -> Result<RegionPick> {
    known_keys(item, &["sketch", "region", "inside", "imprint", "with"])?;
    let region = read_region_by(item)?.ok_or_else(|| Error::InvalidInput("a picked region is an id, {\"sketch\": 4, \"region\": \"r...\"} or {\"sketch\": 4, \"inside\": [12, 4]}".into()))?;
    Ok(RegionPick { sketch: read_sketch_id(item)?, region, imprint: Imprint::read(item)?, with: others::read(item)? })
}

/// The region an object picks, by its id as `region` or by a point in it as `inside`, if it has either.
fn read_region_by(item: &Value) -> Result<Option<RegionBy>> {
    match (item.get("region"), item.get("inside")) {
        (None, None) => Ok(None),
        (Some(_), Some(_)) => Err(Error::InvalidInput("a region is picked by its id as \"region\" or by a point in it as \"inside\", not both".into())),
        (Some(id), None) => {
            let id = id.as_str().ok_or_else(|| Error::InvalidInput("a picked region's \"region\" is its id, as text".into()))?;
            Ok(Some(RegionId::parse(id).map_err(Error::InvalidInput)?.into()))
        }
        (None, Some(_)) => {
            let allowed = ["sketch", "region", "inside", "imprint", "with", "start"];
            Ok(Some(RegionBy::Inside(coreshape_sketch::data::read_inside(item, &allowed).map_err(Error::InvalidInput)?)))
        }
    }
}

/// The field a picked region is written in: its id as `region`, or the point it's picked by as `inside`.
fn region_item(by: &RegionBy) -> (&'static str, Value) {
    match by {
        RegionBy::Id(id) => ("region", Value::str(id.name())),
        RegionBy::Inside(p) => ("inside", Value::Arr(p.iter().map(|x| Value::Num(*x)).collect())),
    }
}

/// Picked regions, each as its id alone when it's one of `sketch`'s own.
fn region_picks_value(regions: &[RegionPick], sketch: Option<FeatureId>) -> Value {
    Value::Arr(
        regions
            .iter()
            .map(|r| {
                if let (true, RegionBy::Id(id)) = (Some(r.sketch) == sketch && r.imprint == Imprint::No && r.with.is_empty(), r.region) {
                    return Value::str(id.name());
                }
                let mut items = vec![("sketch", Value::Num(r.sketch.0 as f64)), region_item(&r.region)];
                items.extend(r.imprint.item());
                items.extend(others::item(&r.with));
                Value::obj(items)
            })
            .collect(),
    )
}

/// The `regions` field of a feature that picks some.
fn regions_item(regions: &[RegionPick], sketch: FeatureId) -> Option<(&'static str, Value)> {
    (!regions.is_empty()).then(|| ("regions", region_picks_value(regions, Some(sketch))))
}

/// A feature's `sketch` and `regions`. With `sketch` left out, it's the first region's.
fn read_sketch_and_regions(v: &Value, what: &str) -> Result<(FeatureId, Vec<RegionPick>)> {
    let named = v.get("sketch").map(|_| read_sketch_id(v)).transpose()?;
    let regions = read_region_picks(v, named, what)?;
    let sketch = match (named, regions.first()) {
        (Some(id), _) => id,
        (None, Some(first)) => first.sketch,
        (None, None) => read_sketch_id(v)?,
    };
    Ok((sketch, regions))
}

fn expr_field(v: &Value, key: &str, what: &str) -> Result<Expr> {
    read_expr(field(v, key, what)?)
}

fn point2_value(p: &Point2) -> Value {
    Value::Arr(p.iter().map(expr_value).collect())
}

fn point3_value(p: &Point3) -> Value {
    Value::Arr(p.iter().map(expr_value).collect())
}

fn read_point2(v: &Value) -> Result<Point2> {
    match v.as_array() {
        Some([a, b]) => Ok([read_expr(a)?, read_expr(b)?]),
        _ => Err(Error::InvalidInput("a 2D point is written [x, y]".into())),
    }
}

fn read_point3(v: &Value) -> Result<Point3> {
    match v.as_array() {
        Some([a, b, c]) => Ok([read_expr(a)?, read_expr(b)?, read_expr(c)?]),
        _ => Err(Error::InvalidInput("a 3D point is written [x, y, z]".into())),
    }
}

/// An axis among a feature's fields: `"point"` and `"axis"` as numbers, as they've always been written, or `"axis"` naming
/// a line.
fn axis_items(axis: &LineRef) -> Vec<(&'static str, Value)> {
    match axis {
        LineRef::Given { point, direction } => vec![("point", point3_value(point)), ("axis", point3_value(direction))],
        other => vec![("axis", line_ref_value(other))],
    }
}

/// `"axis"` among a feature's fields: a direction as numbers, with `"point"` beside it, or naming a line, which has a point
/// of its own. With a `default` direction, `"axis"` can be left out and `"point"` defaults to the origin.
fn read_axis(v: &Value, default: Option<Point3>, what: &str) -> Result<LineRef> {
    match v.get("axis") {
        Some(a) if a.as_array().is_none() => {
            if v.get("point").is_some() {
                return Err(Error::InvalidInput(format!("{what}'s axis names a line, which has a point of its own, so it takes no \"point\"")));
            }
            read_line_ref(a)
        }
        given => {
            let defaulted = default.is_some();
            let direction = match (given, default) {
                (Some(a), _) => read_point3(a)?,
                (None, Some(d)) => d,
                (None, None) => return Err(Error::InvalidInput(format!("{what} needs an \"axis\""))),
            };
            let point = match (v.get("point"), defaulted) {
                (Some(p), _) => read_point3(p)?,
                (None, true) => point3(0.0, 0.0, 0.0),
                (None, false) => return Err(Error::InvalidInput(format!("{what} needs a \"point\" on its axis, or an \"axis\" naming a line"))),
            };
            Ok(LineRef::Given { point, direction })
        }
    }
}

fn placement_value(p: &Placement) -> Value {
    if let Some(plane) = &p.on_plane {
        let mut items = vec![("on_plane", plane_ref_value(plane))];
        items.extend(p.plane_origin.as_ref().map(|o| ("origin", point_ref_value(o))));
        items.extend(p.plane_x.as_ref().map(|x| ("x", point3_value(x))));
        return Value::obj(items);
    }
    let mut items = vec![("origin", point3_value(&p.origin)), ("z", point3_value(&p.z)), ("x", point3_value(&p.x))];
    if let Some(key) = &p.on_face {
        items.push(("on_face", Value::str(key.text())));
    }
    Value::obj(items)
}

fn with_app(v: Value, app: Option<&Value>) -> Value {
    match (v, app) {
        (Value::Obj(mut items), Some(a)) => {
            items.push(("app".to_string(), a.clone()));
            Value::Obj(items)
        }
        (v, _) => v,
    }
}

fn body_list_value(list: &[BodyId]) -> Value {
    Value::Arr(list.iter().map(|b| Value::str(b.text())).collect())
}

/// A list of bodies by name, from a field that may be missing.
pub fn read_body_list(v: &Value, key: &str) -> Result<Vec<BodyId>> {
    let bad = || Error::InvalidInput(format!("\"{key}\" must be a list of bodies, like [\"f3\", \"f3.2\"]"));
    match v.get(key) {
        None => Ok(Vec::new()),
        Some(list) => list.as_array().ok_or_else(bad)?.iter().map(|b| BodyId::parse(b.as_str().ok_or_else(bad)?)).collect(),
    }
}

/// A placement as files write it: `{"origin": [x, y, z], "z": [x, y, z], "x": [x, y, z]}`, each part with a default.
pub fn read_placement(v: &Value) -> Result<Placement> {
    if let Some(plane) = v.get("on_plane") {
        known_keys(v, &["on_plane", "origin", "x"])
            .map_err(|_| Error::InvalidInput("a placement on a plane takes its normal from the plane, so beside \"on_plane\" it can only have an \"origin\" and an \"x\" of its own".into()))?;
        return Ok(Placement {
            plane_origin: v.get("origin").map(read_point_ref).transpose()?,
            plane_x: v.get("x").map(read_point3).transpose()?,
            ..Placement::on_plane(read_plane_ref(plane)?)
        });
    }
    known_keys(v, &["origin", "z", "x", "on_face", "on_plane"])?;
    let dir = |key: &str, fallback: [f64; 3]| -> Result<Point3> {
        match v.get(key) {
            Some(p) => read_point3(p),
            None => Ok(point3(fallback[0], fallback[1], fallback[2])),
        }
    };
    let z = dir("z", [0.0, 0.0, 1.0])?;
    // Without a stated x, world X, unless z runs along it.
    let x_default = match z.iter().map(Expr::as_number).collect::<Vec<_>>().as_slice() {
        [Some(_), Some(b), Some(c)] if b.abs() < 1e-9 && c.abs() < 1e-9 => [0.0, 1.0, 0.0],
        _ => [1.0, 0.0, 0.0],
    };
    let on_face = match v.get("on_face") {
        None => None,
        Some(k) => Some(FaceKey::parse(k.as_str().ok_or_else(|| Error::InvalidInput("\"on_face\" must be the name of a face".into()))?)?),
    };
    Ok(Placement { origin: dir("origin", [0.0, 0.0, 0.0])?, z, x: dir("x", x_default)?, on_face, on_plane: None, plane_origin: None, plane_x: None })
}

fn shape_value(s: &Shape) -> Value {
    match s {
        Shape::Rect { x, y, w, h } => Value::obj(vec![
            ("type", Value::str("rect")),
            ("x", expr_value(x)),
            ("y", expr_value(y)),
            ("w", expr_value(w)),
            ("h", expr_value(h)),
        ]),
        Shape::RoundedRect { cx, cy, w, h, r } => Value::obj(vec![
            ("type", Value::str("rounded_rect")),
            ("cx", expr_value(cx)),
            ("cy", expr_value(cy)),
            ("w", expr_value(w)),
            ("h", expr_value(h)),
            ("r", expr_value(r)),
        ]),
        Shape::Circle { cx, cy, r } => {
            Value::obj(vec![("type", Value::str("circle")), ("cx", expr_value(cx)), ("cy", expr_value(cy)), ("r", expr_value(r))])
        }
        Shape::Polygon { points } => {
            Value::obj(vec![("type", Value::str("polygon")), ("points", Value::Arr(points.iter().map(point2_value).collect()))])
        }
        Shape::Path { start, moves } | Shape::OpenPath { start, moves } => Value::obj(vec![
            ("type", Value::str(if matches!(s, Shape::OpenPath { .. }) { "open_path" } else { "path" })),
            ("start", point2_value(start)),
            (
                "moves",
                Value::Arr(
                    moves
                        .iter()
                        .map(|m| match m {
                            Move::Line { to } => Value::obj(vec![("line_to", point2_value(to))]),
                            Move::Arc { to, center, ccw } => Value::obj(vec![
                                ("arc_to", point2_value(to)),
                                ("center", point2_value(center)),
                                ("ccw", Value::Bool(*ccw)),
                            ]),
                            Move::Spline { through } => Value::obj(vec![("spline_through", Value::Arr(through.iter().map(point2_value).collect()))]),
                        })
                        .collect(),
                ),
            ),
        ]),
        Shape::Ellipse { cx, cy, rx, ry, degrees } => Value::obj(vec![
            ("type", Value::str("ellipse")),
            ("cx", expr_value(cx)),
            ("cy", expr_value(cy)),
            ("rx", expr_value(rx)),
            ("ry", expr_value(ry)),
            ("degrees", expr_value(degrees)),
        ]),
    }
}

fn read_shape(v: &Value) -> Result<Shape> {
    let kind = field(v, "type", "a shape")?.as_str().unwrap_or("");
    let what = format!("a {kind} shape");
    let at_origin = |key: &str| -> Result<Expr> {
        match v.get(key) {
            Some(e) => read_expr(e),
            None => Ok(Expr::number(0.0)),
        }
    };
    match kind {
        "rect" => {
            known_keys(v, &["type", "x", "y", "w", "h"])?;
            Ok(Shape::Rect { x: at_origin("x")?, y: at_origin("y")?, w: expr_field(v, "w", &what)?, h: expr_field(v, "h", &what)? })
        }
        "rounded_rect" => {
            known_keys(v, &["type", "cx", "cy", "w", "h", "r"])?;
            Ok(Shape::RoundedRect {
                cx: at_origin("cx")?,
                cy: at_origin("cy")?,
                w: expr_field(v, "w", &what)?,
                h: expr_field(v, "h", &what)?,
                r: expr_field(v, "r", &what)?,
            })
        }
        "circle" => {
            known_keys(v, &["type", "cx", "cy", "r"])?;
            Ok(Shape::Circle { cx: at_origin("cx")?, cy: at_origin("cy")?, r: expr_field(v, "r", &what)? })
        }
        "ellipse" => {
            known_keys(v, &["type", "cx", "cy", "rx", "ry", "degrees"])?;
            Ok(Shape::Ellipse {
                cx: at_origin("cx")?,
                cy: at_origin("cy")?,
                rx: expr_field(v, "rx", &what)?,
                ry: expr_field(v, "ry", &what)?,
                degrees: at_origin("degrees")?,
            })
        }
        "polygon" => {
            known_keys(v, &["type", "points"])?;
            let points = field(v, "points", &what)?
                .as_array()
                .ok_or_else(|| Error::InvalidInput("a polygon's points must be a list".into()))?
                .iter()
                .map(read_point2)
                .collect::<Result<Vec<Point2>>>()?;
            Ok(Shape::Polygon { points })
        }
        "path" | "open_path" => {
            let open = kind == "open_path";
            known_keys(v, &["type", "start", "moves"])?;
            let mut moves = Vec::new();
            for m in field(v, "moves", &what)?.as_array().ok_or_else(|| Error::InvalidInput("a path's moves must be a list".into()))? {
                if let Some(to) = m.get("line_to") {
                    known_keys(m, &["line_to"])?;
                    moves.push(Move::Line { to: read_point2(to)? });
                } else if let Some(to) = m.get("arc_to") {
                    known_keys(m, &["arc_to", "center", "ccw"])?;
                    moves.push(Move::Arc {
                        to: read_point2(to)?,
                        center: read_point2(field(m, "center", "an arc")?)?,
                        ccw: field(m, "ccw", "an arc")?.as_bool().ok_or_else(|| Error::InvalidInput("\"ccw\" must be true or false".into()))?,
                    });
                } else if let Some(through) = m.get("spline_through") {
                    known_keys(m, &["spline_through"])?;
                    let through = through
                        .as_array()
                        .ok_or_else(|| Error::InvalidInput("\"spline_through\" must be a list of points".into()))?
                        .iter()
                        .map(read_point2)
                        .collect::<Result<Vec<Point2>>>()?;
                    moves.push(Move::Spline { through });
                } else {
                    return Err(Error::InvalidInput("a path move is {\"line_to\": ...}, {\"spline_through\": ...} or {\"arc_to\": ..., \"center\": ..., \"ccw\": ...}".into()));
                }
            }
            if open {
                return Ok(Shape::OpenPath { start: read_point2(field(v, "start", &what)?)?, moves });
            }
            Ok(Shape::Path { start: read_point2(field(v, "start", &what)?)?, moves })
        }
        other => Err(Error::InvalidInput(format!(
            "unknown shape \"{other}\"; expected rect, rounded_rect, circle, polygon, path or open_path"
        ))),
    }
}

fn region_value(r: &Region) -> Value {
    let mut items = vec![("outer", shape_value(&r.outer))];
    if !r.holes.is_empty() {
        items.push(("holes", Value::Arr(r.holes.iter().map(shape_value).collect())));
    }
    if let Some(rep) = &r.repeat {
        items.push((
            "repeat",
            match rep {
                Repeat::Circular { count, radius, start_degrees } => Value::obj(vec![
                    ("type", Value::str("circular")),
                    ("count", expr_value(count)),
                    ("radius", expr_value(radius)),
                    ("start_degrees", expr_value(start_degrees)),
                ]),
                Repeat::Grid { nx, ny, dx, dy } => Value::obj(vec![
                    ("type", Value::str("grid")),
                    ("nx", expr_value(nx)),
                    ("ny", expr_value(ny)),
                    ("dx", expr_value(dx)),
                    ("dy", expr_value(dy)),
                ]),
            },
        ));
    }
    Value::obj(items)
}

fn read_region(v: &Value) -> Result<Region> {
    known_keys(v, &["outer", "holes", "repeat"])?;
    let outer = read_shape(field(v, "outer", "a region")?)?;
    let mut holes = Vec::new();
    if let Some(list) = v.get("holes") {
        for h in list.as_array().ok_or_else(|| Error::InvalidInput("\"holes\" must be a list".into()))? {
            holes.push(read_shape(h)?);
        }
    }
    let repeat = match v.get("repeat") {
        None | Some(Value::Null) => None,
        Some(r) => match field(r, "type", "a repeat")?.as_str() {
            Some("circular") => {
                known_keys(r, &["type", "count", "radius", "start_degrees"])?;
                Some(Repeat::Circular {
                    count: expr_field(r, "count", "a circular repeat")?,
                    radius: expr_field(r, "radius", "a circular repeat")?,
                    start_degrees: r.get("start_degrees").map(read_expr).transpose()?.unwrap_or(Expr::number(0.0)),
                })
            }
            Some("grid") => {
                known_keys(r, &["type", "nx", "ny", "dx", "dy"])?;
                Some(Repeat::Grid {
                    nx: expr_field(r, "nx", "a grid repeat")?,
                    ny: expr_field(r, "ny", "a grid repeat")?,
                    dx: expr_field(r, "dx", "a grid repeat")?,
                    dy: expr_field(r, "dy", "a grid repeat")?,
                })
            }
            _ => return Err(Error::InvalidInput("a repeat's type is circular or grid".into())),
        },
    };
    Ok(Region { outer, holes, repeat })
}

/// Edge selections as JSON. Exposed for tools that take one as an argument.
pub fn edge_select_value(e: &EdgeSelect) -> Value {
    match e {
        EdgeSelect::All => Value::str("all"),
        EdgeSelect::Between(a, b) => Value::obj(vec![("between", Value::Arr(vec![Value::str(a.name()), Value::str(b.name())]))]),
        EdgeSelect::OnFaceKey(k) => Value::obj(vec![("on_face", Value::str(k.text()))]),
        EdgeSelect::BetweenKeys(a, b) => Value::obj(vec![("between", Value::Arr(vec![Value::str(a.text()), Value::str(b.text())]))]),
        EdgeSelect::Chain { between: (a, b), ends, nth } => {
            let mut items = vec![("between", Value::Arr(vec![Value::str(a.text()), Value::str(b.text())]))];
            if !ends.is_empty() {
                items.push(("ends", Value::Arr(ends.iter().map(|k| Value::str(k.text())).collect())));
            }
            if let Some(n) = nth {
                items.push(("nth", Value::Num(*n as f64)));
            }
            Value::obj(items)
        }
        EdgeSelect::OnFace(f) => Value::obj(vec![("on_face", Value::str(f.name()))]),
        EdgeSelect::Near { point, tolerance } => {
            Value::obj(vec![("near", point3_value(point)), ("tolerance", expr_value(tolerance))])
        }
        EdgeSelect::InBox { min, max } => Value::obj(vec![("in_box", Value::Arr(vec![point3_value(min), point3_value(max)]))]),
        EdgeSelect::Parallel(d) => Value::obj(vec![("parallel", point3_value(d))]),
        EdgeSelect::Radius(r) => Value::obj(vec![("radius", expr_value(r))]),
        EdgeSelect::Any(list) => Value::obj(vec![("any", Value::Arr(list.iter().map(edge_select_value).collect()))]),
        EdgeSelect::Both(list) => Value::obj(vec![("both", Value::Arr(list.iter().map(edge_select_value).collect()))]),
        EdgeSelect::Query(ask) => edge_ask_value(ask),
    }
}

/// Reads an edge selection from JSON.
pub fn read_edge_select(v: &Value) -> Result<EdgeSelect> {
    if v.as_str() == Some("all") {
        return Ok(EdgeSelect::All);
    }
    let names = "\"all\", {\"between\": [a, b]}, {\"on_face\": a}, {\"near\": [x, y, z], \"tolerance\": d}, {\"in_box\": [min, max]}, {\"parallel\": [x, y, z]}, {\"radius\": r}, {\"any\": [...]}, {\"both\": [...]} or {\"query\": q, \"count\": [least, most]}";
    if v.get("query").is_some() {
        return Ok(EdgeSelect::Query(Box::new(read_edge_ask(v)?)));
    }
    let list_of = |items: &Value| -> Result<Vec<EdgeSelect>> {
        items
            .as_array()
            .ok_or_else(|| Error::InvalidInput("\"any\" and \"both\" take a list of selections".into()))?
            .iter()
            .map(read_edge_select)
            .collect()
    };
    if let Some(pair) = v.get("between") {
        known_keys(v, &["between", "ends", "nth"])?;
        return match pair.as_array() {
            Some([a, b]) => {
                let key = |x: &Value| {
                    x.as_str().ok_or_else(|| Error::InvalidInput("\"between\" takes two face names".into())).and_then(FaceKey::parse)
                };
                let (a, b) = (key(a)?, key(b)?);
                if v.get("ends").is_some() || v.get("nth").is_some() {
                    let names = || Error::InvalidInput("\"ends\" takes a list of face names".into());
                    let ends = match v.get("ends") {
                        Some(list) => list.as_array().ok_or_else(names)?.iter().map(|x| x.as_str().ok_or_else(names).and_then(FaceKey::parse)).collect::<Result<Vec<_>>>()?,
                        None => Vec::new(),
                    };
                    let nth = match v.get("nth") {
                        Some(n) => Some(n.as_f64().filter(|n| *n >= 0.0 && n.fract() == 0.0 && *n < 1e6).ok_or_else(|| Error::InvalidInput("\"nth\" is a whole number from 0".into()))? as u32),
                        None => None,
                    };
                    return Ok(EdgeSelect::Chain { between: (a, b), ends, nth });
                }
                Ok(if a.is_plain() && b.is_plain() { EdgeSelect::Between(a.face, b.face) } else { EdgeSelect::BetweenKeys(a, b) })
            }
            _ => Err(Error::InvalidInput("\"between\" takes two face names".into())),
        };
    }
    if let Some(f) = v.get("on_face") {
        known_keys(v, &["on_face"])?;
        let name = f.as_str().ok_or_else(|| Error::InvalidInput("\"on_face\" takes a face name".into()))?;
        let key = FaceKey::parse(name)?;
        return Ok(if key.is_plain() { EdgeSelect::OnFace(key.face) } else { EdgeSelect::OnFaceKey(key) });
    }
    if let Some(p) = v.get("near") {
        known_keys(v, &["near", "tolerance"])?;
        return Ok(EdgeSelect::Near {
            point: read_point3(p)?,
            tolerance: v.get("tolerance").map(read_expr).transpose()?.unwrap_or(Expr::number(1e-3)),
        });
    }
    if let Some(b) = v.get("in_box") {
        known_keys(v, &["in_box"])?;
        return match b.as_array() {
            Some([lo, hi]) => Ok(EdgeSelect::InBox { min: read_point3(lo)?, max: read_point3(hi)? }),
            _ => Err(Error::InvalidInput("\"in_box\" takes [min, max]".into())),
        };
    }
    if let Some(d) = v.get("parallel") {
        known_keys(v, &["parallel"])?;
        return Ok(EdgeSelect::Parallel(read_point3(d)?));
    }
    if let Some(r) = v.get("radius") {
        known_keys(v, &["radius"])?;
        return Ok(EdgeSelect::Radius(read_expr(r)?));
    }
    if let Some(items) = v.get("any") {
        known_keys(v, &["any"])?;
        return Ok(EdgeSelect::Any(list_of(items)?));
    }
    if let Some(items) = v.get("both") {
        known_keys(v, &["both"])?;
        return Ok(EdgeSelect::Both(list_of(items)?));
    }
    Err(Error::InvalidInput(format!("an edge selection is one of: {names}")))
}

fn mode_value(m: Mode) -> Value {
    Value::str(match m {
        Mode::Add => "add",
        Mode::Remove => "remove",
        Mode::Intersect => "intersect",
        Mode::NewBody => "new_body",
        Mode::Surface => "surface",
    })
}

/// Where a loft's sections start, one for each, or none at all if none says.
fn loft_starts(sections: &[LoftSection], look: &Looker) -> Result<Vec<Option<Vec3>>> {
    if sections.iter().all(|s| s.start.is_none()) {
        return Ok(Vec::new());
    }
    sections.iter().map(|s| s.start.as_ref().map(|p| look.point(p)).transpose()).collect()
}

/// How a loft leaves or comes into an end, with its pull worked out.
fn loft_end(end: &LoftEndSpec, env: &Env) -> Result<coreshape::LoftEnd> {
    Ok(match end {
        LoftEndSpec::Free => coreshape::LoftEnd::Free,
        LoftEndSpec::Normal(m) => coreshape::LoftEnd::Normal(num(m, env)?),
        LoftEndSpec::Round(m) => coreshape::LoftEnd::Round(num(m, env)?),
    })
}

/// A feature's `"thin"`: `{"thickness": t, "side": "inside"}`, or nothing.
fn read_thin(v: &Value) -> Result<Option<Thin>> {
    let Some(t) = v.get("thin") else { return Ok(None) };
    known_keys(t, &["thickness", "side"])?;
    let side = match t.get("side").map(|s| s.as_str().unwrap_or("")) {
        None | Some("inside") => ThinSide::Inside,
        Some("outside") => ThinSide::Outside,
        Some("both") => ThinSide::Both,
        Some(other) => return Err(Error::InvalidInput(format!("unknown thin wall side \"{other}\"; expected inside, outside or both"))),
    };
    Ok(Some(Thin { thickness: expr_field(t, "thickness", "a thin wall")?, side }))
}

fn thin_value(t: &Thin) -> Value {
    let side = match t.side {
        ThinSide::Inside => "inside",
        ThinSide::Outside => "outside",
        ThinSide::Both => "both",
    };
    Value::obj(vec![("thickness", expr_value(&t.thickness)), ("side", Value::str(side))])
}

fn read_mode(v: &Value) -> Result<Mode> {
    match v.get("mode").and_then(Value::as_str) {
        None | Some("add") => Ok(Mode::Add),
        Some("remove") => Ok(Mode::Remove),
        Some("intersect") => Ok(Mode::Intersect),
        Some("new_body") => Ok(Mode::NewBody),
        Some("surface") => Ok(Mode::Surface),
        Some(other) => Err(Error::InvalidInput(format!("unknown mode \"{other}\"; expected add, remove, intersect, new_body or surface"))),

    }
}

/// A pattern or a mirror with its `mode`, if it has one.
fn copies_with(v: &Value, op: Op) -> Result<Op> {
    match v.get("mode") {
        None => Ok(op),
        Some(mode) if mode.as_str() == Some("new_body") => Ok(Op::CopiesApart { op: Box::new(op) }),
        Some(_) => Err(Error::InvalidInput(format!("a {}'s \"mode\" can only be \"new_body\", for copies that stay parts of their own. Without one, a copy that touches what it's of joins it", op.kind()))),
    }
}

/// A feature's operation as JSON, with the fields a caller supplies.
pub fn op_value(op: &Op) -> Value {
    match op {
        Op::SheetWith { op, with } => match op_value(op) {
            Value::Obj(mut items) => {
                items.extend(with.values().into_iter().map(|(k, v)| (k.to_string(), v)));
                Value::Obj(items)
            }
            other => other,
        },
        Op::CopiesApart { op } => match op_value(op) {
            Value::Obj(mut items) => {
                items.push(("mode".to_string(), Value::str("new_body")));
                Value::Obj(items)
            }
            other => other,
        },
        Op::TwoMoving { op } => match op_value(op) {
            Value::Obj(mut items) => {
                items.push(("overflow".to_string(), Value::str(overflow_word(coreshape::Overflow::Move))));
                Value::Obj(items)
            }
            other => other,
        },
        Op::WithFaces { op, faces } => match (op_value(op), op.faces_field()) {
            (Value::Obj(mut items), Some(field)) => {
                let ask = face_ask_value(faces);
                match items.iter_mut().find(|(k, _)| k == field) {
                    Some((_, list)) => *list = ask,
                    // After its type, where an extrude's list goes when it isn't empty.
                    None => items.insert(1, (field.to_string(), ask)),
                }
                Value::Obj(items)
            }
            (other, _) => other,
        },
        Op::Sketch { plane, regions } => Value::obj(vec![
            ("type", Value::str("sketch")),
            ("plane", placement_value(plane)),
            ("regions", Value::Arr(regions.iter().map(region_value).collect())),
        ]),
        Op::ConstrainedSketch { plane, sketch } => Value::obj(vec![
            ("type", Value::str("constrained_sketch")),
            ("plane", placement_value(plane)),
            ("sketch", sketch.to_json()),
        ]),
        Op::Extrude { sketch, start, length, mode, regions, faces, end, opposite, thin } => {
            let mut items = vec![("type", Value::str("extrude"))];
            if let Some(sketch) = sketch {
                items.push(("sketch", Value::Num(sketch.0 as f64)));
            }
            items.push(("start", expr_value(start)));
            if *end == ExtrudeEnd::Blind || *length != Expr::number(0.0) {
                items.push(("length", expr_value(length)));
            }
            items.push(("mode", mode_value(*mode)));
            if !regions.is_empty() {
                items.push(("regions", region_picks_value(regions, *sketch)));
            }
            if !faces.is_empty() {
                items.push(("faces", key_list_value(faces)));
            }
            if *end != ExtrudeEnd::Blind {
                items.push(("end", extrude_end_value(end)));
            }
            if *opposite {
                items.push(("opposite", Value::Bool(true)));
            }
            items.extend(thin.as_ref().map(|t| ("thin", thin_value(t))));
            Value::obj(items)
        }
        Op::Revolve { sketch, degrees, mode, axis, regions, thin } => {
            let mut items = vec![("type", Value::str("revolve")), ("sketch", Value::Num(sketch.0 as f64)), ("degrees", expr_value(degrees)), ("mode", mode_value(*mode))];
            match axis {
                Some(RevolveAxis::InSketch { point, direction }) => items.push(("axis", Value::obj(vec![("point", point2_value(point)), ("direction", point2_value(direction))]))),
                Some(RevolveAxis::Line(line)) => items.push(("axis", line_ref_value(line))),
                None => {}
            }
            if !regions.is_empty() {
                items.push(("regions", region_picks_value(regions, Some(*sketch))));
            }
            items.extend(thin.as_ref().map(|t| ("thin", thin_value(t))));
            Value::obj(items)
        }
        Op::Transform { motion, copy } => {
            let how = match motion {
                Motion::Translate { by } => Value::obj(vec![("type", Value::str("translate")), ("by", point3_value(by))]),
                Motion::Rotate { axis, degrees } => {
                    let mut items = vec![("type", Value::str("rotate"))];
                    items.extend(axis_items(axis));
                    items.push(("degrees", expr_value(degrees)));
                    Value::obj(items)
                }
                Motion::Frames { from, to } => Value::obj(vec![("type", Value::str("frames")), ("from", placement_value(from)), ("to", placement_value(to))]),
                Motion::Scale { point, factor } => Value::obj(vec![("type", Value::str("scale")), ("point", point_ref_value(point)), ("factor", expr_value(factor))]),
                Motion::Stretch { axis, factor } => {
                    let mut items = vec![("type", Value::str("stretch"))];
                    items.extend(axis_items(axis));
                    items.push(("factor", expr_value(factor)));
                    Value::obj(items)
                }
            };
            Value::obj(vec![("type", Value::str("transform")), ("motion", how), ("copy", Value::Bool(*copy))])
        }
        Op::DeleteBodies => Value::obj(vec![("type", Value::str("delete_bodies"))]),
        Op::BooleanBodies { operation, tools, keep_tools } => Value::obj(vec![
            ("type", Value::str("boolean")),
            (
                "operation",
                Value::str(match operation {
                    BodyBoolean::Union => "union",
                    BodyBoolean::Subtract => "subtract",
                    BodyBoolean::Intersect => "intersect",
                }),
            ),
            ("tools", body_list_value(tools)),
            ("keep_tools", Value::Bool(*keep_tools)),
        ]),
        Op::ImportStep { text, mode } => Value::obj(vec![("type", Value::str("import_step")), ("text", Value::str(text.as_str())), ("mode", mode_value(*mode))]),
        Op::ImportStepParts { text } => Value::obj(vec![("type", Value::str("import_step_parts")), ("text", Value::str(text.as_str()))]),
        Op::Fill { sketch, regions } => {
            let mut items = vec![("type", Value::str("fill")), ("sketch", Value::Num(sketch.0 as f64))];
            items.extend(regions_item(regions, *sketch));
            Value::obj(items)
        }
        Op::SheetMetal { sketch, thickness, bend_radius, k_factor, depth, flip, minimal_gap, corner, regions } => {
            let mut items = vec![("type", Value::str("sheet_metal")), ("sketch", Value::Num(sketch.0 as f64)), ("thickness", expr_value(thickness))];
            for (key, e) in [("bend_radius", bend_radius), ("k_factor", k_factor), ("depth", depth), ("minimal_gap", minimal_gap)] {
                if let Some(e) = e {
                    items.push((key, expr_value(e)));
                }
            }
            if *flip {
                items.push(("flip", Value::Bool(true)));
            }
            if *corner != Corner::Open {
                items.push(("corner", Value::str(corner.word())));
            }
            items.extend(regions_item(regions, *sketch));
            Value::obj(items)
        }
        Op::Flange { edges, length, degrees, alignment, bend_radius, flip, corner, gap } => {
            let mut items = vec![("type", Value::str("flange")), ("edges", edge_select_value(edges)), ("length", expr_value(length))];
            if let Some(e) = degrees {
                items.push(("degrees", expr_value(e)));
            }
            if *alignment != Alignment::Outer {
                items.push(("alignment", Value::str(alignment.word())));
            }
            if let Some(e) = bend_radius {
                items.push(("bend_radius", expr_value(e)));
            }
            if *flip {
                items.push(("flip", Value::Bool(true)));
            }
            if let Some(c) = corner {
                items.push(("corner", Value::str(c.word())));
            }
            if let Some(e) = gap {
                items.push(("gap", expr_value(e)));
            }
            Value::obj(items)
        }
        Op::Hem { edges, kind, length, gap, bend_radius, degrees, alignment, flip } => {
            let mut items = vec![("type", Value::str("hem")), ("edges", edge_select_value(edges)), ("kind", Value::str(kind.word()))];
            for (key, e) in [("length", length), ("gap", gap), ("bend_radius", bend_radius), ("degrees", degrees)] {
                if let Some(e) = e {
                    items.push((key, expr_value(e)));
                }
            }
            if *alignment != Alignment::Outer {
                items.push(("alignment", Value::str(alignment.word())));
            }
            if *flip {
                items.push(("flip", Value::Bool(true)));
            }
            Value::obj(items)
        }
        Op::Tab { sketch } => Value::obj(vec![("type", Value::str("tab")), ("sketch", Value::Num(sketch.0 as f64))]),
        Op::Convert { faces, bend_edges, thickness, bend_radius, k_factor, minimal_gap, corner, flip } => {
            let mut items = vec![("type", Value::str("convert")), ("faces", key_list_value(faces))];
            if let Some(edges) = bend_edges {
                items.push(("bend_edges", edge_select_value(edges)));
            }
            items.push(("thickness", expr_value(thickness)));
            for (key, e) in [("bend_radius", bend_radius), ("k_factor", k_factor), ("minimal_gap", minimal_gap)] {
                if let Some(e) = e {
                    items.push((key, expr_value(e)));
                }
            }
            if *corner != Corner::Open {
                items.push(("corner", Value::str(corner.word())));
            }
            if *flip {
                items.push(("flip", Value::Bool(true)));
            }
            Value::obj(items)
        }
        Op::Join { edges, bend_radius } => {
            let mut items = vec![("type", Value::str("join")), ("edges", edge_select_value(edges))];
            if let Some(e) = bend_radius {
                items.push(("bend_radius", expr_value(e)));
            }
            Value::obj(items)
        }
        Op::Rip { sketch, gap } => {
            let mut items = vec![("type", Value::str("rip")), ("sketch", Value::Num(sketch.0 as f64))];
            if let Some(e) = gap {
                items.push(("gap", expr_value(e)));
            }
            Value::obj(items)
        }
        Op::Bend { sketch, degrees, bend_radius, position, flip, right } => {
            let mut items = vec![("type", Value::str("bend")), ("sketch", Value::Num(sketch.0 as f64))];
            for (key, e) in [("degrees", degrees), ("bend_radius", bend_radius)] {
                if let Some(e) = e {
                    items.push((key, expr_value(e)));
                }
            }
            if *position != BendPosition::Center {
                items.push(("position", Value::str(position.word())));
            }
            if *flip {
                items.push(("flip", Value::Bool(true)));
            }
            if *right {
                items.push(("moves", Value::str("right")));
            }
            Value::obj(items)
        }
        Op::CopyFaces { faces } => Value::obj(vec![("type", Value::str("copy_faces")), ("faces", key_list_value(faces))]),
        Op::Sew { tolerance } => {
            let mut items = vec![("type", Value::str("sew"))];
            if let Some(t) = tolerance {
                items.push(("tolerance", expr_value(t)));
            }
            Value::obj(items)
        }
        Op::Trim { tool, keep } => {
            let mut items = vec![("type", Value::str("trim"))];
            match tool {
                TrimTool::Body(id) => items.push(("tool", Value::str(id.text()))),
                TrimTool::Plane(PlaneRef::Given { point, normal }) => {
                    items.push(("point", point3_value(point)));
                    items.push(("normal", point3_value(normal)));
                }
                TrimTool::Plane(plane) => items.push(("plane", plane_ref_value(plane))),
                TrimTool::Sketch(id) => items.push(("sketch", Value::Num(id.0 as f64))),
                TrimTool::ExtendedBody(id) => {
                    items.push(("tool", Value::str(id.text())));
                    items.push(("extend", Value::Bool(true)));
                }
            }
            items.push(("keep", keep_value(keep)));
            Value::obj(items)
        }
        Op::ExtendSheet { edges, end } => {
            let mut items = vec![("type", Value::str("extend")), ("edges", edge_select_value(edges))];
            items.push(match end {
                SheetEnd::Distance(d) => ("distance", expr_value(d)),
                SheetEnd::UpToFace(key) => ("up_to_face", Value::str(key.text())),
                SheetEnd::UpToPlane(plane) => ("up_to_face", plane_ref_value(plane)),
                SheetEnd::UpToPart(part) => ("up_to_part", Value::str(part.text())),
            });
            Value::obj(items)
        }
        Op::MutualTrim { tool, keep, keep_tool } => {
            Value::obj(vec![("type", Value::str("mutual_trim")), ("tool", Value::str(tool.text())), ("keep", keep_value(keep)), ("keep_tool", keep_value(keep_tool))])
        }
        Op::Hole { at, spec, end, from_sketch, opposite, numbers } => {
            let mut items = vec![("type", Value::str("hole"))];
            match at {
                HoleAt::Sketch { sketch, points } => {
                    items.push(("sketch", Value::Num(sketch.0 as f64)));
                    if !points.is_empty() {
                        items.push(("points", Value::Arr(points.iter().map(|r| Value::str(r.name())).collect())));
                    }
                }
                HoleAt::Plane { plane, points } => {
                    items.push(("plane", plane_ref_value(plane)));
                    items.push(("points", Value::Arr(points.iter().map(HolePlace::to_json).collect())));
                }
                HoleAt::Cylinder { face, points } => {
                    items.push(("face", Value::str(face.text())));
                    items.push(("points", Value::Arr(points.iter().map(point2_value).collect())));
                }
            }
            items.extend(numbers.to_json());
            items.push((
                "style",
                Value::str(match spec.style {
                    HoleStyle::Simple => "simple",
                    HoleStyle::Counterbore => "counterbore",
                    HoleStyle::Countersink => "countersink",
                    HoleStyle::SpotFace => "spot_face",
                    HoleStyle::Counterdrill => "counterdrill",
                }),
            ));
            if let Some(size) = &spec.size {
                items.push((
                    "size",
                    match size {
                        HoleSize::Named(name) => Value::str(name.clone()),
                        HoleSize::Metric(e) => Value::obj(vec![("metric", expr_value(e))]),
                    },
                ));
            }
            if spec.fit != Fit::Normal {
                items.push(("fit", Value::str(if spec.fit == Fit::Close { "close" } else { "loose" })));
            }
            if let Some(t) = &spec.tapped {
                let mut thread = Vec::new();
                if let Some(p) = &t.pitch {
                    thread.push(("pitch", expr_value(p)));
                }
                if let Some(d) = &t.depth {
                    thread.push(("depth", expr_value(d)));
                }
                items.push(("tapped", if thread.is_empty() { Value::Bool(true) } else { Value::obj(thread) }));
            }
            for (key, value) in [
                ("diameter", &spec.diameter),
                ("cbore_diameter", &spec.cbore_diameter),
                ("cbore_depth", &spec.cbore_depth),
                ("csink_diameter", &spec.csink_diameter),
                ("csink_angle", &spec.csink_angle),
                ("tip_angle", &spec.tip_angle),
            ] {
                if let Some(e) = value {
                    items.push((key, expr_value(e)));
                }
            }
            match end {
                HoleEnd::Blind(depth) => {
                    items.push(("end", Value::str("blind")));
                    items.push(("depth", expr_value(depth)));
                }
                HoleEnd::ThroughAll => items.push(("end", Value::str("through_all"))),
                HoleEnd::UpToNext => items.push(("end", Value::str("up_to_next"))),
                HoleEnd::UpTo(end) => items.push(("end", extrude_end_value(end))),
            }
            if *from_sketch {
                items.push(("from_sketch", Value::Bool(true)));
            }
            if *opposite {
                items.push(("opposite", Value::Bool(true)));
            }
            Value::obj(items)
        }
        Op::Gear { spec, mode } => {
            let mut items = spec.value();
            items.push(("mode", mode_value(*mode)));
            Value::obj(items)
        }
        Op::Rib { sketch, thickness, direction, flip, extend } => Value::obj(vec![
            ("type", Value::str("rib")),
            ("sketch", Value::Num(sketch.0 as f64)),
            ("thickness", expr_value(thickness)),
            ("direction", Value::str(if *direction == RibDirection::Normal { "normal" } else { "parallel" })),
            ("flip", Value::Bool(*flip)),
            ("extend", Value::Bool(*extend)),
        ]),
        Op::Split { tool, keep_tool } => {
            let mut items = vec![("type", Value::str("split"))];
            match tool {
                SplitTool::Plane(plane) => items.push(("plane", plane_ref_value(plane))),
                SplitTool::Face(key) => items.push(("face", Value::str(key.text()))),
                SplitTool::Body(id) => items.push(("tool", Value::str(id.text()))),
            }
            if !keep_tool {
                items.push(("keep_tool", Value::Bool(false)));
            }
            Value::obj(items)
        }
        Op::Solid { primitive, at, mode } => {
            let mut items = vec![("type", Value::str("solid"))];
            match primitive {
                Primitive::Box { dx, dy, dz } => {
                    items.push(("shape", Value::str("box")));
                    items.push(("dx", expr_value(dx)));
                    items.push(("dy", expr_value(dy)));
                    items.push(("dz", expr_value(dz)));
                }
                Primitive::Cylinder { radius, height } => {
                    items.push(("shape", Value::str("cylinder")));
                    items.push(("radius", expr_value(radius)));
                    items.push(("height", expr_value(height)));
                }
                Primitive::Cone { r0, r1, height } => {
                    items.push(("shape", Value::str("cone")));
                    items.push(("r0", expr_value(r0)));
                    items.push(("r1", expr_value(r1)));
                    items.push(("height", expr_value(height)));
                }
                Primitive::Sphere { radius } => {
                    items.push(("shape", Value::str("sphere")));
                    items.push(("radius", expr_value(radius)));
                }
                Primitive::Torus { major, minor } => {
                    items.push(("shape", Value::str("torus")));
                    items.push(("major", expr_value(major)));
                    items.push(("minor", expr_value(minor)));
                }
            }
            items.push(("at", placement_value(at)));
            items.push(("mode", mode_value(*mode)));
            Value::obj(items)
        }
        Op::Loft { sections, mode, thin, shape } => {
            let mut items = vec![
                ("type", Value::str("loft")),
                (
                    "sections",
                    Value::Arr(
                        sections
                            .iter()
                            .map(|s| {
                                let id = s.sketch.map(|id| Value::Num(id.0 as f64));
                                let mut items = Vec::new();
                                match (id, &s.face) {
                                    (Some(id), _) if s.region.is_none() && s.start.is_none() => return id,
                                    (Some(id), _) => items.push(("sketch", id)),
                                    (None, face) => items.extend(face.as_ref().map(|f| ("face", Value::str(f.text())))),
                                }
                                items.extend(s.region.as_ref().map(region_item));
                                items.extend(s.imprint.item());
                                items.extend(others::item(&s.with));
                                items.extend(s.start.as_ref().map(|p| ("start", planes::point_ref_value(p))));
                                Value::obj(items)
                            })
                            .collect(),
                    ),
                ),
                ("mode", mode_value(*mode)),
            ];
            items.extend(thin.as_ref().map(|t| ("thin", thin_value(t))));
            // Only what isn't a plain loft's, so that a plain one is written as it always was.
            items.extend(shape.from.as_ref().map(|p| ("from", planes::point_ref_value(p))));
            items.extend(shape.to.as_ref().map(|p| ("to", planes::point_ref_value(p))));
            if shape.closed {
                items.push(("closed", Value::Bool(true)));
            }
            if !shape.guides.is_empty() {
                items.push(("guides", ids_value(&shape.guides)));
            }
            for (key, end) in [("start", &shape.start), ("end", &shape.end)] {
                match end {
                    LoftEndSpec::Free => {}
                    LoftEndSpec::Normal(m) => items.push((key, Value::obj(vec![("normal", expr_value(m))]))),
                    LoftEndSpec::Round(m) => items.push((key, Value::obj(vec![("round", expr_value(m))]))),
                }
            }
            Value::obj(items)
        }
        Op::Sweep { sketch, path, mode, regions, thin } => {
            let mut items = vec![("type", Value::str("sweep")), ("sketch", Value::Num(sketch.0 as f64)), ("path", sweep_path_value(path)), ("mode", mode_value(*mode))];
            items.extend(regions_item(regions, *sketch));
            items.extend(how_items(path.parts().1));
            items.extend(thin.as_ref().map(|t| ("thin", thin_value(t))));
            Value::obj(items)
        }
        Op::Pattern { of, along } => {
            let mut items = vec![("type", Value::str("pattern")), ("of", ids_value(of))];
            match along {
                PatternPath::Linear { direction, count, spacing } => {
                    items.push(("direction", match direction {
                        LineRef::Given { direction, .. } => point3_value(direction),
                        line => line_ref_value(line),
                    }));
                    items.push(("count", expr_value(count)));
                    items.push(("spacing", expr_value(spacing)));
                }
                PatternPath::Circular { axis, count, degrees } => {
                    match axis {
                        LineRef::Given { point, direction } => {
                            items.push(("center", point3_value(point)));
                            items.push(("axis", point3_value(direction)));
                        }
                        line => items.push(("axis", line_ref_value(line))),
                    }
                    items.push(("count", expr_value(count)));
                    items.push(("degrees", expr_value(degrees)));
                }
            }
            Value::obj(items)
        }
        Op::Mirror { of, plane } => {
            let mut items = vec![("type", Value::str("mirror")), ("of", ids_value(of))];
            match plane {
                PlaneRef::Given { point, normal } => {
                    items.push(("point", point3_value(point)));
                    items.push(("normal", point3_value(normal)));
                }
                plane => items.push(("plane", plane_ref_value(plane))),
            }
            Value::obj(items)
        }
        Op::Helix { sketch, axis, pitch, turns, left_handed, mode, regions } => {
            let mut items = vec![("type", Value::str("helix")), ("sketch", Value::Num(sketch.0 as f64))];
            items.extend(axis_items(axis));
            items.extend([("pitch", expr_value(pitch)), ("turns", expr_value(turns)), ("left_handed", Value::Bool(*left_handed)), ("mode", mode_value(*mode))]);
            items.extend(regions_item(regions, *sketch));
            Value::obj(items)
        }
        Op::FullRound { side1, middle, side2 } => Value::obj(vec![("type", Value::str("full_round")), ("side1", key_list_value(side1)), ("middle", key_list_value(middle)), ("side2", key_list_value(side2))]),
        Op::DeleteFace { faces } => Value::obj(vec![("type", Value::str("delete_face")), ("faces", key_list_value(faces))]),
        Op::RemoveFaces { faces } => Value::obj(vec![("type", Value::str("delete_face")), ("faces", key_list_value(faces)), ("leave_open", Value::Bool(true))]),
        Op::Thicken { faces, thickness, mode } => Value::obj(vec![
            ("type", Value::str("thicken")),
            ("faces", key_list_value(faces)),
            ("thickness", expr_value(thickness)),
            ("mode", mode_value(*mode)),
        ]),
        Op::Offset { distance } => Value::obj(vec![("type", Value::str("offset")), ("distance", expr_value(distance))]),
        Op::Shell { open, thickness } => Value::obj(vec![
            ("type", Value::str("shell")),
            ("open", face_list_value(open)),
            ("thickness", expr_value(thickness)),
        ]),
        Op::Draft { faces, neutral, degrees } => {
            let mut items = vec![("type", Value::str("draft")), ("faces", face_list_value(faces))];
            match neutral {
                PlaneRef::Given { point, normal } => {
                    items.push(("pull", point3_value(normal)));
                    items.push(("neutral", point3_value(point)));
                }
                plane => items.push(("neutral", plane_ref_value(plane))),
            }
            items.push(("degrees", expr_value(degrees)));
            Value::obj(items)
        }
        Op::Fillet { edges, radius, propagate } => Value::obj(vec![
            ("type", Value::str("fillet")),
            ("edges", edge_select_value(edges)),
            ("radius", expr_value(radius)),
            ("propagate", Value::Bool(*propagate)),
        ]),
        Op::FilletRadii { sets } => Value::obj(vec![
            ("type", Value::str("fillet_radii")),
            (
                "sets",
                Value::Arr(
                    sets.iter()
                        .map(|set| {
                            let mut items = vec![("edges", edge_select_value(&set.edges))];
                            match &set.radius {
                                RadiusLaw::Constant(r) => items.push(("radius", expr_value(r))),
                                RadiusLaw::Along { stations, start } => {
                                    let list = stations.iter().map(|(at, r)| Value::obj(vec![("at", expr_value(at)), ("radius", expr_value(r))])).collect();
                                    items.push(("along", Value::Arr(list)));
                                    if let Some(p) = start {
                                        items.push(("start", point3_value(p)));
                                    }
                                }
                            }
                            Value::obj(items)
                        })
                        .collect(),
                ),
            ),
        ]),
        Op::FilletShaped { edges, radius, second, flip, flipped, rho, propagate } => {
            let mut items = vec![("type", Value::str("fillet")), ("edges", edge_select_value(edges)), ("radius", expr_value(radius))];
            items.extend(second.iter().map(|x| ("radius2", expr_value(x))));
            items.extend(flip.then_some(("flip", Value::Bool(true))));
            items.extend(flipped.iter().map(|f| ("flipped", edge_select_value(f))));
            items.extend(rho.iter().map(|x| ("rho", expr_value(x))));
            items.push(("propagate", Value::Bool(*propagate)));
            Value::obj(items)
        }
        Op::FilletCurved { edges, radius, second, flip, flipped, rho, magnitude, smooth_corners, propagate } => {
            let mut items = vec![("type", Value::str("fillet")), ("edges", edge_select_value(edges)), ("radius", expr_value(radius))];
            items.extend(second.iter().map(|x| ("radius2", expr_value(x))));
            items.extend(flip.then_some(("flip", Value::Bool(true))));
            items.extend(flipped.iter().map(|f| ("flipped", edge_select_value(f))));
            items.extend(rho.iter().map(|x| ("rho", expr_value(x))));
            items.extend(magnitude.iter().map(|x| ("curvature", expr_value(x))));
            items.extend(smooth_corners.then_some(("smooth_corners", Value::Bool(true))));
            items.push(("propagate", Value::Bool(*propagate)));
            Value::obj(items)
        }
        Op::FilletPart { edges, radius, from, to, start } => {
            let mut part = vec![("from", from.value()), ("to", to.value())];
            part.extend(start.iter().map(|p| ("start", point3_value(p))));
            Value::obj(vec![("type", Value::str("fillet")), ("edges", edge_select_value(edges)), ("radius", expr_value(radius)), ("part", Value::obj(part))])
        }
        Op::FilletOverflow { edges, radius, overflow, propagate } => Value::obj(vec![
            ("type", Value::str("fillet")),
            ("edges", edge_select_value(edges)),
            ("radius", expr_value(radius)),
            ("overflow", Value::str(overflow_word(*overflow))),
            ("propagate", Value::Bool(*propagate)),
        ]),
        Op::FilletWidth { edges, width, propagate } => Value::obj(vec![
            ("type", Value::str("fillet")),
            ("edges", edge_select_value(edges)),
            ("width", expr_value(width)),
            ("propagate", Value::Bool(*propagate)),
        ]),
        Op::Chamfer { edges, distance, propagate } => Value::obj(vec![
            ("type", Value::str("chamfer")),
            ("edges", edge_select_value(edges)),
            ("distance", expr_value(distance)),
            ("propagate", Value::Bool(*propagate)),
        ]),
        Op::ChamferOverflow { edges, distance, overflow, propagate } => Value::obj(vec![
            ("type", Value::str("chamfer")),
            ("edges", edge_select_value(edges)),
            ("distance", expr_value(distance)),
            ("overflow", Value::str(overflow_word(*overflow))),
            ("propagate", Value::Bool(*propagate)),
        ]),
        Op::ChamferTwo { edges, distance, second, flip, flipped, propagate } => {
            let mut items = vec![("type", Value::str("chamfer")), ("edges", edge_select_value(edges)), ("distance", expr_value(distance)), ("distance2", expr_value(second))];
            items.extend(flip.then_some(("flip", Value::Bool(true))));
            items.extend(flipped.iter().map(|f| ("flipped", edge_select_value(f))));
            items.push(("propagate", Value::Bool(*propagate)));
            Value::obj(items)
        }
        Op::Plane { def, flip } => planes::plane_value(def, *flip),
    }
}

fn face_list_value(list: &[FaceRef]) -> Value {
    Value::Arr(list.iter().map(|f| Value::str(f.name())).collect())
}

/// A sweep's path: a list of steps, `{"sketch": 5}`, `{"sketch": 5, "curves": [3, 7]}` or `{"edges": selection}`.
fn sweep_path_value(path: &SweepPath) -> Value {
    match path {
        SweepPath::Steps(steps) => Value::Arr(
            steps
                .iter()
                .map(|step| match step {
                    SweepStep::Line { length } => Value::obj(vec![("line", expr_value(length))]),
                    SweepStep::Arc { radius, degrees, toward_degrees } => {
                        Value::obj(vec![("arc_radius", expr_value(radius)), ("degrees", expr_value(degrees)), ("toward_degrees", expr_value(toward_degrees))])
                    }
                })
                .collect(),
        ),
        SweepPath::Sketch(id) => Value::obj(vec![("sketch", Value::Num(id.0 as f64))]),
        SweepPath::Curves { sketch, curves } => {
            Value::obj(vec![("sketch", Value::Num(sketch.0 as f64)), ("curves", Value::Arr(curves.iter().map(|c| Value::Num(c.0 as f64)).collect()))])
        }
        SweepPath::Edges(edges) => Value::obj(vec![("edges", edge_select_value(edges))]),
        SweepPath::Turning(t) => sweep_path_value(&t.along),
    }
}

fn key_list_value(list: &[FaceKey]) -> Value {
    Value::Arr(list.iter().map(|f| Value::str(f.text())).collect())
}

fn read_key_list(v: &Value, key: &str) -> Result<Vec<FaceKey>> {
    let bad = || Error::InvalidInput(format!("\"{key}\" must be a list of face names or keys"));
    match v.get(key) {
        None => Ok(Vec::new()),
        Some(list) => list.as_array().ok_or_else(bad)?.iter().map(|n| FaceKey::parse(n.as_str().ok_or_else(bad)?)).collect(),
    }
}

fn read_face_list(v: &Value, key: &str) -> Result<Vec<FaceRef>> {
    let bad = || Error::InvalidInput(format!("\"{key}\" must be a list of face names"));
    match v.get(key) {
        None => Ok(Vec::new()),
        Some(list) => list
            .as_array()
            .ok_or_else(bad)?
            .iter()
            .map(|n| {
                let name = n.as_str().ok_or_else(bad)?;
                if name.contains(['@', '[', '#']) {
                    return Err(Error::InvalidInput(format!("\"{key}\" takes plain face names for now, so it can't take the key {name}")));
                }
                FaceRef::parse(name)
            })
            .collect(),
    }
}

fn ids_value(ids: &[FeatureId]) -> Value {
    Value::Arr(ids.iter().map(|f| Value::Num(f.0 as f64)).collect())
}

fn read_ids(v: &Value) -> Result<Vec<FeatureId>> {
    let bad = || Error::InvalidInput("\"of\" must be a list of feature ids; leave it out to copy the whole body".to_string());
    match v.get("of") {
        None => Ok(Vec::new()),
        Some(list) => list
            .as_array()
            .ok_or_else(bad)?
            .iter()
            .map(|n| n.as_f64().filter(|x| x.fract() == 0.0 && *x >= 1.0 && *x < 4e9).map(|x| FeatureId(x as u32)).ok_or_else(bad))
            .collect(),
    }
}

fn read_sketch_id(v: &Value) -> Result<FeatureId> {
    let id = field(v, "sketch", "this feature")?
        .as_f64()
        .filter(|n| n.fract() == 0.0 && *n >= 1.0 && *n < u32::MAX as f64)
        .ok_or_else(|| Error::InvalidInput("\"sketch\" must be a feature id".into()))?;
    Ok(FeatureId(id as u32))
}

/// Reads a feature's operation from JSON. `extra` lists fields owned by the caller.
pub fn read_op(v: &Value, extra: &[&str]) -> Result<Op> {
    // A query stands where the list of faces goes, and is read apart from the rest.
    if let Value::Obj(items) = v {
        let field = match v.get("type").and_then(Value::as_str) {
            Some("shell") => "open",
            Some("draft" | "delete_face" | "thicken" | "copy_faces" | "extrude" | "convert") => "faces",
            _ => "",
        };
        if let Some(ask) = v.get(field).filter(|a| matches!(a, Value::Obj(_))) {
            let rest = Value::Obj(items.iter().filter(|(k, _)| k != field).cloned().collect());
            return read_listed_op(&rest, extra, true)?.asking_faces(read_face_ask(ask)?);
        }
    }
    read_listed_op(v, extra, false)
}

/// Reads a feature whose faces are a list, or are `asked` for by a query that's been taken out.
fn read_listed_op(v: &Value, extra: &[&str], asked: bool) -> Result<Op> {
    // A sheet metal feature's choices are fields of its own, read apart from its plain ones.
    let choices = sheet_choices::fields_of(v.get("type").and_then(Value::as_str).unwrap_or(""));
    if !choices.is_empty() {
        let with = SheetChoices::read(v)?;
        let op = read_plain_op(v, &[extra, choices].concat(), asked)?;
        return Ok(if with.is_empty() { op } else { Op::SheetWith { op: Box::new(op), with } });
    }
    read_plain_op(v, extra, asked)
}

fn read_plain_op(v: &Value, extra: &[&str], asked: bool) -> Result<Op> {
    let with = |own: &[&str]| -> Result<()> {
        let mut all: Vec<&str> = own.to_vec();
        all.extend_from_slice(extra);
        known_keys(v, &all)
    };
    let kind = field(v, "type", "a feature")?.as_str().unwrap_or("");
    match kind {
        "sketch" => {
            with(&["type", "plane", "regions"])?;
            let plane = match v.get("plane") {
                Some(p) => read_placement(p)?,
                None => Placement::xy(0.0),
            };
            let regions = field(v, "regions", "a sketch")?
                .as_array()
                .ok_or_else(|| Error::InvalidInput("a sketch's regions must be a list".into()))?
                .iter()
                .map(read_region)
                .collect::<Result<Vec<Region>>>()?;
            Ok(Op::Sketch { plane, regions })
        }
        "constrained_sketch" => {
            with(&["type", "plane", "sketch"])?;
            let plane = match v.get("plane") {
                Some(p) => read_placement(p)?,
                None => Placement::xy(0.0),
            };
            let sketch = coreshape_sketch::Sketch::from_json(field(v, "sketch", "a constrained sketch")?)
                .map_err(|e| {
                    note_faults(&e.message, None, &e.faults);
                    Error::InvalidInput(e.message)
                })?;
            for e in sketch.projected() {
                read_projection(&e.projection.as_ref().expect("projected").from).map_err(|why| Error::InvalidInput(noted(format!("projected entity {}: {why}", e.id.0), None, Reason::BadProjection, &[e.id])))?;
            }
            Ok(Op::ConstrainedSketch { plane, sketch })
        }
        "extrude" => {
            with(&["type", "sketch", "start", "length", "mode", "regions", "faces", "end", "opposite", "thin"])?;
            let named = v.get("sketch").map(|_| read_sketch_id(v)).transpose()?;
            let regions = read_region_picks(v, named, "an extrude")?;
            let faces = read_key_list(v, "faces")?;
            let sketch = match (named, regions.first()) {
                (Some(id), _) => Some(id),
                (None, Some(first)) => Some(first.sketch),
                (None, None) if !faces.is_empty() || asked => None,
                (None, None) => return Err(Error::InvalidInput("an extrude needs a \"sketch\", \"regions\" or \"faces\"".into())),
            };
            let end = read_extrude_end(v)?;
            let length = match (&end, v.get("length")) {
                (ExtrudeEnd::Blind, _) => expr_field(v, "length", "an extrude")?,
                (_, Some(length)) => read_expr(length)?,
                (_, None) => Expr::number(0.0),
            };
            let opposite = match v.get("opposite") {
                None => false,
                Some(b) => b.as_bool().ok_or_else(|| Error::InvalidInput("an extrude's \"opposite\" must be true or false".into()))?,
            };
            let thin = read_thin(v)?;
            Ok(Op::Extrude { sketch, start: v.get("start").map(read_expr).transpose()?.unwrap_or(Expr::number(0.0)), length, mode: read_mode(v)?, regions, faces, end, opposite, thin })
        }
        "revolve" => {
            with(&["type", "sketch", "degrees", "mode", "axis", "regions", "thin"])?;
            let (sketch, regions) = read_sketch_and_regions(v, "a revolve")?;
            let axis = match v.get("axis") {
                None => None,
                // Two numbers each is a line in the sketch's plane, and anything else names a line.
                Some(a) if a.get("direction").and_then(Value::as_array).is_some_and(|d| d.len() == 2) => {
                    known_keys(a, &["point", "direction"])?;
                    let need = |key: &str| a.get(key).ok_or_else(|| Error::InvalidInput(format!("a revolve's axis needs a \"{key}\"")));
                    Some(RevolveAxis::InSketch { point: read_point2(need("point")?)?, direction: read_point2(need("direction")?)? })
                }
                Some(a) => Some(RevolveAxis::Line(read_line_ref(a)?)),
            };
            Ok(Op::Revolve { sketch, degrees: v.get("degrees").map(read_expr).transpose()?.unwrap_or(Expr::number(360.0)), mode: read_mode(v)?, axis, regions, thin: read_thin(v)? })
        }
        "transform" => {
            with(&["type", "motion", "copy"])?;
            let m = field(v, "motion", "a transform")?;
            let at = |key: &str, what: &str| -> Result<Point3> { read_point3(field(m, key, what)?) };
            let motion = match field(m, "type", "a transform's motion")?.as_str().unwrap_or("") {
                "translate" => {
                    known_keys(m, &["type", "by"])?;
                    Motion::Translate { by: at("by", "a translation")? }
                }
                "rotate" => {
                    known_keys(m, &["type", "point", "axis", "degrees"])?;
                    Motion::Rotate { axis: read_axis(m, None, "a rotation")?, degrees: expr_field(m, "degrees", "a rotation")? }
                }
                "frames" => {
                    known_keys(m, &["type", "from", "to"])?;
                    Motion::Frames { from: read_placement(field(m, "from", "a transform by frames")?)?, to: read_placement(field(m, "to", "a transform by frames")?)? }
                }
                "scale" => {
                    known_keys(m, &["type", "point", "factor"])?;
                    Motion::Scale { point: m.get("point").map(read_point_ref).transpose()?.unwrap_or(PointRef::Origin), factor: expr_field(m, "factor", "a scale")? }
                }
                "stretch" => {
                    known_keys(m, &["type", "point", "axis", "factor"])?;
                    Motion::Stretch { axis: read_axis(m, None, "a stretch")?, factor: expr_field(m, "factor", "a stretch")? }
                }
                other => return Err(Error::InvalidInput(format!("unknown motion \"{other}\"; expected translate, rotate, frames, scale or stretch"))),
            };
            let copy = match v.get("copy") {
                None => false,
                Some(c) => c.as_bool().ok_or_else(|| Error::InvalidInput("\"copy\" must be true or false".into()))?,
            };
            Ok(Op::Transform { motion, copy })
        }
        "delete_bodies" => {
            with(&["type"])?;
            Ok(Op::DeleteBodies)
        }
        "boolean" => {
            with(&["type", "operation", "tools", "keep_tools"])?;
            let operation = match field(v, "operation", "a boolean")?.as_str().unwrap_or("") {
                "union" => BodyBoolean::Union,
                "subtract" => BodyBoolean::Subtract,
                "intersect" => BodyBoolean::Intersect,
                other => return Err(Error::InvalidInput(format!("unknown Boolean \"{other}\"; expected union, subtract or intersect"))),
            };
            let keep_tools = match v.get("keep_tools") {
                None => false,
                Some(c) => c.as_bool().ok_or_else(|| Error::InvalidInput("\"keep_tools\" must be true or false".into()))?,
            };
            Ok(Op::BooleanBodies { operation, tools: read_body_list(v, "tools")?, keep_tools })
        }
        "import_step" => {
            with(&["type", "text", "mode"])?;
            let text = field(v, "text", "an imported file")?
                .as_str()
                .ok_or_else(|| Error::InvalidInput("an imported file's \"text\" must be the STEP file as text".into()))?;
            Ok(Op::ImportStep { text: text.into(), mode: read_mode(v)? })
        }
        "import_step_parts" => {
            with(&["type", "text"])?;
            let text = field(v, "text", "imported parts")?
                .as_str()
                .ok_or_else(|| Error::InvalidInput("imported parts' \"text\" must be the STEP file as text".into()))?;
            Ok(Op::ImportStepParts { text: text.into() })
        }
        "fill" => {
            with(&["type", "sketch", "regions"])?;
            let (sketch, regions) = read_sketch_and_regions(v, "a fill")?;
            Ok(Op::Fill { sketch, regions })
        }
        "copy_faces" => {
            with(&["type", "faces"])?;
            Ok(Op::CopyFaces { faces: read_key_list(v, "faces")? })
        }
        "sew" => {
            with(&["type", "tolerance"])?;
            Ok(Op::Sew { tolerance: v.get("tolerance").map(read_expr).transpose()? })
        }
        "trim" => {
            with(&["type", "tool", "extend", "point", "normal", "plane", "sketch", "keep"])?;
            let extend = read_yes(v, "extend")?;
            let tool = match (v.get("tool"), v.get("point"), v.get("sketch"), v.get("plane")) {
                (Some(t), None, None, None) => {
                    let name = t.as_str().ok_or_else(|| Error::InvalidInput("a trim's \"tool\" must be the name of a body, like f3 or f3.2".into()))?;
                    let id = BodyId::parse(name)?;
                    if extend { TrimTool::ExtendedBody(id) } else { TrimTool::Body(id) }
                }
                _ if extend => return Err(Error::InvalidInput("a trim's \"extend\" is for a \"tool\" that's a sheet. A plane and a sketch already reach right across".into())),
                (None, Some(p), None, None) => TrimTool::Plane(PlaneRef::Given { point: read_point3(p)?, normal: read_point3(field(v, "normal", "a trim by a plane")?)? }),
                (None, None, Some(_), None) => TrimTool::Sketch(read_sketch_id(v)?),
                (None, None, None, Some(p)) if v.get("normal").is_none() => TrimTool::Plane(read_plane_ref(p)?),
                _ => return Err(Error::InvalidInput("a trim takes one of \"tool\", a body, \"plane\", or \"point\" and \"normal\", a plane, or \"sketch\"".into())),
            };
            let keep = read_keep(v, "keep")?;
            Ok(Op::Trim { tool, keep })
        }
        "extend" => {
            with(&["type", "edges", "distance", "up_to_face", "up_to_part"])?;
            let edges = read_edge_select(field(v, "edges", "extending a sheet")?)?;
            let end = match (v.get("distance"), v.get("up_to_face"), v.get("up_to_part")) {
                (Some(d), None, None) => SheetEnd::Distance(read_expr(d)?),
                (None, Some(face), None) => match face.as_str() {
                    Some(name) if !matches!(name, "top" | "front" | "right") => SheetEnd::UpToFace(FaceKey::parse(name)?),
                    _ => SheetEnd::UpToPlane(read_plane_ref(face)?),
                },
                (None, None, Some(part)) => {
                    let name = part.as_str().ok_or_else(|| Error::InvalidInput("\"up_to_part\" must be the name of a body, like f3 or f3.2".into()))?;
                    SheetEnd::UpToPart(BodyId::parse(name)?)
                }
                _ => return Err(Error::InvalidInput("extending a sheet takes one of \"distance\", \"up_to_face\" and \"up_to_part\"".into())),
            };
            Ok(Op::ExtendSheet { edges, end })
        }
        "mutual_trim" => {
            with(&["type", "tool", "keep", "keep_tool"])?;
            let tool = field(v, "tool", "a mutual trim")?.as_str().ok_or_else(|| Error::InvalidInput("a mutual trim's \"tool\" must be the name of a body, like f3 or f3.2".into()))?;
            Ok(Op::MutualTrim { tool: BodyId::parse(tool)?, keep: read_keep(v, "keep")?, keep_tool: read_keep(v, "keep_tool")? })
        }
        "gear" => {
            with(&gear::FIELDS)?;
            let mode = read_mode(v)?;
            if mode == Mode::Surface {
                return Err(Error::InvalidInput("a gear is a solid: its \"mode\" is add, remove, intersect or new_body".into()));
            }
            Ok(Op::Gear { spec: Box::new(GearSpec::read(v)?), mode })
        }
        "rib" => {
            with(&["type", "sketch", "thickness", "direction", "flip", "extend"])?;
            let flag = |key: &str, default: bool| -> Result<bool> {
                match v.get(key) {
                    None => Ok(default),
                    Some(b) => b.as_bool().ok_or_else(|| Error::InvalidInput(format!("a rib's \"{key}\" must be true or false"))),
                }
            };
            let direction = match v.get("direction").map(|d| d.as_str().unwrap_or("")) {
                None | Some("parallel") => RibDirection::Parallel,
                Some("normal") => RibDirection::Normal,
                Some(other) => return Err(Error::InvalidInput(format!("unknown rib direction \"{other}\"; expected parallel or normal"))),
            };
            Ok(Op::Rib { sketch: read_sketch_id(v)?, thickness: expr_field(v, "thickness", "a rib")?, direction, flip: flag("flip", false)?, extend: flag("extend", true)? })
        }
        "hole" => {
            with(&[
                "type", "sketch", "plane", "face", "points", "style", "size", "fit", "tapped", "diameter", "cbore_diameter", "cbore_depth", "csink_diameter", "csink_angle", "tip_angle",
                "end", "depth", "from_sketch", "opposite", "numbers", "gone",
            ])?;
            let flag = |key: &str| -> Result<bool> {
                match v.get(key) {
                    None => Ok(false),
                    Some(b) => b.as_bool().ok_or_else(|| Error::InvalidInput(format!("a hole's \"{key}\" must be true or false"))),
                }
            };
            let points = v.get("points").map(|p| p.as_array().ok_or_else(|| Error::InvalidInput("a hole's \"points\" must be a list".into()))).transpose()?.unwrap_or(&[]);
            let at = match (v.get("sketch"), v.get("plane"), v.get("face")) {
                (Some(_), None, None) => HoleAt::Sketch {
                    sketch: read_sketch_id(v)?,
                    points: points
                        .iter()
                        .map(|p| {
                            let text = p.as_str().ok_or_else(|| Error::InvalidInput("a hole's sketch points are named as constraints name them, like \"7\" or \"9.center\"".into()))?;
                            coreshape_sketch::Ref::parse(text).map_err(Error::InvalidInput)
                        })
                        .collect::<Result<_>>()?,
                },
                (None, Some(plane), None) => HoleAt::Plane { plane: read_plane_ref(plane)?, points: points.iter().map(HolePlace::read).collect::<Result<_>>()? },
                (None, None, Some(face)) => HoleAt::Cylinder {
                    face: FaceKey::parse(face.as_str().ok_or_else(|| Error::InvalidInput("a hole's \"face\" is a cylinder face's name or key, like \"f2:side.3\"".into()))?)?,
                    points: points.iter().map(read_point2).collect::<Result<_>>()?,
                },
                _ => return Err(Error::InvalidInput("a hole takes its points from a \"sketch\" or a \"plane\", or from a cylinder's \"face\", and one of them".into())),
            };
            let style = match v.get("style").map(|s| s.as_str().unwrap_or("")) {
                None | Some("simple") => HoleStyle::Simple,
                Some("counterbore") => HoleStyle::Counterbore,
                Some("countersink") => HoleStyle::Countersink,
                Some("spot_face") => HoleStyle::SpotFace,
                Some("counterdrill") => HoleStyle::Counterdrill,
                Some(other) => return Err(Error::InvalidInput(format!("unknown hole style \"{other}\"; expected simple, counterbore, countersink, spot_face or counterdrill"))),
            };
            let fit = match v.get("fit").map(|s| s.as_str().unwrap_or("")) {
                None | Some("normal") => Fit::Normal,
                Some("close") => Fit::Close,
                Some("loose") => Fit::Loose,
                Some(other) => return Err(Error::InvalidInput(format!("unknown hole fit \"{other}\"; expected close, normal or loose"))),
            };
            let opt = |key: &str| v.get(key).map(read_expr).transpose();
            let tapped = match v.get("tapped") {
                None | Some(Value::Bool(false)) => None,
                Some(Value::Bool(true)) => Some(Tapped { pitch: None, depth: None }),
                Some(t @ Value::Obj(_)) => {
                    known_keys(t, &["pitch", "depth"])?;
                    Some(Tapped { pitch: t.get("pitch").map(read_expr).transpose()?, depth: t.get("depth").map(read_expr).transpose()? })
                }
                Some(_) => return Err(Error::InvalidInput("a hole's \"tapped\" is true, or says its \"pitch\" and \"depth\"".into())),
            };
            let size = match v.get("size") {
                None => None,
                Some(Value::Str(s)) => Some(HoleSize::Named(s.clone())),
                Some(s) => {
                    let metric = s.get("metric").ok_or_else(|| Error::InvalidInput("a hole's \"size\" is a name in quotes, like \"M6\", \"1/4-20 UNC\" or \"1/4 NPT\", or {\"metric\": \"screw_d\"}, a metric screw's diameter, which can be an expression".into()))?;
                    known_keys(s, &["metric"])?;
                    Some(HoleSize::Metric(read_expr(metric)?))
                }
            };
            let spec = HoleSpec {
                style,
                size,
                fit,
                tapped,
                diameter: opt("diameter")?,
                cbore_diameter: opt("cbore_diameter")?,
                cbore_depth: opt("cbore_depth")?,
                csink_diameter: opt("csink_diameter")?,
                csink_angle: opt("csink_angle")?,
                tip_angle: opt("tip_angle")?,
            };
            let kind = v.get("end").map(|e| e.as_str().or_else(|| e.get("type").and_then(Value::as_str)).unwrap_or(""));
            let end = match kind {
                Some("up_to_face" | "up_to_part" | "up_to_vertex") => HoleEnd::UpTo(read_extrude_end(v)?),
                None | Some("blind") => HoleEnd::Blind(expr_field(v, "depth", "a blind hole")?),
                Some("through_all") => HoleEnd::ThroughAll,
                Some("up_to_next") if v.get("end").is_some_and(|e| e.get("among").is_some_and(|a| a.as_str() != Some("scope"))) => {
                    return Err(Error::InvalidInput("a hole up to the next goes through the first wall of the parts it acts on: \"among\": \"all\" is for an extrude that adds or makes a part".into()))
                }
                Some("up_to_next") => HoleEnd::UpToNext,
                Some(other) => return Err(Error::InvalidInput(format!("unknown hole end \"{other}\"; expected blind, through_all, up_to_next, up_to_face, up_to_part or up_to_vertex"))),
            };
            if !matches!(end, HoleEnd::Blind(_)) && v.get("depth").is_some() {
                return Err(Error::InvalidInput("a hole's \"depth\" is for a blind hole".into()));
            }
            Ok(Op::Hole { at, spec, end, from_sketch: flag("from_sketch")?, opposite: flag("opposite")?, numbers: HoleNumbers::read(v)? })
        }
        "split" => {
            with(&["type", "plane", "face", "tool", "keep_tool"])?;
            let tool = match (v.get("plane"), v.get("face"), v.get("tool")) {
                (Some(p), None, None) => SplitTool::Plane(read_plane_ref(p)?),
                (None, Some(f), None) => SplitTool::Face(FaceKey::parse(f.as_str().ok_or_else(|| Error::InvalidInput("a split's \"face\" is a face's name or key, like \"f3:side.0\"".into()))?)?),
                (None, None, Some(t)) => SplitTool::Body(BodyId::parse(t.as_str().ok_or_else(|| Error::InvalidInput("a split's \"tool\" must be the name of a part, like f3 or f3.2".into()))?)?),
                _ => return Err(Error::InvalidInput("a split takes one of \"plane\", \"face\" (the whole surface it's on) or \"tool\" (a solid part)".into())),
            };
            let keep_tool = match v.get("keep_tool") {
                None => true,
                Some(b) => b.as_bool().ok_or_else(|| Error::InvalidInput("\"keep_tool\" must be true or false".into()))?,
            };
            Ok(Op::Split { tool, keep_tool })
        }
        "solid" => {
            let shape = field(v, "shape", "a solid")?.as_str().unwrap_or("");
            let what = format!("a {shape}");
            let primitive = match shape {
                "box" => {
                    with(&["type", "shape", "dx", "dy", "dz", "at", "mode"])?;
                    Primitive::Box { dx: expr_field(v, "dx", &what)?, dy: expr_field(v, "dy", &what)?, dz: expr_field(v, "dz", &what)? }
                }
                "cylinder" => {
                    with(&["type", "shape", "radius", "height", "at", "mode"])?;
                    Primitive::Cylinder { radius: expr_field(v, "radius", &what)?, height: expr_field(v, "height", &what)? }
                }
                "cone" => {
                    with(&["type", "shape", "r0", "r1", "height", "at", "mode"])?;
                    Primitive::Cone { r0: expr_field(v, "r0", &what)?, r1: expr_field(v, "r1", &what)?, height: expr_field(v, "height", &what)? }
                }
                "sphere" => {
                    with(&["type", "shape", "radius", "at", "mode"])?;
                    Primitive::Sphere { radius: expr_field(v, "radius", &what)? }
                }
                "torus" => {
                    with(&["type", "shape", "major", "minor", "at", "mode"])?;
                    Primitive::Torus { major: expr_field(v, "major", &what)?, minor: expr_field(v, "minor", &what)? }
                }
                other => return Err(Error::InvalidInput(format!("unknown solid \"{other}\"; expected box, cylinder, cone, sphere or torus"))),
            };
            let at = match v.get("at") {
                Some(p) => read_placement(p)?,
                None => Placement::xy(0.0),
            };
            Ok(Op::Solid { primitive, at, mode: read_mode(v)? })
        }
        "loft" => {
            with(&["type", "sections", "mode", "thin", "from", "to", "closed", "guides", "start", "end"])?;
            let bad = || Error::InvalidInput("\"sections\" must be a list of sketch ids, or of {\"sketch\": 4}, with a \"region\" of it, a \"start\" point on its outline, or both, or of a part's flat face, {\"face\": \"f1:end\"}".into());
            let sections = field(v, "sections", "a loft")?
                .as_array()
                .ok_or_else(bad)?
                .iter()
                .map(|x| match x.as_f64() {
                    Some(n) => Some(n).filter(|n| n.fract() == 0.0 && *n >= 1.0 && *n < u32::MAX as f64).map(|n| LoftSection::from(FeatureId(n as u32))).ok_or_else(bad),
                    None if x.get("face").is_some() => {
                        known_keys(x, &["face", "start"])?;
                        let start = x.get("start").map(planes::read_point_ref).transpose()?;
                        Ok(LoftSection { start, ..LoftSection::from(FaceKey::parse(x.get("face").and_then(Value::as_str).ok_or_else(bad)?)?) })
                    }
                    None if x.get("sketch").is_some() => {
                        known_keys(x, &["sketch", "region", "inside", "imprint", "with", "start"])?;
                        if x.get("region").is_some_and(|r| r.as_str().is_none()) {
                            return Err(bad());
                        }
                        let region = read_region_by(x)?;
                        let start = x.get("start").map(planes::read_point_ref).transpose()?;
                        let imprint = Imprint::read(x)?;
                        let with = others::read(x)?;
                        if region.is_none() && (start.is_none() || imprint != Imprint::No || !with.is_empty()) {
                            return Err(bad());
                        }
                        Ok(LoftSection { sketch: Some(read_sketch_id(x)?), face: None, region, imprint, with, start })
                    }
                    None => Err(bad()),
                })
                .collect::<Result<Vec<_>>>()?;
            let end_of = |key: &str| -> Result<LoftEndSpec> {
                let Some(x) = v.get(key) else { return Ok(LoftEndSpec::Free) };
                let wrong = || Error::InvalidInput(format!("a loft's \"{key}\" is \"free\", \"normal\", \"round\", {{\"normal\": 1.5}} or {{\"round\": 1.5}}"));
                match x {
                    Value::Str(t) if t == "free" => Ok(LoftEndSpec::Free),
                    Value::Str(t) if t == "normal" => Ok(LoftEndSpec::Normal(Expr::number(1.0))),
                    Value::Str(t) if t == "round" => Ok(LoftEndSpec::Round(Expr::number(1.0))),
                    Value::Obj(_) if x.get("normal").is_some() => {
                        known_keys(x, &["normal"]).map_err(|_| wrong())?;
                        Ok(LoftEndSpec::Normal(read_expr(x.get("normal").expect("checked"))?))
                    }
                    Value::Obj(_) if x.get("round").is_some() => {
                        known_keys(x, &["round"]).map_err(|_| wrong())?;
                        Ok(LoftEndSpec::Round(read_expr(x.get("round").expect("checked"))?))
                    }
                    _ => Err(wrong()),
                }
            };
            let guides = match v.get("guides") {
                None => Vec::new(),
                Some(list) => list
                    .as_array()
                    .ok_or_else(|| Error::InvalidInput("a loft's \"guides\" are a list of sketch ids".into()))?
                    .iter()
                    .map(|g| {
                        g.as_f64()
                            .filter(|n| n.fract() == 0.0 && *n >= 1.0 && *n < u32::MAX as f64)
                            .map(|n| FeatureId(n as u32))
                            .ok_or_else(|| Error::InvalidInput("a loft's \"guides\" are a list of sketch ids".into()))
                    })
                    .collect::<Result<Vec<_>>>()?,
            };
            let closed = match v.get("closed") {
                None => false,
                Some(c) => c.as_bool().ok_or_else(|| Error::InvalidInput("a loft's \"closed\" is true or false".into()))?,
            };
            let shape = LoftShape {
                from: v.get("from").map(planes::read_point_ref).transpose()?,
                to: v.get("to").map(planes::read_point_ref).transpose()?,
                closed,
                guides,
                start: end_of("start")?,
                end: end_of("end")?,
            };
            Ok(Op::Loft { sections, mode: read_mode(v)?, thin: read_thin(v)?, shape })
        }
        "sweep" => {
            with(&[&["type", "sketch", "path", "mode", "regions", "thin"], HOW_FIELDS.as_slice()].concat())?;
            let how = read_how(v)?;
            let turning = |path: SweepPath| match how {
                Some(how) => path.turning(how),
                None => path,
            };
            let given = field(v, "path", "a sweep")?;
            if given.as_array().is_none() {
                let path = if given.get("sketch").is_some() {
                    known_keys(given, &["sketch", "curves"])?;
                    let sketch = read_sketch_id(given)?;
                    match given.get("curves") {
                        Some(list) => SweepPath::Curves { sketch, curves: read_curves(list)? },
                        None => SweepPath::Sketch(sketch),
                    }
                } else if let Some(edges) = given.get("edges") {
                    known_keys(given, &["edges"])?;
                    SweepPath::Edges(read_edge_select(edges)?)
                } else {
                    return Err(Error::InvalidInput("a sweep's path is a list of steps, {\"sketch\": 5}, {\"sketch\": 5, \"curves\": [3, 7]} or {\"edges\": selection}".into()));
                };
                let (sketch, regions) = read_sketch_and_regions(v, "a sweep")?;
                return Ok(Op::Sweep { sketch, path: turning(path), mode: read_mode(v)?, regions, thin: read_thin(v)? });
            }
            let mut path = Vec::new();
            for step in given.as_array().unwrap_or_default() {
                if let Some(length) = step.get("line") {
                    known_keys(step, &["line"])?;
                    path.push(SweepStep::Line { length: read_expr(length)? });
                } else if step.get("arc_radius").is_some() {
                    known_keys(step, &["arc_radius", "degrees", "toward_degrees"])?;
                    path.push(SweepStep::Arc {
                        radius: expr_field(step, "arc_radius", "a bend")?,
                        degrees: expr_field(step, "degrees", "a bend")?,
                        toward_degrees: step.get("toward_degrees").map(read_expr).transpose()?.unwrap_or(Expr::number(0.0)),
                    });
                } else {
                    return Err(Error::InvalidInput("a sweep step is {\"line\": length} or {\"arc_radius\": r, \"degrees\": a, \"toward_degrees\": d}".into()));
                }
            }
            let (sketch, regions) = read_sketch_and_regions(v, "a sweep")?;
            Ok(Op::Sweep { sketch, path: turning(SweepPath::Steps(path)), mode: read_mode(v)?, regions, thin: read_thin(v)? })
        }
        "pattern" => {
            let of = read_ids(v)?;
            let along = if v.get("direction").is_some() {
                with(&["type", "of", "direction", "count", "spacing", "mode"])?;
                let direction = field(v, "direction", "a linear pattern")?;
                PatternPath::Linear {
                    direction: if direction.as_array().is_some() { LineRef::along(read_point3(direction)?) } else { read_line_ref(direction)? },
                    count: expr_field(v, "count", "a pattern")?,
                    spacing: expr_field(v, "spacing", "a linear pattern")?,
                }
            } else {
                with(&["type", "of", "center", "axis", "count", "degrees", "mode"])?;
                let axis = match v.get("axis") {
                    Some(line) if line.as_array().is_none() => {
                        if v.get("center").is_some() {
                            return Err(Error::InvalidInput("a circular pattern round a line takes its center from the line, so it has no \"center\"".into()));
                        }
                        read_line_ref(line)?
                    }
                    axis => LineRef::Given {
                        point: v.get("center").map(read_point3).transpose()?.unwrap_or(point3(0.0, 0.0, 0.0)),
                        direction: axis.map(read_point3).transpose()?.unwrap_or(point3(0.0, 0.0, 1.0)),
                    },
                };
                PatternPath::Circular { axis, count: expr_field(v, "count", "a pattern")?, degrees: v.get("degrees").map(read_expr).transpose()?.unwrap_or(Expr::number(360.0)) }
            };
            copies_with(v, Op::Pattern { of, along })
        }
        "mirror" => {
            with(&["type", "of", "point", "normal", "plane", "mode"])?;
            let plane = match v.get("plane") {
                Some(_) if v.get("point").is_some() || v.get("normal").is_some() => {
                    return Err(Error::InvalidInput("a mirror takes \"plane\", or \"point\" and \"normal\", not both".into()))
                }
                Some(plane) => read_plane_ref(plane)?,
                None => PlaneRef::Given {
                    point: v.get("point").map(read_point3).transpose()?.unwrap_or(point3(0.0, 0.0, 0.0)),
                    normal: read_point3(field(v, "normal", "a mirror")?)?,
                },
            };
            copies_with(v, Op::Mirror { of: read_ids(v)?, plane })
        }
        "helix" => {
            with(&["type", "sketch", "point", "axis", "pitch", "turns", "left_handed", "mode", "regions"])?;
            if v.get("regions").is_none() {
                field(v, "sketch", "a helix")?;
            }
            let (sketch, regions) = read_sketch_and_regions(v, "a helix")?;
            Ok(Op::Helix {
                sketch,
                axis: read_axis(v, Some(point3(0.0, 0.0, 1.0)), "a helix")?,
                pitch: expr_field(v, "pitch", "a helix")?,
                turns: expr_field(v, "turns", "a helix")?,
                left_handed: match v.get("left_handed") {
                    None => false,
                    Some(b) => b.as_bool().ok_or_else(|| Error::InvalidInput("\"left_handed\" must be true or false".into()))?,
                },
                mode: read_mode(v)?,
                regions,
            })
        }
        "delete_face" => {
            with(&["type", "faces", "leave_open"])?;
            let faces = read_key_list(v, "faces")?;
            Ok(if read_yes(v, "leave_open")? { Op::RemoveFaces { faces } } else { Op::DeleteFace { faces } })
        }
        "thicken" => {
            with(&["type", "faces", "thickness", "mode"])?;
            Ok(Op::Thicken { faces: read_key_list(v, "faces")?, thickness: expr_field(v, "thickness", "a thicken")?, mode: read_mode(v)? })
        }
        "offset" => {
            with(&["type", "distance"])?;
            Ok(Op::Offset { distance: expr_field(v, "distance", "an offset")? })
        }
        "shell" => {
            with(&["type", "open", "thickness"])?;
            Ok(Op::Shell { open: read_face_list(v, "open")?, thickness: expr_field(v, "thickness", "a shell")? })
        }
        "draft" => {
            with(&["type", "faces", "pull", "neutral", "degrees"])?;
            // A neutral plane, whose normal is the pull, or a point on it and the pull as numbers.
            let neutral = match v.get("neutral") {
                Some(plane) if plane.as_array().is_none() => {
                    if v.get("pull").is_some() {
                        return Err(Error::InvalidInput("with a neutral plane, the pull is its normal, so a draft has no \"pull\" as well. A negative angle drafts the other way".into()));
                    }
                    read_plane_ref(plane)?
                }
                point => PlaneRef::Given {
                    point: point.map(read_point3).transpose()?.unwrap_or(point3(0.0, 0.0, 0.0)),
                    normal: v.get("pull").map(read_point3).transpose()?.unwrap_or(point3(0.0, 0.0, 1.0)),
                },
            };
            Ok(Op::Draft { faces: read_face_list(v, "faces")?, neutral, degrees: expr_field(v, "degrees", "a draft")? })
        }
        "sheet_metal" => {
            with(&["type", "sketch", "thickness", "bend_radius", "k_factor", "depth", "flip", "minimal_gap", "corner", "regions"])?;
            let (sketch, regions) = read_sketch_and_regions(v, "sheet metal")?;
            Ok(Op::SheetMetal {
                sketch,
                thickness: expr_field(v, "thickness", "sheet metal")?,
                bend_radius: v.get("bend_radius").map(read_expr).transpose()?,
                k_factor: v.get("k_factor").map(read_expr).transpose()?,
                depth: v.get("depth").map(read_expr).transpose()?,
                flip: read_flip(v)?,
                minimal_gap: v.get("minimal_gap").map(read_expr).transpose()?,
                corner: read_corner(v, "sheet metal")?.unwrap_or(Corner::Open),
                regions,
            })
        }
        "flange" => {
            with(&["type", "edges", "length", "degrees", "alignment", "bend_radius", "flip", "corner", "gap"])?;
            Ok(Op::Flange {
                edges: read_edge_select(field(v, "edges", "a flange")?)?,
                length: expr_field(v, "length", "a flange")?,
                degrees: v.get("degrees").map(read_expr).transpose()?,
                alignment: read_alignment(v, "a flange")?,
                bend_radius: v.get("bend_radius").map(read_expr).transpose()?,
                flip: read_flip(v)?,
                corner: read_corner(v, "a flange")?,
                gap: v.get("gap").map(read_expr).transpose()?,
            })
        }
        "hem" => {
            with(&["type", "edges", "kind", "length", "gap", "bend_radius", "degrees", "alignment", "flip"])?;
            let kind = field(v, "kind", "a hem")?
                .as_str()
                .and_then(HemKind::from_word)
                .ok_or_else(|| Error::InvalidInput("a hem's \"kind\" is \"straight\", \"rounded\", \"teardrop\" or \"rolled\"".into()))?;
            let op = Op::Hem {
                edges: read_edge_select(field(v, "edges", "a hem")?)?,
                kind,
                length: v.get("length").map(read_expr).transpose()?,
                gap: v.get("gap").map(read_expr).transpose()?,
                bend_radius: v.get("bend_radius").map(read_expr).transpose()?,
                degrees: v.get("degrees").map(read_expr).transpose()?,
                alignment: read_alignment(v, "a hem")?,
                flip: read_flip(v)?,
            };
            if let Op::Hem { kind, length, gap, bend_radius, degrees, .. } = &op {
                check_hem_fields(*kind, length.is_some(), gap.is_some(), bend_radius.is_some(), degrees.is_some())?;
            }
            Ok(op)
        }
        "convert" => {
            with(&["type", "faces", "bend_edges", "thickness", "bend_radius", "k_factor", "minimal_gap", "corner", "flip"])?;
            Ok(Op::Convert {
                faces: read_key_list(v, "faces")?,
                bend_edges: v.get("bend_edges").map(read_edge_select).transpose()?,
                thickness: expr_field(v, "thickness", "turning a part into sheet metal")?,
                bend_radius: v.get("bend_radius").map(read_expr).transpose()?,
                k_factor: v.get("k_factor").map(read_expr).transpose()?,
                minimal_gap: v.get("minimal_gap").map(read_expr).transpose()?,
                corner: read_corner(v, "sheet metal")?.unwrap_or(Corner::Open),
                flip: read_flip(v)?,
            })
        }
        "join" => {
            with(&["type", "edges", "bend_radius"])?;
            Ok(Op::Join { edges: read_edge_select(field(v, "edges", "a join")?)?, bend_radius: v.get("bend_radius").map(read_expr).transpose()? })
        }
        "rip" => {
            with(&["type", "sketch", "gap"])?;
            Ok(Op::Rip { sketch: read_sketch_id(v)?, gap: v.get("gap").map(read_expr).transpose()? })
        }
        "tab" => {
            with(&["type", "sketch"])?;
            Ok(Op::Tab { sketch: read_sketch_id(v)? })
        }
        "bend" => {
            with(&["type", "sketch", "degrees", "bend_radius", "position", "flip", "moves"])?;
            let position = match v.get("position") {
                None => BendPosition::Center,
                Some(p) => p
                    .as_str()
                    .and_then(BendPosition::from_word)
                    .ok_or_else(|| Error::InvalidInput("a bend's \"position\" is \"center\" or \"start\"".into()))?,
            };
            let right = match v.get("moves").map(|m| m.as_str()) {
                None | Some(Some("left")) => false,
                Some(Some("right")) => true,
                Some(_) => return Err(Error::InvalidInput("what a bend \"moves\" is \"left\" or \"right\" of its line".into())),
            };
            Ok(Op::Bend {
                sketch: read_sketch_id(v)?,
                degrees: v.get("degrees").map(read_expr).transpose()?,
                bend_radius: v.get("bend_radius").map(read_expr).transpose()?,
                position,
                flip: read_flip(v)?,
                right,
            })
        }
        "fillet" => {
            with(&["type", "edges", "radius", "radius2", "flip", "flipped", "rho", "curvature", "smooth_corners", "width", "part", "overflow", "propagate"])?;
            let smooth_corners = match v.get("smooth_corners") {
                None => false,
                Some(s) => s.as_bool().ok_or_else(|| Error::InvalidInput("\"smooth_corners\" must be true or false".into()))?,
            };
            let edges = read_edge_select(field(v, "edges", "a fillet")?)?;
            let propagate = match v.get("propagate") {
                None => true,
                Some(p) => p.as_bool().ok_or_else(|| Error::InvalidInput("\"propagate\" must be true or false".into()))?,
            };
            if let Some(overflow) = v.get("overflow") {
                let overflow = read_overflow(overflow, "a fillet")?;
                if let Some(other) = ["radius2", "rho", "curvature", "smooth_corners", "width", "part"].into_iter().find(|k| v.get(k).is_some()) {
                    return Err(Error::InvalidInput(format!("a fillet can't have \"overflow\" together with \"{other}\" yet")));
                }
                return Ok(Op::FilletOverflow { edges, radius: expr_field(v, "radius", "a fillet")?, overflow, propagate });
            }
            let shaped = ["radius2", "rho", "curvature", "smooth_corners"].into_iter().find(|k| v.get(k).is_some() && (*k != "smooth_corners" || smooth_corners));
            if let (None, Some(key)) = (v.get("radius2"), ["flip", "flipped"].into_iter().find(|k| v.get(k).is_some())) {
                return Err(Error::InvalidInput(format!("\"{key}\" says which way round a fillet's two radii go, and this one has no \"radius2\"")));
            }
            if let (Some(key), Some(other)) = (shaped, ["width", "part"].into_iter().find(|k| v.get(k).is_some())) {
                return Err(Error::InvalidInput(format!("a fillet can't have \"{key}\" together with \"{other}\" yet")));
            }
            if shaped.is_some() {
                let maybe = |key: &str| v.get(key).map(|_| expr_field(v, key, "a fillet")).transpose();
                if v.get("curvature").is_some() || smooth_corners {
                    if v.get("rho").is_some() && v.get("curvature").is_some() {
                        return Err(Error::InvalidInput("a fillet's section is a conic, by its \"rho\", or matches the \"curvature\" of its faces, not both".into()));
                    }
                    return Ok(Op::FilletCurved { edges, radius: expr_field(v, "radius", "a fillet")?, second: maybe("radius2")?, flip: read_flip(v)?, flipped: v.get("flipped").map(read_edge_select).transpose()?, rho: maybe("rho")?, magnitude: maybe("curvature")?, smooth_corners, propagate });
                }
                return Ok(Op::FilletShaped { edges, radius: expr_field(v, "radius", "a fillet")?, second: maybe("radius2")?, flip: read_flip(v)?, flipped: v.get("flipped").map(read_edge_select).transpose()?, rho: maybe("rho")?, propagate });
            }
            if let Some(part) = v.get("part") {
                if v.get("width").is_some() {
                    return Err(Error::InvalidInput("a fillet on part of its edges takes a \"radius\", and not a \"width\" yet".into()));
                }
                if !propagate {
                    return Err(Error::InvalidInput("a fillet's \"part\" is measured along whole smooth chains of edges, so it can't have \"propagate\": false".into()));
                }
                let Value::Obj(items) = part else { return Err(Error::InvalidInput("a fillet's \"part\" is {\"from\": 0.2, \"to\": 0.8}".into())) };
                if let Some((key, _)) = items.iter().find(|(k, _)| !["from", "to", "start"].contains(&k.as_str())) {
                    return Err(Error::InvalidInput(format!("unknown field \"{key}\" in a fillet's \"part\"; expected from, to, start")));
                }
                return Ok(Op::FilletPart { edges, radius: expr_field(v, "radius", "a fillet")?, from: PartPlace::read(part, "from")?, to: PartPlace::read(part, "to")?, start: part.get("start").map(read_point3).transpose()? });
            }
            match (v.get("radius"), v.get("width")) {
                (Some(_), Some(_)) => Err(Error::InvalidInput("a fillet takes a \"radius\" or a \"width\", not both".into())),
                (None, Some(_)) => Ok(Op::FilletWidth { edges, width: expr_field(v, "width", "a fillet")?, propagate }),
                _ => Ok(Op::Fillet { edges, radius: expr_field(v, "radius", "a fillet")?, propagate }),
            }
        }
        "full_round" => {
            with(&["type", "side1", "middle", "side2"])?;
            for key in ["side1", "middle", "side2"] {
                field(v, key, "a full round")?;
            }
            Ok(Op::FullRound { side1: read_key_list(v, "side1")?, middle: read_key_list(v, "middle")?, side2: read_key_list(v, "side2")? })
        }
        "fillet_radii" => {
            with(&["type", "sets"])?;
            let list = field(v, "sets", "a fillet with several radii")?.as_array().ok_or_else(|| Error::InvalidInput("\"sets\" must be a list of edges and their radii".into()))?;
            if list.is_empty() {
                return Err(Error::InvalidInput("a fillet with several radii needs at least one set of edges".into()));
            }
            let mut sets = Vec::with_capacity(list.len());
            for set in list {
                let edges = read_edge_select(field(set, "edges", "a set of edges")?)?;
                let radius = match (set.get("radius"), set.get("along")) {
                    (Some(_), Some(_)) => return Err(Error::InvalidInput("a set of edges has a \"radius\" or an \"along\", not both".into())),
                    (Some(r), None) => RadiusLaw::Constant(read_expr(r)?),
                    (None, Some(along)) => {
                        let items = along.as_array().ok_or_else(|| Error::InvalidInput("\"along\" must be a list of places and radii".into()))?;
                        let mut stations = Vec::with_capacity(items.len());
                        for item in items {
                            stations.push((expr_field(item, "at", "a place along some edges")?, expr_field(item, "radius", "a place along some edges")?));
                        }
                        let start = set.get("start").map(read_point3).transpose()?;
                        RadiusLaw::Along { stations, start }
                    }
                    (None, None) => return Err(Error::InvalidInput("a set of edges needs a \"radius\" or an \"along\"".into())),
                };
                sets.push(RadiusSet { edges, radius });
            }
            Ok(Op::FilletRadii { sets })
        }
        "chamfer" => {
            with(&["type", "edges", "distance", "distance2", "flip", "flipped", "overflow", "propagate"])?;
            let edges = read_edge_select(field(v, "edges", "a chamfer")?)?;
            let distance = expr_field(v, "distance", "a chamfer")?;
            let propagate = match v.get("propagate") {
                None => true,
                Some(p) => p.as_bool().ok_or_else(|| Error::InvalidInput("\"propagate\" must be true or false".into()))?,
            };
            if v.get("distance2").is_none() {
                if let Some(key) = ["flip", "flipped"].into_iter().find(|k| v.get(k).is_some()) {
                    return Err(Error::InvalidInput(format!("\"{key}\" says which way round a chamfer's two distances go, and this one has no \"distance2\"")));
                }
                if let Some(overflow) = v.get("overflow") {
                    return Ok(Op::ChamferOverflow { edges, distance, overflow: read_overflow(overflow, "a chamfer")?, propagate });
                }
                return Ok(Op::Chamfer { edges, distance, propagate });
            }
            let op = Op::ChamferTwo { edges, distance, second: expr_field(v, "distance2", "a chamfer")?, flip: read_flip(v)?, flipped: v.get("flipped").map(read_edge_select).transpose()?, propagate };
            match v.get("overflow").map(|o| read_overflow(o, "a chamfer")).transpose()? {
                None => Ok(op),
                Some(coreshape::Overflow::Move) => Ok(Op::TwoMoving { op: Box::new(op) }),
                Some(coreshape::Overflow::Keep) => Err(Error::InvalidInput("a chamfer can't have \"overflow\": \"keep\" together with \"distance2\" yet, only \"move\"".into())),
            }
        }
        "plane" => planes::read_plane(v, &with),
        other => Err(Error::InvalidInput(format!(
            "unknown feature type \"{other}\"; expected sketch, constrained_sketch, plane, extrude, revolve, sweep, solid, pattern, mirror, transform, delete_bodies, boolean, fillet, full_round, chamfer, offset, shell or draft"
        ))),
    }
}

fn feature_value(f: &Feature) -> Value {
    let mut items = vec![("id".to_string(), Value::Num(f.id.0 as f64)), ("name".to_string(), Value::str(&f.name))];
    if f.suppressed {
        items.push(("suppressed".to_string(), Value::Bool(true)));
    }
    if !f.scope.is_empty() {
        items.push(("bodies".to_string(), body_list_value(&f.scope)));
    }
    if let Value::Obj(op) = op_value(&f.op) {
        items.extend(op);
    }
    with_app(Value::Obj(items), f.app.as_ref())
}

fn read_feature(v: &Value) -> Result<Feature> {
    let id = field(v, "id", "a feature")?
        .as_f64()
        .filter(|n| n.fract() == 0.0 && *n >= 0.0 && *n < u32::MAX as f64)
        .ok_or_else(|| Error::InvalidInput("a feature's id must be a whole number".into()))?;
    let name = field(v, "name", "a feature")?.as_str().ok_or_else(|| Error::InvalidInput("a feature's name must be text".into()))?;
    let suppressed = match v.get("suppressed") {
        None => false,
        Some(s) => s.as_bool().ok_or_else(|| Error::InvalidInput("\"suppressed\" must be true or false".into()))?,
    };
    let id = FeatureId(id as u32);
    let scope = read_body_list(v, "bodies")?;
    let op = read_op(v, &["id", "name", "suppressed", "bodies", "app"]).inspect_err(|_| faults::faults_are_in(id))?;
    Ok(Feature { id, name: name.to_string(), suppressed, scope, app: v.get("app").cloned(), op })
}

/// All distinct face names on a body, for listing and checks.
pub fn face_names(body: &Body) -> Vec<String> {
    let mut seen = HashSet::new();
    let mut out = Vec::new();
    for f in &body.faces {
        let name = FaceRef::from_tag(f.tag).name();
        if seen.insert(name.clone()) {
            out.push(name);
        }
    }
    out
}
