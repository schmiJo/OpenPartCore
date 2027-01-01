//! coreshape: a small exact B-rep CAD kernel with no dependencies.
//!
//! The rules that keep it small and robust:
//!
//! * Bodies are plain values. Every operation takes bodies and returns a new one.
//! * Closed surfaces are always split into faces of at most 180 degrees, and no
//!   edge is a closed loop, so seams and poles never reach an algorithm.
//! * Every operation validates what it returns. A failure is an `Err`, never a
//!   silently broken solid.

pub mod blend;
pub mod boolean;
pub mod breaking;
pub mod build;
pub mod clock;
pub mod curve;
pub mod delete;
pub mod distance;
pub mod error;
pub mod export;
mod filling;
mod full_round;
pub mod flat;
pub mod fuzz;
pub mod hash;
pub mod gear;
pub mod helix;
pub mod import;
mod kept;
pub mod loft;
mod loft_match;
mod loft_sheet;
mod loft_tip;
pub mod mass;
pub mod memory;
pub mod math;
pub mod measuring;
pub mod multi;
mod necks;
pub mod par;
pub mod patch;
pub mod profile;
pub mod progress;
pub mod radii;
mod rail;
mod reblend;
pub mod rolling;
pub mod route;
pub mod saved;
mod seams;
pub mod sheet;
pub mod sheet_blend;
pub mod sheet_delete;
pub mod sheet_extend;
mod sheet_move;
pub mod sheet_offset;
pub mod spline;
pub mod streams;
pub mod stretch;
pub mod surface;
pub mod sweep_path;
pub mod tess;
pub mod thicken;
pub mod topo;
pub mod traced;
mod tried;
mod turned;
pub mod tweak;
pub mod validate;

pub use blend::{chamfer, chamfer_overflow, chamfer_two, chamfer_two_moving, chamfer_with, edge_is_smooth, fillet, fillet_overflow, fillet_part, fillet_shaped, fillet_with, first_faces, BlendOptions, FilletShape, Overflow, Part, Place, TwoDistances};
pub use boolean::{mutual_trim, overlap_of_sheets, subtract_sheet, unite_sheets};
pub use boolean::{intersect, split_by_sheet, split_sheet_by_sheet, subtract, trim_sheet, trim_sheet_by_plane, union, BoolOp, Keep};
pub use build::{box_solid, cone_frustum, cylinder, extrude, revolve, sphere, torus};
pub use curve::Curve;
pub use delete::delete_faces;
pub use error::{Error, Result};
pub use flat::flat_face_profile;
pub use helix::{helix, Helix};
pub use loft::{guide_misses, loft, loft_open, loft_open_through, loft_through, loft_walls, loft_walls_to_point, LoftEnd, LoftOptions, OpenSection, Section, WallSection, Walls};
pub use mass::{mass_properties, MassProps};
pub use measuring::{measured, Measuring};
pub use math::{v2, v3, Aabb, Frame, Mirror, Rng, Vec2, Vec3, MAX_COORD, MIN_FEATURE, PI, TAU, TOL};
pub use profile::{PathBuilder, Profile, Seg, SegGeom, Wire};
pub use route::PathPiece;
pub use full_round::full_round;
pub use radii::{fillet_radii, fillet_width, Radius};
pub use multi::{boolean_many, compound, merged_tools, sweep, sweep_along, PathCurve, PathStep};
pub use spline::{FacePiece, PlaneCurve, Spline};
pub use surface::{Chart, Surface};
pub use tess::{reach_points, tessellate, Mesh, TessParams};
pub use sweep_path::{sweep_path, SweepOptions};
pub use sheet::{extrude_open, fill, revolve_open, sew, sheet_from_faces, sides_of, turned_over};
pub use sheet_blend::{chamfer_sheet, chamfer_sheet_two, draft_sheet, fillet_sheet, fillet_sheet_shaped, fillet_sheet_radii, fillet_sheet_width};
pub use sheet_delete::{delete_sheet_faces, remove_faces};
pub use sheet_extend::{extend_sheet, extend_sheet_to, split_sheet_extending};
pub use sheet_offset::offset_sheet;
pub use thicken::thicken;
pub use topo::{Body, Coedge, Edge, Face, FaceTag};
pub use tweak::{draft, offset, offset_faces, shell};
pub use validate::{validate, Report};
