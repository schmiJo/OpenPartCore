//! Holes, as Onshape's hole feature makes them: at points of a sketch, of a plane or round a cylinder's face, simple,
//! counterbored, countersunk, spot faced or counterdrilled, blind with a drill point, through everything, through the first
//! wall they meet or up to a face, a part or a vertex, and tapped with a thread that's noted and not modelled. A standard
//! metric, inch or pipe thread size fills in what isn't given: see `hole_tables`.
//!
//! Each hole is a turned profile cut from the parts the feature acts on. It starts where its axis first meets them,
//! going in, and its top carries on back from there as far as that face stands proud, so it opens cleanly on a curved or
//! slanted face.
//! With `from_sketch` it starts at the sketch's plane instead, and goes no further back.

use super::*;
use crate::hole_tables;
use crate::up_to::Stop;
use coreshape::boolean::classify::Index;
use coreshape_sketch::{Geometry, Ref};

/// Slots per hole: one for each face it can have.
pub(crate) const HOLE_PARTS: u32 = 8;
/// Holes are numbered below this, which keeps every hole's slots within a `u32`.
pub(crate) const MAX_HOLE_NUMBER: u32 = 1_000_000;

/// Which face of a hole, as its name says: `f9:bore.3` is the bore of hole 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HoleFace {
    /// What's left of the hole's top, carried on back past where it starts, which only shows where something stands
    /// over the hole.
    Top,
    /// A counterbore's wall, or a spot face's or a counterdrill's.
    Cbore,
    /// A counterbore's flat bottom, or a spot face's.
    CboreFloor,
    /// A countersink's cone, or the one at a counterdrill's bottom.
    Csink,
    /// The hole's wall at its own diameter.
    Bore,
    /// A blind hole's drill point.
    Tip,
    /// A blind hole's flat bottom, with a tip angle of 180, or the end of one that goes up to something.
    Floor,
}

impl HoleFace {
    pub const ALL: [HoleFace; 7] = [HoleFace::Top, HoleFace::Cbore, HoleFace::CboreFloor, HoleFace::Csink, HoleFace::Bore, HoleFace::Tip, HoleFace::Floor];

    pub fn name(self) -> &'static str {
        match self {
            HoleFace::Top => "top",
            HoleFace::Cbore => "cbore",
            HoleFace::CboreFloor => "cbore_floor",
            HoleFace::Csink => "csink",
            HoleFace::Bore => "bore",
            HoleFace::Tip => "tip",
            HoleFace::Floor => "floor",
        }
    }

    pub(crate) fn part(self) -> u32 {
        self as u32
    }

    pub(crate) fn from_part(part: u32) -> Option<HoleFace> {
        HoleFace::ALL.get(part as usize).copied()
    }

    pub(crate) fn parse(text: &str) -> Option<HoleFace> {
        HoleFace::ALL.into_iter().find(|f| f.name() == text)
    }
}

/// The profile's segment on the axis, which makes no face.
const AXIS: u32 = 7;

/// Where a hole feature's holes go.
#[derive(Clone, Debug, PartialEq)]
pub enum HoleAt {
    /// Points of a constrained sketch: those listed, as constraints name them (`7`, `9.center`, `4.start`), or, with
    /// none listed, every point entity in it. The holes go in against the sketch's normal. Holes are numbered by their
    /// point's entity id when it takes every point, and otherwise by their place in the list, but for what `HoleNumbers` says.
    Sketch { sketch: FeatureId, points: Vec<Ref> },
    /// Places on a plane. The holes go in against its normal: into the part, for a face's plane. They're numbered by
    /// their place in the list.
    Plane { plane: PlaneRef, points: Vec<HolePlace> },
    /// Places on a cylinder's face, each how far along its axis and how many degrees round it: see `on_cylinder`. The
    /// holes go in square to the face, into the part. They're numbered by their place in the list.
    Cylinder { face: FaceKey, points: Vec<Point2> },
}

/// A place on a plane for a hole to go at.
#[derive(Clone, PartialEq)]
pub enum HolePlace {
    /// By the plane's coordinates.
    At(Point2),
    /// Where the axis of a round face, edge or sketch curve meets the plane, which it has to be square to. The hole stays in
    /// the middle of it when it moves or grows.
    Middle(LineRef),
}

/// One by coordinates shows as only those, as it did before there was another way, since what's built goes by this text.
impl std::fmt::Debug for HolePlace {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            HolePlace::At(p) => p.fmt(f),
            HolePlace::Middle(line) => f.debug_tuple("Middle").field(line).finish(),
        }
    }
}

impl From<Point2> for HolePlace {
    fn from(p: Point2) -> HolePlace {
        HolePlace::At(p)
    }
}

/// How far from square to the plane an axis can be, as a sine: more than rounding makes it, and nothing anyone means.
const SQUARE: f64 = 1e-6;

impl HolePlace {
    pub(super) fn exprs(&self) -> &[Expr] {
        match self {
            HolePlace::At(p) => p,
            // The document counts the line's own.
            HolePlace::Middle(_) => &[],
        }
    }

    /// In the plane's coordinates.
    fn on(&self, frame: &Frame, look: &Looker, env: &Env, number: u32) -> Result<[f64; 2]> {
        let line = match self {
            HolePlace::At(p) => return Ok([num(&p[0], env)?, num(&p[1], env)?]),
            HolePlace::Middle(line) => line,
        };
        let (point, along) = look.line(line)?;
        if along.cross(frame.z).norm() > SQUARE {
            let off = along.dot(frame.z).abs().min(1.0).acos().to_degrees();
            return Err(Error::InvalidInput(format!("hole {number} goes at the middle of something round whose axis is {} degrees off square to the holes' plane: choose the flat face it stands on, or a plane square to it", up_to::short(off))));
        }
        let q = frame.to_local(point + along * ((frame.origin - point).dot(frame.z) / along.dot(frame.z)));
        Ok([q.x, q.y])
    }

    pub(super) fn to_json(&self) -> Value {
        match self {
            HolePlace::At(p) => point2_value(p),
            HolePlace::Middle(line) => planes::line_ref_value(line),
        }
    }

    pub(super) fn read(v: &Value) -> Result<HolePlace> {
        if v.as_array().is_some() {
            return Ok(HolePlace::At(read_point2(v)?));
        }
        let bad = || Error::InvalidInput("a hole's place on a plane is [x, y], or the middle of something round: {\"axis_of\": \"f2:side.1\"} with a round face, {\"axis_of\": {\"between\": [\"f2:end\", \"f2:side.1\"]}} with a round edge, or {\"sketch\": 4, \"line\": 9} with a sketch's circle or arc".into());
        if v.get("axis_of").is_none() && v.get("sketch").is_none() {
            return Err(bad());
        }
        planes::read_line_ref(v).map(HolePlace::Middle)
    }
}

/// The numbers that holes keep once their list has been changed. Empty for a list as it was first given, whose holes are
/// numbered by their place in it. `Document::edit` keeps this: a hole that stays keeps its number, so that a face's name never
/// comes to mean another hole, and one that's new gets a number no other has had.
#[derive(Clone, Debug, Default)]
pub struct HoleNumbers {
    /// For a sketch's points: every point there has been a hole at, also those that have gone, as they can come back.
    pub by_point: Vec<(Ref, u32)>,
    /// For points on a plane or a cylinder: a number for each point listed.
    pub by_place: Vec<u32>,
    /// The ones of those that have gone.
    pub gone: Vec<(HolePlace, u32)>,
    /// Whether an edit says these itself, if only that there are none, and so doesn't take on what the feature had. Not kept.
    pub given: bool,
}

impl PartialEq for HoleNumbers {
    fn eq(&self, o: &HoleNumbers) -> bool {
        (&self.by_point, &self.by_place, &self.gone) == (&o.by_point, &o.by_place, &o.gone)
    }
}

/// Added to an entity's id where another hole has that number already.
const PAST_IDS: u32 = 500_000;

impl HoleAt {
    /// The places listed, but for a sketch's.
    fn places(&self) -> Vec<HolePlace> {
        match self {
            HoleAt::Sketch { .. } => Vec::new(),
            HoleAt::Plane { points, .. } => points.clone(),
            HoleAt::Cylinder { points, .. } => points.iter().cloned().map(HolePlace::At).collect(),
        }
    }
}

impl HoleNumbers {
    pub fn is_empty(&self) -> bool {
        self.by_point.is_empty() && self.by_place.is_empty() && self.gone.is_empty()
    }

    /// The number of the hole at a listed sketch point.
    fn at_ref(&self, k: usize, r: Ref) -> Result<u32> {
        if self.by_point.is_empty() {
            return Ok(k as u32);
        }
        self.by_point.iter().find(|p| p.0 == r).map(|p| p.1).ok_or_else(|| Error::InvalidInput(format!("the hole's \"numbers\" have none for its point {}", r.name())))
    }

    /// The number of the hole at a point entity, of a feature that takes them all.
    fn at_entity(&self, id: u32) -> u32 {
        match self.by_point.iter().find(|p| p.0 == Ref { entity: coreshape_sketch::EntityId(id), part: coreshape_sketch::Part::Whole }) {
            Some(p) => p.1,
            None if self.by_point.iter().any(|p| p.1 == id) => id + PAST_IDS,
            None => id,
        }
    }

    /// The number of the hole at a listed place.
    fn at_place(&self, k: usize) -> Result<u32> {
        if self.by_place.is_empty() {
            return Ok(k as u32);
        }
        self.by_place.get(k).copied().ok_or_else(|| Error::InvalidInput(format!("the hole's \"numbers\" are for {} points, and it has more", self.by_place.len())))
    }

    /// The numbers after an edit, from what the holes and their numbers were.
    pub(super) fn carried(old: (&HoleAt, &HoleNumbers), new: (&HoleAt, &HoleNumbers)) -> Result<HoleNumbers> {
        // What it says itself is what's wanted, as when an edit is taken back.
        if new.1.given || !new.1.is_empty() {
            return Ok(HoleNumbers { given: false, ..new.1.clone() }.plainly(new.0));
        }
        match (old.0, new.0) {
            (HoleAt::Sketch { sketch: was, points: from }, HoleAt::Sketch { sketch, points: to }) if was == sketch => {
                let mut by_point = old.1.by_point.clone();
                for (k, r) in from.iter().enumerate() {
                    let n = old.1.at_ref(k, *r)?;
                    if !by_point.iter().any(|p| p.0 == *r) {
                        by_point.push((*r, n));
                    }
                }
                for r in to {
                    if by_point.iter().any(|p| p.0 == *r) {
                        continue;
                    }
                    // It took every point, so this one had its own id.
                    let own = from.is_empty() && r.part == coreshape_sketch::Part::Whole;
                    let n = if own { old.1.at_entity(r.entity.0) } else { by_point.iter().map(|p| p.1 + 1).max().unwrap_or(0) };
                    by_point.push((*r, n));
                }
                Ok(HoleNumbers { by_point, ..HoleNumbers::default() }.plainly(new.0))
            }
            (HoleAt::Plane { .. }, HoleAt::Plane { .. }) | (HoleAt::Cylinder { .. }, HoleAt::Cylinder { .. }) => {
                let (from, to) = (old.0.places(), new.0.places());
                let mut left: Vec<Option<(&HolePlace, u32)>> = from.iter().enumerate().map(|(k, p)| Ok(Some((p, old.1.at_place(k)?)))).collect::<Result<_>>()?;
                let mut gone = old.1.gone.clone();
                // Those that are where one was, then as many again in their order, if none came or went: those have been moved.
                let mut found: Vec<Option<u32>> = to.iter().map(|p| left.iter_mut().find(|l| l.is_some_and(|l| l.0 == p)).and_then(Option::take).map(|l| l.1)).collect();
                if from.len() == to.len() {
                    let mut rest = left.iter_mut().filter_map(Option::take);
                    found.iter_mut().filter(|f| f.is_none()).for_each(|f| *f = rest.next().map(|l| l.1));
                }
                let mut next = found.iter().flatten().copied().chain(left.iter().flatten().map(|l| l.1)).chain(gone.iter().map(|g| g.1)).map(|n| n + 1).max().unwrap_or(0);
                let by_place: Vec<u32> = found
                    .into_iter()
                    .zip(&to)
                    .map(|(f, p)| {
                        f.or_else(|| gone.iter().position(|g| g.0 == *p).map(|i| gone.remove(i).1)).unwrap_or_else(|| {
                            next += 1;
                            next - 1
                        })
                    })
                    .collect();
                gone.extend(left.into_iter().flatten().map(|(p, n)| (p.clone(), n)));
                Ok(HoleNumbers { by_place, gone, ..HoleNumbers::default() }.plainly(new.0))
            }
            // Other holes altogether.
            _ => Ok(HoleNumbers::default()),
        }
    }

    /// These, for an edit to take as they are.
    pub fn as_given(self) -> HoleNumbers {
        HoleNumbers { given: true, ..self }
    }

    /// None, if they only say what the holes' places in the list do.
    pub(super) fn plainly(self, at: &HoleAt) -> HoleNumbers {
        let plain = match at {
            HoleAt::Sketch { points, .. } => {
                self.by_place.is_empty() && self.gone.is_empty() && !points.is_empty() && self.by_point.len() == points.len() && points.iter().enumerate().all(|(k, r)| self.by_point.iter().any(|p| p.0 == *r && p.1 == k as u32))
            }
            HoleAt::Plane { .. } | HoleAt::Cylinder { .. } => self.by_point.is_empty() && self.gone.is_empty() && self.by_place.iter().enumerate().all(|(k, n)| *n == k as u32),
        };
        if plain { HoleNumbers::default() } else { self }
    }

    /// Refuses numbers that aren't for these points.
    fn fit(&self, at: &HoleAt) -> Result<()> {
        let (list, points) = match at {
            HoleAt::Sketch { .. } => (!self.by_place.is_empty() || !self.gone.is_empty(), 0),
            HoleAt::Plane { .. } | HoleAt::Cylinder { .. } => (!self.by_point.is_empty(), at.places().len()),
        };
        if list {
            return Err(Error::InvalidInput("a hole's \"numbers\" are a list for points on a plane or a cylinder, and go by the points' names for a sketch's".into()));
        }
        if points > 0 && !self.by_place.is_empty() && self.by_place.len() != points {
            return Err(Error::InvalidInput(format!("the hole's \"numbers\" are for {} points, and it has {points}: leave them out for the holes that stay to keep theirs", self.by_place.len())));
        }
        Ok(())
    }

    pub(super) fn to_json(&self) -> Vec<(&'static str, Value)> {
        let mut out = Vec::new();
        if !self.by_point.is_empty() {
            // By the points' ids, those alone first, which is the order JavaScript has an object's keys in, so that a text read and
            // written there comes out the same.
            let mut items: Vec<(String, Value)> = self.by_point.iter().map(|(r, n)| (r.name(), Value::Num(*n as f64))).collect();
            items.sort_by_key(|(k, _)| (k.parse::<u32>().is_err(), k.split('.').next().and_then(|id| id.parse::<u32>().ok()), k.clone()));
            out.push(("numbers", Value::Obj(items)));
        }
        if !self.by_place.is_empty() {
            out.push(("numbers", Value::Arr(self.by_place.iter().map(|n| Value::Num(*n as f64)).collect())));
        }
        if !self.gone.is_empty() {
            out.push(("gone", Value::Arr(self.gone.iter().map(|(p, n)| Value::obj(vec![("at", p.to_json()), ("number", Value::Num(*n as f64))])).collect())));
        }
        out
    }

    pub(super) fn read(v: &Value) -> Result<HoleNumbers> {
        let bad = || Error::InvalidInput(format!("a hole's \"numbers\" are {{\"7\": 0, \"9.center\": 1}} for a sketch's points, or a list, one for each of its points, each a different whole number below {MAX_HOLE_NUMBER}"));
        let number = |x: &Value| x.as_f64().filter(|n| n.fract() == 0.0 && *n >= 0.0 && *n < MAX_HOLE_NUMBER as f64).map(|n| n as u32).ok_or_else(bad);
        let mut out = HoleNumbers { given: v.get("numbers").is_some() || v.get("gone").is_some(), ..HoleNumbers::default() };
        match v.get("numbers") {
            None | Some(Value::Null) => {}
            Some(Value::Obj(items)) => out.by_point = items.iter().map(|(k, n)| Ok((Ref::parse(k).map_err(Error::InvalidInput)?, number(n)?))).collect::<Result<_>>()?,
            Some(Value::Arr(list)) => out.by_place = list.iter().map(number).collect::<Result<_>>()?,
            Some(_) => return Err(bad()),
        }
        if let Some(list) = v.get("gone").filter(|g| **g != Value::Null) {
            let one = |g: &Value| Ok((HolePlace::read(g.get("at").ok_or_else(bad)?)?, number(g.get("number").ok_or_else(bad)?)?));
            out.gone = list.as_array().ok_or_else(bad)?.iter().map(one).collect::<Result<_>>()?;
        }
        let mut all: Vec<u32> = out.by_point.iter().map(|p| p.1).chain(out.by_place.iter().copied()).chain(out.gone.iter().map(|g| g.1)).collect();
        let n = all.len();
        all.sort_unstable();
        all.dedup();
        if all.len() < n { Err(bad()) } else { Ok(out) }
    }
}

/// What's at a hole's top.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HoleStyle {
    Simple,
    Counterbore,
    Countersink,
    /// A counterbore only deep enough to leave a flat all round, or as deep as `cbore_depth` says.
    SpotFace,
    /// A wider hole drilled first, `cbore_diameter` across and `cbore_depth` deep at its full diameter, whose drill point,
    /// `csink_angle`, leads into the hole's own.
    Counterdrill,
}

/// How much room a clearance hole leaves round its screw: ISO 273's fine, medium and coarse series, or ASME B18.2.8's
/// close, normal and loose.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fit {
    Close,
    Normal,
    Loose,
}

/// A tapped hole's thread, which is noted and not modelled: the hole is drilled at the tap drill's diameter.
#[derive(Clone, Debug, PartialEq)]
pub struct Tapped {
    /// The thread's pitch, by default the size's coarse pitch. An inch or a pipe thread's is in its size.
    pub pitch: Option<Expr>,
    /// How deep the thread goes, by default all the way: the hole's depth, or through.
    pub depth: Option<Expr>,
}

/// How deep holes go.
#[derive(Clone, Debug, PartialEq)]
pub enum HoleEnd {
    /// To a depth from where they start, to the end of the full diameter: a drill point goes on past it.
    Blind(Expr),
    /// Through everything the feature acts on.
    ThroughAll,
    /// Through the first wall they meet, and no further.
    UpToNext,
    /// Up to a face's surface, a plane, a part or a vertex, as an extrude's ends of those names, with no drill point past
    /// it. Its other ends aren't for this.
    UpTo(ExtrudeEnd),
}

/// A screw's or a pipe thread's size.
#[derive(Clone, Debug, PartialEq)]
pub enum HoleSize {
    /// `M1.6` to `M36`, `#0` to `2` in inches, with a thread as `1/4-20 UNC` or `1/4-28 UNF`, or `1/4 NPT`, `G 1/4` or `Rp 1/4`.
    Named(String),
    /// A metric screw by its diameter, so that it can follow a parameter: 6 for M6. It has to come to one the tables have.
    Metric(Expr),
}

impl HoleSize {
    fn find(&self, env: &Env) -> Result<Option<hole_tables::Found>> {
        match self {
            HoleSize::Named(name) if name.trim().is_empty() => Ok(None),
            HoleSize::Named(name) => hole_tables::find(name).map(Some),
            HoleSize::Metric(e) => hole_tables::find_metric(num(e, env)?).map(Some),
        }
    }
}

/// A size, for telling whether a hole has the one a query asks for.
pub(crate) struct Named {
    /// What the tables call it, whatever its thread: `M6`, `1/4 in`, `1/4-18 NPT`.
    pub name: String,
    /// Its thread at the usual pitch, and whether the size as it's written says so, as `1/4-28` does and `1/4` doesn't.
    thread: String,
    says_thread: bool,
}

impl Named {
    /// Whether a hole of size `other` has this one. An inch size that says a thread asks for that one, and one that doesn't for
    /// either.
    pub(crate) fn covers(&self, other: &Named) -> bool {
        self.name == other.name && (!self.says_thread || self.thread == other.thread)
    }
}

impl HoleSize {
    /// The size as the tables have it, or nothing for an empty one.
    pub(crate) fn named(&self, env: &Env) -> Result<Option<Named>> {
        let Some(found) = self.find(env)? else { return Ok(None) };
        let base = found.name.trim_end_matches(" in").to_string();
        let says_thread = match self {
            HoleSize::Named(text) => {
                let text = text.trim().to_ascii_uppercase();
                !found.pipe && text != base && text != base.replace(' ', "-")
            }
            HoleSize::Metric(_) => false,
        };
        Ok(Some(Named { thread: found.thread(None)?.words, name: found.name, says_thread }))
    }
}

/// Whether a face is a hole's bore: its wall at its own diameter, under any counterbore or countersink.
pub(crate) fn is_bore(slot: u32) -> bool {
    (SLOT_HOLE_BASE..gear::SLOT_GEAR_BASE).contains(&slot) && (slot - SLOT_HOLE_BASE) % HOLE_PARTS == HoleFace::Bore.part()
}

/// What a hole is like. A `size` such as "M6" fills in the dimensions not given, from the tables below; without one,
/// `diameter` and a counterbore's or countersink's dimensions have to be given.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleSpec {
    pub style: HoleStyle,
    pub size: Option<HoleSize>,
    /// For a clearance hole of a size, how loose.
    pub fit: Fit,
    pub tapped: Option<Tapped>,
    pub diameter: Option<Expr>,
    pub cbore_diameter: Option<Expr>,
    pub cbore_depth: Option<Expr>,
    pub csink_diameter: Option<Expr>,
    /// The countersink's included angle, by default 90 degrees, or 82 for an inch size. A counterdrill's is 118.
    pub csink_angle: Option<Expr>,
    /// A blind hole's drill point, as its included angle: by default 118 degrees, and 180 for a flat bottom.
    pub tip_angle: Option<Expr>,
}

impl HoleSpec {
    /// A plain hole of a diameter.
    pub fn simple(diameter: impl Into<Expr>) -> HoleSpec {
        HoleSpec { diameter: Some(diameter.into()), ..HoleSpec::sized(HoleStyle::Simple, "") }
    }

    /// A clearance hole for a metric screw, at a normal fit, with what's at its top from the size's tables.
    pub fn sized(style: HoleStyle, size: &str) -> HoleSpec {
        HoleSpec {
            style,
            size: (!size.is_empty()).then(|| HoleSize::Named(size.to_string())),
            fit: Fit::Normal,
            tapped: None,
            diameter: None,
            cbore_diameter: None,
            cbore_depth: None,
            csink_diameter: None,
            csink_angle: None,
            tip_angle: None,
        }
    }

    /// A tapped hole for a metric thread at its coarse pitch, threaded all the way.
    pub fn tapped(size: &str) -> HoleSpec {
        HoleSpec { tapped: Some(Tapped { pitch: None, depth: None }), ..HoleSpec::sized(HoleStyle::Simple, size) }
    }

    pub(crate) fn exprs<'a>(&'a self, out: &mut Vec<&'a Expr>) {
        if let Some(HoleSize::Metric(e)) = &self.size {
            out.push(e);
        }
        out.extend(self.diameter.iter());
        out.extend(self.cbore_diameter.iter());
        out.extend(self.cbore_depth.iter());
        out.extend(self.csink_diameter.iter());
        out.extend(self.csink_angle.iter());
        out.extend(self.tip_angle.iter());
        if let Some(t) = &self.tapped {
            out.extend(t.pitch.iter());
            out.extend(t.depth.iter());
        }
    }
}

/// A hole's thread, as noted.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadCallout {
    /// `M6`, or for the others with its pitch: `1/4-20 UNC`, `G 1/4`.
    pub size: String,
    pub major: f64,
    pub pitch: f64,
    /// How deep it goes from where the hole starts, or `None` all the way through.
    pub depth: Option<f64>,
}

impl ThreadCallout {
    /// Whether it's a taper thread, 1 in 16 on its diameter: an NPT one. `major` is then the pipe's outside diameter.
    pub fn tapered(&self) -> bool {
        self.size.ends_with(" NPT")
    }
}

/// One hole as made, for showing its callout and its thread.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleCallout {
    pub feature: FeatureId,
    pub number: u32,
    /// Where it starts, on its axis.
    pub start: Vec3,
    /// The way it goes in.
    pub direction: Vec3,
    /// What a drawing would say, such as `⌀6.6 through, counterbore ⌀11 6 deep`.
    pub text: String,
    pub thread: Option<ThreadCallout>,
    /// The patterns, mirrors and copies this hole was copied by, oldest first, as its faces' keys have them. Empty for a
    /// hole its feature made.
    pub copies: Vec<CopyStep>,
}

/// Which hole or gear: its feature, its number there, and which copy.
pub(crate) type HoleId = (u32, u32, Vec<CopyStep>);

impl HoleCallout {
    /// The name of its bore's face, such as `f9:bore.0@f11.2` for a copy. For a hole that was copied it covers the copies
    /// too, and `Outcome::hole_keys` gives a key that doesn't.
    pub fn bore(&self) -> FaceKey {
        FaceKey::copy(self.feature.hole_face(self.number, HoleFace::Bore), self.copies.clone())
    }

    pub(crate) fn id(&self) -> HoleId {
        (self.feature.0, self.number, self.copies.clone())
    }

    /// The same hole on a body that was moved, and which copy that is, if it's a copy.
    pub(crate) fn placed(&self, by: &CopyMove, copy: Option<CopyStep>) -> HoleCallout {
        let mut out = HoleCallout { start: by.point(self.start), direction: by.dir(self.direction), ..self.clone() };
        out.copies.extend(copy);
        out
    }
}

/// A way of putting a copy of something somewhere, at its own size.
pub(crate) enum CopyMove {
    Moved(Frame),
    Mirrored(Mirror),
}

impl CopyMove {
    pub(crate) fn body(&self, b: &Body) -> Body {
        match self {
            CopyMove::Moved(m) => b.transformed(m),
            CopyMove::Mirrored(m) => b.mirrored(m),
        }
    }

    pub(crate) fn point(&self, p: Vec3) -> Vec3 {
        match self {
            CopyMove::Moved(m) => m.point(p.x, p.y, p.z),
            CopyMove::Mirrored(m) => m.of_point(p),
        }
    }

    pub(crate) fn dir(&self, d: Vec3) -> Vec3 {
        match self {
            CopyMove::Moved(m) => m.dir_to_world(d),
            CopyMove::Mirrored(m) => m.of_dir(d),
        }
    }
}

/// The holes and gears a rebuild has made, for listing.
#[derive(Clone, Debug, Default)]
pub(crate) struct Listed {
    pub holes: Vec<HoleCallout>,
    pub gears: Vec<GearCallout>,
}

impl Listed {
    /// Takes up what a feature did to them. One it moved keeps its place in its list, which is in history order.
    pub(crate) fn take(&mut self, gone: &[HoleId], new: &Listed) {
        take(&mut self.holes, gone, &new.holes, HoleCallout::id);
        take(&mut self.gears, gone, &new.gears, GearCallout::id);
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.holes.is_empty() && self.gears.is_empty()
    }

    pub(crate) fn keep(&mut self, ids: &HashSet<HoleId>) {
        self.holes.retain(|h| ids.contains(&h.id()));
        self.gears.retain(|g| ids.contains(&g.id()));
    }

    pub(crate) fn extend(&mut self, more: Listed) {
        self.holes.extend(more.holes);
        self.gears.extend(more.gears);
    }

    /// Those of a list, or all without one, on something that was moved, and which copy that is, if it's a copy.
    pub(crate) fn placed(&self, only: Option<&HashSet<HoleId>>, by: &CopyMove, copy: Option<CopyStep>) -> Listed {
        let on = |id: HoleId| only.is_none_or(|ids| ids.contains(&id));
        Listed {
            holes: self.holes.iter().filter(|h| on(h.id())).map(|h| h.placed(by, copy)).collect(),
            gears: self.gears.iter().filter(|g| on(g.id())).map(|g| g.placed(by, copy)).collect(),
        }
    }

    /// Each only once.
    pub(crate) fn once(&mut self) {
        let mut seen = HashSet::new();
        self.holes.retain(|h| seen.insert(h.id()));
        self.gears.retain(|g| seen.insert(g.id()));
    }
}

fn take<T: Clone>(list: &mut Vec<T>, gone: &[HoleId], new: &[T], id_of: fn(&T) -> HoleId) {
    let mut gone = gone.to_vec();
    for h in new {
        let id = id_of(h);
        match gone.iter().position(|g| *g == id) {
            Some(k) => {
                gone.swap_remove(k);
                match list.iter_mut().find(|old| id_of(old) == id) {
                    Some(old) => *old = h.clone(),
                    None => list.push(h.clone()),
                }
            }
            None => list.push(h.clone()),
        }
    }
    if !gone.is_empty() {
        list.retain(|h| !gone.contains(&id_of(h)));
    }
}

/// The holes and gears that have a face on a body. What's left of a hole can be its counterbore alone, so any of its faces
/// will do.
pub(crate) fn listed_on(body: &Body) -> HashSet<HoleId> {
    body.faces
        .iter()
        .filter(|f| (SLOT_HOLE_BASE..SLOT_EDGE_BASE).contains(&f.tag.slot))
        .map(|f| match f.tag.slot >= gear::SLOT_GEAR_BASE {
            true => gear::gear_of(f),
            false => (f.tag.feature, (f.tag.slot - SLOT_HOLE_BASE) / HOLE_PARTS, f.origin.copies.clone()),
        })
        .collect()
}

/// What's at a hole's top, worked out.
#[derive(Clone, Copy, Debug)]
enum Top {
    Plain,
    Cbore { radius: f64, depth: f64 },
    /// `half` is half the included angle.
    Csink { radius: f64, half: f64 },
    /// A spot face, whose depth is worked out at each hole if it isn't given.
    Spot { radius: f64, depth: Option<f64> },
    /// A counterdrill: `depth` at its full diameter, and `half` half its point's included angle.
    Cdrill { radius: f64, depth: f64, half: f64 },
}

impl Top {
    /// How wide it is, for a hole of a radius.
    fn radius(self, own: f64) -> f64 {
        match self {
            Top::Plain => own,
            Top::Cbore { radius, .. } | Top::Csink { radius, .. } | Top::Spot { radius, .. } | Top::Cdrill { radius, .. } => radius,
        }
    }

    /// How deep it goes before the hole's own diameter starts, and what it's called.
    fn depth(self, own: f64) -> (f64, &'static str) {
        match self {
            Top::Plain => (0.0, "top"),
            Top::Cbore { depth, .. } => (depth, "counterbore"),
            Top::Csink { radius, half } => ((radius - own) / half.tan(), "countersink"),
            Top::Spot { depth, .. } => (depth.unwrap_or(0.0), "spot face"),
            Top::Cdrill { radius, depth, half } => (depth + (radius - own) / half.tan(), "counterdrill"),
        }
    }
}

/// How a hole ends, as its callout says it.
enum Bottom {
    /// Through, or as far as makes it so.
    Through,
    /// At its depth, with a drill point or flat.
    Blind,
    /// Up to something square to it.
    Flat,
    /// On a surface that isn't.
    On(String),
}

/// A hole spec as numbers.
struct Dims {
    radius: f64,
    top: Top,
    /// Half the drill point's included angle, or `None` for a flat bottom.
    tip: Option<f64>,
    thread: Option<(hole_tables::Thread, f64, Option<f64>)>,
    /// How the callout starts, before the depth.
    words: String,
    /// What the feature's step should say about where a number came from.
    notes: Vec<String>,
}

fn positive(e: &Option<Expr>, what: &str, env: &Env) -> Result<Option<f64>> {
    let Some(e) = e else { return Ok(None) };
    let x = num(e, env)?;
    if !(x >= MIN_FEATURE && x <= MAX_COORD) {
        return Err(Error::InvalidInput(format!("a hole's {what} has to be at least {MIN_FEATURE}, and {x} isn't")));
    }
    Ok(Some(x))
}

fn angle(e: &Option<Expr>, default: f64, what: &str, top: f64, env: &Env) -> Result<f64> {
    let a = e.as_ref().map(|e| num(e, env)).transpose()?.unwrap_or(default);
    if !(a > 1.0 && a <= top) {
        return Err(Error::InvalidInput(format!("a hole's {what} is an angle in degrees above 1 and at most {top}, and {a} isn't")));
    }
    Ok(a)
}

impl HoleSpec {
    fn dims(&self, env: &Env) -> Result<Dims> {
        let size = self.size.as_ref().map(|s| s.find(env)).transpose()?.flatten();
        let size = size.as_ref();
        if !matches!(self.style, HoleStyle::Counterbore | HoleStyle::SpotFace | HoleStyle::Counterdrill) && (self.cbore_diameter.is_some() || self.cbore_depth.is_some()) {
            return Err(Error::InvalidInput("cbore_diameter and cbore_depth are for a counterbored hole, a spot faced or a counterdrilled one".into()));
        }
        if self.style != HoleStyle::Countersink && (self.csink_diameter.is_some() || (self.csink_angle.is_some() && self.style != HoleStyle::Counterdrill)) {
            return Err(Error::InvalidInput("csink_diameter and csink_angle are for a countersunk hole, and csink_angle for a counterdrilled one".into()));
        }
        let mut thread = None;
        let mut notes = Vec::new();
        let given = positive(&self.diameter, "diameter", env)?;
        let mut words = String::new();
        let diameter = match (&self.tapped, size) {
            (Some(tapped), Some(s)) => {
                let found = s.thread(tapped.pitch.as_ref().map(|p| num(p, env)).transpose()?)?;
                let drill = given.unwrap_or(found.drill);
                if given.is_none() {
                    notes.extend(found.note.clone());
                }
                if drill >= s.major {
                    return Err(Error::InvalidInput(format!("a tapped {} hole has to be drilled under {}, and {drill} isn't", s.name, up_to::short(s.major))));
                }
                let depth = positive(&tapped.depth, "thread depth", env)?;
                words.push_str(&format!("{} tapped", found.words));
                thread = Some((found, s.major, depth));
                drill
            }
            (Some(_), None) => return Err(Error::InvalidInput("a tapped hole needs a size, like M6".into())),
            (None, Some(s)) => {
                let fit = match self.fit {
                    Fit::Close => 0,
                    Fit::Normal => 1,
                    Fit::Loose => 2,
                };
                if s.pipe {
                    return Err(Error::InvalidInput(format!("{} is a pipe thread, which is for a tapped hole", s.name)));
                }
                let d = given
                    .or(s.clearance.map(|c| c[fit]))
                    .ok_or_else(|| Error::InvalidInput(format!("the tables have no clearance hole for {}: give its diameter", s.name)))?;
                words.push_str(&format!("{} clearance, ", s.name));
                d
            }
            (None, None) => given.ok_or_else(|| Error::InvalidInput("a hole needs a diameter or a size, like M6".into()))?,
        };
        let radius = diameter / 2.0;
        let missing = |plain: &str, table: &str| match size {
            Some(s) => Error::InvalidInput(format!("the tables have no {table} for {}: give its dimensions", s.name)),
            None => Error::InvalidInput(plain.into()),
        };
        let top = match self.style {
            HoleStyle::Simple => Top::Plain,
            HoleStyle::Counterbore => {
                let d = positive(&self.cbore_diameter, "counterbore diameter", env)?
                    .or(size.and_then(|s| s.cbore).map(|c| c.0))
                    .ok_or_else(|| missing("a counterbore needs cbore_diameter and cbore_depth, or a size", "counterbore"))?;
                let depth = positive(&self.cbore_depth, "counterbore depth", env)?
                    .or(size.and_then(|s| s.cbore).map(|c| c.1))
                    .ok_or_else(|| missing("a counterbore needs cbore_diameter and cbore_depth, or a size", "counterbore"))?;
                Top::Cbore { radius: d / 2.0, depth }
            }
            HoleStyle::Countersink => {
                let d = match positive(&self.csink_diameter, "countersink diameter", env)? {
                    Some(d) => d,
                    None => match size {
                        Some(s) => s.csink.ok_or_else(|| Error::InvalidInput(format!("the tables have no countersink for {}: give csink_diameter", s.name)))?,
                        None => return Err(Error::InvalidInput("a countersink needs csink_diameter, or a size".into())),
                    },
                };
                let a = angle(&self.csink_angle, size.map_or(90.0, |s| s.csink_angle), "countersink angle", 179.0, env)?;
                Top::Csink { radius: d / 2.0, half: (a / 2.0).to_radians() }
            }
            HoleStyle::SpotFace => {
                let d = positive(&self.cbore_diameter, "spot face diameter", env)?.or(size.and_then(|s| s.cbore).map(|c| c.0));
                let d = d.ok_or_else(|| missing("a spot face needs cbore_diameter, or a size", "counterbore to take a spot face's diameter from"))?;
                Top::Spot { radius: d / 2.0, depth: positive(&self.cbore_depth, "spot face depth", env)? }
            }
            HoleStyle::Counterdrill => {
                let d = positive(&self.cbore_diameter, "counterdrill diameter", env)?;
                let depth = positive(&self.cbore_depth, "counterdrill depth", env)?;
                let (Some(d), Some(depth)) = (d, depth) else {
                    return Err(Error::InvalidInput("a counterdrill needs cbore_diameter and cbore_depth, as there are no standard ones".into()));
                };
                let a = angle(&self.csink_angle, 118.0, "counterdrill angle", 179.0, env)?;
                Top::Cdrill { radius: d / 2.0, depth, half: (a / 2.0).to_radians() }
            }
        };
        let radius_of_top = top.radius(radius);
        if !matches!(top, Top::Plain) && radius_of_top <= radius + MIN_FEATURE {
            let what = top.depth(radius).1;
            return Err(Error::InvalidInput(format!("a {what} has to be wider than its hole, and ⌀{} isn't wider than ⌀{}", up_to::short(2.0 * radius_of_top), up_to::short(diameter))));
        }
        let tip = angle(&self.tip_angle, 118.0, "tip angle", 180.0, env)?;
        let tip = (tip < 180.0 - 1e-9).then(|| (tip / 2.0).to_radians());
        Ok(Dims { radius, top, tip, thread, words, notes })
    }
}

/// How far a ray has to go before a crossing counts as ahead of where it starts.
const AHEAD: f64 = 1e-6;

/// Where the line through `q` along `d` is inside any of these bodies, as spans of distance from `q`, which can be
/// behind it. `None` if that can't be told, as when the line runs along a free-form face.
fn spans(indexes: &[Index], q: Vec3, d: Vec3, reach: f64) -> Option<Vec<(f64, f64)>> {
    Some(spans_square(indexes, q, d, reach)?.into_iter().map(|(a, b, _)| (a, b)).collect())
}

/// `spans`, each with how square to the line the face it goes in through is there: the cosine of the angle between
/// them, 1 for a face square to the line.
fn spans_square(indexes: &[Index], q: Vec3, d: Vec3, reach: f64) -> Option<Vec<(f64, f64, f64)>> {
    let mut all: Vec<(f64, f64, f64)> = Vec::new();
    for index in indexes {
        let from = q - d * reach;
        let hits = index.ray_hits(from, d, reach * 2.0)?;
        // In and out in turn. Two crossings at one place, as on an edge between faces, count once.
        let mut inside: Option<(f64, f64)> = None;
        for h in hits {
            let t = h.t - reach;
            match (h.entering, inside) {
                (true, None) => {
                    let face = &index.body.faces[h.face];
                    let n = face.surface.normal(from + d * h.t) * if face.flipped { -1.0 } else { 1.0 };
                    inside = Some((t, -n.dot(d)));
                }
                (false, Some((a, square))) => {
                    all.push((a, t, square));
                    inside = None;
                }
                _ => {}
            }
        }
    }
    all.sort_by(|a, b| a.0.total_cmp(&b.0));
    // Bodies that overlap make one span.
    let mut out: Vec<(f64, f64, f64)> = Vec::new();
    for (a, b, square) in all {
        match out.last_mut() {
            Some(last) if a <= last.1 + TOL => last.1 = last.1.max(b),
            _ => out.push((a, b, square)),
        }
    }
    Some(out)
}

/// Where to say a hole is.
fn place(p: Vec3) -> String {
    format!("({}, {}, {})", up_to::short(p.x), up_to::short(p.y), up_to::short(p.z))
}

/// The cutters for a hole feature's holes, and what each hole is.
pub(super) struct Drilled {
    pub tools: Vec<Body>,
    pub callouts: Vec<HoleCallout>,
    pub notes: Vec<String>,
}

#[allow(clippy::too_many_arguments)]
pub(super) fn drill(
    doc: &Document,
    look: &Looker,
    at: &HoleAt,
    numbers: &HoleNumbers,
    spec: &HoleSpec,
    end: &HoleEnd,
    from_sketch: bool,
    opposite: bool,
    scope: &[(BodyId, Arc<Body>)],
    all: &[Held],
    env: &Env,
    feature: FeatureId,
) -> Result<Drilled> {
    if scope.is_empty() {
        return Err(Error::InvalidInput("a hole needs a part to go in".into()));
    }
    numbers.fit(at)?;
    let dims = spec.dims(env)?;
    // Each hole's number, where it goes, and which way in.
    let flat = |frame: &Frame, list: Vec<(u32, [f64; 2])>| -> Vec<(u32, Vec3, Vec3)> { list.into_iter().map(|(n, xy)| (n, frame.point(xy[0], xy[1], 0.0), -frame.z)).collect() };
    let points: Vec<(u32, Vec3, Vec3)> = match at {
        HoleAt::Sketch { sketch, points } => {
            let (frame, solved) = doc.solved_sketch(*sketch)?;
            let list: Vec<(u32, [f64; 2])> = if points.is_empty() {
                let mut all: Vec<(u32, [f64; 2])> = solved
                    .entities
                    .iter()
                    .filter_map(|e| match e.geometry {
                        Geometry::Point { at } => Some((numbers.at_entity(e.id.0), at)),
                        _ => None,
                    })
                    .collect();
                all.sort_by_key(|(id, _)| *id);
                if all.is_empty() {
                    return Err(Error::InvalidInput(format!("sketch f{} has no points for holes to go at: draw some, or name the points to use", sketch.0)));
                }
                all
            } else {
                points
                    .iter()
                    .enumerate()
                    .map(|(k, r)| {
                        let n = numbers.at_ref(k, *r)?;
                        planes::sketch_point(&solved, *r)
                            .map(|q| (n, q))
                            .map_err(|(why, reason)| Error::InvalidInput(noted(format!("sketch f{}'s point {}: {why}", sketch.0, r.name()), Some(*sketch), reason, &[r.entity])))
                    })
                    .collect::<Result<_>>()?
            };
            flat(&frame, list)
        }
        HoleAt::Plane { plane, points } => {
            if points.is_empty() {
                return Err(Error::InvalidInput("holes on a plane need points to go at".into()));
            }
            let frame = look.plane(plane)?;
            let list = points.iter().enumerate().map(|(k, p)| numbers.at_place(k).and_then(|n| Ok((n, p.on(&frame, look, env, n)?)))).collect::<Result<_>>()?;
            flat(&frame, list)
        }
        HoleAt::Cylinder { face, points } => {
            if points.is_empty() {
                return Err(Error::InvalidInput("holes on a cylinder's face need points to go at".into()));
            }
            if from_sketch {
                return Err(Error::InvalidInput("from_sketch is for holes at a sketch's or a plane's points, and these are on a face".into()));
            }
            let on = |find: fn(&Body, &FaceKey) -> Vec<usize>| all.iter().map(|h| &h.body).find(|b| !find(b, face).is_empty());
            let body = on(find_faces).or_else(|| on(crate::keys::find_or_merged)).ok_or_else(|| face.gone())?;
            let round = Round::of(body, face)?;
            let at = |(k, p): (usize, &Point2)| -> Result<(u32, Vec3, Vec3)> {
                let (along, degrees) = (num(&p[0], env)?, num(&p[1], env)?);
                let q = round.point(along, degrees);
                if !round.reaches(along) {
                    let (lo, hi) = round.span;
                    return Err(Error::InvalidInput(format!("hole {} at {} is off the end of the face {}, which goes from {} to {} along its axis", numbers.at_place(k)?, place(q), face.text(), up_to::short(lo), up_to::short(hi))));
                }
                Ok((numbers.at_place(k)?, q, round.inward(degrees)))
            };
            points.iter().enumerate().map(at).collect::<Result<_>>()?
        }
    };
    if let Some((n, ..)) = points.iter().find(|(n, ..)| *n >= MAX_HOLE_NUMBER) {
        return Err(Error::InvalidInput(format!("holes are numbered below {MAX_HOLE_NUMBER}, and point {n} isn't")));
    }
    if let HoleEnd::UpTo(ExtrudeEnd::Blind | ExtrudeEnd::ThroughAll | ExtrudeEnd::UpToNext | ExtrudeEnd::UpToNextOfAll) = end {
        return Err(Error::InvalidInput("a hole goes up to a face, a plane, a part or a vertex".into()));
    }
    let reach_of = up_to::Reach {
        all,
        scope,
        mode: Mode::Remove,
        env,
        tag: feature.0,
        plane: match end {
            HoleEnd::UpTo(ExtrudeEnd::UpToPlane(p)) => Some(look.plane(p)?),
            _ => None,
        },
    };
    let indexes: Vec<Index> = scope.iter().map(|(_, b)| Index::new(b)).collect();
    let mut bounds = scope[0].1.aabb();
    for (_, b) in &scope[1..] {
        bounds.union(&b.aabb());
    }
    let top_radius = dims.top.radius(dims.radius);
    let mut out = Drilled { tools: Vec::new(), callouts: Vec::new(), notes: dims.notes.clone() };
    let mut done: Vec<(u32, Vec3)> = Vec::new();
    for (n, q, inward) in points {
        let d = if opposite { -inward } else { inward };
        if let Some((m, _)) = done.iter().find(|(_, p)| p.dist(q) <= TOL) {
            out.notes.push(format!("holes {m} and {n} are at the same place, {}, so there's one hole there", place(q)));
            continue;
        }
        done.push((n, q));
        let reach = q.dist(bounds.center()) + bounds.diagonal() + 1.0;
        let unclear = || Error::InvalidInput(format!("hole {n} at {}: it can't be told where its axis goes in and out of the part", place(q)));
        let line = spans(&indexes, q, d, reach).ok_or_else(unclear)?;
        // Where it starts: on the sketch, or where its axis goes into the part, or comes out of it behind the sketch.
        let start = if from_sketch {
            0.0
        } else {
            match line.iter().find(|(_, b)| *b > AHEAD) {
                Some((a, _)) => *a,
                None => {
                    return Err(Error::InvalidInput(format!("hole {n} at {} never meets the part going that way: \"opposite\" goes the other way", place(q))));
                }
            }
        };
        let s = q + d * start;
        let back = if from_sketch { 0.0 } else { clearance(&indexes, s, d, top_radius, reach + top_radius) };
        let top = match dims.top {
            Top::Spot { radius, depth: None } => {
                let low = lowest(&indexes, s, d, radius, reach + radius);
                if low <= 10.0 * TOL {
                    return Err(Error::InvalidInput(format!("hole {n} at {} is on a face already flat and square to it, so its spot face would take nothing: give it a cbore_depth", place(s))));
                }
                Top::Spot { radius, depth: Some(low * 1.03) }
            }
            top => top,
        };
        let (top_depth, top_name) = top.depth(dims.radius);
        // How deep its full diameter goes from `s`, and how it ends.
        let mut on = None;
        let (depth, bottom) = match end {
            HoleEnd::Blind(e) => {
                let h = num(e, env)?;
                if !(h >= MIN_FEATURE && h <= MAX_COORD) {
                    return Err(Error::InvalidInput(format!("a hole's depth has to be at least {MIN_FEATURE}, and {h} isn't")));
                }
                (h, Bottom::Blind)
            }
            HoleEnd::ThroughAll => {
                let mut far = f64::NEG_INFINITY;
                for (_, body) in scope {
                    far = far.max(up_to::furthest(body, s, d)?);
                }
                if far <= MIN_FEATURE {
                    return Err(Error::InvalidInput(format!("hole {n} at {} has nothing ahead of it to go through: \"opposite\" goes the other way", place(s))));
                }
                (far * 1.01 + 1.0, Bottom::Through)
            }
            HoleEnd::UpToNext => (through_first_wall(&indexes, s, d, dims.radius, reach, n)?, Bottom::Through),
            HoleEnd::UpTo(end) => {
                let across = Frame::from_z(s, d);
                let stop = up_to::hole_stop(dims.radius, &across, end, &reach_of).map_err(|e| at_hole(n, s, e))?;
                let (depth, first, bottom) = match stop {
                    Stop::Square(h) => (h, h, Bottom::Flat),
                    Stop::On(o) => {
                        let said = (o.depth, o.first, Bottom::On(o.label.clone()));
                        on = Some(o);
                        said
                    }
                };
                if top_depth >= first - MIN_FEATURE {
                    return Err(Error::InvalidInput(format!("hole {n}'s {top_name} goes {}, and where the hole ends is only {} in", up_to::short(top_depth), up_to::short(first))));
                }
                // Where the part ends too, or past it, it's a hole through.
                let end_at = start + depth;
                let within = line.iter().any(|(a, b)| *a < end_at - AHEAD && *b > end_at + AHEAD);
                (depth, if within { bottom } else { Bottom::Through })
            }
        };
        let through = matches!(bottom, Bottom::Through);
        let tip_length = match (&bottom, dims.tip) {
            (Bottom::Blind, Some(half)) => dims.radius / half.tan(),
            _ => 0.0,
        };
        // A hole starting at the sketch has to reach the part somewhere along its length.
        if from_sketch && !line.iter().any(|(a, b)| *b > AHEAD && *a < depth + tip_length - AHEAD) {
            return Err(Error::InvalidInput(format!("hole {n} at {} doesn't reach the part from the sketch", place(q))));
        }
        // A blind hole whose full diameter ends outside the part, along its axis, goes through, as asked: say so.
        if matches!(bottom, Bottom::Blind) {
            let end_at = start + depth;
            if !line.iter().any(|(a, b)| *a < end_at - AHEAD && *b > end_at + AHEAD) {
                let out_at = line.iter().filter(|(a, b)| *a < end_at && *b > start + AHEAD).map(|(_, b)| *b).fold(start, f64::max) - start;
                out.notes.push(format!(
                    "hole {n} at {} is {} deep, and the part ends {} in along its axis, so it goes right through",
                    place(s),
                    up_to::short(depth),
                    up_to::short(out_at)
                ));
            }
        }
        if top_depth >= depth - MIN_FEATURE {
            return Err(Error::InvalidInput(format!("hole {n}'s {top_name} goes {}, as deep as the hole or deeper", up_to::short(top_depth))));
        }
        let thread = match &dims.thread {
            Some((thread, major, given)) => {
                if let (Some(t), false) = (given, through) {
                    if *t > depth + TOL {
                        return Err(Error::InvalidInput(format!("hole {n}'s thread goes {}, deeper than the hole's {}", up_to::short(*t), up_to::short(depth))));
                    }
                }
                let depth = match (given, through) {
                    (Some(t), _) => Some(*t),
                    (None, true) => None,
                    (None, false) => Some(depth),
                };
                Some(ThreadCallout { size: thread.size.clone(), major: *major, pitch: thread.pitch, depth })
            }
            None => None,
        };
        // How far past its widest a countersink's cone carries on back.
        let (past, back) = match top {
            Top::Csink { radius, half } if back > 0.0 => {
                let past = radius * PAST_RIM;
                let further = back.max(past / half.tan() + past);
                if clear_behind(&indexes, s, d, radius + past, further, reach + radius) { (past, further) } else { (0.0, back) }
            }
            _ => (0.0, back),
        };
        let tool = match &on {
            None => cutter(&dims, top, past, s, d, back, depth, tip_length, n, feature.0)?,
            Some(o) => {
                let slot = |face: HoleFace| SLOT_HOLE_BASE + n * HOLE_PARTS + face.part();
                let long = cutter(&dims, top, past, s, d, back, o.past * 1.05 + 1.0, 0.0, n, feature.0)?;
                o.cut(long, slot(HoleFace::Top), slot(HoleFace::Floor), (top_radius + past, -back, top_depth)).map_err(|e| at_hole(n, s, e))?
            }
        };
        out.tools.push(tool);
        out.callouts.push(HoleCallout { feature, number: n, start: s, direction: d, text: callout(&dims, top, depth, &bottom), thread, copies: Vec::new() });
    }
    Ok(out)
}

/// An error about one hole, saying which.
fn at_hole(n: u32, s: Vec3, e: Error) -> Error {
    match e {
        Error::InvalidInput(why) => Error::InvalidInput(format!("hole {n} at {}: {why}", place(s))),
        Error::Unsupported(why) => Error::Unsupported(format!("hole {n} at {}: {why}", place(s))),
        other => other,
    }
}

/// A cylinder's face to put holes on.
struct Round {
    frame: Frame,
    radius: f64,
    /// Whether the part is outside the cylinder, as round a bore.
    bore: bool,
    /// Where the face starts and ends along its axis.
    span: (f64, f64),
}

impl Round {
    fn of(body: &Body, key: &FaceKey) -> Result<Round> {
        let found = find_one(body, key)?;
        let mut out: Option<Round> = None;
        for f in found {
            let face = &body.faces[f];
            let Surface::Cylinder { frame, radius } = face.surface else {
                return Err(Error::InvalidInput(format!("the face {} isn't a cylinder's: holes on any other go at a plane's or a sketch's points", key.text())));
            };
            let round = out.get_or_insert(Round { frame, radius, bore: face.flipped, span: (f64::INFINITY, f64::NEG_INFINITY) });
            let one = round.frame.x.dist(frame.x) < 1e-9 && round.frame.z.dist(frame.z) < 1e-9 && round.frame.origin.dist(frame.origin) <= TOL && (round.radius - radius).abs() <= TOL;
            if !one || round.bore != face.flipped {
                return Err(Error::InvalidInput(format!("the name {} covers faces of more than one cylinder: pick one by its key", key.text())));
            }
            for c in face.loops.iter().flatten() {
                let edge = &body.edges[c.edge];
                for k in 0..=16 {
                    let h = (edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 16.0) - frame.origin).dot(frame.z);
                    round.span = (round.span.0.min(h), round.span.1.max(h));
                }
            }
        }
        out.ok_or_else(|| key.gone())
    }

    fn outward(&self, degrees: f64) -> Vec3 {
        let (s, c) = degrees.to_radians().sin_cos();
        self.frame.x * c + self.frame.y * s
    }

    fn inward(&self, degrees: f64) -> Vec3 {
        self.outward(degrees) * if self.bore { 1.0 } else { -1.0 }
    }

    fn point(&self, along: f64, degrees: f64) -> Vec3 {
        self.frame.origin + self.frame.z * along + self.outward(degrees) * self.radius
    }

    fn reaches(&self, along: f64) -> bool {
        along >= self.span.0 - TOL && along <= self.span.1 + TOL
    }
}

/// Where a point is on a cylinder's face, as `HoleAt::Cylinder` takes it: how far along its axis, from the point
/// `faces_list` gives as the axis's, and how many degrees round it, from -180 to 180, counterclockwise looking against the
/// axis's direction. A point off the face is moved square to the axis onto it.
pub fn on_cylinder(body: &Body, face: &FaceKey, at: Vec3) -> Result<[f64; 2]> {
    let round = Round::of(body, face)?;
    let l = round.frame.to_local(at);
    if l.x.hypot(l.y) <= TOL {
        return Err(Error::InvalidInput(format!("{} is on the axis of the face {}, so it isn't on any side of it", place(at), face.text())));
    }
    Ok([l.z, l.y.atan2(l.x).to_degrees()])
}

/// How far ahead of `s` the face a hole goes in through gets, within `top` of its axis, for a spot face to clean it up:
/// from the same rays as `clearance`. A face falling away steeper than 80 degrees is the edge of what's to be spot faced,
/// and it and all beyond it on that side are left alone, and so is what stands over the hole.
fn lowest(indexes: &[Index], s: Vec3, d: Vec3, top: f64, reach: f64) -> f64 {
    let across = Frame::from_z(s, d);
    let mut low: f64 = 0.0;
    for k in 0..DIRECTIONS {
        let a = TAU * k as f64 / DIRECTIONS as f64;
        let (mut level, mut from) = (0.0f64, 0.0f64);
        for j in 1..=RINGS {
            let rho = top * j as f64 / RINGS as f64;
            let Some(line) = spans_square(indexes, across.point(rho * a.cos(), rho * a.sin(), 0.0), d, reach) else { continue };
            let Some(&(enter, _, square)) = line.iter().find(|(_, b, _)| *b > level + AHEAD) else { continue };
            if (enter - level).abs() > 10.0 * TOL && (square < STEEP_COS || (enter - level).abs() > (rho - from) * STEEP) {
                break;
            }
            low = low.max(enter);
            level = enter;
            from = rho;
        }
    }
    low
}

/// Rays round a hole's axis, in each ring, for finding the face it goes in through and the wall it goes through.
const DIRECTIONS: usize = 24;
/// Rings of rays out to a hole's top, for finding the face it goes in through.
const RINGS: usize = 6;
/// Going out from the axis, a face rising faster than this, tan 80 degrees, is something standing over the hole.
const STEEP: f64 = 5.671_281_819_617_709;
/// A face steeper than 80 degrees to the plane square to a hole's axis: cos 80 degrees.
const STEEP_COS: f64 = 0.173_648_177_666_930_4;

/// How much further than its widest a countersink's cone carries on back, by its radius, where there's nothing there to cut.
const PAST_RIM: f64 = 0.02;

/// Whether there's nothing of the parts from `s` to `back` behind it, within `radius` of the axis. A shaft's face falls away
/// from a countersink's rim on it, and touches it at the two places along the shaft, which the kernel can't cut along. With
/// nothing there behind, carrying the cone on past its rim takes nothing more, and goes through the face everywhere.
fn clear_behind(indexes: &[Index], s: Vec3, d: Vec3, radius: f64, back: f64, reach: f64) -> bool {
    let across = Frame::from_z(s, d);
    (0..=DIRECTIONS * RINGS).all(|k| {
        let (a, rho) = (TAU * (k % DIRECTIONS) as f64 / DIRECTIONS as f64, radius * k.div_ceil(DIRECTIONS) as f64 / RINGS as f64);
        spans(indexes, across.point(rho * a.cos(), rho * a.sin(), 0.0), d, reach).is_some_and(|line| line.iter().all(|(from, to)| *from >= -10.0 * TOL || *to < -back))
    })
}

/// How far behind `s` a hole's top has to carry on to clear the face it goes in through, within `top` of its axis.
/// Rays along the axis, in rings round it out to `top`, find where that face is. Going out from the axis, a face that
/// rises steeper than 80 degrees, or that a ray meets rising steeper than that, is something standing over the hole,
/// such as a wall beside it or one with a draft, and it and all beyond it on that side are left alone. A face falling
/// away is followed however steep. A flat face square to the axis needs nothing. Any other is
/// cleared with a little to spare, two hundredths of the top's radius and of the height cleared, as a ray between
/// those cast could find the face a little higher.
fn clearance(indexes: &[Index], s: Vec3, d: Vec3, top: f64, reach: f64) -> f64 {
    let across = Frame::from_z(s, d);
    let mut high: f64 = 0.0;
    let mut flat = true;
    for k in 0..DIRECTIONS {
        let a = TAU * k as f64 / DIRECTIONS as f64;
        // Where the face was last found on this side, and how far out: the axis meets it at `s`.
        let (mut level, mut from) = (0.0f64, 0.0f64);
        for j in 1..=RINGS {
            let rho = top * j as f64 / RINGS as f64;
            let p = across.point(rho * a.cos(), rho * a.sin(), 0.0);
            // A ray along a free-form face can't be told about: the rays round it tell enough.
            let Some(line) = spans_square(indexes, p, d, reach) else { continue };
            // Where this ray goes into what goes on past the face found further in: none, if the part falls away.
            let Some(&(enter, _, square)) = line.iter().find(|(_, b, _)| *b > level + AHEAD) else { continue };
            // Something standing over the hole: it and all beyond it on this side are left alone. Compared with the
            // last face found, which isn't always the ray before, so beyond a skipped one, a step would look gentler.
            if enter < level && (square < STEEP_COS || level - enter > (rho - from) * STEEP) {
                break;
            }
            if enter.abs() > 10.0 * TOL {
                flat = false;
            }
            high = high.max(-enter);
            level = enter;
            from = rho;
        }
    }
    if flat {
        0.0
    } else {
        high + 0.02 * (high + top)
    }
}

/// How deep a hole from `s` has to go to get through the first wall it meets, from rays down its middle and in two
/// rings round it. It ends half way to whatever's beyond, and no further than its radius past the wall.
fn through_first_wall(indexes: &[Index], s: Vec3, d: Vec3, radius: f64, reach: f64, n: u32) -> Result<f64> {
    let across = Frame::from_z(s, d);
    let mut exit: Option<f64> = None;
    let mut next = f64::INFINITY;
    for k in 0..=2 * DIRECTIONS {
        let p = if k == 0 {
            s
        } else {
            let a = TAU * k as f64 / DIRECTIONS as f64;
            let rho = if k <= DIRECTIONS { 0.98 } else { 0.5 } * radius;
            across.point(rho * a.cos(), rho * a.sin(), 0.0)
        };
        let line = spans(indexes, p, d, reach).ok_or_else(|| Error::InvalidInput(format!("hole {n} at {}: it can't be told where the wall it goes through ends", place(s))))?;
        let Some(i) = line.iter().position(|(_, b)| *b > AHEAD) else { continue };
        exit = Some(exit.map_or(line[i].1, |e: f64| e.max(line[i].1)));
        if let Some((a, _)) = line.get(i + 1) {
            next = next.min(*a);
        }
    }
    let exit = exit.ok_or_else(|| Error::InvalidInput(format!("hole {n} at {} meets no wall going that way: \"opposite\" goes the other way", place(s))))?;
    let gap = next - exit;
    if gap <= MIN_FEATURE * 10.0 {
        return Err(Error::InvalidInput(format!(
            "hole {n} at {}: it can't stop between the first wall it goes through and what's behind it, as across the hole's width they touch or overlap: give it a depth",
            place(s)
        )));
    }
    Ok(exit + (gap / 2.0).min(radius.max(1.0)))
}

/// The solid a hole cuts: its profile turned round its axis, from `back` behind `s` to `depth` past it, and its drill
/// point. Its faces are named for hole `n`.
#[allow(clippy::too_many_arguments)]
fn cutter(dims: &Dims, top: Top, past: f64, s: Vec3, d: Vec3, back: f64, depth: f64, tip_length: f64, n: u32, feature: u32) -> Result<Body> {
    let r = dims.radius;
    // Corners down one side of the profile, each with the face that starts at it.
    let mut corners: Vec<(Vec2, u32)> = vec![(v2(0.0, -back), HoleFace::Top.part())];
    match top {
        Top::Plain => corners.push((v2(r, -back), HoleFace::Bore.part())),
        Top::Cbore { radius, depth: c } => {
            corners.push((v2(radius, -back), HoleFace::Cbore.part()));
            corners.push((v2(radius, c), HoleFace::CboreFloor.part()));
            corners.push((v2(r, c), HoleFace::Bore.part()));
        }
        Top::Spot { radius, depth } => {
            let c = depth.expect("worked out for each hole");
            corners.push((v2(radius, -back), HoleFace::Cbore.part()));
            corners.push((v2(radius, c), HoleFace::CboreFloor.part()));
            corners.push((v2(r, c), HoleFace::Bore.part()));
        }
        Top::Cdrill { radius, depth: c, half } => {
            corners.push((v2(radius, -back), HoleFace::Cbore.part()));
            corners.push((v2(radius, c), HoleFace::Csink.part()));
            corners.push((v2(r, c + (radius - r) / half.tan()), HoleFace::Bore.part()));
        }
        Top::Csink { radius, half } => {
            // Behind where it starts, it carries on back at its widest, as a counterbore would: a cone carried on back
            // would cut a slanted face ever wider. Where there's nothing behind to cut, the cone goes on a little.
            corners.push((v2(radius + past, -back), HoleFace::Csink.part()));
            corners.push((v2(radius + past, -past / half.tan()), HoleFace::Csink.part()));
            corners.push((v2(r, (radius - r) / half.tan()), HoleFace::Bore.part()));
        }
    }
    // Nothing carried back leaves the first corners of the top in one place.
    corners.dedup_by(|b, a| a.0.x == b.0.x && a.0.y == b.0.y);
    if tip_length > 0.0 {
        corners.push((v2(r, depth), HoleFace::Tip.part()));
        corners.push((v2(0.0, depth + tip_length), AXIS));
    } else {
        corners.push((v2(r, depth), HoleFace::Floor.part()));
        corners.push((v2(0.0, depth), AXIS));
    }
    let segs = (0..corners.len())
        .map(|i| {
            let (a, id) = corners[i];
            let b = corners[(i + 1) % corners.len()].0;
            Seg { geom: SegGeom::Line { a, b }, id }
        })
        .collect();
    let profile = Profile::new(Wire { segs });
    let mut body = revolve(&profile, &Frame::from_z(s, d), TAU, feature)?;
    for f in &mut body.faces {
        let part = f.tag.slot - SLOT_SEG_BASE;
        f.tag.slot = SLOT_HOLE_BASE + n * HOLE_PARTS + part;
    }
    Ok(body)
}

fn callout(dims: &Dims, top: Top, depth: f64, bottom: &Bottom) -> String {
    let mm = up_to::short;
    let mut text = dims.words.clone();
    let through = matches!(bottom, Bottom::Through);
    let deep = match bottom {
        Bottom::Through => "through".to_string(),
        Bottom::Blind | Bottom::Flat => format!("{} deep", mm(depth)),
        Bottom::On(_) => format!("{} deep on its axis", mm(depth)),
    };
    match &dims.thread {
        Some((_, _, given)) => {
            let thread_depth = match (given, through) {
                (Some(t), _) => format!("{} deep", mm(*t)),
                (None, true) => "through".into(),
                (None, false) => format!("{} deep", mm(depth)),
            };
            text = format!("{text} {thread_depth}, drill ⌀{} {deep}", mm(2.0 * dims.radius));
        }
        None => text.push_str(&format!("⌀{} {deep}", mm(2.0 * dims.radius))),
    }
    match top {
        Top::Plain => {}
        Top::Cbore { radius, depth: c } => text.push_str(&format!(", counterbore ⌀{} {} deep", mm(2.0 * radius), mm(c))),
        Top::Csink { radius, half } => text.push_str(&format!(", countersink ⌀{} × {}°", mm(2.0 * radius), mm((2.0 * half).to_degrees()))),
        Top::Spot { radius, depth } => text.push_str(&format!(", spot face ⌀{} {} deep", mm(2.0 * radius), mm(depth.unwrap_or(0.0)))),
        Top::Cdrill { radius, depth: c, half } => text.push_str(&format!(", counterdrill ⌀{} {} deep × {}°", mm(2.0 * radius), mm(c), mm((2.0 * half).to_degrees()))),
    }
    match (bottom, dims.tip) {
        (Bottom::Through, _) => {}
        (Bottom::Blind, Some(half)) => text.push_str(&format!(", {}° point", mm((2.0 * half).to_degrees()))),
        (Bottom::Blind, None) | (Bottom::Flat, _) => text.push_str(", flat bottom"),
        (Bottom::On(label), _) => text.push_str(&format!(", ending on {label}")),
    }
    text
}
