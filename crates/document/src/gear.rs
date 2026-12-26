//! Gears: spur and helical, outside or inside a ring, with involute flanks. What a gear is as its feature says it, how that's
//! read and written, and what each gear is once it's made. The shape itself is the kernel's: see `coreshape::gear`.

use super::*;
use crate::hole::{CopyMove, HoleId};
use crate::planes::{plane_ref_value, read_plane_ref};
use coreshape::gear::{gear, meshing, GearBody, GearFace, GearShape, GearSizes};

/// Which way a helical gear's teeth lean. Seen from the side, with its axis upright, a right-handed one's rise to the right.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Hand {
    #[default]
    Right,
    Left,
}

/// How far out a ring gear goes past its teeth.
#[derive(Clone, Debug, PartialEq)]
pub enum GearRim {
    /// The ring's own diameter.
    OuterDiameter(Expr),
    /// How thick it is outside its root circle.
    Thickness(Expr),
}

/// A gear, as its feature says it. Lengths are in millimetres and angles in degrees. What's `None` takes the default its
/// comment gives.
#[derive(Clone, Debug, PartialEq)]
pub struct GearSpec {
    /// Where it stands: its teeth start on this plane and go along the plane's normal.
    pub plane: PlaneRef,
    /// Its axis, in the plane's coordinates.
    pub center: Point2,
    /// The module: of the tooth itself, square to it, for a helical gear.
    pub module: Expr,
    pub teeth: Expr,
    pub width: Expr,
    /// 20.
    pub pressure_angle: Option<Expr>,
    /// In modules. 0.
    pub profile_shift: Option<Expr>,
    /// How much thinner each tooth is, along the pitch circle. 0.
    pub backlash: Option<Expr>,
    /// How far the teeth lean at the pitch circle. 0, a spur gear.
    pub helix_angle: Option<Expr>,
    pub hand: Hand,
    /// In modules. 1.
    pub addendum: Option<Expr>,
    /// In modules. 1.25.
    pub dedendum: Option<Expr>,
    /// The radius at the teeth's feet: 0.38 modules, or 0.3 in a ring, or as much as there's room for.
    pub root_fillet: Option<Expr>,
    /// A hole's diameter. None.
    pub bore: Option<Expr>,
    /// For a ring gear, with its teeth inside.
    pub ring: Option<GearRim>,
    /// How far it's turned about the plane's normal. 0, with the middle of tooth 1, or of a ring's gap 1, on the plane's x axis.
    pub phase: Option<Expr>,
    /// Against the plane's normal instead.
    pub opposite: bool,
}

pub(crate) const FIELDS: [&str; 21] = [
    "type", "plane", "center", "module", "teeth", "width", "pressure_angle", "profile_shift", "backlash", "helix_angle", "hand", "addendum", "dedendum", "root_fillet", "bore", "internal",
    "outer_diameter", "rim", "phase", "opposite", "mode",
];

impl GearSpec {
    /// The numbers that can be left out, by their names in a file.
    fn choices(&self) -> [(&'static str, &Option<Expr>); 9] {
        [
            ("pressure_angle", &self.pressure_angle),
            ("profile_shift", &self.profile_shift),
            ("backlash", &self.backlash),
            ("helix_angle", &self.helix_angle),
            ("addendum", &self.addendum),
            ("dedendum", &self.dedendum),
            ("root_fillet", &self.root_fillet),
            ("bore", &self.bore),
            ("phase", &self.phase),
        ]
    }

    pub(crate) fn exprs<'a>(&'a self, out: &mut Vec<&'a Expr>) {
        out.extend(&self.center);
        out.extend([&self.module, &self.teeth, &self.width]);
        out.extend(self.choices().into_iter().filter_map(|(_, e)| e.as_ref()));
        if let Some(GearRim::OuterDiameter(e) | GearRim::Thickness(e)) = &self.ring {
            out.push(e);
        }
    }

    pub(crate) fn value(&self) -> Vec<(&'static str, Value)> {
        let mut items = vec![("type", Value::str("gear"))];
        if self.plane != PlaneRef::Top {
            items.push(("plane", plane_ref_value(&self.plane)));
        }
        if self.center != p2(0.0, 0.0) {
            items.push(("center", point2_value(&self.center)));
        }
        items.extend([("module", expr_value(&self.module)), ("teeth", expr_value(&self.teeth)), ("width", expr_value(&self.width))]);
        items.extend(self.choices().into_iter().filter_map(|(key, e)| Some((key, expr_value(e.as_ref()?)))));
        if self.hand == Hand::Left {
            items.push(("hand", Value::str("left")));
        }
        if let Some(ring) = &self.ring {
            items.push(("internal", Value::Bool(true)));
            items.push(match ring {
                GearRim::OuterDiameter(e) => ("outer_diameter", expr_value(e)),
                GearRim::Thickness(e) => ("rim", expr_value(e)),
            });
        }
        if self.opposite {
            items.push(("opposite", Value::Bool(true)));
        }
        items
    }

    pub(crate) fn read(v: &Value) -> Result<GearSpec> {
        let bad = |why: &str| Error::InvalidInput(format!("a gear's {why}"));
        let opt = |key: &str| v.get(key).map(read_expr).transpose();
        let flag = |key: &str| match v.get(key) {
            None => Ok(false),
            Some(b) => b.as_bool().ok_or_else(|| bad(&format!("\"{key}\" must be true or false"))),
        };
        let ring = match (flag("internal")?, opt("outer_diameter")?, opt("rim")?) {
            (false, None, None) => None,
            (true, Some(e), None) => Some(GearRim::OuterDiameter(e)),
            (true, None, Some(e)) => Some(GearRim::Thickness(e)),
            (true, _, _) => return Err(bad("ring takes one of \"outer_diameter\" and \"rim\", how thick it is outside its teeth's gaps")),
            (false, _, _) => return Err(bad("\"outer_diameter\" and \"rim\" are for a ring gear, with \"internal\": true")),
        };
        if ring.is_some() && v.get("bore").is_some() {
            return Err(bad("\"bore\" isn't for a ring gear, which is open inside its teeth"));
        }
        Ok(GearSpec {
            plane: v.get("plane").map_or(Ok(PlaneRef::Top), read_plane_ref)?,
            center: v.get("center").map_or(Ok(p2(0.0, 0.0)), read_point2)?,
            module: expr_field(v, "module", "a gear")?,
            teeth: expr_field(v, "teeth", "a gear")?,
            width: expr_field(v, "width", "a gear")?,
            pressure_angle: opt("pressure_angle")?,
            profile_shift: opt("profile_shift")?,
            backlash: opt("backlash")?,
            helix_angle: opt("helix_angle")?,
            hand: match v.get("hand").map(|h| h.as_str().unwrap_or("")) {
                None | Some("right") => Hand::Right,
                Some("left") => Hand::Left,
                Some(_) => return Err(bad("\"hand\" is right or left")),
            },
            addendum: opt("addendum")?,
            dedendum: opt("dedendum")?,
            root_fillet: opt("root_fillet")?,
            bore: opt("bore")?,
            ring,
            phase: opt("phase")?,
            opposite: flag("opposite")?,
        })
    }
}

/// The tips' slot among a gear's. All of them have it, as they're one cylinder, and each says its tooth as a copy's number.
const TIP: u32 = 2;
/// A gear's faces' slots start here, after a hole's. They're the kernel's own, with the teeth's numbers in them.
pub(crate) const SLOT_GEAR_BASE: u32 = SLOT_HOLE_BASE + hole::MAX_HOLE_NUMBER * hole::HOLE_PARTS;
const _: () = assert!(SLOT_GEAR_BASE as u64 + 8 * (coreshape::gear::MAX_TEETH as u64 + 2) <= u32::MAX as u64);
/// Where a hole's number is in what tells one from another, for a gear.
const GEAR_NUMBER: u32 = hole::MAX_HOLE_NUMBER;

/// What a gear's face is called after its feature, by its slot past `SLOT_GEAR_BASE`. Teeth count from 1.
pub(crate) fn face_name(code: u32) -> Option<String> {
    if code == TIP {
        return Some("tip".into());
    }
    let (part, tooth) = match GearFace::from_code(code)? {
        GearFace::Bore => return Some("bore".into()),
        GearFace::Rim => return Some("rim".into()),
        GearFace::Tip(_) => return None,
        GearFace::Left(n) => ("left", n),
        GearFace::Right(n) => ("right", n),
        GearFace::LeftFoot(n) => ("left_foot", n),
        GearFace::RightFoot(n) => ("right_foot", n),
        GearFace::Root(n) => ("root", n),
    };
    Some(format!("{part}.{}", tooth + 1))
}

/// The slot of a gear's face from its name, and `None` if it isn't one of a gear's.
pub(crate) fn face_slot(name: &str) -> Option<u32> {
    let code = match name.split_once('.') {
        None => match name {
            "tip" => TIP,
            "bore" => GearFace::Bore.code(),
            "rim" => GearFace::Rim.code(),
            _ => return None,
        },
        Some((part, tooth)) => {
            let n = tooth.parse::<u32>().ok().filter(|n| (1..=coreshape::gear::MAX_TEETH).contains(n))? - 1;
            match part {
                "left" => GearFace::Left(n),
                "right" => GearFace::Right(n),
                "left_foot" => GearFace::LeftFoot(n),
                "right_foot" => GearFace::RightFoot(n),
                "root" => GearFace::Root(n),
                _ => return None,
            }
            .code()
        }
    };
    Some(SLOT_GEAR_BASE + code)
}

/// One gear as made, for listing it and for putting another in mesh with it.
#[derive(Clone, Debug, PartialEq)]
pub struct GearCallout {
    pub feature: FeatureId,
    /// Its numbers, with everything that was left out filled in, and angles in radians. A mirror image has the other hand.
    pub shape: GearShape,
    pub sizes: GearSizes,
    /// On its axis, where its teeth start.
    pub center: Vec3,
    /// Along its axis, from its start to its end.
    pub axis: Vec3,
    /// From its axis to the middle of tooth 1, or of a ring's gap 1, at its start.
    pub tooth: Vec3,
    /// How far its feature turns it, in degrees, as that has it.
    pub phase: f64,
    /// The patterns, mirrors and copies it was copied by, oldest first. Empty for the one its feature made.
    pub copies: Vec<CopyStep>,
}

impl GearCallout {
    pub fn internal(&self) -> bool {
        !matches!(self.shape.body, GearBody::Outside { .. })
    }

    pub fn hand(&self) -> Hand {
        if self.shape.helix_angle < 0.0 { Hand::Left } else { Hand::Right }
    }

    /// The name of all its tips, such as `f9:tip@f11.2` for a copy. For a gear that was copied it covers the copies too, and
    /// `Outcome::gear_keys` gives a key that doesn't.
    pub fn tip(&self) -> FaceKey {
        FaceKey::copy(FaceRef { feature: self.feature, slot: SLOT_GEAR_BASE + TIP }, self.copies.clone())
    }

    /// How far apart this gear's axis and another's go for them to mesh with only their backlashes between them, and the
    /// pressure angle they work at there, in degrees.
    pub fn meshing(&self, other: &GearCallout) -> Result<(f64, f64)> {
        meshing(&self.shape, &other.shape).map(|(far, angle)| (far, angle.to_degrees()))
    }

    pub(crate) fn id(&self) -> HoleId {
        (self.feature.0, GEAR_NUMBER, self.copies.clone())
    }

    pub(crate) fn placed(&self, by: &CopyMove, copy: Option<CopyStep>) -> GearCallout {
        let mut out = GearCallout { center: by.point(self.center), axis: by.dir(self.axis), tooth: by.dir(self.tooth), ..self.clone() };
        if matches!(by, CopyMove::Mirrored(_)) {
            out.shape.helix_angle = -out.shape.helix_angle;
        }
        out.copies.extend(copy);
        out
    }
}

/// Which gear a face with a gear's slot is of.
pub(crate) fn gear_of(face: &coreshape::topo::Face) -> HoleId {
    (face.tag.feature, GEAR_NUMBER, face.origin.copies.iter().filter(|s| s.feature != face.tag.feature).copied().collect())
}

/// The key of each gear's tips, picking out that gear's alone.
pub(crate) fn tip_keys(whole: Option<&Body>, gears: &[GearCallout]) -> Vec<FaceKey> {
    let mut of: HashMap<HoleId, FaceKey> = HashMap::new();
    if let Some(body) = whole.filter(|_| !gears.is_empty()) {
        for (f, key) in body.faces.iter().zip(face_keys(body)) {
            if f.tag.slot == SLOT_GEAR_BASE + TIP {
                of.entry(gear_of(f)).or_insert_with(|| FaceKey::copy(key.face, key.copies.into_iter().filter(|s| s.feature != f.tag.feature).collect()));
            }
        }
    }
    gears.iter().map(|g| of.remove(&g.id()).unwrap_or_else(|| g.tip())).collect()
}

pub(super) struct Made {
    pub body: Body,
    pub callout: GearCallout,
    pub notes: Vec<String>,
}

pub(super) fn make(spec: &GearSpec, look: &Looker, env: &Env, feature: FeatureId) -> Result<Made> {
    let or = |e: &Option<Expr>, default: f64| e.as_ref().map_or(Ok(default), |e| num(e, env));
    let maybe = |e: &Option<Expr>| e.as_ref().map(|e| num(e, env)).transpose();
    let teeth = num(&spec.teeth, env)?;
    if (teeth - teeth.round()).abs() > 1e-9 || !(3.0..=coreshape::gear::MAX_TEETH as f64).contains(&teeth.round()) {
        return Err(Error::InvalidInput(format!("a gear's \"teeth\" have to be a whole number from 3 to {}, and {teeth} isn't", coreshape::gear::MAX_TEETH)));
    }
    let lean = or(&spec.helix_angle, 0.0)?;
    if !(lean >= 0.0) {
        return Err(Error::InvalidInput(format!("a gear's \"helix_angle\" can't be below 0, and {lean} is: \"hand\": \"left\" leans its teeth the other way")));
    }
    let phase = or(&spec.phase, 0.0)?;
    if !(phase.abs() <= 1e6) {
        return Err(Error::InvalidInput(format!("a gear's \"phase\" is in degrees, up to a million, and {phase} isn't")));
    }
    let plane = look.plane(&spec.plane)?;
    let center = plane.point(num(&spec.center[0], env)?, num(&spec.center[1], env)?, 0.0);
    let turn = (phase % 360.0).to_radians();
    let tooth = plane.x * turn.cos() + plane.y * turn.sin();
    // Against the normal, the same plane seen from behind.
    let frame = if spec.opposite { Frame { origin: center, x: plane.x, y: -plane.y, z: -plane.z } } else { Frame { origin: center, ..plane } };
    let mut shape = GearShape {
        module: num(&spec.module, env)?,
        teeth: teeth.round() as u32,
        width: num(&spec.width, env)?,
        pressure_angle: or(&spec.pressure_angle, 20.0)?.to_radians(),
        profile_shift: or(&spec.profile_shift, 0.0)?,
        backlash: or(&spec.backlash, 0.0)?,
        helix_angle: if spec.hand == Hand::Left { -lean.to_radians() } else { lean.to_radians() },
        addendum: maybe(&spec.addendum)?,
        dedendum: or(&spec.dedendum, 1.25)?,
        root_fillet: maybe(&spec.root_fillet)?,
        body: match &spec.ring {
            None => GearBody::Outside { bore: maybe(&spec.bore)? },
            Some(GearRim::OuterDiameter(e)) => GearBody::RingDiameter(num(e, env)?),
            Some(GearRim::Thickness(e)) => GearBody::RingRim(num(e, env)?),
        },
        phase: if spec.opposite { -turn } else { turn },
        turned_over: spec.opposite,
    };
    let (mut body, sizes) = gear(&shape, &frame, feature.0)?;
    for face in &mut body.faces {
        let Some(code) = face.tag.slot.checked_sub(SLOT_SEG_BASE) else { continue };
        let tip = match GearFace::from_code(code) {
            Some(GearFace::Tip(n)) => Some(n),
            _ => None,
        };
        face.tag.slot = SLOT_GEAR_BASE + if tip.is_some() { TIP } else { code };
        if let Some(n) = tip {
            // Each half turn of a long helical one's tip goes on counting where the last stopped.
            let part = face.origin.copies.pop().map_or(0, |s| s.index);
            face.origin.copies.push(CopyStep { feature: feature.0, index: part * shape.teeth + n + 1 });
        }
    }
    shape.addendum = Some(sizes.addendum);
    shape.root_fillet = Some(sizes.root_fillet);
    let mut notes = Vec::new();
    if let Some(least) = sizes.undercut {
        notes.push(format!("the teeth are undercut at their feet, as a cut gear's would be: a \"profile_shift\" of {} or more avoids it", (least * 1000.0).ceil() / 1000.0));
    }
    let callout = GearCallout { feature, shape, sizes, center, axis: frame.z, tooth, phase, copies: Vec::new() };
    Ok(Made { body, callout, notes })
}
