//! Gears: spur and helical, outside or inside a ring, with involute flanks. What a gear is as its feature says it, how that's
//! read and written, and what each gear is once it's made. The shape itself is the kernel's: see `coreshape::gear`.

use super::*;
use crate::planes::{plane_ref_value, read_plane_ref};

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
