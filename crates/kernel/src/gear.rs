//! Gears with involute teeth, outside or inside a ring, spur or helical.
//!
//! An outside gear is the one a rack cuts, rolling round it: its flanks are involutes, and its teeth's feet are what the
//! rounded tips of the rack's teeth leave, so a gear with few teeth is undercut as a real one is. A ring's gaps have involute
//! flanks too, and an arc at each side of their floors.
//!
//! An involute and a foot's curve have no rational form, so they're fitted: each piece is the quintic that has the true
//! curve's place and first two derivatives at both ends, and there are as many as it takes to stay within `FLANK_FIT`. A
//! helical gear's section is carried round its axis as `helix` carries one, within `TURN_FIT` more. What's round about the
//! axis, the tips, floors, bore and rim, is on true cylinders in both kinds.

use crate::build::{extrude, lift_seg, SLOT_END_CAP, SLOT_SEG_BASE, SLOT_START_CAP};
use crate::error::{Error, Result};
use crate::helix::Screw;
use crate::loft::{edge_curve, Chain};
use crate::math::*;
use crate::patch::Patch;
use crate::profile::{Profile, Seg, SegGeom, Wire};
use crate::spline::{Hom, Spline};
use crate::surface::Surface;
use crate::topo::{Body, Coedge, CopyStep, FaceTag};
use crate::validate::validate;
use std::sync::Arc;

/// How far a flank or a foot may be from the true curve across the gear.
pub const FLANK_FIT: f64 = 5e-8;
/// How far a helical gear's faces and edges may be from where turning the section takes them, on top of that.
pub const TURN_FIT: f64 = 5e-8;
/// The most teeth a gear has here.
pub const MAX_TEETH: u32 = 500;
/// A root fillet that isn't given takes this much of the largest there's room for, if what it wants doesn't fit.
const ROOM: f64 = 0.98;
/// A tooth's tip has to be at least this much of a module wide.
const NARROWEST: f64 = 1e-3;

/// What a gear's ring or middle is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GearBody {
    /// Teeth outside, with a bore of a diameter, or solid.
    Outside { bore: Option<f64> },
    /// Teeth inside a ring of an outer diameter.
    RingDiameter(f64),
    /// Teeth inside a ring that's this thick outside its root circle.
    RingRim(f64),
}

/// A gear in numbers: lengths in millimetres and angles in radians.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearShape {
    /// Square to the teeth, as the pressure angle is.
    pub module: f64,
    pub teeth: u32,
    pub width: f64,
    pub pressure_angle: f64,
    /// In modules, as the addendum and the dedendum are.
    pub profile_shift: f64,
    /// How much thinner each tooth is along the pitch circle.
    pub backlash: f64,
    /// Above zero for a right-handed gear.
    pub helix_angle: f64,
    pub addendum: Option<f64>,
    pub dedendum: f64,
    pub root_fillet: Option<f64>,
    pub body: GearBody,
    /// Where the middle of the first tooth, or a ring's first gap, is, from the frame's x axis.
    pub phase: f64,
    /// Whether the frame looks the other way than the one its teeth are counted and named by.
    pub turned_over: bool,
}

/// What a gear's sizes come to. Diameters are measured across the axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GearSizes {
    pub pitch_diameter: f64,
    pub tip_diameter: f64,
    pub root_diameter: f64,
    pub base_diameter: f64,
    /// A ring's.
    pub outer_diameter: Option<f64>,
    pub addendum: f64,
    pub root_fillet: f64,
    /// The pressure angle across the axis, in radians.
    pub transverse_pressure_angle: f64,
    /// For an undercut gear, the smallest profile shift that isn't.
    pub undercut: Option<f64>,
}

/// Which of a gear's faces one is. Teeth and gaps count from 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GearFace {
    Bore,
    Rim,
    Tip(u32),
    Left(u32),
    Right(u32),
    LeftFoot(u32),
    RightFoot(u32),
    Root(u32),
}

impl GearFace {
    /// A number of its own for each, which a body from `gear` has past `SLOT_SEG_BASE`.
    pub fn code(self) -> u32 {
        let (part, n) = match self {
            GearFace::Bore => return 0,
            GearFace::Rim => return 1,
            GearFace::Tip(n) => (0, n),
            GearFace::Left(n) => (1, n),
            GearFace::Right(n) => (2, n),
            GearFace::LeftFoot(n) => (3, n),
            GearFace::RightFoot(n) => (4, n),
            GearFace::Root(n) => (5, n),
        };
        8 + 8 * n + part
    }

    pub fn from_code(code: u32) -> Option<GearFace> {
        let n = match code {
            0 => return Some(GearFace::Bore),
            1 => return Some(GearFace::Rim),
            2..=7 => return None,
            _ => code / 8 - 1,
        };
        Some(match code % 8 {
            0 => GearFace::Tip(n),
            1 => GearFace::Left(n),
            2 => GearFace::Right(n),
            3 => GearFace::LeftFoot(n),
            4 => GearFace::RightFoot(n),
            5 => GearFace::Root(n),
            _ => return None,
        })
    }
}

fn bad<T>(why: String) -> Result<T> {
    Err(Error::InvalidInput(format!("a gear's {why}")))
}

/// A number as a message says it.
fn said(x: f64) -> String {
    let s = format!("{x:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

fn involute(a: f64) -> f64 {
    a.tan() - a
}

/// A number with its first two derivatives.
#[derive(Clone, Copy)]
struct Jet(f64, f64, f64);

impl Jet {
    fn of(x: f64) -> Jet {
        Jet(x, 0.0, 0.0)
    }
    /// A function of it, given that function's value and derivatives.
    fn map(self, f: f64, d: f64, dd: f64) -> Jet {
        Jet(f, d * self.1, dd * self.1 * self.1 + d * self.2)
    }
    fn sin(self) -> Jet {
        self.map(self.0.sin(), self.0.cos(), -self.0.sin())
    }
    fn cos(self) -> Jet {
        self.map(self.0.cos(), -self.0.sin(), -self.0.cos())
    }
    fn times(self, k: f64) -> Jet {
        Jet(self.0 * k, self.1 * k, self.2 * k)
    }
}

impl std::ops::Add for Jet {
    type Output = Jet;
    fn add(self, o: Jet) -> Jet {
        Jet(self.0 + o.0, self.1 + o.1, self.2 + o.2)
    }
}

impl std::ops::Mul for Jet {
    type Output = Jet;
    fn mul(self, o: Jet) -> Jet {
        Jet(self.0 * o.0, self.1 * o.0 + self.0 * o.1, self.2 * o.0 + 2.0 * self.1 * o.1 + self.0 * o.2)
    }
}

/// Turned about the origin.
fn turned(x: Jet, y: Jet, by: Jet) -> (Jet, Jet) {
    let (c, s) = (by.cos(), by.sin());
    (x * c + (y * s).times(-1.0), x * s + y * c)
}

/// A curve's place and first two derivatives.
type At = [Vec3; 3];

/// The spline through a curve's places with its first derivatives, and its second ones where they're of use, in as many
/// quintic pieces as it takes.
fn fitted(curve: &dyn Fn(f64) -> At, a: f64, b: f64) -> Result<Spline> {
    let mut points = vec![curve(a)[0]];
    let mut knots = vec![0.0; 6];
    // Each piece starts from about as long as the one before could be.
    let (mut from, mut step) = (a, b - a);
    while from < b {
        let left = b - from;
        let to = if step >= left { b } else { from + step.min(0.5 * left) };
        let ([p, d, s], [q, e, r], h) = (curve(from), curve(to), to - from);
        // Where an involute leaves its base circle its second derivative goes to infinity, and none at all does better.
        let good = [s, Vec3::ZERO].into_iter().find_map(|s| {
            let c = [p, p + d * (h / 5.0), p + d * (h * 0.4) + s * (h * h / 20.0), q - e * (h * 0.4) + r * (h * h / 20.0), q - e * (h / 5.0), q];
            // At the same share of the way, so it's at least how far the one is from the other.
            let near = (1..16).map(|i| i as f64 / 16.0).all(|t| {
                let mut c = c;
                for n in (1..6).rev() {
                    for i in 0..n {
                        c[i] = c[i] * (1.0 - t) + c[i + 1] * t;
                    }
                }
                c[0].dist(curve(from + h * t)[0]) <= 0.8 * FLANK_FIT
            });
            near.then_some(c)
        });
        if let Some(c) = good {
            points.extend(&c[1..]);
            let last = to == b;
            knots.extend(vec![if last { 1.0 } else { (to - a) / (b - a) }; if last { 6 } else { 5 }]);
            (from, step) = (to, 1.4 * h);
        } else {
            step = 0.75 * h;
            if step < 1e-12 * (b - a) {
                return Err(Error::Internal("a gear's flank can't be fitted".into()));
            }
        }
    }
    let weights = vec![1.0; points.len()];
    Spline::new(5, knots, points, weights)
}

/// A gear's numbers worked out, and one side of a tooth, or of a ring's gap, whose middle is on the x axis: the side toward
/// negative y, from near the axis outward.
struct Worked {
    sizes: GearSizes,
    side: Vec<(bool, SegGeom)>,
    /// Half of what the tooth's tip, or the gap's floor, takes, and half of what's left between it and the next, as angles.
    outer_half: f64,
    inner_half: f64,
}

fn work_out(g: &GearShape) -> Result<Worked> {
    let (m, z) = (g.module, g.teeth as f64);
    if !(m >= 0.01 && m <= 1000.0) {
        return bad(format!("module has to be from 0.01 to 1000 mm, and {} isn't", said(m)));
    }
    if g.teeth < 3 || g.teeth > MAX_TEETH {
        return bad(format!("teeth have to be from 3 to {MAX_TEETH}, and {} isn't", g.teeth));
    }
    if !(g.width >= 100.0 * MIN_FEATURE && g.width <= MAX_COORD) {
        return bad(format!("width has to be above 0, and {} isn't", said(g.width)));
    }
    let degrees = |a: f64| said(a.to_degrees());
    let few = 1e-9;
    if !(g.pressure_angle >= 10f64.to_radians() - few && g.pressure_angle <= 35f64.to_radians() + few) {
        return bad(format!("pressure angle has to be from 10 to 35 degrees, and {} isn't", degrees(g.pressure_angle)));
    }
    if !(g.helix_angle.abs() <= 45f64.to_radians() + few) {
        return bad(format!("helix angle can be at most 45 degrees, and {} isn't", degrees(g.helix_angle.abs())));
    }
    let x = g.profile_shift;
    if !(x.abs() <= 3.0) {
        return bad(format!("profile shift is in modules, from -3 to 3, and {} isn't", said(x)));
    }
    if !(g.backlash >= 0.0 && g.backlash <= MAX_COORD) {
        return bad(format!("backlash can't be below 0, and {} is", said(g.backlash)));
    }
    if g.addendum.is_some_and(|a| !(a > 0.0 && a <= 5.0)) || !(g.dedendum > 0.0 && g.dedendum <= 5.0) {
        return bad("addendum and dedendum are in modules, above 0 and at most 5".into());
    }
    if g.root_fillet.is_some_and(|r| !(r == 0.0 || (r >= 1e-3 * m && r <= MAX_COORD))) {
        return bad(format!("root fillet has to be 0 or at least a thousandth of the module, {} mm", said(1e-3 * m)));
    }
    let lean = g.helix_angle.abs();
    // Across the axis from here on.
    let a = (g.pressure_angle.tan() / lean.cos()).atan();
    let across = m / lean.cos();
    let (rp, step) = (across * z / 2.0, PI * across);
    let rb = rp * a.cos();
    // Half the angle a tooth, or a ring's gap, `wide` along the pitch circle takes at a radius.
    let half_at = |wide: f64, r: f64| wide / (2.0 * rp) + involute(a) - involute((rb / r).min(1.0).acos());
    // An involute toward negative y, by the angle it's unrolled through, or where it starts by its base circle, where it
    // hardly moves by that, by the angle's square.
    let flank = |wide: f64, t0: f64, t1: f64| -> Result<SegGeom> {
        let (sin, cos) = (-(wide / (2.0 * rp) + involute(a))).sin_cos();
        let put = |at: [Vec2; 3]| at.map(|p| v3(p.x * cos - p.y * sin, p.x * sin + p.y * cos, 0.0) * rb);
        let place = |t: f64, s: f64, c: f64| v2(c + t * s, s - t * c);
        let far = |t: f64| {
            let (s, c) = t.sin_cos();
            put([place(t, s, c), v2(c, s) * t, v2(c - t * s, s + t * c)])
        };
        let near = |u: f64| {
            let t = u.max(0.0).sqrt();
            let (s, c) = t.sin_cos();
            let (per, bend) = if t > 0.0 { (s / t, c / t) } else { (1.0, 0.0) };
            put([place(t, s, c), v2(c, s) * 0.5, v2(-per, bend) * 0.25])
        };
        let made = if t0 < 0.1 { fitted(&near, t0 * t0, t1 * t1)? } else { fitted(&far, t0, t1)? };
        Ok(SegGeom::Spline(Arc::new(made)))
    };
    let unrolled = |r: f64| ((r / rb).powi(2) - 1.0).max(0.0).sqrt();
    let shifted = 2.0 * x * across * a.tan() * lean.cos();
    let sized = |sizes: GearSizes, side, outer_half, inner_half| Worked { sizes, side, outer_half, inner_half };
    let sizes = GearSizes {
        pitch_diameter: 2.0 * rp,
        tip_diameter: 0.0,
        root_diameter: 0.0,
        base_diameter: 2.0 * rb,
        outer_diameter: None,
        addendum: 0.0,
        root_fillet: 0.0,
        transverse_pressure_angle: a,
        undercut: None,
    };
    let share = PI / z;

    let bore = match g.body {
        GearBody::Outside { bore } => bore,
        ring => {
            // As long as clears the feet a rack leaves on a gear with the usual sizes, whatever its teeth.
            let flat = (rp * a.sin() - (1.0 - x) * m / a.sin()).max(0.0);
            let clear = ((rp + x * m - rb.hypotenuse(flat)) / m).min(1.0);
            let addendum = g.addendum.unwrap_or(clear);
            let (tip, root) = (rp + (x - addendum) * m, rp + (x + g.dedendum) * m);
            if !(tip >= rb * (1.0 - 1e-12)) {
                let most = (rp + x * m - rb) / m;
                return bad(format!("teeth would reach inside its base circle, where there's no involute: with these numbers a ring's \"addendum\" can be at most {}", said((most * 1000.0).floor() / 1000.0)));
            }
            let wide = step / 2.0 + shifted + g.backlash;
            let tooth = share - half_at(wide, tip);
            if !(2.0 * tooth * tip > NARROWEST * m) {
                return bad("teeth come to a point before their tips: take a smaller \"addendum\", \"backlash\" or \"profile_shift\"".into());
            }
            // Where a fillet's middle is, as an angle: its distance inside the floor, and beside the flank.
            let middle = |r: f64| half_at(wide, root - r) - r / rb;
            let (mut lo, mut hi) = (0.0, (root - rb).min(root - tip));
            if !(half_at(wide, root) > 0.0) {
                return bad("gaps come to a point before their floors: take a smaller \"dedendum\"".into());
            }
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if middle(mid) > 0.0 { lo = mid } else { hi = mid }
            }
            let most = ROOM * lo;
            let r = g.root_fillet.unwrap_or((0.3 * m).min(most));
            if r > most {
                return bad(format!("root fillet of {} has no room: it can be at most {} mm here", said(r), said((most * 1000.0).floor() / 1000.0)));
            }
            let touches = if r > 0.0 { rb.hypotenuse(((root - r).powi(2) - rb * rb).max(0.0).sqrt() + r) } else { root };
            if !(touches > tip + 1e-3 * m) {
                return bad("root fillet leaves nothing of its flanks: take a smaller \"root_fillet\"".into());
            }
            let floor = if r > 0.0 { middle(r) } else { half_at(wide, root) };
            let mut side = vec![(true, flank(wide, unrolled(tip), unrolled(touches))?)];
            if r > 0.0 {
                let center = v2(floor.cos(), -floor.sin()) * (root - r);
                let from = half_at(wide, touches);
                let d = v2(from.cos(), -from.sin()) * touches - center;
                side.push((false, SegGeom::Arc { center, radius: r, a0: d.y.atan2(d.x), a1: -floor }));
            }
            let outside = match ring {
                GearBody::RingDiameter(d) if d > 2.0 * root + 1e-3 * m && d <= MAX_COORD => d,
                GearBody::RingDiameter(d) => return bad(format!("ring has gaps out to a diameter of {}, so its \"outer_diameter\" has to be above that, and {} isn't", said(2.0 * root), said(d))),
                GearBody::RingRim(t) if t >= 1e-3 * m && t <= MAX_COORD => 2.0 * (root + t),
                GearBody::RingRim(t) => return bad(format!("\"rim\" is how thick the ring is outside its gaps, above 0, and {} isn't", said(t))),
                GearBody::Outside { .. } => unreachable!("it's a ring"),
            };
            let sizes = GearSizes { tip_diameter: 2.0 * tip, root_diameter: 2.0 * root, outer_diameter: Some(outside), addendum, root_fillet: r, ..sizes };
            return Ok(sized(sizes, side, floor, tooth));
        }
    };

    let addendum = g.addendum.unwrap_or(1.0);
    let wide = step / 2.0 + shifted - g.backlash;
    let depth = (g.dedendum - x) * m;
    let (tip, root) = (rp + (addendum + x) * m, rp - depth);
    if !(wide > NARROWEST * m) {
        return bad(format!("teeth have no thickness left at the pitch circle: its \"backlash\" has to be under {} mm here", said(step / 2.0 + shifted)));
    }
    if !(root > 1e-2 * m) {
        return bad("gaps would reach its axis: take more teeth, a smaller \"dedendum\" or a larger \"profile_shift\"".into());
    }
    // The rack's teeth: half as wide as they are where they roll along the pitch circle, less for each bit further in.
    let rack = (step - wide) / 2.0;
    let most = ROOM * (rack - depth * a.tan()) / (1.0 / a.cos() - a.tan());
    if !(most > 0.0) {
        return bad(format!("gaps come to a point before their floors: with these numbers its \"dedendum\" can be at most {}", said(((rack / a.tan() / m + x) * 1000.0).floor() / 1000.0)));
    }
    let r = g.root_fillet.unwrap_or((0.38 * m).min(most));
    if r > most {
        return bad(format!("root fillet of {} has no room: it can be at most {} mm here", said(r), said((most * 1000.0).floor() / 1000.0)));
    }
    // The rounding's middle: how far beside the rack tooth's middle, and how far inside the pitch circle.
    let deep = depth - r;
    let beside = rack - deep * a.tan() - r / a.cos();
    // What the rounding leaves, by where its contact is, from its lowest place at 0 to where its flank starts: the number is
    // the one whose hyperbolic sine is how far the contact's direction leans over how steep it is, which takes few pieces.
    // Along the pitch circle, and in from it, about the place where the rack's and the gear's rolling meet.
    let place = |t: Jet| -> (Jet, Jet, Jet) {
        let (sinh, cosh) = (t.0.sinh(), t.0.cosh());
        let over = t.map(sinh, cosh, sinh);
        let s = t.map(cosh, sinh, cosh);
        let s = s.map(1.0 / s.0, -1.0 / (s.0 * s.0), 2.0 / (s.0 * s.0 * s.0));
        let c = over * s;
        let along = over.times(deep);
        (along + c.times(r), Jet::of(rp - deep) + s.times(-r), (along + Jet::of(-beside)).times(1.0 / rp))
    };
    let polar = |t: f64| {
        let (x, y, by) = place(Jet::of(t));
        (x.0.hypotenuse(y.0), x.0.atan2(y.0) - by.0)
    };
    // How far the foot is past where an involute would be, at the same radius.
    let past = |t: f64| {
        let (radius, angle) = polar(t);
        if radius <= rb { f64::INFINITY } else { angle - (share - half_at(wide, radius)) }
    };
    let full = (1.0 / a.tan()).asinh();
    let undercut = deep + r * a.sin() > rp * a.sin().powi(2) + 1e-12 * rp;
    let least = g.dedendum - (rp * a.sin().powi(2) / m + r * (1.0 - a.sin()) / m);
    let tell = || format!("take a \"profile_shift\" of at least {}, or more teeth", said((least * 1000.0).ceil() / 1000.0));
    let ends = if undercut {
        // It goes out steadily from the floor, and past the base circle to the first place it crosses the involute.
        let (mut inside, mut start) = (0.0, full);
        for _ in 0..80 {
            let mid = 0.5 * (inside + start);
            if polar(mid).0 <= rb { inside = mid } else { start = mid }
        }
        let steps = 400;
        let at = |i: usize| inside + (full - inside) * i as f64 / steps as f64;
        let Some(i) = (1..=steps).find(|&i| past(at(i)) <= 0.0 && polar(at(i)).0 <= tip) else {
            return bad(format!("teeth are undercut so far that nothing is left of their flanks: {}", tell()));
        };
        let (mut lo, mut hi) = (at(i - 1), at(i));
        for _ in 0..80 {
            let mid = 0.5 * (lo + hi);
            if past(mid) > 0.0 { lo = mid } else { hi = mid }
        }
        hi
    } else {
        full
    };
    // The foot ends on the involute to rounding, so the flank starts where the involute is at that radius.
    let (joint, _) = polar(ends);
    let joint = joint.max(rb);
    if !(tip > joint + 1e-3 * m) {
        return bad(if undercut { format!("teeth are undercut so far that nothing is left of their flanks: {}", tell()) } else { "root fillet leaves nothing of its flanks: take a smaller \"root_fillet\"".into() });
    }
    let narrow = (0..=100).map(|i| polar(ends * i as f64 / 100.0)).map(|(radius, angle)| 2.0 * radius * (share - angle)).fold(f64::INFINITY, f64::min);
    if !(narrow > 0.02 * m) {
        return bad(format!("teeth are undercut right through at their feet: {}", tell()));
    }
    let tooth = half_at(wide, tip);
    if !(2.0 * tooth * tip > NARROWEST * m) {
        let (mut lo, mut hi) = (joint, tip);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if 2.0 * half_at(wide, mid) * mid > NARROWEST * m { lo = mid } else { hi = mid }
        }
        return bad(format!("teeth come to a point before their tips: with these numbers its \"addendum\" can be at most {}, or take a smaller \"profile_shift\"", said((((lo - rp) / m - x) * 1000.0).floor() / 1000.0)));
    }
    let mut side = Vec::with_capacity(2);
    // With a sharp rack whose corner is on the pitch circle there's no foot.
    if r > 0.0 || deep.abs() > 1e-3 * m {
        let curve = |t: f64| {
            let (x, y, by) = place(Jet(t, 1.0, 0.0));
            let (x, y) = turned(y, x, Jet::of(-share) + by.times(-1.0));
            [v3(x.0, y.0, 0.0), v3(x.1, y.1, 0.0), v3(x.2, y.2, 0.0)]
        };
        side.push((false, SegGeom::Spline(Arc::new(fitted(&curve, 0.0, ends)?))));
    }
    side.push((true, flank(wide, unrolled(joint), unrolled(tip))?));
    if let Some(d) = bore {
        if !(d >= 1e-3 * m) {
            return bad(format!("\"bore\" is a diameter above 0, and {} isn't. Leave it out for none", said(d)));
        }
        if !(d < 2.0 * root - 1e-3 * m) {
            return bad(format!("bore has to be smaller than its root circle, {} across, and {} isn't", said(2.0 * root), said(d)));
        }
    }
    let sizes = GearSizes { tip_diameter: 2.0 * tip, root_diameter: 2.0 * root, addendum, root_fillet: r, undercut: undercut.then_some(least), ..sizes };
    Ok(sized(sizes, side, tooth, beside / rp))
}

/// What a gear's sizes come to, or why there's no such gear.
pub fn gear_sizes(g: &GearShape) -> Result<GearSizes> {
    Ok(work_out(g)?.sizes)
}

/// A segment turned about the origin.
fn seg_turned(geom: &SegGeom, by: f64) -> SegGeom {
    let (s, c) = by.sin_cos();
    match geom {
        SegGeom::Line { a, b } => SegGeom::Line { a: v2(a.x * c - a.y * s, a.x * s + a.y * c), b: v2(b.x * c - b.y * s, b.x * s + b.y * c) },
        SegGeom::Arc { center, radius, a0, a1 } => SegGeom::Arc { center: v2(center.x * c - center.y * s, center.x * s + center.y * c), radius: *radius, a0: a0 + by, a1: a1 + by },
        SegGeom::Spline(k) => SegGeom::Spline(Arc::new(k.mapped(|p| v3(p.x * c - p.y * s, p.x * s + p.y * c, 0.0)))),
    }
}

/// A segment seen in the x axis and gone along the other way.
fn seg_mirrored(geom: &SegGeom) -> SegGeom {
    match geom {
        SegGeom::Line { a, b } => SegGeom::Line { a: v2(b.x, -b.y), b: v2(a.x, -a.y) },
        SegGeom::Arc { center, radius, a0, a1 } => SegGeom::Arc { center: v2(center.x, -center.y), radius: *radius, a0: -a1, a1: -a0 },
        SegGeom::Spline(k) => SegGeom::Spline(Arc::new(k.mapped(|p| v3(p.x, -p.y, 0.0)).reversed())),
    }
}

/// A gear's section across its axis, with each segment's id the code of its face, and its sizes.
pub fn gear_profile(g: &GearShape) -> Result<(Profile, GearSizes)> {
    let w = work_out(g)?;
    let z = g.teeth;
    let ring = !matches!(g.body, GearBody::Outside { .. });
    let pitch = TAU / z as f64;
    let around = v2(0.0, 0.0);
    let (outer, inner) = if ring { (w.sizes.root_diameter, w.sizes.tip_diameter) } else { (w.sizes.tip_diameter, w.sizes.root_diameter) };
    let mirrored: Vec<(bool, SegGeom)> = w.side.iter().rev().map(|(f, s)| (*f, seg_mirrored(s))).collect();
    let mut segs = Vec::with_capacity(z as usize * 6);
    for j in 0..z {
        let at = g.phase + pitch * j as f64;
        // Its number, and the next one's going round. Seen from the other side they go down.
        let number = |j: u32| if g.turned_over { (z - j % z) % z } else { j % z };
        let (own, next) = (number(j), number(j + 1));
        let side = |low: bool, flank: bool| {
            // An outside tooth's low side is its right one. A ring's gap is between two teeth: seen with its tip up, the one it
            // comes after has its right side there.
            let (right, n) = match (ring, g.turned_over) {
                (false, over) => (low != over, own),
                (true, false) => (low, if low { own } else { next }),
                (true, true) => (!low, if low { (own + 1) % z } else { own }),
            };
            match (right, flank) {
                (true, true) => GearFace::Right(n),
                (true, false) => GearFace::RightFoot(n),
                (false, true) => GearFace::Left(n),
                (false, false) => GearFace::LeftFoot(n),
            }
        };
        let (far, near) = match (ring, g.turned_over) {
            (false, false) => (GearFace::Tip(own), GearFace::Root(own)),
            (false, true) => (GearFace::Tip(own), GearFace::Root(next)),
            (true, false) => (GearFace::Root(own), GearFace::Tip(next)),
            (true, true) => (GearFace::Root(own), GearFace::Tip(own)),
        };
        segs.extend(w.side.iter().map(|(f, s)| Seg { geom: seg_turned(s, at), id: side(true, *f).code() }));
        segs.push(Seg { geom: SegGeom::Arc { center: around, radius: outer / 2.0, a0: at - w.outer_half, a1: at + w.outer_half }, id: far.code() });
        segs.extend(mirrored.iter().map(|(f, s)| Seg { geom: seg_turned(s, at), id: side(false, *f).code() }));
        let middle = at + pitch / 2.0;
        segs.push(Seg { geom: SegGeom::Arc { center: around, radius: inner / 2.0, a0: middle - w.inner_half, a1: middle + w.inner_half }, id: near.code() });
    }
    let teeth = Wire { segs };
    let circle = |d: f64, face: GearFace| Wire { segs: Wire::circle(around, d / 2.0).segs.into_iter().map(|s| Seg { id: face.code(), ..s }).collect() };
    let profile = match g.body {
        GearBody::Outside { bore: None } => Profile { outer: teeth, holes: Vec::new() },
        GearBody::Outside { bore: Some(d) } => Profile { outer: teeth, holes: vec![circle(d, GearFace::Bore).reversed()] },
        _ => Profile { outer: circle(w.sizes.outer_diameter.unwrap_or(0.0), GearFace::Rim), holes: vec![teeth.reversed()] },
    };
    Ok((profile, w.sizes))
}

/// A gear with its start face on a frame's XY plane, going along its z. Its faces' slots are the caps', and `GearFace::code`
/// past `SLOT_SEG_BASE`. A helical gear's side longer than half a turn is cut there, as `helix` cuts one.
pub fn gear(g: &GearShape, frame: &Frame, feature: u32) -> Result<(Body, GearSizes)> {
    let (profile, sizes) = gear_profile(g)?;
    if g.helix_angle.abs() < 1e-9 {
        return Ok((extrude(&profile, frame, g.width, feature)?, sizes));
    }
    profile.validate()?;
    let lead = PI * sizes.pitch_diameter / g.helix_angle.abs().tan();
    let screw = Screw { origin: frame.origin, axis: frame.z, per_radian: lead / TAU, spin: g.helix_angle.signum() };
    Ok((twisted(&profile, frame, &screw, g.width / lead * TAU, feature)?, sizes))
}

/// A section across an axis, carried along it as it turns. Circles about the axis make cylinders.
fn twisted(profile: &Profile, frame: &Frame, screw: &Screw, total: f64, feature: u32) -> Result<Body> {
    const DEGREE: usize = 5;
    let sections = (total / PI - 1e-2).ceil().max(1.0) as usize;
    let angles: Vec<f64> = (0..=sections).map(|k| if k == sections { total } else { PI * k as f64 }).collect();
    let frames: Vec<Frame> = angles.iter().map(|a| screw.frame_at(frame, *a)).collect();
    let mut body = Body::default();
    let tag = |slot| FaceTag { feature, slot };
    let (mut start_loops, mut end_loops) = (Vec::new(), Vec::new());
    for wire in profile.wires_for_faces() {
        let count = wire.segs.len();
        // A bore or a rim doesn't turn.
        if wire.segs.iter().all(|s| s.id < 8) {
            let level = [*frame, Frame { origin: frame.origin + frame.z * (screw.per_radian * total), ..*frame }];
            let ends = level.map(|f| wire.segs.iter().map(|s| body.add_vertex(f.point(s.start().x, s.start().y, 0.0))).collect::<Vec<_>>());
            let mut rings = [Vec::with_capacity(count), Vec::with_capacity(count)];
            for (k, f) in level.iter().enumerate() {
                for (i, s) in wire.segs.iter().enumerate() {
                    let (curve, a, b) = lift_seg(s, f, 0.0);
                    rings[k].push(body.add_edge(curve, a, b, ends[k][i], ends[k][(i + 1) % count]));
                }
            }
            let tall = screw.per_radian * total;
            let rails: Vec<Coedge> = (0..count).map(|i| { let origin = body.vertices[ends[0][i]]; body.add_edge(crate::curve::Curve::Line { origin, dir: frame.z }, 0.0, tall, ends[0][i], ends[1][i]) }).collect();
            for (i, s) in wire.segs.iter().enumerate() {
                let SegGeom::Arc { radius, a0, a1, .. } = s.geom else { return Err(Error::Internal("a gear's bore isn't round".into())) };
                let edges = vec![rings[0][i], rails[(i + 1) % count], rings[1][i].flipped(), rails[i].flipped()];
                body.add_face(Surface::Cylinder { frame: *frame, radius }, a1 < a0, vec![edges], tag(SLOT_SEG_BASE + s.id));
            }
            start_loops.push(rings[0].iter().rev().map(|c| c.flipped()).collect::<Vec<_>>());
            end_loops.push(rings[1].clone());
            continue;
        }
        let vertices: Vec<Vec<usize>> = frames.iter().map(|f| wire.segs.iter().map(|s| body.add_vertex(f.point(s.start().x, s.start().y, 0.0))).collect()).collect();
        let rings: Vec<Vec<Coedge>> = frames
            .iter()
            .enumerate()
            .map(|(k, f)| {
                (0..count)
                    .map(|i| {
                        let (curve, a, b) = lift_seg(&wire.segs[i], f, 0.0);
                        body.add_edge(curve, a, b, vertices[k][i], vertices[k][(i + 1) % count])
                    })
                    .collect()
            })
            .collect();
        let chains: Vec<Chain> = wire.segs.iter().map(|s| Chain::of(s, frame)).collect::<Result<_>>()?;
        let largest = chains.iter().flat_map(|c| c.spans.iter().flatten()).map(|q| screw.radial(q.point()).1.norm()).fold(0.0f64, f64::max);
        let per_piece = (46080.0 * TURN_FIT / largest.max(1e-9)).powf(1.0 / 6.0).min(PI / 3.0);
        for k in 0..sections {
            let (a, b) = (angles[k], angles[k + 1]);
            let cells = ((b - a) / per_piece).ceil().max(1.0) as usize;
            let stops: Vec<f64> = (0..=cells).map(|c| a + (b - a) * c as f64 / cells as f64).collect();
            let mut knots_v = vec![a; DEGREE + 1];
            for s in &stops[1..cells] {
                knots_v.extend(vec![*s; DEGREE]);
            }
            knots_v.extend(vec![b; DEGREE + 1]);
            let along = |q: &Hom| -> Vec<Hom> {
                let mut column = Vec::with_capacity(DEGREE * cells + 1);
                for c in 0..cells {
                    screw.quintic(q.point(), stops[c], stops[c + 1], &mut column, c > 0);
                }
                column.iter().map(|p| Hom::of(*p, q.w)).collect()
            };
            let rails: Vec<Coedge> = (0..count)
                .map(|i| -> Result<Coedge> {
                    let (curve, t0, t1) = edge_curve(DEGREE, &knots_v, &along(&Hom::of(chains[i].start(), 1.0)))?;
                    Ok(body.add_edge(curve, t0, t1, vertices[k][i], vertices[k + 1][i]))
                })
                .collect::<Result<_>>()?;
            for (i, seg) in wire.segs.iter().enumerate() {
                let edges = vec![rings[k][i], rails[(i + 1) % count], rings[k + 1][i].flipped(), rails[i].flipped()];
                let (surface, flipped) = match seg.geom {
                    SegGeom::Arc { center, radius, a0, a1 } if center.norm() == 0.0 => (Surface::Cylinder { frame: *frame, radius }, a1 < a0),
                    _ => {
                        let c = &chains[i];
                        let degree = c.degree();
                        let mut knots_u = vec![0.0; degree + 1];
                        for x in &c.breaks[1..c.breaks.len() - 1] {
                            knots_u.extend(vec![*x; degree]);
                        }
                        knots_u.extend(vec![1.0; degree + 1]);
                        let line = c.control_points(degree, &c.breaks);
                        let (points, weights) = line.iter().flat_map(&along).map(|h| (h.point(), h.w)).unzip();
                        let patch = Patch::new((degree, DEGREE), (knots_u, knots_v.clone()), (line.len(), DEGREE * cells + 1), points, weights)?;
                        (Surface::Free { frame: Frame::WORLD, patch: Arc::new(patch) }, false)
                    }
                };
                let face = body.add_face(surface, flipped, vec![edges], tag(SLOT_SEG_BASE + seg.id));
                if k > 0 {
                    body.faces[face].origin.copies.push(CopyStep { feature, index: k as u32 });
                }
            }
        }
        start_loops.push(rings[0].iter().rev().map(|c| c.flipped()).collect::<Vec<_>>());
        end_loops.push(rings[sections].clone());
    }
    body.add_face(Surface::Plane(*frame), true, start_loops, tag(SLOT_START_CAP));
    body.add_face(Surface::Plane(Frame { origin: frame.origin + frame.z * (screw.per_radian * total), ..*frame }), false, end_loops, tag(SLOT_END_CAP));
    body.compute_shells();
    validate(&body).map_err(Error::InvalidBody)?;
    Ok(body)
}

/// How far apart two gears' axes are for their teeth to fit each other with nothing between them but their backlashes, and
/// the pressure angle they then work at, across the axes, in radians. One may be a ring, with the other inside it. Shifts
/// that cancel, or none, give half the pitch diameters' sum, or their difference for a ring.
pub fn meshing(a: &GearShape, b: &GearShape) -> Result<(f64, f64)> {
    let no = |why: String| Err(Error::InvalidInput(format!("these gears can't mesh: {why}")));
    let ring = |g: &GearShape| !matches!(g.body, GearBody::Outside { .. });
    let degrees = |x: f64| said(x.to_degrees());
    let differ = |x: f64, y: f64| (x - y).abs() > 1e-9 * x.abs().max(1.0);
    if ring(a) && ring(b) {
        return no("both have their teeth inside a ring".into());
    }
    if differ(a.module, b.module) {
        return no(format!("their modules are {} and {}", said(a.module), said(b.module)));
    }
    if differ(a.pressure_angle, b.pressure_angle) {
        return no(format!("their pressure angles are {} and {} degrees", degrees(a.pressure_angle), degrees(b.pressure_angle)));
    }
    if differ(a.helix_angle.abs(), b.helix_angle.abs()) {
        return no(format!("their helix angles are {} and {} degrees", degrees(a.helix_angle.abs()), degrees(b.helix_angle.abs())));
    }
    let inside = ring(a) || ring(b);
    let hand = if inside { 1.0 } else { -1.0 };
    if differ(a.helix_angle, hand * b.helix_angle) {
        return no(if inside { "a ring's hand and its planet's have to be the same" } else { "two outside gears have to have opposite hands" }.into());
    }
    work_out(a)?;
    work_out(b)?;
    // For a ring, its numbers less the other's, and otherwise both together.
    let (big, small, sign) = if ring(b) { (b, a, -1.0) } else { (a, b, if inside { -1.0 } else { 1.0 }) };
    let teeth = big.teeth as f64 + sign * small.teeth as f64;
    if teeth < 1.0 {
        return no(format!("the ring has {} teeth and the other {}, which is too many to go inside it", big.teeth, small.teeth));
    }
    let shifts = big.profile_shift + sign * small.profile_shift;
    let lean = a.helix_angle.cos();
    let across = (a.pressure_angle.tan() / lean).atan();
    let want = involute(across) + 2.0 * shifts * a.pressure_angle.tan() / teeth;
    if want < 0.0 {
        return no("their profile shifts bring them closer than involute teeth can work: raise their sum, or for a ring its own".into());
    }
    // The angle whose involute function that is.
    let (mut lo, mut hi) = (0.0, 1.5);
    for _ in 0..80 {
        let mid = 0.5 * (lo + hi);
        if involute(mid) < want { lo = mid } else { hi = mid }
    }
    let working = 0.5 * (lo + hi);
    let plain = a.module * teeth / lean / 2.0;
    Ok((if shifts == 0.0 { plain } else { plain * across.cos() / working.cos() }, if shifts == 0.0 { across } else { working }))
}
