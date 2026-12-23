//! Sheet metal, as Onshape has it: a part of one thickness, made of flat walls and the bends between them, that can be
//! laid out flat.
//!
//! A part comes from a sketch, as a plate from one region or as walls along a chain of lines with a bend at each corner.
//! A flange adds a bend and a wall along an edge, and a hem folds an edge back over its wall; both are a fold, an outline
//! across the edge extruded along it. A tab adds a region in a wall's plane, and a bend along a line folds a part along
//! a line drawn on one of its walls, turning one side about the bend's axis. Each is an ordinary solid, made by extruding
//! an outline, so the Booleans only ever put pieces together face to face.
//!
//! The flat pattern is worked out from the part as it is, so a hole cut through a wall since comes with it. Starting from
//! a face on one side of the sheet, it goes across each bend to the wall beyond, and lays that wall down where it would
//! be with the bend undone: turned back about the bend's axis, and moved on by the length of the bend's neutral line,
//! its angle times (r + k t), where r is its inner radius, t the thickness and k the k-factor. Each wall is its face on
//! that side, extruded through the thickness, and each bend a strip that long. Then the flat has to come to the part's
//! own volume, plus what the neutral line adds, or it's refused: that catches anything not square through the sheet.

use coreshape::boolean::{intersect, subtract, union};
use coreshape::build::{box_solid, extrude, SLOT_END_CAP, SLOT_SEG_BASE, SLOT_START_CAP};
use coreshape::curve::Curve;
use coreshape::error::{Error, Result};
use coreshape::mass::mass_properties;
use coreshape::math::*;
use coreshape::profile::{PathBuilder, Profile, Seg, SegGeom, Wire};
use coreshape::surface::Surface;
use coreshape::topo::{Body, Coedge, FaceTag};

/// Where a flange's bend goes, measured at the edge it's on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Alignment {
    /// The flange's outside face goes through the edge: its outer virtual sharp is there, and the part's outside size
    /// stays what it was. The wall is cut back to make room for the bend.
    Outer,
    /// The flange's inside face goes through the edge: its inner virtual sharp is there.
    Inner,
    /// The bend starts at the edge, and the wall stays as it is.
    Bend,
}

impl Alignment {
    pub fn word(self) -> &'static str {
        match self {
            Alignment::Outer => "outer",
            Alignment::Inner => "inner",
            Alignment::Bend => "bend",
        }
    }

    pub fn from_word(word: &str) -> Option<Alignment> {
        match word {
            "outer" => Some(Alignment::Outer),
            "inner" => Some(Alignment::Inner),
            "bend" => Some(Alignment::Bend),
            _ => None,
        }
    }
}

fn at(p: Vec2) -> String {
    format!("({:.4}, {:.4})", p.x, p.y)
}

pub(crate) fn at3(p: Vec3) -> String {
    format!("({:.4}, {:.4}, {:.4})", p.x, p.y, p.z)
}

/// One piece of a chain's lines' side: a wall's straight part, or a bend, round `center`.
#[derive(Clone, Copy, Debug)]
struct ChainPiece {
    a: Vec2,
    b: Vec2,
    bend: Option<(Vec2, bool)>,
}

/// A sheet along a chain of lines and arcs.
pub(crate) struct Chain {
    pub profile: Profile,
    pieces: Vec<ChainPiece>,
}

impl Chain {
    /// How many bends it has.
    pub(crate) fn bends(&self) -> u32 {
        self.pieces.iter().filter(|p| p.bend.is_some()).count() as u32
    }

    /// Which bend piece `side` of its outline is a face of, counting along the chain.
    pub(crate) fn bend_of(&self, side: u32) -> Option<u32> {
        let (m, side) = (self.pieces.len(), side as usize);
        let at = if side < m { side } else { (2 * m).checked_sub(side).filter(|at| *at < m)? };
        self.pieces[at].bend?;
        Some(self.pieces[..at].iter().filter(|p| p.bend.is_some()).count() as u32)
    }

    /// The piece that's its first flat wall, on the lines' side.
    pub(crate) fn first_wall(&self) -> u32 {
        self.pieces.iter().position(|p| p.bend.is_none()).unwrap_or(0) as u32
    }
}

/// The outline of a sheet `t` thick along a chain of lines and arcs, on their left, with a bend of inner radius
/// `radius(n)`, for the n-th bend, at each corner between two lines. An arc is a bend of its own, at the radius it's
/// drawn, and has to go smoothly into what's either side of it. Its pieces go along the lines' side first, a wall and then
/// a bend at each corner, then across the far end, back along the other side, and across the near end. So a chain that
/// starts with a line has its first wall's face on the lines' side as `side.0`.
pub(crate) fn chain_profile(wire: &Wire, t: f64, flip: bool, radius: &dyn Fn(u32) -> Result<Option<f64>>, default: f64) -> Result<Chain> {
    let segs: Vec<SegGeom> = if flip { wire.segs.iter().rev().map(|s| s.reversed().geom).collect() } else { wire.segs.iter().map(|s| s.geom.clone()).collect() };
    let left = |d: Vec2| v2(-d.y, d.x);
    // Lines going straight on are one, and so are arcs going on round the same centre.
    let mut parts: Vec<SegGeom> = Vec::with_capacity(segs.len());
    for seg in segs {
        match (&seg, parts.last_mut()) {
            (SegGeom::Spline(_), _) => {
                return Err(Error::Unsupported("a sheet metal chain is lines and arcs only: a spline or an ellipse in it can't be laid flat".into()));
            }
            (SegGeom::Line { a, b }, last) => {
                if a.dist(*b) < 1e-9 {
                    return Err(Error::InvalidProfile(format!("a line of the chain at {} has no length", at(*b))));
                }
                if let Some(SegGeom::Line { a: a0, b: b0 }) = last {
                    let (d, e) = ((*b0 - *a0).normalized(), (*b - *a).normalized());
                    if d.cross(e).abs() < 1e-12 && d.dot(e) > 0.0 {
                        *b0 = *b;
                        continue;
                    }
                }
                parts.push(seg);
            }
            (SegGeom::Arc { center, radius, a0, a1 }, last) => {
                if let Some(SegGeom::Arc { center: c, radius: r, a0: b0, a1: b1 }) = last {
                    if c.dist(*center) < 1e-9 && (*r - radius).abs() < 1e-9 && (*b1 - *b0) * (a1 - a0) > 0.0 {
                        *b1 += a1 - a0;
                        continue;
                    }
                }
                parts.push(seg);
            }
        }
    }
    if !parts.iter().any(|p| matches!(p, SegGeom::Line { .. })) {
        return Err(Error::InvalidProfile("a sheet metal chain needs at least one line, for the flat wall it's laid out from".into()));
    }
    let seg = |g: &SegGeom| Seg { geom: g.clone(), id: 0 };
    let n = parts.len();
    let mut pieces: Vec<ChainPiece> = Vec::with_capacity(2 * n);
    let mut bends = 0;
    // How much of the next line the bend before it has taken.
    let mut taken = 0.0;
    for (k, part) in parts.iter().enumerate() {
        let here = seg(part);
        let (joint, dir) = (here.end(), here.direction(1.0));
        let next = parts.get(k + 1).map(|p| (seg(p).direction(0.0), matches!(p, SegGeom::Line { .. })));
        let turn = next.map_or(0.0, |(e, _)| dir.cross(e).atan2(dir.dot(e)));
        let own = |n: u32| radius(n);
        match part {
            SegGeom::Line { a, b } => {
                let start = *a + dir * taken;
                let mut end = *b;
                let mut bend = None;
                match next {
                    Some((e, true)) => {
                        if turn.abs() > PI - 1e-6 {
                            return Err(Error::Unsupported(format!(
                                "the chain turns right back on itself at {}: a bend of 180 degrees is a hem, which goes on as a feature of its own",
                                at(joint)
                            )));
                        }
                        let r = own(bends)?.unwrap_or(default);
                        if !(r >= MIN_FEATURE) {
                            return Err(Error::InvalidInput(format!("a bend radius has to be more than 0, not {r}")));
                        }
                        // Turning left, toward the sheet, the lines' side is the bend's outside.
                        let radius = if turn > 0.0 { r + t } else { r };
                        let back = radius * (turn.abs() / 2.0).tan();
                        let center = joint - dir * back + if turn > 0.0 { left(dir) } else { -left(dir) } * radius;
                        end = joint - dir * back;
                        bend = Some((joint + e * back, center, turn > 0.0, back));
                    }
                    Some((_, false)) if turn.abs() > 1e-7 => {
                        return Err(Error::Unsupported(format!(
                            "at {} the chain goes from a line into an arc at an angle of {:.4} degrees: an arc is a bend, so it has to go smoothly into the walls beside it",
                            at(joint),
                            turn.abs().to_degrees()
                        )));
                    }
                    _ => {}
                }
                let used = taken + bend.map_or(0.0, |b| b.3);
                if used >= a.dist(*b) - 1e-9 {
                    return Err(Error::InvalidProfile(format!(
                        "the line from {} to {} is too short for its bends at this radius and thickness: they take {:.4} of its {:.4}",
                        at(*a),
                        at(*b),
                        used,
                        a.dist(*b)
                    )));
                }
                pieces.push(ChainPiece { a: start, b: end, bend: None });
                taken = 0.0;
                if let Some((to, center, ccw, back)) = bend {
                    pieces.push(ChainPiece { a: end, b: to, bend: Some((center, ccw)) });
                    bends += 1;
                    taken = back;
                }
            }
            SegGeom::Arc { center, radius: drawn, a0, a1 } => {
                let ccw = a1 > a0;
                if own(bends)?.is_some() {
                    return Err(Error::InvalidInput(format!("bend {bends} is an arc of the sketch, so its radius is the one it's drawn at: change the sketch")));
                }
                if ccw && *drawn - t < MIN_FEATURE {
                    return Err(Error::InvalidInput(format!(
                        "the arc ending at {} is the outside of its bend, and its radius of {drawn:.4} leaves none inside a sheet {t} thick",
                        at(joint)
                    )));
                }
                if turn.abs() > 1e-7 {
                    return Err(Error::Unsupported(format!(
                        "at {} the chain leaves an arc at an angle of {:.4} degrees: an arc is a bend, so it has to go smoothly into what's beside it",
                        at(joint),
                        turn.abs().to_degrees()
                    )));
                }
                pieces.push(ChainPiece { a: here.start(), b: joint, bend: Some((*center, ccw)) });
                bends += 1;
            }
            SegGeom::Spline(_) => unreachable!("refused above"),
        }
    }
    // The other side of the sheet from a point of a piece.
    let off = |p: &ChainPiece, q: Vec2| match p.bend {
        None => q + left((p.b - p.a).normalized()) * t,
        Some((c, ccw)) => c + (q - c) * ((c.dist(q) + if ccw { -t } else { t }) / c.dist(q)),
    };
    let mut path = PathBuilder::new(pieces[0].a);
    for p in &pieces {
        path = match p.bend {
            None => path.line_to(p.b),
            Some((c, ccw)) => path.arc_to(p.b, c, ccw),
        };
    }
    let last = pieces.last().expect("at least one line");
    path = path.line_to(off(last, last.b));
    for p in pieces.iter().rev() {
        path = match p.bend {
            None => path.line_to(off(p, p.a)),
            Some((c, ccw)) => path.arc_to(off(p, p.a), c, !ccw),
        };
    }
    let profile = Profile::new(path.close());
    profile.validate()?;
    Ok(Chain { profile, pieces })
}

/// How the folds of one feature meet where two of their edges share a corner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Corner {
    /// Each stops short of the corner by as far as it reaches back over the wall, leaving the corner open with a square
    /// cut out of it.
    Open,
    /// The walls of two flanges at 90 degrees run on into the corner, one over the other's end, with a gap between them.
    /// The bends still stop short, leaving a square hole where they would meet.
    Closed,
}

impl Corner {
    pub fn word(self) -> &'static str {
        match self {
            Corner::Open => "open",
            Corner::Closed => "closed",
        }
    }

    pub fn from_word(word: &str) -> Option<Corner> {
        match word {
            "open" => Some(Corner::Open),
            "closed" => Some(Corner::Closed),
            _ => None,
        }
    }
}

/// How a hem folds an edge back over its wall.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HemKind {
    /// Half a turn with a gap between the wall and what comes back over it, and a straight part after.
    Straight,
    /// Half a turn at a bend radius, and a straight part after.
    Rounded,
    /// More than half a turn, and a straight part after that leans back toward the wall.
    Teardrop,
    /// A roll: a turn of more than half, with nothing after it.
    Rolled,
}

impl HemKind {
    pub fn word(self) -> &'static str {
        match self {
            HemKind::Straight => "straight",
            HemKind::Rounded => "rounded",
            HemKind::Teardrop => "teardrop",
            HemKind::Rolled => "rolled",
        }
    }

    pub fn from_word(word: &str) -> Option<HemKind> {
        match word {
            "straight" => Some(HemKind::Straight),
            "rounded" => Some(HemKind::Rounded),
            "teardrop" => Some(HemKind::Teardrop),
            "rolled" => Some(HemKind::Rolled),
            _ => None,
        }
    }
}

/// What's folded along an edge, across it: a bend from x = `start`, where x runs out of the wall and the wall is from
/// y = -t to 0, of inner radius `radius`, turning by `angle` toward +y, then a straight wall `wall` long, or none.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Fold {
    pub start: f64,
    pub radius: f64,
    pub angle: f64,
    pub wall: f64,
    pub thickness: f64,
}

impl Fold {
    fn ends(&self) -> (Vec2, Vec2, Vec2, Vec2) {
        let (r, t, a) = (self.radius, self.thickness, self.angle);
        let c = v2(self.start, r);
        let radial = v2(a.sin(), -a.cos());
        let d = v2(a.cos(), a.sin());
        let (outside, inside) = (c + radial * (r + t), c + radial * r);
        (outside, inside, outside + d * self.wall, inside + d * self.wall)
    }

    /// Its outline across the edge. The pieces go: the bend's outside, the wall's outside, its end, its inside, the bend's
    /// inside, and back across where it meets the wall, so they're named `side.0` to `side.5`. With no wall, its end
    /// comes straight after the bend's outside.
    ///
    /// Folded shut, with a radius of 0, it has no inside round its bend, and what comes back over the wall lies on it.
    pub(crate) fn profile(&self) -> Profile {
        let c = v2(self.start, self.radius);
        let (outside, inside, far_out, far_in) = self.ends();
        let mut path = PathBuilder::new(v2(self.start, -self.thickness)).arc_to(outside, c, true);
        if self.wall > 0.0 {
            path = path.line_to(far_out).line_to(far_in);
        }
        if self.radius == 0.0 {
            return Profile::new(path.line_to(c).close());
        }
        Profile::new(path.line_to(inside).arc_to(v2(self.start, 0.0), c, false).close())
    }

    /// How far it reaches back over the wall from the edge: least x of its outline, which is never more than `start`.
    fn least_x(&self) -> f64 {
        let (outside, inside, far_out, far_in) = self.ends();
        let mut x = self.start.min(outside.x).min(inside.x).min(far_out.x).min(far_in.x);
        if self.angle > 1.5 * PI {
            x = x.min(self.start - self.radius - self.thickness);
        }
        x
    }

    /// Most x of its outline, at start 0.
    fn most_x(&self) -> f64 {
        let at_zero = Fold { start: 0.0, ..*self };
        let (outside, inside, far_out, far_in) = at_zero.ends();
        let mut x = outside.x.max(inside.x).max(far_out.x).max(far_in.x);
        if self.angle > 0.5 * PI {
            x = x.max(self.radius + self.thickness);
        }
        x
    }

    /// The lowest it comes, past half a turn, where it heads back down toward the wall's plane.
    fn lowest_after_half(&self) -> Option<f64> {
        if self.angle <= PI + 1e-9 {
            return None;
        }
        let (outside, inside, far_out, far_in) = self.ends();
        Some(outside.y.min(inside.y).min(far_out.y).min(far_in.y))
    }
}

/// How big a flange is, and how it sits.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FlangeSize {
    /// From the outer virtual sharp to the flange's far end, along its outside face.
    pub length: f64,
    /// How far it bends, in radians.
    pub angle: f64,
    /// The bend's inner radius.
    pub radius: f64,
    pub thickness: f64,
    pub alignment: Alignment,
}

impl FlangeSize {
    pub(crate) fn fold(&self) -> Result<Fold> {
        let (t, r, angle) = (self.thickness, self.radius, self.angle);
        if !(angle > 1e-9 && angle < PI - 1e-9) {
            return Err(Error::InvalidInput(format!(
                "a flange bends by more than 0 and less than 180 degrees, not {:.4}",
                angle.to_degrees()
            )));
        }
        if !(r >= MIN_FEATURE) {
            return Err(Error::InvalidInput(format!("a flange's bend radius has to be more than 0, not {r}")));
        }
        let half = (angle / 2.0).tan();
        let start = match self.alignment {
            Alignment::Outer => -(r + t) * half,
            Alignment::Inner => -r * half,
            Alignment::Bend => 0.0,
        };
        let wall = self.length - (r + t) * half;
        if !(wall > MIN_FEATURE) {
            return Err(Error::InvalidInput(format!(
                "a flange {:.4} long ends inside its own bend, which takes {:.4} of it at this angle, radius and thickness",
                self.length,
                (r + t) * half
            )));
        }
        Ok(Fold { start, radius: r, angle, wall, thickness: t })
    }
}

/// How big a hem is, and how it sits.
#[derive(Clone, Copy, Debug)]
pub(crate) struct HemSize {
    pub kind: HemKind,
    /// For a straight or rounded hem, from the outside of its fold to its end; for a teardrop, the straight part after
    /// the fold. A roll has none.
    pub length: f64,
    /// The fold's inner radius. A straight hem's is half its gap.
    pub radius: f64,
    /// How far it turns, in radians: half a turn for straight and rounded hems.
    pub angle: f64,
    pub thickness: f64,
    /// `outer` puts the outside of the fold where the edge was, so the part's outside size stays the same; `inner` puts
    /// the inside of the fold there, and `bend` starts the fold at the edge.
    pub alignment: Alignment,
}

impl HemSize {
    pub(crate) fn fold(&self) -> Result<Fold> {
        let (t, r, angle) = (self.thickness, self.radius, self.angle);
        let name = self.kind.word();
        // A straight hem with no gap is folded shut.
        let shut = self.kind == HemKind::Straight && r == 0.0;
        if !(r >= MIN_FEATURE / 2.0) && !shut {
            return Err(Error::InvalidInput(match self.kind {
                HemKind::Straight => format!("a straight hem's gap has to be more than 0, or 0 to fold it shut, not {}", 2.0 * r),
                _ => format!("a {name} hem's bend radius has to be more than 0, not {r}"),
            }));
        }
        match self.kind {
            HemKind::Straight | HemKind::Rounded => {}
            HemKind::Teardrop | HemKind::Rolled => {
                if !(angle > PI + 1e-9 && angle < 2.0 * PI - 1e-9) {
                    return Err(Error::InvalidInput(format!(
                        "a {name} hem turns by more than 180 and less than 360 degrees, not {:.4}",
                        angle.to_degrees()
                    )));
                }
            }
        }
        let wall = match self.kind {
            HemKind::Straight | HemKind::Rounded => {
                let wall = self.length - (r + t);
                if !(wall > MIN_FEATURE) {
                    return Err(Error::InvalidInput(format!(
                        "a {name} hem {:.4} long ends inside its own fold, which takes {:.4} of it at this radius and thickness",
                        self.length,
                        r + t
                    )));
                }
                wall
            }
            HemKind::Teardrop => {
                if !(self.length > MIN_FEATURE) {
                    return Err(Error::InvalidInput(format!("a teardrop hem's length has to be more than 0, not {}", self.length)));
                }
                self.length
            }
            HemKind::Rolled => 0.0,
        };
        let fold = Fold { start: 0.0, radius: r, angle, wall, thickness: t };
        if let Some(low) = fold.lowest_after_half() {
            if low <= 1e-9 {
                return Err(Error::InvalidInput(format!(
                    "a {name} hem turning {:.4} degrees comes back down onto its own wall: turn it less{}",
                    angle.to_degrees(),
                    if self.kind == HemKind::Teardrop { " or make it shorter" } else { "" }
                )));
            }
        }
        let start = match self.alignment {
            Alignment::Outer => -fold.most_x(),
            Alignment::Inner => -r,
            Alignment::Bend => 0.0,
        };
        Ok(Fold { start, ..fold })
    }
}

/// Where a fold along an edge goes: across the edge, x runs out of the wall and y toward the side it bends to, with the
/// wall from y = -t to 0, and z runs along it.
struct Seat {
    along: Vec3,
    len: f64,
    /// The edge's first vertex, moved onto the bend's inside, the face it bends toward.
    inner: Vec3,
    up: Vec3,
    /// Out of the wall, square to the edge.
    out: Vec3,
    /// The edge's vertices.
    v: [usize; 2],
    /// The wall's side, which the edge is on.
    side: usize,
    where_: String,
}

impl Seat {
    /// The frame for a piece from `from` to `to` along the edge, from its first vertex: x and y as above, and z from 0 to
    /// `to - from`.
    fn frame(&self, from: f64, to: f64) -> Frame {
        let z = self.out.cross(self.up);
        let origin = if z.dot(self.along) > 0.0 { self.inner + self.along * from } else { self.inner + self.along * to };
        Frame { origin, x: self.out, y: self.up, z }
    }
}

/// Where a fold goes on edge `e`, which has to be where a wall's face meets its side, the face that's the sheet's
/// thickness across. It bends toward the face the edge is on, or away from it with `flip`.
fn seat(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], e: usize, t: f64, flip: bool, what: &str) -> Result<Seat> {
    let edge = &body.edges[e];
    let (p0, p1) = (body.vertices[edge.v0], body.vertices[edge.v1]);
    let where_ = at3(p0.lerp(p1, 0.5));
    if !matches!(edge.curve, Curve::Line { .. }) {
        return Err(Error::InvalidInput(format!("{what} goes on a straight edge, and the one at {where_} isn't")));
    }
    let [(f1, ..), (f2, ..)] = uses[e].as_slice() else {
        return Err(Error::InvalidInput(format!("the edge at {where_} isn't between two faces")));
    };
    let (f1, f2) = (*f1, *f2);
    let along = (p1 - p0).normalized();
    let tol = 1e-7 * body.aabb().diagonal().max(1.0);
    // How far a flat face reaches across the edge, square to it.
    let across = |f: usize| -> Option<(Vec3, f64)> {
        let Surface::Plane(_) = body.faces[f].surface else { return None };
        let n = body.faces[f].outward_normal(p0);
        let into = n.cross(along).normalized();
        let reach = body.faces[f].loops.iter().flatten().map(|c| (body.vertices[body.start_vertex(*c)] - p0).dot(into).abs()).fold(0.0, f64::max);
        Some((n, reach))
    };
    let (Some((n1, r1)), Some((n2, r2))) = (across(f1), across(f2)) else {
        return Err(Error::InvalidInput(format!("{what} goes on an edge between two flat faces, and the one at {where_} isn't")));
    };
    let mut thick = [(r1 - t).abs() <= tol, (r2 - t).abs() <= tol];
    if thick == [false, false] {
        // Where an earlier fold ends flush with the wall's side, the side runs on into it, so it's only a thickness across
        // beside this edge: there's an edge as far off as that all along this one.
        thick = [(f1, n1), (f2, n2)].map(|(f, n)| {
            let into = n.cross(along).normalized();
            let into = if uses[e].iter().any(|u| u.0 == f && u.3) { -into } else { into };
            body.faces[f].loops.iter().flatten().any(|c| {
                let (a, b) = (body.vertices[body.start_vertex(*c)] - p0, body.vertices[body.end_vertex(*c)] - p0);
                let level = |q: Vec3| (q.dot(into) - t).abs() <= tol;
                matches!(body.edges[c.edge].curve, Curve::Line { .. })
                    && level(a)
                    && level(b)
                    && a.dot(along).min(b.dot(along)) <= tol
                    && a.dot(along).max(b.dot(along)) >= p0.dist(p1) - tol
            })
        });
    }
    let (n_face, n_side, side) = match (thick[0], thick[1]) {
        (true, false) => (n2, n1, f1),
        (false, true) => (n1, n2, f2),
        (false, false) => {
            return Err(Error::InvalidInput(format!(
                "the edge at {where_} isn't along the side of a wall of this sheet: neither face beside it is just the sheet's thickness, {t}, across"
            )))
        }
        (true, true) => {
            return Err(Error::InvalidInput(format!(
                "at the edge at {where_}, both faces beside it are the sheet's thickness across, so which is the wall isn't clear"
            )))
        }
    };
    if n_face.dot(n_side).abs() > 1e-9 || n_side.dot(along).abs() > 1e-9 {
        return Err(Error::InvalidInput(format!("the side of the wall at {where_} isn't square to it, so {what} can't start there")));
    }
    let up = if flip { -n_face } else { n_face };
    let inner = if flip { p0 - n_face * t } else { p0 };
    Ok(Seat { along, len: p0.dist(p1), inner, up, out: n_side, v: [edge.v0, edge.v1], side, where_ })
}

/// The kinds of relief cut beside a bend that ends partway along a wall.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReliefKind {
    /// A slot with a square end.
    Rectangle,
    /// A slot with a round end.
    Obround,
    /// A slit, the part's minimal gap wide and only as deep as the bend's start. A bend that starts at the edge needs none.
    Tear,
}

impl ReliefKind {
    pub fn word(self) -> &'static str {
        match self {
            ReliefKind::Rectangle => "rectangle",
            ReliefKind::Obround => "obround",
            ReliefKind::Tear => "tear",
        }
    }

    pub fn from_word(word: &str) -> Option<ReliefKind> {
        match word {
            "rectangle" => Some(ReliefKind::Rectangle),
            "obround" => Some(ReliefKind::Obround),
            "tear" => Some(ReliefKind::Tear),
            _ => None,
        }
    }
}

/// The kinds of relief at a corner where two bends meet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CornerRelief {
    /// What the bends leave by stopping where the other starts.
    Simple,
    /// A square hole, its sides along the edges.
    Square,
    /// A round hole.
    Round,
}

impl CornerRelief {
    pub fn word(self) -> &'static str {
        match self {
            CornerRelief::Simple => "simple",
            CornerRelief::Square => "square",
            CornerRelief::Round => "round",
        }
    }

    pub fn from_word(word: &str) -> Option<CornerRelief> {
        match word {
            "simple" => Some(CornerRelief::Simple),
            "square" => Some(CornerRelief::Square),
            "round" => Some(CornerRelief::Round),
            _ => None,
        }
    }
}

/// A relief cut beside a bend: `width` along the edge, and `depth` into the wall past where the bend starts.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Relief {
    pub kind: ReliefKind,
    pub width: f64,
    pub depth: f64,
}

/// A corner's relief, a square's side or a round one's radius.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum ReliefShape {
    Simple,
    Square(f64),
    Round(f64),
}

/// How the corner between two folds is made. `first_over` says whether the first of them runs over the other's end at a
/// closed corner, or None for the rule going round.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CornerRule {
    pub kind: Corner,
    pub gap: f64,
    pub first_over: Option<bool>,
    pub relief: ReliefShape,
}

/// How much of an edge a fold takes, as it's asked for: see `SpanChoice`.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Span {
    pub left: Option<f64>,
    pub right: Option<f64>,
    pub width: Option<f64>,
}

impl Span {
    /// How far the fold stays from the edge's left and right ends, on an edge `len` long.
    fn insets(&self, len: f64, where_: &str) -> Result<(f64, f64)> {
        let (left, right) = match (self.left, self.right, self.width) {
            (l, r, None) => (l.unwrap_or(0.0), r.unwrap_or(0.0)),
            (Some(l), _, Some(w)) => (l, len - l - w),
            (None, Some(r), Some(w)) => (len - r - w, r),
            (None, None, Some(w)) => ((len - w) / 2.0, (len - w) / 2.0),
        };
        let snap = |x: f64| if x.abs() <= 1e-9 * len.max(1.0) { 0.0 } else { x };
        let (left, right) = (snap(left), snap(right));
        if left < 0.0 || right < 0.0 || len - left - right < MIN_FEATURE {
            return Err(Error::InvalidInput(format!(
                "the edge at {where_} is {len:.4} long, so a fold {left:.4} from its left end and {right:.4} from its right doesn't fit on it"
            )));
        }
        Ok((left, right))
    }
}

/// One fold to put on an edge.
#[derive(Clone, Copy, Debug)]
pub(crate) struct EdgeFold {
    pub fold: Fold,
    pub span: Span,
    pub relief: Relief,
}

/// A stretch of an earlier fold that meets the end of an edge, as the corner there sees it: as if it were a fold on the
/// line it's bent along, which is where the wall ends since.
struct Met {
    seat: Seat,
    fold: Fold,
    /// The face its bend is named by, and the slot its region's faces start from.
    bend: usize,
    /// What its end is named.
    end: FaceTag,
}

/// The earlier fold beyond the end of `s`'s edge at its vertex `v`, if its own end runs on from this wall's side `side`.
/// Its outline is read off that side: arcs about one axis, a straight wall, and its end. None if there's nothing there.
fn met_at(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], s: &Seat, side: usize, v: usize, t: f64) -> Result<Option<Met>> {
    let tol = 1e-7 * body.aabb().diagonal().max(1.0);
    let inward = if s.v[0] == v { s.along } else { -s.along };
    let near = body.vertices[v];
    // Round the side's outline both ways from the edge's end, taking arcs, then lines.
    let Some(lp) = body.faces[side].loops.iter().find(|l| l.iter().any(|c| body.start_vertex(*c) == v)) else { return Ok(None) };
    let n = lp.len();
    let at = lp.iter().position(|c| body.start_vertex(*c) == v).expect("found in it");
    let is_line = |c: &Coedge| matches!(body.edges[c.edge].curve, Curve::Line { .. });
    // The way that leaves the edge's own direction.
    let forward = {
        let next = &lp[at];
        !(is_line(next) && (body.vertices[body.end_vertex(*next)] - near).dot(inward) > tol)
    };
    let step = |i: usize| -> Coedge {
        if forward {
            lp[(at + i) % n]
        } else {
            let c = lp[(at + n - 1 - i) % n];
            Coedge { edge: c.edge, reversed: !c.reversed }
        }
    };
    let first = step(0);
    let refuse = |why: &str| {
        Err(Error::InvalidInput(format!(
            "the wall's side at {} runs on into {why}, so a corner can't be made there: put the folds in one feature, or give this one a \"span\" that stays clear of it",
            at3(near)
        )))
    };
    if is_line(&first) {
        let d = (body.vertices[body.end_vertex(first)] - near).normalized();
        // Straight across the sheet, it's the wall's own end.
        if d.dot(inward).abs() < 1e-9 {
            return Ok(None);
        }
        return refuse("more of the wall");
    }
    let Curve::Circle { frame: around, .. } = &body.edges[first.edge].curve else { return refuse("a curve") };
    // Which way it turns: toward its axis.
    let toward = around.origin - near;
    let up = if toward.dot(s.up) > 0.0 { s.up } else { -s.up };
    // The arcs, and then the straight wall.
    let (mut angle, mut i) = (0.0, 0);
    while i < n {
        let c = step(i);
        let edge = &body.edges[c.edge];
        match &edge.curve {
            Curve::Circle { frame, .. } if frame.origin.dist(around.origin) <= tol => angle += edge.t1 - edge.t0,
            _ => break,
        }
        i += 1;
    }
    let c = step(i);
    if !is_line(&c) {
        return refuse("a bend that goes on into something else");
    }
    let here = body.vertices[body.start_vertex(c)];
    let length = here.dist(body.vertices[body.end_vertex(c)]);
    let leaves = {
        let radial = (here - around.origin).normalized();
        (body.vertices[body.end_vertex(c)] - here).normalized().dot(radial).abs() < 1e-7
    };
    let (wall, last) = if leaves { (length, step(i + 1)) } else { (0.0, c) };
    // Its end: straight across the sheet, back to the other side's wall and arcs.
    let end = (body.vertices[body.start_vertex(last)], body.vertices[body.end_vertex(last)]);
    let back = if leaves { step(i + 2) } else { step(i + 1) };
    let back_length = body.vertices[body.start_vertex(back)].dist(body.vertices[body.end_vertex(back)]);
    let plain = is_line(&last)
        && (end.0.dist(end.1) - t).abs() <= tol
        && if leaves { is_line(&back) && (back_length - wall).abs() <= tol } else { !is_line(&back) };
    if !plain {
        return refuse("a bend whose wall has something more on it or cut into it");
    }
    // The bend's faces, one of which names it, and the wall past it, which has to be what the bend was made for: not the
    // wall it was put on.
    let across = |e: usize| uses[e].iter().map(|u| u.0).find(|&f| f != side);
    let Some(bend) = across(first.edge).filter(|&f| matches!(body.faces[f].surface, Surface::Cylinder { .. })) else { return refuse("a curved side") };
    let tag = body.faces[bend].tag;
    if tag.slot < SLOT_SEG_BASE || (leaves && across(c.edge).is_none_or(|f| body.faces[f].tag.feature != tag.feature)) {
        return refuse("the wall its own bend was made on");
    }
    // The wall's corner on the side this fold bends toward, and the one on the side the earlier one does.
    let own = near + s.up * (s.inner - body.vertices[s.v[0]]).dot(s.up);
    let inner = if up.dot(s.up) > 0.0 { own } else { own - s.up * t };
    let radius = inner.dist(around.origin);
    let seat = Seat { along: -s.out, len: f64::MAX, inner, up, out: -inward, v: [v, usize::MAX], where_: at3(near), side: usize::MAX };
    // Which end of the extrude along its edge this is.
    let slot = if seat.out.cross(seat.up).dot(seat.along) > 0.0 { SLOT_START_CAP } else { SLOT_END_CAP };
    let end = FaceTag { feature: tag.feature, slot };
    Ok(Some(Met { seat, fold: Fold { start: 0.0, radius, angle, wall, thickness: t }, bend, end }))
}

/// One end of a fold: how far it stops short of its edge's end, inward; the stretch of its wall that runs on past that to
/// close a corner, to that far from the end; and whether the wall goes on beside it, so that it needs a relief.
#[derive(Clone, Copy, Debug, Default)]
struct End {
    stop: f64,
    reach: Option<f64>,
    beside: bool,
}

/// How two folds end where they meet at vertex `at`, with the corner's own relief cut out of the wall, if any.
struct Meeting {
    ends: [End; 2],
    relief: Option<Body>,
}

/// Works out the corner between folds `a` and `b`, whose edges share a vertex, or whose lines do.
fn meet(a: (&Seat, &Fold), b: (&Seat, &Fold), v: usize, rule: &CornerRule, tag: u32) -> Result<Meeting> {
    let t = a.1.thickness;
    let inward = |s: &Seat| if s.v[0] == v { s.along } else { -s.along };
    let square = inward(a.0).dot(b.0.out) < -1.0 + 1e-9 && inward(b.0).dot(a.0.out) < -1.0 + 1e-9;
    let where_ = &a.0.where_;
    // Each stops short by as far as the other reaches back over the wall, and the gap more if that's past where the other's
    // bend starts, as a hem or a flange of more than 90 degrees does, so that the two don't touch.
    let stop_for = |other: &Fold| {
        let reach = -other.least_x();
        if reach > -other.start + 1e-9 {
            reach + rule.gap
        } else {
            reach
        }
    };
    // At a corner sharper than square, it stops where the lines the two reach back to cross, and at a wider one, where one
    // that reaches past its bend's start does so at the edge.
    let (cos, sin) = (inward(a.0).dot(inward(b.0)), inward(a.0).cross(inward(b.0)).norm());
    let stop_at = |own: &Fold, other: &Fold| {
        let stop = stop_for(other);
        if cos > 1e-9 && sin > 1e-9 {
            (stop + -own.least_x() * cos) / sin
        } else if cos < -1e-9 && sin > 1e-9 && -other.least_x() > -other.start + 1e-9 {
            stop / sin
        } else {
            stop
        }
    };
    let mut ends = [End { stop: stop_at(a.1, b.1), ..End::default() }, End { stop: stop_at(b.1, a.1), ..End::default() }];
    let mut relief = None;
    let half = match rule.relief {
        ReliefShape::Simple => 0.0,
        ReliefShape::Square(size) => {
            if !square {
                return Err(Error::Unsupported(format!("a square relief needs edges that meet square at an outside corner, and those at {where_} don't: a round one doesn't")));
            }
            size / 2.0
        }
        ReliefShape::Round(radius) => radius,
    };
    if half > 0.0 {
        // Where the two bends would start to meet: how far along each edge from the corner, and as a point on the wall.
        let ia = inward(a.0);
        if sin < 1e-9 {
            return Err(Error::InvalidInput(format!("the edges at {where_} run on into each other, so there's no corner to cut a relief at")));
        }
        let along = |own: f64, other: f64| (other + own * cos) / sin;
        let (pa, pb) = (along(-a.1.start, -b.1.start), along(-b.1.start, -a.1.start));
        ends[0].stop = ends[0].stop.max(pa + half);
        ends[1].stop = ends[1].stop.max(pb + half);
        // The corner itself, on the bends' insides, then the wall's plane there.
        let corner = if a.0.v[0] == v { a.0.inner } else { a.0.inner + a.0.along * a.0.len };
        let centre = corner + ia * pa + a.0.out * a.1.start;
        let margin = 0.1 * t;
        // Folds that bend opposite ways have their insides on opposite faces, and the wall is under the first's.
        let base = Frame { origin: centre - a.0.up * (t + margin), x: a.0.out, y: a.0.up.cross(a.0.out), z: a.0.up };
        let profile = match rule.relief {
            ReliefShape::Square(size) => Profile::new(Wire::rect(-half, -half, size, size)),
            _ => Profile::new(Wire::circle(v2(0.0, 0.0), half)),
        };
        relief = Some(extrude(&profile, &base, t + 2.0 * margin, tag)?);
    }
    if rule.kind == Corner::Closed {
        for fold in [a.1, b.1] {
            if (fold.angle - PI / 2.0).abs() > 1e-9 || fold.wall <= 0.0 {
                return Err(Error::Unsupported(format!(
                    "closing the corner at the edge at {where_} is built for flanges of 90 degrees, and this is a fold of {:.4}",
                    fold.angle.to_degrees()
                )));
            }
        }
        if a.0.up.dot(b.0.up) < 1.0 - 1e-9 {
            return Err(Error::Unsupported(format!("at the corner by the edge at {where_}, the flanges bend different ways, so it can't be closed")));
        }
        if !square {
            return Err(Error::Unsupported(format!(
                "closing the corner by the edge at {where_} is built where two edges meet square at an outside corner of the wall"
            )));
        }
        let least = a.1.radius.min(b.1.radius);
        if !(rule.gap > 1e-9 && rule.gap < least) {
            return Err(Error::InvalidInput(format!(
                "a closed corner's gap is more than 0 and less than the bend radius, {least}, which leaves it as closed as it gets: not {}",
                rule.gap
            )));
        }
        // Going round the corner one way, the first flange's wall runs over the other's end, out to its outside; the
        // other's runs up to that one's inside, less the gap.
        let a_over = rule.first_over.unwrap_or(a.0.up.dot(a.0.out.cross(b.0.out)) > 0.0);
        for (i, (other, over)) in [(b.1, a_over), (a.1, !a_over)].into_iter().enumerate() {
            let inside = -(other.start + other.radius);
            ends[i].reach = Some(if over { inside - t } else { inside + rule.gap });
        }
    }
    Ok(Meeting { ends, relief })
}

/// The stretch of a 90-degree flange's wall from `z0` to `z1` along its edge, to close a corner. Its faces are named as
/// the flange's, with its underside, above the hole the bends leave, as `side.5`.
fn wall_piece(s: &Seat, fold: &Fold, z0: f64, z1: f64, tag: u32) -> Result<Body> {
    let (x, r, t, wall) = (fold.start + fold.radius, fold.radius, fold.thickness, fold.wall);
    let wire = PathBuilder::new(v2(x + t, r)).line_to(v2(x + t, r + wall)).line_to(v2(x, r + wall)).line_to(v2(x, r)).close();
    let mut piece = extrude(&Profile::new(wire), &s.frame(z0, z1), z1 - z0, tag)?;
    for face in &mut piece.faces {
        if face.tag.slot >= SLOT_SEG_BASE {
            face.tag.slot = SLOT_SEG_BASE + [1, 2, 3, 5][(face.tag.slot - SLOT_SEG_BASE) as usize];
        }
    }
    Ok(piece)
}

/// A piece to put on a part, and how much of its surface the part should be touching: more than that, and it would run
/// together with a wall it only lies against.
pub(crate) struct Piece {
    pub body: Body,
    pub contact: f64,
}

/// What one feature's folds do to a part: what's cut away from it, one after another, and what's then put on, all of it
/// new. The first pieces are the folds themselves, in the order of their edges, and any after them belong to earlier
/// folds that made room for these, and already carry their names.
pub(crate) struct Folded {
    pub cuts: Vec<Body>,
    pub folds: Vec<Piece>,
    pub others: Vec<Piece>,
}

/// Works out one feature's folds on edges `list` of a part, one of `asked` for each. `rule(i, met)` says how the corner
/// is made between fold `i` and another: another of these, or an earlier one by a face of its bend.
#[allow(clippy::too_many_arguments)]
pub(crate) fn folds(
    body: &Body,
    list: &[usize],
    asked: &[EdgeFold],
    flip: bool,
    rule: &dyn Fn(usize, std::result::Result<usize, usize>) -> Result<CornerRule>,
    clear: f64,
    what: &str,
    tag: u32,
) -> Result<Folded> {
    let uses = body.edge_uses();
    let t = asked[0].fold.thickness;
    let seats: Vec<Seat> = list.iter().map(|&e| seat(body, &uses, e, t, flip, what)).collect::<Result<_>>()?;
    let size_of = body.aabb().diagonal().max(1.0);
    let mut out = Folded { cuts: Vec::new(), folds: Vec::new(), others: Vec::new() };
    // Where each fold's span ends, before any corner has its say. Left is the far end along the fold's own z.
    let mut ends: Vec<[End; 2]> = Vec::with_capacity(seats.len());
    for (s, asked) in seats.iter().zip(asked) {
        let (left, right) = asked.span.insets(s.len, &s.where_)?;
        let along_z = s.out.cross(s.up).dot(s.along) > 0.0;
        let (first, last) = if along_z { (right, left) } else { (left, right) };
        ends.push([first, last].map(|stop| End { stop, reach: None, beside: stop > 0.0 }));
    }
    // The room a fold that stays clear of a corner has to leave the one round it: what that takes of the wall, or reaches
    // over it, and the relief beside its own bend.
    let room = |i: usize, end: usize, ends: &[[End; 2]], other: &Fold| -> Result<()> {
        let needs = (-other.start).max(-other.least_x() + if other.least_x() < other.start - 1e-9 { clear } else { 0.0 });
        let gap = asked[i].relief.width.max(clear);
        if ends[i][end].stop < needs + gap - 1e-9 {
            return Err(Error::InvalidInput(format!(
                "the {} at {} stops {:.4} short of a corner it shares with another fold, which takes {needs:.4} there, and its relief needs {gap:.4} more: start it at the corner, or stay {:.4} clear of it",
                what.trim_start_matches("a "),
                seats[i].where_,
                ends[i][end].stop,
                needs + gap
            )));
        }
        Ok(())
    };
    for i in 0..seats.len() {
        for end in 0..2 {
            let v = seats[i].v[end];
            let other = (0..seats.len()).find(|&j| j != i && seats[j].v.contains(&v));
            if let Some(j) = other {
                let j_end = usize::from(seats[j].v[1] == v);
                if ends[i][end].beside {
                    room(i, end, &ends, &asked[j].fold)?;
                } else if ends[j][j_end].beside {
                    // It has the corner to itself.
                } else if i < j {
                    let made = meet((&seats[i], &asked[i].fold), (&seats[j], &asked[j].fold), v, &rule(i, Ok(j))?, tag)?;
                    // Settled for both, and not looked at again: a fold's end meets one other.
                    ends[i][end] = made.ends[0];
                    ends[j][j_end] = made.ends[1];
                    out.cuts.extend(made.relief);
                }
                continue;
            }
            let Some(met) = met_at_or_clear(body, &uses, &seats[i], v, t, ends[i][end].beside)? else { continue };
            if ends[i][end].beside {
                room(i, end, &ends, &met.fold)?;
                continue;
            }
            let made = meet((&seats[i], &asked[i].fold), (&met.seat, &met.fold), v, &rule(i, Err(met.bend))?, tag)?;
            ends[i][end] = made.ends[0];
            out.cuts.extend(made.relief);
            // The earlier fold gives way as far as it would have stopped short, had both been made together.
            let give = made.ends[1];
            if give.stop > 1e-9 {
                let mut cut = extrude(&met.fold.profile(), &met.seat.frame(0.0, give.stop), give.stop, tag)?;
                let (had, there) = (mass_properties(&cut).volume, mass_properties(&intersect(body, &cut)?).volume);
                if (had - there).abs() > 1e-7 * had.max(1.0) {
                    return Err(Error::InvalidInput(format!(
                        "the fold already at the corner at {} has something cut into it where it has to make room for this one",
                        met.seat.where_
                    )));
                }
                // Its new end is still its own.
                cut.faces.iter_mut().for_each(|f| f.tag = met.end);
                out.cuts.push(cut);
            }
            if let Some(reach) = give.reach {
                let mut piece = wall_piece(&met.seat, &met.fold, reach, give.stop, tag)?;
                // Its sides go on from the earlier fold's, whose names win where they meet, and its end is that one's too. Its
                // underside, over the hole the bends leave, is this feature's.
                piece.faces.iter_mut().filter(|f| f.tag.slot < SLOT_SEG_BASE).for_each(|f| f.tag = met.end);
                out.others.push(Piece { body: piece, contact: t * met.fold.wall });
            }
        }
    }
    for (i, s) in seats.iter().enumerate() {
        let fold = &asked[i].fold;
        let ends = ends[i];
        let (from, to) = (ends[0].stop, s.len - ends[1].stop);
        if to - from <= 1e-9 * size_of {
            return Err(Error::InvalidInput(format!(
                "the edge at {} is too short for {what} that has to stop {:.4} and {:.4} short of its ends",
                s.where_, ends[0].stop, ends[1].stop
            )));
        }
        let mut piece = extrude(&fold.profile(), &s.frame(from, to), to - from, tag)?;
        if let Some(reach) = ends[0].reach {
            piece = union(&piece, &wall_piece(s, fold, reach, from, tag)?)?;
        }
        if let Some(reach) = ends[1].reach {
            piece = union(&piece, &wall_piece(s, fold, to, s.len - reach, tag)?)?;
        }
        // It touches the wall where its bend starts, and folded shut, all along itself too.
        let shut = if fold.radius == 0.0 { fold.wall } else { 0.0 };
        out.folds.push(Piece { body: piece, contact: (t + shut) * (to - from) });
        out.cuts.extend(room_for(s, asked[i], [from, s.len - to], ends, tag)?);
        // At an end of the edge where nothing else is folded, the wall may go on past it, and would stand against the end of
        // the bend.
        for end in 0..2 {
            if ends[end].stop > 0.0 || ends[end].beside {
                continue;
            }
            let wall = uses[list[i]].iter().map(|u| u.0).find(|&f| f != s.side).expect("an edge is between two faces");
            let lp = body.faces[wall].loops.iter().find(|l| l.iter().any(|c| c.edge == list[i])).expect("the edge is on it");
            let at = lp.iter().position(|c| c.edge == list[i]).expect("found in it");
            let last = body.end_vertex(lp[at]) == s.v[end];
            let next = lp[(at + if last { 1 } else { lp.len() - 1 }) % lp.len()];
            let (corner, fwd) = if end == 0 { (s.inner, -s.along) } else { (s.inner + s.along * s.len, s.along) };
            let Some(past) = Past::of(body, &next, body.vertices[s.v[end]], fwd, -s.out) else { continue };
            let deep = -fold.start;
            if past.into >= 0.0 && deep <= 1e-9 {
                continue;
            }
            // Laid flat, the fold lies beside whatever goes out past the edge, as far as it's long.
            let long = fold.angle * (fold.radius + t) + fold.wall;
            let far = (deep + past.out()).min(long.max(deep));
            let left = past.left(deep);
            let Relief { kind, width, depth } = asked[i].relief;
            let size = if left <= width { (left, 0.0, false) } else { (width, depth, kind == ReliefKind::Obround) };
            out.cuts.push(relief_beside((corner - s.out * deep, fwd, s.out), -s.up, t, far, size, tag)?);
        }
    }
    Ok(out)
}

/// What an edge's end meets, or None with a fold that stays clear of whatever is there, when that's no plain fold.
fn met_at_or_clear(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], s: &Seat, v: usize, t: f64, clear: bool) -> Result<Option<Met>> {
    match met_at(body, uses, s, s.side, v, t) {
        Err(_) if clear => Ok(None),
        other => other,
    }
}

/// What's cut out of the wall for a fold: the strip its bend takes, all along the edge or as far as the fold goes where
/// the wall runs on beside it, and there a relief.
fn room_for(s: &Seat, asked: EdgeFold, stops: [f64; 2], ends: [End; 2], tag: u32) -> Result<Option<Body>> {
    let (start, relief, t) = (asked.fold.start, asked.relief, asked.fold.thickness);
    let margin = 0.1 * t;
    let notched = [ends[0].beside, ends[1].beside];
    let deep = start - relief.depth;
    // A tear beside a bend that starts at the edge cuts nothing.
    let notch = deep < -1e-9;
    if start > -1e-12 && !(notch && (notched[0] || notched[1])) {
        return Ok(None);
    }
    // Across the edge x, out of the wall, and along it y, from its first vertex.
    let y0 = if notched[0] { stops[0] } else { 0.0 };
    let y1 = if notched[1] { s.len - stops[1] } else { s.len };
    let mut path;
    let far = |stop: f64| (stop - relief.width).max(0.0);
    // The end of a relief, from its outer side to the fold's or the other way.
    let bottom = |path: PathBuilder, from: f64, to: f64| -> PathBuilder {
        if relief.kind == ReliefKind::Obround {
            let c = (from + to) / 2.0;
            let straight = deep + relief.width / 2.0;
            path.line_to(v2(straight, from)).arc_to(v2(straight, to), v2(straight, c), true)
        } else {
            let path = if path.cursor().dist(v2(deep, from)) > 1e-9 { path.line_to(v2(deep, from)) } else { path };
            path.line_to(v2(deep, to))
        }
    };
    if notch && relief.kind == ReliefKind::Obround {
        if let Some(end) = (0..2).find(|&i| notched[i] && stops[i] < relief.width - 1e-9) {
            return Err(Error::InvalidInput(format!(
                "the fold on the edge at {} stops {:.4} from its end, which leaves no room for an obround relief {:.4} wide beside it",
                s.where_, stops[end], relief.width
            )));
        }
    }
    if notched[1] && notch {
        let end = s.len - far(stops[1]);
        path = bottom(PathBuilder::new(v2(margin, end)), end, y1);
    } else {
        path = PathBuilder::new(v2(margin, y1));
    }
    // A tear is no deeper than the bend's start, so it has no step there.
    let step = |path: PathBuilder, p: Vec2| if path.cursor().dist(p) > 1e-9 { path.line_to(p) } else { path };
    path = step(path, v2(start, y1));
    path = path.line_to(v2(start, y0));
    if notched[0] && notch {
        let end = far(stops[0]);
        path = bottom(path, y0, end).line_to(v2(margin, end));
    } else {
        path = path.line_to(v2(margin, y0));
    }
    let profile = Profile::new(path.close());
    profile.validate()?;
    // Down through the wall from a little over the side it bends toward.
    let y = s.along;
    let z = s.out.cross(y);
    let origin = s.inner + if z.dot(s.up) > 0.0 { -s.up * (t + margin) } else { s.up * margin };
    Ok(Some(extrude(&profile, &Frame { origin, x: s.out, y, z }, t + 2.0 * margin, tag)?))
}

/// How a wall's outline goes on past the end of one of its straight edges.
pub(crate) struct Past {
    /// The way it goes and how far, or for a curve only the way: along the edge past its end, and into the wall.
    pub on: f64,
    pub into: f64,
    pub straight: bool,
}

impl Past {
    /// Past the end `from` of edge `i` of an outline, where the next edge is `next`, with `fwd` the way past the end and
    /// `inward` into the wall. None if none of the wall is past the end, beside the edge's own strip.
    pub(crate) fn of(body: &Body, next: &Coedge, from: Vec3, fwd: Vec3, inward: Vec3) -> Option<Past> {
        let edge = &body.edges[next.edge];
        let straight = matches!(edge.curve, Curve::Line { .. });
        let (a, b) = (body.vertices[edge.v0], body.vertices[edge.v1]);
        let at_first = a.dist(from) <= b.dist(from);
        let v = if straight {
            if at_first { b - from } else { a - from }
        } else {
            let step = 1e-4 * (edge.t1 - edge.t0);
            edge.curve.eval(if at_first { edge.t0 + step } else { edge.t1 - step }) - from
        };
        let small = if straight { 1e-9 } else { 1e-3 } * v.norm();
        let snap = |x: f64| if x.abs() <= small { 0.0 } else { x };
        let (on, into) = (snap(v.dot(fwd)), snap(v.dot(inward)));
        (into < 0.0 || on > 0.0).then_some(Past { on, into, straight })
    }

    /// How far past the end the wall goes, within `deep` of the edge's line.
    pub(crate) fn left(&self, deep: f64) -> f64 {
        if self.straight && self.into > 0.0 {
            self.on * (deep / self.into).min(1.0)
        } else {
            f64::MAX
        }
    }

    /// How far out from the edge's line it goes, where the corner turns in.
    pub(crate) fn out(&self) -> f64 {
        if self.straight { (-self.into).max(0.0) } else { 0.0 }
    }
}

/// What a relief beside a bend's end takes out of a sheet, through it and a little over. `at` is where the bend starts, at
/// its end on one of the sheet's faces, the way along the bend past that, and the way out of the wall; `into` is the way
/// into the sheet from that face. It reaches `far` out of the wall, and is `size` wide, deep into the wall, and round or not.
pub(crate) fn relief_beside(at: (Vec3, Vec3, Vec3), into: Vec3, t: f64, far: f64, size: (f64, f64, bool), tag: u32) -> Result<Body> {
    let ((end, along, out), (width, depth, round)) = (at, size);
    let margin = 0.1 * t;
    let path = PathBuilder::new(v2(far + margin, width)).line_to(v2(-depth + if round { width / 2.0 } else { 0.0 }, width));
    let path = if round {
        path.arc_to(v2(width / 2.0 - depth, 0.0), v2(width / 2.0 - depth, width / 2.0), true)
    } else {
        path.line_to(v2(-depth, 0.0))
    };
    let wire = path.line_to(v2(far + margin, 0.0)).close();
    let z = out.cross(along);
    let origin = if z.dot(into) > 0.0 { end - into * margin } else { end + into * (t + margin) };
    extrude(&Profile::new(wire), &Frame { origin, x: out, y: along, z }, t + 2.0 * margin, tag)
}

/// The end of a wall at edge `e`, between one of its faces and its side: the way out of the wall, and the way out of that
/// face.
pub(crate) fn wall_end(body: &Body, e: usize, t: f64, what: &str) -> Result<(Vec3, Vec3)> {
    seat(body, &body.edge_uses(), e, t, false, what).map(|s| (s.out, s.up))
}

/// Puts folds on a part: takes away what each needs taken away, then adds them, and makes sure none runs into the part or
/// into another.
pub(crate) fn add_folds(body: &Body, made: &Folded, what: &str) -> Result<Body> {
    let mut out = body.clone();
    let pieces = body.solids().len();
    for cut in &made.cuts {
        out = subtract(&out, cut)?;
    }
    for piece in made.others.iter().chain(&made.folds) {
        out = add_new(&out, piece, what)?;
    }
    if out.solids().len() > pieces {
        return Err(Error::InvalidInput(format!("making room for the {what} cuts the part in two, so it doesn't fit there")));
    }
    Ok(out)
}

/// A part with a piece put on it, all of which has to be new.
pub(crate) fn add_new(body: &Body, piece: &Piece, what: &str) -> Result<Body> {
    let Piece { body: piece, contact } = piece;
    let (was, new) = (mass_properties(body), mass_properties(piece));
    let (before, added) = (was.volume, new.volume);
    let next = union(body, piece)?;
    let now = mass_properties(&next);
    let after = now.volume;
    if (after - (before + added)).abs() > 1e-7 * (before + added).abs().max(1.0) {
        let b = piece.aabb();
        return Err(Error::InvalidInput(format!(
            "the {what} around {} runs into the part: {:.4} of it is where the part already is",
            at3(b.min.lerp(b.max, 0.5)),
            before + added - after
        )));
    }
    let touching = (was.area + new.area - now.area) / 2.0;
    if touching > contact + 1e-6 * now.area.max(1.0) {
        let b = piece.aabb();
        return Err(Error::InvalidInput(format!(
            "the {what} around {} lies against the part along {:.4} more than where it's joined on, which would run them together: leave a gap, such as with a \"span\" that stays clear of it",
            at3(b.min.lerp(b.max, 0.5)),
            touching - contact
        )));
    }
    Ok(next)
}

/// Which way into the sheet a part's walls on the plane z = 0 of `frame` go: +1 along its z, -1 against it, or None if
/// no wall of the part is on that plane.
pub(crate) fn wall_on(body: &Body, frame: &Frame, what: &str) -> Result<Option<f64>> {
    let tol = 1e-7 * body.aabb().diagonal().max(1.0);
    let mut way = None;
    for f in &body.faces {
        let Surface::Plane(pl) = f.surface else { continue };
        if pl.z.cross(frame.z).norm() > 1e-9 || (pl.origin - frame.origin).dot(frame.z).abs() > tol {
            continue;
        }
        let w = if f.outward_normal(pl.origin).dot(frame.z) > 0.0 { -1.0 } else { 1.0 };
        match way {
            None => way = Some(w),
            Some(was) if was != w => {
                return Err(Error::InvalidInput(format!(
                    "the part has walls on both sides of the sketch's plane, so which one {what} goes with isn't clear"
                )))
            }
            Some(_) => {}
        }
    }
    Ok(way)
}

/// The ends of the bends on the wall whose face is on the plane z = 0 of `frame`, with the sheet `way` along its z: each a
/// point on that plane where the bend starts, the way along the bend's edge past it, and the way out of the wall.
fn bend_ends(body: &Body, frame: &Frame, way: f64, t: f64) -> Vec<(Vec3, Vec3, Vec3)> {
    let tol = 1e-7 * body.aabb().diagonal().max(1.0);
    let uses = body.edge_uses();
    let mut out: Vec<(Vec3, Vec3, Vec3)> = Vec::new();
    for (e, edge) in body.edges.iter().enumerate() {
        let [(f, _, _, reversed), (g, _, _, other)] = uses[e].as_slice() else { continue };
        let (f, reversed, g) = match (&body.faces[*f].surface, &body.faces[*g].surface) {
            (Surface::Plane(_), Surface::Cylinder { .. }) => (*f, *reversed, *g),
            (Surface::Cylinder { .. }, Surface::Plane(_)) => (*g, *other, *f),
            _ => continue,
        };
        let m = edge.eval_mid();
        let n = body.faces[f].outward_normal(m);
        // Either face of the wall: the one on the sketch's plane, or the one across the sheet from it.
        let height = (m - frame.origin).dot(frame.z);
        let on = (height.abs() <= tol && n.dot(frame.z) * way < -1.0 + 1e-9) || ((height - way * t).abs() <= tol && n.dot(frame.z) * way > 1.0 - 1e-9);
        if !on || !matches!(edge.curve, Curve::Line { .. }) || n.dot(body.faces[g].outward_normal(m)) < 1.0 - 1e-9 {
            continue;
        }
        let (a, b) = (body.vertices[edge.v0], body.vertices[edge.v1]);
        let along = (b - a).normalized();
        let outward = if reversed { n.cross(along) } else { along.cross(n) };
        let down = |p: Vec3| p - frame.z * height;
        for (p, d) in [(down(a), -along), (down(b), along)] {
            if !out.iter().any(|q| q.0.dist(p) <= tol && q.1.dot(d) > 0.0) {
                out.push((p, d, outward));
            }
        }
    }
    out
}

/// A tab: region `profile`, drawn on the plane of one of a part's walls, the sheet's thickness through, joined to the
/// part. Where it overlaps the part, that has to be flat wall, square through the sheet. None if no wall of the part is
/// on the sketch's plane, or the tab doesn't reach the part. `name` names its faces.
///
/// Where it comes up beside the end of a bend on that wall, `relief` is cut between them, as wide as it says, from as deep
/// as it says into the wall past the bend's start and all the way out along the tab. Without one, a tab that touches a
/// bend's end is refused.
pub(crate) fn tab(body: &Body, profile: &Profile, frame: &Frame, t: f64, relief: Option<Relief>, tag: u32, name: &dyn Fn(Body) -> Body) -> Result<Option<Body>> {
    let Some(way) = wall_on(body, frame, "a tab")? else { return Ok(None) };
    let slab = name(extrude(profile, frame, way * t, tag)?);
    let mut reliefs = Vec::new();
    for (end, along, out) in bend_ends(body, frame, way, t) {
        let far = slab.vertices.iter().map(|p| (*p - end).dot(out)).fold(f64::MIN, f64::max);
        if far <= 1e-9 {
            continue;
        }
        let beside = |width: f64, depth: f64, round: bool| relief_beside((end, along, out), frame.z * way, t, far, (width, depth, round), tag);
        let touches = |tool: &Body| -> Result<bool> { Ok(mass_properties(&intersect(&slab, tool)?).volume > 1e-9 * t * t * t) };
        match relief {
            Some(relief) => {
                let tool = beside(relief.width, 0.0, false)?;
                if touches(&tool)? {
                    reliefs.push(beside(relief.width, relief.depth, relief.kind == ReliefKind::Obround)?);
                }
            }
            None => {
                if touches(&beside(1e-3 * t, 0.0, false)?)? {
                    return Err(Error::InvalidInput(format!(
                        "the tab runs up against the end of a bend at {}, with nothing between them to let it bend: give the tab a \"relief\", or draw it clear of the bend",
                        at3(end)
                    )));
                }
            }
        }
    }
    let overlap = intersect(body, &slab)?;
    if let Some(middle) = not_square(&overlap, frame) {
        return Err(Error::InvalidInput(format!(
            "the tab runs into something around {} that isn't flat wall square through the sheet, such as a bend: a tab only joins walls in its own plane",
            at3(middle)
        )));
    }
    let mut joined = union(body, &slab)?;
    for tool in &reliefs {
        joined = subtract(&joined, tool)?;
    }
    if joined.solids().len() > body.solids().len() {
        return Ok(None);
    }
    let (before, after) = (mass_properties(body).volume, mass_properties(&joined).volume);
    if reliefs.is_empty() && after - before <= 1e-9 * before.max(1.0) {
        return Err(Error::InvalidInput("the tab is all where the part already is, so it adds nothing".into()));
    }
    Ok(Some(joined))
}

/// About where a piece of sheet has a face that's neither level with the plane z = 0 of `frame` nor square to it, if it
/// has one.
pub(crate) fn not_square(piece: &Body, frame: &Frame) -> Option<Vec3> {
    let f = piece.faces.iter().find(|f| match &f.surface {
        Surface::Plane(pl) => pl.z.cross(frame.z).norm() >= 1e-9 && pl.z.dot(frame.z).abs() >= 1e-9,
        Surface::Cylinder { frame: axis, .. } => axis.z.cross(frame.z).norm() >= 1e-9,
        _ => true,
    })?;
    let corners: Vec<Vec3> = f.loops.iter().flatten().map(|c| piece.vertices[piece.start_vertex(*c)]).collect();
    Some(corners.iter().fold(v3(0.0, 0.0, 0.0), |s, p| s + *p) * (1.0 / corners.len().max(1) as f64))
}

/// Where a bend along a line goes, against the line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BendPosition {
    /// The bend's strip in the flat is centred on the line.
    Center,
    /// The bend starts at the line, on the side that moves.
    Start,
}

impl BendPosition {
    pub fn word(self) -> &'static str {
        match self {
            BendPosition::Center => "center",
            BendPosition::Start => "start",
        }
    }

    pub fn from_word(word: &str) -> Option<BendPosition> {
        match word {
            "center" => Some(BendPosition::Center),
            "start" => Some(BendPosition::Start),
            _ => None,
        }
    }
}

/// How a part is bent along a line drawn on one of its walls.
#[derive(Clone, Copy, Debug)]
pub(crate) struct LineBend {
    pub angle: f64,
    pub radius: f64,
    pub thickness: f64,
    pub k_factor: f64,
    pub position: BendPosition,
    /// Bend away from the side the sketch's normal points to, rather than toward it.
    pub flip: bool,
    /// The part on the line's right moves, rather than the part on its left, seen from along the sketch's normal.
    pub right: bool,
}

/// A part bent along the line from `a` to `b` in `frame`, which has to be on the plane of one of its walls and go right
/// across it. The strip of wall the bend's neutral line takes in the flat becomes the bend, and what's past it on the
/// side that moves turns about the bend's axis, so the part's flat pattern stays as it was. None if no wall of the part
/// is on the sketch's plane.
pub(crate) fn bend_along(body: &Body, frame: &Frame, a: Vec2, b: Vec2, size: &LineBend, tag: u32) -> Result<Option<Body>> {
    let (t, r, angle) = (size.thickness, size.radius, size.angle);
    if !(angle > 1e-9 && angle < PI - 1e-9) {
        return Err(Error::InvalidInput(format!("a bend turns by more than 0 and less than 180 degrees, not {:.4}", angle.to_degrees())));
    }
    if !(r >= MIN_FEATURE) {
        return Err(Error::InvalidInput(format!("a bend radius has to be more than 0, not {r}")));
    }
    let Some(way) = wall_on(body, frame, "a bend")? else { return Ok(None) };
    let (pa, pb) = (frame.to_world(v3(a.x, a.y, 0.0)), frame.to_world(v3(b.x, b.y, 0.0)));
    let len = pa.dist(pb);
    if len <= MIN_FEATURE {
        return Err(Error::InvalidInput("the line to bend along has no length".into()));
    }
    let dir = (pb - pa).normalized();
    let left = frame.z.cross(dir);
    // x toward the side that moves, y toward the side it bends to, with the wall from y = -t to 0.
    let x = if size.right { -left } else { left };
    let up = if size.flip { -frame.z } else { frame.z };
    let into = frame.z * way;
    let inner = if up.dot(into) > 0.0 { pa + into * t } else { pa };
    let z = x.cross(up);
    let origin = if z.dot(dir) > 0.0 { inner } else { inner + dir * len };
    let bf = Frame { origin, x, y: up, z };
    let neutral = angle * (r + size.k_factor * t);
    let x1 = match size.position {
        BendPosition::Center => -neutral / 2.0,
        BendPosition::Start => 0.0,
    };
    let where_ = at3(pa.lerp(pb, 0.5));
    // The strip that becomes the bend, through the wall and a little either side of it.
    let margin = 0.1 * t;
    let strip = box_solid(&Frame { origin: bf.to_world(v3(x1, -t - margin, 0.0)), ..bf }, neutral, t + 2.0 * margin, len, tag)?;
    let flat = intersect(body, &strip)?;
    let span = flat.vertices.iter().map(|p| bf.to_local(*p).z).fold((f64::MAX, f64::MIN), |(lo, hi), z| (lo.min(z), hi.max(z)));
    let width = span.1 - span.0;
    let plain = !flat.faces.is_empty()
        && flat.solids().len() == 1
        && width > MIN_FEATURE
        && (mass_properties(&flat).volume - neutral * t * width).abs() <= 1e-7 * (neutral * t * width).max(1.0);
    if !plain {
        return Err(Error::InvalidInput(format!(
            "along the line at {where_}, the strip that becomes the bend, {neutral:.4} wide, has to be plain flat wall right across, with nothing cut into it or standing on it"
        )));
    }
    // What's left either side.
    let rest = subtract(body, &strip)?;
    let tol = 1e-7 * body.aabb().diagonal().max(1.0);
    let cut_at = |piece: &Body, at: f64, facing: f64| {
        piece.faces.iter().any(|f| match f.surface {
            Surface::Plane(pl) => f.outward_normal(pl.origin).dot(x) * facing > 1.0 - 1e-9 && (bf.to_local(pl.origin).x - at).abs() <= tol,
            _ => false,
        })
    };
    let (mut stay, mut moving) = (Vec::new(), Vec::new());
    for piece in rest.solids() {
        match (cut_at(&piece, x1, 1.0), cut_at(&piece, x1 + neutral, -1.0)) {
            (true, false) => stay.push(piece),
            (false, true) => moving.push(piece),
            _ => {
                return Err(Error::InvalidInput(format!(
                    "the line at {where_} doesn't cut the part in two: it has to go right across the wall, with nothing of the part coming round to the other side of it"
                )))
            }
        }
    }
    if stay.is_empty() || moving.is_empty() {
        return Err(Error::InvalidInput(format!("the line at {where_} doesn't go right across the wall, so it can't bend along it")));
    }
    let fold = Fold { start: x1, radius: r, angle, wall: 0.0, thickness: t };
    let bend = extrude(&fold.profile(), &Frame { origin: bf.to_world(v3(0.0, 0.0, span.0)), ..bf }, width, tag)?;
    // Back by the strip, then round the bend's axis.
    let motion = Frame::rotation(bf.to_world(v3(x1, r, 0.0)), z, angle).compose(&Frame::translation(-x * neutral));
    let mut volume = mass_properties(&bend).volume;
    let mut out = bend;
    for piece in &stay {
        volume += mass_properties(piece).volume;
        out = union(&out, piece)?;
    }
    for piece in &moving {
        let moved = piece.transformed(&motion);
        volume += mass_properties(&moved).volume;
        out = union(&out, &moved)?;
    }
    let got = mass_properties(&out).volume;
    if (got - volume).abs() > 1e-7 * volume.max(1.0) {
        return Err(Error::InvalidInput(format!(
            "bent along the line at {where_}, the side that moves runs into the rest of the part: {:.4} of it overlaps",
            volume - got
        )));
    }
    Ok(Some(out))
}
