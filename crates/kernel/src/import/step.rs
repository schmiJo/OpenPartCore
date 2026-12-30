//! Reads solids from a STEP file: planes, cylinders, cones, spheres and tori, and curves swept along a
//! line or around an axis. Any other surface refuses the whole file, naming the surface and how many faces
//! use it, so the result is never a solid with faces missing.
//!
//! The file's topology isn't what this kernel uses. In a file, a full cylinder is usually one face with a
//! seam, whose circles are edges that start and end at one vertex. Here an edge has two different ends, and
//! a curved face stays within half a turn. So closed edges are cut in two, seams are dropped, and wide faces
//! are cut along walls through their axis. Each piece keeps a name from the face it came from.
//!
//! Positions in a file are only as good as what wrote them, and this kernel's tolerance may be tighter. So
//! each vertex is moved onto the surfaces around it, which refuses a file that's too far off. Straight edges
//! are rebuilt between their vertices, and a B-spline edge lying between two surfaces is resampled onto
//! both, as an intersection curve here would be.

use crate::boolean::simplify::within_half_turn;
use crate::boolean::ssi::sampled_from_points;
use crate::boolean::trace::{trace_faces, FaceChart};
use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::math::*;
use crate::patch::{cut_lines, Patch};
use crate::spline::{Hom, PlaneCurve, Spline};
use crate::surface::Surface;
use crate::topo::{Body, Coedge, Edge, FaceTag};
use crate::validate::validate;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

// ----- The file's syntax -----

#[derive(Clone, Debug, PartialEq)]
enum Val {
    Ref(usize),
    Num(f64),
    Str(String),
    Enum(String),
    List(Vec<Val>),
    /// `$` or `*`.
    Empty,
    /// A typed value such as `LENGTH_MEASURE(1.E-7)`.
    Typed(String, Vec<Val>),
}

/// One instance: its type names and their arguments. Most have one, and a complex instance has several.
type Instance = Vec<(String, Vec<Val>)>;

fn bad(why: impl Into<String>) -> Error {
    Error::InvalidInput(format!("this STEP file can't be read: {}", why.into()))
}

struct Scan<'a> {
    text: &'a [u8],
    at: usize,
}

impl Scan<'_> {
    fn skip(&mut self) {
        loop {
            while self.at < self.text.len() && self.text[self.at].is_ascii_whitespace() {
                self.at += 1;
            }
            if self.text[self.at..].starts_with(b"/*") {
                match self.text[self.at..].windows(2).position(|w| w == b"*/") {
                    Some(end) => self.at += end + 2,
                    None => self.at = self.text.len(),
                }
            } else {
                return;
            }
        }
    }

    fn peek(&mut self) -> Option<u8> {
        self.skip();
        self.text.get(self.at).copied()
    }

    fn eat(&mut self, c: u8) -> Result<()> {
        if self.peek() == Some(c) {
            self.at += 1;
            Ok(())
        } else {
            Err(bad(format!("expected '{}' at byte {}", c as char, self.at)))
        }
    }

    fn word(&mut self) -> String {
        self.skip();
        let start = self.at;
        while self.at < self.text.len() && (self.text[self.at].is_ascii_alphanumeric() || self.text[self.at] == b'_' || self.text[self.at] == b'-') {
            self.at += 1;
        }
        String::from_utf8_lossy(&self.text[start..self.at]).into_owned()
    }

    fn arguments(&mut self, depth: usize) -> Result<Vec<Val>> {
        if depth > 64 {
            return Err(bad("lists are nested too deeply"));
        }
        self.eat(b'(')?;
        let mut out = Vec::new();
        if self.peek() == Some(b')') {
            self.at += 1;
            return Ok(out);
        }
        loop {
            out.push(self.value(depth + 1)?);
            match self.peek() {
                Some(b',') => self.at += 1,
                Some(b')') => {
                    self.at += 1;
                    return Ok(out);
                }
                _ => return Err(bad(format!("expected ',' or ')' at byte {}", self.at))),
            }
        }
    }

    fn value(&mut self, depth: usize) -> Result<Val> {
        match self.peek().ok_or_else(|| bad("it ends in the middle of a value"))? {
            b'#' => {
                self.at += 1;
                let n = self.word();
                n.parse().map(Val::Ref).map_err(|_| bad(format!("\"#{n}\" isn't a reference")))
            }
            b'$' | b'*' => {
                self.at += 1;
                Ok(Val::Empty)
            }
            b'\'' => {
                self.at += 1;
                let mut s = Vec::new();
                loop {
                    let c = *self.text.get(self.at).ok_or_else(|| bad("a string never ends"))?;
                    self.at += 1;
                    if c == b'\'' {
                        if self.text.get(self.at) == Some(&b'\'') {
                            self.at += 1;
                        } else {
                            return Ok(Val::Str(decoded(&s)));
                        }
                    }
                    s.push(c);
                }
            }
            b'.' => {
                self.at += 1;
                let w = self.word();
                self.eat(b'.')?;
                Ok(Val::Enum(w))
            }
            b'(' => Ok(Val::List(self.arguments(depth)?)),
            c if c == b'-' || c == b'+' || c.is_ascii_digit() => {
                let start = self.at;
                while self.at < self.text.len() && matches!(self.text[self.at], b'0'..=b'9' | b'+' | b'-' | b'.' | b'E' | b'e') {
                    self.at += 1;
                }
                let t = std::str::from_utf8(&self.text[start..self.at]).unwrap_or("");
                t.parse().map(Val::Num).map_err(|_| bad(format!("\"{t}\" isn't a number")))
            }
            c if c.is_ascii_alphabetic() => {
                let name = self.word();
                Ok(Val::Typed(name, self.arguments(depth)?))
            }
            c => Err(bad(format!("unexpected '{}' at byte {}", c as char, self.at))),
        }
    }
}

/// A string as the file writes it, with its escapes for what isn't plain ASCII: `\X\E4` for one character of Latin-1,
/// `\X2\00E4\X0\` for any of UCS-2 and `\X4\` for UCS-4, `\S\d` for one above 127, and `\\` for a backslash. A writer
/// that puts UTF-8 in as it is gets that.
fn decoded(raw: &[u8]) -> String {
    if !raw.contains(&b'\\') {
        return String::from_utf8_lossy(raw).into_owned();
    }
    let hex = |b: &[u8]| std::str::from_utf8(b).ok().and_then(|t| u32::from_str_radix(t, 16).ok());
    let mut out: Vec<u8> = Vec::with_capacity(raw.len());
    let push = |out: &mut Vec<u8>, c: Option<char>| {
        let mut buf = [0u8; 4];
        out.extend_from_slice(c.unwrap_or('\u{FFFD}').encode_utf8(&mut buf).as_bytes());
    };
    let mut i = 0;
    while i < raw.len() {
        let rest = &raw[i..];
        if rest.starts_with(b"\\\\") {
            out.push(b'\\');
            i += 2;
        } else if rest.starts_with(b"\\X\\") && rest.len() >= 5 {
            push(&mut out, hex(&rest[3..5]).and_then(char::from_u32));
            i += 5;
        } else if rest.starts_with(b"\\X2\\") || rest.starts_with(b"\\X4\\") {
            let width = if rest[2] == b'2' { 4 } else { 8 };
            let end = rest[4..].windows(4).position(|w| w == b"\\X0\\").map_or(rest.len(), |k| k + 4);
            let digits = &rest[4..end];
            let units: Vec<u32> = digits.chunks(width).filter_map(hex).collect();
            if width == 4 {
                let utf16: Vec<u16> = units.iter().map(|&u| u as u16).collect();
                for c in char::decode_utf16(utf16) {
                    push(&mut out, c.ok());
                }
            } else {
                for u in units {
                    push(&mut out, char::from_u32(u));
                }
            }
            i += (end + 4).min(rest.len());
        } else if rest.starts_with(b"\\S\\") && rest.len() >= 4 {
            push(&mut out, char::from_u32(rest[3] as u32 + 128));
            i += 4;
        } else if rest.len() >= 4 && rest[0] == b'\\' && rest[1] == b'P' && rest[3] == b'\\' {
            // Which part of ISO 8859 the \S\ escapes after it are in. Only part 1, Latin-1, is read.
            i += 4;
        } else {
            out.push(raw[i]);
            i += 1;
        }
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// A file's instances. Letting go of those of a file of a hundred megabytes takes a quarter of a second, which another
/// thread does, so that nobody waits for it.
#[derive(Default)]
struct Items(BTreeMap<usize, Instance>);

impl std::ops::Deref for Items {
    type Target = BTreeMap<usize, Instance>;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

impl Drop for Items {
    fn drop(&mut self) {
        // With only a few it's not worth a thread. If there's none to be had, they go here.
        if self.0.len() > 20_000 {
            let all = std::mem::take(&mut self.0);
            let _ = std::thread::Builder::new().spawn(move || drop(all));
        }
    }
}

fn parse(text: &str) -> Result<Items> {
    let data = text.find("DATA;").ok_or_else(|| bad("it has no DATA section"))?;
    let mut scan = Scan { text: text.as_bytes(), at: data + 5 };
    let mut out = Items::default();
    loop {
        match scan.peek() {
            Some(b'#') => {
                scan.at += 1;
                let id: usize = scan.word().parse().map_err(|_| bad(format!("a bad instance number at byte {}", scan.at)))?;
                scan.eat(b'=')?;
                let mut parts: Instance = Vec::new();
                if scan.peek() == Some(b'(') {
                    scan.at += 1;
                    while scan.peek() != Some(b')') {
                        let name = scan.word();
                        if name.is_empty() {
                            return Err(bad(format!("a bad complex instance at byte {}", scan.at)));
                        }
                        parts.push((long_name(name), scan.arguments(0)?));
                    }
                    scan.at += 1;
                } else {
                    let name = scan.word();
                    parts.push((long_name(name), scan.arguments(0)?));
                }
                scan.eat(b';')?;
                out.0.insert(id, parts);
                crate::breaking::look();
                crate::progress::report("parsing", scan.at, scan.text.len());
            }
            Some(_) => {
                // ENDSEC, or anything after it.
                return Ok(out);
            }
            None => return Ok(out),
        }
    }
}

// ----- Reading instances -----

/// The long name for an entity's short one. The format allows either, and CATIA V4 for one writes short names.
fn long_name(name: String) -> String {
    const SHORT: &[(&str, &str)] = &[
        ("ABSR", "ADVANCED_BREP_SHAPE_REPRESENTATION"), ("ADVFC", "ADVANCED_FACE"), ("A2PL3D", "AXIS2_PLACEMENT_3D"), ("BSPCR", "B_SPLINE_CURVE"),
        ("BSCWK", "B_SPLINE_CURVE_WITH_KNOTS"), ("BSPSR", "B_SPLINE_SURFACE"), ("BSSWK", "B_SPLINE_SURFACE_WITH_KNOTS"), ("BZRCRV", "BEZIER_CURVE"),
        ("BZRSRF", "BEZIER_SURFACE"), ("BNDCR", "BOUNDARY_CURVE"), ("BNDCRV", "BOUNDED_CURVE"), ("BNDSRF", "BOUNDED_SURFACE"), ("BRWTVD", "BREP_WITH_VOIDS"),
        ("CRTPNT", "CARTESIAN_POINT"), ("CLSSHL", "CLOSED_SHELL"), ("CMPCRV", "COMPOSITE_CURVE"), ("CMCRSG", "COMPOSITE_CURVE_SEGMENT"),
        ("CNCSRF", "CONICAL_SURFACE"), ("CNFCST", "CONNECTED_FACE_SET"), ("CDSR", "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION"), ("CNBSUN", "CONVERSION_BASED_UNIT"),
        ("CRBNSR", "CURVE_BOUNDED_SURFACE"), ("CYLSRF", "CYLINDRICAL_SURFACE"), ("DGTRSR", "DEGENERATE_TOROIDAL_SURFACE"), ("DMNEXP", "DIMENSIONAL_EXPONENTS"),
        ("DRCTN", "DIRECTION"), ("EDGCRV", "EDGE_CURVE"), ("EDGLP", "EDGE_LOOP"), ("ELLPS", "ELLIPSE"), ("FCBND", "FACE_BOUND"), ("FCOTBN", "FACE_OUTER_BOUND"),
        ("FCSRF", "FACE_SURFACE"), ("FCTBR", "FACETED_BREP"), ("FBSR", "FACETED_BREP_SHAPE_REPRESENTATION"), ("GBSSR", "GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION"),
        ("GMCRST", "GEOMETRIC_CURVE_SET"), ("GMRPCN", "GEOMETRIC_REPRESENTATION_CONTEXT"), ("GMTST", "GEOMETRIC_SET"), ("GUAC", "GLOBAL_UNIT_ASSIGNED_CONTEXT"),
        ("HYPRBL", "HYPERBOLA"), ("INTCRV", "INTERSECTION_CURVE"), ("ITDFTR", "ITEM_DEFINED_TRANSFORMATION"), ("LMWU", "LENGTH_MEASURE_WITH_UNIT"),
        ("LNGUNT", "LENGTH_UNIT"), ("MNSLBR", "MANIFOLD_SOLID_BREP"), ("MPPITM", "MAPPED_ITEM"), ("NMDUNT", "NAMED_UNIT"), ("NAUO", "NEXT_ASSEMBLY_USAGE_OCCURRENCE"),
        ("OFFSRF", "OFFSET_SURFACE"), ("OPNSHL", "OPEN_SHELL"), ("ORCLSH", "ORIENTED_CLOSED_SHELL"), ("ORNEDG", "ORIENTED_EDGE"), ("ORNFC", "ORIENTED_FACE"),
        ("PAMWU", "PLANE_ANGLE_MEASURE_WITH_UNIT"), ("PLANUN", "PLANE_ANGLE_UNIT"), ("PLYLN", "POLYLINE"), ("PLYLP", "POLY_LOOP"), ("PRBL", "PARABOLA"),
        ("PRDDFN", "PRODUCT_DEFINITION"), ("PRDFSH", "PRODUCT_DEFINITION_SHAPE"), ("QSUNCR", "QUASI_UNIFORM_CURVE"), ("QSUNSR", "QUASI_UNIFORM_SURFACE"),
        ("RBSC", "RATIONAL_B_SPLINE_CURVE"), ("RBSS", "RATIONAL_B_SPLINE_SURFACE"), ("RCTRSR", "RECTANGULAR_TRIMMED_SURFACE"), ("RPRSNT", "REPRESENTATION"),
        ("RPRCNT", "REPRESENTATION_CONTEXT"), ("RPRMP", "REPRESENTATION_MAP"), ("RPRRLT", "REPRESENTATION_RELATIONSHIP"), ("RRWT", "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION"),
        ("SMCRV", "SEAM_CURVE"), ("SHDFRP", "SHAPE_DEFINITION_REPRESENTATION"), ("SHPRPR", "SHAPE_REPRESENTATION"), ("SHRPRL", "SHAPE_REPRESENTATION_RELATIONSHIP"),
        ("SBSM", "SHELL_BASED_SURFACE_MODEL"), ("SUNT", "SI_UNIT"), ("SLANUN", "SOLID_ANGLE_UNIT"), ("SPHSRF", "SPHERICAL_SURFACE"), ("SRFCRV", "SURFACE_CURVE"),
        ("SOLE", "SURFACE_OF_LINEAR_EXTRUSION"), ("SROFRV", "SURFACE_OF_REVOLUTION"), ("TRDSRF", "TOROIDAL_SURFACE"), ("TRMCRV", "TRIMMED_CURVE"),
        ("UMWU", "UNCERTAINTY_MEASURE_WITH_UNIT"), ("UNFCRV", "UNIFORM_CURVE"), ("UNFSRF", "UNIFORM_SURFACE"), ("VRTLP", "VERTEX_LOOP"), ("VRTPNT", "VERTEX_POINT"),
    ];
    match SHORT.iter().find(|(s, _)| *s == name) {
        Some((_, long)) => (*long).to_string(),
        None => name,
    }
}

struct File {
    items: Items,
    /// Millimetres per file length unit.
    length: f64,
    /// Radians per file angle unit.
    angle: f64,
}

impl File {
    /// How far off the file says its shapes can be, in millimetres: the least it says, where it says it of several.
    fn stated_accuracy(&self) -> Option<f64> {
        let of = |(name, args): &(String, Vec<Val>)| match args.first() {
            Some(Val::Typed(kind, value)) if name == "UNCERTAINTY_MEASURE_WITH_UNIT" && kind.ends_with("LENGTH_MEASURE") => File::number(value.first()).ok(),
            _ => None,
        };
        self.items.values().flatten().filter_map(of).filter(|x| x.is_finite() && *x > 0.0).reduce(f64::min).map(|x| x * self.length)
    }

    fn part(&self, id: usize, name: &str) -> Result<&[Val]> {
        self.items
            .get(&id)
            .and_then(|i| i.iter().find(|(n, _)| n == name))
            .map(|(_, a)| a.as_slice())
            .ok_or_else(|| bad(format!("#{id} should be a {name}")))
    }

    fn name(&self, id: usize) -> &str {
        self.items.get(&id).and_then(|i| i.first()).map_or("nothing", |(n, _)| n.as_str())
    }

    fn has(&self, id: usize, name: &str) -> bool {
        self.items.get(&id).is_some_and(|i| i.iter().any(|(n, _)| n == name))
    }

    fn id(v: Option<&Val>) -> Result<usize> {
        match v {
            Some(Val::Ref(n)) => Ok(*n),
            _ => Err(bad("a reference is missing")),
        }
    }

    fn number(v: Option<&Val>) -> Result<f64> {
        match v {
            Some(Val::Num(n)) => Ok(*n),
            Some(Val::Typed(_, a)) => File::number(a.first()),
            _ => Err(bad("a number is missing")),
        }
    }

    fn truth(v: Option<&Val>) -> Result<bool> {
        match v {
            Some(Val::Enum(e)) if e == "T" => Ok(true),
            Some(Val::Enum(e)) if e == "F" => Ok(false),
            _ => Err(bad("a true-or-false is missing")),
        }
    }

    fn list(v: Option<&Val>) -> Result<&[Val]> {
        match v {
            Some(Val::List(l)) => Ok(l),
            _ => Err(bad("a list is missing")),
        }
    }

    fn numbers(v: Option<&Val>) -> Result<Vec<f64>> {
        File::list(v)?.iter().map(|n| File::number(Some(n))).collect()
    }

    fn point(&self, id: usize) -> Result<Vec3> {
        let c = File::numbers(self.part(id, "CARTESIAN_POINT")?.get(1))?;
        if c.len() != 3 {
            return Err(bad(format!("#{id} isn't a 3D point")));
        }
        Ok(v3(c[0], c[1], c[2]) * self.length)
    }

    fn direction(&self, id: usize) -> Result<Vec3> {
        let c = File::numbers(self.part(id, "DIRECTION")?.get(1))?;
        if c.len() != 3 || !(c[0].hypotenuse(c[1]).hypotenuse(c[2]) > 0.0) {
            return Err(bad(format!("#{id} isn't a 3D direction")));
        }
        Ok(v3(c[0], c[1], c[2]).normalized())
    }

    fn placement(&self, id: usize) -> Result<Frame> {
        let a = self.part(id, "AXIS2_PLACEMENT_3D")?;
        let origin = self.point(File::id(a.get(1))?)?;
        let z = match a.get(2) {
            Some(Val::Ref(d)) => self.direction(*d)?,
            _ => Vec3::Z,
        };
        let x = match a.get(3) {
            Some(Val::Ref(d)) => self.direction(*d)?,
            _ => z.any_perpendicular(),
        };
        Ok(Frame::new(origin, z, x))
    }

    /// Whether this is a B-spline curve of any of the forms STEP has.
    fn is_spline(&self, id: usize) -> bool {
        ["B_SPLINE_CURVE", "B_SPLINE_CURVE_WITH_KNOTS", "QUASI_UNIFORM_CURVE", "UNIFORM_CURVE", "BEZIER_CURVE"].iter().any(|n| self.has(id, n))
    }

    fn is_patch(&self, id: usize) -> bool {
        ["B_SPLINE_SURFACE", "B_SPLINE_SURFACE_WITH_KNOTS", "QUASI_UNIFORM_SURFACE", "UNIFORM_SURFACE", "BEZIER_SURFACE"].iter().any(|n| self.has(id, n))
    }

    /// The knots of a spline form that doesn't list them, from how many control points it has along a direction.
    fn implied_knots(form: &str, degree: usize, count: usize) -> Result<Vec<f64>> {
        if count <= degree {
            return Err(bad(format!("a {form} of degree {degree} with {count} control points")));
        }
        Ok(match form {
            // Uniform inside, and clamped at both ends.
            "QUASI" => {
                let inner = count - degree;
                let mut k = vec![0.0; degree + 1];
                k.extend((1..inner).map(|i| i as f64));
                k.extend(vec![inner as f64; degree + 1]);
                k
            }
            // Uniform all the way, which the unclamped case below takes the defined part of.
            "UNIFORM" => (0..count + degree + 1).map(|i| i as f64).collect(),
            // Pieces end to end, sharing their end points.
            _ => {
                let pieces = (count - 1) / degree;
                if pieces * degree != count - 1 {
                    return Err(bad(format!("a Bezier form of degree {degree} with {count} control points")));
                }
                let mut k = vec![0.0; degree + 1];
                for i in 1..pieces {
                    k.extend(vec![i as f64; degree]);
                }
                k.extend(vec![pieces as f64; degree + 1]);
                k
            }
        })
    }

    fn spline(&self, id: usize) -> Result<Spline> {
        // Plain, or a complex instance with the same data spread over its parts. In a plain one, the name comes first.
        let plain = ["B_SPLINE_CURVE_WITH_KNOTS", "QUASI_UNIFORM_CURVE", "UNIFORM_CURVE", "BEZIER_CURVE"];
        let (degree, poles) = if let Ok(a) = self.part(id, "B_SPLINE_CURVE") {
            (File::number(a.first())?, a.get(1))
        } else {
            let a = plain.iter().find_map(|n| self.part(id, n).ok()).ok_or_else(|| bad(format!("#{id} should be a B-spline curve")))?;
            (File::number(a.get(1))?, a.get(2))
        };
        let count = File::list(poles)?.len();
        let knots = if let Ok(knots_part) = self.part(id, "B_SPLINE_CURVE_WITH_KNOTS") {
            let offset = if self.has(id, "B_SPLINE_CURVE") { 0 } else { 6 };
            let mults = File::numbers(knots_part.get(offset))?;
            let values = File::numbers(knots_part.get(offset + 1))?;
            let mut knots = Vec::new();
            for (m, k) in mults.iter().zip(&values) {
                knots.extend(std::iter::repeat_n(*k, *m as usize));
            }
            knots
        } else if self.has(id, "QUASI_UNIFORM_CURVE") {
            File::implied_knots("QUASI", degree as usize, count)?
        } else if self.has(id, "UNIFORM_CURVE") {
            File::implied_knots("UNIFORM", degree as usize, count)?
        } else {
            File::implied_knots("BEZIER", degree as usize, count)?
        };
        let points: Vec<Vec3> = File::list(poles)?.iter().map(|p| self.point(File::id(Some(p))?)).collect::<Result<_>>()?;
        let weights = match self.part(id, "RATIONAL_B_SPLINE_CURVE") {
            Ok(a) => File::numbers(a.first())?,
            Err(_) => vec![1.0; points.len()],
        };
        let degree = degree as usize;
        if knots.len() == points.len() + degree + 1 && (knots[0] != knots[degree] || knots[knots.len() - 1] != knots[knots.len() - 1 - degree]) {
            // Not clamped, as some writers leave a curve: the part that's defined is the same curve, clamped.
            let mut line = vec![points.iter().zip(&weights).map(|(p, w)| Hom::of(*p, *w)).collect::<Vec<Hom>>()];
            let (clamped, (first, last)) = cut_lines(degree, &knots, (knots[degree], knots[knots.len() - 1 - degree]), &mut line);
            let kept = &line[0][first..=last];
            return Spline::new(degree, clamped, kept.iter().map(|q| q.point()).collect(), kept.iter().map(|q| q.w).collect());
        }
        Spline::new(degree, knots, points, weights)
    }
}

impl File {
    /// A B-spline surface, in its plain form or spread over a complex instance's parts.
    fn patch(&self, id: usize) -> Result<Patch> {
        let complex = self.has(id, "B_SPLINE_SURFACE");
        let plain = ["B_SPLINE_SURFACE_WITH_KNOTS", "QUASI_UNIFORM_SURFACE", "UNIFORM_SURFACE", "BEZIER_SURFACE"];
        let (du, dv, rows) = if complex {
            let a = self.part(id, "B_SPLINE_SURFACE")?;
            (File::number(a.first())?, File::number(a.get(1))?, a.get(2))
        } else {
            let a = plain.iter().find_map(|n| self.part(id, n).ok()).ok_or_else(|| bad(format!("#{id} should be a B-spline surface")))?;
            (File::number(a.get(1))?, File::number(a.get(2))?, a.get(3))
        };
        let expand = |mults: Vec<f64>, values: Vec<f64>| -> Vec<f64> {
            let mut out = Vec::new();
            for (m, k) in mults.iter().zip(&values) {
                out.extend(std::iter::repeat_n(*k, *m as usize));
            }
            out
        };
        let (count_u, count_v) = {
            let list = File::list(rows)?;
            (list.len(), File::list(list.first())?.len())
        };
        let (knots_u, knots_v) = if let Ok(knots_part) = self.part(id, "B_SPLINE_SURFACE_WITH_KNOTS") {
            let offset = if complex { 0 } else { 8 };
            (
                expand(File::numbers(knots_part.get(offset))?, File::numbers(knots_part.get(offset + 2))?),
                expand(File::numbers(knots_part.get(offset + 1))?, File::numbers(knots_part.get(offset + 3))?),
            )
        } else {
            let form = if self.has(id, "QUASI_UNIFORM_SURFACE") {
                "QUASI"
            } else if self.has(id, "UNIFORM_SURFACE") {
                "UNIFORM"
            } else {
                "BEZIER"
            };
            (File::implied_knots(form, du as usize, count_u)?, File::implied_knots(form, dv as usize, count_v)?)
        };
        let rows = File::list(rows)?;
        let nu = rows.len();
        let mut points = Vec::new();
        let mut nv = 0;
        for row in rows {
            let line = File::list(Some(row))?;
            nv = line.len();
            for p in line {
                points.push(self.point(File::id(Some(p))?)?);
            }
        }
        let weights = match self.part(id, "RATIONAL_B_SPLINE_SURFACE") {
            Ok(a) => {
                let mut all = Vec::with_capacity(points.len());
                for row in File::list(a.first())? {
                    all.extend(File::numbers(Some(row))?);
                }
                all
            }
            Err(_) => vec![1.0; points.len()],
        };
        let (du, dv) = (du as usize, dv as usize);
        let clamped = |d: usize, k: &[f64]| k.len() > 2 * d + 1 && k[0] == k[d] && k[k.len() - 1] == k[k.len() - 1 - d];
        if knots_u.len() == nu + du + 1 && knots_v.len() == nv + dv + 1 && !(clamped(du, &knots_u) && clamped(dv, &knots_v)) {
            // As for a curve: the part that's defined, clamped, one direction at a time.
            let mut along_u: Vec<Vec<Hom>> = (0..nv).map(|j| (0..nu).map(|i| Hom::of(points[i * nv + j], weights[i * nv + j])).collect()).collect();
            let (ku, (u0, u1)) = cut_lines(du, &knots_u, (knots_u[du], knots_u[knots_u.len() - 1 - du]), &mut along_u);
            let mut along_v: Vec<Vec<Hom>> = (u0..=u1).map(|i| along_u.iter().map(|l| l[i]).collect()).collect();
            let (kv, (v0, v1)) = cut_lines(dv, &knots_v, (knots_v[dv], knots_v[knots_v.len() - 1 - dv]), &mut along_v);
            let (mut p, mut w) = (Vec::new(), Vec::new());
            for line in &along_v {
                for q in &line[v0..=v1] {
                    p.push(q.point());
                    w.push(q.w);
                }
            }
            return Patch::new((du, dv), (ku, kv), (along_v.len(), v1 - v0 + 1), p, w);
        }
        Patch::new((du, dv), (knots_u, knots_v), (nu, nv), points, weights)
    }

    /// A circle swept around an axis in its own plane, as the torus or sphere it makes. Nothing if it isn't one. The
    /// second value is as for
    /// `revolved_line`: a circle running counter-clockwise, seen with distance from the axis to the right and height
    /// upward, has the normal to its right pointing away from the tube's centre, which is a torus's own.
    fn revolved_circle(&self, id: usize, origin: Vec3, z: Vec3) -> Result<Option<(Surface, bool)>> {
        let (mut circle, mut sense, mut middle) = (id, true, None);
        if self.name(id) == "TRIMMED_CURVE" {
            let a = self.part(id, "TRIMMED_CURVE")?;
            circle = File::id(a.get(1))?;
            sense = File::truth(a.get(4)).unwrap_or(true);
            if let (Ok(t0), Ok(t1)) = (File::numbers(a.get(2)), File::numbers(a.get(3))) {
                if let (Some(t0), Some(t1)) = (t0.first(), t1.first()) {
                    let (a0, mut a1) = (t0 * self.angle, t1 * self.angle);
                    while a1 <= a0 {
                        a1 += TAU;
                    }
                    // More than a turn is degrees, whatever unit the file declares.
                    middle = Some(if a1 - a0 < TAU { (a0 + a1) / 2.0 } else { (t0 + t1) / 2.0 * PI / 180.0 });
                }
            }
        }
        if self.name(circle) != "CIRCLE" {
            return Ok(None);
        }
        let c = self.part(circle, "CIRCLE")?;
        let frame = self.placement(File::id(c.get(1))?)?;
        let r = File::number(c.get(2))? * self.length;
        let to_centre = frame.origin - origin;
        if frame.z.dot(z).abs() > 1e-9 || to_centre.dot(frame.z).abs() > TOL || r <= TOL {
            return Ok(None);
        }
        let height = to_centre.dot(z);
        let radial = to_centre - z * height;
        let centre = origin + z * height;
        let runs_ccw = |out: Vec3| (frame.z.dot(out.cross(z)) > 0.0) == sense;
        if radial.norm() <= TOL {
            // On the axis: its two sides sweep the sphere with opposite normals, so the side the arc's on decides.
            let at = middle.map(|m: f64| frame.x * m.cos() + frame.y * m.sin());
            let out = at.map(|p| p - z * p.dot(z)).filter(|d| d.norm() > 1e-6);
            let against = out.is_some_and(|d| !runs_ccw(d.normalized()));
            let x = z.any_perpendicular();
            return Ok(Some((Surface::Sphere { frame: Frame::new(centre, z, x), radius: r }, against)));
        }
        let major = radial.norm();
        let out = radial / major;
        // The axis passing through the tube leaves two shapes, and the side of it the arc's on says which: the apple
        // around the centre, or the lemon across the axis from it.
        let at = middle.map(|m: f64| frame.origin + (frame.x * m.cos() + frame.y * m.sin()) * r);
        let across = major <= r && at.is_some_and(|p| (p - centre).dot(out) < 0.0);
        let (signed, out) = if across { (-major, -out) } else { (major, out) };
        Ok(Some((Surface::Torus { frame: Frame::new(centre, z, out), major: signed, minor: r }, !runs_ccw(out))))
    }

    /// The curve a swept surface is swept from, as a spline: a conic is exactly one.
    fn basis_curve(&self, id: usize) -> Result<Spline> {
        match self.name(id) {
            // Part of another curve. Its ends matter for a line, which has none of its own, and for an arc.
            "TRIMMED_CURVE" => {
                let a = self.part(id, "TRIMMED_CURVE")?;
                let basis = File::id(a.get(1))?;
                let ends = (File::numbers(a.get(2)), File::numbers(a.get(3)));
                match (self.name(basis), ends) {
                    ("LINE", (Ok(t0), Ok(t1))) if !t0.is_empty() && !t1.is_empty() => {
                        let line = self.part(basis, "LINE")?;
                        let origin = self.point(File::id(line.get(1))?)?;
                        let v = self.part(File::id(line.get(2))?, "VECTOR")?;
                        let along = self.direction(File::id(v.get(1))?)? * (File::number(v.get(2))? * self.length);
                        let (p, q) = (origin + along * t0[0], origin + along * t1[0]);
                        Spline::new(1, vec![0.0, 0.0, 1.0, 1.0], vec![p, q], vec![1.0, 1.0])
                    }
                    ("CIRCLE", (Ok(t0), Ok(t1))) if !t0.is_empty() && !t1.is_empty() => {
                        let c = self.part(basis, "CIRCLE")?;
                        let frame = self.placement(File::id(c.get(1))?)?;
                        let r = File::number(c.get(2))? * self.length;
                        let (a0, mut a1) = (t0[0] * self.angle, t1[0] * self.angle);
                        while a1 <= a0 {
                            a1 += TAU;
                        }
                        // Some writers give these in degrees whatever unit they declare. More than a turn is a turn.
                        Spline::ellipse_arc(frame.origin, frame.x, frame.y, r, r, a0, a1.min(a0 + TAU))
                    }
                    _ => self.basis_curve(basis),
                }
            }
            "CIRCLE" => {
                let a = self.part(id, "CIRCLE")?;
                let frame = self.placement(File::id(a.get(1))?)?;
                let r = File::number(a.get(2))? * self.length;
                Spline::ellipse_arc(frame.origin, frame.x, frame.y, r, r, 0.0, TAU)
            }
            "ELLIPSE" => {
                let a = self.part(id, "ELLIPSE")?;
                let frame = self.placement(File::id(a.get(1))?)?;
                let (major, minor) = (File::number(a.get(2))? * self.length, File::number(a.get(3))? * self.length);
                Spline::ellipse_arc(frame.origin, frame.x, frame.y, major, minor, 0.0, TAU)
            }
            _ => self.spline(id),
        }
    }
}

/// What one unit is worth: millimetres for a length, radians for an angle. A conversion-based unit says it in terms of
/// another unit, which may itself be anything: an inch can be 25.4 millimetres or 2.54 centimetres.
fn unit_value(items: &BTreeMap<usize, Instance>, id: usize, depth: u32) -> Option<f64> {
    let instance = items.get(&id)?;
    let part = |n: &str| instance.iter().find(|(m, _)| m == n).map(|(_, a)| a);
    if depth > 8 {
        return None;
    }
    if let Some(a) = part("SI_UNIT") {
        let prefix = match a.first() {
            Some(Val::Enum(p)) => p.as_str(),
            _ => "",
        };
        let factor = match prefix {
            "" => 1.0,
            "MILLI" => 1e-3,
            "CENTI" => 1e-2,
            "DECI" => 0.1,
            "KILO" => 1e3,
            "MICRO" => 1e-6,
            "NANO" => 1e-9,
            _ => return None,
        };
        return Some(if part("LENGTH_UNIT").is_some() { factor * 1000.0 } else { factor });
    }
    let a = part("CONVERSION_BASED_UNIT")?;
    let Some(Val::Ref(measure)) = a.get(1) else { return None };
    let (_, m) = items.get(measure)?.iter().find(|(n, _)| n.ends_with("_MEASURE_WITH_UNIT"))?;
    let value = File::number(m.first()).ok()?;
    let Some(Val::Ref(unit)) = m.get(1) else { return None };
    Some(value * unit_value(items, *unit, depth + 1)?)
}

/// The units of the geometry: the ones its own representation's context assigns. A file also mentions others, such as
/// the millimetre an inch is defined in, or a metre for a mass property, so the first one in the file proves nothing.
fn assigned_units(items: &BTreeMap<usize, Instance>) -> Option<(Option<f64>, Option<f64>)> {
    let context_of = |i: &Instance| -> Option<usize> {
        let (_, a) = i.iter().find(|(n, _)| n == "ADVANCED_BREP_SHAPE_REPRESENTATION")?;
        match a.get(2) {
            Some(Val::Ref(c)) => Some(*c),
            _ => None,
        }
    };
    let assigned = |i: &Instance| i.iter().find(|(n, _)| n == "GLOBAL_UNIT_ASSIGNED_CONTEXT").map(|(_, a)| a.clone());
    let list = items.values().find_map(context_of).and_then(|c| items.get(&c)).and_then(assigned).or_else(|| items.values().find_map(assigned))?;
    let Some(Val::List(units)) = list.first() else { return None };
    let (mut length, mut angle) = (None, None);
    for u in units {
        let Val::Ref(id) = u else { continue };
        let instance = items.get(id)?;
        let has = |n: &str| instance.iter().any(|(m, _)| m == n);
        if has("LENGTH_UNIT") {
            length = unit_value(items, *id, 0);
        } else if has("PLANE_ANGLE_UNIT") {
            angle = unit_value(items, *id, 0);
        }
    }
    Some((length, angle))
}

fn units(items: &BTreeMap<usize, Instance>) -> Result<(f64, f64)> {
    if let Some((Some(length), angle)) = assigned_units(items) {
        return Ok((length, angle.unwrap_or(1.0)));
    }
    let (mut length, mut angle) = (None, None);
    for i in items.values() {
        let has = |n: &str| i.iter().any(|(m, _)| m == n);
        let of = |n: &str| i.iter().find(|(m, _)| m == n).map(|(_, a)| a);
        if has("LENGTH_UNIT") && has("SI_UNIT") && length.is_none() {
            let prefix = match of("SI_UNIT").and_then(|a| a.first()) {
                Some(Val::Enum(p)) => p.as_str(),
                _ => "",
            };
            length = Some(match prefix {
                "MILLI" => 1.0,
                "CENTI" => 10.0,
                "DECI" => 100.0,
                "KILO" => 1e6,
                "MICRO" => 1e-3,
                "" => 1000.0,
                other => return Err(bad(format!("it uses a length unit with the prefix {other}"))),
            });
        }
        if has("LENGTH_UNIT") && has("CONVERSION_BASED_UNIT") && length.is_none() {
            let name = match of("CONVERSION_BASED_UNIT").and_then(|a| a.first()) {
                Some(Val::Str(s)) => s.to_ascii_uppercase(),
                _ => String::new(),
            };
            length = Some(if name.contains("INCH") {
                25.4
            } else if name.contains("FOOT") {
                304.8
            } else {
                return Err(bad(format!("it uses the length unit \"{name}\"")));
            });
        }
        if has("PLANE_ANGLE_UNIT") && has("CONVERSION_BASED_UNIT") && angle.is_none() {
            let name = match of("CONVERSION_BASED_UNIT").and_then(|a| a.first()) {
                Some(Val::Str(s)) => s.to_ascii_uppercase(),
                _ => String::new(),
            };
            angle = Some(if name.contains("DEG") { PI / 180.0 } else { 1.0 });
        }
    }
    Ok((length.unwrap_or(1.0), angle.unwrap_or(1.0)))
}

// ----- From a file's topology to this kernel's -----

/// A face while it's being converted.
#[derive(Clone)]
struct RawFace {
    surface: Surface,
    flipped: bool,
    loops: Vec<Vec<Coedge>>,
    /// Vertices the file bounds the face by alone: a sphere's pole, or a cone's apex.
    points: Vec<usize>,
    tag: FaceTag,
}

/// A family of cuts around a surface: a value that wraps around it, and where to cut.
#[derive(Clone, Copy, PartialEq)]
enum Family {
    /// Around the axis.
    AroundAxis,
    /// Around a torus's tube.
    AroundTube,
}

/// Whether a point has no phase, being on the axis: an apex or a pole.
fn on_axis(surface: &Surface, family: Family, p: Vec3) -> bool {
    if let Surface::Free { frame, patch } = surface {
        return patch.at_pole(frame.to_local(p));
    }
    let l = surface.frame().to_local(p);
    family == Family::AroundAxis && l.x.hypotenuse(l.y) <= 1e-7
}

/// A closed free-form surface's direction: its parameter, as an angle, which is what its cuts work in.
fn free_phase(patch: &Patch, family: Family, l: Vec3) -> f64 {
    let foot = patch.foot(l);
    let ((u0, u1), (v0, v1)) = patch.domain();
    let (x, a, b) = if family == Family::AroundAxis { (foot.u, u0, u1) } else { (foot.v, v0, v1) };
    (x - a) / (b - a) * TAU - PI
}

/// The parameter at a free-form surface's phase.
fn free_parameter(patch: &Patch, family: Family, phase: f64) -> f64 {
    let ((u0, u1), (v0, v1)) = patch.domain();
    let (a, b) = if family == Family::AroundAxis { (u0, u1) } else { (v0, v1) };
    a + (b - a) * ((phase + PI) / TAU).clamp(0.0, 1.0)
}

fn phase(surface: &Surface, family: Family, p: Vec3) -> f64 {
    let f = surface.frame();
    let l = f.to_local(p);
    if let Surface::Free { patch, .. } = surface {
        return free_phase(patch, family, l);
    }
    match (family, surface) {
        (Family::AroundTube, Surface::Torus { major, .. }) => l.z.atan2(l.x.hypotenuse(l.y) - major),
        _ => l.y.atan2(l.x),
    }
}

/// The surface's curve at a fixed value of the phase, with parameters running along the other direction.
fn wall_curve(surface: &Surface, family: Family, a: f64) -> Option<(Curve, f64, f64)> {
    let f = *surface.frame();
    if let Surface::Free { patch, .. } = surface {
        let at = free_parameter(patch, family, wrap_pi(a));
        let curve = patch.iso_curve(at, family == Family::AroundAxis).ok()?.mapped(|q| f.to_world(q));
        let (t0, t1) = curve.domain();
        return Some((Curve::Spline(Arc::new(curve)), t0, t1));
    }
    let radial = f.x * a.cos() + f.y * a.sin();
    match (family, surface) {
        (Family::AroundAxis, Surface::Cylinder { radius, .. }) => Some((Curve::Line { origin: f.origin + radial * *radius, dir: f.z }, -1e9, 1e9)),
        (Family::AroundAxis, Surface::Cone { half_angle, .. }) => {
            let apex = surface.apex()?;
            let dir = radial * half_angle.sin() + f.z * half_angle.cos();
            Some((Curve::Line { origin: apex, dir }, 0.0, 1e9))
        }
        (Family::AroundAxis, Surface::Sphere { radius, .. }) => {
            let frame = Frame { origin: f.origin, x: radial, y: f.z, z: radial.cross(f.z) };
            Some((Curve::Circle { frame, radius: *radius }, -PI / 2.0, PI / 2.0))
        }
        (Family::AroundAxis, Surface::Torus { major, minor, .. }) => {
            let frame = Frame { origin: f.origin + radial * *major, x: radial, y: f.z, z: radial.cross(f.z) };
            Some((Curve::Circle { frame, radius: *minor }, -PI, PI))
        }
        (Family::AroundAxis, Surface::Revolved { curve, .. }) => {
            let (t0, t1) = curve.spline.domain();
            Some((Curve::Spline(Arc::new(curve.spline.mapped(|q| f.origin + radial * q.x + f.z * q.y))), t0, t1))
        }
        (Family::AroundTube, Surface::Torus { major, minor, .. }) => {
            let frame = Frame { origin: f.origin + f.z * (*minor * a.sin()), ..f };
            Some((Curve::Circle { frame, radius: *major + *minor * a.cos() }, -PI, PI))
        }
        _ => None,
    }
}

/// Where a curve piece crosses a phase, found by stepping along it, with a tolerance for its ends.
fn crossings(curve: &Curve, t0: f64, t1: f64, surface: &Surface, family: Family, a: f64) -> Vec<f64> {
    let f = |t: f64| wrap_pi(phase(surface, family, curve.eval(t)) - a);
    let n = 128;
    let mut out = Vec::new();
    let mut before = f(t0);
    for i in 1..=n {
        let t = t0 + (t1 - t0) * i as f64 / n as f64;
        let now = f(t);
        // A sign change near zero, not the jump where the phase wraps a half turn away.
        if before.signum() != now.signum() && before.abs() < 1.0 && now.abs() < 1.0 {
            let (mut lo, mut hi, mut flo) = (t - (t1 - t0) / n as f64, t, before);
            for _ in 0..60 {
                let mid = (lo + hi) / 2.0;
                let v = f(mid);
                if v.signum() == flo.signum() {
                    lo = mid;
                    flo = v;
                } else {
                    hi = mid;
                }
            }
            out.push((lo + hi) / 2.0);
        }
        before = now;
    }
    out
}

/// Builds solids from one shell's worth of faces at a time, sharing vertices and edges across a file's solid.
struct Builder {
    vertices: Vec<Vec3>,
    edges: Vec<Edge>,
    /// The widest gap between an edge and its faces, once everything has been brought as close as it will go.
    gap: f64,
}

impl Builder {
    fn add_vertex(&mut self, p: Vec3) -> usize {
        self.vertices.push(p);
        self.vertices.len() - 1
    }

    fn add_edge(&mut self, edge: Edge) -> usize {
        self.edges.push(edge);
        self.edges.len() - 1
    }

    /// Replaces edges by the pieces between the given parameters, in every loop of every face.
    fn cut(&mut self, faces: &mut [RawFace], cuts: &BTreeMap<usize, Vec<(f64, Option<usize>)>>) {
        let mut pieces: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (&e, list) in cuts {
            let edge = self.edges[e].clone();
            let speed = edge.curve.speed_bound().max(1e-9);
            let mut stops: Vec<(f64, Option<usize>)> = list.iter().copied().filter(|(t, _)| (t - edge.t0) * speed > 4.0 * TOL && (edge.t1 - t) * speed > 4.0 * TOL).collect();
            stops.sort_by(|a, b| a.0.total_cmp(&b.0));
            stops.dedup_by(|a, b| (a.0 - b.0) * speed <= 4.0 * TOL);
            if stops.is_empty() {
                continue;
            }
            let mut ids = Vec::with_capacity(stops.len() + 1);
            let (mut from_t, mut from_v) = (edge.t0, edge.v0);
            for (t, known) in stops {
                let v = known.unwrap_or_else(|| {
                    let p = edge.curve.eval(t);
                    self.add_vertex(p)
                });
                ids.push(self.add_edge(Edge { curve: edge.curve.clone(), t0: from_t, t1: t, v0: from_v, v1: v }));
                (from_t, from_v) = (t, v);
            }
            ids.push(self.add_edge(Edge { curve: edge.curve.clone(), t0: from_t, t1: edge.t1, v0: from_v, v1: edge.v1 }));
            pieces.insert(e, ids);
        }
        for face in faces {
            for lp in &mut face.loops {
                let mut out = Vec::with_capacity(lp.len());
                for c in lp.iter() {
                    match pieces.get(&c.edge) {
                        None => out.push(*c),
                        Some(ids) if !c.reversed => out.extend(ids.iter().map(|&edge| Coedge { edge, reversed: false })),
                        Some(ids) => out.extend(ids.iter().rev().map(|&edge| Coedge { edge, reversed: true })),
                    }
                }
                *lp = out;
            }
        }
    }

    fn point_on(&self, c: Coedge) -> Vec3 {
        let e = &self.edges[c.edge];
        e.curve.eval((e.t0 + e.t1) / 2.0)
    }

    /// Points around a face's boundary.
    fn boundary_points(&self, face: &RawFace) -> Vec<Vec3> {
        let mut out = Vec::new();
        for lp in &face.loops {
            for c in lp {
                let e = &self.edges[c.edge];
                for i in 0..=8 {
                    out.push(e.curve.eval(e.t0 + (e.t1 - e.t0) * i as f64 / 8.0));
                }
            }
        }
        out.extend(face.points.iter().map(|&v| self.vertices[v]));
        out
    }
}

/// Edges a face uses in both directions: its seams. They divide nothing, and walls replace them.
fn seams_of(face: &RawFace) -> Vec<usize> {
    let mut seen: BTreeMap<usize, usize> = BTreeMap::new();
    for c in face.loops.iter().flatten() {
        *seen.entry(c.edge).or_insert(0) += 1;
    }
    seen.into_iter().filter(|(_, n)| *n >= 2).map(|(e, _)| e).collect()
}

/// Whether a face goes all the way round in a family: it has to be cut that way first, since until then a chart
/// can't tell one side of the cut from the other.
fn goes_round(b: &Builder, face: &RawFace, family: Family) -> bool {
    let seam = seams_of(face).into_iter().any(|e| {
        let edge = &b.edges[e];
        let at = |f: f64| phase(&face.surface, family, edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * f));
        wrap_pi(at(0.2) - at(0.5)).abs() < 1e-6 && wrap_pi(at(0.8) - at(0.5)).abs() < 1e-6
    });
    seam || face.loops.iter().any(|lp| {
        let mut total = 0.0;
        let mut last = None;
        for c in lp {
            let e = &b.edges[c.edge];
            for i in 0..=16 {
                let f = if c.reversed { 1.0 - i as f64 / 16.0 } else { i as f64 / 16.0 };
                let q = e.curve.eval(e.t0 + (e.t1 - e.t0) * f);
                // Through a pole the phase jumps by a half turn, which isn't going round.
                if on_axis(&face.surface, family, q) {
                    last = None;
                    continue;
                }
                let a = phase(&face.surface, family, q);
                if let Some(l) = last {
                    total += wrap_pi(a - l);
                }
                last = Some(a);
            }
        }
        total.abs() > 1.5 * PI
    })
}

/// Whether a family needs cutting on this face, and at which two phases.
fn walls_for(b: &Builder, face: &RawFace, family: Family) -> Option<[f64; 2]> {
    if let Surface::Free { patch, .. } = &face.surface {
        // Only one that closes up can go round.
        if !patch.closes_up(family == Family::AroundTube) {
            return None;
        }
    } else if family == Family::AroundTube && !matches!(face.surface, Surface::Torus { .. }) {
        return None;
    }
    if matches!(face.surface, Surface::Plane(_) | Surface::Extruded { .. }) {
        return None;
    }
    let points = b.boundary_points(face);
    // A seam of this family lies at one phase all along.
    let seam = seams_of(face).into_iter().find_map(|e| {
        let edge = &b.edges[e];
        let at = |f: f64| phase(&face.surface, family, edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * f));
        let a = at(0.5);
        (wrap_pi(at(0.2) - a).abs() < 1e-6 && wrap_pi(at(0.8) - a).abs() < 1e-6).then_some(a)
    });
    if let Some(a) = seam {
        return Some([a, a + PI]);
    }
    let phases: Vec<f64> = points.iter().filter(|&&p| !on_axis(&face.surface, family, p)).map(|&p| phase(&face.surface, family, p)).collect();
    // A loop with no seam can still go all the way round: a band between two circles has two such.
    let goes_round = goes_round(b, face, family);
    let wide = phase_spread(&phases) > PI + 1e-6;
    let fits = if let Surface::Sphere { frame, .. } = &face.surface {
        // A hemisphere's boundary can be a whole great circle, whose points alone don't say which side it's on.
        // The direction of the loops does, as when fitting a chart to one.
        let mut area = Vec3::ZERO;
        for lp in &face.loops {
            let mut chain = Vec::new();
            for c in lp {
                let e = &b.edges[c.edge];
                for i in 0..16 {
                    let f = if c.reversed { 1.0 - i as f64 / 16.0 } else { i as f64 / 16.0 };
                    chain.push(e.curve.eval(e.t0 + (e.t1 - e.t0) * f) - frame.origin);
                }
            }
            for i in 0..chain.len() {
                area += chain[i].cross(chain[(i + 1) % chain.len()]) * 0.5;
            }
        }
        let center = if face.flipped { -area } else { area };
        center.norm() > 1e-9 && points.iter().all(|&p| (p - frame.origin).dot(center) >= -1e-6 * center.norm() * frame.origin.dist(p).max(1.0))
    } else {
        within_half_turn(&face.surface, &points)
    };
    if !goes_round && !wide && fits {
        return None;
    }
    // Through the middle of what it covers, on an irregular angle so as not to land on a vertex.
    let center = angular_center(&phases) + 0.137;
    Some([center, center + PI])
}

/// How far a point on a face's surface is from the nearest piece of its boundary, seams aside, going by `measure`, and
/// whether it's on that boundary's left, which is the side the face is on.
fn nearest_boundary(b: &Builder, face: &RawFace, surface: &Surface, seams: &[usize], q: Vec3, measure: impl Fn(Vec3) -> f64) -> (f64, bool) {
    let sign = if face.flipped { -1.0 } else { 1.0 };
    let mut nearest = (f64::INFINITY, false);
    for c in face.loops.iter().flatten() {
        if seams.contains(&c.edge) {
            continue;
        }
        let e = &b.edges[c.edge];
        for k in 0..32 {
            let t = e.t0 + (e.t1 - e.t0) * (k as f64 + 0.5) / 32.0;
            let p = e.curve.eval(t);
            let far = measure(p);
            if far < nearest.0 {
                let travel = e.curve.derivative(t) * if c.reversed { -1.0 } else { 1.0 };
                nearest = (far, (surface.normal(p) * sign).cross(travel).dot(q - p) > 0.0);
            }
        }
    }
    nearest
}

/// A sphere's axis is only a way of describing it, and a face that needs cutting into half turns around it mustn't have
/// corners on its poles: the walls all meet there, and a chart can't tell which way anything leaves a pole. So its axis
/// is turned to wherever's furthest from all of the face's boundary.
fn aim_sphere_clear_of_corners(b: &Builder, face: &mut RawFace) {
    let Surface::Sphere { frame, radius } = face.surface else { return };
    // A seam is a meridian of this axis, and says where the cutting goes.
    if !seams_of(face).is_empty() {
        return;
    }
    let points = b.boundary_points(face);
    let on_pole = |p: &Vec3| (*p - frame.origin).normalized().dot(frame.z).abs() > 1.0 - 1e-10;
    let corner = face.loops.iter().flatten().find_map(|c| {
        let e = &b.edges[c.edge];
        [b.vertices[e.v0], b.vertices[e.v1]].into_iter().find(|p| on_pole(p))
    });
    let Some(corner) = corner else { return };
    if walls_for(b, face, Family::AroundAxis).is_none() {
        return;
    }
    let d = (corner - frame.origin).normalized();
    let x = d.any_perpendicular();
    let y = d.cross(x);
    let clearance = |z: Vec3| points.iter().map(|p| 1.0 - (*p - frame.origin).normalized().dot(z).abs()).fold(f64::INFINITY, f64::min);
    let best = (0..24)
        .map(|k| {
            let a = k as f64 * PI / 24.0 + 0.013;
            x * a.cos() + y * a.sin()
        })
        .max_by(|p, q| clearance(*p).total_cmp(&clearance(*q)));
    if let Some(z) = best {
        face.surface = Surface::Sphere { frame: Frame::new(frame.origin, z, d), radius };
    }
}

/// The surface for the half turn of phase from `start`.
fn sector_surface(surface: &Surface, family: Family, start: f64) -> Result<Surface> {
    let Surface::Free { frame, patch } = surface else {
        return Ok(surface.clone());
    };
    let mut lo = wrap_pi(start);
    if lo > PI - 1e-6 {
        lo -= TAU;
    }
    let hi = lo + PI;
    if hi > PI + 1e-6 {
        return Err(Error::Unsupported("a free-form face that runs across its surface's seam".into()));
    }
    let (u, v) = patch.domain();
    let part = (free_parameter(patch, family, lo), free_parameter(patch, family, hi));
    let own = if family == Family::AroundAxis { patch.restricted(part, v)? } else { patch.restricted(u, part)? };
    Ok(Surface::Free { frame: *frame, patch: Arc::new(own) })
}

/// A face cut from a surface that closes up gets a patch of only its part. On the whole surface, a point on the
/// seam is at both ends of the parameters, and a chart can't say which end this face means.
fn keep_own_part_of_closed_patch(b: &Builder, face: &mut RawFace) -> Result<()> {
    let Surface::Free { frame, patch } = &face.surface else {
        return Ok(());
    };
    let points = b.boundary_points(face);
    let range = |family: Family| -> Result<(f64, f64)> {
        let ((u0, u1), (v0, v1)) = patch.domain();
        if !patch.closes_up(family == Family::AroundTube) {
            return Ok(if family == Family::AroundAxis { (u0, u1) } else { (v0, v1) });
        }
        let phases: Vec<f64> = points.iter().map(|p| phase(&face.surface, family, *p)).collect();
        let center = angular_center(&phases);
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for a in &phases {
            let at = center + wrap_pi(a - center);
            lo = lo.min(at);
            hi = hi.max(at);
        }
        if lo < -PI - 1e-6 || hi > PI + 1e-6 {
            return Err(Error::Unsupported("a free-form face that runs across its surface's seam".into()));
        }
        if hi - lo < 1e-9 {
            return Err(Error::Unsupported("a free-form surface closed all the way round with no edges of its own to cut it by".into()));
        }
        Ok((free_parameter(patch, family, lo), free_parameter(patch, family, hi)))
    };
    let (u, v) = (range(Family::AroundAxis)?, range(Family::AroundTube)?);
    let own = patch.restricted(u, v)?;
    face.surface = Surface::Free { frame: *frame, patch: Arc::new(own) };
    Ok(())
}

/// How wide the largest arc a set of angles covers is.
fn phase_spread(phases: &[f64]) -> f64 {
    if phases.is_empty() {
        return 0.0;
    }
    let center = angular_center(phases);
    let (mut lo, mut hi) = (0.0f64, 0.0f64);
    for &p in phases {
        let d = wrap_pi(p - center);
        lo = lo.min(d);
        hi = hi.max(d);
    }
    hi - lo
}

/// Cuts one face along two walls, half a turn apart, into the sectors between them.
fn split_face(b: &mut Builder, face: &RawFace, family: Family, walls: [f64; 2]) -> Result<Vec<RawFace>> {
    let surface = &face.surface;
    let seam_edges: Vec<usize> = seams_of(face)
        .into_iter()
        .filter(|&e| {
            let edge = &b.edges[e];
            let a = phase(surface, family, edge.curve.eval((edge.t0 + edge.t1) / 2.0));
            walls.iter().any(|w| wrap_pi(a - w).abs() < 1e-6)
        })
        .collect();
    // What goes along each wall: first, where the boundary crosses it, with whether going up the wall from
    // there is going into the face.
    let mut new_faces: Vec<RawFace> = Vec::new();
    let mut half: [Vec<Coedge>; 2] = [Vec::new(), Vec::new()];
    // Poles and apexes are vertices that both walls end on. Any the face already has count.
    let mut poles: Vec<usize> = face.points.clone();
    for &e in &seam_edges {
        poles.extend([b.edges[e].v0, b.edges[e].v1]);
    }
    // So does any corner of the face that's on the axis, as a wedge of a sphere has at its point.
    for c in face.loops.iter().flatten() {
        for v in [b.edges[c.edge].v0, b.edges[c.edge].v1] {
            if on_axis(surface, family, b.vertices[v]) && !poles.contains(&v) {
                poles.push(v);
            }
        }
    }
    let sign = if face.flipped { -1.0 } else { 1.0 };
    let sector_at = |p: Vec3| usize::from((phase(surface, family, p) - walls[0]).rem_euclid(TAU) >= PI);
    let sector_of = |b: &Builder, c: &Coedge| sector_at(b.point_on(*c));
    // An edge of the face can lie along a wall, as a file can have where an edge meets the line of the face's seam. The face
    // is on one side of it only, so it needs no cut there, and it goes with the half on its left.
    let lies_on = |b: &Builder, e: usize| -> Option<usize> {
        let edge = &b.edges[e];
        let on = |w: f64| [0.0, 0.5, 1.0].iter().all(|f| wrap_pi(phase(surface, family, edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * f)) - w).abs() < 1e-6);
        if seam_edges.contains(&e) {
            None
        } else {
            walls.iter().position(|&w| on(w))
        }
    };
    // Each such edge, with the wall it's on and the half it goes with.
    let mut along: BTreeMap<usize, (usize, usize)> = BTreeMap::new();
    for c in face.loops.iter().flatten() {
        let Some(w) = lies_on(b, c.edge) else { continue };
        let e = &b.edges[c.edge];
        let mid = (e.t0 + e.t1) / 2.0;
        let at = e.curve.eval(mid);
        let travel = e.curve.derivative(mid) * if c.reversed { -1.0 } else { 1.0 };
        let left = (surface.normal(at) * sign).cross(travel).normalized();
        let step = 1e-4 * (1.0 + at.norm());
        along.insert(c.edge, (w, sector_at(surface.project(at + left * step))));
    }
    for c in face.loops.iter().flatten() {
        if seam_edges.contains(&c.edge) {
            continue;
        }
        let sector = along.get(&c.edge).map_or_else(|| sector_of(b, c), |a| a.1);
        half[sector].push(*c);
    }
    for (w, &wall) in walls.iter().enumerate() {
        let (curve, lo, hi) = wall_curve(surface, family, wall)
            .ok_or_else(|| Error::Unsupported(format!("cutting a {} into pieces of half a turn isn't available", surface.name())))?;
        // Stops along the wall: a parameter, a vertex, and whether going up the wall from there enters the face
        // (or `None` if the face is on both sides of it, as at a seam of the other family).
        let mut stops: Vec<(f64, usize, Mark)> = Vec::new();
        // Along a wall with an edge of the face on it, each side of the wall is followed on its own: the face is there or
        // not, and that changes wherever an edge from that side meets the wall. It's cut where the face is on both.
        let edged = along.values().any(|a| a.0 == w);
        let mut sides: BTreeMap<usize, (f64, [bool; 2])> = BTreeMap::new();
        for c in face.loops.iter().flatten() {
            if seam_edges.contains(&c.edge) || along.contains_key(&c.edge) {
                continue;
            }
            for end in [false, true] {
                let v = if end == c.reversed { b.edges[c.edge].v0 } else { b.edges[c.edge].v1 };
                if edged {
                    let p = b.vertices[v];
                    if wrap_pi(phase(surface, family, p) - wall).abs() <= 1e-6 {
                        let (t, off) = curve.closest(p, lo, hi);
                        if off <= 0.2 {
                            let entry = sides.entry(v).or_insert((t, [false; 2]));
                            let k = sector_of(b, c);
                            entry.1[k] = !entry.1[k];
                        }
                    }
                    continue;
                }
                let p = b.vertices[v];
                if wrap_pi(phase(surface, family, p) - wall).abs() > 1e-6 {
                    continue;
                }
                // Its phase already says it's on this wall. All this can see is how far a file's edge is off its surface,
                // which gets settled later, and has a limit of its own there.
                let (t, off) = curve.closest(p, lo, hi);
                if off > 0.2 {
                    continue;
                }
                // The direction of travel through this point, along the loop.
                let e = &b.edges[c.edge];
                let at = if end == c.reversed { e.t0 } else { e.t1 };
                let travel = e.curve.derivative(at) * if c.reversed { -1.0 } else { 1.0 };
                let up = curve.derivative(t);
                // The face is on the left of travel, seen from outside. Going up the wall is on that side?
                let n = surface.normal(p) * sign;
                let enters = n.cross(travel).dot(up) > 0.0;
                match stops.iter_mut().find(|s| s.1 == v) {
                    Some(stop) => {
                        if stop.2 != Mark::Enters(enters) {
                            stop.2 = Mark::Both;
                        }
                    }
                    None => stops.push((t, v, Mark::Enters(enters))),
                }
            }
        }
        // Where each side ends, as well as where the face is on both, needs a vertex of the wall's own along it.
        let mut along_wall: Vec<usize> = Vec::new();
        for (&e, &(on, _)) in &along {
            if on == w {
                along_wall.extend([b.edges[e].v0, b.edges[e].v1]);
            }
        }
        stops.sort_by(|x, y| x.0.total_cmp(&y.0));
        let closes_on_itself = !matches!(surface, Surface::Free { .. }) && ((matches!(surface, Surface::Torus { .. }) && family == Family::AroundAxis) || family == Family::AroundTube);
        let mut intervals: Vec<(f64, usize, f64, usize)> = Vec::new();
        let mut end_at = |b: &mut Builder, t: f64| -> usize {
            let p = curve.eval(t);
            if let Some(&v) = poles.iter().find(|&&v| b.vertices[v].dist(p) <= 8.0 * TOL) {
                return v;
            }
            let v = b.add_vertex(p);
            poles.push(v);
            v
        };
        if edged {
            // Only a wall with no end in the face, as on a cylinder: then both sides start out with no face.
            if closes_on_itself || lo > -1e8 || hi < 1e8 {
                return Err(Error::NearDegenerate(format!("an edge of this {} lies along a line it has to be cut on", surface.name())));
            }
            let mut list: Vec<(f64, usize, [bool; 2])> = sides.iter().map(|(&v, &(t, flip))| (t, v, flip)).collect();
            for &v in &along_wall {
                if !sides.contains_key(&v) {
                    list.push((curve.closest(b.vertices[v], lo, hi).0, v, [false; 2]));
                }
            }
            list.sort_by(|x, y| x.0.total_cmp(&y.0));
            let mut there = [false; 2];
            let mut from: Option<(f64, usize)> = None;
            for (t, v, flip) in list {
                let was = there[0] && there[1];
                there = [there[0] != flip[0], there[1] != flip[1]];
                let now = there[0] && there[1];
                match (was, now) {
                    (false, true) => from = Some((t, v)),
                    (true, false) => intervals.push((from.map_or(t, |f| f.0), from.map_or(v, |f| f.1), t, v)),
                    // A corner of the face on the wall where it's on both sides, which the wall has to go through.
                    (true, true) => {
                        if let Some(f) = from {
                            intervals.push((f.0, f.1, t, v));
                        }
                        from = Some((t, v));
                    }
                    (false, false) => {}
                }
            }
            if there[0] || there[1] {
                return Err(Error::NearDegenerate(format!("an edge of this {} lies along a line it has to be cut on, and its sides don't close", surface.name())));
            }
        } else if stops.is_empty() {
            // Nothing crosses it, so it's a pole-to-pole wall on a face wrapped all the way round, or it misses. The piece
            // of boundary nearest to it says which, as the face is on that boundary's left.
            let middle = curve.eval((lo + hi) / 2.0);
            let nearest = nearest_boundary(b, face, surface, &seam_edges, middle, |p| p.dist(middle));
            let only_seams = nearest.0 == f64::INFINITY;
            if !closes_on_itself && (only_seams || nearest.1) {
                let (first, second) = (end_at(b, lo), end_at(b, hi));
                intervals.push((lo, first, hi, second));
            }
        } else if closes_on_itself {
            // Round a closed wall, what's inside after the last stop is what's inside before the first.
            let n = stops.len();
            let mut inside = stops.iter().rev().find_map(|s| s.2.enters()).unwrap_or(true);
            for i in 0..n {
                let (t, v, change) = stops[i];
                if let Mark::Enters(enters) = change {
                    inside = enters;
                }
                if inside {
                    let (mut u, w, _) = stops[(i + 1) % n];
                    while u <= t {
                        u += TAU;
                    }
                    intervals.push((t, v, u, w));
                }
            }
        } else {
            // Up an open wall, the first stop says whether it started inside, which means from a pole or apex.
            let mut inside = stops.first().map(|s| s.2) == Some(Mark::Enters(false));
            let mut from = if inside {
                let v = end_at(b, lo);
                (lo, v)
            } else {
                (stops[0].0, stops[0].1)
            };
            for &(t, v, change) in &stops {
                match (inside, change) {
                    (false, Mark::Enters(true)) => {
                        inside = true;
                        from = (t, v);
                    }
                    (true, Mark::Enters(false)) => {
                        intervals.push((from.0, from.1, t, v));
                        inside = false;
                    }
                    (true, Mark::Both) => {
                        intervals.push((from.0, from.1, t, v));
                        from = (t, v);
                    }
                    (false, Mark::Both) => from = (t, v),
                    _ => {
                        return Err(Error::NearDegenerate(format!(
                            "this {}'s boundary doesn't alternate in and out along a line cut through it near ({:.4}, {:.4}, {:.4})",
                            surface.name(),
                            b.vertices[v].x,
                            b.vertices[v].y,
                            b.vertices[v].z
                        )))
                    }
                }
            }
            if inside {
                let v = end_at(b, hi);
                intervals.push((from.0, from.1, hi, v));
            }
        }
        for (t0, v0, t1, v1) in intervals {
            let id = b.add_edge(Edge { curve: curve.clone(), t0, t1, v0, v1 });
            // Each sector gets it once, in the direction that keeps the sector on the left.
            let middle = curve.eval((t0 + t1) / 2.0);
            let along = curve.derivative((t0 + t1) / 2.0);
            let n = surface.normal(middle) * sign;
            // The way the phase increases at this point.
            let h = 1e-4;
            let toward = {
                let forward = surface.project(move_phase(surface, family, middle, h));
                (forward - middle).normalized()
            };
            // For the sector on the increasing side of this wall, the way in is `toward`.
            let leaves_on_left = n.cross(along).dot(toward) > 0.0;
            let (inc, dec) = if w == 0 { (0, 1) } else { (1, 0) };
            half[inc].push(Coedge { edge: id, reversed: !leaves_on_left });
            half[dec].push(Coedge { edge: id, reversed: leaves_on_left });
        }
    }
    for (sector, list) in half.iter().enumerate() {
        if list.is_empty() {
            continue;
        }
        let mid = walls[0] + PI * (sector as f64 + 0.5);
        let points: Vec<Vec3> = list
            .iter()
            .flat_map(|c| {
                let e = &b.edges[c.edge];
                (0..=8).map(move |i| (e, i)).map(|(e, i)| e.curve.eval(e.t0 + (e.t1 - e.t0) * i as f64 / 8.0))
            })
            .collect();
        // On a closed free-form surface, each sector gets a patch of its own before anything is traced, since
        // on the whole surface a point on the seam is at both ends of the parameters.
        let own = sector_surface(surface, family, walls[0] + PI * sector as f64)?;
        let surface = &own;
        let mut chart = surface.fit_chart(&points);
        if family == Family::AroundAxis {
            chart.u0 = if matches!(surface, Surface::Plane(_)) { chart.u0 } else { wrap_pi(mid) };
        }
        let fc = FaceChart { surface, chart: &chart, flipped: face.flipped };
        for loops in trace_faces(&fc, &b.edges, &b.vertices, list)? {
            new_faces.push(RawFace { surface: surface.clone(), flipped: face.flipped, loops, points: Vec::new(), tag: face.tag });
        }
    }
    if new_faces.is_empty() {
        return Err(Error::NearDegenerate(format!("a {} couldn't be cut into pieces of half a turn", surface.name())));
    }
    Ok(new_faces)
}

/// What happens to the face at a stop along a wall cut through it, going up the wall.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Mark {
    /// Going up from here enters the face, or leaves it.
    Enters(bool),
    /// The face is on both sides of here, as at a seam of the other family.
    Both,
}

impl Mark {
    fn enters(self) -> Option<bool> {
        match self {
            Mark::Enters(e) => Some(e),
            _ => None,
        }
    }
}

/// A swept face whose curve is too long for one face: cut along rulings where the curve has to be cut, and put each
/// piece on the part of the curve it covers. This runs before anything else looks at the surface's sign.
fn split_extruded(b: &mut Builder, faces: Vec<RawFace>) -> Result<Vec<RawFace>> {
    // First the edges, across all faces, since their neighbours share them.
    let mut cuts: BTreeMap<usize, Vec<(f64, Option<usize>)>> = BTreeMap::new();
    let mut plans: Vec<Option<Vec<(f64, f64, bool)>>> = Vec::with_capacity(faces.len());
    for face in &faces {
        let Surface::Extruded { frame, curve } = &face.surface else {
            plans.push(None);
            continue;
        };
        let ranges = curve.spline.face_ranges()?;
        if ranges.len() < 2 && !matches!(ranges.first(), Some((_, _, true))) {
            plans.push(None);
            continue;
        }
        let seams = seams_of(face);
        let foot = |p: Vec3| {
            let l = frame.to_local(p);
            curve.spline.closest(v3(l.x, l.y, 0.0), curve.spline.domain().0, curve.spline.domain().1).0
        };
        for c in face.loops.iter().flatten() {
            if seams.contains(&c.edge) {
                continue;
            }
            let e = &b.edges[c.edge];
            // A closed curve's own ends are a place to cut as well, when an edge goes past them.
            let (from, to) = curve.spline.domain();
            let span = to - from;
            if curve.spline.eval(from).dist(curve.spline.eval(to)) <= 2.0 * TOL {
                let n = 256;
                let mut before = foot(e.curve.eval(e.t0));
                for i in 1..=n {
                    let t = e.t0 + (e.t1 - e.t0) * i as f64 / n as f64;
                    let now = foot(e.curve.eval(t));
                    // Only an edge really going past them, and not one that merely starts or stops there.
                    let inner = |x: f64| x > from + 1e-6 * span && x < to - 1e-6 * span;
                    if (before - now).abs() > span * 0.5 && inner(before) && inner(now) {
                        let high_first = before > now;
                        let (mut lo, mut hi) = (t - (e.t1 - e.t0) / n as f64, t);
                        for _ in 0..60 {
                            let mid = (lo + hi) / 2.0;
                            if (foot(e.curve.eval(mid)) > from + span / 2.0) == high_first {
                                lo = mid;
                            } else {
                                hi = mid;
                            }
                        }
                        cuts.entry(c.edge).or_default().push(((lo + hi) / 2.0, None));
                    }
                    before = now;
                }
            }
            for &(start, _, _) in ranges.iter().skip(1) {
                let n = 256;
                let mut before = foot(e.curve.eval(e.t0)) - start;
                for i in 1..=n {
                    let t = e.t0 + (e.t1 - e.t0) * i as f64 / n as f64;
                    let now = foot(e.curve.eval(t)) - start;
                    // Not the jump across a closed curve's ends.
                    let span = curve.spline.domain().1 - curve.spline.domain().0;
                    if before.signum() != now.signum() && (before - now).abs() < span * 0.5 {
                        let (mut lo, mut hi, mut flo) = (t - (e.t1 - e.t0) / n as f64, t, before);
                        for _ in 0..60 {
                            let mid = (lo + hi) / 2.0;
                            let v = foot(e.curve.eval(mid)) - start;
                            if v.signum() == flo.signum() {
                                lo = mid;
                                flo = v;
                            } else {
                                hi = mid;
                            }
                        }
                        cuts.entry(c.edge).or_default().push(((lo + hi) / 2.0, None));
                    }
                    before = now;
                }
            }
        }
        plans.push(Some(ranges));
    }
    let mut faces = faces;
    b.cut(&mut faces, &cuts);
    let mut out = Vec::with_capacity(faces.len());
    for (face, plan) in faces.into_iter().zip(plans) {
        let Some(ranges) = plan else {
            out.push(face);
            continue;
        };
        let Surface::Extruded { frame, curve } = face.surface.clone() else { unreachable!() };
        let (u0, u1) = curve.spline.domain();
        let foot = |p: Vec3| {
            let l = frame.to_local(p);
            curve.spline.closest(v3(l.x, l.y, 0.0), u0, u1).0
        };
        let closed = curve.eval(u0).dist(curve.eval(u1)) <= 2.0 * TOL;
        let seams = seams_of(&face);
        let sign = if face.flipped { -1.0 } else { 1.0 };
        // What's on the boundary of each range.
        let range_of = |t: f64| ranges.iter().position(|r| t >= r.0 && t <= r.1).unwrap_or(ranges.len() - 1);
        let mut half: Vec<Vec<Coedge>> = vec![Vec::new(); ranges.len()];
        for c in face.loops.iter().flatten() {
            if seams.contains(&c.edge) {
                continue;
            }
            half[range_of(foot(b.point_on(*c)))].push(*c);
        }
        // Rulings between neighbouring ranges, including across the join of a closed curve.
        let mut joins: Vec<(f64, usize, usize)> = (1..ranges.len()).map(|i| (ranges[i].0, i - 1, i)).collect();
        if closed {
            joins.push((u0, ranges.len() - 1, 0));
        }
        for (t, below, above) in joins {
            let at = curve.eval(t);
            let line = Curve::Line { origin: frame.point(at.x, at.y, 0.0), dir: frame.z };
            let tangent = curve.derivative(t);
            let along = frame.x * tangent.x + frame.y * tangent.y;
            let mut stops: Vec<(f64, usize)> = Vec::new();
            for c in face.loops.iter().flatten() {
                if seams.contains(&c.edge) {
                    continue;
                }
                let e = &b.edges[c.edge];
                for end in [false, true] {
                    let v = if end == c.reversed { e.v0 } else { e.v1 };
                    let p = b.vertices[v];
                    let (z, off) = line.closest(p, -1e9, 1e9);
                    // A file's edges can lie a little off its surface, and what's cut from them with them.
                    if off > 8.0 * TOL + 2.0 * face.surface.sdf(p).abs() || stops.iter().any(|s| s.1 == v) {
                        continue;
                    }
                    stops.push((z, v));
                }
            }
            stops.sort_by(|x, y| x.0.total_cmp(&y.0));
            for w in stops.windows(2) {
                // A vertex on the ruling can be one the boundary only touches it at, so what's between two of them is
                // for the boundary nearby to say, and anything already running along the ruling needs no edge.
                // Nearby means along the ruling: on a thin tube, the far side of the tube is closer through the air.
                let middle = line.eval((w[0].0 + w[1].0) / 2.0);
                let on_tube = |p: Vec3| {
                    let (l, m) = (frame.to_local(p), frame.to_local(middle));
                    (l.z - m.z).abs() + 100.0 * (l.x - m.x).hypotenuse(l.y - m.y)
                };
                let (far, inside) = nearest_boundary(b, &face, &face.surface, &seams, middle, on_tube);
                if inside && far > 8.0 * TOL {
                    let id = b.add_edge(Edge { curve: line.clone(), t0: w[0].0, t1: w[1].0, v0: w[0].1, v1: w[1].1 });
                    // Each side keeps its own piece on its left, going by which way the curve runs.
                    let n = face.surface.normal(line.eval((w[0].0 + w[1].0) / 2.0)) * sign;
                    let left_is_ahead = n.cross(frame.z).dot(along) > 0.0;
                    half[above].push(Coedge { edge: id, reversed: !left_is_ahead });
                    half[below].push(Coedge { edge: id, reversed: left_is_ahead });
                }
            }
        }
        for (r, list) in half.iter().enumerate() {
            if list.is_empty() {
                continue;
            }
            let (start, stop, straight) = ranges[r];
            if straight {
                return Err(Error::Unsupported("SURFACE_OF_LINEAR_EXTRUSION of a curve with a straight stretch".into()));
            }
            let surface = Surface::Extruded { frame, curve: Arc::new(PlaneCurve::new(curve.spline.sub(start, stop)?)) };
            let chart = surface.fit_chart(&[]);
            let fc = FaceChart { surface: &surface, chart: &chart, flipped: face.flipped };
            let pieces = trace_faces(&fc, &b.edges, &b.vertices, list)?;
            if pieces.is_empty() {
                return Err(Error::NearDegenerate("an extruded face couldn't be cut along its curve".into()));
            }
            for loops in pieces {
                out.push(RawFace { surface: surface.clone(), flipped: face.flipped, loops, points: Vec::new(), tag: face.tag });
            }
        }
    }
    Ok(out)
}

/// A point moved a little further round in phase, off the surface if need be.
fn move_phase(surface: &Surface, family: Family, p: Vec3, h: f64) -> Vec3 {
    let f = surface.frame();
    let l = f.to_local(p);
    if let Surface::Free { patch, .. } = surface {
        let foot = patch.foot(l);
        let ((u0, u1), (v0, v1)) = patch.domain();
        // Past the end of a surface that closes up is back at its start.
        let (u, v) = if family == Family::AroundAxis {
            let u = foot.u + h / TAU * (u1 - u0);
            (if u > u1 { u - (u1 - u0) } else { u }, foot.v)
        } else {
            let v = foot.v + h / TAU * (v1 - v0);
            (foot.u, if v > v1 { v - (v1 - v0) } else { v })
        };
        return f.to_world(patch.eval(u, v));
    }
    match (family, surface) {
        (Family::AroundTube, Surface::Torus { major, .. }) => {
            let rho = l.x.hypotenuse(l.y);
            let radial = if rho > 1e-300 { v3(l.x / rho, l.y / rho, 0.0) } else { Vec3::X };
            let (a, c) = (rho - major, l.z);
            let (ca, sa) = (h.cos(), h.sin());
            let (a2, c2) = (a * ca - c * sa, a * sa + c * ca);
            f.to_world(radial * (major + a2) + Vec3::Z * c2)
        }
        _ => {
            let (s, c) = h.sin_cos();
            f.to_world(v3(l.x * c - l.y * s, l.x * s + l.y * c, l.z))
        }
    }
}

/// One solid from a file's shells.
struct Reader<'a> {
    file: &'a File,
    next_slot: u32,
    feature: u32,
    /// The corners of a faceted solid's polygons, which name no vertices, so that those at one place are one.
    corners: Vec<(Vec3, usize)>,
    /// The sides of those polygons, by their two corners, as neighbours share them.
    sides: BTreeMap<(usize, usize), usize>,
    /// Surfaces read as a kind whose natural normal is the opposite of the one their file means.
    against: BTreeSet<usize>,
}

impl Reader<'_> {
    fn surface(&mut self, id: usize) -> Result<Surface> {
        let f = self.file;
        if f.is_patch(id) {
            let patch = f.patch(id)?;
            return Ok(Surface::Free { frame: Frame::WORLD, patch: Arc::new(patch) });
        }
        Ok(match f.name(id) {
            "OFFSET_SURFACE" => {
                let a = f.part(id, "OFFSET_SURFACE")?;
                let base = self.surface(File::id(a.get(1))?)?;
                let by = File::number(a.get(2))? * f.length;
                crate::tweak::moved_surface(&base, by, &[])?
            }
            "PLANE" => Surface::Plane(f.placement(File::id(f.part(id, "PLANE")?.get(1))?)?),
            "CYLINDRICAL_SURFACE" => {
                let a = f.part(id, "CYLINDRICAL_SURFACE")?;
                Surface::Cylinder { frame: f.placement(File::id(a.get(1))?)?, radius: File::number(a.get(2))? * f.length }
            }
            "CONICAL_SURFACE" => {
                let a = f.part(id, "CONICAL_SURFACE")?;
                Surface::Cone { frame: f.placement(File::id(a.get(1))?)?, radius: File::number(a.get(2))? * f.length, half_angle: File::number(a.get(3))? * f.angle }
            }
            "SPHERICAL_SURFACE" => {
                let a = f.part(id, "SPHERICAL_SURFACE")?;
                Surface::Sphere { frame: f.placement(File::id(a.get(1))?)?, radius: File::number(a.get(2))? * f.length }
            }
            "TOROIDAL_SURFACE" => {
                let a = f.part(id, "TOROIDAL_SURFACE")?;
                Surface::Torus { frame: f.placement(File::id(a.get(1))?)?, major: File::number(a.get(2))? * f.length, minor: File::number(a.get(3))? * f.length }
            }
            "DEGENERATE_TOROIDAL_SURFACE" => {
                let a = f.part(id, "DEGENERATE_TOROIDAL_SURFACE")?;
                let major = File::number(a.get(2))? * f.length;
                let outer = File::truth(a.get(4))?;
                Surface::Torus { frame: f.placement(File::id(a.get(1))?)?, major: if outer { major } else { -major }, minor: File::number(a.get(3))? * f.length }
            }
            "SURFACE_OF_LINEAR_EXTRUSION" => {
                let a = f.part(id, "SURFACE_OF_LINEAR_EXTRUSION")?;
                let spline = f.basis_curve(File::id(a.get(1))?)?;
                let v = f.part(File::id(a.get(2))?, "VECTOR")?;
                let dir = f.direction(File::id(v.get(1))?)?;
                swept_along(&spline, dir)?
            }
            "SURFACE_OF_REVOLUTION" => {
                let a = f.part(id, "SURFACE_OF_REVOLUTION")?;
                let basis = File::id(a.get(1))?;
                let axis = f.part(File::id(a.get(2))?, "AXIS1_PLACEMENT")?;
                let (o, z) = (f.point(File::id(axis.get(1))?)?, f.direction(File::id(axis.get(2))?)?);
                let (surface, against) = match f.revolved_circle(basis, o, z)? {
                    Some(exact) => exact,
                    None => swept_around(&f.basis_curve(basis)?, o, z)?,
                };
                if against {
                    self.against.insert(id);
                }
                surface
            }
            other => return Err(Error::Unsupported(format!("a face uses {other}"))),
        })
    }

    /// The faces of a shell, reading edges and vertices into `seen` so that faces share them.
    #[allow(clippy::too_many_arguments)]
    fn shell(&mut self, id: usize, invert: bool, b: &mut Builder, vertices: &mut BTreeMap<usize, usize>, edges: &mut BTreeMap<usize, (usize, bool)>, out: &mut Vec<RawFace>) -> Result<()> {
        let f = self.file;
        let list = if f.has(id, "CLOSED_SHELL") {
            File::list(f.part(id, "CLOSED_SHELL")?.get(1))?
        } else if f.has(id, "OPEN_SHELL") {
            File::list(f.part(id, "OPEN_SHELL")?.get(1))?
        } else {
            return Err(bad(format!("#{id} should be a closed shell, not a {}", f.name(id))));
        };
        for item in list {
            crate::breaking::look();
            let mut face_id = File::id(Some(item))?;
            // A face used the other way round. The shell's orientation gets settled as a whole, below.
            let mut turned_over = false;
            if let Ok(o) = f.part(face_id, "ORIENTED_FACE") {
                turned_over = !File::truth(o.get(3))?;
                face_id = File::id(o.get(2))?;
            }
            let parts = f.part(face_id, "ADVANCED_FACE").or_else(|_| f.part(face_id, "FACE_SURFACE"))?;
            let surface_id = File::id(parts.get(2))?;
            let surface = self.surface(surface_id)?;
            let same = (File::truth(parts.get(3))? != turned_over) != self.against.contains(&surface_id);
            let tag = FaceTag { feature: self.feature, slot: 2 + self.next_slot };
            self.next_slot += 1;
            let mut loops = Vec::new();
            let mut points = Vec::new();
            for bound in File::list(parts.get(1))? {
                let bound_id = File::id(Some(bound))?;
                let a = f.part(bound_id, "FACE_OUTER_BOUND").or_else(|_| f.part(bound_id, "FACE_BOUND"))?;
                let loop_id = File::id(a.get(1))?;
                let forward = File::truth(a.get(2))?;
                if f.has(loop_id, "VERTEX_LOOP") {
                    let v = File::id(f.part(loop_id, "VERTEX_LOOP")?.get(1))?;
                    points.push(self.vertex(v, b, vertices)?);
                    continue;
                }
                let mut lp = if f.has(loop_id, "POLY_LOOP") {
                    self.polygon(loop_id, b)?
                } else {
                    let list = File::list(f.part(loop_id, "EDGE_LOOP")?.get(1))?;
                    let mut lp = Vec::with_capacity(list.len());
                    for oriented in list {
                        let oe = f.part(File::id(Some(oriented))?, "ORIENTED_EDGE")?;
                        let (edge, flip) = self.edge(File::id(oe.get(3))?, b, vertices, edges)?;
                        let along = File::truth(oe.get(4))?;
                        lp.push(Coedge { edge, reversed: along == flip });
                    }
                    lp
                };
                if !forward != turned_over {
                    lp.reverse();
                    for c in &mut lp {
                        c.reversed = !c.reversed;
                    }
                }
                loops.push(lp);
            }
            let mut flipped = !same;
            let only_seams = {
                let mut seen: BTreeMap<usize, usize> = BTreeMap::new();
                for c in loops.iter().flatten() {
                    *seen.entry(c.edge).or_insert(0) += 1;
                }
                seen.values().all(|&n| n == 2)
            };
            if only_seams && matches!(surface, Surface::Sphere { .. } | Surface::Torus { .. }) {
                // A whole sphere or torus, bounded by nothing but a point or its own seams. There's nothing to share
                // with other faces, so it's built as this kernel always builds one.
                let frame = *surface.frame();
                let whole = match surface {
                    Surface::Sphere { radius, .. } => crate::build::sphere(&frame, radius, self.feature)?,
                    Surface::Torus { major, minor, .. } => crate::build::torus(&frame, major, minor, self.feature)?,
                    _ => return Err(bad(format!("a {} face has no edges", surface.name()))),
                };
                let inside_out = flipped != invert;
                let base_v = b.vertices.len();
                b.vertices.extend(whole.vertices.iter().copied());
                let base_e = b.edges.len();
                b.edges.extend(whole.edges.iter().map(|e| Edge { curve: e.curve.clone(), t0: e.t0, t1: e.t1, v0: e.v0 + base_v, v1: e.v1 + base_v }));
                for piece in &whole.faces {
                    let mut loops: Vec<Vec<Coedge>> = piece.loops.iter().map(|lp| lp.iter().map(|c| Coedge { edge: c.edge + base_e, reversed: c.reversed }).collect()).collect();
                    if inside_out {
                        for lp in &mut loops {
                            lp.reverse();
                            for c in lp.iter_mut() {
                                c.reversed = !c.reversed;
                            }
                        }
                    }
                    out.push(RawFace { surface: piece.surface.clone(), flipped: piece.flipped != inside_out, loops, points: Vec::new(), tag });
                }
                continue;
            }
            if invert {
                flipped = !flipped;
                for lp in &mut loops {
                    lp.reverse();
                    for c in lp.iter_mut() {
                        c.reversed = !c.reversed;
                    }
                }
            }
            out.push(RawFace { surface, flipped, loops, points, tag });
        }
        Ok(())
    }

    /// A polygon's sides as edges. A faceted solid's faces are polygons, listing points and not edges, so faces share an
    /// edge by having the same two corners.
    fn polygon(&mut self, id: usize, b: &mut Builder) -> Result<Vec<Coedge>> {
        let f = self.file;
        let mut ring: Vec<usize> = Vec::new();
        for item in File::list(f.part(id, "POLY_LOOP")?.get(1))? {
            let p = f.point(File::id(Some(item))?)?;
            let at = match self.corners.iter().find(|(q, _)| q.dist(p) <= 1e-6) {
                Some((_, v)) => *v,
                None => {
                    let v = b.add_vertex(p);
                    self.corners.push((p, v));
                    v
                }
            };
            if ring.last() != Some(&at) {
                ring.push(at);
            }
        }
        while ring.len() > 1 && ring.first() == ring.last() {
            ring.pop();
        }
        if ring.len() < 3 {
            return Err(bad(format!("#{id} is a polygon with fewer than three corners")));
        }
        let mut out = Vec::with_capacity(ring.len());
        for k in 0..ring.len() {
            let (a, c) = (ring[k], ring[(k + 1) % ring.len()]);
            let key = (a.min(c), a.max(c));
            let edge = match self.sides.get(&key) {
                Some(&e) => e,
                None => {
                    let (p, q) = (b.vertices[key.0], b.vertices[key.1]);
                    let e = b.add_edge(Edge { curve: Curve::line_through(p, q), t0: 0.0, t1: p.dist(q), v0: key.0, v1: key.1 });
                    self.sides.insert(key, e);
                    e
                }
            };
            out.push(Coedge { edge, reversed: a != key.0 });
        }
        Ok(out)
    }

    fn vertex(&self, id: usize, b: &mut Builder, vertices: &mut BTreeMap<usize, usize>) -> Result<usize> {
        if let Some(&v) = vertices.get(&id) {
            return Ok(v);
        }
        let p = self.file.point(File::id(self.file.part(id, "VERTEX_POINT")?.get(1))?)?;
        let v = b.add_vertex(p);
        vertices.insert(id, v);
        Ok(v)
    }

    /// An edge, with whether this kernel's direction for it is the opposite of the file's.
    fn edge(&self, id: usize, b: &mut Builder, vertices: &mut BTreeMap<usize, usize>, edges: &mut BTreeMap<usize, (usize, bool)>) -> Result<(usize, bool)> {
        if let Some(&e) = edges.get(&id) {
            return Ok(e);
        }
        let f = self.file;
        let a = f.part(id, "EDGE_CURVE")?;
        let (start, end) = (self.vertex(File::id(a.get(1))?, b, vertices)?, self.vertex(File::id(a.get(2))?, b, vertices)?);
        let same = File::truth(a.get(4))?;
        let mut geom = File::id(a.get(3))?;
        // A curve on a surface, a seam, an intersection or a trimmed curve is its 3D curve with extras, as the ends are
        // the edge's own.
        while let Some(part) = ["SURFACE_CURVE", "SEAM_CURVE", "INTERSECTION_CURVE", "TRIMMED_CURVE"].iter().find_map(|n| f.part(geom, n).ok()) {
            geom = File::id(part.get(1))?;
        }
        let (p, q) = (b.vertices[start], b.vertices[end]);
        let closed = start == end || p.dist(q) <= 2.0 * TOL;
        let (curve, ta, tb): (Curve, f64, f64) = match f.name(geom) {
            "LINE" => {
                if closed {
                    return Err(bad(format!("#{id} is a straight edge that starts and ends at one point")));
                }
                (Curve::line_through(p, q), 0.0, p.dist(q))
            }
            "CIRCLE" => {
                let c = f.part(geom, "CIRCLE")?;
                let frame = f.placement(File::id(c.get(1))?)?;
                let radius = File::number(c.get(2))? * f.length;
                let angle = |r: Vec3| {
                    let l = frame.to_local(r);
                    l.y.atan2(l.x)
                };
                (Curve::Circle { frame, radius }, angle(p), angle(q))
            }
            "ELLIPSE" => {
                let c = f.part(geom, "ELLIPSE")?;
                let frame = f.placement(File::id(c.get(1))?)?;
                let (major, minor) = (File::number(c.get(2))? * f.length, File::number(c.get(3))? * f.length);
                let angle = |r: Vec3| {
                    let l = frame.to_local(r);
                    (l.y / minor).atan2(l.x / major)
                };
                (Curve::Ellipse { frame, major, minor }, angle(p), angle(q))
            }
            "HYPERBOLA" | "PARABOLA" if closed => return Err(bad(format!("#{id} is a {} edge that starts and ends at one point", f.name(geom)))),
            "HYPERBOLA" => {
                let c = f.part(geom, "HYPERBOLA")?;
                let frame = f.placement(File::id(c.get(1))?)?;
                let (major, imaginary) = (File::number(c.get(2))? * f.length, File::number(c.get(3))? * f.length);
                let along = |r: Vec3| (frame.to_local(r).y / imaginary).asinh();
                let (a, c) = (along(p), along(q));
                // A conic between two points is exactly a rational quadratic, its middle point where the end tangents meet.
                let (m, w) = ((a + c) / 2.0, ((c - a) / 2.0).cosh());
                let middle = frame.point(major * m.cosh() / w, imaginary * m.sinh() / w, 0.0);
                let s = Spline::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![p, middle, q], vec![1.0, w, 1.0])?;
                (Curve::Spline(Arc::new(s)), 0.0, 1.0)
            }
            "PARABOLA" => {
                let c = f.part(geom, "PARABOLA")?;
                let frame = f.placement(File::id(c.get(1))?)?;
                let focal = File::number(c.get(2))? * f.length;
                let along = |r: Vec3| frame.to_local(r).y / (2.0 * focal);
                let (a, c) = (along(p), along(q));
                let middle = frame.point(focal * a * c, focal * (a + c), 0.0);
                let s = Spline::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![p, middle, q], vec![1.0, 1.0, 1.0])?;
                (Curve::Spline(Arc::new(s)), 0.0, 1.0)
            }
            _ if f.is_spline(geom) => {
                let s = f.spline(geom)?;
                let (u0, u1) = s.domain();
                let (ta, tb) = if closed { (u0, u1) } else { (s.closest(p, u0, u1).0, s.closest(q, u0, u1).0) };
                (Curve::Spline(Arc::new(s)), ta, tb)
            }
            other => return Err(Error::Unsupported(format!("an edge uses {other}"))),
        };
        let periodic = matches!(curve, Curve::Circle { .. } | Curve::Ellipse { .. });
        // Kernel edges run with their parameter increasing. On a curve that doesn't wrap around, the two ends settle
        // which way that is, and some writers' flag here contradicts them. On one that does, only the flag can say.
        let forward = if periodic { same } else { ta <= tb };
        let (t0, t1, v0, v1, flip) = if forward { (ta, tb, start, end, false) } else { (tb, ta, end, start, true) };
        let mut t1 = t1;
        if periodic {
            while t1 <= t0 + 1e-12 {
                t1 += TAU;
            }
        }
        if !(t1 > t0) {
            return Err(bad(format!("#{id} is an edge with no length")));
        }
        let e = b.add_edge(Edge { curve, t0, t1, v0, v1 });
        edges.insert(id, (e, flip));
        Ok((e, flip))
    }
}

/// A spline in a plane square to `dir`, as a swept surface whose coordinates are in that plane.
fn swept_along(spline: &Spline, dir: Vec3) -> Result<Surface> {
    let origin = spline.start();
    let x = dir.any_perpendicular();
    let frame = Frame::new(origin, dir, x);
    // The surface's section square to its direction, which an affine map gives exactly.
    let flat = spline.mapped(|p| {
        let l = frame.to_local(p);
        v3(l.x, l.y, 0.0)
    });
    // A straight section swept along makes a plane, with the normal the sweep would have given it. It's the section that
    // has to be straight, as only that is in the plane the check looks in.
    if let Ok(pieces) = flat.face_pieces() {
        if let [crate::spline::FacePiece::Line(a, b)] = pieces.as_slice() {
            let (a, b) = (frame.point(a.x, a.y, 0.0), frame.point(b.x, b.y, 0.0));
            let along = b - a;
            let normal = along.cross(dir);
            if normal.norm() > 1e-9 * along.norm().max(TOL) {
                return Ok(Surface::Plane(Frame::new(a, normal.normalized(), along.normalized())));
            }
        }
    }
    // Too long a curve for one face is cut into pieces later, along with the faces on it.
    flat.face_ranges().map_err(|e| Error::Unsupported(format!("SURFACE_OF_LINEAR_EXTRUSION of a curve that can't be used: {e}")))?;
    Ok(Surface::Extruded { frame, curve: Arc::new(PlaneCurve::new(flat)) })
}

/// A straight line swept around an axis it shares a plane with: a cylinder, a cone or a plane, which everything else
/// handles exactly. Given as distance from the axis and height along it. The second value says the normal the file
/// means, to the right of the line's direction of travel, is the opposite of the one the surface has by nature.
fn revolved_line(frame: &Frame, a: (f64, f64), b: (f64, f64)) -> Result<(Surface, bool)> {
    let (dr, dh) = (b.0 - a.0, b.1 - a.1);
    if a.0 * b.0 < -TOL * TOL {
        return Err(Error::Unsupported("SURFACE_OF_REVOLUTION of a line crossing its own axis".into()));
    }
    let up = frame.z;
    let point = |height: f64| frame.origin + up * height;
    let flat = dh.abs() <= 1e-9 * dr.abs();
    let upright = dr.abs() <= 1e-9 * dh.abs();
    Ok(if flat {
        // Moving out, the normal to the right of it points down the axis.
        let normal = if dr > 0.0 { -up } else { up };
        (Surface::Plane(Frame::new(point(a.1), normal, frame.x)), false)
    } else if upright {
        (Surface::Cylinder { frame: Frame::new(point(a.1), up, frame.x), radius: a.0.abs() }, dh < 0.0)
    } else {
        // A cone widens along its own z, and is measured from the wide end here so as to be well away from its tip.
        let widens_up = (dr > 0.0) == (dh > 0.0);
        let wide = if a.0.abs() > b.0.abs() { a } else { b };
        let axis = if widens_up { up } else { -up };
        let half_angle = (dr / dh).abs().atan();
        (Surface::Cone { frame: Frame::new(point(wide.1), axis, frame.x), radius: wide.0.abs(), half_angle }, dh < 0.0)
    })
}

/// A spline in a plane through the axis, as a swept surface. The second value is as for `revolved_line`.
fn swept_around(spline: &Spline, origin: Vec3, z: Vec3) -> Result<(Surface, bool)> {
    // The half-plane the curve's in, from a point of it off the axis.
    let (u0, u1) = spline.domain();
    let off = (0..=16)
        .map(|i| spline.eval(u0 + (u1 - u0) * i as f64 / 16.0) - origin)
        .map(|d| d - z * d.dot(z))
        .max_by(|a, b| a.norm().total_cmp(&b.norm()))
        .ok_or_else(|| bad("an empty curve"))?;
    if off.norm() <= TOL {
        return Err(Error::Unsupported("SURFACE_OF_REVOLUTION of a curve on its own axis".into()));
    }
    let x = off.normalized();
    let frame = Frame::new(origin, z, x);
    let flat = spline.mapped(|p| {
        let l = frame.to_local(p);
        v3(l.x, l.z, 0.0)
    });
    if spline.points().iter().any(|p| frame.to_local(*p).y.abs() > 1e-6) {
        return Err(Error::Unsupported("SURFACE_OF_REVOLUTION of a curve not in a plane through its axis".into()));
    }
    if let Ok(pieces) = flat.face_pieces() {
        if let [crate::spline::FacePiece::Line(a, b)] = pieces.as_slice() {
            return revolved_line(&frame, (a.x, a.y), (b.x, b.y));
        }
    }
    single_piece(&flat, "SURFACE_OF_REVOLUTION")?;
    Ok((Surface::Revolved { frame, curve: Arc::new(PlaneCurve::new(flat)) }, false))
}

/// A swept surface here needs a curve that one face can cover. Larger ones would need cutting by the curve,
/// which isn't written yet.
fn single_piece(flat: &Spline, what: &str) -> Result<()> {
    match flat.face_pieces() {
        Ok(p) if p.len() == 1 && matches!(p[0], crate::spline::FacePiece::Curve(_)) => Ok(()),
        Ok(_) => Err(Error::Unsupported(format!("{what} of a curve that turns too far for one face, or has corners"))),
        Err(e) => Err(Error::Unsupported(format!("{what} of a curve that can't be used: {e}"))),
    }
}

/// Everything that can't be imported, named and counted.
fn unsupported_surfaces(file: &File, shells: &[usize]) -> Vec<(String, usize)> {
    let known = ["B_SPLINE_SURFACE_WITH_KNOTS", "B_SPLINE_SURFACE", "QUASI_UNIFORM_SURFACE", "UNIFORM_SURFACE", "BEZIER_SURFACE", "OFFSET_SURFACE", "PLANE", "CYLINDRICAL_SURFACE", "CONICAL_SURFACE", "SPHERICAL_SURFACE", "TOROIDAL_SURFACE", "DEGENERATE_TOROIDAL_SURFACE", "SURFACE_OF_LINEAR_EXTRUSION", "SURFACE_OF_REVOLUTION"];
    let mut counts: BTreeMap<String, usize> = BTreeMap::new();
    for &s in shells {
        let Ok(list) = file.part(s, "CLOSED_SHELL").or_else(|_| file.part(s, "OPEN_SHELL")).and_then(|a| File::list(a.get(1))) else { continue };
        for item in list {
            let Ok(mut face) = File::id(Some(item)) else { continue };
            if let Ok(o) = file.part(face, "ORIENTED_FACE") {
                let Ok(inner) = File::id(o.get(2)) else { continue };
                face = inner;
            }
            let Ok(parts) = file.part(face, "ADVANCED_FACE").or_else(|_| file.part(face, "FACE_SURFACE")) else { continue };
            let Ok(surface) = File::id(parts.get(2)) else { continue };
            // A complex instance names its parts in another order, so check them all.
            let names: Vec<&str> = file.items.get(&surface).map_or(Vec::new(), |i| i.iter().map(|(n, _)| n.as_str()).collect());
            if !names.iter().any(|n| known.contains(n)) {
                let name = names.iter().find(|n| n.contains("SURFACE") && !n.contains("REPRESENTATION") && **n != "BOUNDED_SURFACE").or(names.first()).copied().unwrap_or("nothing");
                // The plain and complex forms of a spline surface are one kind of thing.
                let name = if name.starts_with("B_SPLINE_SURFACE") { "B_SPLINE_SURFACE" } else { name };
                *counts.entry(name.to_string()).or_insert(0) += 1;
            }
        }
    }
    counts.into_iter().collect()
}

/// As close as a vertex will go to all the surfaces around it. Surfaces that are tangent there have nearly the same
/// normal, and two equations that say nearly the same thing can only send a point flying, so a normal that adds
/// nothing is left out, and whatever gap remains between tangent surfaces gets stated and not solved.
fn nearest_to_all(surfaces: &[Surface], start: Vec3, limit: f64) -> Vec3 {
    let mut p = start;
    for _ in 0..40 {
        let mut basis: Vec<(Vec3, f64)> = Vec::with_capacity(3);
        let mut largest = 0.0f64;
        for s in surfaces {
            let f = s.sdf(p);
            largest = largest.max(f.abs());
            let (mut n, mut rhs) = (s.normal(p), -f);
            for (b, r) in &basis {
                let c = n.dot(*b);
                n = n - *b * c;
                rhs -= c * r;
            }
            let len = n.norm();
            if len > 2e-3 {
                basis.push((n * (1.0 / len), rhs / len));
            }
        }
        if largest < 1e-12 {
            break;
        }
        let step = basis.iter().fold(Vec3::ZERO, |sum, (b, r)| sum + *b * *r);
        // Nothing here should go far, and if it wants to, that's for the caller to report.
        if step.norm() > 4.0 * limit {
            return p + step;
        }
        p = p + step;
        if step.norm() < 1e-13 {
            break;
        }
    }
    p
}

/// How many points a file's spline edge is taken at in each of its knot spans, to put it onto both its surfaces. A span is
/// one cubic or so, and the curve made from them takes more points where it bends, so a few do. Everything done with the
/// edge afterwards goes point by point, so more would cost every measurement and cut of the part.
const SAMPLES_PER_SPAN: usize = 4;

/// Moves each vertex onto the surfaces around it, which a file's rounding or its tolerance can leave it off. Straight
/// edges then get rebuilt between their vertices, and B-spline edges go onto both surfaces where those cross. Where
/// they're tangent, as around a fillet, nothing can bring them together, so the file's curve stays. Whatever gap is
/// left over is measured, and the body is held to that.
///
/// With `stated`, how far off the file says it can be, that's how far anything may be moved, up to a hundredth of the part,
/// as long as no edge comes out much longer or shorter than it was, or going another way. Then it gives the usual limit, and
/// how far the furthest vertex went.
fn settle(b: &mut Builder, faces: &[RawFace], stated: Option<f64>) -> Result<Option<(f64, f64)>> {
    let mut around: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut beside: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (f, face) in faces.iter().enumerate() {
        for c in face.loops.iter().flatten() {
            let e = &b.edges[c.edge];
            for v in [e.v0, e.v1] {
                let list = around.entry(v).or_default();
                if !list.contains(&f) {
                    list.push(f);
                }
            }
            let list = beside.entry(c.edge).or_default();
            if !list.contains(&f) {
                list.push(f);
            }
        }
        for &v in &face.points {
            let list = around.entry(v).or_default();
            if !list.contains(&f) {
                list.push(f);
            }
        }
    }
    // How far a vertex may move: a thousandth of the part, which is more than most files' error, up to a quarter of a
    // millimetre, which the sloppiest real file that reads correctly here needs.
    let used: Vec<usize> = around.keys().copied().collect();
    let (mut lo, mut hi) = (Vec3::splat(f64::INFINITY), Vec3::splat(f64::NEG_INFINITY));
    for &v in &used {
        lo = lo.min(b.vertices[v]);
        hi = hi.max(b.vertices[v]);
    }
    let usual = (lo.dist(hi) * 1e-3).clamp(1e-3, 0.25);
    let limit = stated.map_or(usual, |s| s.min(lo.dist(hi) * 1e-2).min(0.25).max(usual));
    let before = stated.map(|_| b.vertices.clone());
    for (&v, list) in &around {
        crate::breaking::look();
        let surfaces: Vec<Surface> = list.iter().map(|&f| faces[f].surface.clone()).collect();
        let start = b.vertices[v];
        let mut moved = nearest_to_all(&surfaces, start, limit);
        // Surfaces close to tangent can send it a long way for little gain, and across a small face that distorts it. So
        // a move out of all proportion to the gap it closes isn't made, as long as the file's own place is close enough.
        let off = surfaces.iter().fold(0.0f64, |m, s| m.max(s.sdf(start).abs()));
        if off <= limit && moved.dist(start) > (8.0 * off).max(limit.min(1e-5)) {
            moved = start;
        }
        if moved.dist(start) > limit {
            return Err(Error::NearDegenerate(format!(
                "the vertex at ({:.5}, {:.5}, {:.5}) is {:.2e} mm off the surfaces around it, past the {limit:.2e} mm this part can be healed by",
                start.x,
                start.y,
                start.z,
                moved.dist(start)
            )));
        }
        b.vertices[v] = moved;
    }
    let mut furthest = 0.0f64;
    if let Some(before) = &before {
        for (&v, _) in &around {
            furthest = furthest.max(b.vertices[v].dist(before[v]));
        }
        for &e in beside.keys() {
            let (v0, v1) = (b.edges[e].v0, b.edges[e].v1);
            let (was, is) = (before[v1] - before[v0], b.vertices[v1] - b.vertices[v0]);
            if (is - was).norm() > 0.5 * was.norm() {
                let p = before[v0];
                return Err(Error::NearDegenerate(format!("healing this part would leave the edge at ({:.5}, {:.5}, {:.5}), {:.2e} mm long, another edge altogether", p.x, p.y, p.z, was.norm())));
            }
        }
    }
    for e in 0..b.edges.len() {
        crate::breaking::look();
        let (a, c) = (b.vertices[b.edges[e].v0], b.vertices[b.edges[e].v1]);
        let list = beside.get(&e).cloned().unwrap_or_default();
        match b.edges[e].curve.clone() {
            Curve::Line { .. } if a.dist(c) > 0.0 => {
                b.edges[e].curve = Curve::line_through(a, c);
                b.edges[e].t0 = 0.0;
                b.edges[e].t1 = a.dist(c);
            }
            Curve::Spline(s) if list.len() == 2 => {
                let (t0, t1) = (b.edges[e].t0, b.edges[e].t1);
                let (sa, sb) = (&faces[list[0]].surface, &faces[list[1]].surface);
                // An exact spline stays one. Anything else lies only near its surfaces, and goes onto both if they cross.
                let samples: Vec<Vec3> = (0..=32).map(|i| s.eval(t0 + (t1 - t0) * i as f64 / 32.0)).collect();
                let (mut na, mut nb) = (None, None);
                let ok = samples.iter().all(|&p| sa.side_near(p, &mut na).0.abs() <= TOL && sb.side_near(p, &mut nb).0.abs() <= TOL);
                if ok {
                    continue;
                }
                let mut breaks = vec![t0];
                breaks.extend(s.breaks_between(t0, t1));
                breaks.push(t1);
                let mut points: Vec<Vec3> = Vec::new();
                let mut crossing = true;
                // Each point is found from the one before it, on both surfaces, starting from the vertex.
                let mut hints = crate::surface::Hints::at(sa, sb, a);
                let (mut na, mut nb) = (None, None);
                'walk: for w in breaks.windows(2) {
                    // A knot a hair from an end is no stretch of curve, and samples on top of each other are no use.
                    if w[1] - w[0] <= 1e-9 * (t1 - t0) {
                        continue;
                    }
                    for i in 0..SAMPLES_PER_SPAN {
                        let on_curve = s.eval(w[0] + (w[1] - w[0]) * i as f64 / SAMPLES_PER_SPAN as f64);
                        // Where the surfaces are close to tangent the place they cross can be a long way along from
                        // the curve, for a gap that's far smaller, and following it would only put a kink in the edge.
                        let off = sa.side_near(on_curve, &mut na).0.abs().max(sb.side_near(on_curve, &mut nb).0.abs());
                        match crate::surface::refine_on_two_hinted(sa, sb, on_curve, &mut hints) {
                            Some(p) if p.dist(on_curve) <= (8.0 * off).max(1e-5) => points.push(p),
                            _ => {
                                crossing = false;
                                break 'walk;
                            }
                        }
                    }
                }
                if !crossing {
                    continue;
                }
                points[0] = a;
                points.push(c);
                let Ok(traced) = sampled_from_points(points, sa, sb) else { continue };
                let last = match &traced {
                    Curve::Sampled(t) => (t.points.len() - 1) as f64,
                    _ => 1.0,
                };
                b.edges[e] = Edge { curve: traced, t0: 0.0, t1: last, v0: b.edges[e].v0, v1: b.edges[e].v1 };
            }
            _ => {}
        }
    }
    // What's left: every edge against its vertices and its faces.
    let mut gap = 0.0f64;
    for (&e, list) in &beside {
        crate::breaking::look();
        let edge = &b.edges[e];
        gap = gap.max(edge.curve.eval(edge.t0).dist(b.vertices[edge.v0])).max(edge.curve.eval(edge.t1).dist(b.vertices[edge.v1]));
        for k in 0..=8 {
            let p = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 8.0);
            for &f in list {
                gap = gap.max(faces[f].surface.sdf(p).abs());
            }
        }
    }
    if gap > limit {
        return Err(Error::NearDegenerate(format!("this part's edges are up to {gap:.2e} mm off its faces, past the {limit:.2e} mm it can be healed by")));
    }
    // Inside the kernel's own tolerance, there's nothing to state.
    b.gap = if gap > TOL { gap } else { 0.0 };
    Ok(stated.map(|_| (usual, furthest)))
}

/// A loop's signed area in a chart, counter-clockwise being positive. A polygon's corners cut off what's outside them, and
/// a whole circle is a single edge, so it's compared at two resolutions and what's cut off is put back. On its own, a
/// polygon around a circle can measure smaller than the toothed loop just inside it, and so look like the hole.
fn area_in_chart(b: &Builder, surface: &Surface, chart: &crate::surface::Chart, lp: &[Coedge]) -> f64 {
    const STEPS: usize = 64;
    let (mut coarse, mut fine) = (Vec::new(), Vec::new());
    for c in lp {
        let e = &b.edges[c.edge];
        let mut near = None;
        for k in 0..STEPS {
            let f = k as f64 / STEPS as f64;
            let u = if c.reversed { 1.0 - f } else { f };
            let p = surface.to_chart_near(chart, e.curve.eval(e.t0 + (e.t1 - e.t0) * u), &mut near);
            if k % 2 == 0 {
                coarse.push(p);
            }
            fine.push(p);
        }
    }
    let shoelace = |points: &[Vec2]| -> f64 {
        (0..points.len()).map(|k| {
            let (p, q) = (points[k], points[(k + 1) % points.len()]);
            p.x * q.y - p.y * q.x
        }).sum::<f64>() / 2.0
    };
    let (a, c) = (shoelace(&coarse), shoelace(&fine));
    c + (c - a) / 3.0
}

/// Makes a shell's loops agree: every edge used once each way. A writer's flags aren't enough to go on here. A file can
/// say a loop is reversed when it isn't, and other readers repair that by looking at the shape, so this does too. It keeps
/// the first loop as the file has it, follows the others from there, then lets the simple faces decide which way round
/// that whole group goes.
fn orient_shell(b: &Builder, faces: &mut [RawFace]) {
    let mut loops: Vec<(usize, usize)> = Vec::new();
    for (f, face) in faces.iter().enumerate() {
        for l in 0..face.loops.len() {
            loops.push((f, l));
        }
    }
    // Which loops use each edge, and which way.
    let mut uses: BTreeMap<usize, Vec<(usize, bool)>> = BTreeMap::new();
    for (i, &(f, l)) in loops.iter().enumerate() {
        for c in &faces[f].loops[l] {
            uses.entry(c.edge).or_default().push((i, c.reversed));
        }
    }
    let mut turned: Vec<Option<bool>> = vec![None; loops.len()];
    let mut face_areas: Vec<Option<Option<Vec<f64>>>> = vec![None; faces.len()];
    for start in 0..loops.len() {
        crate::breaking::look();
        if turned[start].is_some() {
            continue;
        }
        turned[start] = Some(false);
        let mut stack = vec![start];
        let mut component = vec![start];
        while let Some(i) = stack.pop() {
            let me = turned[i].unwrap_or(false);
            let (f, l) = loops[i];
            for c in &faces[f].loops[l] {
                for &(j, reversed) in &uses[&c.edge] {
                    if j != i && turned[j].is_none() {
                        // Opposite directions once turning is taken into account.
                        turned[j] = Some((reversed == c.reversed) != me);
                        stack.push(j);
                        component.push(j);
                    }
                }
            }
        }
        // Which way this whole group should go is for the faces in it to say, each one simple enough to have one chart:
        // its largest loop is its outer one, whatever order the file lists them in, and the others are holes, which run
        // the other way. They vote by area, so a tiny face with an awkward shape can't decide for a big one.
        let mut votes = 0.0f64;
        for &i in &component {
            crate::breaking::look();
            let (f, l) = loops[i];
            let face = &faces[f];
            // Each loop's area in the face's chart, worked out once for the face, as a face with many holes has as many loops.
            let areas = face_areas[f].get_or_insert_with(|| {
                if !seams_of(face).is_empty() {
                    return None;
                }
                let everything = b.boundary_points(face);
                if !within_half_turn(&face.surface, &everything) || matches!(face.surface, Surface::Sphere { .. }) {
                    return None;
                }
                // A closed curve's extrusion can go all the way round, and its chart can't show that as a loop.
                if let Surface::Extruded { curve, .. } = &face.surface {
                    let (u0, u1) = curve.spline.domain();
                    if curve.spline.eval(u0).dist(curve.spline.eval(u1)) <= 2.0 * TOL {
                        return None;
                    }
                }
                let chart = face.surface.fit_chart(&everything);
                Some(face.loops.iter().map(|lp| area_in_chart(b, &face.surface, &chart, lp)).collect())
            });
            let Some(areas) = areas else { continue };
            let area = areas[l];
            if area == 0.0 {
                continue;
            }
            let is_outer = areas.iter().all(|other| other.abs() <= area.abs() * (1.0 + 1e-9));
            // With its own turning applied, the outer loop of an unflipped face runs counter-clockwise, and of a
            // flipped one clockwise, and a hole the other way from that.
            let runs_ccw = (area > 0.0) != turned[i].unwrap_or(false);
            votes += if (runs_ccw != face.flipped) == is_outer { area.abs() } else { -area.abs() };
        }
        let verdict = if votes == 0.0 { None } else { Some(votes > 0.0) };
        if verdict == Some(false) {
            for &i in &component {
                turned[i] = turned[i].map(|t| !t);
            }
        }
    }
    for (i, &(f, l)) in loops.iter().enumerate() {
        if turned[i] == Some(true) {
            let lp = &mut faces[f].loops[l];
            lp.reverse();
            for c in lp.iter_mut() {
                c.reversed = !c.reversed;
            }
        }
    }
}

/// One solid: its outer shell, and any voids.
fn solid(file: &File, feature: u32, outer: usize, voids: &[(usize, bool)]) -> Result<Body> {
    built_shell(file, feature, outer, voids, false, None, &mut Vec::new())
}

/// One solid, with what had to be put right in it said in `fixes`.
fn repaired_solid(file: &File, feature: u32, outer: usize, voids: &[(usize, bool)], fixes: &mut Vec<String>) -> Result<Body> {
    built_shell(file, feature, outer, voids, false, None, fixes)
}

/// A shell as a sheet, whether the file has it open or closed. A sheet's faces only have to agree with each other, and which
/// way the whole faces is the file's to say.
fn sheet(file: &File, feature: u32, shell: usize) -> Result<Body> {
    built_shell(file, feature, shell, &[], true, None, &mut Vec::new())
}

/// A shell as a body. What had to be put right in it goes in `fixes`. `stated` is how far off the file says it can be, given
/// only once healing it by the usual limit hasn't done.
fn built_shell(file: &File, feature: u32, outer: usize, voids: &[(usize, bool)], open: bool, stated: Option<f64>, fixes: &mut Vec<String>) -> Result<Body> {
    if !open && std::iter::once(outer).chain(voids.iter().map(|v| v.0)).any(|s| file.has(s, "OPEN_SHELL")) {
        return Err(Error::Unsupported("a solid in this file is bounded by an open shell, which has gaps in it".into()));
    }
    let mut b = Builder { vertices: Vec::new(), edges: Vec::new(), gap: 0.0 };
    let (mut vertices, mut edges) = (BTreeMap::new(), BTreeMap::new());
    let mut faces: Vec<RawFace> = Vec::new();
    let mut reader = Reader { file, next_slot: 0, feature, corners: Vec::new(), sides: BTreeMap::new(), against: BTreeSet::new() };
    reader.shell(outer, false, &mut b, &mut vertices, &mut edges, &mut faces)?;
    for &(v, invert) in voids {
        reader.shell(v, invert, &mut b, &mut vertices, &mut edges, &mut faces)?;
    }

    // A shell the file calls closed has a face on both sides of every edge. If not, nothing further can repair it.
    let mut uses: BTreeMap<usize, usize> = BTreeMap::new();
    for c in faces.iter().flat_map(|f| f.loops.iter().flatten()) {
        *uses.entry(c.edge).or_insert(0) += 1;
    }
    let lone = uses.values().filter(|&&n| n == 1).count();
    if lone > 0 && !open {
        return Err(Error::NearDegenerate(format!("a shell this file calls closed isn't closed: {lone} of its {} edges have a face on one side only", uses.len())));
    }
    orient_shell(&b, &mut faces);
    for face in &mut faces {
        aim_sphere_clear_of_corners(&b, face);
    }
    let mut faces = split_extruded(&mut b, faces)?;
    // Cut until nothing's left to cut. A torus can go round in two directions, and a face goes first in the direction
    // it goes all the way round, since until then a chart can't tell one side of the cut from the other.
    for _pass in 0..3 {
        let mut any = false;
        // Where every edge has to be cut, across all faces, since neighbouring faces share edges.
        let walls: Vec<Option<(Family, [f64; 2])>> = faces
            .iter()
            .map(|f| {
                crate::breaking::look();
                let around = walls_for(&b, f, Family::AroundAxis).map(|w| (Family::AroundAxis, w));
                let tube = walls_for(&b, f, Family::AroundTube).map(|w| (Family::AroundTube, w));
                match (around, tube) {
                    (Some(a), Some(t)) => Some(if goes_round(&b, f, Family::AroundTube) && !goes_round(&b, f, Family::AroundAxis) { t } else { a }),
                    (a, t) => a.or(t),
                }
            })
            .collect();
        let mut cuts: BTreeMap<usize, Vec<(f64, Option<usize>)>> = BTreeMap::new();
        for (face, wall) in faces.iter().zip(&walls) {
            let Some((family, wall)) = wall else { continue };
            let family = *family;
            any = true;
            let seams = seams_of(face);
            for c in face.loops.iter().flatten() {
                if seams.contains(&c.edge) && seam_on_wall(&b, face, family, c.edge, wall) {
                    continue;
                }
                let e = &b.edges[c.edge];
                for &a in wall {
                    for t in crossings(&e.curve, e.t0, e.t1, &face.surface, family, a) {
                        cuts.entry(c.edge).or_default().push((t, None));
                    }
                }
            }
        }
        if !any {
            break;
        }
        b.cut(&mut faces, &cuts);
        let mut next = Vec::with_capacity(faces.len());
        for (face, wall) in faces.iter().zip(&walls) {
            crate::breaking::look();
            match wall {
                Some((family, w)) => next.extend(split_face(&mut b, face, *family, *w)?),
                None => next.push(face.clone()),
            }
        }
        faces = next;
    }

    for face in &mut faces {
        keep_own_part_of_closed_patch(&b, face)?;
    }

    // Any closed edge left, on a face that didn't need cutting: a plane's circle whose neighbour was cut
    // shares its cuts, so this is rare, but no edge here can end where it starts.
    let mut cuts: BTreeMap<usize, Vec<(f64, Option<usize>)>> = BTreeMap::new();
    for e in 0..b.edges.len() {
        crate::breaking::look();
        if b.edges[e].v0 == b.edges[e].v1 && faces.iter().flat_map(|f| f.loops.iter().flatten()).any(|c| c.edge == e) {
            cuts.entry(e).or_default().push(((b.edges[e].t0 + b.edges[e].t1) / 2.0, None));
        }
    }
    b.cut(&mut faces, &cuts);
    match settle(&mut b, &faces, stated) {
        Ok(None) => {}
        Ok(Some((usual, moved))) => fixes.push(format!(
            "its faces and edges are up to {:.4} mm apart in the file, which says itself that it's only good to {:.4} mm. That's more than the {usual:.4} mm usually healed in a part of this size. Its corners were moved by up to {moved:.4} mm",
            b.gap.max(moved),
            stated.unwrap_or(0.0)
        )),
        Err(why) => {
            // From the start again, as some of it has been moved by now.
            let Some(stated) = file.stated_accuracy().filter(|_| stated.is_none() && !open) else { return Err(why) };
            let mut told = Vec::new();
            let made = built_shell(file, feature, outer, voids, open, Some(stated), &mut told).map_err(|_| why)?;
            fixes.append(&mut told);
            return Ok(made);
        }
    }

    // A face's outer loop comes first here, and a file can list a hole first. It's the largest one in the face's chart.
    for face in &mut faces {
        crate::breaking::look();
        if face.loops.len() < 2 {
            continue;
        }
        let everything = b.boundary_points(face);
        let chart = face.surface.fit_chart(&everything);
        let areas: Vec<f64> = face.loops.iter().map(|lp| area_in_chart(&b, &face.surface, &chart, lp).abs()).collect();
        let largest = (0..areas.len()).max_by(|&a, &c| areas[a].total_cmp(&areas[c])).unwrap_or(0);
        face.loops.swap(0, largest);
    }

    // Only what the faces use goes into the body, renumbered.
    let mut body = Body { tolerance: b.gap, sheet: open, ..Body::default() };
    let (mut new_vertex, mut new_edge) = (BTreeMap::new(), BTreeMap::new());
    for face in &faces {
        let mut loops = Vec::with_capacity(face.loops.len());
        for lp in &face.loops {
            let mut out = Vec::with_capacity(lp.len());
            for c in lp {
                let id = *new_edge.entry(c.edge).or_insert_with(|| {
                    let e = &b.edges[c.edge];
                    let mut place = |v: usize, body: &mut Body| *new_vertex.entry(v).or_insert_with(|| body.add_vertex(b.vertices[v]));
                    let (v0, v1) = (place(e.v0, &mut body), place(e.v1, &mut body));
                    body.edges.push(Edge { curve: e.curve.clone(), t0: e.t0, t1: e.t1, v0, v1 });
                    body.edges.len() - 1
                });
                out.push(Coedge { edge: id, reversed: c.reversed });
            }
            loops.push(out);
        }
        body.add_face(face.surface.clone(), face.flipped, loops, face.tag);
    }
    body.compute_shells();
    // Two fans of faces meeting at a point share a vertex in a file, and need one each here.
    if !open {
        for p in body.split_pinches() {
            fixes.push(format!("the corner at ({:.4}, {:.4}, {:.4}), where faces meet only at a point, is two corners in the same place", p.x, p.y, p.z));
        }
    }
    validate(&body).map_err(|defects| Error::NearDegenerate(format!("the imported solid isn't valid: {}", defects.join("; "))))?;
    if open {
        return Ok(body);
    }

    // Shells are meant to have their outsides out. If one's inside out, turn it over.
    let mut turned = false;
    for s in 0..body.shells.len() {
        let is_outer = body.shells[s].iter().any(|&f| faces[f].tag.slot < 2 + first_void_slot(file, outer));
        let v = crate::mass::shell_facing(&body, s);
        if (is_outer && v < 0.0) || (!is_outer && v > 0.0) {
            let list = body.shells[s].clone();
            for f in list {
                let face = &mut body.faces[f];
                face.flipped = !face.flipped;
                for lp in &mut face.loops {
                    lp.reverse();
                    for c in lp.iter_mut() {
                        c.reversed = !c.reversed;
                    }
                }
            }
            turned = true;
        }
    }
    if turned {
        validate(&body).map_err(|defects| Error::NearDegenerate(format!("the imported solid isn't valid: {}", defects.join("; "))))?;
    }
    Ok(body)
}

fn first_void_slot(file: &File, outer: usize) -> u32 {
    file.part(outer, "CLOSED_SHELL").and_then(|a| File::list(a.get(1))).map_or(u32::MAX, |l| l.len() as u32)
}

fn seam_on_wall(b: &Builder, face: &RawFace, family: Family, e: usize, wall: &[f64; 2]) -> bool {
    let edge = &b.edges[e];
    let a = phase(&face.surface, family, edge.curve.eval((edge.t0 + edge.t1) / 2.0));
    wall.iter().any(|w| wrap_pi(a - w).abs() < 1e-6)
}

/// A solid's shells: the outer one, and any voids, each with whether it's used inside out.
type SolidShells = (usize, Vec<(usize, bool)>);

/// The shape representations of a file: what's in each, and how they're placed in each other. An assembly is a tree of these.
/// A part's solids are in a representation, an assembly's representation places others, by an item-defined transformation
/// or a mapped item, and a plain relationship says two representations are of one thing, in one place.
struct Placements {
    /// Each representation's own items.
    items: BTreeMap<usize, Vec<usize>>,
    /// Representations that are the same thing in the same place.
    same: BTreeMap<usize, Vec<usize>>,
    /// For a representation, the others it places, with the motion from theirs to its.
    children: BTreeMap<usize, Vec<(usize, Frame)>>,
    /// Those placed by anything.
    placed: BTreeSet<usize>,
    /// The placements each representation lists among its items.
    frames: BTreeMap<usize, Vec<Frame>>,
    /// Those that say something about a product without being its shape.
    on_the_side: BTreeSet<usize>,
    /// The product definition each representation is the shape of.
    definitions: BTreeMap<usize, usize>,
}

impl Placements {
    fn of(file: &File) -> Result<Placements> {
        let mut out = Placements { items: BTreeMap::new(), same: BTreeMap::new(), children: BTreeMap::new(), placed: BTreeSet::new(), frames: BTreeMap::new(), on_the_side: BTreeSet::new(), definitions: BTreeMap::new() };
        // The representations of each product definition, and which way round each assembly usage goes.
        let mut reps_of: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for instance in file.items.values() {
            crate::breaking::look();
            for (name, args) in instance {
                if name == "SHAPE_DEFINITION_REPRESENTATION" {
                    let (Ok(shape), Ok(rep)) = (File::id(args.first()), File::id(args.get(1))) else { continue };
                    if let Ok(pds) = file.part(shape, "PRODUCT_DEFINITION_SHAPE") {
                        if let Ok(pd) = File::id(pds.get(2)) {
                            reps_of.entry(pd).or_default().push(rep);
                            if file.items.get(&pd).is_some_and(|i| i.iter().any(|(n, _)| n.starts_with("PRODUCT_DEFINITION"))) {
                                out.definitions.insert(rep, pd);
                            }
                        }
                    }
                }
            }
        }
        // A representation given as the shape of a plain property, or of a feature on the part, is no copy of the part or
        // anything added to it. It's validation properties, or a feature tree's history of how a hole was made.
        for instance in file.items.values() {
            crate::breaking::look();
            for (name, args) in instance {
                if name == "SHAPE_DEFINITION_REPRESENTATION" {
                    if let (Ok(shape), Ok(rep)) = (File::id(args.first()), File::id(args.get(1))) {
                        let of_feature = file.part(shape, "PRODUCT_DEFINITION_SHAPE").ok().and_then(|p| File::id(p.get(2)).ok()).is_some_and(|d| file.has(d, "SHAPE_ASPECT"));
                        if of_feature || file.has(shape, "PROPERTY_DEFINITION") {
                            out.on_the_side.insert(rep);
                        }
                    }
                }
            }
        }
        let mut usage: BTreeMap<usize, (usize, usize)> = BTreeMap::new();
        for instance in file.items.values() {
            crate::breaking::look();
            for (name, args) in instance {
                if name == "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION" {
                    let (Ok(rel), Ok(shape)) = (File::id(args.first()), File::id(args.get(1))) else { continue };
                    let Ok(pds) = file.part(shape, "PRODUCT_DEFINITION_SHAPE") else { continue };
                    let Ok(nauo_id) = File::id(pds.get(2)) else { continue };
                    let Ok(nauo) = file.part(nauo_id, "NEXT_ASSEMBLY_USAGE_OCCURRENCE") else { continue };
                    if let (Ok(parent), Ok(child)) = (File::id(nauo.get(3)), File::id(nauo.get(4))) {
                        usage.insert(rel, (parent, child));
                    }
                }
            }
        }
        // What each representation lists, for checking below which of them holds what. A complex instance can be one.
        let mut lists: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (&id, instance) in file.items.iter() {
            for (name, args) in instance {
                if name.ends_with("REPRESENTATION") {
                    if let Ok(list) = File::list(args.get(1)) {
                        lists.insert(id, list.iter().filter_map(|i| File::id(Some(i)).ok()).collect());
                    }
                }
            }
        }
        for (&id, instance) in file.items.iter() {
            for (name, args) in instance {
                // Only representations of shape: a draughting model maps the same things to show them in some colour.
                let of_shape = name == "REPRESENTATION" || name.ends_with("SHAPE_REPRESENTATION") && name != "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION";
                if of_shape {
                    if let Ok(list) = File::list(args.get(1)) {
                        out.items.insert(id, list.iter().filter_map(|i| File::id(Some(i)).ok()).collect());
                    }
                }
            }
            // A relationship between two representations, in its plain form or spread over a complex instance's parts.
            let relation = instance.iter().find(|(n, _)| n == "REPRESENTATION_RELATIONSHIP" || n == "SHAPE_REPRESENTATION_RELATIONSHIP" && instance.len() == 1);
            if let Some((_, args)) = relation {
                let (Ok(first), Ok(second)) = (File::id(args.get(2)), File::id(args.get(3))) else { continue };
                let moved = instance.iter().find(|(n, _)| n == "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION");
                let Some((_, op)) = moved else {
                    out.same.entry(first).or_default().push(second);
                    out.same.entry(second).or_default().push(first);
                    continue;
                };
                let operator = File::id(op.first())?;
                let t = file.part(operator, "ITEM_DEFINED_TRANSFORMATION").map_err(|_| Error::Unsupported(format!("an assembly placed by a {}, which can scale what it places", file.name(operator))))?;
                let (item_a, item_b) = (File::id(t.get(2))?, File::id(t.get(3))?);
                let (a, b) = (file.placement(item_a)?, file.placement(item_b)?);
                // The standard has the first representation the child, and writers differ, so the assembly usage says
                // which is which if it can.
                let parent_first = usage.get(&id).is_some_and(|(parent, child)| {
                    let holds = |pd: &usize, rep: usize| reps_of.get(pd).is_some_and(|l| l.contains(&rep));
                    holds(parent, first) && holds(child, second)
                });
                let (parent, child) = if parent_first { (first, second) } else { (second, first) };
                // The motion carries the child's item onto the parent's. The standard has each item in its own
                // representation, in that order, and some writers swap them, so see which representation really holds
                // which: one that goes by the order alone would put the part on the wrong side of the assembly.
                let in_rep = |rep: usize, item: usize| lists.get(&rep).is_some_and(|l| l.contains(&item));
                let a_is_parents = if in_rep(parent, item_a) && !in_rep(parent, item_b) {
                    true
                } else if in_rep(parent, item_b) && !in_rep(parent, item_a) {
                    false
                } else if in_rep(child, item_a) && !in_rep(child, item_b) {
                    false
                } else if in_rep(child, item_b) && !in_rep(child, item_a) {
                    true
                } else {
                    parent_first
                };
                let motion = if a_is_parents { a.compose(&b.inverse()) } else { b.compose(&a.inverse()) };
                out.children.entry(parent).or_default().push((child, motion));
                out.placed.insert(child);
            }
        }
        // A mapped item: a representation inside another, from one placement to another.
        let items: Vec<(usize, Vec<usize>)> = out.items.iter().map(|(k, v)| (*k, v.clone())).collect();
        for (rep, list) in items {
            for item in list {
                if file.has(item, "AXIS2_PLACEMENT_3D") {
                    out.frames.entry(rep).or_default().push(file.placement(item)?);
                }
                let Ok(m) = file.part(item, "MAPPED_ITEM") else { continue };
                let source = File::id(m.get(1))?;
                let map = file.part(source, "REPRESENTATION_MAP")?;
                // Mapped from something other than a placement, such as a camera's view of a model, it places nothing.
                let origin_id = File::id(map.first())?;
                if !file.has(origin_id, "AXIS2_PLACEMENT_3D") {
                    continue;
                }
                let (origin, child) = (file.placement(origin_id)?, File::id(map.get(1))?);
                let target_id = File::id(m.get(2))?;
                let target = file.placement(target_id).map_err(|_| Error::Unsupported(format!("an assembly placed by a {}, which can scale what it places", file.name(target_id))))?;
                out.children.entry(rep).or_default().push((child, target.compose(&origin.inverse())));
                out.placed.insert(child);
            }
        }
        Ok(out)
    }

    /// What a solid is called: its product's name if there's one, and otherwise its own.
    fn name_of(&self, file: &File, solid: usize) -> Option<String> {
        let text = |v: Option<&Val>| match v {
            Some(Val::Str(s)) if !s.trim().is_empty() => Some(s.trim().to_string()),
            _ => None,
        };
        let holders = self.items.iter().filter(|(rep, list)| list.contains(&solid) && !self.on_the_side.contains(rep)).map(|(rep, _)| *rep);
        for rep in holders {
            let mut group = vec![rep];
            group.extend(self.same.get(&rep).map_or(&[][..], Vec::as_slice));
            for g in group {
                let Some(definition) = self.definitions.get(&g) else { continue };
                // A product definition's formation, and the formation's product, each go by position whatever its kind.
                let args = |id: usize, prefix: &str| file.items.get(&id).and_then(|i| i.iter().find(|(n, _)| n.starts_with(prefix))).map(|(_, a)| a.as_slice());
                let formation = args(*definition, "PRODUCT_DEFINITION").and_then(|a| File::id(a.get(2)).ok());
                let product = formation.and_then(|f| args(f, "PRODUCT_DEFINITION_FORMATION")).and_then(|a| File::id(a.get(2)).ok());
                let product_args = product.and_then(|p| args(p, "PRODUCT"));
                if let Some(name) = product_args.and_then(|a| text(a.get(1)).or_else(|| text(a.first()))) {
                    return Some(name);
                }
            }
        }
        file.items.get(&solid).and_then(|i| i.first()).and_then(|(_, a)| text(a.first()))
    }

    /// Every solid in the tree under a representation, wherever the motions put it.
    fn walk(&self, rep: usize, at: Frame, on_path: &mut Vec<usize>, solids: &BTreeSet<usize>, out: &mut Vec<(usize, Frame)>) {
        // This one and whatever's the same as it, all at this place.
        let mut group = vec![rep];
        let mut k = 0;
        while k < group.len() {
            for other in self.same.get(&group[k]).map_or(&[][..], Vec::as_slice) {
                if !group.contains(other) {
                    group.push(*other);
                }
            }
            k += 1;
        }
        if group.iter().any(|g| on_path.contains(g)) {
            return;
        }
        on_path.extend_from_slice(&group);
        let mut seen: Vec<usize> = Vec::new();
        for g in &group {
            for item in self.items.get(g).map_or(&[][..], Vec::as_slice) {
                if solids.contains(item) && !seen.contains(item) {
                    seen.push(*item);
                    out.push((*item, at));
                }
            }
            for (child, motion) in self.children.get(g).map_or(&[][..], Vec::as_slice) {
                self.walk(*child, at.compose(motion), on_path, solids, out);
            }
        }
        on_path.truncate(on_path.len() - group.len());
    }

    /// Where each solid goes, once for each time it's used, in the order they're reached.
    fn placed_solids(&self, solids: &BTreeSet<usize>) -> Vec<(usize, Frame)> {
        let mut out = Vec::new();
        let mut path = Vec::new();
        // The roots: whatever isn't placed by anything, nor the same as something that is.
        let is_placed = |rep: usize| -> bool {
            let mut group = vec![rep];
            let mut k = 0;
            while k < group.len() {
                for other in self.same.get(&group[k]).map_or(&[][..], Vec::as_slice) {
                    if !group.contains(other) {
                        group.push(*other);
                    }
                }
                k += 1;
            }
            group.iter().any(|g| self.placed.contains(g))
        };
        let roots: Vec<usize> = self.items.keys().copied().filter(|&rep| !is_placed(rep) && !self.on_the_side.contains(&rep)).collect();
        let places_things = |rep: usize| self.children.get(&rep).is_some_and(|c| !c.is_empty()) || self.same.get(&rep).is_some_and(|o| o.iter().any(|g| self.children.get(g).is_some_and(|c| !c.is_empty())));
        let mut done: BTreeSet<usize> = BTreeSet::new();
        let mut visit = |rep: usize, out: &mut Vec<(usize, Frame)>, skip_known: bool| {
            if !done.insert(rep) {
                return;
            }
            for other in self.same.get(&rep).map_or(&[][..], Vec::as_slice) {
                done.insert(*other);
            }
            // A placement listed beside a solid in a part nothing else places is where the part goes: it's how ACIS
            // writes a body's own transform, and OpenCASCADE reads it that way too. It's something else altogether
            // in an assembly, where it's what the motions are measured from.
            let items = self.items.get(&rep).map_or(&[][..], Vec::as_slice);
            let holds_solid = items.iter().any(|i| solids.contains(i));
            let at = match self.frames.get(&rep).map_or(&[][..], Vec::as_slice) {
                [only] if holds_solid && !places_things(rep) => *only,
                _ => Frame::WORLD,
            };
            let mut found = Vec::new();
            self.walk(rep, at, &mut path, solids, &mut found);
            for (s, f) in found {
                if !skip_known || !out.iter().any(|(t, _)| *t == s) {
                    out.push((s, f));
                }
            }
        };
        // Assemblies first. A representation elsewhere can list the same solid again for some other purpose, such as
        // validation properties, and that's no further copy of it.
        for &rep in roots.iter().filter(|&&r| places_things(r)) {
            visit(rep, &mut out, false);
        }
        for &rep in &roots {
            visit(rep, &mut out, true);
        }
        // Two representations that are the same thing would each have found the solid above.
        let mut unique: Vec<(usize, Frame)> = Vec::with_capacity(out.len());
        for (s, f) in out {
            if !unique.iter().any(|(t, g)| *t == s && g.origin.dist(f.origin) < 1e-9 && g.x.dist(f.x) < 1e-9 && g.y.dist(f.y) < 1e-9) {
                unique.push((s, f));
            }
        }
        // A solid in nothing is still in the file, and it's not for this to drop. Nor is one on the side, if that's all
        // the file has.
        let on_the_side = |s: usize| self.on_the_side.iter().any(|r| self.items.get(r).is_some_and(|l| l.contains(&s)));
        let any_proper = !unique.is_empty();
        for &s in solids {
            if !unique.iter().any(|(t, _)| *t == s) && !(any_proper && on_the_side(s)) {
                unique.push((s, Frame::WORLD));
            }
        }
        unique
    }
}

/// Reads every solid in a STEP file, each as its own body, with faces named by `feature` and their position
/// in the file. An assembly's parts come out where it puts them, one body for each time each is used. A file holding
/// anything this can't represent exactly is refused, naming what it found. `read_step_each` brings in what it can.
pub fn read_step(text: &str, feature: u32) -> Result<Vec<Body>> {
    let (file, solids, surfaces) = contents_of(text)?;
    if solids.is_empty() {
        return placed_sheets(&file, &surfaces, feature, 0);
    }
    placed_bodies(&file, &solids, feature)
}

/// Every solid in a file, and then every sheet beside them, each where the file puts it. `read_step` leaves those sheets out
/// when there are solids, as files often have them for reference.
pub fn read_step_all(text: &str, feature: u32) -> Result<Vec<Body>> {
    let (file, solids, surfaces) = contents_of(text)?;
    if solids.is_empty() {
        return placed_sheets(&file, &surfaces, feature, 0);
    }
    let mut out = placed_bodies(&file, &solids, feature)?;
    let shells: Vec<usize> = surfaces.values().flatten().copied().collect();
    let missing = unsupported_surfaces(&file, &shells);
    if !missing.is_empty() {
        let list: Vec<String> = missing.iter().map(|(n, c)| format!("{c} on {n}")).collect();
        return Err(Error::Unsupported(format!("this file has surfaces that can't be imported yet: {}", list.join(", "))));
    }
    let first = out.len() as u32;
    out.extend(placed_sheets(&file, &surfaces, feature, first)?);
    Ok(out)
}

/// Each surface in a file with shells of its own, as a sheet, where the file puts it, and nothing for its solids.
pub fn read_step_sheets(text: &str, feature: u32) -> Result<Vec<Body>> {
    let (file, _, surfaces) = contents_of(text)?;
    if surfaces.is_empty() {
        return Err(Error::InvalidInput("this file has no surfaces beside its solids".to_string()));
    }
    let shells: Vec<usize> = surfaces.values().flatten().copied().collect();
    let missing = unsupported_surfaces(&file, &shells);
    if !missing.is_empty() {
        let list: Vec<String> = missing.iter().map(|(n, c)| format!("{c} on {n}")).collect();
        return Err(Error::Unsupported(format!("this file has surfaces that can't be imported yet: {}", list.join(", "))));
    }
    placed_sheets(&file, &surfaces, feature, 0)
}

/// The sheets a file's surface models make, a body for each shell of each use, named apart as an assembly's copies are.
fn placed_sheets(file: &File, surfaces: &BTreeMap<usize, Vec<usize>>, feature: u32, first: u32) -> Result<Vec<Body>> {
    let placements = Placements::of(file)?;
    let ids: BTreeSet<usize> = surfaces.keys().copied().collect();
    let mut built: BTreeMap<usize, Body> = BTreeMap::new();
    let mut out = Vec::new();
    for (id, at) in placements.placed_solids(&ids) {
        for &shell in &surfaces[&id] {
            if !built.contains_key(&shell) {
                built.insert(shell, sheet(file, feature, shell)?);
            }
            let mut body = built[&shell].transformed(&at);
            let k = first + out.len() as u32;
            if k > 0 {
                body.mark_copy(feature, k);
            }
            out.push(body);
        }
    }
    Ok(out)
}

fn placed_bodies(file: &File, solids: &BTreeMap<usize, SolidShells>, feature: u32) -> Result<Vec<Body>> {
    let placements = Placements::of(file)?;
    let ids: BTreeSet<usize> = solids.keys().copied().collect();
    let mut built: BTreeMap<usize, Body> = BTreeMap::new();
    let mut out = Vec::new();
    for (k, (id, at)) in placements.placed_solids(&ids).into_iter().enumerate() {
        if !built.contains_key(&id) {
            let (outer, voids) = &solids[&id];
            built.insert(id, solid(file, feature, *outer, voids)?);
        }
        let mut body = built[&id].transformed(&at);
        // Each one has names of its own, the way a pattern's copies do.
        if k > 0 {
            body.mark_copy(feature, k as u32);
        }
        out.push(body);
    }
    Ok(out)
}

/// How a file's solids are used: what each distinct one is called, and each use of it, by its place in that list.
#[derive(Clone, Debug, PartialEq)]
pub struct StepStructure {
    pub names: Vec<String>,
    pub instances: Vec<(usize, Frame)>,
}

/// Which distinct solids a file has, in the order `read_step_parts` gives them, and where it uses each. Nothing gets built.
pub fn read_step_structure(text: &str) -> Result<StepStructure> {
    let (file, solids, surfaces, _) = loose_contents(text)?;
    let placements = Placements::of(&file)?;
    if solids.is_empty() {
        let ids: BTreeSet<usize> = surfaces.keys().copied().collect();
        return Ok(structure_of(&file, &placements, &ids, &|id| surfaces[&id].len()).0);
    }
    let ids: BTreeSet<usize> = solids.keys().copied().collect();
    Ok(structure_of(&file, &placements, &ids, &|_| 1).0)
}

/// Each distinct solid in a STEP file once, as a body in its own coordinates. `read_step_structure` says where it's used.
/// One that can't be brought in refuses them all, saying which it is: `read_step_each` brings in the others.
pub fn read_step_parts(text: &str, feature: u32) -> Result<Vec<Body>> {
    let (file, solids, surfaces) = contents_of(text)?;
    let read = each_of(&file, &solids, &surfaces, OtherSolids::new(), feature)?;
    if let Some(k) = read.parts.iter().position(|p| p.is_err()) {
        return Err(read.refusal(k));
    }
    Ok((0..read.parts.len()).filter_map(|k| read.part(k, feature)).collect())
}

/// A file's distinct solids, each built on its own, so that one that can't be brought in doesn't keep out the rest, and
/// what became of each. In a file with nothing but surfaces, each shell is a part, as a sheet.
#[derive(Clone, Debug)]
pub struct StepRead {
    /// What each part is called, and each use of it.
    pub structure: StepStructure,
    /// Each part in its own coordinates, in the order of `structure.names`, with no copy marks: or why it couldn't be
    /// brought in. Parts that are the same in the file, entity for entity, share one body.
    pub parts: Vec<Result<Arc<Body>>>,
    /// The file's entity number for each part: its solid, or a surface model's shell.
    pub entities: Vec<usize>,
    /// Solids of kinds this can't read, and how many of each. They're in the file, and in none of the parts.
    pub other_solids: Vec<(String, usize)>,
    /// Whether the parts are sheets, the file having no solids.
    pub sheets: bool,
    /// What was put right in each part, if anything: corners where faces met only at a point, and gaps wider than usual.
    pub repaired: Vec<Vec<String>>,
}

impl StepRead {
    /// Part `k`, named as `read_step_parts` names it: each after the first marked as a copy, the way a pattern's are.
    pub fn part(&self, k: usize, feature: u32) -> Option<Body> {
        let mut body = Body::clone(self.parts.get(k)?.as_ref().ok()?);
        if k > 0 {
            body.mark_copy(feature, k as u32);
        }
        Some(body)
    }

    /// Each use of each part that came in, where the file puts it, named as `read_step` names it, with its place among
    /// all the uses. A part left out leaves gaps in the numbering, so the others keep their names when it's put right.
    pub fn placed(&self, feature: u32) -> Vec<(usize, Body)> {
        self.uses().into_iter().map(|(k, part, at)| {
            crate::breaking::look();
            let mut body = part.transformed(&at);
            if k > 0 {
                body.mark_copy(feature, k as u32);
            }
            (k, body)
        }).collect()
    }

    /// Each use of each part that came in: its place among all the uses, the part, and where the file puts it.
    pub fn uses(&self) -> Vec<(usize, Arc<Body>, Frame)> {
        let mut out = Vec::new();
        for (k, (part, at)) in self.structure.instances.iter().enumerate() {
            if let Some(Ok(body)) = self.parts.get(*part) {
                out.push((k, body.clone(), *at));
            }
        }
        out
    }

    /// How many times part `k` is used.
    pub fn times_used(&self, k: usize) -> usize {
        self.structure.instances.iter().filter(|(p, _)| *p == k).count()
    }

    /// Who part `k` is: its place among the parts, its name, and its entity in the file, such as
    /// `solid 37 of 711, "Wheel hub" (#1234)`.
    pub fn who(&self, k: usize) -> String {
        let what = if self.sheets { "shell" } else { "solid" };
        let name = self.structure.names.get(k).map_or(String::new(), |n| format!(", \"{n}\""));
        format!("{what} {} of {}{name} (#{})", k + 1, self.parts.len(), self.entities.get(k).copied().unwrap_or(0))
    }

    /// Why part `k` was left out, naming it, as an error of the same kind.
    pub fn refusal(&self, k: usize) -> Error {
        let who = self.who(k);
        match &self.parts[k] {
            Err(Error::Unsupported(w)) => Error::Unsupported(format!("{who}: {w}")),
            Err(Error::InvalidInput(w)) => Error::InvalidInput(format!("{who}: {w}")),
            Err(Error::NearDegenerate(w)) => Error::NearDegenerate(format!("{who}: {w}")),
            Err(e) => Error::InvalidInput(format!("{who}: {e}")),
            Ok(_) => Error::InvalidInput(format!("{who} came in")),
        }
    }

    /// A line for each part left out and each kind of solid that can't be read, saying what and why, and one for each part
    /// that came in repaired.
    pub fn notes(&self) -> Vec<String> {
        let mut out = Vec::new();
        for k in 0..self.parts.len() {
            if let Err(e) = &self.parts[k] {
                let uses = self.times_used(k);
                let used = if uses > 1 { format!(", used {uses} times,") } else { String::new() };
                out.push(format!("left out {}{used}: {e}", self.who(k)));
            }
        }
        for (kind, n) in &self.other_solids {
            out.push(format!("left out {n} {kind}: solids of that kind can't be imported yet. Boundary representations can"));
        }
        for k in 0..self.repaired.len() {
            if !self.repaired[k].is_empty() {
                out.push(format!("repaired {}: {}", self.who(k), self.repaired[k].join("; ")));
            }
        }
        out
    }
}

/// Every distinct solid in a file, each built on its own: see `StepRead`. Only a file that can't be read at all, or has
/// nothing to bring in, is refused.
pub fn read_step_each(text: &str, feature: u32) -> Result<StepRead> {
    let (file, solids, surfaces, others) = loose_contents(text)?;
    each_of(&file, &solids, &surfaces, others, feature)
}

fn each_of(file: &File, solids: &BTreeMap<usize, SolidShells>, surfaces: &BTreeMap<usize, Vec<usize>>, others: OtherSolids, feature: u32) -> Result<StepRead> {
    let placements = Placements::of(file)?;
    let sheets = solids.is_empty();
    let ids: BTreeSet<usize> = if sheets { surfaces.keys().copied().collect() } else { solids.keys().copied().collect() };
    let count = |id: usize| if sheets { surfaces[&id].len() } else { 1 };
    let (structure, order) = structure_of(file, &placements, &ids, &count);
    let total = order.len();
    let mut entities = Vec::with_capacity(total);
    // A file often has one part many times over, each a copy of the others in entities of its own. Built once, it does for
    // all of them, as the same entities can only make the same body. First which are copies, then each of the rest built,
    // on every core at once, as each is built on its own.
    let mut seen: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    let mut twin_of: Vec<Option<usize>> = Vec::with_capacity(total);
    let mut jobs: Vec<(usize, Vec<usize>, usize)> = Vec::new();
    for (k, (id, shell)) in order.iter().enumerate() {
        let shells: Vec<usize> = if sheets { vec![surfaces[id][*shell]] } else { std::iter::once(solids[id].0).chain(solids[id].1.iter().map(|v| v.0)).collect() };
        let (key, size) = content_key_and_size(file, &shells);
        let key = key ^ u64::from(sheets);
        entities.push(if sheets { shells[0] } else { *id });
        let others = seen.entry(key).or_default();
        let twin = others.iter().copied().find(|&j| {
            let theirs: Vec<usize> = if sheets { vec![entities[j]] } else { std::iter::once(solids[&entities[j]].0).chain(solids[&entities[j]].1.iter().map(|v| v.0)).collect() };
            // Voids have a way round as well as entities.
            (sheets || solids[id].1.iter().map(|v| v.1).eq(solids[&entities[j]].1.iter().map(|v| v.1))) && same_content(file, &shells, &theirs)
        });
        others.push(k);
        twin_of.push(twin);
        if twin.is_none() {
            jobs.push((k, shells, size));
        }
    }
    // The biggest first, so that the last to finish isn't a big one started late with every other core idle.
    jobs.sort_by(|a, b| b.2.cmp(&a.2).then(a.0.cmp(&b.0)));
    let built = crate::par::map(
        &jobs,
        |(k, shells, _)| {
            let mut fixes = Vec::new();
            let made = if sheets {
                sheet(file, feature, shells[0])
            } else {
                let (outer, voids) = &solids[&order[*k].0];
                repaired_solid(file, feature, *outer, voids, &mut fixes)
            };
            (made.map(Arc::new), fixes)
        },
        |done| crate::progress::report("solids", done, jobs.len()),
    );
    let mut own: BTreeMap<usize, (Result<Arc<Body>>, Vec<String>)> = jobs.iter().map(|(k, _, _)| *k).zip(built).collect();
    let mut parts: Vec<Result<Arc<Body>>> = Vec::with_capacity(total);
    let mut repaired: Vec<Vec<String>> = Vec::with_capacity(total);
    for k in 0..total {
        match twin_of[k] {
            Some(j) => {
                parts.push(parts[j].clone());
                repaired.push(repaired[j].clone());
            }
            None => {
                let (made, fixes) = own.remove(&k).expect("each part not a copy was built");
                parts.push(made);
                repaired.push(fixes);
            }
        }
    }
    crate::progress::report("solids", total, total);
    let other_solids = others.into_iter().map(|(k, n)| (k.to_string(), n)).collect();
    Ok(StepRead { structure, parts, entities, other_solids, sheets, repaired })
}

/// A hash of everything the entities from `roots` are made of, with each reference standing for where it was first met, so
/// that copies of a part in entities of their own hash the same.
#[cfg(test)]
fn content_key(file: &File, roots: &[usize]) -> u64 {
    content_key_and_size(file, roots).0
}

/// `content_key`, and how many entities it took in, which is roughly how much building it'll take.
fn content_key_and_size(file: &File, roots: &[usize]) -> (u64, usize) {
    use std::hash::Hasher;
    let mut h = crate::hash::FixedHasher::default();
    let mut number: crate::hash::HashMap<usize, u64> = crate::hash::HashMap::default();
    let mut queue: std::collections::VecDeque<usize> = std::collections::VecDeque::new();
    for &r in roots {
        if !number.contains_key(&r) {
            number.insert(r, number.len() as u64);
            queue.push_back(r);
        }
    }
    fn walk(v: &Val, h: &mut crate::hash::FixedHasher, number: &mut crate::hash::HashMap<usize, u64>, queue: &mut std::collections::VecDeque<usize>) {
        match v {
            Val::Ref(r) => {
                let next = number.len() as u64;
                let n = *number.entry(*r).or_insert_with(|| {
                    queue.push_back(*r);
                    next
                });
                h.write_u8(1);
                h.write_u64(n);
            }
            Val::Num(x) => {
                h.write_u8(2);
                h.write_u64(x.to_bits());
            }
            Val::Str(t) => {
                h.write_u8(3);
                h.write(t.as_bytes());
                h.write_u64(t.len() as u64);
            }
            Val::Enum(t) => {
                h.write_u8(4);
                h.write(t.as_bytes());
                h.write_u64(t.len() as u64);
            }
            Val::List(l) => {
                h.write_u8(5);
                h.write_u64(l.len() as u64);
                for x in l {
                    walk(x, h, number, queue);
                }
            }
            Val::Empty => h.write_u8(6),
            Val::Typed(name, l) => {
                h.write_u8(7);
                h.write(name.as_bytes());
                h.write_u64(l.len() as u64);
                for x in l {
                    walk(x, h, number, queue);
                }
            }
        }
    }
    while let Some(id) = queue.pop_front() {
        crate::breaking::look();
        let Some(instance) = file.items.get(&id) else {
            h.write_u8(0);
            continue;
        };
        h.write_u64(instance.len() as u64);
        for (name, args) in instance {
            h.write(name.as_bytes());
            h.write_u64(args.len() as u64);
            for a in args {
                walk(a, &mut h, &mut number, &mut queue);
            }
        }
    }
    (h.finish(), number.len())
}

/// Whether the entities from `a` and from `b` are the same in everything but their numbers, matching one to one.
fn same_content(file: &File, a: &[usize], b: &[usize]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut ab: crate::hash::HashMap<usize, usize> = crate::hash::HashMap::default();
    let mut ba: crate::hash::HashMap<usize, usize> = crate::hash::HashMap::default();
    let mut queue: Vec<(usize, usize)> = Vec::new();
    let mut pair = |x: usize, y: usize, queue: &mut Vec<(usize, usize)>| -> bool {
        match (ab.get(&x), ba.get(&y)) {
            (Some(&y2), Some(&x2)) => y2 == y && x2 == x,
            (None, None) => {
                ab.insert(x, y);
                ba.insert(y, x);
                queue.push((x, y));
                true
            }
            _ => false,
        }
    };
    for (&x, &y) in a.iter().zip(b) {
        if !pair(x, y, &mut queue) {
            return false;
        }
    }
    fn same(u: &Val, v: &Val, pairs: &mut Vec<(usize, usize)>) -> bool {
        match (u, v) {
            (Val::Ref(x), Val::Ref(y)) => {
                pairs.push((*x, *y));
                true
            }
            (Val::Num(x), Val::Num(y)) => x.to_bits() == y.to_bits(),
            (Val::List(x), Val::List(y)) => x.len() == y.len() && x.iter().zip(y).all(|(p, q)| same(p, q, pairs)),
            (Val::Typed(n, x), Val::Typed(m, y)) => n == m && x.len() == y.len() && x.iter().zip(y).all(|(p, q)| same(p, q, pairs)),
            (Val::Empty, Val::Empty) => true,
            (Val::Str(x), Val::Str(y)) | (Val::Enum(x), Val::Enum(y)) => x == y,
            _ => false,
        }
    }
    let mut refs = Vec::new();
    while let Some((x, y)) = queue.pop() {
        let (Some(i), Some(j)) = (file.items.get(&x), file.items.get(&y)) else {
            if file.items.contains_key(&x) != file.items.contains_key(&y) {
                return false;
            }
            continue;
        };
        if i.len() != j.len() {
            return false;
        }
        for ((n, p), (m, q)) in i.iter().zip(j) {
            refs.clear();
            if n != m || p.len() != q.len() || !p.iter().zip(q).all(|(u, v)| same(u, v, &mut refs)) {
                return false;
            }
            for &(rx, ry) in &refs {
                if !pair(rx, ry, &mut queue) {
                    return false;
                }
            }
        }
    }
    true
}

/// The structure of a file, and its distinct solids in order.
fn structure_of(file: &File, placements: &Placements, ids: &BTreeSet<usize>, shells: &dyn Fn(usize) -> usize) -> (StepStructure, Vec<(usize, usize)>) {
    let mut order: Vec<(usize, usize)> = Vec::new();
    let mut instances = Vec::new();
    for (id, at) in placements.placed_solids(ids) {
        for shell in 0..shells(id) {
            let part = order.iter().position(|o| *o == (id, shell)).unwrap_or_else(|| {
                order.push((id, shell));
                order.len() - 1
            });
            instances.push((part, at));
        }
    }
    let names = order.iter().enumerate().map(|(k, (id, _))| placements.name_of(file, *id).unwrap_or_else(|| format!("Part {}", k + 1))).collect();
    (StepStructure { names, instances }, order)
}

/// Reads a file as far as its solids and its surface models' shells, refusing what can't be brought in.
fn contents_of(text: &str) -> Result<(File, BTreeMap<usize, SolidShells>, BTreeMap<usize, Vec<usize>>)> {
    let (file, solids, surfaces, others) = loose_contents(text)?;
    if !others.is_empty() {
        let list: Vec<String> = others.iter().map(|(n, c)| format!("{c} {n}")).collect();
        return Err(Error::Unsupported(format!("this file has solids of kinds that can't be imported yet: {}. Boundary representations can", list.join(", "))));
    }
    // Refuse everything at once, naming it all, before doing any work.
    let mut shells: Vec<usize> = solids.values().flat_map(|(o, v)| std::iter::once(*o).chain(v.iter().map(|x| x.0))).collect();
    // With solids in the file, its other surfaces aren't brought in unless they're asked for.
    if solids.is_empty() {
        shells.extend(surfaces.values().flatten().copied());
    }
    let missing = unsupported_surfaces(&file, &shells);
    if !missing.is_empty() {
        let list: Vec<String> = missing.iter().map(|(n, c)| format!("{c} on {n}")).collect();
        return Err(Error::Unsupported(format!(
            "this file has faces on surfaces that can't be imported yet: {}. Planes, cylinders, cones, spheres, tori and curves swept along a line or around an axis can",
            list.join(", ")
        )));
    }
    Ok((file, solids, surfaces))
}

/// Solids of kinds that aren't read here, by kind, with how many of each.
type OtherSolids = BTreeMap<&'static str, usize>;

/// Reads a file as far as its solids and its surface models' shells, and how many solids of other kinds it has. Only a
/// file with nothing in it at all is refused.
fn loose_contents(text: &str) -> Result<(File, BTreeMap<usize, SolidShells>, BTreeMap<usize, Vec<usize>>, OtherSolids)> {
    let items = parse(text)?;
    let (length, angle) = units(&items)?;
    let file = File { items, length, angle };
    // A solid of a kind that isn't read here mustn't quietly go missing from the part.
    const OTHER_SOLIDS: [&str; 13] = [
        "CSG_SOLID", "BOOLEAN_RESULT", "EXTRUDED_AREA_SOLID", "REVOLVED_AREA_SOLID", "EXTRUDED_FACE_SOLID", "REVOLVED_FACE_SOLID", "SOLID_REPLICA", "FACETED_BREP_WITH_VOIDS",
        "BLOCK", "RIGHT_ANGULAR_WEDGE", "RIGHT_CIRCULAR_CONE", "RIGHT_CIRCULAR_CYLINDER", "SWEPT_DISK_SOLID",
    ];
    let mut others: OtherSolids = BTreeMap::new();
    // The solids, in file order.
    let mut solids: BTreeMap<usize, SolidShells> = BTreeMap::new();
    let mut surfaces: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (&id, instance) in file.items.iter() {
        crate::breaking::look();
        for (name, args) in instance {
            match name.as_str() {
                "SHELL_BASED_SURFACE_MODEL" => {
                    let shells = File::list(args.get(1))?.iter().map(|s| File::id(Some(s))).collect::<Result<Vec<usize>>>()?;
                    surfaces.insert(id, shells);
                }
                "MANIFOLD_SOLID_BREP" | "FACETED_BREP" => {
                    solids.insert(id, (File::id(args.get(1))?, Vec::new()));
                }
                "BREP_WITH_VOIDS" => {
                    let mut voids = Vec::new();
                    for v in File::list(args.get(2))? {
                        let vid = File::id(Some(v))?;
                        if file.has(vid, "ORIENTED_CLOSED_SHELL") {
                            let o = file.part(vid, "ORIENTED_CLOSED_SHELL")?;
                            voids.push((File::id(o.get(2))?, !File::truth(o.get(3))?));
                        } else {
                            voids.push((vid, false));
                        }
                    }
                    solids.insert(id, (File::id(args.get(1))?, voids));
                }
                other => {
                    if let Some(kind) = OTHER_SOLIDS.iter().find(|k| **k == other) {
                        *others.entry(kind).or_insert(0) += 1;
                    }
                }
            }
        }
    }
    // Construction geometry isn't part of the shape, and OpenCASCADE leaves it out too.
    for instance in file.items.values() {
        for (name, args) in instance {
            if name == "CONSTRUCTIVE_GEOMETRY_REPRESENTATION" {
                for item in File::list(args.get(1)).unwrap_or(&[]) {
                    if let Ok(id) = File::id(Some(item)) {
                        surfaces.remove(&id);
                    }
                }
            }
        }
    }
    if solids.is_empty() && surfaces.is_empty() {
        if !others.is_empty() {
            let list: Vec<String> = others.iter().map(|(n, c)| format!("{c} {n}")).collect();
            return Err(Error::Unsupported(format!("this file has solids of kinds that can't be imported yet: {}. Boundary representations can", list.join(", "))));
        }
        let surface_model = file.items.values().any(|i| i.iter().any(|(n, _)| n == "GEOMETRIC_CURVE_SET" || n == "CURVE_BOUNDED_SURFACE"));
        return Err(if surface_model {
            Error::Unsupported("this file holds surfaces or curves, not closed solids".into())
        } else {
            bad("it has no solids in it")
        });
    }
    Ok((file, solids, surfaces, others))
}

#[cfg(test)]
mod tests {
    use super::{content_key, decoded, parse, same_content, File};

    #[test]
    fn copies_are_the_same_entity_for_entity_and_nothing_else_is() {
        let text = "DATA;\n\
            #1=CARTESIAN_POINT('',(0.,0.,0.));#2=CARTESIAN_POINT('',(1.,2.,3.));#3=POLY_LOOP('',(#1,#2));\n\
            #4=CARTESIAN_POINT('',(0.,0.,0.));#5=CARTESIAN_POINT('',(1.,2.,3.));#6=POLY_LOOP('',(#4,#5));\n\
            #7=CARTESIAN_POINT('',(0.,0.,0.));#8=CARTESIAN_POINT('',(1.,2.,3.0000001));#9=POLY_LOOP('',(#7,#8));\n\
            #10=POLY_LOOP('',(#4,#4));#11=POLY_LOOP('',(#1,#2,#1));#12=CARTESIAN_POINT('x',(0.,0.,0.));#13=POLY_LOOP('',(#12,#2));\n\
            ENDSEC;";
        let file = File { items: parse(text).unwrap(), length: 1.0, angle: 1.0 };
        assert!(same_content(&file, &[3], &[6]));
        assert_eq!(content_key(&file, &[3]), content_key(&file, &[6]));
        // A number a hair off, one point used twice, a longer list, and a different name aren't the same.
        for other in [9, 10, 11, 13] {
            assert!(!same_content(&file, &[3], &[other]), "#{other}");
        }
        assert_ne!(content_key(&file, &[3]), content_key(&file, &[9]));
    }

    #[test]
    fn strings_have_their_escapes_read() {
        assert_eq!(decoded(br"Skizzen Zahnr\X\E4der"), "Skizzen Zahnr\u{e4}der");
        assert_eq!(decoded(br"\X2\00C400D6\X0\ und \X2\03A9\X0\."), "\u{c4}\u{d6} und \u{3a9}.");
        assert_eq!(decoded(br"\X4\0001F600\X0\!"), "\u{1f600}!");
        assert_eq!(decoded(br"a\\b \S\d \PA\c"), "a\\b \u{e4} c");
        assert_eq!(decoded("plain \u{e4}".as_bytes()), "plain \u{e4}");
        // One that never ends takes what there is.
        assert_eq!(decoded(br"x\X2\00E4"), "x\u{e4}");
    }
}
