//! A built STEP import as bytes, so that opening a document again needn't read and build the file again. What's kept is each
//! distinct part, exactly as it was built, with its measurements and a display mesh, and each use of it with its name.
//!
//! It's a cache and not a file format: the STEP text stays what a document holds, and bytes that are damaged, cut off, or
//! written by another version or for another kind of machine are refused, for the import to be done again. A body is checked
//! before it's written, not when it's read, as checking takes longer than reading.
//!
//! **Raise `VERSION` whenever the same STEP text would give other bytes,** so not only when the layout here changes, but when
//! importing, naming, measuring or meshing does. `tests/m33_saved.rs` holds a hash of some, and fails until it's raised.
//!
//! After the header come three streams: whole numbers, floats, and the meshes' 32-bit words. Every float of a body is written
//! bit for bit, the first bytes of all of them together, then the second ones, and so on, which compresses better. Splines,
//! patches, plane curves and traced curves are written once each and referred to by number, whether they were shared in memory
//! or only equal. What the kernel works out from them when they're made (a spline's spans, a patch's cells) isn't written but
//! worked out again, and what it works out when first wanted (hints, a patch's leaves) is left for then.

use crate::curve::{Curve, SampledCurve};
use crate::hash::HashMap;
use crate::mass::MassProps;
use crate::math::*;
use crate::patch::Patch;
use crate::spline::{PlaneCurve, Spline};
use crate::surface::{Chart, Surface};
use crate::tess::Mesh;
use crate::topo::{Body, Coedge, CopyStep, Edge, Face, FaceOrigin, FaceTag};
use crate::validate::Report;
use std::fmt;
use std::sync::Arc;

/// See the notes above for when to raise this.
pub const VERSION: u32 = 1;

const MAGIC: &[u8; 8] = b"csSAVED\n";
/// Magic, version, target, the text's SHA-256, feature, mode, the length of each stream, and the checksum.
const HEADER: usize = 88;

/// The kind of machine: sines and the like can differ in their last bit from one to another, and so can what's built with them.
const TARGET: u32 = if cfg!(target_arch = "wasm32") {
    1
} else if cfg!(target_arch = "x86_64") {
    2
} else if cfg!(target_arch = "aarch64") {
    3
} else {
    0
};

/// Why a saved import can't be used, or can't be made. Whichever it is, the import can still be done from its text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SavedError {
    /// Written by another version.
    Version { found: u32, wanted: u32 },
    /// Written on another kind of machine.
    Target,
    /// Shorter than it says it is.
    CutOff,
    /// Not a saved import, or not as it was written.
    Damaged,
    /// This can't be saved, and why.
    NotSaveable(String),
}

impl fmt::Display for SavedError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SavedError::Version { found, wanted } => write!(f, "this saved import is of version {found}, and this kernel reads version {wanted}: import the file again"),
            SavedError::Target => write!(f, "this saved import was made on another kind of machine: import the file again"),
            SavedError::CutOff => write!(f, "this saved import is cut off: import the file again"),
            SavedError::Damaged => write!(f, "this saved import is damaged: import the file again"),
            SavedError::NotSaveable(why) => write!(f, "this import can't be saved: {why}"),
        }
    }
}

impl std::error::Error for SavedError {}

/// What a saved import is of, which is all of what the result depends on.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Header {
    /// The STEP text's SHA-256, as 64 lower-case hex digits.
    pub sha256: String,
    /// The feature, whose number is in its faces' names.
    pub feature: u32,
    /// How it's brought in. 0 is each part as a body of its own, which is the only way saved so far.
    pub mode: u32,
}

/// What a summary says of a part, which takes far longer to work out than to read.
#[derive(Clone, Debug)]
pub struct Facts {
    pub props: MassProps,
    pub report: Report,
    /// Points on it reaching as far as its mesh.
    pub points: Vec<Vec3>,
}

#[derive(Clone, Debug)]
pub struct Part {
    pub body: Arc<Body>,
    pub facts: Facts,
    /// The chord it was meshed to, and the mesh, whose points and normals are kept to 32 bits: it's only for showing.
    pub mesh: Option<(f64, Arc<Mesh>)>,
}

/// One use of a part: its number among all the uses in the file, the part, and where it goes.
#[derive(Clone, Debug)]
pub struct Use {
    pub index: u32,
    pub part: usize,
    pub at: Frame,
    pub name: Option<String>,
}

#[derive(Clone, Debug)]
pub struct SavedImport {
    pub header: Header,
    pub parts: Vec<Part>,
    pub uses: Vec<Use>,
    /// What the import had to say, such as what it left out.
    pub notes: Vec<String>,
}

/// A checksum of eight bytes at a time in four lanes: it finds damage, and isn't meant to withstand an attack.
fn checksum(bytes: &[u8]) -> u64 {
    const K: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut lanes = [1u64, 2, 3, 4];
    let mut chunks = bytes.chunks_exact(32);
    for c in &mut chunks {
        for (k, lane) in lanes.iter_mut().enumerate() {
            let word = u64::from_le_bytes(c[k * 8..k * 8 + 8].try_into().unwrap());
            *lane = (lane.rotate_left(29) ^ word).wrapping_mul(K);
        }
    }
    let mut sum = bytes.len() as u64;
    for b in chunks.remainder() {
        sum = (sum.rotate_left(5) ^ *b as u64).wrapping_mul(K);
    }
    for lane in lanes {
        sum = (sum.rotate_left(29) ^ lane ^ (lane >> 31)).wrapping_mul(K);
    }
    sum ^ (sum >> 32)
}

// ----- Writing -----

#[derive(Default)]
struct Writer {
    whole: Vec<u8>,
    floats: Vec<f64>,
    /// Where each shared thing was written, by its address, and by its content.
    by_place: HashMap<(u8, usize), usize>,
    by_content: HashMap<(u8, Vec<u64>), usize>,
    count: [usize; 4],
}

const SPLINE: u8 = 0;
const PLANE_CURVE: u8 = 1;
const PATCH: u8 = 2;
const TRACED: u8 = 3;

impl Writer {
    fn int(&mut self, mut n: usize) {
        loop {
            if n < 128 {
                self.whole.push(n as u8);
                return;
            }
            self.whole.push(n as u8 | 128);
            n >>= 7;
        }
    }

    fn float(&mut self, x: f64) {
        self.floats.push(x);
    }

    fn list(&mut self, xs: &[f64]) {
        self.int(xs.len());
        xs.iter().for_each(|x| self.float(*x));
    }

    fn text(&mut self, t: &str) {
        self.int(t.len());
        t.bytes().for_each(|b| self.int(b as usize));
    }

    fn vec3(&mut self, p: Vec3) {
        self.float(p.x);
        self.float(p.y);
        self.float(p.z);
    }

    fn vecs(&mut self, ps: &[Vec3]) {
        self.int(ps.len());
        ps.iter().for_each(|p| self.vec3(*p));
    }

    fn frame(&mut self, f: &Frame) {
        [f.origin, f.x, f.y, f.z].into_iter().for_each(|v| self.vec3(v));
    }

    fn weights(&mut self, ws: &[f64]) {
        if ws.iter().all(|w| w.to_bits() == 1f64.to_bits()) {
            self.int(0);
        } else {
            self.list(ws);
        }
    }

    /// Writes something shared once, right where it's first used, and a reference to it anywhere after. 0 says it's new.
    fn shared(&mut self, table: u8, place: usize, content: impl FnOnce() -> Vec<u64>, write: impl FnOnce(&mut Writer)) {
        let found = self.by_place.get(&(table, place)).copied();
        let found = match found {
            Some(at) => Some(at),
            None => {
                let content = (table, content());
                let found = self.by_content.get(&content).copied();
                if let Some(at) = found {
                    self.by_place.insert((table, place), at);
                } else {
                    // Its number is only known once what's inside it is written, as the reader's is.
                    self.int(0);
                    write(self);
                    let at = self.count[table as usize];
                    self.count[table as usize] += 1;
                    self.by_place.insert((table, place), at);
                    self.by_content.insert(content, at);
                    return;
                }
                found
            }
        };
        self.int(found.unwrap() + 1);
    }

    fn spline_data(&mut self, s: &Spline) {
        self.int(s.degree());
        self.list(s.knots());
        self.vecs(s.points());
        self.weights(s.weights());
    }

    fn surface(&mut self, s: &Surface) {
        let kind = match s {
            Surface::Plane(_) => 0,
            Surface::Cylinder { .. } => 1,
            Surface::Cone { .. } => 2,
            Surface::Sphere { .. } => 3,
            Surface::Torus { .. } => 4,
            Surface::Extruded { .. } => 5,
            Surface::Revolved { .. } => 6,
            Surface::Free { .. } => 7,
        };
        self.int(kind);
        self.frame(s.frame());
        match s {
            Surface::Plane(_) => {}
            Surface::Cylinder { radius, .. } | Surface::Sphere { radius, .. } => self.float(*radius),
            Surface::Cone { radius, half_angle, .. } => {
                self.float(*radius);
                self.float(*half_angle);
            }
            Surface::Torus { major, minor, .. } => {
                self.float(*major);
                self.float(*minor);
            }
            Surface::Extruded { curve, .. } | Surface::Revolved { curve, .. } => self.shared(
                PLANE_CURVE,
                Arc::as_ptr(curve) as usize,
                || {
                    let mut bits = Vec::new();
                    curve.every_bit(&mut bits);
                    bits
                },
                |w| w.spline_data(&curve.spline),
            ),
            Surface::Free { patch, .. } => self.shared(
                PATCH,
                Arc::as_ptr(patch) as usize,
                || {
                    let mut bits = Vec::new();
                    patch.every_bit(&mut bits);
                    bits
                },
                |w| {
                    w.int(patch.degree().0);
                    w.int(patch.degree().1);
                    w.list(patch.knots().0);
                    w.list(patch.knots().1);
                    w.int(patch.count().0);
                    w.int(patch.count().1);
                    w.vecs(patch.points());
                    w.weights(patch.weights());
                    w.float(patch.offset());
                },
            ),
        }
    }

    fn curve(&mut self, c: &Curve) {
        match c {
            Curve::Line { origin, dir } => {
                self.int(0);
                self.vec3(*origin);
                self.vec3(*dir);
            }
            Curve::Circle { frame, radius } => {
                self.int(1);
                self.frame(frame);
                self.float(*radius);
            }
            Curve::Ellipse { frame, major, minor } => {
                self.int(2);
                self.frame(frame);
                self.float(*major);
                self.float(*minor);
            }
            Curve::Sampled(s) => {
                self.int(3);
                self.shared(
                    TRACED,
                    Arc::as_ptr(s) as usize,
                    || {
                        let mut bits = Vec::new();
                        curve_bits(c, &mut bits);
                        bits
                    },
                    |w| {
                        w.vecs(&s.points);
                        s.tangents.iter().for_each(|t| w.vec3(*t));
                        w.surface(&s.surfaces.0);
                        w.surface(&s.surfaces.1);
                    },
                );
            }
            Curve::Spline(s) => {
                self.int(4);
                self.shared(
                    SPLINE,
                    Arc::as_ptr(s) as usize,
                    || {
                        let mut bits = Vec::new();
                        s.every_bit(&mut bits);
                        bits
                    },
                    |w| w.spline_data(s),
                );
            }
        }
    }

    fn body(&mut self, b: &Body) {
        self.vecs(&b.vertices);
        self.int(b.edges.len());
        for e in &b.edges {
            self.curve(&e.curve);
            self.float(e.t0);
            self.float(e.t1);
            self.int(e.v0);
            self.int(e.v1);
        }
        self.int(b.faces.len());
        for f in &b.faces {
            self.surface(&f.surface);
            self.int(f.flipped as usize);
            // Most kinds of face leave most of the chart as it comes.
            let plain = Chart::default();
            let same_frame = frame_bits(&f.chart.frame) == frame_bits(&plain.frame);
            let same_centre = f.chart.u0.to_bits() == 0 && f.chart.v0.to_bits() == 0;
            self.int(same_frame as usize | (same_centre as usize) << 1);
            if !same_frame {
                self.frame(&f.chart.frame);
            }
            if !same_centre {
                self.float(f.chart.u0);
                self.float(f.chart.v0);
            }
            self.int(f.loops.len());
            for l in &f.loops {
                self.int(l.len());
                for c in l {
                    self.int(c.edge << 1 | c.reversed as usize);
                }
            }
            self.int(f.tag.feature as usize);
            self.int(f.tag.slot as usize);
            self.int(f.origin.copies.len());
            for c in &f.origin.copies {
                self.int(c.feature as usize);
                self.int(c.index as usize);
            }
            self.int(f.origin.between.len());
            for t in &f.origin.between {
                self.int(t.feature as usize);
                self.int(t.slot as usize);
            }
        }
        self.int(b.shells.len());
        for s in &b.shells {
            self.int(s.len());
            s.iter().for_each(|f| self.int(*f));
        }
        self.float(b.tolerance);
        self.int(b.sheet as usize);
    }
}

/// The bytes, or why there can't be any.
pub fn write(saved: &SavedImport) -> Result<Vec<u8>, SavedError> {
    let bad = |why: &str| SavedError::NotSaveable(why.to_string());
    let digest = unhex(&saved.header.sha256).ok_or_else(|| bad("its text's SHA-256 isn't 64 hex digits"))?;
    if saved.uses.iter().any(|u| u.part >= saved.parts.len()) {
        return Err(bad("a use of a part that isn't there"));
    }
    let mut w = Writer::default();
    w.int(saved.parts.len());
    for p in &saved.parts {
        w.body(&p.body);
        let Facts { props, report, points } = &p.facts;
        w.float(props.volume);
        w.float(props.area);
        w.float(props.volume_error);
        [report.vertices, report.edges, report.faces, report.shells, report.genus.len()].iter().chain(&report.genus).for_each(|n| w.int(*n));
        w.vecs(points);
        w.int(p.mesh.is_some() as usize);
        if let Some((chord, _)) = &p.mesh {
            w.float(*chord);
        }
    }
    w.int(saved.uses.len());
    for u in &saved.uses {
        w.int(u.index as usize);
        w.int(u.part);
        w.frame(&u.at);
        w.int(u.name.is_some() as usize);
        if let Some(name) = &u.name {
            w.text(name);
        }
    }
    w.int(saved.notes.len());
    saved.notes.iter().for_each(|n| w.text(n));
    let words = mesh_words(saved.parts.iter().filter_map(|p| p.mesh.as_ref()).map(|(_, m)| m.as_ref())).ok_or_else(|| bad("a mesh is too large"))?;
    let n = w.floats.len();
    let mut out = Vec::with_capacity(HEADER + w.whole.len() + n * 8 + words.len() * 4);
    out.extend_from_slice(MAGIC);
    [VERSION, TARGET].iter().for_each(|x| out.extend_from_slice(&x.to_le_bytes()));
    out.extend_from_slice(&digest);
    [saved.header.feature, saved.header.mode].iter().for_each(|x| out.extend_from_slice(&x.to_le_bytes()));
    [w.whole.len(), n, words.len()].iter().for_each(|x| out.extend_from_slice(&(*x as u64).to_le_bytes()));
    out.extend_from_slice(&[0; 8]);
    out.extend_from_slice(&w.whole);
    for k in 0..8 {
        out.extend(w.floats.iter().map(|x| x.to_le_bytes()[k]));
    }
    words.iter().for_each(|x| out.extend_from_slice(&x.to_le_bytes()));
    let sum = sum_of(&out);
    out[HEADER - 8..HEADER].copy_from_slice(&sum.to_le_bytes());
    Ok(out)
}

fn sum_of(bytes: &[u8]) -> u64 {
    checksum(&bytes[HEADER..]) ^ checksum(&bytes[..HEADER - 8])
}

fn unhex(text: &str) -> Option<[u8; 32]> {
    let digits = text.bytes().map(|b| (b as char).to_digit(16).filter(|_| !b.is_ascii_uppercase())).collect::<Option<Vec<u32>>>()?;
    if digits.len() != 64 {
        return None;
    }
    Some(std::array::from_fn(|k| (digits[2 * k] << 4 | digits[2 * k + 1]) as u8))
}

// ----- Reading -----

struct Reader<'a> {
    whole: &'a [u8],
    floats: &'a [u8],
    at: usize,
    splines: Vec<Arc<Spline>>,
    plane_curves: Vec<Arc<PlaneCurve>>,
    patches: Vec<Arc<Patch>>,
    traced: Vec<Arc<SampledCurve>>,
}

impl Reader<'_> {
    fn int(&mut self) -> Option<usize> {
        let mut n = 0u64;
        for k in 0..10 {
            let (&b, rest) = self.whole.split_first()?;
            self.whole = rest;
            n |= ((b & 127) as u64) << (7 * k);
            if b < 128 {
                return usize::try_from(n).ok();
            }
        }
        None
    }

    fn small(&mut self) -> Option<u32> {
        u32::try_from(self.int()?).ok()
    }

    /// How many things follow. Each takes at least a byte, so a count beyond the bytes left is damage, and nothing is set
    /// aside for it.
    fn count(&mut self) -> Option<usize> {
        let n = self.int()?;
        (n <= self.whole.len() + (self.floats.len() / 8).saturating_sub(self.at)).then_some(n)
    }

    fn float(&mut self) -> Option<f64> {
        let n = self.floats.len() / 8;
        if self.at >= n {
            return None;
        }
        let bytes = std::array::from_fn(|k| self.floats[k * n + self.at]);
        self.at += 1;
        Some(f64::from_le_bytes(bytes))
    }

    fn text(&mut self) -> Option<String> {
        let n = self.count()?;
        let bytes = (0..n).map(|_| u8::try_from(self.int()?).ok()).collect::<Option<Vec<u8>>>()?;
        String::from_utf8(bytes).ok()
    }

    fn list(&mut self) -> Option<Vec<f64>> {
        let n = self.count()?;
        (0..n).map(|_| self.float()).collect()
    }

    fn vec3(&mut self) -> Option<Vec3> {
        Some(v3(self.float()?, self.float()?, self.float()?))
    }

    fn some_vecs(&mut self, n: usize) -> Option<Vec<Vec3>> {
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            out.push(self.vec3()?);
        }
        Some(out)
    }

    fn vecs(&mut self) -> Option<Vec<Vec3>> {
        let n = self.count()?;
        self.some_vecs(n)
    }

    fn frame(&mut self) -> Option<Frame> {
        Some(Frame { origin: self.vec3()?, x: self.vec3()?, y: self.vec3()?, z: self.vec3()? })
    }

    fn weights(&mut self, n: usize) -> Option<Vec<f64>> {
        let ws = self.list()?;
        Some(if ws.is_empty() { vec![1.0; n] } else { ws })
    }

    fn spline_data(&mut self) -> Option<Spline> {
        let degree = self.int()?;
        let knots = self.list()?;
        let points = self.vecs()?;
        let weights = self.weights(points.len())?;
        Spline::new(degree, knots, points, weights).ok()
    }

    fn surface(&mut self) -> Option<Surface> {
        let kind = self.int()?;
        let frame = self.frame()?;
        Some(match kind {
            0 => Surface::Plane(frame),
            1 => Surface::Cylinder { frame, radius: self.float()? },
            2 => Surface::Cone { frame, radius: self.float()?, half_angle: self.float()? },
            3 => Surface::Sphere { frame, radius: self.float()? },
            4 => Surface::Torus { frame, major: self.float()?, minor: self.float()? },
            5 | 6 => {
                let at = self.int()?;
                if at == 0 {
                    let made = Arc::new(PlaneCurve::new(self.spline_data()?));
                    self.plane_curves.push(made);
                }
                let curve = if at == 0 { self.plane_curves.last()? } else { self.plane_curves.get(at - 1)? }.clone();
                if kind == 5 { Surface::Extruded { frame, curve } } else { Surface::Revolved { frame, curve } }
            }
            7 => {
                let at = self.int()?;
                if at == 0 {
                    let degree = (self.int()?, self.int()?);
                    let knots = (self.list()?, self.list()?);
                    let count = (self.int()?, self.int()?);
                    let points = self.vecs()?;
                    if count.0.checked_mul(count.1)? != points.len() || points.is_empty() {
                        return None;
                    }
                    let weights = self.weights(points.len())?;
                    let offset = self.float()?;
                    let mut made = Patch::new(degree, knots, count, points, weights).ok()?;
                    if offset != 0.0 {
                        made = made.moved_by(offset).ok()?;
                    }
                    self.patches.push(Arc::new(made));
                }
                Surface::Free { frame, patch: if at == 0 { self.patches.last()? } else { self.patches.get(at - 1)? }.clone() }
            }
            _ => return None,
        })
    }

    fn curve(&mut self) -> Option<Curve> {
        Some(match self.int()? {
            0 => Curve::Line { origin: self.vec3()?, dir: self.vec3()? },
            1 => Curve::Circle { frame: self.frame()?, radius: self.float()? },
            2 => Curve::Ellipse { frame: self.frame()?, major: self.float()?, minor: self.float()? },
            3 => {
                let at = self.int()?;
                if at == 0 {
                    let points = self.vecs()?;
                    if points.len() < 2 {
                        return None;
                    }
                    let tangents = self.some_vecs(points.len())?;
                    let surfaces = (self.surface()?, self.surface()?);
                    self.traced.push(Arc::new(SampledCurve::new(points, tangents, surfaces)));
                }
                Curve::Sampled(if at == 0 { self.traced.last()? } else { self.traced.get(at - 1)? }.clone())
            }
            4 => {
                let at = self.int()?;
                if at == 0 {
                    let made = Arc::new(self.spline_data()?);
                    self.splines.push(made);
                }
                Curve::Spline(if at == 0 { self.splines.last()? } else { self.splines.get(at - 1)? }.clone())
            }
            _ => return None,
        })
    }

    fn body(&mut self) -> Option<Body> {
        let vertices = self.vecs()?;
        let n = self.count()?;
        let mut edges = Vec::with_capacity(n);
        for _ in 0..n {
            let curve = self.curve()?;
            let e = Edge { curve, t0: self.float()?, t1: self.float()?, v0: self.int()?, v1: self.int()? };
            if e.v0.max(e.v1) >= vertices.len() {
                return None;
            }
            edges.push(e);
        }
        let n = self.count()?;
        let mut faces = Vec::with_capacity(n);
        for _ in 0..n {
            let surface = self.surface()?;
            let flipped = self.int()? != 0;
            let left = self.int()?;
            let mut chart = Chart::default();
            if left & 1 == 0 {
                chart.frame = self.frame()?;
            }
            if left & 2 == 0 {
                chart.u0 = self.float()?;
                chart.v0 = self.float()?;
            }
            let mut loops = Vec::with_capacity(1);
            for _ in 0..self.count()? {
                let n = self.count()?;
                let mut list = Vec::with_capacity(n);
                for _ in 0..n {
                    let c = self.int()?;
                    if c >> 1 >= edges.len() {
                        return None;
                    }
                    list.push(Coedge { edge: c >> 1, reversed: c & 1 == 1 });
                }
                loops.push(list);
            }
            let tag = FaceTag { feature: self.small()?, slot: self.small()? };
            let mut origin = FaceOrigin::default();
            for _ in 0..self.count()? {
                origin.copies.push(CopyStep { feature: self.small()?, index: self.small()? });
            }
            for _ in 0..self.count()? {
                origin.between.push(FaceTag { feature: self.small()?, slot: self.small()? });
            }
            faces.push(Face { surface, flipped, chart, loops, tag, origin });
        }
        let mut shells = Vec::new();
        for _ in 0..self.count()? {
            let n = self.count()?;
            let list = (0..n).map(|_| self.int().filter(|f| *f < faces.len())).collect::<Option<Vec<usize>>>()?;
            shells.push(list);
        }
        Some(Body { vertices, edges, faces, shells, tolerance: self.float()?, sheet: self.int()? != 0 })
    }
}

/// What a saved import is of, from its first bytes: that it's one this kernel can read, not that all of it is there.
pub fn header(bytes: &[u8]) -> Result<Header, SavedError> {
    let magic = &bytes[..bytes.len().min(MAGIC.len())];
    if !MAGIC.starts_with(magic) {
        return Err(SavedError::Damaged);
    }
    let word = |at: usize| bytes.get(at..at + 4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]])).ok_or(SavedError::CutOff);
    // The version comes before anything else is looked at, as another version can have the rest otherwise.
    let found = word(8)?;
    if found != VERSION {
        return Err(SavedError::Version { found, wanted: VERSION });
    }
    if word(12)? != TARGET {
        return Err(SavedError::Target);
    }
    if bytes.len() < HEADER {
        return Err(SavedError::CutOff);
    }
    Ok(Header { sha256: bytes[16..48].iter().map(|b| format!("{b:02x}")).collect(), feature: word(48)?, mode: word(52)? })
}

/// What was written, none of it borrowed from the bytes.
pub fn read(bytes: &[u8]) -> Result<SavedImport, SavedError> {
    let header = header(bytes)?;
    let word = |at: usize| u64::from_le_bytes(std::array::from_fn(|k| bytes[at + k]));
    let length = |at: usize| usize::try_from(word(at)).map_err(|_| SavedError::Damaged);
    let (whole, floats, words) = (length(56)?, length(64)?, length(72)?);
    let ends = || {
        let floats_end = HEADER.checked_add(whole)?.checked_add(floats.checked_mul(8)?)?;
        Some((HEADER + whole, floats_end, floats_end.checked_add(words.checked_mul(4)?)?))
    };
    let (whole_end, floats_end, end) = ends().ok_or(SavedError::Damaged)?;
    if bytes.len() < end {
        return Err(SavedError::CutOff);
    }
    if bytes.len() > end || sum_of(bytes) != word(HEADER - 8) {
        return Err(SavedError::Damaged);
    }
    let r = Reader { whole: &bytes[HEADER..whole_end], floats: &bytes[whole_end..floats_end], at: 0, splines: Vec::new(), plane_curves: Vec::new(), patches: Vec::new(), traced: Vec::new() };
    contents(header, r, &bytes[floats_end..]).ok_or(SavedError::Damaged)
}

fn contents(header: Header, mut r: Reader, meshes: &[u8]) -> Option<SavedImport> {
    let mut out = SavedImport { header, parts: Vec::new(), uses: Vec::new(), notes: Vec::new() };
    let mut meshes = Words(meshes);
    for _ in 0..r.count()? {
        let body = Arc::new(r.body()?);
        let props = MassProps { volume: r.float()?, area: r.float()?, volume_error: r.float()? };
        let (vertices, edges, faces, shells) = (r.int()?, r.int()?, r.int()?, r.int()?);
        let n = r.count()?;
        let genus = (0..n).map(|_| r.int()).collect::<Option<Vec<usize>>>()?;
        let facts = Facts { props, report: Report { vertices, edges, faces, shells, genus }, points: r.vecs()? };
        let mesh = if r.int()? != 0 { Some((r.float()?, Arc::new(meshes.mesh(body.faces.len())?))) } else { None };
        out.parts.push(Part { body, facts, mesh });
    }
    for _ in 0..r.count()? {
        let (index, part, at) = (r.small()?, r.int()?, r.frame()?);
        if part >= out.parts.len() {
            return None;
        }
        let name = if r.int()? != 0 { Some(r.text()?) } else { None };
        out.uses.push(Use { index, part, at, name });
    }
    for _ in 0..r.count()? {
        let note = r.text()?;
        out.notes.push(note);
    }
    (r.whole.is_empty() && r.at * 8 == r.floats.len() && meshes.0.is_empty()).then_some(out)
}

// ----- Display meshes -----

/// Every mesh as a run of 32-bit words, one after another.
fn mesh_words<'a>(meshes: impl Iterator<Item = &'a Mesh>) -> Option<Vec<u32>> {
    let mut words: Vec<u32> = Vec::new();
    let vecs = |words: &mut Vec<u32>, list: &[Vec3]| list.iter().for_each(|p| words.extend([p.x, p.y, p.z].map(|x| (x as f32).to_bits())));
    for m in meshes {
        for n in [m.positions.len(), m.triangles.len(), m.edge_lines.len()] {
            words.push(u32::try_from(n).ok()?);
        }
        vecs(&mut words, &m.positions);
        vecs(&mut words, &m.normals);
        words.extend(m.triangles.iter().flatten());
        words.extend(&m.face_of_triangle);
        for line in &m.edge_lines {
            words.push(u32::try_from(line.len()).ok()?);
            vecs(&mut words, line);
        }
    }
    Some(words)
}

struct Words<'a>(&'a [u8]);

impl Words<'_> {
    fn next(&mut self) -> Option<u32> {
        let (word, rest) = self.0.split_first_chunk::<4>()?;
        self.0 = rest;
        Some(u32::from_le_bytes(*word))
    }

    /// Whether this many words are still there, before room is made for them.
    fn has(&self, n: usize, each: usize) -> Option<()> {
        (n.checked_mul(each)? <= self.0.len() / 4).then_some(())
    }

    fn vecs(&mut self, n: usize) -> Option<Vec<Vec3>> {
        self.has(n, 3)?;
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            let mut one = || self.next().map(|w| f32::from_bits(w) as f64);
            out.push(v3(one()?, one()?, one()?));
        }
        Some(out)
    }

    fn mesh(&mut self, faces: usize) -> Option<Mesh> {
        let (n, t, l) = (self.next()? as usize, self.next()? as usize, self.next()? as usize);
        let (positions, normals) = (self.vecs(n)?, self.vecs(n)?);
        self.has(t, 4)?;
        let mut triangles = Vec::with_capacity(t);
        for _ in 0..t {
            let triangle = [self.next()?, self.next()?, self.next()?];
            if triangle.iter().any(|k| *k as usize >= n) {
                return None;
            }
            triangles.push(triangle);
        }
        let face_of_triangle = (0..t).map(|_| self.next().filter(|f| (*f as usize) < faces)).collect::<Option<Vec<u32>>>()?;
        self.has(l, 1)?;
        let mut edge_lines = Vec::with_capacity(l);
        for _ in 0..l {
            let k = self.next()? as usize;
            edge_lines.push(self.vecs(k)?);
        }
        Some(Mesh { positions, normals, triangles, face_of_triangle, edge_lines })
    }
}

// ----- Comparing -----

fn put(out: &mut Vec<u64>, p: Vec3) {
    out.extend([p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]);
}

fn frame_bits(f: &Frame) -> [u64; 12] {
    let mut out = Vec::with_capacity(12);
    [f.origin, f.x, f.y, f.z].into_iter().for_each(|v| put(&mut out, v));
    out.try_into().unwrap()
}

fn surface_bits(s: &Surface, out: &mut Vec<u64>) {
    out.extend(frame_bits(s.frame()));
    match s {
        Surface::Plane(_) => out.push(0),
        Surface::Cylinder { radius, .. } => out.extend([1, radius.to_bits()]),
        Surface::Cone { radius, half_angle, .. } => out.extend([2, radius.to_bits(), half_angle.to_bits()]),
        Surface::Sphere { radius, .. } => out.extend([3, radius.to_bits()]),
        Surface::Torus { major, minor, .. } => out.extend([4, major.to_bits(), minor.to_bits()]),
        Surface::Extruded { curve, .. } => {
            out.push(5);
            curve.every_bit(out);
        }
        Surface::Revolved { curve, .. } => {
            out.push(6);
            curve.every_bit(out);
        }
        Surface::Free { patch, .. } => {
            out.push(7);
            patch.every_bit(out);
        }
    }
}

fn curve_bits(c: &Curve, out: &mut Vec<u64>) {
    match c {
        Curve::Line { origin, dir } => {
            out.push(0);
            put(out, *origin);
            put(out, *dir);
        }
        Curve::Circle { frame, radius } => {
            out.push(1);
            out.extend(frame_bits(frame));
            out.push(radius.to_bits());
        }
        Curve::Ellipse { frame, major, minor } => {
            out.push(2);
            out.extend(frame_bits(frame));
            out.extend([major.to_bits(), minor.to_bits()]);
        }
        Curve::Sampled(s) => {
            out.extend([3, s.points.len() as u64, s.tangents.len() as u64]);
            s.points.iter().chain(&s.tangents).for_each(|p| put(out, *p));
            surface_bits(&s.surfaces.0, out);
            surface_bits(&s.surfaces.1, out);
        }
        Curve::Spline(s) => {
            out.push(4);
            s.every_bit(out);
        }
    }
}

/// Everything in a body as bits, with what splines and patches keep to themselves, for comparing two. Left out: a patch's id,
/// which is a new one each time, and what's only worked out when first wanted.
pub fn body_bits(b: &Body) -> Vec<u64> {
    let mut out = Vec::new();
    out.push(b.vertices.len() as u64);
    b.vertices.iter().for_each(|p| put(&mut out, *p));
    out.push(b.edges.len() as u64);
    for e in &b.edges {
        curve_bits(&e.curve, &mut out);
        out.extend([e.t0.to_bits(), e.t1.to_bits(), e.v0 as u64, e.v1 as u64]);
    }
    out.push(b.faces.len() as u64);
    for f in &b.faces {
        surface_bits(&f.surface, &mut out);
        out.extend([f.flipped as u64, f.chart.u0.to_bits(), f.chart.v0.to_bits()]);
        out.extend(frame_bits(&f.chart.frame));
        out.push(f.loops.len() as u64);
        for l in &f.loops {
            out.push(l.len() as u64);
            l.iter().for_each(|c| out.extend([c.edge as u64, c.reversed as u64]));
        }
        out.extend([f.tag.feature as u64, f.tag.slot as u64, f.origin.copies.len() as u64]);
        f.origin.copies.iter().for_each(|c| out.extend([c.feature as u64, c.index as u64]));
        out.push(f.origin.between.len() as u64);
        f.origin.between.iter().for_each(|t| out.extend([t.feature as u64, t.slot as u64]));
    }
    out.push(b.shells.len() as u64);
    for s in &b.shells {
        out.push(s.len() as u64);
        out.extend(s.iter().map(|f| *f as u64));
    }
    out.extend([b.tolerance.to_bits(), b.sheet as u64]);
    out
}
