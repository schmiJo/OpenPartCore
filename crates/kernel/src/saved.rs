//! A measurement, not a feature: how large a built STEP import is written out as plain bytes, and how long reading it back
//! takes. Nothing in the kernel or the document uses this. `examples/saved_times.rs` and `examples/saved_wasm.rs` do.
//!
//! The bytes are two streams, whole numbers and floats, after a header with a checksum of both. Every float is written bit for
//! bit. Splines, patches, plane curves and traced curves are written once each and referred to by number, whether they were
//! shared in memory or only equal. What the kernel works out from them when they're made (a spline's spans, a patch's cells)
//! isn't written but worked out again, and what it works out when first wanted (hints, a patch's leaves) is left for then.

use crate::curve::{Curve, SampledCurve};
use crate::hash::HashMap;
use crate::math::*;
use crate::patch::Patch;
use crate::spline::{PlaneCurve, Spline};
use crate::surface::{Chart, Surface};
use crate::tess::Mesh;
use crate::topo::{Body, Coedge, CopyStep, Edge, Face, FaceOrigin, FaceTag};
use std::sync::Arc;

const MAGIC: &[u8; 8] = b"csSAVED\x01";
/// Magic, flags, the length of each stream, and the checksum.
const HEADER: usize = 40;

/// What the bytes are spent on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Traced = 0,
    Patches = 1,
    Splines = 2,
    Topology = 3,
    Facts = 4,
    Uses = 5,
}

pub const KINDS: [&str; 6] = ["traced curves", "patches", "splines and plane curves", "faces, edges, vertices", "facts", "uses and names"];

/// What the summary says of a shape, which takes far longer to work out than to read.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SavedFacts {
    pub volume: f64,
    pub area: f64,
    pub volume_error: f64,
    /// Vertices, edges, faces and shells, then each shell's genus.
    pub counts: Vec<usize>,
    pub points: Vec<Vec3>,
}

/// One use of a part: its number among all the uses, the part, and where it goes.
#[derive(Clone, Debug)]
pub struct Use {
    pub index: u32,
    pub part: usize,
    pub at: Frame,
    pub name: String,
}

#[derive(Clone, Debug, Default)]
pub struct Saved {
    pub parts: Vec<Arc<Body>>,
    /// One for each part, or none at all.
    pub facts: Vec<SavedFacts>,
    pub uses: Vec<Use>,
}

impl Saved {
    /// Every use as a body of its own, as `StepRead::placed` makes them.
    pub fn placed(&self, feature: u32) -> Vec<Body> {
        self.uses
            .iter()
            .map(|u| {
                let mut body = self.parts[u.part].transformed(&u.at);
                if u.index > 0 {
                    body.mark_copy(feature, u.index);
                }
                body
            })
            .collect()
    }
}

/// A checksum of eight bytes at a time in four lanes: it finds damage, and isn't meant to withstand an attack.
pub fn checksum(bytes: &[u8]) -> u64 {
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
    kind: usize,
    spent: [usize; KINDS.len()],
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
            self.spent[self.kind] += 1;
            if n < 128 {
                self.whole.push(n as u8);
                return;
            }
            self.whole.push(n as u8 | 128);
            n >>= 7;
        }
    }

    fn float(&mut self, x: f64) {
        self.spent[self.kind] += 8;
        self.floats.push(x);
    }

    fn list(&mut self, xs: &[f64]) {
        self.int(xs.len());
        xs.iter().for_each(|x| self.float(*x));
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
    fn shared(&mut self, table: u8, place: usize, kind: Kind, content: impl FnOnce() -> Vec<u64>, write: impl FnOnce(&mut Writer)) {
        let before = std::mem::replace(&mut self.kind, kind as usize);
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
                    self.kind = before;
                    return;
                }
                found
            }
        };
        self.int(found.unwrap() + 1);
        self.kind = before;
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
                Kind::Splines,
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
                Kind::Patches,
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
                    Kind::Traced,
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
                    Kind::Splines,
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
        self.kind = Kind::Topology as usize;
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

/// The bytes, and how many of them went on each of `KINDS`. `planes` keeps the first bytes of all the floats together, then the
/// second ones, and so on, which gzip makes more of.
pub fn write(saved: &Saved, planes: bool) -> (Vec<u8>, [usize; KINDS.len()]) {
    let mut w = Writer::default();
    w.int(saved.parts.len());
    for b in &saved.parts {
        w.body(b);
    }
    w.kind = Kind::Facts as usize;
    w.int(saved.facts.len());
    for f in &saved.facts {
        w.float(f.volume);
        w.float(f.area);
        w.float(f.volume_error);
        w.int(f.counts.len());
        f.counts.iter().for_each(|n| w.int(*n));
        w.vecs(&f.points);
    }
    w.kind = Kind::Uses as usize;
    w.int(saved.uses.len());
    for u in &saved.uses {
        w.int(u.index as usize);
        w.int(u.part);
        w.frame(&u.at);
        w.int(u.name.len());
        u.name.bytes().for_each(|b| w.int(b as usize));
    }
    let n = w.floats.len();
    let mut out = Vec::with_capacity(HEADER + w.whole.len() + n * 8);
    out.extend_from_slice(MAGIC);
    out.extend_from_slice(&(planes as u64).to_le_bytes());
    out.extend_from_slice(&(w.whole.len() as u64).to_le_bytes());
    out.extend_from_slice(&(n as u64).to_le_bytes());
    out.extend_from_slice(&[0; 8]);
    out.extend_from_slice(&w.whole);
    if planes {
        for k in 0..8 {
            out.extend(w.floats.iter().map(|x| x.to_le_bytes()[k]));
        }
    } else {
        w.floats.iter().for_each(|x| out.extend_from_slice(&x.to_le_bytes()));
    }
    let sum = checksum(&out[HEADER..]) ^ checksum(&out[..32]);
    out[32..40].copy_from_slice(&sum.to_le_bytes());
    (out, w.spent)
}

// ----- Reading -----

struct Reader<'a> {
    whole: &'a [u8],
    floats: &'a [u8],
    planes: bool,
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
        let bytes = if self.planes { std::array::from_fn(|k| self.floats[k * n + self.at]) } else { self.floats[self.at * 8..self.at * 8 + 8].try_into().ok()? };
        self.at += 1;
        Some(f64::from_le_bytes(bytes))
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

/// What was written, or nothing if these aren't whole and undamaged bytes of this format.
pub fn read(bytes: &[u8]) -> Option<Saved> {
    let word = |k: usize| -> Option<u64> { Some(u64::from_le_bytes(bytes.get(k * 8..k * 8 + 8)?.try_into().ok()?)) };
    if bytes.get(..8)? != MAGIC {
        return None;
    }
    let (planes, whole, floats, sum) = (word(1)?, usize::try_from(word(2)?).ok()?, usize::try_from(word(3)?).ok()?, word(4)?);
    if HEADER.checked_add(whole)?.checked_add(floats.checked_mul(8)?)? != bytes.len() || checksum(&bytes[HEADER..]) ^ checksum(&bytes[..32]) != sum {
        return None;
    }
    let (whole, floats) = bytes[HEADER..].split_at(whole);
    let mut r = Reader { whole, floats, planes: planes == 1, at: 0, splines: Vec::new(), plane_curves: Vec::new(), patches: Vec::new(), traced: Vec::new() };
    let mut out = Saved::default();
    for _ in 0..r.count()? {
        out.parts.push(Arc::new(r.body()?));
    }
    for _ in 0..r.count()? {
        let (volume, area, volume_error) = (r.float()?, r.float()?, r.float()?);
        let n = r.count()?;
        let counts = (0..n).map(|_| r.int()).collect::<Option<Vec<usize>>>()?;
        out.facts.push(SavedFacts { volume, area, volume_error, counts, points: r.vecs()? });
    }
    for _ in 0..r.count()? {
        let (index, part, at) = (r.small()?, r.int()?, r.frame()?);
        let n = r.count()?;
        let name = (0..n).map(|_| u8::try_from(r.int()?).ok()).collect::<Option<Vec<u8>>>()?;
        if part >= out.parts.len() {
            return None;
        }
        out.uses.push(Use { index, part, at, name: String::from_utf8(name).ok()? });
    }
    (r.whole.is_empty() && r.at * 8 == floats.len()).then_some(out)
}

// ----- Display meshes -----

/// Display meshes as a page draws them, with positions, normals and edge lines to 32 bits, so what's read back is only for
/// showing. Each is a run of 32-bit words. A real version would keep the size and fineness each was made for beside them.
pub fn write_meshes(meshes: &[Mesh]) -> Vec<u8> {
    let mut words: Vec<u32> = vec![meshes.len() as u32];
    let vecs = |words: &mut Vec<u32>, list: &[Vec3]| list.iter().for_each(|p| words.extend([p.x, p.y, p.z].map(|x| (x as f32).to_bits())));
    for m in meshes {
        words.extend([m.positions.len(), m.triangles.len(), m.edge_lines.len()].map(|n| n as u32));
        vecs(&mut words, &m.positions);
        vecs(&mut words, &m.normals);
        words.extend(m.triangles.iter().flatten());
        words.extend(&m.face_of_triangle);
        for line in &m.edge_lines {
            words.push(line.len() as u32);
            vecs(&mut words, line);
        }
    }
    let bytes: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
    let mut out = checksum(&bytes).to_le_bytes().to_vec();
    out.extend(bytes);
    out
}

pub fn read_meshes(bytes: &[u8]) -> Option<Vec<Mesh>> {
    let (sum, rest) = bytes.split_at_checked(8)?;
    if checksum(rest).to_le_bytes() != sum {
        return None;
    }
    let mut words = rest.chunks_exact(4).map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
    fn vecs(words: &mut impl ExactSizeIterator<Item = u32>, n: usize) -> Option<Vec<Vec3>> {
        if n.checked_mul(3)? > words.len() {
            return None;
        }
        let mut one = || f32::from_bits(words.next().unwrap_or(0)) as f64;
        Some((0..n).map(|_| v3(one(), one(), one())).collect())
    }
    let mut out = Vec::new();
    for _ in 0..words.next()? {
        let (n, t, l) = (words.next()? as usize, words.next()? as usize, words.next()? as usize);
        let (positions, normals) = (vecs(&mut words, n)?, vecs(&mut words, n)?);
        if t.checked_mul(4)? > words.len() || l > words.len() {
            return None;
        }
        let triangles = (0..t).map(|_| Some([words.next()?, words.next()?, words.next()?])).collect::<Option<Vec<_>>>()?;
        let face_of_triangle = words.by_ref().take(t).collect();
        let edge_lines = (0..l).map(|_| { let k = words.next()? as usize; vecs(&mut words, k) }).collect::<Option<Vec<_>>>()?;
        out.push(Mesh { positions, normals, triangles, face_of_triangle, edge_lines });
    }
    Some(out)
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
