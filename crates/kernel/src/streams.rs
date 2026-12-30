//! What kept results are written in: whole numbers and floats in two streams, with a checksum over all of it. `saved` keeps
//! built imports this way, and the document crate the results of its steps.
//!
//! Every float of a body is written bit for bit, the first bytes of all of them together, then the second ones, and so on,
//! which compresses better. Splines, patches, plane curves and traced curves are written once each and referred to by number,
//! whether they were shared in memory or only equal. What the kernel works out from them when they're made (a spline's spans,
//! a patch's cells) isn't written but worked out again, and what it works out when first wanted (hints, a patch's leaves) is
//! left for then.

use crate::curve::{Curve, SampledCurve};
use crate::hash::HashMap;
use crate::math::*;
use crate::patch::Patch;
use crate::saved::{curve_bits, frame_bits, SavedError};
use crate::spline::{PlaneCurve, Spline};
use crate::surface::{Chart, Surface};
use crate::topo::{Body, Coedge, CopyStep, Edge, Face, FaceOrigin, FaceTag};
use std::sync::Arc;

/// The kind of machine: sines and the like can differ in their last bit from one to another, and so can what's built with them.
pub const TARGET: u32 = if cfg!(target_arch = "wasm32") {
    1
} else if cfg!(target_arch = "x86_64") {
    2
} else if cfg!(target_arch = "aarch64") {
    3
} else {
    0
};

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

/// How much follows a header of the caller's own: the length of each stream, and the checksum.
pub const TAIL: usize = 32;

fn sum_of(bytes: &[u8], header: usize) -> u64 {
    checksum(&bytes[header..]) ^ checksum(&bytes[..header - 8])
}

/// The caller's own header, what was written, and the 32-bit words of any meshes, as bytes.
pub fn pack(own: &[u8], w: &Writer, words: &[u32]) -> Vec<u8> {
    let (header, n) = (own.len() + TAIL, w.floats.len());
    let mut out = Vec::with_capacity(header + w.whole.len() + n * 8 + words.len() * 4);
    out.extend_from_slice(own);
    [w.whole.len(), n, words.len()].iter().for_each(|x| out.extend_from_slice(&(*x as u64).to_le_bytes()));
    out.extend_from_slice(&[0; 8]);
    out.extend_from_slice(&w.whole);
    for k in 0..8 {
        out.extend(w.floats.iter().map(|x| x.to_le_bytes()[k]));
    }
    words.iter().for_each(|x| out.extend_from_slice(&x.to_le_bytes()));
    let sum = sum_of(&out, header);
    out[header - 8..header].copy_from_slice(&sum.to_le_bytes());
    out
}

/// What `pack` packed behind a header of `own` bytes, once its lengths and its checksum are found right, and the bytes of the
/// 32-bit words.
pub fn unpack(bytes: &[u8], own: usize) -> Result<(Reader<'_>, &[u8]), SavedError> {
    let header = own + TAIL;
    if bytes.len() < header {
        return Err(SavedError::CutOff);
    }
    let word = |at: usize| u64::from_le_bytes(std::array::from_fn(|k| bytes[at + k]));
    let length = |at: usize| usize::try_from(word(at)).map_err(|_| SavedError::Damaged);
    let (whole, floats, words) = (length(own)?, length(own + 8)?, length(own + 16)?);
    let ends = || {
        let whole_end = header.checked_add(whole)?;
        let floats_end = whole_end.checked_add(floats.checked_mul(8)?)?;
        Some((whole_end, floats_end, floats_end.checked_add(words.checked_mul(4)?)?))
    };
    let (whole_end, floats_end, end) = ends().ok_or(SavedError::Damaged)?;
    if bytes.len() < end {
        return Err(SavedError::CutOff);
    }
    if bytes.len() > end || sum_of(bytes, header) != word(header - 8) {
        return Err(SavedError::Damaged);
    }
    let r = Reader { whole: &bytes[header..whole_end], floats: &bytes[whole_end..floats_end], at: 0, splines: Vec::new(), plane_curves: Vec::new(), patches: Vec::new(), traced: Vec::new(), pool: None };
    Ok((r, &bytes[floats_end..]))
}

// ----- Writing -----

#[derive(Default)]
pub struct Writer {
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
    pub fn int(&mut self, mut n: usize) {
        loop {
            if n < 128 {
                self.whole.push(n as u8);
                return;
            }
            self.whole.push(n as u8 | 128);
            n >>= 7;
        }
    }

    pub fn float(&mut self, x: f64) {
        self.floats.push(x);
    }

    pub fn list(&mut self, xs: &[f64]) {
        self.int(xs.len());
        xs.iter().for_each(|x| self.float(*x));
    }

    pub fn text(&mut self, t: &str) {
        self.int(t.len());
        t.bytes().for_each(|b| self.int(b as usize));
    }

    pub fn vec3(&mut self, p: Vec3) {
        self.float(p.x);
        self.float(p.y);
        self.float(p.z);
    }

    pub fn vecs(&mut self, ps: &[Vec3]) {
        self.int(ps.len());
        ps.iter().for_each(|p| self.vec3(*p));
    }

    pub fn frame(&mut self, f: &Frame) {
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

    pub fn body(&mut self, b: &Body) {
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
            // Few faces have other names, so only those that do say so.
            self.int(f.flipped as usize | (!f.origin.also.is_empty() as usize) << 1);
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
            if !f.origin.also.is_empty() {
                self.int(f.origin.also.len());
                for t in &f.origin.also {
                    self.int(t.feature as usize);
                    self.int(t.slot as usize);
                }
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

// ----- Reading -----

/// Splines, patches and curves read so far, for reading several things that have many of them in common, as the steps of one
/// document do. What's there already is shared, and not worked out and kept again.
#[derive(Default)]
pub struct Pool {
    splines: HashMap<u64, Vec<Arc<Spline>>>,
    plane_curves: HashMap<u64, Vec<Arc<PlaneCurve>>>,
    patches: HashMap<u64, Vec<Arc<Patch>>>,
    traced: HashMap<u64, Vec<Arc<SampledCurve>>>,
}

/// The one in the pool with this content, or else the one that `make` makes, which goes in.
fn pooled<T>(table: Option<&mut HashMap<u64, Vec<Arc<T>>>>, content: &[u64], bits: impl Fn(&T) -> Vec<u64>, make: impl FnOnce() -> Option<T>) -> Option<Arc<T>> {
    let Some(table) = table else { return make().map(Arc::new) };
    let hash = content.iter().fold(content.len() as u64, |h, w| (h.rotate_left(29) ^ w).wrapping_mul(0x9E37_79B9_7F4A_7C15));
    if let Some(found) = table.get(&hash).and_then(|list| list.iter().find(|x| bits(x) == content)) {
        return Some(found.clone());
    }
    let made = Arc::new(make()?);
    table.entry(hash).or_default().push(made.clone());
    Some(made)
}

/// What's written of a spline, as bits.
fn spline_content(degree: usize, knots: &[f64], points: &[Vec3], weights: &[f64]) -> Vec<u64> {
    let mut out = vec![degree as u64, knots.len() as u64, points.len() as u64];
    out.extend(knots.iter().chain(weights).map(|x| x.to_bits()));
    out.extend(points.iter().flat_map(|p| [p.x, p.y, p.z]).map(f64::to_bits));
    out
}

fn content_of(s: &Spline) -> Vec<u64> {
    spline_content(s.degree(), s.knots(), s.points(), s.weights())
}

fn patch_content(degree: (usize, usize), knots: (&[f64], &[f64]), count: (usize, usize), points: &[Vec3], weights: &[f64], offset: f64) -> Vec<u64> {
    let mut out = spline_content(degree.0, knots.0, points, weights);
    out.extend([degree.1, count.0, count.1, knots.1.len()].map(|n| n as u64));
    out.extend(knots.1.iter().chain([&offset]).map(|x| x.to_bits()));
    out
}

/// A traced curve's points and the surfaces it's on. What those share is in the pool by now, so its place in memory will do.
fn traced_content(points: &[Vec3], tangents: &[Vec3], surfaces: &(Surface, Surface)) -> Vec<u64> {
    let mut out = spline_content(0, &[], points, &[]);
    out.extend(tangents.iter().flat_map(|p| [p.x, p.y, p.z]).map(f64::to_bits));
    for s in [&surfaces.0, &surfaces.1] {
        out.extend(frame_bits(s.frame()));
        let (kind, a, b) = match s {
            Surface::Plane(_) => (0, 0, 0),
            Surface::Cylinder { radius, .. } => (1, radius.to_bits(), 0),
            Surface::Cone { radius, half_angle, .. } => (2, radius.to_bits(), half_angle.to_bits()),
            Surface::Sphere { radius, .. } => (3, radius.to_bits(), 0),
            Surface::Torus { major, minor, .. } => (4, major.to_bits(), minor.to_bits()),
            Surface::Extruded { curve, .. } => (5, Arc::as_ptr(curve) as usize as u64, 0),
            Surface::Revolved { curve, .. } => (6, Arc::as_ptr(curve) as usize as u64, 0),
            Surface::Free { patch, .. } => (7, Arc::as_ptr(patch) as usize as u64, 0),
        };
        out.extend([kind, a, b]);
    }
    out
}

pub struct Reader<'a> {
    whole: &'a [u8],
    floats: &'a [u8],
    at: usize,
    splines: Vec<Arc<Spline>>,
    plane_curves: Vec<Arc<PlaneCurve>>,
    patches: Vec<Arc<Patch>>,
    traced: Vec<Arc<SampledCurve>>,
    /// Where to look for what's been read before, in anything.
    pub pool: Option<Pool>,
}

impl Reader<'_> {
    /// Whether everything written has been read.
    pub fn at_end(&self) -> bool {
        self.whole.is_empty() && self.at * 8 == self.floats.len()
    }

    pub fn int(&mut self) -> Option<usize> {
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

    pub fn small(&mut self) -> Option<u32> {
        u32::try_from(self.int()?).ok()
    }

    /// How many things follow. Each takes at least a byte, so a count beyond the bytes left is damage, and nothing is set
    /// aside for it.
    pub fn count(&mut self) -> Option<usize> {
        let n = self.int()?;
        (n <= self.whole.len() + (self.floats.len() / 8).saturating_sub(self.at)).then_some(n)
    }

    pub fn float(&mut self) -> Option<f64> {
        let n = self.floats.len() / 8;
        if self.at >= n {
            return None;
        }
        let bytes = std::array::from_fn(|k| self.floats[k * n + self.at]);
        self.at += 1;
        Some(f64::from_le_bytes(bytes))
    }

    pub fn text(&mut self) -> Option<String> {
        let n = self.count()?;
        let bytes = (0..n).map(|_| u8::try_from(self.int()?).ok()).collect::<Option<Vec<u8>>>()?;
        String::from_utf8(bytes).ok()
    }

    pub fn list(&mut self) -> Option<Vec<f64>> {
        let n = self.count()?;
        (0..n).map(|_| self.float()).collect()
    }

    pub fn vec3(&mut self) -> Option<Vec3> {
        Some(v3(self.float()?, self.float()?, self.float()?))
    }

    pub fn some_vecs(&mut self, n: usize) -> Option<Vec<Vec3>> {
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            out.push(self.vec3()?);
        }
        Some(out)
    }

    pub fn vecs(&mut self) -> Option<Vec<Vec3>> {
        let n = self.count()?;
        self.some_vecs(n)
    }

    pub fn frame(&mut self) -> Option<Frame> {
        Some(Frame { origin: self.vec3()?, x: self.vec3()?, y: self.vec3()?, z: self.vec3()? })
    }

    fn weights(&mut self, n: usize) -> Option<Vec<f64>> {
        let ws = self.list()?;
        Some(if ws.is_empty() { vec![1.0; n] } else { ws })
    }

    fn spline_data(&mut self) -> Option<(usize, Vec<f64>, Vec<Vec3>, Vec<f64>)> {
        let degree = self.int()?;
        let knots = self.list()?;
        let points = self.vecs()?;
        let weights = self.weights(points.len())?;
        Some((degree, knots, points, weights))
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
                    let (degree, knots, points, weights) = self.spline_data()?;
                    let content = spline_content(degree, &knots, &points, &weights);
                    let made = pooled(self.pool.as_mut().map(|p| &mut p.plane_curves), &content, |c| content_of(&c.spline), || Some(PlaneCurve::new(Spline::new(degree, knots, points, weights).ok()?)))?;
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
                    let content = patch_content(degree, (&knots.0, &knots.1), count, &points, &weights, offset);
                    let made = pooled(
                        self.pool.as_mut().map(|p| &mut p.patches),
                        &content,
                        |p| patch_content(p.degree(), p.knots(), p.count(), p.points(), p.weights(), p.offset()),
                        || {
                            let made = Patch::new(degree, knots, count, points, weights).ok()?;
                            if offset != 0.0 { made.moved_by(offset).ok() } else { Some(made) }
                        },
                    )?;
                    self.patches.push(made);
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
                    let content = traced_content(&points, &tangents, &surfaces);
                    let made = pooled(self.pool.as_mut().map(|p| &mut p.traced), &content, |c| traced_content(&c.points, &c.tangents, &c.surfaces), || Some(SampledCurve::new(points, tangents, surfaces)))?;
                    self.traced.push(made);
                }
                Curve::Sampled(if at == 0 { self.traced.last()? } else { self.traced.get(at - 1)? }.clone())
            }
            4 => {
                let at = self.int()?;
                if at == 0 {
                    let (degree, knots, points, weights) = self.spline_data()?;
                    let content = spline_content(degree, &knots, &points, &weights);
                    let made = pooled(self.pool.as_mut().map(|p| &mut p.splines), &content, content_of, || Spline::new(degree, knots, points, weights).ok())?;
                    self.splines.push(made);
                }
                Curve::Spline(if at == 0 { self.splines.last()? } else { self.splines.get(at - 1)? }.clone())
            }
            _ => return None,
        })
    }

    pub fn body(&mut self) -> Option<Body> {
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
            let bits = self.int()?;
            let (flipped, others) = (bits & 1 != 0, bits & 2 != 0);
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
            if others {
                for _ in 0..self.count()? {
                    origin.also.push(FaceTag { feature: self.small()?, slot: self.small()? });
                }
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
