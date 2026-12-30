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
//! After the header come three streams: whole numbers, floats, and the meshes' 32-bit words. See `streams`.

use crate::curve::Curve;
use crate::mass::MassProps;
use crate::math::*;
use crate::patch::Patch;
use crate::spline::Spline;
use crate::streams::{pack, unpack, Reader, Writer, TAIL, TARGET};
use crate::surface::Surface;
use crate::tess::Mesh;
use crate::topo::Body;
use crate::validate::Report;
use std::fmt;
use std::sync::Arc;

/// See the notes above for when to raise this.
pub const VERSION: u32 = 1;

const MAGIC: &[u8; 8] = b"csSAVED\n";
/// Magic, version, target, the text's SHA-256, feature, mode, the length of each stream, and the checksum.
const HEADER: usize = 88;

/// Why a saved import, or a saved step of a document, can't be used, or can't be made. Whichever it is, it can still be built
/// from the document.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SavedError {
    /// Written by another version.
    Version { found: u32, wanted: u32 },
    /// Written on another kind of machine.
    Target,
    /// Written by another build of the program, for what goes by that: a document's steps.
    Build,
    /// Shorter than it says it is.
    CutOff,
    /// Not what it should be, or not as it was written.
    Damaged,
    /// This can't be saved, and why.
    NotSaveable(String),
}

impl fmt::Display for SavedError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SavedError::Version { found, wanted } => write!(f, "this was saved as version {found}, and this kernel reads version {wanted}: it has to be built again"),
            SavedError::Target => write!(f, "this was saved on another kind of machine: it has to be built again"),
            SavedError::Build => write!(f, "this was saved by another build: it has to be built again"),
            SavedError::CutOff => write!(f, "what was saved is cut off: it has to be built again"),
            SavedError::Damaged => write!(f, "what was saved is damaged: it has to be built again"),
            SavedError::NotSaveable(why) => write!(f, "this can't be saved: {why}"),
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

// ----- Writing -----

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
    let mut own = Vec::with_capacity(HEADER - TAIL);
    own.extend_from_slice(MAGIC);
    [VERSION, TARGET].iter().for_each(|x| own.extend_from_slice(&x.to_le_bytes()));
    own.extend_from_slice(&digest);
    [saved.header.feature, saved.header.mode].iter().for_each(|x| own.extend_from_slice(&x.to_le_bytes()));
    Ok(pack(&own, &w, &words))
}

fn unhex(text: &str) -> Option<[u8; 32]> {
    let digits = text.bytes().map(|b| (b as char).to_digit(16).filter(|_| !b.is_ascii_uppercase())).collect::<Option<Vec<u32>>>()?;
    if digits.len() != 64 {
        return None;
    }
    Some(std::array::from_fn(|k| (digits[2 * k] << 4 | digits[2 * k + 1]) as u8))
}

// ----- Reading -----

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
    let (r, words) = unpack(bytes, HEADER - TAIL)?;
    contents(header, r, words).ok_or(SavedError::Damaged)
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
    (r.at_end() && meshes.0.is_empty()).then_some(out)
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

pub(crate) fn frame_bits(f: &Frame) -> [u64; 12] {
    let mut out = Vec::with_capacity(12);
    [f.origin, f.x, f.y, f.z].into_iter().for_each(|v| put(&mut out, v));
    out.try_into().unwrap()
}

fn surface_bits(s: &Surface, out: &mut Vec<u64>) {
    surface_bits_with(s, out, &EVERY_BIT);
}

/// How splines and free-form surfaces are put among the bits of what they're in.
pub(crate) struct Ways<'a> {
    pub(crate) spline: &'a dyn Fn(&Spline, &mut Vec<u64>),
    pub(crate) patch: &'a dyn Fn(&Patch, &mut Vec<u64>),
}

const EVERY_BIT: Ways = Ways { spline: &Spline::every_bit, patch: &Patch::every_bit };

pub(crate) fn surface_bits_with(s: &Surface, out: &mut Vec<u64>, ways: &Ways) {
    out.extend(frame_bits(s.frame()));
    match s {
        Surface::Plane(_) => out.push(0),
        Surface::Cylinder { radius, .. } => out.extend([1, radius.to_bits()]),
        Surface::Cone { radius, half_angle, .. } => out.extend([2, radius.to_bits(), half_angle.to_bits()]),
        Surface::Sphere { radius, .. } => out.extend([3, radius.to_bits()]),
        Surface::Torus { major, minor, .. } => out.extend([4, major.to_bits(), minor.to_bits()]),
        Surface::Extruded { curve, .. } => {
            out.push(5);
            (ways.spline)(&curve.spline, out);
            out.extend([curve.speed, curve.reach].map(f64::to_bits));
        }
        Surface::Revolved { curve, .. } => {
            out.push(6);
            (ways.spline)(&curve.spline, out);
            out.extend([curve.speed, curve.reach].map(f64::to_bits));
        }
        Surface::Free { patch, .. } => {
            out.push(7);
            (ways.patch)(patch, out);
        }
    }
}

pub(crate) fn curve_bits(c: &Curve, out: &mut Vec<u64>) {
    curve_bits_with(c, out, &EVERY_BIT);
}

pub(crate) fn curve_bits_with(c: &Curve, out: &mut Vec<u64>, ways: &Ways) {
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
            surface_bits_with(&s.surfaces.0, out, ways);
            surface_bits_with(&s.surfaces.1, out, ways);
        }
        Curve::Spline(s) => {
            out.push(4);
            (ways.spline)(s, out);
        }
    }
}

/// Everything in a body as bits, with what splines and patches keep to themselves, for comparing two. Left out: a patch's id,
/// which is a new one each time, and what's only worked out when first wanted.
pub fn body_bits(b: &Body) -> Vec<u64> {
    let mut all = Vec::new();
    bits_in_parts(b, &mut |part| all.append(part));
    all
}

/// A 128-bit hash of `body_bits`, for telling whether two bodies are the same without holding all of that, which can be a
/// hundred megabytes. A difference in one place always shows.
pub fn body_sum(b: &Body) -> [u64; 2] {
    let mut sum = SUM;
    bits_in_parts(b, &mut |part| part.drain(..).for_each(|x| add_to_sum(&mut sum, x)));
    sum
}

const SUM: [u64; 2] = [0x243f6a8885a308d3, 0x13198a2e03707344];

fn add_to_sum(sum: &mut [u64; 2], x: u64) {
    sum[0] = (sum[0] ^ x).wrapping_mul(0x9e3779b97f4a7c15).rotate_left(29);
    sum[1] = (sum[1].rotate_left(23) ^ x).wrapping_mul(0xc2b2ae3d27d4eb4f);
}

/// A hash like `body_sum` of what bounds a face in its chart: its surface, its chart, and its edges in order. Curves and
/// patches go in by their numbers, so it's quick, and holds only while the program runs.
pub(crate) fn bounds_sum(b: &Body, f: usize) -> [u64; 2] {
    let face = &b.faces[f];
    let ways = Ways { spline: &|s, out| out.push(s.number()), patch: &|p, out| out.push(p.id()) };
    let mut out = Vec::with_capacity(256);
    surface_bits_with(&face.surface, &mut out, &ways);
    out.extend([face.chart.u0.to_bits(), face.chart.v0.to_bits()]);
    out.extend(frame_bits(&face.chart.frame));
    for c in face.loops.iter().flatten() {
        let e = &b.edges[c.edge];
        match e.curve.id() {
            Some(id) => out.extend([5, id]),
            None => curve_bits_with(&e.curve, &mut out, &ways),
        }
        out.extend([e.t0.to_bits(), e.t1.to_bits(), c.reversed as u64]);
    }
    let mut sum = SUM;
    out.into_iter().for_each(|x| add_to_sum(&mut sum, x));
    sum
}

/// Hands over the bits of an edge or a face at a time, for `each` to take out of what it's given.
fn bits_in_parts(b: &Body, each: &mut dyn FnMut(&mut Vec<u64>)) {
    let mut out = Vec::new();
    out.push(b.vertices.len() as u64);
    b.vertices.iter().for_each(|p| put(&mut out, *p));
    out.push(b.edges.len() as u64);
    for e in &b.edges {
        curve_bits(&e.curve, &mut out);
        out.extend([e.t0.to_bits(), e.t1.to_bits(), e.v0 as u64, e.v1 as u64]);
        each(&mut out);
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
        f.origin.also.iter().for_each(|t| out.extend([t.feature as u64, t.slot as u64]));
        each(&mut out);
    }
    out.push(b.shells.len() as u64);
    for s in &b.shells {
        out.push(s.len() as u64);
        out.extend(s.iter().map(|f| *f as u64));
    }
    out.extend([b.tolerance.to_bits(), b.sheet as u64]);
    each(&mut out);
}
