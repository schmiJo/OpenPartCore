//! Engineering drawings: views of a part or an assembly projected onto a sheet, with hidden lines, sections, center
//! marks and lines, dimensions, a border and a title block, written as SVG, PDF or DXF, or drawn as a PNG. The views
//! come from the body each time a drawing is made, so a drawing follows its part. Everything here is written here:
//! the projection, the layout and every file format.
//!
//! A drawing is plain data, `Drawing`, which reads and writes as JSON. `page` turns it and a body into a `Page` of lines,
//! filled shapes and text, in millimetres on the sheet, and `out` writes a page.

mod dims;
pub mod flat_dxf;
pub mod hlr;
mod measure;
mod named;
pub mod out;
mod place;
mod threads;
mod words;

use coreshape::error::{Error, Result};
use coreshape::math::*;
use coreshape::Body;
use coreshape_document::json::Value;
use coreshape_document::{read_edge_select, read_point_ref, FaceKey, FlatPattern};
use hlr::{ViewFrame, ViewLines};
use place::{Overhang, Placed};
pub use named::{find_on, Found, Names, Shown, Thing};
pub use place::{Axis, PlacedView, BREAK_GAP};
use std::rc::Rc;
pub use threads::{threads_of, Thread};
pub use words::Language;

/// Standard sheets, landscape, in millimetres.
pub const SHEETS: &[(&str, f64, f64)] = &[
    ("A4", 297.0, 210.0),
    ("A3", 420.0, 297.0),
    ("A2", 594.0, 420.0),
    ("A1", 841.0, 594.0),
    ("A0", 1189.0, 841.0),
    ("ANSI A", 279.4, 215.9),
    ("ANSI B", 431.8, 279.4),
    ("ANSI C", 558.8, 431.8),
    ("ANSI D", 863.6, 558.8),
    ("ANSI E", 1117.6, 863.6),
];

/// Scales a drawing picks from when it's left to choose, largest first.
pub const SCALES: &[f64] = &[50.0, 20.0, 10.0, 5.0, 2.0, 1.0, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01, 0.005, 0.002, 0.001];

/// Which way round views are laid out about the front view, as ISO 128 has them: first angle in Europe, where the top
/// view goes below the front and the view from the right to its left, or third angle in America, the other way.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Projection {
    FirstAngle,
    ThirdAngle,
}

/// What a view looks at.
#[derive(Clone, Debug, PartialEq)]
pub enum ViewKind {
    Front,
    Back,
    Top,
    Bottom,
    Left,
    Right,
    Iso,
    /// The part cut by a plane through `point` square to `normal`, with the half `normal` points to taken away, seen
    /// from that side. Its cut faces are hatched, and it's labelled with its letter.
    Section { point: Vec3, normal: Vec3, letter: String },
    /// What's within a circle on another view, `of`, about a model point, `radius` in the model's units, drawn larger:
    /// twice that view's scale unless the view has a scale.
    Detail { of: u32, center: Vec3, radius: f64, letter: String },
    /// The part seen from `normal`, a direction another view, `of`, sees across the sheet, such as a slanted face's: so
    /// that face shows its true shape. It's turned as if folded off that view.
    Auxiliary { of: u32, normal: Vec3, letter: String },
    /// A sheet metal part laid out flat, seen from the side its bends are named up or down from, with a line along the middle
    /// of each bend that says which way it goes, how far and at what inner radius.
    Flat,
}

impl ViewKind {
    /// Which way it looks. A flat view looks at the flat part, wherever that lies: here, it's the front view's. A detail looks the way of the view it's of, and an auxiliary view is turned by the view it's
    /// of, so those two need the drawing: see `PlacedView::frame`. Here, a detail's is the front view's, and an auxiliary
    /// view has up as near z as it can be.
    pub fn frame(&self) -> ViewFrame {
        match self {
            ViewKind::Front => ViewFrame::looking(-Vec3::Y, Vec3::Z),
            ViewKind::Back => ViewFrame::looking(Vec3::Y, Vec3::Z),
            ViewKind::Top => ViewFrame::looking(Vec3::Z, Vec3::Y),
            ViewKind::Bottom => ViewFrame::looking(-Vec3::Z, -Vec3::Y),
            ViewKind::Right => ViewFrame::looking(Vec3::X, Vec3::Z),
            ViewKind::Left => ViewFrame::looking(-Vec3::X, Vec3::Z),
            ViewKind::Iso => ViewFrame::looking(v3(1.0, -1.0, 1.0), Vec3::Z),
            ViewKind::Detail { .. } | ViewKind::Flat => ViewKind::Front.frame(),
            ViewKind::Section { normal, .. } | ViewKind::Auxiliary { normal, .. } => ViewFrame::looking(*normal, if normal.cross(Vec3::Z).norm() > 1e-9 { Vec3::Z } else { Vec3::Y }),
        }
    }

    pub fn name(&self) -> &'static str {
        match self {
            ViewKind::Front => "front",
            ViewKind::Back => "back",
            ViewKind::Top => "top",
            ViewKind::Bottom => "bottom",
            ViewKind::Left => "left",
            ViewKind::Right => "right",
            ViewKind::Iso => "iso",
            ViewKind::Section { .. } => "section",
            ViewKind::Detail { .. } => "detail",
            ViewKind::Auxiliary { .. } => "auxiliary",
            ViewKind::Flat => "flat",
        }
    }

    /// The letter it's labelled with, if it has one.
    pub fn letter(&self) -> Option<&str> {
        match self {
            ViewKind::Section { letter, .. } | ViewKind::Detail { letter, .. } | ViewKind::Auxiliary { letter, .. } => Some(letter),
            _ => None,
        }
    }

    /// The view it's taken from, which has to be there for it to be drawn.
    pub fn of(&self) -> Option<u32> {
        match self {
            ViewKind::Detail { of, .. } | ViewKind::Auxiliary { of, .. } => Some(*of),
            _ => None,
        }
    }

    /// Where it goes about the front view, by column and row, rows going down, for the projections that say.
    fn cell(&self, projection: Projection) -> Option<(i32, i32)> {
        let first = projection == Projection::FirstAngle;
        Some(match self {
            ViewKind::Front => (0, 0),
            ViewKind::Top => (0, if first { 1 } else { -1 }),
            ViewKind::Bottom => (0, if first { -1 } else { 1 }),
            ViewKind::Right => (if first { -1 } else { 1 }, 0),
            ViewKind::Left => (if first { 1 } else { -1 }, 0),
            ViewKind::Back => (2, 0),
            _ => return None,
        })
    }
}

/// A stretch of a view left out, between two model points as the view shows them, with what's either side moved
/// together. Dimensions across it still say the true length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Break {
    /// Across the view, or up it. Never aligned.
    pub along: Along,
    pub from: Vec3,
    pub to: Vec3,
}

/// A view on the sheet.
#[derive(Clone, Debug, PartialEq)]
pub struct View {
    pub id: u32,
    pub kind: ViewKind,
    /// Its middle on the sheet, in millimetres from the bottom left, or left to the layout.
    pub at: Option<[f64; 2]>,
    /// Its own scale, or the sheet's.
    pub scale: Option<f64>,
    /// Hidden lines, dashed: by default for the six views, not for iso, sections, auxiliary and flat views. A detail has them
    /// as the view it's of does.
    pub hidden: Option<bool>,
    /// Stretches left out of it. A detail has none.
    pub breaks: Vec<Break>,
    /// The instances a section of an assembly doesn't cut, as shafts, bolts and pins are drawn: each the ids down to it. A
    /// sub-assembly's is all of its parts.
    pub whole: Vec<Vec<u32>>,
}

impl View {
    fn shows_hidden(&self) -> bool {
        self.hidden.unwrap_or(!matches!(self.kind, ViewKind::Iso | ViewKind::Section { .. } | ViewKind::Auxiliary { .. } | ViewKind::Flat))
    }
}

/// What a dimension measures from: a place in the model, or something that's looked up, such as a face, an edge, a part's
/// corner or a sketch's point, kept as it was given so that it's looked up again each time.
#[derive(Clone, Debug, PartialEq)]
pub enum Spot {
    At(Vec3),
    Ref(Value),
}

/// Which way a distance is measured on the sheet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Along {
    Horizontal,
    Vertical,
    Aligned,
}

#[derive(Clone, Debug, PartialEq)]
pub enum DimKind {
    /// Between two points, as the view shows them.
    Distance { a: Spot, b: Spot, along: Along },
    /// The circle seen face on in the view that a point is on or nearest to, or a round face or circular edge that's named,
    /// however the view sees it.
    Diameter { near: Spot },
    Radius { near: Spot },
    /// Between two lines, each through two points, on the side of where they cross that they reach farther. The offset
    /// is how far past their near ends its arc is. A line that's one face or edge is that same spot twice.
    Angle { a: [Spot; 2], b: [Spot; 2] },
    /// A chamfer seen side on, from `a` to `b`: how far it goes along the edge that ran into `a`, and its angle to it.
    /// `edge` is another point on that edge; without one, it's the longer way across or up the view.
    Chamfer { a: Spot, b: Spot, edge: Option<Spot> },
    /// How far each point is from the origin, horizontally or vertically, in one row, with the origin's zero.
    Ordinate { origin: Spot, points: Vec<Spot>, along: Along },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Dimension {
    pub id: u32,
    pub view: u32,
    pub kind: DimKind,
    /// How far the dimension line is from what it measures, in millimetres on the sheet. For a diameter or radius, how
    /// far out its text goes.
    pub offset: f64,
    /// Text in place of the measured value: `<>` in it stands for the value.
    pub text: Option<String>,
}

/// What the title block says. Empty fields are left blank.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Title {
    pub title: String,
    pub number: String,
    pub part: String,
    pub material: String,
    pub author: String,
    pub date: String,
    pub company: String,
    pub revision: String,
}

/// A drawing: a sheet, its views and dimensions, and what its title block says.
#[derive(Clone, Debug, PartialEq)]
pub struct Drawing {
    pub sheet: String,
    pub projection: Projection,
    /// The sheet's scale, as a drawing at 1:2 has 0.5, or left to pick the largest standard one that fits.
    pub scale: Option<f64>,
    pub views: Vec<View>,
    pub dimensions: Vec<Dimension>,
    /// Each of the six views gets its overall width and height dimensioned, and each circle seen face on its diameter.
    pub auto_dimensions: bool,
    pub title: Title,
    /// What its labels and title block are written in.
    pub language: Language,
    /// Boxes on the sheet that the layout keeps its views off, as for a parts list or notes an app draws there: left, bottom,
    /// right and top, in millimetres from the sheet's bottom left. A view with an `at` goes where that says all the same.
    pub keep_clear: Vec<[f64; 4]>,
    pub next_id: u32,
}

impl Default for Drawing {
    fn default() -> Drawing {
        Drawing { sheet: "A3".into(), projection: Projection::FirstAngle, scale: None, views: Vec::new(), dimensions: Vec::new(), auto_dimensions: true, title: Title::default(), language: Language::English, keep_clear: Vec::new(), next_id: 1 }
    }
}

impl Drawing {
    /// The usual three views and an iso one.
    pub fn standard() -> Drawing {
        let mut d = Drawing::default();
        for kind in [ViewKind::Front, ViewKind::Top, ViewKind::Right, ViewKind::Iso] {
            d.add_view(kind, None);
        }
        d
    }

    fn fresh(&mut self) -> u32 {
        let id = self.next_id.max(1);
        self.next_id = id + 1;
        id
    }

    pub fn add_view(&mut self, kind: ViewKind, at: Option<[f64; 2]>) -> u32 {
        let id = self.fresh();
        self.views.push(View { id, kind, at, scale: None, hidden: None, breaks: Vec::new(), whole: Vec::new() });
        id
    }

    pub fn add_dimension(&mut self, view: u32, kind: DimKind, offset: f64, text: Option<String>) -> Result<u32> {
        if !self.views.iter().any(|v| v.id == view) {
            return Err(Error::InvalidInput(format!("this drawing has no view {view}")));
        }
        let id = self.fresh();
        self.dimensions.push(Dimension { id, view, kind, offset, text });
        Ok(id)
    }

    /// The first letter no view is labelled with, leaving out I, O and Q, which look like digits.
    pub fn next_letter(&self) -> String {
        let taken = |l: &str| self.views.iter().any(|v| v.kind.letter() == Some(l));
        let one: Vec<String> = "ABCDEFGHJKLMNPRSTUVWXYZ".chars().map(String::from).collect();
        let two = one.iter().flat_map(|a| one.iter().map(move |b| format!("{a}{b}")));
        one.iter().cloned().chain(two).find(|l| !taken(l)).unwrap_or_else(|| "A".into())
    }

    /// Takes a view or dimension out, with every dimension on that view and every view taken from it. Whether there was
    /// one.
    pub fn remove(&mut self, id: u32) -> bool {
        let before = self.views.len() + self.dimensions.len();
        self.dimensions.retain(|x| x.id != id && x.view != id);
        self.views.retain(|v| v.id != id);
        let after = self.views.len() + self.dimensions.len();
        for of in self.views.iter().filter(|v| v.kind.of() == Some(id)).map(|v| v.id).collect::<Vec<_>>() {
            self.remove(of);
        }
        after < before
    }

    /// The sheet's size, in millimetres.
    pub fn size(&self) -> Result<(f64, f64)> {
        sheet_size(&self.sheet).ok_or_else(|| Error::InvalidInput(format!("unknown sheet \"{}\"; expected {}", self.sheet, SHEETS.iter().map(|s| s.0).collect::<Vec<_>>().join(", "))))
    }
}

pub fn sheet_size(name: &str) -> Option<(f64, f64)> {
    let n = name.trim().to_ascii_uppercase().replace('_', " ");
    SHEETS.iter().find(|s| s.0 == n || s.0.replace(' ', "") == n.replace(' ', "")).map(|s| (s.1, s.2))
}

// ----- The page -----

/// How a line is drawn, as ISO 128 has them: thick for what's seen, thin for dimensions, hatching and smooth edges,
/// dashed for what's hidden, and long and short dashes for centers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pen {
    Thick,
    Thin,
    Hidden,
    Center,
    Frame,
}

impl Pen {
    /// Its width in millimetres.
    pub fn width(self) -> f64 {
        match self {
            Pen::Thick => 0.5,
            Pen::Thin | Pen::Center => 0.25,
            Pen::Hidden => 0.35,
            Pen::Frame => 0.7,
        }
    }

    /// Its dashes, as lengths on and off, in millimetres.
    pub fn dashes(self) -> &'static [f64] {
        match self {
            Pen::Hidden => &[3.0, 1.5],
            Pen::Center => &[12.0, 1.5, 1.0, 1.5],
            _ => &[],
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Pen::Thick => "VISIBLE",
            Pen::Thin => "THIN",
            Pen::Hidden => "HIDDEN",
            Pen::Center => "CENTER",
            Pen::Frame => "FRAME",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Align {
    Left,
    Center,
    Right,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Text {
    pub at: Vec2,
    /// Capital height, in millimetres.
    pub height: f64,
    pub text: String,
    pub align: Align,
    /// Turned anticlockwise, in degrees.
    pub angle: f64,
}

/// A drawing as it goes on paper: lines, filled shapes and text, in millimetres from the sheet's bottom left.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Page {
    pub width: f64,
    pub height: f64,
    pub lines: Vec<(Pen, Vec<Vec2>)>,
    pub fills: Vec<Vec<Vec2>>,
    pub texts: Vec<Text>,
    /// What couldn't be drawn, and why, such as a dimension whose point has gone.
    pub notes: Vec<String>,
    /// What was drawn and may still be wrong, such as a dimension from a place where there's nothing any more.
    pub warnings: Vec<Warning>,
    /// What each dimension that's drawn measures.
    pub values: Vec<DimensionValue>,
    /// The language it's in, which says how numbers are written.
    pub language: Language,
    /// The scale the sheet is at.
    pub scale: f64,
    /// Where each view went, for the ones that could be drawn.
    pub views: Vec<PlacedView>,
}

/// What a dimension measures, as a number, whatever its text says: millimetres, or degrees for an angle. A chamfer has two, its
/// length and its angle, and an ordinate one for each different distance from its origin, smallest first, with the origin's 0.
#[derive(Clone, Debug, PartialEq)]
pub struct DimensionValue {
    pub dimension: u32,
    pub values: Vec<f64>,
}

/// Something to say about a dimension that's drawn.
#[derive(Clone, Debug, PartialEq)]
pub struct Warning {
    pub dimension: u32,
    /// Whether it's that its place fits several circles, so that a new dimension there should be refused.
    pub unclear: bool,
    /// What to say, beginning with `dimension 7: `, as a note does.
    pub text: String,
}

impl Page {
    /// The notes and then the warnings, for showing.
    pub fn said(&self) -> Vec<String> {
        self.notes.iter().chain(self.warnings.iter().map(|w| &w.text)).cloned().collect()
    }

    fn line(&mut self, pen: Pen, points: Vec<Vec2>) {
        if points.len() >= 2 {
            self.lines.push((pen, points));
        }
    }

    fn text(&mut self, at: Vec2, height: f64, text: impl Into<String>, align: Align, angle: f64) {
        self.texts.push(Text { at, height, text: text.into(), align, angle });
    }

    /// An arrowhead with its tip at `tip`, pointing along `dir`, as ISO 129 draws one: 3 long and 1 wide, filled.
    fn arrow(&mut self, tip: Vec2, dir: Vec2) {
        let d = dir.normalized();
        let side = v2(-d.y, d.x);
        let back = tip - d * 3.0;
        self.fills.push(vec![tip, back + side * 0.5, back - side * 0.5]);
    }
}

/// Formats a length as drawings write it: to two places, without trailing zeros.
pub fn format_length(x: f64) -> String {
    let s = format!("{:.2}", x);
    let s = s.trim_end_matches('0').trim_end_matches('.').to_string();
    if s == "-0" {
        "0".into()
    } else {
        s
    }
}

/// The scale as drawings write it: 1:2, 1:1, 5:1.
pub fn format_scale(s: f64) -> String {
    if s >= 1.0 {
        format!("{}:1", format_length(s))
    } else {
        format!("1:{}", format_length(1.0 / s))
    }
}

/// The margins and title block of a sheet, as ISO 5457 and 7200 have them: a border 20 in from the left, for filing, and
/// 10 in elsewhere, and a title block 180 wide in the bottom right corner.
const LEFT: f64 = 20.0;
const EDGE: f64 = 10.0;
const BLOCK_W: f64 = 180.0;
const BLOCK_H: f64 = 40.0;
/// What a view shows before it's placed: the lines of the body it's of, or for a detail, of the view it's taken from.
#[derive(Clone)]
struct Seen<'a> {
    /// The body, or what a section's cut left of it.
    body: std::borrow::Cow<'a, Body>,
    frame: ViewFrame,
    lines: Rc<ViewLines>,
    /// How fine the mesh for `lines` was, and whether hidden lines were asked for.
    chord: f64,
    hidden: bool,
    /// How deep the model point at the view's middle is, along the frame's `toward`.
    depth: f64,
    /// A detail's circle in the view's plane.
    circle: Option<(Vec2, f64)>,
    /// Its scale, times the sheet's.
    ratio: f64,
    /// Where a section's plane is, along the frame's `toward`.
    cut: Option<f64>,
    /// The axes center lines are drawn along.
    round: Rc<Vec<(Vec3, Vec3)>>,
    /// The flat part it's of, if it is of one.
    flat: Option<Rc<FlatPattern>>,
}

impl Seen<'_> {
    fn again(&mut self, chord: f64, hidden: bool) -> Result<()> {
        self.lines = Rc::new(hlr::project_with(&self.body, &self.frame, chord, hidden, &self.round)?);
        (self.chord, self.hidden) = (chord, hidden);
        Ok(())
    }
}

/// What a view shows, or why it can't be drawn. A view taken from another needs that one to be in `done`.
fn see<'a>(v: &View, body: &'a Body, more: &More, chord: f64, round: &Rc<Vec<(Vec3, Vec3)>>, done: &[(u32, Seen<'a>)]) -> Result<Seen<'a>> {
    let parent = |of: u32| done.iter().find(|d| d.0 == of).map(|d| &d.1).ok_or_else(|| Error::InvalidInput(format!("the view it's taken from, {of}, isn't drawn")));
    if let Some(s) = v.scale {
        if !(s.is_finite() && s > 0.0) {
            return Err(Error::InvalidInput(format!("its scale must be above 0, not {s}")));
        }
    }
    let hidden = v.shows_hidden();
    let parts = more.parts;
    let make = |body: std::borrow::Cow<'a, Body>, frame: ViewFrame, depth: Option<f64>| -> Result<Seen<'a>> {
        let lines = Rc::new(hlr::project_with(&body, &frame, chord, hidden, round)?);
        let depth = depth.unwrap_or_else(|| body.aabb().center().dot(frame.toward));
        Ok(Seen { body, frame, lines, chord, hidden, depth, circle: None, ratio: v.scale.unwrap_or(1.0), cut: None, round: round.clone(), flat: None })
    };
    let whole = std::borrow::Cow::Borrowed(body);
    match &v.kind {
        ViewKind::Section { point, normal, letter } => {
            let named = |e| Error::InvalidInput(format!("section {letter}: {e}"));
            let (uncut, rest): (Vec<_>, Vec<_>) = parts.iter().partition(|(path, _)| v.whole.iter().any(|w| path.starts_with(w)));
            let (cut, crossed) = if uncut.is_empty() {
                (hlr::section(body, *point, *normal).map_err(named)?, false)
            } else {
                let bodies = |list: &[&PlacedPart]| -> Vec<Body> { list.iter().map(|p| p.1.as_ref().clone()).collect() };
                hlr::section_around(&bodies(&rest), &bodies(&uncut), *point, *normal).map_err(named)?
            };
            // A plane past the part, on either side, or just touching it, takes everything or nothing, and cuts no face.
            if !crossed && !cut.faces.iter().any(|f| f.tag.feature == hlr::CUT_FEATURE) {
                return Err(Error::InvalidInput(format!("section {letter}'s plane misses the part")));
            }
            let frame = v.kind.frame();
            let plane = point.dot(frame.toward);
            Ok(Seen { cut: Some(plane), ..make(std::borrow::Cow::Owned(cut), frame, Some(plane))? })
        }
        ViewKind::Detail { of, center, radius, .. } => {
            let mut seen = parent(*of)?.clone();
            seen.ratio = v.scale.unwrap_or(2.0 * seen.ratio);
            let o = seen.frame.flat(*center);
            seen.circle = Some((o, *radius));
            if (seen.lines.lo.x - o.x).max(o.x - seen.lines.hi.x).max(seen.lines.lo.y - o.y).max(o.y - seen.lines.hi.y) > *radius {
                return Err(Error::InvalidInput("its circle misses the part".into()));
            }
            if v.hidden.is_some_and(|h| h != seen.hidden) {
                seen.again(chord, hidden)?;
            }
            Ok(seen)
        }
        ViewKind::Auxiliary { of, normal, .. } => {
            let from = parent(*of)?;
            if from.flat.is_some() {
                return Err(Error::InvalidInput(format!("view {of} is of the flat part, which has no slanted faces to see")));
            }
            let from = from.frame;
            if normal.dot(from.toward).abs() > 1e-6 {
                return Err(Error::InvalidInput(format!("its normal isn't across view {of}: take it from a view that sees the face edge on")));
            }
            make(whole, auxiliary_frame(&from, *normal), None)
        }
        ViewKind::Flat => {
            let flat = Rc::new(more.flat.ok_or_else(|| Error::InvalidInput("a flat view is of a sheet metal part in a Part Studio, and there's none to lay flat here".into()))?()?);
            let frame = ViewFrame { right: flat.frame.x, up: flat.frame.y, toward: flat.frame.z };
            let round = Rc::new(hlr::round_axes(&flat.body));
            let chord = chord.min(hlr::mesh_chord(&flat.body, chord));
            let lines = Rc::new(hlr::project_with(&flat.body, &frame, chord, hidden, &round)?);
            let depth = flat.body.aabb().center().dot(frame.toward);
            Ok(Seen { body: std::borrow::Cow::Owned(flat.body.clone()), frame, lines, chord, hidden, depth, circle: None, ratio: v.scale.unwrap_or(1.0), cut: None, round, flat: Some(flat) })
        }
        kind => make(whole, kind.frame(), None),
    }
}

/// A view looking along `-normal`, turned as if folded off the view `from`, which sees `normal` across the sheet: what
/// they share, the direction square to both ways of looking, points the same way on the sheet in both.
fn auxiliary_frame(from: &ViewFrame, normal: Vec3) -> ViewFrame {
    let toward = (normal - from.toward * normal.dot(from.toward)).normalized();
    let shared = from.toward.cross(toward);
    let (n, c) = (from.flat(toward), from.flat(shared));
    ViewFrame { right: shared * c.x - from.toward * n.x, up: shared * c.y - from.toward * n.y, toward }
}

/// What an error says, for a note that already says what it's about.
fn plainly(why: &Error) -> String {
    match why {
        Error::InvalidInput(what) => what.clone(),
        other => other.to_string(),
    }
}

/// A stretch along a direction of the sheet, in the model's own coordinates: along x, y or z, the way that one goes, or where
/// it's none of them, by the direction.
fn model_range(along: Vec3, lo: f64, hi: f64) -> String {
    for (name, on) in [("x", along.x), ("y", along.y), ("z", along.z)] {
        if on.abs() > 1.0 - 1e-9 {
            let (from, to) = if on > 0.0 { (lo, hi) } else { (-hi, -lo) };
            return format!("from {name} = {} to {}", format_length(from), format_length(to));
        }
    }
    format!("from {} to {} along ({:.4}, {:.4}, {:.4})", format_length(lo), format_length(hi), along.x, along.y, along.z)
}

/// The stretches a view's breaks leave out, across it and up it, and a note for each that can't be.
fn read_out(v: &View, seen: &Seen, notes: &mut Vec<String>) -> (Axis, Axis) {
    let (lo, hi) = match seen.circle {
        Some((o, r)) => (o - v2(r, r), o + v2(r, r)),
        None => (seen.lines.lo, seen.lines.hi),
    };
    let mut axes = [Axis { lo: lo.x, hi: hi.x, breaks: Vec::new() }, Axis { lo: lo.y, hi: hi.y, breaks: Vec::new() }];
    for b in &v.breaks {
        let mut no = |why: String| notes.push(format!("view {}: its break {why}", v.id));
        if seen.circle.is_some() {
            no("is left out: a detail can't be broken".into());
            continue;
        }
        let k = usize::from(b.along == Along::Vertical);
        let on = |p: Vec3| if k == 0 { seen.frame.flat(p).x } else { seen.frame.flat(p).y };
        let (x, y) = (on(b.from).min(on(b.to)), on(b.from).max(on(b.to)));
        let axis = &mut axes[k];
        if b.along == Along::Aligned {
            no("must be horizontal or vertical".into());
        } else if !(x > axis.lo && y < axis.hi && y > x) {
            no(format!("isn't between two places inside the view, which goes {} that way", model_range(if k == 0 { seen.frame.right } else { seen.frame.up }, axis.lo, axis.hi)));
        } else if axis.breaks.iter().any(|o| x <= o.1 && y >= o.0) {
            no("runs into another".into());
        } else {
            axis.breaks.push((x, y));
            axis.breaks.sort_by(|a, b| a.0.total_cmp(&b.0));
        }
    }
    let [across, upward] = axes;
    (across, upward)
}

/// Lays a drawing out on its sheet, from the body it shows. `locate` looks up a dimension's points given as references, and
/// faces and edges are found on the body itself, so a name with an `instance` is refused: that takes `page_of`. A view that can't be drawn, such as a section that misses the part, is left
/// off with a note, and so is a dimension.
pub fn page(drawing: &Drawing, body: &Body, locate: &dyn Fn(&Value) -> Result<Vec3>) -> Result<Page> {
    let names = Names::of(body);
    let find = |v: &Value| {
        if v.get("instance").is_some() {
            return Err(Error::InvalidInput("\"instance\" can't be looked up here, on one body: an assembly's drawing is laid out by page_of, which is told how to find its parts".into()));
        }
        find_on(body, v, &Default::default()).unwrap_or_else(|| locate(v).map(Found::Point))
    };
    page_of(drawing, &Shown { body, find: &find, name: &|t| names.name(t), threads: &[] })
}

/// The same, given how to look up everything a dimension can name, and the threads to draw.
pub fn page_of(drawing: &Drawing, shown: &Shown) -> Result<Page> {
    page_of_parts(drawing, shown, &[])
}

/// An assembly's part: the instances down to it, by id, and its body where it is.
pub type PlacedPart = (Vec<u32>, std::sync::Arc<Body>);

/// The same for an assembly, given its parts, side by side in `shown.body`: a section can leave some of them whole.
pub fn page_of_parts(drawing: &Drawing, shown: &Shown, parts: &[PlacedPart]) -> Result<Page> {
    page_with(drawing, shown, &More { parts, flat: None })
}

/// What only some kinds of views ask for.
#[derive(Clone, Copy, Default)]
pub struct More<'a> {
    /// An assembly's parts, side by side in `Shown::body`, for sections that leave some whole.
    pub parts: &'a [PlacedPart],
    /// Lays the sheet metal part flat, for flat views: `Document::flat_pattern`. Only called if there's one.
    pub flat: Option<&'a dyn Fn() -> Result<FlatPattern>>,
}

/// The same with everything that any view can ask for.
pub fn page_with(drawing: &Drawing, shown: &Shown, more: &More) -> Result<Page> {
    let parts = more.parts;
    let body = shown.body;
    let (w, h) = drawing.size()?;
    let mut page = Page { width: w, height: h, language: drawing.language, ..Page::default() };
    if drawing.views.is_empty() {
        return Err(Error::InvalidInput("a drawing needs a view".into()));
    }
    if let Some(s) = drawing.scale.filter(|s| !(s.is_finite() && *s > 0.0)) {
        return Err(Error::InvalidInput(format!("a drawing's scale must be above 0, not {s}")));
    }
    // Each view's lines, in the model's units.
    let size = body.aabb().diagonal().max(1e-9);
    // Fine enough for the largest scale it might be drawn at: a twentieth of a millimetre on the sheet.
    let largest = drawing.scale.unwrap_or(SCALES[0]).max(drawing.views.iter().filter_map(|v| v.scale).fold(0.0, f64::max));
    let chord = hlr::mesh_chord(body, 0.05 / largest.max(1e-9)).min(size * 2e-3);
    let round = Rc::new(hlr::round_axes(body));
    for v in &drawing.views {
        for path in v.whole.iter().filter(|w| !parts.iter().any(|(p, _)| p.starts_with(w))) {
            let ids = path.iter().map(u32::to_string).collect::<Vec<_>>().join(", ");
            page.notes.push(format!("view {}: there's no part at instance {ids} to leave whole", v.id));
        }
    }
    // Views taken from others come after them, whichever order they're listed in.
    let mut seen: Vec<(u32, Seen)> = Vec::with_capacity(drawing.views.len());
    let mut waiting: Vec<&View> = drawing.views.iter().collect();
    loop {
        let before = waiting.len();
        let still: Vec<u32> = waiting.iter().map(|v| v.id).collect();
        waiting.retain(|v| {
            if v.kind.of().is_some_and(|of| still.contains(&of)) {
                return true;
            }
            match see(v, body, more, chord, &round, &seen) {
                Ok(s) => seen.push((v.id, s)),
                Err(why) => page.notes.push(format!("view {}: {}", v.id, plainly(&why))),
            }
            false
        });
        if waiting.len() == before {
            page.notes.extend(waiting.iter().map(|v| format!("view {}: it's taken from itself", v.id)));
            break;
        }
    }
    // Before they're placed, each view is about the sheet's corner, at the sheet's scale of 1.
    let mut placed: Vec<Placed> = Vec::with_capacity(seen.len());
    for v in &drawing.views {
        if let Some((_, s)) = seen.iter().find(|s| s.0 == v.id) {
            let (across, upward) = read_out(v, s, &mut page.notes);
            let middle = v2(across.lo + across.hi, upward.lo + upward.hi) * 0.5;
            let center = s.frame.right * middle.x + s.frame.up * middle.y + s.frame.toward * s.depth;
            placed.push(Placed { view: v, frame: s.frame, lines: s.lines.clone(), center, across, upward, circle: s.circle, at: v2(0.0, 0.0), scale: s.ratio, cut: s.cut, chord: s.chord, hidden: s.hidden, flat: s.flat.clone() });
        }
    }
    // What each dimension measures doesn't depend on the scale, so it's worked out once.
    let mut ready: Vec<(&Dimension, Result<measure::Ready>)> = Vec::with_capacity(drawing.dimensions.len());
    for d in &drawing.dimensions {
        if let Some(p) = placed.iter().find(|p| p.view.id == d.view) {
            // Names are of the part as it's bent, whose faces are elsewhere.
            let bent = |_: &Value| Err(Error::InvalidInput("a flat view's dimensions are between places on the flat part, given as points, not names: names are of the part as it's bent".into()));
            ready.push((d, match &p.flat {
                Some(flat) => measure::measure(p, d, &Shown { body: &flat.body, find: &bent, name: &|_| None, threads: &[] }),
                None => measure::measure(p, d, shown),
            }));
        }
    }
    // The scale: the largest standard one at which the layout fits the space above the title block, or as given.
    let area = (v2(LEFT, EDGE + BLOCK_H), v2(w - EDGE, h - EDGE));
    let cells = layout_cells(&placed, drawing.projection);
    let ratios: Vec<f64> = placed.iter().map(|p| p.scale).collect();
    // Each view at a scale about the sheet's corner, with what hangs over it, and the grid they make.
    let mut lay = |s: f64| {
        for (p, r) in placed.iter_mut().zip(&ratios) {
            p.scale = s * r;
        }
        let over: Vec<Overhang> = (0..placed.len()).map(|i| overhang(&marks(drawing, &placed, i, &ready), &placed[i])).collect();
        let halves: Vec<Vec2> = placed.iter().map(Placed::half).collect();
        let (size, middles) = place::grid(&halves, &over, &cells);
        // What each view that the layout places takes up, from the grid's top left corner.
        let taken: Vec<(Vec2, Vec2)> = (0..placed.len()).filter(|i| placed[*i].view.at.is_none()).map(|i| (middles[i] - halves[i] - v2(over[i][0], over[i][2]), middles[i] + halves[i] + v2(over[i][1], over[i][3]))).collect();
        let corner = place::corner_clear_of(area, size, &taken, &drawing.keep_clear);
        (size, middles, corner)
    };
    let (scale, (grid, middles, clear)) = match drawing.scale {
        Some(s) => (s, lay(s)),
        None => {
            let mut last = None;
            for &s in SCALES {
                let made = lay(s);
                let done = made.2.is_some();
                last = Some((s, made));
                if done {
                    break;
                }
            }
            last.expect("there are standard scales")
        }
    };
    page.scale = scale;
    // Where each view goes: on the grid, centered in the space, or where it's told.
    let corner = clear.unwrap_or_else(|| {
        if !drawing.keep_clear.is_empty() {
            page.notes.push("there's no place on the sheet where the views fit off what's to be kept clear: use a larger sheet, a smaller scale, or places of their own for the views".into());
        }
        place::centered(area, grid)
    });
    for (p, m) in placed.iter_mut().zip(middles) {
        p.at = p.view.at.map_or(corner + m, |a| v2(a[0], a[1]));
    }
    // A view drawn much larger than its mesh was made for is made again: a detail, mostly.
    for p in placed.iter_mut() {
        let need = (0.05 / p.scale).max(size * 1e-5).max(1e-6);
        if need < 0.5 * chord {
            if let Some((_, s)) = seen.iter_mut().find(|s| s.0 == p.view.id) {
                let hidden = s.hidden;
                s.again(need, hidden)?;
                p.lines = s.lines.clone();
            }
        }
    }
    for i in 0..placed.len() {
        draw_view(&mut page, &placed[i]);
        if placed[i].flat.is_none() {
            threads::draw(&mut page, &placed[i], shown.threads);
        }
        let on = marks(drawing, &placed, i, &ready);
        page.lines.extend(on.lines);
        page.fills.extend(on.fills);
        page.texts.extend(on.texts);
        page.notes.extend(on.notes);
        page.values.extend(on.values);
    }
    for (d, r) in &ready {
        for (unclear, text) in r.iter().flat_map(|r| &r.warnings) {
            page.warnings.push(Warning { dimension: d.id, unclear: *unclear, text: format!("dimension {}: {text}", d.id) });
        }
    }
    for d in &drawing.dimensions {
        if !placed.iter().any(|p| p.view.id == d.view) {
            let there = drawing.views.iter().any(|v| v.id == d.view);
            page.notes.push(format!("dimension {}: {}", d.id, if there { format!("its view, {}, isn't drawn", d.view) } else { format!("there's no view {}", d.view) }));
        }
    }
    page.views = placed.iter().map(Placed::told).collect();
    border_and_title(&mut page, drawing, scale);
    Ok(page)
}

/// Each view's cell: the six by projection, then the others in the cells to the right, top first.
fn layout_cells(views: &[Placed], projection: Projection) -> Vec<(i32, i32)> {
    let wanted: Vec<Option<(i32, i32)>> = views.iter().map(|p| p.view.kind.cell(projection)).collect();
    let right = wanted.iter().flatten().map(|c| c.0).max().unwrap_or(0);
    let mut out: Vec<(i32, i32)> = Vec::with_capacity(views.len());
    let mut spare = (0..).flat_map(|k: i32| [(right + 1 + k, -1), (right + 1 + k, 0), (right + 1 + k, 1)]);
    for w in wanted {
        let mut c = match w {
            Some(c) => c,
            None => spare.next().expect("there are always more cells"),
        };
        // One of the six asked for twice goes on along its row.
        while out.contains(&c) {
            c = match w {
                Some(_) => (c.0 + 1, c.1),
                None => spare.next().expect("there are always more cells"),
            };
        }
        out.push(c);
    }
    out
}

/// How far what's drawn round a view goes past it.
fn overhang(on: &Page, p: &Placed) -> Overhang {
    let (lo, hi) = p.bounds();
    match extent(on) {
        Some((a, b)) => [(lo.x - a.x).max(0.0), (b.x - hi.x).max(0.0), (lo.y - a.y).max(0.0), (b.y - hi.y).max(0.0)],
        None => [0.0; 4],
    }
}

/// The corners of everything on a page: lines, arrowheads and texts, by their estimated widths.
fn extent(page: &Page) -> Option<(Vec2, Vec2)> {
    let mut all: Vec<Vec2> = page.lines.iter().flat_map(|l| l.1.iter().copied()).chain(page.fills.iter().flatten().copied()).collect();
    for t in &page.texts {
        let (c, s) = (t.angle.to_radians().cos(), t.angle.to_radians().sin());
        let w = out::text_width(&t.text, t.height);
        let from = match t.align {
            Align::Left => 0.0,
            Align::Center => -w / 2.0,
            Align::Right => -w,
        };
        for (x, y) in [(from, 0.0), (from + w, 0.0), (from, t.height), (from + w, t.height)] {
            all.push(t.at + v2(x * c - y * s, x * s + y * c));
        }
    }
    let first = *all.first()?;
    Some(all.iter().fold((first, first), |(a, b), p| (v2(a.x.min(p.x), a.y.min(p.y)), v2(b.x.max(p.x), b.y.max(p.y)))))
}

fn draw_view(page: &mut Page, p: &Placed) {
    for (pen, runs) in [(Pen::Hidden, &p.lines.hidden), (Pen::Thin, &p.lines.tangent), (Pen::Thick, &p.lines.visible)] {
        for run in runs {
            for piece in p.run(run) {
                page.line(pen, piece);
            }
        }
    }
    // Center marks on circles seen face on, at least half round, and center lines along axes seen side on, each 3 past.
    for c in &p.lines.circles {
        if c.covered() < PI - 1e-6 || !p.shows_circle(c) || !(p.hidden || c.seen) {
            continue;
        }
        let (o, r) = (p.sheet(c.center), c.radius * p.scale + 3.0);
        for d in [v2(r, 0.0), v2(0.0, r)] {
            for piece in p.keep(vec![o - d, o + d]) {
                page.line(Pen::Center, piece);
            }
        }
    }
    for (a, b) in &p.lines.axes {
        if a.dist(*b) * p.scale < 1e-9 {
            continue;
        }
        // Its two ends go on past it; ends that a break makes don't.
        let past = (*b - *a).normalized() * (3.0 / p.scale);
        let ends = [p.sheet(*a), p.sheet(*b)];
        let d = (ends[1] - ends[0]).normalized() * 3.0;
        let runs = if p.broken() {
            let mut runs = p.run(&[*a, *b]);
            for q in runs.iter_mut().flatten() {
                if q.dist(ends[0]) < 1e-9 {
                    *q = *q - d;
                } else if q.dist(ends[1]) < 1e-9 {
                    *q = *q + d;
                }
            }
            runs
        } else {
            p.run(&[*a - past, *b + past])
        };
        for piece in runs {
            page.line(Pen::Center, piece);
        }
    }
    // Hatching on cut faces: thin lines at 45 degrees, 3 apart, leaning the other way on a part beside another.
    for kind in 0..hlr::HATCHINGS {
        let tris = p.cut(kind);
        if tris.is_empty() {
            continue;
        }
        let mut lines = Page::default();
        hatch(&mut lines, &tris, 3.0, kind);
        // A part that's left whole stands out of the plane, over the hatching.
        let bare = lines.lines.into_iter().flat_map(|(pen, line)| if p.view.whole.is_empty() { vec![(pen, line)] } else { p.uncovered(&line).into_iter().map(|l| (pen, l)).collect() });
        for (pen, line) in bare {
            for piece in p.keep(line) {
                page.line(pen, piece);
            }
        }
    }
    if let Some((_, r)) = p.circle {
        page.line(Pen::Thin, ring(p.at, r * p.scale));
    }
    break_lines(page, p);
}

fn ring(o: Vec2, r: f64) -> Vec<Vec2> {
    (0..=96).map(|k| k as f64 / 96.0 * TAU).map(|t| o + v2(t.cos(), t.sin()) * r).collect()
}

/// The lines either side of what a break leaves out: thin, across what's drawn there, with a zigzag in the middle.
fn break_lines(page: &mut Page, p: &Placed) {
    for (upright, axis) in [(true, &p.across), (false, &p.upward)] {
        let turn = |x: f64, y: f64| if upright { v2(x, y) } else { v2(y, x) };
        for &(from, to) in &axis.breaks {
            // How far across the view's own lines reach at the two sides.
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for w in p.lines.visible.iter().chain(&p.lines.hidden).flat_map(|l| l.windows(2)) {
                let (a, b) = (turn(w[0].x, w[0].y), turn(w[1].x, w[1].y));
                for x in [from, to] {
                    if (a.x <= x) != (b.x <= x) {
                        let y = a.y + (x - a.x) / (b.x - a.x) * (b.y - a.y);
                        (lo, hi) = (lo.min(y), hi.max(y));
                    }
                }
            }
            if !(hi >= lo) {
                continue;
            }
            for x in [from, to] {
                let (a, b) = (p.sheet(turn(x, lo)), p.sheet(turn(x, hi)));
                let (a, b) = (turn(a.x, a.y), turn(b.x, b.y));
                let (y0, y1, m) = (a.y - 2.0, b.y + 2.0, (a.y + b.y) / 2.0);
                let mut line = vec![(a.x, y0)];
                if y1 - y0 > 6.0 {
                    line.extend([(a.x, m - 1.5), (a.x + 1.0, m - 0.5), (a.x - 1.0, m + 0.5), (a.x, m + 1.5)]);
                }
                line.push((a.x, y1));
                page.line(Pen::Thin, line.into_iter().map(|(x, y)| turn(x, y)).collect());
            }
        }
    }
}

/// Everything drawn round a view: its dimensions, the marks on it of the views taken from it, and its label. By itself,
/// so that the layout can tell how much room it takes. Notes say what couldn't be drawn.
fn marks(drawing: &Drawing, placed: &[Placed], i: usize, ready: &[(&Dimension, Result<measure::Ready>)]) -> Page {
    let (mut page, p) = (Page { language: drawing.language, ..Page::default() }, &placed[i]);
    for q in placed {
        match &q.view.kind {
            // Where a section is cut: on the first of the six views that sees its plane edge on.
            ViewKind::Section { point, normal, letter } => {
                let on = placed.iter().find(|o| o.view.kind.cell(drawing.projection).is_some() && o.frame.toward.dot(*normal).abs() < 1e-9);
                if on.is_some_and(|o| o.view.id == p.view.id) {
                    if let Err(why) = cutting_line(&mut page, p, *point, *normal, letter) {
                        page.notes.push(format!("view {}: its cutting line isn't drawn on view {}: {}", q.view.id, p.view.id, plainly(&why)));
                    }
                }
            }
            ViewKind::Detail { of, center, radius, letter } if *of == p.view.id => {
                let o = p.frame.flat(*center);
                let r = v2(*radius, *radius);
                if p.piece(o).is_none() || p.piece(o - r) != p.piece(o) || p.piece(o + r) != p.piece(o) {
                    page.notes.push(format!("view {}: its circle isn't drawn on view {of}, whose break it runs into", q.view.id));
                    continue;
                }
                let (o, r) = (p.sheet(o), radius * p.scale);
                page.line(Pen::Thin, ring(o, r));
                let d = v2(-0.5, 0.75f64.sqrt());
                page.text(o + d * (r + 1.5), 5.0, letter, Align::Right, 0.0);
            }
            // Which way an auxiliary view looks: an arrow at the edge of the view it's taken from.
            ViewKind::Auxiliary { of, normal, letter } if *of == p.view.id => {
                let n = p.frame.flat(*normal).normalized();
                let half = p.half();
                let edge = (half.x / n.x.abs().max(1e-12)).min(half.y / n.y.abs().max(1e-12));
                let tip = p.at + n * (edge + 4.0);
                page.line(Pen::Thin, vec![tip, tip + n * 10.0]);
                page.arrow(tip, -n);
                page.text(tip + n * 14.0 - v2(0.0, 2.5), 5.0, letter, Align::Center, 0.0);
            }
            _ => {}
        }
    }
    // Dimensions. A circle given one here isn't given another automatically.
    let mut circles_done: Vec<(Vec2, f64)> = Vec::new();
    for (d, ready) in ready.iter().filter(|d| d.0.view == p.view.id) {
        let drawn = ready.as_ref().map_err(Error::clone).and_then(|r| dims::dimension(&mut page, p, d, &r.measure));
        match drawn {
            Ok(on) => circles_done.extend(on),
            Err(why) => page.notes.push(format!("dimension {}: {}", d.id, plainly(&why))),
        }
    }
    if let Some(flat) = &p.flat {
        bend_lines(&mut page, p, flat);
    }
    if drawing.auto_dimensions && (p.view.kind.cell(drawing.projection).is_some() || p.view.kind == ViewKind::Flat) {
        dims::automatic(&mut page, p, circles_done);
    }
    // Its label, under all that.
    let words = drawing.language.words();
    let label = match &p.view.kind {
        ViewKind::Section { letter, .. } if p.view.scale.is_some_and(|s| s != 1.0) => format!("{} {letter}-{letter} ({})", words.section, drawing.language.number(format_scale(p.scale))),
        ViewKind::Section { letter, .. } => format!("{} {letter}-{letter}", words.section),
        ViewKind::Detail { letter, .. } => format!("{} {letter} ({})", words.detail, drawing.language.number(format_scale(p.scale))),
        ViewKind::Auxiliary { letter, .. } if p.view.scale.is_some_and(|s| s != 1.0) => format!("{} {letter} ({})", words.view, drawing.language.number(format_scale(p.scale))),
        ViewKind::Auxiliary { letter, .. } => format!("{} {letter}", words.view),
        ViewKind::Flat if p.view.scale.is_some_and(|s| s != 1.0) => format!("{} ({})", words.flat, drawing.language.number(format_scale(p.scale))),
        ViewKind::Flat => words.flat.to_string(),
        _ => return page,
    };
    let under = p.bounds().0.y - 10.0;
    let y = extent(&page).map_or(under, |(lo, _)| under.min(lo.y - 8.0));
    page.text(v2(p.at.x, y), 5.0, label, Align::Center, 0.0);
    page
}

/// A flat part's bends: a line along the middle of each, and on the longest piece of each what the brake needs to know.
fn bend_lines(page: &mut Page, p: &Placed, flat: &FlatPattern) {
    let words = page.language.words();
    for (k, b) in flat.bends.iter().enumerate() {
        let on = |q: Vec2| p.frame.flat(flat.frame.to_world(v3(q.x, q.y, 0.0)));
        for run in p.run(&[on(b.a), on(b.b)]) {
            page.line(Pen::Center, run);
        }
        let longest = !flat.bends.iter().enumerate().any(|(j, o)| o.name == b.name && (o.a.dist(o.b), k) > (b.a.dist(b.b), j));
        let middle = on(b.a).lerp(on(b.b), 0.5);
        if !longest || p.shows(middle).is_err() {
            continue;
        }
        let (from, to) = (p.sheet(on(b.a)), p.sheet(on(b.b)));
        // Read from below or from the right.
        let mut along = (to - from).normalized();
        if along.x < -1e-9 || (along.x.abs() <= 1e-9 && along.y < 0.0) {
            along = -along;
        }
        let says = format!("{} {}° R{}", if b.up { words.up } else { words.down }, format_length(b.degrees), format_length(b.radius));
        page.text(p.sheet(middle) + v2(-along.y, along.x) * 1.0, 2.5, page.language.number(says), Align::Center, along.y.atan2(along.x).to_degrees());
    }
}

/// Hatches the area the triangles cover, with lines at 45 degrees `spacing` apart: up to the right for the kinds 0 and 2, up
/// to the left for 1 and 3, and halfway between the lines of the first two for the last two.
fn hatch(page: &mut Page, tris: &[[Vec2; 3]], spacing: f64, kind: u8) {
    // Along u = (1, 1) / sqrt 2, lines at v = (-1, 1) / sqrt 2 steps, or a quarter turn on.
    let (u, v) = (v2(1.0, 1.0) * std::f64::consts::FRAC_1_SQRT_2, v2(-1.0, 1.0) * std::f64::consts::FRAC_1_SQRT_2);
    let (u, v) = if kind % 2 == 1 { (v, -u) } else { (u, v) };
    let phase = if kind >= 2 { 0.5 } else { 0.0 };
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for t in tris {
        for p in t {
            lo = lo.min(p.dot(v));
            hi = hi.max(p.dot(v));
        }
    }
    let mut k = (lo / spacing - phase).ceil() + phase;
    while k * spacing <= hi {
        let at = k * spacing;
        // Where the line crosses each triangle, as a stretch along u, joined where they touch.
        let mut spans: Vec<(f64, f64)> = Vec::new();
        for t in tris {
            let mut hits = Vec::new();
            for i in 0..3 {
                let (a, b) = (t[i], t[(i + 1) % 3]);
                let (da, db) = (a.dot(v) - at, b.dot(v) - at);
                if (da <= 0.0 && db > 0.0) || (db <= 0.0 && da > 0.0) {
                    let s = da / (da - db);
                    hits.push((a + (b - a) * s).dot(u));
                }
            }
            if hits.len() == 2 {
                spans.push((hits[0].min(hits[1]), hits[0].max(hits[1])));
            }
        }
        spans.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut merged: Vec<(f64, f64)> = Vec::new();
        for s in spans {
            match merged.last_mut() {
                Some(m) if s.0 <= m.1 + 1e-6 => m.1 = m.1.max(s.1),
                _ => merged.push(s),
            }
        }
        for (a, b) in merged {
            if b - a > 1e-3 {
                page.line(Pen::Thin, vec![u * a + v * at, u * b + v * at]);
            }
        }
        k += 1.0;
    }
}

/// The line a section is cut along, on a view that sees its plane edge on: long and short dashes, thick at the ends, with
/// arrows showing which way the section looks, and its letter.
fn cutting_line(page: &mut Page, on: &Placed, point: Vec3, normal: Vec3, letter: &str) -> Result<()> {
    let along = on.frame.flat(on.frame.toward.cross(normal)).normalized();
    let through = on.frame.flat(point);
    // From one side of the view to the other, by where the line crosses its sides.
    let (lo, hi) = (on.lines.lo, on.lines.hi);
    let (mut t0, mut t1) = (f64::NEG_INFINITY, f64::INFINITY);
    for (d, at, l, h) in [(along.x, through.x, lo.x, hi.x), (along.y, through.y, lo.y, hi.y)] {
        if d.abs() > 1e-9 {
            let (u, v) = ((l - at) / d, (h - at) / d);
            (t0, t1) = (t0.max(u.min(v)), t1.min(u.max(v)));
        }
    }
    let (a, b) = (through + along * t0, through + along * t1);
    if on.broken() {
        let square = along.x.abs() < 1e-9 || along.y.abs() < 1e-9;
        if !square && on.piece(a) != on.piece(b) {
            return Err(Error::InvalidInput("it would cross that view's break at a slant".into()));
        }
        // Lying in what's left out, both of its ends are.
        if (along.x.abs() < 1e-9 && on.across.piece(through.x).is_none()) || (along.y.abs() < 1e-9 && on.upward.piece(through.y).is_none()) {
            return Err(Error::InvalidInput("it's in what that view's break leaves out".into()));
        }
    }
    // A little past the view.
    let (a, b) = (on.sheet(a), on.sheet(b));
    let d = (b - a).normalized();
    let (a, b) = (a - d * 5.0, b + d * 5.0);
    page.line(Pen::Center, vec![a, b]);
    page.line(Pen::Frame, vec![a, a + d * 5.0]);
    page.line(Pen::Frame, vec![b - d * 5.0, b]);
    // The arrows point the way the section looks, against its normal.
    let look = on.frame.flat(-normal).normalized();
    for foot in [a, b] {
        page.line(Pen::Thin, vec![foot, foot + look * 8.0]);
        page.arrow(foot + look * 8.0, look);
        page.text(foot + look * 12.0 - v2(0.0, 2.5), 5.0, letter, Align::Center, 0.0);
    }
    Ok(())
}

/// The border, and the title block in the bottom right corner with the projection's symbol.
fn border_and_title(page: &mut Page, drawing: &Drawing, scale: f64) {
    let (w, h) = (page.width, page.height);
    page.line(Pen::Frame, vec![v2(LEFT, EDGE), v2(w - EDGE, EDGE), v2(w - EDGE, h - EDGE), v2(LEFT, h - EDGE), v2(LEFT, EDGE)]);
    let (x0, y0) = (w - EDGE - BLOCK_W, EDGE);
    let (x1, y1) = (w - EDGE, EDGE + BLOCK_H);
    page.line(Pen::Frame, vec![v2(x0, y0), v2(x1, y0), v2(x1, y1), v2(x0, y1), v2(x0, y0)]);
    // Rows of 10, 10, 10 and 10; the top row is the title.
    for k in 1..4 {
        let y = y0 + 10.0 * k as f64;
        page.line(Pen::Thin, vec![v2(x0, y), v2(x1, y)]);
    }
    let col = |x: f64, from: f64, to: f64, page: &mut Page| page.line(Pen::Thin, vec![v2(x0 + x, y0 + from), v2(x0 + x, y0 + to)]);
    for x in [45.0, 90.0, 135.0] {
        col(x, 0.0, 30.0, page);
    }
    let t = &drawing.title;
    let field = |page: &mut Page, cx: f64, row: usize, label: &str, value: &str| {
        let y = y0 + 10.0 * row as f64;
        page.text(v2(x0 + cx + 1.5, y + 7.0), 1.8, label, Align::Left, 0.0);
        page.text(v2(x0 + cx + 1.5, y + 1.8), 3.0, value, Align::Left, 0.0);
    };
    let (sheet, words) = (drawing.sheet.to_ascii_uppercase(), drawing.language.words());
    field(page, 0.0, 0, words.drawn_by, &t.author);
    field(page, 45.0, 0, words.date, &t.date);
    field(page, 90.0, 0, words.sheet, &sheet);
    field(page, 135.0, 0, words.revision, &t.revision);
    field(page, 0.0, 1, words.part, &t.part);
    field(page, 45.0, 1, words.material, &t.material);
    field(page, 90.0, 1, words.scale, &drawing.language.number(format_scale(scale)));
    field(page, 135.0, 1, words.units, "mm");
    field(page, 0.0, 2, words.number, &t.number);
    field(page, 90.0, 2, words.company, &t.company);
    page.text(v2(x0 + 3.0, y0 + 32.5), 5.0, if t.title.is_empty() { &t.part } else { &t.title }, Align::Left, 0.0);
    // The projection symbol, right of the title: a cone's side seen as a trapezoid, its narrow end left, and its end seen as
    // two circles, to the right of it in first angle and to the left in third.
    let first = drawing.projection == Projection::FirstAngle;
    let (sx, sy) = (x1 - 34.0, y0 + 35.0);
    let (cone, circles) = if first { (sx, sx + 22.0) } else { (sx + 12.0, sx + 3.0) };
    page.line(Pen::Thin, vec![v2(cone, sy - 1.5), v2(cone + 8.0, sy - 3.0), v2(cone + 8.0, sy + 3.0), v2(cone, sy + 1.5), v2(cone, sy - 1.5)]);
    for r in [1.5, 3.0] {
        let ring: Vec<Vec2> = (0..=32).map(|k| v2(circles, sy) + v2((k as f64 / 32.0 * TAU).cos(), (k as f64 / 32.0 * TAU).sin()) * r).collect();
        page.line(Pen::Thin, ring);
    }
}

// ----- JSON -----

fn bad(what: &str) -> Error {
    Error::InvalidInput(format!("a drawing's {what} is missing or wrong"))
}

fn num(v: f64) -> Value {
    Value::Num(v)
}

fn vec3_value(v: Vec3) -> Value {
    Value::Arr(vec![num(v.x), num(v.y), num(v.z)])
}

fn read_vec3(v: &Value) -> Result<Vec3> {
    match v.as_array() {
        Some([x, y, z]) => match (x.as_f64(), y.as_f64(), z.as_f64()) {
            (Some(x), Some(y), Some(z)) if x.is_finite() && y.is_finite() && z.is_finite() => Ok(v3(x, y, z)),
            _ => Err(Error::InvalidInput("a point must be three numbers".into())),
        },
        _ => Err(Error::InvalidInput("a point must be three numbers".into())),
    }
}

fn spot_value(s: &Spot) -> Value {
    match s {
        Spot::At(p) => vec3_value(*p),
        Spot::Ref(v) => v.clone(),
    }
}

/// What a dimension names: a point as three numbers, or `{"face": ...}`, `{"edge": ...}`, a corner `{"faces": [...]}`, a sketch's
/// point, `{"point": [x, y, z]}` or `"origin"`, which are looked up each time. `key` is the field it's in, for what's wrong.
pub fn read_spot(v: &Value, key: &str) -> Result<Spot> {
    let no = |why: String| Err(Error::InvalidInput(why));
    if let Some(list) = v.as_array() {
        if list.len() == 3 && list.iter().all(|x| x.as_f64().is_some_and(f64::is_finite)) {
            return Ok(Spot::At(read_vec3(v)?));
        }
    }
    let forms = "it's [x, y, z], a face {\"face\": \"f7:side.1\"}, an edge {\"edge\": {\"between\": [\"f1:end\", \"f1:side.0\"]}}, a corner {\"faces\": [...], \"near\": [x, y, z]} or a sketch's point {\"sketch\": 4, \"point\": \"7\"}";
    if let Some(text) = v.as_str().filter(|t| *t != "origin") {
        if FaceKey::parse(text).is_ok() {
            return no(format!("\"{key}\" is \"{text}\", which isn't a point: a face is written {{\"face\": \"{text}\"}}. Otherwise {forms}"));
        }
    }
    let Value::Obj(items) = v else {
        return if v.as_str() == Some("origin") { Ok(Spot::Ref(v.clone())) } else { no(format!("\"{key}\" is {}, which isn't a point: {forms}", v.to_text())) };
    };
    // The instance it's on, in an assembly.
    if let Some(i) = v.get("instance") {
        let id = |x: &Value| x.as_f64().is_some_and(|n| n.fract() == 0.0 && (0.0..4e9).contains(&n));
        if !(id(i) || i.as_array().is_some_and(|l| !l.is_empty() && l.iter().all(id))) {
            return no(format!("\"instance\" in \"{key}\" is an instance's id, or a list of ids down into a sub-assembly, not {}", i.to_text()));
        }
    }
    let allowed: &[&str] = match () {
        _ if v.get("face").is_some() => &["face"],
        _ if v.get("edge").is_some() => &["edge"],
        _ if v.get("faces").is_some() => &["faces", "near"],
        _ if v.get("sketch").is_some() => &["sketch", "point"],
        _ if v.get("point").is_some() => &["point"],
        _ => return no(format!("\"{key}\" is {}, which isn't a point: {forms}", v.to_text())),
    };
    if let Some((k, _)) = items.iter().find(|(k, _)| k != "instance" && !allowed.contains(&k.as_str())) {
        return no(format!("unknown field \"{k}\" in \"{key}\"; it takes {}, and in an assembly instance", allowed.join(", ")));
    }
    // Each read as it will be when it's looked up.
    let inside = |e: Error| Error::InvalidInput(format!("\"{key}\": {}", plainly(&e)));
    match allowed[0] {
        "face" => match v.get("face").and_then(Value::as_str) {
            Some(text) => FaceKey::parse(text).map(|_| ()).map_err(inside)?,
            None => return no(format!("\"{key}\": \"face\" is a face's key, as in {{\"face\": \"f7:side.1\"}}")),
        },
        "edge" => read_edge_select(v.get("edge").expect("it's there")).map(|_| ()).map_err(inside)?,
        _ => {
            let bare = Value::Obj(items.iter().filter(|(k, _)| k != "instance").cloned().collect());
            read_point_ref(&bare).map(|_| ()).map_err(inside)?;
        }
    }
    Ok(Spot::Ref(v.clone()))
}

/// Refuses a field that isn't one of these, saying what's taken.
pub fn known_fields(v: &Value, allowed: &[&str], what: &str) -> Result<()> {
    let Value::Obj(items) = v else {
        return Err(Error::InvalidInput(format!("{what} is an object with any of {}, not {}", allowed.join(", "), v.to_text())));
    };
    match items.iter().find(|(k, _)| !allowed.contains(&k.as_str())) {
        Some((k, _)) => Err(Error::InvalidInput(format!("unknown field \"{k}\" in {what}; it takes {}", allowed.join(", ")))),
        None => Ok(()),
    }
}

/// A view's breaks, `[{"along": "horizontal", "from": [x, y, z], "to": [x, y, z]}]`.
pub fn read_breaks(v: &Value) -> Result<Vec<Break>> {
    for b in v.as_array().unwrap_or(&[]) {
        known_fields(b, &["along", "from", "to"], "a break")?;
        text_field(b, "along")?;
    }
    breaks_in_file(v)
}

/// A field that has to be text, if it's there.
fn text_field(v: &Value, key: &str) -> Result<()> {
    match v.get(key) {
        Some(x) if x.as_str().is_none() => Err(Error::InvalidInput(format!("\"{key}\" must be text, not {}", x.to_text()))),
        _ => Ok(()),
    }
}

/// The same as a file has it, where a field this doesn't know is left alone.
fn breaks_in_file(v: &Value) -> Result<Vec<Break>> {
    let list = v.as_array().ok_or_else(|| Error::InvalidInput("\"breaks\" must be a list".into()))?;
    list.iter()
        .map(|b| {
            let end = |key: &str| read_vec3(b.get(key).ok_or_else(|| Error::InvalidInput(format!("a break needs \"{key}\", a point")))?);
            Ok(Break { along: read_along(b, "horizontal", false)?, from: end("from")?, to: end("to")? })
        })
        .collect()
}

fn read_along(v: &Value, default: &str, aligned: bool) -> Result<Along> {
    Ok(match v.get("along").and_then(Value::as_str).unwrap_or(default) {
        "horizontal" => Along::Horizontal,
        "vertical" => Along::Vertical,
        "aligned" if aligned => Along::Aligned,
        other => return Err(Error::InvalidInput(format!("unknown \"along\" \"{other}\"; expected horizontal{}", if aligned { ", vertical or aligned" } else { " or vertical" }))),
    })
}

fn along_value(along: Along) -> Value {
    Value::str(match along {
        Along::Horizontal => "horizontal",
        Along::Vertical => "vertical",
        Along::Aligned => "aligned",
    })
}

fn read_id(v: &Value, key: &str) -> Option<u32> {
    v.get(key).and_then(Value::as_f64).filter(|n| n.fract() == 0.0 && *n >= 1.0 && *n < 4e9).map(|n| n as u32)
}

/// What a view looks at, refusing what isn't a field of that kind of view.
pub fn read_view_kind(v: &Value) -> Result<ViewKind> {
    let kind = view_kind_in_file(v)?;
    text_field(v, "letter")?;
    let own: &[&str] = match kind {
        ViewKind::Section { .. } => &["point", "normal", "letter", "whole"],
        ViewKind::Detail { .. } => &["of", "center", "radius", "letter"],
        ViewKind::Auxiliary { .. } => &["of", "normal", "letter"],
        _ => &[],
    };
    let what = format!("{} {} view", if matches!(kind, ViewKind::Iso | ViewKind::Auxiliary { .. }) { "an" } else { "a" }, kind.name());
    only_fields(v, &["id", "tab", "type"], &[own, &["at", "scale", "hidden", "breaks"]].concat(), &what)?;
    Ok(kind)
}

/// A drawing's `keep_clear`: boxes on the sheet, each its left, bottom, right and top.
pub fn read_keep_clear(v: &Value) -> Result<Vec<[f64; 4]>> {
    let one = |x: &Value| -> Option<[f64; 4]> {
        let list: Vec<f64> = x.as_array()?.iter().map(Value::as_f64).collect::<Option<_>>()?;
        <[f64; 4]>::try_from(list).ok().filter(|b| b.iter().all(|c| c.is_finite()) && b[2] > b[0] && b[3] > b[1])
    };
    v.as_array()
        .and_then(|list| list.iter().map(one).collect())
        .ok_or_else(|| Error::InvalidInput("\"keep_clear\" is a list of boxes on the sheet, each [left, bottom, right, top] in millimetres from its bottom left, as in [[230, 200, 410, 287]]".into()))
}

/// A section's `whole`: instances' ids, or lists of ids down into sub-assemblies.
pub fn read_whole(v: &Value) -> Result<Vec<Vec<u32>>> {
    let id = |x: &Value| x.as_f64().filter(|n| n.fract() == 0.0 && *n >= 0.0 && *n < 4e9).map(|n| n as u32);
    let path = |x: &Value| match x {
        Value::Arr(list) if !list.is_empty() => list.iter().map(id).collect::<Option<Vec<u32>>>(),
        one => id(one).map(|i| vec![i]),
    };
    v.as_array()
        .and_then(|list| list.iter().map(path).collect())
        .ok_or_else(|| Error::InvalidInput("\"whole\" is a list of the instances a section leaves uncut, each by its id, or a list of ids down into a sub-assembly, as in [3, [4, 1]]".into()))
}

/// Refuses a field that's in neither list, naming only those of the second as what's taken.
fn only_fields(v: &Value, also: &[&str], takes: &[&str], what: &str) -> Result<()> {
    let Value::Obj(items) = v else { return known_fields(v, takes, what) };
    let rest = items.iter().filter(|(k, _)| !also.contains(&k.as_str())).cloned().collect();
    known_fields(&Value::Obj(rest), takes, what)
}

fn view_kind_in_file(v: &Value) -> Result<ViewKind> {
    let name = v.get("type").and_then(Value::as_str).ok_or_else(|| bad("view type"))?;
    let letter = || v.get("letter").and_then(Value::as_str).unwrap_or("A").to_string();
    let normal = || -> Result<Vec3> {
        let n = read_vec3(v.get("normal").ok_or_else(|| Error::InvalidInput(format!("{} {name} view needs a \"normal\"", if name == "auxiliary" { "an" } else { "a" })))?)?;
        if !(n.norm() > 1e-12) {
            return Err(Error::InvalidInput(format!("{} {name}'s normal can't be nothing", if name == "auxiliary" { "an" } else { "a" })));
        }
        Ok(n.normalized())
    };
    let of = || read_id(v, "of").ok_or_else(|| Error::InvalidInput(format!("\"of\" must be the id of the view the {name} is taken from")));
    Ok(match name {
        "front" => ViewKind::Front,
        "back" => ViewKind::Back,
        "top" => ViewKind::Top,
        "bottom" => ViewKind::Bottom,
        "left" => ViewKind::Left,
        "right" => ViewKind::Right,
        "iso" => ViewKind::Iso,
        "flat" => ViewKind::Flat,
        "section" => {
            let point = v.get("point").map_or(Ok(Vec3::ZERO), read_vec3)?;
            ViewKind::Section { point, normal: normal()?, letter: letter() }
        }
        "detail" => {
            let center = read_vec3(v.get("center").ok_or_else(|| Error::InvalidInput("a detail needs a \"center\"".into()))?)?;
            let radius = v.get("radius").and_then(Value::as_f64).filter(|r| r.is_finite() && *r > 0.0).ok_or_else(|| Error::InvalidInput("a detail needs a \"radius\" above 0".into()))?;
            ViewKind::Detail { of: of()?, center, radius, letter: letter() }
        }
        "auxiliary" => ViewKind::Auxiliary { of: of()?, normal: normal()?, letter: letter() },
        other => return Err(Error::InvalidInput(format!("unknown view \"{other}\"; expected front, back, top, bottom, left, right, iso, section, detail or auxiliary"))),
    })
}

fn view_kind_items(kind: &ViewKind) -> Vec<(&'static str, Value)> {
    let mut items = vec![("type", Value::str(kind.name()))];
    match kind {
        ViewKind::Section { point, normal, .. } => items.extend([("point", vec3_value(*point)), ("normal", vec3_value(*normal))]),
        ViewKind::Detail { of, center, radius, .. } => items.extend([("of", num(*of as f64)), ("center", vec3_value(*center)), ("radius", num(*radius))]),
        ViewKind::Auxiliary { of, normal, .. } => items.extend([("of", num(*of as f64)), ("normal", vec3_value(*normal))]),
        _ => {}
    }
    if let Some(letter) = kind.letter() {
        items.push(("letter", Value::str(letter)));
    }
    items
}

/// What a dimension measures, refusing what isn't a field of that kind of dimension, and a point that isn't in a form that
/// can be looked up.
pub fn read_dim_kind(v: &Value) -> Result<DimKind> {
    text_field(v, "type")?;
    text_field(v, "along")?;
    let kind = dim_kind(v, &read_spot)?;
    let (what, own): (&str, &[&str]) = match &kind {
        DimKind::Distance { .. } => ("a distance dimension", &["a", "b", "along"]),
        DimKind::Diameter { .. } => ("a diameter dimension", &["near"]),
        DimKind::Radius { .. } => ("a radius dimension", &["near"]),
        DimKind::Angle { .. } => ("an angle dimension", &["vertex", "a", "a2", "b", "b2"]),
        DimKind::Chamfer { .. } => ("a chamfer dimension", &["a", "b", "edge"]),
        DimKind::Ordinate { .. } => ("an ordinate dimension", &["origin", "points", "along"]),
    };
    only_fields(v, &["id", "tab", "view", "type"], &[own, &["offset", "text"]].concat(), what)?;
    let points: Vec<(&Spot, &str)> = match &kind {
        DimKind::Chamfer { a, b, edge } => [(a, "a chamfer's \"a\""), (b, "a chamfer's \"b\"")].into_iter().chain(edge.iter().map(|e| (e, "a chamfer's \"edge\""))).collect(),
        DimKind::Angle { a, b } => [(a, "an angle's \"a\" with another point"), (b, "an angle's \"b\" with another point")].into_iter().filter(|(l, _)| l[0] != l[1]).flat_map(|(l, what)| [(&l[0], what), (&l[1], what)]).collect(),
        _ => Vec::new(),
    };
    match points.into_iter().find(|(s, _)| is_line(s)) {
        Some((_, what)) => Err(Error::InvalidInput(measure::only_points(what))),
        None => Ok(kind),
    }
}

/// Whether a dimension's end names a face or an edge, which can stand for a whole line.
fn is_line(s: &Spot) -> bool {
    matches!(s, Spot::Ref(v) if v.get("face").is_some() || v.get("edge").is_some())
}

/// A dimension's point as a file has it: one that's in no form this knows is kept, and said when it can't be looked up.
fn spot_in_file(v: &Value, _: &str) -> Result<Spot> {
    match v.as_array() {
        Some(list) if list.len() == 3 && list.iter().all(|x| x.as_f64().is_some()) => Ok(Spot::At(read_vec3(v)?)),
        _ => Ok(Spot::Ref(v.clone())),
    }
}

fn dim_kind(v: &Value, spot: &dyn Fn(&Value, &str) -> Result<Spot>) -> Result<DimKind> {
    let name = v.get("type").and_then(Value::as_str).unwrap_or("distance");
    let need = |key: &str| v.get(key).ok_or_else(|| Error::InvalidInput(format!("the {name} dimension needs \"{key}\"")));
    let at = |key: &str| spot(need(key)?, key);
    Ok(match name {
        "distance" => {
            let along = read_along(v, "aligned", true)?;
            DimKind::Distance { a: at("a")?, b: at("b")?, along }
        }
        "diameter" => DimKind::Diameter { near: at("near")? },
        "radius" => DimKind::Radius { near: at("near")? },
        "angle" => match v.get("vertex") {
            Some(_) => DimKind::Angle { a: [at("vertex")?, at("a")?], b: [at("vertex")?, at("b")?] },
            None => {
                let line = |one: &str, two: &str| -> Result<[Spot; 2]> {
                    let first = at(one)?;
                    Ok(if is_line(&first) && v.get(two).is_none() { [first.clone(), first] } else { [first, at(two)?] })
                };
                DimKind::Angle { a: line("a", "a2")?, b: line("b", "b2")? }
            }
        },
        "chamfer" => DimKind::Chamfer { a: at("a")?, b: at("b")?, edge: v.get("edge").map(|e| spot(e, "edge")).transpose()? },
        "ordinate" => {
            let points = need("points")?.as_array().ok_or_else(|| Error::InvalidInput("an ordinate dimension's \"points\" must be a list".into()))?;
            if points.is_empty() {
                return Err(Error::InvalidInput("an ordinate dimension needs a point".into()));
            }
            DimKind::Ordinate { origin: at("origin")?, points: points.iter().map(|p| spot(p, "points")).collect::<Result<_>>()?, along: read_along(v, "horizontal", false)? }
        }
        other => return Err(Error::InvalidInput(format!("unknown dimension \"{other}\"; expected distance, diameter, radius, angle, chamfer or ordinate"))),
    })
}

impl Page {
    /// Where each view went, for an app: see docs/FILE_FORMAT.md, under Drawings.
    pub fn views_json(&self) -> Value {
        let place = |p: Vec2| Value::Arr(vec![num(p.x), num(p.y)]);
        let axis = |a: &Axis| {
            let breaks = a.breaks.iter().map(|b| Value::Arr(vec![num(b.0), num(b.1)])).collect();
            Value::obj(vec![("from", num(a.lo)), ("to", num(a.hi)), ("breaks", Value::Arr(breaks))])
        };
        let one = |v: &PlacedView| {
            let mut items = vec![
                ("id", num(v.id as f64)),
                ("type", Value::str(v.kind)),
                ("at", place(v.at)),
                ("scale", num(v.scale)),
                ("center", vec3_value(v.center)),
                ("right", vec3_value(v.frame.right)),
                ("up", vec3_value(v.frame.up)),
                ("toward", vec3_value(v.frame.toward)),
                ("box", Value::Arr(vec![place(v.lo), place(v.hi)])),
            ];
            if !v.across.breaks.is_empty() || !v.upward.breaks.is_empty() {
                items.extend([("across", axis(&v.across)), ("upward", axis(&v.upward)), ("break_gap", num(BREAK_GAP))]);
            }
            if let Some(r) = v.circle {
                items.push(("circle", num(r)));
            }
            Value::obj(items)
        };
        Value::Arr(self.views.iter().map(one).collect())
    }
}

impl Drawing {
    pub fn to_json(&self) -> Value {
        let views = self.views.iter().map(|v| {
            let mut items = vec![("id", num(v.id as f64))];
            items.extend(view_kind_items(&v.kind));
            if let Some([x, y]) = v.at {
                items.push(("at", Value::Arr(vec![num(x), num(y)])));
            }
            if let Some(s) = v.scale {
                items.push(("scale", num(s)));
            }
            if let Some(hidden) = v.hidden {
                items.push(("hidden", Value::Bool(hidden)));
            }
            if !v.breaks.is_empty() {
                let list = v.breaks.iter().map(|b| Value::obj(vec![("along", along_value(b.along)), ("from", vec3_value(b.from)), ("to", vec3_value(b.to))]));
                items.push(("breaks", Value::Arr(list.collect())));
            }
            if !v.whole.is_empty() {
                let one = |path: &Vec<u32>| match path.as_slice() {
                    [id] => num(*id as f64),
                    ids => Value::Arr(ids.iter().map(|i| num(*i as f64)).collect()),
                };
                items.push(("whole", Value::Arr(v.whole.iter().map(one).collect())));
            }
            Value::obj(items)
        });
        let dims = self.dimensions.iter().map(|d| {
            let mut items = vec![("id", num(d.id as f64)), ("view", num(d.view as f64))];
            match &d.kind {
                DimKind::Distance { a, b, along } => {
                    items.extend([("type", Value::str("distance")), ("a", spot_value(a)), ("b", spot_value(b)), ("along", along_value(*along))]);
                }
                DimKind::Diameter { near } => items.extend([("type", Value::str("diameter")), ("near", spot_value(near))]),
                DimKind::Radius { near } => items.extend([("type", Value::str("radius")), ("near", spot_value(near))]),
                DimKind::Angle { a, b } if [a, b].iter().any(|l| l[0] == l[1] && is_line(&l[0])) => {
                    items.push(("type", Value::str("angle")));
                    for (l, one, two) in [(a, "a", "a2"), (b, "b", "b2")] {
                        items.push((one, spot_value(&l[0])));
                        if l[0] != l[1] || !is_line(&l[0]) {
                            items.push((two, spot_value(&l[1])));
                        }
                    }
                }
                DimKind::Angle { a, b } if a[0] == b[0] => {
                    items.extend([("type", Value::str("angle")), ("vertex", spot_value(&a[0])), ("a", spot_value(&a[1])), ("b", spot_value(&b[1]))]);
                }
                DimKind::Angle { a, b } => {
                    items.extend([("type", Value::str("angle")), ("a", spot_value(&a[0])), ("a2", spot_value(&a[1])), ("b", spot_value(&b[0])), ("b2", spot_value(&b[1]))]);
                }
                DimKind::Chamfer { a, b, edge } => {
                    items.extend([("type", Value::str("chamfer")), ("a", spot_value(a)), ("b", spot_value(b))]);
                    items.extend(edge.iter().map(|e| ("edge", spot_value(e))));
                }
                DimKind::Ordinate { origin, points, along } => {
                    let list = Value::Arr(points.iter().map(spot_value).collect());
                    items.extend([("type", Value::str("ordinate")), ("origin", spot_value(origin)), ("points", list), ("along", along_value(*along))]);
                }
            }
            items.push(("offset", num(d.offset)));
            if let Some(t) = &d.text {
                items.push(("text", Value::str(t)));
            }
            Value::obj(items)
        });
        let t = &self.title;
        let title = Value::obj(
            [("title", &t.title), ("number", &t.number), ("part", &t.part), ("material", &t.material), ("author", &t.author), ("date", &t.date), ("company", &t.company), ("revision", &t.revision)]
                .into_iter()
                .filter(|(_, v)| !v.is_empty())
                .map(|(k, v)| (k, Value::str(v)))
                .collect(),
        );
        let mut items = vec![
            ("sheet", Value::str(&self.sheet)),
            ("projection", Value::str(if self.projection == Projection::FirstAngle { "first_angle" } else { "third_angle" })),
            ("views", Value::Arr(views.collect())),
            ("dimensions", Value::Arr(dims.collect())),
            ("auto_dimensions", Value::Bool(self.auto_dimensions)),
            ("title", title),
            ("next_id", num(self.next_id as f64)),
        ];
        if let Some(s) = self.scale {
            items.push(("scale", num(s)));
        }
        if self.language != Language::English {
            items.push(("language", Value::str(self.language.code())));
        }
        if !self.keep_clear.is_empty() {
            items.push(("keep_clear", Value::Arr(self.keep_clear.iter().map(|b| Value::Arr(b.map(num).to_vec())).collect())));
        }
        Value::obj(items)
    }

    pub fn from_json(v: &Value) -> Result<Drawing> {
        let mut d = Drawing { sheet: v.get("sheet").and_then(Value::as_str).unwrap_or("A3").to_string(), ..Drawing::default() };
        d.size()?;
        d.projection = match v.get("projection").and_then(Value::as_str).unwrap_or("first_angle") {
            "first_angle" | "first" => Projection::FirstAngle,
            "third_angle" | "third" => Projection::ThirdAngle,
            other => return Err(Error::InvalidInput(format!("unknown projection \"{other}\"; expected first_angle or third_angle"))),
        };
        d.scale = v.get("scale").and_then(Value::as_f64);
        if let Some(l) = v.get("language") {
            d.language = Language::parse(l.as_str().ok_or_else(|| bad("language"))?)?;
        }
        d.auto_dimensions = v.get("auto_dimensions").and_then(Value::as_bool).unwrap_or(true);
        d.keep_clear = v.get("keep_clear").map_or(Ok(Vec::new()), read_keep_clear)?;
        let id_of = |x: &Value, what: &str| x.get("id").and_then(Value::as_f64).filter(|n| n.fract() == 0.0 && *n >= 1.0 && *n < 4e9).map(|n| n as u32).ok_or_else(|| bad(what));
        for x in v.get("views").and_then(Value::as_array).unwrap_or(&[]) {
            let at = match x.get("at").and_then(Value::as_array) {
                Some([a, b]) => Some([a.as_f64().ok_or_else(|| bad("view place"))?, b.as_f64().ok_or_else(|| bad("view place"))?]),
                Some(_) => return Err(bad("view place")),
                None => None,
            };
            d.views.push(View { id: id_of(x, "view id")?, kind: view_kind_in_file(x)?, at, scale: x.get("scale").and_then(Value::as_f64), hidden: x.get("hidden").and_then(Value::as_bool), breaks: x.get("breaks").map_or(Ok(Vec::new()), breaks_in_file)?, whole: x.get("whole").map_or(Ok(Vec::new()), read_whole)? });
        }
        for x in v.get("dimensions").and_then(Value::as_array).unwrap_or(&[]) {
            let view = x.get("view").and_then(Value::as_f64).filter(|n| n.fract() == 0.0 && *n >= 1.0).ok_or_else(|| bad("dimension's view"))? as u32;
            d.dimensions.push(Dimension {
                id: id_of(x, "dimension id")?,
                view,
                kind: dim_kind(x, &spot_in_file)?,
                offset: x.get("offset").and_then(Value::as_f64).unwrap_or(10.0),
                text: x.get("text").and_then(Value::as_str).map(str::to_string),
            });
        }
        if let Some(t) = v.get("title") {
            let s = |k: &str| t.get(k).and_then(Value::as_str).unwrap_or("").to_string();
            d.title = Title { title: s("title"), number: s("number"), part: s("part"), material: s("material"), author: s("author"), date: s("date"), company: s("company"), revision: s("revision") };
        }
        let top = d.views.iter().map(|v| v.id).chain(d.dimensions.iter().map(|x| x.id)).max().unwrap_or(0);
        let saved = v.get("next_id").and_then(Value::as_f64).filter(|n| *n >= 0.0 && *n < 4e9).unwrap_or(0.0) as u32;
        d.next_id = (top + 1).max(saved).max(1);
        Ok(d)
    }
}
