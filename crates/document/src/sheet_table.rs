//! What a document knows about its sheet metal bends: their names, their own radius and k-factor, the table of them, and
//! putting folds on edges with everything each feature and part asks for.

use crate::sheet_choices::{BendChoice, BendRef, SheetChoices};
use crate::sheet_metal::{self, Corner, EdgeFold, Fold, HemKind, Relief, ReliefKind};
use crate::*;
use coreshape::build::{SLOT_SEG_BASE, SLOT_START_CAP};
use coreshape::topo::Face;

/// One bend of a sheet metal part, as a table of them lists it.
#[derive(Clone, Debug, PartialEq)]
pub struct BendRow {
    /// Its name, `f3:bend.0`, and `f3:bend.0@f5.1` for a copy a pattern or mirror made. It stays the same when dimensions
    /// change.
    pub name: String,
    pub degrees: f64,
    /// Its inner radius.
    pub radius: f64,
    pub k_factor: f64,
    /// Whether what's beyond it goes up, toward the flat's +z, when it's bent.
    pub up: bool,
    /// How long its line is, all its pieces together where something is cut right across it.
    pub length: f64,
    /// How wide its strip is in the flat: the length of its neutral line.
    pub width: f64,
    pub pieces: usize,
    /// The radius and k-factor it's been given for itself, rather than its feature's or the part's.
    pub own: BendChoice,
}

/// How a feature's faces say which of its bends they're on.
enum Bends {
    /// A bend for each of its regions, as flanges and hems have.
    Regions,
    /// One bend.
    One,
    /// A chain's, by the pieces of its outline.
    Chain(sheet_metal::Chain),
}

impl Bends {
    fn index(&self, slot: u32) -> Option<u32> {
        let side = slot.checked_sub(SLOT_SEG_BASE)?;
        match self {
            Bends::Regions => (slot < SLOT_WALL_BASE).then_some(side / REGION_SLOTS),
            Bends::One => Some(0),
            Bends::Chain(chain) => chain.bend_of(side),
        }
    }
}

impl Document {
    /// A chain part's outline, from its sketch's one chain of lines and arcs.
    pub(crate) fn chain_of(&self, feature: &Feature, wire: &Wire, t: f64, r: f64, env: &Env) -> Result<sheet_metal::Chain> {
        let Op::SheetMetal { flip, .. } = feature.op.plain() else { return Err(Error::Internal("a chain of a feature that isn't sheet metal".into())) };
        let own = feature.op.choices();
        let radius = |n: u32| own.bend(n).and_then(|b| b.bend_radius.as_ref()).map(|e| num(e, env)).transpose();
        sheet_metal::chain_profile(wire, t, *flip, &radius, r)
    }

    /// The feature's sketch as a chain, if that's what it was made from.
    fn made_as_chain(&self, feature: &Feature, env: &Env) -> Result<Option<sheet_metal::Chain>> {
        let Op::SheetMetal { sketch, regions, .. } = feature.op.plain() else { return Ok(None) };
        // A region picked is a plate, whatever else its sketch has in it.
        if !regions.is_empty() {
            return Ok(None);
        }
        let out = self.sketch_output(*sketch)?;
        match (out.profiles.as_slice(), out.open.as_slice()) {
            ([], [wire]) => {
                let sheet = sheet_settings(&feature.op, feature.id, env)?;
                Ok(Some(self.chain_of(feature, wire, sheet.t, sheet.r, env)?))
            }
            _ => Ok(None),
        }
    }

    /// The face a part made by sheet metal feature `id` is laid flat from: a plate's on its sketch, a chain's first wall's
    /// on the lines' side, and on a part turned into sheet metal, the first flat face in its list
    /// that's still there.
    pub(crate) fn flat_start(&self, body: &Body, id: FeatureId, env: &Env) -> Result<usize> {
        let feature = self.feature(id).ok_or_else(|| Error::InvalidInput(format!("there's no feature f{}", id.0)))?;
        let gone = |name: String| Error::InvalidInput(format!("the face this part is laid flat from, {name}, has been cut away"));
        let slot = match (feature.op.plain(), self.made_as_chain(feature, env)?) {
            // Of those a query finds, the first there is.
            (Op::Convert { .. }, _) if feature.op.asked_faces().is_some() => {
                let on = |f: &Face| f.tag == (coreshape::topo::FaceTag { feature: id.0, slot: SLOT_START_CAP }) && matches!(f.surface, Surface::Plane(_)) && f.origin.copies.is_empty();
                return body.faces.iter().position(on).ok_or_else(|| gone(format!("f{}:start", id.0)));
            }
            (Op::Convert { faces, .. }, _) => {
                let on = |f: &Face, key: &FaceKey| f.tag == (coreshape::topo::FaceTag { feature: id.0, slot: SLOT_START_CAP }) && f.origin.between == [key.face.tag()] && f.origin.copies.is_empty();
                return faces.iter().find_map(|key| body.faces.iter().position(|f| on(f, key))).ok_or_else(|| gone(format!("f{}:start", id.0)));
            }
            (_, Some(chain)) => SLOT_SEG_BASE + chain.first_wall(),
            _ => SLOT_START_CAP,
        };
        let start = FaceRef { feature: id, slot };
        body.faces.iter().position(|f| f.tag == start.tag()).ok_or_else(|| gone(start.name()))
    }

    /// How the faces of a feature say which bend they're on, or None if it makes no bends.
    fn bends_from(&self, id: FeatureId, env: &Env) -> Result<Option<Bends>> {
        let Some(feature) = self.feature(id) else { return Ok(None) };
        Ok(match feature.op.plain() {
            Op::Flange { .. } | Op::Hem { .. } | Op::Convert { .. } => Some(Bends::Regions),
            Op::Bend { .. } | Op::Join { .. } => Some(Bends::One),
            Op::SheetMetal { .. } => self.made_as_chain(feature, env)?.map(Bends::Chain),
            _ => None,
        })
    }

    /// Which bend a face is of, on a part whose features make these.
    fn bend_at(&self, face: &Face, env: &Env) -> Result<Option<BendRef>> {
        let id = FeatureId(face.tag.feature);
        Ok(self.bends_from(id, env)?.and_then(|b| b.index(face.tag.slot)).map(|n| BendRef::of(id, n)))
    }

    /// Each bend's name and k-factor by its faces, on a part whose own k-factor is `k`.
    #[allow(clippy::type_complexity)]
    pub(crate) fn bends_of(&self, body: &Body, k: f64, env: &Env) -> Result<impl Fn(&Face) -> (String, f64)> {
        let mut made: HashMap<u32, Bends> = HashMap::new();
        let mut ks: HashMap<(u32, u32), f64> = HashMap::new();
        for face in &body.faces {
            let id = face.tag.feature;
            if made.contains_key(&id) {
                continue;
            }
            let Some(bends) = self.bends_from(FeatureId(id), env)? else { continue };
            made.insert(id, bends);
            for own in &self.feature(FeatureId(id)).expect("it makes bends").op.choices().bends {
                ks.insert((id, own.bend), self.feature(FeatureId(id)).expect("it makes bends").op.choices().k_factor(own.bend, k, env)?);
            }
        }
        Ok(move |face: &Face| {
            let id = face.tag.feature;
            let index = made.get(&id).and_then(|b| b.index(face.tag.slot));
            let mut name = match index {
                Some(n) => BendRef::of(FeatureId(id), n).name(),
                None => FaceRef::from_tag(face.tag).name(),
            };
            for c in &face.origin.copies {
                name.push_str(&format!("@f{}.{}", c.feature, c.index));
            }
            (name, index.and_then(|n| ks.get(&(id, n)).copied()).unwrap_or(k))
        })
    }

    /// The bends of a sheet metal part, as `outcome` has it, in the order of their names: the part named, or the only one.
    pub fn bend_table(&self, outcome: &Outcome, body: Option<BodyId>) -> Result<Vec<BendRow>> {
        let flat = self.flat_pattern(outcome, body)?;
        let mut rows: Vec<(Option<BendRef>, BendRow)> = Vec::new();
        for b in &flat.bends {
            let length = b.a.dist(b.b);
            if let Some((_, row)) = rows.iter_mut().find(|(_, r)| r.name == b.name) {
                row.length += length;
                row.pieces += 1;
                continue;
            }
            let of = BendRef::parse(b.name.split('@').next().unwrap_or("")).ok();
            let own = of.and_then(|r| self.feature(r.feature?)?.op.choices().bend(r.index).cloned());
            let own = own.unwrap_or(BendChoice { bend: of.map_or(0, |r| r.index), ..BendChoice::default() });
            rows.push((
                of,
                BendRow { name: b.name.clone(), degrees: b.degrees, radius: b.radius, k_factor: b.k_factor, up: b.up, length, width: b.width, pieces: 1, own },
            ));
        }
        rows.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.name.cmp(&b.1.name)));
        Ok(rows.into_iter().map(|(_, r)| r).collect())
    }

    /// Gives one bend its own radius or k-factor, by its name in the table. None leaves one as it is, and `Some(None)`
    /// puts it back to what its feature or part says. A copy's name changes the bend it's a copy of.
    pub fn edit_bend(&mut self, name: &str, radius: Option<Option<Expr>>, k_factor: Option<Option<Expr>>) -> Result<()> {
        let bend = BendRef::parse(name.split('@').next().unwrap_or(name))?;
        let id = bend.feature.expect("a name says which feature");
        let feature = self.feature(id).ok_or_else(|| Error::InvalidInput(format!("there's no feature f{}", id.0)))?;
        match feature.op.plain() {
            Op::Hem { kind: HemKind::Straight, .. } if radius.as_ref().is_some_and(Option::is_some) => {
                return Err(Error::InvalidInput(format!("{name} is a straight hem's, and its radius is half its gap: change that")));
            }
            Op::Flange { .. } | Op::Hem { .. } | Op::Bend { .. } | Op::SheetMetal { .. } | Op::Convert { .. } | Op::Join { .. } => {}
            other => return Err(Error::InvalidInput(format!("f{} is a {}, and has no bends", id.0, other.kind()))),
        }
        let mut with = feature.op.choices().clone();
        let at = with.bends.iter().position(|b| b.bend == bend.index).unwrap_or_else(|| {
            with.bends.push(BendChoice { bend: bend.index, ..BendChoice::default() });
            with.bends.len() - 1
        });
        if let Some(r) = radius {
            with.bends[at].bend_radius = r;
        }
        if let Some(k) = k_factor {
            with.bends[at].k_factor = k;
        }
        if with.bends[at] == (BendChoice { bend: bend.index, ..BendChoice::default() }) {
            with.bends.remove(at);
        }
        with.bends.sort_by_key(|b| b.bend);
        let op = feature.op.without_choices().clone();
        self.edit(id, if with.is_empty() { op } else { Op::SheetWith { op: Box::new(op), with } })
    }

    /// The choices a part's own feature makes, which later ones fall back on.
    fn part_choices(&self, sheet: &Sheet) -> &SheetChoices {
        self.feature(sheet.feature).map_or(&sheet_choices::NO_CHOICES, |f| f.op.choices())
    }

    /// The relief a tab cuts beside the ends of bends, if it or its part asks for one.
    pub(crate) fn tab_relief(&self, feature: &Feature, sheet: &Sheet, env: &Env) -> Result<Option<Relief>> {
        let own = feature.op.choices().relief.as_ref().or(self.part_choices(sheet).relief.as_ref());
        own.map(|r| r.sizes(sheet.t, sheet.gap, env)).transpose()
    }

    /// The fold flange or hem `op` makes as its bend `index`, on a part with these sizes and defaults.
    fn fold_of(op: &Op, own: &SheetChoices, index: u32, sheet: &Sheet, env: &Env) -> Result<Fold> {
        let or = |e: &Option<Expr>, default: f64| e.as_ref().map_or(Ok(default), |e| num(e, env));
        match op {
            Op::Flange { length, degrees, alignment, bend_radius, .. } => sheet_metal::FlangeSize {
                length: num(length, env)?,
                angle: or(degrees, 90.0)?.to_radians(),
                radius: own.radius(index, or(bend_radius, sheet.r)?, env)?,
                thickness: sheet.t,
                alignment: *alignment,
            }
            .fold(),
            Op::Hem { kind, length, gap, bend_radius, degrees, alignment, .. } => {
                let radius = match kind {
                    HemKind::Straight if own.bend(index).is_some_and(|b| b.bend_radius.is_some()) => {
                        return Err(Error::InvalidInput("a straight hem's radius is half its gap, so its bends have no \"bend_radius\" of their own".into()));
                    }
                    HemKind::Straight => or(gap, sheet.gap)? / 2.0,
                    _ => own.radius(index, or(bend_radius, sheet.r)?, env)?,
                };
                let degrees = match kind {
                    HemKind::Straight | HemKind::Rounded => 180.0,
                    HemKind::Teardrop => or(degrees, 225.0)?,
                    HemKind::Rolled => or(degrees, 270.0)?,
                };
                let angle = if degrees == 180.0 { PI } else { degrees.to_radians() };
                sheet_metal::HemSize { kind: *kind, length: or(length, 0.0)?, radius, angle, thickness: sheet.t, alignment: *alignment }.fold()
            }
            _ => Err(Error::Internal("a fold of a feature that makes none".into())),
        }
    }

    /// Folds along edges of sheet metal parts, as a flange or a hem.
    pub(crate) fn fold_edges(&self, feature: &Feature, all: &[Held], scope: &[(BodyId, Arc<Body>)], env: &Env, tag: u32) -> Result<RunResult> {
        let op = feature.op.plain();
        let own = feature.op.choices();
        let (edges, flip, what) = match op {
            Op::Flange { edges, flip, .. } => (edges, *flip, "flange"),
            Op::Hem { edges, kind, length, gap, bend_radius, degrees, flip, .. } => {
                check_hem_fields(*kind, length.is_some(), gap.is_some(), bend_radius.is_some(), degrees.is_some())?;
                (edges, *flip, "hem")
            }
            _ => return Err(Error::Internal("a fold of a feature that makes none".into())),
        };
        let everything = whole_of(all).ok_or_else(|| Error::InvalidInput(format!("a {what} needs a sheet metal part to go on")))?;
        let picked = self.picked_edges(edges, feature, &everything, all, env)?;
        if picked.is_empty() {
            return Err(Error::InvalidInput(format!("a {what} needs an edge to go on, and none is picked")));
        }
        own.check_bends(picked.len() as u32)?;
        let mut out = Changes::default();
        let mut region = 0u32;
        // The corners it says something about, which each have to be one it makes.
        let used = std::cell::RefCell::new(vec![false; own.corners.len()]);
        for (at, list) in by_body(all, scope, &picked, |b| b.edges.len()) {
            let (id, body) = &scope[at];
            let run = || -> Result<Body> {
                let sheet = self.sheet_of(body, env)?;
                let part = self.part_choices(&sheet);
                let (corner, gap) = match op {
                    Op::Flange { corner, gap, .. } => (corner.unwrap_or(sheet.corner), gap.as_ref().map_or(Ok(sheet.gap), |e| num(e, env))?),
                    _ => (Corner::Open, sheet.gap),
                };
                let mut asked = Vec::with_capacity(list.len());
                for i in 0..list.len() as u32 {
                    let index = region + i;
                    let fold = Self::fold_of(op, own, index, &sheet, env)?;
                    let this = own.bend(index);
                    let span = this.and_then(|b| b.span.as_ref()).or(own.span.as_ref()).map_or(Ok(sheet_metal::Span::default()), |s| s.sizes(env))?;
                    let relief = this.and_then(|b| b.relief.as_ref()).or(own.relief.as_ref()).or(part.relief.as_ref());
                    let relief = relief.map_or(Ok(Relief { kind: ReliefKind::Rectangle, width: sheet.t, depth: sheet.t }), |r| r.sizes(sheet.t, sheet.gap, env))?;
                    asked.push(EdgeFold { fold, span, relief });
                }
                let rule = |i: usize, other: std::result::Result<usize, usize>| {
                    let a = BendRef::own(region + i as u32);
                    let b = match other {
                        Ok(j) => BendRef::own(region + j as u32),
                        Err(face) => self.bend_at(&body.faces[face], env)?.unwrap_or(BendRef::of(FeatureId(body.faces[face].tag.feature), u32::MAX)),
                    };
                    for (k, c) in own.corners.iter().enumerate() {
                        if c.between == (a, b) || c.between == (b, a) {
                            used.borrow_mut()[k] = true;
                        }
                    }
                    let outside = other.map_or(0.0, |j| asked[j].fold.radius).max(asked[i].fold.radius) + sheet.t;
                    own.corner(a, b, corner, gap, outside, part, env)
                };
                let mut made = sheet_metal::folds(body, &list, &asked, flip, &rule, gap, &format!("a {what}"), tag)?;
                for (i, piece) in made.folds.iter_mut().enumerate() {
                    piece.body = with_region(std::mem::take(&mut piece.body), region + i as u32);
                }
                sheet_metal::add_folds(body, &made, what)
            };
            let made = run().map_err(|e| on_body(e, *id, scope.len() > 1))?;
            out.settle(*id, made, tag);
            region += list.len() as u32;
        }
        if let Some(k) = used.borrow().iter().position(|u| !u) {
            let (a, b) = own.corners[k].between;
            return Err(Error::InvalidInput(format!("{} and {} don't meet at a corner this feature makes, and it says how to make it", a.name(), b.name())));
        }
        Ok(out.done(None))
    }
}
