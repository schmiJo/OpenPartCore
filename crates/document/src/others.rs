//! The curves of other sketches in the same plane, for the regions they make with a sketch's own: see `Sketch::arrangement_with`.
//!
//! A pick names the sketches, in `with`, so its region never changes because a sketch comes along later. They're taken as they
//! were built, each at its own place in the history, and put into the coordinates of the sketch they cut, whose own frame counts.
//! They have to come before the feature that picks, and may come after the sketch.
//!
//! A wall swept from one is named by the sketch and the entity it follows, `f9:sketch_wall.0[f4:side.7]` for entity 7 of the
//! sketch f4, as entity numbers are only unique within one sketch.

use crate::imprint::{face_edges, Found, Imprinted, EDGE_IDS};
use crate::planes::Looker;
use crate::*;
use coreshape::topo::Face;
use coreshape_sketch::{Arrangement, Other, OtherCurve, PlaneMove, Sketch};
use std::sync::OnceLock;

/// Added to the number of another sketch's curve for the id of a segment along it, in place of an entity's: past those of a
/// face's edges.
pub(crate) const OTHER_IDS: u32 = 2_000_000_000;

/// A pick's other sketches in order and each once, as neither the order nor a repeat means anything.
pub(crate) fn sorted(with: &[FeatureId]) -> Vec<FeatureId> {
    let mut out = with.to_vec();
    out.sort();
    out.dedup();
    out
}

/// The `with` of a pick: `[19, 23]`.
pub(crate) fn read(v: &Value) -> Result<Vec<FeatureId>> {
    v.get("with").map_or(Ok(Vec::new()), read_with)
}

/// A list of the sketches whose curves cut another's regions, as a pick and the context of `sketch_arrangement` have it.
pub fn read_with(list: &Value) -> Result<Vec<FeatureId>> {
    let bad = || Error::InvalidInput("\"with\" must be a list of the ids of other sketches whose curves cut the regions too, like [19]".into());
    let id = |x: &Value| x.as_f64().filter(|n| n.fract() == 0.0 && *n >= 1.0 && *n < u32::MAX as f64).map(|n| FeatureId(n as u32)).ok_or_else(bad);
    Ok(sorted(&list.as_array().ok_or_else(bad)?.iter().map(id).collect::<Result<Vec<_>>>()?))
}

pub(crate) fn item(with: &[FeatureId]) -> Option<(&'static str, Value)> {
    (!with.is_empty()).then(|| ("with", ids_value(&sorted(with))))
}

/// What cuts a sketch's regions, for a message: "the edges of its face and the curves of f19 and f23".
pub(crate) fn cut_by(imprint: Imprint, with: &[FeatureId]) -> String {
    let edges = match imprint {
        Imprint::No => None,
        Imprint::AtSketch => Some("the edges of its face"),
        Imprint::Here => Some("the edges its face has at this point"),
    };
    let names: Vec<String> = sorted(with).iter().map(|id| format!("f{}", id.0)).collect();
    let curves = (!names.is_empty()).then(|| format!("the curves of {}", names.join(" and ")));
    edges.map(str::to_string).into_iter().chain(curves).collect::<Vec<_>>().join(" and ")
}

pub(crate) fn cuts_itself(id: FeatureId) -> Error {
    Error::InvalidInput(format!("the sketch f{} is in its own \"with\", which is for other sketches whose curves cut its regions", id.0))
}

fn not_a_cutter(f: &Feature) -> Error {
    Error::InvalidInput(format!("only the curves of a constrained sketch can cut another's regions, and f{} in \"with\" is {}", f.id.0, if f.op.is_sketch() { "a sketch of shapes".to_string() } else { format!("a feature of type {}", f.op.kind()) }))
}

/// The curves of other sketches that a feature's picks from one sketch are cut by, in that sketch's coordinates.
pub(crate) struct Beside {
    lists: Vec<Cut>,
    /// Every curve in any of those, by which segments are numbered.
    all: Vec<Other>,
}

/// One list of sketches, and the regions their curves make with the sketch: alone, with its face's edges at the sketch, and with
/// those here, each once it has been asked for.
struct Cut {
    with: Vec<FeatureId>,
    curves: Vec<OtherCurve>,
    found: [OnceLock<Found>; 3],
}

impl Beside {
    /// The regions a pick is one of. `edges` are those of the sketch's face, if the pick goes by those.
    pub fn found(&self, pick: &RegionPick, solved: &Sketch, edges: Option<&Arc<Imprinted>>) -> std::result::Result<&Arrangement, (String, Vec<Fault>)> {
        let with = sorted(&pick.with);
        let cut = self.lists.iter().find(|c| c.with == with).expect("gathered from the same picks");
        let made = cut.found[pick.imprint as usize].get_or_init(|| match edges {
            Some(edges) => edges.regions(solved, &cut.curves),
            None => solved.arrangement_with(&cut.curves).map_err(|e| (e.message, e.faults)),
        });
        made.as_ref().map_err(Clone::clone)
    }

    /// Numbers a segment on another sketch's curve as that curve is among all, from what it is among `others`.
    pub fn number(&self, s: &mut Seg, others: &[Other]) {
        if let Some(k) = s.id.checked_sub(OTHER_IDS) {
            s.id = OTHER_IDS + self.all.binary_search(&others[k as usize]).expect("one of the curves gathered") as u32;
        }
    }

    /// Names a wall that was swept from one of the curves.
    pub fn name_wall(&self, f: &mut Face, order: usize) {
        for (first, slot) in [(OTHER_IDS, SLOT_OTHER_BASE), (OTHER_IDS + thin::INNER, SLOT_OTHER_BASE + MAX_REGIONS as u32)] {
            if let Some(from) = f.tag.slot.checked_sub(SLOT_SEG_BASE + first).and_then(|k| self.all.get(k as usize)) {
                f.tag.slot = slot + order as u32;
                f.origin.between = vec![FeatureId(from.sketch).side(from.entity.0).tag()];
                break;
            }
        }
    }
}

impl Op {
    /// The sketches whose curves cut the regions it picks from others.
    pub(crate) fn sketches_beside(&self) -> Vec<FeatureId> {
        sorted(&self.region_picks().into_iter().flat_map(|p| p.with).collect::<Vec<_>>())
    }

    /// Whether other sketches cut any of the regions it picks from this one.
    pub(crate) fn picks_beside(&self, id: FeatureId) -> bool {
        self.region_picks().iter().any(|p| p.sketch == id && !p.with.is_empty())
    }

    /// Refuses a sketch that's to cut its own regions, and anything but a constrained sketch that's to cut any.
    pub(crate) fn check_sketches_beside(&self, before: &[Feature]) -> Result<()> {
        if let Some(p) = self.region_picks().iter().find(|p| p.with.contains(&p.sketch)) {
            return Err(cuts_itself(p.sketch));
        }
        let with = self.sketches_beside();
        match before.iter().find(|f| with.contains(&f.id) && !matches!(f.op, Op::ConstrainedSketch { .. })) {
            Some(f) => Err(not_a_cutter(f)),
            None => Ok(()),
        }
    }
}

/// A sketch's curves in the coordinates of `frame`, which has to be in the same plane. `own` is the sketch that frame is of, if
/// it's in the document.
fn curves_seen_from(frame: &Frame, own: Option<FeatureId>, id: FeatureId, from: &Frame, solved: &Sketch) -> Result<Vec<OtherCurve>> {
    let curves = solved.curves_for_others(id.0);
    if from == frame {
        return Ok(curves);
    }
    let refuse = |how: String| {
        let plane = own.map_or("the plane of the sketch".to_string(), |own| format!("the plane of the sketch f{}", own.0));
        Err(Error::InvalidInput(format!("the sketch f{} isn't in {plane}, so its curves can't cut the regions there: {how}", id.0)))
    };
    let slant = from.z.cross(frame.z).norm();
    if slant > 1e-9 {
        return refuse(format!("the two planes are {:.4} degrees apart", slant.min(1.0).asin().to_degrees()));
    }
    // How far off the plane it is grows evenly across it, so it's furthest at a corner of what's drawn.
    let off = |x: f64, y: f64| frame.to_local(from.to_world(v3(x, y, 0.0))).z.abs();
    let corners = curves.iter().filter_map(|c| c.geometry.box_round()).flat_map(|b| [(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])]);
    let furthest = corners.map(|(x, y)| off(x, y)).reduce(f64::max).unwrap_or_else(|| off(0.0, 0.0));
    if !(furthest <= TOL) {
        return refuse(format!("it's {furthest:.6} away from it"));
    }
    let (at, x) = (frame.to_local(from.origin), v2(from.x.dot(frame.x), from.x.dot(frame.y)).normalized());
    let to = PlaneMove { at: [at.x, at.y], x: [x.x, x.y], mirrored: from.z.dot(frame.z) < 0.0 };
    Ok(curves.into_iter().map(|c| OtherCurve { geometry: to.geometry(&c.geometry), ..c }).collect())
}

impl Document {
    /// A constrained sketch that cuts another's regions, as it was built.
    fn cutter(&self, id: FeatureId) -> Result<(Frame, Arc<Sketch>)> {
        let f = &self.features[self.position(id)?];
        if !matches!(f.op, Op::ConstrainedSketch { .. }) {
            return Err(not_a_cutter(f));
        }
        if f.suppressed {
            return Err(Error::InvalidInput(format!("the sketch f{}, whose curves cut the regions, is suppressed", id.0)));
        }
        let built = self.cache.get(&id).and_then(|c| c.sketch.as_ref()).and_then(|s| Some((s.frame, s.solved.clone()?)));
        built.ok_or_else(|| Error::InvalidInput(format!("the sketch f{}, whose curves cut the regions, did not build", id.0)))
    }

    /// What cuts the regions that a feature picks from the sketch `id`, which was built as `out`.
    pub(crate) fn beside(&self, op: &Op, id: FeatureId, out: &SketchOutput) -> Result<Beside> {
        let mut lists: Vec<Cut> = Vec::new();
        for pick in op.region_picks().iter().filter(|p| p.sketch == id && !p.with.is_empty()) {
            let with = sorted(&pick.with);
            if lists.iter().any(|c| c.with == with) {
                continue;
            }
            let mut curves = Vec::new();
            for &other in &with {
                let (frame, solved) = self.cutter(other)?;
                curves.extend(curves_seen_from(&out.frame, Some(id), other, &frame, &solved)?);
            }
            lists.push(Cut { with, curves, found: Default::default() });
        }
        // Walls are told apart by these numbers until they have their names.
        let own = out.solved.iter().flat_map(|s| s.entities.iter().map(|e| e.id).chain(s.texts.iter().map(|t| t.id)));
        if let Some(e) = own.into_iter().find(|e| e.0 >= EDGE_IDS) {
            return Err(Error::InvalidInput(format!("entity {} of the sketch f{} has too high a number for other sketches to cut its regions", e.0, id.0)));
        }
        let mut all: Vec<Other> = lists.iter().flat_map(|c| c.curves.iter().map(|c| c.source)).collect();
        all.sort();
        all.dedup();
        if let Some(o) = all.iter().find(|o| o.entity.0 >= SLOT_WALL_BASE - SLOT_SEG_BASE) {
            return Err(Error::InvalidInput(format!("{} has too high a number to name a wall by", o.name())));
        }
        Ok(Beside { lists, all })
    }

    /// Every closed region of a sketch's curves, those of the constrained sketches `with`, and if `imprint` says so, the edges of
    /// the face it's on, with the sketch on `plane` and at `position` in the history, as for `sketch_imprint`: what the ids of
    /// picks with the same `with` are from.
    ///
    /// The others are taken as they're built, each at its own place in the history, which can be after `position`, as a sketch cut
    /// by a later one is. It's the feature that picks that has to come after them all. `edges_at` is that feature's place, and with
    /// it, each has to come before that.
    pub fn sketch_regions_with(&mut self, sketch: &Sketch, plane: &Placement, position: usize, edges_at: Option<usize>, imprint: bool, with: &[FeatureId]) -> Result<Arrangement> {
        let with = sorted(with);
        let mut last = None;
        for &id in &with {
            let at = self.position(id)?;
            let f = &self.features[at];
            match &f.op {
                // The sketch itself, if that's what is at its place.
                Op::ConstrainedSketch { sketch: there, plane: on } if at == position && there == sketch && on == plane => return Err(cuts_itself(id)),
                Op::ConstrainedSketch { .. } => {}
                _ => return Err(not_a_cutter(f)),
            }
            if edges_at.is_some_and(|n| at >= n) {
                return Err(Error::InvalidInput(format!("the sketch f{} doesn't come before the feature that picks the regions, so its curves can't cut them", id.0)));
            }
            last = last.max(Some(at));
        }
        let mut cutters: Vec<(FeatureId, Frame, Arc<Sketch>)> = Vec::with_capacity(with.len());
        if last.is_some() {
            let o = self.rebuild(last);
            for &id in &with {
                // One that isn't reached may still have what it built before.
                if matches!(o.steps[self.position(id)?].state, StepState::Failed(_) | StepState::Blocked) {
                    let why = o.failed.map(|i| &o.steps[i]).map_or(String::new(), |s| match &s.state {
                        StepState::Failed(why) if s.id == id => format!(": {why}"),
                        StepState::Failed(why) => format!(", as f{} failed: {why}", s.id.0),
                        _ => String::new(),
                    });
                    return Err(Error::InvalidInput(format!("the sketch f{}, whose curves cut the regions, did not build{why}", id.0)));
                }
                let (frame, solved) = self.cutter(id)?;
                cutters.push((id, frame, solved));
            }
        }
        let (env, held) = self.context_at(position)?;
        let frame = Looker::new(self, &env, &held).placement(plane)?;
        let placed = placed_sketch(self, sketch, &frame, &held, &env)?;
        let mut curves = Vec::new();
        for (id, from, solved) in &cutters {
            curves.extend(curves_seen_from(&frame, None, *id, from, solved)?);
        }
        if !imprint {
            return placed.arrangement_with(&curves).map_err(|e| unsolved(e, None));
        }
        let held = match edges_at {
            Some(at) if at != position => self.context_at(at)?.1,
            _ => held,
        };
        let edges = face_edges(plane, &frame, &Looker::new(self, &env, &held), true)?;
        placed.arrangement_on_with(&edges.edges, &curves).map_err(|e| unsolved(e, None))
    }
}
