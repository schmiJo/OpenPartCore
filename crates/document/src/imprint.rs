//! The edges of the face a sketch is on, for the regions they make with the sketch's curves: see `Sketch::arrangement_on`.
//!
//! They're the edges as the face stands where the sketch is in the history, after everything before it has cut the face, or for a
//! pick that says so, as the feature that picks finds it. The sketch stays where it was built either way. They're named by the faces on either side, so that a region keeps its id while dimensions change. A wall swept from one is
//! named the same way: `f9:edge_wall.0[f2:end|f2:side.3]` stands on the edge between those two faces.

use crate::keys::Keys;
use crate::picks::picks_of_edges;
use crate::planes::Looker;
use crate::*;
use coreshape::topo::Face;
use coreshape_sketch::{Arrangement, FaceEdge, OtherCurve, Sketch};
use std::collections::BTreeMap;
use std::sync::OnceLock;

/// Added to an edge's number for the id of a segment along it, in place of an entity's. No entity's walls have slots there.
pub(crate) const EDGE_IDS: u32 = 1_000_000_000;

/// Whether a picked region is one that the edges of the sketch's face close too, and which edges those are.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub enum Imprint {
    /// One of the sketch's curves alone.
    #[default]
    No,
    /// With the edges the face has where the sketch is in the history. In a file, `"imprint": true`.
    AtSketch,
    /// With the edges the face has where the feature that picks is, as those before it leave it. In a file, `"imprint": "here"`.
    Here,
}

/// The first two show as the yes and no they were once, since what's built goes by this text.
impl std::fmt::Debug for Imprint {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Imprint::No => "false",
            Imprint::AtSketch => "true",
            Imprint::Here => "here",
        })
    }
}

impl Imprint {
    pub(crate) fn read(v: &Value) -> Result<Imprint> {
        match v.get("imprint") {
            None | Some(Value::Bool(false)) => Ok(Imprint::No),
            Some(Value::Bool(true)) => Ok(Imprint::AtSketch),
            Some(Value::Str(s)) if s == "here" => Ok(Imprint::Here),
            Some(_) => Err(Error::InvalidInput("\"imprint\" must be true, for the edges the sketch's face has at the sketch, \"here\", for those it has at this feature, or false".into())),
        }
    }

    pub(crate) fn item(self) -> Option<(&'static str, Value)> {
        match self {
            Imprint::No => None,
            Imprint::AtSketch => Some(("imprint", Value::Bool(true))),
            Imprint::Here => Some(("imprint", Value::str("here"))),
        }
    }
}

/// The regions something makes with a sketch's curves, or why it doesn't, in words and as data.
pub(crate) type Found = std::result::Result<Arrangement, (String, Vec<Fault>)>;

/// The edges of a sketch's face, and the regions they make with its curves, for the features that pick any of those.
pub(crate) struct Imprinted {
    /// The edges, or why there are none.
    pub edges: std::result::Result<Edges, String>,
    /// The regions they make with the sketch alone, once something has asked.
    found: OnceLock<Found>,
}

/// A face's edges as the sketch solver takes them, and the faces each is between.
pub(crate) struct Edges {
    pub edges: Vec<FaceEdge>,
    between: Vec<Vec<FaceTag>>,
}

impl Edges {
    /// As text for a sketch's key.
    pub fn text(&self) -> String {
        format!(" on edges {:?} {:?}", self.edges, self.between)
    }
}

impl Imprinted {
    pub fn new(edges: Result<Edges>) -> Imprinted {
        Imprinted { edges: edges.map_err(|why| why.to_string()), found: OnceLock::new() }
    }

    /// The regions with the sketch these are the edges for, as it was solved.
    pub fn found(&self, solved: &Sketch) -> &Found {
        self.found.get_or_init(|| self.regions(solved, &[]))
    }

    /// The same with the curves of other sketches.
    pub fn regions(&self, solved: &Sketch, others: &[OtherCurve]) -> Found {
        let edges = self.edges.as_ref().map_err(|why| (why.clone(), Vec::new()))?;
        solved.arrangement_on_with(&edges.edges, others).map_err(|e| (e.message, e.faults))
    }

    /// For each edge, the faces it's between.
    fn between(&self) -> &[Vec<FaceTag>] {
        self.edges.as_ref().map_or(&[], |e| &e.between)
    }
}

/// The refusal of a pick from a sketch that makes no regions with what it's cut by.
pub(crate) fn no_regions(id: FeatureId, cut_by: &str, (why, faults): &(String, Vec<Fault>)) -> Error {
    note_faults(why, Some(id), faults);
    Error::InvalidProfile(format!("the regions sketch f{} makes with {cut_by}: {why}", id.0))
}

/// The face a sketch is on, by name, if it's on one.
fn face_under(plane: &Placement) -> Option<&FaceKey> {
    match (&plane.on_plane, &plane.on_face) {
        (Some(PlaneRef::Face(key)), _) => Some(key),
        (Some(_), _) => None,
        (None, key) => key.as_ref(),
    }
}

/// The edges of the face a sketch is placed on, seen in the sketch's `frame`. Where the face's name covers several faces,
/// it's those in the sketch's plane. `picks` says whether to work out a selection for each edge, which takes longer.
pub(crate) fn face_edges(plane: &Placement, frame: &Frame, look: &Looker, picks: bool) -> Result<Edges> {
    let key = face_under(plane)
        .ok_or_else(|| Error::InvalidInput("a sketch's regions with the edges of the face it's on need a sketch on a face, and this one's plane has no \"on_face\"".into()))?;
    let (body, found) = look.picked_faces(key)?;
    // Asked for over and over, and on a part with many edges it takes a while to work out.
    let size = body.rough_size();
    // Whether a face is in the plane, and if it is, whether it faces the way the sketch does.
    let facing = |face: &Face| match &face.surface {
        Surface::Plane(p) if p.z.cross(frame.z).norm() <= 1e-9 && (p.origin - frame.origin).dot(frame.z).abs() <= 1e-9 * size => {
            Some((p.z.dot(frame.z) > 0.0) != face.flipped)
        }
        _ => None,
    };
    // Each edge once, and which sides of it the face is on, as the edge itself runs.
    let mut sides: BTreeMap<usize, [bool; 2]> = BTreeMap::new();
    for &f in &found {
        let Some(along) = facing(&body.faces[f]) else { continue };
        for c in body.faces[f].loops.iter().flatten() {
            // From outside, a face is on the left of its edges.
            let left = c.reversed != along;
            sides.entry(c.edge).or_default()[!left as usize] = true;
        }
    }
    if sides.is_empty() {
        return Err(Error::InvalidInput(format!("the face {} has no edges in the sketch's plane", key.text())));
    }
    let uses = body.edge_uses();
    let keys = Keys::default();
    let chains = keys.chains(body);
    // An original is named the same whether or not something copies it.
    let name = |f: usize| {
        let mut base = keys.base(body, f).clone();
        base.copies.retain(|c| c.index != 0);
        base.text()
    };
    let joined = |mut names: Vec<String>, with: &str| {
        names.sort();
        names.dedup();
        names.join(with)
    };
    let mut selects = if picks { picks_of_edges(body, &keys, &keys.all(body), &uses, sides.keys().copied()) } else { Vec::new() }.into_iter();
    let flat = |v: usize| {
        let q = frame.to_local(body.vertices[v]);
        [q.x, q.y]
    };
    let (mut edges, mut between) = (Vec::with_capacity(sides.len()), Vec::with_capacity(sides.len()));
    for (e, [left, right]) in sides {
        let edge = &body.edges[e];
        // Arcs always run counter-clockwise in a sketch.
        let turned = match &edge.curve {
            Curve::Circle { frame: a, .. } | Curve::Ellipse { frame: a, .. } => a.x.cross(a.y).dot(frame.z) < 0.0,
            _ => false,
        };
        let names: Vec<String> = uses[e].iter().map(|u| name(u.0)).collect();
        edges.push(FaceEdge {
            geometry: project_edge(body, size, edge, frame)?,
            ends: [flat(edge.v0), flat(edge.v1)],
            on: if turned { [right, left] } else { [left, right] },
            name: joined(names, "|"),
            detail: joined(chains.ends[chains.of[e]].iter().map(|&f| name(f)).collect(), ","),
            select: selects.next().map_or(Value::Null, |s| edge_select_value(&s)),
        });
        let mut tags: Vec<FaceTag> = uses[e].iter().map(|u| body.faces[u.0].tag).collect();
        tags.sort();
        tags.dedup();
        between.push(tags);
    }
    Ok(Edges { edges, between })
}

/// Names the walls swept from a face's edges, which follow no entity, by the faces each edge is between, and those from other
/// sketches' curves by the sketch and the entity. `order` is the sketch's place among those the feature takes from, and `out` is what the segments' numbers are from.
pub(crate) fn name_edge_walls(mut body: Body, feature: u32, order: usize, out: &SketchOutput) -> Body {
    // Those at the sketch, and on from them those here: see `SketchOutput::number_here`.
    let between: Vec<&Vec<FaceTag>> = [&out.imprint, &out.here].into_iter().flatten().flat_map(|i| i.between()).collect();
    let count = between.len() as u32;
    for f in body.faces.iter_mut().filter(|f| f.tag.feature == feature) {
        for (first, slot) in [(EDGE_IDS, SLOT_EDGE_BASE), (EDGE_IDS + thin::INNER, SLOT_EDGE_BASE + MAX_REGIONS as u32)] {
            if let Some(k) = f.tag.slot.checked_sub(SLOT_SEG_BASE + first).filter(|k| *k < count) {
                f.tag.slot = slot + order as u32;
                f.origin.between = between[k as usize].clone();
                break;
            }
        }
        if let Some(beside) = &out.beside {
            beside.name_wall(f, order);
        }
    }
    body
}

impl SketchOutput {
    /// Numbers a segment on an edge the face has here on from the edges it has at the sketch.
    pub(crate) fn number_here(&self, s: &mut Seg) {
        if (EDGE_IDS..others::OTHER_IDS).contains(&s.id) {
            s.id += self.imprint.as_ref().map_or(0, |i| i.between().len()) as u32;
        }
    }
}

impl Op {
    /// The regions it picks, each as a pick, a loft's sections among them.
    pub(crate) fn region_picks(&self) -> Vec<RegionPick> {
        match self.plain() {
            Op::Extrude { regions, .. }
            | Op::Revolve { regions, .. }
            | Op::Sweep { regions, .. }
            | Op::Helix { regions, .. }
            | Op::Fill { regions, .. }
            | Op::SheetMetal { regions, .. } => regions.clone(),
            Op::Loft { sections, .. } => sections.iter().filter_map(LoftSection::pick).collect(),
            _ => Vec::new(),
        }
    }

    /// Whether it picks a region that the edges of the face under a sketch make, as they are at the sketch.
    pub(crate) fn uses_imprint_of(&self, id: FeatureId) -> bool {
        self.region_picks().iter().any(|r| r.imprint == Imprint::AtSketch && r.sketch == id)
    }

    /// Whether it picks one with the edges as they are at this feature.
    pub(crate) fn picks_here(&self, id: FeatureId) -> bool {
        self.region_picks().iter().any(|r| r.imprint == Imprint::Here && r.sketch == id)
    }
}

impl Document {
    /// The edges that the face under each sketch has now, for a feature that picks regions with those. The sketch is where it was
    /// built, whatever has become of the face.
    pub(crate) fn edges_here(&self, op: &Op, look: &Looker) -> Vec<(FeatureId, Result<Edges>)> {
        let mut out: Vec<(FeatureId, Result<Edges>)> = Vec::new();
        for pick in op.region_picks().into_iter().filter(|p| p.imprint == Imprint::Here) {
            let id = pick.sketch;
            if out.iter().any(|(s, _)| *s == id) {
                continue;
            }
            // One that isn't a constrained sketch, or didn't build, is refused for that when its regions are looked up.
            let (Some(Op::ConstrainedSketch { plane, .. }), Ok((frame, _))) = (self.feature(id).map(|f| &f.op), self.solved_sketch(id)) else { continue };
            out.push((id, face_edges(plane, &frame, look, false)));
        }
        out
    }

    /// The same, ready for the regions those edges make with each sketch as it was built.
    pub(crate) fn imprinted_here(&self, op: &Op, look: &Looker) -> Vec<(FeatureId, Arc<Imprinted>)> {
        self.edges_here(op, look).into_iter().map(|(id, edges)| (id, Arc::new(Imprinted::new(edges)))).collect()
    }

    /// Every closed region of a sketch's curves and the edges of the face it's on together, with the sketch on `plane` and at
    /// `position` in the history, as for `sketch_in_context`. The face is as the features before that position leave it. The
    /// sketch's own geometry is taken as it stands, and its projected entities are put where the parts put them.
    ///
    /// With `edges_at`, the sketch is the same and the face's edges are those that the features before that position leave, which
    /// is what a pick with `Imprint::Here` has at a feature there.
    pub fn sketch_imprint(&mut self, sketch: &Sketch, plane: &Placement, position: usize, edges_at: Option<usize>) -> Result<Arrangement> {
        self.sketch_regions_with(sketch, plane, position, edges_at, true, &[])
    }

    /// The same for a constrained sketch that's in the document, solved: what the ids of picks with `imprint` are from.
    pub fn sketch_arrangement_on_face(&mut self, id: FeatureId) -> Result<Arrangement> {
        self.sketch_arrangement_with(id, None, true, &[])
    }

    /// The same with the face's edges as a feature at `position` finds them, for picks with `Imprint::Here`.
    pub fn sketch_arrangement_on_face_at(&mut self, id: FeatureId, position: usize) -> Result<Arrangement> {
        self.sketch_arrangement_with(id, Some(position), true, &[])
    }

    /// The same with the curves of the constrained sketches `with` in its plane too, for picks that name those, and with or without
    /// the edges of its face. See `sketch_regions_with`.
    pub fn sketch_arrangement_with(&mut self, id: FeatureId, edges_at: Option<usize>, imprint: bool, with: &[FeatureId]) -> Result<Arrangement> {
        if with.contains(&id) {
            return Err(others::cuts_itself(id));
        }
        let position = self.position(id)?;
        let Op::ConstrainedSketch { sketch, plane } = self.features[position].op.clone() else {
            return Err(Error::InvalidInput(format!("f{} isn't a constrained sketch", id.0)));
        };
        let placed = self.sketch_in_context(&sketch, &plane, position)?;
        let env = self.environment()?;
        let solved = placed.solve_with(&env).map_err(|e| unsolved(e, Some(id)))?;
        self.sketch_regions_with(&solved.sketch, &plane, position, edges_at, imprint, with)
    }
}
