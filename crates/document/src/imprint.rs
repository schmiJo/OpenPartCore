//! The edges of the face a sketch is on, for the regions they make with the sketch's curves: see `Sketch::arrangement_on`.
//!
//! They're the edges as the face stands where the sketch is in the history, after everything before it has cut the face, and
//! they're named by the faces on either side, so that a region keeps its id while dimensions change. A wall swept from one is
//! named the same way: `f9:edge_wall.0[f2:end|f2:side.3]` stands on the edge between those two faces.

use crate::keys::Keys;
use crate::planes::Looker;
use crate::*;
use coreshape::topo::Face;
use coreshape_sketch::{Arrangement, FaceEdge, Sketch};
use std::collections::BTreeMap;

/// Added to an edge's number for the id of a segment along it, in place of an entity's. No entity's walls have slots there.
pub(crate) const EDGE_IDS: u32 = 1_000_000_000;

/// The edges of a sketch's face, and the regions they make with its curves, for the features that pick any of those.
pub(crate) struct Imprinted {
    pub found: std::result::Result<Arrangement, (String, Vec<Fault>)>,
    /// For each edge, the faces it's between.
    between: Vec<Vec<FaceTag>>,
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

    pub fn with(self, solved: &Sketch) -> Imprinted {
        Imprinted { found: solved.arrangement_on(&self.edges).map_err(|e| (e.message, e.faults)), between: self.between }
    }
}

impl Imprinted {
    pub fn refused(why: String) -> Imprinted {
        Imprinted { found: Err((why, Vec::new())), between: Vec::new() }
    }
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
    // Whether a face is in the plane, and if it is, whether it faces the way the sketch does.
    let facing = |face: &Face| match &face.surface {
        Surface::Plane(p) if p.z.cross(frame.z).norm() <= 1e-9 && (p.origin - frame.origin).dot(frame.z).abs() <= 1e-9 * body.rough_size() => {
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
    let selects = if picks { edge_picks(body, &face_keys(body)) } else { Vec::new() };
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
            geometry: project_edge(body, edge, frame)?,
            ends: [flat(edge.v0), flat(edge.v1)],
            on: if turned { [right, left] } else { [left, right] },
            name: joined(names, "|"),
            detail: joined(chains.ends[chains.of[e]].iter().map(|&f| name(f)).collect(), ","),
            select: selects.get(e).map_or(Value::Null, edge_select_value),
        });
        let mut tags: Vec<FaceTag> = uses[e].iter().map(|u| body.faces[u.0].tag).collect();
        tags.sort();
        tags.dedup();
        between.push(tags);
    }
    Ok(Edges { edges, between })
}

/// Names the walls swept from a face's edges, which follow no entity, by the faces each edge is between. `order` is the
/// sketch's place among those the feature takes from, and `out` is what the segments' numbers are from.
pub(crate) fn name_edge_walls(mut body: Body, feature: u32, order: usize, out: &SketchOutput) -> Body {
    let Some(imprint) = &out.imprint else { return body };
    let count = imprint.between.len() as u32;
    for f in body.faces.iter_mut().filter(|f| f.tag.feature == feature) {
        for (first, slot) in [(EDGE_IDS, SLOT_EDGE_BASE), (EDGE_IDS + thin::INNER, SLOT_EDGE_BASE + MAX_REGIONS as u32)] {
            if let Some(k) = f.tag.slot.checked_sub(SLOT_SEG_BASE + first).filter(|k| *k < count) {
                f.tag.slot = slot + order as u32;
                f.origin.between = imprint.between[k as usize].clone();
                break;
            }
        }
    }
    body
}

impl Op {
    /// The regions it picks, each as a pick, a loft's sections among them.
    fn region_picks(&self) -> Vec<RegionPick> {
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

    /// Whether it picks a region that the edges of the face under a sketch make.
    pub(crate) fn uses_imprint_of(&self, id: FeatureId) -> bool {
        self.region_picks().iter().any(|r| r.imprint && r.sketch == id)
    }
}

impl Document {
    /// Every closed region of a sketch's curves and the edges of the face it's on together, with the sketch on `plane` and at
    /// `position` in the history, as for `sketch_in_context`. The face is as the features before that position leave it. The
    /// sketch's own geometry is taken as it stands, and its projected entities are put where the parts put them.
    pub fn sketch_imprint(&mut self, sketch: &Sketch, plane: &Placement, position: usize) -> Result<Arrangement> {
        let (env, held) = self.context_at(position)?;
        let look = Looker::new(self, &env, &held);
        let frame = look.placement(plane)?;
        let placed = placed_sketch(self, sketch, &frame, &held, &env)?;
        let edges = face_edges(plane, &frame, &look, true)?;
        placed.arrangement_on(&edges.edges).map_err(|e| unsolved(e, None))
    }

    /// The same for a constrained sketch that's in the document, solved: what the ids of picks with `imprint` are from.
    pub fn sketch_arrangement_on_face(&mut self, id: FeatureId) -> Result<Arrangement> {
        let position = self.position(id)?;
        let Op::ConstrainedSketch { sketch, plane } = self.features[position].op.clone() else {
            return Err(Error::InvalidInput(format!("f{} isn't a constrained sketch", id.0)));
        };
        let placed = self.sketch_in_context(&sketch, &plane, position)?;
        let env = self.environment()?;
        let solved = placed.solve_with(&env).map_err(|e| unsolved(e, Some(id)))?;
        self.sketch_imprint(&solved.sketch, &plane, position)
    }
}
