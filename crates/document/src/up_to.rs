//! Where an extrude ends when it isn't at a length: through everything, at the next thing it meets, or at a face, a part or
//! a vertex, as Onshape offers. An end on a flat face square to the direction, or at a vertex, is just a length, and exact.
//! Any other surface is extended as far as it needs to go, as Onshape does, and a long tool is cut with it. A free-form
//! surface can't be extended, so there the tool is cut with the part itself, and has to meet it all over.

use super::*;
use coreshape::boolean::classify::{ray_surface, BodyLoc, Index};
use coreshape::boolean::ssi::coincident;
use coreshape::build::{SLOT_END_CAP, SLOT_START_CAP};
use coreshape::{cone_frustum, intersect, sphere, subtract, tessellate, torus, TessParams};
use std::cell::RefCell;
use std::sync::Weak;

/// Marks a long tool's far end, which shouldn't survive being cut.
const FAR_END: u32 = u32::MAX;
/// Marks the face an end was asked for on, in a copy of its part, to tell it from the part's other faces.
const ASKED_FOR: u32 = u32::MAX - 1;
/// How far along a ray something has to be, not to be the surface the sketch is already on.
const ALREADY_THERE: f64 = 1e-6;

/// What an extrude's end can look at.
pub(super) struct Reach<'a> {
    pub all: &'a [Held],
    pub scope: &'a [(BodyId, Arc<Body>)],
    pub mode: Mode,
    pub env: &'a Env,
    pub tag: u32,
    /// Where an end at a plane is.
    pub plane: Option<Frame>,
}

/// One profile's tools for an end. `frame` is its sketch's frame, moved by the extrude's start.
pub(super) fn tools_to(profile: &Profile, frame: &Frame, opposite: bool, end: &ExtrudeEnd, reach: &Reach) -> Result<Vec<Body>> {
    let way = Way { frame: *frame, dir: if opposite { -frame.z } else { frame.z }, sign: if opposite { -1.0 } else { 1.0 }, tag: reach.tag };
    match end {
        ExtrudeEnd::Blind => Err(Error::InvalidInput("a length isn't an end to look for".into())),
        ExtrudeEnd::ThroughAll => through_all(profile, &way, reach),
        ExtrudeEnd::UpToVertex(vertex) => {
            let at = vertex_of(vertex, reach)?;
            let h = (at - frame.origin).dot(way.dir);
            way.flat(profile, h, "that vertex")
        }
        ExtrudeEnd::UpToFace(key) => {
            let (body, f) = face_of(key, reach.all)?;
            let label = format!("the face {}", key.text());
            if extends(&body.faces[f].surface) {
                way.to_surface(profile, &body.faces[f].surface, &label)
            } else {
                way.to_part(profile, body, Some(f), None, &label)
            }
        }
        ExtrudeEnd::UpToPlane(plane) => {
            let at = reach.plane.ok_or_else(|| Error::InvalidInput(format!("{} wasn't worked out", plane.describe())))?;
            way.to_surface(profile, &Surface::Plane(at), &plane.describe())
        }
        ExtrudeEnd::UpToPart(id) => {
            let part = reach.all.iter().find(|h| h.id == *id).ok_or_else(|| Error::InvalidInput(format!("it goes up to part {}, which isn't there at this point", id.text())))?;
            way.to_nearest(profile, &[part.body.clone()], false, &format!("part {}", id.text()))
        }
        ExtrudeEnd::UpToNextOfAll if matches!(reach.mode, Mode::Remove | Mode::Intersect) => {
            Err(Error::InvalidInput("up to the next of all parts is for what's added or a new part: a cut goes to the far side of the parts it acts on".into()))
        }
        ExtrudeEnd::UpToNext | ExtrudeEnd::UpToNextOfAll => {
            let bodies: Vec<Arc<Body>> = match end {
                ExtrudeEnd::UpToNextOfAll => reach.all.iter().filter(|h| !h.body.sheet).map(|h| h.body.clone()).collect(),
                _ => reach.scope.iter().map(|(_, b)| b.clone()).collect(),
            };
            // A cut goes on through the material to the far side of it. Anything else stops at the first thing it runs into.
            let leaving = matches!(reach.mode, Mode::Remove | Mode::Intersect);
            way.to_nearest(profile, &bodies, leaving, "the next face")
        }
    }
}

/// Whether a surface goes on past its faces, by a formula. A free-form one ends where it ends.
fn extends(surface: &Surface) -> bool {
    matches!(surface, Surface::Plane(_) | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. })
}

/// The surface a face is on.
fn surface_of(key: &FaceKey, all: &[Held]) -> Result<Surface> {
    face_of(key, all).map(|(body, f)| body.faces[f].surface.clone())
}

/// A face, and the body it's on.
fn face_of<'a>(key: &FaceKey, all: &'a [Held]) -> Result<(&'a Body, usize)> {
    // The name itself on any of them comes before a face it's part of by now.
    for find in [find_faces, crate::keys::find_or_merged] {
        for h in all {
            let found = find(&h.body, key);
            if let Some(f) = found.first() {
                crate::keys::Keys::default().one_piece(&h.body, key, &found)?;
                return Ok((&h.body, *f));
            }
        }
    }
    Err(key.gone())
}

/// Where a hole ends, up to something.
pub(super) enum Stop {
    /// Square to its axis, this far in.
    Square(f64),
    /// On a surface.
    On(OnSurface),
}

/// A hole's end on a surface that isn't flat and square to it.
pub(super) struct OnSurface {
    way: Way,
    surface: Surface,
    /// What it's on.
    pub label: String,
    /// Whether the surface's inside is the hole's side of it.
    before: bool,
    /// How far in along its axis, where its rim first meets it, and past where it last does.
    pub depth: f64,
    pub first: f64,
    pub past: f64,
    /// The part it goes up to, which it mustn't run into.
    part: Option<(String, Arc<Body>)>,
}

/// Where a hole `radius` across from its axis, going in along `frame`'s z, ends.
pub(super) fn hole_stop(radius: f64, frame: &Frame, end: &ExtrudeEnd, reach: &Reach) -> Result<Stop> {
    let way = Way { frame: *frame, dir: frame.z, sign: 1.0, tag: reach.tag };
    let round = Profile::new(coreshape::Wire::circle(v2(0.0, 0.0), radius));
    let mut part = None;
    let (surface, label) = match end {
        ExtrudeEnd::UpToFace(key) => (surface_of(key, reach.all)?, format!("the face {}", key.text())),
        ExtrudeEnd::UpToPlane(plane) => {
            let at = reach.plane.ok_or_else(|| Error::InvalidInput(format!("{} wasn't worked out", plane.describe())))?;
            (Surface::Plane(at), plane.describe())
        }
        ExtrudeEnd::UpToVertex(vertex) => (Surface::Plane(Frame::from_z(vertex_of(vertex, reach)?, frame.z)), "that vertex".to_string()),
        ExtrudeEnd::UpToPart(id) => {
            let held = reach.all.iter().find(|h| h.id == *id).ok_or_else(|| Error::InvalidInput(format!("it goes up to part {}, which isn't there at this point", id.text())))?;
            let what = format!("part {}", id.text());
            let bodies = [held.body.clone()];
            let near = way.nearest(&round, &bodies, false, &what)?;
            if near.started_within {
                return Err(Error::InvalidInput(format!("it starts inside {what}, the part it goes up to: up to a part is for another one, and up_to_next goes through the first wall")));
            }
            part = Some((what, held.body.clone()));
            (held.body.faces[near.face].surface.clone(), format!("the face {}", face_keys(&held.body)[near.face].text()))
        }
        ExtrudeEnd::Blind | ExtrudeEnd::ThroughAll | ExtrudeEnd::UpToNext | ExtrudeEnd::UpToNextOfAll => return Err(Error::InvalidInput("that isn't something for a hole to go up to".into())),
    };
    let behind = |h: f64| {
        let where_ = if h.abs() <= MIN_FEATURE { "right where it starts".to_string() } else { format!("{} behind where it starts", short(-h)) };
        Error::InvalidInput(format!("{label} isn't ahead of it, it's {where_}: \"opposite\" goes the other way"))
    };
    if let Surface::Plane(plane) = &surface {
        let along = plane.z.dot(way.dir);
        if along.abs() > 1.0 - 1e-12 {
            let h = (plane.origin - frame.origin).dot(way.dir);
            return if h <= MIN_FEATURE { Err(behind(h)) } else { Ok(Stop::Square(h)) };
        }
    }
    let (inside, outline) = samples_of(&round, &way)?;
    let (before, past) = way.crossings(&surface, &label, &inside, &outline)?;
    let ahead = |p: Vec3| ray_surface(&surface, p, way.dir, MAX_COORD).into_iter().filter(|t| *t > ALREADY_THERE).fold(f64::INFINITY, f64::min);
    let depth = ahead(frame.origin);
    let first = inside.iter().chain(&outline).map(|p| ahead(*p)).fold(depth, f64::min);
    if !depth.is_finite() {
        return Err(Error::InvalidInput(format!("its axis never meets {label}, even extended")));
    }
    Ok(Stop::On(OnSurface { way, surface, label, before, depth, first, past, part }))
}

impl OnSurface {
    /// Cuts a hole's tool, made to go well past the surface, off at it. `near_slot` is the end it starts from and
    /// `far_slot` the end that goes, whose name the new end takes. `top` is how wide its top is, and from where to where
    /// along the axis, all of which has to be on its own side of the surface.
    pub fn cut(&self, mut tool: Body, near_slot: u32, far_slot: u32, top: (f64, f64, f64)) -> Result<Body> {
        let (radius, from, to) = top;
        for k in 0..48 {
            let a = TAU * k as f64 / 48.0;
            for h in [from, (from + to) / 2.0, to] {
                let s = self.surface.sdf(self.way.frame.point(radius * a.cos(), radius * a.sin(), h));
                if (s < -TOL) != self.before || s.abs() <= TOL {
                    return Err(Error::InvalidInput(format!("{} cuts across the hole's top, so it can't end there", self.label)));
                }
            }
        }
        for f in &mut tool.faces {
            if f.tag.slot == far_slot {
                f.tag.slot = FAR_END;
            }
        }
        let mut pieces = self.way.end_on(&tool, near_slot, far_slot, &self.surface, &self.label, self.before)?;
        let (Some(out), true) = (pieces.pop(), pieces.is_empty()) else {
            return Err(Error::InvalidInput(format!("{} cuts the hole into several pieces", self.label)));
        };
        if let Some((what, body)) = &self.part {
            if boxes_meet(&out, body) {
                let common = intersect(&out, body).map_err(|e| Error::InvalidInput(format!("it can't be told whether it runs into {what}: {e}")))?;
                if !common.faces.is_empty() && coreshape::mass_properties(&common).volume > 1e-6 {
                    return Err(Error::InvalidInput(format!("ending on {} would run into {what} beyond it: a hole's end follows one surface, and this needs several", self.label)));
                }
            }
        }
        Ok(out)
    }
}

/// The first crossing of some bodies seen from a profile.
struct Nearest {
    body: usize,
    face: usize,
    started_within: bool,
}

/// What's seen from one point of a profile.
struct View {
    /// It's in material already, that it would go further into.
    within: bool,
    /// The body and face it meets, and how far off.
    met: Option<(usize, usize, f64)>,
}

/// Whether two lots of solids take up as much space, to within rounding.
fn same_volume(a: &[Body], b: &[Body]) -> bool {
    let of = |list: &[Body]| list.iter().map(|x| coreshape::mass_properties(x).volume).sum::<f64>();
    let (x, y) = (of(a), of(b));
    (x - y).abs() <= 1e-6 + 1e-9 * x.abs()
}

struct Way {
    frame: Frame,
    dir: Vec3,
    sign: f64,
    tag: u32,
}

/// Points on a profile to look from, well inside it where a ray won't run along a wall, and the corners of its outline.
fn samples_of(profile: &Profile, way: &Way) -> Result<(Vec<Vec3>, Vec<Vec3>)> {
    let probe = extrude(profile, &way.frame, 1.0, way.tag)?;
    let mesh = tessellate(&probe, &TessParams::draft_for_size(probe.aabb().diagonal()))?;
    let (mut inside, mut outline) = (Vec::new(), Vec::new());
    for (t, &f) in mesh.triangles.iter().zip(&mesh.face_of_triangle) {
        if probe.faces[f as usize].tag.slot != SLOT_START_CAP {
            continue;
        }
        let corners = [mesh.positions[t[0] as usize], mesh.positions[t[1] as usize], mesh.positions[t[2] as usize]];
        let middle = (corners[0] + corners[1] + corners[2]) * (1.0 / 3.0);
        inside.push(middle);
        for c in corners {
            inside.push(c * 0.9 + middle * 0.1);
            outline.push(c);
        }
    }
    Ok((inside, outline))
}

/// The furthest a body gets along a direction. Exact on a vertex or a flat face, and on a curved face to within its mesh.
pub(super) fn furthest(body: &Arc<Body>, origin: Vec3, dir: Vec3) -> Result<f64> {
    let mut out = body.vertices.iter().map(|v| (*v - origin).dot(dir)).fold(f64::NEG_INFINITY, f64::max);
    if body.faces.iter().any(|f| !matches!(f.surface, Surface::Plane(_))) {
        for p in mesh_points(body)?.iter() {
            out = out.max((*p - origin).dot(dir));
        }
    }
    Ok(out)
}

/// A mesh's points, or why there's no mesh.
type Meshed = Result<Arc<[Vec3]>>;

/// How many parts' points a thread keeps.
const MESHED: usize = 8;

thread_local! {
    /// The parts last meshed here, the latest last. Nothing else can be where a part was, or change it, while it's in here.
    static MESHES: RefCell<Vec<(Weak<Body>, Meshed)>> = const { RefCell::new(Vec::new()) };
}

/// The points of a part's mesh. One extrude asks for them up to three times, and so does the next if it leaves the part as it is.
fn mesh_points(body: &Arc<Body>) -> Meshed {
    let known = MESHES.with_borrow(|all| all.iter().find(|(b, _)| std::ptr::eq(b.as_ptr(), Arc::as_ptr(body))).map(|(_, made)| made.clone()));
    if let Some(made) = known {
        return made;
    }
    let made = tessellate(body, &TessParams::for_size(body.aabb().diagonal())).map(|mesh| mesh.positions.into());
    MESHES.with_borrow_mut(|all| {
        all.retain(|(b, _)| b.strong_count() > 0);
        if all.len() >= MESHED {
            drop(all.remove(0));
        }
        all.push((Arc::downgrade(body), made.clone()));
    });
    made
}

fn through_all(profile: &Profile, way: &Way, reach: &Reach) -> Result<Vec<Body>> {
    if reach.scope.is_empty() {
        return Err(Error::InvalidInput("there's nothing for it to go through: through all needs a part in the way".into()));
    }
    // A cut ends clear of everything, so its end leaves no mark. A new solid goes as far as the furthest part does.
    let clear = matches!(reach.mode, Mode::Remove | Mode::Intersect);
    let mut h = f64::NEG_INFINITY;
    for (_, body) in reach.scope {
        h = h.max(furthest(body, way.frame.origin, way.dir)?);
    }
    if h <= MIN_FEATURE {
        return Err(Error::InvalidInput("there's nothing in that direction to go through: \"opposite\" goes the other way".into()));
    }
    let h = if clear { h * 1.01 + 1.0 } else { h };
    Ok(vec![extrude(profile, &way.frame, way.sign * h, way.tag)?])
}

fn vertex_of(vertex: &VertexRef, reach: &Reach) -> Result<Vec3> {
    vertex_at(vertex, reach.all, reach.env)
}

/// Where a vertex is among the bodies there are.
pub(super) fn vertex_at(vertex: &VertexRef, all: &[Held], env: &Env) -> Result<Vec3> {
    let at = |p: &Point3| -> Result<Vec3> { Ok(v3(num(&p[0], env)?, num(&p[1], env)?, num(&p[2], env)?)) };
    let (faces, near) = match vertex {
        VertexRef::Point(p) => return at(p),
        VertexRef::Faces { faces, near } => (faces, near),
    };
    let corners = |find: fn(&Body, &FaceKey) -> Vec<usize>| -> Result<Vec<Vec3>> {
        let mut found: Vec<Vec3> = Vec::new();
        for held in all {
            let body = &held.body;
            let mut common: Option<Vec<usize>> = None;
            for key in faces {
                let found = find(body, key);
                crate::keys::Keys::default().one_piece(body, key, &found)?;
                let mut here: Vec<usize> = found.iter().flat_map(|f| body.faces[*f].loops.iter().flatten().map(|c| body.start_vertex(*c))).collect();
                here.sort_unstable();
                here.dedup();
                common = Some(match common {
                    Some(list) => list.into_iter().filter(|v| here.contains(v)).collect(),
                    None => here,
                });
            }
            found.extend(common.unwrap_or_default().into_iter().map(|v| body.vertices[v]));
        }
        Ok(found)
    };
    let mut found = corners(find_faces)?;
    if found.is_empty() {
        found = corners(crate::keys::find_or_merged)?;
    }
    let names: Vec<String> = faces.iter().map(FaceKey::text).collect();
    let chosen = match (found.as_slice(), near) {
        ([], _) => Err(Error::InvalidInput(format!("no vertex is on all of {}", names.join(", ")))),
        ([one], _) => Ok(*one),
        (many, Some(near)) => {
            let near = at(near)?;
            Ok(many.iter().copied().fold(many[0], |best, v| if v.dist(near) < best.dist(near) { v } else { best }))
        }
        (many, None) => Err(Error::InvalidInput(format!("{} vertices are on all of {}: name one more face, or say which with \"near\"", many.len(), names.join(", ")))),
    };
    if crate::trace::on() {
        let everywhere: Vec<Vec<Vec3>> = all.iter().flat_map(|h| h.body.vertices.iter().map(|v| vec![*v])).collect();
        let picked = chosen.as_ref().ok().and_then(|p| everywhere.iter().position(|v| v[0] == *p)).into_iter().collect();
        crate::trace::record_among(std::sync::Arc::new(everywhere), crate::trace::Kind::Vertex, crate::vertex_ref_value(vertex).to_text(), picked);
    }
    chosen
}

/// A length as it reads best: to six places, without the zeros after them, so 5 and not 5.000000.
pub(super) fn short(x: f64) -> String {
    let text = format!("{x:.6}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

impl Way {
    /// Which end of an extrude is at the sketch, and which is far from it. Going backward, the kernel names them by where they are.
    fn slots(&self) -> (u32, u32) {
        if self.sign > 0.0 {
            (SLOT_START_CAP, SLOT_END_CAP)
        } else {
            (SLOT_END_CAP, SLOT_START_CAP)
        }
    }

    fn flat(&self, profile: &Profile, h: f64, what: &str) -> Result<Vec<Body>> {
        // Right on the sketch's plane, there's nothing to go either way, and printing its distance gives -0.000000.
        if h.abs() <= MIN_FEATURE {
            return Err(Error::InvalidInput(format!("{what} is where the sketch is, in its plane, so there's no length to extrude up to it")));
        }
        if h < 0.0 {
            return Err(Error::InvalidInput(format!("{what} isn't ahead of the sketch, it's {} behind it: \"opposite\" goes the other way", short(-h))));
        }
        Ok(vec![extrude(profile, &self.frame, self.sign * h, self.tag)?])
    }

    /// The nearest crossing of these bodies seen from anywhere on the profile.
    fn nearest(&self, profile: &Profile, bodies: &[Arc<Body>], leaving: bool, what: &str) -> Result<Nearest> {
        let (inside, _) = samples_of(profile, self)?;
        let mut best: Option<(f64, usize, usize)> = None;
        let mut started_within = false;
        for (b, body) in bodies.iter().enumerate() {
            let index = Index::new(body);
            for p in &inside {
                let length = p.dist(index.bounds.center()) + index.bounds.diagonal() + 1.0;
                let Some(hits) = index.ray_hits(*p, self.dir, length) else { continue };
                let mut ahead = hits.iter().filter(|h| h.t > ALREADY_THERE);
                if ahead.clone().next().is_some_and(|h| !h.entering) {
                    started_within = true;
                }
                if let Some(hit) = ahead.find(|h| h.entering != leaving) {
                    if best.is_none_or(|(t, _, _)| hit.t < t) {
                        best = Some((hit.t, b, hit.face));
                    }
                }
            }
        }
        let Some((_, body, face)) = best else {
            return Err(Error::InvalidInput(format!("it never meets {what} in that direction: \"opposite\" goes the other way")));
        };
        Ok(Nearest { body, face, started_within })
    }

    /// Up to the next thing among these bodies, seen from everywhere on the profile. Where that's one surface all over, it ends
    /// on that, extended where the outline goes past its edges or over a hole through it. Where it's several, as on a ridge or a
    /// step, it ends on all of them, cut with the bodies themselves.
    fn to_nearest(&self, profile: &Profile, bodies: &[Arc<Body>], leaving: bool, what: &str) -> Result<Vec<Body>> {
        let nearest = self.nearest(profile, bodies, leaving, what)?;
        let one = self.to_one(profile, bodies, leaving, &nearest);
        // A cut keeps to where it first comes out of the material.
        if leaving || bodies.iter().any(|b| b.sheet) {
            return one;
        }
        let surface = bodies[nearest.body].faces[nearest.face].surface.clone();
        let size = bodies.iter().map(|b| b.aabb().diagonal()).fold(1.0, f64::max);
        let on_it = |s: &Surface| coincident(s, &surface, size).is_some();
        let views = self.views(profile, bodies)?;
        let all_on_it = views.iter().filter_map(|v| v.met).all(|(b, f, _)| on_it(&bodies[b].faces[f].surface));
        let within = views.iter().filter(|v| v.within).count();
        // Started in the material all over, it's that part's own to overlap, and goes to the first thing after it.
        if within == views.len() {
            return one;
        }
        if within == 0 && all_on_it && one.is_ok() && !self.others_ahead(profile, bodies, &on_it)? {
            return one;
        }
        match self.to_all(profile, bodies, what) {
            Ok(several) => match one {
                // The one surface was all there is after all.
                Ok(one) if within == 0 && same_volume(&one, &several) => Ok(one),
                _ => Ok(several),
            },
            // It covers a hole through what it meets, or goes past the edges of the only thing it meets.
            Err(why) => match one {
                Ok(one) if within == 0 && (all_on_it || self.rim_on(profile, bodies, &on_it)?) => Ok(one),
                // That one says more of a free-form face, which isn't extended.
                Err(first) if !extends(&surface) => Err(first),
                _ => Err(why),
            },
        }
    }

    /// What's seen from points all over the profile: whether each is already in material it would go into, and what it meets
    /// next.
    fn views(&self, profile: &Profile, bodies: &[Arc<Body>]) -> Result<Vec<View>> {
        let (inside, _) = samples_of(profile, self)?;
        Ok(self.views_from(&inside, bodies))
    }

    fn views_from(&self, points: &[Vec3], bodies: &[Arc<Body>]) -> Vec<View> {
        let indices: Vec<Index> = bodies.iter().map(|b| Index::new(b)).collect();
        let look = |p: &Vec3| -> View {
            let mut hits: Vec<(f64, usize, usize, bool)> = Vec::new();
            let mut within = false;
            for (b, index) in indices.iter().enumerate() {
                let length = p.dist(index.bounds.center()) + index.bounds.diagonal() + 1.0;
                let Some(found) = index.ray_hits(*p, self.dir, length) else { continue };
                let ahead: Vec<_> = found.iter().filter(|h| h.t > ALREADY_THERE).collect();
                within |= ahead.first().is_some_and(|h| !h.entering);
                hits.extend(ahead.iter().map(|h| (h.t, b, h.face, h.entering)));
            }
            hits.sort_by(|a, b| a.0.total_cmp(&b.0));
            let met = hits.iter().find(|h| h.3).map(|h| (h.1, h.2, h.0));
            View { within, met }
        };
        points.iter().map(look).collect()
    }

    /// Whether anything else faces the sketch in the way of the outline, that rays from points on it may have missed.
    fn others_ahead(&self, profile: &Profile, bodies: &[Arc<Body>], on_it: &dyn Fn(&Surface) -> bool) -> Result<bool> {
        let tool = self.long_tool(profile, bodies)?;
        let tube = tool.aabb();
        for body in bodies {
            for (f, face) in body.faces.iter().enumerate() {
                if matches!(&face.surface, Surface::Plane(frame) if frame.z.dot(self.dir) * if face.flipped { -1.0 } else { 1.0 } > -1e-9) || on_it(&face.surface) {
                    continue;
                }
                let bounds = body.face_aabb(f);
                if bounds.min.x < tube.max.x && bounds.max.x > tube.min.x && bounds.min.y < tube.max.y && bounds.max.y > tube.min.y && bounds.min.z < tube.max.z && bounds.max.z > tube.min.z {
                    return Ok(true);
                }
            }
        }
        Ok(false)
    }

    /// Whether everything right inside the outline's rim meets that surface, so that what doesn't is over a hole in it.
    fn rim_on(&self, profile: &Profile, bodies: &[Arc<Body>], on_it: &dyn Fn(&Surface) -> bool) -> Result<bool> {
        let probe = extrude(profile, &self.frame, 1.0, self.tag)?;
        let mesh = tessellate(&probe, &TessParams::draft_for_size(probe.aabb().diagonal()))?;
        let cap: Vec<[u32; 3]> = mesh.triangles.iter().zip(&mesh.face_of_triangle).filter(|(_, f)| probe.faces[**f as usize].tag.slot == SLOT_START_CAP).map(|(t, _)| *t).collect();
        let at = |i: u32| mesh.positions[i as usize];
        // Sides of the cap's triangles that no other has, by where they are.
        let key = |i: u32| { let p = at(i); [p.x, p.y, p.z].map(|x| (x * 1e7).round() as i64) };
        let mut rim = Vec::new();
        let sides: Vec<([i64; 3], [i64; 3])> = cap.iter().flat_map(|t| (0..3).map(|k| (key(t[k]), key(t[(k + 1) % 3])))).collect();
        let known: std::collections::HashSet<_> = sides.iter().copied().collect();
        for (n, t) in cap.iter().enumerate() {
            let middle = (at(t[0]) + at(t[1]) + at(t[2])) * (1.0 / 3.0);
            for k in 0..3 {
                let (a, b) = sides[3 * n + k];
                if !known.contains(&(b, a)) {
                    let (p, q) = (at(t[k]), at(t[(k + 1) % 3]));
                    rim.extend((1..8).map(|j| { let x = p + (q - p) * (j as f64 / 8.0); x + (middle - x) * 1e-3 }));
                }
            }
        }
        Ok(self.views_from(&rim, bodies).iter().all(|v| v.met.is_some_and(|(b, f, _)| on_it(&bodies[b].faces[f].surface))))
    }

    /// A tool that goes past all of these bodies, its far end marked to go.
    fn long_tool(&self, profile: &Profile, bodies: &[Arc<Body>]) -> Result<Body> {
        let mut h: f64 = 0.0;
        for body in bodies {
            h = h.max(furthest(body, self.frame.origin, self.dir)?);
        }
        let h = h * 1.05 + 1.0;
        let far_slot = self.slots().1;
        let mut tool = extrude(profile, &self.frame, self.sign * h, self.tag)?;
        for f in &mut tool.faces {
            if f.tag.slot == far_slot {
                f.tag.slot = FAR_END;
            }
        }
        Ok(tool)
    }

    /// Up to everything it meets among these bodies: a long tool less the bodies themselves, of which the pieces that start
    /// at the sketch are kept. Where the sketch is on material it would go into, there's nothing to make.
    fn to_all(&self, profile: &Profile, bodies: &[Arc<Body>], what: &str) -> Result<Vec<Body>> {
        let (near_slot, far_slot) = self.slots();
        let tool = self.long_tool(profile, bodies)?;
        let mut left = vec![tool];
        for body in bodies {
            let mut limit = (**body).clone();
            for f in &mut limit.faces {
                f.tag = FaceTag { feature: self.tag, slot: ASKED_FOR };
            }
            let mut next = Vec::new();
            for piece in left {
                if !boxes_meet(&piece, &limit) {
                    next.push(piece);
                    continue;
                }
                let cut = subtract(&piece, &limit).map_err(|e| Error::InvalidInput(format!("it meets several faces on its way to {what}, and couldn't be ended on all of them: {e}")))?;
                next.extend(cut.solids().into_iter().filter(|p| p.faces.iter().any(|f| f.tag.slot == near_slot)));
            }
            left = next;
        }
        for piece in &mut left {
            if piece.faces.iter().any(|f| f.tag.slot == FAR_END) {
                return Err(Error::InvalidInput(format!("it meets several faces on its way to {what}, and part of the sketch never meets anything: make the outline smaller, or pick the face it should end on")));
            }
            if self.goes_behind(piece)? {
                return Err(Error::InvalidInput(format!("it meets several things on its way to {what}, one of them with space behind it that the rest would go round into: make the outline smaller, or pick the face it should end on")));
            }
            for f in &mut piece.faces {
                if f.tag.slot == ASKED_FOR {
                    f.tag.slot = far_slot;
                }
            }
        }
        if left.is_empty() {
            return Err(Error::InvalidInput(format!("it's already at {what} everywhere, so there's no length to extrude")));
        }
        Ok(left)
    }

    /// Whether a tool cut with bodies reaches in behind one of them, where nothing gets straight from the sketch.
    fn goes_behind(&self, piece: &Body) -> Result<bool> {
        let of_part = |f: usize| piece.faces[f].tag.slot == ASKED_FOR;
        let mut curved = false;
        for f in (0..piece.faces.len()).filter(|f| of_part(*f)) {
            match &piece.faces[f].surface {
                Surface::Plane(frame) => {
                    if frame.z.dot(self.dir) * (if piece.faces[f].flipped { -1.0 } else { 1.0 }) < -1e-9 {
                        return Ok(true);
                    }
                }
                _ => curved = true,
            }
        }
        if !curved {
            return Ok(false);
        }
        let mesh = tessellate(piece, &TessParams::for_size(piece.aabb().diagonal()))?;
        Ok(mesh.triangles.iter().zip(&mesh.face_of_triangle).any(|(t, &f)| {
            let f = f as usize;
            if !of_part(f) || matches!(piece.faces[f].surface, Surface::Plane(_)) {
                return false;
            }
            let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
            let middle = (a + b + c) * (1.0 / 3.0);
            piece.faces[f].outward_normal(middle).dot(self.dir) < -1e-3
        }))
    }

    /// Up to one crossing of these bodies, ending on that one surface.
    fn to_one(&self, profile: &Profile, bodies: &[Arc<Body>], leaving: bool, nearest: &Nearest) -> Result<Vec<Body>> {
        let Nearest { body: b, face: f, started_within } = *nearest;
        let surface = &bodies[b].faces[f].surface;
        let label = format!("the face {}", face_keys(&bodies[b])[f].text());
        let on_part = !extends(surface);
        let tools = if on_part { self.to_part(profile, &bodies[b], None, Some(leaving), &label)? } else { self.to_surface(profile, surface, &label)? };
        // Those rays were only a sample, and the surface is extended. Something the tool now runs into means it wasn't the
        // nearest all over, which a single surface can't deal with. A part it started inside is its own to overlap.
        if !leaving && !started_within {
            for tool in &tools {
                for (k, body) in bodies.iter().enumerate() {
                    // Cut with that part itself, it can't run into it.
                    if (on_part && k == b) || !boxes_meet(tool, body) {
                        continue;
                    }
                    let Ok(common) = intersect(tool, body) else { continue };
                    if !common.faces.is_empty() && coreshape::mass_properties(&common).volume > 1e-6 {
                        return Err(Error::InvalidInput(format!("ending on {label} would run into the part beyond it: an extrude's end follows one surface, and this needs several")));
                    }
                }
            }
        }
        Ok(tools)
    }

    /// Which side of a surface everything from here on starts, which has to be one side of it, and how far off the last of
    /// it gets there.
    fn crossings(&self, surface: &Surface, label: &str, inside: &[Vec3], outline: &[Vec3]) -> Result<(bool, f64)> {
        if let Surface::Plane(plane) = surface {
            let along = plane.z.dot(self.dir);
            if along.abs() < 1e-9 {
                return Err(Error::InvalidInput(format!("{label} runs along the direction it goes in, so it would never get there")));
            }
        }
        if !extends(surface) {
            return Err(Error::Unsupported(format!("{label} is on a spline or free-form surface, and a hole can only end on a plane, cylinder, cone, sphere or torus")));
        }
        // Which side of it the sketch is on.
        let sides: Vec<f64> = inside.iter().map(|p| surface.sdf(*p)).collect();
        let before = sides.iter().all(|s| *s < -TOL);
        if !before && !sides.iter().all(|s| *s > TOL) {
            return Err(Error::InvalidInput(format!("the outline it starts from crosses {label}, which has to be all to one side of it")));
        }
        // Long enough to get past it from anywhere on the profile. If it doesn't, what's left of the far end says so.
        let mut far: f64 = 0.0;
        for p in inside.iter().chain(outline) {
            for t in ray_surface(surface, *p, self.dir, MAX_COORD) {
                far = far.max(t);
            }
        }
        if far <= MIN_FEATURE {
            return Err(Error::InvalidInput(format!("it never meets {label} in that direction: \"opposite\" goes the other way")));
        }
        Ok((before, far))
    }

    /// Up to where a part begins, from outside it, or ends, from inside: a long tool cut with the part itself. This is for a
    /// free-form surface, which can't be extended, so the whole outline has to meet the part, and with `asked`, that face.
    /// `leaving` is whether it's to end where it comes out of the part, and not where it goes in, if that matters.
    fn to_part(&self, profile: &Profile, body: &Body, asked: Option<usize>, leaving: Option<bool>, label: &str) -> Result<Vec<Body>> {
        if body.sheet {
            return Err(Error::Unsupported(format!("{label} is on a free-form surface of a sheet, and an extrude can only end on a solid's")));
        }
        // From just ahead of the sketch, which can lie on the part.
        let (inside, _) = samples_of(profile, self)?;
        let index = Index::new(body);
        let within: Vec<BodyLoc> = inside.iter().map(|p| index.locate_in_body(*p + self.dir * (10.0 * TOL))).collect();
        let starts_within = within.iter().all(|w| *w == BodyLoc::Inside);
        if !starts_within && !within.iter().all(|w| *w == BodyLoc::Outside) {
            return Err(Error::InvalidInput(format!("the outline it starts from is partly inside the part {label} is on: up to a free-form surface, it has to be all inside or all outside")));
        }
        // It would end at the wrong side of the part otherwise: a cut that starts clear of it would cut nothing.
        if leaving.is_some_and(|leaving| leaving != starts_within) {
            let (starts, ends) = if starts_within { ("inside", "goes back in") } else { ("outside", "comes out") };
            return Err(Error::Unsupported(format!("it starts {starts} the part {label} is on, and an extrude can't go up to where it {ends} on a free-form surface: start it on the part, or give it a length")));
        }
        let bounds = body.aabb();
        let reach = inside.iter().map(|p| p.dist(bounds.center())).fold(0.0, f64::max) + bounds.diagonal() + 1.0;
        let (near_slot, far_slot) = self.slots();
        let mut tool = extrude(profile, &self.frame, self.sign * reach, self.tag)?;
        for f in &mut tool.faces {
            if f.tag.slot == far_slot {
                f.tag.slot = FAR_END;
            }
        }
        let mut limit = body.clone();
        if let Some(f) = asked {
            limit.faces[f].tag = FaceTag { feature: self.tag, slot: ASKED_FOR };
        }
        let cut = if starts_within { intersect(&tool, &limit) } else { subtract(&tool, &limit) };
        let cut = cut.map_err(|e| Error::InvalidInput(format!("it couldn't end on {label}: {e}")))?;
        let mut out = Vec::new();
        for mut piece in cut.solids() {
            if !piece.faces.iter().any(|f| f.tag == FaceTag { feature: self.tag, slot: near_slot }) {
                continue;
            }
            if piece.faces.iter().any(|f| f.tag == FaceTag { feature: self.tag, slot: FAR_END }) {
                return Err(Error::InvalidInput(format!("part of the sketch never meets the part {label} is on: a free-form surface isn't extended past its edges")));
            }
            for f in &mut piece.faces {
                let of_part = f.tag.feature != self.tag;
                if of_part && asked.is_some() {
                    return Err(Error::InvalidInput(format!("part of the sketch meets another face before {label}: a free-form surface isn't extended past its edges, but up_to_next follows them all")));
                }
                if of_part || f.tag.slot == ASKED_FOR {
                    f.tag = FaceTag { feature: self.tag, slot: far_slot };
                }
            }
            out.push(piece);
        }
        if out.is_empty() {
            return Err(Error::InvalidInput(format!("it never meets {label} in that direction")));
        }
        Ok(out)
    }

    /// Up to a surface, extended as far as it needs to go.
    fn to_surface(&self, profile: &Profile, surface: &Surface, label: &str) -> Result<Vec<Body>> {
        if let Surface::Plane(plane) = surface {
            if plane.z.dot(self.dir).abs() > 1.0 - 1e-12 {
                return self.flat(profile, (plane.origin - self.frame.origin).dot(self.dir), label);
            }
        }
        let (inside, outline) = samples_of(profile, self)?;
        let (before, far) = self.crossings(surface, label, &inside, &outline)?;
        let (near_slot, far_slot) = self.slots();
        let mut tool = extrude(profile, &self.frame, self.sign * (far * 1.05 + 1.0), self.tag)?;
        for f in &mut tool.faces {
            if f.tag.slot == far_slot {
                f.tag.slot = FAR_END;
            }
        }
        self.end_on(&tool, near_slot, far_slot, surface, label, before)
    }

    /// Cuts a tool that goes past a surface off at it: the pieces that start at `near_slot`, their new end tagged `far_slot`.
    /// Its own far end is tagged `FAR_END`, and has to go.
    fn end_on(&self, tool: &Body, near_slot: u32, far_slot: u32, surface: &Surface, label: &str, before: bool) -> Result<Vec<Body>> {
        let mut limit = self.solid_of(surface, tool, label, before)?;
        for f in &mut limit.faces {
            f.tag = FaceTag { feature: self.tag, slot: far_slot };
        }
        // A plane's solid is what's on the sketch's side of it, and a curved one's is what's inside it.
        let keep_within = before || matches!(surface, Surface::Plane(_));
        let cut = if keep_within { intersect(tool, &limit) } else { subtract(tool, &limit) };
        let cut = cut.map_err(|e| Error::InvalidInput(format!("it couldn't end on {label}: {e}")))?;
        let mut out = Vec::new();
        for piece in cut.solids() {
            // A piece away from the sketch is beyond the surface.
            if !piece.faces.iter().any(|f| f.tag.slot == near_slot) {
                continue;
            }
            if piece.faces.iter().any(|f| f.tag.slot == FAR_END) {
                return Err(Error::InvalidInput(format!("part of the sketch never meets {label}, even extended: it goes past it")));
            }
            out.push(piece);
        }
        if out.is_empty() {
            return Err(Error::InvalidInput(format!("it never meets {label} in that direction")));
        }
        Ok(out)
    }

    /// A solid whose surface is this one, all around the tool.
    fn solid_of(&self, surface: &Surface, tool: &Body, label: &str, before: bool) -> Result<Body> {
        let bounds = tool.aabb();
        let span = |axis: Vec3, origin: Vec3| -> (f64, f64) {
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for x in [bounds.min.x, bounds.max.x] {
                for y in [bounds.min.y, bounds.max.y] {
                    for z in [bounds.min.z, bounds.max.z] {
                        let h = (v3(x, y, z) - origin).dot(axis);
                        lo = lo.min(h);
                        hi = hi.max(h);
                    }
                }
            }
            (lo, hi)
        };
        match surface {
            Surface::Plane(plane) => {
                // A box on the sketch's side of the plane.
                let up = if before { -plane.z } else { plane.z };
                let center = bounds.center();
                let on = center - plane.z * (center - plane.origin).dot(plane.z);
                let size = bounds.diagonal() * 2.0 + (center - on).norm() * 2.0 + 1.0;
                let base = Frame::from_z(on, up);
                let corner = Frame { origin: on - base.x * size - base.y * size, ..base };
                box_solid(&corner, size * 2.0, size * 2.0, size, self.tag)
            }
            Surface::Cylinder { frame, radius } => {
                let (lo, hi) = span(frame.z, frame.origin);
                let margin = (hi - lo) * 0.1 + 1.0;
                cylinder(&Frame { origin: frame.origin + frame.z * (lo - margin), ..*frame }, *radius, hi - lo + 2.0 * margin, self.tag)
            }
            Surface::Sphere { frame, radius } => sphere(frame, *radius, self.tag),
            Surface::Torus { frame, major, minor } => torus(frame, *major, *minor, self.tag),
            Surface::Cone { frame, radius, half_angle } => {
                let slope = half_angle.tan();
                let tip = -radius / slope;
                let (lo, hi) = span(frame.z, frame.origin);
                let margin = (hi - lo) * 0.1 + 1.0;
                let top = hi + margin;
                let bottom = (lo - margin).max(tip + (top - tip) * 1e-3);
                if lo <= tip {
                    return Err(Error::InvalidInput(format!("the extrude reaches past the tip of the cone {label} is on")));
                }
                let base = Frame { origin: frame.origin + frame.z * bottom, ..*frame };
                cone_frustum(&base, radius + bottom * slope, radius + top * slope, top - bottom, self.tag)
            }
            _ => Err(Error::Unsupported(format!("{label} is on a surface an extrude can't end on"))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_part_gone_isnt_taken_for_the_next_one_in_its_place() {
        // Each is let go before the next is made, which then often lies where it was.
        for k in 1..40 {
            let r = k as f64;
            let part = Arc::new(coreshape::cylinder(&Frame::WORLD, r, 10.0, 1).unwrap());
            for _ in 0..2 {
                let far = furthest(&part, Vec3::ZERO, Vec3::X).unwrap();
                assert!((far - r).abs() < 1e-3 * r, "{far} for {r}");
            }
        }
        assert!(MESHES.with_borrow(|all| all.len()) <= MESHED);
    }
}
