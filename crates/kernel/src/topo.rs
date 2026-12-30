//! The B-rep data model: vertices, edges, faces and shells in plain arrays.
//!
//! There are no next/prev pointers. A loop is an ordered list of coedges, and
//! adjacency is computed when it is needed. Operations build a new `Body`
//! rather than editing one in place, which removes a large class of dangling
//! reference bugs and makes feature history trivial to cache.

use crate::curve::Curve;
use crate::error::{Error, Result};
use crate::hash::HashMap;
use crate::kept::Kept;
use crate::math::*;
use crate::surface::{Chart, Surface};

/// Boxes of points along pieces of traced curves and splines, by the curve's number and the piece's ends. Every body an
/// edge is in is boxed several times in each step, and most edges go through a step unchanged. They take 5 MB at most.
static ALONG: Kept<(u64, u64, u64), Aabb> = Kept::new(16 * 1_792);

/// `Body::face_chart_bounds` of faces it takes long for, by `saved::bounds_sum`. They take 2 MB at most.
static CHART_BOUNDS: Kept<[u64; 2], (Vec2, Vec2)> = Kept::new(16 * 896);

/// One use of an edge by a face loop.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Coedge {
    pub edge: usize,
    /// True when the loop runs from the edge's `v1` to its `v0`.
    pub reversed: bool,
}

impl Coedge {
    pub fn flipped(self) -> Coedge {
        Coedge { edge: self.edge, reversed: !self.reversed }
    }
}

/// An edge is a piece of a curve between two distinct vertices, with `t0 < t1`.
/// It is never a closed loop: a full circle is at least two edges.
#[derive(Clone, Debug)]
pub struct Edge {
    pub curve: Curve,
    pub t0: f64,
    pub t1: f64,
    pub v0: usize,
    pub v1: usize,
}

/// Stable name of a face: the feature that created it and a slot in that
/// feature. Booleans preserve tags, so later features can refer to edges as
/// "between these two named faces" and survive a rebuild.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FaceTag {
    pub feature: u32,
    pub slot: u32,
}

/// One pattern or mirror that copied a face: `index` 1 is its first copy. A face in the original has no
/// step for that feature.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct CopyStep {
    pub feature: u32,
    pub index: u32,
}

/// Where a face came from, for telling apart faces with the same tag. A tag is stable but not unique.
/// This changes no tag and no slot, and geometry never depends on it.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FaceOrigin {
    /// The patterns and mirrors this face was copied by, oldest first.
    pub copies: Vec<CopyStep>,
    /// For a fillet or chamfer, the sorted tags of the faces whose shared edge or corner it replaced. For
    /// a shell's inner wall, the tag of the face it follows, unless that face already has these.
    pub between: Vec<FaceTag>,
    /// The other names of a face that several became, where a Boolean left them side by side on one surface: sorted, and
    /// never its own. Nothing goes by them while a face still has the name itself.
    pub also: Vec<FaceTag>,
}

/// A trimmed piece of a surface.
///
/// `loops[0]` is the outer boundary. Every loop keeps the face on its left when
/// seen from outside the body, so seen from outside the outer loop runs
/// counter-clockwise and holes run clockwise.
#[derive(Clone, Debug)]
pub struct Face {
    pub surface: Surface,
    /// True when the outward normal is opposite to the surface normal.
    pub flipped: bool,
    pub chart: Chart,
    pub loops: Vec<Vec<Coedge>>,
    pub tag: FaceTag,
    pub origin: FaceOrigin,
}

/// A solid: any number of closed shells. Outer shells enclose positive volume
/// and voids enclose negative volume. Or, with `sheet` set, open surfaces: see that field.
#[derive(Clone, Debug, Default)]
pub struct Body {
    pub vertices: Vec<Vec3>,
    pub edges: Vec<Edge>,
    pub faces: Vec<Face>,
    pub shells: Vec<Vec<usize>>,
    /// How far this body's edges may be from their faces. Zero, which means the kernel's own tolerance, unless it came
    /// from a file whose surfaces don't quite meet, where this is the widest gap it was read with.
    pub tolerance: f64,
    /// A sheet: open surfaces and not a solid, with no inside. An edge used by one face is its boundary here, and a defect
    /// anywhere else, so this is declared by what makes a sheet and never worked out from the edges. A solid with a hole in
    /// it must not pass for one. See docs/SHEET_BODIES_DESIGN.md.
    pub sheet: bool,
}

impl Edge {
    pub fn eval_mid(&self) -> Vec3 {
        self.curve.eval((self.t0 + self.t1) / 2.0)
    }

    /// The least any of its points comes to along a direction: how far its lowest point is, for one that points up. Exact for a
    /// line, a circle and an ellipse, and for other curves to rounding once the stretch the lowest point is on is found, by
    /// samples closer together than any of their bends.
    pub fn lowest_along(&self, dir: Vec3) -> f64 {
        let (lo, hi) = (self.t0.min(self.t1), self.t0.max(self.t1));
        let at = |t: f64| self.curve.eval(t).dot(dir);
        let ends = at(lo).min(at(hi));
        // The angle where a turning curve is lowest, if the edge gets there.
        let turning = |center: Vec3, x: f64, y: f64| {
            let lowest = y.atan2(x) + crate::math::PI;
            match lo + (lowest - lo).rem_euclid(crate::math::TAU) <= hi {
                true => center.dot(dir) - x.hypot(y),
                false => ends,
            }
        };
        let stops: Vec<f64> = match &self.curve {
            Curve::Line { .. } => return ends,
            Curve::Circle { frame, radius } => return turning(frame.origin, radius * frame.x.dot(dir), radius * frame.y.dot(dir)).min(ends),
            Curve::Ellipse { frame, major, minor } => return turning(frame.origin, major * frame.x.dot(dir), minor * frame.y.dot(dir)).min(ends),
            // Each piece between samples is a cubic, and the samples are close together where it bends.
            Curve::Sampled(_) => (lo.floor() as i64 + 1..hi.ceil() as i64).map(|k| k as f64).collect(),
            Curve::Spline(s) => s.breaks_between(lo, hi),
        };
        let pieces = match &self.curve {
            Curve::Spline(s) => 4 * s.degree(),
            _ => 2,
        };
        let stops: Vec<f64> = std::iter::once(lo).chain(stops).chain([hi]).collect();
        let mut samples = vec![(lo, at(lo))];
        for w in stops.windows(2) {
            samples.extend((1..=pieces).map(|k| w[0] + (w[1] - w[0]) * k as f64 / pieces as f64).map(|t| (t, at(t))));
        }
        let mut best = ends;
        for i in 0..samples.len() {
            let (before, after) = (i.saturating_sub(1), (i + 1).min(samples.len() - 1));
            let here = samples[i].1;
            best = best.min(here);
            if here > samples[before].1 || here > samples[after].1 {
                continue;
            }
            // Between its neighbours there's one lowest place, closed in on by thirds.
            let (mut a, mut b) = (samples[before].0, samples[after].0);
            for _ in 0..80 {
                let third = (b - a) / 3.0;
                if third <= 1e-9 * (hi - lo) {
                    break;
                }
                if at(a + third) <= at(b - third) {
                    b -= third;
                } else {
                    a += third;
                }
            }
            best = best.min(at((a + b) / 2.0));
        }
        best
    }

    /// How long it is. Exact for a line and an arc, close to that for an ellipse and a spline, and for a curve held as
    /// samples to about 0.0001 mm on a part of everyday size.
    pub fn length(&self) -> f64 {
        let (t0, t1) = (self.t0, self.t1);
        let along = |breaks: &[f64], rule: &[(f64, f64)]| -> f64 {
            breaks
                .windows(2)
                .map(|w| {
                    let (mid, half) = ((w[0] + w[1]) / 2.0, (w[1] - w[0]) / 2.0);
                    rule.iter().map(|(x, weight)| self.curve.derivative(mid + half * x).norm() * weight).sum::<f64>() * half
                })
                .sum()
        };
        match &self.curve {
            Curve::Line { .. } => (t1 - t0).abs(),
            Curve::Circle { radius, .. } => radius * (t1 - t0).abs(),
            Curve::Ellipse { .. } => {
                let n = ((t1 - t0).abs() / (PI / 12.0)).ceil().max(1.0) as usize;
                let breaks: Vec<f64> = (0..=n).map(|i| t0 + (t1 - t0) * i as f64 / n as f64).collect();
                along(&breaks, gauss_24()).abs()
            }
            Curve::Spline(s) => {
                let mut breaks = vec![t0];
                breaks.extend(s.breaks_between(t0, t1));
                breaks.push(t1);
                // A fitted one can have a thousand short pieces, for which a few points each do.
                if breaks.len() > 64 {
                    along(&breaks, &gauss_legendre(5)).abs()
                } else {
                    along(&breaks, gauss_24()).abs()
                }
            }
            Curve::Sampled(c) => {
                // From one sample to the next as an arc that turns as far as the curve does. The samples lie close enough
                // that what's left goes with the fifth power of how far apart they are.
                let mut places = vec![(self.curve.eval(t0), self.curve.derivative(t0).normalized())];
                let mut k = (t0 + 1e-9).floor() + 1.0;
                while k < t1 - 1e-9 {
                    places.push((c.points[k as usize], c.tangents[k as usize]));
                    k += 1.0;
                }
                places.push((self.curve.eval(t1), self.curve.derivative(t1).normalized()));
                places
                    .windows(2)
                    .map(|w| {
                        let half = (w[0].1 - w[1].1).norm() / 2.0;
                        let chord = w[0].0.dist(w[1].0);
                        if half > 1e-6 && half < 1.0 { chord * half.asin() / half } else { chord }
                    })
                    .sum()
            }
        }
    }

    /// Conservative bounding box.
    pub fn aabb(&self, vertices: &[Vec3]) -> Aabb {
        let mut b = Aabb::EMPTY;
        b.add(vertices[self.v0]);
        b.add(vertices[self.v1]);
        match &self.curve {
            Curve::Line { .. } => return b,
            // A circle or an ellipse reaches its extremes along each axis where it can be worked out, so its box is
            // exact, which matters as boxes are made for every edge whenever a body is indexed.
            Curve::Circle { frame, radius } => {
                b.union(&conic_box(frame, *radius, *radius, self.t0, self.t1));
                return b;
            }
            Curve::Ellipse { frame, major, minor } => {
                b.union(&conic_box(frame, *major, *minor, self.t0, self.t1));
                return b;
            }
            _ => {}
        }
        let n = 32;
        let dt = (self.t1 - self.t0) / n as f64;
        let key = self.curve.id().map(|id| (id, self.t0.to_bits(), self.t1.to_bits()));
        let along = key.and_then(|k| ALONG.get(&k)).unwrap_or_else(|| {
            let mut along = Aabb::EMPTY;
            for i in 0..=n {
                along.add(self.curve.eval(self.t0 + dt * i as f64));
            }
            if let Some(k) = key {
                ALONG.put(k, along);
            }
            along
        });
        b.union(&along);
        b.inflated(self.curve.speed_bound() * dt / 2.0)
    }
}

/// The box of `origin + x a cos t + y b sin t` for `t` from `t0` to `t1`: its ends, and along each axis, wherever
/// between them it turns, where `a cos t + b sin t` along that axis is at its most or least. A little room for
/// rounding.
pub(crate) fn conic_box(frame: &Frame, a: f64, b: f64, t0: f64, t1: f64) -> Aabb {
    let mut lo = [0.0f64; 3];
    let mut hi = [0.0f64; 3];
    let (x, y) = ([frame.x.x, frame.x.y, frame.x.z], [frame.y.x, frame.y.y, frame.y.z]);
    for i in 0..3 {
        let (p, q) = (a * x[i], b * y[i]);
        let f = |t: f64| p * t.cos() + q * t.sin();
        let (mut low, mut high) = (f(t0).min(f(t1)), f(t0).max(f(t1)));
        // `p cos t + q sin t` is at its most at atan2(q, p), and its least half a turn on.
        let peak = q.atan2(p);
        let amplitude = p.hypotenuse(q);
        let first = ((t0 - peak) / std::f64::consts::PI).ceil() as i64;
        let last = ((t1 - peak) / std::f64::consts::PI).floor() as i64;
        for k in first..=last.min(first + 4) {
            if k.rem_euclid(2) == 0 {
                high = high.max(amplitude);
            } else {
                low = low.min(-amplitude);
            }
        }
        lo[i] = low;
        hi[i] = high;
    }
    let room = 1e-12 * (a.abs() + b.abs()) + 1e-12 * frame.origin.norm();
    Aabb {
        min: frame.origin + Vec3 { x: lo[0], y: lo[1], z: lo[2] } - Vec3::splat(room),
        max: frame.origin + Vec3 { x: hi[0], y: hi[1], z: hi[2] } + Vec3::splat(room),
    }
}

impl Face {
    /// Outward normal at a point on the face.
    pub fn outward_normal(&self, p: Vec3) -> Vec3 {
        let n = self.surface.normal(p);
        if self.flipped {
            -n
        } else {
            n
        }
    }
}

impl Body {
    pub fn add_vertex(&mut self, p: Vec3) -> usize {
        self.vertices.push(p);
        self.vertices.len() - 1
    }

    /// Adds an edge running from vertex `a` at parameter `ta` to vertex `b` at
    /// parameter `tb`, and returns the coedge pointing from `a` to `b`.
    pub fn add_edge(&mut self, curve: Curve, ta: f64, tb: f64, a: usize, b: usize) -> Coedge {
        let reversed = ta > tb;
        let (t0, t1, v0, v1) = if reversed { (tb, ta, b, a) } else { (ta, tb, a, b) };
        self.edges.push(Edge { curve, t0, t1, v0, v1 });
        Coedge { edge: self.edges.len() - 1, reversed }
    }

    pub fn start_vertex(&self, c: Coedge) -> usize {
        let e = &self.edges[c.edge];
        if c.reversed {
            e.v1
        } else {
            e.v0
        }
    }

    pub fn end_vertex(&self, c: Coedge) -> usize {
        let e = &self.edges[c.edge];
        if c.reversed {
            e.v0
        } else {
            e.v1
        }
    }

    /// Evaluates a coedge at `s` in `[0, 1]`, measured along the loop direction.
    pub fn coedge_point(&self, c: Coedge, s: f64) -> Vec3 {
        let e = &self.edges[c.edge];
        let s = if c.reversed { 1.0 - s } else { s };
        e.curve.eval(e.t0 + (e.t1 - e.t0) * s)
    }

    /// Fits a chart to a face's loops.
    pub fn fit_face_chart(&self, surface: &Surface, flipped: bool, loops: &[Vec<Coedge>]) -> Chart {
        let mut points = Vec::new();
        for l in loops {
            for &c in l {
                for i in 0..=8 {
                    points.push(self.coedge_point(c, i as f64 / 8.0));
                }
            }
        }
        let mut chart = surface.fit_chart(&points);
        if let Surface::Sphere { frame, .. } = surface {
            // A patch's boundary can be a whole great circle, which does not say
            // which side the patch is on. The loop direction does: the vector
            // area of the loops points at the middle of the patch.
            let mut area = Vec3::ZERO;
            for l in loops {
                let mut chain = Vec::new();
                for &c in l {
                    for i in 0..16 {
                        chain.push(self.coedge_point(c, i as f64 / 16.0) - frame.origin);
                    }
                }
                for i in 0..chain.len() {
                    area += chain[i].cross(chain[(i + 1) % chain.len()]) * 0.5;
                }
            }
            let centre = if flipped { -area } else { area };
            if centre.norm() > 1e-12 {
                let z = centre.normalized();
                chart.frame = Frame::new(frame.origin, z, z.any_perpendicular());
            }
        }
        chart
    }

    /// Adds a face and fits its chart to its boundary.
    pub fn add_face(&mut self, surface: Surface, flipped: bool, loops: Vec<Vec<Coedge>>, tag: FaceTag) -> usize {
        let chart = self.fit_face_chart(&surface, flipped, &loops);
        self.faces.push(Face { surface, flipped, chart, loops, tag, origin: FaceOrigin::default() });
        self.faces.len() - 1
    }

    /// For each edge, the faces using it, as `(face, loop, index, reversed)`.
    pub fn edge_uses(&self) -> Vec<Vec<(usize, usize, usize, bool)>> {
        let mut uses = vec![Vec::new(); self.edges.len()];
        for (f, face) in self.faces.iter().enumerate() {
            for (l, lp) in face.loops.iter().enumerate() {
                for (i, c) in lp.iter().enumerate() {
                    uses[c.edge].push((f, l, i, c.reversed));
                }
            }
        }
        uses
    }

    /// The edges only one face uses: a sheet's boundary. A valid solid has none.
    pub fn boundary_edges(&self) -> Vec<usize> {
        self.edge_uses().iter().enumerate().filter(|(_, uses)| uses.len() == 1).map(|(e, _)| e).collect()
    }

    /// Refuses a sheet, for what only works on a solid.
    pub fn needs_solid(&self, what: &str) -> Result<()> {
        if self.sheet {
            return Err(Error::InvalidInput(format!(
                "{what} needs a solid, and this is a sheet, an open surface with no inside. A sheet can be cut with a trim, thickened into a solid, or sewn into one if it closes"
            )));
        }
        Ok(())
    }

    /// Groups faces into shells by edge connectivity.
    /// Several bodies held as one, each keeping its own shells, with nothing done about where they touch or overlap. It's
    /// for showing, measuring and exporting them together. Faces and edges keep their order, body by body.
    pub fn side_by_side(parts: &[&Body]) -> Body {
        let mut out = Body::default();
        for part in parts {
            crate::breaking::look();
            let (vertices, edges, faces) = (out.vertices.len(), out.edges.len(), out.faces.len());
            out.vertices.extend_from_slice(&part.vertices);
            out.edges.extend(part.edges.iter().map(|e| Edge { curve: e.curve.clone(), t0: e.t0, t1: e.t1, v0: e.v0 + vertices, v1: e.v1 + vertices }));
            out.faces.extend(part.faces.iter().map(|f| {
                let mut face = f.clone();
                for c in face.loops.iter_mut().flatten() {
                    c.edge += edges;
                }
                face
            }));
            out.shells.extend(part.shells.iter().map(|s| s.iter().map(|f| f + faces).collect::<Vec<usize>>()));
            out.tolerance = out.tolerance.max(part.tolerance);
            out.sheet |= part.sheet;
        }
        out
    }

    /// How many connected solids this is. A void isn't one.
    pub fn solid_count(&self) -> usize {
        let mut with_shells;
        let body = if self.shells.is_empty() {
            with_shells = self.clone();
            with_shells.compute_shells();
            &with_shells
        } else {
            self
        };
        // One closed shell faces out, as there's nothing round it for it to be a hollow in.
        if body.shells.len() == 1 {
            return 1;
        }
        (0..body.shells.len()).filter(|&s| body.sheet || crate::mass::shell_facing(body, s) >= 0.0).count()
    }

    /// This body as connected solids, each with the voids inside it, in the order of their first faces. A body of one
    /// solid comes back as a plain copy, with its faces in the same order.
    pub fn solids(&self) -> Vec<Body> {
        let mut with_shells;
        let body = if self.shells.is_empty() {
            with_shells = self.clone();
            with_shells.compute_shells();
            &with_shells
        } else {
            self
        };
        // A single shell is one solid whichever way it faces, and telling which way can take a while.
        if body.shells.len() < 2 {
            return vec![body.clone()];
        }
        // A sheet has no voids: each of its shells is a piece of its own, and its facing isn't worked out.
        let outers: Vec<usize> = (0..body.shells.len()).filter(|&s| body.sheet || crate::mass::shell_facing(body, s) >= 0.0).collect();
        if outers.len() < 2 {
            return vec![body.clone()];
        }
        let extract = |shells: &[usize]| -> Body {
            let mut faces: Vec<usize> = shells.iter().flat_map(|&s| body.shells[s].iter().copied()).collect();
            faces.sort_unstable();
            let mut out = Body { tolerance: body.tolerance, sheet: body.sheet, ..Body::default() };
            let (mut vertices, mut edges) = (std::collections::HashMap::new(), std::collections::HashMap::new());
            for &f in &faces {
                let mut face = body.faces[f].clone();
                for c in face.loops.iter_mut().flatten() {
                    let id = *edges.entry(c.edge).or_insert_with(|| {
                        let e = &body.edges[c.edge];
                        let mut place = |v: usize, out: &mut Body| {
                            *vertices.entry(v).or_insert_with(|| {
                                out.vertices.push(body.vertices[v]);
                                out.vertices.len() - 1
                            })
                        };
                        let (v0, v1) = (place(e.v0, &mut out), place(e.v1, &mut out));
                        out.edges.push(Edge { curve: e.curve.clone(), t0: e.t0, t1: e.t1, v0, v1 });
                        out.edges.len() - 1
                    });
                    c.edge = id;
                }
                out.faces.push(face);
            }
            out.compute_shells();
            out
        };
        // A void belongs to the smallest solid around it, which is what's inside a hollow's hollow.
        let plain: Vec<Body> = outers.iter().map(|&s| extract(&[s])).collect();
        let mut belonging: Vec<Vec<usize>> = outers.iter().map(|&s| vec![s]).collect();
        let by_size = {
            let mut order: Vec<usize> = (0..outers.len()).collect();
            // With no void to give to any of them, their sizes aren't wanted.
            if outers.len() < body.shells.len() {
                let sizes: Vec<f64> = outers.iter().map(|&s| crate::mass::shell_size(body, s)).collect();
                order.sort_by(|&a, &b| sizes[a].total_cmp(&sizes[b]));
            }
            order
        };
        for v in (0..body.shells.len()).filter(|s| !outers.contains(s)) {
            let Some(&face) = body.shells[v].first() else { continue };
            let point = body.face_aabb(face).center();
            let on = body.faces[face].surface.project(point);
            let holder = by_size.iter().find(|&&k| {
                plain[k].aabb().contains(on) && matches!(crate::boolean::classify::Index::new(&plain[k]).locate_in_body(on), crate::boolean::classify::BodyLoc::Inside)
            });
            // Nothing around it can only be a body that was wrong to begin with. It stays with the first, as it was.
            belonging[holder.copied().unwrap_or(0)].push(v);
        }
        belonging.iter().map(|shells| extract(shells)).collect()
    }

    pub fn compute_shells(&mut self) {
        let uses = self.edge_uses();
        let mut seen = vec![false; self.faces.len()];
        let mut shells = Vec::new();
        for start in 0..self.faces.len() {
            if seen[start] {
                continue;
            }
            seen[start] = true;
            let mut stack = vec![start];
            let mut shell = Vec::new();
            while let Some(f) = stack.pop() {
                shell.push(f);
                for lp in &self.faces[f].loops {
                    for c in lp {
                        for u in &uses[c.edge] {
                            if !seen[u.0] {
                                seen[u.0] = true;
                                stack.push(u.0);
                            }
                        }
                    }
                }
            }
            shell.sort_unstable();
            shells.push(shell);
        }
        self.shells = shells;
    }

    /// Number of points where the body touches itself: places a Boolean separated into
    /// duplicate vertices because more than one fan of faces met there. A body with any
    /// is valid and manifold as a model, but it would be a zero-thickness contact as a
    /// physical part, so callers may want to warn about it.
    pub fn contact_vertices(&self) -> usize {
        let mut seen: crate::hash::HashMap<[u64; 3], usize> = crate::hash::HashMap::default();
        for p in &self.vertices {
            *seen.entry([p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]).or_insert(0) += 1;
        }
        seen.values().filter(|&&n| n > 1).count()
    }

    /// The body's reflection across a plane. A reflection turns loops the other way round, so each
    /// face's loops are reversed to keep material on the same side of them.
    pub fn mirrored(&self, m: &crate::math::Mirror) -> Body {
        let mut out = Body { vertices: self.vertices.iter().map(|p| m.of_point(*p)).collect(), tolerance: self.tolerance, sheet: self.sheet, ..Body::default() };
        out.edges = self
            .edges
            .iter()
            .map(|e| Edge { curve: e.curve.mirrored(m), t0: e.t0, t1: e.t1, v0: e.v0, v1: e.v1 })
            .collect();
        for f in &self.faces {
            let loops: Vec<Vec<Coedge>> = f
                .loops
                .iter()
                .map(|lp| lp.iter().rev().map(|c| Coedge { edge: c.edge, reversed: !c.reversed }).collect())
                .collect();
            let i = out.add_face(f.surface.mirrored(m), f.flipped, loops, f.tag);
            out.faces[i].origin = f.origin.clone();
        }
        out.shells = self.shells.clone();
        out
    }

    /// Separates pinches: a vertex where two fans of faces meet at a point, and nothing else joins them, becomes a vertex for
    /// each fan, all at the same place, as a Boolean leaves them. Gives where each was. A file can have a hole's rim
    /// touching a face's outline at a point, say, sharing a vertex that this kernel needs as two.
    pub fn split_pinches(&mut self) -> Vec<Vec3> {
        // Node 2e is edge e's v0 end, and 2e + 1 its v1 end. Each pair of coedges meeting at a corner of a loop joins the
        // ends they meet at, and an edge's end is the same node for both faces using it, so the fans come out as the groups.
        fn find(p: &mut [usize], x: usize) -> usize {
            let mut r = x;
            while p[r] != r {
                p[r] = p[p[r]];
                r = p[r];
            }
            r
        }
        let mut parent: Vec<usize> = (0..self.edges.len() * 2).collect();
        for f in &self.faces {
            for lp in &f.loops {
                for k in 0..lp.len() {
                    let (a, b) = (lp[k], lp[(k + 1) % lp.len()]);
                    // Where a ends and b starts.
                    let n1 = a.edge * 2 + usize::from(!a.reversed);
                    let n2 = b.edge * 2 + usize::from(b.reversed);
                    let (r1, r2) = (find(&mut parent, n1), find(&mut parent, n2));
                    if r1 != r2 {
                        parent[r1] = r2;
                    }
                }
            }
        }
        // The first fan found at a vertex keeps it, and each further one gets a vertex of its own.
        let mut owner: HashMap<usize, usize> = HashMap::default();
        let mut fan_vertex: HashMap<usize, usize> = HashMap::default();
        let mut split = Vec::new();
        for e in 0..self.edges.len() {
            for end in 0..2 {
                let root = find(&mut parent, e * 2 + end);
                let v = if end == 0 { self.edges[e].v0 } else { self.edges[e].v1 };
                let now = match fan_vertex.get(&root) {
                    Some(&w) => w,
                    None => {
                        let w = match owner.get(&v) {
                            None => {
                                owner.insert(v, root);
                                v
                            }
                            Some(_) => {
                                if !split.iter().any(|p: &Vec3| *p == self.vertices[v]) {
                                    split.push(self.vertices[v]);
                                }
                                self.add_vertex(self.vertices[v])
                            }
                        };
                        fan_vertex.insert(root, w);
                        w
                    }
                };
                if end == 0 {
                    self.edges[e].v0 = now;
                } else {
                    self.edges[e].v1 = now;
                }
            }
        }
        split
    }

    /// Records that every face here is copy `index` made by `feature`.
    pub fn mark_copy(&mut self, feature: u32, index: u32) {
        for f in &mut self.faces {
            f.origin.copies.push(CopyStep { feature, index });
        }
    }

    /// The body scaled by `k` about `c`, the same in every direction, so that each face keeps its kind of surface and each
    /// edge its kind of curve. Refused for a `k` that isn't above 0, that takes the body beyond the coordinates this kernel
    /// works within, or that shrinks an edge to nearly nothing.
    pub fn scaled(&self, c: Vec3, k: f64) -> Result<Body> {
        if !(k > 0.0 && k <= 1e6 && k >= 1e-6) {
            return Err(Error::InvalidInput(format!("a scale has to be a number above 0, from 1e-6 to 1e6, and {k} isn't")));
        }
        let mut out = self.clone();
        for p in &mut out.vertices {
            *p = c + (*p - c) * k;
            if !(p.x.abs().max(p.y.abs()).max(p.z.abs()) <= MAX_COORD) {
                return Err(Error::InvalidInput(format!("scaled by {k}, the body reaches beyond the {MAX_COORD} mm this kernel works within")));
            }
        }
        for (e, edge) in out.edges.iter_mut().enumerate() {
            // Far enough from nothing that tolerances still tell its ends apart.
            let (a, m, b) = (self.edges[e].curve.eval(edge.t0), self.edges[e].eval_mid(), self.edges[e].curve.eval(edge.t1));
            let size = (a.dist(m) + m.dist(b)) * k;
            if size < MIN_FEATURE {
                return Err(Error::InvalidInput(format!(
                    "scaled by {k}, the edge through ({:.6}, {:.6}, {:.6}) would be {size:.3e} long, too small for this kernel's tolerance of {TOL}",
                    m.x, m.y, m.z
                )));
            }
            if matches!(edge.curve, Curve::Line { .. }) {
                edge.t0 *= k;
                edge.t1 *= k;
            }
            edge.curve = edge.curve.scaled(c, k)?;
        }
        for f in &mut out.faces {
            f.surface = f.surface.scaled(c, k)?;
            f.chart.frame.origin = c + (f.chart.frame.origin - c) * k;
        }
        out.tolerance *= k;
        Ok(out)
    }

    /// Rigidly transforms the body.
    pub fn transformed(&self, t: &Frame) -> Body {
        crate::breaking::look();
        let mut out = self.clone();
        for p in &mut out.vertices {
            *p = t.to_world(*p);
        }
        for e in &mut out.edges {
            e.curve = e.curve.transformed(t);
        }
        for f in &mut out.faces {
            f.surface = f.surface.transformed(t);
            f.chart.frame = t.compose(&f.chart.frame);
        }
        out
    }

    /// Conservative bounding box of one face.
    pub fn face_aabb(&self, f: usize) -> Aabb {
        self.face_aabb_from(f, |e| self.edges[e].aabb(&self.vertices))
    }

    /// `face_aabb`, from boxes of every edge already made, as an index makes them once for all the faces.
    pub fn face_aabb_with(&self, f: usize, edge_boxes: &[Aabb]) -> Aabb {
        self.face_aabb_from(f, |e| edge_boxes[e])
    }

    fn face_aabb_from(&self, f: usize, edge_box: impl Fn(usize) -> Aabb) -> Aabb {
        let face = &self.faces[f];
        let mut b = Aabb::EMPTY;
        for lp in &face.loops {
            for c in lp {
                b.union(&edge_box(c.edge));
            }
        }
        // A ruled surface reaches its extremes on the boundary. Spheres and tori
        // can bulge past it, so bound the interior through the chart: 3D distance
        // never exceeds chart distance.
        if matches!(face.surface, Surface::Sphere { .. } | Surface::Torus { .. } | Surface::Revolved { .. }) {
            let (lo, hi) = self.face_chart_bounds(f);
            let n = 8;
            let (dx, dy) = ((hi.x - lo.x) / n as f64, (hi.y - lo.y) / n as f64);
            for i in 0..=n {
                for j in 0..=n {
                    let uv = v2(lo.x + dx * i as f64, lo.y + dy * j as f64);
                    b.add(face.surface.from_chart(&face.chart, uv));
                }
            }
            b = b.inflated(dx.hypotenuse(dy) / 2.0);
        }
        // A free-form face can bulge past its edges as well. Its control points bound it, over the part of the
        // surface its boundary reaches, with room for what points along that boundary can miss.
        if let Surface::Free { frame, patch } = &face.surface {
            let (lo, hi) = self.face_chart_bounds(f);
            let (a, c) = patch.parameters_at(lo);
            let (e, g) = patch.parameters_at(hi);
            let (du, dv) = ((e - a) / 16.0, (g - c) / 16.0);
            let (low, high) = patch.bounds_over((a - du, e + du), (c - dv, g + dv));
            for x in [low.x, high.x] {
                for y in [low.y, high.y] {
                    for z in [low.z, high.z] {
                        b.add(frame.to_world(v3(x, y, z)));
                    }
                }
            }
        }
        b
    }

    /// Bounds of the face boundary in its chart.
    pub fn face_chart_bounds(&self, f: usize) -> (Vec2, Vec2) {
        let face = &self.faces[f];
        // Placing a point on these takes a search.
        let key = matches!(face.surface, Surface::Free { .. } | Surface::Revolved { .. }).then(|| crate::saved::bounds_sum(self, f));
        if let Some(found) = key.and_then(|k| CHART_BOUNDS.get(&k)) {
            return found;
        }
        let (mut lo, mut hi) = (v2(f64::INFINITY, f64::INFINITY), v2(f64::NEG_INFINITY, f64::NEG_INFINITY));
        for lp in &face.loops {
            for &c in lp {
                for i in 0..=16 {
                    let uv = face.surface.to_chart(&face.chart, self.coedge_point(c, i as f64 / 16.0));
                    lo = v2(lo.x.min(uv.x), lo.y.min(uv.y));
                    hi = v2(hi.x.max(uv.x), hi.y.max(uv.y));
                }
            }
        }
        if let Some(k) = key {
            CHART_BOUNDS.put(k, (lo, hi));
        }
        (lo, hi)
    }

    pub fn aabb(&self) -> Aabb {
        let mut b = Aabb::EMPTY;
        for f in 0..self.faces.len() {
            b.union(&self.face_aabb(f));
        }
        b
    }

    /// A box round the body that's quick to make and never smaller than `aabb`, for its size, as tolerances are scaled
    /// by: its edges' boxes, and for a face on a sphere or a torus, which can bulge past its edges, the whole sphere's
    /// or torus's. Other faces that can bulge are bounded as `aabb` bounds them.
    pub fn rough_aabb(&self) -> Aabb {
        let mut b = Aabb::EMPTY;
        for e in &self.edges {
            b.union(&e.aabb(&self.vertices));
        }
        for p in &self.vertices {
            b.add(*p);
        }
        for (f, face) in self.faces.iter().enumerate() {
            match &face.surface {
                Surface::Sphere { frame, radius } => b.union(&Aabb { min: frame.origin - Vec3::splat(*radius), max: frame.origin + Vec3::splat(*radius) }),
                Surface::Torus { frame, major, minor } => {
                    // Its tube's middle circle, widened by the tube.
                    let mut ring = conic_box(frame, *major, *major, 0.0, std::f64::consts::TAU);
                    ring = ring.inflated(minor.abs());
                    b.union(&ring);
                }
                Surface::Revolved { .. } | Surface::Free { .. } => b.union(&self.face_aabb(f)),
                _ => {}
            }
        }
        b
    }

    /// The diagonal of `rough_aabb`, at least 1: a size for scaling tolerances by.
    pub fn rough_size(&self) -> f64 {
        self.rough_aabb().diagonal().max(1.0)
    }
}
