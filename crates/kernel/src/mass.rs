//! Volume and area computed from the B-rep itself, not from a mesh.
//!
//! The divergence theorem turns volume into a flux over the faces. On a face,
//! Green's theorem in the chart then turns the area integral into an integral
//! around the boundary, whose integrand is itself a 1D integral. Everything is
//! smooth on each piece, so Gauss-Legendre reaches near machine precision. Exact
//! geometry gives exact-grade numbers here, which lets tests compare against
//! closed-form answers with tight tolerances.

use crate::curve::Curve;
use crate::math::*;
use crate::measuring::Measuring;
use crate::patch::{ChartPlace, Patch};
use crate::surface::{Chart, Surface};
use crate::topo::{Body, Coedge, Face};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MassProps {
    pub volume: f64,
    pub area: f64,
    /// An estimate of how far `volume` could be from the true value because of numerical integration, on
    /// a body with spline faces or traced intersection curves. It's the difference between integrating
    /// with two rules, so it's an estimate and not a proof, but tests hold it against known volumes.
    /// Zero on a body with neither, whose volume is good to rounding.
    pub volume_error: f64,
}

fn gauss_12() -> &'static [(f64, f64)] {
    static RULE: std::sync::OnceLock<Vec<(f64, f64)>> = std::sync::OnceLock::new();
    RULE.get_or_init(|| gauss_legendre(12))
}

/// Where to break an edge's parameter range for quadrature. Each piece must be smooth,
/// so a sampled curve breaks at every sample. Its range can start mid-segment once the
/// edge has been split, so the breaks follow the samples rather than the range.
fn quadrature_breaks(curve: &Curve, t0: f64, t1: f64) -> Vec<f64> {
    match curve {
        Curve::Spline(s) => {
            let mut breaks = vec![t0];
            breaks.extend(s.breaks_between(t0, t1));
            breaks.push(t1);
            breaks
        }
        Curve::Sampled(_) => {
            let mut breaks = vec![t0];
            let mut k = t0.floor() + 1.0;
            while k < t1 - 1e-9 {
                if k > t0 + 1e-9 {
                    breaks.push(k);
                }
                k += 1.0;
            }
            breaks.push(t1);
            breaks
        }
        _ => {
            let pieces = match curve {
                Curve::Line { .. } => 2,
                _ => (((t1 - t0) / (PI / 6.0)).ceil() as usize).max(1),
            };
            (0..=pieces).map(|i| t0 + (t1 - t0) * i as f64 / pieces as f64).collect()
        }
    }
}

/// Calls `f(point, tangent-with-weight)` at quadrature nodes along a coedge, in
/// the direction of the loop. The tangent is `dp/dt * weight` with the sign of
/// travel, so summing `g(p) * tangent` integrates `g dp`.
fn for_each_boundary_node(body: &Body, c: Coedge, rule: &[(f64, f64)], f: impl FnMut(Vec3, Vec3)) {
    for_each_boundary_node_on(body, c, rule, None, f)
}

/// The same, stopping too where the edge crosses a knot line or a side of a free-form surface it's on, where what's
/// integrated there isn't smooth.
fn for_each_boundary_node_on(body: &Body, c: Coedge, rule: &[(f64, f64)], on: Option<(&Surface, &Chart)>, mut f: impl FnMut(Vec3, Vec3)) {
    let e = &body.edges[c.edge];
    let sign = if c.reversed { -1.0 } else { 1.0 };
    // Both faces beside an edge use the same nodes. On a traced curve each one costs many surface distances,
    // so it's worth keeping them for the second face. One edge is kept per thread, since faces rarely share more.
    if matches!(e.curve, Curve::Sampled(_)) {
        let nodes = traced_nodes(body, c.edge, e, rule);
        for &(p, d) in nodes.iter() {
            f(p, d * sign);
        }
        return;
    }
    let mut breaks = quadrature_breaks(&e.curve, e.t0, e.t1);
    let few;
    let mut rule = rule;
    let mut short = false;
    if ROUGHLY.with(|r| r.get()) && breaks.len() > ROUGH_PIECES {
        // A fitted edge can have a thousand pieces, joined so smoothly that a few do for all of them.
        breaks = by_turning(&e.curve, &breaks);
        few = gauss_legendre(4);
        rule = &few;
    } else {
        short = breaks.len() > MANY_PIECES && crate::measuring::now() == Measuring::Quick && has_room(body);
        if let Some((surface, chart)) = on {
            breaks_on(&e.curve, surface, chart, &mut breaks);
        }
    }
    for w in breaks.windows(2) {
        let (mid, half) = ((w[0] + w[1]) / 2.0, (w[1] - w[0]) / 2.0);
        let rule = if short && is_nearly_straight(&e.curve, w[0], w[1]) { short_rule(rule) } else { rule };
        for &(x, weight) in rule {
            let t = mid + half * x;
            f(e.curve.eval(t), e.curve.derivative(t) * (weight * half * sign));
        }
    }
}

/// How many knots an edge's curve is stopped at, its ends counted, for `Measuring::Quick` to take fewer points on each piece.
/// A curve fitted along a blend has hundreds, and a drawn one a few.
const MANY_PIECES: usize = 30;

/// Whether a body's volume has room for fewer points. It doesn't on a moved free-form face, where a point is comes with an
/// error of its own that more points even out, nor on a body with nothing integrated numerically, whose volume is said to be
/// good to rounding.
fn has_room(body: &Body) -> bool {
    !body.faces.iter().any(|f| matches!(&f.surface, Surface::Free { patch, .. } if patch.offset() != 0.0)) && is_numeric(body)
}

/// Whether a body has an edge that `Measuring::Quick` may take fewer points on, by its number of pieces alone.
pub(crate) fn has_short_pieces(body: &Body) -> bool {
    let many = |e: &crate::topo::Edge| matches!(e.curve, Curve::Spline(_)) && quadrature_breaks(&e.curve, e.t0, e.t1).len() > MANY_PIECES;
    body.edges.iter().any(many) && has_room(body)
}

/// The rule for a short piece of an edge in many, in place of the one for a piece of any length: 8 points for 24, and 6 for
/// the 12 that say how far off those can be.
fn short_rule(rule: &[(f64, f64)]) -> &'static [(f64, f64)] {
    static RULES: std::sync::OnceLock<[Vec<(f64, f64)>; 2]> = std::sync::OnceLock::new();
    let [fine, coarse] = RULES.get_or_init(|| [gauss_legendre(8), gauss_legendre(6)]);
    if rule.len() == 24 { fine } else { coarse }
}

/// Whether a curve goes on nearly evenly from one parameter to another: its velocity at both ends is within a tenth of that
/// in the middle, so it turns by less than about 6 degrees either way.
fn is_nearly_straight(curve: &Curve, t0: f64, t1: f64) -> bool {
    let mid = curve.derivative((t0 + t1) / 2.0);
    let near = |t: f64| (curve.derivative(t) - mid).norm2() < 0.01 * mid.norm2();
    near(t0) && near(t1)
}

/// Those of a curve's breaks that it turns by more than about 25 degrees between.
fn by_turning(curve: &Curve, breaks: &[f64]) -> Vec<f64> {
    let way = |t: f64| curve.derivative(t).normalized();
    let mut out = vec![breaks[0]];
    let mut from = way(breaks[0]);
    for w in breaks.windows(2) {
        let to = way(w[1]);
        if from.dot(way((w[0] + w[1]) / 2.0)).min(from.dot(to)) < 0.9 && w[0] > out[out.len() - 1] {
            out.push(w[0]);
            from = way(w[0]);
        }
    }
    out.push(breaks[breaks.len() - 1]);
    out
}

/// Adds where a curve crosses the knot lines and sides of a free-form surface it's on. A side that it runs along, as a
/// face's own edge does its patch's, isn't crossed.
fn breaks_on(curve: &Curve, surface: &Surface, chart: &Chart, breaks: &mut Vec<f64>) {
    let Surface::Free { patch, .. } = surface else { return };
    let (xs, ys) = (patch.chart_breaks_x(), patch.chart_breaks_y());
    if xs.len() + ys.len() <= 4 && patch.offset() == 0.0 {
        return;
    }
    let times: Vec<f64> = breaks.windows(2).flat_map(|w| [w[0], (w[0] + w[1]) / 2.0]).chain(breaks.last().copied()).collect();
    let mut near = None;
    let places: Vec<Vec2> = times.iter().map(|t| surface.to_chart_near(chart, curve.eval(*t), &mut near)).collect();
    let mut found = Vec::new();
    for (lines, upright) in [(&xs, true), (&ys, false)] {
        let of = |p: Vec2| if upright { p.x } else { p.y };
        let least = 1e-9 * (lines[lines.len() - 1] - lines[0]);
        for &line in lines.iter() {
            for (t, p) in times.windows(2).zip(places.windows(2)) {
                let (a, b) = (of(p[0]) - line, of(p[1]) - line);
                if a * b >= 0.0 || a.abs().min(b.abs()) < least {
                    continue;
                }
                let ((mut lo, mut below), (mut hi, mut above)) = ((t[0], a), (t[1], b));
                while hi - lo > 1e-10 * (t[1] - t[0]) {
                    let m = (lo + hi) / 2.0;
                    // A piece can be so short that this is as near as its parameters get.
                    if m <= lo || m >= hi {
                        break;
                    }
                    let off = of(surface.to_chart_near(chart, curve.eval(m), &mut near)) - line;
                    if off * a > 0.0 {
                        (lo, below) = (m, off);
                    } else {
                        (hi, above) = (m, off);
                    }
                }
                // At a pole, a side of the chart that's all one point, the place on it jumps past the line and never
                // crosses it. Stopping there would put nodes so near the pole that the surface has no slope to go by.
                if (above - below).abs() < 1e3 * least {
                    found.push((lo + hi) / 2.0);
                }
            }
        }
    }
    breaks.extend(found);
    breaks.sort_by(f64::total_cmp);
    breaks.dedup();
}

type TracedNodes = std::sync::Arc<Vec<(Vec3, Vec3)>>;

thread_local! {
    /// Nodes of traced edges for the body being measured, by the edge's address and the rule's length.
    static TRACED: std::cell::RefCell<crate::hash::HashMap<(usize, usize, usize), TracedNodes>> = std::cell::RefCell::new(Default::default());
    /// Whether traced and fitted edges only need to be roughly right, as they do for telling which way a shell faces.
    static ROUGHLY: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// How many pieces a traced edge is taken in when it only has to be roughly right, whatever its samples.
const ROUGH_PIECES: usize = 12;

/// Traces edges roughly until dropped, even if what's being measured panics and is caught further up.
struct Roughly;

impl Roughly {
    fn start() -> Roughly {
        forget_traced_nodes();
        ROUGHLY.with(|r| r.set(true));
        Roughly
    }
}

impl Drop for Roughly {
    fn drop(&mut self) {
        ROUGHLY.with(|r| r.set(false));
        forget_traced_nodes();
    }
}

fn traced_nodes(body: &Body, edge: usize, e: &crate::topo::Edge, rule: &[(f64, f64)]) -> TracedNodes {
    let key = (body as *const Body as usize, edge, rule.len());
    if let Some(found) = TRACED.with(|t| t.borrow().get(&key).cloned()) {
        return found;
    }
    let nodes = traced_nodes_of(e, rule);
    TRACED.with(|t| {
        t.borrow_mut().insert(key, nodes.clone());
    });
    nodes
}

/// The nodes of a traced edge, for a rule, worked out afresh.
fn traced_nodes_of(e: &crate::topo::Edge, rule: &[(f64, f64)]) -> TracedNodes {
    let on_free = matches!(&e.curve, Curve::Sampled(c) if c.touches_free_form());
    let (breaks, rule) = if ROUGHLY.with(|r| r.get()) {
        ((0..=ROUGH_PIECES).map(|k| e.t0 + (e.t1 - e.t0) * k as f64 / ROUGH_PIECES as f64).collect(), gauss_legendre(2))
    } else {
        // Between its samples and the knot lines it crosses, a traced curve's pieces are short and smooth, so a third
        // of the points does it, and on a free-form surface each point costs enough to be worth saving. The comparison
        // between the two rules still reports what's left.
        (traced_breaks(e), if on_free { gauss_legendre(rule.len() / 3) } else { rule.to_vec() })
    };
    let mut nodes = Vec::with_capacity((breaks.len() - 1) * rule.len());
    if !on_free {
        for w in breaks.windows(2) {
            let (mid, half) = ((w[0] + w[1]) / 2.0, (w[1] - w[0]) / 2.0);
            for &(x, weight) in &rule {
                let t = mid + half * x;
                nodes.push((e.curve.eval(t), e.curve.derivative(t) * (weight * half)));
            }
        }
        return std::sync::Arc::new(nodes);
    }
    // Which way it's going at a point takes four searches more than the point. The polynomial through a piece's points and its
    // two ends is going nearly the same way, and as its ends are right, what it's out by all but cancels along the piece.
    let places: Vec<f64> = std::iter::once(-1.0).chain(rule.iter().map(|r| r.0)).chain([1.0]).collect();
    let slopes = slopes_at(&places);
    let mut points = vec![e.curve.eval(breaks[0]); places.len()];
    for w in breaks.windows(2) {
        let (mid, half) = ((w[0] + w[1]) / 2.0, (w[1] - w[0]) / 2.0);
        points[0] = points[places.len() - 1];
        for (p, x) in points.iter_mut().zip(&places).skip(1) {
            *p = e.curve.eval(if *x == 1.0 { w[1] } else { mid + half * x });
        }
        for ((_, weight), (p, slope)) in rule.iter().zip(points.iter().zip(&slopes).skip(1)) {
            let way = slope.iter().zip(&points).fold(Vec3::ZERO, |sum, (d, q)| sum + (*q - *p) * *d);
            nodes.push((*p, way * *weight));
        }
    }
    std::sync::Arc::new(nodes)
}

/// For each of these places, what to multiply a polynomial's values at all of them by, to add up to its slope there. What's
/// for the place itself is left at nothing, for values less the one there.
fn slopes_at(places: &[f64]) -> Vec<Vec<f64>> {
    let others = |j: usize| (0..places.len()).filter(move |k| *k != j);
    let weights: Vec<f64> = (0..places.len()).map(|j| 1.0 / others(j).map(|k| places[j] - places[k]).product::<f64>()).collect();
    (0..places.len()).map(|i| (0..places.len()).map(|j| if i == j { 0.0 } else { weights[j] / weights[i] / (places[i] - places[j]) }).collect()).collect()
}

/// Where to break a traced edge for quadrature: at its samples, and wherever it crosses a knot line of a free-form
/// surface it's on. What's integrated has a kink across one of those, since a surface's speed can jump at a knot,
/// and a Gauss rule across a kink loses far more than a few points can buy back.
fn traced_breaks(e: &crate::topo::Edge) -> Vec<f64> {
    let mut breaks = quadrature_breaks(&e.curve, e.t0, e.t1);
    let Curve::Sampled(c) = &e.curve else {
        return breaks;
    };
    for surface in [&c.surfaces.0, &c.surfaces.1] {
        let Surface::Free { frame, patch } = surface else { continue };
        // Where a point of the edge is on the surface. It's on it, so Newton from where a point close by was is the foot,
        // and a full search is only for when that doesn't settle.
        let at = |t: f64, near: &mut Option<(f64, f64)>| -> [f64; 2] {
            let p = frame.to_local(e.curve.eval(t));
            let foot = near.and_then(|(u, v)| patch.foot_on(p, u, v)).unwrap_or_else(|| patch.foot(p));
            *near = Some((foot.u, foot.v));
            if patch.offset() == 0.0 {
                return [foot.u, foot.v];
            }
            // Past a side, by how far past it is, as the sides are lines to stop at too.
            let (u, v) = patch.parameters_at(patch.to_chart_at(p, &foot));
            [u, v]
        };
        // A moved surface's faces reach past its sides, where it carries on straight.
        let ((u0, u1), (v0, v1)) = patch.domain();
        let sides = if patch.offset() != 0.0 { [vec![u0, u1], vec![v0, v1]] } else { [Vec::new(), Vec::new()] };
        let least = [1e-9 * (u1 - u0), 1e-9 * (v1 - v0)];
        let inner = patch.interior_knots();
        let knots = [0, 1].map(|k| inner[k].iter().chain(&sides[k]).copied().collect::<Vec<f64>>());
        let mut crossings = Vec::new();
        let mut near = None;
        for w in breaks.windows(2) {
            let (a, b) = (at(w[0], &mut near), at(w[1], &mut near));
            for (direction, list) in knots.iter().enumerate() {
                for &k in list.iter() {
                    if (a[direction] - k) * (b[direction] - k) >= 0.0 || (a[direction] - k).abs().min((b[direction] - k).abs()) < least[direction] {
                        continue;
                    }
                    // False position, halving the end that stays put (the Illinois rule), which closes in on a crossing
                    // in a few steps where halving the interval took forty.
                    let mut from = near;
                    let mut g = |t: f64| at(t, &mut from)[direction] - k;
                    let (mut lo, mut glo, mut hi, mut ghi) = (w[0], a[direction] - k, w[1], b[direction] - k);
                    let mut kept = 0i8;
                    let mut found = None;
                    for _ in 0..60 {
                        let mut m = (lo * ghi - hi * glo) / (ghi - glo);
                        if !(m > lo && m < hi) {
                            m = (lo + hi) / 2.0;
                        }
                        let gm = g(m);
                        if gm.abs() <= 1e-14 * (1.0 + k.abs()) || hi - lo <= 1e-13 * (w[1] - w[0]) {
                            found = Some(m);
                            break;
                        }
                        if (gm < 0.0) == (ghi < 0.0) {
                            (hi, ghi) = (m, gm);
                            if kept == -1 {
                                glo /= 2.0;
                            }
                            kept = -1;
                        } else {
                            (lo, glo) = (m, gm);
                            if kept == 1 {
                                ghi /= 2.0;
                            }
                            kept = 1;
                        }
                    }
                    crossings.push(found.unwrap_or((lo + hi) / 2.0));
                }
            }
        }
        breaks.extend(crossings);
        breaks.sort_by(f64::total_cmp);
        breaks.dedup();
    }
    breaks
}

pub(crate) fn forget_traced_nodes() {
    TRACED.with(|t| t.borrow_mut().clear());
}

fn face_integrals(body: &Body, face: &Face, reference: Vec3) -> (f64, f64) {
    face_integrals_with(body, face, reference, gauss_24())
}

fn face_integrals_with(body: &Body, face: &Face, reference: Vec3, along_edges: &[(f64, f64)]) -> (f64, f64) {
    crate::breaking::look();
    let sign = if face.flipped { -1.0 } else { 1.0 };
    let surface = &face.surface;
    let chart = &face.chart;

    match surface {
        Surface::Extruded { frame, curve } => {
            // In terms of the curve's parameter t and the height z, the flux density is the same at every
            // height: (C - r) . right(C'), since the normal has no part along z. So the inner integral is
            // along z and needs no quadrature, and the boundary integral runs over t. A ruling has dt = 0
            // and adds nothing. Region to boundary is Green's theorem for a counter-clockwise loop in (t, z).
            let r = frame.to_local(reference);
            let (mut flux, mut area) = (0.0, 0.0);
            for lp in &face.loops {
                for &c in lp {
                    for_each_boundary_node(body, c, along_edges, |p, dp| {
                        let across = v2(dp.dot(frame.x), dp.dot(frame.y));
                        if across.dot(across) <= 1e-28 * dp.norm2() {
                            return;
                        }
                        let l = frame.to_local(p);
                        let foot = curve.foot(v2(l.x, l.y));
                        let d = curve.derivative(foot.t);
                        let dt = across.dot(d) / d.dot(d);
                        let height = l.z - r.z;
                        flux -= (foot.at - v2(r.x, r.y)).dot(d.right()) * height * dt;
                        area -= d.norm() * height * dt;
                    });
                }
            }
            (flux / 3.0, area * sign)
        }
        Surface::Revolved { frame, curve } => {
            // In terms of the angle and the curve's parameter t, the flux density is
            // rho ((rho + d . radial) h' - (h + d . z) rho'), for a curve (rho, h) and the frame's origin at d
            // from the reference. That integrates over the angle in closed form, measured from the chart's
            // center, and the boundary integral runs over t. A sweep around the axis has dt = 0 and adds
            // nothing, and a tip adds nothing since rho is zero there.
            let d = frame.to_local(frame.origin) - frame.to_local(reference);
            let u0 = chart.u0;
            let (s0, c0) = u0.sine_cosine();
            let (mut flux, mut area) = (0.0, 0.0);
            for lp in &face.loops {
                for &c in lp {
                    for_each_boundary_node(body, c, along_edges, |p, dp| {
                        let l = frame.to_local(p);
                        let rho = l.x.hypotenuse(l.y);
                        if rho < 1e-12 {
                            return;
                        }
                        let (cu, su) = (l.x / rho, l.y / rho);
                        let radial = frame.x * cu + frame.y * su;
                        let along = v2(dp.dot(radial), dp.dot(frame.z));
                        if along.dot(along) <= 1e-28 * dp.norm2() {
                            return;
                        }
                        let foot = curve.foot(v2(rho, l.z));
                        let v = curve.derivative(foot.t);
                        let dt = along.dot(v) / v.dot(v);
                        let (r, h) = (foot.at.x, foot.at.y);
                        let phi = wrap_pi(l.y.atan2(l.x) - u0);
                        let inner = r * ((r * v.y - (h + d.z) * v.x) * phi + v.y * (d.x * (su - s0) - d.y * (cu - c0)));
                        flux += inner * dt;
                        area += r * v.norm() * phi * dt;
                    });
                }
            }
            (flux / 3.0, area * sign)
        }
        Surface::Plane(frame) => {
            // Flux is constant on a plane, so only the boundary area integral is
            // needed: area = integral(x dy) in the plane frame.
            let d = (frame.origin - reference).dot(frame.z);
            let mut area = 0.0;
            for lp in &face.loops {
                for &c in lp {
                    for_each_boundary_node(body, c, along_edges, |p, dp| {
                        let l = frame.to_local(p);
                        area += l.x * dp.dot(frame.y);
                    });
                }
            }
            // `area` is signed by loop direction: negative on flipped faces.
            (d * area / 3.0, area * sign)
        }
        Surface::Cone { .. } => {
            // Rays from the apex lie in the surface, so the flux about the apex
            // is zero. The flux about the reference then reduces to the face's
            // vector area, which Stokes turns into a boundary integral. This
            // sidesteps the chart's kink at the apex.
            let apex = surface.apex().unwrap();
            let mut vector_area = Vec3::ZERO;
            let mut chart_area = 0.0;
            for lp in &face.loops {
                for &c in lp {
                    for_each_boundary_node(body, c, along_edges, |p, dp| {
                        vector_area += (p - reference).cross(dp) * 0.5;
                        // The chart is isometric, so area is plain chart area.
                        let (uv, duv) = chart_velocity(surface, chart, p, dp, &mut None);
                        chart_area += 0.5 * uv.cross(duv);
                    });
                }
            }
            ((apex - reference).dot(vector_area) / 3.0, chart_area * sign)
        }
        Surface::Torus { frame, major, minor } if *major < 0.0 => {
            // The polar chart has a cone-like kink at the tip, which Gauss rules resolve
            // badly. In (u, v) the integrand is smooth and the meridians have du = 0. The
            // tip becomes a whole side of the region that no edge runs along, so the inner
            // integral starts at the tip: it is zero there, and that side contributes nothing.
            let tip = face.chart.v0;
            let (major, minor) = (*major, *minor);
            let rule = gauss_24();
            let mut flux = 0.0;
            let mut area = 0.0;
            for lp in &face.loops {
                for &c in lp {
                    for_each_boundary_node(body, c, along_edges, |p, dp| {
                        let l = frame.to_local(p);
                        let rho = l.x.hypotenuse(l.y);
                        if rho < 1e-9 {
                            return;
                        }
                        let u = l.y.atan2(l.x);
                        let (su, cu) = u.sine_cosine();
                        let theta = frame.y * cu - frame.x * su;
                        let radial = frame.x * cu + frame.y * su;
                        let du = dp.dot(theta) / rho;
                        let v = l.z.atan2(rho - major);
                        let (mid, half) = ((v + tip) / 2.0, (v - tip) / 2.0);
                        let mut h_flux = 0.0;
                        let mut h_area = 0.0;
                        for &(x, w) in rule {
                            let (sv, cv) = (mid + half * x).sine_cosine();
                            let r = major + minor * cv;
                            let q = frame.origin + radial * r + frame.z * (minor * sv);
                            let n = radial * cv + frame.z * sv;
                            let jacobian = r * minor;
                            h_flux += w * half * (q - reference).dot(n) * jacobian;
                            h_area += w * half * jacobian;
                        }
                        // Green's theorem: the integral over the region is minus the loop
                        // integral of H du for a counter-clockwise loop in (u, v).
                        flux -= h_flux * du;
                        area -= h_area * du;
                    });
                }
            }
            (flux / 3.0, area * sign)
        }
        Surface::Free { patch, .. } if !patch.has_poles() && along_y_is_shorter(body, face, patch) => {
            // The same as below, with the inner integral up the chart in place of across it, for a face that crosses
            // fewer knot lines that way: each point of the boundary pays for every knot its integral crosses, and a
            // long face across many of them is most of the work. By Green's theorem the integral of f over the region
            // is minus the integral of H dx round its boundary, where H is the integral of f up from a fixed height.
            let (lo, hi) = body_chart_range_y(body, face);
            let y_ref = (lo + hi) / 2.0;
            let knots = patch.chart_breaks_y();
            // Fewer do for a flux, which is a polynomial on a patch. An area isn't one, and it's all that a sheet has.
            let rule = gauss_legendre(if body.sheet { patch.quadrature_points().max(24) } else { patch.quadrature_points() });
            let inner = Inner::new((surface, chart, patch), false, (y_ref, reference), &knots, &rule);
            let inner = |at: Vec2| inner.at(at);
            let (mut flux, mut area) = (0.0, 0.0);
            for lp in &face.loops {
                for &c in lp {
                    let mut near = None;
                    for_each_boundary_node_on(body, c, along_edges, Some((surface, chart)), |p, dp| {
                        let (uv, duv) = chart_velocity(surface, chart, p, dp, &mut near);
                        if duv.x == 0.0 {
                            return;
                        }
                        let (h_flux, h_area) = inner(uv);
                        flux -= h_flux * duv.x;
                        area -= h_area * duv.x;
                    });
                }
            }
            (flux / 3.0, area * sign)
        }
        Surface::Free { patch, .. } => {
            // The same as the general case below, with the inner integral stopping at the knots, where the
            // surface is less smooth than a Gauss rule expects.
            let (lo, hi) = body_chart_range(body, face);
            let x_ref = (lo + hi) / 2.0;
            let knots = patch.chart_breaks_x();
            let rule = gauss_legendre(if body.sheet { patch.quadrature_points().max(24) } else { patch.quadrature_points() });
            let inner = Inner::new((surface, chart, patch), true, (x_ref, reference), &knots, &rule);
            let inner = |at: Vec2| inner.at(at);
            let (mut flux, mut area) = (0.0, 0.0);
            for lp in &face.loops {
                for &c in lp {
                    let mut near = None;
                    for_each_boundary_node_on(body, c, along_edges, Some((surface, chart)), |p, dp| {
                        let (uv, duv) = chart_velocity(surface, chart, p, dp, &mut near);
                        if duv.y == 0.0 {
                            return;
                        }
                        let (h_flux, h_area) = inner(uv);
                        flux += h_flux * duv.y;
                        area += h_area * duv.y;
                    });
                }
                // Where a side of the chart is all one point in space, a tip, no edge runs along that side, but the
                // region's boundary in the chart does all the same, and it's owed its share. Without this a cone-like
                // face was short by whatever lay between that side and the reference: a quarter of it.
                for (i, &c) in lp.iter().enumerate() {
                    let next = lp[(i + 1) % lp.len()];
                    let tip = body.coedge_point(next, 0.0);
                    let at = |c: Coedge, f: f64| surface.to_chart(chart, body.coedge_point(c, f));
                    let (arrive, leave) = (at(c, 1.0 - 1e-5), at(next, 1e-5));
                    let side = surface.to_chart(chart, tip).x;
                    let span = (leave.y - arrive.y).abs();
                    let on_side = (arrive.x - side).abs() < 1e-2 * span.max(1e-9) && (leave.x - side).abs() < 1e-2 * span.max(1e-9);
                    if !on_side || span <= 1e-3 * (arrive.x - leave.x).abs().max(1e-6) {
                        continue;
                    }
                    let all_one_point = (1..8).all(|k| surface.from_chart(chart, v2(side, arrive.y + (leave.y - arrive.y) * k as f64 / 8.0)).dist(tip) <= 1e-5);
                    if !all_one_point {
                        continue;
                    }
                    let (from, to) = (arrive.y.min(leave.y), arrive.y.max(leave.y));
                    let mut stops = vec![from];
                    stops.extend(patch.chart_breaks_y().into_iter().filter(|k| *k > from && *k < to));
                    stops.push(to);
                    let sense = if leave.y > arrive.y { 1.0 } else { -1.0 };
                    for w in stops.windows(2) {
                        let (mid, half) = ((w[0] + w[1]) / 2.0, (w[1] - w[0]) / 2.0);
                        for &(y, weight) in along_edges {
                            let (h_flux, h_area) = inner(v2(side, mid + half * y));
                            flux += sense * h_flux * weight * half;
                            area += sense * h_area * weight * half;
                        }
                    }
                }
            }
            (flux / 3.0, area * sign)
        }
        _ => {
            let (lo, hi) = body_chart_range(body, face);
            let x_ref = (lo + hi) / 2.0;
            let rule = gauss_24();
            let mut flux = 0.0;
            let mut area = 0.0;
            for lp in &face.loops {
                for &c in lp {
                    let mut near = None;
                    for_each_boundary_node(body, c, along_edges, |p, dp| {
                        let (uv, duv) = chart_velocity(surface, chart, p, dp, &mut near);
                        if duv.y == 0.0 {
                            return;
                        }
                        // Inner integral along chart x at fixed chart y.
                        let (mid, half) = ((uv.x + x_ref) / 2.0, (uv.x - x_ref) / 2.0);
                        let mut h_flux = 0.0;
                        let mut h_area = 0.0;
                        for &(x, w) in rule {
                            let (q, sx, sy) = surface.chart_derivs(chart, v2(mid + half * x, uv.y));
                            let n = sx.cross(sy);
                            h_flux += w * half * (q - reference).dot(n);
                            h_area += w * half * n.norm();
                        }
                        flux += h_flux * duv.y;
                        area += h_area * duv.y;
                    });
                }
            }
            (flux / 3.0, area * sign)
        }
    }
}

/// The inner integrals of flux and area over a free-form face: from a fixed chart x to a point's, at its y, or the same up
/// the chart. They stop at each knot on the way.
struct Inner<'a> {
    on: (&'a Surface, &'a Chart, &'a Patch),
    along_x: bool,
    start: f64,
    reference: Vec3,
    knots: &'a [f64],
    rule: &'a [(f64, f64)],
    /// The rule's places in each stretch from one knot to the next. Every point of the boundary crosses the same ones.
    between: Vec<std::cell::OnceCell<Places>>,
    /// The same in the first stretch and the last one of the last integral, with where those ran from and to. Along a side of the
    /// chart the next one's are the same.
    outer: std::cell::RefCell<[(u64, u64, Places); 2]>,
}

type Places = std::rc::Rc<Vec<Option<ChartPlace>>>;

impl<'a> Inner<'a> {
    fn new(on: (&'a Surface, &'a Chart, &'a Patch), along_x: bool, (start, reference): (f64, Vec3), knots: &'a [f64], rule: &'a [(f64, f64)]) -> Inner<'a> {
        Inner { on, along_x, start, reference, knots, rule, between: knots.iter().map(|_| Default::default()).collect(), outer: Default::default() }
    }

    fn at(&self, at: Vec2) -> (f64, f64) {
        let (surface, chart, patch) = self.on;
        let (end, fixed) = if self.along_x { (at.x, at.y) } else { (at.y, at.x) };
        let (from, to) = (self.start.min(end), self.start.max(end));
        let sense = if end >= self.start { 1.0 } else { -1.0 };
        let first = self.knots.partition_point(|k| *k <= from);
        let mut stops = vec![from];
        stops.extend(self.knots[first..].iter().copied().take_while(|k| *k < to));
        stops.push(to);
        let side = patch.chart_place(fixed, !self.along_x);
        let (mut h_flux, mut h_area) = (0.0, 0.0);
        for (i, w) in stops.windows(2).enumerate() {
            let (mid, half) = ((w[0] + w[1]) / 2.0, (w[1] - w[0]) / 2.0);
            let places = || -> Places { std::rc::Rc::new(self.rule.iter().map(|(x, _)| patch.chart_place(mid + half * x, self.along_x)).collect()) };
            // All but the first and the last stretch go from knot to knot.
            let places = if i > 0 && i + 2 < stops.len() {
                self.between[first + i - 1].get_or_init(places).clone()
            } else {
                let kept = &mut self.outer.borrow_mut()[usize::from(i > 0)];
                let ends = (w[0].to_bits(), w[1].to_bits());
                if kept.2.is_empty() || (kept.0, kept.1) != ends {
                    *kept = (ends.0, ends.1, places());
                }
                kept.2.clone()
            };
            for (&(x, weight), place) in self.rule.iter().zip(places.iter()) {
                let (q, sx, sy) = match (place, &side) {
                    (Some(a), Some(b)) => surface.at_places(if self.along_x { (a, b) } else { (b, a) }),
                    _ => surface.chart_derivs(chart, if self.along_x { v2(mid + half * x, fixed) } else { v2(fixed, mid + half * x) }),
                };
                let n = sx.cross(sy);
                h_flux += weight * half * (q - self.reference).dot(n);
                h_area += weight * half * n.norm();
            }
        }
        (sense * h_flux, sense * h_area)
    }
}

/// Chart coordinates of a point, and the chart displacement for a 3D displacement
/// along the surface.
/// `near` is where the last point was, on the same edge.
fn chart_velocity(surface: &Surface, chart: &crate::surface::Chart, p: Vec3, dp: Vec3, near: &mut Option<(f64, f64)>) -> (Vec2, Vec2) {
    let uv = surface.to_chart_near(chart, p, near);
    let (_, sx, sy) = surface.chart_derivs(chart, uv);
    // Solve the 2x2 normal equations for dp = a * sx + b * sy.
    let (e, f, g) = (sx.dot(sx), sx.dot(sy), sy.dot(sy));
    let (r1, r2) = (dp.dot(sx), dp.dot(sy));
    let det = e * g - f * f;
    (uv, v2((r1 * g - r2 * f) / det, (e * r2 - f * r1) / det))
}

/// Whether a free-form face crosses fewer of its surface's knot lines going up its chart than across it.
fn along_y_is_shorter(body: &Body, face: &Face, patch: &Patch) -> bool {
    let (x0, x1) = body_chart_range(body, face);
    let (y0, y1) = body_chart_range_y(body, face);
    let across = patch.chart_breaks_x().iter().filter(|k| **k > x0 && **k < x1).count();
    let up = patch.chart_breaks_y().iter().filter(|k| **k > y0 && **k < y1).count();
    up < across
}

/// How far a face goes up its chart.
fn body_chart_range_y(body: &Body, face: &Face) -> (f64, f64) {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for lp in &face.loops {
        for &c in lp {
            let mut near = None;
            for i in 0..=8 {
                let uv = face.surface.to_chart_near(&face.chart, body.coedge_point(c, i as f64 / 8.0), &mut near);
                lo = lo.min(uv.y);
                hi = hi.max(uv.y);
            }
        }
    }
    (lo, hi)
}

fn body_chart_range(body: &Body, face: &Face) -> (f64, f64) {
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for lp in &face.loops {
        for &c in lp {
            let mut near = None;
            for i in 0..=8 {
                let uv = face.surface.to_chart_near(&face.chart, body.coedge_point(c, i as f64 / 8.0), &mut near);
                lo = lo.min(uv.x);
                hi = hi.max(uv.x);
            }
        }
    }
    (lo, hi)
}

/// Volume and surface area of a body.
pub fn mass_properties(body: &Body) -> MassProps {
    // A body at this address before may have been a different body.
    forget_traced_nodes();
    let reference = body.aabb().center();
    let mut out = MassProps::default();
    // An open surface encloses nothing, and the flux through one depends on where it's measured from.
    if body.sheet {
        return sheet_properties(body, reference);
    }
    let numeric = is_numeric(body);
    // Each face's integrals on their own, and with a numeric face, at a coarser rule too, for how far off they can be.
    let faces: Vec<usize> = (0..body.faces.len()).collect();
    let rules = [gauss_24(), gauss_12()];
    let each = integrals_of(body, reference, &faces, if numeric { &rules } else { &rules[..1] });
    for (v, a, _) in &each {
        out.volume += v;
        out.area += a;
    }
    if numeric {
        let coarse: f64 = each.iter().map(|e| e.2).sum();
        // What's left at the coarser rule, plus what rounding can leave behind in a sum of this size.
        out.volume_error = (coarse - out.volume).abs() + 1e-13 * out.volume.abs();
    }
    forget_traced_nodes();
    out
}

/// Whether some of a body's volume has to be integrated numerically.
fn is_numeric(body: &Body) -> bool {
    body.faces.iter().any(|f| matches!(f.surface, Surface::Extruded { .. } | Surface::Revolved { .. } | Surface::Free { .. }))
        || body.edges.iter().any(|e| matches!(e.curve, Curve::Sampled(_)))
}

/// The integrals of these faces, in their order: flux and area at the first rule, and the flux at the second, or nothing if
/// there's just the one.
fn integrals_of(body: &Body, reference: Vec3, faces: &[usize], rules: &[&'static [(f64, f64)]]) -> Vec<(f64, f64, f64)> {
    // Faces taken numerically can take a while, so with a few of them, or many faces, they're shared among the cores.
    // They come back in the faces' order, so that adding them up gives the same to the last bit.
    let roughly = ROUGHLY.with(|r| r.get());
    let shared = !crate::par::inside() && crate::par::threads() > 1 && ((is_numeric(body) && faces.len() >= 8) || faces.len() >= 256);
    // A traced edge's nodes are the costliest part, and both faces beside it want them: with the work shared, each is
    // worked out once, on whichever core is free, at every rule that's wanted, and every core is given them all.
    let traced: Vec<usize> = if shared && !roughly {
        let mut wanted = vec![false; body.edges.len()];
        for c in faces.iter().flat_map(|&f| body.faces[f].loops.iter().flatten()) {
            wanted[c.edge] = true;
        }
        (0..body.edges.len()).filter(|&i| wanted[i] && matches!(body.edges[i].curve, Curve::Sampled(_))).collect()
    } else {
        Vec::new()
    };
    let nodes: Vec<(usize, Vec<TracedNodes>)> = crate::par::map(&traced, |&i| (i, rules.iter().map(|rule| traced_nodes_of(&body.edges[i], rule)).collect()), |_| {});
    let key_of = |edge: usize, rule: &[(f64, f64)]| (body as *const Body as usize, edge, rule.len());
    let face = |f: &usize| {
        ROUGHLY.with(|r| r.set(roughly));
        if let Some((first, _)) = nodes.first() {
            let known = TRACED.with(|t| t.borrow().contains_key(&key_of(*first, rules[0])));
            if !known {
                TRACED.with(|t| {
                    let mut t = t.borrow_mut();
                    for (i, by_rule) in &nodes {
                        for (rule, nodes) in rules.iter().zip(by_rule) {
                            t.insert(key_of(*i, rule), nodes.clone());
                        }
                    }
                });
            }
        }
        let (v, a) = face_integrals_with(body, &body.faces[*f], reference, rules[0]);
        let coarse = rules.get(1).map_or(0.0, |rule| face_integrals_with(body, &body.faces[*f], reference, rule).0);
        (v, a, coarse)
    };
    if shared {
        crate::par::map(faces, face, |_| {})
    } else {
        faces.iter().map(face).collect()
    }
}

/// Whether something done to a body changed its volume, by more than `share` of it, or of 1 where it's less: just what
/// comparing the two volumes that `mass_properties` gives says, and far quicker. An operation leaves most faces as they
/// were, and what those add is in both volumes alike. So where the faces that did change make a difference well beyond
/// both `share` and rounding, they're the only ones integrated.
pub fn volume_changed(before: &Body, after: &Body, share: f64) -> bool {
    let changed = |was: f64, is: f64| (is - was).abs() > share * was.abs().max(1.0);
    if before.sheet || after.sheet || share > 1e-7 {
        return changed(mass_properties(before).volume, mass_properties(after).volume);
    }
    let mut by_tag: crate::hash::HashMap<crate::topo::FaceTag, Vec<usize>> = Default::default();
    for (f, face) in before.faces.iter().enumerate() {
        by_tag.entry(face.tag).or_default().push(f);
    }
    let mut kept = vec![false; before.faces.len()];
    let new: Vec<usize> = (0..after.faces.len())
        .filter(|&f| {
            let face = &after.faces[f];
            let same = by_tag.get(&face.tag).into_iter().flatten().find(|&&g| !kept[g] && same_face((before, &before.faces[g]), (after, face)));
            same.map(|&g| kept[g] = true).is_none()
        })
        .collect();
    let gone: Vec<usize> = (0..kept.len()).filter(|&f| !kept[f]).collect();
    let bounds = before.aabb();
    // A volume that can't have been missed needs no exact one. First with traced edges taken roughly, which is right to about a
    // thousandth of what the faces' parts add up to regardless of sign, and then at the coarser of the two rules that say how
    // far off a volume can be. The exact ones take most of the time there is to save, on traced edges and free-form faces.
    let far = 1e-5 * bounds.diagonal().powi(3).max(1.0);
    let clear = |share: f64| {
        let (mut sum, mut parts) = (0.0, 0.0);
        for (body, faces, sign) in [(after, &new, 1.0), (before, &gone, -1.0)] {
            for (v, ..) in integrals_of(body, bounds.center(), faces, &[gauss_12()]) {
                sum += sign * v;
                parts += v.abs();
            }
        }
        sum.abs() > far && sum.abs() > share * parts
    };
    if is_numeric(before) || is_numeric(after) {
        let roughly = {
            let _roughly = Roughly::start();
            clear(CLEARLY)
        };
        let surely = roughly || {
            forget_traced_nodes();
            let surely = clear(CLEARLY / 100.0);
            forget_traced_nodes();
            surely
        };
        if surely {
            return true;
        }
    }
    // All from one point, so that what's in both adds the same to both.
    let of = |body: &Body, faces: &[usize]| -> f64 {
        forget_traced_nodes();
        let out = integrals_of(body, bounds.center(), faces, &[gauss_24()]).iter().map(|x| x.0).sum();
        forget_traced_nodes();
        out
    };
    // No volume in the box is more than the box's cube, and a million rounding errors of that size come to nothing here.
    if (of(after, &new) - of(before, &gone)).abs() > 1e-6 * bounds.diagonal().powi(3).max(1.0) {
        return true;
    }
    changed(mass_properties(before).volume, mass_properties(after).volume)
}

/// Whether some bodies' volumes add up to the same as others', to a billionth of the volume of `whole`, or of 1 where it's
/// less: what comparing the sums of what `mass_properties` gives says, and far quicker. A face that's there on both sides
/// adds the same to both, so only the others are integrated, and of some of those only the edges that aren't on both sides.
/// Where that doesn't settle it, the whole volumes do.
pub(crate) fn volumes_agree(some: &[&Body], others: &[&Body], whole: &Body) -> bool {
    let bodies: Vec<(&Body, f64)> = some.iter().map(|b| (*b, 1.0)).chain(others.iter().map(|b| (*b, -1.0))).collect();
    if bodies.iter().all(|(b, _)| !b.sheet) && !whole.sheet {
        // Every integral is from this one point, so that what's on both sides adds the same to both.
        let from = whole.aabb().center();
        let off: f64 = left_over(&bodies).iter().map(|(rest, faces, sign)| sign * sum_from(from, rest, faces, gauss_24()).0).sum();
        // What `whole` holds at the very least, with its traced edges taken roughly.
        let least = {
            let _roughly = Roughly::start();
            let all: Vec<usize> = (0..whole.faces.len()).collect();
            let (volume, parts) = sum_from(from, whole, &all, gauss_12());
            volume.abs() - CLEARLY * parts
        };
        if off.abs() <= 1e-9 * least.max(1.0) {
            return true;
        }
    }
    let sum = |list: &[&Body]| -> f64 { list.iter().map(|b| mass_properties(b).volume).sum() };
    (sum(some) - sum(others)).abs() <= 1e-9 * mass_properties(whole).volume.abs().max(1.0)
}

/// Each body with what's left of its faces once those that a body of the other sign has as well are gone, one of theirs for
/// each, which faces those are, and its sign.
fn left_over(bodies: &[(&Body, f64)]) -> Vec<(Body, Vec<usize>, f64)> {
    let mut left: Vec<Vec<bool>> = bodies.iter().map(|(b, _)| vec![true; b.faces.len()]).collect();
    let mut rest: Vec<Body> = bodies.iter().map(|(b, _)| (*b).clone()).collect();
    let mut by_tag: crate::hash::HashMap<crate::topo::FaceTag, Vec<(usize, usize)>> = Default::default();
    for (i, (body, _)) in bodies.iter().enumerate() {
        for (f, face) in body.faces.iter().enumerate() {
            by_tag.entry(face.tag).or_default().push((i, f));
        }
    }
    for by_edge in [false, true] {
        for (i, (body, sign)) in bodies.iter().enumerate() {
            for (f, face) in body.faces.iter().enumerate() {
                for &(j, g) in by_tag.get(&face.tag).into_iter().flatten().filter(|(j, _)| *j < i && bodies[*j].1 != *sign) {
                    let (other, there) = (bodies[j].0, &bodies[j].0.faces[g]);
                    if !(left[i][f] && left[j][g]) {
                        continue;
                    }
                    if !by_edge && same_region((other, there), (body, face)) {
                        left[j][g] = false;
                        left[i][f] = false;
                    }
                    // The integral over one of these is a sum over its edges, with nothing in it but the surface and the edge.
                    if by_edge && matches!(face.surface, Surface::Extruded { .. } | Surface::Revolved { .. } | Surface::Plane(_)) && same_place(there, face) {
                        let mut mine: Vec<Coedge> = rest[i].faces[f].loops.concat();
                        let mut theirs: Vec<Coedge> = rest[j].faces[g].loops.concat();
                        mine.retain(|c| match theirs.iter().position(|d| same_coedge((other, d), (body, c))) {
                            Some(k) => {
                                theirs.swap_remove(k);
                                false
                            }
                            None => true,
                        });
                        rest[i].faces[f].loops = vec![mine];
                        rest[j].faces[g].loops = vec![theirs];
                    }
                }
            }
        }
    }
    let faces = left.iter().map(|l| (0..l.len()).filter(|&f| l[f]).collect::<Vec<usize>>());
    rest.into_iter().zip(faces).zip(bodies).map(|((body, faces), (_, sign))| (body, faces, *sign)).collect()
}

/// What these faces of a body add to its volume, measured from `from`, and the sum of their parts regardless of sign.
fn sum_from(from: Vec3, body: &Body, faces: &[usize], rule: &'static [(f64, f64)]) -> (f64, f64) {
    // A body at this address before may have been a different body.
    forget_traced_nodes();
    let parts = integrals_of(body, from, faces, &[rule]);
    forget_traced_nodes();
    (parts.iter().map(|x| x.0).sum(), parts.iter().map(|x| x.0.abs()).sum())
}

/// Whether two faces are the same to the last bit in all that their integrals depend on. A surface or a curve too long to
/// compare counts as the same only if it's the very same one in memory, as it is on a face that an operation left alone.
fn same_face((a, f): (&Body, &Face), (b, g): (&Body, &Face)) -> bool {
    same_place(f, g) && f.loops.len() == g.loops.len() && f.loops.iter().zip(&g.loops).all(|(l, m)| l.len() == m.len() && l.iter().zip(m).all(|(c, d)| same_coedge((a, c), (b, d))))
}

fn same(x: f64, y: f64) -> bool {
    x.to_bits() == y.to_bits()
}

fn same_vec(p: Vec3, q: Vec3) -> bool {
    same(p.x, q.x) && same(p.y, q.y) && same(p.z, q.z)
}

fn same_frame(p: &Frame, q: &Frame) -> bool {
    same_vec(p.origin, q.origin) && same_vec(p.x, q.x) && same_vec(p.y, q.y) && same_vec(p.z, q.z)
}

fn same_surface(a: &Surface, b: &Surface) -> bool {
    let same_kind = match (a, b) {
        (Surface::Plane(_), Surface::Plane(_)) => true,
        (Surface::Cylinder { radius: r, .. }, Surface::Cylinder { radius: s, .. }) | (Surface::Sphere { radius: r, .. }, Surface::Sphere { radius: s, .. }) => same(*r, *s),
        (Surface::Cone { radius: r, half_angle: x, .. }, Surface::Cone { radius: s, half_angle: y, .. }) => same(*r, *s) && same(*x, *y),
        (Surface::Torus { major: r, minor: x, .. }, Surface::Torus { major: s, minor: y, .. }) => same(*r, *s) && same(*x, *y),
        (Surface::Extruded { curve: c, .. }, Surface::Extruded { curve: d, .. }) | (Surface::Revolved { curve: c, .. }, Surface::Revolved { curve: d, .. }) => std::sync::Arc::ptr_eq(c, d),
        (Surface::Free { patch: p, .. }, Surface::Free { patch: q, .. }) => std::sync::Arc::ptr_eq(p, q),
        _ => false,
    };
    same_kind && same_frame(a.frame(), b.frame())
}

/// Whether two faces cover the same part of the same surface, to the last bit, wherever their loops start and their charts
/// are centered.
pub(crate) fn same_region((a, f): (&Body, &Face), (b, g): (&Body, &Face)) -> bool {
    let (mine, mut theirs): (Vec<&Coedge>, Vec<&Coedge>) = (f.loops.iter().flatten().collect(), g.loops.iter().flatten().collect());
    let taken = |c: &&Coedge| theirs.iter().position(|d| same_coedge((a, c), (b, d))).map(|k| theirs.swap_remove(k)).is_some();
    f.flipped == g.flipped && same_surface(&f.surface, &g.surface) && mine.len() == g.loops.iter().map(Vec::len).sum::<usize>() && mine.iter().all(taken)
}

/// The same for two faces' surfaces and charts, whatever their edges.
fn same_place(f: &Face, g: &Face) -> bool {
    f.flipped == g.flipped
        && same_surface(&f.surface, &g.surface)
        && same(f.chart.u0, g.chart.u0)
        && same(f.chart.v0, g.chart.v0)
        && same_frame(&f.chart.frame, &g.chart.frame)
}

/// The same for an edge and the way it's gone along.
pub(crate) fn same_coedge((a, c): (&Body, &Coedge), (b, d): (&Body, &Coedge)) -> bool {
    let (x, y) = (&a.edges[c.edge], &b.edges[d.edge]);
    let same_curve = match (&x.curve, &y.curve) {
        (Curve::Line { origin: o, dir: d }, Curve::Line { origin: p, dir: e }) => same_vec(*o, *p) && same_vec(*d, *e),
        (Curve::Circle { frame: o, radius: r }, Curve::Circle { frame: p, radius: s }) => same_frame(o, p) && same(*r, *s),
        (Curve::Ellipse { frame: o, major: m, minor: r }, Curve::Ellipse { frame: p, major: n, minor: s }) => same_frame(o, p) && same(*m, *n) && same(*r, *s),
        (Curve::Sampled(o), Curve::Sampled(p)) => std::sync::Arc::ptr_eq(o, p),
        (Curve::Spline(o), Curve::Spline(p)) => std::sync::Arc::ptr_eq(o, p),
        _ => false,
    };
    c.reversed == d.reversed && same(x.t0, y.t0) && same(x.t1, y.t1) && same_curve
}

/// A sheet's area, and the volume of whichever of its shells do close.
fn sheet_properties(body: &Body, reference: Vec3) -> MassProps {
    let uses = body.edge_uses();
    let closed = |shell: &[usize]| shell.iter().all(|&f| body.faces[f].loops.iter().flatten().all(|c| uses[c.edge].len() == 2));
    let mut out = MassProps::default();
    for shell in &body.shells {
        let counts = closed(shell);
        for &f in shell {
            let (v, a) = face_integrals(body, &body.faces[f], reference);
            out.area += a;
            if counts {
                out.volume += v;
            }
        }
    }
    forget_traced_nodes();
    out
}

/// How far the integrated tangent misses closing around a loop. For a closed loop the
/// exact answer is zero, so this measures the quadrature behind every other number here.
pub fn loop_closure_error(body: &Body, lp: &[Coedge]) -> f64 {
    let mut sum = Vec3::ZERO;
    for &c in lp {
        for_each_boundary_node(body, c, gauss_24(), |_, dp| sum += dp);
    }
    sum.norm()
}

/// Flux contribution to the volume, and area, of each face, about a reference point.
pub fn per_face(body: &Body, reference: Vec3) -> Vec<(f64, f64)> {
    forget_traced_nodes();
    let out = body.faces.iter().map(|f| face_integrals(body, f, reference)).collect();
    forget_traced_nodes();
    out
}

/// The area of each of these faces, in their order, from its own surface and edges as in [`mass_properties`]. Quick for planes,
/// cylinders, cones, spheres and tori. A free-form face can take as long as the rest of the body.
pub fn face_areas(body: &Body, faces: &[usize]) -> Vec<f64> {
    forget_traced_nodes();
    let out = integrals_of(body, body.aabb().center(), faces, &[gauss_24()]).into_iter().map(|e| e.1).collect();
    forget_traced_nodes();
    out
}

/// What a shell's volume comes to with its traced edges taken roughly, and what all its faces' parts of that add up to
/// regardless of sign, which says how much the first can be trusted.
pub fn rough_shell_volume(body: &Body, shell: usize) -> (f64, f64) {
    let _roughly = Roughly::start();
    let reference = body.aabb().center();
    body.shells[shell].iter().fold((0.0, 0.0), |(sum, parts), &f| {
        let v = face_integrals_with(body, &body.faces[f], reference, gauss_12()).0;
        (sum + v, parts + v.abs())
    })
}

/// Which way a shell faces: positive if it encloses material, and negative if it's a void. Only the sign says anything. It's
/// that of its volume, and on a traced curve the exact volume can be most of what reading a file takes. So it goes by a rough
/// one when that's clear, which it never is for a thin wall, then by rays, and only if those can't tell by the exact one.
pub fn shell_facing(body: &Body, shell: usize) -> f64 {
    let (volume, parts) = rough_shell_volume(body, shell);
    if volume.abs() > CLEARLY * parts {
        return volume;
    }
    match faces_out(body, shell) {
        Some(true) => 1.0,
        Some(false) => -1.0,
        None => shell_volume(body, shell),
    }
}

/// A shell's signed volume, only roughly if that leaves no doubt about its sign: for telling which shell is the bigger one.
pub(crate) fn shell_size(body: &Body, shell: usize) -> f64 {
    let (volume, parts) = rough_shell_volume(body, shell);
    if volume.abs() > CLEARLY * parts { volume } else { shell_volume(body, shell) }
}

/// Whether a closed shell has its outside out, by what rays from outside it meet: they go into it first and out of it last if
/// so, and the other way round if it's a void, taking turns in between. `None` unless two rays, each with nothing doubtful
/// about it, say the same.
fn faces_out(body: &Body, shell: usize) -> Option<bool> {
    // An open one has no outside.
    if body.sheet {
        return None;
    }
    let faces = &body.shells[shell];
    let index = crate::boolean::classify::Index::new(body);
    let mut bounds = crate::math::Aabb::EMPTY;
    for &f in faces {
        bounds.union(&index.face_box(f));
    }
    let far = bounds.diagonal() + 1.0;
    let mut rng = Rng::new(0xFACE);
    let mut said = None;
    for _ in 0..24 {
        crate::breaking::look();
        let through = v3(rng.range(bounds.min.x, bounds.max.x), rng.range(bounds.min.y, bounds.max.y), rng.range(bounds.min.z, bounds.max.z));
        let d = rng.unit_vector();
        let Some(hits) = index.clean_crossings(faces, through - d * far, d, 2.0 * far) else { continue };
        let Some(&(_, out)) = hits.first() else { continue };
        let in_turns = hits.len() % 2 == 0 && hits.windows(2).all(|w| w[0].1 != w[1].1 && w[1].0 - w[0].0 > 1e-4);
        if !in_turns {
            continue;
        }
        match said {
            None => said = Some(out),
            Some(before) => return (before == out).then_some(out),
        }
    }
    None
}

/// How much of a shell's parts have to survive adding up, for a rough volume's sign to be believed.
const CLEARLY: f64 = 0.1;

/// Signed volume of one shell. Positive encloses material, negative is a void.
pub fn shell_volume(body: &Body, shell: usize) -> f64 {
    forget_traced_nodes();
    let reference = body.aabb().center();
    let out = body.shells[shell].iter().map(|&f| face_integrals(body, &body.faces[f], reference).0).sum();
    forget_traced_nodes();
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A piece of an edge can be so short that a ten billionth of it is less than its parameters can tell apart. One of those
    /// over a knot line was searched for ever.
    #[test]
    fn a_knot_line_in_a_very_short_piece_is_found() {
        let rows = [0.0, 5.0, 10.0].map(|x| [v3(x, 0.0, 0.0), v3(x, 10.0, 0.0)]).concat();
        let knots = (vec![0.0, 0.0, 0.5, 1.0, 1.0], vec![0.0, 0.0, 1.0, 1.0]);
        let patch = crate::patch::Patch::new((1, 1), knots, (3, 2), rows, vec![1.0; 6]).unwrap();
        let surface = Surface::Free { frame: Frame::WORLD, patch: std::sync::Arc::new(patch) };
        let chart = Chart::default();
        let across = Curve::Line { origin: v3(0.0, 5.0, 0.0), dir: Vec3::X };
        let mut breaks = vec![1.0, 5.0 - 4e-7, 5.0 + 3e-7, 9.0];
        breaks_on(&across, &surface, &chart, &mut breaks);
        assert!(breaks.len() == 5 && (breaks[2] - 5.0).abs() < 1e-9, "{breaks:?}");
    }

    /// A body turned about its own axis has all its faces somewhere else, and still the same volume but for rounding. One with
    /// a little cut off has another.
    #[test]
    fn a_rough_look_never_takes_rounding_for_a_change() {
        let up = crate::build::cylinder(&Frame::WORLD, 10.0, 40.0, 1).unwrap();
        let across = crate::build::cylinder(&Frame::new(v3(0.0, -30.0, 0.0), Vec3::Y, Vec3::X), 14.0, 60.0, 2).unwrap();
        let tee = crate::boolean::union(&up, &across).unwrap();
        assert!(is_numeric(&tee));
        let turned = tee.transformed(&Frame::new(Vec3::ZERO, Vec3::Z, Vec3::Y));
        assert!(!volume_changed(&tee, &turned, 1e-9));
        let tip = crate::build::cylinder(&Frame::new(v3(0.0, 0.0, 39.9), Vec3::Z, Vec3::X), 20.0, 5.0, 3).unwrap();
        assert!(volume_changed(&tee, &crate::boolean::subtract(&tee, &tip).unwrap(), 1e-9));
    }

    /// Taking a piece off and measuring the two adds up, also where most of the bodies is the same, and any small thing missing
    /// is noticed, on a traced edge or not.
    #[test]
    fn volumes_only_agree_when_they_add_up() {
        let up = crate::build::cylinder(&Frame::WORLD, 10.0, 40.0, 1).unwrap();
        let across = crate::build::cylinder(&Frame::new(v3(0.0, -30.0, 0.0), Vec3::Y, Vec3::X), 14.0, 60.0, 2).unwrap();
        let tee = crate::boolean::union(&up, &across).unwrap();
        let tip = |size: f64| crate::build::box_solid(&Frame { origin: v3(-1.0, -1.0, 40.0 - size), ..Frame::WORLD }, 2.0, 2.0, 5.0, 3).unwrap();
        let cut = crate::boolean::subtract(&tee, &tip(1.0)).unwrap();
        let piece = crate::boolean::intersect(&tee, &tip(1.0)).unwrap();
        assert!(volumes_agree(&[&tee], &[&cut, &piece], &tee));
        assert!(volumes_agree(&[&cut, &piece], &[&tee], &tee));
        assert!(!volumes_agree(&[&tee], &[&cut], &tee));
        // A ten thousandth of a cubic millimetre in some 37000 is more than a billionth of them.
        let other = crate::boolean::intersect(&tee, &tip(1.0 - 2.5e-5)).unwrap();
        assert!(!volumes_agree(&[&tee], &[&cut, &other], &tee));
        // An edge that ends a hair sooner is another one, and so is one gone along the other way.
        let c = tee.faces[0].loops[0][0];
        let mut shorter = tee.clone();
        shorter.edges[c.edge].t1 -= 1e-12;
        assert!(same_coedge((&tee, &c), (&tee, &c)) && !same_coedge((&tee, &c), (&shorter, &c)) && !same_coedge((&tee, &c), (&tee, &c.flipped())));
        assert!(same_region((&tee, &tee.faces[0]), (&tee, &tee.faces[0])) && !same_region((&tee, &tee.faces[0]), (&shorter, &shorter.faces[0])));
        // The edges left over between two faces of one turned surface, which have to be those that differ.
        let slot = |deep: f64| crate::build::box_solid(&Frame { origin: v3(-30.0, -29.0, 14.0 - deep), ..Frame::WORLD }, 60.0, 4.0, 5.0, 4).unwrap();
        let (slotted, less) = (crate::boolean::subtract(&tee, &slot(3.0)).unwrap(), crate::boolean::subtract(&tee, &slot(3.0 - 1e-4)).unwrap());
        let out = crate::boolean::intersect(&tee, &slot(3.0)).unwrap();
        assert!(volumes_agree(&[&tee], &[&slotted, &out], &tee));
        assert!(!volumes_agree(&[&tee], &[&less, &out], &tee));
    }

    /// A body with every face turned over.
    fn inside_out(body: &Body) -> Body {
        let mut out = body.clone();
        for face in &mut out.faces {
            face.flipped = !face.flipped;
            for lp in &mut face.loops {
                lp.reverse();
                lp.iter_mut().for_each(|c| c.reversed = !c.reversed);
            }
        }
        out
    }

    /// Thin walls and thin hollows, whichever way out, with traced edges and turned every way: rays decide them all, and as
    /// the exact volume does.
    #[test]
    fn rays_say_which_way_a_thin_wall_faces() {
        use crate::boolean::{subtract, union};
        use crate::build::{box_solid, cylinder};
        let mut rng = Rng::new(77);
        let (mut outs, mut voids) = (0, 0);
        for k in 0..12 {
            let at = Frame::new(v3(rng.range(-30.0, 30.0), rng.range(-30.0, 30.0), 5.0), rng.unit_vector(), Vec3::X);
            let on = |x: f64, y: f64, z: f64, up: Vec3, side: Vec3| Frame::new(at.to_world(v3(x, y, z)), at.dir_to_world(up), at.dir_to_world(side));
            let wall = rng.range(0.4, 1.5);
            let cup = subtract(&cylinder(&on(0.0, 0.0, 0.0, Vec3::Z, Vec3::X), 50.0, 100.0, 1).unwrap(), &cylinder(&on(0.0, 0.0, wall, Vec3::Z, Vec3::X), 50.0 - wall, if k % 2 == 0 { 100.0 } else { 100.0 - 2.0 * wall }, 2).unwrap()).unwrap();
            let boss = cylinder(&on(30.0, 0.0, 50.0, Vec3::X, Vec3::Y), 10.0, 40.0, 3).unwrap();
            let part = if k % 3 == 0 { union(&cup, &boss).unwrap() } else { subtract(&cup, &boss).unwrap() };
            let around = box_solid(&on(-90.0, -90.0, -20.0, Vec3::Z, Vec3::X), 180.0, 180.0, 160.0, 4).unwrap();
            let hollow = subtract(&around, &part).unwrap();
            for body in [&part, &hollow, &inside_out(&part), &inside_out(&hollow)] {
                for s in 0..body.shells.len() {
                    let exact = shell_volume(body, s);
                    assert_eq!(faces_out(body, s), Some(exact > 0.0), "case {k}, shell {s}: {exact}");
                    if exact > 0.0 { outs += 1 } else { voids += 1 }
                }
            }
        }
        assert!(outs > 30 && voids > 30, "{outs} {voids}");
        // An open sheet has no outside.
        let mut sheet = box_solid(&Frame::WORLD, 1.0, 1.0, 1.0, 5).unwrap();
        sheet.sheet = true;
        assert_eq!(faces_out(&sheet, 0), None);
    }

    /// A blend's edges are splines of hundreds of pieces. Taken by how far they turn, a few do, and the volume is still close.
    #[test]
    fn a_rough_volume_with_fitted_edges_is_close() {
        let up = crate::build::cylinder(&Frame::WORLD, 10.0, 40.0, 1).unwrap();
        let across = crate::build::cylinder(&Frame::new(v3(0.0, -30.0, 0.0), Vec3::Y, Vec3::X), 14.0, 60.0, 2).unwrap();
        let tee = crate::boolean::union(&up, &across).unwrap();
        let uses = tee.edge_uses();
        let joint: Vec<usize> = (0..tee.edges.len()).filter(|&e| tee.faces[uses[e][0].0].tag.feature != tee.faces[uses[e][1].0].tag.feature).collect();
        let part = crate::blend::fillet(&tee, &joint, 4.0, 3).unwrap();
        let longest = part.edges.iter().filter(|e| matches!(e.curve, Curve::Spline(_))).map(|e| quadrature_breaks(&e.curve, e.t0, e.t1).len()).max().unwrap();
        assert!(longest > 4 * ROUGH_PIECES, "only {longest}");
        let (rough, exact) = (rough_shell_volume(&part, 0).0, shell_volume(&part, 0));
        assert!((rough - exact).abs() < 1e-3 * exact, "{rough} against {exact}");
    }

    /// A fitted fillet's edges are in many pieces, and fewer points on each move the volume by less than it's said to be good
    /// to. Where that doesn't come in, the two ways are the same to the last bit.
    #[test]
    fn fewer_points_on_short_pieces_give_the_same_volume() {
        use crate::measuring::depends_on_measuring;
        let ways = |b: &Body| [Measuring::AsBefore, Measuring::Quick].map(|w| crate::measuring::measured(w, || mass_properties(b)));
        let up = crate::build::cylinder(&Frame::WORLD, 10.0, 40.0, 1).unwrap();
        let across = crate::build::cylinder(&Frame::new(v3(0.0, -30.0, 0.0), Vec3::Y, Vec3::X), 14.0, 60.0, 2).unwrap();
        let plain = crate::boolean::union(&up, &across).unwrap();
        assert!(!depends_on_measuring(&plain));
        let [before, quick] = ways(&plain);
        assert_eq!(before, quick);
        let uses = plain.edge_uses();
        let joint: Vec<usize> = (0..plain.edges.len()).filter(|&e| plain.faces[uses[e][0].0].tag.feature != plain.faces[uses[e][1].0].tag.feature).collect();
        let round = crate::blend::fillet(&plain, &joint, 4.0, 3).unwrap();
        assert!(depends_on_measuring(&round));
        let [before, quick] = ways(&round);
        assert!(before != quick, "the quick way isn't taken");
        assert!((before.volume - quick.volume).abs() <= quick.volume_error.min(before.volume_error), "{before:?} {quick:?}");
        assert!((before.area - quick.area).abs() <= 1e-12 * before.area);
        // Building goes by the one from before.
        assert_eq!(mass_properties(&round), before);
    }

    #[test]
    fn a_curve_is_taken_in_pieces_by_its_turning() {
        let round = crate::spline::Spline::through(&(0..=400).map(|k| { let a = k as f64 * PI / 400.0; v3(a.cos(), a.sin(), 0.0) }).collect::<Vec<_>>()).unwrap();
        let (t0, t1) = round.domain();
        let curve = Curve::Spline(std::sync::Arc::new(round));
        let breaks = by_turning(&curve, &quadrature_breaks(&curve, t0, t1));
        assert_eq!((breaks[0], breaks[breaks.len() - 1]), (t0, t1));
        // Half a turn, in pieces of no more than 26 degrees.
        assert!((7..=9).contains(&(breaks.len() - 1)), "{}", breaks.len() - 1);
        assert!(breaks.windows(2).all(|w| w[0] < w[1]));
    }
}
