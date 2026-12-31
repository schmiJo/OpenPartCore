//! A fillet as a ball rolling along the edge, over whatever it comes to: the last thing tried, for what every other way
//! refuses.
//!
//! The ball touches one support on either side: a face, or an edge once it has run off the end of a face. It starts at a
//! point on the edge as a tiny ball that grows to its full size, and then rolls along the edge both ways. Each time a
//! contact gets to the border of what it's on, the support changes:
//!
//! * across a smooth edge, to the next face;
//! * at a sharp edge, to that edge, which the ball rolls over until it can touch a face again;
//! * never to an edge on both sides at once, as that's tangent to nothing;
//! * at a sharp edge by an open end, to nothing: that side ends there, and what lies past the edge cuts the blend.
//!
//! Between two such changes the blend is one piece with a surface of its own: a cylinder or a torus where the ball's centre
//! goes along a line or a circle, and fitted through sections otherwise. At an open end the way round the blend is followed
//! from the one side to the other, over as many faces as there are. What's enclosed by the contacts and those ways is taken
//! out of the faces, edge by edge, and the pieces put in.
//!
//! One chain at a time, smooth all along and all convex or all concave. Chains that meet at a corner aren't for this.

use super::*;
use crate::boolean::ssi::{self, Ssi};

#[derive(Clone, Copy, Debug, PartialEq)]
enum On {
    Face(usize),
    Edge(usize),
}

/// What one side of the ball touches.
#[derive(Clone, Copy, Debug)]
struct Side {
    on: On,
    /// The face it was on last, if it's on an edge.
    from: usize,
    /// It has run off what it's on by an open end, and is only carried on for the end to be cut there.
    past: bool,
}

/// The ball at one place along the chain: its centre, where it touches either side, and where along the edge that is, if it's
/// on one.
#[derive(Clone, Copy, Debug)]
struct Place {
    s: f64,
    c: Vec3,
    at: [Vec3; 2],
    t: [f64; 2],
}

/// A stretch along which the supports stay the same, with the places it was rolled through.
#[derive(Clone, Debug)]
struct Stretch {
    sides: [Side; 2],
    places: Vec<Place>,
}

/// Where a side ends by an open end: on which edge, where along it, and which face is beyond.
#[derive(Clone, Copy, Debug)]
struct Exit {
    edge: usize,
    s: f64,
    p: Vec3,
    beyond: usize,
}

/// Where the ball goes: in which plane, for a number along the way, and how large it is there.
type Way<'a> = dyn Fn(f64) -> (Vec3, Vec3, f64) + 'a;

struct Roller<'a> {
    body: &'a Body,
    index: &'a Index<'a>,
    uses: &'a [Vec<(usize, usize, usize, bool)>],
    chain: &'a Chain,
    r: f64,
    /// -1 with the ball inside the body, on a convex chain, and +1 outside.
    side: f64,
}

/// How far a contact may be off a face and still count as on it.
const ON: f64 = 1e-7;
const ROLLS: usize = 4000;

impl<'a> Roller<'a> {
    fn no_fit(&self, why: &str, at: Vec3) -> Error {
        Error::InvalidInput(format!("{}: {why}", too_big(Kind::Fillet(self.r)))).at(at)
    }

    fn n(&self) -> f64 {
        self.chain.elements.len() as f64
    }

    /// The point on the chain, and its direction there. Past an open end, straight on, a radius for each unit.
    fn on_chain(&self, s: f64) -> (Vec3, Vec3) {
        let els = &self.chain.elements;
        let n = els.len() as f64;
        let s = if self.chain.closed { s.rem_euclid(n) } else { s };
        if s < 0.0 {
            let t = els[0].tangent(self.body, 0.0);
            return (els[0].point(self.body, 0.0) + t * (s * self.r), t);
        }
        if s > n {
            let e = &els[els.len() - 1];
            let t = e.tangent(self.body, 1.0);
            return (e.point(self.body, 1.0) + t * ((s - n) * self.r), t);
        }
        let k = (s.floor() as usize).min(els.len() - 1);
        (els[k].point(self.body, s - k as f64), els[k].tangent(self.body, s - k as f64))
    }

    /// The nearest point of an edge, carried on past its ends where it can be if `past`.
    fn foot(&self, g: usize, p: Vec3, past: bool) -> f64 {
        let e = &self.body.edges[g];
        match (&e.curve, past) {
            (Curve::Line { origin, dir }, true) => (p - *origin).dot(*dir),
            (Curve::Circle { .. }, true) => {
                let mid = (e.t0 + e.t1) / 2.0;
                e.curve.closest(p, mid - PI, mid + PI).0
            }
            _ => e.curve.closest(p, e.t0, e.t1).0,
        }
    }

    /// The ball in the plane through `p` across `n` that touches both sides.
    fn settle(&self, sides: &[Side; 2], s: f64, (p, n, r): (Vec3, Vec3, f64), near: Vec3) -> Option<Place> {
        let target = self.side * r;
        let mut c = near + n * n.dot(p - near);
        let look = |x: &Side, c: Vec3| -> Option<(f64, Vec3, Vec3, f64)> {
            match x.on {
                On::Face(f) => {
                    let face = &self.body.faces[f];
                    let normal = out_normal(face, c);
                    let d = out_sdf(face, c);
                    Some((d - target, normal, c - normal * d, 0.0))
                }
                On::Edge(g) => {
                    let t = self.foot(g, c, x.past);
                    let q = self.body.edges[g].curve.eval(t);
                    let d = c.dist(q);
                    (d > 1e-12).then(|| (d - r, (c - q) / d, q, t))
                }
            }
        };
        for _ in 0..40 {
            let (a, b) = (look(&sides[0], c)?, look(&sides[1], c)?);
            let off = n.dot(c - p);
            if a.0.abs().max(b.0.abs()).max(off.abs()) < 1e-11 * (1.0 + r) {
                return Some(Place { s, c, at: [a.2, b.2], t: [a.3, b.3] });
            }
            let step = solve3(a.1, b.1, n, a.0, b.0, off)?;
            // No further at once than the ball's own size, so that it can't leap to another place it would fit.
            let long = step.norm();
            c -= if long > r { step * (r / long) } else { step };
            if !c.is_finite() || c.dist(near) > 6.0 * r {
                return None;
            }
        }
        None
    }

    /// Which way leads off a face across one of its edges, at a point on it.
    fn off_face(&self, f: usize, g: usize, t: f64) -> Option<Vec3> {
        let e = &self.body.edges[g];
        let c = self.body.faces[f].loops.iter().flatten().find(|c| c.edge == g)?;
        let d = e.curve.derivative(t).normalized() * if c.reversed { -1.0 } else { 1.0 };
        Some(-out_normal(&self.body.faces[f], e.curve.eval(t)).cross(d).normalized())
    }

    fn other_face(&self, g: usize, f: usize) -> Option<usize> {
        match self.uses[g].as_slice() {
            [a, b] if a.0 == f && b.0 != f => Some(b.0),
            [a, b] if b.0 == f && a.0 != f => Some(a.0),
            _ => None,
        }
    }

    /// Whether what a side touches is still there, or how it left: for a face, just that; for an edge, back onto the face it
    /// came from, on to the one beyond, or past its end.
    fn stays(&self, x: &Side, place: &Place, which: usize) -> Stay {
        if x.past {
            return Stay::On;
        }
        let q = place.at[which];
        match x.on {
            On::Face(f) => match self.index.locate_on_face(f, q, ON) {
                FaceLoc::Outside => Stay::Off,
                _ => Stay::On,
            },
            On::Edge(g) => {
                let e = &self.body.edges[g];
                let t = place.t[which];
                let slack = 1e-9 * (e.t1 - e.t0);
                if t <= e.t0 + slack || t >= e.t1 - slack {
                    return Stay::PastEnd;
                }
                let Some(w) = self.off_face(x.from, g, t) else { return Stay::Off };
                let m = (place.c - q).normalized() * self.side;
                let nf = out_normal(&self.body.faces[x.from], q);
                let turn = |v: Vec3| (self.side * v.dot(w)).atan2(v.dot(nf));
                if turn(m) < -1e-9 {
                    return Stay::Back;
                }
                if let Some(h) = self.other_face(g, x.from) {
                    let nh = turn(out_normal(&self.body.faces[h], q));
                    if nh > 0.0 && turn(m) > nh {
                        return Stay::Over;
                    }
                }
                Stay::On
            }
        }
    }

    /// The edge of a face nearest a point, and how far off it is.
    fn border(&self, f: usize, q: Vec3) -> Option<(usize, f64, f64)> {
        let mut best: Option<(usize, f64, f64)> = None;
        // At a corner where the chain's own edge comes in as well, it's the other one that's crossed.
        let mine = |g: usize| if self.chain.elements.iter().any(|e| e.edge == g) { 2e-6 } else { 0.0 };
        for c in self.body.faces[f].loops.iter().flatten() {
            let e = &self.body.edges[c.edge];
            let (t, d) = e.curve.closest(q, e.t0, e.t1);
            if best.is_none_or(|b| d + mine(c.edge) < b.2 + mine(b.0)) {
                best = Some((c.edge, t, d));
            }
        }
        best
    }

    /// Rolls from a place to `to`, changing supports as it goes. `ends` is the vertex of the open end it's heading for, and
    /// where that is; past it no side may start on another edge.
    #[allow(clippy::too_many_arguments)]
    fn roll(&self, way: &Way, from: Place, sides: [Side; 2], to: f64, step: f64, end: Option<(usize, f64)>, exits: &mut [Option<Exit>; 2], early: bool) -> Result<Vec<Stretch>> {
        let dir = (to - from.s).signum();
        let mut out = vec![Stretch { sides, places: vec![from] }];
        let mut now = from;
        let mut sides = sides;
        let mut h = step;
        let stuck = |x: &Place| self.no_fit("the ball can't roll on", self.chain.nearest(self.body, x.c));
        for _ in 0..ROLLS {
            if (to - now.s) * dir <= 1e-12 {
                return Ok(out);
            }
            let s = if (to - now.s).abs() <= h { to } else { now.s + dir * h };
            let next = self.settle(&sides, s, way(s), now.c);
            let far = |p: &Place| p.c.dist(now.c) > 0.75 * way(s).2.max(1e-3 * self.r) || (0..2).any(|w| p.at[w].dist(now.at[w]) > 1.5 * way(s).2.max(1e-3 * self.r));
            let Some(next) = next.filter(|p| !far(p)) else {
                h *= 0.5;
                if h < 1e-7 * step {
                    // Once both sides have ended, it's rolled as far as it goes.
                    if exits.iter().all(Option::is_some) {
                        return Ok(out);
                    }
                    return Err(stuck(&now));
                }
                continue;
            };
            let how = [self.stays(&sides[0], &next, 0), self.stays(&sides[1], &next, 1)];
            if how.iter().all(|x| *x == Stay::On) {
                let last = out.len() - 1;
                out[last].places.push(next);
                now = next;
                h = (h * 1.5).min(step);
                continue;
            }
            // Where the first of them happens.
            let (mut lo, mut hi) = (now, next);
            for _ in 0..70 {
                let m = (lo.s + hi.s) / 2.0;
                if m == lo.s || m == hi.s {
                    break;
                }
                let Some(at) = self.settle(&sides, m, way(m), lo.c) else { return Err(stuck(&now)) };
                if (0..2).all(|w| self.stays(&sides[w], &at, w) == Stay::On) {
                    lo = at;
                } else {
                    hi = at;
                }
            }
            let which = usize::from(self.stays(&sides[0], &hi, 0) == Stay::On);
            let (change, at) = self.change(way, &sides, which, now, hi, end, early)?;
            let k = out.len() - 1;
            // Two changes at one place are one change, with nothing between.
            if (at.s - now.s).abs() > 1e-9 || out[k].places.len() > 1 {
                if (at.s - now.s).abs() <= 1e-9 {
                    out[k].places.pop();
                }
                out[k].places.push(at);
            }
            if let Some(exit) = change.1 {
                exits[which] = Some(exit);
            }
            sides[which] = change.0;
            // Over an edge on either side it's tangent to nothing, and any arc between the two would do as well.
            if sides.iter().all(|x| matches!(x.on, On::Edge(_)) && !x.past) {
                return Err(self.no_fit("the ball is too big for the faces on both sides", self.chain.nearest(self.body, at.c)));
            }
            if out[k].places.len() > 1 {
                out.push(Stretch { sides, places: vec![at] });
            } else {
                out[k] = Stretch { sides, places: vec![at] };
            }
            now = at;
            h = step * 0.25;
        }
        Err(stuck(&now))
    }

    /// What a side goes over to where it leaves what it's on, and the place exactly there.
    #[allow(clippy::type_complexity, clippy::too_many_arguments)]
    fn change(&self, way: &Way, sides: &[Side; 2], which: usize, before: Place, after: Place, end: Option<(usize, f64)>, early: bool) -> Result<((Side, Option<Exit>), Place)> {
        let x = sides[which];
        let q = after.at[which];
        let say = |why: &str| self.no_fit(why, self.chain.nearest(self.body, after.c));
        let ending = |g: usize| -> bool {
            let Some((v, at)) = end else { return false };
            let e = &self.body.edges[g];
            e.v0 == v || e.v1 == v || (after.s - at) * (after.s - before.s).signum() > -1e-9 || early && self.body.vertices[v].dist(q) < 4.0 * self.r
        };
        match x.on {
            On::Face(f) => {
                let (g, _, d) = self.border(f, q).ok_or_else(|| Error::Internal("a face with no edges".into()))?;
                if d > 1e-5 {
                    return Err(say("the ball leaves a face where it has no edge"));
                }
                if self.chain.elements.iter().any(|e| e.edge == g) {
                    return Err(say("the ball comes back to the edge"));
                }
                // Exactly where it's on the edge.
                let across = |p: &Place| -> Option<f64> {
                    let e = &self.body.edges[g];
                    let (t, _) = e.curve.closest(p.at[which], e.t0, e.t1);
                    Some((p.at[which] - e.curve.eval(t)).dot(self.off_face(f, g, t)?))
                };
                let (mut lo, mut hi) = (before, after);
                // It can start right on the edge, to rounding.
                let on_it = across(&lo).is_some_and(|d| d > 0.0 && d < 2.0 * ON);
                if on_it {
                    hi = lo;
                } else if across(&hi).is_none_or(|d| d <= 0.0) || across(&lo).is_none_or(|d| d > 0.0) {
                    return Err(say("the ball leaves a face right at a corner of it"));
                }
                for _ in 0..70 {
                    let m = (lo.s + hi.s) / 2.0;
                    if m == lo.s || m == hi.s {
                        break;
                    }
                    let Some(at) = self.settle(sides, m, way(m), lo.c) else { return Err(say("the ball can't roll on")) };
                    if across(&at).is_some_and(|d| d <= 0.0) {
                        lo = at;
                    } else {
                        hi = at;
                    }
                }
                let mut at = lo;
                let e = &self.body.edges[g];
                let (t2, d) = e.curve.closest(at.at[which], e.t0, e.t1);
                if d > 1e-8 * (1.0 + self.r) {
                    return Err(say("the ball leaves a face right at a corner of it"));
                }
                at.t[which] = t2;
                let beyond = self.other_face(g, f).ok_or_else(|| say("the ball runs off a face onto the same one"))?;
                if !is_sharp_near(self.body, self.uses, g, at.at[which]) {
                    return Ok(((Side { on: On::Face(beyond), from: beyond, past: false }, None), at));
                }
                if ending(g) {
                    let exit = Exit { edge: g, s: at.s, p: at.at[which], beyond };
                    return Ok(((Side { on: On::Face(f), from: f, past: true }, Some(exit)), at));
                }
                Ok(((Side { on: On::Edge(g), from: f, past: false }, None), at))
            }
            On::Edge(g) => {
                let beyond = self.other_face(g, x.from).ok_or_else(|| say("the ball rides on an edge with one face"))?;
                match self.stays(&x, &after, which) {
                    Stay::Back => Ok(((Side { on: On::Face(x.from), from: x.from, past: false }, None), after)),
                    Stay::Over => Ok(((Side { on: On::Face(beyond), from: beyond, past: false }, None), after)),
                    _ => {
                        let e = &self.body.edges[g];
                        let v = if after.t[which] - e.t0 < e.t1 - after.t[which] { e.v0 } else { e.v1 };
                        let next: Vec<usize> = (0..self.body.edges.len()).filter(|&k| k != g && (self.body.edges[k].v0 == v || self.body.edges[k].v1 == v)).collect();
                        let way_out = -leaving(self.body, g, v);
                        let mut at = after;
                        at.t[which] = if e.v0 == v { e.t0 } else { e.t1 };
                        at.at[which] = self.body.vertices[v];
                        // On along the same border, where that's smooth.
                        let same = |f: usize| f == x.from || out_normal(&self.body.faces[f], at.at[which]).dot(out_normal(&self.body.faces[x.from], at.at[which])) > 1.0 - 1e-9;
                        let on = next.iter().filter(|&&k| leaving(self.body, k, v).dot(way_out) > 1.0 - 1e-9 && is_sharp(self.body, self.uses, k)).find_map(|&k| Some((k, self.uses[k].iter().map(|u| u.0).find(|f| same(*f))?)));
                        if let Some((k, f)) = on {
                            return Ok(((Side { on: On::Edge(k), from: f, past: false }, None), at));
                        }
                        // By an open end, the face across the edge's end cuts it.
                        if ending(g) {
                            let across: Vec<usize> = next.iter().flat_map(|&k| self.uses[k].iter().map(|u| u.0)).filter(|f| *f != x.from && *f != beyond).collect();
                            if let Some(&h) = across.first().filter(|h| across.iter().all(|x| x == *h)) {
                                let exit = Exit { edge: g, s: at.s, p: at.at[which], beyond: h };
                                return Ok(((Side { past: true, ..x }, Some(exit)), at));
                            }
                        }
                        Err(say("the ball runs off the end of an edge it rolls over"))
                    }
                }
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Stay {
    On,
    Off,
    Back,
    Over,
    PastEnd,
}

/// Whether an edge is sharp at a point along it.
fn is_sharp_near(body: &Body, uses: &[Vec<(usize, usize, usize, bool)>], g: usize, p: Vec3) -> bool {
    let [a, b] = uses[g].as_slice() else { return true };
    let (na, nb) = (out_normal(&body.faces[a.0], p), out_normal(&body.faces[b.0], p));
    na.dot(nb) < 0.0 || na.cross(nb).norm() > 1e-6
}

/// One piece of the blend: the supports on either side, how far along it goes, and its surface. A side can end partway
/// along it, by an open end.
struct Piece {
    sides: [Side; 2],
    lo: f64,
    hi: f64,
    places: Vec<Place>,
    /// Where its sides end, if they do.
    stops: Vec<f64>,
    made: Option<Made>,
}

struct Made {
    surface: Surface,
    /// For a fitted one, which place along the chain each place along the patch is at.
    #[allow(clippy::type_complexity)]
    along: Option<(Arc<Patch>, Vec<(f64, f64)>)>,
    /// The curves its sides run on, for one that's exact.
    curves: [Option<Curve>; 2],
}

/// A place on the way round an open end of the blend: how far across, how far along, and where that is.
type Step = (f64, f64, Vec3);

#[derive(Clone, Copy, Debug, PartialEq)]
enum Node {
    Side(usize),
    /// On an edge between two faces.
    Border(usize, Vec3),
    /// On the arc between two pieces.
    Arc(usize, f64, Vec3),
}

struct Leg {
    piece: usize,
    face: usize,
    steps: Vec<Step>,
    ends: [Node; 2],
}

/// Fillets one chain with a ball that rolls over what it comes to.
pub(crate) fn blend_rolling(body: &Body, edges: &[usize], r: f64, feature: u32) -> Result<Body> {
    let uses = body.edge_uses();
    let mut at_vertex: Vec<Vec<usize>> = vec![Vec::new(); body.vertices.len()];
    for (i, e) in body.edges.iter().enumerate() {
        at_vertex[e.v0].push(i);
        at_vertex[e.v1].push(i);
    }
    let chains = chains_of(body, edges, &uses, &at_vertex)?;
    let [chain] = chains.as_slice() else {
        return Err(Error::Unsupported("a ball rolls along one chain of edges at a time".into()));
    };
    let index = Index::new(body);
    let side = side_of(body, chain)?;
    let ball = Roller { body, index: &index, uses: &uses, chain, r, side };
    let mut why = None;
    // First with every sharp edge that doesn't touch the end rolled over, then with those near the end cutting it.
    for early in [false, true] {
        if early && chain.closed {
            break;
        }
        match ball.make(early, feature, &chains) {
            Ok(out) => return Ok(out),
            Err(e) => why = why.or(Some(e)),
        }
    }
    Err(why.unwrap_or_else(|| Error::Internal("a ball didn't roll".into())).at(chain.middle(body)))
}

impl<'a> Roller<'a> {
    fn make(&self, early: bool, feature: u32, chains: &[Chain]) -> Result<Body> {
        let (mut pieces, exits) = self.pieces(early)?;
        for p in &mut pieces {
            p.made = Some(self.surface_of(p)?);
        }
        let mut ways: [Option<Vec<Leg>>; 2] = [None, None];
        if !self.chain.closed {
            for (k, e) in exits.iter().enumerate() {
                let [Some(a), Some(b)] = e else { return Err(self.no_fit("the ball never leaves the faces beside it at an end", self.on_chain(if k == 0 { 0.0 } else { self.n() }).0)) };
                ways[k] = Some(self.way_round(&pieces, a, b).map_err(|e| e.at(self.on_chain(if k == 0 { 0.0 } else { self.n() }).0))?);
            }
        }
        self.is_clear(&pieces, &ways)?;
        self.put_in(&pieces, &exits, &ways, feature, chains)
    }

    /// The stretches between changes of support, from one open end to the other, or once round.
    #[allow(clippy::type_complexity)]
    fn pieces(&self, early: bool) -> Result<(Vec<Piece>, [[Option<Exit>; 2]; 2])> {
        let n = self.n();
        for (k, e) in self.chain.elements.iter().enumerate() {
            let next = match self.chain.elements.get(k + 1) {
                Some(x) => x,
                None if self.chain.closed => &self.chain.elements[0],
                None => break,
            };
            if e.tangent(self.body, 1.0).cross(next.tangent(self.body, 0.0)).norm() > 1e-6 {
                return Err(Error::Unsupported("a chain that bends where two edges meet needs a corner blend".into()).at(self.body.vertices[e.end]));
            }
        }
        let mut why: Option<Error> = None;
        let longest = (0..self.chain.elements.len()).max_by(|a, b| self.body.edges[self.chain.elements[*a].edge].length().total_cmp(&self.body.edges[self.chain.elements[*b].edge].length())).unwrap_or(0);
        for part in [0.5, 0.37, 0.63, 0.2, 0.8, 0.07, 0.93] {
            match self.pieces_from(longest, part, early) {
                Ok(x) => return Ok(x),
                Err(e) => {
                    // Stuck at the same place from two starts, it's stuck there from all of them.
                    let same = why.as_ref().and_then(Error::place).zip(e.place()).is_some_and(|(a, b)| a.dist(b) < 0.01 * self.r);
                    why = why.or(Some(e));
                    if same {
                        break;
                    }
                }
            }
        }
        Err(why.unwrap_or_else(|| self.no_fit("the ball has nowhere to start", self.on_chain(n / 2.0).0)))
    }

    #[allow(clippy::type_complexity)]
    fn pieces_from(&self, element: usize, part: f64, early: bool) -> Result<(Vec<Piece>, [[Option<Exit>; 2]; 2])> {
        let (body, r, n) = (self.body, self.r, self.n());
        let e = &self.chain.elements[element];
        let s0 = element as f64 + part;
        let (p, t) = self.on_chain(s0);
        let refuse = || self.no_fit("the ball has nowhere to start", p);
        // It grows where it is, from next to nothing.
        let side = |f: usize| Side { on: On::Face(f), from: f, past: false };
        let grown = |g: f64| (p, t, r * g);
        let small = 1e-3;
        let (na, nb) = (out_normal(&body.faces[e.left], p), out_normal(&body.faces[e.right], p));
        let off = self.side * r * small;
        let near = p + solve3(na, nb, t, off, off, 0.0).ok_or_else(refuse)?;
        let first = self.settle(&[side(e.left), side(e.right)], small, grown(small), near).ok_or_else(refuse)?;
        let mut none = [None, None];
        let grow = self.roll(&grown, first, [side(e.left), side(e.right)], 1.0, 0.02, None, &mut none, false)?;
        let full = grow.last().ok_or_else(refuse)?;
        let mut start = *full.places.last().ok_or_else(refuse)?;
        start.s = s0;
        let sides = full.sides;
        let way = |s: f64| {
            let (p, t) = self.on_chain(s);
            (p, t, r)
        };
        let length = body.edges[e.edge].length();
        let step = (0.1 * r / length).min(1.0 / 24.0);
        let mut exits = [[None, None], [None, None]];
        let mut list: Vec<Stretch>;
        if self.chain.closed {
            list = self.roll(&way, start, sides, s0 + n, step, None, &mut exits[1], false)?;
            let last = list.last().ok_or_else(refuse)?;
            let back = last.places[last.places.len() - 1];
            if back.c.dist(start.c) > 1e-8 * (1.0 + r) || (0..2).any(|w| last.sides[w].on != sides[w].on) {
                return Err(self.no_fit("the ball doesn't come back to where it started", p));
            }
            // The last stretch and the first are one.
            if list.len() > 1 {
                let mut tail = list.pop().ok_or_else(refuse)?;
                for q in &mut tail.places {
                    q.s -= n;
                }
                tail.places.pop();
                tail.places.append(&mut list[0].places);
                list[0].places = tail.places;
            }
        } else {
            let v = |k: usize| if k == 0 { (self.chain.elements[0].start, 0.0) } else { (self.chain.elements[self.chain.elements.len() - 1].end, n) };
            let mut back = self.to_the_end(&way, start, sides, step, v(0), &mut exits[0], early)?;
            let on = self.to_the_end(&way, start, sides, step, v(1), &mut exits[1], early)?;
            back.reverse();
            for s in &mut back {
                s.places.reverse();
            }
            let last = back.len() - 1;
            let mut on = on.into_iter();
            if let Some(first) = on.next() {
                back[last].places.extend(first.places.into_iter().skip(1));
                back[last].sides = first.sides;
            }
            back.extend(on);
            list = back;
        }
        // Where a side only ends, the piece goes on.
        let mut pieces: Vec<Piece> = Vec::new();
        for s in list {
            let (lo, hi) = (s.places[0].s, s.places[s.places.len() - 1].s);
            if let Some(p) = pieces.last_mut() {
                if (0..2).all(|w| p.sides[w].on == s.sides[w].on && p.sides[w].from == s.sides[w].from) {
                    if (0..2).any(|w| p.sides[w].past != s.sides[w].past) {
                        p.stops.push(lo);
                    }
                    p.hi = hi;
                    p.places.extend(s.places.into_iter().skip(1));
                    for w in 0..2 {
                        p.sides[w].past |= s.sides[w].past;
                    }
                    continue;
                }
            }
            pieces.push(Piece { sides: s.sides, lo, hi, places: s.places, stops: Vec::new(), made: None });
        }
        pieces.retain(|p| p.places.len() > 1 && p.hi - p.lo > 1e-9);
        if self.chain.closed {
            // A face can't go all the way round.
            while pieces.len() < 2 {
                let p = pieces.pop().ok_or_else(refuse)?;
                let k = p.places.len() / 2;
                let mid = p.places[k].s;
                pieces.push(Piece { sides: p.sides, lo: p.lo, hi: mid, places: p.places[..=k].to_vec(), stops: Vec::new(), made: None });
                pieces.push(Piece { sides: p.sides, lo: mid, hi: p.hi, places: p.places[k..].to_vec(), stops: Vec::new(), made: None });
            }
        }
        Ok((pieces, exits))
    }

    /// Rolls to an open end and on, until both sides have ended and some way more.
    #[allow(clippy::too_many_arguments)]
    fn to_the_end(&self, way: &Way, start: Place, sides: [Side; 2], step: f64, end: (usize, f64), exits: &mut [Option<Exit>; 2], early: bool) -> Result<Vec<Stretch>> {
        let dir = if end.1 == 0.0 { -1.0 } else { 1.0 };
        let mut list = self.roll(way, start, sides, end.1, step, Some(end), exits, early)?;
        let mut more = 0;
        while more < 8 {
            let done = exits.iter().all(Option::is_some);
            let last = list.last().map(|l| (l.sides, l.places[l.places.len() - 1]));
            let Some((sides, at)) = last else { break };
            if (at.s - end.1) * dir < -1e-9 {
                // It got as far as it goes before the end.
                break;
            }
            let on = self.roll(way, at, sides, at.s + dir, 0.1, Some(end), exits, early);
            match on {
                Ok(on) => list.extend(on),
                Err(_) if done => break,
                Err(e) => return Err(e),
            }
            more = if done { more + 4 } else { more + 1 };
        }
        Ok(list)
    }

    fn piece_at(&self, pieces: &[Piece], s: f64) -> usize {
        pieces.iter().position(|p| s <= p.hi).unwrap_or(pieces.len() - 1)
    }

    /// The ball at a place along a piece.
    fn at(&self, p: &Piece, s: f64) -> Option<Place> {
        let k = p.places.partition_point(|x| x.s < s).min(p.places.len() - 1);
        let near = if k > 0 && (p.places[k - 1].s - s).abs() < (p.places[k].s - s).abs() { k - 1 } else { k };
        if p.places[near].s == s {
            return Some(p.places[near]);
        }
        let (q, t) = self.on_chain(s);
        self.settle(&p.sides, s, (q, t, self.r), p.places[near].c)
    }

    /// A point of the blend, across from its left side at 0 to its right at 1.
    fn point(&self, pieces: &[Piece], u: f64, s: f64) -> Option<Vec3> {
        let at = self.at(&pieces[self.piece_at(pieces, s)], s)?;
        Some(across_arc(&at, u))
    }

    fn surface_of(&self, p: &Piece) -> Result<Made> {
        if let Some(made) = self.exact(p) {
            return Ok(made);
        }
        let too_big = |s: f64| self.no_fit("the ball can't be followed", self.on_chain(s).0);
        // Stations, twice as many each time, with one wherever a side ends or one edge gives way to the next.
        let mut stops = vec![p.lo];
        stops.extend(p.stops.iter().copied());
        stops.extend((p.lo.ceil() as i64..=p.hi.floor() as i64).map(|k| k as f64));
        stops.push(p.hi);
        stops.sort_by(f64::total_cmp);
        stops.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
        if stops[stops.len() - 1] != p.hi {
            let k = stops.len() - 1;
            stops[k] = p.hi;
        }
        let mut each = 4;
        let mut worst = f64::INFINITY;
        while each * (stops.len() - 1) <= MAX_STATIONS {
            let mut list: Vec<f64> = vec![stops[0]];
            let mut breaks = Vec::new();
            for w in stops.windows(2) {
                list.extend((1..=each).map(|k| if k == each { w[1] } else { w[0] + (w[1] - w[0]) * k as f64 / each as f64 }));
                breaks.push(list.len() - 1);
            }
            breaks.pop();
            let places: Vec<Place> = list.iter().map(|s| self.at(p, *s).ok_or_else(|| too_big(*s))).collect::<Result<_>>()?;
            let stations: Vec<Station> = places.iter().map(|x| self.section(x).ok_or_else(|| too_big(x.s))).collect::<Result<_>>()?;
            let mut params = vec![0.0];
            for w in stations.windows(2) {
                let gap = w[0].mid.dist(w[1].mid);
                if gap <= 1e-9 || gap.is_nan() {
                    return Err(too_big(p.lo));
                }
                params.push(params[params.len() - 1] + gap);
            }
            each *= 2;
            let Ok(patch) = patch_through(&stations, &params, &breaks) else { continue };
            worst = 0.0;
            for k in 0..params.len() - 1 {
                let v = (params[k] + params[k + 1]) / 2.0;
                for w in 0..2 {
                    let q = patch.eval(w as f64, v);
                    let d = match p.sides[w].on {
                        On::Face(f) => out_sdf(&self.body.faces[f], q).abs(),
                        On::Edge(g) => {
                            let c = &self.body.edges[g].curve;
                            c.eval(self.foot(g, q, p.sides[w].past)).dist(q)
                        }
                    };
                    worst = f64::max(worst, d);
                }
            }
            if worst <= FIT {
                let along = params.iter().copied().zip(list).collect();
                let patch = Arc::new(patch);
                return Ok(Made { surface: Surface::Free { frame: Frame::WORLD, patch: patch.clone() }, along: Some((patch, along)), curves: [None, None] });
            }
        }
        Err(Error::NearDegenerate(format!("a ball's way could only be followed to {worst:.1e}")).at(self.on_chain((p.lo + p.hi) / 2.0).0))
    }

    /// The section where the ball touches both sides.
    fn section(&self, x: &Place) -> Option<Station> {
        let (a, b) = ((x.at[0] - x.c).normalized(), (x.at[1] - x.c).normalized());
        let half = 0.5 * a.cross(b).norm().atan2(a.dot(b));
        if !(1e-3..=87f64.to_radians()).contains(&half) {
            return None;
        }
        let w = half.cos();
        let across = (a + b).normalized();
        Some(Station { section: vec![Hom::of(x.at[0], 1.0), Hom::of(x.c + across * (self.r / w), w), Hom::of(x.at[1], 1.0)], mid: x.c + across * self.r, center: x.c })
    }

    /// The surface as a cylinder or a torus, where the ball's centre goes along a line or round a circle and what it touches
    /// does too.
    fn exact(&self, p: &Piece) -> Option<Made> {
        const LOOKS: usize = 12;
        let places: Vec<Place> = (0..=LOOKS).map(|k| self.at(p, p.lo + (p.hi - p.lo) * k as f64 / LOOKS as f64)).collect::<Option<_>>()?;
        if places.iter().any(|x| self.section(x).is_none()) {
            return None;
        }
        let of = |get: &dyn Fn(&Place) -> Vec3| places.iter().map(get).collect::<Vec<Vec3>>();
        let centers = of(&|x| x.c);
        let sides = [of(&|x| x.at[0]), of(&|x| x.at[1])];
        let small = 1e-9 * (1.0 + self.r);
        if let Some((o, d)) = line_of(&centers, small) {
            let curve = |k: usize| line_of(&sides[k], small).map(|(o, d)| Curve::Line { origin: o, dir: d });
            let curves = [curve(0)?, curve(1)?];
            let surface = Surface::Cylinder { frame: Frame::new(o, d, d.any_perpendicular()), radius: self.r };
            return Some(Made { surface, along: None, curves: curves.map(Some) });
        }
        let (o, z, major) = circle_of(&centers, small)?;
        // Smaller than the ball, the ring goes through itself.
        if major <= self.r * (1.0 + 1e-6) {
            return None;
        }
        // Which way it goes round, the curves on it go too.
        let z = if (centers[0] - o).cross(centers[1] - o).dot(z) < 0.0 { -z } else { z };
        let x = (centers[0] - o).normalized();
        let curve = |k: usize| -> Option<Curve> {
            let q = &sides[k];
            let h = (q[0] - o).dot(z);
            let on = o + z * h;
            let radius = q[0].dist(on);
            let fine = radius > 1e-6 && q.iter().all(|p| ((*p - o).dot(z) - h).abs() < small && (p.dist(on) - radius).abs() < small);
            fine.then(|| Curve::Circle { frame: Frame::new(on, z, x), radius })
        };
        let curves = [curve(0)?, curve(1)?];
        Some(Made { surface: Surface::Torus { frame: Frame::new(o, z, x), major, minor: self.r }, along: None, curves: curves.map(Some) })
    }

    /// From where the left side ends round the end of the blend to where the right side does, along what's there.
    fn way_round(&self, pieces: &[Piece], a: &Exit, b: &Exit) -> Result<Vec<Leg>> {
        const ACROSS: usize = 32;
        let refuse = |why: &str| Error::Unsupported(format!("a ball's end can't be cut there: {why}"));
        let mut h = a.beyond;
        let mut now: Step = (0.0, a.s, a.p);
        let mut legs: Vec<Leg> = Vec::new();
        let mut steps = vec![now];
        let mut from = Node::Side(0);
        let mut slope = 0.0;
        let off = |f: usize, u: f64, s: f64| self.point(pieces, u, s).map(|q| self.body.faces[f].surface.sdf(q));
        // Where the blend meets a face's surface, at some way across, near a place along.
        let meets = |f: usize, u: f64, near: f64| -> Option<Step> {
            let (mut x, mut fx) = (near, off(f, u, near)?);
            let mut y = near + 1e-4;
            let mut fy = off(f, u, y)?;
            for _ in 0..60 {
                if fy.abs() < 1e-12 * (1.0 + self.r) || (y - x).abs() < 1e-15 {
                    break;
                }
                if fy == fx {
                    return None;
                }
                let step = (-fy * (y - x) / (fy - fx)).clamp(-0.2, 0.2);
                (x, fx) = (y, fy);
                y += step;
                fy = off(f, u, y)?;
            }
            (fy.abs() < 1e-9).then_some(())?;
            Some((u, y, self.point(pieces, u, y)?))
        };
        let done = |f: usize, at: &Step| f == b.beyond && at.2.dist(b.p) < 1e-6;
        for _ in 0..8 * ACROSS {
            let u = (now.0 + 1.0 / ACROSS as f64).min(1.0);
            let next = meets(h, u, now.1 + slope * (u - now.0)).ok_or_else(|| refuse("the blend doesn't get as far as what's across it"))?;
            let on = |x: &Step, f: usize| self.index.locate_on_face(f, x.2, ON) != FaceLoc::Outside;
            if on(&next, h) || done(h, &next) {
                slope = (next.1 - now.1) / (next.0 - now.0);
                now = next;
                steps.push(now);
                if now.0 >= 1.0 {
                    if !done(h, &now) {
                        return Err(refuse("the ways round from its two sides don't meet"));
                    }
                    legs.push(Leg { piece: 0, face: h, steps, ends: [from, Node::Side(1)] });
                    return self.by_piece(pieces, legs);
                }
                continue;
            }
            // Over the face's border.
            let (mut lo, mut hi) = (now, next);
            let half = |lo: &Step, hi: &Step| meets(h, (lo.0 + hi.0) / 2.0, (lo.1 + hi.1) / 2.0).ok_or_else(|| refuse("it can't be followed"));
            for _ in 0..60 {
                let m = half(&lo, &hi)?;
                if on(&m, h) {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            let (g, ..) = self.border(h, hi.2).ok_or_else(|| refuse("a face has no edges"))?;
            let e = &self.body.edges[g];
            let across = |x: &Step| -> f64 {
                let (t, _) = e.curve.closest(x.2, e.t0, e.t1);
                self.off_face(h, g, t).map_or(0.0, |w| (x.2 - e.curve.eval(t)).dot(w))
            };
            lo = now;
            for _ in 0..60 {
                let m = half(&lo, &hi)?;
                if across(&m) <= 0.0 {
                    lo = m;
                } else {
                    hi = m;
                }
            }
            let x = lo;
            if e.curve.closest(x.2, e.t0, e.t1).1 > 1e-7 {
                return Err(refuse("it leaves a face right at a corner"));
            }
            if g == b.edge && x.2.dist(b.p) < 1e-6 && h == b.beyond {
                steps.push((1.0, b.s, b.p));
                legs.push(Leg { piece: 0, face: h, steps, ends: [from, Node::Side(1)] });
                return self.by_piece(pieces, legs);
            }
            if x.2.dist(steps[0].2) < 1e-7 {
                return Err(refuse("the face across it doesn't reach that far"));
            }
            steps.push(x);
            let node = Node::Border(g, x.2);
            legs.push(Leg { piece: 0, face: h, steps, ends: [from, node] });
            h = self.other_face(g, h).ok_or_else(|| refuse("an edge has one face"))?;
            from = node;
            now = x;
            slope = 0.0;
            steps = vec![now];
        }
        Err(refuse("it goes over too many faces"))
    }

    /// Cuts the legs of a way round where they go from one piece of the blend to the next.
    fn by_piece(&self, pieces: &[Piece], legs: Vec<Leg>) -> Result<Vec<Leg>> {
        let mut out = Vec::new();
        for leg in legs {
            let mut steps = vec![leg.steps[0]];
            let mut from = leg.ends[0];
            let mid = |a: &Step, b: &Step| self.piece_at(pieces, (a.1 + b.1) / 2.0);
            for w in leg.steps.windows(2) {
                let (pa, pb) = (self.piece_at(pieces, w[0].1), self.piece_at(pieces, w[1].1));
                if pa != pb {
                    if pa.abs_diff(pb) != 1 {
                        return Err(Error::Unsupported("a ball's end is cut where its blend changes twice".into()));
                    }
                    let k = pa.max(pb);
                    let s = pieces[k].lo;
                    // Along the arc between them, where that crosses the face.
                    let face = &self.body.faces[leg.face].surface;
                    let at = self.at(&pieces[k - 1], s).ok_or_else(|| Error::Internal("a ball isn't where it was".into()))?;
                    let (mut lo, mut hi) = (w[0].0, w[1].0);
                    let flo = face.sdf(across_arc(&at, lo));
                    if flo * face.sdf(across_arc(&at, hi)) > 0.0 {
                        return Err(Error::NearDegenerate("a ball's end is cut right along where its blend changes".into()));
                    }
                    for _ in 0..60 {
                        let m = (lo + hi) / 2.0;
                        if face.sdf(across_arc(&at, m)) * flo > 0.0 {
                            lo = m;
                        } else {
                            hi = m;
                        }
                    }
                    let q = across_arc(&at, lo);
                    let node = Node::Arc(k, lo, q);
                    steps.push((lo, s, q));
                    out.push(Leg { piece: pa, face: leg.face, steps, ends: [from, node] });
                    steps = vec![(lo, s, q)];
                    from = node;
                }
                steps.push(w[1]);
            }
            let piece = mid(&steps[0], &steps[steps.len() - 1]);
            out.push(Leg { piece, face: leg.face, steps, ends: [from, leg.ends[1]] });
        }
        Ok(out)
    }

    /// Whether the blend is inside the part on a convex edge and outside it on a concave one, all over.
    fn is_clear(&self, pieces: &[Piece], ways: &[Option<Vec<Leg>>; 2]) -> Result<()> {
        let along = |w: &Option<Vec<Leg>>| -> Vec<f64> { w.iter().flatten().flat_map(|l| l.steps.iter().map(|x| x.1)).collect() };
        let from = along(&ways[0]).into_iter().fold(pieces[0].lo, f64::max);
        let to = along(&ways[1]).into_iter().fold(pieces[pieces.len() - 1].hi, f64::min);
        for p in pieces {
            let (lo, hi) = (p.lo.max(from), p.hi.min(to));
            if hi <= lo {
                continue;
            }
            let many = ((hi - lo) / (p.hi - p.lo) * p.places.len() as f64).ceil().clamp(4.0, 40.0) as usize;
            for k in 0..many {
                let s = lo + (hi - lo) * (k as f64 + 0.5) / many as f64;
                let Some(at) = self.at(p, s) else { continue };
                for u in [0.15, 0.5, 0.85] {
                    let q = across_arc(&at, u);
                    let loc = self.index.locate_in_body(q);
                    if loc == if self.side < 0.0 { BodyLoc::Outside } else { BodyLoc::Inside } {
                        return Err(self.no_fit("it runs through another part of the body", self.chain.nearest(self.body, q)));
                    }
                }
            }
        }
        Ok(())
    }
}

/// The body as it's being changed: its edges cut where the blend meets them.
struct Cutting<'a> {
    body: &'a Body,
    work: Body,
    cuts: HashMap<usize, Vec<(f64, usize)>>,
    /// Vertices the blend's outline goes through, which what's taken out ends at.
    kept: Vec<usize>,
}

impl Cutting<'_> {
    /// A vertex on an edge, a new one unless it's at one of its ends.
    fn on_edge(&mut self, g: usize, p: Vec3) -> Result<usize> {
        let e = &self.body.edges[g];
        for v in [e.v0, e.v1] {
            if self.body.vertices[v].dist(p) < 1e-6 {
                self.kept.push(v);
                return Ok(v);
            }
        }
        let (t, d) = e.curve.closest(p, e.t0, e.t1);
        if d > 4e-7 {
            return Err(Error::NearDegenerate(format!("a ball's outline is {d:.1e} off the edge it crosses")).at(p));
        }
        let list = self.cuts.entry(g).or_default();
        if let Some(x) = list.iter().find(|x| self.work.vertices[x.1].dist(p) < 1e-6) {
            return Ok(x.1);
        }
        let v = self.work.add_vertex(p);
        list.push((t, v));
        self.kept.push(v);
        Ok(v)
    }
}

impl<'a> Roller<'a> {
    /// Takes what's enclosed out of the faces and puts the pieces in.
    fn put_in(&self, pieces: &[Piece], exits: &[[Option<Exit>; 2]; 2], ways: &[Option<Vec<Leg>>; 2], feature: u32, chains: &[Chain]) -> Result<Body> {
        let body = self.body;
        let closed = self.chain.closed;
        let count = pieces.len();
        let made = |k: usize| pieces[k].made.as_ref().ok_or_else(|| Error::Internal("a piece has no surface".into()));
        let lost = |what: &str| Error::Internal(format!("a ball's {what} went missing"));
        let mut cut = Cutting { body, work: body.clone(), cuts: HashMap::default(), kept: Vec::new() };
        // How far each side goes, from one end to the other.
        let reach = |w: usize| -> (f64, f64) { (exits[0][w].map_or(f64::NEG_INFINITY, |e| e.s), exits[1][w].map_or(f64::INFINITY, |e| e.s)) };
        // The vertices where each side goes from one piece to the next, by the piece after. Piece 0's are the ones all the way
        // round, on a closed chain, and an open chain hasn't any there.
        let mut joints: Vec<[Option<usize>; 2]> = vec![[None, None]; count];
        // Where a side goes over a smooth edge onto the next face: the edge, the vertex, and which way what's taken out lies.
        let mut inward: Vec<(usize, usize, Vec3)> = Vec::new();
        for k in usize::from(!closed)..count {
            let (before, after) = (&pieces[(k + count - 1) % count], &pieces[k]);
            let at = after.places[0];
            #[allow(clippy::needless_range_loop)]
            for w in 0..2 {
                let (lo, hi) = reach(w);
                if !(at.s > lo && at.s < hi) {
                    continue;
                }
                let q = at.at[w];
                joints[k][w] = Some(match (before.sides[w].on, after.sides[w].on) {
                    (On::Edge(g), On::Edge(h)) if g != h => {
                        let v = cut.on_edge(g, q)?;
                        if cut.on_edge(h, q)? != v {
                            return Err(lost("way from one edge to the next"));
                        }
                        v
                    }
                    (On::Edge(g), _) | (_, On::Edge(g)) => cut.on_edge(g, q)?,
                    (On::Face(f), On::Face(h)) if f != h => {
                        let shared = body.faces[f].loops.iter().flatten().map(|c| c.edge).filter(|g| self.other_face(*g, f) == Some(h));
                        let off = |g: usize| body.edges[g].curve.closest(q, body.edges[g].t0, body.edges[g].t1).1;
                        let g = shared.min_by(|a, b| off(*a).total_cmp(&off(*b))).ok_or_else(|| lost("way from one face to the next"))?;
                        let v = cut.on_edge(g, q)?;
                        let (n, to) = ((q - at.c).normalized(), at.at[1 - w] - q);
                        inward.push((g, v, (to - n * to.dot(n)).normalized()));
                        v
                    }
                    _ => {
                        let v = cut.work.add_vertex(q);
                        cut.kept.push(v);
                        v
                    }
                });
            }
        }
        let mut ends = [[None, None], [None, None]];
        for (k, e) in exits.iter().enumerate() {
            for (w, x) in e.iter().enumerate() {
                if let Some(x) = x {
                    ends[k][w] = Some(cut.on_edge(x.edge, x.p)?);
                }
            }
        }
        let mut loops: Vec<Vec<Coedge>> = vec![Vec::new(); count];
        let mut added: Vec<(usize, Coedge)> = Vec::new();
        // The ways round the ends, and where they cross from piece to piece.
        let mut crossed: Vec<Vec<(f64, usize)>> = vec![Vec::new(); count];
        for (k, way) in ways.iter().enumerate() {
            for leg in way.iter().flatten() {
                let mut vertex = |n: &Node, cut: &mut Cutting| -> Result<usize> {
                    match *n {
                        Node::Side(w) => ends[k][w].ok_or_else(|| lost("end")),
                        Node::Border(g, p) => cut.on_edge(g, p),
                        Node::Arc(j, u, p) => {
                            if let Some(x) = crossed[j].iter().find(|x| (x.0 - u).abs() < 1e-12) {
                                return Ok(x.1);
                            }
                            let v = cut.work.add_vertex(p);
                            crossed[j].push((u, v));
                            Ok(v)
                        }
                    }
                };
                let (a, b) = (vertex(&leg.ends[0], &mut cut)?, vertex(&leg.ends[1], &mut cut)?);
                let c = self.leg_edge(&mut cut.work, &made(leg.piece)?.surface, leg, a, b)?;
                // From left to right by where the chain starts, and the other way where it ends.
                loops[leg.piece].push(if k == 0 { c } else { c.flipped() });
                added.push((leg.face, if k == 0 { c.flipped() } else { c }));
            }
        }
        // Across from piece to piece, as much of the arc as isn't cut off.
        for k in usize::from(!closed)..count {
            let at = pieces[k].places[0];
            let mut stops: Vec<(f64, usize)> = crossed[k].clone();
            stops.extend(joints[k][0].map(|v| (0.0, v)));
            stops.extend(joints[k][1].map(|v| (1.0, v)));
            stops.sort_by(|a, b| a.0.total_cmp(&b.0));
            if !stops.len().is_multiple_of(2) {
                return Err(lost("arc's end"));
            }
            let (a, b) = (at.at[0] - at.c, at.at[1] - at.c);
            let frame = Frame::new(at.c, a.cross(b).normalized(), a.normalized());
            let angle = a.cross(b).norm().atan2(a.dot(b));
            for pair in stops.chunks(2) {
                let c = cut.work.add_edge(Curve::Circle { frame, radius: self.r }, angle * pair[0].0, angle * pair[1].0, pair[0].1, pair[1].1);
                loops[k].push(c);
                loops[(k + count - 1) % count].push(c.flipped());
            }
        }
        // Along the sides. Where it rolls over an edge, the edge itself, once it's cut.
        let mut ridden: Vec<(usize, usize, usize, usize, usize, usize)> = Vec::new();
        for (k, p) in pieces.iter().enumerate() {
            for w in 0..2 {
                let (lo, hi) = reach(w);
                let (from, to) = (p.lo.max(lo), p.hi.min(hi));
                if to <= from {
                    continue;
                }
                let va = if lo >= p.lo { ends[0][w] } else { joints[k][w] };
                let vb = if hi <= p.hi { ends[1][w] } else { joints[(k + 1) % count][w] };
                let (va, vb) = (va.ok_or_else(|| lost("start of a side"))?, vb.ok_or_else(|| lost("end of a side"))?);
                match p.sides[w].on {
                    On::Edge(g) => ridden.push((k, w, g, va, vb, p.sides[w].from)),
                    On::Face(f) => {
                        let made = made(k)?;
                        let (curve, ta, tb) = match (&made.along, &made.curves[w]) {
                            (Some((patch, along)), _) => {
                                let v = |s: f64| along.iter().min_by(|a, b| (a.1 - s).abs().total_cmp(&(b.1 - s).abs())).map_or(0.0, |x| x.0);
                                (Curve::Spline(Arc::new(patch.iso_curve(w as f64, true)?)), v(from), v(to))
                            }
                            (None, Some(curve)) => {
                                let (a, b) = (cut.work.vertices[va], cut.work.vertices[vb]);
                                let t = |q: Vec3| curve.closest(q, f64::NEG_INFINITY, f64::INFINITY).0;
                                match curve {
                                    Curve::Circle { frame, .. } => {
                                        let angle = |q: Vec3| (q - frame.origin).dot(frame.y).atan2((q - frame.origin).dot(frame.x)).rem_euclid(TAU);
                                        let (x, mut y) = (angle(a), angle(b));
                                        if y <= x {
                                            y += TAU;
                                        }
                                        (curve.clone(), x, y)
                                    }
                                    Curve::Line { origin, dir } => (curve.clone(), (a - *origin).dot(*dir), (b - *origin).dot(*dir)),
                                    _ => (curve.clone(), t(a), t(b)),
                                }
                            }
                            _ => return Err(lost("side")),
                        };
                        if tb <= ta || tb.is_nan() || ta.is_nan() {
                            return Err(self.no_fit("a side of it is too short", cut.work.vertices[va]));
                        }
                        let c = cut.work.add_edge(curve, ta, tb, va, vb);
                        loops[k].push(if w == 0 { c.flipped() } else { c });
                        added.push((f, if w == 0 { c } else { c.flipped() }));
                    }
                }
            }
        }
        // Every edge that's cut, in its parts.
        let Cutting { mut work, cuts, kept, .. } = cut;
        let mut parts: Vec<Vec<usize>> = (0..body.edges.len()).map(|g| vec![g]).collect();
        for (g, mut list) in cuts {
            list.sort_by(|a, b| a.0.total_cmp(&b.0));
            let e = body.edges[g].clone();
            let mut from = (e.t0, e.v0);
            let mut new = Vec::new();
            for to in list.into_iter().chain([(e.t1, e.v1)]) {
                new.push(work.add_edge(e.curve.clone(), from.0, to.0, from.1, to.1).edge);
                from = to;
            }
            parts[g] = new;
        }
        // Taken out: the chain's own edges, and all that hangs on them up to the blend's outline.
        let mut around: HashMap<usize, Vec<usize>> = HashMap::default();
        for &p in parts.iter().flatten() {
            around.entry(work.edges[p].v0).or_default().push(p);
            around.entry(work.edges[p].v1).or_default().push(p);
        }
        let mut gone = vec![false; work.edges.len()];
        let mut next: Vec<usize> = Vec::new();
        for e in &self.chain.elements {
            if parts[e.edge].len() > 1 {
                return Err(self.no_fit("it's cut on its own edge", e.point(body, 0.5)));
            }
            gone[e.edge] = true;
            next.extend([e.start, e.end]);
        }
        // An edge that's crossed twice, out and back, hangs on nothing of the chain's.
        for &(g, v, to) in &inward {
            for &p in &parts[g] {
                let e = &work.edges[p];
                let (t, way) = if e.v0 == v { (e.t0, 1.0) } else if e.v1 == v { (e.t1, -1.0) } else { continue };
                if !gone[p] && e.curve.derivative(t).normalized().dot(to) * way > 1e-6 {
                    gone[p] = true;
                    next.extend([e.v0, e.v1]);
                }
            }
        }
        while let Some(v) = next.pop() {
            if kept.contains(&v) {
                continue;
            }
            for &p in around.get(&v).into_iter().flatten() {
                if !gone[p] {
                    gone[p] = true;
                    next.extend([work.edges[p].v0, work.edges[p].v1]);
                }
            }
        }
        // An edge that's rolled over is the blend's now, in place of the face the ball came off.
        let mut dropped: Vec<(usize, usize)> = Vec::new();
        for (k, w, g, va, vb, near) in ridden {
            let part = parts[g].iter().copied().find(|p| [work.edges[*p].v0, work.edges[*p].v1] == [va, vb] || [work.edges[*p].v1, work.edges[*p].v0] == [va, vb]).ok_or_else(|| lost("edge it rolls over"))?;
            if gone[part] {
                return Err(self.no_fit("the edge it rolls over is taken away", work.edges[part].eval_mid()));
            }
            let c = Coedge { edge: part, reversed: work.edges[part].v0 != va };
            loops[k].push(if w == 0 { c.flipped() } else { c });
            dropped.push((near, part));
        }
        let mut faces: Vec<Face> = Vec::new();
        for (f, face) in body.faces.iter().enumerate() {
            let touched = added.iter().any(|a| a.0 == f) || dropped.iter().any(|d| d.0 == f) || face.loops.iter().flatten().any(|c| parts[c.edge].len() > 1 || gone[c.edge]);
            if !touched {
                faces.push(face.clone());
                continue;
            }
            let mut left: Vec<Coedge> = Vec::new();
            for c in face.loops.iter().flatten() {
                for &p in &parts[c.edge] {
                    if !gone[p] && !dropped.contains(&(f, p)) {
                        left.push(Coedge { edge: p, reversed: c.reversed });
                    }
                }
            }
            left.extend(added.iter().filter(|a| a.0 == f).map(|a| a.1));
            for loops in outlines(&work, &face.surface, face.flipped, left)? {
                faces.push(Face { loops, ..face.clone() });
            }
        }
        let first = &self.chain.elements[0];
        let mut between = vec![body.faces[first.left].tag, body.faces[first.right].tag];
        between.sort_unstable();
        between.dedup();
        let copies = [first.left, first.right].iter().map(|&f| &body.faces[f].origin.copies).max().cloned().unwrap_or_default();
        let origin = FaceOrigin { copies, between, also: Vec::new() };
        for (k, left) in loops.into_iter().enumerate() {
            let made = made(k)?;
            let flipped = made.along.is_none() && self.side > 0.0;
            for loops in outlines(&work, &made.surface, flipped, left)? {
                let chart = work.fit_face_chart(&made.surface, flipped, &loops);
                faces.push(Face { surface: made.surface.clone(), flipped, chart, loops, tag: FaceTag { feature, slot: SLOT_SEG_BASE + 1 }, origin: origin.clone() });
            }
        }
        work.faces = faces;
        let out = finish(work, Vec::new(), body, chains, self.index, &[], Kind::Fillet(self.r))?;
        let along: Vec<(Vec3, bool, bool)> = self.chain.elements.iter().map(|e| (e.point(body, 0.5), self.side < 0.0, true)).collect();
        crate::blend::check_blend(body, &out, &along, "fillet")?;
        Ok(out)
    }

    /// The edge along one leg of the way round an end.
    fn leg_edge(&self, work: &mut Body, surface: &Surface, leg: &Leg, a: usize, b: usize) -> Result<Coedge> {
        let third = &self.body.faces[leg.face].surface;
        let mut points = vec![work.vertices[a]];
        let last = leg.steps.len() - 1;
        for x in &leg.steps[1..last] {
            let near = |p: &Vec3| p.dist(x.2) < 1e-4;
            if near(&points[points.len() - 1]) || near(&work.vertices[b]) {
                continue;
            }
            points.push(refine_on_two(surface, third, x.2).ok_or_else(|| Error::NearDegenerate(format!("a blend meets a {} too close to tangent to cut it", third.name())).at(x.2))?);
        }
        points.push(work.vertices[b]);
        if points[0].dist(points[points.len() - 1]) < 1e-6 && points.len() == 2 {
            return Err(Error::NearDegenerate("a ball's end is cut by next to nothing of a face".into()).at(points[0]));
        }
        // A line, a circle or an ellipse where it's one.
        if let Some((curve, t0, t1)) = closed_form(&points, surface, third) {
            return Ok(if t0 < t1 { work.add_edge(curve, t0, t1, a, b) } else { work.add_edge(curve, t1, t0, b, a).flipped() });
        }
        let curve = sampled_from_points(points, surface, third)?;
        let end = match &curve {
            Curve::Sampled(c) => (c.points.len() - 1) as f64,
            _ => return Err(Error::Internal("a ball's end isn't sampled".into())),
        };
        Ok(work.add_edge(curve, 0.0, end, a, b))
    }
}

/// Sorts coedges into the outlines of faces, each with its holes: one face can be left in several parts, or not at all.
fn outlines(work: &Body, surface: &Surface, flipped: bool, mut left: Vec<Coedge>) -> Result<Vec<Vec<Vec<Coedge>>>> {
    let mut loops: Vec<Vec<Coedge>> = Vec::new();
    while !left.is_empty() {
        let mut lp = vec![left.remove(0)];
        loop {
            let at = work.end_vertex(lp[lp.len() - 1]);
            if at == work.start_vertex(lp[0]) {
                break;
            }
            let next: Vec<usize> = (0..left.len()).filter(|&k| work.start_vertex(left[k]) == at).collect();
            let [k] = next.as_slice() else {
                return Err(Error::NearDegenerate(format!("a ball's outline has {} ways on", next.len())).at(work.vertices[at]));
            };
            lp.push(left.remove(*k));
        }
        loops.push(lp);
    }
    let turns = |lp: &Vec<Coedge>| -> (f64, Vec<Vec2>) {
        let chart = work.fit_face_chart(surface, flipped, std::slice::from_ref(lp));
        let points: Vec<Vec2> = lp.iter().flat_map(|c| (0..16).map(move |k| (c, k as f64 / 16.0))).map(|(c, x)| surface.to_chart(&chart, work.coedge_point(*c, x))).collect();
        (crate::validate::polygon_area(&points) * if flipped { -1.0 } else { 1.0 }, points)
    };
    if loops.len() < 2 {
        return Ok(if loops.is_empty() { Vec::new() } else { vec![loops] });
    }
    let (outer, holes): (Vec<Vec<Coedge>>, Vec<Vec<Coedge>>) = loops.into_iter().partition(|lp| turns(lp).0 > 0.0);
    let mut faces: Vec<Vec<Vec<Coedge>>> = outer.into_iter().map(|lp| vec![lp]).collect();
    for hole in holes {
        let p = work.coedge_point(hole[0], 0.5);
        let holds = |lp: &Vec<Coedge>| {
            let chart = work.fit_face_chart(surface, flipped, std::slice::from_ref(lp));
            let q = surface.to_chart(&chart, p);
            let turned: f64 = lp
                .iter()
                .flat_map(|c| (0..16).map(move |k| surface_turn(work, surface, &chart, *c, k, q)))
                .sum();
            turned.abs() > PI
        };
        let into = faces.iter().position(|f| holds(&f[0])).ok_or_else(|| Error::NearDegenerate("a ball takes away what's round a hole".into()).at(p))?;
        faces[into].push(hole);
    }
    if faces.is_empty() {
        return Err(Error::NearDegenerate("a ball leaves a face with only holes".into()));
    }
    Ok(faces)
}

/// How far a sixteenth of a coedge turns round a point in the chart.
fn surface_turn(work: &Body, surface: &Surface, chart: &crate::surface::Chart, c: Coedge, k: usize, q: Vec2) -> f64 {
    let at = |k: usize| surface.to_chart(chart, work.coedge_point(c, k as f64 / 16.0)) - q;
    let (a, b) = (at(k), at(k + 1));
    a.cross(b).atan2(a.dot(b))
}

/// The curve in closed form two surfaces meet in, where it goes through all these points, and where on it the first and
/// the last of them are.
fn closed_form(points: &[Vec3], a: &Surface, b: &Surface) -> Option<(Curve, f64, f64)> {
    let mut region = Aabb::EMPTY;
    for p in points {
        region.add(*p);
    }
    let Ssi::Curves { curves, .. } = ssi::intersect(a, b, &region) else { return None };
    curves.into_iter().find_map(|c| {
        let round = match c.curve {
            Curve::Line { .. } => false,
            Curve::Circle { .. } | Curve::Ellipse { .. } => true,
            _ => return None,
        };
        let mut at: Vec<f64> = Vec::new();
        for p in points {
            let (mut t, d) = c.curve.closest(*p, c.t0, c.t1);
            if d > 1e-7 {
                return None;
            }
            if let (true, Some(last)) = (round, at.last()) {
                t += TAU * ((last - t) / TAU).round();
            }
            at.push(t);
        }
        let (t0, t1) = (at[0], at[at.len() - 1]);
        let one_way = at.windows(2).all(|w| (w[1] - w[0]) * (t1 - t0) > 0.0);
        (one_way && points.len() > 2 && (t1 - t0).abs() < TAU - 1e-6).then_some((c.curve, t0, t1))
    })
}

/// Across the arc where the ball touches both its sides.
fn across_arc(x: &Place, u: f64) -> Vec3 {
    let (a, b) = (x.at[0] - x.c, x.at[1] - x.c);
    if u <= 0.0 {
        return x.at[0];
    }
    if u >= 1.0 {
        return x.at[1];
    }
    let n = a.cross(b);
    let angle = n.norm().atan2(a.dot(b));
    let y = n.normalized().cross(a);
    x.c + a * (angle * u).cos() + y * (angle * u).sin()
}

fn line_of(points: &[Vec3], small: f64) -> Option<(Vec3, Vec3)> {
    let (a, b) = (points[0], points[points.len() - 1]);
    let d = (b - a).normalized();
    (a.dist(b) > 1e-6 && points.iter().all(|p| (*p - a).cross(d).norm() < small)).then_some((a, d))
}

/// The circle through points: its centre, axis and radius.
fn circle_of(points: &[Vec3], small: f64) -> Option<(Vec3, Vec3, f64)> {
    let (a, b, c) = (points[0], points[points.len() / 3], points[2 * points.len() / 3]);
    let (ab, ac) = (b - a, c - a);
    let n = ab.cross(ac);
    if n.norm() < 1e-9 {
        return None;
    }
    let o = a + (n.cross(ab) * ac.norm2() + ac.cross(n) * ab.norm2()) / (2.0 * n.norm2());
    let (z, radius) = (n.normalized(), o.dist(a));
    points.iter().all(|p| (*p - o).dot(z).abs() < small && (p.dist(o) - radius).abs() < small).then_some((o, z, radius))
}
