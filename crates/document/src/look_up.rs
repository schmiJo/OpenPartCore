//! Answers queries: see `query` for what they can ask. A query is looked up when the feature that asks is built, in the
//! bodies that feature can take edges or faces from, and only what it asks for is worked out.
//!
//! A round edge or face that the kernel keeps in two halves is one to a person, so a query finds both or neither. A part of a
//! query that goes by something the halves can differ in, as a length or a middle does, finds the whole if it finds a half.
//! `most` for edges goes by the whole edge. And the lines where such halves meet, which `edges_list` has, are no edges to a
//! query at all.

use super::*;
use crate::measure::{shown_areas, Facets};
use crate::query::{edge_query_value, face_query_value, EdgeQuery, Needs};
use coreshape::blend::{edge_is_convex, propagate_tangents};
use std::cell::{OnceCell, RefCell};

/// How near the best counts as being as good: in mm, or mm² for areas.
const TIE: f64 = 1e-4;
/// How far, as a sine, a face can be turned from a direction and still face that way.
const TURNED: f64 = 1e-6;
/// How far, as a sine, two faces can turn at an edge that still goes smoothly over from one to the other. A free-form face
/// only comes so near the one it's meant to be smooth with.
const SMOOTH: f64 = 1e-3;
/// How many selections a fault lists at most, and how many of them its message does.
const MAX_WHICH: usize = 200;
const MAX_SAID: usize = 6;

/// Why a query's answer was refused, as data for a program. The words are the feature's error.
#[derive(Clone, Debug, PartialEq)]
pub struct QueryFault {
    /// The query, without its count, and whether it's one for faces.
    pub query: Value,
    pub faces: bool,
    /// How many edges or faces it finds, and how many it should.
    pub found: usize,
    pub expected: Option<(u32, u32)>,
    /// What it finds, up to 200 of them: a selection for each edge, or a key for each face.
    pub which: Vec<Value>,
    /// Which parts of a `both` find nothing by themselves, if it finds nothing.
    pub empty: Vec<Value>,
    pub message: String,
}

impl QueryFault {
    /// `{"query": Q, "found": 5, "expected": [4, 4], "which": [...]}`, without `expected` if the query had no count, and with
    /// `empty` if a part of a `both` finds nothing.
    pub fn to_json(&self) -> Value {
        let mut items = vec![("query", self.query.clone()), ("found", Value::Num(self.found as f64))];
        if let Some((least, most)) = self.expected {
            items.push(("expected", Value::Arr(vec![Value::Num(least as f64), Value::Num(most as f64)])));
        }
        items.push(("which", Value::Arr(self.which.clone())));
        if !self.empty.is_empty() {
            items.push(("empty", Value::Arr(self.empty.clone())));
        }
        Value::obj(items)
    }
}

thread_local! {
    /// The last fault on this thread, for the step it fails. An error is only words by the time it gets there.
    static FAULT: RefCell<Option<QueryFault>> = const { RefCell::new(None) };
}

pub(crate) fn forget_fault() {
    FAULT.with(|f| *f.borrow_mut() = None);
}

/// The fault that a failure's words are about, if it's a query's.
pub(crate) fn fault_of(why: &str) -> Option<Arc<QueryFault>> {
    FAULT.with(|f| f.borrow_mut().take()).filter(|f| why.contains(&f.message)).map(Arc::new)
}

/// One of the bodies a query is looked up among.
pub(crate) struct Part<'a> {
    pub id: Option<BodyId>,
    pub body: &'a Body,
    first_face: usize,
    first_edge: usize,
}

/// Which edges a query sees: any, those between two faces, or those of a sheet's boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Takes {
    Any,
    Blends,
    Boundary,
}

/// Where a query is looked up: which bodies it sees, and if it finds nothing there, which it sees then.
pub(crate) struct Sight {
    tries: Vec<Vec<bool>>,
    takes: Takes,
}

/// Something that found nothing: a part of a `both`, or a word that has something to say about why.
struct Nothing {
    part: Option<Value>,
    why: Option<String>,
}

pub(crate) struct Finder<'a> {
    whole: &'a Body,
    parts: Vec<Part<'a>>,
    doc: Option<&'a Document>,
    env: &'a Env,
    sight: Sight,
    /// The bodies in sight for now.
    seen: Vec<bool>,
    uses: OnceCell<Vec<Vec<(usize, usize, usize, bool)>>>,
    seams: OnceCell<Vec<bool>>,
    keys: Keys,
    /// Each body's facets, for the middles of faces and the areas of free-form ones.
    facets: Vec<OnceCell<Facets>>,
    nothing: RefCell<Vec<Nothing>>,
}

fn any(set: &[bool]) -> bool {
    set.contains(&true)
}

fn listed(set: &[bool]) -> Vec<usize> {
    (0..set.len()).filter(|&i| set[i]).collect()
}

/// A query as a message says it. A long one is in the fault whole.
fn brief(v: &Value) -> String {
    let text = v.to_text();
    match text.char_indices().nth(300) {
        Some((at, _)) => format!("{}…", &text[..at]),
        None => text,
    }
}

impl<'a> Finder<'a> {
    /// `whole` is the bodies side by side, in their order.
    pub(crate) fn new(whole: &'a Body, bodies: Vec<(Option<BodyId>, &'a Body)>, doc: Option<&'a Document>, env: &'a Env, sight: Option<Sight>) -> Finder<'a> {
        let (mut first_face, mut first_edge) = (0, 0);
        let parts: Vec<Part> = bodies
            .into_iter()
            .map(|(id, body)| {
                let part = Part { id, body, first_face, first_edge };
                first_face += body.faces.len();
                first_edge += body.edges.len();
                part
            })
            .collect();
        let n = parts.len();
        let sight = sight.unwrap_or(Sight { tries: vec![vec![true; n]], takes: Takes::Any });
        Finder { whole, parts, doc, env, seen: vec![true; n], sight, uses: OnceCell::new(), seams: OnceCell::new(), keys: Keys::default(), facets: (0..n).map(|_| OnceCell::new()).collect(), nothing: RefCell::default() }
    }

    fn uses(&self) -> &[Vec<(usize, usize, usize, bool)>] {
        self.uses.get_or_init(|| self.whole.edge_uses())
    }

    fn part_of_face(&self, f: usize) -> usize {
        self.parts.partition_point(|p| p.first_face <= f) - 1
    }

    fn part_of_edge(&self, e: usize) -> usize {
        self.parts.partition_point(|p| p.first_edge <= e) - 1
    }

    /// Whether an edge is only where the kernel split a round face in two halves, which goes smoothly on over it. Nobody looking
    /// at the part sees an edge there, and nothing can be done to one.
    fn is_seam(&self, e: usize) -> bool {
        let seams = self.seams.get_or_init(|| {
            let mut piece = vec![0; self.whole.faces.len()];
            for (p, list) in self.keys.pieces_of(self.whole).iter().enumerate() {
                list.iter().for_each(|&f| piece[f] = p);
            }
            self.uses().iter().enumerate().map(|(e, on)| matches!(on.as_slice(), [x, y] if piece[x.0] == piece[y.0]) && self.convex(e).is_none()).collect()
        });
        seams[e]
    }

    /// Whether an edge is convex, or nothing for one that's smooth or has one face only.
    fn convex(&self, e: usize) -> Option<bool> {
        let [a, b] = self.uses()[e].as_slice() else { return None };
        let p = self.whole.edges[e].eval_mid();
        let (n, m) = (self.whole.faces[a.0].outward_normal(p), self.whole.faces[b.0].outward_normal(p));
        // Faces folded right back on each other are as far from smooth as can be.
        if n.cross(m).norm() < SMOOTH && n.dot(m) > 0.0 {
            return None;
        }
        edge_is_convex(self.whole, self.uses(), e)
    }

    fn sees_edge(&self, e: usize) -> bool {
        self.seen[self.part_of_edge(e)]
            && !self.is_seam(e)
            && match self.sight.takes {
                Takes::Any => true,
                Takes::Blends => self.uses()[e].len() == 2,
                Takes::Boundary => self.uses()[e].len() == 1,
            }
    }

    fn sees_face(&self, f: usize) -> bool {
        self.seen[self.part_of_face(f)]
    }

    // ----- Whole edges and faces -----

    /// The edges in sight that fit, each whole.
    fn edges_where(&self, mut fits: impl FnMut(usize) -> Result<bool>) -> Result<Vec<bool>> {
        let mut out = vec![false; self.whole.edges.len()];
        for list in &self.keys.chains(self.whole).members {
            let mut hit = false;
            for &e in list {
                hit = hit || (self.sees_edge(e) && fits(e)?);
            }
            if hit {
                list.iter().for_each(|&e| out[e] = true);
            }
        }
        Ok(out)
    }

    /// The faces in sight that fit, each whole.
    fn faces_where(&self, mut fits: impl FnMut(usize) -> Result<bool>) -> Result<Vec<bool>> {
        let mut out = vec![false; self.whole.faces.len()];
        for list in self.keys.pieces_of(self.whole) {
            let mut hit = false;
            for &f in list {
                hit = hit || (self.sees_face(f) && fits(f)?);
            }
            if hit {
                list.iter().for_each(|&f| out[f] = true);
            }
        }
        Ok(out)
    }

    /// One edge for each whole one in a set: the first of its pieces, in the order of `edges_list`.
    fn each_edge(&self, set: &[bool]) -> Vec<usize> {
        let mut out: Vec<usize> = self.keys.chains(self.whole).members.iter().filter(|l| set[l[0]]).map(|l| l[0]).collect();
        out.sort_unstable();
        out
    }

    fn each_face(&self, set: &[bool]) -> Vec<usize> {
        let mut out: Vec<usize> = self.keys.pieces_of(self.whole).iter().filter(|l| set[l[0]]).map(|l| l[0]).collect();
        out.sort_unstable();
        out
    }

    // ----- What a query's words need -----

    fn say(&self, why: String) {
        self.nothing.borrow_mut().push(Nothing { part: None, why: Some(why) });
    }

    fn direction(&self, d: &Point3) -> Result<Vec3> {
        let v = v3(num(&d[0], self.env)?, num(&d[1], self.env)?, num(&d[2], self.env)?);
        if !(v.norm() >= 1e-12 && v.norm() <= 1e150) {
            return Err(Error::InvalidInput("a query's direction must have a sensible, non-zero length".into()));
        }
        Ok(v.normalized())
    }

    /// The part a body's name says, if the query sees it.
    fn body(&self, id: BodyId) -> Result<Option<usize>> {
        if self.parts.iter().all(|p| p.id.is_none()) {
            return Err(Error::InvalidInput("a query can't ask for a \"body\" here, where there's only one, without its name".into()));
        }
        let at = self.parts.iter().position(|p| p.id == Some(id));
        match at {
            None => {
                let there: Vec<String> = self.parts.iter().filter_map(|p| p.id).map(BodyId::text).collect();
                self.say(format!("there's no body {} at this point, only {}", id.text(), there.join(", ")));
            }
            Some(k) if !self.seen[k] => self.say(format!("body {} isn't one this feature takes any from", id.text())),
            _ => {}
        }
        Ok(at.filter(|k| self.seen[*k]))
    }

    /// What there is to say of a feature that nothing in sight is from.
    fn say_of(&self, id: FeatureId, else_say: impl FnOnce() -> String) {
        let off = self.doc.and_then(|d| d.feature(id)).is_some_and(|f| f.suppressed);
        self.say(if off { format!("f{} is suppressed", id.0) } else { else_say() });
    }

    fn hole_makers(&self, size: &HoleSize) -> Result<Vec<u32>> {
        let doc = self.doc.ok_or_else(|| Error::InvalidInput("a query can't ask for a \"hole\" by its size here, where only the body is known and not its features".into()))?;
        doc.holes_sized(size, self.env)
    }

    fn facets(&self, part: usize) -> Result<&Facets> {
        if self.facets[part].get().is_none() {
            let made = Facets::of(self.parts[part].body)?;
            let _ = self.facets[part].set(made);
        }
        Ok(self.facets[part].get().expect("just set"))
    }

    /// How far a face's middle is along a direction. A flat face square to it is there with all of itself.
    fn reach(&self, f: usize, d: Vec3) -> Result<f64> {
        if let Surface::Plane(p) = &self.whole.faces[f].surface {
            if p.z.cross(d).norm() <= 1e-12 {
                return Ok(p.origin.dot(d));
            }
        }
        let part = self.part_of_face(f);
        Ok(self.facets(part)?.center[f - self.parts[part].first_face].dot(d))
    }

    /// The areas of these faces, as `faces_list` shows them.
    fn areas(&self, list: &[usize]) -> Result<Vec<f64>> {
        let mut out = vec![0.0; list.len()];
        for (k, part) in self.parts.iter().enumerate() {
            let mine: Vec<usize> = (0..list.len()).filter(|&i| self.part_of_face(list[i]) == k).collect();
            if !mine.is_empty() {
                let faces: Vec<usize> = mine.iter().map(|&i| list[i] - part.first_face).collect();
                let areas = shown_areas(part.body, &faces, || self.facets(k))?;
                mine.iter().zip(areas).for_each(|(&i, a)| out[i] = a);
            }
        }
        Ok(out)
    }

    /// Those of a list with the most of something. One is all there is to a list of one, so nothing is worked out for it.
    fn best(list: &[usize], measure: impl FnOnce() -> Result<Vec<f64>>) -> Result<Vec<usize>> {
        if list.len() < 2 {
            return Ok(list.to_vec());
        }
        let sizes = measure()?;
        let most = sizes.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        Ok(list.iter().zip(&sizes).filter(|(_, s)| **s >= most - TIE).map(|(x, _)| *x).collect())
    }

    /// The best faces of a set, each whole. Of a face's two halves, the better counts.
    fn best_faces(&self, of: &[bool], measure: impl FnOnce(&[usize]) -> Result<Vec<f64>>) -> Result<Vec<bool>> {
        if self.each_face(of).len() < 2 {
            return Ok(of.to_vec());
        }
        let list = listed(of);
        let best = Self::best(&list, || measure(&list))?;
        self.faces_where(|f| Ok(best.binary_search(&f).is_ok()))
    }

    fn best_edges(&self, of: &[bool], measure: impl FnOnce(&[usize]) -> Result<Vec<f64>>) -> Result<Vec<bool>> {
        if self.each_edge(of).len() < 2 {
            return Ok(of.to_vec());
        }
        let list = listed(of);
        let best = Self::best(&list, || measure(&list))?;
        self.edges_where(|e| Ok(best.binary_search(&e).is_ok()))
    }

    /// How long an edge is, as `edges_list` gives it.
    fn length(&self, e: usize) -> f64 {
        edge_length(self.whole, e)
    }

    // ----- Both, and what came out empty -----

    /// What's in all of these, each `(the part, what it finds)` from `find`, noting which found nothing by themselves.
    fn both<Q>(&self, list: &[Q], say: impl Fn(&Q) -> Value, find: impl Fn(&Q) -> Result<Vec<bool>>, count: impl Fn(&[bool]) -> usize) -> Result<Vec<bool>> {
        let mut all: Option<Vec<bool>> = None;
        let mut counts = Vec::new();
        let start = self.nothing.borrow().len();
        for q in list {
            let mark = self.nothing.borrow().len();
            let found = find(q)?;
            counts.push(count(&found));
            if !any(&found) {
                let mut nothing = self.nothing.borrow_mut();
                let whys: Vec<String> = nothing.drain(mark..).filter_map(|n| n.why).collect();
                nothing.push(Nothing { part: Some(say(q)), why: (!whys.is_empty()).then(|| whys.join(", and ")) });
            }
            all = Some(match all {
                None => found,
                Some(so_far) => so_far.iter().zip(&found).map(|(a, b)| *a && *b).collect(),
            });
        }
        let all = all.unwrap_or_default();
        if !any(&all) && self.nothing.borrow().len() == start {
            let each: Vec<String> = list.iter().zip(&counts).map(|(q, n)| format!("{} finds {n}", brief(&say(q)))).collect();
            self.say(format!("{}, and none is in all of them", each.join(", ")));
        }
        Ok(all)
    }

    fn union(sets: Vec<Vec<bool>>, n: usize) -> Vec<bool> {
        sets.into_iter().fold(vec![false; n], |sum, s| sum.iter().zip(&s).map(|(a, b)| *a || *b).collect())
    }

    // ----- Faces -----

    fn faces(&self, q: &FaceQuery) -> Result<Vec<bool>> {
        let mark = self.nothing.borrow().len();
        let found = self.faces_of(q)?;
        if any(&found) {
            self.nothing.borrow_mut().truncate(mark);
        }
        Ok(found)
    }

    fn faces_of(&self, q: &FaceQuery) -> Result<Vec<bool>> {
        let body = self.whole;
        match q {
            FaceQuery::All => self.faces_where(|_| Ok(true)),
            FaceQuery::Face(key) => {
                let found = self.faces_where(|f| Ok(self.keys.matches(body, f, key)))?;
                if !any(&found) {
                    self.say_of(key.face.feature, || format!("there's no face {} here at this point", key.text()));
                }
                // One that was made to pick one of several and fits more by now can't say which it meant.
                self.keys.one_piece(body, key, &listed(&found))?;
                Ok(found)
            }
            FaceQuery::Surface(word) => self.faces_where(|f| Ok(surface_word(&body.faces[f].surface) == *word)),
            FaceQuery::Radius(e) => {
                let r = num(e, self.env)?;
                self.faces_where(|f| {
                    Ok(match &body.faces[f].surface {
                        Surface::Cylinder { radius, .. } | Surface::Sphere { radius, .. } | Surface::Cone { radius, .. } => (radius - r).abs() <= TOL,
                        _ => false,
                    })
                })
            }
            FaceQuery::Facing(d) => {
                let d = self.direction(d)?;
                self.faces_where(|f| {
                    let face = &body.faces[f];
                    Ok(match &face.surface {
                        Surface::Plane(p) => p.z.cross(d).norm() <= TURNED && (p.z.dot(d) > 0.0) != face.flipped,
                        _ => false,
                    })
                })
            }
            FaceQuery::Hole(size) => {
                let made = self.hole_makers(size)?;
                let found = self.faces_where(|f| {
                    let tag = body.faces[f].tag;
                    Ok(made.contains(&tag.feature) && hole::is_bore(tag.slot))
                })?;
                if !any(&found) {
                    let doc = self.doc.expect("asked of it above");
                    let words = match size {
                        HoleSize::Named(name) => name.clone(),
                        HoleSize::Metric(e) => format!("M{}", up_to::short(num(e, self.env)?)),
                    };
                    let others = doc.hole_sizes_there(body, self.env);
                    self.say(match others.as_slice() {
                        [] => "there are no holes of a standard size here at this point".to_string(),
                        some => format!("no hole here has the size {words}, only {}", some.join(", ")),
                    });
                }
                Ok(found)
            }
            FaceQuery::MadeBy(id) => {
                let found = self.faces_where(|f| {
                    let face = &body.faces[f];
                    Ok(face.tag.feature == id.0 || face.origin.copies.iter().any(|c| c.feature == id.0))
                })?;
                if !any(&found) {
                    self.say_of(*id, || format!("no face here is from f{}", id.0));
                }
                Ok(found)
            }
            FaceQuery::Body(id) => {
                let part = self.body(*id)?;
                self.faces_where(|f| Ok(part == Some(self.part_of_face(f))))
            }
            FaceQuery::Touching(q) => {
                let of = self.faces(q)?;
                let mut beside = vec![false; body.faces.len()];
                for list in self.uses() {
                    if list.iter().any(|u| of[u.0]) {
                        list.iter().filter(|u| !of[u.0]).for_each(|u| beside[u.0] = true);
                    }
                }
                self.faces_where(|f| Ok(beside[f]))
            }
            FaceQuery::Most { direction, of } => {
                let d = self.direction(direction)?;
                let of = self.faces(of)?;
                self.best_faces(&of, |list| list.iter().map(|&f| self.reach(f, d)).collect())
            }
            FaceQuery::Largest(q) => {
                let of = self.faces(q)?;
                self.best_faces(&of, |list| self.areas(list))
            }
            FaceQuery::Smallest(q) => {
                let of = self.faces(q)?;
                self.best_faces(&of, |list| Ok(self.areas(list)?.into_iter().map(|a| -a).collect()))
            }
            FaceQuery::Any(list) => Ok(Self::union(list.iter().map(|q| self.faces(q)).collect::<Result<_>>()?, body.faces.len())),
            FaceQuery::Both(list) => self.both(list, face_query_value, |q| self.faces(q), |s| self.each_face(s).len()),
            FaceQuery::Not(q) => {
                let of = self.faces(q)?;
                self.faces_where(|f| Ok(!of[f]))
            }
        }
    }

    // ----- Edges -----

    fn edges(&self, q: &EdgeQuery) -> Result<Vec<bool>> {
        let mark = self.nothing.borrow().len();
        let found = self.edges_of(q)?;
        if any(&found) {
            self.nothing.borrow_mut().truncate(mark);
        }
        Ok(found)
    }

    fn edges_of(&self, q: &EdgeQuery) -> Result<Vec<bool>> {
        let body = self.whole;
        match q {
            EdgeQuery::Select(select) => {
                let mut named = Vec::new();
                select.keys(&mut named);
                for key in named.into_iter().filter(|k| k.is_narrowed()) {
                    let found: Vec<usize> = (0..body.faces.len()).filter(|&f| self.keys.matches(body, f, key)).collect();
                    self.keys.one_piece(body, key, &found)?;
                }
                let answers = Answers::default();
                let found = self.edges_where(|e| select.matches(body, e, self.uses(), self.env, &self.keys, &answers))?;
                if let EdgeSelect::Chain { .. } = select {
                    one_place(body, select, &listed(&found), &self.keys)?;
                }
                Ok(found)
            }
            EdgeQuery::Not(q) => {
                let of = self.edges(q)?;
                self.edges_where(|e| Ok(!of[e]))
            }
            EdgeQuery::On(q) => {
                let of = self.faces(q)?;
                self.edges_where(|e| Ok(self.uses()[e].iter().any(|u| of[u.0])))
            }
            EdgeQuery::Between(pair) => {
                let (a, b) = (self.faces(&pair.0)?, self.faces(&pair.1)?);
                self.edges_where(|e| {
                    Ok(match self.uses()[e].as_slice() {
                        [x, y] => (a[x.0] && b[y.0]) || (a[y.0] && b[x.0]),
                        _ => false,
                    })
                })
            }
            EdgeQuery::Curve(word) => self.edges_where(|e| Ok(curve_word(&body.edges[e].curve) == *word)),
            EdgeQuery::Length(l) => {
                let l = num(l, self.env)?;
                self.edges_where(|e| Ok((self.length(e) - l).abs() <= TIE))
            }
            EdgeQuery::MadeBy(id) => {
                let of = self.faces(&FaceQuery::MadeBy(*id))?;
                self.edges_where(|e| Ok(self.uses()[e].iter().any(|u| of[u.0])))
            }
            EdgeQuery::Body(id) => {
                let part = self.body(*id)?;
                self.edges_where(|e| Ok(part == Some(self.part_of_edge(e))))
            }
            EdgeQuery::Most { direction, of } => {
                let d = self.direction(direction)?;
                let of = self.edges(of)?;
                // The lowest point of the whole edge, wherever the kernel put its seam.
                self.best_edges(&of, |list| {
                    let chains = self.keys.chains(body);
                    let mut low: HashMap<usize, f64> = HashMap::new();
                    for &e in list {
                        let here = body.edges[e].lowest_along(d);
                        low.entry(chains.of[e]).and_modify(|l| *l = l.min(here)).or_insert(here);
                    }
                    Ok(list.iter().map(|e| low[&chains.of[*e]]).collect())
                })
            }
            EdgeQuery::Longest(q) => {
                let of = self.edges(q)?;
                self.best_edges(&of, |list| Ok(list.iter().map(|&e| self.length(e)).collect()))
            }
            EdgeQuery::Shortest(q) => {
                let of = self.edges(q)?;
                self.best_edges(&of, |list| Ok(list.iter().map(|&e| -self.length(e)).collect()))
            }
            EdgeQuery::TangentTo(q) => {
                let of = self.edges(q)?;
                if !any(&of) {
                    return Ok(of);
                }
                let on = propagate_tangents(body, &listed(&of))?;
                self.edges_where(|e| Ok(on.contains(&e)))
            }
            EdgeQuery::Convex(yes) => self.edges_where(|e| Ok(self.convex(e) == Some(*yes))),
            EdgeQuery::Any(list) => Ok(Self::union(list.iter().map(|q| self.edges(q)).collect::<Result<_>>()?, body.edges.len())),
            EdgeQuery::Both(list) => self.both(list, edge_query_value, |q| self.edges(q), |s| self.each_edge(s).len()),
        }
    }

    // ----- Answers -----

    /// What a query finds in the first of the places to look that has any.
    fn found(&mut self, find: impl Fn(&Finder) -> Result<Vec<bool>>) -> Result<Vec<bool>> {
        let mut found = Vec::new();
        for seen in self.sight.tries.clone() {
            self.seen = seen;
            self.nothing.borrow_mut().clear();
            found = find(self)?;
            if any(&found) {
                break;
            }
        }
        Ok(found)
    }

    /// Refuses an answer that has nothing in it, unless that's `fine`, or isn't as many as the query says.
    fn check(&self, query: Value, faces: bool, count: Option<(u32, u32)>, each: Vec<usize>, fine: bool) -> Result<()> {
        let n = each.len();
        let right = match count {
            Some((least, most)) => (least as usize..=most as usize).contains(&n),
            None => n > 0 || fine,
        };
        if right {
            return Ok(());
        }
        let which: Vec<Value> = match (n, faces) {
            (0, _) => Vec::new(),
            (_, true) => {
                let keys = face_keys(self.whole);
                each.iter().take(MAX_WHICH).map(|&f| Value::str(keys[f].text())).collect()
            }
            (_, false) => {
                let picks = edge_picks(self.whole, &face_keys(self.whole));
                each.iter().take(MAX_WHICH).map(|&e| edge_select_value(&picks[e])).collect()
            }
        };
        let thing = if faces { "face" } else { "edge" };
        let mut message = format!("the query {} finds ", brief(&query));
        let mut empty = Vec::new();
        if n == 0 {
            message.push_str(&format!("no {thing}"));
            let mut whys = Vec::new();
            for nothing in self.nothing.borrow_mut().drain(..) {
                let why = match (&nothing.part, nothing.why) {
                    (Some(part), Some(why)) => format!("its part {} finds none, as {why}", brief(part)),
                    (Some(part), None) => format!("its part {} finds none", brief(part)),
                    (None, Some(why)) => why,
                    (None, None) => continue,
                };
                if !whys.contains(&why) {
                    whys.push(why);
                }
                empty.extend(nothing.part);
            }
            if !whys.is_empty() {
                message.push_str(&format!(": {}", whys.join("; ")));
            }
        } else {
            let (least, most) = count.expect("only a count refuses some");
            let wanted = if least == most { least.to_string() } else { format!("{least} to {most}") };
            let said: Vec<String> = which.iter().take(MAX_SAID).map(Value::to_text).collect();
            message.push_str(&format!("{n} {thing}{}, where \"count\" says {wanted}: {}{}", if n == 1 { "" } else { "s" }, said.join(", "), if n > MAX_SAID { ", …" } else { "" }));
        }
        let fault = QueryFault { query, faces, found: n, expected: count, which, empty, message: message.clone() };
        FAULT.with(|f| *f.borrow_mut() = Some(fault));
        Err(Error::InvalidInput(message))
    }

    /// The edges a query finds, halves and all, or why its answer won't do.
    pub(crate) fn ask_edges(&mut self, ask: &Ask<EdgeQuery>, fine: bool) -> Result<Vec<bool>> {
        let found = self.found(|f| f.edges(&ask.query))?;
        self.check(edge_query_value(&ask.query), false, ask.count, self.each_edge(&found), fine)?;
        Ok(found)
    }

    pub(crate) fn ask_faces(&mut self, ask: &Ask<FaceQuery>, fine: bool) -> Result<Vec<usize>> {
        let found = self.found(|f| f.faces(&ask.query))?;
        self.check(face_query_value(&ask.query), true, ask.count, self.each_face(&found), fine)?;
        Ok(listed(&found))
    }

    /// The edges a selection picks, with the queries in it answered.
    pub(crate) fn select(&mut self, select: &EdgeSelect) -> Result<Vec<usize>> {
        let mut asks = Vec::new();
        select.asks(&mut asks);
        let mut answers = Answers::default();
        for ask in asks {
            let found = self.ask_edges(ask, false)?;
            answers.add(ask, found);
        }
        select_with(select, self.whole, self.env, &answers)
    }
}

/// How long an edge is, as `edges_list` gives it.
pub fn edge_length(body: &Body, e: usize) -> f64 {
    let edge = &body.edges[e];
    if matches!(edge.curve, Curve::Line { .. }) {
        body.vertices[edge.v0].dist(body.vertices[edge.v1])
    } else {
        edge.length()
    }
}

/// What the queries in one selection found, by where each is in memory, as the selection outlives this.
#[derive(Default)]
pub(crate) struct Answers {
    found: Vec<(*const Ask<EdgeQuery>, Vec<bool>)>,
}

impl Answers {
    fn add(&mut self, ask: &Ask<EdgeQuery>, found: Vec<bool>) {
        self.found.push((ask, found));
    }

    pub(crate) fn has(&self, ask: &Ask<EdgeQuery>, e: usize) -> Result<bool> {
        let at = self.found.iter().find(|(a, _)| std::ptr::eq(*a, ask));
        at.map(|(_, found)| found[e]).ok_or_else(|| Error::Internal("a query that wasn't looked up".into()))
    }
}

/// One thing a query found: an edge or a face, whole.
#[derive(Clone, Debug, PartialEq)]
pub struct Match {
    /// The edge or face in the bodies side by side, the first of its pieces.
    pub index: usize,
    /// An edge's selection as `edges_list` gives it, or a face's key.
    pub pick: Value,
    pub name: String,
    pub body: BodyId,
    /// An edge's midpoint, or a face's middle, as the lists give them.
    pub at: Vec3,
}

/// An edge of a chamfer with two distances, whole, and the key and the name of the face each distance is along.
#[derive(Clone, Debug, PartialEq)]
pub struct ChamferSides {
    /// The edge's selection as `edges_list` gives it.
    pub pick: Value,
    pub name: String,
    pub body: BodyId,
    pub at: Vec3,
    /// The face `distance` is along, and the one `distance2` is along.
    pub faces: [(FaceKey, String); 2],
}

impl Document {
    /// The hole features that make holes of this size.
    fn holes_sized(&self, size: &HoleSize, env: &Env) -> Result<Vec<u32>> {
        let Some(want) = size.named(env)? else { return Ok(Vec::new()) };
        Ok(self
            .features
            .iter()
            .filter(|f| matches!(&f.op, Op::Hole { spec, .. } if spec.size.as_ref().is_some_and(|s| s.named(env).ok().flatten().is_some_and(|s| want.covers(&s)))))
            .map(|f| f.id.0)
            .collect())
    }

    /// The sizes of the holes that are left on a body.
    fn hole_sizes_there(&self, body: &Body, env: &Env) -> Vec<String> {
        let there: HashSet<u32> = body.faces.iter().filter(|f| hole::is_bore(f.tag.slot)).map(|f| f.tag.feature).collect();
        let mut out: Vec<String> = Vec::new();
        for f in self.features.iter().filter(|f| there.contains(&f.id.0)) {
            if let Op::Hole { spec: HoleSpec { size: Some(size), .. }, .. } = &f.op {
                out.extend(size.named(env).ok().flatten().map(|s| s.name).filter(|s| !out.contains(s)));
            }
        }
        out
    }

    /// Everything the feature's own queries depend on besides its bodies and the numbers in them, as text for its key, and what
    /// only the words of a refusal do. Both are empty for a feature that asks nothing.
    pub(crate) fn asked_about(&self, op: &Op, env: &Env) -> (String, String) {
        let mut needs = Needs::default();
        if let Some(ask) = op.asked_faces() {
            ask.query.needs(&mut needs);
        }
        let mut asks = Vec::new();
        op.edge_selects().iter().for_each(|s| s.asks(&mut asks));
        asks.iter().for_each(|a| a.query.needs(&mut needs));
        if needs.holes.is_empty() && needs.features.is_empty() {
            return Default::default();
        }
        let holes: Vec<_> = needs.holes.iter().map(|s| self.holes_sized(s, env).unwrap_or_default()).collect();
        let sizes: Vec<_> = if holes.is_empty() {
            Vec::new()
        } else {
            self.features.iter().filter_map(|f| match &f.op {
                Op::Hole { spec, .. } => Some((f.id.0, spec.size.as_ref()?.named(env).ok()??.name)),
                _ => None,
            }).collect()
        };
        let off: Vec<_> = needs.features.iter().filter(|id| self.feature(**id).is_some_and(|f| f.suppressed)).collect();
        (format!(" where holes are {holes:?}"), format!("{sizes:?} {off:?}"))
    }

    /// Where a feature's query looks, for faces or for edges: in the bodies it acts on or takes any from.
    fn sight(&self, feature: &Feature, all: &[Held], env: &Env, faces: bool) -> Sight {
        let op = feature.op.plain();
        let everything = vec![true; all.len()];
        let scoped: Vec<bool> = match feature.scope.is_empty() {
            true => all.iter().map(|h| op.takes_sheets() || !h.body.sheet).collect(),
            false => all.iter().map(|h| feature.scope.contains(&h.id)).collect(),
        };
        // Those of the bodies it acts on that this holds for, or all of those if it holds for none, for the feature to refuse.
        let only = |fits: &dyn Fn(&Held) -> bool| -> Vec<bool> {
            let some: Vec<bool> = all.iter().zip(&scoped).map(|(h, s)| *s && fits(h)).collect();
            if any(&some) { some } else { scoped.clone() }
        };
        // Solids first, and sheets if there's nothing on those, as with picks.
        let solids_first = || match feature.scope.is_empty() {
            true => vec![all.iter().map(|h| !h.body.sheet).collect(), everything.clone()],
            false => vec![scoped.clone()],
        };
        let (tries, takes) = match op {
            Op::Fillet { .. } | Op::FilletWidth { .. } | Op::FilletOverflow { .. } | Op::FilletPart { .. } | Op::FilletShaped { .. } | Op::FilletCurved { .. } | Op::FilletRadii { .. } | Op::Chamfer { .. } | Op::ChamferOverflow { .. } | Op::ChamferTwo { .. } => (solids_first(), Takes::Blends),
            Op::DeleteFace { .. } | Op::RemoveFaces { .. } | Op::FullRound { .. } | Op::Draft { .. } => (solids_first(), Takes::Any),
            Op::ExtendSheet { .. } => (vec![only(&|h| h.body.sheet)], Takes::Boundary),
            Op::Flange { .. } | Op::Hem { .. } | Op::Join { .. } if feature.scope.is_empty() => (vec![only(&|h| self.sheet_of(&h.body, env).is_ok())], Takes::Any),
            Op::Flange { .. } | Op::Hem { .. } | Op::Join { .. } | Op::Shell { .. } | Op::Thicken { .. } | Op::CopyFaces { .. } | Op::Convert { .. } => (vec![scoped], Takes::Any),
            // An extrude takes faces, and a sweep a path, from any part, whatever it adds to or cuts.
            _ => (vec![everything], Takes::Any),
        };
        Sight { tries, takes: if faces { Takes::Any } else { takes } }
    }

    fn finder<'a>(&'a self, whole: &'a Body, all: &'a [Held], env: &'a Env, sight: Option<Sight>) -> Finder<'a> {
        Finder::new(whole, all.iter().map(|h| (Some(h.id), h.body.as_ref())).collect(), Some(self), env, sight)
    }

    /// The edges of everything side by side that one of a feature's edge selections picks.
    pub(crate) fn picked_edges(&self, select: &EdgeSelect, feature: &Feature, whole: &Body, all: &[Held], env: &Env) -> Result<Vec<usize>> {
        if !select.is_asking() {
            return select_edges(select, whole, env);
        }
        self.finder(whole, all, env, Some(self.sight(feature, all, env, false))).select(select)
    }

    /// The edges a fillet or chamfer goes on. It leaves out those that are smooth all along, where there's no corner to blend, and
    /// `notes` says so where they were picked by more than asking for every edge. If all it picks are smooth, there's nothing
    /// for it to do: the blend itself says so of the first, and here it's said of every edge.
    pub(crate) fn blended_edges(&self, select: &EdgeSelect, feature: &Feature, whole: &Body, all: &[Held], env: &Env, notes: &mut Vec<String>) -> Result<Vec<usize>> {
        let picked = self.picked_edges(select, feature, whole, all, env)?;
        let every = match select {
            EdgeSelect::All => true,
            EdgeSelect::Query(ask) => matches!(ask.query, EdgeQuery::Select(EdgeSelect::All)),
            _ => false,
        };
        let uses = whole.edge_uses();
        let (smooth, left): (Vec<usize>, Vec<usize>) = picked.iter().partition(|&&e| coreshape::edge_is_smooth(whole, &uses, e));
        if every {
            if left.is_empty() {
                return Err(Error::InvalidInput("every edge here is smooth, with its two faces tangent along it, so there's nothing to blend".into()));
            }
            return Ok(left);
        }
        if smooth.is_empty() || left.is_empty() {
            return Ok(picked);
        }
        let p = whole.edges[smooth[0]].eval_mid();
        let at = format!("({:.4}, {:.4}, {:.4})", p.x, p.y, p.z);
        notes.push(match smooth.len() {
            1 => format!("one of the edges it picks is smooth, with its two faces tangent along it, so there's no corner to blend and it's left out: the one at {at}"),
            n => format!("{n} of the edges it picks are smooth, with their two faces tangent along them, so there's no corner to blend and they're left out: the first is at {at}"),
        });
        Ok(left)
    }

    /// The same among the edges of one body.
    pub(crate) fn picked_edges_on(&self, select: &EdgeSelect, body: BodyId, whole: &Body, all: &[Held], env: &Env) -> Result<Vec<usize>> {
        if !select.is_asking() {
            return select_edges(select, whole, env);
        }
        let sight = Sight { tries: vec![all.iter().map(|h| h.id == body).collect()], takes: Takes::Any };
        self.finder(whole, all, env, Some(sight)).select(select)
    }

    /// The edges a selection picks from all there are, for what places something.
    pub(crate) fn placing_edges(&self, select: &EdgeSelect, whole: &Body, all: &[Held], env: &Env) -> Result<Vec<usize>> {
        if !select.is_asking() {
            return select_edges(select, whole, env);
        }
        self.finder(whole, all, env, None).select(select)
    }

    /// The faces of everything side by side that a feature's query finds.
    pub(crate) fn found_faces(&self, ask: &Ask<FaceQuery>, feature: &Feature, whole: &Body, all: &[Held], env: &Env) -> Result<Vec<usize>> {
        self.finder(whole, all, env, Some(self.sight(feature, all, env, true))).ask_faces(ask, false)
    }

    /// The model a query is tried out on: as a feature finds it, or as the last rebuild left it.
    fn trying(&mut self, before: Option<FeatureId>) -> Result<(Env, Vec<Held>)> {
        let Some(id) = before else {
            let end = self.features.len();
            return self.context_at(end);
        };
        let at = self.position(id)?;
        let failed = (at > 0).then(|| self.rebuild(Some(at - 1))).and_then(|o| o.failed.map(|i| o.steps[i].clone()));
        if let Some(Step { id: at, state: StepState::Failed(why), .. }) = failed {
            return Err(Error::InvalidInput(format!("f{} fails before f{} is got to: {why}", at.0, id.0)));
        }
        self.context_at(at)
    }

    /// Where a feature that takes edges, or faces, would look for them, for trying a query out as it would find things.
    fn sight_before(&self, before: Option<FeatureId>, all: &[Held], env: &Env, faces: bool) -> Option<Sight> {
        let feature = self.feature(before?)?;
        let takes = if faces { feature.op.faces_field().is_some() } else { !feature.op.edge_selects().is_empty() };
        takes.then(|| self.sight(feature, all, env, faces))
    }

    /// The edges a query finds in the model as feature `before` finds it, or in the whole of it. None is an empty list, unless
    /// the query has a count.
    pub fn find_edges(&mut self, ask: &Ask<EdgeQuery>, before: Option<FeatureId>) -> Result<Vec<Match>> {
        let (env, all) = self.trying(before)?;
        let Some(whole) = whole_of(&all) else { return Ok(Vec::new()) };
        let sight = self.sight_before(before, &all, &env, false);
        let mut finder = self.finder(&whole, &all, &env, sight);
        let found = finder.ask_edges(ask, true)?;
        let each = finder.each_edge(&found);
        if each.is_empty() {
            return Ok(Vec::new());
        }
        let picks = edge_picks(&whole, &face_keys(&whole));
        let one = |e: usize| Match { index: e, pick: edge_select_value(&picks[e]), name: edge_name(&whole, e, finder.uses()), body: all[finder.part_of_edge(e)].id, at: whole.edge_midpoint(e) };
        Ok(each.into_iter().map(one).collect())
    }

    /// Which face each distance of a chamfer goes along, for every edge it would be on, in the model as feature `before` finds
    /// it, or in the whole of it. Distances don't come into it, so it also says so for a chamfer that isn't there yet.
    pub fn chamfer_sides(&mut self, edges: &EdgeSelect, flip: bool, flipped: Option<&EdgeSelect>, propagate: bool, before: Option<FeatureId>) -> Result<Vec<ChamferSides>> {
        let (env, all) = self.trying(before)?;
        let whole = whole_of(&all).ok_or_else(|| Error::InvalidInput("a chamfer needs a body to work on".into()))?;
        // A chamfer there now sees the bodies it acts on, and one that isn't there yet all of them.
        let (id, scope) = before.and_then(|id| self.feature(id)).map_or((FeatureId(0), Vec::new()), |f| (f.id, f.scope.clone()));
        let op = Op::ChamferTwo { edges: edges.clone(), distance: 1.0.into(), second: 1.0.into(), flip, flipped: flipped.cloned(), propagate };
        let as_chamfer = Feature { id, name: String::new(), suppressed: false, scope, app: None, op };
        let uses = whole.edge_uses();
        let picks_of = |select: &EdgeSelect| -> Result<Vec<usize>> { Ok(self.blended_edges(select, &as_chamfer, &whole, &all, &env, &mut Vec::new())?.into_iter().filter(|e| uses[*e].len() == 2).collect()) };
        let picked = picks_of(edges)?;
        let turned = flipped.map(picks_of).transpose()?.unwrap_or_default();
        let firsts = coreshape::first_faces(&whole, &picked, &turned)?;
        let finder = self.finder(&whole, &all, &env, None);
        let mut set = vec![false; whole.edges.len()];
        firsts.iter().filter(|(e, _)| propagate || picked.contains(e)).for_each(|(e, _)| set[*e] = true);
        let keys = face_keys(&whole);
        let picks = edge_picks(&whole, &keys);
        let one = |e: usize| -> ChamferSides {
            let first = firsts.iter().find(|x| x.0 == e).map_or(uses[e][0].0, |x| x.1);
            let second = if uses[e][0].0 == first { uses[e][1].0 } else { uses[e][0].0 };
            let of = |f: usize| (keys[f].clone(), FaceRef::from_tag(whole.faces[f].tag).name());
            let faces = if flip { [of(second), of(first)] } else { [of(first), of(second)] };
            ChamferSides { pick: edge_select_value(&picks[e]), name: edge_name(&whole, e, &uses), body: all[finder.part_of_edge(e)].id, at: whole.edge_midpoint(e), faces }
        };
        Ok(finder.each_edge(&set).into_iter().map(one).collect())
    }

    /// The faces a query finds, as `find_edges` does edges.
    pub fn find_faces(&mut self, ask: &Ask<FaceQuery>, before: Option<FeatureId>) -> Result<Vec<Match>> {
        let (env, all) = self.trying(before)?;
        let Some(whole) = whole_of(&all) else { return Ok(Vec::new()) };
        let sight = self.sight_before(before, &all, &env, true);
        let mut finder = self.finder(&whole, &all, &env, sight);
        let mut found = vec![false; whole.faces.len()];
        finder.ask_faces(ask, true)?.into_iter().for_each(|f| found[f] = true);
        let keys = face_keys(&whole);
        let one = |f: usize| -> Result<Match> {
            let part = finder.part_of_face(f);
            let at = finder.facets(part)?.center[f - finder.parts[part].first_face];
            Ok(Match { index: f, pick: Value::str(keys[f].text()), name: FaceRef::from_tag(whole.faces[f].tag).name(), body: all[part].id, at })
        };
        finder.each_face(&found).into_iter().map(one).collect()
    }

    /// The edges a selection picks on some of a rebuild's bodies, counted through them in their order, with any query in it
    /// looked up there.
    pub fn select_edges_on(&self, select: &EdgeSelect, bodies: &[NamedBody]) -> Result<Vec<usize>> {
        let env = self.environment()?;
        let all: Vec<Held> = bodies.iter().map(|b| Held { id: b.id, body: b.body.clone(), key: Key::default(), name: None, copy_of: None }).collect();
        let whole = whole_of(&all).ok_or_else(|| Error::InvalidInput("there's no body to pick edges on".into()))?;
        self.placing_edges(select, &whole, &all, &env)
    }
}
