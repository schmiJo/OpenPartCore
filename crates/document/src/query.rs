//! Edges and faces asked for by what they are and not by name: "the top edges of the lid", "the walls of all M3 holes". What's
//! kept in the document is the question, and `look_up` answers it at every rebuild, with the model as the feature finds it.
//!
//! ```text
//! {"query": {"both": [{"on": {"hole": "M3"}}, {"on": {"face": "f6:end"}}]}, "count": [4, 4]}      for edges
//! {"faces": {"most": [0, 0, 1], "of": {"facing": [0, 0, 1]}}}                                    for faces
//! ```

use super::*;
use std::cell::Cell;

/// How deep a query can be nested, and how many words it can have, so that one from a file can't use up the stack or the day.
const MAX_DEPTH: usize = 32;
const MAX_WORDS: usize = 1000;

/// What a query looks for, and how many it should find.
#[derive(Clone, Debug, PartialEq)]
pub struct Ask<Q> {
    pub query: Q,
    /// The fewest and the most it may find. A round edge or face that the kernel keeps in two halves counts as one.
    pub count: Option<(u32, u32)>,
}

impl<Q> Ask<Q> {
    pub fn new(query: Q) -> Ask<Q> {
        Ask { query, count: None }
    }

    pub fn exactly(query: Q, count: u32) -> Ask<Q> {
        Ask { query, count: Some((count, count)) }
    }
}

/// A question about edges.
#[derive(Clone, Debug, PartialEq)]
pub enum EdgeQuery {
    /// One of the plain selections. `Any`, `Both` and `Query` belong outside it: in here they're the query's own.
    Select(EdgeSelect),
    Not(Box<EdgeQuery>),
    /// Edges of any of these faces.
    On(FaceQuery),
    /// Edges between one of the first faces and one of the second.
    Between(Box<(FaceQuery, FaceQuery)>),
    /// By what `curve_word` calls their curve.
    Curve(&'static str),
    Length(Expr),
    /// Edges of a face that `FaceQuery::MadeBy` finds.
    MadeBy(FeatureId),
    Body(BodyId),
    /// Of some edges, those whose lowest point along a direction is the highest. So an upright edge that only reaches the top
    /// isn't among the topmost.
    Most { direction: Point3, of: Box<EdgeQuery> },
    Longest(Box<EdgeQuery>),
    Shortest(Box<EdgeQuery>),
    /// Some edges, and those that carry on smoothly from them, as a fillet's `propagate` follows them.
    TangentTo(Box<EdgeQuery>),
    /// Convex edges, or with false, concave ones. A smooth edge is neither, and nor is a sheet's boundary.
    Convex(bool),
    Any(Vec<EdgeQuery>),
    Both(Vec<EdgeQuery>),
}

/// A question about faces.
#[derive(Clone, Debug, PartialEq)]
pub enum FaceQuery {
    All,
    /// By name or key.
    Face(FaceKey),
    /// By what `surface_word` calls their surface.
    Surface(&'static str),
    /// Cylinders, spheres and cones by the radius `faces_list` gives.
    Radius(Expr),
    /// Flat faces that face this way, out of the part.
    Facing(Point3),
    /// The bores of the holes that hole features of this size made, and of their copies.
    Hole(HoleSize),
    /// Faces a feature made: those named for it, wherever they were copied to, and for a pattern or a mirror, its copies.
    MadeBy(FeatureId),
    Body(BodyId),
    /// Faces that share an edge with any of these, without these.
    Touching(Box<FaceQuery>),
    /// Of some faces, those whose middle, as `faces_list` gives it, is furthest along a direction.
    Most { direction: Point3, of: Box<FaceQuery> },
    /// By the area `faces_list` gives.
    Largest(Box<FaceQuery>),
    Smallest(Box<FaceQuery>),
    Any(Vec<FaceQuery>),
    Both(Vec<FaceQuery>),
    Not(Box<FaceQuery>),
}

const CURVES: [&str; 5] = ["line", "circle", "ellipse", "traced", "spline"];
const SURFACES: [&str; 8] = ["plane", "cylinder", "cone", "sphere", "torus", "extrusion", "revolution", "free-form"];

/// What `edges_list` and a query call a curve.
pub fn curve_word(c: &Curve) -> &'static str {
    match c {
        Curve::Line { .. } => "line",
        Curve::Circle { .. } => "circle",
        Curve::Ellipse { .. } => "ellipse",
        Curve::Sampled(_) => "traced",
        Curve::Spline(_) => "spline",
    }
}

/// What `faces_list` and a query call a surface.
pub fn surface_word(s: &Surface) -> &'static str {
    match s {
        Surface::Plane(_) => "plane",
        Surface::Cylinder { .. } => "cylinder",
        Surface::Cone { .. } => "cone",
        Surface::Sphere { .. } => "sphere",
        Surface::Torus { .. } => "torus",
        Surface::Extruded { .. } => "extrusion",
        Surface::Revolved { .. } => "revolution",
        Surface::Free { .. } => "free-form",
    }
}

/// What a query depends on besides the bodies and the numbers in it.
#[derive(Default)]
pub(crate) struct Needs<'a> {
    pub holes: Vec<&'a HoleSize>,
    pub features: Vec<FeatureId>,
}

impl EdgeQuery {
    pub(crate) fn references(&self, out: &mut Vec<FeatureId>) {
        match self {
            EdgeQuery::Select(s) => s.references(out),
            EdgeQuery::On(f) => f.references(out),
            EdgeQuery::Between(pair) => {
                pair.0.references(out);
                pair.1.references(out);
            }
            EdgeQuery::MadeBy(id) => out.push(*id),
            EdgeQuery::Body(b) => out.push(b.feature),
            EdgeQuery::Not(q) | EdgeQuery::Most { of: q, .. } | EdgeQuery::Longest(q) | EdgeQuery::Shortest(q) | EdgeQuery::TangentTo(q) => q.references(out),
            EdgeQuery::Any(list) | EdgeQuery::Both(list) => list.iter().for_each(|q| q.references(out)),
            EdgeQuery::Curve(_) | EdgeQuery::Length(_) | EdgeQuery::Convex(_) => {}
        }
    }

    pub(crate) fn collect_exprs<'a>(&'a self, out: &mut Vec<&'a Expr>) {
        match self {
            EdgeQuery::Select(s) => s.collect_exprs(out),
            EdgeQuery::On(f) => f.collect_exprs(out),
            EdgeQuery::Between(pair) => {
                pair.0.collect_exprs(out);
                pair.1.collect_exprs(out);
            }
            EdgeQuery::Length(e) => out.push(e),
            EdgeQuery::Most { direction, of } => {
                out.extend(direction.iter());
                of.collect_exprs(out);
            }
            EdgeQuery::Not(q) | EdgeQuery::Longest(q) | EdgeQuery::Shortest(q) | EdgeQuery::TangentTo(q) => q.collect_exprs(out),
            EdgeQuery::Any(list) | EdgeQuery::Both(list) => list.iter().for_each(|q| q.collect_exprs(out)),
            EdgeQuery::Curve(_) | EdgeQuery::MadeBy(_) | EdgeQuery::Body(_) | EdgeQuery::Convex(_) => {}
        }
    }

    pub(crate) fn needs<'a>(&'a self, out: &mut Needs<'a>) {
        self.references(&mut out.features);
        self.holes(&mut out.holes);
    }

    fn holes<'a>(&'a self, out: &mut Vec<&'a HoleSize>) {
        match self {
            EdgeQuery::On(f) => f.holes(out),
            EdgeQuery::Between(pair) => {
                pair.0.holes(out);
                pair.1.holes(out);
            }
            EdgeQuery::Not(q) | EdgeQuery::Most { of: q, .. } | EdgeQuery::Longest(q) | EdgeQuery::Shortest(q) | EdgeQuery::TangentTo(q) => q.holes(out),
            EdgeQuery::Any(list) | EdgeQuery::Both(list) => list.iter().for_each(|q| q.holes(out)),
            _ => {}
        }
    }
}

impl FaceQuery {
    pub(crate) fn references(&self, out: &mut Vec<FeatureId>) {
        match self {
            FaceQuery::Face(k) => k.references(out),
            FaceQuery::MadeBy(id) => out.push(*id),
            FaceQuery::Body(b) => out.push(b.feature),
            FaceQuery::Touching(q) | FaceQuery::Most { of: q, .. } | FaceQuery::Largest(q) | FaceQuery::Smallest(q) | FaceQuery::Not(q) => q.references(out),
            FaceQuery::Any(list) | FaceQuery::Both(list) => list.iter().for_each(|q| q.references(out)),
            FaceQuery::All | FaceQuery::Surface(_) | FaceQuery::Radius(_) | FaceQuery::Facing(_) | FaceQuery::Hole(_) => {}
        }
    }

    pub(crate) fn collect_exprs<'a>(&'a self, out: &mut Vec<&'a Expr>) {
        match self {
            FaceQuery::Radius(e) | FaceQuery::Hole(HoleSize::Metric(e)) => out.push(e),
            FaceQuery::Facing(d) => out.extend(d.iter()),
            FaceQuery::Most { direction, of } => {
                out.extend(direction.iter());
                of.collect_exprs(out);
            }
            FaceQuery::Touching(q) | FaceQuery::Largest(q) | FaceQuery::Smallest(q) | FaceQuery::Not(q) => q.collect_exprs(out),
            FaceQuery::Any(list) | FaceQuery::Both(list) => list.iter().for_each(|q| q.collect_exprs(out)),
            FaceQuery::All | FaceQuery::Face(_) | FaceQuery::Surface(_) | FaceQuery::Hole(HoleSize::Named(_)) | FaceQuery::MadeBy(_) | FaceQuery::Body(_) => {}
        }
    }

    pub(crate) fn needs<'a>(&'a self, out: &mut Needs<'a>) {
        self.references(&mut out.features);
        self.holes(&mut out.holes);
    }

    fn holes<'a>(&'a self, out: &mut Vec<&'a HoleSize>) {
        match self {
            FaceQuery::Hole(size) => out.push(size),
            FaceQuery::Touching(q) | FaceQuery::Most { of: q, .. } | FaceQuery::Largest(q) | FaceQuery::Smallest(q) | FaceQuery::Not(q) => q.holes(out),
            FaceQuery::Any(list) | FaceQuery::Both(list) => list.iter().for_each(|q| q.holes(out)),
            _ => {}
        }
    }
}

// ----- Writing -----

fn one(word: &str, v: Value) -> Value {
    Value::obj(vec![(word, v)])
}

pub fn edge_query_value(q: &EdgeQuery) -> Value {
    let list = |l: &[EdgeQuery]| Value::Arr(l.iter().map(edge_query_value).collect());
    match q {
        EdgeQuery::Select(s) => edge_select_value(s),
        EdgeQuery::Not(q) => one("not", edge_query_value(q)),
        EdgeQuery::On(f) => one("on", face_query_value(f)),
        EdgeQuery::Between(pair) => one("between", Value::Arr(vec![face_query_value(&pair.0), face_query_value(&pair.1)])),
        EdgeQuery::Curve(word) => one("curve", Value::str(*word)),
        EdgeQuery::Length(e) => one("length", expr_value(e)),
        EdgeQuery::MadeBy(id) => one("made_by", Value::Num(id.0 as f64)),
        EdgeQuery::Body(b) => one("body", Value::str(b.text())),
        EdgeQuery::Most { direction, of } => Value::obj(vec![("most", point3_value(direction)), ("of", edge_query_value(of))]),
        EdgeQuery::Longest(q) => one("longest", edge_query_value(q)),
        EdgeQuery::Shortest(q) => one("shortest", edge_query_value(q)),
        EdgeQuery::TangentTo(q) => one("tangent_to", edge_query_value(q)),
        EdgeQuery::Convex(yes) => one("convex", Value::Bool(*yes)),
        EdgeQuery::Any(l) => one("any", list(l)),
        EdgeQuery::Both(l) => one("both", list(l)),
    }
}

pub fn face_query_value(q: &FaceQuery) -> Value {
    let list = |l: &[FaceQuery]| Value::Arr(l.iter().map(face_query_value).collect());
    match q {
        FaceQuery::All => Value::str("all"),
        FaceQuery::Face(k) => one("face", Value::str(k.text())),
        FaceQuery::Surface(word) => one("surface", Value::str(*word)),
        FaceQuery::Radius(e) => one("radius", expr_value(e)),
        FaceQuery::Facing(d) => one("facing", point3_value(d)),
        FaceQuery::Hole(HoleSize::Named(name)) => one("hole", Value::str(name.clone())),
        FaceQuery::Hole(HoleSize::Metric(e)) => one("hole", one("metric", expr_value(e))),
        FaceQuery::MadeBy(id) => one("made_by", Value::Num(id.0 as f64)),
        FaceQuery::Body(b) => one("body", Value::str(b.text())),
        FaceQuery::Touching(q) => one("touching", face_query_value(q)),
        FaceQuery::Most { direction, of } => Value::obj(vec![("most", point3_value(direction)), ("of", face_query_value(of))]),
        FaceQuery::Largest(q) => one("largest", face_query_value(q)),
        FaceQuery::Smallest(q) => one("smallest", face_query_value(q)),
        FaceQuery::Any(l) => one("any", list(l)),
        FaceQuery::Both(l) => one("both", list(l)),
        FaceQuery::Not(q) => one("not", face_query_value(q)),
    }
}

fn ask_value(word: &'static str, query: Value, count: Option<(u32, u32)>) -> Value {
    let mut items = vec![(word, query)];
    if let Some((least, most)) = count {
        items.push(("count", Value::Arr(vec![Value::Num(least as f64), Value::Num(most as f64)])));
    }
    Value::obj(items)
}

pub fn edge_ask_value(ask: &Ask<EdgeQuery>) -> Value {
    ask_value("query", edge_query_value(&ask.query), ask.count)
}

/// `{"faces": F, "count": [4, 4]}`, as it stands in place of a feature's list of faces.
pub fn face_ask_value(ask: &Ask<FaceQuery>) -> Value {
    ask_value("faces", face_query_value(&ask.query), ask.count)
}

// ----- Reading -----

fn bad(why: impl Into<String>) -> Error {
    Error::InvalidInput(why.into())
}

const EDGE_WORDS: &str = "\"all\", {\"on\": faces}, {\"between\": [faces, faces]}, {\"on_face\": name}, {\"near\": [x, y, z], \"tolerance\": d}, {\"in_box\": [min, max]}, {\"parallel\": [x, y, z]}, {\"curve\": \"line\"}, {\"radius\": r}, {\"length\": l}, {\"convex\": true}, {\"made_by\": 6}, {\"body\": \"f6\"}, {\"most\": [x, y, z], \"of\": edges}, {\"longest\": edges}, {\"shortest\": edges}, {\"tangent_to\": edges}, {\"not\": edges}, {\"any\": [...]} or {\"both\": [...]}";
const FACE_WORDS: &str = "\"all\", {\"face\": \"f6:end\"}, {\"surface\": \"plane\"}, {\"radius\": r}, {\"facing\": [x, y, z]}, {\"hole\": \"M3\"}, {\"made_by\": 6}, {\"body\": \"f6\"}, {\"touching\": faces}, {\"most\": [x, y, z], \"of\": faces}, {\"largest\": faces}, {\"smallest\": faces}, {\"not\": faces}, {\"any\": [...]} or {\"both\": [...]}";

/// How far into a query reading has got.
struct Reading {
    words: Cell<usize>,
}

impl Reading {
    fn deeper(&self, depth: usize) -> Result<usize> {
        self.words.set(self.words.get() + 1);
        if depth > MAX_DEPTH {
            return Err(bad(format!("a query is nested at most {MAX_DEPTH} deep")));
        }
        if self.words.get() > MAX_WORDS {
            return Err(bad(format!("a query has at most {MAX_WORDS} parts")));
        }
        Ok(depth + 1)
    }

    fn list<'v>(&self, v: &'v Value, word: &str) -> Result<&'v [Value]> {
        v.as_array().filter(|l| !l.is_empty()).ok_or_else(|| bad(format!("in a query, \"{word}\" takes a list of at least one")))
    }

    fn edges(&self, v: &Value, depth: usize) -> Result<EdgeQuery> {
        let depth = self.deeper(depth)?;
        if v.as_str() == Some("all") {
            return Ok(EdgeQuery::Select(EdgeSelect::All));
        }
        let boxed = |v: &Value| self.edges(v, depth).map(Box::new);
        let each = |v: &Value, word: &str| self.list(v, word)?.iter().map(|x| self.edges(x, depth)).collect::<Result<Vec<_>>>();
        Ok(match first_word(v) {
            // Those that go by names, places and sizes, as outside a query.
            Some(("on_face" | "near" | "tolerance" | "in_box" | "parallel" | "radius", _)) => EdgeQuery::Select(read_edge_select(v)?),
            Some(("between" | "ends" | "nth", _)) if v.get("between").and_then(Value::as_array).is_none_or(|l| l.iter().all(|x| x.as_str().is_some_and(|t| t != "all"))) => EdgeQuery::Select(read_edge_select(v)?),
            Some(("between", list)) => {
                known_keys(v, &["between"])?;
                let [a, b] = list.as_array().unwrap_or(&[]) else { return Err(bad("\"between\" takes two faces")) };
                // A name beside a query for faces is that face.
                let side = |x: &Value| match x.as_str() {
                    Some(name) if name != "all" => FaceKey::parse(name).map(FaceQuery::Face),
                    _ => self.faces(x, depth),
                };
                EdgeQuery::Between(Box::new((side(a)?, side(b)?)))
            }
            Some(("not", q)) => only(v, "not", boxed(q).map(EdgeQuery::Not))?,
            Some(("on", f)) => only(v, "on", self.faces(f, depth).map(EdgeQuery::On))?,
            Some(("curve", w)) => only(v, "curve", word_of(w, "curve", &CURVES).map(EdgeQuery::Curve))?,
            Some(("length", e)) => only(v, "length", read_expr(e).map(EdgeQuery::Length))?,
            Some(("made_by", id)) => only(v, "made_by", read_id(id).map(EdgeQuery::MadeBy))?,
            Some(("body", name)) => only(v, "body", read_body(name).map(EdgeQuery::Body))?,
            Some(("most" | "of", _)) => {
                let (direction, of) = read_most(v)?;
                EdgeQuery::Most { direction, of: boxed(of)? }
            }
            Some(("longest", q)) => only(v, "longest", boxed(q).map(EdgeQuery::Longest))?,
            Some(("shortest", q)) => only(v, "shortest", boxed(q).map(EdgeQuery::Shortest))?,
            Some(("tangent_to", q)) => only(v, "tangent_to", boxed(q).map(EdgeQuery::TangentTo))?,
            Some(("convex", yes)) => only(v, "convex", yes.as_bool().map(EdgeQuery::Convex).ok_or_else(|| bad("\"convex\" is true, or false for concave edges")))?,
            Some(("any", l)) => only(v, "any", each(l, "any").map(EdgeQuery::Any))?,
            Some(("both", l)) => only(v, "both", each(l, "both").map(EdgeQuery::Both))?,
            other => return Err(unknown(other, "edges", EDGE_WORDS)),
        })
    }

    fn faces(&self, v: &Value, depth: usize) -> Result<FaceQuery> {
        let depth = self.deeper(depth)?;
        match v.as_str() {
            Some("all") => return Ok(FaceQuery::All),
            Some(name) if name.contains(':') => return Err(bad(format!("in a query, a face goes by {{\"face\": \"{name}\"}}"))),
            _ => {}
        }
        let boxed = |v: &Value| self.faces(v, depth).map(Box::new);
        let each = |v: &Value, word: &str| self.list(v, word)?.iter().map(|x| self.faces(x, depth)).collect::<Result<Vec<_>>>();
        Ok(match first_word(v) {
            Some(("face", k)) => only(v, "face", k.as_str().ok_or_else(|| bad("\"face\" takes a face's name or key")).and_then(FaceKey::parse).map(FaceQuery::Face))?,
            Some(("surface", w)) => only(v, "surface", word_of(w, "surface", &SURFACES).map(FaceQuery::Surface))?,
            Some(("radius", e)) => only(v, "radius", read_expr(e).map(FaceQuery::Radius))?,
            Some(("facing", d)) => only(v, "facing", read_point3(d).map(FaceQuery::Facing))?,
            Some(("hole", size)) => only(v, "hole", read_size(size).map(FaceQuery::Hole))?,
            Some(("made_by", id)) => only(v, "made_by", read_id(id).map(FaceQuery::MadeBy))?,
            Some(("body", name)) => only(v, "body", read_body(name).map(FaceQuery::Body))?,
            Some(("touching", q)) => only(v, "touching", boxed(q).map(FaceQuery::Touching))?,
            Some(("most" | "of", _)) => {
                let (direction, of) = read_most(v)?;
                FaceQuery::Most { direction, of: boxed(of)? }
            }
            Some(("largest", q)) => only(v, "largest", boxed(q).map(FaceQuery::Largest))?,
            Some(("smallest", q)) => only(v, "smallest", boxed(q).map(FaceQuery::Smallest))?,
            Some(("not", q)) => only(v, "not", boxed(q).map(FaceQuery::Not))?,
            Some(("any", l)) => only(v, "any", each(l, "any").map(FaceQuery::Any))?,
            Some(("both", l)) => only(v, "both", each(l, "both").map(FaceQuery::Both))?,
            other => return Err(unknown(other, "faces", FACE_WORDS)),
        })
    }
}

fn first_word(v: &Value) -> Option<(&str, &Value)> {
    match v {
        Value::Obj(items) => items.first().map(|(k, x)| (k.as_str(), x)),
        _ => None,
    }
}

/// What was read of a part with one word, if it has no other.
fn only<T>(v: &Value, word: &str, read: Result<T>) -> Result<T> {
    match v {
        Value::Obj(items) if items.len() > 1 => Err(bad(format!("each part of a query says one thing, and this one says \"{word}\" and \"{}\": put them in {{\"both\": [...]}}", items[1].0))),
        _ => read,
    }
}

fn unknown(found: Option<(&str, &Value)>, what: &str, words: &str) -> Error {
    let said = found.map_or(String::new(), |(w, _)| format!("a query for {what} has no \"{w}\": "));
    bad(format!("{said}a query for {what} is one of {words}"))
}

fn word_of(v: &Value, word: &str, list: &[&'static str]) -> Result<&'static str> {
    list.iter().find(|w| v.as_str() == Some(w)).copied().ok_or_else(|| bad(format!("\"{word}\" is one of {}, not {}", list.join(", "), v.to_text())))
}

fn read_id(v: &Value) -> Result<FeatureId> {
    v.as_f64().filter(|n| n.fract() == 0.0 && *n >= 1.0 && *n < u32::MAX as f64).map(|n| FeatureId(n as u32)).ok_or_else(|| bad("\"made_by\" takes a feature's id, as in {\"made_by\": 6}"))
}

fn read_body(v: &Value) -> Result<BodyId> {
    v.as_str().ok_or_else(|| bad("\"body\" takes a body's name, as in {\"body\": \"f6\"}")).and_then(BodyId::parse)
}

fn read_size(v: &Value) -> Result<HoleSize> {
    if let Some(name) = v.as_str() {
        hole_tables::find(name)?;
        return Ok(HoleSize::Named(name.to_string()));
    }
    let metric = v.get("metric").ok_or_else(|| bad("\"hole\" takes a size as a hole feature does: \"M3\", or {\"metric\": \"screw_d\"}"))?;
    known_keys(v, &["metric"])?;
    Ok(HoleSize::Metric(read_expr(metric)?))
}

fn read_most(v: &Value) -> Result<(Point3, &Value)> {
    known_keys(v, &["most", "of"])?;
    match (v.get("most"), v.get("of")) {
        (Some(d), Some(of)) => Ok((read_point3(d)?, of)),
        _ => Err(bad("\"most\" takes a direction, and \"of\" says of what: {\"most\": [0, 0, 1], \"of\": \"all\"}")),
    }
}

fn read_count(v: &Value) -> Result<Option<(u32, u32)>> {
    let Some(count) = v.get("count") else { return Ok(None) };
    let wrong = || bad("\"count\" is the fewest and the most a query may find, as in [4, 4], from 1 up: one that finds nothing is refused as it is");
    let whole = |x: &Value| x.as_f64().filter(|n| n.fract() == 0.0 && *n >= 1.0 && *n < u32::MAX as f64).map(|n| n as u32).ok_or_else(wrong);
    match count.as_array() {
        Some([least, most]) => {
            let (least, most) = (whole(least)?, whole(most)?);
            if least > most {
                return Err(wrong());
            }
            Ok(Some((least, most)))
        }
        _ => Err(wrong()),
    }
}

/// Reads what goes after `"query"`: a question about edges.
pub fn read_edge_query(v: &Value) -> Result<EdgeQuery> {
    Reading { words: Cell::new(0) }.edges(v, 1)
}

/// Reads what goes after `"faces"`: a question about faces.
pub fn read_face_query(v: &Value) -> Result<FaceQuery> {
    Reading { words: Cell::new(0) }.faces(v, 1)
}

pub fn read_edge_ask(v: &Value) -> Result<Ask<EdgeQuery>> {
    known_keys(v, &["query", "count"])?;
    Ok(Ask { query: read_edge_query(field(v, "query", "a query")?)?, count: read_count(v)? })
}

/// Reads `{"faces": F, "count": [4, 4]}`.
pub fn read_face_ask(v: &Value) -> Result<Ask<FaceQuery>> {
    known_keys(v, &["faces", "count"])?;
    Ok(Ask { query: read_face_query(field(v, "faces", "a query for faces")?)?, count: read_count(v)? })
}

// ----- In place of a feature's list of faces -----

impl Op {
    /// The field with the faces this feature takes a list of, if it's one that takes a list to work on.
    pub(crate) fn faces_field(&self) -> Option<&'static str> {
        match self.plain() {
            Op::Shell { .. } => Some("open"),
            Op::Draft { .. } | Op::DeleteFace { .. } | Op::RemoveFaces { .. } | Op::Thicken { .. } | Op::CopyFaces { .. } | Op::Extrude { .. } | Op::Convert { .. } => Some("faces"),
            _ => None,
        }
    }

    /// The question this feature's faces are the answer to, if they aren't a list.
    pub fn asked_faces(&self) -> Option<&Ask<FaceQuery>> {
        match self {
            Op::WithFaces { faces, .. } => Some(faces),
            Op::SheetWith { op, .. } => op.asked_faces(),
            _ => None,
        }
    }

    /// The same feature with a query in place of its list of faces: `shell`, `draft`, `delete_face`, `thicken`, `copy_faces`,
    /// `extrude` and `convert` take one.
    pub fn asking_faces(self, faces: Ask<FaceQuery>) -> Result<Op> {
        if self.faces_field().is_none() {
            return Err(bad(format!("a {} takes no list of faces", self.kind())));
        }
        Ok(match self {
            Op::SheetWith { op, with } => Op::SheetWith { op: Box::new(op.asking_faces(faces)?), with },
            Op::WithFaces { op, .. } => Op::WithFaces { op, faces: Box::new(faces) },
            mut op => {
                match &mut op {
                    Op::Shell { open: list, .. } | Op::Draft { faces: list, .. } => list.clear(),
                    Op::DeleteFace { faces } | Op::RemoveFaces { faces } | Op::Thicken { faces, .. } | Op::CopyFaces { faces } | Op::Extrude { faces, .. } | Op::Convert { faces, .. } => faces.clear(),
                    _ => {}
                }
                Op::WithFaces { op: Box::new(op), faces: Box::new(faces) }
            }
        })
    }

    /// The edge selections in this feature's own fields, for what they depend on. Those that place it are looked up for its key.
    pub(crate) fn edge_selects(&self) -> Vec<&EdgeSelect> {
        match self.plain() {
            Op::Fillet { edges, .. } | Op::FilletWidth { edges, .. } | Op::FilletOverflow { edges, .. } | Op::FilletPart { edges, .. } | Op::Chamfer { edges, .. } | Op::ChamferOverflow { edges, .. } | Op::Flange { edges, .. } | Op::Hem { edges, .. } | Op::Join { edges, .. } | Op::ExtendSheet { edges, .. } => vec![edges],
            Op::Sweep { path, .. } => match path.parts().0 {
                SweepPath::Edges(edges) => vec![edges],
                _ => Vec::new(),
            },
            Op::ChamferTwo { edges, flipped, .. } | Op::FilletShaped { edges, flipped, .. } | Op::FilletCurved { edges, flipped, .. } => std::iter::once(edges).chain(flipped).collect(),
            Op::Convert { bend_edges, .. } => bend_edges.iter().collect(),
            Op::FilletRadii { sets } => sets.iter().map(|s| &s.edges).collect(),
            _ => Vec::new(),
        }
    }
}

impl Op {
    /// The feature without the choices a sheet metal one may have beside it, but with its query for faces if it has one.
    pub(crate) fn without_choices(&self) -> &Op {
        match self {
            Op::SheetWith { op, .. } => op.without_choices(),
            other => other,
        }
    }
}

impl EdgeSelect {
    /// The queries in it, which can stand in a list beside picks.
    pub(crate) fn asks<'a>(&'a self, out: &mut Vec<&'a Ask<EdgeQuery>>) {
        match self {
            EdgeSelect::Query(ask) => out.push(ask),
            EdgeSelect::Any(list) | EdgeSelect::Both(list) => list.iter().for_each(|s| s.asks(out)),
            _ => {}
        }
    }

    /// Whether a query is any part of it.
    pub fn is_asking(&self) -> bool {
        let mut asks = Vec::new();
        self.asks(&mut asks);
        !asks.is_empty()
    }
}
