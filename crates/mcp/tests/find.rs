//! The tool that tries queries out, and what a feature that fails by one says. The random test answers each query a second
//! time, straight from what `faces_list` and `edges_list` say, and the two have to agree.

use coreshape::boolean::classify::{BodyLoc, Index};
use coreshape::{v3, Body, Vec3};
use coreshape_document::json::{parse, Value};
use coreshape_document::{read_op, Document};
use coreshape_mcp::Session;
use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;

fn called(s: &mut Session, name: &str, args: &str) -> (String, bool) {
    let v = s.call_safely(name, &parse(args).unwrap_or_else(|e| panic!("{args}: {e}")));
    let text = v.get("content").and_then(Value::as_array).unwrap().iter().filter_map(|c| c.get("text")?.as_str()).collect();
    (text, v.get("isError") == Some(&Value::Bool(true)))
}

fn call(s: &mut Session, name: &str, args: &str) -> String {
    let (text, bad) = called(s, name, args);
    assert!(!bad, "{name} {args}: {text}");
    text
}

fn studio(features: &[String]) -> Session {
    let mut s = Session::new(PathBuf::from("."));
    for f in features {
        call(&mut s, "feature_add", &format!(r#"{{"feature":{f}}}"#));
    }
    s
}

fn block() -> Session {
    studio(&[
        r#"{"type":"solid","shape":"box","dx":40,"dy":30,"dz":10}"#.into(),
        r#"{"type":"hole","plane":{"point":[0,0,10],"normal":[0,0,1]},"points":[[10,10],[30,10]],"size":"M3","end":"through_all"}"#.into(),
    ])
}

#[test]
fn find_lists_what_there_is() {
    let mut s = block();
    let rims = call(&mut s, "find", r#"{"edges":{"both":[{"on":{"hole":"M3"}},{"on":{"facing":[0,0,1]}}]},"count":[2,2]}"#);
    let rims = parse(&rims).unwrap();
    let list = rims.as_array().unwrap();
    assert_eq!(list.len(), 2);
    assert_eq!(list[0].get("select").unwrap().to_text(), r#"{"between":["f1:end","f2:bore.0"]}"#);
    assert_eq!((list[0].get("name").unwrap().as_str(), list[0].get("body").unwrap().as_str()), (Some("f1:end|f2:bore.0"), Some("f1")));
    assert_eq!(list[0].get("midpoint").unwrap().as_array().unwrap()[2].as_f64(), Some(10.0));
    let top = parse(&call(&mut s, "find", r#"{"faces":{"most":[0,0,1],"of":"all"}}"#)).unwrap();
    let top = &top.as_array().unwrap()[0];
    assert_eq!((top.get("key").unwrap().as_str(), top.get("name").unwrap().as_str(), top.get("body").unwrap().as_str()), (Some("f1:end"), Some("f1:end"), Some("f1")));
    assert!(top.get("center").is_some());
    // Nothing is an empty list, before there are any holes too, and a count that's not met is an error.
    assert_eq!(call(&mut s, "find", r#"{"faces":{"hole":"M8"}}"#).trim(), "[]");
    assert_eq!(call(&mut s, "find", r#"{"faces":{"hole":"M3"},"before":2}"#).trim(), "[]");
    assert_eq!(call(&mut s, "find", r#"{"faces":"all","before":1}"#).trim(), "[]");
    let (why, bad) = called(&mut s, "find", r#"{"faces":{"hole":"M3"},"count":[3,4]}"#);
    assert!(bad && why.contains("2 faces") && why.contains("3 to 4"), "{why}");
    for wrong in [r#"{}"#, r#"{"edges":"all","faces":"all"}"#, r#"{"edges":"all","before":"f2"}"#, r#"{"edges":"all","before":7}"#, r#"{"edges":{"loop":1}}"#, r#"{"edges":"all","after":1}"#] {
        assert!(called(&mut s, "find", wrong).1, "{wrong}");
    }
    // Trying one out changes nothing.
    assert_eq!(parse(&call(&mut s, "faces_list", "{}")).unwrap().as_array().unwrap().len(), 10);
}

#[test]
fn a_failed_query_is_there_as_data() {
    let mut s = block();
    let said = call(&mut s, "feature_add", r#"{"feature":{"type":"chamfer","edges":{"query":{"on":{"hole":"M3"}},"count":[2,2]},"distance":0.3}}"#);
    let at = said.find('{').unwrap();
    let summary = parse(&said[at..]).unwrap();
    let step = summary.get("features").and_then(Value::as_array).unwrap().last().unwrap().clone();
    let fault = step.get("query_fault").unwrap_or_else(|| panic!("{said}"));
    assert_eq!(fault.get("found").unwrap().as_f64(), Some(4.0));
    assert_eq!(fault.get("expected").unwrap().to_text(), "[2,2]");
    assert_eq!(fault.get("query").unwrap().to_text(), r#"{"on":{"hole":"M3"}}"#);
    assert_eq!(fault.get("which").unwrap().as_array().unwrap().len(), 4);
    assert!(step.get("error").unwrap().as_str().unwrap().contains("4 edges"));
}

#[test]
fn a_query_can_be_highlighted() {
    let mut s = block();
    for select in [r#"{"query":{"on":{"hole":"M3"}}}"#, r#"{"query":{"body":"f1"}}"#] {
        let v = s.call_safely("render", &parse(&format!(r#"{{"highlight_edges":{select},"width":64,"height":64}}"#)).unwrap());
        assert_eq!(v.get("isError"), Some(&Value::Bool(false)), "{}", v.to_text());
    }
}

/// The guide has to say the one thing someone asking for the topmost edges would get wrong.
#[test]
fn the_guide_says_what_topmost_is() {
    let guide = call(&mut block(), "format_guide", "{}");
    assert!(guide.contains("an upright edge that only reaches the top isn't among them"));
}

// ----- At random, against the lists -----

struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() >> 11) as usize % n
    }
    fn of<'a, T>(&mut self, list: &'a [T]) -> &'a T {
        &list[self.below(list.len())]
    }
}

type Set = BTreeSet<usize>;

/// What the lists say, with the halves of round edges and faces put together: those the list gives one pick for.
struct Read {
    faces: Vec<Value>,
    edges: Vec<Value>,
    body: std::sync::Arc<Body>,
    /// For each face and edge, the first with its pick.
    face: Vec<usize>,
    edge: Vec<Option<usize>>,
    sides: Vec<Vec<usize>>,
    convex: Vec<Option<bool>>,
    /// The size of each hole feature.
    holes: BTreeMap<u32, String>,
    unsure: std::cell::Cell<bool>,
}

fn point(v: &Value) -> Vec3 {
    let l: Vec<f64> = v.as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
    v3(l[0], l[1], l[2])
}

fn word<'a>(v: &'a Value, k: &str) -> &'a str {
    v.get(k).and_then(Value::as_str).unwrap_or("")
}

impl Read {
    fn of(s: &mut Session) -> Read {
        let whole = |s: &mut Session, name: &str| parse(&call(s, name, "{}")).unwrap().as_array().unwrap().to_vec();
        // Measured body by body, as a query measures each by itself, with the names they have among all of them.
        let bodies: Vec<String> = s.outcome().bodies.iter().map(|b| b.id.text()).collect();
        let list = |s: &mut Session, name: &str| -> Vec<Value> {
            bodies.iter().flat_map(|b| parse(&call(s, name, &format!(r#"{{"body":"{b}"}}"#))).unwrap().as_array().unwrap().to_vec()).collect()
        };
        let named = |mut own: Vec<Value>, all: Vec<Value>, key: &str| {
            assert_eq!(own.len(), all.len());
            for (v, w) in own.iter_mut().zip(&all) {
                let Value::Obj(items) = v else { unreachable!() };
                items.iter_mut().find(|(k, _)| k == key).unwrap().1 = w.get(key).unwrap().clone();
            }
            own
        };
        let faces = named(list(s, "faces_list"), whole(s, "faces_list"), "key");
        let edges = named(list(s, "edges_list"), whole(s, "edges_list"), "select");
        let body = s.outcome().body.clone().unwrap();
        let alike = |list: &[Value], pick: &str| -> Vec<usize> {
            let id = |v: &Value| (word(v, "body").to_string(), v.get(pick).unwrap().to_text());
            list.iter().map(|v| list.iter().position(|w| id(w) == id(v)).unwrap()).collect()
        };
        let face = alike(&faces, "key");
        let sides: Vec<Vec<usize>> = body.edge_uses().iter().map(|l| l.iter().map(|u| u.0).collect()).collect();
        // Where one round face's halves meet there's no edge.
        let edge = alike(&edges, "select").into_iter().zip(&sides).map(|(first, on)| (on.len() < 2 || face[on[0]] != face[on[1]]).then_some(first)).collect();
        let index = Index::new(&body);
        let convex = (0..edges.len()).map(|e| (sides[e].len() == 2).then(|| convex(&body, &index, e, &sides[e])).flatten()).collect();
        let holes = s.document().features().iter().filter_map(|f| {
            let v = coreshape_document::op_value(&f.op);
            Some((f.id.0, v.get("size")?.as_str()?.to_string()))
        }).collect();
        Read { faces, edges, body, face, edge, sides, convex, holes, unsure: Default::default() }
    }

    fn whole_faces(&self, fits: impl Fn(usize) -> bool) -> Set {
        (0..self.faces.len()).filter(|&f| fits(f)).map(|f| self.face[f]).collect()
    }

    fn whole_edges(&self, fits: impl Fn(usize) -> bool) -> Set {
        (0..self.edges.len()).filter(|&e| self.edge[e].is_some() && fits(e)).filter_map(|e| self.edge[e]).collect()
    }

    fn made_by(&self, f: usize, id: f64) -> bool {
        let (name, key) = (word(&self.faces[f], "name"), word(&self.faces[f], "key"));
        let copied = key.split('{').next().unwrap().split('@').skip(1).any(|c| c.strip_prefix(&format!("f{id}.")).is_some_and(|n| n.split(|c: char| !c.is_ascii_digit()).next() != Some("0")));
        name.starts_with(&format!("f{id}:")) || copied
    }

    fn best(&self, of: &Set, all: Vec<(usize, f64)>) -> Set {
        // One is the best there is, whatever it measures.
        let all: Vec<_> = all.into_iter().filter(|(w, _)| of.contains(w)).collect();
        let most = all.iter().map(|x| x.1).fold(f64::NEG_INFINITY, f64::max);
        // Places read off a list are rounded, and lowest points found by sampling.
        // So one just about 0.0001 short of the best can go either way, and the query it's in says nothing.
        if let Some(x) = all.iter().find(|x| x.1 < most - 0.95e-4 && x.1 > most - 1.05e-4 - 1e-5) {
            self.unsure.set(true);
            eprintln!("{} short of the best", most - x.1);
        }
        all.iter().filter(|x| x.1 >= most - 1e-4).map(|x| x.0).collect()
    }

    fn faces(&self, q: &Value) -> Set {
        if q.as_str() == Some("all") {
            return self.whole_faces(|_| true);
        }
        let Value::Obj(items) = q else { panic!("{}", q.to_text()) };
        let (k, v) = &items[0];
        let num = |f: usize, k: &str| self.faces[f].get(k).and_then(Value::as_f64);
        let areas = |sign: f64| (0..self.faces.len()).map(|f| (self.face[f], sign * num(f, "area").unwrap())).collect::<Vec<_>>();
        match k.as_str() {
            "face" => self.whole_faces(|f| word(&self.faces[f], "name") == v.as_str().unwrap()),
            "surface" => self.whole_faces(|f| word(&self.faces[f], "surface") == v.as_str().unwrap()),
            "radius" => self.whole_faces(|f| num(f, "radius").is_some_and(|r| (r - v.as_f64().unwrap()).abs() < 1e-6)),
            "facing" => {
                let d = point(v).normalized();
                self.whole_faces(|f| word(&self.faces[f], "surface") == "plane" && point(self.faces[f].get("normal").unwrap()).dist(d) < 1e-5)
            }
            "hole" => self.whole_faces(|f| {
                let name = word(&self.faces[f], "name");
                let id = name[1..].split(':').next().unwrap().parse().unwrap();
                name.contains(":bore.") && self.holes.get(&id).is_some_and(|s| Some(s.as_str()) == v.as_str())
            }),
            "made_by" => self.whole_faces(|f| self.made_by(f, v.as_f64().unwrap())),
            "body" => self.whole_faces(|f| word(&self.faces[f], "body") == v.as_str().unwrap()),
            "touching" => {
                let of = self.faces(v);
                let near: Set = self.sides.iter().filter(|on| on.iter().any(|f| of.contains(&self.face[*f]))).flatten().copied().collect();
                self.whole_faces(|f| near.contains(&f) && !of.contains(&self.face[f]))
            }
            "most" => {
                let d = point(v).normalized();
                let of = self.faces(&items[1].1);
                self.best(&of, (0..self.faces.len()).map(|f| (self.face[f], point(self.faces[f].get("center").unwrap()).dot(d))).collect())
            }
            "largest" => self.best(&self.faces(v), areas(1.0)),
            "smallest" => self.best(&self.faces(v), areas(-1.0)),
            "any" => v.as_array().unwrap().iter().flat_map(|q| self.faces(q)).collect(),
            "both" => v.as_array().unwrap().iter().map(|q| self.faces(q)).reduce(|a, b| &a & &b).unwrap(),
            "not" => &self.whole_faces(|_| true) - &self.faces(v),
            other => panic!("{other}"),
        }
    }

    fn edges(&self, q: &Value) -> Set {
        if q.as_str() == Some("all") {
            return self.whole_edges(|_| true);
        }
        let Value::Obj(items) = q else { panic!("{}", q.to_text()) };
        let (k, v) = &items[0];
        let num = |e: usize, k: &str| self.edges[e].get(k).and_then(Value::as_f64);
        let on = |of: &Set| self.whole_edges(|e| self.sides[e].iter().any(|f| of.contains(&self.face[*f])));
        let lengths = |sign: f64| (0..self.edges.len()).filter_map(|e| Some((self.edge[e]?, sign * num(e, "length").unwrap()))).collect::<Vec<_>>();
        match k.as_str() {
            "on" => on(&self.faces(v)),
            "between" => {
                let l = v.as_array().unwrap();
                let (a, b) = (self.faces(&l[0]), self.faces(&l[1]));
                self.whole_edges(|e| match self.sides[e][..] {
                    [x, y] => (a.contains(&self.face[x]) && b.contains(&self.face[y])) || (a.contains(&self.face[y]) && b.contains(&self.face[x])),
                    _ => false,
                })
            }
            "curve" => self.whole_edges(|e| word(&self.edges[e], "curve") == v.as_str().unwrap()),
            "length" => self.whole_edges(|e| (num(e, "length").unwrap() - v.as_f64().unwrap()).abs() < 1e-4),
            "radius" => self.whole_edges(|e| num(e, "radius").is_some_and(|r| (r - v.as_f64().unwrap()).abs() < 1e-6)),
            "parallel" => self.whole_edges(|e| self.edges[e].get("direction").is_some_and(|d| point(d).cross(point(v).normalized()).norm() < 1e-5)),
            "in_box" => {
                let l = v.as_array().unwrap();
                let (a, b) = (point(&l[0]), point(&l[1]));
                self.whole_edges(|e| {
                    let m = point(self.edges[e].get("midpoint").unwrap());
                    m.x >= a.x && m.x <= b.x && m.y >= a.y && m.y <= b.y && m.z >= a.z && m.z <= b.z
                })
            }
            "made_by" => on(&self.whole_faces(|f| self.made_by(f, v.as_f64().unwrap()))),
            "body" => self.whole_edges(|e| word(&self.edges[e], "body") == v.as_str().unwrap()),
            "most" => {
                let d = point(v).normalized();
                let of = self.edges(&items[1].1);
                let mut low: BTreeMap<usize, f64> = BTreeMap::new();
                for (e, edge) in self.body.edges.iter().enumerate() {
                    let Some(w) = self.edge[e].filter(|w| of.contains(w)) else { continue };
                    let here = (0..=1000).map(|k| edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 1000.0).dot(d)).fold(f64::MAX, f64::min);
                    low.entry(w).and_modify(|l| *l = l.min(here)).or_insert(here);
                }
                self.best(&of, low.into_iter().collect())
            }
            "longest" => self.best(&self.edges(v), lengths(1.0)),
            "shortest" => self.best(&self.edges(v), lengths(-1.0)),
            "convex" => self.whole_edges(|e| self.convex[e] == v.as_bool()),
            "any" => v.as_array().unwrap().iter().flat_map(|q| self.edges(q)).collect(),
            "both" => v.as_array().unwrap().iter().map(|q| self.edges(q)).reduce(|a, b| &a & &b).unwrap(),
            "not" => &self.whole_edges(|_| true) - &self.edges(v),
            other => panic!("{other}"),
        }
    }
}

/// Which side of half a turn the material round an edge's middle takes up, by how much of a small ring round it is inside.
fn convex(body: &Body, index: &Index, e: usize, sides: &[usize]) -> Option<bool> {
    let edge = &body.edges[e];
    let (t, dt) = ((edge.t0 + edge.t1) / 2.0, (edge.t1 - edge.t0) * 1e-5);
    let along = (edge.curve.eval(t + dt) - edge.curve.eval(t - dt)).normalized();
    let m = edge.eval_mid();
    let x = along.any_perpendicular();
    let y = along.cross(x);
    let inside = (0..96).filter(|k| {
        let a = (*k as f64 + 0.37) * std::f64::consts::TAU / 96.0;
        matches!(index.locate_in_body(m + (x * a.cos() + y * a.sin()) * 1e-3), BodyLoc::Inside)
    }).count();
    let normal = |f: usize| body.faces[f].outward_normal(m);
    // Smooth is for the faces to say: a ring is only so round.
    (normal(sides[0]).dot(normal(sides[1])) < 1.0 - 5e-7).then_some(inside < 48)
}

fn face_query(r: &mut Random, read: &Read, depth: usize) -> String {
    let any = read.faces[r.below(read.faces.len())].clone();
    let plain = depth == 0 || r.below(5) < 2;
    let sub = |r: &mut Random| face_query(r, read, depth.saturating_sub(1));
    if plain {
        return match r.below(9) {
            0 => "\"all\"".into(),
            1 => format!(r#"{{"face":"{}"}}"#, word(&any, "name")),
            2 | 3 => format!(r#"{{"surface":"{}"}}"#, word(&any, "surface")),
            4 => format!(r#"{{"radius":{}}}"#, any.get("radius").and_then(Value::as_f64).unwrap_or(1.7)),
            5 => format!(r#"{{"facing":{}}}"#, any.get("normal").unwrap().to_text()),
            6 => format!(r#"{{"hole":"{}"}}"#, r.of(&["M3", "M4", "M5"])),
            7 => format!(r#"{{"made_by":{}}}"#, 1 + r.below(8)),
            _ => format!(r#"{{"body":"{}"}}"#, r.of(&["f1", "f2", "f3"])),
        };
    }
    match r.below(8) {
        0 => format!(r#"{{"touching":{}}}"#, sub(r)),
        1 | 2 => format!(r#"{{"most":{},"of":{}}}"#, direction(r), sub(r)),
        3 => format!(r#"{{"largest":{}}}"#, sub(r)),
        4 => format!(r#"{{"smallest":{}}}"#, sub(r)),
        5 => format!(r#"{{"any":[{},{}]}}"#, sub(r), sub(r)),
        6 => format!(r#"{{"both":[{},{}]}}"#, sub(r), sub(r)),
        _ => format!(r#"{{"not":{}}}"#, sub(r)),
    }
}

fn direction(r: &mut Random) -> &'static str {
    *r.of(&["[0,0,1]", "[0,0,-1]", "[1,0,0]", "[0,-2,0]", "[1,2,3]", "[-0.3,0.7,0.2]"])
}

fn edge_query(r: &mut Random, read: &Read, depth: usize) -> String {
    let any = read.edges[r.below(read.edges.len())].clone();
    let plain = depth == 0 || r.below(5) < 2;
    let sub = |r: &mut Random| edge_query(r, read, depth.saturating_sub(1));
    if plain {
        return match r.below(10) {
            0 => "\"all\"".into(),
            1 => format!(r#"{{"curve":"{}"}}"#, word(&any, "curve")),
            2 => format!(r#"{{"length":{}}}"#, any.get("length").unwrap().to_text()),
            3 => format!(r#"{{"radius":{}}}"#, any.get("radius").and_then(Value::as_f64).unwrap_or(1.7)),
            4 => format!(r#"{{"parallel":{}}}"#, any.get("direction").map_or("[0,0,1]".into(), Value::to_text)),
            5 => format!(r#"{{"made_by":{}}}"#, 1 + r.below(8)),
            6 => format!(r#"{{"body":"{}"}}"#, r.of(&["f1", "f2", "f3"])),
            7 => format!(r#"{{"convex":{}}}"#, r.below(2) == 0),
            8 => r#"{"in_box":[[-1.003,-1.003,3.003],[31.003,22.003,60.003]]}"#.into(),
            _ => format!(r#"{{"on":{}}}"#, face_query(r, read, 0)),
        };
    }
    match r.below(9) {
        0 | 1 => format!(r#"{{"on":{}}}"#, face_query(r, read, depth - 1)),
        2 => format!(r#"{{"between":[{},{}]}}"#, face_query(r, read, depth - 1), face_query(r, read, depth - 1)),
        3 | 4 => format!(r#"{{"most":{},"of":{}}}"#, direction(r), sub(r)),
        5 => format!(r#"{{"{}":{}}}"#, r.of(&["longest", "shortest"]), sub(r)),
        6 => format!(r#"{{"any":[{},{}]}}"#, sub(r), sub(r)),
        7 => format!(r#"{{"both":[{},{}]}}"#, sub(r), sub(r)),
        _ => format!(r#"{{"not":{}}}"#, sub(r)),
    }
}

/// A block or two with holes, a pattern of them, blends, a boss and a slanted cut, whichever of them build.
fn model(r: &mut Random) -> Session {
    let mut doc = Document::new();
    let mut try_to = |text: String| {
        let id = doc.add(read_op(&parse(&text).unwrap(), &[]).unwrap_or_else(|e| panic!("{text}: {e}"))).unwrap();
        if doc.rebuild(None).failed.is_some() {
            doc.delete(id).unwrap();
            return None;
        }
        Some(id.0)
    };
    let (w, d, h) = (40 + 5 * r.below(6), 30 + 5 * r.below(4), 8 + r.below(6));
    try_to(format!(r#"{{"type":"solid","shape":"box","dx":{w},"dy":{d},"dz":{h}}}"#));
    if r.below(3) > 0 {
        try_to(format!(r#"{{"type":"solid","shape":"box","dx":{w},"dy":20,"dz":{},"at":{{"origin":[0,80,0],"z":[0,0,1],"x":[1,0,0]}},"mode":"new_body"}}"#, h + r.below(3)));
    }
    let top = format!(r#""plane":{{"point":[0,0,{h}],"normal":[0,0,1]}}"#);
    let mut hole = None;
    for x in [8, 20] {
        let style = r.of(&["simple", "counterbore", "countersink"]);
        let size = r.of(&["M3", "M4"]);
        let end = r.of(&[r#""end":"through_all""#, r#""depth":5"#]);
        let made = try_to(format!(r#"{{"type":"hole",{top},"points":[[{x},8],[{x},90]],"style":"{style}","size":"{size}",{end}}}"#));
        hole = hole.or(made);
    }
    if let Some(id) = hole.filter(|_| r.below(2) == 0) {
        try_to(format!(r#"{{"type":"pattern","of":[{id}],"direction":[0,1,0],"count":2,"spacing":11}}"#));
    }
    if r.below(2) == 0 {
        let (tip, mode) = (*r.of(&["0", "0.3"]), *r.of(&["add", "remove"]));
        try_to(format!(r#"{{"type":"solid","shape":"cylinder","radius":5,"height":9,"at":{{"origin":[32,20,{h}],"z":[0,{tip},1],"x":[1,0,0]}},"mode":"{mode}"}}"#));
    }
    let blend = *r.of(&["fillet", "chamfer"]);
    let size = if blend == "fillet" { "radius" } else { "distance" };
    try_to(format!(r#"{{"type":"{blend}","edges":{{"query":{{"both":[{{"parallel":[0,0,1]}},{{"convex":true}}]}}}},"{size}":2}}"#));
    try_to(r#"{"type":"fillet","edges":{"query":{"most":[0,0,1],"of":"all"}},"radius":0.5}"#.to_string());
    let mut s = Session::new(PathBuf::from("."));
    let opened = s.call_safely("document_open", &Value::obj(vec![("text", Value::str(doc.save_text()))]));
    assert_eq!(opened.get("isError"), Some(&Value::Bool(false)), "{}", opened.to_text());
    s
}

#[test]
fn queries_at_random_find_what_the_lists_say() {
    let count = |name: &str, usual: usize| std::env::var(name).ok().and_then(|n| n.parse().ok()).unwrap_or(usual);
    let (models, queries, seed) = (count("QUERY_MODELS", 12), count("QUERY_EACH", 60), count("QUERY_SEED", 1));
    let (mut some, mut wrong, mut unsure) = (0, 0, 0);
    for m in 0..models {
        let mut r = Random((seed as u64 * 1_000_003 + m as u64 + 1).wrapping_mul(0x9e3779b97f4a7c15) | 1);
        let mut s = model(&mut r);
        let read = Read::of(&mut s);
        for i in 0..queries {
            let faces = i % 2 == 0;
            let (kind, q) = if faces { ("faces", face_query(&mut r, &read, 3)) } else { ("edges", edge_query(&mut r, &read, 3)) };
            let query = parse(&q).unwrap();
            read.unsure.set(false);
            let want = if faces { read.faces(&query) } else { read.edges(&query) };
            unsure += read.unsure.get() as usize;
            if read.unsure.get() {
                continue;
            }
            let (list, pick, place) = if faces { (&read.faces, "key", "center") } else { (&read.edges, "select", "midpoint") };
            let want: Vec<String> = want.iter().map(|&i| format!("{} {}", word(&list[i], "body"), list[i].get(pick).unwrap().to_text())).collect();
            let got = parse(&call(&mut s, "find", &format!(r#"{{"{kind}":{q}}}"#))).unwrap();
            let got = got.as_array().unwrap();
            some += (!got.is_empty()) as usize;
            let said: Vec<String> = got.iter().map(|v| format!("{} {}", word(v, "body"), v.get(pick).unwrap().to_text())).collect();
            let placed = got.iter().all(|v| list.iter().any(|w| w.get(pick) == v.get(pick) && w.get("body") == v.get("body") && w.get(place) == v.get(place)));
            if said != want || !placed {
                wrong += 1;
                let only = |a: &[String], b: &[String]| a.iter().filter(|x| !b.contains(x)).cloned().collect::<Vec<_>>();
                eprintln!("model {m}, {kind} {q}\n  finds but shouldn't {:?}\n  doesn't but should {:?}\n  places right: {placed}", only(&said, &want), only(&want, &said));
            }
        }
    }
    assert_eq!(wrong, 0, "of {}", models * queries);
    assert!(unsure * 50 < models * queries, "{unsure} were too close to say");
    assert!(some * 3 > models * queries, "only {some} of them found anything");
}
