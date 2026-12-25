//! What a drawing is made from: the body, how the faces, edges and points its dimensions name are looked up, and the
//! threads its holes have.

use crate::Thread;
use coreshape::error::{Error, Result};
use coreshape::math::*;
use coreshape::Body;
use coreshape_document::json::Value;
use coreshape_document::{edge_picks, edge_select_value, face_keys, find_one, read_edge_select, select_edges, Env, FaceKey};
use std::cell::OnceCell;

/// What a dimension names, on the body that's drawn: faces and edges by their numbers there. A round face the kernel keeps
/// in two halves is two faces, and a whole rim two edges.
#[derive(Clone, Debug, PartialEq)]
pub enum Found {
    Point(Vec3),
    Faces(Vec<usize>),
    Edges(Vec<usize>),
}

/// One face or edge of the body that's drawn.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Thing {
    Face(usize),
    Edge(usize),
}

/// What a drawing shows.
#[derive(Clone, Copy)]
pub struct Shown<'a> {
    pub body: &'a Body,
    /// Looks up what a dimension names, as `Spot::Ref` holds it.
    pub find: &'a dyn Fn(&Value) -> Result<Found>,
    /// How a dimension would name a face or edge, the other way round, for listing the choices.
    pub name: &'a dyn Fn(Thing) -> Option<Value>,
    pub threads: &'a [Thread],
}

/// Looks up a `{"face": key}` or an `{"edge": selection}` on a body, or gives nothing if it's another form. `env` has the
/// parameters an edge selection may use.
pub fn find_on(body: &Body, v: &Value, env: &Env) -> Option<Result<Found>> {
    if let Some(key) = v.get("face") {
        return Some(match key.as_str() {
            Some(text) => FaceKey::parse(text).and_then(|k| find_one(body, &k)).map(Found::Faces),
            None => Err(Error::InvalidInput("\"face\" is a face's key, as in {\"face\": \"f7:side.1\"}".into())),
        });
    }
    v.get("edge").map(|query| {
        let found = select_edges(&read_edge_select(query)?, body, env)?;
        if found.is_empty() {
            return Err(Error::InvalidInput(format!("the edge {} no longer exists in the model", query.to_text())));
        }
        Ok(Found::Edges(found))
    })
}

/// The names of a body's faces and edges, worked out when they're first wanted.
pub struct Names<'a> {
    body: &'a Body,
    faces: OnceCell<Vec<FaceKey>>,
    edges: OnceCell<Vec<Value>>,
}

impl<'a> Names<'a> {
    pub fn of(body: &'a Body) -> Names<'a> {
        Names { body, faces: OnceCell::new(), edges: OnceCell::new() }
    }

    /// As a dimension names it: `{"face": "f2:side.0"}`.
    pub fn name(&self, thing: Thing) -> Option<Value> {
        let faces = self.faces.get_or_init(|| face_keys(self.body));
        match thing {
            Thing::Face(f) => faces.get(f).map(|k| Value::obj(vec![("face", Value::str(k.text()))])),
            Thing::Edge(e) => {
                let edges = self.edges.get_or_init(|| edge_picks(self.body, faces).iter().map(edge_select_value).collect());
                edges.get(e).map(|v| Value::obj(vec![("edge", v.clone())]))
            }
        }
    }
}
