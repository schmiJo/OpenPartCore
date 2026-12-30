//! Sketches and results as JSON, for files, the saveable history and tools.
//!
//! Readers refuse what they don't understand, in the same way the document format does: a sketch
//! that silently lost a constraint would be worse than an error.

use crate::expr::Expr;
use crate::fault::{bad, Bad, Fault, Reason};
use crate::json::{self, Value};
use crate::model::*;
use crate::spline::SplineShape;
use crate::imprint::FaceEdge;
use crate::others::Other;
use crate::regions::{Arrangement, Ignored, Loop, Region, RegionBy, RegionId, Seg, SegKind, WhyIgnored};
use crate::solve::*;

pub const SKETCH_FORMAT: &str = "coreshape-sketch";
pub const SKETCH_VERSION: f64 = 1.0;

type R<T> = Result<T, Bad>;

fn value(message: impl Into<String>) -> Bad {
    bad(Reason::BadValue, &[], message)
}

fn known(v: &Value, allowed: &[&str]) -> R<()> {
    match v {
        Value::Obj(items) => {
            for (k, _) in items {
                if !allowed.contains(&k.as_str()) {
                    return Err(bad(Reason::UnknownField, &[], format!("unknown field \"{k}\"; expected one of: {}", allowed.join(", "))));
                }
            }
            Ok(())
        }
        _ => Err(value(format!("expected an object with fields: {}", allowed.join(", ")))),
    }
}

fn field<'a>(v: &'a Value, key: &str, what: &str) -> R<&'a Value> {
    v.get(key).ok_or_else(|| bad(Reason::MissingField, &[], format!("{what} needs a \"{key}\"")))
}

fn point(v: &Value) -> R<P2> {
    match v.as_array() {
        Some([a, b]) => match (a.as_f64(), b.as_f64()) {
            (Some(a), Some(b)) => Ok([a, b]),
            _ => Err(value("a point is written [x, y], with numbers")),
        },
        _ => Err(value("a point is written [x, y]")),
    }
}

fn number(v: &Value, key: &str, what: &str) -> R<f64> {
    field(v, key, what)?.as_f64().ok_or_else(|| value(format!("\"{key}\" must be a number")))
}

fn p2_value(p: P2) -> Value {
    Value::Arr(vec![Value::Num(p[0]), Value::Num(p[1])])
}

fn reference(v: &Value) -> R<Ref> {
    match v {
        Value::Str(s) => Ref::parse(s).map_err(|why| bad(Reason::BadReference, &[], why)),
        Value::Num(n) if n.fract() == 0.0 && *n >= 1.0 && *n < 4e9 => Ok(EntityId(*n as u32).whole()),
        _ => Err(bad(Reason::BadReference, &[], "a reference is written like \"7\", \"7.start\" or \"origin\"")),
    }
}

fn ref_field(v: &Value, key: &str, what: &str) -> R<Ref> {
    reference(field(v, key, what)?)
}

fn opt_ref(v: &Value, key: &str) -> R<Option<Ref>> {
    match v.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(r) => reference(r).map(Some),
    }
}

fn entity_field(v: &Value, key: &str, what: &str) -> R<EntityId> {
    let r = ref_field(v, key, what)?;
    if r.part != Part::Whole {
        return Err(bad(Reason::NotWhole, &[r.entity], format!("\"{key}\" must name a whole entity, not {}", r.name())));
    }
    Ok(r.entity)
}

fn expr_value(e: &Expr) -> Value {
    match e.as_number() {
        Some(n) => Value::Num(n),
        None => Value::str(e.text()),
    }
}

fn read_expr(v: &Value) -> R<Expr> {
    match v {
        Value::Num(n) => Ok(Expr::number(*n)),
        Value::Str(s) => Expr::parse(s).map_err(value),
        _ => Err(value("a dimension must be a number or an expression in quotes")),
    }
}

fn value_field(v: &Value, what: &str) -> R<Expr> {
    read_expr(field(v, "value", what)?)
}

fn r(x: Ref) -> Value {
    Value::str(x.name())
}

fn e(x: EntityId) -> Value {
    Value::str(x.whole().name())
}

/// A constraint's fields as JSON, without its id.
pub fn rule_value(rule: &Rule) -> Vec<(&'static str, Value)> {
    let mut items = vec![("type", Value::str(rule.kind()))];
    match rule {
        Rule::Coincident { a, b } => {
            items.push(("a", self::r(*a)));
            items.push(("b", self::r(*b)));
        }
        Rule::Horizontal { a, b } | Rule::Vertical { a, b } => {
            items.push(("a", self::r(*a)));
            if let Some(b) = b {
                items.push(("b", self::r(*b)));
            }
        }
        Rule::Parallel { a, b }
        | Rule::Perpendicular { a, b }
        | Rule::Tangent { a, b }
        | Rule::Equal { a, b }
        | Rule::Concentric { a, b }
        | Rule::Normal { a, b } => {
            items.push(("a", self::e(*a)));
            items.push(("b", self::e(*b)));
        }
        Rule::Midpoint { point, line } => {
            items.push(("point", self::r(*point)));
            items.push(("line", self::e(*line)));
        }
        Rule::Symmetric { a, b, about } => {
            items.push(("a", self::r(*a)));
            items.push(("b", self::r(*b)));
            items.push(("about", self::r(*about)));
        }
        Rule::Fix { what, at } => {
            items.push(("what", self::r(*what)));
            items.push(("at", Value::Arr(at.iter().map(|v| Value::Num(*v)).collect())));
        }
        Rule::Distance { a, b, value } => {
            items.push(("a", self::r(*a)));
            if let Some(b) = b {
                items.push(("b", self::r(*b)));
            }
            items.push(("value", expr_value(value)));
        }
        Rule::HorizontalDistance { a, b, value } | Rule::VerticalDistance { a, b, value } => {
            items.push(("a", self::r(*a)));
            items.push(("b", self::r(*b)));
            items.push(("value", expr_value(value)));
        }
        Rule::Radius { of, value } | Rule::MajorRadius { of, value } | Rule::MinorRadius { of, value } | Rule::Diameter { of, value } => {
            items.push(("of", self::e(*of)));
            items.push(("value", expr_value(value)));
        }
        Rule::Angle { a, b, value } => {
            items.push(("a", self::e(*a)));
            if let Some(b) = b {
                items.push(("b", self::e(*b)));
            }
            items.push(("value", expr_value(value)));
        }
    }
    items
}

/// Reads a constraint's fields. `extra` lists fields that belong to the caller.
pub fn read_rule(v: &Value, extra: &[&str]) -> Result<Rule, String> {
    rule_from(v, extra).map_err(String::from)
}

fn rule_from(v: &Value, extra: &[&str]) -> R<Rule> {
    let check = |own: &[&str]| -> R<()> {
        let mut all = vec!["type"];
        all.extend_from_slice(own);
        all.extend_from_slice(extra);
        known(v, &all)
    };
    let kind = field(v, "type", "a constraint")?.as_str().unwrap_or("");
    let what = format!("a {kind} constraint");
    let w = what.as_str();
    Ok(match kind {
        "coincident" => {
            check(&["a", "b"])?;
            Rule::Coincident { a: ref_field(v, "a", w)?, b: ref_field(v, "b", w)? }
        }
        "horizontal" | "vertical" => {
            check(&["a", "b"])?;
            let (a, b) = (ref_field(v, "a", w)?, opt_ref(v, "b")?);
            if kind == "horizontal" {
                Rule::Horizontal { a, b }
            } else {
                Rule::Vertical { a, b }
            }
        }
        "parallel" | "perpendicular" | "tangent" | "equal" | "concentric" | "normal" => {
            check(&["a", "b"])?;
            let (a, b) = (entity_field(v, "a", w)?, entity_field(v, "b", w)?);
            match kind {
                "parallel" => Rule::Parallel { a, b },
                "perpendicular" => Rule::Perpendicular { a, b },
                "tangent" => Rule::Tangent { a, b },
                "equal" => Rule::Equal { a, b },
                "concentric" => Rule::Concentric { a, b },
                _ => Rule::Normal { a, b },
            }
        }
        "midpoint" => {
            check(&["point", "line"])?;
            Rule::Midpoint { point: ref_field(v, "point", w)?, line: entity_field(v, "line", w)? }
        }
        "symmetric" => {
            check(&["a", "b", "about"])?;
            Rule::Symmetric { a: ref_field(v, "a", w)?, b: ref_field(v, "b", w)?, about: ref_field(v, "about", w)? }
        }
        "fix" => {
            check(&["what", "at"])?;
            let at = field(v, "at", w)?
                .as_array()
                .ok_or_else(|| value("\"at\" must be a list of numbers"))?
                .iter()
                .map(|n| n.as_f64().ok_or_else(|| value("\"at\" must be a list of numbers")))
                .collect::<R<Vec<f64>>>()?;
            Rule::Fix { what: ref_field(v, "what", w)?, at }
        }
        "distance" => {
            check(&["a", "b", "value"])?;
            Rule::Distance { a: ref_field(v, "a", w)?, b: opt_ref(v, "b")?, value: value_field(v, w)? }
        }
        "horizontal_distance" | "vertical_distance" => {
            check(&["a", "b", "value"])?;
            let (a, b, value) = (ref_field(v, "a", w)?, ref_field(v, "b", w)?, value_field(v, w)?);
            if kind == "horizontal_distance" {
                Rule::HorizontalDistance { a, b, value }
            } else {
                Rule::VerticalDistance { a, b, value }
            }
        }
        "radius" | "diameter" | "major_radius" | "minor_radius" => {
            check(&["of", "value"])?;
            let (of, value) = (entity_field(v, "of", w)?, value_field(v, w)?);
            match kind {
                "radius" => Rule::Radius { of, value },
                "diameter" => Rule::Diameter { of, value },
                "major_radius" => Rule::MajorRadius { of, value },
                _ => Rule::MinorRadius { of, value },
            }
        }
        "angle" => {
            check(&["a", "b", "value"])?;
            let b = match opt_ref(v, "b")? {
                Some(x) if x.part != Part::Whole => return Err(bad(Reason::NotWhole, &[x.entity], "an angle's \"b\" must name a whole line")),
                Some(x) => Some(x.entity),
                None => None,
            };
            Rule::Angle { a: entity_field(v, "a", w)?, b, value: value_field(v, w)? }
        }
        other => {
            return Err(bad(Reason::UnknownType, &[], format!(
                "unknown constraint \"{other}\"; expected coincident, horizontal, vertical, parallel, perpendicular, tangent, equal, midpoint, concentric, symmetric, normal, fix, distance, horizontal_distance, vertical_distance, radius, diameter, major_radius, minor_radius or angle"
            )))
        }
    })
}

/// The point of `{"inside": [12, 4]}`, which picks the region it's in. `allowed` lists all the fields there can be. Like every
/// place in a sketch, it's in numbers.
pub fn read_inside(v: &Value, allowed: &[&str]) -> Result<P2, String> {
    known(v, allowed)?;
    let form = || "a region is picked by a point in it as {\"inside\": [12, 4]}, two numbers in the sketch's own coordinates".to_string();
    let p = point(v.get("inside").ok_or_else(form)?).map_err(|_| form())?;
    if p.iter().all(|x| x.is_finite() && x.abs() <= 1e12) { Ok(p) } else { Err(form()) }
}

/// An entity's shape as JSON fields.
pub fn geometry_value(g: &Geometry) -> Vec<(&'static str, Value)> {
    let mut items = vec![("type", Value::str(g.kind()))];
    match *g {
        Geometry::Spline(ref shape) => {
            items.push(("degree", Value::Num(shape.degree as f64)));
            items.push(("points", Value::Arr(shape.points.iter().map(|q| p2_value(*q)).collect())));
            items.push(("knots", Value::Arr(shape.knots.iter().map(|k| Value::Num(*k)).collect())));
            if shape.weights.iter().any(|w| *w != 1.0) {
                items.push(("weights", Value::Arr(shape.weights.iter().map(|w| Value::Num(*w)).collect())));
            }
            if !shape.through_at.is_empty() {
                items.push(("through_at", Value::Arr(shape.through_at.iter().map(|t| Value::Num(*t)).collect())));
            }
            if shape.closed {
                items.push(("closed", Value::Bool(true)));
            }
        }
        Geometry::Point { at } => items.push(("at", p2_value(at))),
        Geometry::Line { start, end } => {
            items.push(("start", p2_value(start)));
            items.push(("end", p2_value(end)));
        }
        Geometry::Circle { center, radius } => {
            items.push(("center", p2_value(center)));
            items.push(("radius", Value::Num(radius)));
        }
        Geometry::Arc { center, radius, start, end } => {
            items.push(("center", p2_value(center)));
            items.push(("radius", Value::Num(radius)));
            items.push(("start", p2_value(start)));
            items.push(("end", p2_value(end)));
        }
        Geometry::Ellipse { center, major, minor } => {
            items.push(("center", p2_value(center)));
            items.push(("major", p2_value(major)));
            items.push(("minor", Value::Num(minor)));
        }
        Geometry::EllipticalArc { center, major, minor, start, end } => {
            items.push(("center", p2_value(center)));
            items.push(("major", p2_value(major)));
            items.push(("minor", Value::Num(minor)));
            items.push(("start", p2_value(start)));
            items.push(("end", p2_value(end)));
        }
    }
    items
}

/// Reads an entity's shape. `extra` lists fields that belong to the caller.
pub fn read_geometry(v: &Value, extra: &[&str]) -> Result<Geometry, String> {
    geometry_from(v, extra).map_err(String::from)
}

fn geometry_from(v: &Value, extra: &[&str]) -> R<Geometry> {
    let check = |own: &[&str]| -> R<()> {
        let mut all = vec!["type"];
        all.extend_from_slice(own);
        all.extend_from_slice(extra);
        known(v, &all)
    };
    let kind = field(v, "type", "an entity")?.as_str().unwrap_or("");
    let what = format!("a {kind}");
    let w = what.as_str();
    Ok(match kind {
        "point" => {
            check(&["at"])?;
            Geometry::Point { at: point(field(v, "at", w)?)? }
        }
        "line" => {
            check(&["start", "end"])?;
            Geometry::Line { start: point(field(v, "start", w)?)?, end: point(field(v, "end", w)?)? }
        }
        "circle" => {
            check(&["center", "radius"])?;
            Geometry::Circle { center: point(field(v, "center", w)?)?, radius: number(v, "radius", w)? }
        }
        "arc" => {
            check(&["center", "radius", "start", "end"])?;
            Geometry::Arc {
                center: point(field(v, "center", w)?)?,
                radius: number(v, "radius", w)?,
                start: point(field(v, "start", w)?)?,
                end: point(field(v, "end", w)?)?,
            }
        }
        "ellipse" => {
            check(&["center", "major", "minor"])?;
            Geometry::Ellipse { center: point(field(v, "center", w)?)?, major: point(field(v, "major", w)?)?, minor: number(v, "minor", w)? }
        }
        "elliptical_arc" => {
            check(&["center", "major", "minor", "start", "end"])?;
            Geometry::EllipticalArc {
                center: point(field(v, "center", w)?)?,
                major: point(field(v, "major", w)?)?,
                minor: number(v, "minor", w)?,
                start: point(field(v, "start", w)?)?,
                end: point(field(v, "end", w)?)?,
            }
        }
        "spline" => {
            let spline = |message: String| bad(Reason::BadSpline, &[], message);
            check(&["degree", "points", "knots", "weights", "through", "through_at", "closed"])?;
            let closed = match v.get("closed") {
                None => false,
                Some(Value::Bool(b)) => *b,
                Some(_) => return Err(value("a spline's \"closed\" must be true or false".to_string())),
            };
            let numbers = |key: &str| -> R<Option<Vec<f64>>> {
                match v.get(key) {
                    None => Ok(None),
                    Some(list) => list
                        .as_array()
                        .ok_or_else(|| value(format!("a spline's \"{key}\" must be a list of numbers")))?
                        .iter()
                        .map(|n| n.as_f64().ok_or_else(|| value(format!("a spline's \"{key}\" must be a list of numbers"))))
                        .collect::<R<Vec<f64>>>()
                        .map(Some),
                }
            };
            let points_of = |key: &str| -> R<Option<Vec<P2>>> {
                match v.get(key) {
                    None => Ok(None),
                    Some(list) => list
                        .as_array()
                        .ok_or_else(|| value(format!("a spline's \"{key}\" must be a list of points")))?
                        .iter()
                        .map(point)
                        .collect::<R<Vec<P2>>>()
                        .map(Some),
                }
            };
            // Hand-written files can just say what it goes through.
            let shape = if let Some(through) = points_of("through")? {
                if v.get("points").is_some() || v.get("knots").is_some() {
                    return Err(spline("a spline has either \"through\" or \"points\", not both".to_string()));
                }
                if v.get("through_at").is_some() {
                    return Err(spline("a spline's \"through_at\" goes with its \"points\" and \"knots\", as it's parameters between those".to_string()));
                }
                if closed {
                    SplineShape::through_closed(&through).map_err(spline)?
                } else {
                    SplineShape::through(&through).map_err(spline)?
                }
            } else {
                let points = points_of("points")?.ok_or_else(|| bad(Reason::MissingField, &[], "a spline needs \"points\" or \"through\""))?;
                let degree = match v.get("degree") {
                    Some(d) => d.as_f64().filter(|d| d.fract() == 0.0 && *d >= 0.0 && *d < 100.0).ok_or_else(|| value("a spline's degree must be a whole number"))? as usize,
                    None => 3.min(points.len().saturating_sub(1)),
                };
                let mut shape = match numbers("knots")? {
                    Some(knots) => {
                        let n = points.len();
                        SplineShape::new(degree, knots, points, vec![1.0; n]).map_err(spline)?
                    }
                    None => SplineShape::uniform(degree, points).map_err(spline)?,
                };
                if let Some(weights) = numbers("weights")? {
                    shape.weights = weights;
                    shape.check().map_err(spline)?;
                }
                if closed {
                    shape = shape.closing().map_err(spline)?;
                }
                if let Some(at) = numbers("through_at")? {
                    shape = shape.keeping(at).map_err(spline)?;
                }
                shape
            };
            Geometry::Spline(std::sync::Arc::new(shape))
        }
        other => return Err(bad(Reason::UnknownType, &[], format!("unknown entity \"{other}\"; expected point, line, circle, arc, ellipse, elliptical_arc or spline"))),
    })
}

fn id_field(v: &Value, what: &str) -> R<u32> {
    let n = field(v, "id", what)?.as_f64().ok_or_else(|| value(format!("{what}'s id must be a whole number")))?;
    if n.fract() != 0.0 || !(1.0..4e9).contains(&n) {
        return Err(value(format!("{what}'s id must be a whole number from 1")));
    }
    Ok(n as u32)
}

impl Sketch {
    pub fn to_json(&self) -> Value {
        let entities = self
            .entities
            .iter()
            .map(|e| {
                let mut items = vec![("id", Value::Num(e.id.0 as f64))];
                match &e.projection {
                    // Projected geometry is construction unless it says it isn't, and keeps where it was as it was drawn.
                    Some(p) => {
                        items.push(("type", Value::str("projected")));
                        items.push(("from", p.from.clone()));
                        if p.placed {
                            items.push(("geometry", Value::obj(geometry_value(&e.geometry))));
                        }
                        if !e.construction {
                            items.push(("construction", Value::Bool(false)));
                        }
                    }
                    None => {
                        items.extend(geometry_value(&e.geometry));
                        if e.construction {
                            items.push(("construction", Value::Bool(true)));
                        }
                    }
                }
                Value::obj(items)
            })
            .collect();
        let constraints = self
            .constraints
            .iter()
            .map(|c| {
                let mut items = vec![("id", Value::Num(c.id.0 as f64))];
                items.extend(rule_value(&c.rule));
                if c.reference {
                    items.push(("reference", Value::Bool(true)));
                }
                Value::obj(items)
            })
            .collect();
        let mut items = vec![
            ("format", Value::str(SKETCH_FORMAT)),
            ("version", Value::Num(SKETCH_VERSION)),
            ("next_entity", Value::Num(self.next_entity as f64)),
            ("next_constraint", Value::Num(self.next_constraint as f64)),
            ("entities", Value::Arr(entities)),
            ("constraints", Value::Arr(constraints)),
        ];
        if !self.texts.is_empty() {
            let texts = self
                .texts
                .iter()
                .map(|t| {
                    Value::obj(vec![
                        ("id", Value::Num(t.id.0 as f64)),
                        ("at", Value::Num(t.at.0 as f64)),
                        ("up", Value::Num(t.up.0 as f64)),
                        ("text", Value::str(&t.text)),
                        ("font", Value::str(&t.font)),
                    ])
                })
                .collect();
            items.push(("texts", Value::Arr(texts)));
        }
        if !self.picked_regions.is_empty() {
            items.push(("picked_regions", Value::Arr(self.picked_regions.iter().map(RegionBy::to_json).collect())));
        }
        Value::obj(items)
    }

    pub fn save_text(&self) -> String {
        self.to_json().to_pretty()
    }

    pub fn load_text(text: &str) -> Result<Sketch, SketchError> {
        let v = json::parse(text).map_err(|m| value(format!("not valid JSON: {m}")).error(ErrorKind::Invalid))?;
        Sketch::from_json(&v)
    }

    pub fn from_json(v: &Value) -> Result<Sketch, SketchError> {
        Sketch::read(v).map_err(|b| b.error(ErrorKind::Invalid))
    }

    fn read(v: &Value) -> R<Sketch> {
        known(v, &["format", "version", "next_entity", "next_constraint", "entities", "constraints", "texts", "picked_regions"])?;
        if v.get("format").and_then(Value::as_str) != Some(SKETCH_FORMAT) {
            return Err(value("this is not a CoreShape sketch"));
        }
        let version = v.get("version").and_then(Value::as_f64).ok_or_else(|| bad(Reason::MissingField, &[], "the sketch has no version"))?;
        if version != SKETCH_VERSION {
            return Err(value(format!("this sketch is format version {version}, and this solver reads version {SKETCH_VERSION}")));
        }
        let mut s = Sketch::new();
        for item in v.get("entities").and_then(Value::as_array).unwrap_or(&[]) {
            let id = EntityId(id_field(item, "an entity")?);
            if id.is_reference() {
                return Err(Bad { fault: Fault { entities: vec![id], ..Fault::new(Reason::BadValue, &[]) }, message: format!("entity id {} is reserved", id.0) });
            }
            if s.entities.iter().any(|e| e.id == id) {
                return Err(bad(Reason::IdTwice, &[id], format!("entity id {} appears twice", id.0)));
            }
            let projected = item.get("type").and_then(Value::as_str) == Some("projected");
            let (geometry, projection) = if projected {
                let within = |b: Bad| b.within(id);
                known(item, &["id", "type", "from", "geometry", "construction"]).map_err(within)?;
                let from = field(item, "from", "a projected entity").map_err(within)?;
                if !matches!(from, Value::Obj(_)) {
                    return Err(bad(Reason::BadProjection, &[id], format!("projected entity {}'s \"from\" is {{\"vertex\": ...}}, {{\"edge\": ...}} or {{\"sketch\": 1, \"entity\": 5}}", id.0)));
                }
                match item.get("geometry") {
                    Some(g) => (geometry_from(g, &[]).map_err(within)?, Some(Projection { from: from.clone(), placed: true, drawn: None })),
                    None => (Geometry::Point { at: [0.0, 0.0] }, Some(Projection { from: from.clone(), placed: false, drawn: None })),
                }
            } else {
                (geometry_from(item, &["id", "construction"]).map_err(|b| b.within(id))?, None)
            };
            let construction = match item.get("construction") {
                None => projected,
                Some(c) => c.as_bool().ok_or_else(|| value("\"construction\" must be true or false").within(id))?,
            };
            s.next_entity = s.next_entity.max(id.0 + 1);
            s.entities.push(Entity { id, geometry, construction, projection });
        }
        for item in v.get("constraints").and_then(Value::as_array).unwrap_or(&[]) {
            let id = ConstraintId(id_field(item, "a constraint")?);
            if s.constraints.iter().any(|c| c.id == id) {
                return Err(bad(Reason::IdTwice, &[], format!("constraint id {} appears twice", id.0)).of(id.0));
            }
            let reference = match item.get("reference") {
                None => false,
                Some(r) => r.as_bool().ok_or_else(|| value("\"reference\" must be true or false").of(id.0))?,
            };
            // A reference dimension is measured, so a file needn't say what it comes to.
            let rule = match item {
                Value::Obj(fields) if reference && item.get("value").is_none() => {
                    let mut with_value = fields.clone();
                    with_value.push(("value".to_string(), Value::Num(0.0)));
                    // So a value that isn't expected means that there's nothing to measure.
                    rule_from(&Value::Obj(with_value), &["id", "reference"]).map_err(|b| {
                        let no_value = b.fault.reason == Reason::UnknownField && rule_from(item, &["id", "reference"]).is_ok();
                        if no_value { Bad { fault: Fault::new(Reason::NoValue, &[]), ..b } } else { b }
                    })
                }
                _ => rule_from(item, &["id", "reference"]),
            };
            let rule = rule.map_err(|b| b.of(id.0))?;
            if reference && rule.value().is_none() {
                return Err(bad(Reason::NoValue, &[], format!("c{} is a {} constraint, which has no value, so it can't be a reference dimension", id.0, rule.kind())).of(id.0));
            }
            for e in rule.entities() {
                if !e.is_reference() && !s.entities.iter().any(|x| x.id == e) {
                    return Err(bad(Reason::NoSuchEntity, &[e], format!("c{} refers to entity {}, which doesn't exist", id.0, e.0)).of(id.0));
                }
            }
            s.next_constraint = s.next_constraint.max(id.0 + 1);
            s.constraints.push(Constraint { id, rule, reference });
        }
        for item in v.get("texts").and_then(Value::as_array).unwrap_or(&[]) {
            // Its id first, so that whatever's wrong can say which text it's in.
            let id = item.get("id").and_then(Value::as_f64).filter(|n| n.fract() == 0.0 && (1.0..4e9).contains(n)).map(|n| EntityId(n as u32));
            known(item, &["id", "at", "up", "text", "font"]).map_err(|b| id.into_iter().fold(b, Bad::within))?;
            let id = EntityId(id_field(item, "a text")?);
            if id.is_reference() || s.entities.iter().any(|e| e.id == id) || s.texts.iter().any(|t| t.id == id) {
                return Err(Bad { fault: Fault { entities: vec![id], ..Fault::new(Reason::IdTwice, &[]) }, message: format!("text id {} is taken, or reserved", id.0) });
            }
            let point = |key: &str| -> R<EntityId> {
                let n = item.get(key).and_then(Value::as_f64).ok_or_else(|| bad(Reason::MissingField, &[id], format!("text {} needs \"{key}\", the id of a point", id.0)))?;
                let e = EntityId(n as u32);
                match s.entity(e).map(|x| &x.geometry) {
                    Some(Geometry::Point { .. }) if n >= 0.0 && n.fract() == 0.0 => Ok(e),
                    _ => Err(bad(if s.entity(e).is_some() { Reason::NotAPoint } else { Reason::NoSuchEntity }, &[id, e], format!("text {}'s \"{key}\" is {n}, which isn't one of the sketch's points", id.0))),
                }
            };
            let (at, up) = (point("at")?, point("up")?);
            if at == up {
                return Err(bad(Reason::PointTaken, &[id, at], format!("text {} is placed by one point twice: \"at\" and \"up\" are two", id.0)));
            }
            if let Some(other) = s.texts.iter().find(|t| [t.at, t.up].iter().any(|p| *p == at || *p == up)) {
                return Err(bad(Reason::PointTaken, &[id, other.id], format!("text {} is placed by a point that places text {} too", id.0, other.id.0)));
            }
            let text = item.get("text").and_then(Value::as_str).ok_or_else(|| bad(Reason::MissingField, &[id], format!("text {} needs \"text\", what it says", id.0)))?.to_string();
            let font = item.get("font").map(|f| f.as_str().map(str::to_string).ok_or_else(|| value("a text's \"font\" is a name").within(id))).transpose()?.unwrap_or_else(|| "sans".into());
            if crate::font::Font::named(&font).is_none() {
                return Err(bad(Reason::UnknownFont, &[id], format!("text {}'s font \"{font}\" isn't one there is: {} are", id.0, crate::font::Font::NAMES.join(", "))));
            }
            s.next_entity = s.next_entity.max(id.0 + 1);
            s.texts.push(Text { id, at, up, text, font });
        }
        // Ids are never reused, so these must stay above every id ever handed out.
        let keep = |key: &str, floor: u32| {
            let n = v.get(key).and_then(Value::as_f64).unwrap_or(0.0);
            if n.is_finite() && n >= 0.0 && n < 4e9 {
                floor.max(n as u32)
            } else {
                floor
            }
        };
        s.next_entity = keep("next_entity", s.next_entity);
        s.next_constraint = keep("next_constraint", s.next_constraint);
        s.refresh_references();
        if let Some(list) = v.get("picked_regions") {
            let form = "\"picked_regions\" must be a list of region ids";
            for (k, item) in list.as_array().ok_or_else(|| value(form))?.iter().enumerate() {
                let pick = match item {
                    Value::Str(name) => RegionId::parse(name).map(RegionBy::Id),
                    Value::Obj(_) => read_inside(item, &["inside"]).map(RegionBy::Inside),
                    _ => Err(form.to_string()),
                };
                s.picked_regions.push(pick.map_err(|why| Bad { fault: Fault::new(Reason::BadValue, &[]).at_pick(k), message: why })?);
            }
        }
        Ok(s)
    }
}

impl Analysis {
    pub fn to_json(&self) -> Value {
        Value::obj(vec![
            ("dof", Value::Num(self.dof as f64)),
            ("free", Value::Arr(self.free.iter().map(|r| Value::str(r.name())).collect())),
            (
                "redundant",
                Value::Arr(
                    self.redundant
                        .iter()
                        .map(|d| {
                            Value::obj(vec![
                                ("constraint", Value::Num(d.constraint.0 as f64)),
                                ("partial", Value::Bool(d.partial)),
                                ("with", Value::Arr(d.with.iter().map(|c| Value::Num(c.0 as f64)).collect())),
                            ])
                        })
                        .collect(),
                ),
            ),
        ])
    }
}

impl SketchError {
    pub fn to_json(&self) -> Value {
        let kind = match self.kind {
            ErrorKind::Invalid => "invalid",
            ErrorKind::Conflict => "conflict",
            ErrorKind::NoSolution => "no_solution",
            ErrorKind::Collapsed => "collapsed",
            ErrorKind::Regions => "regions",
        };
        Value::obj(vec![
            ("kind", Value::str(kind)),
            ("message", Value::str(&self.message)),
            ("constraints", Value::Arr(self.constraints.iter().map(|c| Value::Num(c.0 as f64)).collect())),
            ("entities", Value::Arr(self.entities.iter().map(|c| Value::Num(c.0 as f64)).collect())),
            ("faults", Value::Arr(self.faults.iter().map(Fault::to_json).collect())),
        ])
    }
}

impl Solved {
    pub fn to_json(&self) -> Value {
        Value::obj(vec![
            ("sketch", self.sketch.to_json()),
            ("analysis", self.analysis.to_json()),
            ("iterations", Value::Num(self.iterations as f64)),
        ])
    }
}

/// A piece, by its entity, or by the selection that picks it if it's one of the `edges` of a face. One of the `others` has its
/// entity there and which sketch that's in.
fn seg_value(s: &Seg, edges: &[FaceEdge], others: &[Other]) -> Value {
    let mut items = match (s.entity.face_edge(), s.entity.other()) {
        (Some(k), _) => vec![("edge", edges.get(k).map_or(Value::Null, |e| e.select.clone()))],
        (_, Some(k)) => match others.get(k) {
            Some(o) => vec![("entity", Value::Num(o.entity.0 as f64)), ("sketch", Value::Num(o.sketch as f64))],
            None => vec![("entity", Value::Null)],
        },
        _ => vec![("entity", Value::Num(s.entity.0 as f64))],
    };
    match s.kind {
        SegKind::Line { a, b } => {
            items.push(("type", Value::str("line")));
            items.push(("a", p2_value(a)));
            items.push(("b", p2_value(b)));
        }
        SegKind::Arc { center, radius, a0, a1 } => {
            items.push(("type", Value::str("arc")));
            items.push(("center", p2_value(center)));
            items.push(("radius", Value::Num(radius)));
            items.push(("a0", Value::Num(a0)));
            items.push(("a1", Value::Num(a1)));
        }
        SegKind::Ellipse { center, x, major, minor, a0, a1 } => {
            items.push(("type", Value::str("ellipse")));
            items.push(("center", p2_value(center)));
            items.push(("x", p2_value(x)));
            items.push(("major", Value::Num(major)));
            items.push(("minor", Value::Num(minor)));
            items.push(("a0", Value::Num(a0)));
            items.push(("a1", Value::Num(a1)));
        }
        SegKind::Spline { ref shape, t0, t1 } => {
            items.push(("type", Value::str("spline")));
            items.push(("degree", Value::Num(shape.degree as f64)));
            items.push(("points", Value::Arr(shape.points.iter().map(|q| p2_value(*q)).collect())));
            items.push(("knots", Value::Arr(shape.knots.iter().map(|k| Value::Num(*k)).collect())));
            items.push(("weights", Value::Arr(shape.weights.iter().map(|w| Value::Num(*w)).collect())));
            items.push(("t0", Value::Num(t0)));
            items.push(("t1", Value::Num(t1)));
        }
    }
    Value::obj(items)
}

fn loop_value(l: &Loop, edges: &[FaceEdge], others: &[Other]) -> Value {
    Value::Arr(l.segs.iter().map(|s| seg_value(s, edges, others)).collect())
}

impl Region {
    pub fn to_json(&self) -> Value {
        self.to_json_with(&[], &[])
    }

    /// With the arrangement's `edges` and `others`, which the pieces that are of a face's edges or of another sketch are named by.
    fn to_json_with(&self, edges: &[FaceEdge], others: &[Other]) -> Value {
        let mut items = vec![
            ("id", Value::str(self.id.name())),
            ("depth", Value::Num(self.depth as f64)),
            ("area", Value::Num(self.area())),
            ("outer", loop_value(&self.outer, edges, others)),
            ("holes", Value::Arr(self.holes.iter().map(|h| loop_value(h, edges, others)).collect())),
        ];
        for (key, yes) in [("imprint", self.imprint), ("face_only", self.face_only), ("off_face", self.off_face)] {
            if yes {
                items.push((key, Value::Bool(true)));
            }
        }
        Value::obj(items)
    }
}

impl Ignored {
    pub fn to_json(&self) -> Value {
        let mut items = vec![("entity", Value::Num(self.entity.0 as f64)), ("whole", Value::Bool(self.whole))];
        match self.why {
            WhyIgnored::FreeEnd { at } => {
                items.push(("why", Value::str("free_end")));
                items.push(("at", p2_value(at)));
            }
            WhyIgnored::Bridge => items.push(("why", Value::str("bridge"))),
            WhyIgnored::Overlap { with } => {
                items.push(("why", Value::str("overlap")));
                items.push(("with", Value::Num(with.0 as f64)));
            }
            WhyIgnored::NoLength => items.push(("why", Value::str("no_length"))),
            WhyIgnored::NoArea => items.push(("why", Value::str("no_area"))),
            WhyIgnored::NotInFont { ch } => {
                items.push(("why", Value::str("not_in_font")));
                items.push(("character", Value::str(ch.to_string())));
            }
            WhyIgnored::UnknownFont => items.push(("why", Value::str("unknown_font"))),
        }
        items.push(("pieces", Value::Arr(self.pieces.iter().map(|s| seg_value(s, &[], &[])).collect())));
        Value::obj(items)
    }
}

impl Arrangement {
    pub fn to_json(&self) -> Value {
        Value::obj(vec![
            ("regions", Value::Arr(self.regions.iter().map(|r| r.to_json_with(&self.edges, &self.others)).collect())),
            ("ignored", Value::Arr(self.ignored.iter().map(Ignored::to_json).collect())),
        ])
    }
}
