//! What a sweep goes along and how its profile turns on the way: the parts of `Op::Sweep` past its steps.

use crate::keys::{self, FaceKey};
use crate::*;
use coreshape::PathPiece;

/// A path, and what the profile does along it other than staying square to it.
#[derive(Clone, Debug, PartialEq)]
pub struct SweepTurning {
    /// Steps, a sketch or edges.
    pub along: SweepPath,
    pub how: SweepHow,
}

/// How a swept profile turns on its way.
#[derive(Clone, Debug, PartialEq)]
pub enum SweepHow {
    /// It doesn't: it slides, facing the way it was drawn.
    KeepOrientation,
    /// About the path, evenly by length, right-handed about the way it goes: this many degrees in all.
    TwistDegrees(Expr),
    /// The same, in whole turns and parts of one.
    TwistTurns(Expr),
    /// To follow a curve beside the path, a sketch's, that starts on the profile's outline and stays on it: the profile turns
    /// about the path and grows or shrinks evenly.
    Guide(FeatureId),
    /// With a face the path runs along, keeping its angle to it.
    Face(FaceKey),
}

impl SweepPath {
    /// This path with the profile turning along it.
    pub fn turning(self, how: SweepHow) -> SweepPath {
        SweepPath::Turning(Box::new(SweepTurning { along: self, how }))
    }

    /// What it goes along, and how the profile turns if it doesn't just stay square to that.
    pub fn parts(&self) -> (&SweepPath, Option<&SweepHow>) {
        match self {
            SweepPath::Turning(t) => (&t.along, Some(&t.how)),
            path => (path, None),
        }
    }

    /// The sketches whose curves it uses, in order.
    pub(crate) fn sketches(&self) -> Vec<FeatureId> {
        let (along, how) = self.parts();
        let mut out = Vec::new();
        if let SweepPath::Sketch(id) | SweepPath::Curves { sketch: id, .. } = along {
            out.push(*id);
        }
        if let Some(SweepHow::Guide(id)) = how {
            out.push(*id);
        }
        out
    }

    /// Whether it goes by all of a sketch's open curves. A path of some of its curves names them, whatever else is there.
    pub(crate) fn uses_open_curves_of(&self, id: FeatureId) -> bool {
        let (along, how) = self.parts();
        matches!(along, SweepPath::Sketch(s) if *s == id) || matches!(how, Some(SweepHow::Guide(s)) if *s == id)
    }

    /// Whether it takes edges or faces from the parts there are.
    pub(crate) fn looks_around(&self) -> bool {
        let (along, how) = self.parts();
        matches!(along, SweepPath::Edges(_)) || matches!(how, Some(SweepHow::Face(_)))
    }

    pub(crate) fn references(&self, out: &mut Vec<FeatureId>) {
        out.extend(self.sketches());
        let (along, how) = self.parts();
        if let SweepPath::Edges(edges) = along {
            edges.references(out);
        }
        if let Some(SweepHow::Face(key)) = how {
            key.references(out);
        }
    }

    pub(crate) fn collect_exprs<'a>(&'a self, out: &mut Vec<&'a Expr>) {
        let (along, how) = self.parts();
        match along {
            SweepPath::Steps(steps) => {
                for step in steps {
                    match step {
                        SweepStep::Line { length } => out.push(length),
                        SweepStep::Arc { radius, degrees, toward_degrees } => out.extend([radius, degrees, toward_degrees]),
                    }
                }
            }
            SweepPath::Edges(edges) => edges.collect_exprs(out),
            _ => {}
        }
        if let Some(SweepHow::TwistDegrees(e) | SweepHow::TwistTurns(e)) = how {
            out.push(e);
        }
    }
}

/// The surface of the face a sweep keeps to. A name that covers several faces has to mean one surface, which the sweep then
/// checks the path is on.
pub(crate) fn surface_to_keep_to(body: &Body, key: &FaceKey) -> Result<Surface> {
    let found = keys::find_one(body, key)?;
    let f = *found.first().ok_or_else(|| Error::InvalidInput(format!("there's no face {} for a sweep to keep to", key.text())))?;
    Ok(body.faces[f].surface.clone())
}

/// A sketch's curves as a path in space: its open curves, or else the outline of its one region. `what` is what it's for.
pub(crate) fn path_from_sketch(id: FeatureId, frame: &Frame, open: &[Wire], profiles: &[Profile], what: &str) -> Result<Vec<PathPiece>> {
    let outlines: usize = profiles.iter().map(|p| 1 + p.holes.len()).sum();
    if !open.is_empty() && outlines > 0 {
        return Err(Error::InvalidInput(format!("{what} is one chain of curves, and f{} has {outlines} closed outline(s) as well as open curves", id.0)));
    }
    if open.is_empty() && outlines != 1 {
        return Err(Error::InvalidInput(format!("{what} is one chain of curves, and f{} has {outlines} closed outlines", id.0)));
    }
    let wires: Vec<&Wire> = if open.is_empty() { vec![&profiles[0].outer] } else { open.iter().collect() };
    Ok(pieces_of(&wires, frame))
}

/// Curves drawn in a frame's plane, as pieces of a path in space.
fn pieces_of(wires: &[&Wire], f: &Frame) -> Vec<PathPiece> {
    wires
        .iter()
        .flat_map(|w| &w.segs)
        .map(|seg| match &seg.geom {
            SegGeom::Line { a, b } => PathPiece::Line { from: f.point(a.x, a.y, 0.0), to: f.point(b.x, b.y, 0.0) },
            SegGeom::Arc { center, radius, a0, a1 } => PathPiece::Arc {
                center: f.point(center.x, center.y, 0.0),
                axis: if a1 > a0 { f.z } else { -f.z },
                from: f.point(center.x + radius * a0.cos(), center.y + radius * a0.sin(), 0.0),
                angle: (a1 - a0).abs(),
            },
            SegGeom::Spline(c) => PathPiece::Spline(Arc::new(c.mapped(|p| f.point(p.x, p.y, 0.0)))),
        })
        .collect()
}

/// Curves of a sketch in words: "curve 3", "curves 3 and 7", "curves 3, 7 and 9".
fn curves_in_words(ids: &[EntityId]) -> String {
    let names: Vec<String> = ids.iter().map(|c| c.0.to_string()).collect();
    match names.split_last() {
        Some((last, rest)) if !rest.is_empty() => format!("curves {} and {last}", rest.join(", ")),
        _ => format!("curve {}", names.concat()),
    }
}

/// A place in a sketch, without zeros at the end or a minus before a zero.
fn spot(p: [f64; 2]) -> String {
    let [x, y] = p.map(|v| (v * 1e4).round() / 1e4 + 0.0);
    format!("({x}, {y})")
}

/// The curves of a sketch with these entity ids, put end to end, as a path in space. They can come in any order, and which
/// that is makes no difference to the path.
pub(crate) fn path_of_curves(id: FeatureId, out: &SketchOutput, curves: &[EntityId]) -> Result<Vec<PathPiece>> {
    // The solver meets its equations to 1e-9, so ends this near each other are one.
    const JOIN: f64 = 1e-6;
    let refuse = |why: String| Error::InvalidInput(format!("the sweep's path: {why}"));
    let at_fault = |reason: Reason, entities: &[EntityId], why: String| refuse(noted(why, Some(id), reason, entities));
    let sketch = out.solved.as_ref().ok_or_else(|| refuse(format!("curves can only be picked from a constrained sketch, and f{} isn't one", id.0)))?;
    if curves.is_empty() {
        return Err(refuse(format!("it takes none of the curves of f{}", id.0)));
    }
    let mut ids = curves.to_vec();
    ids.sort_unstable();
    if let Some(twice) = ids.windows(2).find(|w| w[0] == w[1]) {
        return Err(at_fault(Reason::PickedTwice, &[twice[0]], format!("curve {} is picked twice", twice[0].0)));
    }
    let mut segs = Vec::with_capacity(ids.len());
    for &c in &ids {
        let Some(entity) = sketch.entity(c) else {
            if sketch.texts.iter().any(|t| t.id == c) {
                return Err(at_fault(Reason::NotACurve, &[c], format!("{} of sketch f{} is a text, and a path goes along lines, arcs and other curves", c.0, id.0)));
            }
            const SHOWN: usize = 20;
            let there: Vec<String> = sketch.entities.iter().filter(|e| e.geometry.kind() != "point").map(|e| e.id.0.to_string()).collect();
            let names = if there.is_empty() { "none".to_string() } else { there[..there.len().min(SHOWN)].join(", ") };
            let more = if there.len() > SHOWN { format!(" and {} more", there.len() - SHOWN) } else { String::new() };
            return Err(at_fault(Reason::NoSuchEntity, &[c], format!("curve {} isn't in sketch f{}. Its curves are: {names}{more}", c.0, id.0)));
        };
        if entity.geometry.kind() == "point" {
            return Err(at_fault(Reason::NotACurve, &[c], format!("{} of sketch f{} is a point, and a path goes along lines, arcs and other curves", c.0, id.0)));
        }
        segs.push(sketch.curve(c).ok_or_else(|| at_fault(Reason::NoLength, &[c], format!("curve {} of sketch f{} has no length", c.0, id.0)))?);
    }
    let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]) <= JOIN;
    let drawn = |chain: &[coreshape_sketch::Seg], closed: bool| -> Result<Vec<PathPiece>> {
        let wire = wire_from_segs(chain, closed);
        if closed {
            Profile { outer: wire.clone(), holes: Vec::new() }.validate().map_err(|e| refuse(format!("{} don't make a plain loop: {e}", curves_in_words(&ids))))?;
        } else {
            wire.check_open().map_err(|e| refuse(e.to_string()))?;
        }
        Ok(pieces_of(&[&wire], &out.frame))
    };
    // A curve that comes back to its own start is a path by itself.
    if let Some(ring) = segs.iter().find(|s| near(s.start(), s.end())) {
        if segs.len() > 1 {
            return Err(at_fault(Reason::ClosedByItself, &[ring.entity], format!("curve {} is closed by itself, so no other curve can carry on from it", ring.entity.0)));
        }
        return drawn(&segs, true);
    }
    // Two ends to a curve, `2 * k` its start and `2 * k + 1` its end. Each meets one other, or none at an end of the path.
    let ends: Vec<[f64; 2]> = segs.iter().flat_map(|s| [s.start(), s.end()]).collect();
    let meeting = |e: usize| -> Vec<usize> { (0..ends.len()).filter(|&o| o != e && near(ends[o], ends[e])).collect() };
    for e in 0..ends.len() {
        let others = meeting(e);
        if others.len() > 1 {
            let mut all: Vec<EntityId> = others.iter().chain([&e]).map(|o| segs[o / 2].entity).collect();
            all.sort_unstable();
            return Err(at_fault(Reason::Branches, &all, format!("{} all meet at {}, so it branches there", curves_in_words(&all), spot(ends[e]))));
        }
    }
    let free = (0..ends.len()).find(|&e| meeting(e).is_empty());
    let mut left = vec![true; segs.len()];
    let mut chain = Vec::with_capacity(segs.len());
    let mut at = free.unwrap_or(0);
    loop {
        left[at / 2] = false;
        chain.push(if at % 2 == 0 { segs[at / 2].clone() } else { segs[at / 2].reversed() });
        match meeting(at ^ 1).first() {
            Some(&next) if left[next / 2] => at = next,
            _ => break,
        }
    }
    let apart: Vec<EntityId> = segs.iter().zip(&left).filter(|(_, l)| **l).map(|(s, _)| s.entity).collect();
    if !apart.is_empty() {
        let mut joined: Vec<EntityId> = chain.iter().map(|s| s.entity).collect();
        joined.sort_unstable();
        let how = if apart.len() == 1 { "doesn't" } else { "don't" };
        let place = match free {
            Some(_) => format!(", which end at {} and {}", spot(chain[0].start()), spot(chain[chain.len() - 1].end())),
            None => ", which close by themselves".to_string(),
        };
        return Err(at_fault(Reason::NotJoined, &apart, format!("{} {how} join up with {}{place}. Its curves have to go end to end", curves_in_words(&apart), curves_in_words(&joined))));
    }
    drawn(&chain, free.is_none())
}

/// The ids of a sketch's curves in JSON: `[3, 7]`.
pub(crate) fn read_curves(v: &Value) -> Result<Vec<EntityId>> {
    let bad = || Error::InvalidInput("a sweep path's \"curves\" is a list of a sketch's entity ids, like [3, 7]. Leave it out for all of the sketch's curves".into());
    let list = v.as_array().filter(|l| !l.is_empty()).ok_or_else(bad)?;
    list.iter().map(|n| n.as_f64().filter(|n| n.fract() == 0.0 && *n >= 1.0 && *n < u32::MAX as f64).map(|n| EntityId(n as u32)).ok_or_else(bad)).collect()
}

/// The fields of a sweep that say how its profile turns, as JSON.
pub(crate) fn how_items(how: Option<&SweepHow>) -> Vec<(&'static str, Value)> {
    match how {
        None => Vec::new(),
        Some(SweepHow::KeepOrientation) => vec![("orientation", Value::str("keep"))],
        Some(SweepHow::TwistDegrees(e)) => vec![("twist_degrees", expr_value(e))],
        Some(SweepHow::TwistTurns(e)) => vec![("twist_turns", expr_value(e))],
        Some(SweepHow::Guide(id)) => vec![("guide", Value::Num(id.0 as f64))],
        Some(SweepHow::Face(key)) => vec![("keep_to_face", Value::str(key.text()))],
    }
}

/// Those fields of a sweep, by name.
pub(crate) const HOW_FIELDS: [&str; 5] = ["orientation", "twist_degrees", "twist_turns", "guide", "keep_to_face"];

/// Reads what `how_items` writes. Only one can be given, as each says how the profile turns.
pub(crate) fn read_how(v: &Value) -> Result<Option<SweepHow>> {
    let given: Vec<&str> = HOW_FIELDS.into_iter().filter(|k| v.get(k).is_some()).collect();
    if given.len() > 1 && v.get("orientation").and_then(Value::as_str) != Some("follow") || given.len() > 2 {
        return Err(Error::InvalidInput(format!("a sweep's {} each say how its profile turns, so give one of them", given.join(" and "))));
    }
    if let Some(o) = v.get("orientation") {
        match o.as_str() {
            Some("keep") => return Ok(Some(SweepHow::KeepOrientation)),
            Some("follow") => {}
            _ => return Err(Error::InvalidInput("a sweep's \"orientation\" is \"follow\", to stay square to the path, or \"keep\"".into())),
        }
    }
    if let Some(e) = v.get("twist_degrees") {
        return Ok(Some(SweepHow::TwistDegrees(read_expr(e)?)));
    }
    if let Some(e) = v.get("twist_turns") {
        return Ok(Some(SweepHow::TwistTurns(read_expr(e)?)));
    }
    if let Some(id) = v.get("guide") {
        let n = id.as_f64().filter(|n| *n >= 0.0 && n.fract() == 0.0).ok_or_else(|| Error::InvalidInput("a sweep's \"guide\" is a sketch's id, like 5".into()))?;
        return Ok(Some(SweepHow::Guide(FeatureId(n as u32))));
    }
    if let Some(key) = v.get("keep_to_face") {
        let name = key.as_str().ok_or_else(|| Error::InvalidInput("a sweep's \"keep_to_face\" is a face's name, like \"f3:side.0\"".into()))?;
        return Ok(Some(SweepHow::Face(FaceKey::parse(name)?)));
    }
    Ok(None)
}
