//! What a dimension measures, worked out from the model before the drawing is laid out: where its points are in the view,
//! what the faces and edges it names are there, which circle a place means, and its value. `dims` then draws it.

use crate::hlr::{along_edge, same_surface, turn, Circle, HALF_TURN};
use crate::named::{Found, Shown, Thing};
use crate::place::Placed;
use crate::{format_length, Along, DimKind, Dimension, Spot};
use coreshape::error::{Error, Result};
use coreshape::math::*;
use coreshape::{Curve, Surface};
use coreshape_document::json::Value;

/// A dimension ready to draw, in the view's plane and the model's units.
///
/// `value` is how what's measured is written, and `is` the number itself.
pub(crate) enum Measure {
    /// Between two points, its line running along `dir`, or without one, from one to the other on the sheet.
    Linear { a: Vec2, b: Vec2, dir: Option<Vec2>, value: String, is: f64 },
    /// On a circle seen face on. `toward` is where from its center the place it was given by is.
    Circle { circle: Circle, toward: Vec2, diameter: bool },
    /// Text at the end of a line to a face or edge.
    Leader { tip: Vec2, value: String, is: f64 },
    Angle { lines: [[Vec2; 2]; 2] },
    /// `from` is another point on the edge that ran into `a`.
    Chamfer { a: Vec2, b: Vec2, from: Option<Vec2> },
    Ordinate { origin: Vec2, points: Vec<Vec2>, along: Along },
}

/// A dimension, and what's to be said about it though it's drawn: whether each is that it isn't clear what's meant.
pub(crate) struct Ready {
    pub measure: Measure,
    pub warnings: Vec<(bool, String)>,
}

/// What a dimension's end is, as the view sees it.
enum Mark {
    At(Vec2),
    /// A face or a straight edge seen as a line, from end to end.
    Line(Vec2, Vec2),
}

/// Something round that a diameter or radius can be of.
struct Round {
    center: Vec3,
    /// Its axis, or nothing for a ball.
    axis: Option<Vec3>,
    radius: f64,
    /// Whether it goes at least half round.
    half: bool,
    /// Whether it's a fillet round a bend, whose circle isn't where its center is.
    ring: bool,
    /// Its lines, as far as the view has them, in the view's plane.
    lines: Vec<Vec<Vec2>>,
}

fn wrong<T>(why: impl Into<String>) -> Result<T> {
    Err(Error::InvalidInput(why.into()))
}

/// How close to a line a place written with a few decimals still counts as on it.
fn reach(p: &Placed) -> f64 {
    let size = (p.lines.hi - p.lines.lo).norm().max(1e-9);
    (1e-6 * size).max(1e-3f64.min(1e-4 * size))
}

/// What a reference names, in words: its face's key or its edge's selection.
fn called(v: &Value) -> String {
    match (v.get("face").and_then(Value::as_str), v.get("edge")) {
        (Some(key), _) => format!("the face {key}"),
        (_, Some(query)) => format!("the edge {}", query.to_text()),
        _ => v.to_text(),
    }
}

/// How a diameter or radius of something is written.
fn round_text(diameter: bool, ball: bool, radius: f64) -> String {
    let s = if ball { "S" } else { "" };
    if diameter { format!("{s}\u{D8}{}", format_length(2.0 * radius)) } else { format!("{s}R{}", format_length(radius)) }
}

/// The lines round some faces, as far as a section leaves them.
fn face_lines(p: &Placed, shown: &Shown, faces: &[usize]) -> Vec<Vec<Vec2>> {
    let body = shown.body;
    faces.iter().flat_map(|f| body.faces[*f].loops.iter().flatten()).flat_map(|c| p.kept(&along_edge(body, c.edge))).collect()
}

fn edge_lines(p: &Placed, shown: &Shown, edges: &[usize]) -> Vec<Vec<Vec2>> {
    edges.iter().flat_map(|e| p.kept(&along_edge(shown.body, *e))).collect()
}

/// How far some lines go along a direction, from a point.
fn span(lines: &[Vec<Vec2>], from: Vec2, along: Vec2) -> (f64, f64) {
    lines.iter().flatten().map(|q| (*q - from).dot(along)).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), t| (a.min(t), b.max(t)))
}

fn cut_away<T>(what: &str) -> Result<T> {
    wrong(format!("{what} is cut away in this section"))
}

/// Whether faces are all on one surface, as a round one's two halves are.
fn one_surface(shown: &Shown, faces: &[usize], what: &str) -> Result<()> {
    let on = |f: usize| &shown.body.faces[f].surface;
    if faces[1..].iter().all(|f| same_surface(on(faces[0]), on(*f))) {
        return Ok(());
    }
    wrong(format!("{what} is {} faces that aren't on one surface: name one of them by its key, as faces_list gives it", faces.len()))
}

fn one_curve(shown: &Shown, edges: &[usize], what: &str) -> Result<()> {
    let size = shown.body.rough_size();
    let same = |a: &Curve, b: &Curve| match (a, b) {
        (Curve::Line { origin: p, dir: d }, Curve::Line { origin: q, dir: e }) => d.cross(*e).norm() < 1e-9 && (*q - *p).cross(*d).norm() < 1e-7 * size,
        (Curve::Circle { frame: f, radius: r }, Curve::Circle { frame: g, radius: s }) => f.origin.dist(g.origin) < 1e-7 * size && (r - s).abs() < 1e-7 * size && f.z.cross(g.z).norm() < 1e-9,
        _ => false,
    };
    let on = |e: usize| &shown.body.edges[e].curve;
    if edges[1..].iter().all(|e| same(on(edges[0]), on(*e))) {
        return Ok(());
    }
    wrong(format!("{what} is {} edges that aren't on one line or circle: name one of them by its selection, as edges_list gives it", edges.len()))
}

/// A dimension's end, where the view shows it.
fn mark(p: &Placed, shown: &Shown, s: &Spot) -> Result<Mark> {
    let v = match s {
        Spot::At(q) => return Ok(Mark::At(p.frame.flat(*q))),
        Spot::Ref(v) => v,
    };
    let (what, view) = (called(v), p.view.id);
    let axis_mark = |frame: &Frame, lines: &[Vec<Vec2>]| -> Result<Mark> {
        let slope = frame.z.dot(p.frame.toward).abs();
        if slope > 1.0 - 1e-9 {
            return Ok(Mark::At(p.frame.flat(frame.origin)));
        }
        if slope > 1e-9 {
            return wrong(format!("view {view} sees the axis of {what} at a slant, so nothing there says where it is"));
        }
        let (o, along) = (p.frame.flat(frame.origin), p.frame.flat(frame.z).normalized());
        let (lo, hi) = span(lines, o, along);
        Ok(Mark::Line(o + along * lo, o + along * hi))
    };
    match (shown.find)(v)? {
        Found::Point(q) => Ok(Mark::At(p.frame.flat(q))),
        Found::Faces(faces) => {
            one_surface(shown, &faces, &what)?;
            let surface = &shown.body.faces[faces[0]].surface;
            let lines = face_lines(p, shown, &faces);
            if lines.is_empty() && !matches!(surface, Surface::Sphere { .. } | Surface::Torus { .. }) {
                return cut_away(&what);
            }
            match surface {
                Surface::Plane(frame) => {
                    if frame.z.dot(p.frame.toward).abs() > 1e-9 {
                        return wrong(format!("view {view} doesn't see {what} edge on, so nothing there says where it is: measure it in a view that does"));
                    }
                    let along = p.frame.flat(p.frame.toward.cross(frame.z)).normalized();
                    let o = p.frame.flat(frame.origin);
                    let (lo, hi) = span(&lines, o, along);
                    Ok(Mark::Line(o + along * lo, o + along * hi))
                }
                Surface::Sphere { frame, .. } => Ok(Mark::At(p.frame.flat(frame.origin))),
                Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } | Surface::Torus { frame, .. } | Surface::Revolved { frame, .. } => axis_mark(frame, &lines),
                _ => wrong(format!("{what} is neither flat nor round, so it has no one place to measure to: name one of its edges or corners")),
            }
        }
        Found::Edges(edges) => {
            one_curve(shown, &edges, &what)?;
            let lines = edge_lines(p, shown, &edges);
            if lines.is_empty() {
                return cut_away(&what);
            }
            match &shown.body.edges[edges[0]].curve {
                Curve::Line { origin, dir } => {
                    let (o, along) = (p.frame.flat(*origin), p.frame.flat(*dir));
                    if along.norm() < 1e-9 {
                        return Ok(Mark::At(o));
                    }
                    let along = along.normalized();
                    let (lo, hi) = span(&lines, o, along);
                    Ok(Mark::Line(o + along * lo, o + along * hi))
                }
                Curve::Circle { frame, .. } => Ok(Mark::At(p.frame.flat(frame.origin))),
                _ => wrong(format!("{what} is neither straight nor a circle, so it has no one place to measure to: name one of its corners")),
            }
        }
    }
}

/// A point the view shows, for what takes only points.
fn point(p: &Placed, shown: &Shown, s: &Spot, what: &str) -> Result<Vec2> {
    let q = match s {
        Spot::At(q) => p.frame.flat(*q),
        Spot::Ref(v) => match (shown.find)(v)? {
            Found::Point(q) => p.frame.flat(q),
            _ => return wrong(only_points(what)),
        },
    };
    p.shows(q)?;
    Ok(q)
}

pub(crate) fn only_points(what: &str) -> String {
    format!("{what} is a point, not a face or an edge: [x, y, z], a corner {{\"faces\": [...], \"near\": [x, y, z]}} from vertices_list, or a sketch's point {{\"sketch\": 4, \"point\": \"7\"}}")
}

/// The end of a mark that lies farthest one way, where the view shows it.
fn end_of(p: &Placed, m: &Mark, way: Vec2) -> Result<Vec2> {
    let q = match *m {
        Mark::At(q) => q,
        Mark::Line(a, b) => {
            let Some((a, b)) = p.in_detail(a, b) else { return wrong("what it measures is outside the detail's circle") };
            if a.dot(way) >= b.dot(way) { a } else { b }
        }
    };
    p.shows(q)?;
    Ok(q)
}

/// How a place is on what the view draws.
#[derive(PartialEq)]
enum Held {
    /// On a corner, a center, or a line that crosses the way it's measured.
    Held,
    /// Only on a straight edge that runs the way it's measured, where nothing says how far along.
    Slides,
    Nowhere,
}

/// Whether what the view draws holds a place there, for a measurement along `dir` if it's along one.
fn held(p: &Placed, q: Vec2, dir: Option<Vec2>) -> Held {
    let near = reach(p);
    for c in &p.lines.circles {
        let d = q.dist(c.center);
        let on = (d - c.radius).abs() < near && { let t = q - c.center; c.has(t.y.atan2(t.x)) || c.whole() };
        if d < near || on {
            return Held::Held;
        }
    }
    let to = |a: Vec2, b: Vec2| {
        let d = b - a;
        let t = if d.dot(d) > 0.0 { ((q - a).dot(d) / d.dot(d)).clamp(0.0, 1.0) } else { 0.0 };
        q.dist(a + d * t)
    };
    if p.lines.axes.iter().any(|(a, b)| to(*a, *b) < near && dir.is_none_or(|d| (*b - *a).normalized().cross(d).abs() > 1e-6)) {
        return Held::Held;
    }
    let mut best = Held::Nowhere;
    for run in p.lines.visible.iter().chain(&p.lines.hidden).chain(&p.lines.tangent) {
        let straight = run.len() == 2;
        for w in run.windows(2) {
            let (a, b) = (w[0], w[1]);
            if to(a, b) > if straight { near } else { near.max(p.chord) } {
                continue;
            }
            if !straight {
                // A curve is drawn as short lines, a little inside it. A circle's own are told exactly, above.
                let on = |c: &&Circle| [a, b].iter().all(|e| (e.dist(c.center) - c.radius).abs() < near);
                if p.lines.circles.iter().any(|c| on(&c)) {
                    continue;
                }
                return Held::Held;
            }
            let along = (b - a).normalized();
            if q.dist(a) < near || q.dist(b) < near || dir.is_none_or(|d| along.cross(d).abs() > 1e-6) {
                return Held::Held;
            }
            best = Held::Slides;
        }
    }
    best
}

/// What to say about a place given as numbers that nothing in the view holds.
fn unheld(p: &Placed, key: &str, s: &Spot, dir: Option<Vec2>) -> Option<(bool, String)> {
    let Spot::At(q) = s else { return None };
    let place = format!("[{}, {}, {}]", format_length(q.x), format_length(q.y), format_length(q.z));
    let advice = "check it, or name a face, an edge or a corner in its place, which follows the model";
    let text = match held(p, p.frame.flat(*q), dir) {
        Held::Held => return None,
        Held::Slides => format!("its \"{key}\", {place}, is partway along an edge, with nothing there to measure to, so it may measure the wrong thing: {advice}"),
        Held::Nowhere => format!("its \"{key}\", {place}, is on nothing in view {}, so it may measure the wrong thing: {advice}", p.view.id),
    };
    Some((false, text))
}

/// Works out what a dimension measures.
pub(crate) fn measure(p: &Placed, d: &Dimension, shown: &Shown) -> Result<Ready> {
    let mut warnings = Vec::new();
    let measure = match &d.kind {
        DimKind::Distance { a, b, along } => {
            let (m, dir) = distance(p, shown, [a, b], *along, d.offset)?;
            warnings.extend([("a", a), ("b", b)].iter().filter_map(|(key, s)| unheld(p, key, s, Some(dir))));
            m
        }
        DimKind::Diameter { near } | DimKind::Radius { near } => {
            let diameter = matches!(d.kind, DimKind::Diameter { .. });
            let named = match near {
                Spot::At(_) => None,
                Spot::Ref(v) => match (shown.find)(v)? {
                    Found::Point(q) => Some(Err(q)),
                    found => Some(Ok((found, called(v)))),
                },
            };
            match (named, near) {
                (Some(Ok((found, what))), _) => named_round(p, shown, found, &what, diameter, d.offset)?,
                (Some(Err(q)), _) => placed_round(p, shown, q, None, diameter, &mut warnings)?,
                (None, Spot::At(q)) => placed_round(p, shown, *q, Some(near), diameter, &mut warnings)?,
                (None, Spot::Ref(_)) => unreachable!("a reference was looked up"),
            }
        }
        DimKind::Angle { a, b } => {
            let mut lines = [[v2(0.0, 0.0); 2]; 2];
            for (k, line) in [a, b].into_iter().enumerate() {
                if line[0] == line[1] {
                    match mark(p, shown, &line[0])? {
                        Mark::Line(from, to) => match p.in_detail(from, to) {
                            Some((from, to)) => lines[k] = [from, to],
                            None => return wrong("what it measures is outside the detail's circle"),
                        },
                        Mark::At(_) => return wrong(format!("this view sees no line of \"{}\": an angle is between flat faces seen edge on, straight edges and axes, or lines each through two points", ["a", "b"][k])),
                    }
                    continue;
                }
                for (j, s) in line.iter().enumerate() {
                    let key = match (a[0] == b[0], k, j) {
                        (true, _, 0) => "vertex",
                        (true, k, _) => ["a", "b"][k],
                        (false, k, j) => [["a", "a2"], ["b", "b2"]][k][j],
                    };
                    lines[k][j] = point(p, shown, s, &format!("an angle's \"{key}\" with another point"))?;
                    if !(key == "vertex" && k == 1) {
                        warnings.extend(unheld(p, key, s, None));
                    }
                }
            }
            Measure::Angle { lines }
        }
        DimKind::Chamfer { a, b, edge } => {
            let (fa, fb) = (point(p, shown, a, "a chamfer's \"a\"")?, point(p, shown, b, "a chamfer's \"b\"")?);
            let from = match edge {
                Some(Spot::At(q)) => Some(p.frame.flat(*q)),
                Some(s) => Some(point(p, shown, s, "a chamfer's \"edge\"")?),
                None => None,
            };
            warnings.extend([Some(("a", a)), Some(("b", b)), edge.as_ref().map(|e| ("edge", e))].into_iter().flatten().filter_map(|(key, s)| unheld(p, key, s, None)));
            Measure::Chamfer { a: fa, b: fb, from }
        }
        DimKind::Ordinate { origin, points, along } => {
            let (dir, side) = match along {
                Along::Horizontal => (v2(1.0, 0.0), v2(0.0, 1.0)),
                Along::Vertical => (v2(0.0, 1.0), v2(-1.0, 0.0)),
                Along::Aligned => return wrong("an ordinate dimension is horizontal or vertical"),
            };
            let away = if d.offset >= 0.0 { side } else { -side };
            let foot = |s: &Spot| -> Result<Vec2> {
                let m = mark(p, shown, s)?;
                if let Mark::Line(a, b) = m {
                    if (b - a).normalized().dot(dir).abs() > 1e-9 {
                        return wrong(format!("this view doesn't see {} square to the way it measures", if let Spot::Ref(v) = s { called(v) } else { String::new() }));
                    }
                }
                end_of(p, &m, away)
            };
            warnings.extend(std::iter::once(("origin", origin)).chain(points.iter().map(|q| ("points", q))).filter_map(|(key, s)| unheld(p, key, s, Some(dir))));
            Measure::Ordinate { origin: foot(origin)?, points: points.iter().map(foot).collect::<Result<_>>()?, along: *along }
        }
    };
    Ok(Ready { measure, warnings })
}

/// A distance, and which way it's measured.
fn distance(p: &Placed, shown: &Shown, ends: [&Spot; 2], along: Along, offset: f64) -> Result<(Measure, Vec2)> {
    let (ma, mb) = (mark(p, shown, ends[0])?, mark(p, shown, ends[1])?);
    let line = |m: &Mark| if let Mark::Line(a, b) = m { Some((*b - *a).normalized()) } else { None };
    let across = v2(1.0, 0.0);
    let up = v2(0.0, 1.0);
    let Some(run) = line(&ma).or(line(&mb)) else {
        let any = v2(0.0, 0.0);
        let (fa, fb) = (end_of(p, &ma, any)?, end_of(p, &mb, any)?);
        // What it measures is in the model, and which way its line runs is on the sheet: across a break they differ.
        let (value, dir) = match along {
            Along::Horizontal => ((fb.x - fa.x).abs(), Some(across)),
            Along::Vertical => ((fb.y - fa.y).abs(), Some(up)),
            Along::Aligned => {
                if fa.dist(fb) < 1e-12 {
                    return wrong("its two points are at one place in this view");
                }
                (fa.dist(fb), None)
            }
        };
        let way = dir.unwrap_or_else(|| (fb - fa).normalized());
        return Ok((Measure::Linear { a: fa, b: fb, dir, value: format_length(value), is: value }, way));
    };
    if [&ma, &mb].into_iter().filter_map(line).any(|d| d.cross(run).abs() > 1e-9) {
        return wrong("its two ends aren't parallel in this view, so there's no one distance between them: give an angle, or a corner for one of them");
    }
    // Square to the line, and across or up the sheet where that is.
    let any = |m: &Mark| match *m {
        Mark::At(q) | Mark::Line(q, _) => q,
    };
    let gap = any(&mb) - any(&ma);
    let mut dir = v2(-run.y, run.x);
    if dir.x.abs() < 1e-9 {
        dir = up;
    } else if dir.y.abs() < 1e-9 {
        dir = across;
    } else if dir.dot(gap) < 0.0 {
        dir = -dir;
    }
    if (along == Along::Horizontal && dir != across) || (along == Along::Vertical && dir != up) {
        return wrong("it's measured square to the face or edge it names, which isn't that way here: leave \"along\" out");
    }
    let value = dir.dot(gap).abs();
    if value < 1e-9 * (p.lines.hi - p.lines.lo).norm() {
        return wrong("its two ends are in line in this view, with no distance between them");
    }
    let left = v2(-dir.y, dir.x);
    let away = if offset >= 0.0 { left } else { -left };
    Ok((Measure::Linear { a: end_of(p, &ma, away)?, b: end_of(p, &mb, away)?, dir: Some(dir), value: format_length(value), is: value }, dir))
}

/// The diameter or radius of a face or edge that's named, however the view sees it.
fn named_round(p: &Placed, shown: &Shown, found: Found, what: &str, diameter: bool, offset: f64) -> Result<Measure> {
    let size = if diameter { "diameter" } else { "radius" };
    let body = shown.body;
    let round = match &found {
        Found::Faces(faces) => {
            one_surface(shown, faces, what)?;
            let (center, axis, radius, ring, frame) = match &body.faces[faces[0]].surface {
                Surface::Cylinder { frame, radius } => (frame.origin, Some(frame.z), *radius, false, frame),
                Surface::Sphere { frame, radius } => (frame.origin, None, *radius, false, frame),
                Surface::Torus { frame, minor, .. } if !diameter => (frame.origin, None, *minor, true, frame),
                Surface::Plane(_) => return wrong(format!("{what} is flat, so it has no {size}: name a round face, or an edge that's a circle")),
                Surface::Cone { .. } | Surface::Torus { .. } | Surface::Revolved { .. } => return wrong(format!("{what} has no one {size}: name the edge it's wanted at, {{\"edge\": ...}} as edges_list gives it")),
                _ => return wrong(format!("{what} isn't round, so it has no {size}")),
            };
            let lines = face_lines(p, shown, faces);
            if lines.is_empty() && (p.cut.is_some_and(|plane| center.dot(p.frame.toward) - radius > plane) || axis.is_some()) {
                return cut_away(what);
            }
            Round { center, axis, radius, half: turn(body, faces, frame) >= HALF_TURN, ring, lines }
        }
        Found::Edges(edges) => {
            one_curve(shown, edges, what)?;
            let Curve::Circle { frame, radius } = &body.edges[edges[0]].curve else {
                return wrong(format!("{what} isn't a circle, so it has no {size}"));
            };
            let lines = edge_lines(p, shown, edges);
            if lines.is_empty() {
                return cut_away(what);
            }
            let sweep: f64 = edges.iter().map(|e| (body.edges[*e].t1 - body.edges[*e].t0).abs()).sum();
            Round { center: frame.origin, axis: Some(frame.z), radius: *radius, half: sweep >= HALF_TURN, ring: false, lines }
        }
        Found::Point(_) => unreachable!("a point isn't a named face"),
    };
    let center = p.frame.flat(round.center);
    let near = 1e-7 * body.rough_size();
    let slope = round.axis.map(|z| z.dot(p.frame.toward).abs());
    let value = round_text(diameter, round.axis.is_none() && !round.ring, round.radius);
    let is = if diameter { 2.0 * round.radius } else { round.radius };
    if slope.is_some_and(|s| s > 1.0 - 1e-9) {
        if let Some(circle) = p.lines.circles.iter().find(|c| c.center.dist(center) < near && (c.radius - round.radius).abs() < near) {
            p.shows_round(circle)?;
            return Ok(Measure::Circle { circle: circle.clone(), toward: v2(0.0, 0.0), diameter });
        }
    }
    if let (Some(axis), true) = (round.axis.filter(|_| slope.is_some_and(|s| s < 1e-9)), diameter && round.half) {
        // Seen side on: across it, past the end that the offset says.
        let mut along = p.frame.flat(axis).normalized();
        if along.y < -1e-9 || (along.y.abs() <= 1e-9 && along.x < 0.0) {
            along = -along;
        }
        let side = v2(along.y, -along.x);
        let (lo, hi) = span(&round.lines, center, along);
        let ends = [side * round.radius, side * -round.radius].map(|s| p.in_detail(center + s + along * lo, center + s + along * hi));
        // An edge is nowhere along the axis but at one place.
        let ends = if hi - lo < near { [side, -side].map(|s| center + s * round.radius + along * lo).map(|q| Some((q, q))) } else { ends };
        let [Some(a), Some(b)] = ends else { return wrong("what it measures is outside the detail's circle") };
        let t = |q: Vec2| (q - center).dot(along);
        let at = if offset >= 0.0 { t(a.1).min(t(b.1)) } else { t(a.0).max(t(b.0)) };
        let (a, b) = (center - side * round.radius + along * at, center + side * round.radius + along * at);
        p.shows(a)?;
        p.shows(b)?;
        return Ok(Measure::Linear { a, b, dir: Some(side), value, is });
    }
    // Otherwise a line to it: to where it's in sight, and there, up and to the right.
    let mut spots: Vec<Vec3> = match &found {
        Found::Faces(faces) => faces.iter().flat_map(|f| body.faces[*f].loops.iter().flatten()).flat_map(|c| along_edge(body, c.edge)).collect(),
        Found::Edges(edges) => edges.iter().flat_map(|e| along_edge(body, *e)).collect(),
        Found::Point(_) => Vec::new(),
    };
    if round.axis.is_none() && !round.ring {
        // A ball's outline, whether or not an edge goes there.
        spots.extend((0..72).map(|k| k as f64 / 72.0 * TAU).map(|t| round.center + (p.frame.right * t.cos() + p.frame.up * t.sin()) * round.radius));
    }
    let depth = |q: Vec3| q.dot(p.frame.toward);
    spots.retain(|q| p.cut.is_none_or(|plane| depth(*q) <= plane + near) && p.shows(p.frame.flat(*q)).is_ok());
    let out = |q: &Vec2| q.x + q.y;
    let far = |seen: bool| {
        let list = spots.iter().filter(|q| !seen || !p.lines.covered(p.frame.flat(**q), depth(**q))).map(|q| p.frame.flat(*q));
        list.max_by(|a, b| out(a).total_cmp(&out(b)))
    };
    match far(true).or_else(|| far(false)) {
        Some(tip) => Ok(Measure::Leader { tip, value, is }),
        None => wrong(format!("this view doesn't show {what}")),
    }
}

/// How far a place is from a line, and where on the line.
fn to_line(q: Vec2, line: &[Vec2]) -> Option<(f64, Vec2)> {
    line.windows(2)
        .map(|w| {
            let d = w[1] - w[0];
            let t = if d.dot(d) > 0.0 { ((q - w[0]).dot(d) / d.dot(d)).clamp(0.0, 1.0) } else { 0.0 };
            let at = w[0] + d * t;
            (q.dist(at), at)
        })
        .min_by(|a, b| a.0.total_cmp(&b.0))
}

/// Whether the view draws a line through a place.
fn drawn(p: &Placed, q: Vec2) -> bool {
    let near = reach(p).max(2.0 * p.chord);
    p.lines.visible.iter().chain(&p.lines.tangent).chain(&p.lines.hidden).any(|l| to_line(q, l).is_some_and(|(d, _)| d < near))
}

/// Something round near a place.
struct Choice {
    distance: f64,
    radius: f64,
    half: bool,
    /// Its number among the view's circles, or nothing if it's seen side on.
    circle: Option<usize>,
    thing: Option<Thing>,
    /// Its axis, for telling whether two are the same.
    axis: (Vec3, Vec3),
}

/// Everything round in the view, by how far a place is from it.
fn choices(p: &Placed, shown: &Shown, at: Vec2) -> Vec<Choice> {
    let body = shown.body;
    let near = 1e-7 * body.rough_size();
    let mut out: Vec<Choice> = Vec::new();
    for (i, c) in p.lines.circles.iter().enumerate() {
        let half = c.covered() >= HALF_TURN;
        let to = at - c.center;
        let point = |t: f64| c.center + v2(t.cos(), t.sin()) * c.radius;
        let rim = if c.has(to.y.atan2(to.x)) { (to.norm() - c.radius).abs() } else { c.arcs.iter().flat_map(|a| [point(a.0), point(a.1)]).map(|q| at.dist(q)).fold(f64::INFINITY, f64::min) };
        // Its center has a mark only if it goes half round.
        let distance = if half || to.norm() < reach(p) { rim.min(to.norm()) } else { rim };
        if !half && !c.arcs.iter().any(|a| drawn(p, point((a.0 + a.1) / 2.0))) {
            continue;
        }
        let on_axis = |f: &Frame, r: f64| (r - c.radius).abs() < near && f.z.dot(p.frame.toward).abs() > 1.0 - 1e-9 && p.frame.flat(f.origin).dist(c.center) < near;
        let face = body.faces.iter().position(|f| matches!(&f.surface, Surface::Cylinder { frame, radius } if on_axis(frame, *radius)));
        let edge = || body.edges.iter().position(|e| matches!(&e.curve, Curve::Circle { frame, radius } if on_axis(frame, *radius)));
        let thing = face.map(Thing::Face).or_else(|| edge().map(Thing::Edge));
        out.push(Choice { distance, radius: c.radius, half, circle: Some(i), thing, axis: (c.at, p.frame.toward) });
    }
    let side = |z: Vec3| z.dot(p.frame.toward).abs() < 1e-9;
    let mut add = |frame: &Frame, radius: f64, half: &dyn Fn() -> bool, lines: Vec<Vec<Vec2>>, thing: Thing| {
        let Some((distance, foot)) = lines.iter().filter_map(|l| to_line(at, l)).min_by(|a, b| a.0.total_cmp(&b.0)) else { return };
        let same = |c: &&mut Choice| c.circle.is_none() && (c.radius - radius).abs() < near && c.axis.1.cross(frame.z).norm() < 1e-9 && (frame.origin - c.axis.0).cross(c.axis.1).norm() < near;
        if let Some(c) = out.iter_mut().find(same) {
            if distance < c.distance && drawn(p, foot) {
                c.distance = distance;
            }
        } else if drawn(p, foot) {
            out.push(Choice { distance, radius, half: half(), circle: None, thing: Some(thing), axis: (frame.origin, frame.z) });
        }
    };
    for (f, face) in body.faces.iter().enumerate() {
        if let Surface::Cylinder { frame, radius } = &face.surface {
            if side(frame.z) {
                let half = || {
                    let all: Vec<usize> = (0..body.faces.len()).filter(|g| same_surface(&body.faces[*g].surface, &face.surface)).collect();
                    turn(body, &all, frame) >= HALF_TURN
                };
                add(frame, *radius, &half, face_lines(p, shown, &[f]), Thing::Face(f));
            }
        }
    }
    for (e, edge) in body.edges.iter().enumerate() {
        if let Curve::Circle { frame, radius } = &edge.curve {
            // An edge of a round face is that face's, which comes first.
            if side(frame.z) {
                let sweep = || -> f64 { body.edges.iter().filter(|x| matches!(&x.curve, Curve::Circle { frame: g, radius: r } if g.origin.dist(frame.origin) < near && (r - radius).abs() < near)).map(|x| (x.t1 - x.t0).abs()).sum() };
                add(frame, *radius, &|| sweep() >= HALF_TURN, edge_lines(p, shown, &[e]), Thing::Edge(e));
            }
        }
    }
    out
}

/// The diameter or radius of the circle a place means. One that could as well mean another isn't guessed at: a drawing that
/// has such a dimension already keeps what it showed, with a warning that says so.
fn placed_round(p: &Placed, shown: &Shown, at: Vec3, given: Option<&Spot>, diameter: bool, warnings: &mut Vec<(bool, String)>) -> Result<Measure> {
    let at = p.frame.flat(at);
    let all = choices(p, shown, at);
    let least = all.iter().map(|c| c.distance).fold(f64::INFINITY, f64::min);
    // Those no more than twice as far as the nearest.
    let mut close: Vec<&Choice> = all.iter().filter(|c| c.distance <= 2.0 * least + reach(p)).collect();
    if diameter && close.iter().any(|c| c.half) {
        // A fillet has a radius, not a diameter.
        close.retain(|c| c.half);
    }
    close.sort_by(|a, b| a.distance.total_cmp(&b.distance).then(b.radius.total_cmp(&a.radius)));
    let list = |of: &[&Choice]| {
        let one = |c: &&Choice| {
            let text = round_text(diameter, false, c.radius).replace('\u{D8}', "\u{2300}");
            match c.thing.and_then(shown.name) {
                Some(v) => format!("{text}, \"near\": {}", v.to_text()),
                None => format!("{text}, a circle the section makes"),
            }
        };
        of.iter().take(6).map(one).collect::<Vec<_>>().join("; ")
    };
    let first = |x: &Circle| (x.center.dist(at) - x.radius).abs().min(x.center.dist(at));
    let before = p.lines.circles.iter().enumerate().min_by(|x, y| first(x.1).total_cmp(&first(y.1))).map(|x| x.0);
    let faced = close.iter().any(|c| c.circle.is_some());
    let pick = match (close.as_slice(), before) {
        ([], _) | (_, None) if close.is_empty() => return wrong("this view sees no circle face on"),
        (_, _) if !faced => return wrong(format!("this view sees no circle face on there. Name what's meant: {}", list(&close))),
        ([only], before) => {
            let pick = only.circle.expect("it's seen face on");
            // A drawing from before showed the circle whose middle or whole rim was nearest, which can be another.
            if let Some(b) = before.filter(|b| (p.lines.circles[*b].radius - only.radius).abs() > 1e-9 * only.radius) {
                let other = round_text(diameter, false, p.lines.circles[b].radius).replace('\u{D8}', "\u{2300}");
                warnings.push((false, format!("its place is taken for {}, not the {other} beside it: check it, or name the face in its place, which follows the model", list(&[*only]))));
            }
            pick
        }
        (several, Some(before)) => {
            let said = format!("its place is as near to several circles: {}. Name the one that's meant", list(several));
            if !several.iter().any(|c| c.circle == Some(before)) {
                return wrong(said);
            }
            warnings.push((true, said));
            before
        }
        (_, None) => return wrong("this view sees no circle face on"),
    };
    let circle = p.lines.circles[pick].clone();
    p.shows_round(&circle)?;
    if let Some(Spot::At(q)) = given {
        if all.iter().find(|c| c.circle == Some(pick)).is_some_and(|c| c.distance > reach(p)) {
            let place = format!("[{}, {}, {}]", format_length(q.x), format_length(q.y), format_length(q.z));
            warnings.push((false, format!("its \"near\", {place}, is on no circle in view {}, so it may be of the wrong one: check it, or name the face in its place, which follows the model", p.view.id)));
        }
    }
    let toward = at - circle.center;
    Ok(Measure::Circle { circle, toward, diameter })
}
