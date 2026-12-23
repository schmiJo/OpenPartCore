//! Drills holes of every kind into blocks, wedges, shafts and tubes, blind, through, up to a slanted plane, up to another
//! part and up to a tube's bore, and holds each against what it should take: whether a point is in the hole is worked out
//! from its dimensions, and has to be what the part made says. What's refused is counted by why.
//!
//! cargo run --release -p coreshape-document --example fuzz_holes -- [how many] [first seed]
//!
//! With HOLES_SAY set, each refused one is printed whole.

use coreshape::boolean::classify::{BodyLoc, Index};
use coreshape::*;
use coreshape_document::*;
use std::collections::BTreeMap;

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }

    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.next()
    }

    fn pick(&mut self, n: usize) -> usize {
        ((self.next() * n as f64) as usize).min(n - 1)
    }
}

/// A plane's normal and a point on it, or a cylinder's axis's direction, a point on that and its radius.
#[derive(Clone, Copy, Debug)]
enum Limit {
    None,
    Plane(Vec3, Vec3),
    Cylinder(Vec3, Vec3, f64),
}

impl Limit {
    fn side(self, p: Vec3) -> f64 {
        match self {
            Limit::None => 1.0,
            Limit::Plane(n, o) => (p - o).dot(n),
            Limit::Cylinder(d, o, r) => (p - o).cross(d).norm() - r,
        }
    }
}

fn op(text: &str) -> Op {
    read_op(&json::parse(text).unwrap(), &[]).unwrap_or_else(|e| panic!("{text}: {e}"))
}

/// What happened, or what's wrong.
fn one(seed: u64) -> std::result::Result<String, String> {
    let mut g = Rng(seed.wrapping_mul(0x5851_F42D_4C95_7F2D));
    let mut doc = Document::new();
    let r = g.range(1.0, 4.0);
    let wide = r * g.range(1.2, 2.2);
    let kind = g.pick(4);
    // The part, and where the hole goes in and which way.
    let (place, size) = match kind {
        0 | 1 => {
            let slope = if kind == 0 { 0.0 } else { g.range(5.0, 60.0f64).to_radians().tan() };
            let outline = [(0.0, 0.0), (40.0, 0.0), (40.0, 20.0 + 40.0 * slope), (0.0, 20.0)].iter().map(|(x, y): &(f64, f64)| [(*x).into(), (*y).into()]).collect();
            let side = Placement::new([0.0.into(), 40.0.into(), 0.0.into()], [0.0.into(), (-1.0).into(), 0.0.into()], [1.0.into(), 0.0.into(), 0.0.into()]);
            let s = doc.with(Op::sketch(side, vec![Region::new(Shape::polygon(outline))]));
            doc.with(Op::extrude(s, 0.0, 40.0, Mode::NewBody));
            (format!(r#""plane": {{"point": [0, 0, 200], "normal": [0, 0, 1]}}, "points": [[{}, {}]]"#, g.range(12.0, 28.0), g.range(12.0, 28.0)), 40.0)
        }
        _ => {
            let radius = g.range(13.0, 22.0);
            let mut region = Region::new(Shape::circle(0.0, 0.0, radius));
            if kind == 3 {
                region = region.hole(Shape::circle(0.0, 0.0, radius - g.range(4.0, 8.0)));
            }
            let s = doc.with(Op::sketch(Placement::xy(0.0), vec![region]));
            doc.with(Op::extrude(s, 0.0, 40.0, Mode::NewBody));
            let o = doc.rebuild(None);
            let b = &o.bodies[0].body;
            let f = b.faces.iter().position(|f| matches!(f.surface, Surface::Cylinder { radius: x, .. } if (x - radius).abs() < 1e-9)).unwrap();
            (format!(r#""face": "{}", "points": [[{}, {}]]"#, face_keys(b)[f].text(), g.range(12.0, 28.0), g.range(-180.0, 180.0)), radius)
        }
    };
    let style = g.pick(5);
    let (deep, angle) = (g.range(1.0, 5.0), g.range(70.0, 130.0));
    let top = match style {
        0 => String::new(),
        1 => format!(r#", "style": "counterbore", "cbore_diameter": {}, "cbore_depth": {deep}"#, 2.0 * wide),
        2 => format!(r#", "style": "countersink", "csink_diameter": {}, "csink_angle": {angle}"#, 2.0 * wide),
        3 => format!(r#", "style": "spot_face", "cbore_diameter": {}"#, 2.0 * wide),
        _ => format!(r#", "style": "counterdrill", "cbore_diameter": {}, "cbore_depth": {deep}, "csink_angle": {angle}"#, 2.0 * wide),
    };
    let hole = |end: &str| op(&format!(r#"{{"type": "hole", {place}, "diameter": {}{top}{end}}}"#, 2.0 * r));
    // Where it starts, from a plain one.
    let probe = doc.add(op(&format!(r#"{{"type": "hole", {place}, "diameter": 1, "end": "through_all"}}"#))).unwrap();
    let o = doc.rebuild(None);
    if let Some(i) = o.failed {
        return Err(format!("the probe: {:?}", o.steps[i].state));
    }
    let (s, d) = (o.holes[0].start, o.holes[0].direction);
    doc.delete(probe).unwrap();
    let across = Frame::from_z(s, d);
    let (end_kind, mut limit) = (g.pick(5), Limit::None);
    let mut depth = f64::INFINITY;
    let mut tip = 0.0;
    let mut stop = None;
    let end = match end_kind {
        0 => {
            depth = g.range(6.0, 30.0);
            let a = g.range(60.0, 180.0);
            tip = r / (a / 2.0f64).to_radians().tan();
            format!(r#", "depth": {depth}, "tip_angle": {a}"#)
        }
        1 => r#", "end": "through_all""#.to_string(),
        2 => {
            // A plane across it, leaning up to 50 degrees.
            let lean = g.range(0.0, 50.0f64).to_radians();
            let turn = g.range(0.0, 6.28);
            let n = d * lean.cos() + (across.x * turn.cos() + across.y * turn.sin()) * lean.sin();
            let at = s + d * g.range(10.0, 30.0);
            limit = Limit::Plane(n, at);
            format!(r#", "end": {{"type": "up_to_face", "face": {{"point": [{}, {}, {}], "normal": [{}, {}, {}]}}}}"#, at.x, at.y, at.z, n.x, n.y, n.z)
        }
        3 => {
            // A bar of another part, across it, sunk into the first or beyond it.
            let turn = g.range(0.0, 6.28);
            let along = (across.x * turn.cos() + across.y * turn.sin() + d * g.range(-0.4, 0.4)).normalized();
            let radius = g.range(2.0 * r, 30.0);
            let off = along.cross(d).normalized() * g.range(-0.6, 0.6) * (radius - r);
            let at = s + d * (g.range(10.0, 60.0) + radius) + off;
            limit = Limit::Cylinder(along, at, radius);
            let from = at - along * 100.0;
            let x = Frame::from_z(from, along).x;
            let v = |p: Vec3| [p.x.into(), p.y.into(), p.z.into()];
            let bar = doc.with(Op::solid(Primitive::Cylinder { radius: radius.into(), height: 200.0.into() }, Placement::new(v(from), v(along), v(x)), Mode::NewBody));
            stop = Some(bar);
            format!(r#", "end": {{"type": "up_to_part", "part": "f{}"}}"#, bar.0)
        }
        _ if kind == 3 => {
            let o = doc.rebuild(None);
            let b = &o.bodies[0].body;
            let f = b.faces.iter().position(|f| matches!(f.surface, Surface::Cylinder { radius, .. } if radius < size - 1e-6)).unwrap();
            let Surface::Cylinder { frame, radius } = b.faces[f].surface else { unreachable!() };
            limit = Limit::Cylinder(frame.z, frame.origin, radius);
            format!(r#", "end": {{"type": "up_to_face", "face": "{}"}}"#, face_keys(b)[f].text())
        }
        _ => r#", "end": "through_all""#.to_string(),
    };
    let before = doc.rebuild(None);
    doc.add(hole(&end)).unwrap();
    let o = doc.rebuild(None);
    let said = |o: &Outcome, i: usize| match &o.steps[i].state {
        StepState::Failed(why) => why.clone(),
        other => format!("{other:?}"),
    };
    if let Some(i) = o.failed {
        if std::env::var_os("HOLES_SAY").is_some() {
            println!("seed {seed}: {}: {}", said(&o, i), doc.to_json().to_text());
        }
        let why: String = said(&o, i).chars().filter(|c| !c.is_ascii_digit() && !"-.()".contains(*c)).collect();
        return Ok(format!("refused: {}", why.chars().take(230).collect::<String>()));
    }
    let text = o.holes[0].text.clone();
    let spot = if style == 3 { text.split("spot face ⌀").nth(1).and_then(|t| t.split(' ').nth(1)).and_then(|t| t.parse::<f64>().ok()).ok_or(format!("no spot face in {text}"))? } else { 0.0 };
    // How wide the hole is, this far in, but for its end.
    let width = |h: f64| -> f64 {
        let taper = |from: f64| wide - (h - from) * (angle / 2.0).to_radians().tan();
        match style {
            0 => r,
            1 if h < deep => wide,
            2 if h < 0.0 => wide,
            2 => taper(0.0).max(r),
            3 if h < spot => wide,
            4 if h < deep => wide,
            4 => taper(deep).max(r),
            _ => r,
        }
    };
    let begins = limit.side(s).signum();
    // How far inside the hole a point is, or outside it if it's negative: near enough to skip those close to its faces.
    let inside = |p: Vec3| -> f64 {
        let l = across.to_local(p);
        let (rho, h) = (l.x.hypot(l.y), l.z);
        // The drill's point ends the bore, and not a wider top that reaches down beside where its cone would go on up.
        let mut room = r - rho;
        if tip > 0.0 && depth.is_finite() {
            room = room.min((depth + tip - h) * r / tip - rho);
        } else {
            room = room.min(depth - h);
        }
        if width(h) > r {
            room = room.max(width(h) - rho);
        }
        // Whether it's short of the first place the surface is crossed, straight in from its own place across the hole.
        if !matches!(limit, Limit::None) {
            room = room.min(limit.side(p) * begins);
            for k in 1..40 {
                let q = p + d * ((-h) * k as f64 / 40.0);
                if h > 0.0 && limit.side(q) * begins < 0.0 {
                    return -1.0;
                }
            }
        }
        room
    };
    for (k, b) in o.bodies.iter().enumerate() {
        validate(&b.body).map_err(|e| format!("body {k} isn't valid: {e:?}; {text}"))?;
    }
    if let Some(bar) = stop {
        let vol = |o: &Outcome| o.bodies.iter().find(|b| b.id.feature == bar).map(|b| mass_properties(&b.body).volume);
        let (a, b) = (vol(&before), vol(&o));
        if a.zip(b).is_none_or(|(a, b)| (a - b).abs() > 1e-6 * a) {
            return Err(format!("the bar it goes up to went from {a:?} to {b:?}"));
        }
    }
    let (first, last) = (&before.bodies[0], o.bodies.iter().filter(|b| Some(b.id.feature) != stop).collect::<Vec<_>>());
    let was = Index::new(&first.body);
    let now: Vec<Index> = last.iter().map(|b| Index::new(&b.body)).collect();
    let bounds = first.body.aabb();
    let mut held = 0;
    for k in 0..500 {
        // Half of them round the hole.
        let p = if k % 2 == 0 {
            let (a, rho) = (g.range(0.0, 6.28), g.range(0.0, wide * 1.2));
            across.point(rho * a.cos(), rho * a.sin(), g.range(-15.0, 60.0))
        } else {
            v3(g.range(bounds.min.x, bounds.max.x), g.range(bounds.min.y, bounds.max.y), g.range(bounds.min.z, bounds.max.z))
        };
        let room = inside(p);
        if room.abs() < 2e-3 || !matches!(was.locate_in_body(p), BodyLoc::Inside) {
            continue;
        }
        let there = now.iter().any(|i| !matches!(i.locate_in_body(p), BodyLoc::Outside));
        if there == (room > 0.0) {
            return Err(format!("the point {p:?} is {} the hole by {room}, and the part says otherwise: {text}; {place}{end}", if room > 0.0 { "in" } else { "outside" }));
        }
        held += 1;
    }
    if held < 50 {
        return Err(format!("only {held} points to hold it against"));
    }
    Ok("made".into())
}

fn main() {
    let mut args = std::env::args().skip(1).filter_map(|a| a.parse::<u64>().ok());
    let (count, first) = (args.next().unwrap_or(500), args.next().unwrap_or(0));
    let mut tally: BTreeMap<String, usize> = BTreeMap::new();
    let mut wrong = 0;
    for seed in first..first + count {
        match one(seed) {
            Ok(what) => *tally.entry(what).or_default() += 1,
            Err(why) => {
                wrong += 1;
                println!("seed {seed}: WRONG: {why}");
            }
        }
    }
    for (what, n) in &tally {
        println!("{n:6}  {what}");
    }
    println!("{count} seeds, {wrong} wrong");
    std::process::exit((wrong > 0) as i32);
}
