//! Randomized sheets cut by randomized solids and planes, each checked against an identity that doesn't depend on how the cut was
//! found: the part outside and the part inside have to add up to the area of the whole. Each part is valid, and meshes torn only
//! at its boundary. Sewing the two back together has to give the area of the whole too, which is the same as saying that the two
//! cut edges agree. Usage: fuzz_sheets [seeds] [cut, extend, offset, mutual, overlap or blend]. With ALIGNED=1, everything's on a
//! grid and along the axes, which is where surfaces lie on each other and touch, and where refusals come from.
//!
//! Then what's done to a sheet, each against an identity of its own: extended and pulled back by the same, it's the sheet it was,
//! and extended all round it's bigger by its boundary's length times that, and a square at each corner; moved off itself and back, it's the sheet it was; two
//! sheets trimmed by each other in all four ways come to twice the two together; the union, intersection and difference of two that
//! lie on each other add up as areas do; and a fold rounded or cut off and then deleted is the fold again.

use coreshape::tess::open_only_at_boundary;
use coreshape::*;
use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};
use std::time::Instant;

fn line(a: Vec2, b: Vec2, id: u32) -> Seg {
    Seg { geom: SegGeom::Line { a, b }, id }
}

fn arc(radius: f64, a0: f64, a1: f64) -> Wire {
    Wire { segs: vec![Seg { geom: SegGeom::Arc { center: v2(0.0, 0.0), radius, a0, a1 }, id: 0 }] }
}

fn aligned() -> bool {
    std::env::var("ALIGNED").is_ok()
}

/// A length, which is a whole number on a grid.
fn size(r: &mut Rng, lo: f64, hi: f64) -> f64 {
    let x = r.range(lo, hi);
    if aligned() {
        x.round().max(1.0)
    } else {
        x
    }
}

/// Somewhere near the origin, turned any way, or along the axes on a grid.
fn place(r: &mut Rng) -> Frame {
    if aligned() {
        let origin = v3(r.range(-3.0, 3.0).round(), r.range(-3.0, 3.0).round(), r.range(-3.0, 3.0).round());
        let axes = [Vec3::X, Vec3::Y, Vec3::Z];
        let k = r.range(0.0, 3.0) as usize % 3;
        let sign = if r.range(0.0, 1.0) < 0.5 { 1.0 } else { -1.0 };
        return Frame::new(origin, axes[k] * sign, axes[(k + 1) % 3]);
    }
    let origin = v3(r.range(-3.0, 3.0), r.range(-3.0, 3.0), r.range(-3.0, 3.0));
    Frame::new(origin, r.unit_vector(), r.unit_vector())
}

fn sheet(r: &mut Rng) -> Result<(Body, &'static str)> {
    let f = place(r);
    let s = size(r, 4.0, 10.0);
    Ok(match (r.range(0.0, 8.0)) as u32 {
        0 => (fill(&Profile::new(Wire::rect(-s, -s, 2.0 * s, 2.0 * s)), &f, 1)?, "flat"),
        1 => (fill(&Profile::new(Wire::circle(v2(0.0, 0.0), s)).with_hole(Wire::circle(v2(0.0, 0.0), s / 3.0).reversed()), &f, 1)?, "flat with a hole"),
        2 => (extrude_open(&Wire::circle(v2(0.0, 0.0), s), &f, 2.0 * s, 1)?, "tube"),
        3 => (extrude_open(&arc(s, 0.0, r.range(0.5, 3.0)), &f, 2.0 * s, 1)?, "curved panel"),
        4 => (revolve_open(&arc(s, r.range(-1.0, 1.0), PI / 2.0), &f, TAU, 1)?, "dome"),
        5 => (revolve_open(&Wire { segs: vec![line(v2(0.1, 0.0), v2(s, s), 0)] }, &f, TAU, 1)?, "cone"),
        6 => {
            let curve = Spline::through(&[v3(-s, 0.0, 0.0), v3(-s / 3.0, s / 2.0, 0.0), v3(s / 3.0, -s / 2.0, 0.0), v3(s, 0.0, 0.0)])?;
            (extrude_open(&Wire { segs: vec![Seg { geom: SegGeom::Spline(std::sync::Arc::new(curve)), id: 0 }] }, &f, 2.0 * s, 1)?, "spline panel")
        }
        _ => {
            let path = Wire { segs: vec![line(v2(-s, 0.0), v2(0.0, 0.0), 0), line(v2(0.0, 0.0), v2(0.0, s), 1), line(v2(0.0, s), v2(s, s), 2)] };
            (extrude_open(&path, &f, 2.0 * s, 1)?, "panels")
        }
    })
}

fn cutter(r: &mut Rng) -> Result<(Body, &'static str)> {
    let f = place(r);
    let s = size(r, 2.0, 7.0);
    Ok(match (r.range(0.0, 5.0)) as u32 {
        0 => {
            let (dy, dz) = (size(r, 2.0, 7.0), size(r, 2.0, 7.0));
            (box_solid(&f, s, dy, dz, 2)?, "box")
        }
        1 => {
            let h = size(r, 4.0, 20.0);
            (cylinder(&f, s, h, 2)?, "cylinder")
        }
        2 => (sphere(&f, s, 2)?, "sphere"),
        3 => {
            let h = size(r, 3.0, 12.0);
            (cone_frustum(&f, s, s / 2.0, h, 2)?, "cone")
        }
        _ => (torus(&f, s + 1.0, r.range(0.3, 1.0), 2)?, "torus"),
    })
}

fn checked(b: &Body) -> Option<String> {
    if b.faces.is_empty() {
        return None;
    }
    if let Err(why) = validate(b) {
        return Some(format!("invalid: {}", why.join("; ")));
    }
    let m = match tessellate(b, &TessParams::for_size(b.aabb().diagonal())) {
        Ok(m) => m,
        Err(e) => return Some(format!("doesn't mesh: {e}")),
    };
    if !open_only_at_boundary(b, &m) {
        return Some("its mesh is torn away from its boundary".to_string());
    }
    None
}

fn area(b: &Body) -> f64 {
    mass_properties(b).area
}

/// What's done to a sheet, with its identity: true if it was built and held, false if it doesn't apply, a refusal, or what's wrong.
enum Found {
    Right,
    Skipped,
    Refused(String),
    Wrong(String),
}

/// How well an area that a fitted edge bounds has to come back.
const CLOSE: f64 = 1e-5;

fn same_sheet(a: &Body, b: &Body, what: &str) -> Option<String> {
    if let Some(why) = checked(b) {
        return Some(format!("{what}: {why}"));
    }
    let (x, y) = (area(a), area(b));
    ((x - y).abs() > CLOSE * x).then(|| format!("{what}: {y} of {x}"))
}

fn extended_and_back(r: &mut Rng) -> Found {
    let (s, what) = match sheet(r) {
        Ok(x) => x,
        Err(e) => return Found::Wrong(format!("couldn't make a sheet: {e}")),
    };
    let rim = s.boundary_edges();
    if rim.is_empty() {
        return Found::Skipped;
    }
    // One edge with those it runs smoothly on into, or all of them.
    let all = r.range(0.0, 1.0) < 0.4;
    let one = rim[(r.range(0.0, rim.len() as f64) as usize).min(rim.len() - 1)];
    let mut list = if all { rim.clone() } else { vec![one] };
    if !all {
        let mut k = 0;
        while k < list.len() {
            let e = &s.edges[list[k]];
            for &x in &rim {
                let o = &s.edges[x];
                let smooth = |t: f64, v: usize| {
                    let u = if o.v0 == v { o.t0 } else if o.v1 == v { o.t1 } else { return false };
                    e.curve.derivative(t).normalized().cross(o.curve.derivative(u).normalized()).norm() < 1e-6
                };
                if !list.contains(&x) && (smooth(e.t0, e.v0) || smooth(e.t1, e.v1)) {
                    list.push(x);
                }
            }
            k += 1;
        }
    }
    let d = size(r, 0.1, 5.0);
    let out = match extend_sheet(&s, &list, d) {
        Ok(b) => b,
        Err(e) => return Found::Refused(format!("extend {what}: {e}")),
    };
    if let Some(why) = checked(&out) {
        return Found::Wrong(format!("{what} extended by {d}: {why}"));
    }
    if area(&out) <= area(&s) {
        return Found::Wrong(format!("{what} extended by {d} is no bigger"));
    }
    if all && what != "dome" {
        let around: f64 = rim.iter().map(|e| length(&s.edges[*e])).sum();
        let corners = if matches!(what, "tube" | "cone" | "flat with a hole") { 0.0 } else { 4.0 };
        let want = area(&s) + around * d + corners * d * d;
        if (area(&out) - want).abs() > CLOSE * want {
            return Found::Wrong(format!("{what} extended all round by {d} is {} and should be {want}", area(&out)));
        }
    }
    // The edges that weren't there before, back in by the same.
    let moved: Vec<usize> = out
        .boundary_edges()
        .into_iter()
        .filter(|e| {
            let o = &out.edges[*e];
            let points: Vec<Vec3> = [0.01, 0.5, 0.99].iter().map(|x| o.curve.eval(o.t0 + (o.t1 - o.t0) * x)).collect();
            // One beside it that only got longer starts on the sheet.
            points.iter().all(|p| (0..s.faces.len()).all(|f| !on_face(&s, f, *p)))
        })
        .collect();
    // Only where nothing else is left sticking out: a rim, or every edge.
    let whole_rim = all || out.boundary_edges().len() == s.boundary_edges().len();
    if !whole_rim || moved.is_empty() {
        return Found::Right;
    }
    let moved = if all { out.boundary_edges() } else { moved };
    match extend_sheet(&out, &moved, -d) {
        Ok(back) => same_sheet(&s, &back, &format!("{what}, {} of {} edges out {d} and back", list.len(), rim.len())).map_or(Found::Right, Found::Wrong),
        Err(e) => Found::Refused(format!("pull back {what}: {e}")),
    }
}

fn length(e: &Edge) -> f64 {
    match &e.curve {
        Curve::Line { .. } => e.t1 - e.t0,
        Curve::Circle { radius, .. } => (e.t1 - e.t0) * radius,
        Curve::Spline(c) => c.length(e.t0, e.t1),
        c => (0..1000).map(|i| c.eval(e.t0 + (e.t1 - e.t0) * i as f64 / 1000.0).dist(c.eval(e.t0 + (e.t1 - e.t0) * (i + 1) as f64 / 1000.0))).sum(),
    }
}

/// Whether a point is on a face, closely enough to tell an edge on the sheet from one off it.
fn on_face(s: &Body, f: usize, p: Vec3) -> bool {
    let index = coreshape::boolean::classify::Index::new(s);
    index.locate_on_face(f, p, 1e-6) != coreshape::boolean::classify::FaceLoc::Outside
}

fn offset_and_back(r: &mut Rng) -> Found {
    let (s, what) = match sheet(r) {
        Ok(x) => x,
        Err(e) => return Found::Wrong(format!("couldn't make a sheet: {e}")),
    };
    let d = size(r, 0.05, 1.5) * if r.range(0.0, 1.0) < 0.5 { 1.0 } else { -1.0 };
    let out = match offset_sheet(&s, d) {
        Ok(b) => b,
        Err(e) => return Found::Refused(format!("offset {what}: {e}")),
    };
    if let Some(why) = checked(&out) {
        return Found::Wrong(format!("{what} offset by {d}: {why}"));
    }
    match offset_sheet(&out, -d) {
        Ok(back) => same_sheet(&s, &back, &format!("{what} offset by {d} and back")).map_or(Found::Right, Found::Wrong),
        Err(e) => Found::Refused(format!("offset back {what}: {e}")),
    }
}

fn trimmed_by_each_other(r: &mut Rng) -> Found {
    // Each has to reach right across the other: a closed band and a plate it goes right through, or two bands of one width along
    // each other whose ends are clear of the other.
    let f = place(r);
    let s = size(r, 4.0, 10.0);
    let path = |a: Vec2, b: Vec2, bend: f64| -> Wire {
        let (way, side) = ((b - a) * (1.0 / 3.0), (b - a).right() * bend);
        let points: Vec<Vec3> = [a, a + way + side, a + way * 2.0 - side, b].iter().map(|p| v3(p.x, p.y, 0.0)).collect();
        if bend == 0.0 {
            return Wire { segs: vec![line(a, b, 0)] };
        }
        Wire { segs: vec![Seg { geom: SegGeom::Spline(std::sync::Arc::new(Spline::through(&points).unwrap())), id: 0 }] }
    };
    let bend = |r: &mut Rng| if r.range(0.0, 1.0) < 0.5 { 0.0 } else { r.range(-0.15, 0.15) };
    let made = match r.range(0.0, 4.0) as u32 {
        0 => {
            let lean = Frame::new(v3(0.0, 0.0, s), if aligned() { Vec3::Z } else { v3(r.range(-0.5, 0.5), r.range(-0.5, 0.5), 1.0) }, Vec3::X);
            (extrude_open(&Wire::circle(v2(0.0, 0.0), s), &f, 2.0 * s, 1), fill(&Profile::new(Wire::rect(-40.0, -40.0, 80.0, 80.0)), &f.compose(&lean), 2), "tube", "plate")
        }
        1 => {
            let lean = Frame::new(v3(0.0, 0.0, 0.6 * s), v3(r.range(-0.2, 0.2), r.range(-0.2, 0.2), 1.0), Vec3::X);
            (revolve_open(&arc(s, 0.0, PI / 2.0), &f, TAU, 1), fill(&Profile::new(Wire::circle(v2(0.0, 0.0), 40.0)), &f.compose(&lean), 2), "dome", "disc")
        }
        _ => {
            let (a, b) = (r.range(-0.4, 0.4), r.range(1.2, 2.0));
            let at = |t: f64| v2(t.cos(), t.sin()) * s;
            let (p, q) = (path(at(a + PI), at(a), bend(r)), path(at(b + PI), at(b), bend(r)));
            (extrude_open(&p, &f, s, 1), extrude_open(&q, &f, s, 2), "band", "band")
        }
    };
    let (a, b, x, y) = match made {
        (Ok(a), Ok(b), x, y) => (a, b, x, y),
        (Err(e), ..) | (_, Err(e), ..) => return Found::Wrong(format!("couldn't make a sheet: {e}")),
    };
    let mut total = 0.0;
    for front in [[true, true], [true, false], [false, true], [false, false]] {
        match mutual_trim(&a, &b, front) {
            Ok(m) => {
                if let Some(why) = checked(&m) {
                    return Found::Wrong(format!("{x} and {y} by each other {front:?}: {why}"));
                }
                total += area(&m);
            }
            Err(e) => return Found::Refused(format!("mutual trim: {e}")),
        }
    }
    let want = 2.0 * (area(&a) + area(&b));
    if (total - want).abs() > CLOSE * want {
        return Found::Wrong(format!("{x} and {y} by each other: the four come to {total} of {want}"));
    }
    Found::Right
}

/// Two sheets on one surface, one of them moved along it.
fn lying_on_each_other(r: &mut Rng) -> Found {
    let f = place(r);
    let s = size(r, 4.0, 10.0);
    let slide = Frame::new(v3(0.0, 0.0, size(r, -3.0, 3.0)), Vec3::Z, v3(1.0, r.range(-0.5, 0.5), 0.0));
    let kind = r.range(0.0, 3.0) as u32;
    let make = |g: &Frame, k: f64, id: u32| -> Result<Body> {
        match kind {
            0 => fill(&Profile::new(Wire::rect(0.0, 0.0, s * k, s)), g, id),
            1 => extrude_open(&arc(s, 0.0, 1.0 + k), g, s, id),
            _ => fill(&Profile::new(Wire::circle(v2(0.0, 0.0), s * k)), g, id),
        }
    };
    let shift = if kind == 1 { slide } else { Frame::new(v3(size(r, 0.0, 4.0), size(r, 0.0, 4.0), 0.0), Vec3::Z, slide.x) };
    let (a, b) = match (make(&f, 1.0, 1), make(&f.compose(&shift), 0.7, 2)) {
        (Ok(a), Ok(b)) => (a, if r.range(0.0, 1.0) < 0.5 { b } else { turned_over(&b) }),
        (Err(e), _) | (_, Err(e)) => return Found::Wrong(format!("couldn't make a sheet: {e}")),
    };
    let both = match overlap_of_sheets(&a, &b) {
        Ok(x) => x,
        Err(e) => return Found::Refused(format!("intersect: {e}")),
    };
    let (less, union) = match (subtract_sheet(&a, &b), unite_sheets(&a, &b)) {
        (Ok(x), Ok(y)) => (x, y),
        (Err(e), _) | (_, Err(e)) => return Found::Refused(format!("subtract or union: {e}")),
    };
    for (what, x) in [("intersection", &both), ("difference", &less), ("union", &union)] {
        if let Some(why) = checked(x) {
            return Found::Wrong(format!("{what}: {why}"));
        }
    }
    let area = |b: &Body| if b.faces.is_empty() { 0.0 } else { mass_properties(b).area };
    let (i, l, u, x, y) = (area(&both), area(&less), area(&union), area(&a), area(&b));
    if (i + l - x).abs() > CLOSE * x || (u - (x + y - i)).abs() > CLOSE * u {
        return Found::Wrong(format!("areas {x} and {y}: shared {i}, less {l}, together {u}"));
    }
    if i == 0.0 { Found::Skipped } else { Found::Right }
}

fn blended_and_deleted(r: &mut Rng) -> Found {
    let f = place(r);
    let s = size(r, 4.0, 10.0);
    let a = r.range(0.6, 2.6) * if r.range(0.0, 1.0) < 0.5 { 1.0 } else { -1.0 };
    let path = Wire { segs: vec![line(v2(-s, 0.0), v2(0.0, 0.0), 0), line(v2(0.0, 0.0), v2(s * a.cos(), s * a.sin()), 1)] };
    let sheet = match extrude_open(&path, &f, s, 1) {
        Ok(b) => b,
        Err(e) => return Found::Wrong(format!("couldn't make a sheet: {e}")),
    };
    let uses = sheet.edge_uses();
    let fold: Vec<usize> = (0..sheet.edges.len()).filter(|e| uses[*e].len() == 2).collect();
    // How far back along each face it starts.
    let back = s * r.range(0.1, 0.6);
    let radius = back / (a.abs() / 2.0).tan();
    let options = BlendOptions { propagate: true };
    let round = r.range(0.0, 1.0) < 0.5;
    let made = if round { fillet_sheet(&sheet, &fold, radius, options, 9) } else { chamfer_sheet(&sheet, &fold, back, options, 9) };
    let made = match made {
        Ok(b) => b,
        Err(e) => return Found::Refused(format!("{}: {e}", if round { "fillet" } else { "chamfer" })),
    };
    let across = if round { radius * a.abs() } else { 2.0 * back * (a.abs() / 2.0).cos() };
    let want = (2.0 * (s - back) + across) * s;
    if let Some(why) = checked(&made) {
        return Found::Wrong(format!("blended: {why}"));
    }
    if (area(&made) - want).abs() > 1e-6 * want {
        return Found::Wrong(format!("a fold of {a} {} is {} and should be {want}", if round { "rounded" } else { "cut off" }, area(&made)));
    }
    let Some(blend) = made.faces.iter().position(|f| f.tag.feature == 9) else { return Found::Wrong("no blend face".into()) };
    match delete_sheet_faces(&made, &[blend]) {
        Ok(healed) => same_sheet(&sheet, &healed, "blended and deleted").map_or(Found::Right, Found::Wrong),
        Err(e) => Found::Refused(format!("delete: {e}")),
    }
}

/// Runs one of those over the seeds, and says how it went. Gives how many were wrong.
fn all_of(name: &str, seeds: u64, run: fn(&mut Rng) -> Found) -> usize {
    let start = Instant::now();
    let (mut right, mut skipped, mut wrong) = (0, 0, 0);
    let mut refusals: BTreeMap<String, (usize, u64)> = BTreeMap::new();
    for seed in 0..seeds {
        let mut r = Rng::new(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x2545_F491);
        match run(&mut r) {
            Found::Right => right += 1,
            Found::Skipped => skipped += 1,
            Found::Refused(why) => {
                let short: String = why.chars().filter(|c| !c.is_ascii_digit() && *c != '-').take(150).collect();
                refusals.entry(short).or_insert((0, seed)).0 += 1;
            }
            Found::Wrong(why) => {
                println!("{name} seed {seed}: WRONG: {why}");
                wrong += 1;
            }
        }
    }
    let refused: usize = refusals.values().map(|v| v.0).sum();
    println!("{name}: {seeds} seeds: {right} right, {skipped} with nothing to do, {refused} refused, {wrong} wrong. {:.1} s", start.elapsed().as_secs_f64());
    for (why, (n, seed)) in refusals {
        println!("{n:6} x {why} (first seed {seed})");
    }
    wrong
}

fn main() {
    let seeds: u64 = std::env::args().nth(1).and_then(|a| a.parse().ok()).unwrap_or(500);
    // A second argument runs just one of these.
    let only = std::env::args().nth(2);
    let wanted = |name: &str| only.as_deref().is_none_or(|o| o == name);
    let mut edits_wrong = 0;
    let edits: [(&str, fn(&mut Rng) -> Found); 5] =
        [("extend", extended_and_back), ("offset", offset_and_back), ("mutual", trimmed_by_each_other), ("overlap", lying_on_each_other), ("blend", blended_and_deleted)];
    for (name, run) in edits {
        if wanted(name) {
            edits_wrong += all_of(name, seeds, run);
        }
    }
    if !wanted("cut") {
        std::process::exit(if edits_wrong > 0 { 1 } else { 0 });
    }
    let start = Instant::now();
    let (mut right, mut wrong, mut untouched) = (0, 0, 0);
    let mut refusals: BTreeMap<String, (usize, u64)> = BTreeMap::new();
    let (mut sewn, mut sew_refused, mut sew_wrong) = (0, 0, 0);
    let mut refuse = |why: String, seed: u64| {
        let short: String = why.chars().filter(|c| !c.is_ascii_digit()).take(58).collect();
        let e = refusals.entry(short).or_insert((0, seed));
        e.0 += 1;
    };
    for seed in 0..seeds {
        let mut r = Rng::new(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ 0x51ED_270B);
        let (s, what) = match sheet(&mut r) {
            Ok(x) => x,
            Err(e) => {
                println!("seed {seed}: couldn't make a sheet: {e}");
                wrong += 1;
                continue;
            }
        };
        if let Some(why) = checked(&s) {
            println!("seed {seed}: WRONG: {what} on its own: {why}");
            wrong += 1;
            continue;
        }
        // One seed in four is a plane.
        let by_plane = r.range(0.0, 4.0) < 1.0;
        let (outside, inside, tool) = if by_plane {
            let f = place(&mut r);
            let (p, n) = (f.origin, f.z);
            (trim_sheet_by_plane(&s, p, n, Keep::Outside), trim_sheet_by_plane(&s, p, n, Keep::Inside), "plane")
        } else {
            let (c, name) = match cutter(&mut r) {
                Ok(x) => x,
                Err(e) => {
                    println!("seed {seed}: couldn't make a cutter: {e}");
                    wrong += 1;
                    continue;
                }
            };
            (trim_sheet(&s, &c, Keep::Outside), trim_sheet(&s, &c, Keep::Inside), name)
        };
        let (outside, inside) = match (outside, inside) {
            (Ok(a), Ok(b)) => (a, b),
            (Err(e), _) | (_, Err(e)) => {
                refuse(e.to_string(), seed);
                continue;
            }
        };
        if let Some(why) = checked(&outside).or_else(|| checked(&inside)) {
            println!("seed {seed}: WRONG: {what} by a {tool}: {why}");
            wrong += 1;
            continue;
        }
        let whole = area(&s);
        let total = area(&outside) + area(&inside);
        if (total - whole).abs() > 1e-5 * whole {
            println!("seed {seed}: WRONG: {what} by a {tool}: the parts come to {total} of {whole}");
            wrong += 1;
            continue;
        }
        if outside.faces.is_empty() || inside.faces.is_empty() {
            untouched += 1;
            right += 1;
            continue;
        }
        right += 1;
        match sew(&[&outside, &inside], 1e-6) {
            Ok(back) => {
                if (area(&back) - whole).abs() > 1e-5 * whole {
                    println!("seed {seed}: WRONG: {what} by a {tool}: sewn back it's {} of {whole}", area(&back));
                    sew_wrong += 1;
                } else if let Err(why) = validate(&back) {
                    println!("seed {seed}: WRONG: {what} by a {tool}: sewn back it's invalid: {}", why.join("; "));
                    sew_wrong += 1;
                } else {
                    sewn += 1;
                }
            }
            Err(e) => {
                sew_refused += 1;
                if sew_refused <= 5 {
                    println!("seed {seed}: sew refused: {what} by a {tool}: {e}");
                }
            }
        }
    }
    let refused: usize = refusals.values().map(|v| v.0).sum();
    println!("{seeds} seeds: {right} right ({untouched} not reached), {refused} refused, {wrong} wrong. Sewn back: {sewn} right, {sew_refused} refused, {sew_wrong} wrong. {:.1} s", start.elapsed().as_secs_f64());
    for (why, (n, seed)) in refusals {
        println!("{n:6} x {why} (first seed {seed})");
    }
    std::process::exit(if wrong + sew_wrong + edits_wrong > 0 { 1 } else { 0 });
}
