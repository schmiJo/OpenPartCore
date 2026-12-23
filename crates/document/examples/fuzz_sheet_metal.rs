//! Random sheet metal: plates of any shape with flanges and hems, part-edge spans, reliefs, corners and later features, and
//! blocks turned into sheet metal and ripped. Each has to be refused with a reason, or be a sound solid that comes to the
//! same volume however it's turned, and laid flat, to its own volume and what its bends' neutral lines add.
//! With SHOW set to part of a refusal, prints the cases refused that way.
//! Usage: `cargo run --release -p coreshape-document --example fuzz_sheet_metal [cases] [seed]`.

use coreshape::*;
use coreshape_document::*;
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::panic::{catch_unwind, AssertUnwindSafe};

struct Rng(u64);

impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 33) as f64 / (1u64 << 31) as f64
    }
    fn between(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.unit()
    }
    fn below(&mut self, n: usize) -> usize {
        ((self.unit() * n as f64) as usize).min(n - 1)
    }
    fn chance(&mut self, p: f64) -> bool {
        self.unit() < p
    }
}

/// A refusal without its numbers, so that alike ones count together.
fn kind_of(why: &str) -> String {
    let mut out = String::new();
    for c in why.chars() {
        if c == '-' {
            continue;
        }
        let c = if c.is_ascii_digit() { '#' } else { c };
        if !(c == '#' && out.ends_with(['#', '.'])) && !(c == '.' && out.ends_with('#')) {
            out.push(c);
        }
    }
    out.chars().take(150).collect()
}

fn relief(rng: &mut Rng) -> String {
    match rng.below(4) {
        0 => r#""tear""#.into(),
        1 => r#""obround""#.into(),
        2 => format!(r#"{{"type": "rectangle", "width": {}, "depth": {}}}"#, rng.between(0.5, 5.0), rng.between(0.2, 5.0)),
        _ => format!(r#"{{"type": "obround", "width": {}, "depth": {}}}"#, rng.between(0.5, 3.0), rng.between(1.6, 5.0)),
    }
}

/// The features of one case, on a plate or block turned by `angle`.
fn features(rng: &mut Rng, angle: f64) -> Vec<String> {
    let n = 3 + rng.below(5);
    let square = rng.chance(0.4);
    let mut points: Vec<Vec2> = if square {
        let (w, h) = (rng.between(50.0, 120.0), rng.between(40.0, 90.0));
        vec![v2(0.0, 0.0), v2(w, 0.0), v2(w, h), v2(0.0, h)]
    } else {
        (0..n).map(|i| (2.0 * PI * (i as f64 + rng.between(-0.25, 0.25)) / n as f64, rng.between(50.0, 100.0))).map(|(a, r)| v2(a.cos(), a.sin()) * r).collect()
    };
    let n = points.len();
    if !square && n > 4 && rng.chance(0.4) {
        let k = rng.below(n);
        points[k] = points[k] * rng.between(0.3, 0.7);
    }
    let turned: Vec<Vec2> = points.iter().map(|p| v2(p.x * angle.cos() - p.y * angle.sin(), p.x * angle.sin() + p.y * angle.cos())).collect();
    let list: Vec<String> = turned.iter().map(|p| format!("[{}, {}]", p.x, p.y)).collect();
    let mut out = vec![format!(r#"{{"type": "sketch", "regions": [{{"outer": {{"type": "polygon", "points": [{}]}}}}]}}"#, list.join(", "))];
    let (t, r, gap) = (rng.between(0.5, 3.0), rng.between(0.4, 5.0), rng.between(0.05, 0.6));
    let sizes = format!(r#""thickness": {t}, "bend_radius": {r}, "minimal_gap": {gap}, "k_factor": {}"#, rng.between(0.2, 0.6));
    let mut order: Vec<usize> = (0..n).collect();
    for i in (1..n).rev() {
        order.swap(i, rng.below(i + 1));
    }
    if rng.chance(0.4) {
        out.push(format!(r#"{{"type": "extrude", "sketch": 1, "length": {}}}"#, rng.between(20.0, 40.0)));
        let kept = &order[..1 + rng.below(n)];
        let faces: Vec<String> = kept.iter().map(|i| format!(r#""f2:side.{i}""#)).collect();
        let edges: Vec<String> = kept.iter().map(|i| format!(r#"{{"between": ["f2:start", "f2:side.{i}"]}}"#)).collect();
        let relief = if rng.chance(0.5) { format!(r#", "relief": {}"#, relief(rng)) } else { String::new() };
        out.push(format!(
            r#"{{"type": "convert", "faces": ["f2:start", {}], "bend_edges": {{"any": [{}]}}, {sizes}, "flip": {}{relief}}}"#,
            faces.join(", "),
            edges.join(", "),
            rng.chance(0.4)
        ));
        return out;
    }
    out.push(format!(r#"{{"type": "sheet_metal", "sketch": 1, {sizes}}}"#));
    let picks = 1 + rng.below(n);
    let first = if rng.chance(0.4) { 1 + rng.below(picks) } else { picks };
    let flip = rng.chance(0.3);
    for part in [&order[..first], &order[first..picks]] {
        if part.is_empty() {
            continue;
        }
        let edges: Vec<String> = part.iter().map(|i| format!(r#"{{"between": ["f2:end", "f2:side.{i}"]}}"#)).collect();
        let mut more = String::new();
        if rng.chance(0.4) {
            more += &match rng.below(3) {
                0 => format!(r#", "span": {{"left": {}, "right": {}}}"#, rng.between(0.0, 20.0), rng.between(0.0, 20.0)),
                1 => format!(r#", "span": {{"width": {}}}"#, rng.between(5.0, 40.0)),
                _ => format!(r#", "span": {{"left": {}}}"#, rng.between(5.0, 20.0)),
            };
            more += &format!(r#", "relief": {}"#, relief(rng));
        }
        if rng.chance(0.4) {
            more += &format!(r#", "corner_relief": {{"type": "{}", "size": {}}}"#, if square && rng.chance(0.5) { "square" } else { "round" }, rng.between(2.0, 12.0));
        }
        let edges = format!(r#""edges": {{"any": [{}]}}, "flip": {flip}"#, edges.join(", "));
        out.push(if rng.chance(0.75) {
            let closed = square && rng.chance(0.6);
            let degrees = if closed || rng.chance(0.3) { 90.0 } else { rng.between(20.0, 150.0) };
            more += if closed { r#", "corner": "closed""# } else { "" };
            format!(r#"{{"type": "flange", {edges}, "length": {}, "degrees": {degrees}{more}}}"#, rng.between(8.0, 30.0))
        } else {
            let gap = if rng.chance(0.3) { 0.0 } else { rng.between(0.2, 3.0) };
            format!(r#"{{"type": "hem", "kind": "straight", {edges}, "length": {}, "gap": {gap}{more}}}"#, rng.between(5.0, 14.0))
        });
    }
    out
}

fn build(list: &[String]) -> (Document, Outcome) {
    let mut doc = Document::new();
    for f in list {
        doc.add(read_op(&json::parse(f).expect("sound JSON"), &[]).expect("a sound feature")).expect("it goes on");
    }
    let o = doc.rebuild(None);
    (doc, o)
}

fn main() {
    let mut args = std::env::args().skip(1).map(|a| a.parse::<u64>().expect("a number"));
    let (cases, seed) = (args.next().unwrap_or(500), args.next().unwrap_or(1));
    let (mut built, mut laid, mut wrong) = (0, 0, 0);
    let mut refused: BTreeMap<String, usize> = BTreeMap::new();
    for case in 0..cases {
        let start = seed.wrapping_mul(1_000_003).wrapping_add(case).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        let list = features(&mut Rng(start), 0.0);
        let turned = features(&mut Rng(start), 0.7);
        let bad = catch_unwind(AssertUnwindSafe(|| -> std::result::Result<(), String> {
            let (doc, o) = build(&list);
            let (_, other) = build(&turned);
            if o.failed.is_some() != other.failed.is_some() {
                return Err(format!("refused one way round only: {:?} {:?}", o.steps, other.steps));
            }
            if let Some(at) = o.failed {
                let StepState::Failed(why) = &o.steps[at].state else { return Err("failed without saying why".into()) };
                if why.contains("internal") {
                    return Err(why.clone());
                }
                if std::env::var("SHOW").is_ok_and(|w| why.contains(&w)) {
                    println!("case {case}: {why}\n  {}", list.join("\n  "));
                }
                *refused.entry(kind_of(why)).or_default() += 1;
                return Ok(());
            }
            let body = o.body.as_ref().ok_or("no body")?;
            validate(body).map_err(|e| format!("{e:?}"))?;
            let v = mass_properties(body).volume;
            let w = mass_properties(other.body.as_ref().ok_or("no body turned")?).volume;
            if (v - w).abs() > 1e-7 * v {
                return Err(format!("{v} one way and {w} turned"));
            }
            built += 1;
            match doc.flat_pattern(&o, None) {
                Ok(flat) => {
                    validate(&flat.body).map_err(|e| format!("flat: {e:?}"))?;
                    let t = flat.thickness;
                    let add: f64 = flat.bends.iter().map(|b| b.a.dist(b.b) * t * t * b.degrees.to_radians() * (b.k_factor - 0.5)).sum();
                    let f = mass_properties(&flat.body).volume;
                    if (f - v - add).abs() > 1e-6 * v {
                        return Err(format!("flat is {f}, and {} was expected", v + add));
                    }
                    laid += 1;
                }
                Err(e) if e.to_string().contains("internal") => return Err(e.to_string()),
                Err(e) => *refused.entry(format!("FLAT {}", kind_of(&e.to_string()))).or_default() += 1,
            }
            Ok(())
        }));
        let why = match bad {
            Ok(Ok(())) => continue,
            Ok(Err(why)) => why,
            Err(_) => "panicked".into(),
        };
        wrong += 1;
        println!("case {case}: {why}\n  {}", list.join("\n  "));
    }
    for (why, n) in &refused {
        println!("{n:6} {why}");
    }
    println!("{cases} cases: {built} built, {laid} of them laid flat, {wrong} wrong");
    std::process::exit(i32::from(wrong > 0));
}
