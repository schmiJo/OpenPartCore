//! Random sweeps along random paths, against Pappus: a profile whose middle is on the path sweeps its area times the path's
//! length times the cosine of its slant, however the path runs or the profile twists, and one that keeps its orientation its
//! area times the height gone. Beside a curve a corner's mitre has no such formula, so there two halves of a profile have to
//! add up to the whole. Now and then a box goes through it, and the four volumes have to add up. A refusal gets counted.
//!
//! `cargo run --release --example fuzz_sweeps -- <count> [seed to start from]`, or `-- one <seed>`.

use coreshape::boolean::{intersect, subtract};
use coreshape::*;
use std::sync::Arc;

enum Outcome {
    Right(&'static str),
    Refused(String),
    Wrong(String),
}

/// A profile with its middle on the origin, and its area.
fn profile(rng: &mut Rng, size: f64) -> Profile {
    let p = match rng.int(0, 3) {
        0 => Profile::new(Wire::circle(v2(0.0, 0.0), size)),
        1 => Profile::new(Wire::rect_centered(size * 1.6, size * rng.range(0.5, 1.6))),
        2 => Profile::new(Wire::rounded_rect(size * 1.7, size, size * 0.2)),
        _ => {
            // Even about the origin, so its middle is there.
            let (a, b) = (rng.range(0.0, 0.2), rng.range(0.0, TAU));
            let at = |i: usize| {
                let t = TAU * i as f64 / 10.0;
                let r = size * (0.8 + a * (2.0 * t + b).cos());
                v3(r * t.cos(), r * t.sin(), 0.0)
            };
            let half: Vec<Vec3> = (0..=5).map(at).collect();
            let s = Spline::through(&half).unwrap();
            let other = s.mapped(|p| -p);
            Profile::new(PathBuilder::new(v2(half[0].x, half[0].y)).spline_to(s).spline_to(other).close())
        }
    };
    if rng.f64() < 0.3 {
        p.with_hole(Wire::circle(v2(0.0, 0.0), size * 0.2))
    } else {
        p
    }
}

fn length(p: &PathPiece) -> f64 {
    match p {
        PathPiece::Line { from, to } => from.dist(*to),
        PathPiece::Arc { center, from, angle, .. } => center.dist(*from) * angle,
        PathPiece::Spline(s) => {
            let (a, b) = s.domain();
            s.length(a, b)
        }
    }
}

fn heading(p: &PathPiece) -> Vec3 {
    match p {
        PathPiece::Line { from, to } => (*to - *from).normalized(),
        PathPiece::Arc { center, axis, from, .. } => axis.cross(*from - *center).normalized(),
        PathPiece::Spline(s) => s.derivative(s.domain().0).normalized(),
    }
}

fn case(seed: u64) -> Outcome {
    let mut rng = Rng::new(seed);
    let size = rng.range(0.4, 1.6);
    let lap = rng.f64() < 0.2;
    let kind = if lap { 3 } else { rng.int(0, 2) };
    let mut near_curve = false;
    let start = v3(rng.range(-20.0, 20.0), rng.range(-20.0, 20.0), rng.range(-20.0, 20.0));
    let path: Vec<PathPiece> = match kind {
        // Straight pieces every which way.
        0 => {
            let mut p = vec![start];
            let mut d = rng.unit_vector();
            for _ in 0..rng.int(1, 5) {
                p.push(p[p.len() - 1] + d * rng.range(6.0, 20.0));
                d = (d + rng.unit_vector() * rng.range(0.1, 1.2)).normalized();
            }
            p.windows(2).map(|w| PathPiece::Line { from: w[0], to: w[1] }).collect()
        }
        // One spline through space.
        1 => {
            let mut p = vec![start];
            let mut d = rng.unit_vector();
            for _ in 0..rng.int(1, 5) {
                p.push(p[p.len() - 1] + d * rng.range(6.0, 20.0));
                d = (d + rng.unit_vector() * rng.range(0.1, 0.9)).normalized();
            }
            vec![PathPiece::Spline(Arc::new(Spline::through(&p).unwrap()))]
        }
        // Flat, of arcs, lines and splines with corners between.
        2 => {
            near_curve = true;
            let f = Frame::from_z(start, rng.unit_vector());
            let (mut at, mut angle) = (v2(0.0, 0.0), 0.0f64);
            let mut out = Vec::new();
            for _ in 0..rng.int(2, 4) {
                let d = v2(angle.cos(), angle.sin());
                let reach = rng.range(7.0, 16.0);
                let side = if rng.f64() < 0.5 { 1.0 } else { -1.0 };
                match rng.int(0, 2) {
                    0 => {
                        let to = at + d * reach;
                        out.push(PathPiece::Line { from: f.point(at.x, at.y, 0.0), to: f.point(to.x, to.y, 0.0) });
                        at = to;
                    }
                    1 => {
                        let (r, turn) = (rng.range(6.0, 15.0), rng.range(0.4, 2.2));
                        let c = at + v2(-d.y, d.x) * (side * r);
                        out.push(PathPiece::Arc { center: f.point(c.x, c.y, 0.0), axis: f.z * side, from: f.point(at.x, at.y, 0.0), angle: turn });
                        let (s, k) = (side * turn).sin_cos();
                        let from = at - c;
                        at = c + v2(from.x * k - from.y * s, from.x * s + from.y * k);
                        angle += side * turn;
                    }
                    _ => {
                        let turn = side * rng.range(0.2, 1.2);
                        let e = v2((angle + turn).cos(), (angle + turn).sin());
                        let mid = at + d * (reach * 0.5);
                        let to = mid + e * (reach * 0.5);
                        let p = [at, at + d * (reach * 0.33), to - e * (reach * 0.33), to].map(|q| f.point(q.x, q.y, 0.0));
                        out.push(PathPiece::Spline(Arc::new(Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], p.to_vec(), vec![1.0; 4]).unwrap())));
                        at = to;
                        angle += turn;
                    }
                }
                angle += if rng.f64() < 0.3 { 0.0 } else { rng.range(-1.3, 1.3) };
            }
            out
        }
        // A lap of a closed spline.
        _ => {
            let n = 14;
            let (a, b, c, e) = (rng.range(12.0, 25.0), rng.range(12.0, 25.0), rng.range(0.0, 6.0), rng.range(0.0, TAU));
            let points: Vec<Vec3> = (0..=3 * n).map(|i| TAU * (i % n) as f64 / n as f64).map(|t| start + v3(a * t.cos(), b * t.sin(), c * (2.0 * t + e).sin())).collect();
            let three = Spline::through(&points).unwrap();
            let (t0, t1) = three.domain();
            let third = (t1 - t0) / 3.0;
            vec![PathPiece::Spline(Arc::new(three.sub(t0 + third, t0 + 2.0 * third).unwrap()))]
        }
    };
    let t = heading(&path[0]);
    let p = profile(&mut rng, size);
    let total: f64 = path.iter().map(length).sum();
    let what = if near_curve { 0 } else { rng.int(0, 4) };
    let first = match &path[0] {
        PathPiece::Spline(s) => s.start(),
        PathPiece::Line { from, .. } | PathPiece::Arc { from, .. } => *from,
    };
    let square = Frame::from_z(first, t);
    let (frame, options, expected, name) = match what {
        1 if !lap => {
            let z = (t + t.any_perpendicular() * rng.range(-0.6, 0.6)).normalized();
            (Frame::from_z(first, z), SweepOptions::default(), p.area() * total * z.dot(t), "slanted")
        }
        2 if !lap => {
            let last = match path.last().unwrap() {
                PathPiece::Spline(s) => s.end(),
                PathPiece::Line { to, .. } => *to,
                PathPiece::Arc { .. } => first,
            };
            (square, SweepOptions { keep_orientation: true, ..Default::default() }, p.area() * (last - first).dot(t), "kept")
        }
        3 if lap || kind == 1 => {
            let twist = if lap { TAU * rng.int(-2, 2) as f64 } else { rng.range(-9.0, 9.0) };
            (square, SweepOptions { twist, ..Default::default() }, p.area() * total, "twisted")
        }
        _ => (square, SweepOptions::default(), p.area() * total, if lap { "closed" } else { "plain" }),
    };
    let body = match sweep_path(&p, &frame, &path, &options, 1) {
        Ok(b) => b,
        Err(e @ (Error::InvalidInput(_) | Error::InvalidProfile(_))) => {
            // Said on purpose. An invalid body or worse falls through.
            let e = e.to_string();
            return Outcome::Refused(e.split(" at (").next().unwrap().split(" near (").next().unwrap().split(" from (").next().unwrap().to_string());
        }
        Err(e) => return Outcome::Refused(format!("NOT BY NAME: {e}").chars().take(200).collect()),
    };
    if let Err(e) = validate(&body) {
        return Outcome::Wrong(format!("invalid: {e:?}"));
    }
    let props = mass_properties(&body);
    let got = props.volume;
    // The fit, over all its faces, and rounding.
    let slack = |b: &MassProps| 1.2e-7 * b.area + 1e-9 * b.volume.abs();
    let mut name = name;
    if near_curve {
        name = "flat, with corners by curves";
        // In two halves, split along a line of the profile's plane.
        let w = size;
        let whole = Profile::new(Wire::rect(-w, -w / 2.0, 2.0 * w, w));
        let cut = rng.range(-0.5, 0.5) * w;
        let parts = [Profile::new(Wire::rect(-w, -w / 2.0, w + cut, w)), Profile::new(Wire::rect(cut, -w / 2.0, w - cut, w))];
        let of = |p: &Profile| sweep_path(p, &frame, &path, &options, 1);
        if let (Ok(a), Ok(b), Ok(c)) = (of(&whole), of(&parts[0]), of(&parts[1])) {
            let (a, b, c) = (mass_properties(&a), mass_properties(&b), mass_properties(&c));
            let off = a.volume - b.volume - c.volume;
            if off.abs() > slack(&a) + slack(&b) + slack(&c) {
                return Outcome::Wrong(format!("halves {} and {} don't make {}", b.volume, c.volume, a.volume));
            }
        }
        // To second order in its width, Pappus still holds.
        if (got - expected).abs() > 0.05 * expected {
            return Outcome::Wrong(format!("{got} is nowhere near {expected}"));
        }
    } else if (got - expected).abs() > slack(&props) {
        return Outcome::Wrong(format!("{name}: {got} isn't {expected}, off by {:.2e} of {:.2e} allowed", got - expected, slack(&props)));
    }
    let mesh = match tessellate(&body, &TessParams::for_size(body.aabb().diagonal())) {
        Ok(m) => m,
        Err(e) => return Outcome::Wrong(format!("no mesh: {e}")),
    };
    if mesh.open_edge_count() != 0 || (mesh.volume() - got).abs() > 0.02 * got {
        return Outcome::Wrong(format!("{} open edges, mesh volume {} for {got}", mesh.open_edge_count(), mesh.volume()));
    }
    if rng.f64() < 0.3 {
        let c = body.vertices[rng.int(0, body.vertices.len() as i64 - 1) as usize];
        let f = Frame::from_z(c + rng.unit_vector() * size, rng.unit_vector());
        let block = box_solid(&f, size * 3.0, size * 3.0, size * 3.0, 2).unwrap();
        match (intersect(&body, &block), subtract(&body, &block)) {
            (Ok(a), Ok(b)) => {
                let (a, b) = (mass_properties(&a), mass_properties(&b));
                if (a.volume + b.volume - got).abs() > 1e-6 * got {
                    return Outcome::Wrong(format!("cut by a box, {} and {} don't make {got}", a.volume, b.volume));
                }
            }
            (a, b) => {
                let why = a.err().or(b.err()).unwrap().to_string();
                return Outcome::Refused(format!("BOOLEAN after a {name} sweep: {}", why.split(" near (").next().unwrap().chars().take(90).collect::<String>()));
            }
        }
    }
    Outcome::Right(name)
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.get(1).map(String::as_str) == Some("one") {
        match case(args[2].parse().unwrap()) {
            Outcome::Right(name) => println!("right: {name}"),
            Outcome::Refused(why) => println!("refused: {why}"),
            Outcome::Wrong(why) => println!("WRONG: {why}"),
        }
        return;
    }
    let count: u64 = args.get(1).and_then(|c| c.parse().ok()).unwrap_or(200);
    let from: u64 = args.get(2).and_then(|c| c.parse().ok()).unwrap_or(0);
    let start = std::time::Instant::now();
    let mut right: std::collections::BTreeMap<&str, usize> = Default::default();
    let mut refused: std::collections::BTreeMap<String, (usize, u64)> = Default::default();
    let mut wrong = 0;
    for seed in from..from + count {
        match case(seed) {
            Outcome::Right(name) => *right.entry(name).or_insert(0) += 1,
            Outcome::Refused(why) => refused.entry(why).or_insert((0, seed)).0 += 1,
            Outcome::Wrong(why) => {
                wrong += 1;
                println!("seed {seed} WRONG: {why}");
            }
        }
    }
    let told: usize = refused.values().map(|r| r.0).sum();
    println!("{} right, {told} refused, {wrong} wrong, {:.1} s", right.values().sum::<usize>(), start.elapsed().as_secs_f64());
    for (name, n) in right {
        println!("   {n} right: {name}");
    }
    for (why, (n, seed)) in refused {
        println!("   {n} x {why} (seed {seed})");
    }
    if wrong > 0 {
        std::process::exit(1);
    }
}
