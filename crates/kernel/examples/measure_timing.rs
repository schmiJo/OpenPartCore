//! Times measuring each distinct solid of a STEP file: its exact volume, its check and its display mesh, slowest first.
//!
//! cargo run --release -p coreshape --example measure_timing -- <file.step> [how many to list] [only the slowest: --one]

use coreshape::*;
use std::time::Instant;

fn main() {
    let path = std::env::args().nth(1).expect("a STEP file");
    let list: usize = std::env::args().nth(2).and_then(|a| a.parse().ok()).unwrap_or(8);
    let one = std::env::args().any(|a| a == "--one");
    let text = String::from_utf8_lossy(&std::fs::read(&path).unwrap()).into_owned();
    let read = coreshape::import::step::read_step_each(&text, 1).unwrap();
    let mut distinct: Vec<std::sync::Arc<Body>> = Vec::new();
    for b in read.parts.iter().flatten() {
        if !distinct.iter().any(|d| std::sync::Arc::ptr_eq(d, b)) {
            distinct.push(b.clone());
        }
    }
    println!("{} distinct solids", distinct.len());
    // Just one, by its number in this list.
    if let Some(k) = std::env::args().find_map(|a| a.strip_prefix("--solid=").and_then(|n| n.parse::<usize>().ok())) {
        let t = Instant::now();
        let v = mass_properties(&distinct[k]).volume;
        println!("solid {k}: volume {v} in {:.2} s", t.elapsed().as_secs_f64());
        let t = Instant::now();
        let m = tessellate(&distinct[k], &TessParams::for_size(distinct[k].aabb().diagonal())).map(|m| m.triangles.len());
        println!("solid {k}: mesh {m:?} in {:.2} s", t.elapsed().as_secs_f64());
        return;
    }
    // Bounds from points that reach as far as a mesh, against the mesh's own: the time each takes, and how far apart they are.
    if std::env::args().any(|a| a == "--bounds") {
        let (mut by_mesh, mut by_reach, mut worst) = (0.0, 0.0, (0.0f64, 0usize));
        let mut kept: Vec<(Vec<Vec3>, Vec<Vec3>)> = Vec::new();
        for (k, b) in distinct.iter().enumerate() {
            let params = TessParams::for_size(b.aabb().diagonal());
            let t = Instant::now();
            let mesh = tessellate(b, &params).map(|m| m.positions);
            by_mesh += t.elapsed().as_secs_f64();
            let t = Instant::now();
            let reach = reach_points(b, &params);
            by_reach += t.elapsed().as_secs_f64();
            let Ok(mesh) = mesh else {
                kept.push((Vec::new(), Vec::new()));
                continue;
            };
            kept.push((mesh.clone(), reach.clone()));
            let bounds = |list: &[Vec3]| list.iter().fold(Aabb::EMPTY, |mut a, p| { a.add(*p); a });
            let (m, r) = (bounds(&mesh), bounds(&reach));
            // How far the reach points fall short of the mesh, the one way that could make bounds too small.
            let (lo, hi) = (r.min - m.min, m.max - r.max);
            let apart = [lo.x, lo.y, lo.z, hi.x, hi.y, hi.z].iter().fold(0.0f64, |a, &x| a.max(x)) / b.aabb().diagonal();
            if apart > worst.0 {
                worst = (apart, k);
            }
        }
        println!("bounds by mesh {by_mesh:.1} s, by reach_points {by_reach:.1} s; most the reach falls short of the mesh, for its size: {:.2e}, solid {}", worst.0, worst.1);
        // Each copy where the file puts it, as a summary bounds it: by its part's points, moved.
        let mut short = (0.0f64, 0usize, 0usize);
        for (n, (_, part, at)) in read.uses().iter().enumerate() {
            let Some(k) = distinct.iter().position(|d| std::sync::Arc::ptr_eq(d, part)) else { continue };
            let (mesh, reach) = &kept[k];
            if mesh.is_empty() {
                continue;
            }
            let moved = |list: &[Vec3]| list.iter().fold(Aabb::EMPTY, |mut a, p| { a.add(at.to_world(*p)); a });
            let (m, r) = (moved(mesh), moved(reach));
            let (lo, hi) = (r.min - m.min, m.max - r.max);
            let gap = [lo.x, lo.y, lo.z, hi.x, hi.y, hi.z].iter().fold(0.0f64, |a, &x| a.max(x)) / part.aabb().diagonal();
            if gap > short.0 {
                short = (gap, n, k);
            }
        }
        println!("{} copies: most the reach falls short of the mesh, for its part's size: {:.2e}, copy {} of solid {}", read.uses().len(), short.0, short.1, short.2);
        // Where reach_points spends it: the edges' polylines, by kind of curve.
        let mut by_kind: std::collections::BTreeMap<String, (usize, f64)> = Default::default();
        for b in &distinct {
            let params = TessParams::for_size(b.aabb().diagonal());
            let gap = coreshape::tess::min_sample_gap(b.aabb().diagonal());
            for e in &b.edges {
                let kind = format!("{:?}", e.curve).split(|c: char| !c.is_alphanumeric()).next().unwrap_or("").to_string();
                let t = Instant::now();
                let _ = coreshape::tess::edge_polyline(e, &b.vertices, &params, 1, false, gap);
                let entry = by_kind.entry(kind).or_default();
                entry.0 += 1;
                entry.1 += t.elapsed().as_secs_f64();
            }
        }
        for (kind, (n, t)) in by_kind {
            println!("  polylines of {n} {kind} edges: {t:.2} s");
        }
        return;
    }
    let mut times: Vec<(usize, f64, f64, f64)> = Vec::new();
    for (k, b) in distinct.iter().enumerate() {
        let t = Instant::now();
        let v = mass_properties(b).volume;
        let volume = t.elapsed().as_secs_f64();
        let t = Instant::now();
        let _ = validate(b);
        let check = t.elapsed().as_secs_f64();
        let t = Instant::now();
        let _ = tessellate(b, &TessParams::for_size(b.aabb().diagonal()));
        let mesh = t.elapsed().as_secs_f64();
        let _ = v;
        times.push((k, volume, check, mesh));
    }
    times.sort_by(|a, b| (b.1 + b.2 + b.3).total_cmp(&(a.1 + a.2 + a.3)));
    let total: f64 = times.iter().map(|t| t.1 + t.2 + t.3).sum();
    let sum = |f: fn(&(usize, f64, f64, f64)) -> f64| times.iter().map(f).sum::<f64>();
    println!("all: {total:.1} s: volumes {:.1} s, checks {:.1} s, meshes {:.1} s", sum(|t| t.1), sum(|t| t.2), sum(|t| t.3));
    for (k, volume, check, mesh) in times.iter().take(list) {
        let b = &distinct[*k];
        let free = b.faces.iter().filter(|f| matches!(f.surface, Surface::Free { .. })).count();
        let sampled = b.edges.iter().filter(|e| matches!(e.curve, Curve::Sampled(_))).count();
        println!("solid {k}: {} faces ({free} free-form), {} edges ({sampled} traced): volume {volume:.2} s, check {check:.2} s, mesh {mesh:.2} s", b.faces.len(), b.edges.len());
    }
    if one {
        let b = &distinct[times[0].0];
        let t = Instant::now();
        for _ in 0..3 {
            mass_properties(b);
        }
        println!("the slowest's volume three times: {:.2} s", t.elapsed().as_secs_f64());
    }
}
