//! A measurement: how large a built STEP import is as bytes, and how long reading it back takes. See `src/saved.rs`. Prints no
//! names from the file. Each time is this thread's own, then by the clock.
//!
//! cargo run --release --example saved_times -- write <file.step> <out folder>
//! cargo run --release --example saved_times -- read <a file that made>

use coreshape::saved::{body_bits, read, read_meshes, write, write_meshes, Saved, SavedFacts, Use, KINDS};
use coreshape::{mass_properties, reach_points, tessellate, validate, Body, Curve, Surface, TessParams};
use std::collections::HashMap;
use std::sync::Arc;
use std::time::Instant;

/// Seconds this thread has been running, as opposed to waiting for a core.
fn busy() -> f64 {
    let text = std::fs::read_to_string("/proc/thread-self/schedstat").unwrap_or_default();
    text.split_whitespace().next().and_then(|n| n.parse::<f64>().ok()).map_or(0.0, |n| n / 1e9)
}

fn memory(what: &str) -> f64 {
    let text = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    text.lines().find(|l| l.starts_with(what)).and_then(|l| l.split_whitespace().nth(1)).and_then(|n| n.parse::<f64>().ok()).unwrap_or(0.0) / 1024.0
}

fn time<T>(what: &str, f: impl FnOnce() -> T) -> T {
    let (t, b) = (Instant::now(), busy());
    let out = f();
    println!("{what}: {:.3} s, {:.3} s by the clock, holding {:.0} MB, peak {:.0} MB", busy() - b, t.elapsed().as_secs_f64(), memory("VmRSS:"), memory("VmHWM:"));
    out
}

fn facts_of(b: &Body) -> SavedFacts {
    let m = mass_properties(b);
    let r = validate(b).expect("a valid part");
    let counts = [r.vertices, r.edges, r.faces, r.shells].into_iter().chain(r.genus).collect();
    SavedFacts { volume: m.volume, area: m.area, volume_error: m.volume_error, counts, points: reach_points(b, &TessParams::for_size(b.aabb().diagonal())) }
}

/// Bit for bit the same, whole bodies and copies in place.
fn compare(a: &Saved, b: &Saved, all_uses: bool) {
    assert_eq!((a.parts.len(), a.uses.len()), (b.parts.len(), b.uses.len()));
    let mut words = 0;
    for (k, (x, y)) in a.parts.iter().zip(&b.parts).enumerate() {
        let (x, y) = (body_bits(x), body_bits(y));
        words += x.len();
        assert!(x == y, "part {k} differs");
    }
    println!("all {} parts the same, {words} words of 64 bits compared", a.parts.len());
    assert!(a.facts.len() == b.facts.len() && a.facts.iter().zip(&b.facts).all(|(x, y)| {
        let bits = |f: &SavedFacts| -> Vec<u64> { [f.volume, f.area, f.volume_error].into_iter().chain(f.points.iter().flat_map(|p| [p.x, p.y, p.z])).map(f64::to_bits).collect() };
        x.counts == y.counts && bits(x) == bits(y)
    }));
    if all_uses {
        for (x, y) in a.uses.iter().zip(&b.uses) {
            let one = |s: &Saved, u: &Use| Saved { parts: vec![s.parts[u.part].clone()], facts: Vec::new(), uses: vec![Use { part: 0, ..u.clone() }] }.placed(1).remove(0);
            assert!(x.name == y.name && x.index == y.index && body_bits(&one(a, x)) == body_bits(&one(b, y)));
        }
        println!("all {} placed copies the same", a.uses.len());
    }
}

fn main() {
    coreshape::par::set_threads(1);
    let args: Vec<String> = std::env::args().collect();
    match args[1].as_str() {
        "write" => {
            let text = time("reading the text", || String::from_utf8_lossy(&std::fs::read(&args[2]).unwrap()).into_owned());
            let step = time("building the parts from STEP", || coreshape::import::step::read_step_each(&text, 1).unwrap());
            println!("{} parts, {} of them left out", step.parts.len(), step.parts.iter().filter(|p| p.is_err()).count());
            let mut saved = Saved::default();
            let mut place: HashMap<usize, usize> = HashMap::new();
            for (index, part, at) in step.uses() {
                let k = *place.entry(Arc::as_ptr(&part) as usize).or_insert_with(|| {
                    saved.parts.push(part.clone());
                    saved.parts.len() - 1
                });
                saved.uses.push(Use { index: index as u32, part: k, at, name: step.structure.names[step.structure.instances[index].0].clone() });
            }
            println!("{} shapes, {} uses", saved.parts.len(), saved.uses.len());
            let edges = || saved.parts.iter().flat_map(|b| &b.edges);
            let traced: Vec<usize> = edges().filter_map(|e| if let Curve::Sampled(s) = &e.curve { Some(s.points.len()) } else { None }).collect();
            println!("{} edges, {} traced with {} samples, {} splines", edges().count(), traced.len(), traced.iter().sum::<usize>(), edges().filter(|e| matches!(e.curve, Curve::Spline(_))).count());
            let faces = || saved.parts.iter().flat_map(|b| &b.faces);
            println!("{} faces, {} free-form", faces().count(), faces().filter(|f| matches!(f.surface, Surface::Free { .. })).count());
            saved.facts = time("measuring for the summary", || saved.parts.iter().map(|b| facts_of(b)).collect());
            // What came with the file already, compared before anything is read back.
            let placed = time("placing every copy", || saved.placed(1));
            assert!(placed.iter().zip(step.placed(1)).all(|(a, (_, b))| body_bits(a) == body_bits(&b)));
            println!("placed copies the same as the import's own");
            drop(placed);
            for planes in [false, true] {
                let (bytes, spent) = time(if planes { "writing, bytes in planes" } else { "writing" }, || write(&saved, planes));
                println!("{} bytes", bytes.len());
                for (name, n) in KINDS.iter().zip(spent) {
                    println!("  {name}: {n}");
                }
                let back = time("reading", || read(&bytes).expect("what was just written"));
                compare(&saved, &back, planes);
                std::fs::write(format!("{}/{}", args[3], if planes { "planes.bin" } else { "plain.bin" }), &bytes).unwrap();
            }
        }
        "read" => {
            let bytes = std::fs::read(&args[2]).unwrap();
            println!("{} bytes, holding {:.0} MB", bytes.len(), memory("VmRSS:"));
            time("checksum", || std::hint::black_box(coreshape::saved::checksum(&bytes)));
            let saved = time("reading", || read(&bytes).unwrap());
            // Of the reading, what goes on making patches again.
            let mut patches = HashMap::new();
            for s in saved.parts.iter().flat_map(|b| b.faces.iter().map(|f| &f.surface).chain(b.edges.iter().filter_map(|e| if let Curve::Sampled(s) = &e.curve { Some([&s.surfaces.0, &s.surfaces.1]) } else { None }).flatten())) {
                if let Surface::Free { patch, .. } = s {
                    patches.insert(Arc::as_ptr(patch) as usize, patch.clone());
                }
            }
            time(&format!("making its {} patches once more", patches.len()), || {
                for p in patches.values() {
                    let knots = (p.knots().0.to_vec(), p.knots().1.to_vec());
                    std::hint::black_box(coreshape::patch::Patch::new(p.degree(), knots, p.count(), p.points().to_vec(), p.weights().to_vec()).unwrap());
                }
            });
            let placed = time("placing every copy", || saved.placed(1));
            let whole = time("all side by side", || Body::side_by_side(&placed.iter().collect::<Vec<_>>()));
            println!("{} faces", whole.faces.len());
            time("validating every shape", || assert!(saved.parts.iter().all(|b| validate(b).is_ok())));
            let again: Vec<SavedFacts> = time("measuring every shape again", || saved.parts.iter().map(|b| facts_of(b)).collect());
            let same = again.iter().zip(&saved.facts).filter(|(a, b)| a == b).count();
            println!("{same} of {} measure the same to the last bit, volume, area, counts and the points their bounds come from", again.len());
            let size = whole.aabb().diagonal();
            let params = TessParams { chord: (size * 5e-4).max(1e-4), angle: 11f64.to_radians() };
            let meshes = time("a display mesh of every shape", || saved.parts.iter().map(|b| tessellate(b, &params).unwrap()).collect::<Vec<_>>());
            let (points, triangles) = meshes.iter().fold((0, 0), |s, m| (s.0 + m.positions.len(), s.1 + m.triangles.len()));
            let line: usize = meshes.iter().flat_map(|m| &m.edge_lines).map(Vec::len).sum();
            println!("{points} mesh points, {triangles} triangles, {line} points on edge lines: {} bytes as f32 and u32", points * 24 + triangles * 16 + line * 12);
            let written = time("writing the meshes", || write_meshes(&meshes));
            println!("{} bytes", written.len());
            let back = time("reading the meshes", || read_meshes(&written).unwrap());
            assert!(write_meshes(&back) == written);
            std::fs::write(format!("{}.meshes", args[2]), &written).unwrap();
            // Damage of every sort is refused, and none of it panics. With the checksum put right, what's left is the reader's
            // own checks, which is how a file written wrongly would come.
            if args.len() > 3 {
                damage(&bytes, args[3].parse().unwrap());
            }
        }
        _ => panic!("write or read"),
    }
}

fn damage(bytes: &[u8], tries: usize) {
    let mut rng = coreshape::Rng::new(7);
    let (mut caught, mut read_anyway) = (0, 0);
    for k in 0..tries {
        let mut b = bytes.to_vec();
        let at = (rng.range(0.0, b.len() as f64) as usize).min(b.len() - 1);
        b[at] ^= 1 << (k % 8);
        caught += read(&b).is_none() as usize;
        // In the whole numbers now, where a wrong one does most.
        let mut b = bytes.to_vec();
        let whole = u64::from_le_bytes(b[16..24].try_into().unwrap()) as f64;
        b[40 + (rng.range(0.0, whole) as usize)] ^= 1 << (k % 8);
        let sum = coreshape::saved::checksum(&b[40..]) ^ coreshape::saved::checksum(&b[..32]);
        b[32..40].copy_from_slice(&sum.to_le_bytes());
        read_anyway += read(&b).is_some() as usize;
    }
    println!("of {tries} single flipped bits {caught} were caught, and with the checksum put right {read_anyway} were read, with no panic");
}
