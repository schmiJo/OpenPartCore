//! Random parts through delete face, helix and thicken, against answers known from elsewhere: taking away what a
//! feature added gives the part before it, a helix's volume has a closed form, and a thick layer's mesh has to agree with
//! its exact volume. A refusal isn't a failure, and gets counted. A wrong answer is.
//!
//! `cargo run --release --example fuzz_features -- <count> [delete|helix|thicken|offset|curved|necks]`, or `-- one <kind> <seed>` to look at one.

use coreshape::boolean::{subtract, union};
use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::*;
use std::f64::consts::{PI, TAU};
use std::time::Instant;

const BASE: u32 = 1;
const TOOL: u32 = 2;

fn at(x: f64, y: f64, z: f64) -> Frame {
    Frame { origin: v3(x, y, z), ..Frame::WORLD }
}

/// A part to start from, and what its bounding box is, to place features on.
fn base(rng: &mut Rng) -> Result<(Body, f64, f64, f64)> {
    let (w, d, h) = (rng.range(20.0, 60.0), rng.range(20.0, 60.0), rng.range(8.0, 30.0));
    let block = box_solid(&Frame::WORLD, w, d, h, BASE)?;
    Ok(match rng.int(0, 2) {
        0 => (block, w, d, h),
        1 => {
            let r = rng.range(2.0, w.min(d) * 0.2);
            (subtract(&block, &cylinder(&at(w * 0.25, d * 0.25, -1.0), r, h + 2.0, BASE)?)?, w, d, h)
        }
        _ => {
            let e = (0..block.edges.len()).find(|&e| (block.edges[e].eval_mid().z - h).abs() < 1e-9).unwrap();
            (fillet(&block, &[e], rng.range(0.5, 2.0), BASE)?, w, d, h)
        }
    })
}

/// A feature on the part, whose faces are all tagged `TOOL`.
fn feature(b: &Body, w: f64, d: f64, h: f64, rng: &mut Rng) -> Result<Body> {
    let (x, y) = (rng.range(w * 0.45, w * 0.8), rng.range(d * 0.45, d * 0.8));
    let room = (w - x).min(d - y).min(x).min(y) * 0.6;
    match rng.int(0, 8) {
        0 => subtract(b, &cylinder(&at(x, y, -1.0), rng.range(1.0, room), h + 2.0, TOOL)?),
        1 => subtract(b, &cylinder(&at(x, y, h * rng.range(0.3, 0.8)), rng.range(1.0, room), h, TOOL)?),
        2 => subtract(b, &box_solid(&at(x - room / 2.0, y - room / 2.0, h * rng.range(0.3, 0.8)), room, room * rng.range(0.5, 1.0), h, TOOL)?),
        3 => union(b, &cylinder(&at(x, y, h * 0.5), rng.range(1.0, room), h, TOOL)?),
        4 => subtract(b, &sphere(&at(x, y, h), rng.range(1.0, room), TOOL)?),
        // A slot across, a rabbet along an edge, and a notch out of a corner.
        5 => subtract(b, &box_solid(&at(x - room / 2.0, -1.0, h * rng.range(0.3, 0.8)), room, d + 2.0, h, TOOL)?),
        6 => subtract(b, &box_solid(&at(-1.0, d - room, h * rng.range(0.3, 0.8)), w + 2.0, room + 1.0, h, TOOL)?),
        7 => subtract(b, &box_solid(&at(w - room, d - room, h * rng.range(0.3, 0.8)), room + 1.0, room + 1.0, h, TOOL)?),
        _ => {
            // A blend on edges of the top that are still there.
            let list: Vec<usize> = (0..b.edges.len()).filter(|&e| (b.edges[e].eval_mid().z - h).abs() < 1e-9 && matches!(b.edges[e].curve, Curve::Line { .. })).collect();
            let picked: Vec<usize> = list.iter().copied().filter(|_| rng.int(0, 1) == 0).collect();
            if picked.is_empty() {
                return Err(Error::InvalidInput("no edges".into()));
            }
            if rng.int(0, 1) == 0 {
                fillet(b, &picked, rng.range(0.4, 2.0), TOOL)
            } else {
                chamfer(b, &picked, rng.range(0.4, 2.0), TOOL)
            }
        }
    }
}

enum Outcome {
    Ok,
    Skipped,
    Refused(String),
    Wrong(String),
}

fn delete_case(seed: u64) -> Outcome {
    let mut rng = Rng::new(seed);
    let Ok((b, w, d, h)) = base(&mut rng) else { return Outcome::Skipped };
    let Ok(with) = feature(&b, w, d, h, &mut rng) else { return Outcome::Skipped };
    let faces: Vec<usize> = (0..with.faces.len()).filter(|&f| with.faces[f].tag.feature == TOOL).collect();
    // A feature that changed nothing, or swallowed part of the base's faces, has nothing to answer to.
    let (before, after) = (mass_properties(&b), mass_properties(&with));
    if faces.is_empty() || (before.volume - after.volume).abs() < 1e-6 {
        return Outcome::Skipped;
    }
    let healed = match delete_faces(&with, &faces) {
        Ok(x) => x,
        Err(e) => return Outcome::Refused(e.to_string()),
    };
    if let Err(why) = validate(&healed) {
        return Outcome::Wrong(format!("invalid: {}", why.join("; ")));
    }
    let m = mass_properties(&healed);
    // A blend or cut can swallow a neighbouring feature of the base, and those don't come back.
    let swallowed = b.faces.iter().filter(|f| f.tag.feature == BASE).any(|f| !with.faces.iter().any(|g| g.tag == f.tag));
    if swallowed {
        return Outcome::Ok;
    }
    if (m.volume - before.volume).abs() > 1e-5 * before.volume || (m.area - before.area).abs() > 1e-5 * before.area {
        return Outcome::Wrong(format!("volume {} area {} against {} {}", m.volume, m.area, before.volume, before.area));
    }
    Outcome::Ok
}

fn helix_case(seed: u64) -> Outcome {
    let mut rng = Rng::new(seed);
    let radius = rng.range(3.0, 60.0);
    let pitch = rng.range(0.5, 20.0);
    let turns = rng.range(0.2, 6.0);
    let upright = Frame { origin: v3(0.0, 0.0, rng.range(-5.0, 5.0)), x: Vec3::X, y: Vec3::Z, z: -Vec3::Y };
    let tall = pitch * rng.range(0.2, 1.3);
    let wide = (radius * 0.9).min(rng.range(0.3, 8.0));
    let left_handed = rng.int(0, 1) == 0;
    let h = Helix { origin: Vec3::ZERO, axis: Vec3::Z, pitch, turns, left_handed };
    let (profile, expected, height) = match rng.int(0, 3) {
        0 => (
            Profile::new(Wire::polygon(&[v2(radius, 0.0), v2(radius + wide, 0.0), v2(radius + wide, tall), v2(radius, tall)])),
            turns * TAU * tall * ((radius + wide) * (radius + wide) - radius * radius) / 2.0,
            tall,
        ),
        1 => {
            let r = (tall / 2.0).min(wide / 2.0).min(radius * 0.9);
            (Profile::new(Wire::circle(v2(radius, 0.0), r)), turns * TAU * PI * r * r * radius, 2.0 * r)
        }
        2 => (
            // A triangle: the integral of r over it is its area times its centroid's radius.
            Profile::new(Wire::polygon(&[v2(radius, 0.0), v2(radius + wide, tall / 2.0), v2(radius, tall)])),
            turns * TAU * (wide * tall / 2.0) * (radius + wide / 3.0),
            tall,
        ),
        _ => {
            // Across the axis: its area times the height, at any twist.
            let (a, b) = (rng.range(1.0, 20.0), rng.range(1.0, 20.0));
            let square = Profile::new(Wire::polygon(&[v2(-a, -b), v2(a, -b), v2(a, b), v2(-a, b)]));
            let across = Frame::WORLD;
            return match helix(&square, &across, &h, 1) {
                Ok(body) => check_helix(&body, 4.0 * a * b * pitch * turns),
                Err(e) => Outcome::Refused(e.to_string()),
            };
        }
    };
    match helix(&profile, &upright, &h, 1) {
        Ok(body) => {
            if height >= pitch && turns >= 1.0 {
                return Outcome::Wrong(format!("the turns run into each other, with height {height} and pitch {pitch}, and it wasn't refused"));
            }
            check_helix(&body, expected)
        }
        Err(e) => {
            if height >= pitch * 0.999 {
                Outcome::Skipped
            } else {
                Outcome::Refused(e.to_string())
            }
        }
    }
}

fn check_helix(body: &Body, expected: f64) -> Outcome {
    if let Err(why) = validate(body) {
        return Outcome::Wrong(format!("invalid: {}", why.join("; ")));
    }
    let v = mass_properties(body).volume;
    if (v - expected).abs() > 1e-5 * expected {
        return Outcome::Wrong(format!("volume {v} against {expected}"));
    }
    Outcome::Ok
}

fn thicken_case(seed: u64) -> Outcome {
    let mut rng = Rng::new(seed);
    let (b, w, d, h) = match rng.int(0, 4) {
        0 | 1 => {
            let Ok(x) = base(&mut rng) else { return Outcome::Skipped };
            x
        }
        2 => {
            let (r, t) = (rng.range(5.0, 30.0), rng.range(5.0, 40.0));
            let Ok(c) = cylinder(&Frame::WORLD, r, t, BASE) else { return Outcome::Skipped };
            (c, r, r, t)
        }
        3 => {
            let r = rng.range(5.0, 30.0);
            let Ok(c) = sphere(&Frame::WORLD, r, BASE) else { return Outcome::Skipped };
            (c, r, r, r)
        }
        _ => {
            let p = Profile::new(Wire::circle(v2(0.0, 0.0), rng.range(5.0, 20.0)));
            let q = Profile::new(Wire::circle(v2(0.0, 0.0), rng.range(5.0, 20.0)));
            let r = Profile::new(Wire::circle(v2(0.0, 0.0), rng.range(5.0, 20.0)));
            let (a, c) = (rng.range(8.0, 20.0), rng.range(8.0, 20.0));
            let Ok(l) = loft(&[(&p, at(0.0, 0.0, 0.0)), (&q, at(0.0, 0.0, a)), (&r, at(0.0, 0.0, a + c))], BASE) else { return Outcome::Skipped };
            (l, 20.0, 20.0, a + c)
        }
    };
    let _ = (w, d, h);
    let f = rng.int(0, b.faces.len() as i64 - 1) as usize;
    // Its smooth neighbours too, as those have to go together when they're one surface split in two.
    let mut faces = vec![f];
    let uses = b.edge_uses();
    for c in b.faces[f].loops.iter().flatten() {
        for u in &uses[c.edge] {
            let g = u.0;
            let p = b.edges[c.edge].eval_mid();
            if g != f && !faces.contains(&g) && b.faces[f].outward_normal(p).dist(b.faces[g].outward_normal(p)) < 1e-9 {
                faces.push(g);
            }
        }
    }
    let t = rng.range(0.2, 3.0) * if rng.int(0, 1) == 0 { 1.0 } else { -1.0 };
    let thick = match thicken(&b, &faces, t, 5) {
        Ok(x) => x,
        Err(e) => return Outcome::Refused(e.to_string()),
    };
    if let Err(why) = validate(&thick) {
        return Outcome::Wrong(format!("invalid: {}", why.join("; ")));
    }
    let mesh = match tessellate(&thick, &TessParams::for_size(thick.aabb().diagonal())) {
        Ok(m) => m,
        Err(e) => return Outcome::Wrong(format!("doesn't mesh: {e}")),
    };
    if mesh.open_edge_count() > 0 {
        return Outcome::Wrong("mesh isn't closed".into());
    }
    let m = mass_properties(&thick);
    if !(m.volume > 0.0) || (mesh.volume() - m.volume).abs() > 0.02 * m.volume {
        return Outcome::Wrong(format!("mesh {} against {}", mesh.volume(), m.volume));
    }
    Outcome::Ok
}

/// Offset, on parts with features small enough to vanish. Whatever gave way, a point closer to the part than the distance
/// has to be in the result of moving out, and every point in the result of moving in has to be at least that far inside.
fn offset_case(seed: u64) -> Outcome {
    let mut rng = Rng::new(seed);
    let Ok((b, w, d, h)) = base(&mut rng) else { return Outcome::Skipped };
    offset_check(b, w, d, h, rng)
}

/// The same on round and free-form parts.
fn offset_curved_case(seed: u64) -> Outcome {
    let mut rng = Rng::new(seed ^ 0xC0FFEE);
    let (w, d, h) = (rng.range(24.0, 50.0), rng.range(24.0, 50.0), rng.range(10.0, 30.0));
    let (cx, cy) = (w / 2.0, d / 2.0);
    let r = w.min(d) / 2.0;
    let made = match rng.int(0, 2) {
        0 => cylinder(&at(cx, cy, 0.0), r, h, BASE),
        1 => {
            let (a, b) = (r * rng.range(0.7, 1.0), r * rng.range(0.6, 1.0));
            let (p, q) = (Profile::new(Wire::circle(v2(cx, cy), r)), Profile::new(Wire::circle(v2(cx, cy), a)));
            let top = Profile::new(Wire::circle(v2(cx, cy), b));
            loft(&[(&p, at(0.0, 0.0, 0.0)), (&q, at(0.0, 0.0, h * 0.5)), (&top, at(0.0, 0.0, h))], BASE)
        }
        _ => {
            let c = coreshape::spline::Spline::ellipse_arc(v3(cx, cy, 0.0), Vec3::X, Vec3::Y, r, r * rng.range(0.6, 0.95), 0.0, TAU);
            match c {
                Ok(c) => extrude(&Profile::new(PathBuilder::new(v2(cx + r, cy)).spline_to(c).close()), &Frame::WORLD, h, BASE),
                Err(e) => Err(e),
            }
        }
    };
    let Ok(b) = made else { return Outcome::Skipped };
    offset_check(b, w, d, h, rng)
}

fn offset_check(b: Body, w: f64, d: f64, h: f64, mut rng: Rng) -> Outcome {
    let Ok(part) = feature(&b, w, d, h, &mut rng) else { return Outcome::Skipped };
    let distance = rng.range(0.3, (w.min(d).min(h)) * 0.35) * if rng.int(0, 1) == 0 { 1.0 } else { -1.0 };
    let all = part.aabb().inflated(distance.abs() * 1.2);
    check_moved(&part, distance, &[all], rng)
}

/// Two lobes with a neck between them, waisted some way or other and off their middles, moved past half its width, or the
/// same as a hollow in a block, moved out to where it closes.
fn neck_case(seed: u64) -> Outcome {
    let mut rng = Rng::new(seed ^ 0x9EC4);
    let long = rng.range(12.0, 24.0);
    let (waist, flare) = (rng.range(1.5, 4.0), rng.range(1.5, 4.0));
    let along = |x: f64, y: f64, z: f64| Frame::new(v3(x, y, z), Vec3::X, Vec3::Y);
    let (y, z) = (rng.range(-2.0, 2.0), rng.range(-2.0, 2.0));
    let wide = waist + flare;
    // How far the neck runs into each lobe.
    let deep = 2.0;
    let whole = long + 2.0 * deep;
    let mut lone = false;
    let which = rng.int(0, 5);
    let neck = match which {
        // Cones, tip to tip.
        0 => {
            let at = whole * rng.range(0.4, 0.6);
            let path = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(wide, 0.0)).line_to(v2(waist, at)).line_to(v2(wide, whole)).line_to(v2(0.0, whole)).close();
            revolve(&Profile::new(path), &along(0.0, y, z), TAU, TOOL)
        }
        // An arc all the way.
        1 => {
            let r = (whole * whole / 4.0 + flare * flare) / (2.0 * flare);
            let path = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(wide, 0.0)).arc_to(v2(wide, whole), v2(waist + r, whole / 2.0), false).line_to(v2(0.0, whole)).close();
            revolve(&Profile::new(path), &along(0.0, y, z), TAU, TOOL)
        }
        // A rod, for a fillet at each end.
        2 => cylinder(&along(0.0, y, z), waist, whole, TOOL),
        // Lofted, round and square.
        3 => {
            let c = |r: f64| Profile::new(Wire::circle(v2(0.0, 0.0), r));
            loft(&[(&c(wide), along(0.0, y, z)), (&c(waist), along(whole * 0.5, y, z)), (&c(wide * rng.range(0.8, 1.2)), along(whole, y, z))], TOOL)
        }
        4 => {
            let k = rng.range(1.0, 1.6);
            if std::env::args().nth(1).as_deref() == Some("one") {
                println!("{k} times as wide");
            }
            let c = |r: f64| Profile::new(Wire::rect_centered(2.0 * r * k, 2.0 * r));
            lone = rng.int(0, 1) == 0;
            loft(&[(&c(wide), along(0.0, y, z)), (&c(waist), along(whole * 0.5, y, z)), (&c(wide), along(whole, y, z))], TOOL)
        }
        // Extruded across, between two spline sides.
        _ => {
            let side = |s: f64, back: bool| {
                let p = |x: f64, y: f64| v3(x, s * y, 0.0);
                let list = vec![p(0.0, wide), p(whole * 0.25, wide), p(whole * 0.5, 2.0 * waist - wide), p(whole * 0.75, wide), p(whole, wide)];
                let c = coreshape::spline::Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], list, vec![1.0; 5]).unwrap();
                if back { c.reversed() } else { c }
            };
            lone = rng.int(0, 1) == 0;
            let path = PathBuilder::new(v2(0.0, -wide)).spline_to(side(-1.0, false)).line_to(v2(whole, wide)).spline_to(side(1.0, true)).close();
            extrude(&Profile::new(path), &Frame { origin: v3(0.0, y, z - 6.0), ..Frame::WORLD }, 12.0, TOOL)
        }
    };
    let Ok(neck) = neck else { return Outcome::Skipped };
    let filleted = neck.faces.iter().all(|f| matches!(f.surface, Surface::Cylinder { .. } | Surface::Plane(_)));
    let mut shapes: Vec<(&str, f64)> = Vec::new();
    let mut lobe = |x: f64, way: f64| -> Result<Body> {
        // Mostly room enough for what the neck leaves on it.
        let size = wide + 1.9 * waist + rng.range(1.0, 5.0);
        let kind = rng.int(0, 2);
        shapes.push((["block", "ball", "drum"][kind as usize], size));
        match kind {
            0 => box_solid(&at(if way < 0.0 { x - 2.0 * size } else { x }, -size, -size), 2.0 * size, 2.0 * size, 2.0 * size, BASE),
            1 => {
                // Far enough in for the neck to reach all round.
                let reach = wide + 3.0;
                sphere(&along(x + way * (size * size - reach * reach).max(0.0).sqrt(), 0.0, 0.0), size, BASE)
            }
            _ => cylinder(&along(if way < 0.0 { x - size } else { x }, 0.0, 0.0), size, size, BASE),
        }
    };
    let part = if lone {
        Ok(neck.clone())
    } else {
        lobe(deep, -1.0).and_then(|a| union(&a, &neck)).and_then(|a| union(&a, &lobe(deep + long, 1.0)?))
    };
    let Ok(mut part) = part else { return Outcome::Skipped };
    if filleted {
        let uses = part.edge_uses();
        let of = |e: usize, f: u32| uses[e].iter().any(|u| part.faces[u.0].tag.feature == f);
        let rims: Vec<usize> = (0..part.edges.len()).filter(|&e| of(e, TOOL) && of(e, BASE)).collect();
        match fillet(&part, &rims, flare, TOOL + 1) {
            Ok(b) => part = b,
            Err(_) => return Outcome::Skipped,
        }
    }
    let mut distance = -waist * rng.range(1.05, 1.9);
    if rng.int(0, 3) == 0 {
        // What's around it instead.
        let room = part.aabb().inflated(3.0);
        let size = room.max - room.min;
        match box_solid(&Frame { origin: room.min, ..Frame::WORLD }, size.x, size.y, size.z, TOOL + 2).and_then(|b| subtract(&b, &part)) {
            Ok(b) => part = b,
            Err(_) => return Outcome::Skipped,
        }
        distance = -distance;
    }
    if std::env::args().nth(1).as_deref() == Some("one") {
        let name = ["cones", "arc", "filleted rod", "round loft", "rectangular loft", "splines"][which as usize];
        println!("{name} from {waist} to {wide} over {whole}, at y {y} z {z}, between {shapes:?}, moved {distance}");
    }
    let all = part.aabb().inflated(distance.abs() * 1.2);
    let near = Aabb { min: v3(-1.0, y - wide, z - wide), max: v3(whole + 1.0, y + wide, z + wide) };
    check_moved(&part, distance, &[all, near], rng)
}

/// A part moved, held to its distances: `within` says where to look, a hundred and twenty places in each.
fn check_moved(part: &Body, distance: f64, within: &[Aabb], mut rng: Rng) -> Outcome {
    use coreshape::boolean::classify::{BodyLoc, Index};
    if std::env::args().nth(1).as_deref() == Some("one") {
        let round: Vec<(bool, f64)> = part.faces.iter().filter_map(|f| if let Surface::Sphere { radius, .. } = f.surface { Some((f.flipped, radius)) } else { None }).collect();
        println!("moved {distance}, spheres (hollow, radius) {round:?}");
    }
    let moved = match offset(part, distance) {
        Ok(x) => x,
        Err(e) => return Outcome::Refused(e.to_string()),
    };
    if let Err(why) = validate(&moved) {
        return Outcome::Wrong(format!("invalid: {}", why.join("; ")));
    }
    let mesh_of_moved = match tessellate(&moved, &TessParams::for_size(moved.aabb().diagonal())) {
        Ok(m) => m,
        Err(e) => return Outcome::Wrong(format!("doesn't mesh: {e}")),
    };
    if mesh_of_moved.open_edge_count() > 0 {
        return Outcome::Wrong("mesh isn't closed".into());
    }
    let m = mass_properties(&moved);
    if !(m.volume > 0.0) || (mesh_of_moved.volume() - m.volume).abs() > 0.02 * m.volume {
        // What's left of a neck can be a small sliver of a thing, which that mesh is coarse for: a finer one has to be nearer.
        let params = TessParams { chord: 2e-5 * moved.aabb().diagonal(), angle: 0.05 };
        let finer = tessellate(&moved, &params).map_or(f64::INFINITY, |m| m.volume());
        if !(m.volume > 0.0) || (finer - m.volume).abs() > 0.002 * m.volume {
            return Outcome::Wrong(format!("mesh {} and finer {finer} against {}", mesh_of_moved.volume(), m.volume));
        }
        if std::env::args().nth(1).as_deref() == Some("one") {
            println!("mesh {} and finer {finer} against {}", mesh_of_moved.volume(), m.volume);
        }
    }
    // The distance from a point to the part's own surface, by its mesh, which is good to the mesh's own chord.
    let mesh = match tessellate(part, &TessParams::for_size(part.aabb().diagonal())) {
        Ok(m) => m,
        Err(e) => return Outcome::Wrong(format!("the part doesn't mesh: {e}")),
    };
    let to_surface = |p: Vec3| -> f64 {
        mesh.triangles.iter().map(|t| triangle_distance(p, mesh.positions[t[0] as usize], mesh.positions[t[1] as usize], mesh.positions[t[2] as usize])).fold(f64::INFINITY, f64::min)
    };
    let (of_part, of_moved) = (Index::new(part), Index::new(&moved));
    let slack = 2e-3 * part.aabb().diagonal();
    // A face that went has to be used up: a point of it, moved as far as it goes, that's clear of the part by that much, is on
    // the result, or near it where a sharp corner reaches past it. A bite filled in leaves it deep inside.
    let on_moved = |p: Vec3| -> f64 {
        let m = &mesh_of_moved;
        m.triangles.iter().map(|t| triangle_distance(p, m.positions[t[0] as usize], m.positions[t[1] as usize], m.positions[t[2] as usize])).fold(f64::INFINITY, f64::min)
    };
    let went: Vec<usize> = (0..mesh.triangles.len()).filter(|&t| !moved.faces.iter().any(|f| f.tag == part.faces[mesh.face_of_triangle[t] as usize].tag)).collect();
    for &t in went.iter().step_by((went.len() / 150).max(1)) {
        let face = &part.faces[mesh.face_of_triangle[t] as usize];
        let middle = mesh.triangles[t].iter().fold(Vec3::ZERO, |s, v| s + mesh.positions[*v as usize]) * (1.0 / 3.0);
        let c = face.surface.project(middle);
        let q = c + face.outward_normal(c) * distance;
        let side = if distance > 0.0 { BodyLoc::Outside } else { BodyLoc::Inside };
        if of_part.locate_in_body(q) == side && to_surface(q) > distance.abs() - 0.1 * slack && on_moved(q) > 0.9 * distance.abs() + slack {
            return Outcome::Wrong(format!("a face at {c:?} went, but moved by {distance} it's clear of the part, and {} from the result", on_moved(q)));
        }
    }
    for bounds in within.iter().flat_map(|b| std::iter::repeat_n(b, 120)) {
        let p = v3(rng.range(bounds.min.x, bounds.max.x), rng.range(bounds.min.y, bounds.max.y), rng.range(bounds.min.z, bounds.max.z));
        let (in_part, in_moved) = (of_part.locate_in_body(p), of_moved.locate_in_body(p));
        // Sharp corners make the result reach further than the distance, by up to the root of 3 at a corner of three square
        // faces, so anything well past that has to be on the other side, as well as anything nearer than the distance.
        const REACH: f64 = 2.0;
        if distance > 0.0 {
            // Moving out: anything in the part, or closer to it than the distance, has to be in the result.
            if in_moved == BodyLoc::Outside && (in_part != BodyLoc::Outside || to_surface(p) < distance - slack) {
                return Outcome::Wrong(format!("{p:?} is {} from the part and left out, moving out by {distance}", to_surface(p)));
            }
            // And anything far outside the part stays out of it.
            if in_moved == BodyLoc::Inside && in_part == BodyLoc::Outside && to_surface(p) > REACH * distance + slack {
                return Outcome::Wrong(format!("{p:?} is {} outside the part, but in the result of moving out by {distance}", to_surface(p)));
            }
        } else {
            // Moving in: anything in the result has to be in the part, and at least the distance inside it.
            if in_moved == BodyLoc::Inside && (in_part != BodyLoc::Inside || to_surface(p) < -distance - slack) {
                return Outcome::Wrong(format!("{p:?} is in the result, but {} from the part's surface, moving in by {distance}", to_surface(p)));
            }
            // And anything deep inside the part stays in it.
            if in_moved == BodyLoc::Outside && in_part == BodyLoc::Inside && to_surface(p) > -REACH * distance + slack {
                return Outcome::Wrong(format!("{p:?} is {} inside the part, but left out of the result of moving in by {distance}", to_surface(p)));
            }
        }
    }
    Outcome::Ok
}

fn triangle_distance(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return ap.norm();
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return bp.norm();
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return cp.norm();
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return (ap - ab * (d1 / (d1 - d3))).norm();
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return (ap - ac * (d2 / (d2 - d6))).norm();
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return (bp - (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)))).norm();
    }
    let denom = 1.0 / (va + vb + vc);
    (ap - ab * (vb * denom) - ac * (vc * denom)).norm()
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    if args.get(1).map(String::as_str) == Some("one") {
        let seed: u64 = args[3].parse().unwrap();
        let out = match args[2].as_str() {
            "delete" => delete_case(seed),
            "helix" => helix_case(seed),
            "offset" => offset_case(seed),
            "curved" => offset_curved_case(seed),
            "necks" => neck_case(seed),
            _ => thicken_case(seed),
        };
        match out {
            Outcome::Ok => println!("fine"),
            Outcome::Skipped => println!("skipped"),
            Outcome::Refused(why) => println!("refused: {why}"),
            Outcome::Wrong(why) => println!("WRONG: {why}"),
        }
        return;
    }
    let count: u64 = args.get(1).and_then(|c| c.parse().ok()).unwrap_or(200);
    let only = args.get(2).cloned();
    let kinds: Vec<(&str, fn(u64) -> Outcome)> = vec![("delete", delete_case), ("helix", helix_case), ("thicken", thicken_case), ("offset", offset_case), ("curved", offset_curved_case), ("necks", neck_case)];
    for (name, case) in kinds {
        if only.as_deref().is_some_and(|o| o != name) {
            continue;
        }
        let start = Instant::now();
        let (mut fine, mut skipped, mut refused, mut wrong) = (0, 0, 0, 0);
        let mut why: std::collections::BTreeMap<String, (usize, u64)> = Default::default();
        for seed in 0..count {
            let out = std::panic::catch_unwind(|| case(seed)).unwrap_or_else(|_| Outcome::Wrong("it crashed".into()));
            match out {
                Outcome::Ok => fine += 1,
                Outcome::Skipped => skipped += 1,
                Outcome::Refused(r) => {
                    refused += 1;
                    // Without what differs from one to the next.
                    let short: String = r.split(" near (").next().unwrap_or(&r).chars().take(70).collect();
                    why.entry(short).or_insert((0, seed)).0 += 1;
                }
                Outcome::Wrong(r) => {
                    wrong += 1;
                    println!("{name} seed {seed} WRONG: {r}");
                }
            }
        }
        println!("{name}: {fine} right, {refused} refused, {wrong} wrong, {skipped} skipped, {:.1} s", start.elapsed().as_secs_f64());
        for (r, (n, seed)) in why {
            println!("   {n} x {r} (seed {seed})");
        }
    }
}
