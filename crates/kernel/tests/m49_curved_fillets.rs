//! Fillets as curved at their sides as the faces they end on.

use coreshape::boolean::{subtract, union};
use coreshape::profile::{PathBuilder, Profile};
use coreshape::spline::Spline;
use coreshape::*;

const ON: BlendOptions = BlendOptions { propagate: true };

fn curved(first: f64, second: f64, magnitude: f64) -> FilletShape {
    FilletShape { first, second, turned: vec![], rho: None, curvature: Some(magnitude), smooth_corners: false }
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn at(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).find(|&i| b.edges[i].curve.closest(p, b.edges[i].t0, b.edges[i].t1).1 < 1e-7).unwrap()
}

/// The largest jump in curvature across the fillet's smooth sides, and how many of those there are. How much a face curves
/// square to the side is from how its normal turns a little way in, twice, which leaves out what grows with the step.
fn jump(b: &Body) -> (f64, usize) {
    let uses = b.edge_uses();
    let (mut worst, mut sides) = (0.0f64, 0);
    for (e, edge) in b.edges.iter().enumerate() {
        let [x, y] = uses[e].as_slice() else { continue };
        let (f, g) = (&b.faces[x.0], &b.faces[y.0]);
        if (f.tag.feature == 9) == (g.tag.feature == 9) {
            continue;
        }
        let places: Vec<Vec3> = (1..16).map(|k| edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 16.0)).collect();
        if places.iter().any(|p| f.outward_normal(*p).cross(g.outward_normal(*p)).norm() > 1e-3) {
            continue;
        }
        sides += 1;
        for (k, p) in places.iter().enumerate() {
            let along = edge.curve.derivative(edge.t0 + (edge.t1 - edge.t0) * (k + 1) as f64 / 16.0).normalized();
            let across = along.cross(f.outward_normal(*p)).normalized();
            // Into the fillet on its own side and out of it on the other: which way that is, by which of the two is on it.
            let bend = |face: &Face, way: Vec3| {
                let turn = |h: f64| (face.outward_normal(*p + way * h) - face.outward_normal(*p)).dot(way) / h;
                2.0 * turn(1e-3) - turn(2e-3)
            };
            let (round, flat) = if f.tag.feature == 9 { (f, g) } else { (g, f) };
            // The fillet's surface stops at its side and carries on straight past it, so into it is where its own normal turns.
            let turns = |way: Vec3| (round.outward_normal(*p + way * 0.4) - round.outward_normal(*p)).norm();
            let (one, other) = (turns(across), turns(-across));
            assert!(one.max(other) > 1e-5 && one.min(other) < 0.01 * one.max(other), "{one} and {other} tell nothing");
            let into = if one > other { across } else { -across };
            worst = worst.max((bend(round, into) - bend(flat, into)).abs());
        }
    }
    (worst, sides)
}

fn made(what: &str, b: &Body, edges: &[usize], s: &FilletShape) -> Body {
    let out = fillet_shaped(b, edges, s, ON, 9).unwrap_or_else(|e| panic!("{what}: {e}"));
    validate(&out).unwrap_or_else(|e| panic!("{what}: {e:?}"));
    let (off, sides) = jump(&out);
    println!("{what}: {off:.2e} over {sides}");
    assert!(sides >= 2 && off < 5e-3, "{what}: curvature jumps by {off} over {sides} sides");
    // A round one of that size does jump, so this would tell.
    let (round, _) = jump(&fillet_shaped(b, edges, &FilletShape { curvature: None, rho: Some(0.4), ..s.clone() }, ON, 9).unwrap());
    println!("  as a conic {round:.3}");
    assert!(round > 0.05, "{what}: {round}");
    out
}

#[test]
fn on_flat_faces_it_starts_out_flat() {
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let e = [at(&b, v3(20.0, 0.0, 20.0))];
    let mut before = f64::MAX;
    for m in [0.0, 0.3, 0.5, 0.9, 0.999] {
        for (first, second) in [(4.0, 4.0), (6.0, 3.0)] {
            let out = made(&format!("magnitude {m}, {first} and {second}"), &b, &e, &curved(first, second, m));
            // What it takes: the area between the corner and a quintic whose points are all on the two legs.
            let far = (1.0 + 2.0 * m) / 3.0;
            let legs = [1.0, 1.0 - 0.55 * far, 1.0 - far, 0.0, 0.0, 0.0];
            let place = |t: f64| {
                let c = [1.0, 5.0, 10.0, 10.0, 5.0, 1.0];
                let w: Vec<f64> = (0..6).map(|i| c[i] * t.powi(i as i32) * (1.0 - t).powi(5 - i as i32)).collect();
                ((0..6).map(|i| w[i] * legs[i]).sum::<f64>(), (0..6).map(|i| w[i] * legs[5 - i]).sum::<f64>())
            };
            let n = 100_000;
            let area: f64 = (0..n).map(|k| { let (p, q) = (place(k as f64 / n as f64), place((k + 1) as f64 / n as f64)); (p.0 * q.1 - q.0 * p.1) / 2.0 }).sum();
            let taken = area * first * second * 40.0;
            assert!((24000.0 - volume(&out) - taken).abs() < 2e-4, "{} for {taken}", 24000.0 - volume(&out));
            if first == second {
                // The more magnitude, the sharper, so the less it takes.
                assert!(taken < before);
                before = taken;
            }
        }
    }
}

#[test]
fn it_takes_up_the_curvature_of_round_faces() {
    let block = box_solid(&Frame { origin: v3(-20.0, -20.0, 0.0), ..Frame::WORLD }, 40.0, 40.0, 10.0, 1).unwrap();
    let up = |x: f64, z: f64| Frame { origin: v3(x, 0.0, z), ..Frame::WORLD };
    // A boss's foot, a hole's rim, a disc's rim.
    let boss = union(&block, &cylinder(&up(0.0, 10.0), 8.0, 12.0, 2).unwrap()).unwrap();
    made("a boss's foot", &boss, &[at(&boss, v3(4.8, 6.4, 10.0))], &curved(3.0, 3.0, 0.5));
    let holed = subtract(&block, &cylinder(&up(0.0, -1.0), 8.0, 12.0, 2).unwrap()).unwrap();
    made("a hole's rim", &holed, &[at(&holed, v3(4.8, 6.4, 10.0))], &curved(3.0, 3.0, 0.5));
    // A ball half sunk in, which curves along the section as well, and more than one face does.
    let ball = union(&block, &sphere(&up(0.0, 12.0), 9.0, 2).unwrap()).unwrap();
    let ring = (81.0f64 - 4.0).sqrt();
    made("a ball's foot", &ball, &[at(&ball, v3(0.6 * ring, 0.8 * ring, 10.0))], &curved(1.5, 1.5, 0.5));
    // Two pipes meeting, where the edge is traced.
    let tee = union(&cylinder(&Frame { origin: v3(-20.0, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z, z: Vec3::X }, 10.0, 40.0, 1).unwrap(), &cylinder(&up(0.0, 0.0), 6.0, 25.0, 2).unwrap()).unwrap();
    let uses = tee.edge_uses();
    let saddle: Vec<usize> = (0..tee.edges.len()).filter(|&e| [1, 2].iter().all(|t| uses[e].iter().any(|u| tee.faces[u.0].tag.feature == *t))).collect();
    made("a tee", &tee, &saddle, &curved(2.0, 2.0, 0.5));
}

#[test]
fn along_chains_corners_and_free_form_walls() {
    // A slab whose outline is a spline and a straight line: the wall's own curvature is along the edge, and none across.
    let wave = Spline::through(&[v3(0.0, 0.0, 0.0), v3(12.0, 5.0, 0.0), v3(24.0, -3.0, 0.0), v3(36.0, 4.0, 0.0)]).unwrap();
    let wire = PathBuilder::new(v2(0.0, 0.0)).spline_to(wave.clone()).line_to(v2(36.0, 30.0)).line_to(v2(0.0, 30.0)).close();
    let slab = extrude(&Profile::new(wire), &Frame::WORLD, 12.0, 1).unwrap();
    let p = wave.eval(0.5);
    made("a wavy slab", &slab, &[at(&slab, v3(p.x, p.y, 12.0))], &curved(2.0, 2.0, 0.5));
    // A slab with rounded corners, all round its rim.
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 12.0, 1).unwrap();
    let uprights: Vec<usize> = [(0.0, 0.0), (40.0, 0.0), (40.0, 30.0), (0.0, 30.0)].iter().map(|(x, y)| at(&b, v3(*x, *y, 6.0))).collect();
    let soft = fillet(&b, &uprights, 6.0, 2).unwrap();
    let out = made("a rounded slab", &soft, &[at(&soft, v3(20.0, 0.0, 12.0))], &curved(3.0, 3.0, 0.5));
    assert!(out.vertices.iter().all(|v| v.z < 12.0 + 1e-9));
    // Two meeting at a corner.
    made("a corner of two", &b, &[at(&b, v3(20.0, 0.0, 12.0)), at(&b, v3(0.0, 15.0, 12.0))], &curved(3.0, 3.0, 0.5));
}

#[test]
fn what_it_refuses() {
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let e = [at(&b, v3(20.0, 0.0, 20.0))];
    let why = |s: &FilletShape| fillet_shaped(&b, &e, s, ON, 9).unwrap_err().to_string();
    assert!(why(&curved(3.0, 3.0, 1.0)).contains("magnitude"));
    assert!(why(&FilletShape { rho: Some(0.5), ..curved(3.0, 3.0, 0.5) }).contains("not both"));
    assert!(why(&curved(25.0, 25.0, 0.5)).contains("curvature-continuous"), "{}", why(&curved(25.0, 25.0, 0.5)));
}
