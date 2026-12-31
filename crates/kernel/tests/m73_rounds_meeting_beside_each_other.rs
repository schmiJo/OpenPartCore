//! Two rounds that meet at a corner whose third edge stays sharp, on a face bent in between them: the rim of a tooth's hollow
//! flank and the edge at its tip. On the flank they start out tangent to each other, so where they cut each other is hard to
//! follow there. Refused before as running side by side, or for an edge a hair off its faces.

use coreshape::boolean::subtract;
use coreshape::tess::{tessellate, TessParams};
use coreshape::validate::validate;
use coreshape::*;

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

const HIGH: f64 = 7.0;

/// A disc with two round bites out of its rim, which leave a tooth between them, and the edge at one side of the tooth's tip.
fn wheel(bite: f64, apart: f64) -> (Body, Vec3) {
    let disc = cylinder(&Frame::WORLD, 44.0, HIGH, 1).unwrap();
    let at = |way: f64| v3(way.cos(), way.sin(), 0.0) * 42.0;
    let mut out = disc;
    for (k, way) in [-apart, apart].into_iter().enumerate() {
        let tool = cylinder(&Frame::new(at(way) - Vec3::Z * 5.0, Vec3::Z, Vec3::X), bite, HIGH + 10.0, 2 + k as u32).unwrap();
        out = subtract(&out, &tool).unwrap();
    }
    // Where the bite's circle meets the disc's, on the tooth's side.
    let to = ((44.0f64 * 44.0 + 42.0 * 42.0 - bite * bite) / (2.0 * 44.0 * 42.0)).acos();
    let way = apart - to;
    (out, v3(way.cos(), way.sin(), 0.0) * 44.0)
}

fn flank_and_tip(b: &Body, tip: Vec3) -> (usize, [usize; 2]) {
    let ends = |e: &Edge| [e.curve.eval(e.t0), e.curve.eval(e.t1)];
    let near = |p: Vec3, q: Vec3| p.dist(q) < 1e-5;
    let upright = b.edges.iter().position(|e| { let [p, q] = ends(e); (near(p, tip) && near(q, tip + Vec3::Z * HIGH)) || (near(q, tip) && near(p, tip + Vec3::Z * HIGH)) }).unwrap();
    let rim = |z: f64| {
        let corner = tip + Vec3::Z * z;
        b.edges.iter().position(|e| ends(e).iter().any(|p| near(*p, corner)) && (e.eval_mid().z - z).abs() < 1e-9 && e.eval_mid().norm() < 43.9).unwrap()
    };
    (upright, [rim(0.0), rim(HIGH)])
}

/// How many times a line straight along x from here goes through the part's surface, odd inside it.
fn inside(p: Vec3, mesh: &[[Vec3; 3]]) -> bool {
    let mut times = 0;
    for [a, b, c] in mesh {
        let side = |a: &Vec3, b: &Vec3| (b.y - a.y) * (p.z - a.z) - (b.z - a.z) * (p.y - a.y);
        let (x, y, z) = (side(b, c), side(c, a), side(a, b));
        if (x > 0.0) == (y > 0.0) && (y > 0.0) == (z > 0.0) && (a.x * x + b.x * y + c.x * z) / (x + y + z) > p.x {
            times += 1;
        }
    }
    times % 2 == 1
}

fn mesh_near(b: &Body, at: Vec3, reach: f64) -> Vec<[Vec3; 3]> {
    let mesh = tessellate(b, &TessParams { chord: 2e-3, angle: 0.3 }).unwrap();
    let all = mesh.triangles.iter().map(|t| t.map(|i| mesh.positions[i as usize]));
    all.filter(|t| {
        let over = |f: &dyn Fn(Vec3) -> f64, c: f64| t.iter().any(|p| f(*p) > c - reach) && t.iter().any(|p| f(*p) < c + reach);
        over(&|p| p.y, at.y) && over(&|p| p.z, at.z)
    }).collect()
}

#[test]
fn a_tooths_flank_and_its_tip() {
    for (bite, apart) in [(7.0, 0.25), (6.0, 0.22)] {
        let (b, tip) = wheel(bite, apart);
        let (upright, rims) = flank_and_tip(&b, tip);
        for r in [0.8, 1.5] {
            let name = format!("bites of {bite} at {apart}, radius {r}");
            let round = |edges: &[usize]| {
                let out = fillet(&b, edges, r, 9).unwrap_or_else(|why| panic!("{name}, {} edges: {why}", edges.len()));
                validate(&out).unwrap();
                out
            };
            let off = |out: &Body| volume(&b) - volume(out);
            let (low, high) = (round(&[upright, rims[0]]), round(&[rims[1], upright]));
            let (alone, rim, both) = (round(&[upright]), round(&[rims[0]]), round(&[upright, rims[0], rims[1]]));
            // The same at both ends, and both ends at once.
            assert!((off(&low) - off(&high)).abs() < 1e-5, "{name}: {} against {}", off(&low), off(&high));
            assert!((off(&both) - (2.0 * off(&low) - off(&alone))).abs() < 1e-5, "{name}: {}", off(&both));
            // Only what either takes off by itself is gone.
            let at = tip + v3(-r, 0.0, r);
            let reach = 2.0 * r;
            let [x, y, z] = [&low, &alone, &rim].map(|b| mesh_near(b, at, reach));
            const N: usize = 40;
            let step = 2.0 * reach / N as f64;
            let mut wrong = 0;
            for i in 0..N * N * N {
                let k = |n: usize| -reach + step * (n as f64 + 0.503);
                let p = at + v3(k(i % N), k(i / N % N), k(i / N / N));
                wrong += (inside(p, &x) != (inside(p, &y) && inside(p, &z))) as usize;
            }
            // All but a few right at the surface.
            let wrong = wrong as f64 * (step / r).powi(3);
            assert!(wrong < 0.03, "{name}: {wrong} radii cubed on the wrong side");
        }
    }
}
