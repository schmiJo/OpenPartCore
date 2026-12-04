//! Corners no ball fits: convex and concave blends together, different radii, chamfers of any number.
//! Usage: gap_probe
use coreshape::rolling::{chamfer_fitted, fillet_fitted};
use coreshape::*;
use std::time::Instant;

fn show(what: &str, base: f64, f: impl FnOnce() -> Result<Body>) {
    let t = Instant::now();
    match f() {
        Ok(b) => {
            let took = t.elapsed();
            println!("  {what}: {:+.9} valid {:?} faces {} in {took:.1?}", mass_properties(&b).volume - base, validate(&b).err(), b.faces.len());
        }
        Err(e) => println!("  {what}: refused: {}", e.to_string().chars().take(200).collect::<String>()),
    }
}

/// A roof of two gables crossing, `n` ridges of 4, over a square of 40.
fn roof(ridges: usize) -> Body {
    // Each half-ridge is a prism from the middle out, with slopes of 45 degrees.
    let gable = |a: f64, from: f64| -> Body {
        let tri = profile::Profile::new(profile::Wire::polygon(&[v2(-10.0, 0.0), v2(10.0, 0.0), v2(0.0, 10.0)]));
        let d = v3(a.cos(), a.sin(), 0.0);
        // The profile's x is across and its y is up.
        let frame = Frame { origin: d * from, x: Vec3::Y * d.x - Vec3::X * d.y, y: Vec3::Z, z: d };
        extrude(&tri, &frame, 20.0 - from, 1).unwrap()
    };
    let mut out = gable(0.0, -20.0);
    for k in 2..ridges {
        out = union(&out, &gable(PI / 2.0 * if k == 3 { -1.0 } else { 1.0 }, 0.0)).unwrap();
    }
    out
}

fn main() {
    let slab = |x: f64, y: f64, z: f64| box_solid(&Frame::translation(v3(x, y, 0.0)), 10.0, 10.0, z, 1).unwrap();
    let steps = [(-10.0, 0.0, 10.0), (0.0, -10.0, 10.0), (-10.0, -10.0, 5.0)].iter().fold(slab(0.0, 0.0, 15.0), |b, (x, y, z)| union(&b, &slab(*x, *y, *z)).unwrap());
    let shapes = [("steps", steps, v3(0.0, 0.0, 10.0)), ("a roof of three ridges", roof(3), v3(0.0, 0.0, 10.0)), ("a roof of four ridges", roof(4), v3(0.0, 0.0, 10.0))];
    for (name, b, p) in &shapes {
        let base = mass_properties(b).volume;
        let here: Vec<usize> = (0..b.edges.len()).filter(|&e| b.vertices[b.edges[e].v0].dist(*p) < 1e-9 || b.vertices[b.edges[e].v1].dist(*p) < 1e-9).collect();
        println!("== {name}: volume {base:.6}, valid {:?}, {} edges at the corner", validate(b).err(), here.len());
        for r in [0.3, 1.0, 2.0] {
            show(&format!("fillet {r}"), base, || fillet(b, &here, r, 2));
            show(&format!("fillet {r}, fitted"), base, || fillet_fitted(b, &here, r, 2));
            show(&format!("chamfer {r}"), base, || chamfer(b, &here, r, 2));
            show(&format!("chamfer {r}, fitted"), base, || chamfer_fitted(b, &here, r, 2));
        }
        // With some left sharp.
        for mask in (1u32..(1 << here.len()) - 1).filter(|m| here.len() < 7 || m.count_ones() == 3 && m & 1 == 1) {
            let pick: Vec<usize> = (0..here.len()).filter(|i| mask >> i & 1 == 1).collect();
            let edges: Vec<usize> = pick.iter().map(|i| here[*i]).collect();
            show(&format!("fillet 1 on {pick:?}"), base, || fillet(b, &edges, 1.0, 2));
            show(&format!("chamfer 1 on {pick:?}"), base, || chamfer(b, &edges, 1.0, 2));
        }
    }
}
