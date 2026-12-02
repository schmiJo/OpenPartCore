//! The lofted transition demo's part in the kernel alone: a square up to a circle, the top rim filleted, then the bottom.
//! Usage: transition_probe side radius height turn_degrees top bottom
use coreshape::profile::{Profile, Wire};
use coreshape::*;

fn main() {
    let a: Vec<f64> = std::env::args().skip(1).map(|x| x.parse().unwrap()).collect();
    let (side, radius, height, turn, top, bottom) = (a[0], a[1], a[2], a[3].to_radians(), a[4], a[5]);
    let h = side / 2.0;
    let square = Profile::new(Wire::polygon(&[v2(-h, -h), v2(h, -h), v2(h, h), v2(-h, h)]));
    let circle = Profile::new(Wire::circle(v2(0.0, 0.0), radius));
    let up = Frame::new(v3(0.0, 0.0, height), Vec3::Z, v3(turn.cos(), turn.sin(), 0.0));
    let b = loft(&[(&square, Frame::WORLD), (&circle, up)], 1).unwrap();
    let flat = |b: &Body, z: f64| -> Vec<usize> { (0..b.edges.len()).filter(|&e| (b.edge_midpoint(e).z - z).abs() < 1e-9).collect() };
    let t = match fillet(&b, &flat(&b, height), top, 2) {
        Ok(t) => t,
        Err(e) => return println!("top: {e}"),
    };
    println!("top: {:.6}", mass_properties(&t).volume);
    match fillet(&t, &flat(&t, 0.0), bottom, 3) {
        Ok(x) => println!("bottom: {:.6} valid {}", mass_properties(&x).volume, validate(&x).is_ok()),
        Err(e) => println!("bottom: {e}"),
    }
    match fillet(&b, &flat(&b, 0.0), bottom, 3) {
        Ok(x) => println!("bottom alone: {:.6}", mass_properties(&x).volume),
        Err(e) => println!("bottom alone: {e}"),
    }
}
