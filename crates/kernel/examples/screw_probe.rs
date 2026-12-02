//! The screw demo's thread at given sizes: a rectangle carried along a helix, taken from a round bar.
//! Usage: screw_probe <radius> <length> <pitch> <depth>
use coreshape::profile::{Profile, Wire};
use coreshape::*;

fn main() {
    let a: Vec<f64> = std::env::args().skip(1).map(|x| x.parse().unwrap()).collect();
    let (radius, length, pitch, depth) = (a[0], a[1], a[2], a[3]);
    let bar = cylinder(&Frame::WORLD, radius, length, 1).unwrap();
    let frame = Frame::new(Vec3::ZERO, v3(0.0, -1.0, 0.0), Vec3::X);
    let (x0, y0, w, h) = (radius - depth, -pitch * 1.5, depth + 1.0, pitch * 0.5);
    let rect = Wire::polygon(&[v2(x0, y0), v2(x0 + w, y0), v2(x0 + w, y0 + h), v2(x0, y0 + h)]);
    let turns = length / pitch + 2.0;
    let tool = helix(&Profile::new(rect), &frame, &Helix { origin: Vec3::ZERO, axis: Vec3::Z, pitch, turns, left_handed: false }, 2).unwrap();
    println!("tool: {:.9} valid {:?} faces {}", mass_properties(&tool).volume, validate(&tool).err(), tool.faces.len());
    match subtract(&bar, &tool) {
        Ok(b) => println!("screw: {:.9} valid {:?} faces {}", mass_properties(&b).volume, validate(&b).err(), b.faces.len()),
        Err(e) => println!("screw: refused: {e}"),
    }
}
