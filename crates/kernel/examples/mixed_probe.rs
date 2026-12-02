//! A convex fillet and a concave one meeting at a corner with the third edge left sharp: an L's inside corner and the edge
//! of its end along the floor. OpenCASCADE makes 11992.072263498 at radius 2 and 11982.898838832 at 3, its corner a patch
//! of its own. Usage: mixed_probe
use coreshape::profile::{Profile, Wire};
use coreshape::*;

fn main() {
    // Horizontal leg x 0..30, z -10..0; upright leg x -10..0, z -10..20; 20 deep along y.
    let outline = Wire::polygon(&[v2(-10.0, -10.0), v2(30.0, -10.0), v2(30.0, 0.0), v2(0.0, 0.0), v2(0.0, 20.0), v2(-10.0, 20.0)]);
    let frame = Frame::new(Vec3::ZERO, v3(0.0, -1.0, 0.0), Vec3::X);
    let l = extrude(&Profile::new(outline), &frame, -20.0, 1).unwrap();
    println!("L: {:.9} valid {:?}", mass_properties(&l).volume, validate(&l).err());
    let find = |f: &dyn Fn(Vec3) -> bool| (0..l.edges.len()).find(|&e| f(l.edge_midpoint(e))).unwrap();
    let inner = find(&|m| m.x.abs() < 1e-9 && m.z.abs() < 1e-9);
    let floor_end = find(&|m| m.y.abs() < 1e-9 && m.z.abs() < 1e-9 && m.x > 0.0);
    let wall_end = find(&|m| m.y.abs() < 1e-9 && m.x.abs() < 1e-9 && m.z > 0.0);
    for r in [2.0, 3.0] {
        for (what, edges) in [("inner and floor end", vec![inner, floor_end]), ("all three", vec![inner, floor_end, wall_end])] {
            match fillet(&l, &edges, r, 2) {
                Ok(b) => {
                    let mesh = tessellate(&b, &TessParams::for_size(b.aabb().diagonal())).map(|m| (m.open_edge_count(), m.volume())).unwrap();
                    println!("  r {r} {what}: {:.9} valid {:?} open {} mesh {:.4} faces {}", mass_properties(&b).volume, validate(&b).err(), mesh.0, mesh.1, b.faces.len());
                }
                Err(e) => println!("  r {r} {what}: refused: {e}"),
            }
        }
    }
}
