//! Two equal holes in a block closer together than twice the fillet radius, both top rims filleted: the two fillets
//! meet in a ridge over the wall between them, their tori touching where their middle circles cross. Usage:
//! thin_wall_probe <hole radius> <centres apart> <fillet radius>
use coreshape::*;

fn main() {
    let a: Vec<f64> = std::env::args().skip(1).map(|x| x.parse().unwrap()).collect();
    let (hole, apart, r) = (a[0], a[1], a[2]);
    let (h, top) = (10.0, 10.0);
    let block = box_solid(&Frame { origin: v3(-30.0, -20.0, 0.0), ..Frame::WORLD }, 60.0, 40.0, h, 1).unwrap();
    let mut part = block;
    for x in [-apart / 2.0, apart / 2.0] {
        let c = cylinder(&Frame { origin: v3(x, 0.0, -1.0), ..Frame::WORLD }, hole, h + 2.0, 2).unwrap();
        part = subtract(&part, &c).unwrap();
    }
    let rims: Vec<usize> = (0..part.edges.len()).filter(|&e| { let m = part.edge_midpoint(e); (m.z - top).abs() < 1e-9 && m.x.abs() < 25.0 && m.y.abs() < 15.0 }).collect();
    println!("part {:.10} rim edges {}", mass_properties(&part).volume, rims.len());
    match fillet(&part, &rims, r, 3) {
        Ok(b) => {
            let mesh = tessellate(&b, &TessParams::for_size(b.aabb().diagonal())).map(|m| (m.open_edge_count(), m.volume())).unwrap();
            println!("filleted: {:.10} removed {:.10} valid {:?} open {} mesh {:.4} faces {}", mass_properties(&b).volume, mass_properties(&part).volume - mass_properties(&b).volume, validate(&b).err(), mesh.0, mesh.1, b.faces.len());
        }
        Err(e) => println!("refused: {e}"),
    }
}
