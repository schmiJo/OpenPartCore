//! A second fillet of another radius after a first: a block's or spline pad's top rim, then its uprights and its bottom
//! rim at a smaller radius. Usage: second_radius_probe block|pad <rim r> <second r> [h]
use coreshape::profile::{PathBuilder, Profile};
use coreshape::spline::Spline;
use coreshape::*;

fn upright(b: &Body, e: usize) -> bool {
    let ed = &b.edges[e];
    let (p, q) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
    (p.x - q.x).abs() < 1e-9 && (p.y - q.y).abs() < 1e-9 && (p.z - q.z).abs() > 1e-6
}

fn flat_at(b: &Body, e: usize, z: f64) -> bool {
    let ed = &b.edges[e];
    let (p, q) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
    (p.z - z).abs() < 1e-9 && (q.z - z).abs() < 1e-9 && (b.edge_midpoint(e).z - z).abs() < 1e-9
}

fn show(what: &str, r: &Result<Body>) {
    match r {
        Ok(x) => {
            let mesh = tessellate(x, &TessParams::for_size(x.aabb().diagonal())).map(|m| (m.open_edge_count(), m.volume())).unwrap_or((usize::MAX, 0.0));
            println!("{what}: {:.10} valid {:?} open {} mesh {:.4} faces {}", mass_properties(x).volume, validate(x).err(), mesh.0, mesh.1, x.faces.len())
        }
        Err(e) => println!("{what}: refused: {e}"),
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let a: Vec<f64> = args[1..].iter().map(|x| x.parse().unwrap()).collect();
    let (big, small) = (a[0], a[1]);
    let h = a.get(2).copied().unwrap_or(if args[0] == "pad" { 12.0 } else { 20.0 });
    let b = if args[0] == "pad" {
        let s1 = Spline::through(&[v3(40.0, 0.0, 0.0), v3(46.0, 12.0, 0.0), v3(40.0, 25.0, 0.0)]).unwrap();
        let s2 = Spline::through(&[v3(0.0, 25.0, 0.0), v3(-5.0, 12.0, 0.0), v3(0.0, 0.0, 0.0)]).unwrap();
        let path = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(40.0, 0.0)).spline_to(s1).line_to(v2(0.0, 25.0)).spline_to(s2).close();
        extrude(&Profile::new(path), &Frame::WORLD, h, 1).unwrap()
    } else {
        box_solid(&Frame::WORLD, 40.0, 30.0, h, 1).unwrap()
    };
    let rim: Vec<usize> = (0..b.edges.len()).filter(|&e| flat_at(&b, e, h)).collect();
    let t = fillet(&b, &rim, big, 9).unwrap();
    let ups: Vec<usize> = (0..t.edges.len()).filter(|&e| upright(&t, e)).collect();
    let u = fillet(&t, &ups, small, 10);
    show("uprights", &u);
    if let Ok(u) = u {
        let bottom: Vec<usize> = (0..u.edges.len()).filter(|&e| flat_at(&u, e, 0.0)).collect();
        show("then the bottom", &fillet(&u, &bottom, small, 11));
    }
}
