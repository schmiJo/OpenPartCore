//! Corners of four or more edges with only some of them blended, with convex and concave ones mixed, or chamfered.
//! Usage: partial_probe [r]
use coreshape::profile::{Profile, Wire};
use coreshape::rolling::{chamfer_fitted, fillet_fitted};
use coreshape::*;

fn at(b: &Body, e: usize, p: Vec3) -> bool {
    b.vertices[b.edges[e].v0].dist(p) < 1e-9 || b.vertices[b.edges[e].v1].dist(p) < 1e-9
}

fn show(what: &str, base: f64, got: Result<Body>) {
    match got {
        Ok(b) => println!("    {what}: {:+.9} valid {:?} faces {}", mass_properties(&b).volume - base, validate(&b).err(), b.faces.len()),
        Err(e) => println!("    {what}: refused: {}", e.to_string().chars().take(170).collect::<String>()),
    }
}

fn slab(x0: f64, x1: f64, y0: f64, y1: f64, z: f64) -> Body {
    box_solid(&Frame::translation(v3(x0, y0, 0.0)), x1 - x0, y1 - y0, z, 1).unwrap()
}

fn pyramid(sides: usize) -> Body {
    let base: Vec<Vec2> = (0..sides).map(|k| {
        let a = TAU * (k as f64 + 0.5) / sides as f64;
        v2(10.0 * a.cos(), 10.0 * a.sin())
    }).collect();
    let tip = v3(0.0, 0.0, 12.0);
    let mut sheets = vec![fill(&Profile::new(Wire::polygon(&base)), &Frame::WORLD, 1).unwrap()];
    for k in 0..sides {
        let (a, b) = (base[k], base[(k + 1) % sides]);
        let (a, b) = (v3(a.x, a.y, 0.0), v3(b.x, b.y, 0.0));
        let n = (b - a).cross(tip - a).normalized();
        let frame = Frame::new(a, n, (b - a).normalized());
        let l = |p: Vec3| { let q = frame.to_local(p); v2(q.x, q.y) };
        sheets.push(fill(&Profile::new(Wire::polygon(&[l(a), l(b), l(tip)])), &frame, 1).unwrap());
    }
    let refs: Vec<&Body> = sheets.iter().collect();
    sew(&refs, 1e-7).unwrap()
}

fn main() {
    let r: f64 = std::env::args().nth(1).and_then(|a| a.parse().ok()).unwrap_or(1.0);
    let steps = {
        let a = slab(0.0, 10.0, 0.0, 10.0, 15.0);
        let b = union(&a, &slab(-10.0, 0.0, 0.0, 10.0, 10.0)).unwrap();
        let c = union(&b, &slab(0.0, 10.0, -10.0, 0.0, 10.0)).unwrap();
        union(&c, &slab(-10.0, 0.0, -10.0, 0.0, 5.0)).unwrap()
    };
    let shapes = [("pyramid of 4", pyramid(4), v3(0.0, 0.0, 12.0)), ("pyramid of 5", pyramid(5), v3(0.0, 0.0, 12.0)), ("steps", steps, v3(0.0, 0.0, 10.0))];
    for (name, b, p) in &shapes {
        let base = mass_properties(b).volume;
        let here: Vec<usize> = (0..b.edges.len()).filter(|&e| at(b, e, *p)).collect();
        println!("== {name}: volume {base:.6}, valid {:?}, {} edges at the corner", validate(b).err(), here.len());
        for (i, e) in here.iter().enumerate() {
            let m = b.edge_midpoint(*e) - *p;
            println!("  edge {i} goes ({:.2}, {:.2}, {:.2})", m.x, m.y, m.z);
        }
        for mask in 1u32..(1 << here.len()) {
            let pick: Vec<usize> = (0..here.len()).filter(|i| mask >> i & 1 == 1).collect();
            // One of each kind by turning: the first picked is edge 0 or 1.
            if pick[0] > 1 || (here.len() > 5 && pick.len() > 3 && pick.len() < 6) {
                continue;
            }
            let edges: Vec<usize> = pick.iter().map(|i| here[*i]).collect();
            println!("  {pick:?}");
            show("fillet", base, fillet(b, &edges, r, 2));
            show("fillet, fitted", base, fillet_fitted(b, &edges, r, 2));
            show("chamfer", base, chamfer(b, &edges, r, 2));
            show("chamfer, fitted", base, chamfer_fitted(b, &edges, r, 2));
        }
    }
}
