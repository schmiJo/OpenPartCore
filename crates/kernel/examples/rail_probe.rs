//! The rim of a square-to-circle loft at the circle end, whose rails are smooth only right at the rim: filleted here and
//! written out for OpenCASCADE. Usage: rail_probe <out folder>
use coreshape::profile::{Profile, Wire};
use coreshape::rolling::{chamfer_fitted, fillet_fitted};
use coreshape::*;

fn main() {
    let out = std::env::args().nth(1).expect("out folder");
    let at = |z: f64| Frame::translation(v3(0.0, 0.0, z));
    let cases: Vec<(&str, Profile, f64)> = vec![
        ("square", Profile::new(Wire::polygon(&[v2(-10.0, -10.0), v2(10.0, -10.0), v2(10.0, 10.0), v2(-10.0, 10.0)])), 0.0),
        ("turned", Profile::new(Wire::polygon(&[v2(-10.0, -10.0), v2(10.0, -10.0), v2(10.0, 10.0), v2(-10.0, 10.0)])), 0.3),
    ];
    for (name, square, turn) in cases {
        let circle = Profile::new(Wire::circle(v2(0.0, 0.0), 7.0));
        let top = Frame::new(v3(0.0, 0.0, 20.0), Vec3::Z, v3(turn.cos(), turn.sin(), 0.0));
        let b = loft(&[(&square, at(0.0)), (&circle, top)], 1).unwrap();
        let rim: Vec<usize> = (0..b.edges.len()).filter(|&e| (b.edge_midpoint(e).z - 20.0).abs() < 1e-9).collect();
        std::fs::write(format!("{out}/{name}.step"), export::step::write_step(&b, name)).unwrap();
        // Where a ball of radius r under the top, touching one face beside a rail, touches that face right on the rail: the
        // point on the rail whose ball centre, r in from that face, is r under the top. For each face beside each rail.
        let uses = b.edge_uses();
        for (g, e) in b.edges.iter().enumerate() {
            let (p0, p1) = (e.curve.eval(e.t0), e.curve.eval(e.t1));
            if (p0.z - 20.0).abs().min((p1.z - 20.0).abs()) > 1e-9 || (p0.z - p1.z).abs() < 1.0 || p0.x.max(p1.x) < 3.0 || p0.y.max(p1.y) < -1.0 {
                continue;
            }
            for r in [0.5f64, 1.0, 2.0] {
                let mut found = Vec::new();
                for u in &uses[g] {
                    let f = &b.faces[u.0];
                    let h = |t: f64| {
                        let p = e.curve.eval(t);
                        let n = f.surface.normal(p) * if f.flipped { -1.0 } else { 1.0 };
                        (p - n * r).z - (20.0 - r)
                    };
                    // From the top end down, the first change of sign.
                    let top = if (p0.z - 20.0).abs() < 1e-9 { e.t0 } else { e.t1 };
                    let bottom = if top == e.t0 { e.t1 } else { e.t0 };
                    let mut a = top;
                    let mut fa = h(a);
                    for k in 1..=2000 {
                        let t = top + (bottom - top) * k as f64 / 2000.0;
                        let ft = h(t);
                        if fa * ft <= 0.0 {
                            let (mut x, mut y) = (a, t);
                            for _ in 0..80 {
                                let m = (x + y) / 2.0;
                                if h(m) * fa <= 0.0 { y = m } else { x = m }
                            }
                            found.push((u.0, e.curve.eval((x + y) / 2.0)));
                            break;
                        }
                        a = t;
                        fa = ft;
                    }
                }
                println!("  rail {g} r {r}: {:?}", found.iter().map(|(f, p)| format!("face {f} at ({:.5}, {:.5}, {:.5})", p.x, p.y, p.z)).collect::<Vec<_>>());
            }
        }
        println!("{name}: body {:.9}, {} rim edges, {} faces", mass_properties(&b).volume, rim.len(), b.faces.len());
        let radii: Vec<f64> = std::env::var("RADII").map(|x| x.split(',').map(|y| y.parse().unwrap()).collect()).unwrap_or(vec![0.5, 1.0, 2.0]);
        for &r in &radii {
            for (kind, res) in [("fillet", fillet_fitted(&b, &rim, r, 2)), ("chamfer", chamfer_fitted(&b, &rim, r, 2))] {
                match res {
                    Ok(x) => {
                        let ok = validate(&x).is_ok();
                        let mesh = tessellate(&x, &TessParams::for_size(x.aabb().diagonal())).unwrap();
                        let fine = tessellate(&x, &TessParams::for_size(x.aabb().diagonal() * 0.1)).unwrap();
                        println!("  {kind} {r}: {:.9} valid {ok} open {} mesh {:.6} fine {:.6} faces {}", mass_properties(&x).volume, mesh.open_edge_count(), mesh.volume(), fine.volume(), x.faces.len());
                        std::fs::write(format!("{out}/{name}_{kind}_{r}.step"), export::step::write_step(&x, name)).unwrap();
                    }
                    Err(e) => println!("  {kind} {r}: refused: {e}"),
                }
            }
        }
    }
}
