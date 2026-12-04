//! Pictures of the fillet work of 2026-12-02: a second radius after a first, four fillets at a pyramid's tip, a convex
//! and a concave fillet with the third edge sharp, fillets meeting over a thin wall, and the screw's thread. And of 2026-12-04:
//! corners no ball fits, where ridges meet valleys, with different radii, and with some edges left sharp.
//! Usage: fillet_pictures <output directory>
use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::spline::Spline;
use coreshape::*;
use coreshape_render::*;

fn polytope_solid(planes: &[(Vec3, f64)]) -> Body {
    let mut points: Vec<Vec3> = Vec::new();
    let n = planes.len();
    for i in 0..n {
        for j in i + 1..n {
            for k in j + 1..n {
                let (a, b, c) = (planes[i].0, planes[j].0, planes[k].0);
                let det = a.dot(b.cross(c));
                if det.abs() < 1e-12 {
                    continue;
                }
                let p = (b.cross(c) * planes[i].1 + c.cross(a) * planes[j].1 + a.cross(b) * planes[k].1) / det;
                if planes.iter().all(|(m, d)| m.dot(p) <= d + 1e-9) && !points.iter().any(|q| q.dist(p) < 1e-9) {
                    points.push(p);
                }
            }
        }
    }
    let mut sheets = Vec::new();
    for (m, d) in planes {
        let mut on: Vec<usize> = (0..points.len()).filter(|&k| (m.dot(points[k]) - d).abs() < 1e-9).collect();
        if on.len() < 3 {
            continue;
        }
        let mid = on.iter().fold(Vec3::ZERO, |s, k| s + points[*k]) / on.len() as f64;
        let x = (points[on[0]] - mid).normalized();
        let y = m.cross(x);
        on.sort_by(|a, b| {
            let (p, q) = (points[*a] - mid, points[*b] - mid);
            p.dot(y).atan2(p.dot(x)).total_cmp(&q.dot(y).atan2(q.dot(x)))
        });
        let origin = points[on[0]];
        let frame = Frame::new(origin, *m, (points[on[1]] - origin).normalized());
        let local: Vec<Vec2> = on.iter().map(|k| { let q = frame.to_local(points[*k]); v2(q.x, q.y) }).collect();
        sheets.push(fill(&Profile::new(Wire::polygon(&local)), &frame, 1).unwrap());
    }
    let refs: Vec<&Body> = sheets.iter().collect();
    sew(&refs, 1e-7).unwrap()
}

fn main() {
    let dir = std::env::args().nth(1).expect("output directory");
    std::fs::create_dir_all(&dir).unwrap();
    let save = |name: &str, body: &Body, view: View| {
        let image = render(body, &Options { width: 1000, height: 750, view, colors: Colors::ByFace, ..Options::default() }).unwrap();
        std::fs::write(format!("{dir}/{name}.png"), image.to_png()).unwrap();
        println!("{name}: {:.6}", mass_properties(body).volume);
    };
    let flat_at = |b: &Body, z: f64| -> Vec<usize> {
        (0..b.edges.len()).filter(|&e| { let ed = &b.edges[e]; let (p, q) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1)); (p.z - z).abs() < 1e-9 && (q.z - z).abs() < 1e-9 && (b.edge_midpoint(e).z - z).abs() < 1e-9 }).collect()
    };
    let upright = |b: &Body| -> Vec<usize> {
        (0..b.edges.len()).filter(|&e| { let ed = &b.edges[e]; let (p, q) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1)); (p.x - q.x).abs() < 1e-9 && (p.y - q.y).abs() < 1e-9 && (p.z - q.z).abs() > 1e-6 }).collect()
    };
    // A spline pad's top rim at 2, then its uprights and bottom at 1.5.
    let s1 = Spline::through(&[v3(40.0, 0.0, 0.0), v3(46.0, 12.0, 0.0), v3(40.0, 25.0, 0.0)]).unwrap();
    let s2 = Spline::through(&[v3(0.0, 25.0, 0.0), v3(-5.0, 12.0, 0.0), v3(0.0, 0.0, 0.0)]).unwrap();
    let path = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(40.0, 0.0)).spline_to(s1).line_to(v2(0.0, 25.0)).spline_to(s2).close();
    let pad = extrude(&Profile::new(path), &Frame::WORLD, 12.0, 1).unwrap();
    let top = fillet(&pad, &flat_at(&pad, 12.0), 2.0, 2).unwrap();
    let ups = fillet(&top, &upright(&top), 1.5, 3).unwrap();
    let done = fillet(&ups, &flat_at(&ups, 0.0), 1.5, 4).unwrap();
    save("1_second_radius", &done, View::Orbit { azimuth: -30.0, elevation: 32.0 });
    // A pyramid on a block, its tip off centre, every edge at 2.
    let apex = v3(7.0, 12.0, 22.0);
    let inside = v3(10.0, 10.0, 5.0);
    let base = [v3(0.0, 0.0, 10.0), v3(20.0, 0.0, 10.0), v3(20.0, 20.0, 10.0), v3(0.0, 20.0, 10.0)];
    let mut planes = vec![(-Vec3::Z, 0.0), (-Vec3::X, 0.0), (Vec3::X, 20.0), (-Vec3::Y, 0.0), (Vec3::Y, 20.0)];
    for k in 0..4 {
        let (a, b) = (base[k], base[(k + 1) % 4]);
        let mut n = (b - a).cross(apex - a).normalized();
        if n.dot(inside - a) > 0.0 {
            n = -n;
        }
        planes.push((n, n.dot(a)));
    }
    let pyramid = polytope_solid(&planes);
    let all: Vec<usize> = (0..pyramid.edges.len()).collect();
    save("2_four_at_a_corner", &fillet(&pyramid, &all, 2.0, 2).unwrap(), View::Orbit { azimuth: -40.0, elevation: 35.0 });
    // An L's inside corner and its end's floor edge, the end's upright edge left sharp.
    let outline = Wire::polygon(&[v2(-10.0, -10.0), v2(30.0, -10.0), v2(30.0, 0.0), v2(0.0, 0.0), v2(0.0, 20.0), v2(-10.0, 20.0)]);
    let l = extrude(&Profile::new(outline), &Frame::new(Vec3::ZERO, v3(0.0, -1.0, 0.0), Vec3::X), -20.0, 1).unwrap();
    let find = |f: &dyn Fn(Vec3) -> bool| (0..l.edges.len()).find(|&e| f(l.edge_midpoint(e))).unwrap();
    let inner = find(&|m| m.x.abs() < 1e-9 && m.z.abs() < 1e-9);
    let floor_end = find(&|m| m.y.abs() < 1e-9 && m.z.abs() < 1e-9 && m.x > 0.0);
    save("3_convex_and_concave", &fillet(&l, &[inner, floor_end], 3.0, 2).unwrap(), View::Orbit { azimuth: -20.0, elevation: 20.0 });
    // Two holes 1.5 apart, their rims at 2, meeting in a ridge.
    let mut part = box_solid(&Frame { origin: v3(-20.0, -12.0, 0.0), ..Frame::WORLD }, 40.0, 24.0, 8.0, 1).unwrap();
    for x in [-5.0, 5.0] {
        part = subtract(&part, &cylinder(&Frame { origin: v3(x, 0.0, -1.0), ..Frame::WORLD }, 4.25, 10.0, 2).unwrap()).unwrap();
    }
    let rims: Vec<usize> = (0..part.edges.len()).filter(|&e| { let m = part.edge_midpoint(e); (m.z - 8.0).abs() < 1e-9 && m.x.abs() < 15.0 && m.y.abs() < 10.0 }).collect();
    save("4_thin_wall", &fillet(&part, &rims, 2.0, 3).unwrap(), View::Orbit { azimuth: -10.0, elevation: 45.0 });
    // The screw demo's thread at [9.5, 40, 6, 1].
    let bar = cylinder(&Frame::WORLD, 9.5, 40.0, 1).unwrap();
    let rect = Wire::polygon(&[v2(8.5, -9.0), v2(10.5, -9.0), v2(10.5, -6.0), v2(8.5, -6.0)]);
    let tool = helix(&Profile::new(rect), &Frame::new(Vec3::ZERO, v3(0.0, -1.0, 0.0), Vec3::X), &Helix { origin: Vec3::ZERO, axis: Vec3::Z, pitch: 6.0, turns: 40.0 / 6.0 + 2.0, left_handed: false }, 2).unwrap();
    save("5_screw", &subtract(&bar, &tool).unwrap(), View::Orbit { azimuth: -30.0, elevation: 15.0 });
    // Steps 15, 10, 10 and 5 high round one point, three convex edges and three concave ones, all at 2, and each at its own.
    let slab = |x: f64, y: f64, z: f64| box_solid(&Frame::translation(v3(x, y, 0.0)), 10.0, 10.0, z, 1).unwrap();
    let steps = [(-10.0, 0.0, 10.0), (0.0, -10.0, 10.0), (-10.0, -10.0, 5.0)].iter().fold(slab(0.0, 0.0, 15.0), |b, (x, y, z)| union(&b, &slab(*x, *y, *z)).unwrap());
    let at = |b: &Body, p: Vec3| -> Vec<usize> { (0..b.edges.len()).filter(|&e| { let ed = &b.edges[e]; ed.curve.eval(ed.t0).dist(p) < 1e-9 || ed.curve.eval(ed.t1).dist(p) < 1e-9 }).collect() };
    let here = at(&steps, v3(0.0, 0.0, 10.0));
    let view = View::Orbit { azimuth: -135.0, elevation: 35.0 };
    save("6_ridges_and_valleys", &fillet(&steps, &here, 2.0, 2).unwrap(), view);
    let each: Vec<(Vec<usize>, Radius)> = here.iter().enumerate().map(|(k, e)| (vec![*e], Radius::Constant(1.0 + 0.4 * k as f64))).collect();
    save("7_a_radius_each", &fillet_radii(&steps, &each, 2).unwrap(), view);
    // Gables crossing: ridges and valleys meeting at the top.
    let gable = |a: f64, from: f64| -> Body {
        let d = v3(a.cos(), a.sin(), 0.0);
        let frame = Frame { origin: d * from, x: Vec3::Z.cross(d), y: Vec3::Z, z: d };
        extrude(&Profile::new(Wire::polygon(&[v2(-10.0, 0.0), v2(10.0, 0.0), v2(0.0, 10.0)])), &frame, 20.0 - from, 1).unwrap()
    };
    let half = std::f64::consts::PI / 2.0;
    let roof = union(&union(&gable(0.0, -20.0), &gable(half, 0.0)).unwrap(), &gable(-half, 0.0)).unwrap();
    save("8_roof", &fillet(&roof, &at(&roof, v3(0.0, 0.0, 10.0)), 1.5, 2).unwrap(), View::Orbit { azimuth: -25.0, elevation: 40.0 });
    // A tip between four cylinders, two edges across from each other picked and the others left sharp.
    let tip = v3(0.0, 0.0, 12.0);
    let solid = (0..4).fold(box_solid(&Frame::translation(v3(-15.0, -15.0, 0.0)), 30.0, 30.0, 14.0, 1).unwrap(), |b, k| {
        let d = v3((half * k as f64).cos(), (half * k as f64).sin(), 0.0);
        let m = (d * 1.2 + Vec3::Z).normalized();
        let axis = Vec3::Z.cross(d);
        intersect(&b, &cylinder(&Frame::new(tip - m * 40.0 - axis * 60.0, axis, d), 40.0, 120.0, 10 + k).unwrap()).unwrap()
    });
    let mut round = at(&solid, tip);
    round.sort_by(|a, b| { let way = |e: usize| { let m = solid.edge_midpoint(e); m.y.atan2(m.x) }; way(*a).total_cmp(&way(*b)) });
    save("9_some_left_sharp", &fillet(&solid, &[round[0], round[2]], 1.0, 50).unwrap(), View::Orbit { azimuth: -20.0, elevation: 40.0 });
}
