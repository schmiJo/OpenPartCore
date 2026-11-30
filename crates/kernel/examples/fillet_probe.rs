//! Fitted fillets on the corners people meet, against the exact route where it has an answer. Usage: fillet_probe
//! Prints, for each case, what each route did: a volume, or the reason it refused.
use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::rolling::{chamfer_fitted, fillet_fitted};
use coreshape::spline::Spline;
use coreshape::*;
use std::time::Instant;

fn outcome(r: Result<Body>) -> String {
    match r {
        Ok(b) => {
            let valid = validate(&b).is_ok();
            let mesh = tessellate(&b, &TessParams::for_size(b.aabb().diagonal()));
            let closed = mesh.as_ref().map(|m| m.open_edge_count() == 0).unwrap_or(false);
            let v = mass_properties(&b).volume;
            let mv = mesh.map(|m| m.volume()).unwrap_or(f64::NAN);
            format!("volume {v:.6} (mesh {mv:.3}){}{}, {} faces", if valid { "" } else { " INVALID" }, if closed { "" } else { " OPEN MESH" }, b.faces.len())
        }
        Err(e) => format!("refused: {e}"),
    }
}

fn try_case(name: &str, body: &Body, edges: &[usize], r: f64) {
    let t = Instant::now();
    let exact = outcome(fillet(body, edges, r, 9));
    let t1 = t.elapsed().as_secs_f64();
    let t = Instant::now();
    let fitted = outcome(fillet_fitted(body, edges, r, 9));
    let t2 = t.elapsed().as_secs_f64();
    println!("== {name} ({} edges, r {r})\n   fillet:        {exact} [{t1:.2}s]\n   fillet_fitted: {fitted} [{t2:.2}s]", edges.len());
}

fn edges_where(b: &Body, f: impl Fn(Vec3) -> bool) -> Vec<usize> {
    (0..b.edges.len()).filter(|&e| f(b.edge_midpoint(e))).collect()
}

fn main() {
    let only: Option<String> = std::env::args().nth(1);
    let want = |n: &str| only.as_ref().map_or(true, |o| n.contains(o.as_str()));
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let near = |p: Vec3, q: Vec3| p.dist(q) < 1e-6;
    if want("box") {
        // Two top edges at the corner (40, 30, 20), the upright left sharp.
        let two = edges_where(&b, |m| near(m, v3(20.0, 30.0, 20.0)) || near(m, v3(40.0, 15.0, 20.0)));
        try_case("box: two edges at a corner", &b, &two, 3.0);
        let three = edges_where(&b, |m| near(m, v3(20.0, 30.0, 20.0)) || near(m, v3(40.0, 15.0, 20.0)) || near(m, v3(40.0, 30.0, 10.0)));
        try_case("box: three edges at a corner", &b, &three, 3.0);
        let top: Vec<usize> = edges_where(&b, |m| (m.z - 20.0).abs() < 1e-9);
        try_case("box: the top rim", &b, &top, 3.0);
        let all: Vec<usize> = (0..b.edges.len()).collect();
        try_case("box: every edge", &b, &all, 3.0);
    }
    if want("cliff") {
        // A boss so near the plate's edge that its base fillet would run off the plate: OpenCASCADE rolls over the edge,
        // adding 348.1 to the part.
        let plate = box_solid(&Frame { origin: v3(-30.0, -30.0, 0.0), ..Frame::WORLD }, 60.0, 60.0, 10.0, 1).unwrap();
        let boss = cylinder(&Frame::new(v3(-18.0, 0.0, 10.0), Vec3::Z, Vec3::X), 10.0, 10.0, 2).unwrap();
        let part = boolean::union(&plate, &boss).unwrap();
        let base = edges_where(&part, |m| (m.z - 10.0).abs() < 1e-9 && ((m.x + 18.0).hypot(m.y) - 10.0).abs() < 1e-6);
        let before = mass_properties(&part).volume;
        println!("== cliff: boss near the edge, base ({} edges), before {before:.4}", base.len());
        println!("   fillet:        {}", outcome(fillet(&part, &base, 5.0, 9)));
        println!("   fillet_fitted: {}", outcome(fillet_fitted(&part, &base, 5.0, 9)));
        // Far from the edge, where the exact route's torus is exact.
        let plate = box_solid(&Frame { origin: v3(-40.0, -30.0, 0.0), ..Frame::WORLD }, 70.0, 60.0, 10.0, 1).unwrap();
        let part = boolean::union(&plate, &boss).unwrap();
        let base = edges_where(&part, |m| (m.z - 10.0).abs() < 1e-9 && ((m.x + 18.0).hypot(m.y) - 10.0).abs() < 1e-6);
        let before = mass_properties(&part).volume;
        let after = mass_properties(&fillet(&part, &base, 5.0, 9).unwrap()).volume;
        println!("== boss far from the edge: the exact route adds {:.6}", after - before);
    }
    if want("chamfer") {
        let all: Vec<usize> = (0..b.edges.len()).collect();
        let rim = edges_where(&b, |m| (m.z - 20.0).abs() < 1e-9);
        for (name, edges) in [("box rim", rim), ("box every edge", all)] {
            println!("== chamfer {name}\n   chamfer:        {}\n   chamfer_fitted: {}", outcome(chamfer(&b, &edges, 2.0, 9)), outcome(chamfer_fitted(&b, &edges, 2.0, 9)));
        }
    }
    if want("notch") {
        // A round notch out of a block's upright corner: the top's arc meets straight edges at corners.
        let rod = cylinder(&Frame::new(v3(40.0, 30.0, -1.0), Vec3::Z, Vec3::X), 8.0, 22.0, 2).unwrap();
        let n = boolean::subtract(&b, &rod).unwrap();
        let top = edges_where(&n, |m| (m.z - 20.0).abs() < 1e-9);
        try_case("notch: the top rim", &n, &top, 2.0);
        let all: Vec<usize> = (0..n.edges.len()).collect();
        try_case("notch: every edge", &n, &all, 2.0);
        // A boss on top, its base and top rims, and a hole through it.
        let boss = cylinder(&Frame::new(v3(20.0, 15.0, 20.0), Vec3::Z, Vec3::X), 6.0, 10.0, 3).unwrap();
        let bb = boolean::union(&b, &boss).unwrap();
        let all: Vec<usize> = (0..bb.edges.len()).collect();
        try_case("boss: every edge", &bb, &all, 1.5);
    }
    if want("wedge") {
        // A block with one wall slanted, so its top meets that wall at another angle than the upright ones.
        let wire = Wire::polygon(&[v2(0.0, 0.0), v2(40.0, 0.0), v2(30.0, 20.0), v2(0.0, 20.0)]);
        let w = extrude(&Profile::new(wire), &Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X), 30.0, 1).unwrap();
        let top = edges_where(&w, |m| (m.z - 20.0).abs() < 1e-9);
        try_case("wedge: the top rim", &w, &top, 3.0);
        let two = edges_where(&w, |m| (m.z - 20.0).abs() < 1e-9 && (m.y.abs() < 1e-9 || (m.x - 30.0).abs() < 1e-9));
        try_case("wedge: two top edges at a slanted corner", &w, &two, 3.0);
        let all: Vec<usize> = (0..w.edges.len()).collect();
        try_case("wedge: every edge", &w, &all, 2.0);
        println!("== chamfer wedge every edge\n   chamfer:        {}\n   chamfer_fitted: {}", outcome(chamfer(&w, &all, 2.0, 9)), outcome(chamfer_fitted(&w, &all, 2.0, 9)));
    }
    if want("pad") {
        // An outline of two lines and two splines, extruded: its top rim and its uprights.
        let s1 = Spline::through(&[v3(40.0, 0.0, 0.0), v3(46.0, 12.0, 0.0), v3(40.0, 25.0, 0.0)]).unwrap();
        let s2 = Spline::through(&[v3(0.0, 25.0, 0.0), v3(-5.0, 12.0, 0.0), v3(0.0, 0.0, 0.0)]).unwrap();
        let path = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(40.0, 0.0)).spline_to(s1).line_to(v2(0.0, 25.0)).spline_to(s2).close();
        let pad = extrude(&Profile::new(path), &Frame::WORLD, 12.0, 1).unwrap();
        let top = edges_where(&pad, |m| (m.z - 12.0).abs() < 1e-9);
        try_case("pad: one spline edge on top", &pad, &top[..1], 2.0);
        try_case("pad: the top rim", &pad, &top, 2.0);
        let up = edges_where(&pad, |m| (m.z - 6.0).abs() < 1e-9);
        try_case("pad: the uprights", &pad, &up, 2.0);
        let mut both = top.clone();
        both.extend(up);
        try_case("pad: top rim and uprights", &pad, &both, 2.0);
        let all: Vec<usize> = (0..pad.edges.len()).collect();
        try_case("pad: every edge", &pad, &all, 2.0);
        println!("== chamfer pad every edge\n   chamfer:        {}\n   chamfer_fitted: {}", outcome(chamfer(&pad, &all, 1.5, 9)), outcome(chamfer_fitted(&pad, &all, 1.5, 9)));
    }
    if want("tee") {
        for branch in [25.0, 18.0] {
            let main = cylinder(&Frame::new(v3(-60.0, 0.0, 0.0), Vec3::X, Vec3::Y), 25.0, 120.0, 1).unwrap();
            let up = cylinder(&Frame::WORLD, branch, 70.0, 2).unwrap();
            let tee = boolean::union(&main, &up).unwrap();
            let crotch = edges_where(&tee, |m| ((m.y * m.y + m.z * m.z).sqrt() - 25.0).abs() < 1e-6 && ((m.x * m.x + m.y * m.y).sqrt() - branch).abs() < 1e-6);
            try_case(&format!("tee: branch {branch} on 25"), &tee, &crotch, 5.0);
        }
    }
    if want("reflex") {
        let wire = Wire::polygon(&[v2(0.0, 0.0), v2(40.0, 0.0), v2(40.0, 15.0), v2(15.0, 15.0), v2(15.0, 40.0), v2(0.0, 40.0)]);
        let l = extrude(&Profile::new(wire), &Frame::WORLD, 10.0, 1).unwrap();
        let e = edges_where(&l, |m| near(m, v3(27.5, 15.0, 10.0)));
        try_case("L plate: top edge ending at the reflex corner", &l, &e, 3.0);
    }
    if want("boss") {
        // A boss over the box's edge: its base runs off the top onto the side.
        let boss = cylinder(&Frame::new(v3(38.0, 15.0, 0.0), Vec3::Z, Vec3::X), 6.0, 28.0, 2).unwrap();
        let part = boolean::union(&b, &boss).unwrap();
        let base = edges_where(&part, |m| (m.z - 20.0).abs() < 1e-9 && ((m.x - 38.0).hypot(m.y - 15.0) - 6.0).abs() < 1e-6);
        try_case("boss over an edge: its base", &part, &base, 1.5);
        // A slanted cylinder through a box, whose ellipse rims meet the box's faces.
        let rod = cylinder(&Frame::new(v3(20.0, -10.0, 10.0), v3(0.0, 1.0, 0.3).normalized(), Vec3::X), 5.0, 60.0, 3).unwrap();
        let drilled = boolean::subtract(&b, &rod).unwrap();
        let rims = edges_where(&drilled, |m| ((m.x - 20.0).hypot(0.0) - 5.0).abs() < 50.0 && (m.y.abs() < 1e-9 || (m.y - 30.0).abs() < 1e-9) && (m.z - 10.0).abs() < 8.0);
        try_case("slanted hole: its rims", &drilled, &rims, 1.0);
    }
}
