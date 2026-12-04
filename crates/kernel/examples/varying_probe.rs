//! A radius that varies, at a ball corner, past a crease, and running into edges with radii of their own, each against
//! a closed form where there is one. Usage: varying_probe
use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::*;

fn show(what: &str, got: Result<Body>, want: Option<f64>) -> Option<Body> {
    match got {
        Ok(b) => {
            let v = mass_properties(&b).volume;
            let mesh = tessellate(&b, &TessParams::for_size(b.aabb().diagonal())).map(|m| m.open_edge_count()).unwrap_or(usize::MAX);
            let off = want.map(|w| format!(" against {w:.9}, off by {:.1e}", (v - w) / w)).unwrap_or_default();
            println!("  {what}: {v:.9} valid {:?} open {mesh} faces {}{off}", validate(&b).err(), b.faces.len());
            Some(b)
        }
        Err(e) => {
            println!("  {what}: refused: {e}");
            None
        }
    }
}

fn main() {
    // A block's corner, each of its three edges going from 3 at the corner to 2 at its far end. Square faces, so each
    // section is exactly the ball's: what's taken off is the integral of (1 - pi/4) r^2 along each edge from where it meets
    // the corner's ball, 3 from the corner, to its end, with r in a straight line from 3 to 2 over that, and the corner,
    // the cube of 3 less the ball's eighth.
    let (a, b, c) = (40.0, 30.0, 20.0);
    let block = box_solid(&Frame::WORLD, a, b, c, 1).unwrap();
    let corner = v3(a, b, c);
    let at_corner: Vec<usize> = (0..block.edges.len()).filter(|&e| block.vertices[block.edges[e].v0].dist(corner) < 1e-9 || block.vertices[block.edges[e].v1].dist(corner) < 1e-9).collect();
    let k = 1.0 - PI / 4.0;
    let removed = k * (9.0 + 6.0 + 4.0) / 3.0 * ((a - 3.0) + (b - 3.0) + (c - 3.0)) + 27.0 * (1.0 - PI / 6.0);
    println!("== a block's corner, 3 at the corner to 2 at the far ends");
    show(
        "three edges",
        fillet_radii(&block, &[(at_corner.clone(), Radius::Along { stations: vec![(0.0, 3.0), (1.0, 2.0)], start: Some(corner) })], 2),
        Some(a * b * c - removed),
    );
    show(
        "three edges, 2 at the corner",
        fillet_radii(&block, &[(at_corner.clone(), Radius::Along { stations: vec![(0.0, 2.0), (1.0, 3.0)], start: Some(corner) })], 2),
        Some(a * b * c - k * (4.0 + 6.0 + 9.0) / 3.0 * ((a - 2.0) + (b - 2.0) + (c - 2.0)) - 8.0 * (1.0 - PI / 6.0)),
    );
    show(
        "three edges, measured from the far end",
        fillet_radii(&block, &[(at_corner.clone(), Radius::Along { stations: vec![(0.0, 3.0), (1.0, 2.0)], start: None })], 2),
        None,
    );

    // The three edges coming to the corner with radii of their own. One at R and the other two with r there: R's blend goes
    // first, and the others' run round its end, along an arc of R on the face across. Square faces all the way, so what's
    // taken off is the integral of (1 - pi/4) r^2 along each, and round the arc, by Pappus, its section's area by how far
    // its centroid goes: r (5/6 - pi/4) / (1 - pi/4) in from the arc.
    println!("== a block's corner, its edges coming to it with different radii");
    let edge = |d: Vec3| -> usize { *at_corner.iter().find(|&&e| (block.edge_midpoint(e) - corner).normalized().dot(d).abs() > 0.999).unwrap() };
    let (x, y, z) = (edge(Vec3::X), edge(Vec3::Y), edge(Vec3::Z));
    let law = |near: f64, far: f64| Radius::Along { stations: vec![(0.0, near), (1.0, far)], start: Some(corner) };
    let square = |a: f64, b: f64| k * (a * a + a * b + b * b) / 3.0;
    for (big, near, far) in [(3.0, 2.0, 1.0), (3.0, 1.0, 2.0), (2.5, 2.4, 2.4)] {
        let arc = PI / 2.0 * (big - near * (5.0 / 6.0 - PI / 4.0) / k) * k * near * near;
        let removed = k * big * big * a + square(near, far) * ((b - big) + (c - big)) + arc;
        let want = Some(a * b * c - removed);
        show(&format!("{big} and two from {near} to {far}"), fillet_radii(&block, &[(vec![x], law(big, big)), (vec![y], law(near, far)), (vec![z], law(near, far))], 2), want);
    }
    for (rx, ry, rz) in [(2.0, 3.0, 3.0), (1.0, 3.0, 3.0), (2.0, 2.5, 3.0), (3.0, 2.0, 1.0)] {
        show(&format!("{rx}, {ry} and {rz} there, 1.5 at the far ends"), fillet_radii(&block, &[(vec![x], law(rx, 1.5)), (vec![y], law(ry, 1.5)), (vec![z], law(rz, 1.5))], 2), None);
    }
    show("one set, from one edge's far end", fillet_radii(&block, &[(at_corner.clone(), Radius::Along { stations: vec![(0.0, 3.0), (1.0, 2.0)], start: Some(v3(0.0, b, c)) })], 2), None);

    // A rounded rectangle's rim, one straight side dipping from 2 to 1 halfway and back, the rest at 2: what's left differs
    // from the rim all at 2 by (1 - pi/4) times the integral of 4 - r^2 along that side, 5 L / 3.
    let path = PathBuilder::new(v2(5.0, 0.0)).line_to(v2(45.0, 0.0)).arc_to(v2(50.0, 5.0), v2(45.0, 5.0), true).line_to(v2(50.0, 25.0)).arc_to(v2(45.0, 30.0), v2(45.0, 25.0), true).line_to(v2(5.0, 30.0)).arc_to(v2(0.0, 25.0), v2(5.0, 25.0), true).line_to(v2(0.0, 5.0)).arc_to(v2(5.0, 0.0), v2(5.0, 5.0), true).close();
    let pad = extrude(&Profile::new(path), &Frame::WORLD, 10.0, 1).unwrap();
    let rim: Vec<usize> = (0..pad.edges.len()).filter(|&e| (pad.edge_midpoint(e).z - 10.0).abs() < 1e-9).collect();
    let side: Vec<usize> = rim.iter().copied().filter(|&e| { let m = pad.edge_midpoint(e); (m.y).abs() < 1e-9 }).collect();
    let rest: Vec<usize> = rim.iter().copied().filter(|e| !side.contains(e)).collect();
    println!("== a rounded rectangle's rim, one side dipping to 1");
    if let Some(all) = show("all at 2", fillet(&pad, &rim, 2.0, 2), None) {
        let base = mass_properties(&all).volume;
        let want = base + k * 5.0 * 40.0 / 3.0;
        show("the side dipping, the rest at 2", fillet_radii(&pad, &[(side.clone(), Radius::Along { stations: vec![(0.0, 2.0), (0.5, 1.0), (1.0, 2.0)], start: None }), (rest.clone(), Radius::Constant(2.0))], 2), Some(want));
        show("the same, the rest given first", fillet_radii(&pad, &[(rest.clone(), Radius::Constant(2.0)), (side.clone(), Radius::Along { stations: vec![(0.0, 2.0), (0.5, 1.0), (1.0, 2.0)], start: None })], 2), Some(want));
    }

    // A loft's rim at its round end, whose rails turn sharp a little way down: the chain is split at each to meet itself in
    // mitres, its radius still measured along the whole rim. Held at one radius it's the plain fillet exactly.
    let square = Profile::new(Wire::polygon(&[v2(-10.0, -10.0), v2(10.0, -10.0), v2(10.0, 10.0), v2(-10.0, 10.0)]));
    let circle = Profile::new(Wire::circle(v2(0.0, 0.0), 7.0));
    let lofted = loft(&[(&square, Frame::translation(Vec3::ZERO)), (&circle, Frame::translation(v3(0.0, 0.0, 20.0)))], 1).unwrap();
    let rim: Vec<usize> = (0..lofted.edges.len()).filter(|&e| (lofted.edge_midpoint(e).z - 20.0).abs() < 1e-9).collect();
    println!("== a loft's rim past its rails");
    let plain = show("plain at 1", fillet(&lofted, &rim, 1.0, 2), None).map(|b| mass_properties(&b).volume);
    show("along, held at 1", fillet_radii(&lofted, &[(rim.clone(), Radius::Along { stations: vec![(0.0, 1.0), (1.0, 1.0)], start: None })], 2), plain);
    show("along, 1 to 1.5 and back", fillet_radii(&lofted, &[(rim.clone(), Radius::Along { stations: vec![(0.0, 1.0), (0.5, 1.5), (1.0, 1.0)], start: None })], 2), None);
}
