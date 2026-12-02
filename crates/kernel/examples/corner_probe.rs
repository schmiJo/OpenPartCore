//! Corners where four or more blended edges meet, on convex polyhedra made from half-spaces. With every edge rounded at r,
//! a convex body becomes what balls of r inside it reach: the body moved in by r, grown by the ball. For a polyhedron the
//! body moved in is the half-spaces each moved in by r, and Steiner's formula gives the volume of it grown by the ball from
//! its volume, area, and edges' lengths and angles, all worked out here with none of the kernel's blending.
//! Usage: corner_probe [r]
use coreshape::profile::{Profile, Wire};
use coreshape::rolling::fillet_fitted;
use coreshape::*;

/// A convex polytope's vertices and, for each half-space n . x <= d that has a face, its vertices in order round it,
/// counterclockwise seen from outside.
fn polytope(planes: &[(Vec3, f64)]) -> (Vec<Vec3>, Vec<(usize, Vec<usize>)>) {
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
    let mut faces = Vec::new();
    for (i, (m, d)) in planes.iter().enumerate() {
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
        faces.push((i, on));
    }
    (points, faces)
}

/// The polytope as a solid: each face filled and all sewn together.
fn build(planes: &[(Vec3, f64)]) -> Body {
    let (points, faces) = polytope(planes);
    let sheets: Vec<Body> = faces
        .iter()
        .map(|(i, on)| {
            let m = planes[*i].0;
            let origin = points[on[0]];
            let frame = Frame::new(origin, m, (points[on[1]] - origin).normalized());
            let local: Vec<Vec2> = on.iter().map(|k| {
                let q = frame.to_local(points[*k]);
                v2(q.x, q.y)
            }).collect();
            fill(&Profile::new(Wire::polygon(&local)), &frame, 1).unwrap()
        })
        .collect();
    let refs: Vec<&Body> = sheets.iter().collect();
    sew(&refs, 1e-7).unwrap()
}

/// The volume of the polytope moved in by r and grown by a ball of r.
fn opened(planes: &[(Vec3, f64)], r: f64) -> f64 {
    let inner: Vec<(Vec3, f64)> = planes.iter().map(|(m, d)| (*m, d - r)).collect();
    let (points, faces) = polytope(&inner);
    let (mut volume, mut area, mut mean) = (0.0, 0.0, 0.0);
    for (i, on) in &faces {
        let (m, d) = inner[*i];
        let mut a = Vec3::ZERO;
        for k in 0..on.len() {
            a += points[on[k]].cross(points[on[(k + 1) % on.len()]]);
        }
        let a = a.dot(m) / 2.0;
        area += a;
        volume += d * a / 3.0;
    }
    for x in 0..faces.len() {
        for y in x + 1..faces.len() {
            let shared: Vec<usize> = faces[x].1.iter().copied().filter(|k| faces[y].1.contains(k)).collect();
            if shared.len() == 2 {
                let angle = inner[faces[x].0].0.dot(inner[faces[y].0].0).clamp(-1.0, 1.0).acos();
                mean += points[shared[0]].dist(points[shared[1]]) * angle / 2.0;
            }
        }
    }
    volume + area * r + mean * r * r + 4.0 * PI * r.powi(3) / 3.0
}

fn plane_through(a: Vec3, b: Vec3, c: Vec3, inside: Vec3) -> (Vec3, f64) {
    let mut n = (b - a).cross(c - a).normalized();
    if n.dot(inside - a) > 0.0 {
        n = -n;
    }
    (n, n.dot(a))
}

/// A block 20 by 20 by 10 with a pyramid on top up to `apex`.
fn pyramid_on_block(apex: Vec3) -> Vec<(Vec3, f64)> {
    let inside = v3(10.0, 10.0, 5.0);
    let base = [v3(0.0, 0.0, 10.0), v3(20.0, 0.0, 10.0), v3(20.0, 20.0, 10.0), v3(0.0, 20.0, 10.0)];
    let mut planes = vec![(-Vec3::Z, 0.0), (-Vec3::X, 0.0), (Vec3::X, 20.0), (-Vec3::Y, 0.0), (Vec3::Y, 20.0)];
    for k in 0..4 {
        planes.push(plane_through(base[k], base[(k + 1) % 4], apex, inside));
    }
    planes
}

fn octahedron(offsets: [f64; 8]) -> Vec<(Vec3, f64)> {
    tilted_octahedron(offsets, 0.0)
}

/// An octahedron with each face tilted a little by `tilt`, so that no two edges are in line.
fn tilted_octahedron(offsets: [f64; 8], tilt: f64) -> Vec<(Vec3, f64)> {
    let mut planes = Vec::new();
    let mut k = 0;
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                let w = k as f64;
                let n = v3(sx * (1.0 + tilt * (0.7 * w).sin()), sy * (1.0 + tilt * (1.3 * w + 1.0).sin()), sz * (1.0 + tilt * (2.1 * w + 2.0).sin()));
                planes.push((n.normalized(), offsets[k]));
                k += 1;
            }
        }
    }
    planes
}

fn show(what: &str, got: Result<Body>, want: Option<f64>) {
    match got {
        Ok(b) => {
            let v = mass_properties(&b).volume;
            let mesh = tessellate(&b, &TessParams::for_size(b.aabb().diagonal())).map(|m| m.open_edge_count()).unwrap_or(usize::MAX);
            let off = want.map(|w| format!(" against {w:.9}, off by {:.1e}", (v - w) / w)).unwrap_or_default();
            println!("  {what}: {v:.9} valid {:?} open {mesh} faces {}{off}", validate(&b).err(), b.faces.len());
        }
        Err(e) => println!("  {what}: refused: {e}"),
    }
}

fn main() {
    let r: f64 = std::env::args().nth(1).and_then(|a| a.parse().ok()).unwrap_or(1.0);
    let shapes = [
        ("pyramid on a block, apex centred", pyramid_on_block(v3(10.0, 10.0, 20.0))),
        ("pyramid on a block, apex off centre", pyramid_on_block(v3(7.0, 12.0, 22.0))),
        ("octahedron", octahedron([10.0; 8])),
        ("uneven octahedron", tilted_octahedron([10.0, 11.0, 9.5, 10.5, 10.2, 9.0, 11.5, 10.0], 0.15)),
        ("pyramid on a block, apex far off centre", pyramid_on_block(v3(3.0, 16.0, 25.0))),
    ];
    // Only the four ribs at the apex: OpenCASCADE rounds them at 1 to 5329.624744859, its corner a patch of its own.
    let planes = pyramid_on_block(v3(10.0, 10.0, 20.0));
    let body = build(&planes);
    let apex = v3(10.0, 10.0, 20.0);
    let ribs: Vec<usize> = (0..body.edges.len()).filter(|&e| body.vertices[body.edges[e].v0].dist(apex) < 1e-9 || body.vertices[body.edges[e].v1].dist(apex) < 1e-9).collect();
    println!("== the apex's four ribs alone, at 1");
    show("ribs", fillet(&body, &ribs, 1.0, 2), None);
    // A hollow inside a block, every edge of it concave: what's filled in is the hollow less what balls inside it reach.
    let hollow_planes = tilted_octahedron([6.0, 6.5, 5.5, 6.2, 6.1, 5.8, 6.4, 6.0], 0.15);
    let even = octahedron([6.0; 8]);
    for (name, planes) in [("an even octahedral hollow", &even), ("an uneven octahedral hollow", &hollow_planes)] {
        let block = box_solid(&Frame { origin: v3(-15.0, -15.0, -15.0), ..Frame::WORLD }, 30.0, 30.0, 30.0, 1).unwrap();
        let hollow = boolean::subtract(&block, &build(planes)).unwrap();
        let inside: Vec<usize> = (0..hollow.edges.len()).filter(|&e| hollow.edge_midpoint(e).norm() < 14.0).collect();
        let want = 27000.0 - opened(planes, r);
        println!("== {name}: {:.9} edges inside {}", mass_properties(&hollow).volume, inside.len());
        show("its edges", fillet(&hollow, &inside, r, 2), Some(want));
        show("its edges, fitted", fillet_fitted(&hollow, &inside, r, 2), Some(want));
    }
    for (name, planes) in &shapes {
        let body = build(planes);
        println!("== {name}: {:.9} valid {:?} faces {} edges {}", mass_properties(&body).volume, validate(&body).err(), body.faces.len(), body.edges.len());
        let all: Vec<usize> = (0..body.edges.len()).collect();
        let want = opened(planes, r);
        show("every edge", fillet(&body, &all, r, 2), Some(want));
        show("every edge, fitted", fillet_fitted(&body, &all, r, 2), Some(want));
    }
}
