//! Extruding flat faces bounded by curves the kernel holds as samples: the rims of a shelled square-to-round duct, and a flat
//! cut through a torus. Areas come from places found with none of the fitting: by how far they are from the wall outside
//! them, or in closed form.

use coreshape::boolean::boolean;
use coreshape::profile::{PathBuilder, Profile, SegGeom, Wire};
use coreshape::*;

const T: f64 = 3.0;

fn at(z: f64) -> Frame {
    Frame { origin: v3(0.0, 0.0, z), ..Frame::WORLD }
}

/// A circle drawn as four quarter arcs, whose joints the loft's corners go to: at 0, 90, 180 and 270 degrees, where these
/// tests need the walls to stand upright. A whole circle is met straight out from the corners instead.
fn quartered(r: f64) -> Profile {
    let (o, places) = (v2(0.0, 0.0), [v2(0.0, r), v2(-r, 0.0), v2(0.0, -r), v2(r, 0.0)]);
    Profile::new(places.into_iter().fold(PathBuilder::new(v2(r, 0.0)), |path, p| path.arc_to(p, o, true)).close())
}

/// A duct from 120 by 80 to a circle of radius 40, 100 up, before and after it's hollowed.
fn duct(place: &Frame) -> (Body, Body) {
    duct_of([120.0, 80.0], 40.0, 100.0, T, place)
}

fn duct_of(across: [f64; 2], radius: f64, height: f64, wall: f64, place: &Frame) -> (Body, Body) {
    let square = Profile::new(Wire::rect_centered(across[0], across[1]));
    let round = quartered(radius);
    let solid = loft(&[(&square, place.compose(&at(0.0))), (&round, place.compose(&at(height)))], 1).unwrap();
    let caps: Vec<usize> = (0..solid.faces.len()).filter(|&f| solid.faces[f].tag.slot < 2).collect();
    let hollow = coreshape::tweak::shell(&solid, &caps, wall, 2).unwrap();
    (solid, hollow)
}

fn rim(b: &Body, slot: u32) -> usize {
    let found: Vec<usize> = (0..b.faces.len()).filter(|&f| b.faces[f].tag == FaceTag { feature: 1, slot }).collect();
    assert_eq!(found.len(), 1);
    found[0]
}

fn vol(b: &Body) -> f64 {
    validate(b).unwrap();
    mass_properties(b).volume
}

/// The volume, with a mesh that closes and agrees roughly.
fn checked(b: &Body) -> f64 {
    let v = vol(b);
    let mesh = tessellate(b, &TessParams { chord: 5e-3, angle: 0.1 }).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);
    assert!((mesh.volume() - v).abs() < 2e-3 * v, "mesh {} against {v}", mesh.volume());
    v
}

fn near(got: f64, want: f64, relative: f64, what: &str) {
    println!("{what}: {got} wanted {want} (relative {:.1e})", (got - want) / want);
    assert!((got - want).abs() <= relative * want.abs(), "{what}: {got} against {want}");
}

/// The face pushed out from `from` to `to` along its normal.
fn pushed(b: &Body, f: usize, from: f64, to: f64) -> Body {
    let (frame, profile, _) = flat_face_profile(b, f).unwrap();
    extrude(&profile, &Frame { origin: frame.origin + frame.z * from, ..frame }, to - from, 3).unwrap()
}

/// The square opening's area: along each ray from the middle, the place 3 inside the nearest wall, by the walls' own distances.
fn opening(solid: &Body) -> f64 {
    let walls: Vec<&coreshape::surface::Surface> = solid.faces.iter().filter(|f| f.tag.slot >= 2).map(|f| &f.surface).collect();
    let radius = |a: f64| {
        let ray = v3(a.cos(), a.sin(), 0.0);
        let depth = |r: f64| walls.iter().map(|w| -w.sdf(ray * r)).fold(f64::INFINITY, f64::min) - T;
        let (mut lo, mut hi) = (20.0, 75.0);
        for _ in 0..60 {
            let m = (lo + hi) / 2.0;
            if depth(m) > 0.0 { lo = m } else { hi = m }
        }
        (lo + hi) / 2.0
    };
    // Which wall is nearest changes at each corner, where the outline has a corner of its own.
    let nearest = |a: f64| {
        let p = v3(a.cos(), a.sin(), 0.0) * radius(a);
        (0..walls.len()).min_by(|&i, &j| walls[i].sdf(p).abs().total_cmp(&walls[j].sdf(p).abs())).unwrap()
    };
    let mut cuts = Vec::new();
    let n = 720;
    for i in 0..n {
        let (mut a, mut b) = (TAU * (i as f64 + 0.31) / n as f64, TAU * (i as f64 + 1.31) / n as f64);
        let (first, last) = (nearest(a), nearest(b));
        if first != last {
            for _ in 0..45 {
                let m = (a + b) / 2.0;
                if nearest(m) == first { a = m } else { b = m }
            }
            cuts.push((a + b) / 2.0);
        }
    }
    assert!(cuts.len() >= 4, "{cuts:?}");
    cuts.push(cuts[0] + TAU);
    cuts.windows(2)
        .map(|w| {
            let n = 400;
            let h = (w[1] - w[0]) / n as f64;
            (0..=n).map(|i| {
                // Just inside at the two ends, to be on the right wall.
                let r = radius((w[0] + h * i as f64).clamp(w[0] + 1e-9, w[1] - 1e-9));
                r * r / 2.0 * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }
            }).sum::<f64>() * h / 3.0
        })
        .sum()
}

/// A face's area by Green's theorem along its edges as they are, with no fit.
fn area_by_its_edges(b: &Body, f: usize) -> f64 {
    let z = b.faces[f].outward_normal(b.face_aabb(f).center());
    let o = b.vertices[b.start_vertex(b.faces[f].loops[0][0])];
    b.faces[f].loops.iter().flatten().map(|c| {
        let e = &b.edges[c.edge];
        // Simpson's rule on the points themselves, over each sample's stretch, by the area between chord and curve.
        let spans = match &e.curve {
            Curve::Sampled(s) => 8 * (s.points.len() - 1),
            _ => 4096,
        };
        let sum = |n: usize| (0..n).map(|i| {
            let (p, q) = (b.coedge_point(*c, i as f64 / n as f64) - o, b.coedge_point(*c, (i + 1) as f64 / n as f64) - o);
            p.cross(q).dot(z) / 2.0
        }).sum::<f64>();
        let (coarse, fine) = (sum(spans), sum(2 * spans));
        fine + (fine - coarse) / 3.0
    }).sum()
}

#[test]
fn a_ducts_rims_carry_on_flush() {
    let (solid, hollow) = duct(&Frame::WORLD);
    let traced = |f: usize| hollow.faces[f].loops.iter().flatten().filter(|c| matches!(hollow.edges[c.edge].curve, Curve::Sampled(_))).count();
    let ends = [rim(&hollow, 0), rim(&hollow, 1)];
    assert!(ends.iter().all(|&f| traced(f) >= 4), "the test needs traced edges");
    let areas = [120.0 * 80.0 - opening(&solid), area_by_its_edges(&hollow, ends[1])];
    near(area_by_its_edges(&hollow, ends[0]), areas[0], 1e-8, "the square rim's area");

    let before = vol(&hollow);
    let mut whole = hollow.clone();
    let mut want = before;
    for (slot, area) in areas.into_iter().enumerate() {
        let f = rim(&whole, slot as u32);
        let normal = whole.faces[f].outward_normal(whole.face_aabb(f).center());
        let tool = pushed(&whole, f, 0.0, 5.0);
        near(vol(&tool), area * 5.0, 1e-8, "the rim's own volume");
        whole = union(&whole, &tool).unwrap();
        want += area * 5.0;
        near(checked(&whole), want, 1e-9, "the duct with its rim carried on");
        assert_eq!(validate(&whole).unwrap().genus, vec![1]);
        assert_eq!(whole.shells.len(), 1);
        // The old rim has gone, and the new one is as big, 5 further out.
        assert!(!whole.faces.iter().any(|f| f.tag == FaceTag { feature: 1, slot: slot as u32 }));
        let far = whole.faces.iter().position(|f| f.tag == FaceTag { feature: 3, slot: 1 } && f.outward_normal(Vec3::ZERO).dot(normal) > 0.5).unwrap();
        near(area_by_its_edges(&whole, far), area, 1e-8, "the new rim");
    }
    // The bore is flush: where a wall of the duct ends, one of the rim's begins, on the same edge, all the way round.
    let uses = whole.edge_uses();
    let length = |b: &Body, e: usize| {
        let edge = &b.edges[e];
        let point = |i: usize| edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * i as f64 / 512.0);
        (0..512).map(|i| point(i).dist(point(i + 1))).sum::<f64>()
    };
    let joined: f64 = (0..whole.edges.len())
        .filter(|&e| {
            let of: Vec<u32> = uses[e].iter().map(|u| whole.faces[u.0].tag.feature).collect();
            matches!(whole.edges[e].curve, Curve::Sampled(_)) && of.contains(&3) && of.iter().any(|&f| f != 3)
        })
        .map(|e| length(&whole, e))
        .sum();
    let rims: f64 = ends.iter().flat_map(|&f| hollow.faces[f].loops.iter().flatten()).filter(|c| matches!(hollow.edges[c.edge].curve, Curve::Sampled(_))).map(|c| length(&hollow, c.edge)).sum();
    near(joined, rims, 1e-4, "the edges round the bore");
}

#[test]
fn into_the_part_and_both_ways() {
    // Leaning, so that nothing is along an axis.
    let place = Frame::new(v3(5.0, -7.0, 11.0), v3(0.3, -0.2, 1.0).normalized(), v3(1.0, 0.0, 0.0));
    let (_, hollow) = duct(&place);
    let f = rim(&hollow, 0);
    let area = area_by_its_edges(&hollow, f);
    let before = vol(&hollow);
    let inward = pushed(&hollow, f, 0.0, -5.0);
    let both = pushed(&hollow, f, 5.0, -5.0);
    near(vol(&both), area * 10.0, 1e-8, "both ways");
    let cut = checked(&subtract(&hollow, &inward).unwrap());
    let shared = checked(&intersect(&hollow, &inward).unwrap());
    let joined = checked(&union(&hollow, &inward).unwrap());
    near(cut + shared, before, 1e-9, "what's cut off and what's left");
    near(joined + shared, before + area * 5.0, 1e-9, "joined and shared");
    assert!(shared > 0.5 * area * 5.0 && shared < area * 5.0);
    near(checked(&subtract(&hollow, &both).unwrap()), cut, 1e-9, "a cut both ways takes no more");
    near(checked(&union(&hollow, &both).unwrap()), joined + area * 5.0, 1e-9, "added both ways");
}

/// A flat cut through a torus, beside its axis: an oval in closed form, by its width at each height.
fn oval(major: f64, minor: f64, off: f64) -> f64 {
    let reach = ((major + minor).powi(2) - off * off).sqrt();
    // The width goes as a square root at the ends, which this turns into something smooth.
    let n = 20000;
    let half = |s: f64| {
        let x = reach * s.sin();
        let d = (x * x + off * off).sqrt() - major;
        (minor * minor - d * d).max(0.0).sqrt() * reach * s.cos()
    };
    let h = PI / n as f64;
    (0..=n).map(|i| half(-PI / 2.0 + h * i as f64) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0 * 2.0
}

#[test]
fn a_traced_hole_and_a_traced_outline() {
    let (major, minor, off) = (20.0, 6.0, 17.0);
    let ring = torus(&Frame::WORLD, major, minor, 5).unwrap();
    // Facing back at the axis, with the plane at y = 17.
    let block = box_solid(&Frame { origin: v3(-40.0, off, -15.0), ..Frame::WORLD }, 80.0, 30.0, 30.0, 1).unwrap();
    let area = oval(major, minor, off);
    let facing = |b: &Body| (0..b.faces.len()).find(|&f| matches!(b.faces[f].surface, coreshape::surface::Surface::Plane(_)) && b.faces[f].outward_normal(Vec3::ZERO).y < -0.999).unwrap();

    let drilled = subtract(&block, &ring).unwrap();
    let f = facing(&drilled);
    assert!(drilled.faces[f].loops[1].iter().all(|c| matches!(drilled.edges[c.edge].curve, Curve::Sampled(_))));
    let plate = pushed(&drilled, f, 0.0, 4.0);
    near(vol(&plate), (80.0 * 30.0 - area) * 4.0, 1e-8, "a plate with the hole");
    let thicker = union(&drilled, &plate).unwrap();
    near(checked(&thicker), vol(&drilled) + (80.0 * 30.0 - area) * 4.0, 1e-9, "carried on with its hole");

    let slug = intersect(&block, &ring).unwrap();
    let post = pushed(&slug, facing(&slug), 0.0, 4.0);
    near(vol(&post), area * 4.0, 1e-8, "a post of the oval");
    near(checked(&union(&slug, &post).unwrap()), vol(&slug) + area * 4.0, 1e-9, "carried on as a post");
}

#[test]
fn the_curve_swept_keeps_to_the_edge() {
    let (_, hollow) = duct(&Frame::WORLD);
    let mut seen = 0;
    for slot in [0, 1] {
        let (frame, profile, coedges) = flat_face_profile(&hollow, rim(&hollow, slot)).unwrap();
        for seg in profile.holes.iter().chain([&profile.outer]).flat_map(|w| &w.segs) {
            let c = coedges[seg.id as usize];
            let edge = &hollow.edges[c.edge];
            let (Curve::Sampled(s), SegGeom::Spline(along)) = (&edge.curve, &seg.geom) else { continue };
            seen += 1;
            let (d0, d1) = along.domain();
            let n = 7 * s.points.len();
            for i in 0..=n {
                let p = frame.to_local(hollow.coedge_point(c, i as f64 / n as f64));
                let (_, off) = along.closest(v3(p.x, p.y, 0.0), d0, d1);
                assert!(off < 0.3 * TOL, "{off:.1e} off at {i} of {n}");
            }
            // Its ends are the corners exactly, and it's smooth all along.
            for (p, v) in [(along.start(), hollow.start_vertex(c)), (along.end(), hollow.end_vertex(c))] {
                assert!(frame.point(p.x, p.y, 0.0).dist(hollow.vertices[v]) < 1e-12);
            }
            assert_eq!(along.face_pieces().unwrap().len(), 1);
            assert!(along.points().len() < 200, "{} control points", along.points().len());
        }
    }
    assert_eq!(seen, 8);
}

#[test]
fn an_edge_that_ends_where_its_surface_turns_off() {
    // Past the end of these edges a wall carries on another way, 0.01 round from how it got there, and a direction taken
    // from both sides of the end is between the two. No smooth curve followed the edge from there.
    for (across, radius, height, wall) in [([144.84, 44.87], 39.3, 52.38, 1.6), ([66.42, 66.23], 17.82, 55.69, 3.25)] {
        let (_, hollow) = duct_of(across, radius, height, wall, &Frame::WORLD);
        let f = rim(&hollow, 1);
        let area = area_by_its_edges(&hollow, f);
        near(vol(&pushed(&hollow, f, 0.0, 5.0)), area * 5.0, 1e-8, "the round rim");
    }
}

#[test]
fn where_the_walls_only_touch_the_cut_is_refused() {
    // The round end's wall is upright at four places, so a cut straight in from its rim touches it along a line there.
    let (_, hollow) = duct(&Frame::WORLD);
    let tool = pushed(&hollow, rim(&hollow, 1), 0.0, -5.0);
    let why = boolean(&hollow, &tool, BoolOp::Subtract).unwrap_err().to_string();
    assert!(why.contains("tangen"), "{why}");
}
