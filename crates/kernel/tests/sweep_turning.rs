//! Sweeps whose profile isn't simply square to the path: drawn at a slant, keeping its orientation, twisted, following a
//! guide or kept to a face. Volumes against `A` times the integral of how fast the profile's middle goes across its own
//! plane, which holds for any motion that carries the profile's plane along whole, and shapes against points worked out here.

use coreshape::*;
use std::sync::Arc;

fn circle(r: f64) -> Profile {
    Profile::new(Wire::circle(v2(0.0, 0.0), r))
}

fn line(from: Vec3, to: Vec3) -> PathPiece {
    PathPiece::Line { from, to }
}

fn free(points: &[Vec3]) -> (PathPiece, Spline) {
    let s = Spline::through(points).unwrap();
    (PathPiece::Spline(Arc::new(s.clone())), s)
}

fn check(body: &Body, volume: f64, tol: f64, what: &str) {
    validate(body).unwrap_or_else(|e| panic!("{what}: {e:?}"));
    let got = mass_properties(body).volume;
    assert!((got - volume).abs() <= tol * volume, "{what}: {got} isn't {volume}, off by {:e}", (got - volume) / volume);
    let mesh = tessellate(body, &TessParams::for_size(body.aabb().diagonal())).unwrap();
    assert_eq!(mesh.open_edge_count(), 0, "{what}: the mesh is open");
}

fn refused(made: Result<Body>, with: &str) {
    match made {
        Ok(b) => panic!("it should have refused with \"{with}\", and made {} faces", b.faces.len()),
        Err(e) => assert!(e.to_string().contains(with), "\"{e}\" doesn't say \"{with}\""),
    }
}

fn end_cap(body: &Body) -> Frame {
    let f = body.faces.iter().find(|f| f.tag.slot == coreshape::build::SLOT_END_CAP).unwrap();
    let Surface::Plane(p) = &f.surface else { panic!() };
    *p
}

/// A plane through a point, leaning toward +x by an angle from facing up.
fn leaning(p: Vec3, by: f64) -> Frame {
    let z = v3(by.sin(), 0.0, by.cos());
    let x = v3(by.cos(), 0.0, -by.sin());
    Frame { origin: p, x, y: z.cross(x), z }
}

/// What a volume may be off by, as a share of it, where faces are fitted to 1e-7: that much all over a bar a unit or two across.
const FITTED: f64 = 1e-7;

const KEEP: SweepOptions<'static> = SweepOptions { keep_orientation: true, twist: 0.0, guide: None, face: None };

fn twist(by: f64) -> SweepOptions<'static> {
    SweepOptions { twist: by, ..Default::default() }
}

// ----- A profile at a slant -----

#[test]
fn a_profile_at_a_slant_is_carried_at_that_slant() {
    let lean = 0.5;
    let frame = leaning(Vec3::ZERO, lean);
    let square = Profile::new(Wire::rect_centered(2.0, 3.0));
    // Straight up: a slanted prism, its ends both leaning.
    for (p, what) in [(circle(1.0), "round"), (square.clone(), "square"), (square.clone().with_hole(Wire::circle(v2(0.0, 0.0), 0.5)), "hollow")] {
        let body = sweep_path(&p, &frame, &[line(Vec3::ZERO, v3(0.0, 0.0, 10.0))], &SweepOptions::default(), 1).unwrap();
        check(&body, p.area() * lean.cos() * 10.0, 1e-9, what);
        assert!(end_cap(&body).z.dist(frame.z) < 1e-12);
    }
    // Round a bend toward +x about an axis along y: the area times the speed across the profile's plane.
    let r = 8.0;
    for p in [circle(1.0), square.clone(), Profile::new(Wire::rect(-1.0, 0.5, 2.5, 1.0))] {
        let bend = PathPiece::Arc { center: v3(r, 0.0, 0.0), axis: Vec3::Y, from: Vec3::ZERO, angle: 2.0 };
        let body = sweep_path(&p, &frame, &[bend], &SweepOptions::default(), 1).unwrap();
        // The middle of each of these, by hand.
        let m = if p.outer.segs.len() == 4 && p.outer.segs[0].start().y == 0.5 { v2(0.25, 1.0) } else { v2(0.0, 0.0) };
        let at = frame.point(m.x, m.y, 0.0) - v3(r, 0.0, 0.0);
        check(&body, p.area() * 2.0 * Vec3::Y.cross(at).dot(frame.z), 1e-9, "bend");
    }
    // Along a spline, and round a corner.
    let (piece, s) = free(&[v3(0.0, 0.0, 0.0), v3(3.0, 2.0, 12.0), v3(14.0, -3.0, 18.0)]);
    let (t0, t1) = s.domain();
    let t = s.derivative(t0).normalized();
    let z = (t + t.any_perpendicular() * 0.4).normalized();
    let f = Frame::from_z(Vec3::ZERO, z);
    check(&sweep_path(&square, &f, &[piece], &SweepOptions::default(), 1).unwrap(), 6.0 * z.dot(t) * s.length(t0, t1), 1e-8, "spline");
    let path = [line(Vec3::ZERO, v3(0.0, 0.0, 10.0)), line(v3(0.0, 0.0, 10.0), v3(0.0, 9.0, 13.0))];
    check(&sweep_path(&square, &frame, &path, &SweepOptions::default(), 1).unwrap(), 6.0 * lean.cos() * (10.0 + 90f64.sqrt()), 1e-9, "corner");
    // Along its own plane it sweeps nothing.
    refused(sweep_path(&square, &frame, &[line(Vec3::ZERO, frame.x * 10.0)], &SweepOptions::default(), 1), "sets off along the profile's plane");
}

// ----- Keeping its orientation -----

#[test]
fn a_profile_that_keeps_its_orientation_only_slides() {
    let p = Profile::new(Wire::rect_centered(2.0, 3.0)).with_hole(Wire::circle(v2(0.2, 0.0), 0.6));
    let (piece, s) = free(&[v3(0.0, 0.0, 0.0), v3(6.0, 2.0, 8.0), v3(-3.0, 9.0, 16.0), v3(1.0, 4.0, 27.0)]);
    // As much of it as there is height gone, whatever the path does sideways.
    let body = sweep_path(&p, &Frame::WORLD, &[piece], &KEEP, 1).unwrap();
    check(&body, p.area() * 27.0, 1e-10, "spline");
    assert!(end_cap(&body).z.dist(Vec3::Z) < 1e-15);
    // Exact, not fitted: a corner of it runs along the path moved over, to rounding.
    let (t0, t1) = s.domain();
    let mut worst = 0.0f64;
    for e in &body.edges {
        if let Curve::Spline(c) = &e.curve {
            let (u0, u1) = c.domain();
            if (c.end() - c.start()).z > 20.0 {
                for i in 0..=100 {
                    let f = i as f64 / 100.0;
                    let off = c.eval(u0 + (u1 - u0) * f) - c.start();
                    worst = worst.max(off.dist(s.eval(t0 + (t1 - t0) * f)));
                }
            }
        }
    }
    assert!(worst < 1e-12, "{worst:e}");
    // Along an arc, an ellipse, and round a corner.
    let bend = PathPiece::Arc { center: v3(10.0, 0.0, 0.0), axis: Vec3::Y, from: Vec3::ZERO, angle: 1.2 };
    check(&sweep_path(&p, &Frame::WORLD, &[bend], &KEEP, 1).unwrap(), p.area() * 10.0 * 1.2f64.sin(), 1e-10, "arc");
    let oval = Spline::ellipse_arc(v3(-12.0, 0.0, 0.0), Vec3::X, Vec3::Z, 12.0, 7.0, 0.0, 1.0).unwrap();
    check(&sweep_path(&p, &Frame::WORLD, &[PathPiece::Spline(Arc::new(oval))], &KEEP, 1).unwrap(), p.area() * 7.0 * 1f64.sin(), 1e-10, "ellipse");
    let path = [line(Vec3::ZERO, v3(0.0, 0.0, 10.0)), line(v3(0.0, 0.0, 10.0), v3(15.0, 4.0, 15.0))];
    let body = sweep_path(&p, &Frame::WORLD, &path, &KEEP, 1).unwrap();
    check(&body, p.area() * 15.0, 1e-10, "corner");
    // A quarter turn of a bend lays the path along the profile's plane.
    let bend = PathPiece::Arc { center: v3(10.0, 0.0, 0.0), axis: Vec3::Y, from: Vec3::ZERO, angle: 2.0 };
    refused(sweep_path(&p, &Frame::WORLD, &[bend], &KEEP, 1), "runs along the profile's plane");
}

// ----- Twisting -----

#[test]
fn a_twisted_bar_is_a_helix_of_its_section() {
    let p = Profile::new(Wire::rect_centered(4.0, 2.0));
    let turns = 1.25;
    let body = sweep_path(&p, &Frame::WORLD, &[line(Vec3::ZERO, v3(0.0, 0.0, 30.0))], &twist(turns * TAU), 1).unwrap();
    check(&body, 8.0 * 30.0, FITTED, "bar");
    let other = helix(&p, &Frame::WORLD, &Helix { origin: Vec3::ZERO, axis: Vec3::Z, pitch: 30.0 / turns, turns, left_handed: false }, 1).unwrap();
    let (a, b) = (mass_properties(&body), mass_properties(&other));
    assert!((a.area - b.area).abs() < 1e-7 * b.area, "{} {}", a.area, b.area);
    // A quarter of a turn further on than a whole one.
    assert!(end_cap(&body).x.dist(Vec3::Y) < 1e-9);
    // Cut at each half turn, each named by which it is.
    let mut copies: Vec<u32> = body.faces.iter().filter(|f| f.tag.slot == coreshape::build::SLOT_SEG_BASE).map(|f| f.origin.copies.first().map_or(0, |c| c.index)).collect();
    copies.sort_unstable();
    assert_eq!(copies, vec![0, 1, 2]);
    // The other way round.
    let body = sweep_path(&p, &Frame::WORLD, &[line(Vec3::ZERO, v3(0.0, 0.0, 30.0))], &twist(-0.25 * TAU), 1).unwrap();
    assert!(end_cap(&body).x.dist(-Vec3::Y) < 1e-9);
}

#[test]
fn a_twist_along_a_spline_and_an_arc() {
    let p = Profile::new(Wire::rect_centered(2.0, 1.0)).with_hole(Wire::circle(v2(0.0, 0.0), 0.3));
    let (piece, s) = free(&[v3(0.0, 0.0, 0.0), v3(3.0, 2.0, 12.0), v3(14.0, -3.0, 18.0)]);
    let (t0, t1) = s.domain();
    let f = Frame::from_z(Vec3::ZERO, s.derivative(t0));
    // The middle's on the path, so however it turns it goes the path's length.
    check(&sweep_path(&p, &f, &[piece], &twist(3.0), 1).unwrap(), p.area() * s.length(t0, t1), FITTED, "spline");
    // Off it, over a quarter bend of radius 8 toward +x: the middle swings from x = 1 round to x = cos 90 and on.
    let p = Profile::new(Wire::rect(0.5, -0.5, 1.0, 1.0));
    let bend = PathPiece::Arc { center: v3(8.0, 0.0, 0.0), axis: Vec3::Y, from: Vec3::ZERO, angle: PI / 2.0 };
    let body = sweep_path(&p, &Frame::WORLD, &[bend], &twist(1.5), 1).unwrap();
    // Forward speed at x off toward the center is (8 - x) for each radian, with x = cos(1.5 f) at f of the way.
    let forward = PI / 2.0 * (8.0 - 1.5f64.sin() / 1.5);
    check(&body, forward, FITTED, "bend");
}

#[test]
fn round_a_ring_a_twist_is_whole_turns() {
    let ring = [PathPiece::Arc { center: Vec3::ZERO, axis: Vec3::Z, from: v3(10.0, 0.0, 0.0), angle: TAU }];
    let frame = Frame::new(v3(10.0, 0.0, 0.0), Vec3::Y, Vec3::X);
    let p = Profile::new(Wire::rect_centered(2.0, 1.0));
    let body = sweep_path(&p, &frame, &ring, &twist(2.0 * TAU), 1).unwrap();
    check(&body, 2.0 * TAU * 10.0, FITTED, "ring");
    refused(sweep_path(&p, &frame, &ring, &twist(PI), 1), "whole number of turns");
}

// ----- A guide -----

#[test]
fn a_guide_grows_and_turns_the_profile() {
    let up = [line(Vec3::ZERO, v3(0.0, 0.0, 10.0))];
    // Straight and leaning out, it makes a cone.
    let guide = [line(v3(1.0, 0.0, 0.0), v3(2.0, 0.0, 10.0))];
    let with = |g: &[PathPiece], p: &Profile| sweep_path(p, &Frame::WORLD, &up, &SweepOptions { guide: Some(g), ..Default::default() }, 1);
    check(&with(&guide, &circle(1.0)).unwrap(), PI * 10.0 * (1.0 + 2.0 + 4.0) / 3.0, 1e-9, "cone");
    // Bending out and round: the section grows by the square of how far off the guide is, and turns with it.
    let (g, s) = free(&[v3(1.0, 0.0, 0.0), v3(1.2, 0.8, 4.0), v3(0.3, 1.9, 8.0), v3(-1.0, 2.0, 11.0)]);
    let p = Profile::new(Wire::rect_centered(2.0, 1.4)).with_hole(Wire::circle(v2(0.3, 0.0), 0.2));
    let body = with(&[g.clone()], &p).unwrap();
    // By height: where the guide is at each, found by halving.
    let (t0, t1) = s.domain();
    let at_height = |z: f64| {
        let (mut lo, mut hi) = (t0, t1);
        for _ in 0..60 {
            let mid = (lo + hi) / 2.0;
            if s.eval(mid).z < z {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        s.eval(lo)
    };
    let n = 4000;
    let volume: f64 = (0..n).map(|i| at_height(10.0 * (i as f64 + 0.5) / n as f64)).map(|q| p.area() * (q.x * q.x + q.y * q.y) * 10.0 / n as f64).sum();
    check(&body, volume, 1e-6, "turning");
    // The profile's own x, where the guide starts, points at the guide at the top.
    let top = at_height(10.0);
    assert!(end_cap(&body).x.dist(v3(top.x, top.y, 0.0).normalized()) < 1e-7);
    // Too short, not on the outline, or running back.
    refused(with(&[line(v3(1.0, 0.0, 0.0), v3(1.0, 0.0, 8.0))], &circle(1.0)), "the guide doesn't reach where the path is at");
    refused(with(&[line(v3(1.5, 0.0, 0.0), v3(1.0, 0.0, 12.0))], &circle(1.0)), "0.500000 from the profile's outline");
}

// ----- Kept to a face -----

#[test]
fn kept_to_a_cylinder_it_stands_square_to_it() {
    // Where a slanting plane cuts a cylinder, and where another cylinder does, whose edge is held as samples.
    let post = cylinder(&Frame::WORLD, 10.0, 40.0, 1).unwrap();
    let bar = cylinder(&Frame::new(v3(-20.0, 0.0, 20.0), Vec3::X, Vec3::Y), 6.0, 40.0, 2).unwrap();
    let cut = subtract(&post, &bar).unwrap();
    let edges: Vec<usize> = (0..cut.edges.len()).filter(|&e| matches!(cut.edges[e].curve, Curve::Sampled(_)) && cut.edges[e].eval_mid().x > 0.0).collect();
    assert!(!edges.is_empty());
    let path: Vec<PathPiece> = edges.iter().map(|&e| PathPiece::of_edge(&cut, e).unwrap()).collect();
    // The top of the saddle, where the path runs along y: a profile square to it, its x straight out of the post.
    let top = v3(10.0, 0.0, 26.0);
    let frame = Frame { origin: top, x: Vec3::X, y: Vec3::Y.cross(Vec3::X), z: Vec3::Y };
    let around = Surface::Cylinder { frame: Frame::WORLD, radius: 10.0 };
    // From just inside the post to 1.5 out of it.
    let p = Profile::new(Wire::rect(-0.5, 0.0, 2.0, 1.0));
    let body = sweep_path(&p, &frame, &path, &SweepOptions { face: Some(&around), ..Default::default() }, 3).unwrap();
    validate(&body).unwrap();
    assert_eq!(validate(&body).unwrap().genus, vec![1]);
    // The corners that start on the line straight out stay on it: at 9.5 and 11.5 from the axis all the way round.
    // Long ones only, as where the profile stands on the way can lie at one distance too.
    let on = |b: &Body, r: f64| -> usize {
        let runs = |e: &&Edge| -> bool {
            let at: Vec<Vec3> = (0..=40).map(|i| e.curve.eval(e.t0 + (e.t1 - e.t0) * i as f64 / 40.0)).collect();
            at.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>() > 3.0 && at.iter().all(|q| (q.x.hypot(q.y) - r).abs() < 5e-7)
        };
        b.edges.iter().filter(runs).count()
    };
    assert!(on(&body, 9.5) >= 2 && on(&body, 11.5) >= 2, "{} {}", on(&body, 9.5), on(&body, 11.5));
    // Without the face it swings away from that.
    let plain = sweep_path(&p, &frame, &path, &SweepOptions::default(), 3).unwrap();
    assert_eq!(on(&plain, 11.5), 0);
    // A path that isn't on the face.
    let off = Surface::Cylinder { frame: Frame::WORLD, radius: 9.0 };
    refused(sweep_path(&p, &frame, &path, &SweepOptions { face: Some(&off), ..Default::default() }, 3), "off the face it should keep to");
}

#[test]
fn only_one_way_of_turning_at_a_time() {
    let both = SweepOptions { keep_orientation: true, twist: 1.0, ..Default::default() };
    refused(sweep_path(&circle(1.0), &Frame::WORLD, &[line(Vec3::ZERO, Vec3::Z * 5.0)], &both, 1), "only one can be asked for");
    let path = [line(Vec3::ZERO, v3(0.0, 0.0, 10.0)), line(v3(0.0, 0.0, 10.0), v3(9.0, 0.0, 10.0))];
    refused(sweep_path(&circle(1.0), &Frame::WORLD, &path, &twist(1.0), 1), "corner of 90.000 degrees at (0.0000, 0.0000, 10.0000)");
}
