//! Sweeps along any path: corners, splines and ellipses. Volumes against Pappus, a profile's area times how far its middle
//! goes, with lengths and integrals worked out here and not by the sweep.

use coreshape::*;
use std::sync::Arc;

fn circle(r: f64) -> Profile {
    Profile::new(Wire::circle(v2(0.0, 0.0), r))
}

/// A closed smooth outline of a cubic spline, not symmetric in any way.
fn blob(scale: f64) -> Profile {
    let ring: Vec<Vec3> = (0..=9)
        .map(|i| {
            let a = TAU * i as f64 / 9.0;
            let r = scale * (1.0 + 0.2 * (2.0 * a).cos() + 0.1 * (3.0 * a + 0.4).sin());
            v3(r * a.cos(), r * a.sin(), 0.0)
        })
        .collect();
    let mut points = ring;
    points[9] = points[0];
    Profile::new(PathBuilder::new(v2(points[0].x, points[0].y)).spline_to(Spline::through(&points).unwrap()).close())
}

fn line(from: Vec3, to: Vec3) -> PathPiece {
    PathPiece::Line { from, to }
}

fn free(points: &[Vec3]) -> (PathPiece, Spline) {
    let s = Spline::through(points).unwrap();
    (PathPiece::Spline(Arc::new(s.clone())), s)
}

/// A frame at a point, its z the way a path sets off.
fn square_to(p: Vec3, along: Vec3) -> Frame {
    Frame::from_z(p, along)
}

fn sweep_to(profile: &Profile, frame: &Frame, path: &[PathPiece]) -> Body {
    sweep_path(profile, frame, path, &SweepOptions::default(), 1).unwrap()
}

/// Sound, meshed shut, and of this volume.
fn check(body: &Body, volume: f64, tol: f64, what: &str) {
    validate(body).unwrap_or_else(|e| panic!("{what}: {e:?}"));
    let got = mass_properties(body).volume;
    assert!((got - volume).abs() <= tol * volume, "{what}: {got} isn't {volume}, off by {:e}", (got - volume) / volume);
    let mesh = tessellate(body, &TessParams::for_size(body.aabb().diagonal())).unwrap();
    assert_eq!(mesh.open_edge_count(), 0, "{what}: the mesh is open");
}

fn refused(profile: &Profile, frame: &Frame, path: &[PathPiece], options: &SweepOptions, with: &str) {
    match sweep_path(profile, frame, path, options, 1) {
        Ok(b) => panic!("it should have refused with \"{with}\", and made {} faces", b.faces.len()),
        Err(e) => assert!(e.to_string().contains(with), "\"{e}\" doesn't say \"{with}\""),
    }
}

/// The area and centroid of a profile, by summing thin triangles of its outlines, for this file's own integrals.
fn area_and_middle(p: &Profile) -> (f64, Vec2) {
    let (mut area, mut mx, mut my) = (0.0, 0.0, 0.0);
    for w in std::iter::once(&p.outer).chain(&p.holes) {
        for s in &w.segs {
            // Simpson along x dy style integrals, fine enough for 1e-10.
            let n = 2000;
            for i in 0..n {
                let (f0, f1) = (i as f64 / n as f64, (i + 1) as f64 / n as f64);
                let h = f1 - f0;
                for (f, k) in [(0.5 - 0.7745966692414834 / 2.0, 5.0 / 18.0), (0.5, 8.0 / 18.0), (0.5 + 0.7745966692414834 / 2.0, 5.0 / 18.0)] {
                    let f = f0 + h * f;
                    let q = s.at(f);
                    let d = match &s.geom {
                        SegGeom::Line { a, b } => *b - *a,
                        SegGeom::Arc { radius, a0, a1, .. } => s.direction(f) * (radius * (a1 - a0).abs()),
                        SegGeom::Spline(c) => {
                            let (t0, t1) = c.domain();
                            let d = c.derivative(t0 + (t1 - t0) * f);
                            v2(d.x, d.y) * (t1 - t0)
                        }
                    };
                    let w = k * h * (q.x * d.y - q.y * d.x);
                    area += w / 2.0;
                    mx += w * q.x / 3.0;
                    my += w * q.y / 3.0;
                }
            }
        }
    }
    (area, v2(mx / area, my / area))
}

// ----- Corners -----

#[test]
fn a_corner_is_mitred() {
    let path = [line(v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 10.0)), line(v3(0.0, 0.0, 10.0), v3(8.0, 0.0, 10.0))];
    // Its middle on the path, so its volume is its area times the path's length, whatever its shape.
    let ring = Profile::new(Wire::rect_centered(2.0, 3.0)).with_hole(Wire::circle(v2(0.1, 0.2), 0.6)).with_hole(Wire::rect(-0.8, -1.2, 0.3, 0.4));
    for (p, what) in [(circle(1.0), "round"), (Profile::new(Wire::rect_centered(2.0, 3.0)), "square"), (ring, "hollow"), (blob(1.0), "spline")] {
        let body = sweep_to(&p, &Frame::WORLD, &path);
        let (area, m) = area_and_middle(&p);
        // The middle goes up at x = m.x, and the inside of the turn is toward +x, so it's short of the corner by that both ways.
        check(&body, area * (18.0 - 2.0 * m.x), 1e-9, what);
    }
    // Round, its corner is an ellipse in the plane halving the corner, between two cylinders.
    let body = sweep_to(&circle(1.0), &Frame::WORLD, &path);
    assert_eq!(body.faces.len(), 6);
    let ellipses: Vec<_> = body.edges.iter().filter_map(|e| if let Curve::Ellipse { major, minor, .. } = &e.curve { Some((*major, *minor)) } else { None }).collect();
    assert_eq!(ellipses.len(), 2);
    for (a, b) in ellipses {
        assert!((a - 2f64.sqrt()).abs() < 1e-12 && (b - 1.0).abs() < 1e-12, "{a} {b}");
    }
    assert!(body.faces.iter().all(|f| matches!(f.surface, Surface::Plane(_) | Surface::Cylinder { .. })));
}

#[test]
fn a_picture_frame_closes() {
    let p = [v3(0.0, 0.0, 0.0), v3(40.0, 0.0, 0.0), v3(40.0, 25.0, 0.0), v3(0.0, 25.0, 0.0)];
    let path: Vec<PathPiece> = (0..4).map(|i| line(p[i], p[(i + 1) % 4])).collect();
    // Drawn square to the long side, through its middle.
    let frame = Frame::new(v3(20.0, 0.0, 0.0), Vec3::X, Vec3::Y);
    let profile = Profile::new(Wire::rect(-1.0, 0.0, 3.0, 2.0));
    let body = sweep_to(&profile, &frame, &path);
    // Its middle is 0.5 inside the path all round, so it goes 4 shorter.
    check(&body, 6.0 * (130.0 - 4.0), 1e-10, "frame");
    assert!(body.faces.iter().all(|f| matches!(f.surface, Surface::Plane(_))));
    assert_eq!(body.faces.len(), 4 + 4 + 2, "the flat top and bottom are one face each");
    assert_eq!(validate(&body).unwrap().genus, vec![1]);
}

#[test]
fn corners_out_of_one_plane() {
    let p = [v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 12.0), v3(9.0, 3.0, 15.0), v3(11.0, 14.0, 12.0), v3(2.0, 20.0, 25.0)];
    let path: Vec<PathPiece> = p.windows(2).map(|w| line(w[0], w[1])).collect();
    let length: f64 = p.windows(2).map(|w| w[0].dist(w[1])).sum();
    for profile in [circle(1.0), Profile::new(Wire::rect_centered(2.0, 1.5))] {
        check(&sweep_to(&profile, &Frame::WORLD, &path), profile.area() * length, 1e-9, "bent wire");
    }
}

#[test]
fn a_corner_beside_an_arc() {
    // Half a disc's outline: a half circle and its chord, both corners between a curve and a line.
    let r = 10.0;
    let path = [
        PathPiece::Arc { center: Vec3::ZERO, axis: Vec3::Z, from: v3(r, 0.0, 0.0), angle: PI },
        line(v3(-r, 0.0, 0.0), v3(r, 0.0, 0.0)),
    ];
    let frame = Frame::new(v3(0.0, 0.0, 0.0), Vec3::X, Vec3::Y);
    // x is toward the arc, the inside.
    for (lo, hi) in [(-1.0, 1.0), (0.0, 1.5), (-2.0, 0.0)] {
        let body = sweep_to(&Profile::new(Wire::rect(lo, 0.0, hi - lo, 2.0)), &frame, &path);
        // What's between two half discs with everything moved in by `lo` and by `hi`: an arc of r - d over a chord at height d.
        let area = |d: f64| {
            let (big, h) = (r - d, d);
            big * big * (h / big).acos() - h * (big * big - h * h).sqrt()
        };
        check(&body, 2.0 * (area(lo) - area(hi)), 1e-8, "half ring");
    }
    // A round one keeps its exact surfaces either side.
    let body = sweep_to(&circle(1.0), &frame, &path);
    validate(&body).unwrap();
    assert!(body.faces.iter().all(|f| matches!(f.surface, Surface::Torus { .. } | Surface::Cylinder { .. })));
    // By slices at each height: the same formula, moved in and out by the circle's reach there.
    let area = |d: f64| {
        let big = r - d;
        big * big * (d / big).acos() - d * (big * big - d * d).sqrt()
    };
    let n = 4000;
    let volume: f64 = (0..n)
        .map(|i| {
            let a = PI * (i as f64 + 0.5) / n as f64;
            let half = a.sin();
            (area(-half) - area(half)) * a.sin() * PI / n as f64
        })
        .sum();
    check(&body, volume, 1e-7, "round half ring");
}

// ----- Splines and ellipses -----

#[test]
fn along_a_flat_spline() {
    let points = [v3(0.0, 0.0, 0.0), v3(3.0, 0.0, 12.0), v3(14.0, 0.0, 18.0), v3(22.0, 0.0, 30.0)];
    let (piece, s) = free(&points);
    let (t0, t1) = s.domain();
    let length = s.length(t0, t1);
    let frame = square_to(s.start(), s.derivative(t0));
    for (p, what) in [(circle(1.5), "round"), (Profile::new(Wire::rect_centered(3.0, 2.0)).with_hole(Wire::rect_centered(1.0, 0.5)), "hollow")] {
        check(&sweep_to(&p, &frame, std::slice::from_ref(&piece)), p.area() * length, 1e-9, what);
    }
    // A square one with a side in the path's plane has two flat sides, on planes and not on fits to them.
    let flat = Frame::new(s.start(), s.derivative(t0), Vec3::Y);
    let body = sweep_to(&Profile::new(Wire::rect_centered(3.0, 2.0)), &flat, &[piece]);
    assert_eq!(body.faces.iter().filter(|f| matches!(f.surface, Surface::Plane(_))).count(), 4);
}

/// The centroid's own path by a frame carried with tiny double reflections, which share nothing with the sweep's.
fn carried_length(s: &Spline, frame: &Frame, m: Vec2) -> f64 {
    let (t0, t1) = s.domain();
    let n = 40_000;
    let (mut x, mut t, mut p) = (frame.x, s.derivative(t0).normalized(), s.eval(t0));
    let at = |p: Vec3, x: Vec3, t: Vec3| p + x * m.x + t.cross(x) * m.y;
    let mut last = at(p, x, t);
    // Pappus takes how far the middle goes forward, which for a frame that doesn't spin is all of it.
    let mut sum = 0.0;
    for i in 1..=n {
        let u = t0 + (t1 - t0) * i as f64 / n as f64;
        let (q, tq) = (s.eval(u), s.derivative(u).normalized());
        let v1 = q - p;
        let c1 = v1.dot(v1);
        let (xl, tl) = (x - v1 * (2.0 / c1 * v1.dot(x)), t - v1 * (2.0 / c1 * v1.dot(t)));
        let v2 = tq - tl;
        let c2 = v2.dot(v2);
        x = if c2 > 1e-30 { xl - v2 * (2.0 / c2 * v2.dot(xl)) } else { xl };
        (p, t) = (q, tq);
        let here = at(p, x, t);
        sum += here.dist(last);
        last = here;
    }
    sum
}

#[test]
fn along_a_spline_through_space() {
    let points = [v3(0.0, 0.0, 0.0), v3(4.0, 3.0, 10.0), v3(-2.0, 9.0, 18.0), v3(-9.0, 4.0, 27.0), v3(-6.0, -6.0, 38.0)];
    let (piece, s) = free(&points);
    let (t0, _) = s.domain();
    let frame = square_to(s.start(), s.derivative(t0));
    for p in [blob(1.2), Profile::new(Wire::rect(0.2, -0.4, 1.5, 2.0))] {
        let (area, m) = area_and_middle(&p);
        let body = sweep_to(&p, &frame, std::slice::from_ref(&piece));
        check(&body, area * carried_length(&s, &frame, m), 2e-8, "through space");
    }
}

#[test]
fn round_an_ellipse_it_closes() {
    let ellipse = Spline::ellipse_arc(Vec3::ZERO, Vec3::X, Vec3::Y, 20.0, 12.0, 0.3, 0.3 + TAU).unwrap();
    let n = 20_000;
    let rim: f64 = (0..n).map(|i| TAU * (i as f64 + 0.5) / n as f64).map(|a| (20.0 * a.sin()).hypot(12.0 * a.cos()) * TAU / n as f64).sum();
    let frame = Frame::new(v3(20.0, 0.0, 0.0), Vec3::Y, Vec3::X);
    let body = sweep_to(&circle(1.5), &frame, &[PathPiece::Spline(Arc::new(ellipse))]);
    check(&body, PI * 2.25 * rim, 1e-9, "ring");
    assert_eq!(validate(&body).unwrap().genus, vec![1]);
}

/// Round a closed path that isn't flat the frame comes back turned. Whatever the profile, it has to meet itself.
#[test]
fn round_a_closed_spline_in_space_it_meets_itself() {
    let points: Vec<Vec3> = (0..=16)
        .map(|i| {
            let a = TAU * (i % 16) as f64 / 16.0;
            v3(20.0 * a.cos(), 16.0 * a.sin(), 6.0 * (2.0 * a + 0.5).sin())
        })
        .collect();
    // `through` leaves its ends free, so the seam has a corner. Round it off by taking the middle of three laps.
    let laps: Vec<Vec3> = (0..=48).map(|i| points[i % 16]).collect();
    let three = Spline::through(&laps).unwrap();
    let (t0, t1) = three.domain();
    let third = (t1 - t0) / 3.0;
    let lap = three.sub(t0 + third, t0 + 2.0 * third).unwrap();
    assert!(lap.start().dist(lap.end()) < 1e-9);
    let (u0, u1) = lap.domain();
    let frame = square_to(lap.start(), lap.derivative(u0));
    let body = sweep_to(&Profile::new(Wire::rect_centered(3.0, 2.0)), &frame, &[PathPiece::Spline(Arc::new(lap.clone()))]);
    check(&body, 6.0 * lap.length(u0, u1), 2e-8, "closed wire");
    assert_eq!(validate(&body).unwrap().genus, vec![1]);
}

#[test]
fn lines_arcs_and_splines_together() {
    // Up, a spline that leaves straight up and comes in along x, on along x, then a corner and down.
    let bend = Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], vec![v3(0.0, 0.0, 10.0), v3(0.0, 0.0, 16.0), v3(3.0, 0.0, 20.0), v3(10.0, 0.0, 20.0)], vec![1.0; 4]).unwrap();
    let path = [
        line(v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 10.0)),
        PathPiece::Spline(Arc::new(bend.clone())),
        line(v3(10.0, 0.0, 20.0), v3(18.0, 0.0, 20.0)),
        line(v3(18.0, 0.0, 20.0), v3(18.0, 0.0, 12.0)),
        PathPiece::Arc { center: v3(18.0, 5.0, 12.0), axis: v3(1.0, 0.0, 0.0), from: v3(18.0, 0.0, 12.0), angle: PI / 2.0 },
    ];
    let length = 10.0 + bend.length(0.0, 1.0) + 8.0 + 8.0 + 5.0 * PI / 2.0;
    let body = sweep_to(&circle(1.0), &Frame::WORLD, &path);
    check(&body, PI * length, 1e-9, "mixed");
    // The lines and the arc keep their exact surfaces.
    let count = |f: fn(&Surface) -> bool| body.faces.iter().filter(|x| f(&x.surface)).count();
    assert_eq!(count(|s| matches!(s, Surface::Cylinder { .. })), 6);
    assert_eq!(count(|s| matches!(s, Surface::Torus { .. })), 2);
    assert_eq!(count(|s| matches!(s, Surface::Free { .. })), 2);
}

/// Points on fitted faces are the profile's distance from the path, measured against the spline itself.
#[test]
fn a_tube_is_its_radius_from_the_path() {
    let (piece, s) = free(&[v3(0.0, 0.0, 0.0), v3(4.0, 3.0, 10.0), v3(-2.0, 9.0, 18.0), v3(-9.0, 4.0, 27.0)]);
    let (t0, t1) = s.domain();
    let body = sweep_to(&circle(1.0), &square_to(s.start(), s.derivative(t0)), &[piece]);
    let mut worst = 0.0f64;
    for f in &body.faces {
        if let Surface::Free { patch, .. } = &f.surface {
            let ((u0, u1), (v0, v1)) = patch.domain();
            for i in 0..=20 {
                for j in 0..=300 {
                    let p = patch.eval(u0 + (u1 - u0) * i as f64 / 20.0, v0 + (v1 - v0) * j as f64 / 300.0);
                    worst = worst.max((s.closest(p, t0, t1).1 - 1.0).abs());
                }
            }
        }
    }
    assert!(worst > 1e-12 && worst < 1.1e-7, "{worst:e}");
}

#[test]
fn a_crease_in_a_spline_is_a_corner() {
    // A quadratic with a double knot: two bends meeting at an angle.
    let p = [v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 8.0), v3(4.0, 0.0, 12.0), v3(12.0, 0.0, 12.0), v3(16.0, 0.0, 4.0)];
    let s = Spline::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0], p.to_vec(), vec![1.0; 5]).unwrap();
    let body = sweep_to(&Profile::new(Wire::rect_centered(1.0, 1.0)), &Frame::WORLD, &[PathPiece::Spline(Arc::new(s))]);
    // Its flat side, worked out here: each parabola moved half a unit either way, running on by its own formula past the
    // corner, and cut where it crosses the other one moved alike.
    let moved = |k: usize, t: f64, d: f64| -> Vec2 {
        let (a, b, c) = (p[2 * k], p[2 * k + 1], p[2 * k + 2]);
        let at = a * ((1.0 - t) * (1.0 - t)) + b * (2.0 * t * (1.0 - t)) + c * (t * t);
        let along = ((b - a) * (1.0 - t) + (c - b) * t).normalized();
        v2(at.x + along.z * d, at.z - along.x * d)
    };
    let n = 20_000;
    let side = |d: f64| -> Vec<Vec2> {
        let (mut x, mut y) = (1.0, 0.0);
        for _ in 0..50 {
            let h = 1e-6;
            let e = moved(1, y, d) - moved(0, x, d);
            let (a, b) = ((moved(0, x + h, d) - moved(0, x - h, d)) * (0.5 / h), (moved(1, y + h, d) - moved(1, y - h, d)) * (0.5 / h));
            let det = a.cross(b);
            x += e.cross(b) / det;
            y += e.cross(a) / det;
        }
        let mut out: Vec<Vec2> = (0..=n).map(|i| moved(0, x * i as f64 / n as f64, d)).collect();
        out.extend((0..=n).map(|i| moved(1, y + (1.0 - y) * i as f64 / n as f64, d)));
        out
    };
    let mut ring = side(-0.5);
    ring.extend(side(0.5).into_iter().rev());
    let area: f64 = (0..ring.len()).map(|i| ring[i].cross(ring[(i + 1) % ring.len()]) / 2.0).sum::<f64>().abs();
    check(&body, area, 2e-8, "crease");
}

// ----- Refusals -----

#[test]
fn what_would_fold_or_cross_is_refused_saying_where() {
    let plain = SweepOptions::default();
    // A bend of radius 2 or so at the top, with a profile 3 wide.
    let tight = Spline::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 20.0), v3(4.0, 0.0, 0.0)], vec![1.0; 3]).unwrap();
    refused(&circle(1.5), &Frame::WORLD, &[PathPiece::Spline(Arc::new(tight))], &plain, "too tight");
    // Two straight pieces crossing, joined round by corners.
    let p = [v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 20.0), v3(10.0, 0.0, 20.0), v3(10.0, 0.0, 10.0), v3(-10.0, 0.0, 10.0)];
    let path: Vec<PathPiece> = p.windows(2).map(|w| line(w[0], w[1])).collect();
    refused(&circle(1.0), &Frame::WORLD, &path, &plain, "runs into itself near");
    // The same passing by behind, clear and then not.
    for (y, clear) in [(2.1, true), (1.9, false)] {
        let p = [v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 20.0), v3(10.0, 0.0, 20.0), v3(10.0, y, 20.0), v3(10.0, y, 10.0), v3(-10.0, y, 10.0)];
        let path: Vec<PathPiece> = p.windows(2).map(|w| line(w[0], w[1])).collect();
        let made = sweep_path(&circle(1.0), &Frame::WORLD, &path, &plain, 1);
        // Between the corners at the top it needs the room, so a short piece is refused for that instead.
        match (clear, made) {
            (true, Ok(b)) => assert!(validate(&b).is_ok()),
            (_, Err(e)) => assert!(!clear, "{e}"),
            (false, Ok(_)) => panic!("it should run into itself"),
        }
    }
    // A mitre with no room.
    let p = [v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 10.0), v3(1.0, 0.0, 10.0), v3(1.0, 0.0, 0.0)];
    let path: Vec<PathPiece> = p.windows(2).map(|w| line(w[0], w[1])).collect();
    refused(&circle(1.0), &Frame::WORLD, &path, &plain, "too short for the mitre at each end of it");
    // Straight back.
    let path = [line(v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 10.0)), PathPiece::Line { from: v3(0.0, 0.0, 10.0), to: v3(0.0, 0.01, 0.0) }];
    refused(&circle(1.0), &Frame::WORLD, &path, &plain, "turns back on itself at (0.0000, 0.0000, 10.0000)");
    // A corner whose curve leaves its plane.
    let path = [line(v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 10.0)), PathPiece::Arc { center: v3(5.0, 5.0, 10.0), axis: Vec3::Z, from: v3(0.0, 5.0, 10.0), angle: 1.0 }];
    refused(&circle(1.0), &Frame::WORLD, &path, &plain, "pieces that don't join");
    let path = [line(v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 10.0)), PathPiece::Arc { center: v3(5.0, 0.0, 10.0), axis: Vec3::Z, from: v3(0.0, 0.0, 10.0), angle: 1.0 }];
    refused(&circle(1.0), &Frame::WORLD, &path, &plain, "can't be mitred");
}

/// Where the middle of a body is, from its mesh.
fn middle_of(b: &Body) -> Vec3 {
    let mesh = tessellate(b, &TessParams::for_size(b.aabb().diagonal())).unwrap();
    let (mut sum, mut six) = (Vec3::ZERO, 0.0);
    for t in &mesh.triangles {
        let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
        let v = a.dot(b.cross(c));
        sum = sum + (a + b + c) * (v / 4.0);
        six += v;
    }
    sum * (1.0 / six)
}

/// Behind the profile's plane it's the mirror image of what it is in front.
#[test]
fn a_path_can_set_off_behind_the_profile() {
    let profile = Profile::new(Wire::polygon(&[v2(0.3, -0.5), v2(1.8, -0.5), v2(1.8, 0.2), v2(0.9, 1.4)])).with_hole(Wire::circle(v2(1.2, 0.2), 0.25));
    let points = [v3(0.0, 0.0, 0.0), v3(1.0, 4.0, 10.0), v3(-4.0, 9.0, 19.0)];
    let over = |p: Vec3| v3(p.x, p.y, -p.z);
    let corner = [line(v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 9.0)), line(v3(0.0, 0.0, 9.0), v3(5.0, 8.0, 12.0))];
    let corner_over = [line(v3(0.0, 0.0, 0.0), v3(0.0, 0.0, -9.0)), line(v3(0.0, 0.0, -9.0), v3(5.0, 8.0, -12.0))];
    for (up, down) in [(vec![free(&points).0], vec![free(&points.map(over)).0]), (corner.to_vec(), corner_over.to_vec())] {
        let (a, b) = (sweep_to(&profile, &Frame::WORLD, &up), sweep_to(&profile, &Frame::WORLD, &down));
        let (va, vb) = (mass_properties(&a).volume, mass_properties(&b).volume);
        assert!(va > 0.0 && (va - vb).abs() < 1e-7 * va, "{va} {vb}");
        let (ma, mb) = (middle_of(&a), over(middle_of(&b)));
        assert!(ma.dist(mb) < 1e-3, "{ma:?} {mb:?}");
    }
}

/// Going round a skew frame turns the profile, by the angle its corners' turns come to together, worked out here on its own.
#[test]
fn a_ring_with_corners_that_isnt_flat_says_how_far_it_turns() {
    let p = [v3(0.0, 0.0, -6.0), v3(0.0, 0.0, 6.0), v3(12.0, 0.0, 6.0), v3(12.0, 12.0, 6.0)];
    let path: Vec<PathPiece> = (0..4).map(|i| line(p[i], p[(i + 1) % 4])).collect();
    let way = |i: usize| (p[(i + 1) % 4] - p[i % 4]).normalized();
    let mut x = Vec3::X;
    for i in 0..4 {
        // The least turn from one way to the next, by Rodrigues.
        let (a, b) = (way(i), way((i + 1) % 4));
        let k = a.cross(b);
        x = x * a.dot(b) + k.cross(x) + k * (k.dot(x) / (1.0 + a.dot(b)));
    }
    let turned = x.dot(Vec3::X).acos().to_degrees();
    assert!((turned - 60.0).abs() < 1e-9, "{turned}");
    let profile = Profile::new(Wire::rect_centered(1.0, 0.6));
    refused(&profile, &Frame::WORLD, &path, &SweepOptions::default(), &format!("leaves the profile turned by {turned:.4} degrees"));
}
