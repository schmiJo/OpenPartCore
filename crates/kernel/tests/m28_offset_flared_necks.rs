//! Offset and shell past half the width of a neck that isn't a straight rod, on a part that doesn't turn about its axis, or
//! between lofted and extruded walls; and moving out, where a gap closes the same way. Each volume is held against an
//! integral of the moved walls worked out here from their outlines, which uses nothing the kernel moved.

use coreshape::boolean::{subtract, union};
use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::*;
use std::f64::consts::PI;

fn along_x(x: f64, y: f64, z: f64) -> Frame {
    Frame::new(v3(x, y, z), Vec3::X, Vec3::Y)
}

fn cube(x: f64, w: f64) -> Body {
    box_solid(&Frame { origin: v3(x, -w / 2.0, -w / 2.0), ..Frame::WORLD }, w, w, w, 1).unwrap()
}

fn volume(b: &Body) -> f64 {
    validate(b).unwrap();
    let mesh = tessellate(b, &TessParams { chord: 2e-3, angle: 0.06 }).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);
    let props = mass_properties(b);
    assert!((mesh.volume() - props.volume).abs() < 3e-3 * props.volume, "mesh {} against {}", mesh.volume(), props.volume);
    props.volume
}

fn close(got: f64, want: f64, what: &str) {
    println!("{what}: {got} wanted {want} (relative {:.1e})", (got - want) / want);
    assert!((got - want).abs() < 1e-7 * want, "{what}: {got} against {want}");
}

/// Simpson's rule on `f` from `a` to `b`.
fn integral(a: f64, b: f64, f: impl Fn(f64) -> f64) -> f64 {
    let n = 4000;
    let h = (b - a) / n as f64;
    (0..=n).map(|i| f(a + h * i as f64) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0
}

/// Moved in, the names left are the part's own, and shelled by as much, the hollow is what moving in gives.
fn check(part: &Body, d: f64, want: f64, solids: usize, what: &str) -> Body {
    let moved = offset(part, -d).unwrap_or_else(|e| panic!("{what} by {d}: {e}"));
    assert_eq!(moved.solid_count(), solids, "{what}");
    close(volume(&moved), want, &format!("{what} by {d}"));
    assert!(moved.faces.iter().all(|f| part.faces.iter().any(|g| g.tag == f.tag)), "{what}: a name that isn't the part's");
    close(volume(&shell(part, &[], d, 9).unwrap()), volume(part) - want, &format!("{what} shelled by {d}"));
    moved
}

/// A wall's outline, as its distance from the neck's middle at each place along it, with its slope, moved in by `d`: the
/// integral of `area` of that distance, from where the walls meet to `end`. `from` is somewhere the walls have crossed.
fn lobe(wall: &dyn Fn(f64) -> (f64, f64), d: f64, from: f64, last: f64, end: f64, area: &dyn Fn(f64) -> f64) -> f64 {
    let moved = |t: f64| {
        let (r, slope) = wall(t);
        let k = (1.0 + slope * slope).sqrt();
        // Inward is down, and along towards the lobe as the wall rises.
        (t + d * slope / k, r - d / k)
    };
    let find = |f: &dyn Fn(f64) -> f64| {
        let (mut a, mut b) = (from, last);
        assert!(f(a) < 0.0 && f(b) > 0.0);
        for _ in 0..200 {
            let m = (a + b) / 2.0;
            if f(m) < 0.0 {
                a = m;
            } else {
                b = m;
            }
        }
        (a + b) / 2.0
    };
    let (tip, stop) = (find(&|t| moved(t).1), find(&|t| moved(t).0 - end));
    integral(tip, stop, |t| {
        let h = 1e-5;
        area(moved(t).1) * (moved(t + h).0 - moved(t - h).0) / (2.0 * h)
    })
}

#[test]
fn a_filleted_rod_between_blocks_off_the_middle() {
    let rod = cylinder(&along_x(10.0, 1.0, 2.0), 3.0, 40.0, 2).unwrap();
    let bell = union(&union(&cube(-6.0, 26.0), &rod).unwrap(), &cube(40.0, 26.0)).unwrap();
    let rims: Vec<usize> = (0..bell.edges.len()).filter(|&e| matches!(bell.edges[e].curve, Curve::Circle { .. })).collect();
    let part = fillet(&bell, &rims, 2.0, 3).unwrap();
    // Just past half the rod, and well past it. The fillet's circle has its middle 2 off the block and 5 off the rod's.
    for d in [3.2f64, 4.0] {
        let r = 2.0 + d;
        let tip = 2.0 - (r * r - 25.0).sqrt();
        let mound = integral(-d, tip, |z| PI * (5.0 - (r * r - (z - 2.0).powi(2)).max(0.0).sqrt()).powi(2));
        check(&part, d, 2.0 * ((26.0 - 2.0 * d).powi(3) + mound), 2, "filleted rod");
    }
}

#[test]
fn cones_tip_to_tip_off_the_middle_of_blocks() {
    let path = PathBuilder::new(v2(0.0, -10.0)).line_to(v2(8.0, -10.0)).line_to(v2(2.0, 0.0)).line_to(v2(8.0, 10.0)).line_to(v2(0.0, 10.0)).close();
    let waist = revolve(&Profile::new(path), &along_x(30.0, 1.0, 0.5), TAU, 2).unwrap();
    let part = union(&union(&cube(0.0, 22.0), &waist).unwrap(), &cube(38.0, 22.0)).unwrap();
    // This used to leave the two blocks, and nothing of either cone: a face that partly gives way was taken off whole.
    for d in [2.5f64, 4.0] {
        // The cones' sides go 0.6 out for each 1 along, from 2.
        let shift = 0.6f64.hypot(1.0) * d - 2.0;
        let (tip, base) = (shift / 0.6, 8.0 + d);
        let r = 0.6 * base - shift;
        check(&part, d, 2.0 * ((22.0 - 2.0 * d).powi(3) + PI * r * r * (base - tip) / 3.0), 2, "cones on blocks");
    }
}

#[test]
fn cones_between_balls_off_their_middles() {
    let path = PathBuilder::new(v2(0.0, -15.0)).line_to(v2(5.0, -15.0)).line_to(v2(2.0, 0.0)).line_to(v2(5.0, 15.0)).line_to(v2(0.0, 15.0)).close();
    let waist = revolve(&Profile::new(path), &along_x(20.0, 1.5, 1.0), TAU, 2).unwrap();
    let ball = |x: f64| sphere(&along_x(x, 0.0, 0.0), 12.0, 1).unwrap();
    let part = union(&union(&ball(0.0), &waist).unwrap(), &ball(40.0)).unwrap();
    // At 2.5 the cone's rim still crosses the ball's seam, and at 4 it has shrunk clear of it.
    for d in [2.5f64, 4.0] {
        let big = 12.0 - d;
        let shift = 0.2f64.hypot(1.0) * d - 2.0;
        // Outside the ball, over each place across the cone: out to where the cone's side is.
        let above = |rho: f64, a: f64| {
            let (y, z) = (1.5 + rho * a.cos(), 1.0 + rho * a.sin());
            20.0 - (rho + shift) / 0.2 - (big * big - y * y - z * z).sqrt()
        };
        let cap = integral(0.0, 2.0 * PI, |a| {
            let (mut lo, mut hi) = (0.0, 4.0);
            for _ in 0..60 {
                let m = (lo + hi) / 2.0;
                if above(m, a) > 0.0 { lo = m } else { hi = m }
            }
            let n = 200;
            let h = lo / n as f64;
            (0..=n).map(|i| above(h * i as f64, a) * h * i as f64 * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0
        });
        check(&part, d, 2.0 * (4.0 / 3.0 * PI * big.powi(3) + cap), 2, "cones on balls");
    }
}

/// Between two spline sides, 10 off the middle at the ends, 20 either way, and 3 halfway.
fn hourglass() -> Body {
    let side = |y: f64| Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0, 2.0], [(20.0, 10.0), (12.0, 9.0), (0.0, -3.0), (-12.0, 9.0), (-20.0, 10.0)].map(|p| v3(p.0, y * p.1, 0.0)).to_vec(), vec![1.0; 5]).unwrap();
    let path = PathBuilder::new(v2(20.0, 10.0)).spline_to(side(1.0)).line_to(v2(-20.0, -10.0)).spline_to(side(-1.0).reversed()).close();
    extrude(&Profile::new(path), &Frame::WORLD, 15.0, 2).unwrap()
}

/// Half of what it is in outline, moved in by `d` with its ends moved to `end`.
fn half_an_hourglass(d: f64, end: f64) -> f64 {
    // The side from the middle out, by its own cubic: the second half of the spline above.
    let p = [(0.0, 3.0), (6.0, 3.0), (12.0, 9.0), (20.0, 10.0)];
    let bezier = |t: f64, k: usize| {
        let c = p.map(|q| if k == 0 { q.0 } else { q.1 });
        let s = 1.0 - t;
        (c[0] * s * s * s + 3.0 * c[1] * s * s * t + 3.0 * c[2] * s * t * t + c[3] * t * t * t, 3.0 * ((c[1] - c[0]) * s * s + 2.0 * (c[2] - c[1]) * s * t + (c[3] - c[2]) * t * t))
    };
    let wall = |x: f64| {
        let (mut a, mut b) = (0.0, 1.0);
        for _ in 0..100 {
            let m = (a + b) / 2.0;
            if bezier(m, 0).0 < x { a = m } else { b = m }
        }
        let ((_, dx), (y, dy)) = (bezier(a, 0), bezier(a, 1));
        (y, dy / dx)
    };
    lobe(&wall, d, 1e-3, 19.99, end, &|y| 2.0 * y)
}

#[test]
fn an_extruded_hourglass() {
    let part = hourglass();
    check(&part, 3.5, 2.0 * half_an_hourglass(3.5, 16.5) * 8.0, 2, "hourglass");
}

#[test]
fn a_slot_that_pinches_shut_moving_out() {
    let slab = box_solid(&Frame { origin: v3(-30.0, -20.0, 1.0), ..Frame::WORLD }, 60.0, 40.0, 10.0, 7).unwrap();
    let part = subtract(&slab, &hourglass()).unwrap();
    let moved = offset(&part, 3.5).unwrap();
    close(volume(&moved), 67.0 * 47.0 * 17.0 - 2.0 * half_an_hourglass(3.5, 16.5) * 17.0, "pinched slot");
    assert!(moved.faces.iter().all(|f| part.faces.iter().any(|g| g.tag == f.tag)));
}

#[test]
fn a_hole_sunk_from_both_sides_closes_in_the_middle() {
    let path = PathBuilder::new(v2(0.0, -11.0)).line_to(v2(8.0, -11.0)).line_to(v2(2.0, 0.0)).line_to(v2(8.0, 11.0)).line_to(v2(0.0, 11.0)).close();
    let sink = revolve(&Profile::new(path), &Frame { origin: v3(30.0, 1.0, 10.0), ..Frame::WORLD }, TAU, 2).unwrap();
    let part = subtract(&box_solid(&Frame { origin: v3(0.0, -20.0, 0.0), ..Frame::WORLD }, 60.0, 40.0, 20.0, 1).unwrap(), &sink).unwrap();
    for d in [2.5f64, 3.0] {
        let k = 6.0f64 / 11.0;
        let shift = k.hypot(1.0) * d - 2.0;
        let (tip, top) = (shift / k, 10.0 + d);
        let cone = PI * (k * top - shift).powi(2) * (top - tip) / 3.0;
        let moved = offset(&part, d).unwrap();
        close(volume(&moved), (60.0 + 2.0 * d) * (40.0 + 2.0 * d) * (20.0 + 2.0 * d) - 2.0 * cone, &format!("sunk hole by {d}"));
    }
}

/// The middle of a loft through three sections, 0, 15 and 30 along: a parabola through them.
fn through(a: f64, b: f64, c: f64) -> impl Fn(f64) -> (f64, f64) {
    let (p, q) = ((a - 2.0 * b + c) / 450.0, (4.0 * b - 3.0 * a - c) / 30.0);
    move |x| (a + q * x + p * x * x, q + 2.0 * p * x)
}

#[test]
fn a_loft_between_circles() {
    let circle = |r: f64| Profile::new(Wire::circle(v2(0.0, 0.0), r));
    let at = |x: f64| along_x(x, 1.0, 2.0);
    let part = loft(&[(&circle(8.0), at(0.0)), (&circle(3.0), at(15.0)), (&circle(9.0), at(30.0))], 1).unwrap();
    let (there, back) = (through(8.0, 3.0, 9.0), through(9.0, 3.0, 8.0));
    let d = 3.5;
    let round = |r: f64| PI * r * r;
    check(&part, d, lobe(&there, d, 14.0, 30.0, 30.0 - d, &round) + lobe(&back, d, 16.0, 30.0, 30.0 - d, &round), 2, "round loft");
}

#[test]
fn a_loft_between_rectangles_leaves_ridges() {
    let rect = |w: f64, h: f64| Profile::new(Wire::rect_centered(w, h));
    let at = |x: f64| along_x(x, 1.0, 2.0);
    let d = 3.0;
    for (w, h) in [(5.0, 8.0), (5.0, 5.0)] {
        let part = loft(&[(&rect(16.0, 14.0), at(0.0)), (&rect(w, h), at(15.0)), (&rect(16.0, 14.0), at(30.0))], 1).unwrap();
        // Each wall is one curve all the way across, so a section of what's left is a rectangle, whose sides are the
        // walls' moved curves at that place.
        let half = |a: f64, b: f64, x: f64| {
            let wall = through(a / 2.0, b / 2.0, a / 2.0);
            let (mut lo, mut hi) = (15.0, 40.0);
            for _ in 0..100 {
                let m = (lo + hi) / 2.0;
                let (_, s) = wall(m);
                if m + d * s / s.hypot(1.0) < x { lo = m } else { hi = m }
            }
            let (r, s) = wall(lo);
            r - d / s.hypot(1.0)
        };
        let both = |x: f64| (half(16.0, w, x), half(14.0, h, x));
        let (mut lo, mut hi) = (15.0, 27.0);
        for _ in 0..100 {
            let m = (lo + hi) / 2.0;
            let (p, q) = both(m);
            if p.min(q) < 0.0 { lo = m } else { hi = m }
        }
        let want = 2.0 * integral(hi, 30.0 - d, |x| {
            let (p, q) = both(x);
            4.0 * p * q
        });
        check(&part, d, want, 2, &format!("{w} by {h} loft"));
    }
}

#[test]
fn a_ring_parts_at_one_side_and_stays_whole() {
    // A square ring with a bite out of one side: that side parts, and the ring is one solid still.
    let ring = subtract(&box_solid(&Frame::WORLD, 60.0, 60.0, 20.0, 1).unwrap(), &box_solid(&Frame { origin: v3(12.0, 15.0, -1.0), ..Frame::WORLD }, 33.0, 30.0, 30.0, 2).unwrap()).unwrap();
    let part = subtract(&ring, &cylinder(&Frame { origin: v3(-26.0, 30.0, -1.0), ..Frame::WORLD }, 34.0, 30.0, 3).unwrap()).unwrap();
    let d = 3.0;
    // The frame moved in: its outside less its hole, and less the bite moved out, of radius 37 about x = -26, from x = 3 up
    // to 9, where the hole takes over between y = 12 and 48.
    let lens = integral(3.0, 9.0, |x| 2.0 * (37.0f64.powi(2) - (x + 26.0).powi(2)).sqrt());
    let past = integral(9.0, 11.0, |x| {
        let half = (37.0f64.powi(2) - (x + 26.0).powi(2)).max(0.0).sqrt();
        2.0 * (half - 18.0).max(0.0)
    });
    let area = 54.0 * 54.0 - 39.0 * 36.0 - lens - past;
    check(&part, d, area * 14.0, 1, "bitten ring");
}

#[test]
fn what_it_still_refuses_says_where() {
    // An oval neck's walls would close in a ridge that ends partway across a smooth face.
    let oval = |a: f64, b: f64| Profile::new(PathBuilder::new(v2(a, 0.0)).spline_to(Spline::ellipse_arc(Vec3::ZERO, Vec3::X, Vec3::Y, a, b, 0.0, TAU).unwrap()).close());
    let part = loft(&[(&oval(9.0, 7.0), along_x(0.0, 1.0, 2.0)), (&oval(4.0, 2.5), along_x(15.0, 1.0, 2.0)), (&oval(9.0, 7.0), along_x(30.0, 1.0, 2.0))], 1).unwrap();
    let why = offset(&part, -3.0).unwrap_err().to_string();
    assert!(why.contains("near") || why.contains("shrinks"), "{why}");
}

#[test]
fn a_dimple_is_only_filled_in_once_its_used_up() {
    // Moved out 4, the block's top is past the whole of a dimple of radius 5, but a place 5 from all of the part is still at
    // its middle. That used to come out filled in.
    let block = box_solid(&Frame::WORLD, 40.0, 40.0, 20.0, 1).unwrap();
    let part = subtract(&block, &sphere(&Frame { origin: v3(20.0, 20.0, 20.0), ..Frame::WORLD }, 5.0, 2).unwrap()).unwrap();
    let why = offset(&part, 4.0).unwrap_err().to_string();
    assert!(why.contains("a hollow near"), "{why}");
    close(volume(&offset(&part, 5.5).unwrap()), 51.0 * 51.0 * 31.0, "used up dimple");
    // The slot's floor, moved in, reaches a square corner past where its walls end, which isn't missing from the end walls.
    let slot = box_solid(&Frame { origin: v3(10.0, -1.0, 8.0), ..Frame::WORLD }, 8.0, 42.0, 20.0, 2).unwrap();
    let edge = (0..block.edges.len()).find(|&e| block.edges[e].eval_mid().dist(v3(20.0, 0.0, 20.0)) < 1e-9).unwrap();
    let part = subtract(&fillet(&block, &[edge], 1.4, 3).unwrap(), &slot).unwrap();
    let d = 2.25;
    let end = (40.0 - 2.0 * d) * (20.0 - 2.0 * d) - (8.0 + 2.0 * d) * 12.0;
    close(volume(&offset(&part, -d).unwrap()), end * (40.0 - 2.0 * d), "slotted block");
}

/// Two pockets by a thin side wall and each other, moved in by exactly half the thickness of what's under them, or beside
/// them, where the walls moved from either side come level.
#[test]
fn pockets_moved_in_by_just_half_a_wall() {
    let pocket = |x: f64, tag| box_solid(&Frame::translation(v3(x, 6.0, 5.0)), 12.0, 18.0, 15.0, tag).unwrap();
    let block = box_solid(&Frame::WORLD, 60.0, 30.0, 20.0, 1).unwrap();
    let part = subtract(&subtract(&block, &pocket(2.0, 2)).unwrap(), &pocket(16.0, 3)).unwrap();
    for d in [2.4f64, 2.5, 2.6, 3.0] {
        // The two are one by now, open at the side, and through the bottom from 2.5 on.
        let cut = 28.0 * (18.0 + 2.0 * d) * (20.0 - d - (5.0 - d).max(d));
        let want = (60.0 - 2.0 * d) * (30.0 - 2.0 * d) * (20.0 - 2.0 * d) - cut;
        let got = mass_properties(&offset(&part, -d).unwrap()).volume;
        assert!((got - want).abs() < 1e-9 * want, "by {d}: {got} against {want}");
    }
}
