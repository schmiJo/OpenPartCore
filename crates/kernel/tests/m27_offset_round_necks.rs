//! Offset and shell past half the width of a round neck. Each volume is held against a closed form, or against the moved
//! outline's own integral about the axis.

use coreshape::boolean::{subtract, union};
use coreshape::profile::{PathBuilder, Profile};
use coreshape::*;
use std::f64::consts::PI;

const BASE: u32 = 1;

fn along_x(p: Vec3) -> Frame {
    Frame::new(p, Vec3::X, Vec3::Y)
}

fn ball(x: f64, r: f64) -> Body {
    sphere(&along_x(v3(x, 0.0, 0.0)), r, BASE).unwrap()
}

fn volume(b: &Body) -> f64 {
    validate(b).unwrap();
    let mesh = tessellate(b, &TessParams { chord: 2e-3, angle: 0.06 }).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);
    let props = mass_properties(b);
    assert!((mesh.volume() - props.volume).abs() < 2e-3 * props.volume, "mesh {} against {}", mesh.volume(), props.volume);
    props.volume
}

fn close(got: f64, want: f64, what: &str) {
    println!("{what}: {got} wanted {want} (relative {:.1e})", (got - want) / want);
    assert!((got - want).abs() < 1e-7 * want, "{what}: {got} against {want}");
}

fn of_ball(r: f64) -> f64 {
    4.0 / 3.0 * PI * r.powi(3)
}

/// Two balls of radius 10, 40 apart, and a rod of radius 3 between them.
fn dumbbell() -> Body {
    let rod = cylinder(&along_x(Vec3::ZERO), 3.0, 40.0, 2).unwrap();
    union(&union(&ball(0.0, 10.0), &rod).unwrap(), &ball(40.0, 10.0)).unwrap()
}

/// The same with a flare of radius `r` where the rod meets each ball, and the volume it leaves moved in by `d`.
fn flared(r: f64) -> Body {
    let bell = dumbbell();
    let rims: Vec<usize> = (0..bell.edges.len()).filter(|&e| (bell.edges[e].eval_mid().x - 91f64.sqrt()).abs().min((bell.edges[e].eval_mid().x - 40.0 + 91f64.sqrt()).abs()) < 1e-6).collect();
    fillet(&bell, &rims, r, 3).unwrap()
}

/// A flared half moved in by `d`: the ball, 10 - d, up to where the flare leaves it, and the flare's point past it.
fn flared_half(r: f64, d: f64) -> f64 {
    // The flare's circle, of radius r, touches the ball outside and the rod.
    let y = 3.0 + r;
    let x = ((10.0 + r) * (10.0 + r) - y * y).sqrt();
    let big = r + d;
    let radius = |at: f64| -> f64 {
        let from = x * (10.0 - d) / (10.0 + r);
        if at < from { ((10.0 - d).powi(2) - at * at).max(0.0).sqrt() } else { (y - (big * big - (at - x).powi(2)).max(0.0).sqrt()).max(0.0) }
    };
    let (join, tip) = (x * (10.0 - d) / (10.0 + r), x - (big * big - y * y).sqrt());
    // Simpson on each stretch, smooth inside.
    let area = |a: f64, b: f64| {
        let n = 20000;
        let h = (b - a) / n as f64;
        (0..=n).map(|i| radius(a + h * i as f64).powi(2) * PI * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0
    };
    area(-(10.0 - d), join) + area(join + 1e-13, tip)
}

#[test]
fn a_rod_between_two_balls_comes_apart() {
    let bell = dumbbell();
    for d in [3.5, 5.0, 8.0] {
        let moved = offset(&bell, -d).unwrap();
        assert_eq!(moved.solid_count(), 2);
        close(volume(&moved), 2.0 * of_ball(10.0 - d), &format!("two balls by {d}"));
        close(volume(&shell(&bell, &[], d, 9).unwrap()), volume(&bell) - 2.0 * of_ball(10.0 - d), &format!("shelled by {d}"));
    }
    // Not past half its width, it stays one.
    assert_eq!(offset(&bell, -2.5).unwrap().solid_count(), 1);
}

#[test]
fn a_flared_neck_leaves_a_point_on_each_side() {
    for r in [2.0, 4.0] {
        let bell = flared(r);
        for d in [3.5, 5.0] {
            let moved = offset(&bell, -d).unwrap();
            assert_eq!(moved.solid_count(), 2);
            close(volume(&moved), 2.0 * flared_half(r, d), &format!("flare {r} by {d}"));
            close(volume(&shell(&bell, &[], d, 9).unwrap()), volume(&bell) - 2.0 * flared_half(r, d), &format!("flare {r} shelled by {d}"));
        }
    }
}

#[test]
fn a_flared_neck_with_a_hole_beside_it() {
    // A hole across one ball, clear of the neck: taken off, moved, and put back.
    let bell = flared(2.0);
    let hole = cylinder(&Frame { origin: v3(-3.0, 0.0, -20.0), ..Frame::WORLD }, 1.0, 40.0, 7).unwrap();
    let part = subtract(&bell, &hole).unwrap();
    let d = 3.5;
    let moved = offset(&part, -d).unwrap();
    let wide = cylinder(&Frame { origin: v3(-3.0, 0.0, -20.0), ..Frame::WORLD }, 1.0 + d, 40.0, 7).unwrap();
    let want = subtract(&offset(&bell, -d).unwrap(), &wide).unwrap();
    close(volume(&moved), volume(&want), "with a hole");
}

#[test]
fn a_rod_off_the_balls_middle_comes_apart() {
    // Nothing here turns about one axis, so it's cut across.
    let rod = cylinder(&along_x(v3(0.0, 4.0, 1.0)), 2.0, 40.0, 2).unwrap();
    let bell = union(&union(&ball(0.0, 10.0), &rod).unwrap(), &ball(40.0, 12.0)).unwrap();
    for d in [2.5, 6.0] {
        let moved = offset(&bell, -d).unwrap();
        assert_eq!(moved.solid_count(), 2);
        close(volume(&moved), of_ball(10.0 - d) + of_ball(12.0 - d), &format!("off the middle by {d}"));
    }
}

#[test]
fn a_rod_between_two_blocks_comes_apart() {
    let block = |x: f64| box_solid(&Frame { origin: v3(x, -10.0, -10.0), ..Frame::WORLD }, 20.0, 20.0, 20.0, BASE).unwrap();
    let rod = cylinder(&along_x(v3(10.0, 1.0, 2.0)), 3.0, 40.0, 2).unwrap();
    let bell = union(&union(&block(0.0), &rod).unwrap(), &block(40.0)).unwrap();
    let moved = offset(&bell, -4.0).unwrap();
    close(volume(&moved), 2.0 * 12f64.powi(3), "blocks");
    let oval = Spline::ellipse_arc(Vec3::ZERO, Vec3::X, Vec3::Y, 4.0, 2.0, 0.0, 2.0 * PI).unwrap();
    let rod = extrude(&Profile::new(PathBuilder::new(v2(4.0, 0.0)).spline_to(oval).close()), &along_x(v3(10.0, 0.0, 0.0)), 40.0, 2).unwrap();
    let bell = union(&union(&block(0.0), &rod).unwrap(), &block(40.0)).unwrap();
    close(volume(&offset(&bell, -5.0).unwrap()), 2.0 * 1000.0, "blocks on an oval rod");
}

#[test]
fn an_hourglass_comes_apart_at_its_waist() {
    // Turned: a waist of radius 2 between two discs of radius 12, cut by a circle of radius 10.
    let outline = PathBuilder::new(v2(0.0, -10.0)).line_to(v2(12.0, -10.0)).arc_to(v2(12.0, 10.0), v2(12.0, 0.0), false).line_to(v2(0.0, 10.0)).close();
    let glass = revolve(&Profile::new(outline), &Frame::WORLD, 2.0 * PI, BASE).unwrap();
    let d = 3.0;
    let moved = offset(&glass, -d).unwrap();
    assert_eq!(moved.solid_count(), 2);
    // Each side: under z = 7, outside the circle of radius 13 about (12, 0).
    let tip = (169f64 - 144.0).sqrt();
    let n = 20000;
    let h = (7.0 - tip) / n as f64;
    let half = (0..=n).map(|i| (12.0 - (169.0 - (tip + h * i as f64).powi(2)).sqrt()).powi(2) * PI * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0;
    close(volume(&moved), 2.0 * half, "hourglass");
    // Names are the part's own.
    let mut names: Vec<_> = moved.faces.iter().map(|f| f.tag).collect();
    names.sort();
    names.dedup();
    assert!(names.iter().all(|t| glass.faces.iter().any(|f| f.tag == *t)));
}

#[test]
fn a_neck_and_two_balls_of_different_size() {
    // The smaller ball goes altogether.
    let rod = cylinder(&along_x(Vec3::ZERO), 2.0, 40.0, 2).unwrap();
    let bell = union(&union(&ball(0.0, 10.0), &rod).unwrap(), &ball(40.0, 4.0)).unwrap();
    let moved = offset(&bell, -5.0).unwrap();
    assert_eq!(moved.solid_count(), 1);
    close(volume(&moved), of_ball(5.0), "one ball left");
}

#[test]
fn a_rod_across_a_seam_deletes() {
    // Standing on a ball and on a cylinder, on the seam between their halves.
    let stub = cylinder(&along_x(v3(0.0, 4.0, 1.0)), 2.0, 15.0, 2).unwrap();
    let body = union(&ball(0.0, 10.0), &stub).unwrap();
    let rod: Vec<usize> = (0..body.faces.len()).filter(|&f| body.faces[f].tag.feature == 2).collect();
    close(volume(&delete_faces(&body, &rod).unwrap()), of_ball(10.0), "off a ball");
    for turn in 0..8 {
        let bar = cylinder(&Frame { origin: v3(0.0, 0.0, -20.0), ..Frame::WORLD }, 5.0, 40.0, BASE).unwrap();
        let (s, c) = (PI * turn as f64 / 4.0).sin_cos();
        let out = v3(c, s, 0.0);
        for (what, body) in [
            ("off", union(&bar, &cylinder(&Frame::new(Vec3::ZERO, out, Vec3::Z), 2.0, 9.0, 2).unwrap()).unwrap()),
            ("out of", subtract(&bar, &cylinder(&Frame::new(out * 3.0, out, Vec3::Z), 2.0, 9.0, 2).unwrap()).unwrap()),
        ] {
            let rod: Vec<usize> = (0..body.faces.len()).filter(|&f| body.faces[f].tag.feature == 2).collect();
            close(volume(&delete_faces(&body, &rod).unwrap()), PI * 25.0 * 40.0, &format!("{what} a bar at {turn}"));
        }
    }
}
