//! Parts a few rounding errors away from touching: a Boolean refuses them, saying what's nearly the same and where, and in
//! no time. Asked to, one is laid exactly on the other by the smallest move that does it, which is known.

use coreshape::boolean::{boolean, settle};
use coreshape::*;

fn rod(r: f64, from: f64, to: f64, tag: u32) -> Body {
    cylinder(&Frame::translation(v3(0.0, 0.0, from)), r, to - from, tag).unwrap()
}

fn volume(b: &Body) -> f64 {
    if b.faces.is_empty() { 0.0 } else { mass_properties(b).volume }
}

/// A round housing with a hole, and a cover as wide with a spigot that has room in it, sunk in by some depth.
fn housing_and_cover(depth: f64) -> (Body, Body) {
    let z = 18.0 - depth;
    let housing = subtract(&rod(22.0, 0.0, 18.0, 1), &rod(11.0, -1.0, 20.0, 2)).unwrap();
    let cover = union(&rod(22.0, z, z + 4.0, 3), &rod(10.9, z - 2.9, z + 1.0, 4)).unwrap();
    (housing, cover)
}

#[test]
fn a_cover_nearly_in_line_is_refused_with_a_reason_or_right() {
    // The two outlines are this far apart where they're furthest, and where a vertex of one was taken to be on the other,
    // an edge came out with no length. Looking for which way it went never ended. Elsewhere it was an internal error.
    for depth in [0.0, 1.0] {
        let (a, b) = housing_and_cover(depth);
        let shared = PI * (484.0 - 121.0) * depth;
        let (va, vb) = (volume(&a), volume(&b));
        for off in [1.6e-7, 2.5e-7, 1e-6, 1e-5] {
            for along in [v3(1.0, 0.0, 0.0), v3(0.6, -0.8, 0.0), v3(-0.48, 0.6, 0.64)] {
                for turn in [0.0, 0.1] {
                    let b = b.transformed(&Frame::translation(along * off).compose(&Frame::rotation(Vec3::ZERO, Vec3::Z, turn)));
                    for (op, want) in [(BoolOp::Intersect, shared), (BoolOp::Union, va + vb - shared), (BoolOp::Subtract, va - shared)] {
                        match boolean(&a, &b, op) {
                            Ok(got) => assert!((volume(&got) - want).abs() < 8000.0 * off, "{depth} {off} {along:?} {turn} {op:?}: {} against {want}", volume(&got)),
                            Err(why) => assert!(matches!(why, Error::NearDegenerate(_)), "{depth} {off} {along:?} {turn} {op:?}: {why}"),
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn faces_nearly_the_same_are_named() {
    let (a, b) = housing_and_cover(1.0);
    let why = subtract(&a, &b.transformed(&Frame::translation(v3(1.6e-7, 0.0, 0.0)))).unwrap_err().to_string();
    assert!(why.contains("a cylinder of one part and a cylinder of the other are nearly in line near (") && why.contains("1.6e-7 mm apart"), "{why}");
    let numbers: Vec<f64> = why.split("near (").nth(1).unwrap().split(')').next().unwrap().split(", ").map(|n| n.parse().unwrap()).collect();
    assert!((numbers[0].hypot(numbers[1]) - 22.0).abs() < 1e-3 && (17.0..=18.0).contains(&numbers[2]), "{why}");
}

/// A body moved off by a nudge and a tilt, and how far that takes any corner of a box around it at the most.
fn nudged(b: &Body, by: &Frame) -> (Body, f64) {
    let Aabb { min, max } = b.aabb();
    let corners = [min.x, max.x].into_iter().flat_map(|x| [min.y, max.y].into_iter().flat_map(move |y| [min.z, max.z].map(|z| v3(x, y, z))));
    let far = corners.map(|p| by.to_world(p).dist(p)).fold(0.0, f64::max);
    (b.transformed(by), far)
}

#[test]
fn settling_undoes_a_nudge() {
    let (a, b) = housing_and_cover(0.0);
    let mut rng = Rng::new(7);
    let mut some = || v3(rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0));
    for _ in 0..40 {
        let by = Frame::translation(some() * 1e-6).compose(&Frame::rotation(v3(0.0, 0.0, 18.0), some(), 3e-8));
        let (moved, far) = nudged(&b, &by);
        let to = settle(&a, &moved, 1e-5, 0.0).unwrap();
        // It needn't turn back about the axis, which makes no difference to what's round, and so may go less far.
        assert!(to.moved < 1.5 * far, "{} for {far}", to.moved);
        let back = moved.transformed(&to.by);
        // The rim's faces are in line again, and the cover's underside is flat on the top of the housing.
        for f in &back.faces {
            match f.surface {
                Surface::Cylinder { frame, radius } if radius > 20.0 => {
                    assert!(frame.z.cross(Vec3::Z).norm() < 1e-12);
                    assert!((frame.origin.x.hypot(frame.origin.y)) < 1e-11);
                }
                Surface::Plane(frame) if (frame.origin.z - 18.0).abs() < 0.1 => assert!((frame.origin.z - 18.0).abs() < 1e-11),
                _ => {}
            }
        }
        // And no corner went further than it says.
        for (p, q) in moved.vertices.iter().zip(&back.vertices) {
            assert!(p.dist(*q) <= to.moved * (1.0 + 1e-6));
        }
    }
}

#[test]
fn nothing_is_settled_that_is_there_already_or_too_far_away() {
    let (a, b) = housing_and_cover(0.0);
    assert!(settle(&a, &b, 1e-5, 0.0).is_none());
    assert!(settle(&a, &b.transformed(&Frame::translation(v3(3e-5, 0.0, 3e-5))), 1e-5, 0.0).is_none());
}

#[test]
fn what_touches_along_a_line_is_left_with_the_gap_asked_for() {
    let plate = box_solid(&Frame::WORLD, 40.0, 30.0, 6.0, 1).unwrap();
    let rod = cylinder(&Frame::new(v3(5.0, 15.0, 10.0 - 3e-7), v3(1.0, 1e-8, 2e-8), Vec3::Y), 4.0, 20.0, 2).unwrap();
    for gap in [0.0, 5e-7] {
        let back = rod.transformed(&settle(&plate, &rod, 1e-5, gap).unwrap().by);
        let Some(Surface::Cylinder { frame, .. }) = back.faces.iter().map(|f| &f.surface).find(|s| matches!(s, Surface::Cylinder { .. })) else { panic!() };
        for x in [0.0, 20.0] {
            assert!((frame.to_world(v3(0.0, 0.0, x)).z - 10.0 - gap).abs() < 1e-12);
        }
    }
    // A block standing on the plate is left that far above it, and one that's level with it stays level.
    let block = |z: f64| box_solid(&Frame::translation(v3(5.0, 5.0, z)), 10.0, 10.0, 6.0, 2).unwrap();
    for (z, want) in [(6.0, 6.0 + 5e-7), (0.0, 0.0)] {
        let by = settle(&plate, &block(z + 2e-7), 1e-5, 5e-7).unwrap().by;
        assert!((by.to_world(v3(5.0, 5.0, z + 2e-7)).z - want).abs() < 1e-12, "{z}");
    }
    // And for one round part inside another, more room is less between the axes.
    let bore = subtract(&box_solid(&Frame::translation(v3(-10.0, -10.0, 0.0)), 20.0, 20.0, 9.0, 1).unwrap(), &cylinder(&Frame::translation(v3(0.0, 0.0, -1.0)), 5.0, 11.0, 2).unwrap()).unwrap();
    let pin = cylinder(&Frame::translation(v3(2.0 + 3e-7, 0.0, 0.0)), 3.0, 9.0, 3).unwrap();
    let by = settle(&bore, &pin, 1e-5, 5e-7).unwrap().by;
    assert!((by.to_world(v3(2.0 + 3e-7, 0.0, 0.0)).x - (2.0 - 5e-7)).abs() < 1e-12);
}

#[test]
fn a_tilt_counts_as_how_far_it_takes_the_part() {
    // Turned about the long way of the block, its corners go less than two thirds of what its half diagonal would.
    let plate = box_solid(&Frame::translation(v3(-20.0, -15.0, 0.0)), 40.0, 30.0, 6.0, 1).unwrap();
    let block = box_solid(&Frame::translation(v3(-20.0, -15.0, 6.0)), 40.0, 30.0, 5.0, 2).unwrap();
    let (tilted, far) = nudged(&block, &Frame::rotation(v3(0.0, 0.0, 8.5), Vec3::X, 1.2e-7));
    let to = settle(&plate, &tilted, 2e-6, 0.0).unwrap();
    assert!((to.moved - far).abs() < 1e-3 * far, "{} for {far}", to.moved);
}
