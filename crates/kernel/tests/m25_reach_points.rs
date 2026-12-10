//! Points that reach as far as a mesh, for a body's bounds: as close as a mesh at its settings along the body's own axes, and
//! exact at balls, tori and circles, while meshing curved faces coarsely.

use coreshape::build::{box_solid, sphere, torus};
use coreshape::profile::{Profile, Wire};
use coreshape::*;

fn box_of(points: &[Vec3]) -> Aabb {
    points.iter().fold(Aabb::EMPTY, |mut b, p| {
        b.add(*p);
        b
    })
}

/// How far `a` is inside `b` at most, along any axis either way: more than nothing means `a` falls short.
fn short_of(a: &Aabb, b: &Aabb) -> f64 {
    let (lo, hi) = (a.min - b.min, b.max - a.max);
    [lo.x, lo.y, lo.z, hi.x, hi.y, hi.z].into_iter().fold(f64::NEG_INFINITY, f64::max)
}

/// The reach points' box: never short of the mesh's, and never past it by more than the mesh can be inside the surface.
fn checked(b: &Body) -> Aabb {
    let params = TessParams::for_size(b.aabb().diagonal());
    let reach = box_of(&reach_points(b, &params));
    let mesh = box_of(&tessellate(b, &params).unwrap().positions);
    assert!(short_of(&reach, &mesh) < 1e-12, "short of the mesh by {}: {reach:?} against {mesh:?}, {} faces", short_of(&reach, &mesh), b.faces.len());
    assert!(short_of(&mesh, &reach) <= params.chord, "past the mesh by {}, chord {}", short_of(&mesh, &reach), params.chord);
    reach
}

fn close(a: &Aabb, b: &Aabb, tol: f64) {
    assert!((a.min - b.min).norm() < tol && (a.max - b.max).norm() < tol, "{a:?} against {b:?}");
}

#[test]
fn a_ball_and_a_torus_are_bounded_exactly() {
    let at = Frame::new(v3(1.0, 2.0, 3.0), Vec3::Z, Vec3::X);
    let ball = sphere(&at, 5.0, 1).unwrap();
    close(&checked(&ball), &Aabb { min: v3(-4.0, -3.0, -2.0), max: v3(6.0, 7.0, 8.0) }, 1e-7);
    let ring = torus(&at, 6.0, 1.5, 1).unwrap();
    close(&checked(&ring), &Aabb { min: v3(-6.5, -5.5, 1.5), max: v3(8.5, 9.5, 4.5) }, 1e-7);
}

#[test]
fn a_bulging_loft_and_a_rounded_box_reach_as_far_as_their_meshes() {
    let circle = |r: f64| Profile::new(Wire::circle(v2(0.0, 0.0), r));
    let at = |z: f64| Frame::new(v3(0.0, 0.0, z), Vec3::Z, Vec3::X);
    let loft = loft(&[(&circle(10.0), at(0.0)), (&circle(14.0), at(10.0)), (&circle(10.0), at(20.0))], 1).unwrap();
    assert!(loft.faces.iter().any(|f| matches!(f.surface, coreshape::surface::Surface::Free { .. })));
    let b = checked(&loft);
    // The middle bulges out to 14 between circles of 10 at its ends.
    assert!(b.max.x > 13.9 && b.max.x < 14.0 + 1e-6, "{b:?}");
    let block = box_solid(&Frame::WORLD, 20.0, 10.0, 6.0, 1).unwrap();
    let rounded = fillet(&block, &(0..block.edges.len()).collect::<Vec<_>>(), 2.0, 2).unwrap();
    close(&checked(&rounded), &Aabb { min: Vec3::ZERO, max: v3(20.0, 10.0, 6.0) }, 1e-7);
}

#[test]
fn a_turned_copy_is_bounded_about_as_closely_as_its_mesh() {
    let ring = torus(&Frame::WORLD, 6.0, 1.5, 1).unwrap();
    let params = TessParams::for_size(ring.aabb().diagonal());
    let turn = Frame::rotation(Vec3::ZERO, v3(1.0, 1.0, 0.0).normalized(), 0.7);
    let moved = |list: &[Vec3]| box_of(&list.iter().map(|p| turn.to_world(*p)).collect::<Vec<_>>());
    let reach = moved(&reach_points(&ring, &params));
    let mesh = moved(&tessellate(&ring, &params).unwrap().positions);
    let exact = box_of(&tessellate(&ring.transformed(&turn), &TessParams { chord: 2e-3, angle: 0.3 }).unwrap().positions);
    // Off its own axes, the coarser mesh of a curved face can be short of the surface, by no more than its chord.
    assert!(short_of(&reach, &exact) <= 4.0 * params.chord, "{} against a chord of {}", short_of(&reach, &exact), params.chord);
    assert!(short_of(&mesh, &exact) <= params.chord);
}
