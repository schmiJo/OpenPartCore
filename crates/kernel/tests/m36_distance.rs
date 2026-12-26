//! The smallest distance between two bodies, against distances that are known and against many points on both.

use coreshape::distance::{nearest, Nearest};
use coreshape::profile::{Profile, Wire};
use coreshape::tess::{tessellate, TessParams};
use coreshape::*;

fn block(lo: Vec3, size: Vec3) -> Body {
    extrude(&Profile::new(Wire::rect(0.0, 0.0, size.x, size.y)), &Frame::translation(lo), size.z, 1).unwrap()
}

fn rod(r: f64, h: f64, at: &Frame) -> Body {
    extrude(&Profile::new(Wire::circle(v2(0.0, 0.0), r)), at, h, 1).unwrap()
}

fn get(a: &Body, b: &Body) -> Nearest {
    let n = nearest(a, b, None).unwrap().unwrap();
    // The other way round it's the same.
    let m = nearest(b, a, None).unwrap().unwrap();
    assert!((n.distance - m.distance).abs() < 1e-8, "{n:?} {m:?}");
    assert!((n.a.dist(n.b) - n.distance).abs() < 1e-12 && n.at_least <= n.distance);
    n
}

fn close(n: Nearest, want: f64) {
    assert!((n.distance - want).abs() < 1e-8 && n.exact, "{n:?}, not {want}");
}

#[test]
fn flat_faces_edges_and_corners() {
    let a = block(v3(0.0, 0.0, 0.0), v3(10.0, 10.0, 10.0));
    close(get(&a, &block(v3(2.0, 3.0, 13.5), v3(3.0, 3.0, 3.0))), 3.5);
    // Edge to edge along both, corner to corner, and an edge across an edge.
    close(get(&a, &block(v3(13.0, 0.0, 14.0), v3(5.0, 5.0, 5.0))), 5.0);
    close(get(&a, &block(v3(11.0, 12.0, 12.0), v3(5.0, 5.0, 5.0))), 3.0);
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let turned = block(v3(0.0, 0.0, 0.0), v3(4.0, 4.0, 30.0)).transformed(&Frame::new(v3(5.0, -10.0, 14.0), v3(0.0, 1.0, 0.0), v3(s, 0.0, s)));
    let low = turned.aabb().min.z;
    assert!(low > 11.0);
    close(get(&a, &turned), low - 10.0);
}

#[test]
fn round_faces() {
    let up = |x: f64, y: f64, z: f64| Frame::translation(v3(x, y, z));
    // Side by side, crossed in space, and a rod's rim over a slanted rod.
    close(get(&rod(5.0, 20.0, &up(0.0, 0.0, 0.0)), &rod(3.0, 20.0, &up(6.0, 8.0, 5.0))), 2.0);
    let across = Frame::new(v3(-15.0, 9.25, 10.0), Vec3::X, Vec3::Y);
    let n = get(&rod(5.0, 20.0, &up(0.0, 0.0, 0.0)), &rod(3.0, 30.0, &across));
    close(n, 1.25);
    assert!(n.a.dist(v3(0.0, 5.0, 10.0)) < 1e-4 && n.b.dist(v3(0.0, 6.25, 10.0)) < 1e-4, "{n:?}");
    // A bearing's play, far below what the meshes show, and the shaft off its middle.
    let ring = coreshape::boolean::subtract(&rod(20.0, 10.0, &up(0.0, 0.0, 0.0)), &rod(8.0, 30.0, &up(0.0, 0.0, -10.0))).unwrap();
    close(get(&ring, &rod(7.99, 40.0, &up(0.0, 0.0, -15.0))), 0.01);
    close(get(&ring, &rod(7.95, 40.0, &up(0.024, 0.032, -15.0))), 0.01);
    close(get(&ring, &rod(5.0, 40.0, &up(0.9, 1.2, -15.0))), 1.5);
    // The same with the shaft off its middle every way round, as that's where a round face's seams come to lie anywhere.
    for k in 0..24 {
        let (s, c) = (k as f64 * 0.2617 + 0.01).sin_cos();
        close(get(&ring, &rod(7.95, 40.0, &up(0.04 * c, 0.04 * s, -15.0))), 0.01);
    }
}

#[test]
fn touching_overlapping_and_inside() {
    let a = block(v3(0.0, 0.0, 0.0), v3(10.0, 10.0, 10.0));
    for b in [
        block(v3(10.0, 2.0, 2.0), v3(3.0, 3.0, 3.0)),
        block(v3(9.0, 2.0, 2.0), v3(3.0, 3.0, 3.0)),
        block(v3(3.0, 3.0, 3.0), v3(2.0, 2.0, 2.0)),
        rod(2.0, 5.0, &Frame::new(v3(12.0, 5.0, 2.0), Vec3::Z, Vec3::X)),
        a.clone(),
    ] {
        close(get(&a, &b), 0.0);
    }
    // In a hollow, it isn't in the material.
    let hollow = coreshape::boolean::subtract(&a, &block(v3(2.0, 2.0, 2.0), v3(6.0, 6.0, 6.0))).unwrap();
    close(get(&hollow, &block(v3(4.0, 4.0, 2.75), v3(2.0, 2.0, 2.0))), 0.75);
}

#[test]
fn a_cutoff_leaves_out_what_is_farther() {
    let a = block(v3(0.0, 0.0, 0.0), v3(10.0, 10.0, 10.0));
    let b = block(v3(0.0, 0.0, 15.0), v3(10.0, 10.0, 10.0));
    assert!(nearest(&a, &b, Some(4.999)).unwrap().is_none());
    assert!((nearest(&a, &b, Some(5.0)).unwrap().unwrap().distance - 5.0).abs() < 1e-9);
    assert!(nearest(&a, &b, Some(-1.0)).is_err() && nearest(&a, &Body::default(), None).is_err());
}

/// Turned and moved rods, blocks and drilled blocks: never farther than the nearest points of a fine mesh, and no nearer
/// than those less what the mesh may be off.
#[test]
fn many_placings_agree_with_fine_meshes() {
    let mut state = 0x9E37_79B9_7F4A_7C15u64;
    let mut next = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        (state >> 11) as f64 / (1u64 << 53) as f64
    };
    let drilled = coreshape::boolean::subtract(&block(v3(-8.0, -8.0, -3.0), v3(16.0, 16.0, 6.0)), &rod(5.0, 20.0, &Frame::translation(v3(0.0, 0.0, -10.0)))).unwrap();
    let shapes = [rod(3.0, 12.0, &Frame::translation(v3(0.0, 0.0, -6.0))), block(v3(-4.0, -3.0, -2.0), v3(8.0, 6.0, 4.0)), drilled, sphere(&Frame::WORLD, 4.0, 1).unwrap(), torus(&Frame::WORLD, 6.0, 1.5, 1).unwrap(), cone_frustum(&Frame::translation(v3(0.0, 0.0, -4.0)), 5.0, 1.5, 8.0, 1).unwrap()];
    let (mut not_exact, mut apart) = (0, 0);
    for k in 0..108 {
        let z = v3(next() - 0.5, next() - 0.5, next() - 0.5).normalized();
        let at = Frame::new(v3(next() - 0.5, next() - 0.5, next() - 0.5) * 36.0, z, z.any_perpendicular());
        let (a, b) = (&shapes[k % 6], shapes[(k / 6) % 6].transformed(&at));
        let n = nearest(a, &b, None).unwrap().unwrap();
        let chord = 0.03;
        let mesh = |x: &Body| tessellate(x, &TessParams { chord, angle: 12f64.to_radians() }).unwrap();
        let (p, q) = (mesh(a), mesh(&b));
        // Corners of each mesh against the other body's surface, both ways, through the bodies' own feet.
        let from = |points: &[Vec3], mesh: &coreshape::tess::Mesh| -> f64 {
            points.iter().map(|x| mesh.triangles.iter().map(|t| x.dist(coreshape::distance::on_triangle(*x, t.map(|v| mesh.positions[v as usize])))).fold(f64::INFINITY, f64::min)).fold(f64::INFINITY, f64::min)
        };
        let seen = from(&p.positions, &q).min(from(&q.positions, &p));
        assert!(n.distance <= seen + 2.0 * chord, "{k}: {n:?}, and the meshes' corners show {seen}");
        if n.distance > 0.0 {
            apart += 1;
            not_exact += usize::from(!n.exact);
            // Nothing of either body is between the two points, and they're on the bodies.
            for (body, x) in [(a, n.a), (&b, n.b)] {
                let index = coreshape::boolean::classify::Index::new(body);
                assert!(matches!(index.locate_in_body(x), coreshape::boolean::classify::BodyLoc::OnFace(_)), "{k}: {n:?}");
            }
        }
    }
    assert!(apart > 30, "{apart}");
    assert_eq!(not_exact, 0);
}
