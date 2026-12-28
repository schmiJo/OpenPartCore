//! Boxes of edges and faces are kept from one step to the next. A kept one has to be the one worked out anew.

use coreshape::profile::{Profile, Wire};
use coreshape::*;

/// A lofted neck with a round hole across it, so that it has free-form faces, splines and traced edges.
fn neck() -> Body {
    let (foot, waist, top) = (Profile::new(Wire::rect_centered(30.0, 20.0)), Profile::new(Wire::circle(v2(0.0, 0.0), 8.0)), Profile::new(Wire::rect_centered(16.0, 24.0)));
    let at = |z: f64| Frame { origin: v3(0.0, 0.0, z), ..Frame::WORLD };
    let body = loft(&[(&foot, at(0.0)), (&waist, at(20.0)), (&top, at(45.0))], 1).unwrap();
    let across = Frame::new(v3(-40.0, 0.0, 22.0), Vec3::X, Vec3::Y);
    subtract(&body, &cylinder(&across, 4.0, 80.0, 2).unwrap()).unwrap()
}

/// Every box to the last bit.
fn boxes(b: &Body) -> Vec<u64> {
    let bits = |a: Aabb| [a.min.x, a.min.y, a.min.z, a.max.x, a.max.y, a.max.z].map(f64::to_bits);
    let mut out: Vec<u64> = b.edges.iter().flat_map(|e| bits(e.aabb(&b.vertices))).collect();
    for f in 0..b.faces.len() {
        let (lo, hi) = b.face_chart_bounds(f);
        out.extend([lo.x, lo.y, hi.x, hi.y].map(f64::to_bits));
        out.extend(bits(b.face_aabb(f)));
    }
    out.extend(bits(b.aabb()));
    out
}

#[test]
fn a_kept_box_is_the_one_worked_out_anew() {
    let first = neck();
    assert!(first.edges.iter().any(|e| matches!(e.curve, curve::Curve::Sampled(_))));
    assert!(first.edges.iter().any(|e| matches!(e.curve, curve::Curve::Spline(_))));
    assert!(first.faces.iter().any(|f| matches!(f.surface, Surface::Free { .. })));
    let new = boxes(&first);
    assert_eq!(new, boxes(&first), "asked for again");
    // The same body made again has curves and patches of its own, of which nothing is kept.
    assert_eq!(new, boxes(&neck()), "made again");
}

#[test]
fn moving_or_trimming_a_body_gives_it_boxes_of_its_own() {
    let body = neck();
    let before = body.aabb();
    let moved = body.transformed(&Frame { origin: v3(100.0, 0.0, 0.0), ..Frame::WORLD }).aabb();
    assert!((moved.min.x - before.min.x - 100.0).abs() < 1e-6 && (moved.max.x - before.max.x - 100.0).abs() < 1e-6);
    // What's left of the same faces and edges reaches less far.
    let above = Frame { origin: v3(0.0, 0.0, 30.0), ..Frame::WORLD };
    let low = subtract(&body, &cylinder(&above, 60.0, 60.0, 3).unwrap()).unwrap();
    assert!(low.aabb().max.z < 40.0 && before.max.z >= 45.0, "{} {}", low.aabb().max.z, before.max.z);
    assert!(low.vertices.iter().all(|p| low.aabb().contains(*p)));
}
