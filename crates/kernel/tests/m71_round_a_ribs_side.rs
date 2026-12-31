//! All the edges round the side of a stiffening rib: the feet go in, and the rib's own edges stick out. The round of the slope runs
//! on round the end of a foot's, down into the floor, also where it comes to the floor at a slant, and gets smaller to nothing
//! where the rib is flush with the edge of its plate.

use coreshape::boolean::union;
use coreshape::validate::validate;
use coreshape::*;

const HIGH: f64 = 20.0;
const LONG: f64 = 30.0;

/// A plate with a wall up from it, and a rib in the corner between them, its front at `y = -2`. The slope's face is turned by `skew`
/// about its middle, seen from above. Without a wall the rib stands at the plate's end.
fn part(skew: f64, wall: bool) -> Body {
    let up = v3(0.0, 0.0, 1.0);
    let mut b = box_solid(&Frame::new(v3(0.0, -25.0, -5.0), up, v3(1.0, 0.0, 0.0)), 60.0, 50.0, 5.0, 1).unwrap();
    if wall {
        b = union(&b, &box_solid(&Frame::new(v3(-5.0, -25.0, -5.0), up, v3(1.0, 0.0, 0.0)), 5.0, 50.0, 45.0, 2).unwrap()).unwrap();
    }
    let side = PathBuilder::new(v2(-3.0 * f64::from(u8::from(wall)), -1.0)).line_to(v2(LONG + 10.0, -1.0)).line_to(v2(LONG + 10.0, 30.0)).line_to(v2(-3.0 * f64::from(u8::from(wall)), 30.0)).close();
    let block = extrude(&Profile::new(side), &Frame::new(v3(0.0, 2.0, 0.0), v3(0.0, -1.0, 0.0), v3(1.0, 0.0, 0.0)), 4.0, 3).unwrap();
    // Everything over the slope off.
    let slope = v3(HIGH, 0.0, LONG).normalized();
    let turned = v3(slope.x * skew.cos(), slope.x * skew.sin(), slope.z);
    let across = up.cross(turned).normalized();
    let over = box_solid(&Frame::new(v3(LONG, 0.0, 0.0) - across * 100.0 - turned.cross(across) * 100.0, turned, across), 200.0, 200.0, 200.0, 4).unwrap();
    union(&b, &boolean::subtract(&block, &over).unwrap()).unwrap()
}

/// The edges round the rib's front.
fn front(b: &Body) -> Vec<usize> {
    let on = |p: Vec3| (p.y + 2.0).abs() < 1e-9 && p.z > -1e-9;
    (0..b.edges.len()).filter(|&e| [0.0, 0.5, 1.0].iter().all(|k| on(b.edges[e].curve.eval(b.edges[e].t0 + (b.edges[e].t1 - b.edges[e].t0) * k)))).collect()
}

fn added(b: &Body, edges: &[usize], r: f64) -> f64 {
    let out = fillet(b, edges, r, 9).unwrap_or_else(|why| panic!("{} edges at {r}: {why}", edges.len()));
    validate(&out).unwrap();
    mass_properties(&out).volume - mass_properties(b).volume
}

#[test]
fn all_round_a_rib_in_a_corner() {
    for skew in [0.0, -0.2, -0.5] {
        let b = part(skew, true);
        let edges = front(&b);
        assert_eq!(edges.len(), 3);
        for r in [0.5, 1.0] {
            let (all, one_by_one) = (added(&b, &edges, r), edges.iter().map(|e| added(&b, &[*e], r)).sum::<f64>());
            // They differ by the corners, which grow with the cube of the radius.
            assert!((all - one_by_one).abs() < 3.0 * r * r * r, "skew {skew}, radius {r}: {all} together, {one_by_one} one by one");
        }
    }
}

#[test]
fn all_round_a_rib_flush_with_its_plate() {
    let b = part(0.0, false);
    let edges = front(&b);
    assert_eq!(edges.len(), 3);
    for r in [0.5, 1.0] {
        let (all, one_by_one) = (added(&b, &edges, r), edges.iter().map(|e| added(&b, &[*e], r)).sum::<f64>());
        assert!((all - one_by_one).abs() < 3.0 * r * r * r, "radius {r}: {all} together, {one_by_one} one by one");
    }
}
