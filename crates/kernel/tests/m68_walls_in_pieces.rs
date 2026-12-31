//! A wall that comes in pieces on one surface, as from an outline drawn in several strokes or an import, is still one wall.
//! A blend beside a narrow piece goes on over the seam to the next, as if the wall were whole.

use coreshape::validate::validate;
use coreshape::*;

/// A block 20 high whose top ends at a round seat on the left, at x = 10, and at a flat wall down to a step on the right,
/// at x = 30. Each wall is cut at these distances from the top, the seat's as angles.
fn block(seat: &[f64], wall: &[f64], step: f64) -> Body {
    let mut path = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(40.0, 0.0)).line_to(v2(40.0, step)).line_to(v2(30.0, step));
    for d in wall.iter().rev() {
        path = path.line_to(v2(30.0, 20.0 - d));
    }
    path = path.line_to(v2(30.0, 20.0)).line_to(v2(10.0, 20.0));
    for a in seat.iter().chain(&[std::f64::consts::FRAC_PI_2]) {
        path = path.arc_to(v2(6.0 + 4.0 * a.cos(), 20.0 - 4.0 * a.sin()), v2(6.0, 20.0), false);
    }
    extrude(&Profile::new(path.line_to(v2(0.0, 16.0)).close()), &Frame::WORLD, 12.0, 1).unwrap()
}

fn edge_at(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).find(|&e| b.edges[e].eval_mid().dist(p) < 1e-9).unwrap()
}

/// What each way of blending that corner takes off.
fn taken(b: &Body, x: f64, size: f64) -> [f64; 2] {
    let e = edge_at(b, v3(x, 20.0, 6.0));
    [fillet(b, &[e], size, 5), chamfer(b, &[e], size, 5)].map(|out| {
        let out = out.unwrap_or_else(|why| panic!("at {x}, size {size}: {why}"));
        validate(&out).unwrap();
        mass_properties(b).volume - mass_properties(&out).volume
    })
}

#[test]
fn a_blend_goes_on_over_the_seams_of_one_wall() {
    let whole = block(&[], &[], 5.0);
    for (seat, wall) in [(&[0.12][..], &[0.5][..]), (&[0.03, 0.1, 0.2], &[0.1, 0.4, 0.9])] {
        let pieces = block(seat, wall, 5.0);
        assert_eq!(pieces.faces.len(), whole.faces.len() + seat.len() + wall.len());
        for x in [10.0, 30.0] {
            for size in [0.3, 1.0, 2.0, 3.0] {
                let (a, b) = (taken(&whole, x, size), taken(&pieces, x, size));
                assert!(a.iter().zip(&b).all(|(a, b)| (a - b).abs() < 1e-9 * a), "at {x}, size {size}: {a:?} and {b:?}");
            }
        }
        // On the flat wall it's a quarter round.
        let quarter = (1.0 - std::f64::consts::FRAC_PI_4) * 4.0 * 12.0;
        assert!((taken(&pieces, 30.0, 2.0)[0] - quarter).abs() < 1e-9);
    }
}

#[test]
fn it_still_ends_where_the_wall_does() {
    // A wall 1.5 high over a wide step, too low for a ball of 2, which runs through the wall's foot. Not through the seam.
    let (whole, pieces) = (block(&[], &[], 18.5), block(&[], &[0.6], 18.5));
    let (a, b) = (taken(&whole, 30.0, 2.0), taken(&pieces, 30.0, 2.0));
    assert!(a.iter().zip(&b).all(|(a, b)| (a - b).abs() < 1e-9 * a), "{a:?} and {b:?}");
}
