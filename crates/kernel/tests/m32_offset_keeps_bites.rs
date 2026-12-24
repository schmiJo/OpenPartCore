//! Moving a part's faces out where a ball has bitten through its rim. The bite's faces get in the way of moving them where
//! they are, and used to be taken off and the bite filled in without a word, however large it was.

use coreshape::boolean::{intersect, subtract};
use coreshape::profile::{PathBuilder, Profile};
use coreshape::spline::Spline;
use coreshape::*;
use std::f64::consts::TAU;

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn block(oval: bool) -> Body {
    if !oval {
        return cylinder(&Frame::WORLD, 14.4, 25.0, 1).unwrap();
    }
    let e = Spline::ellipse_arc(Vec3::ZERO, Vec3::X, Vec3::Y, 14.4, 11.55, 0.0, TAU).unwrap();
    extrude(&Profile::new(PathBuilder::new(v2(14.4, 0.0)).spline_to(e).close()), &Frame::WORLD, 25.0, 1).unwrap()
}

#[test]
fn a_bite_out_of_a_rim_is_kept_or_refused_and_never_filled_in() {
    let d = 1.7;
    let mut right = 0;
    for oval in [true, false] {
        let whole = offset(&block(oval), d).unwrap();
        for (a, r) in [(0.9f64, 4.0), (1.32, 4.0), (1.74, 4.0), (1.11, 5.45)] {
            let c = Frame::translation(v3(13.5 * a.cos(), 10.9 * a.sin(), 25.0));
            let part = subtract(&block(oval), &sphere(&c, r, 2).unwrap()).unwrap();
            // The bite's ball gets smaller by as much as the walls move.
            let bite = volume(&intersect(&whole, &sphere(&c, r - d, 3).unwrap()).unwrap());
            match offset(&part, d) {
                Ok(moved) => {
                    validate(&moved).unwrap();
                    let took = volume(&whole) - volume(&moved);
                    assert!((took - bite).abs() < 1e-3 * bite, "oval {oval} at {a}, radius {r}: {took} against {bite}");
                    right += 1;
                }
                Err(why) => assert!(!why.to_string().is_empty()),
            }
        }
    }
    assert!(right >= 2, "only {right} of 8 came out");
}

#[test]
fn a_bite_smaller_than_the_move_does_go() {
    // The ball is gone once the walls have moved by its radius, whatever its place on the rim.
    for (oval, r) in [(true, 1.2), (false, 1.2), (false, 1.6)] {
        let whole = offset(&block(oval), 1.7).unwrap();
        let c = Frame::translation(v3(0.0, if oval { 11.0 } else { 14.0 }, 25.0));
        let part = subtract(&block(oval), &sphere(&c, r, 2).unwrap()).unwrap();
        let moved = offset(&part, 1.7).unwrap();
        assert!((volume(&moved) - volume(&whole)).abs() < 1e-5 * volume(&whole), "{} against {}", volume(&moved), volume(&whole));
    }
}

#[test]
fn a_hidden_bubble_goes_when_its_smaller_than_the_move_and_shrinks_when_it_isnt() {
    let solid = box_solid(&Frame::WORLD, 20.0, 20.0, 20.0, 1).unwrap();
    for (r, left) in [(1.2, 0.0), (1.6, 0.0), (3.0, 1.3f64)] {
        let part = subtract(&solid, &sphere(&Frame::translation(v3(9.0, 10.0, 11.0)), r, 2).unwrap()).unwrap();
        let want = 23.4f64.powi(3) - 2.0 / 3.0 * TAU * left.powi(3);
        let got = volume(&offset(&part, 1.7).unwrap());
        assert!((got - want).abs() < 1e-8 * want, "radius {r}: {got} against {want}");
    }
}
