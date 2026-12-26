//! Fillets of one radius made one after the other, where the second alone doesn't fit: they come out as if they had been
//! picked together.

use coreshape::*;
use std::f64::consts::PI;

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

/// The edge whose middle is nearest a point.
fn edge_near(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).min_by(|x, y| b.edges[*x].eval_mid().dist(p).total_cmp(&b.edges[*y].eval_mid().dist(p))).unwrap()
}

fn prism(slant: f64) -> Body {
    extrude(&Profile::new(Wire::polygon(&[v2(0.0, 0.0), v2(30.0, 0.0), v2(30.0 + slant, 20.0), v2(0.0, 20.0)])), &Frame::WORLD, 20.0, 1).unwrap()
}

/// What rounds along the top of the front and the slanted side take off: at each height, what's between the outline and the
/// same moved in by the round's width there, as one mitred outline.
fn both(slant: f64, r: f64) -> f64 {
    let side = slant.hypot(20.0);
    let left = |w: f64| 30.0 * (20.0 - w) + slant / 40.0 * (400.0 - w * w) - w * side / 20.0 * (20.0 - w);
    // Over the angle round the arc, by Simpson's rule.
    let (n, step) = (2000, PI / 2.0 / 2000.0);
    let at = |a: f64| (left(0.0) - left(r * (1.0 - a.cos()))) * r * a.cos();
    (0..=n).map(|k| at(k as f64 * step) * if k == 0 || k == n { 1.0 } else if k % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * step / 3.0
}

#[test]
fn a_second_fillet_that_doesnt_fit_beside_the_first_joins_it() {
    for slant in [4.0, -4.0, 8.0, -8.0] {
        let part = prism(slant);
        let (front, side) = (v3(15.0, 0.0, 20.0), v3(30.0 + slant / 2.0, 10.0, 20.0));
        for r in [1.0, 3.0] {
            let together = fillet(&part, &[edge_near(&part, front), edge_near(&part, side)], r, 5).unwrap();
            for (first, second) in [(front, side), (side, front)] {
                let one = fillet(&part, &[edge_near(&part, first)], r, 5).unwrap();
                let two = fillet(&one, &[edge_near(&one, second)], r, 6).unwrap_or_else(|e| panic!("slant {slant}, r {r}: {e}"));
                validate(&two).unwrap();
                assert!((volume(&two) - volume(&together)).abs() < 1e-7, "slant {slant}, r {r}: {} for {}", volume(&two), volume(&together));
                assert_eq!(two.faces.len(), together.faces.len());
                // Each is still named by the feature that made it, and no name is there twice.
                for feature in [5, 6] {
                    assert_eq!(two.faces.iter().filter(|f| f.tag.feature == feature).count(), 1, "slant {slant}, r {r}, feature {feature}");
                }
                let first_tag = one.faces.iter().find(|f| f.tag.feature == 5).unwrap().tag;
                assert!(two.faces.iter().any(|f| f.tag == first_tag));
            }
            let taken = volume(&part) - volume(&together);
            assert!((taken - both(slant, r)).abs() < 1e-6, "slant {slant}, r {r}: {taken} for {}", both(slant, r));
        }
    }
}

/// No corner of this outline is square: on those a second fillet fits, and runs on over the first's round.
#[test]
fn a_rim_rounded_edge_by_edge_is_the_rim_rounded_at_once() {
    let part = extrude(&Profile::new(Wire::polygon(&[v2(0.0, 0.0), v2(30.0, 0.0), v2(35.0, 20.0), v2(5.0, 20.0)])), &Frame::WORLD, 20.0, 1).unwrap();
    let rim = [v3(15.0, 0.0, 20.0), v3(32.5, 10.0, 20.0), v3(20.0, 20.0, 20.0), v3(2.5, 10.0, 20.0)];
    let at_once = fillet(&part, &rim.map(|p| edge_near(&part, p)), 2.0, 5).unwrap();
    let mut done = part;
    for (k, p) in rim.iter().enumerate() {
        done = fillet(&done, &[edge_near(&done, *p)], 2.0, 5 + k as u32).unwrap_or_else(|e| panic!("edge {k}: {e}"));
        validate(&done).unwrap();
    }
    assert!((volume(&done) - volume(&at_once)).abs() < 1e-7, "{} for {}", volume(&done), volume(&at_once));
    for feature in 5..9 {
        assert_eq!(done.faces.iter().filter(|f| f.tag.feature == feature).count(), 1, "feature {feature}");
    }
}

/// Where the second fits on its own, nothing changes: on a square corner it runs on over the first's round.
#[test]
fn a_second_fillet_that_fits_is_as_it_was() {
    let part = prism(0.0);
    let one = fillet(&part, &[edge_near(&part, v3(15.0, 0.0, 20.0))], 3.0, 5).unwrap();
    let two = fillet(&one, &[edge_near(&one, v3(30.0, 10.0, 20.0))], 3.0, 6).unwrap();
    assert!((volume(&two) - 11869.320759).abs() < 1e-6, "{}", volume(&two));
}

/// A round of another radius isn't taken along, and one that isn't as a fillet leaves it stays as it is.
#[test]
fn only_a_whole_round_of_the_same_radius_is_joined() {
    let part = prism(4.0);
    let one = fillet(&part, &[edge_near(&part, v3(15.0, 0.0, 20.0))], 3.0, 5).unwrap();
    // A hole through the first round: taking that off and putting it back would fill in what the hole took.
    let hole = cylinder(&Frame { origin: v3(15.0, 1.0, -1.0), ..Frame::WORLD }, 0.5, 30.0, 6).unwrap();
    let holed = subtract(&one, &hole).unwrap();
    match fillet(&holed, &[edge_near(&holed, v3(32.0, 11.5, 20.0))], 3.0, 7) {
        Ok(done) => {
            validate(&done).unwrap();
            // The hole is still there, whole.
            let whole = fillet(&one, &[edge_near(&one, v3(32.0, 11.5, 20.0))], 3.0, 7).unwrap();
            let gone = volume(&whole) - volume(&done);
            assert!((gone - (volume(&one) - volume(&holed))).abs() < 1e-6, "{gone}");
        }
        Err(why) => assert!(why.to_string().contains("fit"), "{why}"),
    }
}
