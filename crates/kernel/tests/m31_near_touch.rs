//! Flanges on a square-to-round duct whose holes nearly follow its opening: ones that cross it at a slant of a thousandth go
//! on, and ones drawn at the wall's thickness, which touch it at a tangency, are refused saying where and why.

use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::*;

fn at(z: f64) -> Frame {
    Frame { origin: v3(0.0, 0.0, z), ..Frame::WORLD }
}

/// A circle drawn as four quarter arcs, whose joints the loft's corners go to: at 0, 90, 180 and 270 degrees, where these
/// tests need the walls to stand upright. A whole circle is met straight out from the corners instead.
fn quartered(r: f64) -> Profile {
    let (o, places) = (v2(0.0, 0.0), [v2(0.0, r), v2(-r, 0.0), v2(0.0, -r), v2(r, 0.0)]);
    Profile::new(places.into_iter().fold(PathBuilder::new(v2(r, 0.0)), |path, p| path.arc_to(p, o, true)).close())
}

fn duct(height: f64, wall: f64) -> Body {
    let square = Profile::new(Wire::rect_centered(120.0, 80.0));
    let round = quartered(40.0);
    let solid = loft(&[(&square, at(0.0)), (&round, at(height))], 1).unwrap();
    let caps: Vec<usize> = (0..solid.faces.len()).filter(|&f| solid.faces[f].tag.slot < 2).collect();
    coreshape::tweak::shell(&solid, &caps, wall, 2).unwrap()
}

fn round_flange(height: f64, hole: f64) -> Body {
    extrude(&Profile::new(Wire::circle(v2(0.0, 0.0), 50.0)).with_hole(Wire::circle(v2(0.0, 0.0), hole)), &at(height), 5.0, 4).unwrap()
}

#[test]
fn outlines_crossing_at_a_very_slight_slant() {
    // The opening bulges out past a hole 0.03 smaller all round and back in, crossing it six times, at a slant of about
    // 0.0016 at the least. Which edge was on which side used to come out wrong, as an internal error.
    for (height, wall) in [(100.0, 3.0), (120.0, 3.0), (100.0, 4.0)] {
        let duct = duct(height, wall);
        let hole = 40.0 - wall - 0.03;
        let whole = union(&duct, &round_flange(height, hole)).unwrap_or_else(|e| panic!("{height} {wall}: {e}"));
        assert_eq!(validate(&whole).unwrap().genus, vec![1]);
        // They only share a plane, so nothing is counted twice.
        let want = mass_properties(&duct).volume + PI * (2500.0 - hole * hole) * 5.0;
        let got = mass_properties(&whole).volume;
        assert!((got - want).abs() < 1e-10 * want, "{height} {wall}: {got} against {want}");
        let mesh = tessellate(&whole, &TessParams { chord: 5e-3, angle: 0.1 }).unwrap();
        assert_eq!(mesh.open_edge_count(), 0);
    }
}

#[test]
fn outlines_that_nearly_touch_are_named() {
    let duct = duct(100.0, 3.0);
    let square = extrude(&Profile::new(Wire::rect_centered(140.0, 100.0)).with_hole(Wire::rect_centered(114.0, 74.0)), &at(-5.0), 5.0, 3).unwrap();
    for (flange, corner) in [(square, v3(56.5344, 37.0, 0.0)), (round_flange(100.0, 37.0), v3(0.0, 37.0, 100.0))] {
        let why = union(&duct, &flange).unwrap_err();
        assert!(matches!(why, Error::NearDegenerate(_)));
        let why = why.to_string();
        assert!(why.contains("the outlines of the two parts nearly touch near (") && why.contains("Have one follow the other's edge exactly"), "{why}");
        // It touches at a corner and at the one opposite, and either will do.
        let numbers: Vec<f64> = why.split("near (").nth(1).unwrap().split(')').next().unwrap().split(", ").map(|n| n.parse().unwrap()).collect();
        let place = v3(numbers[0].abs(), numbers[1].abs(), numbers[2]);
        assert!(place.dist(corner) < 0.01, "{why}");
    }
}

#[test]
fn other_refusals_keep_their_own_words() {
    // The rim's own prism has the very edges of the rim, which aren't nearly touching anything.
    let duct = duct(100.0, 3.0);
    let rim = duct.faces.iter().position(|f| f.tag == FaceTag { feature: 1, slot: 1 }).unwrap();
    let (frame, profile, _) = flat_face_profile(&duct, rim).unwrap();
    let why = subtract(&duct, &extrude(&profile, &frame, -5.0, 3).unwrap()).unwrap_err().to_string();
    assert!(why.contains("tangency") && !why.contains("outlines"), "{why}");
}
