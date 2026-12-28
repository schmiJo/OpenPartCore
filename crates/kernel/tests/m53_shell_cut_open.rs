//! Shells opened at a face with a round at its rim. The open face can't move differently from the round, which it meets smoothly,
//! so the part is hollowed closed and the opening is cut through after.

use coreshape::boolean::union;
use coreshape::*;
use std::f64::consts::PI;

const ON: BlendOptions = BlendOptions { propagate: true };

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

/// The faces at a height, facing up.
fn at_height(b: &Body, z: f64) -> Vec<usize> {
    (0..b.faces.len())
        .filter(|&f| {
            let around = b.face_aabb(f);
            (around.min.z - z).abs() < 1e-6 && (around.max.z - z).abs() < 1e-6 && b.faces[f].outward_normal(b.edges[b.faces[f].loops[0][0].edge].eval_mid()).z > 0.9
        })
        .collect()
}

fn rim(b: &Body, z: f64) -> Vec<usize> {
    (0..b.edges.len()).filter(|&e| [0.0, 0.5, 1.0].iter().all(|s| (b.edges[e].curve.eval(b.edges[e].t0 + (b.edges[e].t1 - b.edges[e].t0) * s).z - z).abs() < 1e-9)).collect()
}

/// A block of `w` x `d` x `h` less what rounding the rim of its top to `r` takes: the area between the corner and the round, all
/// round, where every step in from the side is 8 steps less round the rim.
fn block(w: f64, d: f64, h: f64, r: f64) -> f64 {
    w * d * h - (1.0 - PI / 4.0) * r * r * 2.0 * (w + d) + 8.0 * (5.0 / 6.0 - PI / 4.0) * r.powi(3)
}

/// A disc of radius `a` and height `h`, less the same round its top.
fn disc(a: f64, h: f64, r: f64) -> f64 {
    PI * a * a * h - 2.0 * PI * ((1.0 - PI / 4.0) * r * r * a - (5.0 / 6.0 - PI / 4.0) * r.powi(3))
}

#[test]
fn a_block_with_a_rounded_rim() {
    let sharp = box_solid(&Frame::WORLD, 60.0, 40.0, 20.0, 1).unwrap();
    let b = fillet_with(&sharp, &rim(&sharp, 20.0), 3.0, ON, 2).unwrap();
    assert!((volume(&b) - block(60.0, 40.0, 20.0, 3.0)).abs() < 1e-6);
    // Thinner than the round, whose inside is then a smaller round, and thicker, where the inside is sharp.
    for t in [1.0, 2.0, 4.0] {
        let s = shell(&b, &at_height(&b, 20.0), t, 9).unwrap_or_else(|why| panic!("walls of {t}: {why}"));
        validate(&s).unwrap();
        let hollow = block(60.0 - 2.0 * t, 40.0 - 2.0 * t, 20.0 - 2.0 * t, f64::max(3.0 - t, 0.0));
        let opening = (60.0 - 6.0 - 2.0 * t) * (40.0 - 6.0 - 2.0 * t) * t;
        let right = volume(&b) - hollow - opening;
        assert!((volume(&s) - right).abs() < 1e-6, "walls of {t}: {} and by hand {right}", volume(&s));
        // What's left of the open face is a flat strip round the opening, as wide as the walls are thick, still that face.
        let strip = at_height(&s, 20.0);
        assert_eq!(strip.len(), 1);
        assert_eq!(s.faces[strip[0]].tag, b.faces[at_height(&b, 20.0)[0]].tag);
        // The four sides of the opening are named by the open face and the round they run beside, and the rest by the face
        // they follow, no two alike.
        let mut names: Vec<Vec<FaceTag>> = s.faces.iter().filter(|f| f.tag.feature == 9).map(|f| f.origin.between.clone()).collect();
        assert_eq!(names.iter().filter(|n| n.iter().any(|t| t.feature == 2)).count(), 4, "{names:?}");
        let count = names.len();
        names.sort();
        names.dedup();
        assert_eq!(names.len(), count, "two inner faces have one name: {names:?}");
    }
}

#[test]
fn a_disc_with_a_rounded_rim() {
    let sharp = cylinder(&Frame::WORLD, 20.0, 15.0, 1).unwrap();
    let b = fillet_with(&sharp, &rim(&sharp, 15.0), 3.0, ON, 2).unwrap();
    for t in [1.0, 2.0] {
        let s = shell(&b, &at_height(&b, 15.0), t, 9).unwrap_or_else(|why| panic!("walls of {t}: {why}"));
        validate(&s).unwrap();
        let right = disc(20.0, 15.0, 3.0) - disc(20.0 - t, 15.0 - 2.0 * t, 3.0 - t) - PI * (17.0 - t) * (17.0 - t) * t;
        assert!((volume(&s) - right).abs() < 1e-6, "walls of {t}: {} and by hand {right}", volume(&s));
    }
    // With walls thicker than the round, the round has no inner side, and nothing keeps this from being made in one go: the
    // hollow goes straight up through the opening. It's what comes of shelling the sharp disc and rounding its rim after.
    for t in [4.0, 6.0] {
        let s = shell(&b, &at_height(&b, 15.0), t, 9).unwrap_or_else(|why| panic!("walls of {t}: {why}"));
        validate(&s).unwrap();
        let right = disc(20.0, 15.0, 3.0) - PI * (20.0 - t) * (20.0 - t) * (15.0 - t);
        assert!((volume(&s) - right).abs() < 1e-6, "walls of {t}: {} and by hand {right}", volume(&s));
        let first = shell(&sharp, &at_height(&sharp, 15.0), t, 9).unwrap();
        let outside: Vec<usize> = rim(&first, 15.0).into_iter().filter(|&e| { let p = first.edges[e].eval_mid(); (p.x.hypot(p.y) - 20.0).abs() < 1e-6 }).collect();
        let after = fillet_with(&first, &outside, 3.0, ON, 2).unwrap();
        assert!((volume(&s) - volume(&after)).abs() < 1e-6, "walls of {t}: {} and rounded after {}", volume(&s), volume(&after));
    }
}

/// A foot with an upright on it, the foot's other rims rounded and its top open: the opening ends at the upright's inner side,
/// under its wall, and as far in from the rounds as the walls are thick. That cuts the upright off, as it does with sharp rims.
#[test]
fn a_foot_with_rounded_rims_beside_an_upright() {
    let foot = box_solid(&Frame::WORLD, 60.0, 30.0, 12.0, 1).unwrap();
    let foot = fillet_with(&foot, &rim(&foot, 12.0), 2.0, ON, 3).unwrap();
    let upright = box_solid(&Frame { origin: v3(20.0, 10.0, 6.0), ..Frame::WORLD }, 10.0, 10.0, 34.0, 2).unwrap();
    let b = union(&foot, &upright).unwrap();
    for t in [1.0, 1.5] {
        let s = shell(&b, &at_height(&b, 12.0), t, 9).unwrap_or_else(|why| panic!("walls of {t}: {why}"));
        validate(&s).unwrap();
        assert_eq!(s.solid_count(), 2);
        // Hollow: the foot's, the upright's from there up to its own top, and round the upright the opening, which reaches in
        // under its walls up to where its hollow is.
        let post = 10.0 - 2.0 * t;
        let hollow = block(60.0 - 2.0 * t, 30.0 - 2.0 * t, 12.0 - 2.0 * t, 2.0 - t) + post * post * (40.0 - t - (12.0 - t));
        let opening = ((60.0 - 4.0 - 2.0 * t) * (30.0 - 4.0 - 2.0 * t) - post * post) * t;
        let right = volume(&b) - hollow - opening;
        assert!((volume(&s) - right).abs() < 1e-6, "walls of {t}: {} and by hand {right}", volume(&s));
    }
}

/// Two edges of the top rounded, and the other two walls leaning in: beside the rounds the opening is cut square, and beside the
/// walls it follows their inner sides. At each height it's a rectangle, so the volumes are sums over the height.
#[test]
fn a_block_with_two_rounds_and_two_leaning_walls() {
    let (l, w, h, r) = (60.0, 40.0, 20.0, 3.0);
    let sharp = box_solid(&Frame::WORLD, l, w, h, 1).unwrap();
    let long: Vec<usize> = rim(&sharp, h).into_iter().filter(|&e| (sharp.vertices[sharp.edges[e].v0] - sharp.vertices[sharp.edges[e].v1]).y.abs() < 1e-9).collect();
    let round = fillet_with(&sharp, &long, r, ON, 2).unwrap();
    let ends: Vec<usize> = (0..round.faces.len()).filter(|&f| round.face_aabb(f).max.x - round.face_aabb(f).min.x < 1e-9).collect();
    assert_eq!((long.len(), ends.len()), (2, 2));
    for degrees in [2.0f64, 8.0] {
        let lean = degrees.to_radians();
        let b = draft(&round, &ends, Vec3::Z, Vec3::ZERO, lean).unwrap();
        // From z = low to high, `long` at z = 0, with sides `wide` apart that a round of `r` comes in from up to the top.
        let stack = |low: f64, high: f64, long: f64, wide: f64, r: f64| {
            let along = |z: f64| long - 2.0 * z * lean.tan();
            let straight = (high - r - low) * wide * (along(low) + along(high - r)) / 2.0;
            // Over the round by its angle, where there's nothing sharp for Simpson's rule to miss.
            let n = 400;
            let turn = |a: f64| along(high - r + r * a.sin()) * (wide - 2.0 * r * (1.0 - a.cos())) * r * a.cos();
            let step = PI / 2.0 / n as f64;
            straight + (0..n).map(|k| (turn(k as f64 * step) + 4.0 * turn((k as f64 + 0.5) * step) + turn((k + 1) as f64 * step)) * step / 6.0).sum::<f64>()
        };
        assert!((volume(&b) - stack(0.0, h, l, w, r)).abs() < 1e-6);
        for t in [1.0, 2.0, 4.0] {
            let s = shell(&b, &at_height(&b, h), t, 9).unwrap_or_else(|why| panic!("{degrees} degrees, walls of {t}: {why}"));
            validate(&s).unwrap();
            let inside = l - 2.0 * t / lean.cos();
            let hollow = stack(t, h - t, inside, w - 2.0 * t, f64::max(r - t, 0.0)) + stack(h - t, h, inside, w - 2.0 * r - 2.0 * t, 0.0);
            let right = volume(&b) - hollow;
            assert!((volume(&s) - right).abs() < 1e-6, "{degrees} degrees, walls of {t}: {} and by hand {right}", volume(&s));
        }
    }
}

/// Too thick for there to be an opening left, it's refused as before, with what it said before.
#[test]
fn where_theres_no_room_for_an_opening_its_refused_as_before() {
    let sharp = box_solid(&Frame::WORLD, 60.0, 14.0, 20.0, 1).unwrap();
    let b = fillet_with(&sharp, &rim(&sharp, 20.0), 3.0, ON, 2).unwrap();
    // The top is 8 wide between the rounds, so with walls of 4 nothing's left of it, though the hollow is still 6 wide.
    let why = shell(&b, &at_height(&b, 20.0), 4.0, 9).unwrap_err().to_string();
    assert!(why.contains("The open face runs smoothly into a rounded one"), "{why}");
}

/// A pocket from below that comes nearer the opening than two walls: cut straight down, the opening would leave the pocket's
/// own wall too thin, so it's refused as before.
#[test]
fn an_opening_that_would_thin_a_wall_below_it_is_refused() {
    let sharp = box_solid(&Frame::WORLD, 60.0, 40.0, 20.0, 1).unwrap();
    let b = fillet_with(&sharp, &rim(&sharp, 20.0), 3.0, ON, 2).unwrap();
    let pocket = |to: f64| boolean::subtract(&b, &box_solid(&Frame { origin: v3(20.0, 15.0, -1.0), ..Frame::WORLD }, 20.0, 10.0, to + 1.0, 4).unwrap()).unwrap();
    let thin = pocket(17.0);
    let why = shell(&thin, &at_height(&thin, 20.0), 2.0, 9).unwrap_err().to_string();
    assert!(why.contains("The open face runs smoothly into a rounded one"), "{why}");
    // With room for it, it's the block's hollow and opening, less the pocket and the walls round it.
    let deep = pocket(12.0);
    let s = shell(&deep, &at_height(&deep, 20.0), 2.0, 9).unwrap();
    let hollow = block(56.0, 36.0, 16.0, 1.0) - 24.0 * 14.0 * 12.0;
    let right = volume(&deep) - hollow - 50.0 * 30.0 * 2.0;
    assert!((volume(&s) - right).abs() < 1e-6, "{} and by hand {right}", volume(&s));
}
