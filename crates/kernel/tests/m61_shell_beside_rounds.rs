//! Hollowing parts with rounded edges, where two bosses that overlap a little would leave a piece of wall standing in the hollow
//! between their rooms. Beside a round that used to come out without a word.
use coreshape::boolean::union;
use coreshape::*;
use std::f64::consts::PI;

fn at(x: f64, y: f64, z: f64) -> Frame {
    Frame { origin: v3(x, y, z), ..Frame::WORLD }
}

/// A plate with two bosses on it, the first as high as `top` over the plate's foot and the second as far along as `along`, with
/// all upright edges over 4 mm rounded.
fn plate(top: f64, along: f64, r: f64) -> Body {
    let low = box_solid(&at(0.5, 5.0, 3.0), 24.5, 11.0, top - 3.0, 2).unwrap();
    let high = box_solid(&at(along, 12.8, 4.0), 20.0, 8.0, 26.0, 3).unwrap();
    let part = union(&union(&box_solid(&Frame::WORLD, 60.0, 40.0, 8.0, 1).unwrap(), &low).unwrap(), &high).unwrap();
    let upright = |e: &usize| part.vertices[part.edges[*e].v0].dist(part.vertices[part.edges[*e].v1]) > 4.0 && part.edges[*e].curve.derivative(part.edges[*e].t0).cross(Vec3::Z).norm() < 1e-9;
    let edges: Vec<usize> = (0..part.edges.len()).filter(upright).collect();
    fillet(&part, &edges, r, 8).unwrap()
}

/// The bosses overlap by less than the walls are thick on both sides, so there's a wall between their rooms that nothing of the
/// outside is near. The low one's own edges are too short to be rounded.
#[test]
fn a_wall_that_stands_loose_beside_a_round_is_refused() {
    let why = shell(&plate(10.5, 23.2, 1.7), &[], 1.2, 9).expect_err("a loose wall").to_string();
    println!("{why}");
    assert!(why.contains("left standing in the hollow near (2"), "{why}");
    assert!(why.contains("before rounding"), "{why}");
}

/// Bosses clear of each other come out as exactly the thickness all round.
#[test]
fn bosses_apart_beside_rounds_still_come_out_right() {
    let (r, t) = (1.7, 1.2);
    let part = plate(13.5, 30.0, r);
    let volume = |b: &Body| mass_properties(b).volume;
    let made = shell(&part, &[], t, 9).unwrap();
    let upright = |x: f64, y: f64, r: f64| x * y - (4.0 - PI) * r * r;
    let room = |x: f64, y: f64, up: f64| upright(x - 2.0 * t, y - 2.0 * t, r - t) * up;
    // The plate's room, and what each boss's adds above it.
    let wanted = room(60.0, 40.0, 8.0 - 2.0 * t) + room(24.5, 11.0, 5.5) + room(20.0, 8.0, 22.0);
    let got = volume(&part) - volume(&made);
    assert!((got - wanted).abs() < 1e-6 * wanted, "room for {got}, not {wanted}");
}

/// With both rounded there's a way through between the two rooms, and it stays open.
#[test]
fn rooms_that_meet_beside_rounds_stay_open_to_each_other() {
    let made = shell(&plate(13.5, 23.2, 1.7), &[], 1.2, 9).unwrap();
    let index = coreshape::boolean::classify::Index::new(&made);
    for k in 0..=20 {
        let p = v3(21.0, 14.4, 10.5).lerp(v3(26.0, 14.4, 10.5), k as f64 / 20.0);
        assert_eq!(index.locate_in_body(p), coreshape::boolean::classify::BodyLoc::Outside, "a wall at {p:?}");
    }
}
