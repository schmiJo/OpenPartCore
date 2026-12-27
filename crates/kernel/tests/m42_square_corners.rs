//! Fillets of one radius made one after the other on edges that meet at a square corner: the same as all of them at once.

use coreshape::*;
use std::f64::consts::PI;

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn at(b: &Body, p: Vec3) -> Vec<usize> {
    (0..b.edges.len()).filter(|&i| { let e = &b.edges[i]; e.curve.closest(p, e.t0, e.t1).1 < 1e-6 }).collect()
}

/// Rounds these edges in every order, one fillet each, and holds each result against all of them in one.
fn every_order(what: &str, part: &Body, spots: &[Vec3], r: f64) -> Body {
    let pick = |b: &Body, p: Vec3| -> Vec<usize> {
        let found = at(b, p);
        assert!(!found.is_empty(), "{what}: no edge at {p:?}");
        found
    };
    let once = fillet(part, &spots.iter().flat_map(|p| pick(part, *p)).collect::<Vec<_>>(), r, 5).unwrap();
    validate(&once).unwrap();
    let mut orders = vec![vec![]];
    for _ in spots {
        orders = orders.iter().flat_map(|o: &Vec<usize>| (0..spots.len()).filter(|i| !o.contains(i)).map(|i| [o.clone(), vec![i]].concat()).collect::<Vec<_>>()).collect();
    }
    for order in orders {
        for propagate in [true, false] {
            let mut done = part.clone();
            for (k, &i) in order.iter().enumerate() {
                done = blend::fillet_with(&done, &pick(&done, spots[i]), r, BlendOptions { propagate }, 5 + k as u32).unwrap_or_else(|e| panic!("{what} {order:?} {propagate}, number {k}: {e}"));
                validate(&done).unwrap();
            }
            assert!((volume(&done) - volume(&once)).abs() < 1e-7, "{what} {order:?} {propagate}: {} for {}", volume(&done), volume(&once));
            assert_eq!(done.faces.len(), once.faces.len(), "{what} {order:?} {propagate}");
            // Each edge's round has the name of the fillet that made it, and no two faces share a name.
            for k in 0..order.len() as u32 {
                assert!(done.faces.iter().any(|f| f.tag.feature == 5 + k), "{what} {order:?} {propagate}: nothing is named for number {k}");
            }
            let names: Vec<_> = done.faces.iter().map(|f| (f.tag, f.origin.between.clone())).collect();
            assert!((0..names.len()).all(|i| !names[..i].contains(&names[i])), "{what} {order:?} {propagate}: {names:?}");
        }
    }
    once
}

/// What a round of radius r takes off a square edge, for each mm of it, and what two of them have in common at a mitred corner
/// whose third edge is sharp.
fn section(r: f64) -> f64 {
    r * r * (1.0 - PI / 4.0)
}

fn mitre(r: f64) -> f64 {
    r.powi(3) * (5.0 / 3.0 - PI / 2.0)
}

/// What three rounds that meet in a ball take off within r of the corner.
fn ball(r: f64) -> f64 {
    r.powi(3) * (1.0 - PI / 6.0)
}

#[test]
fn edges_of_a_box_in_any_order() {
    let part = box_solid(&Frame::WORLD, 30.0, 20.0, 20.0, 1).unwrap();
    let (a, b, c) = (v3(15.0, 0.0, 20.0), v3(30.0, 10.0, 20.0), v3(30.0, 0.0, 10.0));
    for r in [1.0, 3.0] {
        let two = every_order("two", &part, &[a, b], r);
        assert!((12000.0 - volume(&two) - (section(r) * 50.0 - mitre(r))).abs() < 1e-7);
        let three = every_order("three", &part, &[a, b, c], r);
        assert!((12000.0 - volume(&three) - (section(r) * (70.0 - 3.0 * r) + ball(r))).abs() < 1e-7);
    }
}

#[test]
fn edges_of_a_pocket_in_any_order() {
    let block = box_solid(&Frame::WORLD, 30.0, 20.0, 20.0, 1).unwrap();
    let room = box_solid(&Frame { origin: v3(8.0, 6.0, 8.0), ..Frame::WORLD }, 14.0, 8.0, 20.0, 2).unwrap();
    let part = subtract(&block, &room).unwrap();
    let r = 2.0;
    let (a, b, c) = (v3(15.0, 6.0, 8.0), v3(22.0, 10.0, 8.0), v3(22.0, 6.0, 14.0));
    let two = every_order("floor", &part, &[a, b], r);
    assert!((volume(&two) - volume(&part) - (section(r) * 22.0 - mitre(r))).abs() < 1e-7);
    let three = every_order("floor and upright", &part, &[a, b, c], r);
    assert!((volume(&three) - volume(&part) - (section(r) * (34.0 - 3.0 * r) + ball(r))).abs() < 1e-7);
    every_order("rim", &part, &[v3(15.0, 6.0, 20.0), v3(22.0, 10.0, 20.0)], r);
}

#[test]
fn a_whole_rim_and_a_whole_box_edge_by_edge() {
    let part = box_solid(&Frame::WORLD, 30.0, 20.0, 20.0, 1).unwrap();
    let rim = [v3(15.0, 0.0, 20.0), v3(30.0, 10.0, 20.0), v3(15.0, 20.0, 20.0), v3(0.0, 10.0, 20.0)];
    every_order("rim", &part, &rim, 3.0);
    // Every edge of the box, each on its own.
    let middles: Vec<Vec3> = part.edges.iter().map(|e| e.eval_mid()).collect();
    let once = fillet(&part, &(0..12).collect::<Vec<_>>(), 3.0, 5).unwrap();
    let mut done = part.clone();
    for (k, p) in middles.iter().enumerate() {
        done = fillet(&done, &at(&done, *p), 3.0, 5 + k as u32).unwrap_or_else(|e| panic!("edge {k}: {e}"));
        validate(&done).unwrap();
    }
    assert!((volume(&done) - volume(&once)).abs() < 1e-7, "{} for {}", volume(&done), volume(&once));
    assert_eq!(done.faces.len(), once.faces.len());
}

/// A round that stopped where it could have gone on along a smooth outline still stops there when another joins it.
#[test]
fn one_that_didnt_follow_on_still_doesnt() {
    let outline = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(20.0, 0.0)).arc_to(v2(30.0, 10.0), v2(20.0, 10.0), true).line_to(v2(30.0, 25.0)).line_to(v2(0.0, 25.0)).close();
    let part = extrude(&Profile::new(outline), &Frame::WORLD, 12.0, 1).unwrap();
    let (front, left) = (v3(10.0, 0.0, 12.0), v3(0.0, 12.0, 12.0));
    let alone = BlendOptions { propagate: false };
    let want = blend::fillet_with(&part, &[at(&part, front), at(&part, left)].concat(), 2.0, alone, 5).unwrap();
    let one = blend::fillet_with(&part, &at(&part, front), 2.0, alone, 5).unwrap();
    let two = fillet(&one, &at(&one, left), 2.0, 6).unwrap();
    validate(&two).unwrap();
    assert!((volume(&two) - volume(&want)).abs() < 1e-7, "{} for {}", volume(&two), volume(&want));
    // And one that did follow on still does.
    let all = fillet(&part, &[at(&part, front), at(&part, left)].concat(), 2.0, 5).unwrap();
    let one = fillet(&part, &at(&part, front), 2.0, 5).unwrap();
    let two = blend::fillet_with(&one, &at(&one, left), 2.0, alone, 6).unwrap();
    assert!((volume(&two) - volume(&all)).abs() < 1e-7, "{} for {}", volume(&two), volume(&all));
}

/// The same at a slight kink, where a line leaves its arc a third of a degree beside tangent.
#[test]
fn one_that_stopped_at_a_slight_kink_still_does() {
    let (r, a) = (10.0f64, 0.333f64.to_radians());
    // From the square corner at the left along the front, and round to the right side.
    let (x, y) = (20.0 - r * a.sin(), r - r * a.cos());
    let outline = PathBuilder::new(v2(0.0, y)).line_to(v2(x, y)).arc_to(v2(30.0, 10.0), v2(20.0, 10.0), true).line_to(v2(30.0, 25.0)).line_to(v2(0.0, 25.0)).close();
    let part = extrude(&Profile::new(outline), &Frame::WORLD, 12.0, 1).unwrap();
    let (front, left) = (v3(10.0, y, 12.0), v3(0.0, 12.0, 12.0));
    for (first, second) in [(false, true), (false, false), (true, true)] {
        let both = [at(&part, front), at(&part, left)].concat();
        let want = blend::fillet_with(&part, &both, 2.0, BlendOptions { propagate: first }, 5).unwrap();
        let one = blend::fillet_with(&part, &at(&part, front), 2.0, BlendOptions { propagate: first }, 5).unwrap();
        let two = blend::fillet_with(&one, &at(&one, left), 2.0, BlendOptions { propagate: second }, 6).unwrap();
        validate(&two).unwrap();
        assert!((volume(&two) - volume(&want)).abs() < 1e-7, "{first} {second}: {} for {}", volume(&two), volume(&want));
    }
    // Following on takes more off than stopping, so these are two different things.
    let [stops, goes] = [false, true].map(|propagate| volume(&blend::fillet_with(&part, &at(&part, front), 2.0, BlendOptions { propagate }, 5).unwrap()));
    assert!(stops - goes > 1.0, "{stops} and {goes}");
}

/// Of another radius, nothing is joined: a smaller one after a larger is as it was.
#[test]
fn another_radius_is_as_it_was() {
    let part = box_solid(&Frame::WORLD, 30.0, 20.0, 20.0, 1).unwrap();
    let one = fillet(&part, &at(&part, v3(15.0, 0.0, 20.0)), 3.0, 5).unwrap();
    let two = fillet(&one, &at(&one, v3(30.0, 10.0, 20.0)), 2.0, 6).unwrap();
    assert!((volume(&two) - 11909.428876130334).abs() < 1e-6, "{}", volume(&two));
}
