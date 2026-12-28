//! Joining two solids only if they come out as one says the same as joining them and counting.

use coreshape::boolean::{subtract, union, union_if_one};
use coreshape::build::{box_solid, cylinder};
use coreshape::math::{v3, Frame, Rng, Vec3};
use coreshape::Body;

fn block(at: Vec3, size: Vec3, feature: u32) -> Body {
    box_solid(&Frame::new(at, Vec3::Z, Vec3::X), size.x, size.y, size.z, feature).unwrap()
}

/// How it went: refused, still apart, or one.
fn agree(a: &Body, b: &Body, what: &str) -> usize {
    match (union(a, b), union_if_one(a, b)) {
        (Err(x), Err(y)) => {
            assert_eq!(x.to_string(), y.to_string(), "{what}");
            0
        }
        (Ok(x), Ok(None)) => {
            assert!(x.solid_count() > 1, "{what}: they are one");
            1
        }
        (Ok(x), Ok(Some(y))) => {
            assert_eq!(x.solid_count(), 1, "{what}: they are {}", x.solid_count());
            assert_eq!(coreshape::saved::body_sum(&x), coreshape::saved::body_sum(&y), "{what}");
            2
        }
        (x, y) => panic!("{what}: {:?} against {:?}", x.map(|_| ()), y.map(|_| ())),
    }
}

#[test]
fn bodies_that_touch_every_way_are_told_from_ones_that_dont() {
    let a = block(v3(0.0, 0.0, 0.0), v3(10.0, 10.0, 10.0), 1);
    let small = v3(4.0, 4.0, 4.0);
    let mut seen = [0; 3];
    for (at, what) in [
        (v3(3.0, 3.0, 10.0), "on a face"),
        (v3(10.0, 10.0, 3.0), "along an edge"),
        (v3(10.0, 10.0, 10.0), "at a corner"),
        (v3(8.0, 8.0, 8.0), "through a corner"),
        (v3(3.0, 3.0, 3.0), "inside"),
        (v3(3.0, 3.0, 10.001), "just above"),
        (v3(6.0, 6.0, 6.0), "in a corner"),
    ] {
        seen[agree(&a, &block(at, small, 2), what)] += 1;
        seen[agree(&block(at, small, 2), &a, what)] += 1;
    }
    // In the hollow of a block, and in a ring's hole: the boxes are one in the other, and nothing touches.
    let hollow = subtract(&a, &block(v3(2.0, 2.0, 2.0), v3(6.0, 6.0, 6.0), 3)).unwrap();
    assert_eq!(agree(&hollow, &block(v3(3.0, 3.0, 3.0), small, 2), "in a hollow"), 1);
    assert_eq!(agree(&hollow, &block(v3(2.0, 3.0, 3.0), small, 2), "in a hollow, on its wall"), 2);
    let ring = subtract(&cylinder(&Frame::WORLD, 10.0, 5.0, 1).unwrap(), &cylinder(&Frame::WORLD, 6.0, 5.0, 2).unwrap()).unwrap();
    assert_eq!(agree(&ring, &cylinder(&Frame::WORLD, 5.0, 5.0, 3).unwrap(), "in a ring"), 1);
    assert!(seen[1] > 0 && seen[2] > 0, "{seen:?}");
}

#[test]
fn it_agrees_with_counting_wherever_two_bodies_are() {
    let mut rng = Rng::new(912);
    let mut seen = [0; 3];
    for k in 0..300 {
        let a = subtract(&block(Vec3::ZERO, v3(20.0, 20.0, 20.0), 1), &block(v3(3.0, 3.0, 3.0), v3(14.0, 14.0, 30.0), 2)).unwrap();
        // Half of them where faces and edges are likely to line up.
        let mut near = |from: f64, to: f64| if k % 2 == 0 { rng.range(from, to) } else { rng.range(from, to).round() };
        let at = v3(near(-5.0, 20.0), near(-5.0, 20.0), near(-5.0, 20.0));
        let size = near(2.0, 9.0);
        let b = if k % 3 == 0 { cylinder(&Frame::new(at, Vec3::Z, Vec3::X), size / 2.0, size, 3).unwrap() } else { block(at, Vec3::splat(size), 3) };
        seen[agree(&a, &b, &format!("case {k}"))] += 1;
    }
    assert!(seen[1] > 20 && seen[2] > 20, "{seen:?}");
}
