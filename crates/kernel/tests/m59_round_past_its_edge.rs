//! What fills in along the foot of a stepped rib, wider than some of the rib's sides are long.

use coreshape::boolean::union;
use coreshape::*;

/// The rib's outline from front to back, on a plate from y = 0 to 45.
const RIB: [(f64, f64); 6] = [(3.0, 0.0), (3.0, 11.0), (6.0, 17.0), (6.0, 25.5), (3.0, 27.0), (3.0, 28.0)];

/// The rib on its plate, and the foot of each of its sides. The plate leans by `lean`, about the y axis.
fn stepped(lean: f64) -> (Body, Vec<usize>) {
    let (z, x) = (v3(lean.sin(), 0.0, lean.cos()), v3(lean.cos(), 0.0, -lean.sin()));
    let plate = box_solid(&Frame { origin: x * -32.0 - z * 12.0, x, y: v3(0.0, 1.0, 0.0), z }, 80.0, 45.0, 12.0, 1).unwrap();
    let mut outline: Vec<Vec2> = RIB.iter().map(|p| v2(p.0, p.1)).collect();
    outline.extend([v2(0.0, 28.0), v2(0.0, 0.0)]);
    let rib = extrude(&Profile::new(Wire::polygon(&outline)), &Frame { origin: v3(0.0, 0.0, -6.0), ..Frame::WORLD }, 30.0, 2).unwrap();
    let part = union(&plate, &rib).unwrap();
    let foot = RIB
        .windows(2)
        .map(|w| {
            let (x, y) = ((w[0].0 + w[1].0) / 2.0, (w[0].1 + w[1].1) / 2.0);
            let mid = v3(x, y, -x * lean.tan());
            (0..part.edges.len()).find(|&e| part.edges[e].curve.closest(mid, part.edges[e].t0, part.edges[e].t1).1 < 1e-9).unwrap()
        })
        .collect();
    (part, foot)
}

/// What's filled in along `sides`, as an integral of its height over the plate. `height` is that of a section, at a distance from
/// the wall. Each goes on to the plane of a wall beside it that isn't picked. Two that meet where the outline goes in end where
/// they're equally far from their walls, and where it sticks out the lower of the two counts past both their ends.
fn filled(sides: &[usize], width: f64, height: impl Fn(f64) -> f64) -> f64 {
    const STEPS: usize = 20;
    let sides_of: Vec<_> = RIB
        .windows(2)
        .map(|w| {
            let (from, along) = (v2(w[0].0, w[0].1), v2(w[1].0 - w[0].0, w[1].1 - w[0].1));
            let d = along.normalized();
            (from, d, v2(d.y, -d.x), along.norm())
        })
        .collect();
    let goes_in = |k: usize| sides_of[k - 1].1.cross(sides_of[k].1) < 0.0;
    let mut sum = 0.0;
    for (i, j) in (0..24 * STEPS).flat_map(|i| (0..45 * STEPS).map(move |j| (i, j))) {
        let p = v2((i as f64 + 0.5) / STEPS as f64, (j as f64 + 0.5) / STEPS as f64);
        let out: Vec<f64> = sides_of.iter().map(|s| (p - s.0).dot(s.2)).collect();
        let on: Vec<f64> = sides_of.iter().map(|s| (p - s.0).dot(s.1)).collect();
        if p.y < 28.0 && (0..5).any(|k| p.y <= RIB[k + 1].1 && p.y >= RIB[k].1 && out[k] < 0.0) {
            continue;
        }
        let of = |k: usize| if (0.0..width).contains(&out[k]) { height(out[k]) } else { 0.0 };
        let mut best = 0.0f64;
        for &k in sides {
            let mut h = of(k);
            if k == 4 && p.y > 28.0 {
                continue;
            }
            for (other, corner, past, before) in [(k.wrapping_sub(1), k, on[k] < 0.0, true), (k + 1, k + 1, on[k] > sides_of[k].3, false)] {
                if other >= 5 {
                    continue;
                }
                let ok = match (goes_in(corner), sides.contains(&other)) {
                    (true, true) => out[k] <= out[other],
                    (true, false) => out[other] >= 0.0,
                    (false, false) => out[other] <= 0.0,
                    (false, true) if past => {
                        h = h.min(of(other));
                        if before { on[other] > sides_of[other].3 } else { on[other] < 0.0 }
                    }
                    _ => true,
                };
                if !ok {
                    h = 0.0;
                }
            }
            best = best.max(h);
        }
        sum += best;
    }
    sum / (STEPS * STEPS) as f64
}

fn added(part: &Body, done: Result<Body>, what: &str) -> f64 {
    let done = done.unwrap_or_else(|why| panic!("{what}: {why}"));
    validate(&done).unwrap_or_else(|why| panic!("{what}: {why:?}"));
    mass_properties(&done).volume - mass_properties(part).volume
}

fn close(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() < 0.004 * want, "{what}: {got} for {want}");
}

const ALONE: BlendOptions = BlendOptions { propagate: false };

#[test]
fn a_round_wider_than_the_sides_it_goes_along() {
    let (part, foot) = stepped(0.0);
    let r: f64 = 8.0;
    let height = |out: f64| r - (r * r - (r - out) * (r - out)).max(0.0).sqrt();
    // The slanted side, the one that sticks out, both, all but the short slanted one, and all.
    for sides in [&[1][..], &[2], &[1, 2], &[0, 1, 2], &[0, 1, 2, 4], &[2, 4], &[0, 1, 2, 3, 4]] {
        let edges: Vec<usize> = sides.iter().map(|k| foot[*k]).collect();
        let what = format!("sides {sides:?}");
        close(added(&part, fillet_with(&part, &edges, r, ALONE, 9), &what), filled(sides, r, height), &what);
    }
}

/// At these radii the slanted side's round was kept on the wrong side of the wall past it, and went on over the plate from there.
#[test]
fn a_round_stays_on_its_own_side_of_the_next_wall() {
    let (part, foot) = stepped(0.0);
    for r in [5.0, 5.5, 6.0, 6.5, 7.0] {
        let height = |out: f64| r - (r * r - (r - out) * (r - out)).max(0.0).sqrt();
        let what = format!("radius {r}");
        close(added(&part, fillet_with(&part, &foot[..3], r, ALONE, 9), &what), filled(&[0, 1, 2], r, height), &what);
    }
}

#[test]
fn a_chamfer_wider_than_the_sides_it_goes_along() {
    let (part, foot) = stepped(0.0);
    for sides in [&[1][..], &[2], &[1, 2], &[0, 1, 2]] {
        let edges: Vec<usize> = sides.iter().map(|k| foot[*k]).collect();
        let what = format!("sides {sides:?}");
        close(added(&part, chamfer_with(&part, &edges, 8.0, ALONE, 9), &what), filled(sides, 8.0, |out| 8.0 - out), &what);
    }
}

#[test]
fn a_plate_that_leans_a_little_changes_little() {
    let of = |lean: f64, sides: &[usize]| {
        let (part, foot) = stepped(lean);
        let edges: Vec<usize> = sides.iter().map(|k| foot[*k]).collect();
        let done = fillet_with(&part, &edges, 8.0, ALONE, 9);
        added(&part, done, &format!("sides {sides:?} at {lean}"))
    };
    for sides in [&[1][..], &[2], &[0, 1, 2, 4]] {
        let flat = of(0.0, sides);
        assert!((of(1e-4, sides) - flat).abs() < 1e-3 * flat, "{sides:?}");
        // Leaning away from the wall there's less to fill in, leaning towards it more.
        let (less, more) = (of(8f64.to_radians(), sides), of((-8f64).to_radians(), sides));
        assert!(less.min(more) < flat && flat < less.max(more), "{sides:?}: {less}, {flat}, {more}");
    }
}
