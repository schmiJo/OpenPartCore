//! Rims that go nearly all the way round, from one side of a slot to the other, rounded or bevelled together with the slot's
//! upright edges. Such a blend's surface is carried on past both of its ends and can run over its own other end there.

use coreshape::validate::validate;
use coreshape::*;

const OUTER: f64 = 10.0;
const INNER: f64 = 5.0;
const HIGH: f64 = 12.0;

/// A ring with a slot through its wall, `half` to either side of the x axis.
fn split_ring(half: f64) -> Body {
    let (o, i) = ((OUTER * OUTER - half * half).sqrt(), (INNER * INNER - half * half).sqrt());
    let path = PathBuilder::new(v2(i, half)).line_to(v2(o, half)).arc_to(v2(o, -half), v2(0.0, 0.0), true).line_to(v2(i, -half)).arc_to(v2(i, half), v2(0.0, 0.0), false).close();
    extrude(&Profile::new(path), &Frame::WORLD, HIGH, 1).unwrap()
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn nearest(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).min_by(|x, y| b.edges[*x].eval_mid().dist(p).total_cmp(&b.edges[*y].eval_mid().dist(p))).unwrap()
}

fn edges(b: &Body, half: f64) -> (usize, usize, [usize; 2]) {
    let o = (OUTER * OUTER - half * half).sqrt();
    (nearest(b, v3(0.0, OUTER, 0.0)), nearest(b, v3(0.0, OUTER, HIGH)), [half, -half].map(|y| nearest(b, v3(o, y, HIGH / 2.0))))
}

type Blend = fn(&Body, &[usize], f64, u32) -> coreshape::Result<Body>;

fn check(blend: Blend, sizes: &[f64]) {
    for half in [0.5, 1.5] {
        let ring = split_ring(half);
        let (bottom, top, up) = edges(&ring, half);
        let whole = volume(&ring);
        let cut = |picked: &[usize], r: f64| {
            let out = blend(&ring, picked, r, 2).unwrap_or_else(|e| panic!("slot {half}, {picked:?} by {r}: {e}"));
            validate(&out).unwrap();
            whole - volume(&out)
        };
        for &r in sizes {
            let (rim, upright) = (cut(&[bottom], r), cut(&[up[0]], r));
            // Whichever rim and whichever side of the slot, it's the same shape turned over.
            let low = cut(&[bottom, up[0]], r);
            for other in [[bottom, up[1]], [top, up[0]], [top, up[1]]] {
                let c = cut(&other, r);
                assert!((c - low).abs() < 1e-5 * low, "slot {half}, {other:?} by {r}: {c} and not {low}");
            }
            // What both would take off at the corner is only taken off once.
            let twice = rim + upright - low;
            assert!(twice > 0.0 && twice < r * r * r, "slot {half} by {r}: {twice}");
            // Each of the four corners is the same one.
            let all = cut(&[bottom, top, up[0], up[1]], r);
            let expected = 2.0 * rim + 2.0 * upright - 4.0 * twice;
            assert!((all - expected).abs() < 1e-5 * all, "slot {half} by {r}: {all} and not {expected}");
        }
    }
}

#[test]
fn a_split_rings_rim_is_rounded_with_its_slots_edges() {
    check(fillet, &[0.3, 1.0, 3.0]);
}

#[test]
fn a_split_rings_rim_is_bevelled_with_its_slots_edges() {
    check(chamfer, &[0.3, 1.0, 3.0]);
}
