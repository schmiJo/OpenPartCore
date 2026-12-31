//! Fillets whose chain comes back to a face it has been on before, in another place.

use coreshape::boolean::{intersect, union};
use coreshape::*;

fn edge_at(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).find(|&e| b.edges[e].curve.closest(p, b.edges[e].t0, b.edges[e].t1).1 < 1e-6).unwrap()
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn at(x: f64, y: f64, z: f64) -> Frame {
    Frame { origin: v3(x, y, z), ..Frame::WORLD }
}

/// A fork: two arms with round tops on a block as wide as they are, `w` either side of the middle.
fn fork(w: f64) -> Body {
    let arm = |y: f64, tag: u32| {
        let outline = PathBuilder::new(v2(-w, 0.0)).line_to(v2(w, 0.0)).line_to(v2(w, 35.0)).arc_to(v2(-w, 35.0), v2(0.0, 35.0), true).close();
        extrude(&Profile::new(outline), &Frame { origin: v3(0.0, y, 0.0), x: v3(1.0, 0.0, 0.0), y: v3(0.0, 0.0, 1.0), z: v3(0.0, -1.0, 0.0) }, 12.0, tag).unwrap()
    };
    let base = box_solid(&at(-w, -30.0, 0.0), 2.0 * w, 42.0, 20.0, 1).unwrap();
    union(&union(&base, &arm(-18.0, 2)).unwrap(), &arm(12.0, 3)).unwrap()
}

/// All edges of an arm's inner side: its rim, which sticks out, and its foot, which goes in. The rim fades out along the foot's
/// round at both ends, so it's on that round in two places.
#[test]
fn round_the_whole_side_of_a_forks_arm() {
    for w in [10.0, 15.0] {
        let whole = fork(w);
        // With one such corner it never was on a face twice.
        let half = intersect(&whole, &box_solid(&at(-50.0, -60.0, -5.0), 50.0, 120.0, 100.0, 7).unwrap()).unwrap();
        let slant = w * std::f64::consts::FRAC_1_SQRT_2;
        let (side, top, foot) = (v3(-w, -18.0, 27.0), v3(-slant, -18.0, 35.0 + slant), v3(-w / 2.0, -18.0, 20.0));
        for r in [1.0, 3.0] {
            let all: Vec<usize> = [side, top, v3(w, -18.0, 27.0), foot].iter().map(|p| edge_at(&whole, *p)).collect();
            let done = fillet(&whole, &all, r, 4).unwrap();
            validate(&done).unwrap();
            let one: Vec<usize> = [side, top, foot].iter().map(|p| edge_at(&half, *p)).collect();
            let one = fillet(&half, &one, r, 4).unwrap();
            let (got, want) = (volume(&whole) - volume(&done), 2.0 * (volume(&half) - volume(&one)));
            assert!((got - want).abs() < 1e-3, "{w} {r}: {got} for {want}");
        }
    }
}
