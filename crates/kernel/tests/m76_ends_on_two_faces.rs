//! Edges that end where two faces are across the end, with an edge between them: a tapered block with twisted
//! walls on a plate flush with its foot. The round of the block's leaning edge runs on into the plate, over both of its sides.

use coreshape::boolean::{intersect, subtract, union};
use coreshape::validate::validate;
use coreshape::*;

const PLATE: f64 = 6.0;
const TALL: f64 = 30.0;

/// A corner of the block, by its signs, at a height. The top is smaller than the foot and turned a little, so that the walls are
/// twisted and the edges between them straight. Below the foot it goes on in the same way.
fn corner((sx, sy): (f64, f64), z: f64) -> Vec3 {
    let (s, c) = 0.15f64.sin_cos();
    let (x, y) = (22.0 * sx, 15.0 * sy);
    let (foot, top) = (v3(30.0 * sx, 20.0 * sy, 0.0), v3(c * x - s * y, s * x + c * y, TALL));
    foot + (top - foot) * (z / TALL)
}

const ALL: [(f64, f64); 4] = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];

fn tapered(from: f64, to: f64, tag: u32) -> Body {
    let at = |z: f64| {
        let [a, b, c, d] = ALL.map(|k| corner(k, z)).map(|p| v2(p.x, p.y));
        Profile::new(PathBuilder::new(a).line_to(b).line_to(c).line_to(d).close())
    };
    let frame = |z: f64| Frame::new(v3(0.0, 0.0, z), v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0));
    loft(&[(&at(from), frame(from)), (&at(to), frame(to))], tag).unwrap()
}

fn plate() -> Body {
    box_solid(&Frame::new(v3(-30.0, -20.0, -PLATE), v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0)), 60.0, 40.0, PLATE, 2).unwrap()
}

/// The leaning edges between the block's sides, at these of its corners.
fn leaning(b: &Body, corners: &[(f64, f64)]) -> Vec<usize> {
    let at = |e: usize, k| b.edges[e].curve.closest(corner(k, TALL / 2.0), b.edges[e].t0, b.edges[e].t1).1;
    corners.iter().map(|k| (0..b.edges.len()).find(|&e| at(e, *k) < 1e-6).unwrap()).collect()
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

#[test]
fn a_tapered_blocks_edges_are_rounded_into_its_plate() {
    let (plate, above) = (plate(), box_solid(&Frame::new(v3(-50.0, -50.0, 0.0), v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0)), 100.0, 100.0, TALL + 1.0, 8).unwrap());
    let part = union(&tapered(0.0, TALL, 1), &plate).unwrap();
    // The same block going on down past the plate, where its edges have nothing in their way. What's taken off its edges is what's
    // to be taken off the part, above the plate and in it.
    // Not to the last bit: in the plate, the walls are carried on straight, and the longer block's are still twisted. That's
    // about r² between them, over a place r wide and r deep.
    let long = tapered(-20.0, TALL, 3);
    let around = box_solid(&Frame::new(v3(-50.0, -50.0, -30.0), v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0)), 100.0, 100.0, TALL + 30.0, 4).unwrap();
    let held = |b: &Body| volume(&intersect(b, &above).unwrap()) + volume(&intersect(b, &plate).unwrap());
    let hollow = subtract(&around, &part).unwrap();
    for r in [0.5f64, 1.0, 2.0] {
        for corners in [&ALL[..1], &ALL[1..2], &ALL[..]] {
            let edges = leaning(&part, corners);
            let out = fillet(&part, &edges, r, 5).unwrap_or_else(|e| panic!("{} edges by {r}: {e}", edges.len()));
            validate(&out).unwrap();
            let expected = volume(&part) - held(&long) + held(&fillet(&long, &leaning(&long, corners), r, 6).unwrap());
            assert!((volume(&out) - expected).abs() < 7e-4 * r.powi(4) * edges.len() as f64, "{} edges by {r}: {} and not {expected}", edges.len(), volume(&out));
            // The same as a pocket, whose edges go in.
            let inside = fillet(&hollow, &leaning(&hollow, corners), r, 7).unwrap_or_else(|e| panic!("{} edges of the pocket by {r}: {e}", edges.len()));
            validate(&inside).unwrap();
            assert!((volume(&inside) + volume(&out) - volume(&around)).abs() < 1e-4 * r * r, "{} edges of the pocket by {r}: {}", edges.len(), volume(&around) - volume(&inside));
        }
    }
}
