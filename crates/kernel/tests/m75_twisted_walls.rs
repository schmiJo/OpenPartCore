//! Blocks lofted to a top that's turned a little, whose walls are twisted and the edges between them straight and leaning. The two
//! walls beside such an edge end at the same height, so past it both sides of a round leave their walls nearly at once.

use coreshape::boolean::{intersect, subtract};
use coreshape::validate::validate;
use coreshape::*;

const TALL: f64 = 30.0;
const ALL: [(f64, f64); 4] = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];

/// A corner of the block, by its signs, at a height. Below the foot it goes on in the same way.
fn corner((sx, sy): (f64, f64), turn: f64, z: f64) -> Vec3 {
    let (s, c) = turn.sin_cos();
    let (x, y) = (22.0 * sx, 15.0 * sy);
    let (foot, top) = (v3(30.0 * sx, 20.0 * sy, 0.0), v3(c * x - s * y, s * x + c * y, TALL));
    foot + (top - foot) * (z / TALL)
}

fn block(turn: f64, from: f64, tag: u32) -> Body {
    let at = |z: f64| {
        let [a, b, c, d] = ALL.map(|k| corner(k, turn, z)).map(|p| v2(p.x, p.y));
        Profile::new(PathBuilder::new(a).line_to(b).line_to(c).line_to(d).close())
    };
    let frame = |z: f64| Frame::new(v3(0.0, 0.0, z), v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0));
    loft(&[(&at(from), frame(from)), (&at(TALL), frame(TALL))], tag).unwrap()
}

fn leaning(b: &Body, turn: f64, k: (f64, f64)) -> usize {
    (0..b.edges.len()).find(|&e| b.edges[e].curve.closest(corner(k, turn, TALL / 2.0), b.edges[e].t0, b.edges[e].t1).1 < 1e-6).unwrap()
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

type Blend = fn(&Body, &[usize], f64, u32) -> Result<Body>;

fn check(blend: Blend, sizes: &[f64]) {
    let room = box_solid(&Frame::new(v3(-60.0, -60.0, 0.0), v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0)), 120.0, 120.0, TALL, 9).unwrap();
    for turn in [0.05, 0.15, 0.4] {
        let (short, long) = (block(turn, 0.0, 1), block(turn, -12.0, 2));
        let hollow = subtract(&room, &short).unwrap();
        for &r in sizes {
            let off = |b: &Body, edges: &[usize]| {
                let out = blend(b, edges, r, 3).unwrap_or_else(|e| panic!("turned {turn}, {} edges by {r}: {e}", edges.len()));
                validate(&out).unwrap();
                out
            };
            let within = |a: f64, b: f64, room: f64, what: &str| assert!((a - b).abs() < room * r * r, "turned {turn} by {r}, {what}: {a} and not {b}");
            let near = |a: f64, b: f64, what: &str| within(a, b, 1e-4, what);
            let one: Vec<f64> = ALL.iter().map(|k| volume(&short) - volume(&off(&short, &[leaning(&short, turn, *k)]))).collect();
            // Half a turn about the middle takes each corner to the one across.
            near(one[0], one[2], "across");
            near(one[1], one[3], "across");
            let edges = ALL.map(|k| leaning(&short, turn, k));
            near(volume(&short) - volume(&off(&short, &edges)), one.iter().sum(), "all four");
            // On a longer block the same edge ends elsewhere, and what's between the two heights is the same, but for
            // the last bit by the foot: there the short one's walls are carried on straight, and the long one's are still twisted.
            let cut = intersect(&off(&long, &[leaning(&long, turn, ALL[1])]), &room).unwrap();
            within(volume(&short) - volume(&cut), one[1], 3e-4, "of a longer block");
            // Going in, as in the hole such a block leaves.
            near(volume(&off(&hollow, &[leaning(&hollow, turn, ALL[0])])) - volume(&hollow), one[0], "of the hole");
        }
    }
}

#[test]
fn edges_between_twisted_walls_are_rounded() {
    check(fillet, &[0.5, 2.0, 4.0]);
}

#[test]
fn edges_between_twisted_walls_are_bevelled() {
    check(chamfer, &[0.5, 2.0, 4.0]);
}
