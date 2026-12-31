//! A pipe that comes into a round tank along its wall, as a cyclone's inlet does. The edge between them goes once round and
//! fades to nothing where the two are tangent, so its blend starts and ends at one point.

use coreshape::boolean::{subtract, union};
use coreshape::validate::validate;
use coreshape::*;

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

const TANK: f64 = 20.0;
const PIPE: f64 = 6.0;

/// The pipe goes along x, with its axis this far from the tank's.
fn pipe(off: f64) -> Body {
    let frame = Frame::new(v3(0.0, off, 25.0), v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0));
    cylinder(&frame, PIPE, 40.0, 2).unwrap()
}

/// The pipe on the tank, or the same shape as a hollow in a block.
fn inlet(off: f64, hollow: bool) -> Body {
    let b = union(&cylinder(&Frame::WORLD, TANK, 50.0, 1).unwrap(), &pipe(off)).unwrap();
    if !hollow {
        return b;
    }
    let block = box_solid(&Frame { origin: v3(-30.0, -30.0, -10.0), ..Frame::WORLD }, 65.0, 60.0, 70.0, 3).unwrap();
    subtract(&block, &b).unwrap()
}

/// Every edge between the pipe and the tank's wall.
fn between(b: &Body) -> Vec<usize> {
    let uses = b.edge_uses();
    let on = |g: usize, tag: u32| uses[g].iter().any(|u| b.faces[u.0].tag.feature == tag && matches!(b.faces[u.0].surface, Surface::Cylinder { .. }));
    (0..b.edges.len()).filter(|&g| on(g, 1) && on(g, 2)).collect()
}

/// What the blend adds, or takes away.
fn moved(b: &Body, out: &Body) -> f64 {
    validate(out).unwrap();
    (volume(out) - volume(b)).abs()
}

#[test]
fn the_round_of_a_tangential_inlet_starts_and_ends_at_one_point() {
    let off = TANK - PIPE;
    for r in [0.3, 1.0, 2.5] {
        let mut whole = Vec::new();
        for hollow in [false, true] {
            let b = inlet(off, hollow);
            let out = fillet(&b, &between(&b)[..1], r, 5).unwrap();
            whole.push(moved(&b, &out));
            assert_eq!(out.faces.iter().filter(|f| f.tag.feature == 5).count(), 2);
            // The ball touches both walls, wherever the round is.
            let side = if hollow { -1.0 } else { 1.0 };
            let mesh = tess::tessellate(&out, &tess::TessParams::for_size(30.0)).unwrap();
            let mut seen = 0;
            for (k, t) in mesh.triangles.iter().enumerate() {
                if out.faces[mesh.face_of_triangle[k] as usize].tag.feature != 5 {
                    continue;
                }
                for v in t {
                    let c = mesh.positions[*v as usize] + mesh.normals[*v as usize] * (side * r);
                    let (tank, pipe) = (v2(c.x, c.y).norm() - TANK, v2(c.y - off, c.z - 25.0).norm() - PIPE);
                    assert!((tank - r).abs() < 1e-6 && (pipe - r).abs() < 1e-6, "hollow {hollow}, r {r}: {tank} and {pipe} at {c:?}");
                    seen += 1;
                }
            }
            assert!(seen > 100);
        }
        // A hollow loses what the pipe on the tank gains.
        assert!((whole[0] - whole[1]).abs() < 1e-5 * whole[0], "r {r}: {whole:?}");
        // A little further in, the edge is an ordinary one that goes all the way round. The nearer, the less it lacks.
        let short = |d: f64| {
            let b = inlet(off - d, false);
            whole[0] - moved(&b, &fillet(&b, &between(&b)[..1], r, 5).unwrap())
        };
        let (far, near) = (short(0.02), short(0.004));
        assert!(near > 0.0 && near < far / 4.0 && far < 2e-3 * whole[0], "r {r}: {far} and {near}");
    }
}
