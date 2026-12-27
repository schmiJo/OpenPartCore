//! Fillets whose corners are filled with one smooth surface in place of a ball.

use coreshape::boolean::{subtract, union};
use coreshape::*;

fn shape(size: f64) -> FilletShape {
    FilletShape { first: size, second: size, turned: vec![], rho: None, curvature: None, smooth_corners: true }
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn at(p: Vec3) -> Frame {
    Frame { origin: p, ..Frame::WORLD }
}

/// The edges that end at a point.
fn from(b: &Body, p: Vec3) -> Vec<usize> {
    let v = b.vertices.iter().position(|v| v.dist(p) < 1e-9).unwrap();
    (0..b.edges.len()).filter(|&e| b.edges[e].v0 == v || b.edges[e].v1 == v).collect()
}

/// Builds it and holds every edge the fillet's faces have, among themselves and with those they're tangent to, to be smooth.
/// `open` is how many edges the fillets end at, where a sharp one is right.
fn made(what: &str, b: &Body, edges: &[usize], s: &FilletShape, open: usize) -> Body {
    let out = fillet_shaped(b, edges, s, BlendOptions { propagate: true }, 9).unwrap_or_else(|e| panic!("{what}: {e}"));
    validate(&out).unwrap_or_else(|e| panic!("{what}: {e:?}"));
    let uses = out.edge_uses();
    let mut sharp = 0;
    for (e, edge) in out.edges.iter().enumerate() {
        let [x, y] = uses[e].as_slice() else { continue };
        let (f, g) = (&out.faces[x.0], &out.faces[y.0]);
        if f.tag.feature != 9 && g.tag.feature != 9 {
            continue;
        }
        let worst = (1..32).map(|k| { let p = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 32.0); f.outward_normal(p).cross(g.outward_normal(p)).norm() }).fold(0.0, f64::max);
        if worst > 1e-3 {
            sharp += 1;
            assert!(f.tag.feature != 9 || g.tag.feature != 9, "{what}: turns by {worst} between two of its own faces");
        } else {
            assert!(worst < 1e-4, "{what}: turns by {worst}");
        }
    }
    assert_eq!(sharp, open, "{what}");
    out
}

#[test]
fn one_corner_of_a_block() {
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let edges = from(&b, v3(0.0, 0.0, 20.0));
    for size in [1.0, 4.0] {
        let ball = fillet(&b, &edges, size, 9).unwrap();
        let out = made("a corner", &b, &edges, &shape(size), 3);
        // It's near the ball's, never the same, and what differs goes with the cube of its size.
        let off = (volume(&out) - volume(&ball)) / size.powi(3);
        assert!(off.abs() > 1e-3 && off.abs() < 0.2, "{off}");
        made("a conic one", &b, &edges, &FilletShape { rho: Some(0.5), ..shape(size) }, 3);
        made("a curved one", &b, &edges, &FilletShape { curvature: Some(0.5), ..shape(size) }, 3);
        made("one with two radii", &b, &edges, &FilletShape { second: 0.6 * size, ..shape(size) }, 3);
    }
    let all: Vec<usize> = (0..b.edges.len()).collect();
    let out = made("a whole block", &b, &all, &shape(3.0), 0);
    let one = volume(&b) - volume(&fillet(&b, &all, 3.0, 9).unwrap());
    assert!(((volume(&b) - volume(&out)) / one - 1.0).abs() < 0.05);
}

#[test]
fn where_edges_go_in_and_out() {
    // A pocket's floor, all concave, and a step's end, where two that stick out meet one that goes in.
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let pocket = subtract(&b, &box_solid(&at(v3(8.0, 8.0, 8.0)), 24.0, 14.0, 20.0, 2).unwrap()).unwrap();
    let out = made("a pocket's corner", &pocket, &from(&pocket, v3(8.0, 8.0, 8.0)), &shape(2.0), 3);
    assert!(volume(&out) > volume(&pocket));
    let step = union(&b, &box_solid(&at(v3(0.0, 0.0, 10.0)), 20.0, 15.0, 22.0, 2).unwrap()).unwrap();
    made("a step's end", &step, &from(&step, v3(20.0, 0.0, 20.0)), &shape(2.0), 3);
}

#[test]
fn what_it_leaves_and_refuses() {
    // With no corner where every edge is rounded there's nothing for it to do.
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let edges = from(&b, v3(0.0, 0.0, 20.0));
    let on = BlendOptions { propagate: true };
    let (one, plain) = (fillet_shaped(&b, &edges[..1], &shape(3.0), on, 9).unwrap(), fillet(&b, &edges[..1], 3.0, 9).unwrap());
    assert!((volume(&one) - volume(&plain)).abs() < 1e-4);
    // Conic ones without it are still refused at such a corner.
    assert!(fillet_shaped(&b, &edges, &FilletShape { rho: Some(0.5), smooth_corners: false, ..shape(3.0) }, on, 9).is_err());
    // Too big for the block's height.
    let all: Vec<usize> = (0..b.edges.len()).collect();
    assert!(fillet_shaped(&b, &all, &shape(9.0), on, 9).unwrap_err().to_string().contains("room"));
}
