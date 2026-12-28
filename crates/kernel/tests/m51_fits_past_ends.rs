//! Fillets whose ends run past an edge of the free-form face they're on. A face's surface carries on past its edge only along
//! its tangents, so the ball's path has a kink there. These were refused, and get a second try in which the fit starts afresh
//! at such places.

use coreshape::profile::{Profile, Wire};
use coreshape::*;

const ON: BlendOptions = BlendOptions { propagate: true };

fn rect(w: f64, h: f64) -> Profile {
    Profile::new(Wire::rect_centered(w, h))
}

fn tilted(y: f64, z: f64, degrees: f64) -> Frame {
    let a = degrees.to_radians();
    Frame::from_z(v3(0.0, y, z), v3(0.0, -a.sin(), a.cos()))
}

/// A bar from 30 x 20 to 24 x 16, 40 high, its top moved by 12 and tilted by 12 degrees.
fn bent() -> Body {
    loft(&[(&rect(30.0, 20.0), Frame::WORLD), (&rect(24.0, 16.0), tilted(-12.0, 40.0, 12.0))], 1).unwrap()
}

/// The edges going up from the base to the top.
fn rails(b: &Body) -> Vec<usize> {
    (0..b.edges.len())
        .filter(|&e| {
            let (p, q) = (b.vertices[b.edges[e].v0], b.vertices[b.edges[e].v1]);
            (p.z - q.z).abs() > 25.0
        })
        .collect()
}

/// Fillets `edges` and holds the result to what a ball of radius `r` rolling along them does. At every place on each round,
/// the ball touching it there has to touch both faces beside the edge, which are the ones the round says it's between. And
/// what's gone is the area between the corner and the ball, summed along each edge: `r^2 (tan(t/2) - t/2)` where the faces turn
/// by `t`. That leaves out how the section's middle lies off the edge and how the edge's ends are cut, so it's only good to
/// `within`, as a share.
fn check(b: &Body, edges: &[usize], r: f64, within: f64) {
    let out = fillet_with(b, edges, r, ON, 9).unwrap();
    validate(&out).unwrap();
    let mesh = tessellate(&out, &TessParams { chord: 0.01, angle: 0.1 }).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);

    let rounds: Vec<&Face> = out.faces.iter().filter(|f| f.tag.feature == 9).collect();
    assert_eq!(rounds.len(), edges.len());
    let uses = b.edge_uses();
    let mut named: Vec<Vec<FaceTag>> = rounds.iter().map(|f| f.origin.between.clone()).collect();
    let mut wanted: Vec<Vec<FaceTag>> = edges
        .iter()
        .map(|&e| {
            let mut two: Vec<FaceTag> = uses[e].iter().map(|u| b.faces[u.0].tag).collect();
            two.sort();
            two
        })
        .collect();
    named.sort();
    wanted.sort();
    assert_eq!(named, wanted, "each round is named by the two faces its edge was between");

    let (mut worst, mut looked) = (0.0f64, 0);
    for (t, f) in mesh.triangles.iter().zip(&mesh.face_of_triangle) {
        let face = &out.faces[*f as usize];
        if face.tag.feature != 9 {
            continue;
        }
        for p in t.map(|i| mesh.positions[i as usize]) {
            let centre = p - face.outward_normal(p) * r;
            for tag in &face.origin.between {
                let beside = b.faces.iter().find(|f| f.tag == *tag).unwrap();
                worst = worst.max((beside.surface.sdf(centre).abs() - r).abs());
                looked += 1;
            }
        }
    }
    assert!(looked > 100, "{looked} places looked at");
    assert!(worst < 1e-4, "the ball is {worst:.2e} off a face it should touch, at radius {r}");

    let mut gone = 0.0;
    for &e in edges {
        let g = &b.edges[e];
        for k in 0..200 {
            let t = g.t0 + (g.t1 - g.t0) * (k as f64 + 0.5) / 200.0;
            let p = g.curve.eval(t);
            let turn = b.faces[uses[e][0].0].outward_normal(p).dot(b.faces[uses[e][1].0].outward_normal(p)).acos();
            gone += r * r * ((turn / 2.0).tan() - turn / 2.0) * g.curve.derivative(t).norm() * (g.t1 - g.t0) / 200.0;
        }
    }
    let took = mass_properties(b).volume - mass_properties(&out).volume;
    println!("{} edges, r {r}: took {took:.4}, by the section {gone:.4}, the ball {worst:.1e} off", edges.len());
    assert!((took / gone - 1.0).abs() < within, "took {took}, where the section along the edges comes to {gone}");
}

#[test]
fn a_bent_bars_edges_can_be_rounded() {
    let b = bent();
    let rails = rails(&b);
    assert_eq!(rails.len(), 4);
    for r in [1.0, 3.0] {
        for e in &rails {
            check(&b, &[*e], r, 5e-3);
        }
        check(&b, &rails, r, 5e-3);
    }
}

#[test]
fn so_can_they_with_curvature_that_carries_on() {
    let b = bent();
    let shape = FilletShape { first: 3.0, second: 3.0, turned: vec![], rho: None, curvature: Some(0.5), smooth_corners: false };
    for e in rails(&b) {
        let out = fillet_shaped(&b, &[e], &shape, ON, 9).unwrap();
        validate(&out).unwrap();
        // Along both sides the round and the face beside it have one normal.
        let uses = out.edge_uses();
        let mut sides = 0;
        for (i, g) in out.edges.iter().enumerate() {
            let [x, y] = uses[i].as_slice() else { panic!("edge {i} isn't between two faces") };
            let (x, y) = (&out.faces[x.0], &out.faces[y.0]);
            if (x.tag.feature == 9) == (y.tag.feature == 9) || (out.vertices[g.v0] - out.vertices[g.v1]).z.abs() < 25.0 {
                continue;
            }
            sides += 1;
            for k in 0..=16 {
                let p = g.curve.eval(g.t0 + (g.t1 - g.t0) * k as f64 / 16.0);
                let off = x.outward_normal(p).cross(y.outward_normal(p)).norm();
                assert!(off < 1e-4, "{off:.2e} off tangent at {p:?}");
            }
        }
        assert_eq!(sides, 2);
    }
}

/// From a rectangle to a circle, the rails end at the round rim with hardly a corner left, and a corner surface there can't be
/// made, however the fits at the other end start. What's told of is why it was refused at first, as before.
#[test]
fn where_the_second_try_is_refused_too_the_first_refusal_is_told() {
    let b = loft(&[(&rect(30.0, 20.0), Frame::WORLD), (&Profile::new(Wire::circle(v2(0.0, 0.0), 9.0)), tilted(12.0 * 1.2f64.sin(), 40.0, 0.0))], 1).unwrap();
    let uses = b.edge_uses();
    let sharp = |e: &usize| {
        let g = &b.edges[*e];
        [0.05, 0.5, 0.95].iter().any(|s| {
            let p = g.curve.eval(g.t0 + (g.t1 - g.t0) * s);
            b.faces[uses[*e][0].0].outward_normal(p).cross(b.faces[uses[*e][1].0].outward_normal(p)).norm() > 0.02
        })
    };
    // All but the base's edges.
    let edges: Vec<usize> = (0..b.edges.len()).filter(sharp).filter(|&e| b.vertices[b.edges[e].v0].z.max(b.vertices[b.edges[e].v1].z) > 1.0).collect();
    let shape = FilletShape { first: 1.0, second: 1.0, turned: vec![], rho: None, curvature: None, smooth_corners: true };
    let why = fillet_shaped(&b, &edges, &shape, ON, 9).unwrap_err().to_string();
    assert!(why.contains("past where a neighbouring edge does"), "{why}");
    // One that's too big says so itself.
    let bent = bent();
    let why = fillet_with(&bent, &rails(&bent), 30.0, ON, 9).unwrap_err().to_string();
    assert!(why.contains("a fillet of radius 30 doesn't fit"), "{why}");
}
