//! Fillets given by how wide they are from rim to rim.

use coreshape::boolean::boolean;
use coreshape::*;

const ON: BlendOptions = BlendOptions { propagate: true };

/// Every place along both rims of the new faces is `width` from the other rim, straight across: the least distance to the
/// other rim is at most that, and comes to it.
fn wide(what: &str, out: &Body, width: f64, slack: f64) {
    let uses = out.edge_uses();
    let new = |f: usize| out.faces[f].tag.feature == 9;
    // The sides of the new faces: edges between one and an old face it's tangent to.
    let rims: Vec<(usize, usize)> = (0..out.edges.len())
        .filter_map(|e| {
            let [a, b] = uses[e].as_slice() else { return None };
            let p = out.edges[e].eval_mid();
            let smooth = out.faces[a.0].outward_normal(p).cross(out.faces[b.0].outward_normal(p)).norm() < 1e-4;
            (smooth && new(a.0) != new(b.0)).then_some((e, if new(a.0) { b.0 } else { a.0 }))
        })
        .collect();
    assert!(rims.len() >= 2, "{what}: {} rims", rims.len());
    let mut most: f64 = 0.0;
    for (e, old) in &rims {
        let edge = &out.edges[*e];
        for k in 2..=6 {
            let p = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 8.0);
            let d = rims.iter().filter(|x| out.faces[x.1].surface != out.faces[*old].surface).map(|x| { let o = &out.edges[x.0]; o.curve.closest(p, o.t0, o.t1).1 }).fold(f64::MAX, f64::min);
            assert!(d < width + slack, "{what}: {d} for {width}");
            most = most.max(d);
        }
    }
    assert!((most - width).abs() < slack.max(1e-6), "{what}: at most {most} for {width}");
}

/// Where an edge crosses the plane through a point, nearest that point.
fn crossing(e: &Edge, p: Vec3, n: Vec3) -> Option<Vec3> {
    let off = |t: f64| (e.curve.eval(t) - p).dot(n);
    let at = |k: usize| e.t0 + (e.t1 - e.t0) * k as f64 / 400.0;
    (0..400)
        .filter(|k| off(at(*k)) * off(at(k + 1)) <= 0.0)
        .map(|k| {
            let (mut x, mut y) = (at(k), at(k + 1));
            for _ in 0..50 {
                let m = (x + y) / 2.0;
                if off(m) * off(x) > 0.0 { x = m } else { y = m }
            }
            e.curve.eval(x)
        })
        .min_by(|a, b| a.dist(p).total_cmp(&b.dist(p)))
}

fn made(what: &str, b: &Body, edges: &[usize], width: f64) -> Body {
    let out = fillet_width(b, edges, width, ON, 9).unwrap_or_else(|e| panic!("{what}: {e}"));
    validate(&out).unwrap_or_else(|e| panic!("{what}: {e:?}"));
    out
}

fn between(b: &Body, x: u32, y: u32) -> Vec<usize> {
    let uses = b.edge_uses();
    (0..b.edges.len()).filter(|e| [x, y].iter().all(|t| uses[*e].iter().any(|u| b.faces[u.0].tag.feature == *t))).collect()
}

#[test]
fn between_flat_faces_its_one_radius() {
    let b = extrude(&Profile::new(Wire::polygon(&[v2(0.0, 0.0), v2(40.0, 0.0), v2(20.0, 20.0 * 3f64.sqrt())])), &Frame::WORLD, 20.0, 1).unwrap();
    let upright: Vec<usize> = (0..b.edges.len()).filter(|e| b.edge_is_parallel(*e, Vec3::Z)).collect();
    let rim: Vec<usize> = (0..b.edges.len()).filter(|e| b.edges[*e].eval_mid().z > 19.9).collect();
    // The faces turn by 120 degrees at an upright edge, so the round goes over a third of its circle, and by 90 at the rim.
    for (edges, r) in [(&upright, 3.0 / 3f64.sqrt()), (&rim, 3.0 / 2f64.sqrt())] {
        let (x, y) = (made("a prism", &b, edges, 3.0), fillet(&b, edges, r, 9).unwrap());
        assert!((mass_properties(&x).volume - mass_properties(&y).volume).abs() < 1e-9);
        wide("a prism", &x, 3.0, 1e-7);
    }
    // Both at once: each at its own radius, meeting at the corners.
    let both: Vec<usize> = upright.iter().chain(&rim).copied().collect();
    let out = made("a prism's both", &b, &both, 3.0);
    assert!(mass_properties(&out).volume < mass_properties(&made("a prism", &b, &rim, 3.0)).volume);
}

#[test]
fn round_edges_have_one_radius_too() {
    let plate = box_solid(&Frame::WORLD, 40.0, 40.0, 10.0, 1).unwrap();
    let pin = cylinder(&Frame { origin: v3(20.0, 20.0, 10.0), ..Frame::WORLD }, 8.0, 15.0, 2).unwrap();
    let part = boolean(&plate, &pin, BoolOp::Union).unwrap();
    wide("a pin's foot", &made("a pin's foot", &part, &between(&part, 1, 2), 3.0), 3.0, 1e-7);
}

/// Where a pin stands on a round bar, the angle between the two changes along the edge, and the radius with it.
#[test]
fn where_the_angle_changes_the_width_stays() {
    let bar = cylinder(&Frame { origin: v3(-40.0, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z, z: Vec3::X }, 20.0, 80.0, 1).unwrap();
    let pin = cylinder(&Frame::WORLD, 12.0, 40.0, 2).unwrap();
    let foot = boolean(&bar, &pin, BoolOp::Union).unwrap();
    let bore = boolean(&bar, &cylinder(&Frame::WORLD, 12.0, 40.0, 2).unwrap(), BoolOp::Subtract).unwrap();
    for (what, part) in [("a pin on a bar", foot), ("a bore in a bar", bore)] {
        let edges = between(&part, 1, 2);
        let out = made(what, &part, &edges[..1], 2.0);
        // Straight across is in a plane square to the edge.
        let uses = out.edge_uses();
        let rim_of = |old: u32| -> Vec<usize> { (0..out.edges.len()).filter(|e| [old, 9].iter().all(|t| uses[*e].iter().any(|u| out.faces[u.0].tag.feature == *t))).collect() };
        let rims = [rim_of(1), rim_of(2)];
        for e in edges.iter().map(|e| &part.edges[*e]) {
            for k in 1..20 {
                let t = e.t0 + (e.t1 - e.t0) * k as f64 / 20.0;
                let (p, n) = (e.curve.eval(t), e.curve.derivative(t).normalized());
                let [a, b] = [0, 1].map(|i| rims[i].iter().filter_map(|r| crossing(&out.edges[*r], p, n)).min_by(|x, y| x.dist(p).total_cmp(&y.dist(p))).unwrap());
                assert!((a.dist(b) - 2.0).abs() < 1e-5, "{what} at {p:?}: {}", a.dist(b));
            }
        }
    }
}

#[test]
fn what_doesnt_fit_is_refused() {
    let b = box_solid(&Frame::WORLD, 40.0, 40.0, 10.0, 1).unwrap();
    assert!(fillet_width(&b, &[0], 0.0, ON, 9).unwrap_err().to_string().contains("too small"));
    let all: Vec<usize> = (0..b.edges.len()).collect();
    assert!(fillet_width(&b, &all, 30.0, ON, 9).is_err());
}
