//! Fillets along straight edges between flat faces are made in place, without tools or Booleans. What comes out has to be what the
//! tools make: the same faces in the same order, under the same names, with the same edges between them.

use coreshape::blend::{edge_is_convex, fillet_with_tools};
use coreshape::boolean::{subtract, union};
use coreshape::validate::validate;
use coreshape::*;

/// Everything but the coordinates, which may differ in their last digits, and where a ball's outline starts.
fn layout(b: &Body) -> String {
    let mut out = String::new();
    for f in &b.faces {
        let ball = matches!(f.surface, Surface::Sphere { .. });
        let loops: Vec<Vec<(usize, bool)>> = f
            .loops
            .iter()
            .map(|l| {
                let mut l: Vec<(usize, bool)> = l.iter().map(|c| (c.edge, c.reversed)).collect();
                if ball {
                    l.sort_unstable();
                }
                l
            })
            .collect();
        out += &format!("{:?} {:?} {} {} {loops:?}\n", f.tag, f.origin, f.flipped, f.surface.name());
    }
    for e in &b.edges {
        out += &format!("{} {} ", e.v0, e.v1);
    }
    out
}

fn compare(name: &str, body: &Body, edges: &[usize], r: f64) {
    let made = fillet(body, edges, r, 9).unwrap_or_else(|e| panic!("{name}: {e}"));
    let by_tools = fillet_with_tools(body, edges, r, 9).unwrap_or_else(|e| panic!("{name}, by tools: {e}"));
    validate(&made).unwrap_or_else(|e| panic!("{name}: {e:?}"));
    assert_eq!(layout(&made), layout(&by_tools), "{name}");
    for (p, q) in made.vertices.iter().zip(&by_tools.vertices) {
        assert!(p.dist(*q) < 1e-9, "{name}: {p:?} {q:?}");
    }
    let (v, w) = (mass_properties(&made).volume, mass_properties(&by_tools).volume);
    assert!((v - w).abs() < 1e-8 * w, "{name}: {v} {w}");
}

fn block() -> Body {
    box_solid(&Frame::WORLD, 60.0, 40.0, 20.0, 1).unwrap()
}

fn prism(points: &[(f64, f64)], tall: f64) -> Body {
    let points: Vec<Vec2> = points.iter().map(|p| v2(p.0, p.1)).collect();
    extrude(&Profile::new(Wire::polygon(&points)), &Frame::WORLD, tall, 1).unwrap()
}

fn each_and_all(name: &str, body: &Body, r: f64) {
    for e in 0..body.edges.len() {
        compare(&format!("{name}, edge {e}"), body, &[e], r);
    }
    compare(&format!("{name}, all"), body, &(0..body.edges.len()).collect::<Vec<_>>(), r);
}

#[test]
fn a_blocks_edges_come_out_as_by_tools() {
    let body = block();
    each_and_all("block", &body, 3.0);
    for some in [vec![0, 1], vec![0, 1, 2, 3], vec![5, 7], vec![5, 7, 9, 11], vec![0, 4, 10], vec![0, 1, 2, 3, 5, 7, 9, 11]] {
        compare(&format!("block {some:?}"), &body, &some, 3.0);
    }
}

#[test]
fn slanted_and_inward_corners_come_out_as_by_tools() {
    each_and_all("slanted", &prism(&[(0.0, 0.0), (50.0, 5.0), (42.0, 30.0), (-6.0, 26.0)], 25.0), 2.0);
    each_and_all("step", &prism(&[(0.0, 0.0), (40.0, 0.0), (40.0, 10.0), (15.0, 10.0), (15.0, 30.0), (0.0, 30.0)], 25.0), 2.0);
}

#[test]
fn pockets_and_posts_come_out_as_by_tools() {
    let tool = box_solid(&Frame::new(v3(10.0, 10.0, 8.0), Vec3::Z, Vec3::X), 30.0, 20.0, 30.0, 2).unwrap();
    for (name, body) in [("pocket", subtract(&block(), &tool).unwrap()), ("post", union(&block(), &tool).unwrap())] {
        let uses = body.edge_uses();
        let inward: Vec<usize> = (0..body.edges.len()).filter(|e| edge_is_convex(&body, &uses, *e) == Some(false)).collect();
        assert!(inward.len() >= 4);
        for e in 0..body.edges.len() {
            compare(&format!("{name}, edge {e}"), &body, &[e], 2.0);
        }
        compare(&format!("{name}, inward"), &body, &inward, 2.0);
    }
}

/// What's in the way is found out: a hole the fillet reaches, and a wall beside it that's too near.
#[test]
fn what_is_in_the_way_is_left_to_the_tools() {
    let hole = cylinder(&Frame::new(v3(30.0, 2.5, -1.0), Vec3::Z, Vec3::X), 1.0, 30.0, 2).unwrap();
    let notch = box_solid(&Frame::new(v3(20.0, 2.0, 15.0), Vec3::Z, Vec3::X), 9.0, 5.0, 10.0, 2).unwrap();
    for tool in [hole, notch] {
        let body = subtract(&block(), &tool).unwrap();
        for e in (0..body.edges.len()).filter(|e| matches!(body.edges[*e].curve, Curve::Line { .. })) {
            match (fillet(&body, &[e], 3.0, 9), fillet_with_tools(&body, &[e], 3.0, 9)) {
                (Ok(a), Ok(b)) => assert_eq!(layout(&a), layout(&b), "edge {e}"),
                (a, b) => assert_eq!(a.map(|_| ()).map_err(|e| e.to_string()), b.map(|_| ()).map_err(|e| e.to_string()), "edge {e}"),
            }
        }
    }
}

/// Where the next wall turns off by only a few degrees, it takes long until a fillet has run out on it. It does all the way.
#[test]
fn a_fillet_runs_out_on_a_wall_that_hardly_turns() {
    let (turn, r, tall) = (5f64.to_radians(), 1.0, 10.0);
    let body = prism(&[(0.0, 0.0), (20.0, 0.0), (20.0 + 30.0 * turn.cos(), 30.0 * turn.sin()), (50.0, 30.0), (0.0, 30.0)], tall);
    let edge = body.edges_where(|_, e| e.eval_mid().dist(v3(10.0, 0.0, 0.0)) < 1e-9);
    let made = fillet(&body, &edge, r, 9).unwrap();
    assert_eq!(made.faces.len(), body.faces.len() + 1);
    // The corner taken off, over a length that grows by the wall's slope with how far in it is: its area, and that times its middle.
    let area = r * r * (1.0 - std::f64::consts::FRAC_PI_4);
    let moment = r * r * r * (0.5 - std::f64::consts::FRAC_PI_4 + 1.0 / 3.0);
    let gone = mass_properties(&body).volume - mass_properties(&made).volume;
    let right = area * 20.0 + moment / turn.tan();
    assert!((gone - right).abs() < 1e-6, "{gone} {right}");
}
