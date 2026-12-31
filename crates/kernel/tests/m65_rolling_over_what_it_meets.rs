//! Fillets no other way builds, made by rolling a ball along the edge and over whatever it meets.

use coreshape::blend::{edge_is_convex, propagate_tangents};
use coreshape::boolean::{intersect, subtract};
use coreshape::rolling::fillet_rolled;
use coreshape::tess::{tessellate, TessParams};
use coreshape::validate::validate;
use coreshape::*;

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

/// The edge that goes through a point.
fn edge_at(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).find(|&i| b.edges[i].curve.closest(p, b.edges[i].t0, b.edges[i].t1).1 < 1e-6).expect("an edge there")
}

fn hexagon(across: f64) -> Profile {
    let r = across / 3f64.sqrt();
    let corners: Vec<Vec2> = (0..6).map(|k| f64::to_radians(60.0 * k as f64)).map(|a| v2(r * a.cos(), r * a.sin())).collect();
    Profile::new(Wire::polygon(&corners))
}

/// A bolt's head: a hexagon with its top corners turned off at 30 degrees, before or after the upright edge is rounded.
fn head(round: Option<f64>) -> Body {
    let mut hex = extrude(&hexagon(17.0), &Frame::WORLD, 7.0, 1).unwrap();
    let corner = v3(17.0 / 3f64.sqrt(), 0.0, 3.0);
    if let Some(r) = round {
        hex = fillet(&hex, &[edge_at(&hex, corner)], r, 5).unwrap();
    }
    let low = Frame { origin: v3(0.0, 0.0, -1.0), ..Frame::WORLD };
    // 8.2 at the top and 30 degrees down from there.
    let cone = cone_frustum(&low, 8.2 + 8.0 * 3f64.sqrt(), 8.2, 8.0, 2).unwrap();
    intersect(&hex, &cone).unwrap()
}

#[test]
fn the_edge_of_a_bolts_head_ends_where_four_edges_meet() {
    let plain = head(None);
    let corner = v3(17.0 / 3f64.sqrt(), 0.0, 3.0);
    for r in [0.5, 1.5] {
        let after = fillet_rolled(&plain, &[edge_at(&plain, corner)], r, 5).unwrap();
        let before = head(Some(r));
        validate(&after).unwrap();
        assert!((volume(&after) - volume(&before)).abs() < 1e-5, "r {r}: {} and {}", volume(&after), volume(&before));
    }
}

/// The same by the plain fillet, one edge and all six. It used to stop square where the edge ends, with a flat ledge there.
#[test]
fn a_bolts_head_is_rounded_with_no_ledge_at_the_top() {
    let plain = head(None);
    let corners: Vec<usize> = (0..6).map(|k| f64::to_radians(60.0 * k as f64)).map(|a| edge_at(&plain, v3(17.0 / 3f64.sqrt() * a.cos(), 17.0 / 3f64.sqrt() * a.sin(), 3.0))).collect();
    for r in [0.5, 1.5] {
        let once = volume(&plain) - volume(&head(Some(r)));
        for list in [&corners[..1], &corners[..]] {
            let out = fillet(&plain, list, r, 5).unwrap();
            validate(&out).unwrap();
            assert!((volume(&plain) - volume(&out) - once * list.len() as f64).abs() < 1e-5 * list.len() as f64, "r {r}, {} edges", list.len());
            assert!(!out.faces.iter().any(|f| f.tag.feature == 5 && matches!(f.surface, Surface::Plane(_))), "r {r}");
            assert_eq!(out.faces.len(), plain.faces.len() + list.len());
        }
    }
}

/// A round knob with a rounded rim and one flute down its side.
fn knob() -> Body {
    let disc = cylinder(&Frame::WORLD, 20.0, 24.0, 1).unwrap();
    let rim = fillet(&disc, &[(0..disc.edges.len()).find(|&i| (disc.edges[i].eval_mid().z - 24.0).abs() < 1e-9).unwrap()], 4.0, 2).unwrap();
    let low = Frame { origin: v3(21.0, 0.0, -1.0), ..Frame::WORLD };
    subtract(&rim, &cylinder(&low, 4.0, 30.0, 3).unwrap()).unwrap()
}

#[test]
fn the_ball_goes_onto_the_top_and_back_along_a_flute() {
    let body = knob();
    let v0 = volume(&body);
    let start = (0..body.edges.len()).find(|&i| { let p = body.edges[i].eval_mid(); (p.z - 10.0).abs() < 1e-6 && (p.x - 21.0).hypot(p.y) < 4.0 + 1e-6 && p.y > 0.0 }).unwrap();
    for r in [1.0, 2.0, 3.0] {
        let out = fillet(&body, &[start], r, 5).unwrap();
        validate(&out).unwrap();
        assert!(volume(&out) < v0);
        // Wherever it's new, a ball of that radius fits in the knob and touches the flute and something else.
        let mesh = tessellate(&out, &TessParams::for_size(5.0)).unwrap();
        let mut seen = 0;
        for (t, f) in mesh.triangles.iter().zip(&mesh.face_of_triangle) {
            let face = &out.faces[*f as usize];
            if face.tag.feature != 5 {
                continue;
            }
            for v in t {
                let p = mesh.positions[*v as usize];
                let c = p - face.outward_normal(p) * r;
                let flute = (c.x - 21.0).hypot(c.y) - 4.0;
                let out_from_axis = c.x.hypot(c.y);
                let rest = if c.z > 20.0 && out_from_axis > 16.0 { 4.0 - (out_from_axis - 16.0).hypot(c.z - 20.0) } else { (20.0 - out_from_axis).min(24.0 - c.z) };
                assert!((flute - r).abs() < 1e-5 && (rest - r).abs() < 1e-5, "r {r} at {p:?}: {flute} from the flute, {rest} from the rest");
                seen += 1;
            }
        }
        assert!(seen > 100);
    }
}

/// A bar with sloping sides whose top is narrower than the round at one of its edges takes.
#[test]
fn a_ball_wider_than_the_top_rolls_over_its_other_edge() {
    let bar = extrude(&Profile::new(Wire::polygon(&[v2(-6.0, 0.0), v2(6.0, 0.0), v2(1.5, 12.0), v2(-1.5, 12.0)])), &Frame::WORLD, 20.0, 1).unwrap();
    let e = edge_at(&bar, v3(1.5, 12.0, 10.0));
    assert_eq!(edge_is_convex(&bar, &bar.edge_uses(), e), Some(true));
    assert_eq!(propagate_tangents(&bar, &[e]).unwrap(), vec![e]);
    let r = 6.0;
    // It touches the far edge, and the side at one place.
    let (n, q, far) = (v2(12.0, 4.5) * (1.0 / 12f64.hypot(4.5)), v2(1.5, 12.0), v2(-1.5, 12.0));
    // Its centre: r inside the side, r from the far edge, the lower of the two.
    let along = v2(4.5, -12.0) * (1.0 / 12f64.hypot(4.5));
    let depth = (far - q).dot(n);
    let half = (r * r - (depth + r) * (depth + r)).sqrt();
    let foot = q + along * ((far - q).dot(along) + half);
    let c = foot - n * r;
    let (a, b) = (far - c, foot - c);
    let turn = a.cross(b).abs().atan2(a.dot(b));
    let area = ((q - far).cross(foot - far)).abs() / 2.0 - r * r * (turn - turn.sin()) / 2.0;
    let out = fillet_rolled(&bar, &[e], r, 5).unwrap();
    validate(&out).unwrap();
    assert!((volume(&bar) - volume(&out) - 20.0 * area).abs() < 1e-6, "{} and {}", volume(&bar) - volume(&out), 20.0 * area);
}
