//! A blend on one tooth leaves the next one alone. Its tool runs on past the ends of the edge, to clear a wall that curves away,
//! and it mustn't reach over the gap. Below the gap's floor there's no end to it but the next tooth, so that's refused.

use coreshape::boolean::{intersect, subtract};
use coreshape::{box_solid, chamfer, cylinder, fillet, mass_properties, v3, Body, Frame, Vec3};

fn at(x: f64, y: f64, z: f64) -> Frame {
    Frame::new(v3(x, y, z), v3(0.0, 0.0, 1.0), v3(1.0, 0.0, 0.0))
}

/// The edge that has its middle at `p`.
fn edge_at(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).find(|&e| (b.edges[e].eval_mid() - p).norm() < 1e-6).expect("no edge there")
}

fn gone(b: &Body, out: &Body) -> f64 {
    mass_properties(b).volume - mass_properties(out).volume
}

/// The same blend on one tooth of many, and on that one with nothing next to it.
fn same_alone(many: &Body, alone: &Body, p: Vec3, size: f64) {
    let (e, one) = (edge_at(many, p), edge_at(alone, p));
    for (kind, out, only) in [
        ("chamfer", chamfer(many, &[e], size, 2), chamfer(alone, &[one], size, 2)),
        ("fillet", fillet(many, &[e], size, 2), fillet(alone, &[one], size, 2)),
    ] {
        let (a, b) = (gone(many, &out.unwrap_or_else(|x| panic!("{kind} {size}: {x}"))), gone(alone, &only.unwrap()));
        assert!((a - b).abs() < 1e-6 * b, "{kind} {size}: {a} among others, {b} alone");
    }
}

fn refused(many: &Body, p: Vec3, size: f64) {
    let e = edge_at(many, p);
    assert!(chamfer(many, &[e], size, 2).is_err() && fillet(many, &[e], size, 2).is_err(), "{size} was built");
}

#[test]
fn a_wheels_next_tooth_is_left_alone() {
    let mut wheel = cylinder(&at(0.0, 0.0, 0.0), 30.0, 8.0, 1).unwrap();
    for k in 0..12 {
        let a = (k as f64 + 0.5) * std::f64::consts::TAU / 12.0;
        wheel = subtract(&wheel, &cylinder(&at(29.0 * a.cos(), 29.0 * a.sin(), -1.0), 3.0, 10.0, 10 + k).unwrap()).unwrap();
    }
    let alone = intersect(&wheel, &box_solid(&at(0.0, -8.0, -1.0), 40.0, 16.0, 10.0, 40).unwrap()).unwrap();
    for size in [1.0, 2.0, 3.0, 3.8] {
        same_alone(&wheel, &alone, v3(30.0, 0.0, 0.0), size);
    }
    refused(&wheel, v3(30.0, 0.0, 0.0), 5.0);
}

#[test]
fn a_racks_next_tooth_is_left_alone() {
    let mut rack = box_solid(&at(-30.0, 0.0, 0.0), 60.0, 20.0, 8.0, 1).unwrap();
    for k in 0..5 {
        rack = subtract(&rack, &cylinder(&at(-20.0 + 10.0 * k as f64, 19.0, -1.0), 2.0, 10.0, 10 + k).unwrap()).unwrap();
    }
    let alone = intersect(&rack, &box_solid(&at(-10.0, -1.0, -1.0), 10.0, 30.0, 10.0, 40).unwrap()).unwrap();
    for size in [1.0, 2.0, 2.8] {
        same_alone(&rack, &alone, v3(-5.0, 20.0, 0.0), size);
    }
    refused(&rack, v3(-5.0, 20.0, 0.0), 4.0);
}
