//! Fillets on part of a chain of edges.

use coreshape::boolean::boolean;
use coreshape::*;
use std::f64::consts::PI;

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn part(from: Place, to: Place) -> Part {
    Part { from, to, start: None }
}

fn near(what: &str, got: f64, want: f64) {
    assert!((got - want).abs() < 1e-7 * want.abs().max(1.0), "{what}: {got} for {want}");
}

fn made(what: &str, b: &Body, edges: &[usize], r: f64, p: &Part) -> Body {
    let out = fillet_part(b, edges, r, p, 9).unwrap_or_else(|e| panic!("{what}: {e}"));
    validate(&out).unwrap_or_else(|e| panic!("{what}: {e:?}"));
    out
}

fn corner(r: f64) -> f64 {
    r * r * (1.0 - PI / 4.0)
}

fn at(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).find(|&i| { let e = &b.edges[i]; e.curve.closest(p, e.t0, e.t1).1 < 1e-9 }).unwrap()
}

fn block() -> Body {
    box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap()
}

#[test]
fn on_a_straight_edge() {
    let b = block();
    let e = [at(&b, v3(20.0, 0.0, 20.0))];
    for (from, to, long) in [
        (Place::Share(0.25), Place::Share(0.75), 20.0),
        (Place::Share(0.0), Place::Share(0.5), 20.0),
        (Place::FromStart(5.0), Place::FromEnd(10.0), 25.0),
        (Place::FromStart(5.0), Place::FromStart(8.0), 3.0),
        (Place::Share(0.0), Place::Share(1.0), 40.0),
    ] {
        near("a straight edge", volume(&made("a straight edge", &b, &e, 4.0, &part(from, to))), 24000.0 - corner(4.0) * long);
    }
    let ends_at = |b: &Body, x: f64| b.vertices.iter().any(|v| (v.x - x).abs() < 1e-9);
    // From the low end, or from the end nearest a point.
    let out = made("which end", &b, &e, 4.0, &part(Place::Share(0.0), Place::FromStart(10.0)));
    assert!(ends_at(&out, 10.0));
    let out = made("which end", &b, &e, 4.0, &Part { start: Some(v3(40.0, 0.0, 20.0)), ..part(Place::Share(0.0), Place::FromStart(10.0)) });
    assert!(ends_at(&out, 30.0));
    // An inside edge is filled in.
    let step = boolean(&b, &box_solid(&Frame { origin: v3(0.0, 0.0, 20.0), ..Frame::WORLD }, 40.0, 10.0, 15.0, 2).unwrap(), BoolOp::Union).unwrap();
    let foot = [at(&step, v3(20.0, 10.0, 20.0))];
    near("an inside edge", volume(&made("an inside edge", &step, &foot, 4.0, &part(Place::Share(0.25), Place::Share(0.75)))), 30000.0 + corner(4.0) * 20.0);
}

/// What a round of radius r takes off a rim of radius big, for each radian of it.
fn round_corner(big: f64, r: f64) -> f64 {
    // The square of side r inside the rim, less the quarter disc in it, each by the distance of its middle from the axis.
    r * r * (big - r / 2.0) - PI * r * r / 4.0 * (big - r + 4.0 * r / (3.0 * PI))
}

#[test]
fn on_round_edges_and_chains() {
    let disc = cylinder(&Frame::WORLD, 10.0, 20.0, 1).unwrap();
    let rim = [at(&disc, v3(0.0, 10.0, 20.0))];
    // Wherever it starts, over the places where the rim's halves meet or not.
    for start in [None, Some(v3(0.0, 10.0, 20.0)), Some(v3(10.0, 0.0, 20.0)), Some(v3(7.0, 7.0, 20.0))] {
        for (from, to) in [(0.0, 0.25), (0.1, 0.9), (0.3, 0.8)] {
            let p = Part { from: Place::Share(from), to: Place::Share(to), start };
            near("a disc", volume(&made("a disc", &disc, &rim, 2.0, &p)), PI * 2000.0 - round_corner(10.0, 2.0) * 2.0 * PI * (to - from));
        }
    }
    // Along two straight sides and the round between them.
    let slab = extrude(&Profile::new(Wire::rounded_rect(40.0, 30.0, 6.0)), &Frame::WORLD, 20.0, 1).unwrap();
    let whole = volume(&slab);
    let total = 2.0 * (28.0 + 18.0) + 12.0 * PI;
    let e = (0..slab.edges.len()).find(|e| { let p = slab.edges[*e].eval_mid(); p.z > 19.9 }).unwrap();
    let full = whole - volume(&fillet(&slab, &[e], 2.0, 9).unwrap());
    let (a, z) = (Place::Share(0.0), Place::Share(1.0));
    near("all of it", whole - volume(&made("all of it", &slab, &[e], 2.0, &part(a, z))), full);
    // The parts either side of any place make up the whole.
    for cut in [0.1, 0.37, 0.5, 0.81] {
        let m = Place::Share(cut);
        let parts: f64 = [part(a, m), part(m, z)].iter().map(|p| whole - volume(&made("a rounded slab", &slab, &[e], 2.0, p))).sum();
        near("both parts", parts, full);
    }
    // In millimetres, along a side and on round the corner: the lowest place is halfway along no edge, so by the volume alone.
    let third = whole - volume(&made("a third", &slab, &[e], 2.0, &part(a, Place::FromStart(total / 3.0))));
    near("in millimetres", third, whole - volume(&made("a third", &slab, &[e], 2.0, &part(a, Place::Share(1.0 / 3.0)))));
    let disc = cylinder(&Frame::WORLD, 10.0, 20.0, 1).unwrap();
    let rim = [at(&disc, v3(0.0, 10.0, 20.0))];
    near("a disc in millimetres", volume(&made("a disc", &disc, &rim, 2.0, &part(Place::FromStart(0.0), Place::FromStart(5.0 * PI)))), PI * 2000.0 - round_corner(10.0, 2.0) * PI / 2.0);
}

#[test]
fn what_it_refuses_says_why() {
    let b = block();
    let e = [at(&b, v3(20.0, 0.0, 20.0))];
    let why = |b: &Body, e: &[usize], r: f64, p: Part| fillet_part(b, e, r, &p, 9).unwrap_err().to_string();
    assert!(why(&b, &e, 4.0, part(Place::FromStart(5.0), Place::FromStart(45.0))).contains("past its ends"));
    assert!(why(&b, &e, 4.0, part(Place::Share(0.7), Place::Share(0.3))).contains("nothing between"));
    let bar = cylinder(&Frame::WORLD, 20.0, 60.0, 1).unwrap();
    let across = Frame { origin: v3(0.0, 0.0, 30.0), x: Vec3::Y, y: Vec3::Z, z: Vec3::X };
    let bored = boolean(&bar, &cylinder(&across, 6.0, 40.0, 2).unwrap(), BoolOp::Subtract).unwrap();
    let uses = bored.edge_uses();
    let mouth = (0..bored.edges.len()).find(|e| [1, 2].iter().all(|t| uses[*e].iter().any(|u| bored.faces[u.0].tag.feature == *t))).unwrap();
    assert!(why(&bored, &[mouth], 1.0, part(Place::Share(0.2), Place::Share(0.6))).contains("neither straight nor round"));
}
