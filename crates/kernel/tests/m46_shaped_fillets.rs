//! Fillets with a radius for either side, and with a conic section.

use coreshape::boolean::boolean;
use coreshape::*;
use std::f64::consts::PI;

const ON: BlendOptions = BlendOptions { propagate: true };

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn shape(first: f64, second: f64, rho: Option<f64>) -> FilletShape {
    FilletShape { first, second, turned: vec![], rho, curvature: None, smooth_corners: false }
}

fn near(what: &str, got: f64, want: f64) {
    // Fitted, to 1.5e-7 of the true surface.
    assert!((got - want).abs() < 2e-4, "{what}: {got} for {want}");
}

/// Builds it and holds the new faces to be tangent to the old ones they end on.
fn made(what: &str, b: &Body, edges: &[usize], s: &FilletShape) -> Body {
    let out = fillet_shaped(b, edges, s, ON, 9).unwrap_or_else(|e| panic!("{what}: {e}"));
    validate(&out).unwrap_or_else(|e| panic!("{what}: {e:?}"));
    let uses = out.edge_uses();
    let mut smooth = 0;
    for (e, edge) in out.edges.iter().enumerate() {
        let [x, y] = uses[e].as_slice() else { continue };
        if (out.faces[x.0].tag.feature == 9) == (out.faces[y.0].tag.feature == 9) {
            continue;
        }
        let worst = (0..=8).map(|k| { let p = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 8.0); out.faces[x.0].outward_normal(p).cross(out.faces[y.0].outward_normal(p)).norm() }).fold(0.0, f64::max);
        if worst < 1e-3 {
            smooth += 1;
            assert!(worst < 1e-4, "{what}: turns by {worst}");
        }
    }
    assert!(smooth >= 2, "{what}: {smooth} smooth sides");
    out
}

fn at(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).find(|&i| { let e = &b.edges[i]; e.curve.closest(p, e.t0, e.t1).1 < 1e-9 }).unwrap()
}

fn between(b: &Body, x: u32, y: u32) -> Vec<usize> {
    let uses = b.edge_uses();
    (0..b.edges.len()).filter(|e| [x, y].iter().all(|t| uses[*e].iter().any(|u| b.faces[u.0].tag.feature == *t))).collect()
}

/// What's outside a conic that starts along one leg of a triangle and ends along the other: of the triangle between its ends
/// and where its tangents meet, whose area is 1 here. By adding up.
fn outside(rho: f64) -> f64 {
    let w = rho / (1.0 - rho);
    let n = 200_000;
    let at = |t: f64| { let (a, b, c) = ((1.0 - t) * (1.0 - t), 2.0 * w * t * (1.0 - t), t * t); let d = a + b + c; (a / d, c / d) };
    // The corner is at the origin and the ends one along either axis: the area under the curve, of a triangle of half.
    (0..n).map(|k| { let (p, q) = (at(k as f64 / n as f64), at((k + 1) as f64 / n as f64)); (p.0 * q.1 - q.0 * p.1) / 2.0 }).sum::<f64>() * 2.0
}

#[test]
fn two_radii_on_flat_faces() {
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let e = [at(&b, v3(20.0, 0.0, 20.0))];
    let first = first_faces(&b, &e, &[]).unwrap()[0].1;
    let cap_first = b.faces[first].outward_normal(v3(20.0, 10.0, 20.0)).z > 0.9;
    for turned in [false, true] {
        let s = FilletShape { turned: if turned { e.to_vec() } else { vec![] }, ..shape(6.0, 3.0, None) };
        let out = made("a block", &b, &e, &s);
        // A quarter of an ellipse.
        near("a block", volume(&out), 24000.0 - 18.0 * (1.0 - PI / 4.0) * 40.0);
        let (along_cap, down) = if cap_first != turned { (6.0, 3.0) } else { (3.0, 6.0) };
        assert!(out.vertices.iter().any(|v| v.dist(v3(0.0, along_cap, 20.0)) < 1e-5) && out.vertices.iter().any(|v| v.dist(v3(0.0, 0.0, 20.0 - down)) < 1e-5));
    }
    // At 60 degrees, it reaches as far as a round of each radius does: r times the root of 3.
    let wedge = extrude(&Profile::new(Wire::polygon(&[v2(0.0, 0.0), v2(40.0, 0.0), v2(20.0, 20.0 * 3f64.sqrt())])), &Frame::WORLD, 20.0, 1).unwrap();
    let e = [at(&wedge, v3(0.0, 0.0, 10.0))];
    let round = volume(&wedge) - volume(&fillet(&wedge, &e, 1.0, 9).unwrap());
    near("a wedge", volume(&wedge) - volume(&made("a wedge", &wedge, &e, &shape(4.0, 2.0, None))), round * 8.0);
}

#[test]
fn conics_on_flat_faces() {
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let e = [at(&b, v3(20.0, 0.0, 20.0))];
    for (first, second) in [(5.0, 5.0), (6.0, 3.0)] {
        for rho in [0.2, 0.5, 0.8] {
            let out = made("a conic", &b, &e, &shape(first, second, Some(rho)));
            near(&format!("rho {rho}"), volume(&out), 24000.0 - first * second / 2.0 * outside(rho) * 40.0);
        }
    }
    // The one that's a circle.
    let rho = 2f64.sqrt() - 1.0;
    near("a circle", volume(&made("a circle", &b, &e, &shape(5.0, 5.0, Some(rho)))), volume(&fillet(&b, &e, 5.0, 9).unwrap()));
}

#[test]
fn rims_chains_and_curved_edges() {
    // All round a block's top, each pair of rounds meeting in a mitre over the upright edge left sharp.
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let rim: Vec<usize> = (0..b.edges.len()).filter(|e| b.edges[*e].eval_mid().z > 19.9).collect();
    let first = first_faces(&b, &rim, &[]).unwrap();
    // The same way all round, whichever that is, so what's left at each depth is a rectangle.
    let cap = |f: usize| b.faces[f].outward_normal(v3(20.0, 15.0, 20.0)).z > 0.9;
    let turned: Vec<usize> = first.iter().filter(|x| !cap(x.1)).map(|x| x.0).collect();
    let out = made("a rim", &b, &rim, &FilletShape { turned, ..shape(6.0, 3.0, None) });
    let n = 20000;
    let want: f64 = (0..n).map(|k| { let z = (k as f64 + 0.5) / n as f64; let i = 6.0 * (1.0 - (1.0 - z * z).sqrt()); (40.0 - 2.0 * i) * (30.0 - 2.0 * i) * 3.0 / n as f64 }).sum::<f64>() + 1200.0 * 17.0;
    assert!((volume(&out) - want).abs() < 2e-2, "{} for {want}", volume(&out));

    // A rounded slab's rim is one chain, straight and round by turns.
    let slab = extrude(&Profile::new(Wire::rounded_rect(40.0, 30.0, 8.0)), &Frame::WORLD, 20.0, 1).unwrap();
    let e = (0..slab.edges.len()).find(|e| slab.edges[*e].eval_mid().z > 19.9).unwrap();
    let out = made("a slab", &slab, &[e], &shape(4.0, 2.0, None));
    let inset = |i: f64| (40.0 - 2.0 * i) * (30.0 - 2.0 * i) - (4.0 - PI) * (8.0 - i) * (8.0 - i);
    let cap_first = slab.faces[first_faces(&slab, &[e], &[]).unwrap()[0].1].outward_normal(v3(20.0, 15.0, 20.0)).z > 0.9;
    let (wide, deep) = if cap_first { (4.0, 2.0) } else { (2.0, 4.0) };
    let want: f64 = (0..n).map(|k| { let z = (k as f64 + 0.5) / n as f64; inset(wide * (1.0 - (1.0 - z * z).sqrt())) * deep / n as f64 }).sum::<f64>() + inset(0.0) * (20.0 - deep);
    assert!((volume(&out) - want).abs() < 2e-2, "{} for {want}", volume(&out));

    // A pin on a round bar, filled in, and a bore into one, rounded off.
    let bar = cylinder(&Frame { origin: v3(-40.0, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z, z: Vec3::X }, 20.0, 80.0, 1).unwrap();
    let pin = cylinder(&Frame::WORLD, 10.0, 40.0, 2).unwrap();
    let foot = boolean(&bar, &pin, BoolOp::Union).unwrap();
    let bore = boolean(&bar, &pin, BoolOp::Subtract).unwrap();
    for rho in [None, Some(0.5)] {
        for (a, b) in [(3.0, 1.5), (2.0, 2.0)] {
            if a == b && rho.is_none() { continue }
            assert!(volume(&made("a pin's foot", &foot, &between(&foot, 1, 2)[..1], &shape(a, b, rho))) > volume(&foot) + 1.0);
            assert!(volume(&made("a bore's mouth", &bore, &between(&bore, 1, 2)[..1], &shape(a, b, rho))) < volume(&bore) - 1.0);
        }
    }
}

#[test]
fn the_same_radii_are_the_plain_fillet() {
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    assert_eq!(format!("{:?}", fillet(&b, &[0, 1], 3.0, 9).unwrap()), format!("{:?}", fillet_shaped(&b, &[0, 1], &shape(3.0, 3.0, None), ON, 9).unwrap()));
}

#[test]
fn what_it_refuses_says_why() {
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let all: Vec<usize> = (0..b.edges.len()).collect();
    let why = |edges: &[usize], s: FilletShape| fillet_shaped(&b, edges, &s, ON, 9).unwrap_err().to_string();
    assert!(why(&[0], shape(3.0, 3.0, Some(1.0))).contains("rho"));
    assert!(why(&[0], shape(3.0, 0.0, None)).contains("too small"));
    let said = why(&all, shape(3.0, 2.0, None));
    assert!(said.contains("two radii"), "{said}");
    let said = why(&[at(&b, v3(20.0, 0.0, 20.0))], shape(35.0, 35.0, Some(0.5)));
    assert!(said.contains("doesn't fit") || said.contains("runs off"), "{said}");
}

#[test]
fn a_fold_in_a_sheet() {
    let b = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let of = |slot: u32| b.faces.iter().position(|f| f.tag.slot == slot).unwrap();
    let sheet = sheet_from_faces(&b, &[of(1), of(2)]).unwrap();
    let uses = sheet.edge_uses();
    let fold: Vec<usize> = (0..sheet.edges.len()).filter(|e| uses[*e].len() == 2).collect();
    let n = 200_000;
    // How long a quarter of an ellipse is, by adding up.
    let arc = |a: f64, b: f64| (0..n).map(|k| { let t = (k as f64 + 0.5) / n as f64 * PI / 2.0; (a * a * t.sin().powi(2) + b * b * t.cos().powi(2)).sqrt() }).sum::<f64>() * PI / 2.0 / n as f64;
    for turned in [vec![], fold.clone()] {
        let out = fillet_sheet_shaped(&sheet, &fold, &FilletShape { turned: turned.clone(), ..shape(6.0, 3.0, None) }, ON, 9).unwrap();
        let area = mass_properties(&out).area;
        let want = 40.0 * (50.0 - 9.0 + arc(6.0, 3.0));
        assert!((area - want).abs() < 1e-2, "{area} for {want}");
        let along_cap = if turned.is_empty() { 6.0 } else { 3.0 };
        assert!(out.vertices.iter().any(|v| (v.z - 20.0).abs() < 1e-5 && (v.y - along_cap).abs() < 1e-5));
    }
    assert!(fillet_sheet_shaped(&sheet, &fold, &shape(4.0, 4.0, Some(0.3)), ON, 9).is_ok());
}
