//! Chamfers with two distances, one along the face on either side of the edge.

use coreshape::boolean::boolean;
use coreshape::*;
use std::f64::consts::PI;

const ON: BlendOptions = BlendOptions { propagate: true };

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn near(what: &str, got: f64, want: f64) {
    assert!((got - want).abs() < 1e-7 * want.abs().max(1.0), "{what}: {got} for {want}");
}

fn two(first: f64, second: f64) -> TwoDistances {
    TwoDistances { first, second, turned: Vec::new() }
}

/// The edges on every one of the faces with these slots of feature 1.
fn on(b: &Body, slots: &[u32]) -> Vec<usize> {
    let uses = b.edge_uses();
    (0..b.edges.len()).filter(|e| slots.iter().all(|s| uses[*e].iter().any(|u| b.faces[u.0].tag == FaceTag { feature: 1, slot: *s }))).collect()
}

fn made(what: &str, b: &Body, edges: &[usize], by: &TwoDistances) -> Body {
    let out = chamfer_two(b, edges, by, ON, 9).unwrap_or_else(|e| panic!("{what}: {e}"));
    validate(&out).unwrap_or_else(|e| panic!("{what}: {e:?}"));
    out
}

fn refused(b: &Body, edges: &[usize], by: &TwoDistances) -> String {
    match chamfer_two(b, edges, by, ON, 9) {
        Ok(_) => panic!("{by:?} was built"),
        Err(e) => e.to_string(),
    }
}

/// What's left of a layer `deep` high whose outline goes in by `wide` at its top: area(i) is the outline's area inside a rim
/// of width i. That's at most quadratic in i, so Simpson's rule is exact.
fn layer(area: impl Fn(f64) -> f64, wide: f64, deep: f64) -> f64 {
    deep / 6.0 * (area(0.0) + 4.0 * area(wide / 2.0) + area(wide))
}

fn block() -> Body {
    extrude(&Profile::new(Wire::rect(0.0, 0.0, 40.0, 30.0)), &Frame::WORLD, 20.0, 1).unwrap()
}

#[test]
fn one_edge_keeps_each_distance_on_its_own_face() {
    let b = block();
    let edge = on(&b, &[1, 2]);
    assert_eq!(edge.len(), 1);
    for (first, second, turned) in [(5.0, 3.0, false), (3.0, 5.0, false), (5.0, 3.0, true)] {
        let by = TwoDistances { first, second, turned: if turned { edge.clone() } else { vec![] } };
        let out = made("one edge", &b, &edge, &by);
        near("one edge", volume(&out), 24000.0 - first * second / 2.0 * 40.0);
        // The cap's name comes before the wall's, so the first distance is along the cap.
        let (along_cap, down_wall) = if turned { (second, first) } else { (first, second) };
        let new = out.faces.iter().position(|f| f.tag.feature == 9).unwrap();
        let bounds: Vec<Vec3> = out.faces[new].loops[0].iter().map(|c| out.start_vertex(*c)).map(|v| out.vertices[v]).collect();
        assert_eq!(bounds.len(), 4);
        for p in bounds {
            let (up, side) = (20.0 - p.z, p.y);
            assert!((up.abs() < 1e-9 && (side - along_cap).abs() < 1e-9) || ((up - down_wall).abs() < 1e-9 && side.abs() < 1e-9), "{p:?}");
        }
    }
}

#[test]
fn rims_go_the_same_way_all_round() {
    let b = block();
    let out = made("a block's rim", &b, &on(&b, &[1]), &two(4.0, 2.0));
    near("a block's rim", volume(&out), 40.0 * 30.0 * 18.0 + layer(|i| (40.0 - 2.0 * i) * (30.0 - 2.0 * i), 4.0, 2.0));

    // One edge of a rim with round corners brings all of it, with either side of the chain the same all along.
    let round = extrude(&Profile::new(Wire::rounded_rect(40.0, 30.0, 6.0)), &Frame::WORLD, 20.0, 1).unwrap();
    let area = |i: f64| (40.0 - 2.0 * i) * (30.0 - 2.0 * i) - (4.0 - PI) * (6.0 - i) * (6.0 - i);
    let rim = on(&round, &[1]);
    assert_eq!(rim.len(), 8);
    for &e in &rim {
        near("a rounded rim", volume(&made("a rounded rim", &round, &[e], &two(4.0, 2.0))), area(0.0) * 18.0 + layer(area, 4.0, 2.0));
        let turned = TwoDistances { first: 4.0, second: 2.0, turned: vec![e] };
        near("a rounded rim turned", volume(&made("a rounded rim turned", &round, &rim, &turned)), area(0.0) * 16.0 + layer(area, 2.0, 4.0));
    }
    let backwards: Vec<usize> = rim.iter().rev().copied().collect();
    assert_eq!(first_faces(&round, &rim, &[]).unwrap(), first_faces(&round, &backwards, &[]).unwrap());
    assert_eq!(first_faces(&round, &rim, &[]).unwrap(), first_faces(&round, &rim[3..4], &[]).unwrap());

    // An L, whose inside corner the two meet at in a mitre.
    let points = [v2(0.0, 0.0), v2(40.0, 0.0), v2(40.0, 15.0), v2(18.0, 15.0), v2(18.0, 30.0), v2(0.0, 30.0)];
    let l = extrude(&Profile::new(Wire::polygon(&points)), &Frame::WORLD, 20.0, 1).unwrap();
    let area = |i: f64| 870.0 - 140.0 * i + 4.0 * i * i;
    near("an L", volume(&made("an L", &l, &on(&l, &[1]), &two(4.0, 2.0))), 870.0 * 18.0 + layer(area, 4.0, 2.0));
}

#[test]
fn round_rims() {
    let disc = cylinder(&Frame::WORLD, 10.0, 20.0, 1).unwrap();
    let area = |i: f64| PI * (10.0 - i) * (10.0 - i);
    let uses = disc.edge_uses();
    let top: Vec<usize> = (0..disc.edges.len()).filter(|e| disc.edges[*e].eval_mid().z > 19.9 && uses[*e].iter().any(|u| matches!(disc.faces[u.0].surface, Surface::Plane(_)))).collect();
    let first = first_faces(&disc, &top, &[]).unwrap();
    let cap_first = matches!(disc.faces[first[0].1].surface, Surface::Plane(_));
    let (wide, deep) = if cap_first { (3.0, 1.0) } else { (1.0, 3.0) };
    near("a disc", volume(&made("a disc", &disc, &top, &two(3.0, 1.0))), PI * 100.0 * (20.0 - deep) + layer(area, wide, deep));

    // A hole's mouth: the plate is feature 1 and the hole feature 2, so the first distance is on the plate.
    let drill = cylinder(&Frame { origin: v3(20.0, 15.0, -5.0), ..Frame::WORLD }, 5.0, 40.0, 2).unwrap();
    let plate = boolean(&block(), &drill, BoolOp::Subtract).unwrap();
    let uses = plate.edge_uses();
    let mouth: Vec<usize> = (0..plate.edges.len()).filter(|e| plate.edges[*e].eval_mid().z > 19.9 && uses[*e].iter().any(|u| plate.faces[u.0].tag.feature == 2)).collect();
    let cone = |wide: f64, deep: f64| layer(|i| PI * (5.0 + i) * (5.0 + i), wide, deep) - PI * 25.0 * deep;
    near("a hole's mouth", volume(&made("a hole's mouth", &plate, &mouth, &two(3.0, 1.0))), volume(&plate) - cone(3.0, 1.0));
    near("turned", volume(&made("turned", &plate, &mouth, &TwoDistances { first: 3.0, second: 1.0, turned: vec![mouth[0]] })), volume(&plate) - cone(1.0, 3.0));
}

/// Inside edges are filled in, each distance on its own face there too.
#[test]
fn inside_edges() {
    let pin = cylinder(&Frame { origin: v3(20.0, 15.0, 20.0), ..Frame::WORLD }, 5.0, 10.0, 2).unwrap();
    let part = boolean(&block(), &pin, BoolOp::Union).unwrap();
    let uses = part.edge_uses();
    let foot: Vec<usize> = (0..part.edges.len()).filter(|e| uses[*e].iter().any(|u| part.faces[u.0].tag.feature == 2) && uses[*e].iter().any(|u| part.faces[u.0].tag.feature == 1)).collect();
    let cone = layer(|i| PI * (5.0 + i) * (5.0 + i), 4.0, 2.0) - PI * 25.0 * 2.0;
    near("a pin's foot", volume(&made("a pin's foot", &part, &foot, &two(4.0, 2.0))), volume(&part) + cone);
}

/// Straight edges that meet at a corner of a block, whichever way round each goes: what's left is what's on the inner side of
/// each chamfer's plane, summed over columns.
#[test]
fn block_corners_with_each_edge_either_way_round() {
    let b = block();
    // The three edges at the corner (0, 0, 20), with the axes of the faces' own directions: the way each distance goes.
    let three = [on(&b, &[1, 2])[0], on(&b, &[1, 5])[0], on(&b, &[2, 5])[0]];
    let (first, second) = (5.0, 3.0);
    // First on the cap goes in along y or x; for the upright edge, side 2 (y = 0) comes first, so along x.
    let plane = |k: usize, turned: bool, x: f64, y: f64, z: f64| -> f64 {
        let (p, q) = if turned { (second, first) } else { (first, second) };
        let down = 20.0 - z;
        match k {
            0 => y / p + down / q - 1.0,
            1 => x / p + down / q - 1.0,
            _ => x / p + y / q - 1.0,
        }
    };
    for picked in [vec![0, 1], vec![0, 2], vec![1, 2], vec![0, 1, 2]] {
        for ways in 0..1usize << picked.len() {
            let turn = |i: usize| ways >> i & 1 == 1;
            let edges: Vec<usize> = picked.iter().map(|k| three[*k]).collect();
            let turned: Vec<usize> = (0..picked.len()).filter(|i| turn(*i)).map(|i| edges[i]).collect();
            let what = format!("{picked:?} {ways:b}");
            let out = made(&what, &b, &edges, &TwoDistances { first, second, turned });
            assert_eq!(out.faces.len(), 6 + picked.len(), "{what}");
            // Each corner of the result is inside all of them, and each chamfer's own corners are on its plane.
            for p in &out.vertices {
                for (i, k) in picked.iter().enumerate() {
                    assert!(plane(*k, turn(i), p.x, p.y, p.z) > -1e-9, "{what}: {p:?}");
                }
            }
            for f in out.faces.iter().filter(|f| f.tag.feature == 9) {
                let on_one = (0..picked.len()).any(|i| f.loops[0].iter().all(|c| { let p = out.vertices[out.start_vertex(*c)]; plane(picked[i], turn(i), p.x, p.y, p.z).abs() < 1e-9 }));
                assert!(on_one, "{what}");
            }
            // The columns' tops, to where each plane cuts them, over 0.02 mm squares.
            let n = 2000;
            let mut sum = 0.0;
            for i in 0..n {
                for j in 0..n * 3 / 4 {
                    let (x, y) = ((i as f64 + 0.5) * 40.0 / n as f64, (j as f64 + 0.5) * 40.0 / n as f64);
                    let mut top: f64 = 20.0;
                    for (i, k) in picked.iter().enumerate() {
                        let (at_top, slope) = (plane(*k, turn(i), x, y, 20.0), plane(*k, turn(i), x, y, 19.0) - plane(*k, turn(i), x, y, 20.0));
                        if at_top < 0.0 {
                            top = if slope > 0.0 { top.min(20.0 + at_top / slope) } else { 0.0 };
                        }
                    }
                    sum += top.max(0.0);
                }
            }
            sum *= (40.0 / n as f64).powi(2);
            assert!((volume(&out) - sum).abs() < 2.0, "{what}: {} for {sum}", volume(&out));
        }
    }
}

/// Where a bore goes in through a round bar's side, the edge is no circle and the surface is a fitted one. Its sides are each
/// at their distance from the edge.
#[test]
fn a_fitted_edge_keeps_each_distance_on_its_own_face() {
    let bar = cylinder(&Frame::WORLD, 20.0, 60.0, 1).unwrap();
    let across = Frame { origin: v3(0.0, 0.0, 30.0), x: v3(0.0, 1.0, 0.0), y: v3(0.0, 0.0, 1.0), z: v3(1.0, 0.0, 0.0) };
    let part = boolean(&bar, &cylinder(&across, 6.0, 40.0, 2).unwrap(), BoolOp::Subtract).unwrap();
    let uses = part.edge_uses();
    let mouth: Vec<usize> = (0..part.edges.len()).filter(|e| uses[*e].iter().any(|u| part.faces[u.0].tag.feature == 2) && uses[*e].iter().any(|u| part.faces[u.0].tag.feature == 1)).collect();
    assert!(!mouth.is_empty());
    for turned in [vec![], vec![mouth[0]]] {
        let by = TwoDistances { first: 2.5, second: 1.0, turned: turned.clone() };
        let out = made("a bore's mouth", &part, &mouth[..1], &by);
        let uses = out.edge_uses();
        let mut seen = [0, 0];
        for (e, edge) in out.edges.iter().enumerate() {
            let of = |feature: u32| uses[e].iter().any(|u| out.faces[u.0].tag.feature == feature);
            for (k, face) in [1, 2].into_iter().enumerate() {
                if of(9) && of(face) {
                    seen[k] += 1;
                    let want = if (k == 0) == turned.is_empty() { 2.5 } else { 1.0 };
                    for i in 0..=8 {
                        let p = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * i as f64 / 8.0);
                        let d = mouth.iter().map(|m| part.edges[*m].curve.closest(p, part.edges[*m].t0, part.edges[*m].t1).1).fold(f64::MAX, f64::min);
                        assert!((d - want).abs() < 1e-5, "on feature {face}: {d} for {want}");
                    }
                }
            }
        }
        assert!(seen[0] > 0 && seen[1] > 0);
    }
}

#[test]
fn equal_distances_are_the_plain_chamfer() {
    let b = block();
    let rim = on(&b, &[1]);
    let (x, y) = (chamfer(&b, &rim, 2.0, 9).unwrap(), made("equal", &b, &rim, &two(2.0, 2.0)));
    assert_eq!(format!("{x:?}"), format!("{y:?}"));
}

/// Both faces have one name here, so it goes by which runs further up.
#[test]
fn faces_of_one_name_go_by_where_they_run() {
    let mut b = block();
    let edge = on(&b, &[1, 2]);
    for f in &mut b.faces {
        f.tag = FaceTag { feature: 1, slot: 7 };
    }
    let firsts = first_faces(&b, &edge, &[]).unwrap();
    // The cap runs level from this edge and the wall down.
    assert!(b.faces[firsts[0].1].outward_normal(b.edges[edge[0]].eval_mid()).z > 0.9);
}

#[test]
fn what_it_refuses_says_why() {
    let b = block();
    let edge = on(&b, &[1, 2]);
    let why = refused(&b, &edge, &two(3.0, 25.0));
    assert!(why.contains("25") && why.contains("isn't that wide"), "{why}");
    let other = on(&b, &[0, 4]);
    let why = refused(&b, &edge, &TwoDistances { first: 3.0, second: 2.0, turned: other });
    assert!(why.contains("the other way round"), "{why}");
    assert!(refused(&b, &edge, &two(3.0, 0.0)).contains("too small"));
}

/// A step's inside edge and the upright one of the block on it meet at one corner. The inside one goes first, and the other
/// runs on to it, as it does one after the other, in whatever order they're picked.
#[test]
fn an_inside_edge_meets_an_outside_one() {
    let step = box_solid(&Frame { origin: v3(0.0, 0.0, 20.0), ..Frame::WORLD }, 15.0, 30.0, 10.0, 2).unwrap();
    let part = boolean(&block(), &step, BoolOp::Union).unwrap();
    let at = |b: &Body, p: Vec3| (0..b.edges.len()).find(|e| b.edges[*e].curve.closest(p, b.edges[*e].t0, b.edges[*e].t1).1 < 1e-9).unwrap();
    let (inside, upright) = (v3(15.0, 15.0, 20.0), v3(15.0, 0.0, 28.0));
    let by = two(3.0, 2.0);
    let first = made("inside", &part, &[at(&part, inside)], &by);
    let both = made("one after the other", &first, &[at(&first, upright)], &by);
    let volume = |b: &Body| mass_properties(b).volume;
    assert!((volume(&first) - volume(&part) - 0.5 * 3.0 * 2.0 * 30.0).abs() < 1e-8);
    assert!(volume(&both) < volume(&first) - 0.5 * 3.0 * 2.0 * 7.0);
    for edges in [[inside, upright], [upright, inside]] {
        let once = made("at once", &part, &edges.map(|p| at(&part, p)), &by);
        assert_eq!(once.faces.len(), both.faces.len());
        assert!((volume(&once) - volume(&both)).abs() < 1e-9);
    }
}

/// Half an ellipse, extruded: the curved rim is fitted, and it meets the straight one at two corners.
#[test]
fn a_fitted_rim_meets_a_straight_one() {
    let arc = spline::Spline::ellipse_arc(Vec3::ZERO, Vec3::X, Vec3::Y, 20.0, 12.0, 0.0, PI).unwrap();
    let outline = PathBuilder::new(v2(20.0, 0.0)).spline_to(arc).close();
    let part = extrude(&Profile::new(outline), &Frame::WORLD, 15.0, 1).unwrap();
    let rim = on(&part, &[1]);
    let out = made("half an ellipse", &part, &rim, &two(2.0, 1.0));
    // On the walls the new faces end 1 down, and on the cap they stay 2 from the old rim.
    let uses = out.edge_uses();
    let mut seen = 0;
    for (e, edge) in out.edges.iter().enumerate() {
        if uses[e].iter().filter(|u| out.faces[u.0].tag.feature == 9).count() != 1 {
            continue;
        }
        seen += 1;
        let p = edge.eval_mid();
        let on_cap = uses[e].iter().any(|u| out.faces[u.0].tag == FaceTag { feature: 1, slot: 1 });
        if on_cap {
            let d = rim.iter().map(|m| part.edges[*m].curve.closest(p, part.edges[*m].t0, part.edges[*m].t1).1).fold(f64::MAX, f64::min);
            assert!((p.z - 15.0).abs() < 1e-6 && (d - 2.0).abs() < 1e-5, "{p:?}: {d}");
        } else {
            assert!((p.z - 14.0).abs() < 1e-5, "{p:?}");
        }
    }
    assert!(seen >= 4, "{seen}");
    // One the other way round, they'd have different distances on the cap they share.
    let straight = rim.iter().copied().find(|e| matches!(part.edges[*e].curve, Curve::Line { .. })).unwrap();
    let why = refused(&part, &rim, &TwoDistances { first: 2.0, second: 1.0, turned: vec![straight] });
    assert!(why.contains("different distances on the face they share"), "{why}");
}

/// A folded sheet, on both of its sides' ways round: the same as on a solid.
#[test]
fn a_fold_in_a_sheet() {
    let b = block();
    let of = |slot: u32| b.faces.iter().position(|f| f.tag.slot == slot).unwrap();
    for turn_over in [false, true] {
        let mut sheet = sheet_from_faces(&b, &[of(1), of(2)]).unwrap();
        if turn_over {
            sheet = turned_over(&sheet);
        }
        let fold = on(&sheet, &[1, 2]);
        for turned in [vec![], fold.clone()] {
            let by = TwoDistances { first: 5.0, second: 3.0, turned: turned.clone() };
            let out = chamfer_sheet_two(&sheet, &fold, &by, ON, 9).unwrap();
            let area = |slot: u32| out.faces.iter().enumerate().filter(|(_, f)| f.tag == FaceTag { feature: 1, slot }).map(|(_, f)| { let b: Vec<Vec3> = f.loops[0].iter().map(|c| out.vertices[out.start_vertex(*c)]).collect(); (0..b.len()).fold(Vec3::ZERO, |s, i| s + b[i].cross(b[(i + 1) % b.len()])).norm() / 2.0 }).sum::<f64>();
            let (cap, wall) = if turned.is_empty() { (5.0, 3.0) } else { (3.0, 5.0) };
            near("the cap's", area(1), 40.0 * (30.0 - cap));
            near("the wall's", area(2), 40.0 * (20.0 - wall));
        }
    }
}
