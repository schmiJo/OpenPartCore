//! Fillets that run smoothly round an earlier fillet of a smaller radius, which a ball their size doesn't fit into.

use coreshape::*;

fn edge_at(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).find(|&e| b.edges[e].curve.closest(p, b.edges[e].t0, b.edges[e].t1).1 < 1e-6).unwrap()
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

/// A bar 40 long and 20 high whose front leans, with its top edge there at y = 0, and this inside angle at that edge. Also
/// where the edge up its end is halfway.
fn bar(degrees: f64) -> (Body, Vec3) {
    let foot = v2(20.0 / degrees.to_radians().tan(), 0.0);
    let outline = Profile::new(Wire::polygon(&[foot, v2(40.0, 0.0), v2(40.0, 20.0), v2(0.0, 20.0)]));
    let along = Frame { origin: v3(0.0, 0.0, 0.0), x: v3(0.0, 1.0, 0.0), y: v3(0.0, 0.0, 1.0), z: v3(1.0, 0.0, 0.0) };
    (extrude(&outline, &along, 40.0, 1).unwrap(), v3(40.0, foot.x / 2.0, 10.0))
}

const TOP: Vec3 = Vec3 { x: 20.0, y: 0.0, z: 20.0 };
const END: Vec3 = Vec3 { x: 40.0, y: 20.0, z: 20.0 };

#[test]
fn a_wider_round_after_a_smaller_one_at_a_slanted_corner() {
    for degrees in [60.0, 80.0, 100.0, 135.0] {
        let (plain, up) = bar(degrees);
        for (small, wide) in [(0.8, 1.0), (2.0, 3.0)] {
            let first = fillet(&plain, &[edge_at(&plain, END)], small, 2).unwrap();
            let done = fillet(&first, &[edge_at(&first, TOP)], wide, 3).unwrap();
            validate(&done).unwrap();
            // What it'd be with the wide one first.
            let wide_first = fillet(&plain, &[edge_at(&plain, TOP), edge_at(&plain, up)], wide, 3).unwrap();
            let end = edge_at(&wide_first, END);
            let other = fillet(&wide_first, &[end], small, 2).unwrap();
            assert!((volume(&done) - volume(&other)).abs() < 1e-3, "{degrees} {small} {wide}: {} for {}", volume(&done), volume(&other));
            // Each round is its own feature's, and has its own radius.
            for f in &done.faces {
                if let Surface::Cylinder { radius, .. } = &f.surface {
                    let own = if f.tag.feature == 2 { small } else { wide };
                    assert!((radius - own).abs() < 1e-9 && f.tag.feature != 1, "{degrees}: {radius} on {:?}", f.tag);
                }
            }
            assert!([2, 3].iter().all(|n| done.faces.iter().any(|f| f.tag.feature == *n)), "{degrees}");
        }
    }
}

#[test]
fn the_same_where_it_all_goes_in() {
    // A trench of the bar's shape in a block, seen from below, so that every edge of the bar is one that goes in.
    let (plain, _) = bar(120.0);
    let around = box_solid(&Frame { origin: v3(-10.0, -30.0, 5.0), ..Frame::WORLD }, 70.0, 90.0, 30.0, 5).unwrap();
    let hollow = coreshape::boolean::subtract(&around, &plain).unwrap();
    let first = fillet(&hollow, &[edge_at(&hollow, END)], 0.8, 2).unwrap();
    let done = fillet(&first, &[edge_at(&first, TOP)], 1.5, 3).unwrap();
    validate(&done).unwrap();
    let added = volume(&done) - volume(&first);
    // Along the top edge a round of radius r at an inside angle a fills r² (cot(a/2) - (π - a)/2) for each length. It goes on
    // up both ends, so it's at least the top edge's own share.
    let a = 120f64.to_radians();
    let each = 1.5 * 1.5 * (1.0 / (a / 2.0).tan() - (std::f64::consts::PI - a) / 2.0);
    assert!(added > 38.0 * each, "{added} for {each} each");
}

/// A groove cuts the top of a block in two, and both halves have one name. The round at the end of one half is that half's only.
#[test]
fn beside_a_groove_that_cuts_the_top_in_two() {
    let outline = [v2(-30.0, 0.0), v2(30.0, 0.0), v2(30.0, 50.0), v2(25.0, 50.0), v2(2.0, 27.0), v2(2.0, 22.0), v2(-2.0, 22.0), v2(-2.0, 27.0), v2(-25.0, 50.0), v2(-30.0, 50.0)];
    let along = Frame { origin: v3(0.0, 0.0, 0.0), x: v3(0.0, 1.0, 0.0), y: v3(0.0, 0.0, 1.0), z: v3(1.0, 0.0, 0.0) };
    let mut block = extrude(&Profile::new(Wire::polygon(&outline)), &along, 80.0, 1).unwrap();
    let tops: Vec<usize> = (0..block.faces.len()).filter(|&f| block.faces[f].outward_normal(v3(40.0, 27.5, 50.0)).z > 0.999).collect();
    let name = block.faces[tops[0]].tag;
    for f in tops {
        block.faces[f].tag = name;
    }
    let (near, far) = (v3(80.0, -27.5, 50.0), v3(80.0, 27.5, 50.0));
    let first = fillet(&block, &[edge_at(&block, near)], 0.8, 2).unwrap();
    let done = fillet(&first, &[edge_at(&first, v3(40.0, -25.0, 50.0))], 1.0, 3).unwrap();
    validate(&done).unwrap();
    // The other half's end is as sharp as it was.
    edge_at(&done, far);
    let taken = volume(&first) - volume(&done);
    assert!((taken - 8.696).abs() < 0.01, "{taken}");
}
