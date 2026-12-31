//! An upright edge of a block on a plate rounded together with the foot of only one of the sides beside it, where the upright's
//! round can't run on round the foot's end. The foot's round then runs on round the upright's end, and comes to nothing where
//! the other side's foot, which stays sharp, begins.

use coreshape::boolean::{subtract, union};
use coreshape::profile::{PathBuilder, Profile};
use coreshape::*;

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

const CUT: [Vec3; 2] = [v3(12.0, -10.0, 0.0), v3(15.0, -7.0, 0.0)];

/// The edge between the cut corner and one of the sides next to it, and the cut corner's foot.
fn edges(b: &Body) -> Vec<usize> {
    let at = |p: Vec3, q: Vec3| p.dist(q) < 1e-6;
    let is = |e: &Edge| {
        let (p, q) = (e.curve.eval(e.t0), e.curve.eval(e.t1));
        let up = |p: Vec3, q: Vec3| at(p, CUT[1]) && at(q, CUT[1] + Vec3::Z * 25.0);
        up(p, q) || up(q, p) || (at(p, CUT[0]) && at(q, CUT[1])) || (at(q, CUT[0]) && at(p, CUT[1]))
    };
    let out: Vec<usize> = (0..b.edges.len()).filter(|&i| is(&b.edges[i])).collect();
    assert_eq!(out.len(), 2);
    out
}

/// Cut out of a box round it, the same corner is an inside corner with the third edge sticking out, whose round fades out in the
/// same way. What's put on the one has to be what's taken off the other.
#[test]
fn the_same_as_its_mould() {
    let plate = box_solid(&Frame::new(v3(-40.0, -30.0, -8.0), Vec3::Z, Vec3::X), 80.0, 60.0, 8.0, 1).unwrap();
    let outline = PathBuilder::new(v2(-15.0, -10.0)).line_to(v2(12.0, -10.0)).line_to(v2(15.0, -7.0)).line_to(v2(15.0, 10.0)).line_to(v2(-15.0, 10.0)).close();
    let block = extrude(&Profile::new(outline), &Frame::WORLD, 25.0, 2).unwrap();
    let whole = union(&plate, &block).unwrap();
    // Open at the top, so that the block's own top isn't a face of the mould.
    let round = box_solid(&Frame::new(v3(-40.0, -30.0, -20.0), Vec3::Z, Vec3::X), 80.0, 60.0, 45.0, 3).unwrap();
    let mould = subtract(&round, &whole).unwrap();
    for r in [1.5, 2.0, 3.0] {
        let out = fillet(&whole, &edges(&whole), r, 9).unwrap();
        validate(&out).unwrap();
        // The foot that wasn't picked is there still, but for what the upright's round takes: r tan(22.5°).
        let foot: f64 = out.edges.iter().map(|e| (e.curve.eval(e.t0), e.curve.eval(e.t1))).filter(|(p, q)| [p, q].iter().all(|p| (p.x - 15.0).abs() < 1e-6 && p.z.abs() < 1e-6)).map(|(p, q)| p.dist(q)).sum();
        assert!((foot - (17.0 - r * (std::f64::consts::PI / 8.0).tan())).abs() < 1e-5, "r {r}: {foot} left");
        let other = fillet(&mould, &edges(&mould), r, 9).unwrap();
        let (more, less) = (volume(&out) - volume(&whole), volume(&other) - volume(&mould));
        assert!((more + less).abs() < 1e-6, "r {r}: {more} against {less}");
    }
}
