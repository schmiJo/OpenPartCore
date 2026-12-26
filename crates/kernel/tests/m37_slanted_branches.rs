//! Fillets where a pipe leaves another at a slant. In the sharp angle between the two the ball's centre hardly moves while
//! its sides sweep round, so a fit needs its stations far closer there than anywhere else.

use coreshape::blend::refused_edges;
use coreshape::boolean::union;
use coreshape::curve::SampledCurve;
use coreshape::rolling::FIT;
use coreshape::surface::Surface;
use coreshape::*;
use std::sync::Arc;

const BARREL: f64 = 20.0;

/// The way the branch goes, leaning this much from square to the barrel, which lies along x.
fn leaning(degrees: f64) -> Vec3 {
    let a = degrees.to_radians();
    v3(a.sin(), 0.0, a.cos())
}

/// A barrel with a branch leaving it at a slant, both long enough that no ball here comes to their ends, and the edges where the two meet.
fn slanted(branch: f64, degrees: f64) -> (Body, Vec<usize>) {
    slanted_on(branch, degrees, 150.0)
}

/// The same with a barrel that ends this far either side of the branch.
fn slanted_on(branch: f64, degrees: f64, half: f64) -> (Body, Vec<usize>) {
    let main = cylinder(&Frame::new(v3(-half, 0.0, 0.0), Vec3::X, Vec3::Y), BARREL, 2.0 * half, 1).unwrap();
    let arm = cylinder(&Frame::new(Vec3::ZERO, leaning(degrees), Vec3::Y), branch, 200.0, 2).unwrap();
    let u = union(&main, &arm).unwrap();
    let e = (0..u.edges.len()).filter(|&e| matches!(u.edges[e].curve, Curve::Sampled(_))).collect();
    (u, e)
}

fn volume(b: &Body) -> f64 {
    validate(b).unwrap();
    let mesh = tessellate(b, &TessParams::for_size(b.aabb().diagonal())).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);
    let v = mass_properties(b).volume;
    assert!((mesh.volume() - v).abs() < 0.01 * v, "mesh {} against {v}", mesh.volume());
    v
}

/// How far a point is from the surface a ball of radius `r` sweeps as it rolls round in the angle between two pipes, from
/// its definition and with none of the kernel's own: the ball's centre is on both pipes grown by `r`, and the point is `r`
/// from the nearest such centre.
fn off_the_rolling_ball(p: Vec3, start: Vec3, axes: [Vec3; 2], radii: [f64; 2], r: f64) -> f64 {
    let across = |c: Vec3, k: usize| c - axes[k] * c.dot(axes[k]);
    let mut c = start;
    for _ in 0..40 {
        let (a, b) = (across(c, 0), across(c, 1));
        let (na, nb) = (a.normalized(), b.normalized());
        let along = na.cross(nb).normalized();
        // Onto both grown pipes, and level with the point along the way the centre goes.
        let (fa, fb, fc) = (a.norm() - radii[0] - r, b.norm() - radii[1] - r, (c - p).dot(along));
        let det = na.dot(nb.cross(along));
        let step = (nb.cross(along) * fa + along.cross(na) * fb + na.cross(nb) * fc) / det;
        c -= step;
        if step.norm() < 1e-13 {
            break;
        }
    }
    (c.dist(p) - r).abs()
}

/// The furthest any point of the fillet's faces is from the true one, looked at all over them.
fn worst_off(b: &Body, feature: u32, branch: f64, degrees: f64, r: f64) -> f64 {
    let mut worst = 0.0f64;
    for f in b.faces.iter().filter(|f| f.tag.feature == feature) {
        let Surface::Free { frame, patch } = &f.surface else { panic!("a fitted face") };
        let (_, (v0, v1)) = patch.domain();
        for i in 0..=1500 {
            let v = v0 + (v1 - v0) * i as f64 / 1500.0;
            for k in 0..=8 {
                let p = frame.to_world(patch.eval(k as f64 / 8.0, v));
                let start = p + f.outward_normal(p) * r;
                worst = worst.max(off_the_rolling_ball(p, start, [Vec3::X, leaning(degrees)], [BARREL, branch], r));
            }
        }
    }
    worst
}

#[test]
fn it_is_the_true_rolling_ball_all_the_way_round() {
    for (branch, degrees, r) in [(17.0, 20.0, 14.0), (17.0, 30.0, 10.0), (19.0, 20.0, 18.0), (17.0, 40.0, 10.0), (14.0, 40.0, 10.0)] {
        let (b, e) = slanted(branch, degrees);
        let done = fillet(&b, &e, r, 3).unwrap_or_else(|why| panic!("branch {branch} at {degrees}, radius {r}: {why}"));
        assert!(volume(&done) > volume(&b), "a concave fillet adds material");
        let off = worst_off(&done, 3, branch, degrees, r);
        assert!(off < 2.0 * FIT, "branch {branch} at {degrees}, radius {r}: {off:e} off");
    }
}

#[test]
fn where_the_true_surface_would_fold_over_it_is_refused() {
    // Here the ball's centre turns more tightly than the ball itself, by the pipes' own equations, so that the surface
    // it sweeps runs back over itself. However close the stations, that isn't something to build.
    for (branch, degrees, r) in [(14.0, 40.0, 14.0), (14.0, 30.0, 18.0), (17.0, 50.0, 14.0)] {
        let (b, e) = slanted(branch, degrees);
        let refused = fillet(&b, &e, r, 3).expect_err("it folds");
        // It says where along the edges asked for, by the end of the saddle that's furthest over.
        let tip = BARREL * degrees.to_radians().tan() + branch / degrees.to_radians().cos();
        let at = refused.place().unwrap_or_else(|| panic!("no place: {refused}"));
        assert!((at.x - tip).abs() < 1.5 && at.y.abs() < 8.0, "{refused}, by {tip}");
        assert!(!refused_edges(&b, &e, &refused).is_empty(), "{refused}");
        let why = refused.to_string();
        assert!(why.contains(&format!("a fillet of radius {r} doesn't fit on this edge")), "{why}");
    }
}

#[test]
fn running_off_the_barrels_end_it_rides_on_its_rim() {
    // The barrel ends before the ball in the sharp angle comes down on it, so the ball rolls along its rim there instead.
    // All along, the ball by definition touches the barrel, which ends, and the branch, and goes into neither.
    let (branch, degrees, r) = (14.0, 40.0, 10.0);
    let (b, e) = slanted_on(branch, degrees, 50.0);
    let done = fillet(&b, &e, r, 3).unwrap();
    assert!(volume(&done) > volume(&b), "a concave fillet adds material");
    let to_barrel = |c: Vec3| ((c.y * c.y + c.z * c.z).sqrt() - BARREL).max(0.0).hypot((c.x.abs() - 50.0).max(0.0));
    let axis = leaning(degrees);
    let to_branch = |c: Vec3| (c - axis * c.dot(axis)).norm() - branch;
    let mut on_the_rim = 0;
    for f in done.faces.iter().filter(|f| f.tag.feature == 3) {
        let Surface::Free { frame, patch } = &f.surface else { panic!("a fitted face") };
        let (_, (v0, v1)) = patch.domain();
        for i in 0..=400 {
            let p = frame.to_world(patch.eval(0.5, v0 + (v1 - v0) * i as f64 / 400.0));
            let c = p + f.outward_normal(p) * r;
            on_the_rim += usize::from(c.x > 50.0);
            assert!((to_barrel(c) - r).abs() < 1e-4 && (to_branch(c) - r).abs() < 1e-4, "at {p:?}: {} and {}", to_barrel(c) - r, to_branch(c) - r);
        }
    }
    assert!(on_the_rim > 20, "it does go past the end: {on_the_rim}");
}

/// The same body, with more samples in one of its traced edges, a hair's breadth apart, as a trace has where one of its own
/// lands by a seam or a knot line. It's the same edge, so nothing about the part has changed.
fn with_samples_bunched(b: &Body, e: usize, after: usize, apart: f64) -> Body {
    let mut out = b.clone();
    let edge = &mut out.edges[e];
    let Curve::Sampled(c) = &edge.curve else { panic!("a traced edge") };
    assert!(edge.t0 == 0.0 && edge.t1 == (c.points.len() - 1) as f64, "the whole of its trace");
    let (mut points, mut tangents) = (c.points.clone(), c.tangents.clone());
    let speed = c.derivative(after as f64 + 0.5).norm();
    for k in (1..=3).rev() {
        let t = after as f64 + 0.5 + k as f64 * apart / speed;
        points.insert(after + 1, c.eval(t));
        tangents.insert(after + 1, c.derivative(t).normalized());
    }
    edge.t1 = (points.len() - 1) as f64;
    edge.curve = Curve::Sampled(Arc::new(SampledCurve::new(points, tangents, c.surfaces.clone())));
    validate(&out).unwrap();
    out
}

#[test]
fn samples_a_hair_apart_in_a_traced_edge_make_no_difference() {
    for (branch, degrees, r) in [(14.0, 0.0, 6.0), (14.0, 10.0, 6.0), (17.0, 10.0, 10.0)] {
        let (b, e) = slanted(branch, degrees);
        let plain = volume(&fillet(&b, &e, r, 3).unwrap());
        for apart in [1e-3, 1e-5, 1e-6] {
            let bunched = with_samples_bunched(&b, e[0], 7, apart);
            let done = fillet(&bunched, &e, r, 3).unwrap_or_else(|why| panic!("branch {branch} at {degrees}, samples {apart:e} apart: {why}"));
            let got = volume(&done);
            assert!((got - plain).abs() < 1e-3, "branch {branch} at {degrees}, samples {apart:e} apart: {got} against {plain}");
            assert!(worst_off(&done, 3, branch, degrees, r) < 2.0 * FIT);
        }
    }
}
