//! Fillets where a flat ear stands on a turned part and its underside leans back along it, so that there's only a narrow gap
//! between the two below the ear's side edges. A ball rolling down such an edge touches the ear's side further out than the
//! gap reaches, and goes on past it to the ear's foot.

use coreshape::blend::{edge_is_convex, fillet};
use coreshape::boolean::{classify::{BodyLoc, Index}, subtract, union};
use coreshape::math::{v2, v3, Frame, Vec3};
use coreshape::profile::{PathBuilder, Profile};
use coreshape::spline::Spline;
use coreshape::validate::validate;
use coreshape::{build, mass_properties, topo::Face, Body};
use std::f64::consts::{FRAC_PI_2, TAU};

const HALF: f64 = 3.0;
const FOOT: f64 = 20.0;
const TOP: f64 = 36.0;

/// A bell's outside, `by` further in.
fn side(by: f64) -> Spline {
    let points = [(40.0, 0.0), (38.0, 14.0), (22.0, 30.0), (10.0, 45.0), (12.0, 60.0)].map(|(x, z)| v3(x - by, z, 0.0));
    Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], points.to_vec(), vec![1.0; 5]).unwrap()
}

/// How far out the bell is at a height.
fn out_at(z: f64) -> f64 {
    let s = side(0.0);
    let (mut a, mut b) = (0.0, 1.0);
    for _ in 0..60 {
        let m = 0.5 * (a + b);
        if s.eval(m).y < z {
            a = m;
        } else {
            b = m;
        }
    }
    s.eval(a).x
}

fn bell(by: f64, feature: u32) -> Body {
    let path = PathBuilder::new(v2(40.0 - by, 0.0)).spline_to(side(by)).line_to(v2(0.0, 60.0)).line_to(v2(0.0, 0.0)).close();
    build::revolve(&Profile::new(path), &Frame::WORLD, TAU, feature).unwrap()
}

/// A hollow bell with an ear, whose underside comes out of the bell at a height of 23 and is `gap` away from it at the foot.
fn with_ear(gap: f64) -> Body {
    let foot = v2(out_at(FOOT) + gap, FOOT);
    let slope = (foot.x - out_at(23.0)) / 3.0;
    let path = PathBuilder::new(v2(out_at(23.0) - slope * 3.0, 26.0)).line_to(foot).line_to(v2(50.0, FOOT)).line_to(v2(50.0, TOP)).line_to(v2(5.0, TOP)).line_to(v2(5.0, 26.0)).close();
    let ear = build::extrude(&Profile::new(path), &Frame::new(v3(0.0, HALF, 0.0), -Vec3::Y, Vec3::X), 2.0 * HALF, 3).unwrap();
    subtract(&union(&bell(0.0, 1), &ear).unwrap(), &bell(2.0, 2)).unwrap()
}

/// The edges between the bell's outside and the ear's sides, at y = `HALF` and at -`HALF`.
fn side_edges(b: &Body) -> [usize; 2] {
    let uses = b.edge_uses();
    [HALF, -HALF].map(|y| {
        let found: Vec<usize> = (0..b.edges.len())
            .filter(|&e| {
                let edge = &b.edges[e];
                let mut on: Vec<u32> = uses[e].iter().map(|u| b.faces[u.0].tag.feature).collect();
                on.sort();
                on == [1, 3] && edge_is_convex(b, &uses, e) == Some(false) && (0..=4).all(|k| (edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 4.0).y - y).abs() < 1e-7)
            })
            .collect();
        assert_eq!(found.len(), 1, "{found:?}");
        found[0]
    })
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

/// What a ball of radius `r` leaves between the bell and one side of the ear, from its foot to its top. In a plane at any y the
/// ball sweeps out a band about its middle's path, which runs where the bell moved out by `r` crosses the plane `r` out from
/// the ear. The fillet is what's between the bell and that band.
fn between(r: f64) -> f64 {
    let s = side(0.0);
    let n = 20_000;
    let points: Vec<(f64, f64, f64, f64)> = (0..=n)
        .map(|k| {
            let u = k as f64 / n as f64;
            let (a, b) = ((u - 1e-6).max(0.0), (u + 1e-6).min(1.0));
            let (p, way) = (s.eval(u), (s.eval(b) - s.eval(a)).normalized());
            (p.x, p.y, way.y, -way.x)
        })
        .collect();
    let on = |list: &[(f64, f64)], z: f64| {
        let i = list.partition_point(|p| p.1 < z).clamp(1, list.len() - 1);
        let (a, b) = (list[i - 1], list[i]);
        a.0 + (b.0 - a.0) * (z - a.1) / (b.1 - a.1)
    };
    let path: Vec<(f64, f64)> = points.iter().map(|p| (((p.0 + r * p.2).powi(2) - (HALF + r).powi(2)).max(0.0).sqrt(), p.1 + r * p.3)).collect();
    let bell: Vec<(f64, f64)> = points.iter().map(|p| (p.0, p.1)).collect();
    // How far from the ear's middle the ball touches the bell. There's nothing of the fillet past it.
    let touches: Vec<(f64, f64)> = points.iter().map(|p| ((HALF + r) * p.0 / (p.0 + r * p.2), p.1)).collect();
    let (across, up) = (400, 2000);
    let mut sum = 0.0;
    for i in 0..across {
        let a = (i as f64 + 0.5) / across as f64 * FRAC_PI_2;
        let (y, reach) = (HALF + r * (1.0 - a.cos()), r * a.sin());
        let edge: Vec<(f64, f64)> = (1..path.len() - 1)
            .map(|k| {
                let (p, q) = (path[k - 1], path[k + 1]);
                let long = (q.0 - p.0).hypot(q.1 - p.1).max(1e-300);
                (path[k].0 - reach * (q.1 - p.1) / long, path[k].1 + reach * (q.0 - p.0) / long)
            })
            .collect();
        let step = (TOP - FOOT) / up as f64;
        let area: f64 = (0..up)
            .map(|j| FOOT + (j as f64 + 0.5) * step)
            .filter(|&z| y <= on(&touches, z))
            .map(|z| (on(&edge, z) - (on(&bell, z).powi(2) - y * y).sqrt()).max(0.0) * step)
            .sum();
        sum += area * reach * FRAC_PI_2 / across as f64;
    }
    sum
}

#[test]
fn a_ball_rolls_on_past_the_gap() {
    let part = with_ear(0.5);
    let [a, b] = side_edges(&part);
    for r in [1.0, 2.0] {
        let one = between(r);
        for edges in [vec![a], vec![b], vec![a, b]] {
            let done = fillet(&part, &edges, r, 9).unwrap();
            validate(&done).unwrap();
            assert_eq!(done.solid_count(), 1);
            let (added, expected) = (volume(&done) - volume(&part), one * edges.len() as f64);
            println!("radius {r}, {} edges: {added} and {expected}", edges.len());
            assert!((added - expected).abs() < 2e-5 * expected, "{r} {edges:?}: {added} instead of {expected}");
            // The gap is still there: just under the ear's slanted side, in the middle of the ear.
            let index = Index::new(&done);
            for z in [20.5, 21.5] {
                let slant = out_at(23.0) + (out_at(FOOT) + 0.5 - out_at(23.0)) * (23.0 - z) / 3.0;
                assert_eq!(index.locate_in_body(v3(0.5 * (slant + out_at(z)), 0.0, z)), BodyLoc::Outside, "{z}");
            }
        }
    }
}

#[test]
fn faces_keep_their_names() {
    let part = with_ear(0.5);
    let edges = side_edges(&part);
    let done = fillet(&part, &edges, 1.0, 9).unwrap();
    for f in &part.faces {
        assert!(done.faces.iter().any(|g| g.tag == f.tag && g.origin == f.origin && g.flipped == f.flipped), "{:?} is gone", f.tag);
    }
    // Two rounds, and the back of each where it closes the gap at the side. Nothing else is new, and all of them say what
    // they're between.
    let new: Vec<_> = done.faces.iter().filter(|f| f.tag.feature == 9).collect();
    assert_eq!(new.len(), 4);
    let (backs, rounds): (Vec<&Face>, Vec<&Face>) = new.iter().partition(|f| f.tag.slot == build::SLOT_START_CAP);
    assert_eq!((backs.len(), rounds.len()), (2, 2));
    assert!(rounds.iter().all(|f| f.tag == rounds[0].tag && f.origin.between.len() == 2));
    for r in &rounds {
        assert_eq!(backs.iter().filter(|b| b.origin == r.origin).count(), 1);
    }
    // And no old name has gone on to something that faces the other way.
    for f in done.faces.iter().filter(|f| f.tag.feature != 9) {
        assert!(part.faces.iter().any(|g| g.tag == f.tag && g.flipped == f.flipped), "{:?} faces the other way", f.tag);
    }
}

#[test]
fn over_a_wider_gap_its_refused_with_the_place() {
    for (gap, told) in [(1.2, "it runs off a neighbouring face, at (28.4741, 3.0000, 23.4452)"), (2.0, "a blend of this size uses up the whole of a neighbouring edge, at (28.6391, 3.0000, 23.2516)")] {
        let part = with_ear(gap);
        let why = fillet(&part, &side_edges(&part)[..1], 2.0, 9).unwrap_err().to_string();
        assert!(why.contains(told), "{gap}: {why}");
    }
}
