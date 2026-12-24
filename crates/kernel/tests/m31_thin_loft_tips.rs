//! Thin lofts to a point: where the hollow ends, checked against a cone in a cone and a pyramid in a pyramid.

use coreshape::boolean::classify::{BodyLoc, Index};
use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::*;
use std::f64::consts::PI;

fn at(z: f64) -> Frame {
    Frame { origin: v3(0.0, 0.0, z), ..Frame::WORLD }
}

fn close(got: f64, want: f64, what: &str) {
    println!("{what}: {got} wanted {want} (relative {:.1e})", (got - want) / want);
    assert!((got - want).abs() < 1e-8 * want.abs(), "{what}: {got} against {want}");
}

fn solid(b: &Body) -> f64 {
    validate(b).unwrap();
    let props = mass_properties(b);
    let mesh = tessellate(b, &TessParams { chord: 2e-3, angle: 0.1 }).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);
    assert!((mesh.volume() - props.volume).abs() < 2e-3 * props.volume, "mesh {} against {}", mesh.volume(), props.volume);
    props.volume
}

/// A ring from `inside` in to `outside` out, its inner side's segments numbered from 100.
fn ring(outer: Wire, inner: Wire) -> Profile {
    let mut hole = inner.reversed();
    for s in &mut hole.segs {
        s.id += 100;
    }
    Profile { outer, holes: vec![hole] }
}

fn circles(r: f64, inside: f64, outside: f64) -> (Wire, Profile) {
    let c = |r: f64| Wire::circle(v2(0.0, 0.0), r);
    (c(r), ring(c(r + outside), c(r - inside)))
}

fn rects(w: f64, h: f64, inside: f64, outside: f64) -> (Wire, Profile) {
    let r = |d: f64| Wire::rect_centered(w + 2.0 * d, h + 2.0 * d);
    (r(0.0), ring(r(outside), r(-inside)))
}

fn to_point(sections: &[(&(Wire, Profile), Frame)], tips: [Option<Vec3>; 2], sides: (f64, f64), options: &LoftOptions) -> Result<Body> {
    let list: Vec<WallSection> = sections.iter().map(|((drawn, ring), frame)| WallSection { drawn, ring, frame: *frame }).collect();
    loft_walls_to_point(&list, tips[0], tips[1], sides, options, 1)
}

fn cone(r: f64, h: f64) -> f64 {
    PI * r * r * h / 3.0
}

const SIDES: [(f64, f64); 3] = [(1.0, 0.0), (0.0, 1.0), (0.7, 0.4)];

#[test]
fn a_circle_to_a_point_is_a_cone_in_a_cone() {
    let (r, h) = (8.0, 20.0);
    for (inside, outside) in SIDES {
        let c = circles(r, inside, outside);
        // Each side parallel to what's drawn: r - inside at the bottom, and to nothing in proportion.
        let want = cone(r + outside, h * (r + outside) / r) - cone(r - inside, h * (r - inside) / r);
        for (tip, up) in [(v3(0.0, 0.0, h), true), (v3(0.0, 0.0, -h), false)] {
            for start in [false, true] {
                let tips = if start { [Some(tip), None] } else { [None, Some(tip)] };
                let made = to_point(&[(&c, at(0.0))], tips, (inside, outside), &LoftOptions::default()).unwrap();
                close(solid(&made), want, &format!("a cone's wall {inside} in, {outside} out"));
                let (lo, hi) = made.vertices.iter().fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p.z), h.max(p.z)));
                assert!(((if up { hi } else { -lo }) - h * (r + outside) / r).abs() < 1e-9);
                assert_eq!(made.shells.len(), 1);
            }
        }
        // Oblique, the same, as a level at any height is the same circles moved over.
        let made = to_point(&[(&c, at(0.0))], [None, Some(v3(15.0, -4.0, h))], (inside, outside), &LoftOptions::default()).unwrap();
        close(solid(&made), want, "leaning over");
    }
}

#[test]
fn a_rectangle_to_a_point_is_a_pyramid_in_a_pyramid() {
    let h = 18.0;
    for (w, d) in [(10.0, 10.0), (16.0, 10.0), (9.0, 21.0)] {
        for (inside, outside) in SIDES {
            let r = rects(w, d, inside, outside);
            let made = to_point(&[(&r, at(0.0))], [None, Some(v3(0.0, 0.0, h))], (inside, outside), &LoftOptions::default()).unwrap();
            // As thick across all the way on the narrow way's sides, which say where each side ends.
            let half = f64::min(w, d) / 2.0;
            let pyramid = |by: f64| (w + 2.0 * by) * (d + 2.0 * by) * h * (1.0 + by / half) / 3.0;
            close(solid(&made), pyramid(outside) - pyramid(-inside), &format!("{w} by {d}, {inside} in, {outside} out"));
            assert!(made.faces.iter().all(|f| matches!(f.surface, coreshape::surface::Surface::Plane(_))));
        }
    }
}

#[test]
fn points_at_both_ends_leave_a_hollow_nothing_opens() {
    // Two cones end to end would be sharp at the circle; through three sections it's a parabola turned about.
    let c = circles(8.0, 1.0, 0.0);
    let made = to_point(&[(&c, at(0.0))], [Some(v3(0.0, 0.0, -20.0)), Some(v3(0.0, 0.0, 20.0))], (1.0, 0.0), &LoftOptions::default()).unwrap();
    assert_eq!(made.shells.len(), 2);
    // r = 4 R t (1 - t) over a height of L: 8/15 of the bar round it. At its tip it's as steep as 4 R to L, so the hollow stops
    // 1/32 of the way in at each end.
    let pod = |r: f64, l: f64| PI * r * r * l * 8.0 / 15.0;
    close(solid(&made), pod(8.0, 40.0) - pod(7.0, 40.0 * (1.0 - 2.0 / 32.0)), "a pod in a pod");
}

#[test]
fn a_rounded_tip_is_as_thick_as_the_rest() {
    let c = circles(10.0, 1.0, 0.5);
    let made = to_point(&[(&c, at(0.0))], [None, Some(v3(0.0, 0.0, 10.0))], (1.0, 0.5), &LoftOptions { start: LoftEnd::Normal(1.0), end: LoftEnd::Round(1.0), ..Default::default() }).unwrap();
    // Each side the cubic turned about that a whole one is, with the tip up 0.5 and down 1.
    let dome = |r: f64, h: f64| {
        let n = 2000;
        let f = |t: f64| {
            let s = 1.0 - t;
            let x = r * s * s * s + 3.0 * r * s * s * t + 3.0 * (h / 3.0) * s * t * t;
            let dz = 3.0 * s * s * (h / 3.0) + 6.0 * s * t * (h - h / 3.0);
            PI * x * x * dz
        };
        (0..=n).map(|i| f(i as f64 / n as f64) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() / (3 * n) as f64
    };
    close(solid(&made), dome(10.5, 10.5) - dome(9.0, 9.0), "a dome in a dome");
    let index = Index::new(&made);
    assert_eq!(index.locate_in_body(v3(0.0, 0.0, 10.4)), BodyLoc::Inside);
    assert_eq!(index.locate_in_body(v3(0.0, 0.0, 9.1)), BodyLoc::Inside);
    assert_eq!(index.locate_in_body(v3(0.0, 0.0, 8.9)), BodyLoc::Outside);
}

#[test]
fn other_outlines_keep_their_wall() {
    // A triangle, whose biggest circle isn't at the middle of its corners, and a slot. On both, parallel sides all the way up.
    let triangle = |d: f64| {
        // Legs along x and y, moved out by d: its inscribed circle has a radius of 3 at (3, 3).
        let r = 3.0 + d;
        let k = r / 3.0;
        let q = |x: f64, y: f64| v2(3.0 + (x - 3.0) * k, 3.0 + (y - 3.0) * k);
        Wire::polygon(&[q(0.0, 0.0), q(12.0, 0.0), q(0.0, 9.0)])
    };
    let t = (triangle(0.0), ring(triangle(0.5), triangle(-0.5)));
    let made = to_point(&[(&t, at(0.0))], [None, Some(v3(1.0, 2.0, 15.0))], (0.5, 0.5), &LoftOptions::default()).unwrap();
    let of = |d: f64| 54.0 * 15.0 / 3.0 * (1.0 + d / 3.0f64).powi(3);
    close(solid(&made), of(0.5) - of(-0.5), "a triangle's wall");
    // An L: the biggest circle in it touches its two long sides and its inner corner, where its legs are 6 wide.
    let ell = |d: f64| Wire::polygon(&[v2(-d, -d), v2(20.0 + d, -d), v2(20.0 + d, 6.0 + d), v2(6.0 + d, 6.0 + d), v2(6.0 + d, 20.0 + d), v2(-d, 20.0 + d)]);
    let l = (ell(0.0), ring(ell(0.0), ell(-1.0)));
    let made = to_point(&[(&l, at(0.0))], [None, Some(v3(3.0, 3.0, 30.0))], (1.0, 0.0), &LoftOptions::default()).unwrap();
    let r = 72f64.sqrt() / (1.0 + 2f64.sqrt());
    close(solid(&made), 204.0 * 10.0 - 128.0 * 10.0 * (1.0 - 1.0 / r), "an L's wall");
}

#[test]
fn walls_that_cant_end_are_refused() {
    let c = circles(8.0, 1.0, 0.0);
    let tip = [None, Some(v3(0.0, 0.0, 20.0))];
    // An open curve's wall.
    let line = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(10.0, 0.0)).open();
    let strip = (line, Profile::new(Wire::rect(0.0, 0.0, 10.0, 1.0)));
    let why = to_point(&[(&strip, at(0.0))], tip, (1.0, 0.0), &LoftOptions::default()).unwrap_err().to_string();
    assert!(why.contains("open curve"), "{why}");
    // A U: the hollow comes to a point in its thick base, and its thin arms' would have to cross their own walls to get there.
    let u = |d: f64| Wire::polygon(&[v2(-d, -d), v2(30.0 + d, -d), v2(30.0 + d, 25.0 + d), v2(26.0 - d, 25.0 + d), v2(26.0 - d, 10.0 + d), v2(4.0 + d, 10.0 + d), v2(4.0 + d, 25.0 + d), v2(-d, 25.0 + d)]);
    let arms = (u(0.0), ring(u(0.0), u(-1.0)));
    let why = to_point(&[(&arms, at(0.0))], [None, Some(v3(15.0, 5.0, 40.0))], (1.0, 0.0), &LoftOptions::default()).unwrap_err().to_string();
    println!("{why}");
    assert!(why.contains("its thin wall"), "{why}");
    // Pulled in to 4 and then on up to 50: a needle at its tip, whose wall takes up all of it from below its last section.
    let (big, small) = (circles(10.0, 2.0, 0.0), circles(4.0, 2.0, 0.0));
    let why = to_point(&[(&big, at(0.0)), (&small, at(20.0))], [None, Some(v3(0.0, 0.0, 50.0))], (2.0, 0.0), &LoftOptions::default()).unwrap_err().to_string();
    assert!(why.contains("too slim near its point"), "{why}");
    let why = to_point(&[(&c, at(0.0))], tip, (1.0, 0.0), &LoftOptions { closed: true, ..Default::default() }).unwrap_err().to_string();
    assert!(why.contains("ring"), "{why}");
}
