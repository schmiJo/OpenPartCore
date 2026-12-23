//! Lofts between open curves, guides round a ring, with set ends and along a wall, and rational splines whose end weights
//! differ. Volumes and areas are held against closed forms.

use coreshape::boolean::classify::Index;
use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::surface::Surface;
use coreshape::*;
use std::f64::consts::{PI, SQRT_2, TAU};

fn at(z: f64) -> Frame {
    Frame { origin: v3(0.0, 0.0, z), ..Frame::WORLD }
}

fn square(half: f64) -> Profile {
    Profile::new(Wire::rect_centered(2.0 * half, 2.0 * half))
}

fn close(got: f64, want: f64, what: &str) {
    println!("{what}: {got} wanted {want} (relative {:.1e})", (got - want) / want);
    assert!((got - want).abs() < 1e-7 * want.abs(), "{what}: {got} against {want}");
}

fn solid(b: &Body) -> f64 {
    validate(b).unwrap();
    let props = mass_properties(b);
    let mesh = tessellate(b, &TessParams { chord: 2e-3, angle: 0.05 }).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);
    assert!((mesh.volume() - props.volume).abs() < 1e-3 * props.volume, "mesh {} against {}", mesh.volume(), props.volume);
    props.volume
}

fn simpson(f: impl Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    let n = 20000;
    let h = (b - a) / n as f64;
    (0..=n).map(|i| f(a + h * i as f64) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum::<f64>() * h / 3.0
}

/// How far a point is off a body's nearest face.
fn off(b: &Body, p: Vec3) -> f64 {
    let index = Index::new(b);
    (0..b.faces.len())
        .filter(|&f| index.locate_on_face(f, b.faces[f].surface.project(p), 1e-6) != coreshape::boolean::classify::FaceLoc::Outside)
        .map(|f| b.faces[f].surface.sdf(p).abs())
        .fold(f64::INFINITY, f64::min)
}

/// A plane through the z axis, its x out at `angle` and its y up.
fn upright(angle: f64) -> Frame {
    let x = v3(angle.cos(), angle.sin(), 0.0);
    Frame { origin: Vec3::ZERO, x, y: Vec3::Z, z: x.cross(Vec3::Z) }
}

fn half_circle(r: f64) -> Wire {
    PathBuilder::new(v2(r, 0.0)).arc_to(v2(-r, 0.0), v2(0.0, 0.0), true).open()
}

#[test]
fn open_curves_make_a_sheet() {
    // Half circles to half circles: half a cone.
    let (a, b) = (half_circle(10.0), half_circle(6.0));
    let sheet = loft_open(&[(&a, at(0.0)), (&b, at(8.0))], LoftEnd::Free, LoftEnd::Free, 1).unwrap();
    validate(&sheet).unwrap();
    assert!(sheet.sheet);
    close(mass_properties(&sheet).area, PI * 16.0 * (16f64 + 64.0).sqrt() / 2.0, "half a cone");
    // One drawn the other way round is turned to match.
    let back = b.reversed();
    let same = loft_open(&[(&a, at(0.0)), (&back, at(8.0))], LoftEnd::Free, LoftEnd::Free, 1).unwrap();
    close(mass_properties(&same).area, mass_properties(&sheet).area, "one drawn backward");
    // To the right of a curve drawn counter-clockwise, with the loft coming toward you, is out.
    for f in &sheet.faces {
        assert!(f.outward_normal(v3(0.0, 8.0, 4.0)).y > 0.5);
    }
    // A line of two segments to a line of one: flat.
    let bent = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(4.0, 0.0)).line_to(v2(10.0, 0.0)).open();
    let line = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(10.0, 0.0)).open();
    let flat = loft_open(&[(&bent, at(0.0)), (&line, at(5.0))], LoftEnd::Free, LoftEnd::Free, 1).unwrap();
    close(mass_properties(&flat).area, 50.0, "flat");
}

#[test]
fn a_sheet_through_three_curves_is_the_side_of_the_solid_through_them() {
    let half = |r: f64| PathBuilder::new(v2(r, 0.0)).arc_to(v2(-r, 0.0), v2(0.0, 0.0), true);
    let radii = [10.0, 6.0, 9.0];
    let closed: Vec<Profile> = radii.iter().map(|r| Profile::new(half(*r).close())).collect();
    let open: Vec<Wire> = radii.iter().map(|r| half(*r).open()).collect();
    let id = open[0].segs[0].id;
    for (start, end) in [(LoftEnd::Free, LoftEnd::Free), (LoftEnd::Normal(1.0), LoftEnd::Normal(0.5))] {
        let sections: Vec<Section> = closed.iter().zip([0.0, 7.0, 20.0]).map(|(p, z)| Section::Outline(p, at(z))).collect();
        let whole = loft_through(&sections, &LoftOptions { start, end, ..Default::default() }, 1).unwrap();
        let side: Vec<usize> = (0..whole.faces.len()).filter(|&f| whole.faces[f].tag.slot == build::SLOT_SEG_BASE + id).collect();
        let curves: Vec<(&Wire, Frame)> = open.iter().zip([0.0, 7.0, 20.0]).map(|(w, z)| (w, at(z))).collect();
        let sheet = loft_open(&curves, start, end, 1).unwrap();
        assert_eq!(sheet.faces.len(), side.len());
        if start == LoftEnd::Free {
            // Through three sections it's the parabola through them, by how far its ends move from one to the next, which is
            // how a sheet spaces them: a surface turned about it, whose area is an integral.
            let z = [0.0, 7.0, 20.0];
            let middle = |k: usize| v2(radii[k], z[k]);
            let (d1, d2) = (middle(0).dist(middle(1)), middle(1).dist(middle(2)));
            let m = d1 / (d1 + d2);
            let through = |v: [f64; 3], t: f64| {
                let (l0, l1, l2) = (((t - m) + (t - 1.0)) / m, ((2.0 * t - 1.0) / (m * (m - 1.0))), ((2.0 * t - m) / (1.0 - m)));
                (v[0] * (t - m) * (t - 1.0) / m + v[1] * t * (t - 1.0) / (m * (m - 1.0)) + v[2] * t * (t - m) / (1.0 - m), v[0] * l0 + v[1] * l1 + v[2] * l2)
            };
            let want = simpson(|t| { let ((r, dr), (_, dz)) = (through(radii, t), through(z, t)); PI * r * dr.hypot(dz) }, 0.0, 1.0);
            close(mass_properties(&sheet).area, want, "through three half circles");
        }
        for (r, z) in radii.iter().zip([0.0, 7.0, 20.0]) {
            for k in 1..8 {
                let (s, c) = (PI * k as f64 / 8.0).sin_cos();
                assert!(off(&sheet, v3(r * c, r * s, z)) < 1e-9);
            }
        }
        if start != LoftEnd::Free {
            // Square to its first plane.
            for f in &sheet.faces {
                for k in 1..8 {
                    let (s, c) = (PI * k as f64 / 8.0).sin_cos();
                    assert!(f.surface.sdf(v3(10.0 * c, 10.0 * s, 0.0)).abs() > 1e-6 || f.outward_normal(v3(10.0 * c, 10.0 * s, 0.0)).z.abs() < 1e-9);
                }
            }
        }
    }
}

#[test]
fn open_curves_are_refused_with_closed_ones() {
    let ring = Wire::circle(v2(0.0, 0.0), 5.0);
    let why = loft_open(&[(&half_circle(5.0), at(0.0)), (&ring, at(5.0))], LoftEnd::Free, LoftEnd::Free, 1).unwrap_err().to_string();
    assert!(why.contains("closes up"), "{why}");
    let why = loft_open(&[(&half_circle(5.0), at(0.0)), (&half_circle(4.0), at(5.0))], LoftEnd::Free, LoftEnd::Round(1.0), 1).unwrap_err().to_string();
    assert!(why.contains("only a point"), "{why}");
}

#[test]
fn a_rational_spline_whose_end_weights_differ() {
    // A quarter circle with end weights 1 and 2: the middle one makes it round, as w1^2 = w0 w2 / 2.
    let r = 10.0;
    let quarter = Spline::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![v3(r, 0.0, 0.0), v3(r, r, 0.0), v3(0.0, r, 0.0)], vec![1.0, 1.0, 2.0]).unwrap();
    for k in 0..=8 {
        assert!((quarter.eval(k as f64 / 8.0).norm() - r).abs() < 1e-12);
    }
    let pie = Profile::new(PathBuilder::new(v2(0.0, 0.0)).line_to(v2(r, 0.0)).spline_to(quarter).close());
    let plain = Profile::new(PathBuilder::new(v2(0.0, 0.0)).line_to(v2(r, 0.0)).arc_to(v2(0.0, r), v2(0.0, 0.0), true).close());
    close(solid(&loft(&[(&pie, at(0.0)), (&pie, at(7.0))], 1).unwrap()), PI * 25.0 * 7.0, "a quarter bar");
    // Over an ordinary arc its points don't line up with the arc's one for one, but both ends are what they are.
    let mixed = loft(&[(&pie, at(0.0)), (&plain, at(7.0))], 1).unwrap();
    assert!((solid(&mixed) - PI * 25.0 * 7.0).abs() < 0.02 * PI * 25.0 * 7.0);
    // Several pieces, and weights that rise and fall.
    let wave = Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.4, 0.7, 1.0, 1.0, 1.0, 1.0], [(10.0, 0.0), (12.0, 4.0), (9.0, 7.0), (6.0, 6.0), (3.0, 11.0), (0.0, 10.0)].iter().map(|p| v3(p.0, p.1, 0.0)).collect(), vec![0.5, 1.0, 2.0, 0.8, 1.5, 3.0]).unwrap();
    let p = Profile::new(PathBuilder::new(v2(0.0, 0.0)).line_to(v2(r, 0.0)).spline_to(wave).close());
    close(solid(&loft(&[(&p, at(0.0)), (&p, at(7.0))], 1).unwrap()), p.area() * 7.0, "a wavy bar");
}

#[test]
fn guides_round_a_ring() {
    // Four squares round an axis with a circle through each corner: a ring of square section, which Pappus has.
    let (radius, half) = (20.0, 3.0);
    let section = square(half);
    let frames: Vec<Frame> = (0..4).map(|k| { let f = upright(TAU * k as f64 / 4.0); Frame { origin: f.x * radius, ..f } }).collect();
    let sections: Vec<Section> = frames.iter().map(|f| Section::Outline(&section, *f)).collect();
    let circles: Vec<(Wire, f64)> = [(radius - half, -half), (radius + half, -half), (radius + half, half), (radius - half, half)].iter().map(|&(r, z)| (Wire::circle(v2(0.0, 0.0), r), z)).collect();
    // They needn't start at a section, nor go the loft's way.
    for (turn, back) in [(0.0, false), (0.7, false), (0.7, true), (PI / 2.0, true)] {
        let wires: Vec<(Wire, Frame)> = circles
            .iter()
            .map(|(w, z)| {
                let (s, c) = f64::sin_cos(turn);
                (if back { w.reversed() } else { w.clone() }, Frame { origin: v3(0.0, 0.0, *z), x: v3(c, s, 0.0), y: v3(-s, c, 0.0), z: Vec3::Z })
            })
            .collect();
        let options = LoftOptions { closed: true, guides: wires.iter().map(|(w, f)| (w, *f)).collect(), ..Default::default() };
        let ring = loft_through(&sections, &options, 1).unwrap_or_else(|e| panic!("{turn} {back}: {e}"));
        close(solid(&ring), TAU * radius * 4.0 * half * half, &format!("a ring from {turn}, back {back}"));
    }
    // One guide, not round: the ring goes through it, and through its sections.
    let bump = PathBuilder::new(v2(radius + half, 0.0)).arc_to(v2(-radius - half, 0.0), v2(0.0, 0.0), true).arc_to(v2(radius + half, 0.0), v2(0.0, 0.0), true).close();
    let level = |f: &Frame| { let p = Profile::new(PathBuilder::new(v2(-half, -half)).line_to(v2(half, -half)).line_to(v2(half, 0.0)).line_to(v2(half, half)).line_to(v2(-half, half)).close()); (p, *f) };
    let made: Vec<(Profile, Frame)> = frames.iter().map(level).collect();
    let through: Vec<Section> = made.iter().map(|(p, f)| Section::Outline(p, *f)).collect();
    let ring = loft_through(&through, &LoftOptions { closed: true, guides: vec![(&bump, Frame::WORLD)], ..Default::default() }, 1).unwrap();
    solid(&ring);
    for k in 0..40 {
        let (s, c) = (TAU * k as f64 / 40.0 + 0.01).sin_cos();
        assert!(off(&ring, v3(c, s, 0.0) * (radius + half)) < 1e-9);
    }
    // One that doesn't close is refused.
    let arc = PathBuilder::new(v2(radius + half, 0.0)).arc_to(v2(0.0, -radius - half), v2(0.0, 0.0), true).open();
    let why = loft_through(&through, &LoftOptions { closed: true, guides: vec![(&arc, Frame::WORLD)], ..Default::default() }, 1).unwrap_err().to_string();
    assert!(why.contains("all the way round"), "{why}");
}

#[test]
fn guides_with_set_ends() {
    // A square of 10 to one of 20, 20 up, along curves that leave and arrive square.
    let h = 20.0;
    let (a, b) = (square(5.0), square(10.0));
    let sections = [Section::Outline(&a, at(0.0)), Section::Outline(&b, at(h))];
    let guide = |x0: f64, x1: f64| {
        let s = Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], vec![v3(x0, 0.0, 0.0), v3(x0, h / 2.0, 0.0), v3(x1, h / 2.0, 0.0), v3(x1, h, 0.0)], vec![1.0; 4]).unwrap();
        PathBuilder::new(v2(x0, 0.0)).spline_to(s).open()
    };
    let corner = guide(5.0 * SQRT_2, 10.0 * SQRT_2);
    let four: Vec<(&Wire, Frame)> = (0..4).map(|k| (&corner, upright(PI / 4.0 + PI / 2.0 * k as f64))).collect();
    let options = LoftOptions { guides: four, start: LoftEnd::Normal(1.0), end: LoftEnd::Normal(2.0), ..Default::default() };
    let made = loft_through(&sections, &options, 1).unwrap();
    let want = simpson(
        |t| {
            let s = 1.0 - t;
            let w = 5.0 * s * s * s + 15.0 * s * s * t + 30.0 * s * t * t + 10.0 * t * t * t;
            let rise = h * (1.5 * s * s + 1.5 * t * t);
            4.0 * w * w * rise
        },
        0.0,
        1.0,
    );
    close(solid(&made), want, "along four guides");
    // One guide, and every side still leaves square, all along.
    let side = guide(5.0, 10.0);
    let mid = |half: f64| Profile::new(PathBuilder::new(v2(-half, -half)).line_to(v2(half, -half)).line_to(v2(half, 0.0)).line_to(v2(half, half)).line_to(v2(-half, half)).close());
    let (a, b) = (mid(5.0), mid(10.0));
    let sections = [Section::Outline(&a, at(0.0)), Section::Outline(&b, at(h))];
    let one = loft_through(&sections, &LoftOptions { guides: vec![(&side, upright(0.0))], start: LoftEnd::Normal(1.0), end: LoftEnd::Normal(1.0), ..Default::default() }, 1).unwrap();
    solid(&one);
    for f in one.faces.iter().filter(|f| !matches!(f.surface, Surface::Plane(p) if p.z.z.abs() > 0.5)) {
        for c in f.loops.iter().flatten() {
            for s in [0.25, 0.5, 0.75] {
                let p = one.coedge_point(*c, s);
                if p.z.abs() < 1e-9 || (p.z - h).abs() < 1e-9 {
                    assert!(f.outward_normal(p).z.abs() < 1e-7, "{p:?} {:?}", f.outward_normal(p));
                }
            }
        }
    }
    // A straight one doesn't leave square, and is refused, saying by how much.
    let slant = PathBuilder::new(v2(5.0, 0.0)).line_to(v2(10.0, h)).open();
    let why = loft_through(&sections, &LoftOptions { guides: vec![(&slant, upright(0.0))], start: LoftEnd::Normal(1.0), ..Default::default() }, 1).unwrap_err().to_string();
    assert!(why.contains("14.0362 degrees from square"), "{why}");
}

#[test]
fn a_dome_along_a_guide() {
    let base = Profile::new(Wire::circle(v2(0.0, 0.0), 10.0));
    let sections = [Section::Outline(&base, at(0.0)), Section::Point(v3(0.0, 0.0, 10.0))];
    let rib = PathBuilder::new(v2(10.0, 0.0)).arc_to(v2(0.0, 10.0), v2(0.0, 0.0), true).open();
    let dome = loft_through(&sections, &LoftOptions { guides: vec![(&rib, upright(0.0))], end: LoftEnd::Round(1.0), ..Default::default() }, 1).unwrap();
    solid(&dome);
    for k in 1..20 {
        let (s, c) = (PI / 2.0 * k as f64 / 20.0).sin_cos();
        assert!(off(&dome, v3(10.0 * c, 0.0, 10.0 * s)) < 1e-9);
    }
    // Level at the top, all the way round.
    for f in dome.faces.iter().filter(|f| !matches!(f.surface, Surface::Plane(_))) {
        for c in f.loops.iter().flatten() {
            let p = dome.coedge_point(*c, 1e-4);
            if p.dist(v3(0.0, 0.0, 10.0)) < 0.1 {
                assert!(f.outward_normal(p).z > 0.9999, "{:?}", f.outward_normal(p));
            }
        }
    }
}

/// An arc up from (x, 0) to (x, h), out by `sag` halfway.
fn bow(x: f64, h: f64, sag: f64) -> (Wire, impl Fn(f64) -> f64) {
    let r = (h * h / 4.0 + sag * sag) / (2.0 * sag);
    let c = x + sag - r;
    let w = PathBuilder::new(v2(x, 0.0)).arc_to(v2(x, h), v2(c, h / 2.0), true).open();
    (w, move |z: f64| c + (r * r - (z - h / 2.0).powi(2)).sqrt())
}

/// The ring from `right` outside a square's outline to `left` inside it.
fn ring(half: f64, left: f64, right: f64) -> Profile {
    Profile { outer: Wire::rect_centered(2.0 * (half + right), 2.0 * (half + right)), holes: vec![Wire::rect_centered(2.0 * (half - left), 2.0 * (half - left)).reversed()] }
}

#[test]
fn guides_along_a_wall() {
    let h = 30.0;
    let drawn = Wire::rect_centered(20.0, 20.0);
    let (rib, out) = bow(10.0 * SQRT_2, h, 3.0);
    let half = |z: f64| out(z) / SQRT_2;
    for (left, right) in [(1.0, 0.0), (0.0, 1.5), (0.5, 0.5)] {
        let wall = ring(10.0, left, right);
        let sections = [Section::Outline(&wall, at(0.0)), Section::Outline(&wall, at(h))];
        let walls = Walls { drawn: vec![(&drawn, at(0.0)), (&drawn, at(h))], left, right };
        let options = LoftOptions { guides: (0..4).map(|k| (&rib, upright(PI / 4.0 + PI / 2.0 * k as f64))).collect(), ..Default::default() };
        let made = loft_walls(&sections, &walls, &options, 1).unwrap_or_else(|e| panic!("{left} {right}: {e}"));
        close(solid(&made), simpson(|z| 4.0 * ((half(z) + right).powi(2) - (half(z) - left).powi(2)), 0.0, h), &format!("a wall {left} in and {right} out"));
    }
    // From 20 square to 30, thicker at neither end: the way off the corner stays the same.
    let big = Wire::rect_centered(30.0, 30.0);
    let (small_wall, big_wall) = (ring(10.0, 1.0, 0.0), ring(15.0, 1.0, 0.0));
    let s = Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], [(10.0, 0.0), (10.0, 15.0), (15.0, 15.0), (15.0, h)].iter().map(|p| v3(p.0 * SQRT_2, p.1, 0.0)).collect(), vec![1.0; 4]).unwrap();
    let rib = PathBuilder::new(v2(10.0 * SQRT_2, 0.0)).spline_to(s).open();
    let options = LoftOptions { guides: (0..4).map(|k| (&rib, upright(PI / 4.0 + PI / 2.0 * k as f64))).collect(), start: LoftEnd::Normal(1.0), end: LoftEnd::Normal(1.0), ..Default::default() };
    let made = loft_walls(&[Section::Outline(&small_wall, at(0.0)), Section::Outline(&big_wall, at(h))], &Walls { drawn: vec![(&drawn, at(0.0)), (&big, at(h))], left: 1.0, right: 0.0 }, &options, 1).unwrap();
    let area = |t: f64| {
        let s = 1.0 - t;
        let w = 10.0 * s * s * s + 30.0 * s * s * t + 45.0 * s * t * t + 15.0 * t * t * t;
        4.0 * (w * w - (w - 1.0) * (w - 1.0)) * h * 1.5 * (s * s + t * t)
    };
    close(solid(&made), simpson(area, 0.0, 1.0), "a wall that widens");
}

#[test]
fn guides_along_an_open_wall() {
    // A line 20 long, its wall 0.5 each side, along guides at both its ends.
    let h = 30.0;
    let line = PathBuilder::new(v2(-10.0, 0.0)).line_to(v2(10.0, 0.0)).open();
    let wall = Profile::new(Wire::rect_centered(20.0, 1.0));
    let (rib, out) = bow(10.0, h, 2.0);
    let options = LoftOptions { guides: vec![(&rib, upright(0.0)), (&rib, upright(PI))], ..Default::default() };
    let made = loft_walls(&[Section::Outline(&wall, at(0.0)), Section::Outline(&wall, at(h))], &Walls { drawn: vec![(&line, at(0.0)), (&line, at(h))], left: 0.5, right: 0.5 }, &options, 1).unwrap();
    close(solid(&made), simpson(|z| 2.0 * out(z), 0.0, h), "a bowed wall");
}
