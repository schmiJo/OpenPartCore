//! Lofts between open curves along guides, to a point, round in a ring and with set ends. Areas and points are held against
//! formulas worked out here: Coons patches, cylinders, cones, rings, flat pieces.

use coreshape::boolean::classify::{FaceLoc, Index};
use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::surface::Surface;
use coreshape::*;
use std::f64::consts::{PI, TAU};

fn at(z: f64) -> Frame {
    Frame { origin: v3(0.0, 0.0, z), ..Frame::WORLD }
}

fn close(got: f64, want: f64, what: &str) {
    println!("{what}: {got} wanted {want} (relative {:.1e})", (got - want) / want);
    assert!((got - want).abs() < 1e-7 * want.abs(), "{what}: {got} against {want}");
}

/// Its area, once it's valid, and its mesh open only at its boundary and of the same area.
fn sheet_area(b: &Body) -> f64 {
    validate(b).unwrap();
    assert!(b.sheet);
    let area = mass_properties(b).area;
    let mesh = tessellate(b, &TessParams { chord: 1e-3, angle: 0.05 }).unwrap();
    let meshed: f64 = mesh.triangles.iter().map(|t| { let [p, q, r] = t.map(|i| mesh.positions[i as usize]); (q - p).cross(r - p).norm() / 2.0 }).sum();
    assert!((meshed - area).abs() < 3e-3 * area, "mesh {meshed} against {area}");
    area
}

/// How far a point is off a body's nearest face.
fn off(b: &Body, p: Vec3) -> f64 {
    let index = Index::new(b);
    (0..b.faces.len())
        .filter(|&f| index.locate_on_face(f, b.faces[f].surface.project(p), 1e-6) != FaceLoc::Outside)
        .map(|f| b.faces[f].surface.sdf(p).abs())
        .fold(f64::INFINITY, f64::min)
}

/// How far a point is off the nearest edge a sheet ends at.
fn off_side(b: &Body, p: Vec3) -> f64 {
    let mut uses = vec![0; b.edges.len()];
    for c in b.faces.iter().flat_map(|f| f.loops.iter().flatten()) {
        uses[c.edge] += 1;
    }
    (0..b.edges.len()).filter(|&e| uses[e] == 1).map(|e| { let x = &b.edges[e]; let t = x.curve.closest(p, x.t0, x.t1).1; t }).fold(f64::INFINITY, f64::min)
}

fn simpson2(f: impl Fn(f64, f64) -> f64, n: usize) -> f64 {
    let w = |i: usize| if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 };
    let h = 1.0 / n as f64;
    (0..=n).flat_map(|i| (0..=n).map(move |j| (i, j))).map(|(i, j)| w(i) * w(j) * f(i as f64 * h, j as f64 * h)).sum::<f64>() * h * h / 9.0
}

/// The area of a surface given as a formula, by its slopes taken from differences.
fn area_of(s: &dyn Fn(f64, f64) -> Vec3, n: usize) -> f64 {
    let e = 1e-4;
    // Fourth-order differences, good for a little past 0 and 1, where the formulas go on.
    let slope = |f: &dyn Fn(f64) -> Vec3| (f(-2.0 * e) - f(2.0 * e) + (f(e) - f(-e)) * 8.0) / (12.0 * e);
    simpson2(|u, v| slope(&|d| s(u + d, v)).cross(slope(&|d| s(u, v + d))).norm(), n)
}

fn line(a: (f64, f64), b: (f64, f64)) -> Wire {
    PathBuilder::new(v2(a.0, a.1)).line_to(v2(b.0, b.1)).open()
}

fn cubic(p: [(f64, f64); 4]) -> Wire {
    let s = Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], p.iter().map(|q| v3(q.0, q.1, 0.0)).collect(), vec![1.0; 4]).unwrap();
    PathBuilder::new(v2(p[0].0, p[0].1)).spline_to(s).open()
}

fn bezier(p: &[Vec3; 4], t: f64) -> Vec3 {
    let s = 1.0 - t;
    p[0] * (s * s * s) + p[1] * (3.0 * s * s * t) + p[2] * (3.0 * s * t * t) + p[3] * (t * t * t)
}

/// The plane y = `y`, its x along x and its y up z.
fn wall_y(y: f64) -> Frame {
    Frame { origin: v3(0.0, y, 0.0), x: Vec3::X, y: Vec3::Z, z: -Vec3::Y }
}

/// The plane x = `x`, its x along y and its y up z.
fn wall_x(x: f64) -> Frame {
    Frame { origin: v3(x, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z, z: Vec3::X }
}

/// A plane through the z axis, its x out at `angle` and its y up.
fn upright(angle: f64) -> Frame {
    let x = v3(angle.cos(), angle.sin(), 0.0);
    Frame { origin: Vec3::ZERO, x, y: Vec3::Z, z: x.cross(Vec3::Z) }
}

fn half_circle(r: f64) -> Wire {
    PathBuilder::new(v2(r, 0.0)).arc_to(v2(-r, 0.0), v2(0.0, 0.0), true).open()
}

fn along<'a>(curves: &'a [(Wire, Frame)], guides: &'a [(Wire, Frame)], options: LoftOptions<'a>) -> Result<Body> {
    let sections: Vec<OpenSection> = curves.iter().map(|(w, f)| OpenSection::Curve(w, *f)).collect();
    loft_open_through(&sections, &LoftOptions { guides: guides.iter().map(|(w, f)| (w, *f)).collect(), ..options }, 1)
}

/// Two curves on the planes y = 0 and y = 30, their ends 40 apart, and rails from end to end on x = 0 and x = 40, with the
/// Coons patch they bound.
struct Patchwork {
    curves: Vec<(Wire, Frame)>,
    rails: Vec<(Wire, Frame)>,
}

const C0: [(f64, f64); 4] = [(0.0, 0.0), (10.0, 9.0), (28.0, 6.0), (40.0, 2.0)];
const C1: [(f64, f64); 4] = [(0.0, 3.0), (14.0, -5.0), (25.0, 14.0), (40.0, 0.0)];
const G0: [(f64, f64); 4] = [(0.0, 0.0), (8.0, 7.0), (20.0, 9.0), (30.0, 3.0)];
const G1: [(f64, f64); 4] = [(0.0, 2.0), (12.0, -6.0), (18.0, -3.0), (30.0, 0.0)];

fn patchwork() -> Patchwork {
    Patchwork { curves: vec![(cubic(C0), wall_y(0.0)), (cubic(C1), wall_y(30.0))], rails: vec![(cubic(G0), wall_x(0.0)), (cubic(G1), wall_x(40.0))] }
}

fn coons(u: f64, v: f64) -> Vec3 {
    let c = |p: [(f64, f64); 4], y: f64| p.map(|q| v3(q.0, y, q.1));
    let g = |p: [(f64, f64); 4], x: f64| p.map(|q| v3(x, q.0, q.1));
    let (c0, c1, g0, g1) = (c(C0, 0.0), c(C1, 30.0), g(G0, 0.0), g(G1, 40.0));
    let corners = (c0[0] * (1.0 - u) + c0[3] * u) * (1.0 - v) + (c1[0] * (1.0 - u) + c1[3] * u) * v;
    bezier(&c0, u) * (1.0 - v) + bezier(&c1, u) * v + bezier(&g0, v) * (1.0 - u) + bezier(&g1, v) * u - corners
}

#[test]
fn two_curves_and_two_rails_are_a_coons_patch() {
    let p = patchwork();
    let sheet = along(&p.curves, &p.rails, LoftOptions::default()).unwrap();
    assert_eq!((sheet.faces.len(), sheet.edges.len()), (1, 4));
    close(sheet_area(&sheet), area_of(&coons, 200), "a Coons patch");
    close(area_of(&coons, 400), 1282.35178398, "the area OpenCASCADE is checked against");
    for i in 0..=10 {
        for j in 0..=10 {
            let q = coons(i as f64 / 10.0, j as f64 / 10.0);
            assert!(off(&sheet, q) < 1e-9, "{q:?} is {} off", off(&sheet, q));
        }
        // Its sides are the rails.
        assert!(off_side(&sheet, coons(0.0, i as f64 / 10.0)) < 1e-10 && off_side(&sheet, coons(1.0, i as f64 / 10.0)) < 1e-10);
    }
    // Whichever way anything is drawn, and whichever rail comes first.
    let turned = Patchwork { curves: vec![(p.curves[0].0.clone(), p.curves[0].1), (p.curves[1].0.reversed(), p.curves[1].1)], rails: vec![(p.rails[1].0.reversed(), p.rails[1].1), (p.rails[0].0.clone(), p.rails[0].1)] };
    let same = along(&turned.curves, &turned.rails, LoftOptions::default()).unwrap();
    close(sheet_area(&same), mass_properties(&sheet).area, "drawn the other way");
    let normal = |b: &Body| b.faces[0].outward_normal(coons(0.5, 0.5));
    assert!(normal(&sheet).dist(normal(&same)) < 1e-9);
}

#[test]
fn rails_across_half_circles() {
    // Straight rails along the ends of two half circles leave the half cone it is without them.
    let curves = vec![(half_circle(10.0), at(0.0)), (half_circle(6.0), at(8.0))];
    let straight = |a: f64| (line((10.0, 0.0), (6.0, 8.0)), upright(a));
    let sheet = along(&curves, &[straight(0.0), straight(PI)], LoftOptions::default()).unwrap();
    close(sheet_area(&sheet), PI * 16.0 * 80f64.sqrt() / 2.0, "half a cone between rails");
    // Its sides are lines, whatever pace they're gone along at.
    assert_eq!(sheet.edges.iter().filter(|e| matches!(e.curve, coreshape::curve::Curve::Line { .. })).count(), 2);
    // Bent rails: each half circle's own shape is carried over, by how far along a rational curve's pieces the moves are shared.
    let (g0, g1) = ([(10.0, 0.0), (13.0, 2.0), (9.0, 5.0), (6.0, 8.0)], [(10.0, 0.0), (8.0, 3.0), (12.0, 6.0), (6.0, 8.0)]);
    let sheet = along(&curves, &[(cubic(g0), upright(0.0)), (cubic(g1), upright(PI))], LoftOptions::default()).unwrap();
    let want = |half: f64| {
        move |u: f64, v: f64| {
            let w = (PI / 4.0).cos();
            let b = [(1.0 - u) * (1.0 - u), 2.0 * u * (1.0 - u) * w, u * u];
            let (angle, share) = (|k: usize| PI / 2.0 * (half + [0.0, 0.5, 1.0][k]), |k: usize| (half + [0.0, 0.5, 1.0][k]) / 2.0);
            let sum = b[0] + b[1] + b[2];
            let on = (0..3).map(|k| v3(angle(k).cos(), angle(k).sin(), 0.0) * (b[k] * if k == 1 { 1.0 / w } else { 1.0 })).fold(Vec3::ZERO, |m, p| m + p) / sum;
            let s = (0..3).map(|k| b[k] * share(k)).sum::<f64>() / sum;
            let g = |p: [(f64, f64); 4], sign: f64| bezier(&p.map(|q| v3(sign * q.0, 0.0, q.1)), v) - v3(sign * (10.0 - 4.0 * v), 0.0, 8.0 * v);
            on * (10.0 - 4.0 * v) + v3(0.0, 0.0, 8.0 * v) + g(g0, 1.0) * (1.0 - s) + g(g1, -1.0) * s
        }
    };
    close(sheet_area(&sheet), area_of(&want(0.0), 200) + area_of(&want(1.0), 200), "half a cone, its sides bent");
    for i in 0..=12 {
        for half in [0.0, 1.0] {
            assert!(off(&sheet, want(half)(0.37, i as f64 / 12.0)) < 1e-9);
        }
    }
}

#[test]
fn lines_along_arcs_are_a_cylinder() {
    // Two lines along y, at the ends of a third of a circle, with that arc at both ends, in the middle, or anywhere.
    let r = 12.0;
    let angle = TAU / 3.0;
    let edge = |a: f64| (line((0.0, 0.0), (0.0, 20.0)), Frame { origin: v3(r * a.cos(), 0.0, r * a.sin()), x: v3(a.cos(), 0.0, a.sin()), y: Vec3::Y, z: v3(a.cos(), 0.0, a.sin()).cross(Vec3::Y) });
    let curves = vec![edge(0.3), edge(0.3 + angle)];
    let on = |a: f64| v2(r * a.cos(), r * a.sin());
    let arc = |y: f64| (PathBuilder::new(on(0.3)).arc_to(on(0.3 + angle), v2(0.0, 0.0), true).open(), wall_y(y));
    for ys in [vec![0.0, 20.0], vec![0.0], vec![20.0], vec![7.0], vec![5.0, 12.0], vec![0.0, 9.0, 20.0]] {
        let rails: Vec<_> = ys.iter().map(|y| arc(*y)).collect();
        let sheet = along(&curves, &rails, LoftOptions::default()).unwrap_or_else(|e| panic!("{ys:?}: {e}"));
        close(sheet_area(&sheet), r * angle * 20.0, &format!("a cylinder along arcs at {ys:?}"));
        // Every guide between the ends cuts a face.
        assert_eq!(sheet.faces.len(), 1 + ys.iter().filter(|y| **y > 0.0 && **y < 20.0).count());
        for k in 0..=20 {
            let a = 0.3 + angle * k as f64 / 20.0;
            assert!(off(&sheet, v3(r * a.cos(), 3.3, r * a.sin())) < 1e-9);
        }
    }
    // Drawn square to it, and leaving so: the arc is square to neither line's plane, being at 60 degrees to... its own radius.
    let set = along(&curves, &[arc(0.0), arc(20.0)], LoftOptions { start: LoftEnd::Normal(1.0), end: LoftEnd::Normal(1.0), ..Default::default() }).unwrap();
    close(sheet_area(&set), r * angle * 20.0, "a cylinder, leaving square");
}

#[test]
fn a_flat_sheet_with_arcs_for_sides_is_a_plane() {
    // 20 across and 10 high, each side an arc out by 2.
    let (h, sag) = (10.0, 2.0f64);
    let r = (h * h / 4.0 + sag * sag) / (2.0 * sag);
    let arc = |x: f64, s: f64| (PathBuilder::new(v2(x, 0.0)).arc_to(v2(x, h), v2(x + s * (sag - r), h / 2.0), s > 0.0).open(), Frame::WORLD);
    let base = |y: f64| (line((-10.0, 0.0), (10.0, 0.0)), wall_y(y));
    let sheet = along(&[base(0.0), base(h)], &[arc(-10.0, -1.0), arc(10.0, 1.0)], LoftOptions::default()).unwrap();
    let half = (h / 2.0 / r).asin();
    let segment = r * r * (half - half.sin() * half.cos());
    close(sheet_area(&sheet), 20.0 * h + 2.0 * segment, "flat, with round sides");
    assert_eq!(sheet.faces.len(), 1);
    assert!(matches!(sheet.faces[0].surface, Surface::Plane(_)));
    // A corner in the last side, or the first, which leaves the face whole and is a corner of its edge.
    for x in [10.0, -10.0] {
        let kinked = |at: f64| (if at == x { PathBuilder::new(v2(x, 0.0)).line_to(v2(1.3 * x, 4.0)).line_to(v2(x, h)).open() } else { line((at, 0.0), (at, h)) }, Frame::WORLD);
        let sheet = along(&[base(0.0), base(h)], &[kinked(-10.0), kinked(10.0)], LoftOptions::default()).unwrap();
        close(sheet_area(&sheet), 20.0 * h + 3.0 * h / 2.0, "flat, with a corner in one side");
        assert_eq!((sheet.faces.len(), sheet.edges.len(), sheet.vertices.len()), (1, 5, 5));
        assert!(sheet.edges.iter().all(|e| matches!(e.curve, coreshape::curve::Curve::Line { .. })));
    }
    // One side straight and the other round.
    let sheet = along(&[base(0.0), base(h)], &[(line((-10.0, 0.0), (-10.0, h)), Frame::WORLD), arc(10.0, 1.0)], LoftOptions::default()).unwrap();
    close(sheet_area(&sheet), 20.0 * h + segment, "flat, with one round side");
    // The straight side is a line, though the arc's weights change how fast it's gone along.
    assert_eq!(sheet.edges.iter().filter(|e| matches!(e.curve, coreshape::curve::Curve::Line { .. })).count(), 3);
    assert!(matches!(sheet.faces[0].surface, Surface::Plane(_)));
}

#[test]
fn a_crease_in_the_rails_splits_the_faces() {
    // Up 6 and out 3, then up 6 and back: two flat plates for each segment of the curves.
    let kink = |x: f64| (PathBuilder::new(v2(0.0, 0.0)).line_to(v2(3.0, 6.0)).line_to(v2(0.0, 12.0)).open(), wall_x(x));
    let base = |z: f64| (PathBuilder::new(v2(0.0, 0.0)).line_to(v2(8.0, 0.0)).line_to(v2(20.0, 0.0)).open(), at(z));
    let sheet = along(&[base(0.0), base(12.0)], &[kink(0.0), kink(20.0)], LoftOptions::default()).unwrap();
    close(sheet_area(&sheet), 2.0 * 20.0 * 45f64.sqrt(), "two plates");
    assert_eq!(sheet.faces.len(), 4);
    assert!(sheet.faces.iter().all(|f| matches!(f.surface, Surface::Plane(_))));
    // One rail kinked and the other straight: two twisted plates, with the crease running out at the straight one.
    let straight = (line((0.0, 0.0), (0.0, 12.0)), wall_x(20.0));
    let one = |z: f64| (line((0.0, 0.0), (20.0, 0.0)), at(z));
    let sheet = along(&[one(0.0), one(12.0)], &[kink(0.0), straight], LoftOptions::default()).unwrap();
    assert_eq!(sheet.faces.len(), 2);
    let half = |u: f64, v: f64| v3(20.0 * u, 3.0 * v * (1.0 - u), 6.0 * v);
    close(sheet_area(&sheet), 2.0 * area_of(&half, 100), "two twisted plates");
}

#[test]
fn smooth_rails_made_up_differently_leave_no_crease() {
    // Each rail goes straight up and then bends over, tangent, at a height and a radius of its own.
    let rail = |x: f64, up: f64, r: f64| (PathBuilder::new(v2(0.0, 0.0)).line_to(v2(0.0, up)).arc_to(v2(r, up + r), v2(r, up), false).line_to(v2(20.0, up + r)).open(), wall_x(x));
    let (a, b) = (rail(0.0, 5.0, 8.0), rail(30.0, 10.0, 4.0));
    let far = Frame { origin: v3(0.0, 20.0, 0.0), x: Vec3::X, y: Vec3::Z, z: -Vec3::Y };
    let curves = vec![(line((0.0, 0.0), (30.0, 0.0)), at(0.0)), (line((0.0, 13.0), (30.0, 14.0)), far)];
    let sheet = along(&curves, &[a, b], LoftOptions::default()).unwrap();
    sheet_area(&sheet);
    assert_eq!(sheet.faces.len(), 1, "a crease where a line runs smoothly into an arc");
    for k in 0..=10 {
        let s = PI / 2.0 * k as f64 / 10.0;
        assert!(off_side(&sheet, v3(0.0, 8.0 - 8.0 * s.cos(), 5.0 + 8.0 * s.sin())) < 1e-9);
        assert!(off_side(&sheet, v3(30.0, 4.0 - 4.0 * s.cos(), 10.0 + 4.0 * s.sin())) < 1e-9);
    }
}

#[test]
fn three_curves_along_rails() {
    // Through a curve partway along a smooth rail, without a crease there: the rail's own shape says where.
    let g = [(0.0, 0.0), (8.0, 7.0), (20.0, 9.0), (30.0, 3.0)];
    let on = |t: f64| bezier(&g.map(|q| v3(0.0, q.0, q.1)), t);
    let middle = on(0.4);
    let curve = |y: f64, z: f64, rise: f64| (cubic([(0.0, z), (12.0, z + rise), (28.0, z + rise), (40.0, z)]), wall_y(y));
    let curves = vec![curve(0.0, 0.0, 4.0), curve(middle.y, middle.z, 9.0), curve(30.0, 3.0, 2.0)];
    let sheet = along(&curves, &[(cubic(g), wall_x(0.0)), (cubic(g), wall_x(40.0))], LoftOptions::default()).unwrap();
    sheet_area(&sheet);
    assert_eq!(sheet.faces.len(), 1);
    for k in 0..=10 {
        let t = k as f64 / 10.0;
        assert!(off_side(&sheet, on(t)) < 1e-9 && off_side(&sheet, on(t) + Vec3::X * 40.0) < 1e-9);
        let c = bezier(&[(0.0, 0.0), (12.0, 9.0), (28.0, 9.0), (40.0, 0.0)].map(|q| v3(q.0, middle.y, middle.z + q.1)), t);
        assert!(off(&sheet, c) < 1e-9, "{c:?}");
    }
    // Leaving square at both ends too, along rails that do.
    let s = cubic([(0.0, 0.0), (0.0, 10.0), (5.0, 10.0), (5.0, 20.0)]);
    let lines = vec![(cubic([(0.0, 0.0), (10.0, 5.0), (30.0, 5.0), (40.0, 0.0)]), at(0.0)), (cubic([(0.0, 5.0), (10.0, 8.0), (30.0, 8.0), (40.0, 5.0)]), at(20.0))];
    let sheet = along(&lines, &[(s.clone(), wall_x(0.0)), (s, wall_x(40.0))], LoftOptions { start: LoftEnd::Normal(1.0), end: LoftEnd::Normal(1.0), ..Default::default() }).unwrap();
    sheet_area(&sheet);
    for (c, z) in [([(0.0, 0.0), (10.0, 5.0), (30.0, 5.0), (40.0, 0.0)], 0.0), ([(0.0, 5.0), (10.0, 8.0), (30.0, 8.0), (40.0, 5.0)], 20.0)] {
        for k in 1..10 {
            let p = bezier(&c.map(|q| v3(q.0, q.1, z)), k as f64 / 10.0);
            assert!(sheet.faces[0].outward_normal(p).z.abs() < 1e-7, "{p:?}");
        }
    }
}

#[test]
fn guides_that_dont_fit_are_refused_saying_where() {
    let p = patchwork();
    let why = |curves: &[(Wire, Frame)], guides: &[(Wire, Frame)], options: LoftOptions| along(curves, guides, options).unwrap_err().to_string();
    // Half a millimetre off the first curve's end.
    let missed = (cubic([(0.0, -0.5), (8.0, 7.0), (20.0, 9.0), (30.0, 3.0)]), wall_x(0.0));
    let said = why(&p.curves, &[missed, p.rails[1].clone()], LoftOptions::default());
    assert!(said.contains("guide 0 doesn't meet section 0's curve") && said.contains("(0.0000, 0.0000, -0.5000), it's 0.500000 away"), "{said}");
    // One that stops 4 short.
    let short = (line((0.0, 0.0), (26.0, 0.0)), wall_x(0.0));
    let said = why(&p.curves, &[short], LoftOptions::default());
    assert!(said.contains("doesn't reach section 1's plane") && said.contains("4.000000 from it, at (0.0000, 26.0000, 0.0000)"), "{said}");
    // Rails that swap ends: the sheet would cross itself, or turn over partway.
    let flat = vec![(line((0.0, 0.0), (40.0, 0.0)), wall_y(0.0)), (line((0.0, 0.0), (40.0, 0.0)), wall_y(30.0))];
    let cross = [(cubic([(0.0, 0.0), (60.0, 10.0), (60.0, 20.0), (0.0, 30.0)]), Frame::WORLD), (cubic([(40.0, 0.0), (-20.0, 10.0), (-20.0, 20.0), (40.0, 30.0)]), Frame::WORLD)];
    let said = why(&flat, &cross, LoftOptions::default());
    assert!(said.contains("folds over"), "{said}");
    let said = why(&flat, &[(line((0.0, 0.0), (5.0, 30.0)), Frame::WORLD)], LoftOptions::default());
    assert!(said.contains("partway"), "{said}");
    let said = why(&flat, &[(line((0.0, 0.0), (0.0, 30.0)), Frame::WORLD), (line((0.0, 0.0), (0.0, 30.0)), Frame::WORLD)], LoftOptions::default());
    assert!(said.contains("two meet it at one place"), "{said}");
}

#[test]
fn a_curve_goes_to_a_point() {
    let tip = v3(0.0, 0.0, 12.0);
    let arc = half_circle(5.0);
    let to = |start: LoftEnd, end: LoftEnd| LoftOptions { start, end, ..Default::default() };
    // Half a cone, up or down.
    let up = loft_open_through(&[OpenSection::Curve(&arc, at(0.0)), OpenSection::Point(tip)], &LoftOptions::default(), 1).unwrap();
    close(sheet_area(&up), PI * 5.0 * 13.0 / 2.0, "half a cone");
    let down = loft_open_through(&[OpenSection::Point(-tip), OpenSection::Curve(&arc, at(0.0))], &LoftOptions::default(), 1).unwrap();
    close(sheet_area(&down), PI * 5.0 * 13.0 / 2.0, "half a cone from its tip");
    let both = loft_open_through(&[OpenSection::Point(-tip), OpenSection::Curve(&arc, at(0.0)), OpenSection::Point(tip)], &LoftOptions::default(), 1).unwrap();
    // Through three, it's the parabola through them: a radius of 20 t (1 - t) at a height of 24 t - 12, a surface turned about.
    let want = |u: f64, v: f64| v3((PI * u).cos(), (PI * u).sin(), 0.0) * (20.0 * v * (1.0 - v)) + v3(0.0, 0.0, 24.0 * v - 12.0);
    close(sheet_area(&both), area_of(&want, 200), "a pod");
    // A bent line to a point: flat triangles.
    let bent = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(8.0, 0.0)).line_to(v2(8.0, 6.0)).open();
    let fan = loft_open_through(&[OpenSection::Curve(&bent, at(0.0)), OpenSection::Point(v3(0.0, 0.0, 6.0))], &LoftOptions::default(), 1).unwrap();
    close(sheet_area(&fan), 24.0 + 30.0, "two triangles");
    assert!(fan.faces.len() == 2 && fan.faces.iter().all(|f| matches!(f.surface, Surface::Plane(_))));
    // Rounded over, and square at its curve: a cubic turned about the axis, setting off and coming in as fast as going
    // straight there would, which for this curve's points is 13.
    let half = loft_open_through(&[OpenSection::Curve(&arc, at(0.0)), OpenSection::Point(tip)], &to(LoftEnd::Normal(1.0), LoftEnd::Round(1.0)), 1).unwrap();
    let side = [(5.0, 0.0), (5.0, 13.0 / 3.0), (13.0 / 3.0, 12.0), (0.0, 12.0)].map(|q| v3(q.0, 0.0, q.1));
    let turned = |u: f64, v: f64| { let p = bezier(&side, v); v3(p.x * (PI * u).cos(), p.x * (PI * u).sin(), p.z) };
    close(sheet_area(&half), area_of(&turned, 200), "half a dome");
    // Along three quarter circles to the tip: a quarter of a ball, near enough, and right through them.
    let rib = |a: f64| (PathBuilder::new(v2(5.0, 0.0)).arc_to(v2(0.0, 5.0), v2(0.0, 0.0), true).open(), upright(a));
    let ribs = [rib(0.0), rib(PI / 2.0), rib(PI)];
    let top = v3(0.0, 0.0, 5.0);
    let options = LoftOptions { guides: ribs.iter().map(|(w, f)| (w, *f)).collect(), end: LoftEnd::Round(1.0), ..Default::default() };
    let quarter = loft_open_through(&[OpenSection::Curve(&arc, at(0.0)), OpenSection::Point(top)], &options, 1).unwrap();
    let area = sheet_area(&quarter);
    // Between two ribs, a cubic turned about the axis, moved as far as the ribs are from it.
    let w = (PI / 4.0).cos();
    let quarter_of = |u: f64, v: f64| {
        let b = [(1.0 - u) * (1.0 - u), 2.0 * u * (1.0 - u) * w, u * u];
        let sum = b[0] + b[1] + b[2];
        let (e, s) = (v2(b[0] + b[1], b[1] + b[2]) / sum, (b[1] / 2.0 + b[2]) / sum);
        let (c, q) = ([(1.0 - v) * (1.0 - v), 2.0 * v * (1.0 - v) * w, v * v], 1.0 - v);
        let rib = v2(c[0] + c[1], c[1] + c[2]) * (5.0 / (c[0] + c[1] + c[2]));
        let pull = 50f64.sqrt();
        let r = 5.0 * q * q * q + 3.0 * q * q * v * (5.0 + (pull - 15.0) / 6.0) + 3.0 * q * v * v * (pull / 3.0);
        let z = 3.0 * q * q * v * 2.5 + 3.0 * q * v * v * 5.0 + 5.0 * v * v * v;
        let out = v2(1.0 - s, s) * (rib.x - r) + e * r;
        v3(out.x, out.y, z + rib.y - z)
    };
    close(area, 2.0 * area_of(&quarter_of, 200), "over three ribs");
    for a in [0.0, PI / 2.0, PI] {
        for k in 0..=10 {
            let (s, c) = (PI / 2.0 * k as f64 / 10.0).sin_cos();
            assert!(off(&quarter, v3(a.cos() * c, a.sin() * c, s) * 5.0) < 1e-9);
        }
    }
    let why = loft_open_through(&[OpenSection::Curve(&arc, at(0.0)), OpenSection::Point(tip)], &to(LoftEnd::Free, LoftEnd::Normal(1.0)), 1).unwrap_err().to_string();
    assert!(why.contains("rounded over instead"), "{why}");
}

#[test]
fn open_curves_round_in_a_ring() {
    // Lines out from the axis, with a circle at each end: a flat ring. Lines up beside it: a cylinder.
    let ring = |w: &Wire, n: usize, guides: &[(Wire, Frame)]| {
        let curves: Vec<(Wire, Frame)> = (0..n).map(|k| (if k % 2 == 1 { w.reversed() } else { w.clone() }, upright(TAU * k as f64 / n as f64))).collect();
        along(&curves, guides, LoftOptions { closed: true, ..Default::default() })
    };
    for n in [3, 4, 7] {
        let flat = ring(&line((6.0, 0.0), (10.0, 0.0)), n, &[(Wire::circle(v2(0.0, 0.0), 6.0), at(0.0)), (Wire::circle(v2(0.0, 0.0), 10.0), at(0.0))]).unwrap();
        close(sheet_area(&flat), PI * 64.0, "a flat ring");
        assert!(flat.faces.len() == 2 && flat.faces.iter().all(|f| matches!(f.surface, Surface::Plane(_))));
        let tube = ring(&line((10.0, 0.0), (10.0, 7.0)), n, &[(Wire::circle(v2(0.0, 0.0), 10.0), at(0.0)), (Wire::circle(v2(0.0, 0.0), 10.0), at(7.0))]).unwrap();
        close(sheet_area(&tube), TAU * 70.0, "a cylinder");
        let middle = ring(&line((10.0, 0.0), (10.0, 7.0)), n, &[(Wire::circle(v2(0.0, 0.0), 10.0), at(3.0))]).unwrap();
        close(sheet_area(&middle), TAU * 70.0, "a cylinder along one circle");
        // Spokes on their own, which turn as they go round: still flat, and matched inside to inside.
        let spokes = ring(&line((6.0, 0.0), (10.0, 0.0)), n, &[]).unwrap();
        let area = sheet_area(&spokes);
        assert!((area - PI * 64.0).abs() < 0.2 * area && spokes.faces.iter().all(|f| matches!(f.surface, Surface::Plane(_))), "{area}");
        // On their own, close to it, as a ring of outlines is.
        let loose = ring(&line((10.0, 0.0), (10.0, 7.0)), n, &[]).unwrap();
        let area = sheet_area(&loose);
        assert!((area - TAU * 70.0).abs() < 0.1 * area, "{area}");
    }
    // The same faces as the solid ring through the outlines they're part of.
    let arch = || PathBuilder::new(v2(10.0, 0.0)).arc_to(v2(6.0, 0.0), v2(8.0, 0.0), true);
    let whole = Profile::new(arch().close());
    let frames: Vec<Frame> = (0..6).map(|k| upright(TAU * k as f64 / 6.0)).collect();
    let solid = loft_through(&frames.iter().map(|f| Section::Outline(&whole, *f)).collect::<Vec<_>>(), &LoftOptions { closed: true, ..Default::default() }, 1).unwrap();
    let sheet = ring(&arch().open(), 6, &[]).unwrap();
    let flats: Vec<(Wire, Frame)> = frames.iter().map(|f| (line((6.0, 0.0), (10.0, 0.0)), *f)).collect();
    let floor = along(&flats, &[], LoftOptions { closed: true, ..Default::default() }).unwrap();
    close(sheet_area(&sheet), mass_properties(&solid).area - sheet_area(&floor), "an arch round a ring");
    // Half a turn in all as they go round: one side only.
    let twisted: Vec<(Wire, Frame)> = (0..8)
        .map(|k| {
            let a = PI * k as f64 / 8.0;
            (line((10.0 - 2.0 * a.cos(), -2.0 * a.sin()), (10.0 + 2.0 * a.cos(), 2.0 * a.sin())), upright(TAU * k as f64 / 8.0))
        })
        .collect();
    let why = along(&twisted, &[], LoftOptions { closed: true, ..Default::default() }).unwrap_err().to_string();
    assert!(why.contains("only one side"), "{why}");
}

#[test]
fn a_sheet_along_rails_can_be_thickened() {
    // Lines at the ends of a quarter circle, along it at both ends: a quarter of a tube.
    let post = |a: f64| (line((5.0, 0.0), (5.0, 20.0)), upright(a));
    let rail = |z: f64| (PathBuilder::new(v2(5.0, 0.0)).arc_to(v2(0.0, 5.0), v2(0.0, 0.0), true).open(), at(z));
    let sheet = along(&[post(0.0), post(PI / 2.0)], &[rail(0.0), rail(20.0)], LoftOptions::default()).unwrap();
    let out = sheet.faces[0].outward_normal(v3(3.0, 4.0, 5.0)).dot(v3(0.6, 0.8, 0.0)) > 0.0;
    let wall = thicken(&sheet, &[0], if out { 1.0 } else { -1.0 }, 2).unwrap();
    validate(&wall).unwrap();
    close(mass_properties(&wall).volume, PI / 4.0 * (36.0 - 25.0) * 20.0, "a quarter of a tube");
}

#[test]
fn random_curves_and_rails_are_the_coons_patches_they_bound() {
    // A small generator of its own, so that the cases stay the same.
    let mut state = 0x2545_F491_4F6C_DD1Du64;
    let mut next = |lo: f64, hi: f64| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        lo + (hi - lo) * (state >> 11) as f64 / (1u64 << 53) as f64
    };
    let (mut built, mut refused) = (0, 0);
    for case in 0..60 {
        let (w, d) = (next(10.0, 60.0), next(10.0, 60.0));
        let z: Vec<f64> = (0..4).map(|_| next(-6.0, 6.0)).collect();
        let mut curve = |len: f64, a: f64, b: f64| [(0.0, a), (len * next(0.15, 0.5), next(-15.0, 15.0)), (len * next(0.5, 0.85), next(-15.0, 15.0)), (len, b)];
        let (c0, c1, g0, g1) = (curve(w, z[0], z[1]), curve(w, z[2], z[3]), curve(d, z[0], z[2]), curve(d, z[1], z[3]));
        let made = along(&[(cubic(c0), wall_y(0.0)), (cubic(c1), wall_y(d))], &[(cubic(g0), wall_x(0.0)), (cubic(g1), wall_x(w))], LoftOptions::default());
        let sheet = match made {
            Ok(sheet) => sheet,
            Err(why) => {
                println!("{case}: {why}");
                refused += 1;
                continue;
            }
        };
        built += 1;
        assert_eq!(sheet.faces.len(), 1, "{case}");
        let c = |p: [(f64, f64); 4], y: f64| p.map(|q| v3(q.0, y, q.1));
        let g = |p: [(f64, f64); 4], x: f64| p.map(|q| v3(x, q.0, q.1));
        for i in 0..=5 {
            for j in 0..=5 {
                let (u, v) = (i as f64 / 5.0, j as f64 / 5.0);
                let corners = v3(w * u, d * v, (z[0] * (1.0 - u) + z[1] * u) * (1.0 - v) + (z[2] * (1.0 - u) + z[3] * u) * v);
                let p = bezier(&c(c0, 0.0), u) * (1.0 - v) + bezier(&c(c1, d), u) * v + bezier(&g(g0, 0.0), v) * (1.0 - u) + bezier(&g(g1, w), v) * u - corners;
                assert!(off(&sheet, p) < 1e-8, "{case}: {p:?} is {} off", off(&sheet, p));
            }
        }
    }
    println!("{built} built, {refused} refused");
    assert!(built >= 58, "{built} built, {refused} refused");
}

#[test]
fn past_its_guides_a_sheet_moves_as_the_nearest_does() {
    // Two lines 20 long, 30 apart, with different guides 5 and 12 along them: a strip carried straight across on each side.
    let (a, b) = ([(0.0, 0.0), (8.0, 7.0), (20.0, 9.0), (30.0, 0.0)], [(0.0, 0.0), (6.0, -5.0), (22.0, 3.0), (30.0, 0.0)]);
    let ends = vec![(line((0.0, 0.0), (20.0, 0.0)), wall_y(0.0)), (line((0.0, 0.0), (20.0, 0.0)), wall_y(30.0))];
    let sheet = along(&ends, &[(cubic(a), wall_x(5.0)), (cubic(b), wall_x(12.0))], LoftOptions::default()).unwrap();
    assert_eq!(sheet.faces.len(), 3);
    let on = |p: [(f64, f64); 4], x: f64, v: f64| bezier(&p.map(|q| v3(x, q.0, q.1)), v);
    for i in 0..=10 {
        let v = i as f64 / 10.0;
        for (p, x) in [(a, 0.0), (a, 2.0), (a, 5.0), (b, 12.0), (b, 17.0), (b, 20.0)] {
            assert!(off(&sheet, on(p, x, v)) < 1e-9, "{x} {v}");
        }
        assert!(off(&sheet, (on(a, 0.0, v) + on(b, 0.0, v)) * 0.5 + Vec3::X * 8.5) < 1e-9);
    }
    let strip = |p: [(f64, f64); 4], from: f64, to: f64| area_of(&|u, v| on(p, from + (to - from) * u, v), 200);
    close(sheet_area(&sheet), strip(a, 0.0, 5.0) + strip(b, 12.0, 20.0) + area_of(&|u, v| on(a, 5.0, v) * (1.0 - u) + on(b, 12.0, v) * u, 200), "three strips");
}

#[test]
fn a_rail_along_the_ends_says_which_ends_go_together() {
    // One line along x, and one that has turned most of the way round to it, both from the rail, however they're drawn.
    let rail = (line((0.0, 0.0), (0.0, 30.0)), Frame::WORLD);
    let first = line((0.0, 0.0), (40.0, 0.0));
    let second = line((0.0, 0.0), (-20.0, 30.0));
    let want = |u: f64, v: f64| v3(40.0 * u, 0.0, 0.0) * (1.0 - v) + v3(-20.0 * u, 0.0, 30.0 * u) * v;
    let want = |u: f64, v: f64| want(u, v) + Vec3::Y * (30.0 * v);
    for (a, b) in [(first.clone(), second.clone()), (first.clone(), second.reversed()), (first.reversed(), second.clone())] {
        let sheet = along(&[(a, wall_y(0.0)), (b, wall_y(30.0))], &[rail.clone()], LoftOptions::default()).unwrap();
        close(sheet_area(&sheet), area_of(&want, 200), "a twisted sheet on a rail");
        assert!(off(&sheet, want(0.7, 0.4)) < 1e-9);
    }
}
