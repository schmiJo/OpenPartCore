//! A sheet moved off itself, against formulas for its area.

use coreshape::tess::open_only_at_boundary;
use coreshape::*;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

fn area(b: &Body) -> f64 {
    mass_properties(b).area
}

fn near(a: f64, b: f64, what: &str) {
    assert!((a - b).abs() < 1e-6 * b.abs().max(1.0), "{what}: {a} isn't {b}, off by {:.2e}", a - b);
}

fn sound(b: &Body) {
    assert!(b.sheet);
    validate(b).unwrap();
    let m = tessellate(b, &TessParams::for_size(b.aabb().diagonal())).unwrap();
    assert!(open_only_at_boundary(b, &m));
}

fn turned() -> Frame {
    Frame::new(v3(1.0, -2.0, 3.0), v3(0.3, 0.5, 1.0), v3(1.0, 0.2, 0.0))
}

fn line(a: Vec2, b: Vec2, id: u32) -> Seg {
    Seg { geom: SegGeom::Line { a, b }, id }
}

fn arc(center: Vec2, radius: f64, a0: f64, a1: f64, id: u32) -> Seg {
    Seg { geom: SegGeom::Arc { center, radius, a0, a1 }, id }
}

fn open(segs: Vec<Seg>, h: f64) -> Body {
    extrude_open(&Wire { segs }, &turned(), h, 1).unwrap()
}

/// Out by `d` and back again, which has to give the sheet it started as.
fn there_and_back(b: &Body, d: f64) -> Body {
    let out = offset_sheet(b, d).unwrap_or_else(|e| panic!("{d}: {e}"));
    sound(&out);
    let back = offset_sheet(&out, -d).unwrap();
    near(area(&back), area(b), "back");
    for v in b.boundary_edges().into_iter().map(|e| b.vertices[b.edges[e].v0]) {
        assert!(back.edges.iter().any(|e| e.curve.closest(v, e.t0, e.t1).1 < 1e-6), "the corner {v:?} didn't come back");
    }
    // A face that comes to more than half a turn is two, of the same name.
    let names = |b: &Body| -> std::collections::BTreeSet<(u32, u32)> { b.faces.iter().map(|f| (f.tag.feature, f.tag.slot)).collect() };
    assert_eq!(names(&out), names(b));
    out
}

#[test]
fn single_faces() {
    let f = turned();
    let p = fill(&Profile::new(Wire::rect(0.0, 0.0, 10.0, 6.0)).with_hole(Wire::circle(v2(5.0, 3.0), 2.0).reversed()), &f, 1).unwrap();
    let up = there_and_back(&p, 3.0);
    near(area(&up), 60.0 - 4.0 * PI, "plate");
    let n = p.faces[0].outward_normal(Vec3::ZERO);
    for (a, b) in p.vertices.iter().zip(&up.vertices) {
        assert!((*a + n * 3.0).dist(*b) < 1e-9);
    }
    let tube = extrude_open(&Wire::circle(v2(0.0, 0.0), 4.0), &f, 10.0, 1).unwrap();
    let sign = tube.faces[0].outward_normal(tube.edges[0].eval_mid()).dot(tube.edges[0].eval_mid() - f.origin).signum();
    near(area(&there_and_back(&tube, sign)), TAU * 5.0 * 10.0, "tube");
    near(area(&there_and_back(&tube, -sign)), TAU * 3.0 * 10.0, "tube in");
    assert!(offset_sheet(&tube, -4.5 * sign).is_err());
    // A cone's rims go along its normals: its slant stays 5, and each radius goes out by 0.8.
    let cone = revolve_open(&Wire { segs: vec![line(v2(3.0, 0.0), v2(6.0, 4.0), 0)] }, &f, TAU, 1).unwrap();
    let grown: Vec<f64> = [1.0, -1.0].iter().map(|d| area(&there_and_back(&cone, *d))).collect();
    near(grown[0].max(grown[1]), PI * (3.8 + 6.8) * 5.0, "cone out");
    near(grown[0].min(grown[1]), PI * (2.2 + 5.2) * 5.0, "cone in");
    let cap = revolve_open(&Wire { segs: vec![arc(v2(0.0, 0.0), 6.0, 0.4, PI / 2.0, 0)] }, &f, TAU, 1).unwrap();
    let grown: Vec<f64> = [1.0, -1.0].iter().map(|d| area(&there_and_back(&cap, *d))).collect();
    near(grown[0].max(grown[1]), area(&cap) * 49.0 / 36.0, "cap");
}

#[test]
fn a_fold_stays_sharp_and_smooth_runs_stay_smooth() {
    // An L: moving it takes one panel longer and the other too, or both shorter.
    let l = open(vec![line(v2(0.0, 0.0), v2(10.0, 0.0), 0), line(v2(10.0, 0.0), v2(10.0, 7.0), 1)], 5.0);
    let mut got: Vec<f64> = [1.0, -1.0].iter().map(|d| area(&there_and_back(&l, *d))).collect();
    got.sort_by(f64::total_cmp);
    near(got[0], 15.0 * 5.0, "in");
    near(got[1], 19.0 * 5.0, "out");
    // Moved past what there is of it.
    assert!([7.5, -7.5].iter().any(|d| offset_sheet(&l, *d).is_err()));
    // A line running into an arc.
    let s = open(vec![line(v2(0.0, 0.0), v2(10.0, 0.0), 0), arc(v2(10.0, 4.0), 4.0, -PI / 2.0, 0.0, 1)], 5.0);
    let mut got: Vec<f64> = [1.0, -1.0].iter().map(|d| area(&there_and_back(&s, *d))).collect();
    got.sort_by(f64::total_cmp);
    near(got[0], (10.0 + 1.5 * PI) * 5.0, "smooth in");
    near(got[1], (10.0 + 2.5 * PI) * 5.0, "smooth out");
    // A zigzag, and an arc meeting a line at an angle.
    let z = open(vec![line(v2(0.0, 0.0), v2(5.0, 4.0), 0), line(v2(5.0, 4.0), v2(10.0, 0.0), 1), line(v2(10.0, 0.0), v2(15.0, 4.0), 2)], 5.0);
    near(area(&there_and_back(&z, 0.7)), area(&z), "a zigzag's folds make up for each other");
    let c = open(vec![line(v2(-9.0, 2.0), v2(-5.0, 0.0), 0), arc(v2(0.0, 0.0), 5.0, PI, TAU, 1)], 5.0);
    there_and_back(&c, 0.5);
    there_and_back(&c, -0.5);
}

#[test]
fn a_box_without_its_lid() {
    let f = turned();
    let solid = box_solid(&f, 10.0, 8.0, 6.0, 1).unwrap();
    let top = f.dir_to_world(Vec3::Z);
    let rest: Vec<usize> = (0..6).filter(|i| solid.faces[*i].outward_normal(Vec3::ZERO).dot(top) < 0.9).collect();
    let tray = coreshape::sheet::sheet_from_faces(&solid, &rest).unwrap();
    let out = there_and_back(&tray, 1.0);
    near(area(&out), 12.0 * 10.0 + 2.0 * (12.0 + 10.0) * 7.0, "bigger");
    near(area(&there_and_back(&tray, -1.0)), 8.0 * 6.0 + 2.0 * (8.0 + 6.0) * 5.0, "smaller");
    assert!(offset_sheet(&tray, -4.0).is_err());
}

#[test]
fn curves_and_the_folds_between_them() {
    let wave = Spline::through(&[v3(-6.0, 0.0, 0.0), v3(-2.0, 1.0, 0.0), v3(2.0, -1.0, 0.0), v3(6.0, 0.0, 0.0)]).unwrap();
    let (t0, t1) = wave.domain();
    let turn = |t: f64| {
        let d = wave.derivative(t);
        d.y.atan2(d.x)
    };
    let bent = turn(t1) - turn(t0);
    let s = open(vec![Seg { geom: SegGeom::Spline(Arc::new(wave.clone())), id: 0 }], 5.0);
    let d = 0.4;
    let sum = area(&there_and_back(&s, d)) + area(&there_and_back(&s, -d));
    near(sum, 2.0 * wave.length(t0, t1) * 5.0, "either side makes up for the other");
    // A curve's parallel is longer or shorter by its turning.
    let out = area(&there_and_back(&s, d));
    near((out - area(&s)).abs(), (bent * d * 5.0).abs(), "by its turning");
    // With a wall standing at its end, at a fold it has to be carried on to.
    let fold = open(vec![Seg { geom: SegGeom::Spline(Arc::new(wave)), id: 0 }, line(v2(6.0, 0.0), v2(7.0, 5.0), 1)], 5.0);
    there_and_back(&fold, 0.4);
    there_and_back(&fold, -0.4);
}

#[test]
fn a_slanted_boundary_parts_at_a_fold() {
    let l = open(vec![line(v2(0.0, 0.0), v2(10.0, 0.0), 0), line(v2(10.0, 0.0), v2(10.0, 7.0), 1)], 5.0);
    let f = turned();
    let cut = trim_sheet_by_plane(&l, f.point(0.0, 0.0, 3.0), f.dir_to_world(v3(0.2, 0.1, 1.0)), Keep::Inside).unwrap();
    let out = offset_sheet(&cut, 0.5).unwrap();
    sound(&out);
    // Every point of a face is that far from where it was.
    for face in &out.faces {
        let old = cut.faces.iter().find(|g| g.tag == face.tag).unwrap();
        for c in face.loops.iter().flatten() {
            assert!((old.surface.sdf(out.coedge_point(*c, 0.5)).abs() - 0.5).abs() < 1e-7);
        }
    }
}

#[test]
fn solids_are_refused_here() {
    let solid = box_solid(&Frame::WORLD, 1.0, 1.0, 1.0, 1).unwrap();
    assert!(offset_sheet(&solid, 0.1).is_err());
}
