//! Sheets trimmed by each other, joined, overlapped and taken from each other, against areas worked out by hand.

use coreshape::tess::open_only_at_boundary;
use coreshape::*;
use std::f64::consts::PI;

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

fn plate(x: f64, y: f64, w: f64, h: f64, f: &Frame, id: u32) -> Body {
    fill(&Profile::new(Wire::rect(x, y, w, h)), f, id).unwrap()
}

/// A plate standing on edge, at `x`, from `y0` to `y1` and `z0` to `z1`, facing +x.
fn wall(x: f64, y0: f64, y1: f64, z0: f64, z1: f64, f: &Frame, id: u32) -> Body {
    let own = f.compose(&Frame { origin: v3(x, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z, z: Vec3::X });
    fill(&Profile::new(Wire::rect(y0, z0, y1 - y0, z1 - z0)), &own, id).unwrap()
}

#[test]
fn two_crossing_plates_trimmed_four_ways() {
    let f = turned();
    let a = plate(0.0, 0.0, 10.0, 6.0, &f, 1);
    let b = wall(4.0, 0.0, 6.0, -3.0, 5.0, &f, 2);
    // `a` faces up, `b` toward +x.
    for (front, want) in [([true, true], 6.0 * 6.0 + 6.0 * 5.0), ([true, false], 6.0 * 6.0 + 6.0 * 3.0), ([false, true], 4.0 * 6.0 + 6.0 * 5.0), ([false, false], 4.0 * 6.0 + 6.0 * 3.0)] {
        let out = mutual_trim(&a, &b, front).unwrap();
        sound(&out);
        near(area(&out), want, &format!("{front:?}"));
        assert_eq!((out.faces.len(), out.shells.len(), out.edges.len()), (2, 1, 7));
        let mut tags: Vec<u32> = out.faces.iter().map(|x| x.tag.feature).collect();
        tags.sort_unstable();
        assert_eq!(tags, [1, 2]);
    }
    // A wider wall reaches past the plate: the plate only slits it.
    let wide = wall(4.0, -1.0, 7.0, -3.0, 5.0, &f, 2);
    let e = mutual_trim(&a, &wide, [true, true]).unwrap_err().to_string();
    assert!(e.contains("partway"), "{e}");
    let off = wall(40.0, 0.0, 6.0, -3.0, 5.0, &f, 2);
    let e = mutual_trim(&a, &off, [true, true]).unwrap_err().to_string();
    assert!(e.contains("don't meet"), "{e}");
}

#[test]
fn a_tube_and_a_plate_trimmed_by_each_other() {
    let f = turned();
    let plate = plate(-10.0, -10.0, 20.0, 20.0, &f, 1);
    let tube = extrude_open(&Wire::circle(v2(0.0, 0.0), 3.0), &f.compose(&Frame::translation(v3(0.0, 0.0, -4.0))), 10.0, 2).unwrap();
    // The tube faces out, so the plate outside it is in front of it.
    let out = mutual_trim(&plate, &tube, [true, true]).unwrap();
    sound(&out);
    near(area(&out), 400.0 - 9.0 * PI + 6.0 * PI * 6.0, "flange");
    let cup = mutual_trim(&plate, &tube, [false, false]).unwrap();
    sound(&cup);
    near(area(&cup), 9.0 * PI + 6.0 * PI * 4.0, "cup");
}

#[test]
fn overlapping_plates() {
    let f = turned();
    let a = plate(0.0, 0.0, 10.0, 6.0, &f, 1);
    let b = plate(7.0, 2.0, 8.0, 9.0, &f, 2);
    let shared = 3.0 * 4.0;
    let both = overlap_of_sheets(&a, &b).unwrap();
    sound(&both);
    near(area(&both), shared, "overlap");
    assert!(both.faces.iter().all(|x| x.tag.feature == 1));
    let less = subtract_sheet(&a, &b).unwrap();
    sound(&less);
    near(area(&less), 60.0 - shared, "less");
    let union = unite_sheets(&a, &b).unwrap();
    sound(&union);
    near(area(&union), 60.0 + 72.0 - shared, "union");
    assert_eq!(union.shells.len(), 1);
    // Facing the other way makes no difference to what's shared, and the first says which way the result faces.
    let over = turned_over(&b);
    near(area(&overlap_of_sheets(&a, &over).unwrap()), shared, "turned over");
    let u = unite_sheets(&a, &over).unwrap();
    near(area(&u), 120.0, "union turned over");
    let up = f.dir_to_world(Vec3::Z);
    assert!(u.faces.iter().all(|x| x.outward_normal(Vec3::ZERO).dot(up) > 0.99) || u.faces.iter().all(|x| x.outward_normal(Vec3::ZERO).dot(up) < -0.99));
    // One inside the other, and one on itself.
    let small = plate(2.0, 2.0, 3.0, 2.0, &f, 3);
    near(area(&subtract_sheet(&a, &small).unwrap()), 54.0, "a hole");
    near(area(&unite_sheets(&a, &small).unwrap()), 60.0, "nothing new");
    near(area(&overlap_of_sheets(&small, &a).unwrap()), 6.0, "all of it");
    assert!(subtract_sheet(&small, &a).unwrap().faces.is_empty());
    assert!(subtract_sheet(&a, &a).unwrap().faces.is_empty());
    near(area(&unite_sheets(&a, &a).unwrap()), 60.0, "itself");
}

#[test]
fn curved_sheets_overlap_too() {
    let f = turned();
    let panel = |a0: f64, a1: f64, z: f64, h: f64, id: u32| extrude_open(&Wire { segs: vec![Seg { geom: SegGeom::Arc { center: v2(0.0, 0.0), radius: 5.0, a0, a1 }, id: 0 }] }, &f.compose(&Frame::translation(v3(0.0, 0.0, z))), h, id).unwrap();
    let (a, b) = (panel(0.0, 2.0, 0.0, 6.0, 1), panel(1.2, 3.0, 2.0, 7.0, 2));
    let shared = 5.0 * 0.8 * 4.0;
    near(area(&overlap_of_sheets(&a, &b).unwrap()), shared, "overlap");
    near(area(&subtract_sheet(&a, &b).unwrap()), 60.0 - shared, "less");
    let u = unite_sheets(&a, &b).unwrap();
    sound(&u);
    near(area(&u), 60.0 + 63.0 - shared, "union");
}

#[test]
fn what_meets_at_its_boundary_is_sewn_and_what_doesnt_stays_apart() {
    let f = turned();
    let a = plate(0.0, 0.0, 10.0, 6.0, &f, 1);
    let corner = wall(10.0, 0.0, 6.0, 0.0, 5.0, &f, 2);
    let l = unite_sheets(&a, &corner).unwrap();
    sound(&l);
    near(area(&l), 90.0, "an L");
    assert_eq!((l.shells.len(), l.boundary_edges().len()), (1, 6));
    let far = plate(20.0, 0.0, 2.0, 2.0, &f, 3);
    let apart = unite_sheets(&a, &far).unwrap();
    sound(&apart);
    assert_eq!(apart.shells.len(), 2);
    near(area(&apart), 64.0, "apart");
    assert!(overlap_of_sheets(&a, &far).unwrap().faces.is_empty());
    near(area(&subtract_sheet(&a, &far).unwrap()), 60.0, "nothing off");
}

#[test]
fn what_has_no_meaning_as_a_sheet_is_refused() {
    let f = turned();
    let a = plate(0.0, 0.0, 10.0, 6.0, &f, 1);
    // Right through, ending on it, and ending partway across it.
    for (z0, y1) in [(-3.0, 6.0), (0.0, 6.0), (-3.0, 3.0), (0.0, 3.0)] {
        let b = wall(4.0, 0.0, y1, z0, 5.0, &f, 2);
        let e = unite_sheets(&a, &b).unwrap_err().to_string();
        assert!(e.contains("faces along one edge"), "{z0} {y1}: {e}");
    }
    let b = wall(4.0, 0.0, 6.0, -3.0, 5.0, &f, 2);
    assert!(overlap_of_sheets(&a, &b).unwrap_err().to_string().contains("only a curve in common"));
    assert!(subtract_sheet(&a, &b).unwrap_err().to_string().contains("same sheet"));
    let solid = box_solid(&f, 1.0, 1.0, 1.0, 5).unwrap();
    assert!(unite_sheets(&a, &solid).is_err() && mutual_trim(&solid, &a, [true, true]).is_err());
    // The Booleans of solids still refuse sheets.
    assert!(union(&a, &b).is_err() && subtract(&a, &b).is_err() && intersect(&a, &b).is_err());
}
