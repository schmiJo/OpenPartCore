//! Fillets, chamfers and drafts on a sheet, deleting its faces, and thickening panels that meet at an angle.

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

fn line(a: Vec2, b: Vec2, id: u32) -> Seg {
    Seg { geom: SegGeom::Line { a, b }, id }
}

fn chain(points: &[Vec2], h: f64) -> Body {
    let segs = points.windows(2).enumerate().map(|(k, w)| line(w[0], w[1], k as u32)).collect();
    extrude_open(&Wire { segs }, &turned(), h, 1).unwrap()
}

fn folds(b: &Body) -> Vec<usize> {
    let uses = b.edge_uses();
    (0..b.edges.len()).filter(|e| uses[*e].len() == 2).collect()
}

fn ell() -> Body {
    chain(&[v2(0.0, 0.0), v2(10.0, 0.0), v2(10.0, 7.0)], 5.0)
}

#[test]
fn a_fold_rounded_and_cut_off() {
    let options = BlendOptions { propagate: true };
    for sheet in [ell(), turned_over(&ell())] {
        let r = 1.5;
        let round = fillet_sheet(&sheet, &folds(&sheet), r, options, 9).unwrap();
        sound(&round);
        near(area(&round), (17.0 - 2.0 * r + r * PI / 2.0) * 5.0, "fillet");
        assert_eq!(round.faces.len(), 3);
        assert_eq!(round.faces.iter().filter(|f| f.tag.feature == 9).count(), 1);
        // The faces that were there keep their names and the way they face.
        for f in &sheet.faces {
            let now = round.faces.iter().find(|g| g.tag == f.tag).unwrap();
            let p = f.surface.project(now.loops[0].iter().fold(Vec3::ZERO, |s, c| s + round.vertices[round.start_vertex(*c)]) / now.loops[0].len() as f64);
            assert!(now.outward_normal(p).dot(f.outward_normal(p)) > 0.999);
        }
        let flat = chamfer_sheet(&sheet, &folds(&sheet), 2.0, options, 9).unwrap();
        sound(&flat);
        near(area(&flat), (17.0 - 4.0 + 8f64.sqrt()) * 5.0, "chamfer");
        // Deleting either gives the fold back.
        for blended in [&round, &flat] {
            let f = blended.faces.iter().position(|f| f.tag.feature == 9).unwrap();
            let healed = delete_sheet_faces(blended, &[f]).unwrap();
            sound(&healed);
            near(area(&healed), 85.0, "healed");
            assert_eq!((healed.faces.len(), healed.edges.len()), (2, 7));
            let open = remove_faces(blended, &[f]).unwrap();
            sound(&open);
            assert_eq!(open.shells.len(), 2);
        }
    }
}

#[test]
fn folds_both_ways() {
    // Bent one way and then the other, both rounded at once.
    let z = chain(&[v2(0.0, 0.0), v2(10.0, 0.0), v2(10.0, 8.0), v2(20.0, 8.0)], 5.0);
    let out = fillet_sheet(&z, &folds(&z), 1.0, BlendOptions { propagate: true }, 9).unwrap();
    sound(&out);
    near(area(&out), (28.0 - 4.0 + PI) * 5.0, "both");
    let sets: Vec<(Vec<usize>, Radius)> = folds(&z).into_iter().zip([1.0, 2.0]).map(|(e, r)| (vec![e], Radius::Constant(r))).collect();
    let out = fillet_sheet_radii(&z, &sets, 9).unwrap();
    near(area(&out), (28.0 - 6.0 + 1.5 * PI) * 5.0, "one and two");
}

fn tray() -> Body {
    let f = turned();
    let solid = box_solid(&f, 10.0, 8.0, 6.0, 1).unwrap();
    let top = f.dir_to_world(Vec3::Z);
    let rest: Vec<usize> = (0..6).filter(|i| solid.faces[*i].outward_normal(Vec3::ZERO).dot(top) < 0.9).collect();
    sheet_from_faces(&solid, &rest).unwrap()
}

#[test]
fn a_tray_rounded_all_over() {
    let t = tray();
    let r = 1.0;
    let out = fillet_sheet(&t, &folds(&t), r, BlendOptions { propagate: true }, 9).unwrap();
    sound(&out);
    // Four upright quarter tubes, four along the bottom, and four eighths of a ball.
    let (w, d, h) = (10.0 - 2.0 * r, 8.0 - 2.0 * r, 6.0 - r);
    let want = w * d + 2.0 * (w + d) * h + PI / 2.0 * r * (4.0 * h + 2.0 * (w + d)) + 2.0 * PI * r * r;
    near(area(&out), want, "tray");
}

#[test]
fn edges_that_cant_be_blended_say_why() {
    let l = ell();
    let rim = l.boundary_edges()[0];
    let e = fillet_sheet(&l, &[rim], 1.0, BlendOptions { propagate: true }, 9).unwrap_err().to_string();
    assert!(e.contains("boundary"), "{e}");
    assert!(fillet_sheet(&l, &folds(&l), 8.0, BlendOptions { propagate: true }, 9).is_err());
    assert!(fillet_sheet(&l, &[], 1.0, BlendOptions { propagate: true }, 9).is_err());
}

#[test]
fn faces_inside_a_sheet_heal_and_flaps_dont() {
    // A plate with a raised square in it: a sheet of the top of a solid.
    let f = turned();
    let slab = box_solid(&f, 20.0, 20.0, 2.0, 1).unwrap();
    let boss = box_solid(&f.compose(&Frame::translation(v3(5.0, 5.0, 2.0))), 6.0, 6.0, 3.0, 2).unwrap();
    let solid = union(&slab, &boss).unwrap();
    let up = f.dir_to_world(Vec3::Z);
    let own: Vec<usize> = (0..solid.faces.len()).filter(|i| solid.faces[*i].tag.feature == 2 || solid.faces[*i].outward_normal(Vec3::ZERO).dot(up) > 0.9).collect();
    let sheet = sheet_from_faces(&solid, &own).unwrap();
    near(area(&sheet), 400.0 + 4.0 * 18.0, "with the boss");
    let boss: Vec<usize> = (0..sheet.faces.len()).filter(|i| sheet.faces[*i].tag.feature == 2).collect();
    let flat = delete_sheet_faces(&sheet, &boss).unwrap();
    sound(&flat);
    near(area(&flat), 400.0, "without");
    let open = remove_faces(&sheet, &boss).unwrap();
    near(area(&open), 400.0 - 36.0, "with a hole");
    let l = ell();
    let e = delete_sheet_faces(&l, &[0]).unwrap_err().to_string();
    assert!(e.contains("leaving the gap open"), "{e}");
    near(area(&remove_faces(&l, &[0]).unwrap()), 35.0, "one panel");
    assert!(delete_sheet_faces(&l, &[0, 1]).is_err());
    // A panel between two that stand side by side has nothing to close toward either.
    let u = chain(&[v2(0.0, 6.0), v2(0.0, 0.0), v2(8.0, 0.0), v2(8.0, 6.0)], 5.0);
    assert!(delete_sheet_faces(&u, &[1]).is_err());
    // A solid without a face is a sheet.
    let open = remove_faces(&slab, &[0]).unwrap();
    sound(&open);
}

#[test]
fn a_strip_between_curved_neighbours() {
    // Two walls leaning in, cut off across the top: they meet at a ridge.
    let w = chain(&[v2(0.0, 0.0), v2(3.0, 6.0), v2(7.0, 6.0), v2(10.0, 0.0)], 5.0);
    let healed = delete_sheet_faces(&w, &[1]).unwrap();
    sound(&healed);
    near(area(&healed), 2.0 * 125f64.sqrt() * 5.0, "a ridge");
}

#[test]
fn panels_tapered() {
    let t = tray();
    let f = turned();
    let up = f.dir_to_world(Vec3::Z);
    let walls: Vec<usize> = (0..t.faces.len()).filter(|i| t.faces[*i].outward_normal(Vec3::ZERO).dot(up).abs() < 0.1).collect();
    assert_eq!(walls.len(), 4);
    let a = 5f64.to_radians();
    for sign in [1.0, -1.0] {
        let out = draft_sheet(&t, &walls, up, f.origin, sign * a).unwrap();
        sound(&out);
        // The bottom stays, and each side leans in or out by the height's tangent.
        let lean = 6.0 * a.tan() * sign;
        let slant = 6.0 / a.cos();
        near(area(&out), 80.0 + 2.0 * (10.0 - lean + 8.0 - lean) * slant, "draft");
    }
}

/// A slot too narrow to be given a thickness inside, so whichever way its faces look decides which side the solid goes. Turned
/// over, and drafted by the opposite angle, it has to come out in the same place.
#[test]
fn a_narrow_slot_tapers_the_same_from_either_side() {
    let slot = chain(&[v2(0.0, 10.0), v2(0.0, 0.0), v2(1.0, 0.0), v2(1.0, 10.0)], 5.0);
    let f = turned();
    let up = f.dir_to_world(Vec3::Z);
    let over = turned_over(&slot);
    for a in [2f64.to_radians(), -2f64.to_radians()] {
        let one = draft_sheet(&slot, &[0, 1, 2], up, f.origin, a).unwrap();
        let two = draft_sheet(&over, &[0, 1, 2], up, f.origin, -a).unwrap();
        sound(&one);
        sound(&two);
        near(area(&one), area(&two), "either way round");
        for v in &one.vertices {
            assert!(two.vertices.iter().any(|w| w.dist(*v) < 1e-6), "{v:?} is somewhere else");
        }
        // The far ends lean apart or together by the height's tangent, each side.
        let wide = |b: &Body| {
            let tops: Vec<Vec3> = b.vertices.iter().map(|v| f.to_local(*v)).filter(|q| q.z > 4.9 && q.y > 5.0).collect();
            (tops[0].x - tops[1].x).abs()
        };
        near((wide(&one) - 1.0).abs(), 10.0 * a.abs().tan(), "how wide it is at the top");
    }
}

#[test]
fn folded_panels_thickened() {
    let l = ell();
    let mut got: Vec<f64> = [1.0, -1.0]
        .iter()
        .map(|t| {
            let solid = thicken(&l, &[0, 1], *t, 7).unwrap();
            validate(&solid).unwrap();
            assert!(!solid.sheet && solid.faces.iter().all(|f| f.tag.feature == 7));
            assert_eq!(solid.faces.len(), 8);
            mass_properties(&solid).volume
        })
        .collect();
    got.sort_by(f64::total_cmp);
    near(got[0], 16.0 * 5.0, "inside");
    near(got[1], 18.0 * 5.0, "outside");
    let t = tray();
    let all: Vec<usize> = (0..5).collect();
    near(mass_properties(&thicken(&t, &all, 1.0, 7).unwrap()).volume, 12.0 * 10.0 * 7.0 - 480.0, "a tray's outside");
    near(mass_properties(&thicken(&t, &all, -1.0, 7).unwrap()).volume, 480.0 - 8.0 * 6.0 * 5.0, "a tray's inside");
    // A cut across the fold at a slant leaves walls in the cut's plane.
    let f = turned();
    let cut = trim_sheet_by_plane(&l, f.point(0.0, 0.0, 3.0), f.dir_to_world(v3(0.2, 0.1, 1.0)), Keep::Inside).unwrap();
    let solid = thicken(&cut, &[0, 1], 0.5, 7).unwrap();
    validate(&solid).unwrap();
}
