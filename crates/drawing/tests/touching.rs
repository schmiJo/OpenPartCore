//! Sections of parts that touch, overlap or stand apart, as an assembly's do, against areas worked out by hand.

use coreshape::boolean::subtract;
use coreshape::*;
use coreshape_document::{face_keys, json};
use coreshape_drawing::hlr::{project, section, ViewFrame, CUT_FEATURE};
use coreshape_drawing::*;

/// A cylinder about the axis along y at z = 34, from y = `from` to `to`, going down in y.
fn round(r: f64, from: f64, to: f64, feature: u32) -> Body {
    cylinder(&Frame::new(v3(0.0, from, 34.0), -Vec3::Y, Vec3::X), r, from - to, feature).unwrap()
}

/// A seat 44 across and 18 long, 22 across inside from y = -8 on and 18 through.
fn seat() -> Body {
    let s = subtract(&round(22.0, 0.0, -18.0, 1), &round(11.0, -8.0, -20.0, 2)).unwrap();
    subtract(&s, &round(9.0, 1.0, -19.0, 3)).unwrap()
}

/// A ring 22 across, 8 inside and 7 long, moved along y from the seat's shoulder.
fn ring(moved: f64) -> Body {
    subtract(&round(11.0, -8.0 + moved, -15.0 + moved, 4), &round(4.0, 0.0, -20.0, 5)).unwrap()
}

fn area(t: &[Vec2; 3]) -> f64 {
    (t[1] - t[0]).cross(t[2] - t[0]).abs() / 2.0
}

fn cut_across(body: &Body) -> Body {
    section(body, v3(0.0, 0.0, 34.0), Vec3::X).unwrap()
}

#[test]
fn parts_that_touch_or_overlap_are_each_cut_and_hatched() {
    let whole = |b: &Body| mass_properties(b).volume;
    // Against the shoulder, a hair off it, and 1 into it.
    for moved in [0.0, -1e-5, 1e-5, 1.0] {
        let body = Body::side_by_side(&[&seat(), &ring(moved)]);
        let cut = cut_across(&body);
        assert!((whole(&cut) - (whole(&seat()) + whole(&ring(moved))) / 2.0).abs() < 1e-6, "half is left of both");
        let view = project(&cut, &ViewFrame::looking(Vec3::X, Vec3::Z), 0.01, true).unwrap();
        // Twice (22 - 9) by 8 and (22 - 11) by 10, and twice (11 - 4) by 7.
        for (kind, want) in [(0, 428.0), (1, 98.0)] {
            let got: f64 = view.cut.iter().zip(&view.hatching).filter(|(_, k)| **k == kind).map(|(t, _)| area(t)).sum();
            assert!((got - want).abs() < 1e-6, "{moved}: kind {kind} is {got}, not {want}");
        }
        assert!(view.hatching.iter().all(|k| *k < 2));
        // Everything behind the cut lies right behind its outlines. Pushed 1 in, the ring's end is in front of the seat's.
        assert!(moved == 1.0 || view.hidden.is_empty(), "{moved}: {:?}", view.hidden);
    }
}

#[test]
fn a_page_of_touching_parts_hatches_each_its_own_way_and_finds_their_faces() {
    let body = Body::side_by_side(&[&seat(), &ring(0.0)]);
    let keys = face_keys(&body);
    let mut d = Drawing { sheet: "A3".into(), scale: Some(2.0), auto_dimensions: false, ..Drawing::default() };
    let s = d.add_view(ViewKind::Section { point: v3(0.0, 0.0, 34.0), normal: Vec3::X, letter: "A".into() }, None);
    let mut wanted = Vec::new();
    for (feature, r) in [(1, 22.0), (3, 9.0), (4, 11.0), (5, 4.0)] {
        let f = (0..body.faces.len()).find(|f| body.faces[*f].tag.feature == feature && matches!(body.faces[*f].surface, Surface::Cylinder { .. })).unwrap();
        let near = read_spot(&json::parse(&format!(r#"{{"face":"{}"}}"#, keys[f].text())).unwrap(), "near").unwrap();
        d.add_dimension(s, DimKind::Diameter { near }, 10.0 * wanted.len() as f64 + 5.0, None).unwrap();
        wanted.push(format!("\u{D8}{}", format_length(2.0 * r)));
    }
    let none = |_: &json::Value| Err(Error::InvalidInput("none here".into()));
    let page = page(&d, &body, &none).unwrap();
    assert_eq!(page.said(), Vec::<String>::new());
    for w in &wanted {
        assert_eq!(page.texts.iter().filter(|t| t.text == *w).count(), 1, "{w}");
    }
    if let Ok(dir) = std::env::var("DRAWN") {
        std::fs::write(format!("{dir}/touching.png"), out::png(&page, 6.0)).unwrap();
    }
    // Lines at 45 degrees up to the right on the seat, and up to the left on the ring, by where their middles are.
    let v = &page.views[0];
    let (mut right, mut left) = (0, 0);
    for (_, l) in page.lines.iter().filter(|(pen, l)| *pen == Pen::Thin && l.len() == 2) {
        let (a, b) = if l[0].x < l[1].x { (l[0], l[1]) } else { (l[1], l[0]) };
        let slope = (b.y - a.y) / (b.x - a.x);
        if (slope.abs() - 1.0).abs() > 1e-9 {
            continue;
        }
        let q = v.to_model((a + b) * 0.5).unwrap();
        let from_axis = (q.z - 34.0).abs();
        if !(4.0..=22.0).contains(&from_axis) || !(-18.0..=0.0).contains(&q.y) {
            continue;
        }
        let in_ring = from_axis < 11.0 && q.y < -8.0;
        assert_eq!(slope < 0.0, in_ring, "at {q:?}");
        *(if in_ring { &mut left } else { &mut right }) += 1;
    }
    assert!(right > 10 && left > 5, "{right} and {left}");
}

#[test]
fn a_solid_beside_the_plane_is_kept_or_left_out_whole() {
    let at = |x: f64| box_solid(&Frame::translation(v3(x, 0.0, 0.0)), 10.0, 10.0, 10.0, 1).unwrap();
    // The plane at x = 10 is the first's end and the second's start, and goes through the third.
    let third = box_solid(&Frame::translation(v3(5.0, 20.0, 0.0)), 10.0, 10.0, 10.0, 2).unwrap();
    let cut = section(&Body::side_by_side(&[&at(0.0), &at(10.0), &third]), v3(10.0, 0.0, 0.0), Vec3::X).unwrap();
    assert_eq!(cut.solid_count(), 2);
    assert!((mass_properties(&cut).volume - 1500.0).abs() < 1e-9);
    assert_eq!(cut.faces.iter().filter(|f| f.tag.feature == CUT_FEATURE).count(), 1);
    // At a slant it's by how far each reaches that way.
    let n = v3(1.0, 1.0, 0.0);
    let cut = section(&Body::side_by_side(&[&at(0.0), &at(40.0)]), v3(20.0, 0.0, 0.0), n).unwrap();
    assert!((mass_properties(&cut).volume - 1000.0).abs() < 1e-9);
}

#[test]
fn one_solid_is_cut_as_before() {
    let body = seat();
    let cut = cut_across(&body);
    let view = project(&cut, &ViewFrame::looking(Vec3::X, Vec3::Z), 0.01, true).unwrap();
    assert!(view.hatching.iter().all(|k| *k == 0) && cut.faces.iter().filter(|f| f.tag.feature == CUT_FEATURE).count() == 2);
}

#[test]
fn a_sheet_beside_a_hollow_solid_is_trimmed_and_the_solid_hatched() {
    let cube = |a: f64, s: f64, f: u32| box_solid(&Frame::translation(v3(a, a, a)), s, s, s, f).unwrap();
    let hollow = subtract(&cube(0.0, 20.0, 1), &cube(5.0, 10.0, 2)).unwrap();
    let mut open = cube(0.0, 20.0, 3).transformed(&Frame::translation(v3(0.0, 20.0, 0.0)));
    let top = open.faces.iter().position(|f| matches!(&f.surface, Surface::Plane(g) if g.z.z.abs() > 0.5 && g.origin.z > 10.0)).unwrap();
    open.faces.remove(top);
    open.sheet = true;
    open.compute_shells();
    let body = Body::side_by_side(&[&hollow, &open]);
    let cut = section(&body, v3(10.0, 0.0, 0.0), Vec3::X).unwrap();
    let view = project(&cut, &ViewFrame::looking(Vec3::X, Vec3::Z), 0.01, false).unwrap();
    let got: f64 = view.cut.iter().map(area).sum();
    assert!((got - 300.0).abs() < 1e-6, "{got}");
    // What's left of the sheet reaches as far as the plane.
    assert!((view.hi.x - view.lo.x - 40.0).abs() < 1e-6 && cut.aabb().max.x < 10.0 + 1e-6);
}

#[test]
fn a_solid_that_cannot_be_cut_is_named() {
    let cube = |y: f64| box_solid(&Frame::translation(v3(0.0, y, 0.0)), 10.0, 10.0, 10.0, 1).unwrap();
    // One with a face missing isn't a solid, though it says it is.
    let mut broken = cube(20.0);
    broken.faces.pop();
    broken.compute_shells();
    let said = section(&Body::side_by_side(&[&cube(0.0), &broken]), v3(5.0, 0.0, 0.0), Vec3::X).unwrap_err().to_string();
    assert!(said.contains("solid 2 of 2, the one about (5, 25, 5), can't be cut"), "{said}");
}

#[test]
fn a_name_with_an_instance_needs_page_of() {
    let mut d = Drawing::default();
    let f = d.add_view(ViewKind::Front, None);
    let near = read_spot(&json::parse(r#"{"face":"f1:side.0","instance":2}"#).unwrap(), "near").unwrap();
    d.add_dimension(f, DimKind::Diameter { near }, 10.0, None).unwrap();
    let page = page(&d, &seat(), &|_| Ok(Vec3::ZERO)).unwrap();
    assert!(page.notes.len() == 1 && page.notes[0].contains("page_of"), "{:?}", page.notes);
}
