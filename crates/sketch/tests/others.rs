//! Regions that the curves of other sketches in the plane cut. Areas are held against closed formulas, and against the same curves
//! drawn in one sketch, whose regions `regions.rs` holds against a raster.

use coreshape_sketch::rng::Rng;
use coreshape_sketch::*;
use std::f64::consts::PI;
use std::sync::Arc;

fn near(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} isn't {b}");
}

fn rect(s: &mut Sketch, x: f64, y: f64, w: f64, h: f64) {
    let c = [[x, y], [x + w, y], [x + w, y + h], [x, y + h]];
    (0..4).for_each(|i| {
        s.line(c[i], c[(i + 1) % 4]);
    });
}

fn line(a: P2, b: P2) -> Sketch {
    let mut s = Sketch::new();
    s.line(a, b);
    s
}

fn at(a: &Arrangement, p: P2) -> &Region {
    let hits: Vec<_> = a.regions.iter().filter(|r| r.contains(p)).collect();
    assert_eq!(hits.len(), 1, "regions at {p:?}");
    hits[0]
}

fn ids(a: &Arrangement) -> Vec<RegionId> {
    let mut out: Vec<RegionId> = a.regions.iter().map(|r| r.id).collect();
    out.sort();
    let n = out.len();
    out.dedup();
    assert_eq!(out.len(), n, "each has its own id");
    out
}

/// The entity and the sketch of each piece round a region, the sketch being none for its own.
fn round(a: &Arrangement, r: &Region) -> Vec<(Option<u32>, u32)> {
    let mut out: Vec<_> = r.outer.segs.iter().map(|s| s.entity.other().map_or((None, s.entity.0), |k| (Some(a.others[k].sketch), a.others[k].entity.0))).collect();
    out.sort();
    out
}

#[test]
fn a_line_of_another_cuts_a_rectangle_a_circle_and_a_spline() {
    let mut own = Sketch::new();
    rect(&mut own, 0.0, 0.0, 40.0, 30.0);
    let disc = own.circle([100.0, 0.0], 10.0);
    // A half sine's worth of a parabola, y = x (20 - x) / 10 from 200 to 220, on a line.
    let shape = SplineShape::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], vec![[200.0, 0.0], [210.0, 20.0], [220.0, 0.0]], vec![1.0; 3]).unwrap();
    let bow = own.spline(shape);
    own.line([200.0, 0.0], [220.0, 0.0]);
    let mut other = line([10.0, -5.0], [10.0, 35.0]);
    let chord = other.line([105.0, -20.0], [105.0, 20.0]);
    other.line([210.0, -5.0], [210.0, 15.0]);
    let found = own.arrangement_with(&other.curves_for_others(19)).unwrap();
    assert_eq!(found.regions.len(), 6);
    near(at(&found, [5.0, 5.0]).area(), 300.0, 1e-9, "left");
    near(at(&found, [20.0, 5.0]).area(), 900.0, 1e-9, "right");
    // A circular segment from the chord 5 off the middle.
    let cap = 100.0 * (0.5f64).acos() - 5.0 * 75f64.sqrt();
    near(at(&found, [108.0, 0.0]).area(), cap, 1e-9, "the cap");
    near(at(&found, [95.0, 0.0]).area(), 100.0 * PI - cap, 1e-9, "the rest of the disc");
    near(at(&found, [205.0, 2.0]).area(), 200.0 / 3.0, 1e-9, "half under the parabola");
    assert_eq!(round(&found, at(&found, [108.0, 0.0])), vec![(None, disc.0), (Some(19), chord.0)]);
    assert!(round(&found, at(&found, [205.0, 2.0])).contains(&(None, bow.0)));
    // What it has by itself is another thing, and none of it shows the numbers pieces go by here.
    let plain = ids(&own.arrangement());
    assert!(ids(&found).iter().all(|id| !plain.contains(id)));
    let text = found.to_json().to_text();
    assert!(text.contains(r#"{"entity":2,"sketch":19,"type":"line""#) && !text.contains("42000000"), "{text}");
    assert!(!found.regions[0].to_json().to_text().contains("42000000"));
    assert!(found.ignored.is_empty(), "the other's ends stick out, which isn't this sketch's to say: {:?}", found.ignored);
}

#[test]
fn an_area_the_others_leave_alone_is_the_sketchs_own() {
    // A circle and an ellipse across it have two lobes of the ellipse with the very same curves round them.
    let mut own = Sketch::new();
    own.circle([0.0, 0.0], 10.0);
    own.ellipse([0.0, 0.0], [20.0, 0.0], 5.0);
    let plain = own.arrangement();
    let lobes = [[15.0, 0.0], [-15.0, 0.0]].map(|p| at(&plain, p).id);
    for (cut, left) in [(0, 1), (1, 0)] {
        let x = [15.0, -15.0][cut];
        let found = own.arrangement_with(&line([x, -9.0], [x, 9.0]).curves_for_others(3)).unwrap();
        let rest = at(&found, [-x, 0.0]);
        assert_eq!((rest.id, &rest.outer), (lobes[left], &at(&plain, [-x, 0.0]).outer));
        assert!(!ids(&found).contains(&lobes[cut]));
        assert_eq!(found.regions.len(), plain.regions.len() + 1);
    }
    // One that only pokes in, or lies outside, changes nothing at all.
    for l in [line([15.0, 0.0], [30.0, 0.0]), line([50.0, 0.0], [60.0, 9.0])] {
        assert_eq!(ids(&own.arrangement_with(&l.curves_for_others(3)).unwrap()), ids(&plain));
    }
    // A circle in the middle makes a hole, and so another area.
    let mut dot = Sketch::new();
    dot.circle([0.0, 0.0], 1.0);
    let found = own.arrangement_with(&dot.curves_for_others(3)).unwrap();
    near(at(&found, [3.0, 0.0]).area(), at(&plain, [3.0, 0.0]).area() - PI, 1e-9, "with a hole");
    assert_ne!(at(&found, [3.0, 0.0]).id, at(&plain, [3.0, 0.0]).id);
    assert_eq!(lobes, [[15.0, 0.0], [-15.0, 0.0]].map(|p| at(&found, p).id));
}

#[test]
fn neither_order_nor_what_else_there_is_changes_an_id() {
    let mut own = Sketch::new();
    rect(&mut own, 0.0, 0.0, 40.0, 30.0);
    let (up, across) = (line([10.0, -1.0], [10.0, 31.0]), line([-1.0, 12.0], [41.0, 12.0]));
    let list = |of: &[(&Sketch, u32)]| of.iter().flat_map(|(s, n)| s.curves_for_others(*n)).collect::<Vec<_>>();
    let a = own.arrangement_with(&list(&[(&up, 5), (&across, 9)])).unwrap();
    assert_eq!(a, own.arrangement_with(&list(&[(&across, 9), (&up, 5)])).unwrap());
    assert_eq!(a.regions.len(), 4);
    near(at(&a, [1.0, 1.0]).area(), 120.0, 1e-9, "the corner");
    // The same drawing from another sketch, or by another entity, is something else.
    let b = own.arrangement_with(&list(&[(&up, 6), (&across, 9)])).unwrap();
    assert_ne!(at(&a, [1.0, 1.0]).id, at(&b, [1.0, 1.0]).id);
    // More in either sketch, or a third sketch, away from here.
    let (mut more, mut own_more) = (up.clone(), own.clone());
    more.circle([80.0, 0.0], 3.0);
    own_more.circle([90.0, 0.0], 3.0);
    let c = own_more.arrangement_with(&list(&[(&more, 5), (&across, 9), (&line([60.0, 0.0], [60.0, 9.0]), 2)])).unwrap();
    assert!(ids(&a).iter().all(|id| ids(&c).contains(id)));
    assert_eq!(at(&c, [1.0, 1.0]).id, at(&a, [1.0, 1.0]).id);
    // Construction geometry takes no part, and neither do points.
    let mut idle = up.clone();
    idle.entities[0].construction = true;
    idle.point(3.0, 3.0);
    assert_eq!(ids(&own.arrangement_with(&idle.curves_for_others(5)).unwrap()), ids(&own.arrangement()));
}

#[test]
fn where_curves_run_together_the_sketchs_own_counts() {
    let mut own = Sketch::new();
    rect(&mut own, 0.0, 0.0, 40.0, 30.0);
    own.circle([100.0, 0.0], 10.0);
    own.ellipse([200.0, 0.0], [220.0, 0.0], 5.0);
    let wave = SplineShape::uniform(3, vec![[300.0, 0.0], [310.0, 9.0], [320.0, -9.0], [330.0, 0.0], [340.0, 5.0]]).unwrap();
    own.spline(wave);
    own.line([300.0, 0.0], [300.0, -40.0]);
    own.line([300.0, -40.0], [340.0, -40.0]);
    own.line([340.0, -40.0], [340.0, 5.0]);
    let plain = own.arrangement();
    assert_eq!(plain.regions.len(), 4);
    // All of it again, turned round or not, by two sketches at once.
    let again = [own.curves_for_others(7), own.curves_for_others(8)].concat();
    let found = own.arrangement_with(&again).unwrap();
    assert_eq!(found.regions, plain.regions);
    // Along part of an edge and past it, along part of the circle, and part of the ellipse.
    let mut parts = line([10.0, 0.0], [60.0, 0.0]);
    parts.arc([100.0, 0.0], 10.0, 20.0, 80.0);
    let g = Geometry::EllipticalArc { center: [200.0, 0.0], major: [220.0, 0.0], minor: 5.0, start: [220.0, 0.0], end: [200.0, 5.0] };
    let mut curves = parts.curves_for_others(7);
    curves.push(OtherCurve { source: Other { sketch: 7, entity: EntityId(50) }, geometry: g });
    assert_eq!(own.arrangement_with(&curves).unwrap().regions, plain.regions);
}

#[test]
fn a_text_of_another_cuts_as_its_own_would() {
    let write = |s: &mut Sketch| {
        s.text("IO", [5.0, 5.0], 10.0);
    };
    let mut own = Sketch::new();
    rect(&mut own, 0.0, 0.0, 40.0, 30.0);
    let mut both = own.clone();
    write(&mut both);
    let mut other = Sketch::new();
    write(&mut other);
    let areas = |a: &Arrangement| {
        let mut v: Vec<f64> = a.regions.iter().map(Region::area).collect();
        v.sort_by(f64::total_cmp);
        v
    };
    let (one, two) = (areas(&both.arrangement()), areas(&own.arrangement_with(&other.curves_for_others(4)).unwrap()));
    assert_eq!(one.len(), 4, "the I, the O, what's in it, and the rest");
    assert_eq!(one.len(), two.len());
    one.iter().zip(&two).for_each(|(a, b)| near(*a, *b, 1e-9, "a letter"));
}

#[test]
fn a_point_on_anothers_curve_is_said_by_its_sketch() {
    let mut own = Sketch::new();
    rect(&mut own, 0.0, 0.0, 40.0, 30.0);
    let found = own.arrangement_with(&line([10.0, 0.0], [10.0, 30.0]).curves_for_others(19)).unwrap();
    let by = RegionBy::Inside([10.0, 5.0]);
    let miss = found.pick(&by).unwrap_err();
    let said = miss.said(&by, "sketch f34");
    assert!(said.contains("along entity 1 of sketch f19, so"), "{said}");
    assert_eq!((miss.on, miss.on_others), (vec![], vec![Other { sketch: 19, entity: EntityId(1) }]));
}

#[test]
fn a_mirrored_arc_goes_the_other_way_round() {
    // A quarter of a circle from (10, 0) to (0, 10), seen from behind with x turned to -y: (x, y) goes to (-y, -x) and on by
    // (20, 30). It's then from (20, 20) to (10, 30) about (20, 30), and with its two radii a quarter of a disc.
    let to = PlaneMove { at: [20.0, 30.0], x: [0.0, -1.0], mirrored: true };
    let mut other = Sketch::new();
    other.arc([0.0, 0.0], 10.0, 0.0, 90.0);
    other.line([0.0, 0.0], [10.0, 0.0]);
    other.line([0.0, 0.0], [0.0, 10.0]);
    let curves: Vec<OtherCurve> = other.curves_for_others(2).into_iter().map(|c| OtherCurve { geometry: to.geometry(&c.geometry), ..c }).collect();
    let mut own = Sketch::new();
    rect(&mut own, 0.0, 0.0, 40.0, 40.0);
    let found = own.arrangement_with(&curves).unwrap();
    assert_eq!(found.regions.len(), 2);
    near(at(&found, [15.0, 25.0]).area(), 25.0 * PI, 1e-9, "a quarter of a disc");
}

/// Curves of every kind, about the origin.
fn some_curves(rng: &mut Rng) -> Vec<Geometry> {
    let p = |rng: &mut Rng| [rng.range(-20.0, 20.0), rng.range(-20.0, 20.0)];
    (0..rng.int(3, 8))
        .map(|_| match rng.int(0, 5) {
            0 | 1 => Geometry::Line { start: p(rng), end: p(rng) },
            2 => Geometry::Circle { center: p(rng), radius: rng.range(3.0, 15.0) },
            3 => {
                let (c, r, a, b) = (p(rng), rng.range(3.0, 20.0), rng.range(0.0, 6.0), rng.range(0.0, 6.0));
                let on = |t: f64| [c[0] + r * t.cos(), c[1] + r * t.sin()];
                Geometry::Arc { center: c, radius: r, start: on(a), end: on(b) }
            }
            4 => {
                let (c, t, a) = (p(rng), rng.range(0.0, 6.0), rng.range(6.0, 18.0));
                Geometry::Ellipse { center: c, major: [c[0] + a * f64::cos(t), c[1] + a * f64::sin(t)], minor: rng.range(3.0, 9.0) }
            }
            _ => Geometry::Spline(Arc::new(SplineShape::uniform(3, (0..6).map(|i| [i as f64 * 7.0 - 18.0, rng.range(-15.0, 15.0)]).collect()).unwrap())),
        })
        .collect()
}

fn sketch_of(list: &[Geometry]) -> Sketch {
    let mut s = Sketch::new();
    for g in list {
        let id = s.point(0.0, 0.0);
        s.entities.iter_mut().find(|e| e.id == id).unwrap().geometry = g.clone();
    }
    s
}

/// Whether two arrangements have the same areas in the same places.
fn alike(a: &Arrangement, b: &Arrangement, what: &str) {
    assert_eq!(a.regions.len(), b.regions.len(), "{what}");
    let measure = |a: &Arrangement| {
        let mut v: Vec<(f64, f64, usize)> = a.regions.iter().map(|r| (r.area(), r.outer.signed_area(), r.holes.len())).collect();
        v.sort_by(|x, y| x.partial_cmp(y).unwrap());
        v
    };
    for (x, y) in measure(a).iter().zip(&measure(b)) {
        assert!((x.0 - y.0).abs() < 1e-5 && (x.1 - y.1).abs() < 1e-5, "{what}: {x:?} and {y:?}");
    }
    let mut rng = Rng::new(9);
    for _ in 0..60 {
        let p = [rng.range(-30.0, 30.0), rng.range(-30.0, 30.0)];
        let area = |a: &Arrangement| a.region_at(p).map(Region::area);
        match (area(a), area(b)) {
            (None, None) => {}
            (Some(x), Some(y)) if (x - y).abs() < 1e-5 => {}
            (x, y) => panic!("{what}: at {p:?} it's {x:?} and {y:?}"),
        }
    }
}

#[test]
fn drawn_in_three_sketches_or_in_one_the_areas_are_the_same() {
    let mut rng = Rng::new(0x0E5);
    let cases = if cfg!(debug_assertions) { 60 } else { 400 };
    let (mut cut, mut kept) = (0, 0);
    for case in 0..cases {
        let parts = [some_curves(&mut rng), some_curves(&mut rng), some_curves(&mut rng)];
        let whole = sketch_of(&parts.concat()).arrangement();
        let own = sketch_of(&parts[0]);
        // Each other is drawn in coordinates of its own, turned, shifted, and facing the other way every other time.
        let mut others = Vec::new();
        for (k, part) in parts[1..].iter().enumerate() {
            let turn = rng.range(-3.0, 3.0);
            let to = PlaneMove { at: [rng.range(-50.0, 50.0), rng.range(-50.0, 50.0)], x: [turn.cos(), turn.sin()], mirrored: rng.int(0, 1) == 1 };
            // The way back, from where the origin and the two axes go.
            let back = |p: P2| {
                let d = [p[0] - to.at[0], p[1] - to.at[1]];
                let v = d[1] * to.x[0] - d[0] * to.x[1];
                [d[0] * to.x[0] + d[1] * to.x[1], if to.mirrored { -v } else { v }]
            };
            let zero = back([0.0, 0.0]);
            let one = back([1.0, 0.0]);
            let from = PlaneMove { at: zero, x: [one[0] - zero[0], one[1] - zero[1]], mirrored: to.mirrored };
            let there = sketch_of(&part.iter().map(|g| from.geometry(g)).collect::<Vec<_>>());
            others.push(there.curves_for_others(10 + k as u32).into_iter().map(|c| OtherCurve { geometry: to.geometry(&c.geometry), ..c }).collect::<Vec<_>>());
        }
        let found = own.arrangement_with(&others.concat()).unwrap();
        alike(&found, &whole, &format!("case {case}"));
        assert_eq!(ids(&found), ids(&own.arrangement_with(&[others[1].clone(), others[0].clone()].concat()).unwrap()), "case {case}");
        // A region with none of the others' curves round it is the sketch's own, with its id, and no other has one of those.
        let plain = own.arrangement();
        for r in &found.regions {
            let foreign = std::iter::once(&r.outer).chain(&r.holes).flat_map(|l| &l.segs).any(|s| s.entity.other().is_some());
            let same = plain.region(r.id);
            assert_eq!(same.is_some(), !foreign, "case {case}: {}", r.id.name());
            if let Some(p) = same {
                near(p.area(), r.area(), 1e-9, "its own");
                kept += 1;
            } else {
                cut += 1;
            }
        }
    }
    assert!(cut > 2 * cases && kept > cases / 10, "{cut} cut and {kept} of its own");
}
