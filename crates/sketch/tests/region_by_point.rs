//! Regions picked by a point in them, against areas by formula and membership worked out from the shapes themselves.

use coreshape_sketch::expr::Env;
use coreshape_sketch::{Reason, Region, RegionBy, Sketch};
use std::f64::consts::PI;

struct Rng(u64);
impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn between(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.unit()
    }
}

/// A square plate 40 a side with a hole of radius `r` at (20, 20), whose radius is a dimension, a pin of half that in it, and a
/// circle of radius 6 at (40, 20) that straddles the plate's edge.
fn plate() -> Sketch {
    Sketch::load_text(
        r#"{"format": "coreshape-sketch", "version": 1, "entities": [
        {"id": 1, "type": "line", "start": [0, 0], "end": [40, 0]}, {"id": 2, "type": "line", "start": [40, 0], "end": [40, 40]},
        {"id": 3, "type": "line", "start": [40, 40], "end": [0, 40]}, {"id": 4, "type": "line", "start": [0, 40], "end": [0, 0]},
        {"id": 5, "type": "circle", "center": [20, 20], "radius": 5}, {"id": 6, "type": "circle", "center": [20, 20], "radius": 2},
        {"id": 7, "type": "circle", "center": [40, 20], "radius": 6}], "constraints": [
        {"id": 1, "type": "fix", "what": "1.start", "at": [0, 0]}, {"id": 2, "type": "fix", "what": "1.end", "at": [40, 0]},
        {"id": 3, "type": "fix", "what": "3.start", "at": [40, 40]}, {"id": 4, "type": "fix", "what": "3.end", "at": [0, 40]},
        {"id": 5, "type": "coincident", "a": "1.end", "b": "2.start"}, {"id": 6, "type": "coincident", "a": "2.end", "b": "3.start"},
        {"id": 7, "type": "coincident", "a": "3.end", "b": "4.start"}, {"id": 8, "type": "coincident", "a": "4.end", "b": "1.start"},
        {"id": 9, "type": "fix", "what": "5.center", "at": [20, 20]}, {"id": 10, "type": "fix", "what": "6.center", "at": [20, 20]},
        {"id": 11, "type": "radius", "of": "5", "value": "r"}, {"id": 12, "type": "radius", "of": "6", "value": "r / 2"},
        {"id": 13, "type": "fix", "what": "7.center", "at": [40, 20]}, {"id": 14, "type": "radius", "of": "7", "value": 6}]}"#,
    )
    .unwrap()
}

/// The region of a plate that a point is in, by its area, and how near the point is to any curve.
fn expected(p: [f64; 2], r: f64) -> (Option<f64>, f64) {
    let from = |c: [f64; 2]| (p[0] - c[0]).hypot(p[1] - c[1]);
    let (hole, bump) = (from([20.0, 20.0]), from([40.0, 20.0]));
    let within = p[0] > 0.0 && p[0] < 40.0 && p[1] > 0.0 && p[1] < 40.0;
    let half = PI * 36.0 / 2.0;
    let area = match (within, hole < r / 2.0, hole < r, bump < 6.0) {
        (_, true, ..) => Some(PI * r * r / 4.0),
        (_, _, true, _) => Some(PI * r * r * 0.75),
        (true, _, _, true) => Some(half),
        (true, ..) => Some(1600.0 - PI * r * r - half),
        (false, _, _, true) => Some(half),
        _ => None,
    };
    let edge = [p[0].abs(), (p[0] - 40.0).abs(), p[1].abs(), (p[1] - 40.0).abs()].into_iter().fold(f64::INFINITY, f64::min);
    (area, edge.min((hole - r).abs()).min((hole - r / 2.0).abs()).min((bump - 6.0).abs()))
}

fn picked(s: &Sketch, picks: &[[f64; 2]], r: f64) -> Result<Vec<Region>, coreshape_sketch::SketchError> {
    let mut s = s.clone();
    s.pick_regions_by(&picks.iter().map(|p| RegionBy::Inside(*p)).collect::<Vec<_>>());
    // Through its file, as an app has it.
    let s = Sketch::load_text(&s.save_text()).unwrap();
    s.solve_with(&Env::from([("r".to_string(), r)])).unwrap().sketch.regions()
}

#[test]
fn a_point_picks_the_region_its_in_as_dimensions_change() {
    let (s, mut rng) = (plate(), Rng(0x5EED));
    let (mut hits, mut misses, mut moved) = (0, 0, 0);
    for _ in 0..400 {
        let p = [rng.between(-10.0, 50.0), rng.between(-10.0, 50.0)];
        let mut last = None;
        for _ in 0..3 {
            let r = rng.between(1.0, 13.0);
            let (area, near) = expected(p, r);
            if near < 1e-6 {
                continue;
            }
            match (picked(&s, &[p], r), area) {
                (Ok(found), Some(area)) => {
                    assert_eq!(found.len(), 1);
                    assert!((found[0].area() - area).abs() < 1e-7 * area, "{p:?} r {r}: {} for {area}", found[0].area());
                    hits += 1;
                }
                (Err(e), None) => {
                    assert_eq!(e.faults[0].reason, Reason::InNoRegion);
                    assert!(e.message.starts_with("the point (") && e.message.contains("is in no region of the sketch. It has: r"), "{e}");
                    misses += 1;
                }
                (got, area) => panic!("{p:?} r {r}: {got:?} for {area:?}"),
            }
            let kind = (area.is_some(), (p[0] - 20.0).hypot(p[1] - 20.0) < r, (p[0] - 20.0).hypot(p[1] - 20.0) < r / 2.0);
            moved += last.is_some_and(|l| l != kind) as usize;
            last = Some(kind);
        }
    }
    assert!(hits > 400 && misses > 400 && moved > 30, "{hits} {misses} {moved}");
}

#[test]
fn a_boundary_belongs_to_neither_side() {
    let s = plate();
    // On the hole's edge, to within a ten-millionth of a millimetre, and just off it on either side.
    for turn in 0..40 {
        let a = turn as f64 * 0.7;
        let at = |d: f64| [20.0 + d * a.cos(), 20.0 + d * a.sin()];
        for off in [0.0, 5e-8, -5e-8] {
            let e = picked(&s, &[at(9.0 + off)], 9.0).unwrap_err();
            assert_eq!((e.faults[0].reason, e.faults[0].entities[0].0, e.faults[0].pick), (Reason::OnABoundary, 5, Some(0)), "{e}");
            assert!(e.message.contains("along entity 5") && e.message.contains(". It has: "), "{e}");
        }
        assert!((picked(&s, &[at(9.0 + 1e-6)], 9.0).unwrap()[0].area() - (1600.0 - PI * 81.0 - PI * 18.0)).abs() < 1e-6);
        assert!((picked(&s, &[at(9.0 - 1e-6)], 9.0).unwrap()[0].area() - PI * 81.0 * 0.75).abs() < 1e-6);
    }
    // Along the plate's edge, on it and on its corner.
    for (p, on) in [([10.0, 0.0], vec![1]), ([40.0, 40.0], vec![2, 3]), ([40.0, 26.0], vec![2, 7])] {
        let e = picked(&s, &[p], 9.0).unwrap_err();
        let mut ids: Vec<u32> = e.faults[0].entities.iter().map(|e| e.0).collect();
        ids.sort_unstable();
        assert_eq!(ids, on, "{e}");
    }
}

#[test]
fn two_picks_of_one_region_are_refused_and_an_id_twice_is_as_it_was() {
    let mut s = plate();
    assert_eq!(picked(&s, &[[2.0, 2.0], [38.0, 38.0]], 9.0).unwrap_err().faults[0].reason, Reason::PickedTwice);
    // With another radius both points are still in the plate, and one in the hole makes two regions.
    assert_eq!(picked(&s, &[[2.0, 2.0], [28.0, 20.0]], 9.0).unwrap().len(), 2);
    assert_eq!(picked(&s, &[[2.0, 2.0], [28.0, 20.0]], 7.0).unwrap_err().faults[0].reason, Reason::PickedTwice);
    let env = Env::from([("r".to_string(), 9.0)]);
    let solved = s.solve_with(&env).unwrap().sketch;
    let id = solved.arrangement().region_at([2.0, 2.0]).unwrap().id;
    s.pick_regions_by(&[id.into(), RegionBy::Inside([2.0, 2.0])]);
    let e = s.solve_with(&env).unwrap().sketch.regions().unwrap_err();
    assert_eq!(e.message, format!("region {0} is picked twice, by {0} and by the point (2, 2)", id.name()));
    // Ids are taken as they always were.
    s.pick_regions(&[id, id]);
    assert_eq!(s.solve_with(&env).unwrap().sketch.regions().unwrap().len(), 2);
}

#[test]
fn the_point_is_kept_as_a_point() {
    let mut s = plate();
    s.pick_regions_by(&[RegionBy::Inside([12.0, 4.0])]);
    let text = s.save_text();
    assert!(text.contains("inside") && Sketch::load_text(&text).unwrap() == s);
    for bad in [r#"{"inside": 3}"#, r#"{"inside": ["w", 3]}"#, r#"{"inside": [1, 2, 3]}"#, r#"{"inside": [1, 2], "region": "r0123456789ab"}"#, "{}", "4"] {
        let json = format!(r#"{{"format": "coreshape-sketch", "version": 1, "entities": [], "constraints": [], "picked_regions": [{bad}]}}"#);
        assert!(Sketch::load_text(&json).is_err(), "{bad}");
    }
}
