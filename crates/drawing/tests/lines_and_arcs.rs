//! Lines over one another are drawn once, and round ones are written as true circles and arcs.

use coreshape::boolean::{subtract, union};
use coreshape::profile::{Profile, Wire};
use coreshape::*;
use coreshape_document::json::Value;
use coreshape_drawing::*;

fn no_refs(_: &Value) -> Result<Vec3> {
    Err(Error::InvalidInput("none here".into()))
}

fn block(x: [f64; 2], y: [f64; 2], z: [f64; 2], f: u32) -> Body {
    extrude(&Profile::new(Wire::rect(x[0], y[0], x[1] - x[0], y[1] - y[0])), &Frame::translation(v3(0.0, 0.0, z[0])), z[1] - z[0], f).unwrap()
}

fn rod(x: f64, y: f64, r: f64, z: [f64; 2], f: u32) -> Body {
    extrude(&Profile::new(Wire::circle(v2(x, y), r)), &Frame::translation(v3(0.0, 0.0, z[0])), z[1] - z[0], f).unwrap()
}

fn length(run: &[Vec2]) -> f64 {
    run.windows(2).map(|w| w[0].dist(w[1])).sum()
}

fn from_above(body: &Body) -> hlr::ViewLines {
    hlr::project(body, &hlr::ViewFrame::looking(Vec3::Z, Vec3::Y), 0.01, true).unwrap()
}

#[test]
fn hidden_lines_over_one_another_are_joined_and_not_drawn_under_seen_ones() {
    // Under a plate, two steps whose sides are in line and overlap for part of their length: drawn one over the other, one's
    // dashes would fill the other's gaps.
    let steps = union(&block([10.0, 30.0], [10.0, 20.0], [5.0, 10.0], 2), &block([15.0, 35.0], [10.0, 20.0], [0.0, 5.0], 3)).unwrap();
    let part = union(&block([0.0, 40.0], [0.0, 40.0], [10.0, 12.0], 1), &steps).unwrap();
    let l = from_above(&part);
    let mut lengths: Vec<f64> = l.hidden.iter().map(|r| length(r)).collect();
    lengths.sort_by(f64::total_cmp);
    let want = [10.0, 10.0, 10.0, 10.0, 25.0, 25.0];
    assert!(lengths.len() == 6 && lengths.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-6), "{lengths:?}");
    // A step that sticks out past the plate's edge, in line with it: hidden only where the plate's own edge isn't.
    let part = union(&block([0.0, 40.0], [0.0, 40.0], [10.0, 12.0], 1), &block([20.0, 60.0], [0.0, 20.0], [5.0, 10.0], 2)).unwrap();
    let l = from_above(&part);
    assert!(!l.hidden.is_empty() && !l.hidden.iter().flat_map(|r| r.windows(2)).any(|w| w[0].y.max(w[1].y) < 1e-6), "{:?}", l.hidden);
}

#[test]
fn a_circle_of_halves_at_two_heights_is_one_circle() {
    // A stepped plate over a rod with a narrower neck, and ribs that cut the rod's rim into pieces at another height.
    let mut under = rod(20.0, 20.0, 12.0, [0.0, 10.0], 2);
    for (k, rib) in [block([30.0, 38.0], [18.0, 22.0], [4.0, 10.0], 3), block([2.0, 10.0], [18.0, 22.0], [2.0, 10.0], 4)].iter().enumerate() {
        under = union(&under, rib).unwrap_or_else(|e| panic!("{k}: {e}"));
    }
    let part = union(&block([0.0, 40.0], [0.0, 40.0], [10.0, 12.0], 1), &under).unwrap();
    let l = from_above(&part);
    let round: Vec<out::Arc> = l.hidden.iter().filter_map(|r| out::arc_of(r)).collect();
    assert!(round.len() == 1 && round[0].whole() && (round[0].radius - 12.0).abs() < 1e-9, "{round:?}");
}

fn drawn(body: &Body, views: &[ViewKind]) -> Page {
    let mut d = Drawing { sheet: "A2".into(), scale: Some(2.0), auto_dimensions: false, ..Drawing::default() };
    for v in views {
        d.add_view(v.clone(), None);
    }
    let made = page(&d, body, &no_refs).unwrap();
    assert!(made.notes.is_empty(), "{:?}", made.notes);
    made
}

/// The values of a code in each entity of a kind on a layer.
fn values(dxf: &str, kind: &str, layer: &str, code: &str) -> Vec<f64> {
    let entities = &dxf[dxf.find("ENTITIES").unwrap()..];
    let lines: Vec<&str> = entities.lines().skip(1).collect();
    let pairs: Vec<(&str, &str)> = lines.chunks(2).filter(|c| c.len() == 2).map(|c| (c[0], c[1])).collect();
    let mut out = Vec::new();
    for (i, p) in pairs.iter().enumerate() {
        if *p == ("0", kind) && pairs[i + 1] == ("8", layer) {
            let own = pairs[i + 1..].iter().take_while(|q| q.0 != "0");
            out.extend(own.filter(|q| q.0 == code).map(|q| q.1.parse::<f64>().unwrap()));
        }
    }
    out
}

#[test]
fn round_lines_are_true_circles_and_arcs_in_every_format() {
    // A plate with a hole and two rounded corners.
    let plate = subtract(&block([0.0, 60.0], [0.0, 40.0], [0.0, 5.0], 1), &rod(20.0, 20.0, 7.5, [-1.0, 6.0], 2)).unwrap();
    let corners: Vec<usize> = (0..plate.edges.len())
        .filter(|&e| {
            let c = &plate.edges[e];
            let (a, b) = (c.curve.eval(c.t0), c.curve.eval(c.t1));
            (a.z - b.z).abs() > 4.9 && a.x > 59.0
        })
        .collect();
    assert_eq!(corners.len(), 2);
    let plate = fillet(&plate, &corners, 6.0, 3).unwrap();
    let made = drawn(&plate, &[ViewKind::Top]);
    let dxf = out::dxf(&made);
    assert_eq!(values(&dxf, "CIRCLE", "VISIBLE", "40"), [15.0]);
    assert_eq!(values(&dxf, "ARC", "VISIBLE", "40"), [12.0, 12.0]);
    let turns: Vec<f64> = values(&dxf, "ARC", "VISIBLE", "50").iter().zip(values(&dxf, "ARC", "VISIBLE", "51")).map(|(a, b)| (b - a).rem_euclid(360.0)).collect();
    assert!(turns.iter().all(|t| (t - 90.0).abs() < 1e-4), "{turns:?}");
    // The straight ones end where the arcs begin: four, and no more.
    assert_eq!(values(&dxf, "LINE", "VISIBLE", "10").len(), 4);
    let svg = out::svg(&made);
    assert_eq!((svg.matches("r=\"15\"").count(), svg.matches(" A 12 12 0 0 ").count()), (1, 2));
    let pdf = String::from_utf8(out::pdf(&made)).unwrap();
    // With the title block's projection symbol, which has two circles.
    assert_eq!(pdf.matches(" c\n").count(), 8 + 2 * 2 + 2 * 8);
}

#[test]
fn an_arc_a_detail_cuts_off_is_still_one_and_an_ellipse_isnt() {
    let part = rod(0.0, 0.0, 20.0, [0.0, 5.0], 1);
    let detail = ViewKind::Detail { of: 1, center: v3(20.0, 0.0, 5.0), radius: 12.0, letter: "A".into() };
    let made = drawn(&part, &[ViewKind::Top, detail]);
    let dxf = out::dxf(&made);
    // At twice the sheet's scale, from one crossing of the two circles to the other.
    let radii = values(&dxf, "ARC", "VISIBLE", "40");
    assert!(radii.len() == 1 && (radii[0] - 80.0).abs() < 1e-5, "{radii:?}");
    let half = 2.0 * (12.0f64 / 2.0 / 20.0).asin().to_degrees();
    let (a, b) = (values(&dxf, "ARC", "VISIBLE", "50")[0], values(&dxf, "ARC", "VISIBLE", "51")[0]);
    assert!((a - (360.0 - half)).abs() < 0.05 && (b - half).abs() < 0.05, "{a} {b}, not {half}");
    // Seen at a slant, a circle is an ellipse.
    let l = hlr::project(&part, &hlr::ViewFrame::looking(v3(0.0, 0.6, 0.8), Vec3::Y), 0.01, true).unwrap();
    assert!(l.visible.iter().any(|r| r.len() > 20) && l.visible.iter().all(|r| out::arc_of(r).is_none()));
    // And so is one that's a millionth from round.
    let near: Vec<Vec2> = (0..=90).map(|k| k as f64 / 90.0 * TAU).map(|t| v2(50.0 * t.cos(), 50.0001 * t.sin())).collect();
    assert!(out::arc_of(&near).is_none());
}

#[test]
fn what_shows_only_through_a_gap_gets_no_center_line_or_mark() {
    let view = hlr::ViewFrame::looking(-Vec3::Y, Vec3::Z);
    // A rod behind two slabs with a gap of 0.2 between them, one of its ends in the gap.
    let upright = rod(20.0, 20.0, 5.0, [5.0, 20.1], 1);
    let slabs = [block([0.0, 40.0], [0.0, 5.0], [0.0, 20.0], 2), block([0.0, 40.0], [0.0, 5.0], [20.2, 40.0], 3)];
    let see = |parts: &[&Body], view: &hlr::ViewFrame, hidden: bool| hlr::project(&Body::side_by_side(parts), view, 0.01, hidden).unwrap();
    assert_eq!(see(&[&upright], &view, false).axes.len(), 1);
    assert_eq!(see(&[&upright, &slabs[1]], &view, false).axes.len(), 1);
    assert_eq!(see(&[&upright, &slabs[0], &slabs[1]], &view, false).axes.len(), 0);
    assert_eq!(see(&[&upright, &slabs[0], &slabs[1]], &view, true).axes.len(), 1);
    // The same from above, over two plates with the gap across the rod's middle.
    let plates = [block([0.0, 19.9], [0.0, 40.0], [30.0, 35.0], 2), block([20.1, 40.0], [0.0, 40.0], [30.0, 35.0], 3)];
    let above = hlr::ViewFrame::looking(Vec3::Z, Vec3::Y);
    assert!(see(&[&upright], &above, false).circles.iter().all(|c| c.seen));
    assert!(see(&[&upright, &plates[0]], &above, false).circles.iter().all(|c| c.seen));
    let under = see(&[&upright, &plates[0], &plates[1]], &above, false);
    assert!(!under.circles.is_empty() && under.circles.iter().all(|c| !c.seen));
}

#[test]
fn an_upright_wall_between_two_roundings_is_a_whole_circle_from_above() {
    // A boss on a plate, its foot and its top rounded: from above, its wall is seen edge on.
    let plate = extrude(&Profile::new(Wire::circle(v2(0.0, 0.0), 48.0)), &Frame::WORLD, 6.0, 1).unwrap();
    let part = union(&plate, &rod(0.0, 0.0, 36.25, [6.0, 20.0], 2)).unwrap();
    let rims: Vec<usize> = (0..part.edges.len())
        .filter(|&e| matches!(&part.edges[e].curve, Curve::Circle { radius, .. } if (radius - 36.25).abs() < 1e-9))
        .collect();
    assert_eq!(rims.len(), 4);
    let part = blend::fillet(&part, &rims, 3.0, 3).unwrap();
    for chord in [0.05, 0.02] {
        let l = hlr::project(&part, &hlr::ViewFrame::looking(Vec3::Z, Vec3::Y), chord, false).unwrap();
        let wall: Vec<f64> = l.visible.iter().filter(|r| r.iter().all(|p| (p.norm() - 36.25).abs() < 0.03)).map(|r| length(r)).collect();
        assert!(wall.len() == 1 && (wall[0] - std::f64::consts::TAU * 36.25).abs() < 0.2, "{wall:?}");
    }
}
