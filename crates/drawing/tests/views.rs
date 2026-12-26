//! Where things land on the sheet: each view's place as the page tells it, against the lines drawn there; sections that
//! miss; detail, broken and auxiliary views; and angle, chamfer and ordinate dimensions, against formulas.

use coreshape::boolean::{subtract, union};
use coreshape::*;
use coreshape_document::json::{parse, Value};
use coreshape_drawing::*;

fn at(x: f64, y: f64, z: f64) -> Frame {
    Frame { origin: v3(x, y, z), ..Frame::WORLD }
}

fn no_refs(_: &Value) -> Result<Vec3> {
    Err(Error::InvalidInput("none here".into()))
}

fn made(d: &Drawing, body: &Body) -> Page {
    page(d, body, &no_refs).unwrap()
}

fn near(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} isn't {b}");
}

fn close(a: Vec2, b: Vec2, tol: f64, what: &str) {
    assert!(a.dist(b) <= tol, "{what}: {a:?} isn't {b:?}");
}

fn view<'a>(p: &'a Page, id: u32) -> &'a PlacedView {
    p.views.iter().find(|v| v.id == id).unwrap_or_else(|| panic!("no view {id}: {:?}", p.notes))
}

/// A drawing without automatic dimensions.
fn plain() -> Drawing {
    Drawing { auto_dimensions: false, ..Drawing::default() }
}

fn p(x: f64, y: f64, z: f64) -> Spot {
    Spot::At(v3(x, y, z))
}

/// Whether a line of this pen goes from `a` to `b`, either way, in any number of pieces that are straight.
fn has_line(page: &Page, pen: Pen, a: Vec2, b: Vec2) -> bool {
    page.lines.iter().any(|(q, l)| *q == pen && ((l[0].dist(a) < 1e-6 && l[l.len() - 1].dist(b) < 1e-6) || (l[0].dist(b) < 1e-6 && l[l.len() - 1].dist(a) < 1e-6)))
}

fn text_at(page: &Page, text: &str) -> Vec2 {
    let found: Vec<&Text> = page.texts.iter().filter(|t| t.text == text).collect();
    assert_eq!(found.len(), 1, "{text} in {:?}", page.texts.iter().map(|t| &t.text).collect::<Vec<_>>());
    found[0].at
}

/// A 30 x 50 x 20 block, with a hole of radius 4 down through it at (10, 12).
fn block() -> Body {
    let b = box_solid(&at(0.0, 0.0, 0.0), 30.0, 50.0, 20.0, 1).unwrap();
    subtract(&b, &cylinder(&at(10.0, 12.0, -5.0), 4.0, 40.0, 2).unwrap()).unwrap()
}

/// A bar along x, 200 by 10 by 10, with holes of radius 2 down through it at x = 20 and 180, and one across it at 150.
fn bar() -> Body {
    let mut b = box_solid(&at(0.0, 0.0, 0.0), 200.0, 10.0, 10.0, 1).unwrap();
    for (k, x) in [20.0, 180.0].into_iter().enumerate() {
        b = subtract(&b, &cylinder(&at(x, 5.0, -5.0), 2.0, 40.0, 2 + k as u32).unwrap()).unwrap();
    }
    subtract(&b, &cylinder(&Frame::new(v3(150.0, -5.0, 5.0), Vec3::Y, Vec3::X), 2.0, 40.0, 5).unwrap()).unwrap()
}

#[test]
fn the_page_says_where_each_view_went() {
    let body = block();
    let mut d = plain();
    let kinds = [ViewKind::Front, ViewKind::Top, ViewKind::Right, ViewKind::Left, ViewKind::Back, ViewKind::Bottom, ViewKind::Iso];
    let ids: Vec<u32> = kinds.iter().map(|k| d.add_view(k.clone(), None)).collect();
    let section = d.add_view(ViewKind::Section { point: v3(0.0, 12.0, 0.0), normal: -Vec3::Y, letter: "A".into() }, Some([300.0, 90.0]));
    d.views[1].scale = Some(2.0);
    let page = made(&d, &body);
    assert_eq!(page.views.len(), 8);
    let corners = [0.0, 30.0].iter().flat_map(|x| [0.0, 50.0].into_iter().flat_map(move |y| [0.0, 20.0].into_iter().map(move |z| v3(*x, y, z)))).collect::<Vec<_>>();
    for id in &ids {
        let v = view(&page, *id);
        near(v.scale, page.scale * if *id == ids[1] { 2.0 } else { 1.0 }, 1e-12, "scale");
        // Each corner of the block lands in the view's box, and between them they reach its sides.
        let on: Vec<Vec2> = corners.iter().map(|c| v.to_sheet(*c)).collect();
        let lo = on.iter().fold(on[0], |a, b| v2(a.x.min(b.x), a.y.min(b.y)));
        let hi = on.iter().fold(on[0], |a, b| v2(a.x.max(b.x), a.y.max(b.y)));
        close(lo, v.lo, 1e-9, "box");
        close(hi, v.hi, 1e-9, "box");
        close((v.lo + v.hi) * 0.5, v.at, 1e-9, "middle");
        assert!(v.to_model(v.at).unwrap().dist(v.center) < 1e-9);
        assert!(v.center.dist(v3(15.0, 25.0, 10.0)) < 1e-6, "{} {:?}", v.kind, v.center);
        // The edge from (0, 0, 0) up is a line on the sheet where the view says, thick or dashed or under one, except seen
        // end on.
        let (a, b) = (v.to_sheet(v3(30.0, 0.0, 0.0)), v.to_sheet(v3(30.0, 0.0, 20.0)));
        assert!(a.dist(b) < 1e-9 || has_line(&page, Pen::Thick, a, b) || has_line(&page, Pen::Hidden, a, b), "{} {a:?} {b:?}", v.kind);
        // And back: a place on the sheet is the point in the plane through the middle that comes out there.
        let q = v.at + v2(3.0, -2.0);
        let m = v.to_model(q).unwrap();
        close(v.to_sheet(m), q, 1e-9, "there and back");
        near((m - v.center).dot(v.frame.toward), 0.0, 1e-9, "depth");
    }
    // One placed by hand is where it was put, and a section's points are on its plane.
    let s = view(&page, section);
    close(s.at, v2(300.0, 90.0), 0.0, "by hand");
    near(s.center.y, 12.0, 1e-9, "on the plane");
    // The front view looks along +y, so a click a millimetre right on the sheet is that over the scale along x.
    let f = view(&page, ids[0]);
    let m = f.to_model(f.at + v2(1.0, 0.0)).unwrap() - f.center;
    assert!(m.dist(v3(1.0 / page.scale, 0.0, 0.0)) < 1e-12);
    // The same in JSON.
    let json = page.views_json();
    let first = &json.as_array().unwrap()[0];
    assert_eq!(first.get("type").and_then(Value::as_str), Some("front"));
    let list = |k: &str| first.get(k).unwrap().as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect::<Vec<_>>();
    assert_eq!(list("at"), vec![f.at.x, f.at.y]);
    assert_eq!(list("right"), vec![1.0, 0.0, 0.0]);
    assert_eq!(list("toward"), vec![0.0, -1.0, 0.0]);
}

#[test]
fn a_section_that_misses_is_left_off_on_either_side() {
    let plate = box_solid(&at(0.0, 0.0, 0.0), 40.0, 30.0, 10.0, 1).unwrap();
    // Past it, touching its top and bottom, and far off, looking each way.
    for z in [99.0, -99.0, 10.0, 0.0, 1e6, -1e6] {
        for way in [1.0, -1.0] {
            let mut d = plain();
            d.add_view(ViewKind::Front, None);
            let s = d.add_view(ViewKind::Section { point: v3(0.0, 0.0, z), normal: Vec3::Z * way, letter: "A".into() }, None);
            d.add_dimension(s, DimKind::Distance { a: p(0.0, 0.0, 0.0), b: p(40.0, 0.0, 0.0), along: Along::Horizontal }, 10.0, None).unwrap();
            let page = made(&d, &plate);
            assert_eq!(page.views.len(), 1, "z = {z}, {way}");
            assert!(page.notes[0].contains("misses the part") && page.notes[0].starts_with(&format!("view {s}:")), "{:?}", page.notes);
            assert!(page.notes[1].contains("isn't drawn"), "{:?}", page.notes);
            assert!(!page.texts.iter().any(|t| t.text.contains("SECTION") || t.text == "A"));
        }
    }
    // Just inside, it's there, both ways, and hatched.
    for (z, way) in [(9.999, 1.0), (0.001, 1.0), (9.999, -1.0), (0.001, -1.0)] {
        let mut d = plain();
        d.add_view(ViewKind::Front, None);
        d.add_view(ViewKind::Section { point: v3(0.0, 0.0, z), normal: Vec3::Z * way, letter: "A".into() }, None);
        let page = made(&d, &plate);
        assert!(page.notes.is_empty() && page.views.len() == 2, "z = {z}: {:?}", page.notes);
        let hatching = page.lines.iter().filter(|(pen, l)| *pen == Pen::Thin && l.len() == 2 && ((l[1].x - l[0].x) - (l[1].y - l[0].y)).abs() < 1e-9 && l[1].x > l[0].x).count();
        assert!(hatching > 10, "{hatching}");
    }
    // By itself, there's a sheet with nothing on it but the reason.
    let mut d = plain();
    d.add_view(ViewKind::Section { point: v3(0.0, 0.0, 99.0), normal: Vec3::Z, letter: "A".into() }, None);
    let page = made(&d, &plate);
    assert!(page.views.is_empty() && page.notes.len() == 1);
}

#[test]
fn a_broken_view_closes_up_and_its_dimensions_stay_true() {
    let body = bar();
    let mut d = plain();
    d.scale = Some(1.0);
    let top = d.add_view(ViewKind::Top, Some([200.0, 200.0]));
    let front = d.add_view(ViewKind::Front, Some([200.0, 100.0]));
    d.views[0].breaks = vec![Break { along: Along::Horizontal, from: v3(140.0, 0.0, 0.0), to: v3(40.0, 0.0, 0.0) }];
    d.views[1].breaks = d.views[0].breaks.clone();
    d.add_dimension(top, DimKind::Distance { a: p(20.0, 5.0, 10.0), b: p(180.0, 5.0, 10.0), along: Along::Horizontal }, 10.0, None).unwrap();
    d.add_dimension(top, DimKind::Distance { a: p(20.0, 5.0, 10.0), b: p(180.0, 10.0, 10.0), along: Along::Aligned }, 20.0, Some("<> slanted".into())).unwrap();
    d.add_dimension(top, DimKind::Diameter { near: p(180.0, 5.0, 10.0) }, 6.0, None).unwrap();
    // One end in what's left out.
    let lost = d.add_dimension(top, DimKind::Distance { a: p(20.0, 5.0, 10.0), b: p(100.0, 5.0, 10.0), along: Along::Horizontal }, 10.0, None).unwrap();
    let made_ = made(&d, &body);
    let v = view(&made_, top);
    // 200 long, 100 of it left out for a gap of 3.
    near(v.hi.x - v.lo.x, 103.0, 1e-9, "length on the sheet");
    let left = 200.0 - 51.5;
    for (x, want) in [(0.0, 0.0), (20.0, 20.0), (40.0, 40.0), (140.0, 43.0), (180.0, 83.0), (200.0, 103.0)] {
        near(v.to_sheet(v3(x, 0.0, 0.0)).x, left + want, 1e-9, "where it goes");
        near(v.to_model(v2(left + want, 200.0)).unwrap().x, x, 1e-9, "and back");
    }
    assert_eq!(v.to_model(v2(left + 41.0, 200.0)), None, "in the gap");
    // The far edge is in two pieces, ending at the gap.
    assert!(has_line(&made_, Pen::Thick, v.to_sheet(v3(0.0, 0.0, 0.0)), v.to_sheet(v3(40.0, 0.0, 0.0))));
    assert!(has_line(&made_, Pen::Thick, v.to_sheet(v3(140.0, 0.0, 0.0)), v.to_sheet(v3(200.0, 0.0, 0.0))));
    // Nothing thick or dashed in the gap.
    for (pen, l) in made_.lines.iter().filter(|(pen, _)| matches!(pen, Pen::Thick | Pen::Hidden)) {
        for w in l.windows(2) {
            let (a, b) = (w[0].x.min(w[1].x) - left, w[0].x.max(w[1].x) - left);
            assert!(b <= 40.0 + 1e-9 || a >= 43.0 - 1e-9, "{pen:?} {l:?}");
        }
    }
    // True lengths, drawn between where their ends went: 160, and the root of 160 and 5 squared.
    text_at(&made_, "160");
    text_at(&made_, &format!("{:.2} slanted", (160f64 * 160.0 + 25.0).sqrt()));
    text_at(&made_, "\u{D8}4");
    let line = v.to_sheet(v3(20.0, 5.0, 10.0)).y + 10.0;
    assert!(has_line(&made_, Pen::Thin, v2(left + 20.0, line), v2(left + 83.0, line)), "the dimension's line");
    assert_eq!(made_.notes.len(), 1, "{:?}", made_.notes);
    assert!(made_.notes[0].starts_with(&format!("dimension {lost}:")) && made_.notes[0].contains("leaves out"));
    // The overall length is the true one too.
    d.auto_dimensions = true;
    let auto = made(&d, &body);
    assert_eq!(auto.texts.iter().filter(|t| t.text == "200").count(), 2);
    // A break cutting a circle: its diameter is refused, not drawn over the gap.
    d.auto_dimensions = false;
    d.dimensions.clear();
    d.views[1].breaks[0].from = v3(150.0, 0.0, 0.0);
    d.add_dimension(front, DimKind::Diameter { near: p(150.0, 5.0, 5.0) }, 6.0, None).unwrap();
    // A break that isn't within the view, or runs into another, is left out and said.
    d.views[0].breaks.push(Break { along: Along::Horizontal, from: v3(100.0, 0.0, 0.0), to: v3(160.0, 0.0, 0.0) });
    d.views[0].breaks.push(Break { along: Along::Horizontal, from: v3(-5.0, 0.0, 0.0), to: v3(10.0, 0.0, 0.0) });
    d.views[0].breaks.push(Break { along: Along::Vertical, from: v3(0.0, 2.0, 0.0), to: v3(0.0, 8.0, 0.0) });
    let made_ = made(&d, &body);
    assert_eq!(made_.notes.len(), 3, "{:?}", made_.notes);
    assert!(made_.notes.iter().any(|n| n.contains("cut by the view's break")));
    assert!(made_.notes.iter().any(|n| n.contains("runs into another")) && made_.notes.iter().any(|n| n.contains("isn't between two places")));
    // The one up the view counted: 6 of 10 left out for 3.
    let v = view(&made_, top);
    near(v.hi.y - v.lo.y, 7.0, 1e-9, "height on the sheet");
    // A break narrower than a circle and off its middle, with rim on both sides, cuts it too.
    let mut d = plain();
    let top = d.add_view(ViewKind::Top, None);
    d.views[0].breaks = vec![Break { along: Along::Horizontal, from: v3(11.0, 0.0, 0.0), to: v3(13.0, 0.0, 0.0) }];
    d.add_dimension(top, DimKind::Diameter { near: p(10.0, 12.0, 0.0) }, 6.0, None).unwrap();
    let made_ = made(&d, &block());
    assert!(made_.notes.len() == 1 && made_.notes[0].contains("cut by the view's break"), "{:?}", made_.notes);
}

#[test]
fn a_broken_section_hatches_what_is_left() {
    let body = bar();
    let mut d = plain();
    d.scale = Some(2.0);
    d.sheet = "A2".into();
    let s = d.add_view(ViewKind::Section { point: v3(0.0, 5.0, 0.0), normal: -Vec3::Y, letter: "A".into() }, None);
    d.views[0].breaks = vec![Break { along: Along::Horizontal, from: v3(30.0, 0.0, 0.0), to: v3(130.0, 0.0, 0.0) }];
    let page = made(&d, &body);
    let v = view(&page, s);
    // Lines 3 apart over an area are its area over 3 long: the 10 high bar less 100 of its length, two holes 4 wide and
    // one that cuts across, 4 by 10 too: twice as large on the sheet. Within a line's worth at the ends.
    let hatching: f64 = page.lines.iter().filter(|(pen, l)| *pen == Pen::Thin && l.len() == 2 && (l[1] - l[0]).normalized().dist(v2(1.0, 1.0).normalized()) < 1e-6).map(|(_, l)| l[0].dist(l[1])).sum();
    let area = 4.0 * (100.0 * 10.0 - 2.0 * 4.0 * 10.0 - PI * 4.0);
    near(hatching * 3.0 / area, 1.0, 0.03, "hatched area");
    for (_, l) in page.lines.iter().filter(|(pen, l)| *pen == Pen::Thin && l.len() == 2 && l[0].x != l[1].x) {
        let gap = (v.to_sheet(v3(30.0, 0.0, 0.0)).x, v.to_sheet(v3(130.0, 0.0, 0.0)).x);
        assert!(l.iter().all(|q| q.x <= gap.0 + 1e-6) || l.iter().all(|q| q.x >= gap.1 - 1e-6), "{l:?} over {gap:?}");
    }
}

#[test]
fn a_detail_is_a_circle_of_another_view_drawn_larger() {
    let body = block();
    let mut d = plain();
    let top = d.add_view(ViewKind::Top, None);
    let detail = d.add_view(ViewKind::Detail { of: top, center: v3(10.0, 16.0, 0.0), radius: 3.0, letter: "B".into() }, None);
    d.add_dimension(detail, DimKind::Radius { near: p(10.0, 16.0, 20.0) }, 5.0, None).unwrap();
    d.add_dimension(detail, DimKind::Diameter { near: p(10.0, 16.0, 20.0) }, 5.0, None).unwrap();
    let out_of = d.add_dimension(detail, DimKind::Distance { a: p(0.0, 0.0, 20.0), b: p(10.0, 16.0, 20.0), along: Along::Horizontal }, 5.0, None).unwrap();
    let page = made(&d, &body);
    let (t, v) = (view(&page, top), view(&page, detail));
    near(v.scale, 2.0 * t.scale, 1e-12, "twice as large");
    near(v.circle.unwrap(), 3.0 * v.scale, 1e-12, "its circle");
    close(v.to_sheet(v3(10.0, 16.0, 0.0)), v.at, 1e-9, "its middle");
    // The hole's rim in it is an arc of the hole, larger, and nothing of it is outside the circle.
    let mut rim = 0.0;
    for (pen, l) in &page.lines {
        if *pen == Pen::Thick && l.iter().all(|q| q.dist(v.at) <= 3.0 * v.scale + 1e-6) {
            for w in l.windows(2) {
                rim += w[0].dist(w[1]);
                near(w[0].dist(v.to_sheet(v3(10.0, 12.0, 0.0))), 4.0 * v.scale, 0.06, "on the hole");
            }
        }
    }
    // The arc of a circle of radius 4 within 3 of a point on it: twice the angle whose half chord is 1.5.
    near(rim, 4.0 * 4.0 * (1.5f64 / 4.0).asin() * v.scale, 0.1, "how much of it");
    assert!(page.texts.iter().any(|t| t.text == format!("DETAIL B ({})", format_scale(v.scale))), "{:?}", page.texts);
    let label = page.texts.iter().find(|t| t.text.starts_with("DETAIL B")).unwrap().at;
    assert!(label.y < v.at.y - 3.0 * v.scale - 5.0 && (label.x - v.at.x).abs() < 1e-9, "under it: {label:?}");
    // Marked on the top view: a circle of radius 3 about its middle, and its letter.
    let o = t.to_sheet(v3(10.0, 16.0, 0.0));
    assert!(page.lines.iter().any(|(pen, l)| *pen == Pen::Thin && l.len() > 40 && l.iter().all(|q| (q.dist(o) - 3.0 * t.scale).abs() < 1e-9)));
    text_at(&page, "B");
    // The arrows of R4 and of the diameter are on the rim that shows.
    text_at(&page, "R4");
    text_at(&page, "\u{D8}8");
    assert_eq!(page.fills.len(), 2);
    for f in &page.fills {
        near(f[0].dist(v.to_sheet(v3(10.0, 12.0, 0.0))), 4.0 * v.scale, 1e-9, "arrow on the rim");
        assert!(f[0].dist(v.at) <= 3.0 * v.scale, "and inside the circle");
    }
    assert_eq!(page.notes.len(), 1, "{:?}", page.notes);
    assert!(page.notes[0].starts_with(&format!("dimension {out_of}:")) && page.notes[0].contains("outside the detail"));
}

#[test]
fn a_detail_at_a_large_scale_is_made_from_a_finer_mesh() {
    // A hole of radius 4 in a plate a metre long, drawn 40 times as large: its rim on the sheet is 160 from its middle.
    let plate = box_solid(&at(0.0, 0.0, 0.0), 1000.0, 50.0, 5.0, 1).unwrap();
    let plate = subtract(&plate, &cylinder(&at(500.0, 25.0, -5.0), 4.0, 40.0, 2).unwrap()).unwrap();
    let mut d = plain();
    d.scale = Some(0.2);
    let top = d.add_view(ViewKind::Top, None);
    let detail = d.add_view(ViewKind::Detail { of: top, center: v3(500.0, 25.0, 0.0), radius: 5.0, letter: "B".into() }, None);
    d.views[1].scale = Some(100.0);
    let page = made(&d, &plate);
    let v = view(&page, detail);
    let (mut worst, mut count) = (0.0f64, 0);
    for (_, l) in page.lines.iter().filter(|(pen, l)| *pen == Pen::Thick && l.iter().all(|q| q.dist(v.at) < 5.0 * v.scale)) {
        for w in l.windows(2) {
            worst = worst.max((((w[0] + w[1]) * 0.5).dist(v.at) - 4.0 * v.scale).abs());
            count += 1;
        }
    }
    assert!(count > 30 && worst < 0.21, "{count} pieces, {worst} off");
    // A ring's end, seen from beside it, is a half circle that's traced on the mesh, so it's only as good as that is.
    let ring = torus(&at(0.0, 0.0, 0.0), 500.0, 100.0, 1).unwrap();
    let mut d = plain();
    d.scale = Some(0.2);
    let front = d.add_view(ViewKind::Front, None);
    let detail = d.add_view(ViewKind::Detail { of: front, center: v3(500.0, 0.0, 0.0), radius: 120.0, letter: "B".into() }, None);
    d.views[1].scale = Some(25.0);
    let page = made(&d, &ring);
    let v = view(&page, detail);
    let middle = v.to_sheet(v3(500.0, 0.0, 0.0));
    let (mut worst, mut length) = (0.0f64, 0.0);
    for (_, l) in page.lines.iter().filter(|(pen, _)| *pen == Pen::Thick) {
        for w in l.windows(2).filter(|w| w.iter().all(|q| q.dist(v.at) < 120.0 * v.scale && q.x > middle.x + 1.0)) {
            worst = worst.max((((w[0] + w[1]) * 0.5).dist(middle) - 100.0 * v.scale).abs());
            length += w[0].dist(w[1]);
        }
    }
    assert!(length > 3.0 * 100.0 * v.scale && worst < 0.2, "{length} long, {worst} off");
}

/// A block 40 by 30 by 20 whose top right edge is cut off at a slant from (25, 20) to (40, 10), with a hole of radius 3
/// square to the slant through its middle.
fn slanted() -> (Body, Vec3, Vec3) {
    let b = box_solid(&at(0.0, 0.0, 0.0), 40.0, 30.0, 20.0, 1).unwrap();
    let n = v3(10.0, 0.0, 15.0).normalized();
    let along = n.cross(Vec3::Y);
    let cutter = box_solid(&Frame::new(v3(32.5, -10.0, 15.0) - along * 50.0, n, Vec3::Y), 60.0, 100.0, 50.0, 2);
    let cutter = cutter.unwrap();
    let mut body = subtract(&b, &cutter).unwrap();
    let o = v3(32.5, 15.0, 15.0);
    if mass_properties(&body).volume > 40.0 * 30.0 * 20.0 - 100.0 {
        // The box went the other way along the slant.
        let cutter = box_solid(&Frame::new(v3(32.5, -10.0, 15.0) + along * 50.0, n, Vec3::Y), 60.0, 100.0, 50.0, 2).unwrap();
        body = subtract(&b, &cutter).unwrap();
    }
    near(mass_properties(&body).volume, 40.0 * 30.0 * 20.0 - 15.0 * 10.0 / 2.0 * 30.0, 1e-6, "slanted block");
    (subtract(&body, &cylinder(&Frame::from_z(o - n * 30.0, n), 3.0, 60.0, 3).unwrap()).unwrap(), n, o)
}

#[test]
fn an_auxiliary_view_shows_a_slanted_face_as_it_is() {
    let (body, n, o) = slanted();
    let mut d = plain();
    let front = d.add_view(ViewKind::Front, None);
    let aux = d.add_view(ViewKind::Auxiliary { of: front, normal: n, letter: "C".into() }, None);
    // The slant's true size: the root of 15 and 10 squared, by 30.
    let (a, b) = (v3(25.0, 0.0, 20.0), v3(40.0, 0.0, 10.0));
    d.add_dimension(aux, DimKind::Distance { a: Spot::At(a), b: Spot::At(b), along: Along::Aligned }, 8.0, None).unwrap();
    d.add_dimension(aux, DimKind::Distance { a: Spot::At(a), b: Spot::At(a + Vec3::Y * 30.0), along: Along::Aligned }, 8.0, None).unwrap();
    d.add_dimension(aux, DimKind::Diameter { near: Spot::At(o) }, 5.0, None).unwrap();
    let page = made(&d, &body);
    assert!(page.notes.is_empty(), "{:?}", page.notes);
    text_at(&page, &format_length(325f64.sqrt()));
    text_at(&page, "30");
    text_at(&page, "\u{D8}6");
    text_at(&page, "VIEW C");
    let (f, v) = (view(&page, front), view(&page, aux));
    assert!(v.frame.toward.dist(n) < 1e-12 && v.frame.right.cross(v.frame.up).dist(n) < 1e-12, "it looks at the face");
    // The slant runs the same way on the sheet in both, as long.
    close(v.to_sheet(b) - v.to_sheet(a), f.to_sheet(b) - f.to_sheet(a), 1e-9, "folded off the front view");
    assert!(has_line(&page, Pen::Thick, v.to_sheet(a), v.to_sheet(b)));
    // What the front view sees nearest, y = 0, is on the side the front view is.
    let nearer = v.to_sheet(v3(25.0, 0.0, 20.0)) - v.to_sheet(v3(25.0, 30.0, 20.0));
    assert!(nearer.dot(f.frame.flat(n)) < 0.0, "{nearer:?}");
    // The arrow on the front view is off the slant's side of it, pointing back at it, with its letter past its tail.
    let (way, letter) = (f.frame.flat(n), text_at(&page, "C"));
    let arrow = page.fills.iter().find(|a| a[0].dist(letter) < 20.0).expect("an arrow by the letter");
    assert!((arrow[0] - f.at).dot(way) > 0.0 && (arrow[1] - arrow[0]).dot(way) > 0.0 && (letter - arrow[0]).dot(way) > 5.0, "{arrow:?} {letter:?}");
    assert!(arrow[0].x > f.to_sheet(b).x || arrow[0].y > f.to_sheet(a).y, "clear of the view: {arrow:?}");
    // The top view as an auxiliary one of the front is the top view, and the right view of it the right view.
    for (kind, normal) in [(ViewKind::Top, Vec3::Z), (ViewKind::Right, Vec3::X), (ViewKind::Left, -Vec3::X), (ViewKind::Bottom, -Vec3::Z)] {
        let mut d = plain();
        let front = d.add_view(ViewKind::Front, None);
        let aux = d.add_view(ViewKind::Auxiliary { of: front, normal, letter: "C".into() }, None);
        let page = made(&d, &body);
        let (want, got) = (kind.frame(), view(&page, aux).frame);
        assert!(want.right.dist(got.right) < 1e-12 && want.up.dist(got.up) < 1e-12, "{kind:?}: {got:?}");
    }
    // One the view doesn't see across the sheet, one of itself, and one of a view that isn't there are said.
    let mut d = plain();
    let front = d.add_view(ViewKind::Front, None);
    d.add_view(ViewKind::Auxiliary { of: front, normal: v3(1.0, 1.0, 0.0).normalized(), letter: "C".into() }, None);
    d.add_view(ViewKind::Auxiliary { of: 3, normal: Vec3::X, letter: "D".into() }, None);
    d.add_view(ViewKind::Detail { of: 9, center: Vec3::ZERO, radius: 5.0, letter: "E".into() }, None);
    let page = made(&d, &body);
    assert_eq!(page.views.len(), 1);
    let all = page.notes.join("; ");
    assert!(all.contains("isn't across view 1") && all.contains("taken from itself") && all.contains("9, isn't drawn"), "{all}");
}

#[test]
fn angles_are_measured_where_their_lines_cross() {
    let (body, n, _) = slanted();
    let mut d = plain();
    d.scale = Some(2.0);
    let front = d.add_view(ViewKind::Front, None);
    // Between the top and the slant, from their corner; between the top and the slant as two lines, one given backwards;
    // and between the left side and the slant, which cross off the part.
    d.add_dimension(front, DimKind::Angle { a: [p(25.0, 0.0, 20.0), p(0.0, 0.0, 20.0)], b: [p(25.0, 0.0, 20.0), p(40.0, 0.0, 10.0)] }, 12.0, None).unwrap();
    let page = made(&d, &body);
    let inside = 180.0 - (10f64 / 15.0).atan().to_degrees();
    text_at(&page, &format!("{}\u{B0}", format_length(inside)));
    // Its arc is 12 out from the corner, and as long as that makes it.
    let v = view(&page, front);
    let corner = v.to_sheet(v3(25.0, 0.0, 20.0));
    let arc = page.lines.iter().find(|(pen, l)| *pen == Pen::Thin && l.len() > 10).map(|x| &x.1).unwrap();
    assert!(arc.iter().all(|q| (q.dist(corner) - 12.0).abs() < 1e-9));
    let ends = [corner + v2(-12.0, 0.0), corner + v2(15.0, -10.0).normalized() * 12.0];
    close(arc[0], ends[0], 1e-9, "from the top");
    close(arc[arc.len() - 1], ends[1], 1e-9, "to the slant");
    // The lines the other way about, it's the same arc from its other end.
    d.dimensions.clear();
    d.add_dimension(front, DimKind::Angle { a: [p(25.0, 0.0, 20.0), p(40.0, 0.0, 10.0)], b: [p(25.0, 0.0, 20.0), p(0.0, 0.0, 20.0)] }, 12.0, None).unwrap();
    let page = made(&d, &body);
    let arc = page.lines.iter().find(|(pen, l)| *pen == Pen::Thin && l.len() > 10).map(|x| &x.1).unwrap();
    close(arc[0], ends[1], 1e-9, "from the slant");
    close(arc[arc.len() - 1], ends[0], 1e-9, "to the top");
    d.dimensions.clear();
    d.add_dimension(front, DimKind::Angle { a: [p(0.0, 0.0, 20.0), p(0.0, 0.0, 0.0)], b: [p(40.0, 0.0, 10.0), p(25.0, 0.0, 20.0)] }, 12.0, None).unwrap();
    d.add_dimension(front, DimKind::Angle { a: [p(0.0, 0.0, 20.0), p(25.0, 0.0, 20.0)], b: [p(0.0, 0.0, 0.0), p(40.0, 0.0, 0.0)] }, 12.0, None).unwrap();
    let page = made(&d, &body);
    // They cross at x = 0, z = 20 + 25 * 2 / 3; down from there and out along the slant, the angle's tangent is 15 / 10.
    text_at(&page, &format!("{}\u{B0}", format_length(1.5f64.atan().to_degrees())));
    let cross = view(&page, front).to_sheet(v3(0.0, 0.0, 20.0 + 25.0 * 2.0 / 3.0));
    let arc = page.lines.iter().find(|(pen, l)| *pen == Pen::Thin && l.len() > 10).map(|x| &x.1).unwrap();
    // 12 past the slant's near end, which is farther from there than the side's.
    let r = 2.0 * (25f64 * 25.0 + (25.0 * 2.0 / 3.0) * (25.0 * 2.0 / 3.0)).sqrt() + 12.0;
    assert!(arc.iter().all(|q| (q.dist(cross) - r).abs() < 1e-9));
    assert_eq!(page.notes.len(), 1);
    assert!(page.notes[0].contains("parallel"), "{:?}", page.notes);
    let _ = n;
}

#[test]
fn chamfers_say_their_length_and_angle() {
    let (body, ..) = slanted();
    let mut d = plain();
    let front = d.add_view(ViewKind::Front, None);
    let slope = |edge: Option<Spot>, flip: bool| {
        let (a, b) = (p(25.0, 0.0, 20.0), p(40.0, 0.0, 10.0));
        if flip { DimKind::Chamfer { a: b, b: a, edge } } else { DimKind::Chamfer { a, b, edge } }
    };
    // Along the top, 15 at the angle whose tangent is 10 / 15; up the side, 10 at the rest of a right angle.
    let (flat, steep) = ((10f64 / 15.0).atan().to_degrees(), 1.5f64.atan().to_degrees());
    let cases = [
        (slope(None, false), 15.0, flat),
        (slope(Some(p(0.0, 0.0, 20.0)), false), 15.0, flat),
        (slope(Some(p(40.0, 0.0, 0.0)), true), 10.0, steep),
    ];
    for (kind, leg, angle) in cases {
        d.dimensions.clear();
        d.add_dimension(front, kind, 8.0, None).unwrap();
        let page = made(&d, &body);
        text_at(&page, &format!("{} \u{D7} {}\u{B0}", format_length(leg), format_length(angle)));
        // Its arrow is at the slant's middle, from outside.
        let v = view(&page, front);
        close(page.fills[0][0], v.to_sheet(v3(32.5, 0.0, 15.0)), 1e-9, "arrow");
        assert!((page.fills[0][1] - page.fills[0][0]).dot(v2(10.0, 15.0)) > 0.0, "from outside");
    }
    // Two ends across from each other aren't a chamfer.
    d.dimensions.clear();
    d.add_dimension(front, DimKind::Chamfer { a: p(0.0, 0.0, 0.0), b: p(40.0, 0.0, 0.0), edge: None }, 8.0, None).unwrap();
    assert!(made(&d, &body).notes[0].contains("slant"));
}

#[test]
fn ordinates_are_in_a_row_and_spread_where_they_crowd() {
    let body = bar();
    let mut d = plain();
    d.scale = Some(1.0);
    let top = d.add_view(ViewKind::Top, Some([200.0, 200.0]));
    let xs = [20.0, 22.0, 24.0, 180.0, 200.0, 180.0];
    d.add_dimension(top, DimKind::Ordinate { origin: p(10.0, 10.0, 10.0), points: xs.iter().map(|x| p(*x, 5.0, 10.0)).chain([p(0.0, 0.0, 0.0)]).collect(), along: Along::Horizontal }, 10.0, None).unwrap();
    d.add_dimension(top, DimKind::Ordinate { origin: p(0.0, 0.0, 10.0), points: vec![p(200.0, 10.0, 10.0)], along: Along::Vertical }, -10.0, None).unwrap();
    let page = made(&d, &body);
    let left = 100.0;
    // One zero each, -10 to the left of the origin, 180 once though it was given twice.
    let mut row: Vec<(f64, f64)> = Vec::new();
    for t in page.texts.iter().filter(|t| t.angle == 90.0 && t.height == 3.5) {
        row.push((t.at.x - 1.75, t.text.parse().unwrap()));
    }
    row.sort_by(|a, b| a.0.total_cmp(&b.0));
    assert_eq!(row.iter().map(|x| x.1).collect::<Vec<_>>(), vec![-10.0, 0.0, 10.0, 12.0, 14.0, 170.0, 190.0]);
    // Spread 5 apart about their middle, which 20, 22 and 24 want at 22; -10, 0 and 170 have room where they are, as 17
    // is more than 5 from 10.
    for ((at, _), want) in row.iter().zip([0.0, 10.0, 17.0, 22.0, 27.0, 180.0, 200.0]) {
        near(*at, left + want, 1e-9, "where it's written");
    }
    // All start 10 past the farthest point, the origin's side of the bar, a millimetre on.
    assert!(page.texts.iter().filter(|t| t.angle == 90.0 && t.height == 3.5).all(|t| (t.at.y - (205.0 + 11.0)).abs() < 1e-9));
    // The upright one goes to the right, past the bar's end.
    let ten: Vec<&Text> = page.texts.iter().filter(|t| t.text == "10" && t.angle == 0.0).collect();
    assert_eq!(ten.len(), 1);
    near(ten[0].at.x, 300.0 + 11.0, 1e-9, "right of the bar");
    near(ten[0].at.y, 205.0 - 1.75, 1e-9, "level with its point");
}

#[test]
fn an_arc_is_dimensioned_where_it_is() {
    // A block with one corner rounded, at the bottom left: its radius points there, not up right where there's nothing.
    let b = box_solid(&at(0.0, 0.0, 0.0), 30.0, 20.0, 10.0, 1).unwrap();
    let corner = subtract(&box_solid(&at(-1.0, -1.0, -1.0), 7.0, 7.0, 12.0, 2).unwrap(), &cylinder(&at(6.0, 6.0, -2.0), 6.0, 20.0, 3).unwrap()).unwrap();
    let body = subtract(&b, &corner).unwrap();
    near(mass_properties(&body).volume, 10.0 * (600.0 - (36.0 - PI * 9.0)), 1e-6, "rounded");
    let mut d = plain();
    let top = d.add_view(ViewKind::Top, None);
    for near in [p(6.0, 6.0, 10.0), p(0.0, 6.0, 10.0)] {
        d.dimensions.clear();
        d.add_dimension(top, DimKind::Radius { near }, 5.0, None).unwrap();
        let page = made(&d, &body);
        text_at(&page, "R6");
        let v = view(&page, top);
        let tip = v.to_model(page.fills[0][0]).unwrap();
        near_corner(tip);
    }
    fn near_corner(tip: Vec3) {
        assert!(tip.x <= 6.0 + 1e-9 && tip.y <= 6.0 + 1e-9, "{tip:?}");
        near(v2(tip.x - 6.0, tip.y - 6.0).norm(), 6.0, 1e-9, "on the arc");
    }
    // From below, where circles run the other way round.
    let mut d = plain();
    let below = d.add_view(ViewKind::Bottom, None);
    d.add_dimension(below, DimKind::Radius { near: p(6.0, 6.0, 0.0) }, 5.0, None).unwrap();
    let page = made(&d, &body);
    near_corner(view(&page, below).to_model(page.fills[0][0]).unwrap());
    // Both rims of a half round don't make a whole circle, so it isn't given a diameter by itself.
    let slot = union(&box_solid(&at(0.0, 0.0, 0.0), 30.0, 20.0, 10.0, 1).unwrap(), &cylinder(&at(30.0, 10.0, 0.0), 10.0, 10.0, 2).unwrap()).unwrap();
    let mut d = Drawing::default();
    d.add_view(ViewKind::Top, None);
    assert!(!made(&d, &slot).texts.iter().any(|t| t.text.starts_with('\u{D8}')));
}

/// Everything drawn for each view, by turning the others off: its lines, arrowheads and texts, as a box.
fn boxes(d: &Drawing, body: &Body) -> Vec<(Vec2, Vec2)> {
    let whole = made(d, body);
    let title = |q: Vec2| q.x > whole.width - 191.0 && q.y < 51.0;
    whole
        .views
        .iter()
        .map(|v| {
            let mut one = d.clone();
            one.scale = Some(whole.scale);
            one.views.retain(|x| x.id == v.id || x.kind.of() == Some(v.id));
            for x in one.views.iter_mut() {
                // A detail or auxiliary view leaves its mark on this one; the view itself is put out of the way.
                x.at = Some(if x.id == v.id { [v.at.x, v.at.y] } else { [-5000.0, 0.0] });
            }
            one.dimensions.retain(|x| x.view == v.id);
            let page = made(&one, body);
            let all = page.lines.iter().filter(|l| l.0 != Pen::Frame).flat_map(|l| l.1.clone()).chain(page.fills.iter().flatten().copied()).filter(|q| q.x > -1000.0 && !title(*q));
            let texts = page.texts.iter().filter(|t| t.at.x > -1000.0 && !title(t.at)).map(|t| t.at);
            all.chain(texts).fold((v2(1e9, 1e9), v2(-1e9, -1e9)), |(a, b), q| (v2(a.x.min(q.x), a.y.min(q.y)), v2(b.x.max(q.x), b.y.max(q.y))))
        })
        .collect()
}

#[test]
fn views_keep_clear_of_each_others_dimensions() {
    let body = block();
    for projection in [Projection::FirstAngle, Projection::ThirdAngle] {
        let mut d = Drawing::standard();
        d.projection = projection;
        // Dimensions far out from the front view on each side, and a detail and an auxiliary view with labels.
        for (offset, along) in [(45.0, Along::Horizontal), (-40.0, Along::Horizontal), (38.0, Along::Vertical), (-42.0, Along::Vertical)] {
            d.add_dimension(1, DimKind::Distance { a: p(0.0, 0.0, 0.0), b: p(30.0, 0.0, 20.0), along }, offset, None).unwrap();
        }
        d.add_view(ViewKind::Detail { of: 2, center: v3(10.0, 12.0, 0.0), radius: 6.0, letter: "B".into() }, None);
        let page = made(&d, &body);
        let all = boxes(&d, &body);
        assert_eq!(all.len(), 5);
        for (i, a) in all.iter().enumerate() {
            assert!(a.0.x > 20.0 && a.0.y > 50.0 && a.1.x < page.width - 10.0 && a.1.y < page.height - 10.0, "view {i} is off the sheet: {a:?}");
            for (j, b) in all.iter().enumerate().skip(i + 1) {
                assert!(a.1.x < b.0.x || b.1.x < a.0.x || a.1.y < b.0.y || b.1.y < a.0.y, "views {i} and {j} collide: {a:?} {b:?}");
            }
        }
        // Still lined up: the top view over or under the front one, and the right one beside it.
        near(view(&page, 1).at.x, view(&page, 2).at.x, 1e-9, "top with front");
        near(view(&page, 1).at.y, view(&page, 3).at.y, 1e-9, "right with front");
    }
}

#[test]
fn a_dimension_far_out_on_one_side_keeps_its_view_on_the_sheet() {
    // 200 wide in the middle of an A3 sheet's 390, it would be off the sheet by 5, on the left or on the right.
    for offset in [100.0, -100.0] {
        let mut d = plain();
        d.scale = Some(1.0);
        let front = d.add_view(ViewKind::Front, None);
        d.add_dimension(front, DimKind::Distance { a: p(0.0, 0.0, 0.0), b: p(200.0, 0.0, 10.0), along: Along::Vertical }, offset, None).unwrap();
        let page = made(&d, &bar());
        let (lo, hi) = boxes(&d, &bar())[0];
        let mut alone = d.clone();
        alone.dimensions.clear();
        near(view(&made(&alone, &bar()), front).at.x, (20.0 + page.width - 10.0) / 2.0, 1e-9, "in the middle by itself");
        assert!(hi.x - lo.x > 295.0, "it's far out: {lo:?} {hi:?}");
        assert!(lo.x > 20.0 && hi.x < page.width - 10.0, "{offset}: {lo:?} {hi:?}");
    }
}

#[test]
fn a_break_is_not_measured_round_and_aligned_across_it_is_true() {
    let mut d = plain();
    d.scale = Some(1.0);
    let front = d.add_view(ViewKind::Front, None);
    d.views[0].breaks = vec![Break { along: Along::Horizontal, from: v3(40.0, 0.0, 0.0), to: v3(140.0, 0.0, 0.0) }];
    d.add_dimension(front, DimKind::Angle { a: [p(0.0, 0.0, 0.0), p(200.0, 0.0, 0.0)], b: [p(0.0, 0.0, 0.0), p(0.0, 0.0, 10.0)] }, 12.0, None).unwrap();
    d.add_dimension(front, DimKind::Chamfer { a: p(20.0, 0.0, 0.0), b: p(180.0, 0.0, 10.0), edge: None }, 6.0, None).unwrap();
    d.add_dimension(front, DimKind::Distance { a: p(0.0, 0.0, 0.0), b: p(200.0, 0.0, 10.0), along: Along::Aligned }, 12.0, None).unwrap();
    let page = made(&d, &bar());
    assert_eq!(page.notes.len(), 2, "{:?}", page.notes);
    assert!(page.notes[0].contains("break is across the angle") && page.notes[1].contains("break is across the chamfer"), "{:?}", page.notes);
    // The true length, on a line along the way its ends are on the sheet, where the bar's shorter, so steeper.
    text_at(&page, &format_length(40100f64.sqrt()));
    let v = view(&page, front);
    let (a, b) = (v.to_sheet(v3(0.0, 0.0, 0.0)), v.to_sheet(v3(200.0, 0.0, 10.0)));
    let line = page.lines.iter().find(|(pen, l)| *pen == Pen::Thin && l[0].dist(l[l.len() - 1]) > 90.0).expect("its line");
    let way = (line.1[line.1.len() - 1] - line.1[0]).normalized();
    assert!(way.cross((b - a).normalized()).abs() < 1e-9, "{way:?}");
}

#[test]
fn a_broken_shafts_axis_goes_past_its_ends_and_not_into_the_break() {
    let shaft = cylinder(&Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y), 8.0, 200.0, 1).unwrap();
    let mut d = plain();
    d.scale = Some(1.0);
    let front = d.add_view(ViewKind::Front, None);
    d.views[0].breaks = vec![Break { along: Along::Horizontal, from: v3(50.0, 0.0, 0.0), to: v3(150.0, 0.0, 0.0) }];
    let page = made(&d, &shaft);
    let v = view(&page, front);
    let mut spans: Vec<(f64, f64)> = page.lines.iter().filter(|(pen, l)| *pen == Pen::Center && (l[0].y - l[l.len() - 1].y).abs() < 1e-9).map(|(_, l)| (l[0].x.min(l[l.len() - 1].x), l[0].x.max(l[l.len() - 1].x))).collect();
    spans.sort_by(|a, b| a.0.total_cmp(&b.0));
    let x = |x: f64| v.to_sheet(v3(x, 0.0, 0.0)).x;
    let want = [(x(0.0) - 3.0, x(0.0) + 50.0), (x(200.0) - 50.0, x(200.0) + 3.0)];
    assert_eq!(spans.len(), 2, "{spans:?}");
    for (a, b) in spans.iter().zip(&want) {
        near(a.0, b.0, 1e-9, "where it starts");
        near(a.1, b.1, 1e-9, "where it ends");
    }
}

#[test]
fn a_detail_is_twice_its_own_views_scale() {
    let mut d = plain();
    d.scale = Some(0.5);
    let top = d.add_view(ViewKind::Top, None);
    let detail = |of: u32, letter: &str| ViewKind::Detail { of, center: v3(10.0, 16.0, 0.0), radius: 3.0, letter: letter.into() };
    let one = d.add_view(detail(top, "B"), None);
    let own = d.add_view(ViewKind::Front, None);
    d.views[2].scale = Some(0.2);
    let two = d.add_view(detail(own, "C"), None);
    let page = made(&d, &block());
    near(view(&page, one).scale, 1.0, 1e-12, "of one at the sheet's scale");
    // A view's own scale is times the sheet's.
    near(view(&page, own).scale, 0.1, 1e-12, "a fifth of the sheet's");
    near(view(&page, two).scale, 0.2, 1e-12, "of one at its own");
}

#[test]
fn new_kinds_read_back_as_they_were_written() {
    let mut d = plain();
    let front = d.add_view(ViewKind::Front, None);
    d.views[0].breaks = vec![Break { along: Along::Vertical, from: v3(1.0, 2.0, 3.0), to: v3(4.0, 5.0, 6.0) }];
    d.add_view(ViewKind::Detail { of: front, center: v3(1.0, 2.0, 3.0), radius: 4.5, letter: d.next_letter() }, None);
    let aux = d.add_view(ViewKind::Auxiliary { of: front, normal: Vec3::X, letter: d.next_letter() }, None);
    assert_eq!(d.next_letter(), "C");
    let corner = Spot::Ref(Value::obj(vec![("sketch", Value::Num(4.0)), ("point", Value::str("7"))]));
    d.add_dimension(aux, DimKind::Angle { a: [corner.clone(), p(1.0, 0.0, 0.0)], b: [corner.clone(), p(0.0, 1.0, 0.0)] }, 10.0, None).unwrap();
    d.add_dimension(front, DimKind::Angle { a: [corner.clone(), p(1.0, 0.0, 0.0)], b: [p(0.0, 2.0, 0.0), p(0.0, 1.0, 0.0)] }, 10.0, None).unwrap();
    d.add_dimension(front, DimKind::Chamfer { a: p(1.0, 0.0, 0.0), b: corner.clone(), edge: Some(p(3.0, 0.0, 0.0)) }, 10.0, None).unwrap();
    d.add_dimension(front, DimKind::Chamfer { a: p(1.0, 0.0, 0.0), b: corner.clone(), edge: None }, 10.0, None).unwrap();
    d.add_dimension(front, DimKind::Ordinate { origin: corner.clone(), points: vec![p(1.0, 0.0, 0.0), corner], along: Along::Vertical }, 10.0, None).unwrap();
    let text = d.to_json().to_text();
    assert_eq!(Drawing::from_json(&parse(&text).unwrap()).unwrap(), d);
    // Taking the front view out takes everything: what's taken from it, and what's measured on those.
    assert!(d.remove(front));
    assert!(d.views.is_empty() && d.dimensions.is_empty());
    assert!(!d.remove(front));
    for (what, why) in [
        (r#"{"views": [{"id": 1, "type": "detail", "center": [0,0,0], "radius": 1}]}"#, "\"of\""),
        (r#"{"views": [{"id": 1, "type": "detail", "of": 1, "center": [0,0,0], "radius": 0}]}"#, "radius"),
        (r#"{"views": [{"id": 1, "type": "auxiliary", "of": 1, "normal": [0,0,0]}]}"#, "normal"),
        (r#"{"views": [{"id": 1, "type": "front", "breaks": [{"along": "aligned", "from": [0,0,0], "to": [1,0,0]}]}]}"#, "horizontal or vertical"),
        (r#"{"dimensions": [{"id": 1, "view": 1, "type": "ordinate", "origin": [0,0,0], "points": []}]}"#, "needs a point"),
        (r#"{"dimensions": [{"id": 1, "view": 1, "type": "angle", "a": [0,0,0], "b": [0,0,1]}]}"#, "a2"),
    ] {
        let said = Drawing::from_json(&parse(what).unwrap()).unwrap_err().to_string();
        assert!(said.contains(why), "{said}");
    }
}

#[test]
fn arcs_past_the_views_right_count_all_the_way_round() {
    use std::f64::consts::{PI, TAU};
    let circle = |arcs: Vec<(f64, f64)>| coreshape_drawing::hlr::Circle { center: v2(0.0, 0.0), radius: 1.0, at: v3(0.0, 0.0, 0.0), sweep: arcs.iter().map(|a| a.1 - a.0).sum(), arcs, seen: true };
    // Whole, in one arc or two that cross the view's right, and three quarters where two halves lie on each other.
    assert!(circle(vec![(5.0, 5.0 + TAU)]).whole());
    assert!(circle(vec![(-1.0, PI - 1.0), (PI - 1.0, TAU - 1.0)]).whole());
    let part = circle(vec![(-PI / 2.0, PI / 2.0), (0.0, PI)]);
    assert!((part.covered() - 1.5 * PI).abs() < 1e-12 && !part.whole(), "{}", part.covered());
}

#[test]
fn notes_are_in_plain_words_and_the_models_own_numbers() {
    // The bar goes from x = 0 to 200. Seen from the back, right on the sheet is -x, and the range is still the bar's.
    for (kind, along, want) in [
        (ViewKind::Front, Along::Horizontal, "from x = 0 to 200"),
        (ViewKind::Back, Along::Horizontal, "from x = 0 to 200"),
        (ViewKind::Bottom, Along::Vertical, "from y = 0 to 10"),
        (ViewKind::Left, Along::Horizontal, "from y = 0 to 10"),
    ] {
        let mut d = plain();
        d.add_view(kind.clone(), None);
        d.views[0].breaks = vec![Break { along, from: v3(-900.0, -900.0, -900.0), to: v3(900.0, 900.0, 900.0) }];
        let page = made(&d, &bar());
        assert!(page.notes.len() == 1 && page.notes[0].contains(want), "{kind:?}: {:?}", page.notes);
    }
    // A section that misses, and a dimension that can't be: what's wrong, without what sort of error it is.
    let mut d = plain();
    let top = d.add_view(ViewKind::Top, None);
    d.add_view(ViewKind::Section { point: v3(0.0, 0.0, 99.0), normal: v3(0.0, 0.0, 1.0), letter: "A".into() }, None);
    d.add_dimension(top, DimKind::Diameter { near: p(9000.0, 5.0, 10.0) }, 6.0, None).unwrap();
    d.views[0].breaks = vec![Break { along: Along::Vertical, from: v3(0.0, 0.0, 0.0), to: v3(0.0, 10.0, 0.0) }];
    let page = made(&d, &bar());
    assert!(!page.notes.is_empty() && page.notes.iter().all(|n| !n.contains("invalid input")), "{:?}", page.notes);
}

/// A row of teeth seen from above: each edge underneath lies under one on top, and is drawn once, as seen.
#[test]
fn many_lines_under_one_another_are_drawn_once() {
    use coreshape::profile::{Profile, Wire};
    let n = 60;
    let mut p = vec![v2(0.0, -5.0), v2(2.0 * n as f64, -5.0)];
    for k in (0..n).rev() {
        p.extend([v2(2.0 * k as f64 + 2.0, 0.0), v2(2.0 * k as f64 + 1.5, 2.0), v2(2.0 * k as f64 + 0.5, 2.0), v2(2.0 * k as f64, 0.0)]);
    }
    p.dedup_by(|a, b| a.dist(*b) < 1e-9);
    let comb = coreshape::extrude(&Profile::new(Wire::polygon(&p)), &Frame::WORLD, 10.0, 1).unwrap();
    let view = hlr::ViewFrame::looking(v3(0.0, 0.0, 1.0), v3(0.0, 1.0, 0.0));
    let l = hlr::project(&comb, &view, 0.01, true).unwrap();
    assert_eq!((l.visible.len(), l.hidden.len()), (comb.edges.len() / 3, 0));
}

/// What a page draws of its views, dimensions and labels, less the border and the title block.
fn clear_of(page: &Page, b: [f64; 4]) -> bool {
    let inside = |p: Vec2| p.x > b[0] && p.x < b[2] && p.y > b[1] && p.y < b[3];
    let crossed = page.lines.iter().any(|(_, l)| l.windows(2).any(|w| (0..=50).any(|k| inside(w[0].lerp(w[1], k as f64 / 50.0)))));
    !crossed && !page.texts.iter().any(|t| inside(t.at))
}

#[test]
fn the_layout_keeps_views_off_what_is_kept_clear() {
    let body = block();
    let usual = made(&Drawing::standard(), &body);
    // A parts list in the top right corner, in the way of the views as they'd lie.
    let list = [300.0, 180.0, 410.0, 287.0];
    assert!(!clear_of(&usual, list));
    let with = |keep: Vec<[f64; 4]>, scale: Option<f64>| Drawing { keep_clear: keep, scale, ..Drawing::standard() };
    let d = with(vec![list], None);
    let page = made(&d, &body);
    assert!(clear_of(&page, list) && page.notes.is_empty(), "{:?}", page.notes);
    assert!(page.scale <= usual.scale && page.scale >= usual.scale / 5.0, "{}", page.scale);
    // The views still line up with each other.
    near(view(&page, 1).at.x, view(&page, 2).at.x, 1e-9, "the top view under the front one");
    near(view(&page, 1).at.y, view(&page, 3).at.y, 1e-9, "the side view beside it");
    // A box in no view's way changes nothing.
    assert_eq!(made(&with(vec![[11.0, 286.0, 12.0, 287.0]], None), &body).views, usual.views);
    // At a scale that's given it moves the views and not the scale, or says that it can't.
    let small = made(&with(vec![[200.0, 60.0, 410.0, 287.0]], Some(0.5)), &body);
    assert!(clear_of(&small, [200.0, 60.0, 410.0, 287.0]) && small.scale == 0.5 && small.notes.is_empty(), "{:?}", small.notes);
    let full = made(&with(vec![[0.0, 0.0, 420.0, 297.0]], Some(1.0)), &body);
    assert!(full.notes.iter().any(|n| n.contains("kept clear")), "{:?}", full.notes);
    // It's saved, and what isn't a box is refused.
    assert_eq!(Drawing::from_json(&d.to_json()).unwrap(), d);
    assert!(!Drawing::standard().to_json().to_text().contains("keep_clear"));
    for bad in ["[[1,2,3]]", "[[10,10,5,20]]", "[1,2,3,4]", r#"[["a",0,1,1]]"#] {
        assert!(read_keep_clear(&parse(bad).unwrap()).is_err(), "{bad}");
    }
}
