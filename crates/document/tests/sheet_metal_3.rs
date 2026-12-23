//! Sheet metal's choices: a radius and a k-factor for each bend, flanges along part of an edge with their reliefs, corner
//! reliefs and overlaps, folds beside an earlier feature's, hems folded shut, arcs in a chain, and cuts across bends.
//! Each is checked against volumes, lengths and places worked out by hand, and laid flat.

use coreshape::*;
use coreshape_document::*;
use std::f64::consts::PI;

fn op(text: &str) -> Op {
    read_op(&json::parse(text).unwrap_or_else(|e| panic!("{text}: {e:?}")), &[]).unwrap_or_else(|e| panic!("{text}: {e}"))
}

fn add(doc: &mut Document, text: &str) -> FeatureId {
    doc.add(op(text)).unwrap()
}

fn built(doc: &mut Document) -> Outcome {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    o
}

fn failure(doc: &mut Document) -> String {
    let o = doc.rebuild(None);
    let at = o.failed.unwrap_or_else(|| panic!("expected a failure: {:?}", o.steps));
    match &o.steps[at].state {
        StepState::Failed(why) => why.clone(),
        other => panic!("{other:?}"),
    }
}

fn volume(o: &Outcome) -> f64 {
    let b = o.body.as_ref().expect("a body");
    validate(b).unwrap_or_else(|e| panic!("{e:?}"));
    mass_properties(b).volume
}

fn close(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() <= 1e-7 * want.abs().max(1.0), "{what}: got {got}, expected {want}");
}

fn has(o: &Outcome, p: Vec3) -> bool {
    o.body.as_ref().unwrap().vertices.iter().any(|q| q.dist(p) < 1e-9)
}

fn flat_volume(flat: &FlatPattern) -> f64 {
    validate(&flat.body).unwrap_or_else(|e| panic!("{e:?}"));
    mass_properties(&flat.body).volume
}

const PLATE: &str = r#"{"type": "sketch", "regions": [{"outer": {"type": "rect", "x": 0, "y": 0, "w": "w", "h": 60}}]}"#;

fn plate(doc: &mut Document) {
    doc.set_parameter("w", 100.0).unwrap();
    add(doc, PLATE);
    add(doc, r#"{"type": "sheet_metal", "sketch": 1, "thickness": 2}"#);
}

/// A fold's section: a bend of angle `a` at inner radius `r`, `t` thick, then a wall `wall` long; and the same laid flat,
/// with the neutral line `k` through the thickness.
fn section(a: f64, r: f64, t: f64, wall: f64) -> f64 {
    a * t * (r + t / 2.0) + wall * t
}

fn laid(a: f64, r: f64, t: f64, wall: f64, k: f64) -> f64 {
    (a * (r + k * t) + wall) * t
}

const Q: f64 = PI / 2.0;
const FOUR: &str = r#"{"any": [{"near": [50, 0, 2]}, {"near": [50, 60, 2]}, {"near": [0, 30, 2]}, {"near": [100, 30, 2]}]}"#;

// ----- The table of bends -----

#[test]
fn each_bend_has_a_name_and_can_have_sizes_of_its_own() {
    let mut doc = Document::new();
    plate(&mut doc);
    // Two flanges in one feature, on faces named so that they follow the plate.
    let sides = add(&mut doc, r#"{"type": "flange", "edges": {"any": [{"between": ["f2:end", "f2:side.0"]}, {"between": ["f2:end", "f2:side.2"]}]}, "length": 20}"#);
    let o = built(&mut doc);
    let rows = doc.bend_table(&o, None).unwrap();
    assert_eq!(rows.iter().map(|r| r.name.as_str()).collect::<Vec<_>>(), ["f3:bend.0", "f3:bend.1"]);
    for r in &rows {
        close(r.degrees, 90.0, "angle");
        assert_eq!((r.radius, r.k_factor, r.up, r.pieces), (2.0, 0.45, true, 1));
        close(r.length, 100.0, "length");
        close(r.width, Q * 2.9, "width");
        assert_eq!(r.own, BendChoice { bend: r.own.bend, ..BendChoice::default() });
    }
    let plain = doc.to_json();
    // The second bend alone, by its name: radius 3, k 0.3. Its wall is cut back 5, and is 20 - 5 long.
    doc.edit_bend("f3:bend.1", Some(Some(3.0.into())), Some(Some(0.3.into()))).unwrap();
    let o = built(&mut doc);
    close(volume(&o), (60.0 - 4.0 - 5.0) * 200.0 + 100.0 * (section(Q, 2.0, 2.0, 16.0) + section(Q, 3.0, 2.0, 15.0)), "one bend at radius 3");
    let flat = doc.flat_pattern(&o, None).unwrap();
    close(flat_volume(&flat), 51.0 * 200.0 + 100.0 * (laid(Q, 2.0, 2.0, 16.0, 0.45) + laid(Q, 3.0, 2.0, 15.0, 0.3)), "laid flat");
    let rows = doc.bend_table(&o, None).unwrap();
    assert_eq!((rows[0].radius, rows[1].radius, rows[1].k_factor), (2.0, 3.0, 0.3));
    assert!(rows[1].own.bend_radius.is_some() && rows[0].own.bend_radius.is_none());
    // Which side it's on, and its name, stay with it when the plate changes.
    let at = |o: &Outcome, name: &str| -> Vec3 {
        let body = o.body.as_ref().unwrap();
        let f = body.faces.iter().position(|f| FaceRef::from_tag(f.tag).name() == name).unwrap_or_else(|| panic!("{name}"));
        body.face_aabb(f).center()
    };
    let before = at(&o, "f3:region.1.side.1");
    doc.set_parameter("w", 70.0).unwrap();
    let o = built(&mut doc);
    let after = at(&o, "f3:region.1.side.1");
    close(after.y, before.y, "the second flange stays on its side");
    assert_eq!(doc.bend_table(&o, None).unwrap()[1].radius, 3.0);
    // Saved, read back, and put back to how it was.
    let again = Document::load_text(&doc.save_text()).unwrap();
    assert_eq!(again.to_json(), doc.to_json());
    doc.set_parameter("w", 100.0).unwrap();
    doc.edit_bend("f3:bend.1", Some(None), None).unwrap();
    assert!(matches!(doc.feature(sides).unwrap().op, Op::SheetWith { .. }));
    doc.edit_bend("f3:bend.1", None, Some(None)).unwrap();
    assert!(matches!(doc.feature(sides).unwrap().op, Op::Flange { .. }));
    assert_eq!(doc.to_json(), plain);
    assert!(doc.edit_bend("f1:bend.0", Some(None), None).unwrap_err().to_string().contains("has no bends"));
    assert!(doc.edit_bend("f3:side.0", Some(None), None).unwrap_err().to_string().contains("isn't a bend's name"));
    doc.edit_bend("f3:bend.2", Some(Some(3.0.into())), None).unwrap();
    assert!(failure(&mut doc).contains("it has 2 bends"));
}

/// A chain's bends are numbered along it, and a bend along a line has one: a radius for each, both ways round.
#[test]
fn a_chain_and_a_line_bend_take_sizes_for_each_bend() {
    for flip in [false, true] {
        let mut doc = Document::new();
        add(&mut doc, r#"{"type": "sketch", "regions": [{"outer": {"type": "open_path", "start": [0, 0], "moves": [{"line_to": [50, 0]}, {"line_to": [50, 40]}, {"line_to": [90, 40]}]}}]}"#);
        // Numbered as it runs, so from the other end when it's flipped.
        let first = if flip { 1 } else { 0 };
        add(&mut doc, &format!(r#"{{"type": "sheet_metal", "sketch": 1, "thickness": 2, "depth": 30, "flip": {flip}, "bends": [{{"bend": {first}, "bend_radius": 5, "k_factor": 0.4}}]}}"#));
        let o = built(&mut doc);
        // At (50, 0) it turns left, so the lines are the outside with the sheet on their left, and the inside flipped.
        let (b0, b1) = if flip { (5.0, 2.0 + 2.0) } else { (5.0 + 2.0, 2.0) };
        let walls = (50.0 - b0) + (40.0 - b0 - b1) + (40.0 - b1);
        close(volume(&o), 30.0 * (section(Q, 5.0, 2.0, walls) + section(Q, 2.0, 2.0, 0.0)), "the chain");
        let flat = doc.flat_pattern(&o, None).unwrap();
        close(flat_volume(&flat), 30.0 * (laid(Q, 5.0, 2.0, walls, 0.4) + laid(Q, 2.0, 2.0, 0.0, 0.45)), "laid flat");
        let rows = doc.bend_table(&o, None).unwrap();
        assert_eq!(rows.iter().map(|r| (r.name.as_str(), r.radius)).collect::<Vec<_>>(), if flip { [("f2:bend.0", 2.0), ("f2:bend.1", 5.0)] } else { [("f2:bend.0", 5.0), ("f2:bend.1", 2.0)] });
        assert_ne!(rows[0].up, rows[1].up);
    }
    let mut doc = Document::new();
    plate(&mut doc);
    add(&mut doc, r#"{"type": "sketch", "plane": {"origin": [0, 0, 2]}, "regions": [{"outer": {"type": "open_path", "start": [50, -10], "moves": [{"line_to": [50, 70]}]}}]}"#);
    add(&mut doc, r#"{"type": "bend", "sketch": 3}"#);
    doc.edit_bend("f4:bend.0", Some(Some(4.0.into())), Some(Some(0.5.into()))).unwrap();
    let o = built(&mut doc);
    // At k = 1/2 a bend is as big as the wall it was.
    close(volume(&o), 12000.0, "bent at the middle line");
    let flat = doc.flat_pattern(&o, None).unwrap();
    close(flat_volume(&flat), 12000.0, "laid flat");
    close(flat.bends[0].radius, 4.0, "its radius");
}

// ----- Part of an edge -----

/// Flanges on the plate's edge at y = 60, 10 from its left end and 30 from its right, seen from outside with the plate's
/// top up, so from x = 30 to 90. The wall is cut back only there, and a relief goes beside each end.
#[test]
fn a_flange_along_part_of_an_edge_with_each_relief() {
    let cases = [
        ("", 2.0 * 2.0, true),
        (r#", "relief": "obround""#, 2.0 * 1.0 + PI / 2.0, true),
        (r#", "relief": {"type": "rectangle", "width": 3, "depth": 1.5}"#, 3.0 * 1.5, true),
        (r#", "relief": {"type": "obround", "width": 3, "depth": 4}"#, 3.0 * 2.5 + PI * 2.25 / 2.0, true),
        (r#", "relief": "tear""#, 0.0, false),
    ];
    for (field, depth_area, wide) in cases {
        for (alignment, cut, out) in [("outer", 4.0, 60.0), ("inner", 2.0, 62.0), ("bend", 0.0, 64.0)] {
            for flip in [false, true] {
                let mut doc = Document::new();
                plate(&mut doc);
                add(&mut doc, &format!(r#"{{"type": "flange", "edges": {{"near": [50, 60, 2]}}, "length": 20, "alignment": "{alignment}", "flip": {flip}, "span": {{"left": 10, "right": 30}}{field}}}"#));
                let o = built(&mut doc);
                let what = format!("{field} {alignment} {flip}");
                let w = if field.contains("width") { 3.0 } else if wide { 2.0 } else { 0.2 };
                let cut_away = 60.0 * cut + 2.0 * (w * cut + depth_area);
                close(volume(&o), 12000.0 - 2.0 * cut_away + 60.0 * section(Q, 2.0, 2.0, 16.0), &what);
                let top = if flip { -18.0 } else { 20.0 };
                // Seen from outside with the side it bends to up, so turned over when flipped.
                let (x0, x1) = if flip { (10.0, 70.0) } else { (30.0, 90.0) };
                assert!(has(&o, v3(x0, out, top)) && has(&o, v3(x1, out, top)), "{what}: where it is");
                let flat = doc.flat_pattern(&o, None).unwrap();
                close(flat_volume(&flat), 12000.0 - 2.0 * cut_away + 60.0 * laid(Q, 2.0, 2.0, 16.0, 0.45), &format!("{what}: laid flat"));
                close(flat.bends[0].a.dist(flat.bends[0].b), 60.0, &format!("{what}: its bend line"));
            }
        }
    }
}

#[test]
fn a_span_is_two_of_left_right_and_width() {
    for (span, x0, x1) in [
        (r#"{"width": 30}"#, 35.0, 65.0),
        (r#"{"left": 10, "width": 30}"#, 60.0, 90.0),
        (r#"{"right": 10, "width": 30}"#, 10.0, 40.0),
        (r#"{"left": 10}"#, 0.0, 90.0),
        (r#"{"left": 0, "right": "w / 4"}"#, 25.0, 100.0),
    ] {
        let mut doc = Document::new();
        plate(&mut doc);
        add(&mut doc, &format!(r#"{{"type": "flange", "edges": {{"near": [50, 60, 2]}}, "length": 20, "span": {span}}}"#));
        let o = built(&mut doc);
        assert!(has(&o, v3(x0, 60.0, 20.0)) && has(&o, v3(x1, 60.0, 20.0)), "{span}");
        // Only beside an end that stops short of the edge's is there a relief.
        let beside = f64::from(u8::from(x0 > 0.0)) + f64::from(u8::from(x1 < 100.0));
        close(volume(&o), 12000.0 - 2.0 * ((x1 - x0) * 4.0 + beside * 2.0 * 6.0) + (x1 - x0) * section(Q, 2.0, 2.0, 16.0), span);
        doc.flat_pattern(&o, None).unwrap();
    }
    // One span for all, and another for one bend; a hem takes them too.
    let mut doc = Document::new();
    plate(&mut doc);
    add(&mut doc, r#"{"type": "hem", "kind": "rounded", "edges": {"any": [{"near": [50, 60, 2]}, {"near": [50, 0, 2]}]}, "length": 10, "span": {"width": 40}, "bends": [{"bend": 0, "span": {"width": 50}, "relief": "tear"}]}"#);
    let o = built(&mut doc);
    let cut = (50.0 * 4.0 + 2.0 * 0.2 * 4.0) + (40.0 * 4.0 + 2.0 * 2.0 * 6.0);
    close(volume(&o), 12000.0 - 2.0 * cut + 90.0 * section(PI, 2.0, 2.0, 6.0), "two hems");
    doc.flat_pattern(&o, None).unwrap();
}

// ----- Corners -----

/// The four-flange tray, its corners with each relief. The bends start 4 in from each edge, so they'd meet 4 in from each
/// corner, and a relief of half size h centred there takes h off each bend's end and its quarter out of the plate.
#[test]
fn corner_reliefs_square_and_round() {
    let sheet = 92.0 * 52.0 * 2.0;
    let s = |h: f64| (2.0 * (92.0 + 52.0) - 8.0 * h, h);
    for (relief, h, quarter) in [
        (r#""simple""#, 0.0, 0.0),
        (r#"{"type": "square", "size": 5}"#, 2.5, 6.25),
        (r#"{"type": "round", "size": 5}"#, 2.5, PI * 6.25 / 4.0),
        // One and a half times the bend's outside radius.
        (r#""round""#, 3.0, PI * 9.0 / 4.0),
    ] {
        for corner in ["open", "closed"] {
            let mut doc = Document::new();
            plate(&mut doc);
            add(&mut doc, &format!(r#"{{"type": "flange", "edges": {FOUR}, "length": 20, "corner": "{corner}", "corner_relief": {relief}}}"#));
            let o = built(&mut doc);
            let (runs, h) = s(h);
            // Closed, one wall runs from the bend's end to the corner, and the other to 2 + 0.2 from it.
            let more = if corner == "closed" { 4.0 * ((4.0 + h) + (4.0 + h - 2.2)) * 32.0 } else { 0.0 };
            let what = format!("{relief} {corner}");
            close(volume(&o), sheet - 4.0 * quarter * 2.0 + runs * section(Q, 2.0, 2.0, 16.0) + more, &what);
            let flat = doc.flat_pattern(&o, None).unwrap();
            close(flat_volume(&flat), sheet - 4.0 * quarter * 2.0 + runs * laid(Q, 2.0, 2.0, 16.0, 0.45) + more, &format!("{what}: laid flat"));
        }
    }
}

/// Each corner on its own: one closed with the other flange over, one closed the usual way, the others open, one round.
#[test]
fn each_corner_can_be_its_own() {
    let mut doc = Document::new();
    plate(&mut doc);
    let id = add(&mut doc, &format!(r#"{{"type": "flange", "edges": {FOUR}, "length": 20}}"#));
    let o = built(&mut doc);
    // Which bend is on which side.
    let mut side = [9u32; 4];
    for (k, p) in [v3(50.0, 0.0, 10.0), v3(100.0, 30.0, 10.0), v3(50.0, 60.0, 10.0), v3(0.0, 30.0, 10.0)].iter().enumerate() {
        for n in 0..4 {
            let f = id.region_side(n, 1).tag();
            let body = o.body.as_ref().unwrap();
            if body.faces.iter().enumerate().any(|(i, x)| x.tag == f && body.face_aabb(i).inflated(1e-6).contains(*p)) {
                side[k] = n;
            }
        }
    }
    let [south, east, north, west] = side;
    assert!(side.iter().all(|s| *s < 4), "{side:?}");
    let open = volume(&o);
    let with = |over: u32| {
        format!(
            r#"{{"type": "flange", "edges": {FOUR}, "length": 20, "corners": [{{"between": [{east}, {north}], "corner": "closed", "over": {over}, "gap": 0.5}}, {{"between": [{south}, {west}], "relief": {{"type": "round", "size": 4}}}}]}}"#
        )
    };
    for over in [east, north] {
        doc.edit(id, op(&with(over))).unwrap();
        let o = built(&mut doc);
        let less = 2.0 * 2.0 * section(Q, 2.0, 2.0, 16.0) + 2.0 * PI;
        close(volume(&o), open - less + (4.0 + 1.5) * 32.0, "one closed, one round");
        // The one over reaches the corner with both its faces, and the other stops the gap short of its inside.
        assert_eq!(has(&o, v3(98.0, 60.0, 20.0)), over == east);
        assert_eq!(has(&o, v3(100.0, 58.0, 20.0)), over == north);
        assert_eq!(has(&o, v3(97.5, 58.0, 20.0)), over == east);
        assert_eq!(has(&o, v3(98.0, 57.5, 20.0)), over == north);
        doc.flat_pattern(&o, None).unwrap();
        let again = Document::load_text(&doc.save_text()).unwrap();
        assert_eq!(again.to_json(), doc.to_json());
    }
    // Sides across the tray from each other share no corner.
    doc.edit(id, op(&format!(r#"{{"type": "flange", "edges": {FOUR}, "length": 20, "corners": [{{"between": [{south}, {north}], "corner": "closed"}}]}}"#))).unwrap();
    assert!(failure(&mut doc).contains("don't meet at a corner"));
}

/// Flanges of two radii meeting at a corner, open and closed: each stops where the other's bend starts.
#[test]
fn a_corner_between_bends_of_two_radii() {
    let two = r#"{"any": [{"near": [50, 60, 2]}, {"near": [100, 30, 2]}]}"#;
    for corner in ["open", "closed"] {
        for big in [0, 1] {
            let mut doc = Document::new();
            plate(&mut doc);
            add(&mut doc, &format!(r#"{{"type": "flange", "edges": {two}, "length": 20, "corner": "{corner}", "bends": [{{"bend": {big}, "bend_radius": 5}}]}}"#));
            let o = built(&mut doc);
            // The one at radius 5 is cut back 7 and has 13 of wall; which side it's on, its place says.
            let north_big = has(&o, v3(0.0, 53.0, 0.0));
            let (cn, ce) = if north_big { (7.0, 4.0) } else { (4.0, 7.0) };
            let sec = |c: f64| section(Q, c - 2.0, 2.0, 20.0 - c);
            let mut want = (100.0 - ce) * (60.0 - cn) * 2.0 + (100.0 - ce) * sec(cn) + (60.0 - cn) * sec(ce);
            if corner == "closed" {
                // The one on x = 100 runs over: to y = 60; the other to within the gap of its inside, x = 98.
                want += cn * (20.0 - ce) * 2.0 + (98.0 - 0.2 - (100.0 - ce)) * (20.0 - cn) * 2.0;
            }
            close(volume(&o), want, &format!("{corner}, bend {big} at radius 5"));
            doc.flat_pattern(&o, None).unwrap();
        }
    }
}

/// Folds put on in two features come out just as they do in one, at open corners, closed ones, with either over, and
/// with hems and flanges leaning back.
#[test]
fn a_later_feature_makes_the_corners_one_would() {
    let folds = [
        (r#""type": "flange", "length": 20"#, "outer"),
        (r#""type": "flange", "length": 20"#, "inner"),
        (r#""type": "flange", "length": 20"#, "bend"),
        (r#""type": "flange", "length": 20, "corner": "closed""#, "outer"),
        (r#""type": "flange", "length": 20, "corner": "closed", "gap": 0.7"#, "bend"),
        (r#""type": "flange", "length": 20, "degrees": 120"#, "outer"),
        (r#""type": "flange", "length": 20, "degrees": 60, "corner_relief": "round""#, "outer"),
        (r#""type": "flange", "length": 20, "corner": "closed", "corner_relief": "square""#, "inner"),
        (r#""type": "hem", "kind": "rounded", "length": 10"#, "outer"),
        (r#""type": "hem", "kind": "teardrop", "length": 3, "bend_radius": 3"#, "outer"),
    ];
    let sorted = |o: &Outcome| {
        let mut v: Vec<[i64; 3]> = o.body.as_ref().unwrap().vertices.iter().map(|p| [p.x, p.y, p.z].map(|c| (c * 1e6).round() as i64)).collect();
        v.sort_unstable();
        v
    };
    for (fold, alignment) in folds {
        for flip in [false, true] {
            let fields = format!(r#"{fold}, "alignment": "{alignment}", "flip": {flip}"#);
            let mut one = Document::new();
            plate(&mut one);
            add(&mut one, &format!(r#"{{{fields}, "edges": {FOUR}}}"#));
            let o1 = built(&mut one);
            let mut two = Document::new();
            plate(&mut two);
            add(&mut two, &format!(r#"{{{fields}, "edges": {{"any": [{{"near": [50, 0, 2]}}, {{"near": [50, 60, 2]}}]}}}}"#));
            built(&mut two);
            // Wherever those cut the plate back to, by names.
            add(&mut two, &format!(r#"{{{fields}, "edges": {{"any": [{{"between": ["f2:end", "f2:side.1"]}}, {{"between": ["f2:end", "f2:side.3"]}}]}}}}"#));
            let o2 = built(&mut two);
            close(volume(&o2), volume(&o1), &fields);
            assert_eq!(sorted(&o1), sorted(&o2), "{fields}: the same corners");
            let (f1, f2) = (one.flat_pattern(&o1, None).unwrap(), two.flat_pattern(&o2, None).unwrap());
            close(flat_volume(&f2), flat_volume(&f1), &format!("{fields}: laid flat"));
        }
    }
}

/// A corner with an earlier feature's bend is named by it, and the earlier one's own names stay as they were.
#[test]
fn a_corner_with_an_earlier_bend_can_be_its_own() {
    let mut doc = Document::new();
    plate(&mut doc);
    add(&mut doc, r#"{"type": "flange", "edges": {"between": ["f2:end", "f2:side.2"]}, "length": 20}"#);
    let before = face_names(built(&mut doc).body.as_ref().unwrap());
    add(&mut doc, r#"{"type": "flange", "edges": {"between": ["f2:end", "f2:side.1"]}, "length": 20, "corners": [{"between": [0, "f3:bend.0"], "corner": "closed", "over": "f3:bend.0"}]}"#);
    let o = built(&mut doc);
    // The earlier one, on y = 60, runs over the new one's end at x = 100.
    assert!(has(&o, v3(100.0, 58.0, 20.0)) && has(&o, v3(98.0, 57.8, 20.0)));
    close(volume(&o), 96.0 * 56.0 * 2.0 + (96.0 + 56.0) * section(Q, 2.0, 2.0, 16.0) + (4.0 + 1.8) * 32.0, "closed over");
    let after = face_names(o.body.as_ref().unwrap());
    // Only the plate's side there goes, as a flange along it does away with it.
    for name in before.iter().filter(|n| *n != "f2:side.1") {
        assert!(after.contains(name), "{name} went: {after:?}");
    }
    assert_eq!(doc.bend_table(&o, None).unwrap().iter().map(|r| r.name.clone()).collect::<Vec<_>>(), ["f3:bend.0", "f4:bend.0"]);
    // What's cut off and carried on is still the earlier one's: its sides, and its end, which alone runs into the plate's
    // side and closed over the corner is in two. The new one has the undersides of both
    // over the hole.
    let of = |o: &Outcome, id: u32| -> Vec<String> {
        let mut names: Vec<String> = o.body.as_ref().unwrap().faces.iter().filter(|f| f.tag.feature == id).map(|f| FaceRef::from_tag(f.tag).name()).collect();
        names.sort();
        names
    };
    let fold = |id: u32, ends: &[&str], more: &[&str]| -> Vec<String> {
        let sides = (0..5).map(|n| format!("side.{n}"));
        ends.iter().map(|e| e.to_string()).chain(sides).chain(more.iter().map(|m| m.to_string())).map(|n| format!("f{id}:{n}")).collect()
    };
    assert_eq!(of(&o, 3), fold(3, &["end", "end"], &[]));
    assert_eq!(of(&o, 4), fold(4, &[], &["side.5", "side.5", "start", "start"]));
    let mut open = Document::new();
    plate(&mut open);
    add(&mut open, r#"{"type": "flange", "edges": {"between": ["f2:end", "f2:side.2"]}, "length": 20}"#);
    add(&mut open, r#"{"type": "flange", "edges": {"between": ["f2:end", "f2:side.1"]}, "length": 20}"#);
    let o2 = built(&mut open);
    assert_eq!((of(&o2, 3), of(&o2, 4)), (fold(3, &["end"], &[]), fold(4, &[], &["start"])), "at an open corner");
    // Naming a feature's bend needs that feature to come first.
    assert!(doc.delete(FeatureId(3)).is_err());
    // Along the side of the flange, whose bend was made on the plate, there's no corner to make: a span stays clear.
    let mut doc = Document::new();
    plate(&mut doc);
    add(&mut doc, r#"{"type": "flange", "edges": {"near": [50, 60, 2]}, "length": 20}"#);
    let on_end = |span: &str| format!(r#"{{"type": "flange", "edges": {{"near": [100, 58, 12]}}, "length": 15{span}}}"#);
    let id = add(&mut doc, &on_end(""));
    let why = failure(&mut doc);
    assert!(why.contains("the wall its own bend was made on"), "{why}");
    doc.edit(id, op(&on_end(r#", "span": {"width": 8}"#))).unwrap();
    let o = built(&mut doc);
    let base = 56.0 * 200.0 + 100.0 * section(Q, 2.0, 2.0, 16.0);
    close(volume(&o), base - 2.0 * (8.0 * 4.0 + 2.0 * 2.0 * 6.0) + 8.0 * section(Q, 2.0, 2.0, 11.0), "a flange on the flange's side");
    doc.flat_pattern(&o, None).unwrap();
}

// ----- Shut hems and arcs -----

/// A hem with no gap lies on its wall: half a disc of the thickness, then the wall, 2 thicknesses high.
#[test]
fn a_hem_folded_shut() {
    for flip in [false, true] {
        let mut doc = Document::new();
        plate(&mut doc);
        add(&mut doc, &format!(r#"{{"type": "hem", "kind": "straight", "gap": 0, "edges": {{"near": [50, 60, 2]}}, "length": 10, "flip": {flip}}}"#));
        let o = built(&mut doc);
        // Its outside is where the edge was, so the plate is cut back by 2, and 8 of the hem is straight.
        close(volume(&o), 58.0 * 200.0 + 100.0 * section(PI, 0.0, 2.0, 8.0), "shut");
        let body = o.body.as_ref().unwrap();
        let b = body.aabb();
        close(b.max.y, 60.0, "its outside");
        close(b.max.z - b.min.z, 4.0, "two thicknesses");
        close(if flip { -b.min.z } else { b.max.z - 2.0 }, 2.0, "on the side it's folded to");
        let flat = doc.flat_pattern(&o, None).unwrap();
        close(flat_volume(&flat), 58.0 * 200.0 + 100.0 * laid(PI, 0.0, 2.0, 8.0, 0.45), "laid flat");
        let row = &doc.bend_table(&o, None).unwrap()[0];
        assert_eq!((row.up, row.name.as_str()), (!flip, "f3:bend.0"));
        close(row.degrees, 180.0, "half a turn");
        close(row.radius, 0.0, "no radius");
    }
    // On both sides of one wall, the walls under them can't both be seen, and it says so.
    let mut doc = Document::new();
    plate(&mut doc);
    add(&mut doc, r#"{"type": "hem", "kind": "straight", "gap": 0, "edges": {"near": [50, 60, 2]}, "length": 10}"#);
    add(&mut doc, r#"{"type": "hem", "kind": "straight", "gap": 0, "edges": {"near": [50, 0, 2]}, "length": 10, "flip": true}"#);
    let o = built(&mut doc);
    let why = doc.flat_pattern(&o, None).unwrap_err().to_string();
    assert!(why.contains("folded shut"), "{why}");
}

/// Arcs in a chain are bends at the radius they're drawn: one inside, one outside, an S of two with no wall between, and
/// arcs at either end.
#[test]
fn arcs_in_a_chain_are_bends() {
    let chain = |start: &str, moves: &str, flip: bool| {
        let mut doc = Document::new();
        add(&mut doc, &format!(r#"{{"type": "sketch", "regions": [{{"outer": {{"type": "open_path", "start": {start}, "moves": [{moves}]}}}}]}}"#));
        add(&mut doc, &format!(r#"{{"type": "sheet_metal", "sketch": 1, "thickness": 2, "depth": 30, "flip": {flip}}}"#));
        doc
    };
    let check = |doc: &mut Document, walls: f64, bends: &[(f64, f64)], what: &str| {
        let o = built(doc);
        close(volume(&o), 30.0 * bends.iter().map(|(a, r)| section(*a, *r, 2.0, 0.0)).fold(walls * 2.0, |s, x| s + x), what);
        let flat = doc.flat_pattern(&o, None).unwrap();
        close(flat_volume(&flat), 30.0 * bends.iter().map(|(a, r)| laid(*a, *r, 2.0, 0.0, 0.45)).fold(walls * 2.0, |s, x| s + x), &format!("{what}: laid flat"));
        let rows = doc.bend_table(&o, None).unwrap();
        assert_eq!(rows.len(), bends.len(), "{what}");
        for r in &rows {
            assert!(bends.iter().any(|(a, b)| (a.to_degrees() - r.degrees).abs() < 1e-6 && (b - r.radius).abs() < 1e-9), "{what}: {r:?}");
        }
        rows
    };
    for flip in [false, true] {
        // A line, a quarter turn left of radius 10, a line. The sheet's inside the turn, or flipped, outside.
        let r = if flip { 10.0 } else { 8.0 };
        let mut doc = chain("[0, 0]", r#"{"line_to": [50, 0]}, {"arc_to": [60, 10], "center": [50, 10], "ccw": true}, {"line_to": [60, 40]}"#, flip);
        check(&mut doc, 80.0, &[(Q, r)], "one arc");
        // Then straight into a quarter turn right of radius 6, and a line with a corner in it after.
        let mut doc = chain(
            "[0, 0]",
            r#"{"line_to": [50, 0]}, {"arc_to": [60, 10], "center": [50, 10], "ccw": true}, {"arc_to": [66, 16], "center": [66, 10], "ccw": false}, {"line_to": [90, 16]}, {"line_to": [90, 40]}"#,
            flip,
        );
        let (r2, back) = if flip { (4.0, 2.0) } else { (6.0, 4.0) };
        let rows = check(&mut doc, 50.0 + (24.0 - back) + (24.0 - back), &[(Q, r), (Q, r2), (Q, 2.0)], "an S");
        assert_ne!(rows[0].up, rows[1].up);
        // Starting and ending with arcs, one of three quarters of a turn.
        let mut doc = chain(
            "[-10, 10]",
            r#"{"arc_to": [0, 0], "center": [0, 10], "ccw": true}, {"line_to": [50, 0]}, {"arc_to": [40, 10], "center": [50, 10], "ccw": true}"#,
            flip,
        );
        check(&mut doc, 50.0, &[(Q, r), (1.5 * PI, r)], "arcs at the ends");
    }
    // A radius of its own is for a bend at a corner: an arc has the one it's drawn at. And an arc has to leave an inside.
    let mut doc = chain("[0, 0]", r#"{"line_to": [50, 0]}, {"arc_to": [60, 10], "center": [50, 10], "ccw": true}"#, false);
    doc.edit_bend("f2:bend.0", Some(Some(3.0.into())), None).unwrap();
    assert!(failure(&mut doc).contains("the radius is the one it's drawn at") || failure(&mut doc).contains("its radius is the one it's drawn at"));
    let mut doc = chain("[0, 0]", r#"{"line_to": [50, 0]}, {"arc_to": [51.5, 1.5], "center": [50, 1.5], "ccw": true}"#, false);
    assert!(failure(&mut doc).contains("leaves none inside"));
}

// ----- Cuts and tabs -----

/// A slot right across a bend, and notches into it whose sides are square to its axis or go through it, are the same on
/// both sides of the sheet, so they come out exactly.
#[test]
fn cuts_square_through_a_bend_come_out_in_the_flat() {
    let base = |doc: &mut Document| {
        plate(doc);
        add(doc, r#"{"type": "flange", "edges": {"near": [50, 60, 2]}, "length": 20}"#);
    };
    let flat_all = 56.0 * 200.0 + 100.0 * laid(Q, 2.0, 2.0, 16.0, 0.45);
    // A slot 10 wide from y = 50 up through the bend to z = 10, drawn from the side and cut along x.
    let mut doc = Document::new();
    base(&mut doc);
    add(&mut doc, r#"{"type": "sketch", "plane": {"origin": [40, 0, 0], "z": [1, 0, 0], "x": [0, 1, 0]}, "regions": [{"outer": {"type": "rect", "x": 50, "y": -5, "w": 20, "h": 15}}]}"#);
    add(&mut doc, r#"{"type": "extrude", "sketch": 4, "length": 10, "mode": "remove"}"#);
    let o = built(&mut doc);
    close(volume(&o), 56.0 * 200.0 + 100.0 * section(Q, 2.0, 2.0, 16.0) - 10.0 * (section(Q, 2.0, 2.0, 6.0) + 12.0), "slotted");
    let flat = doc.flat_pattern(&o, None).unwrap();
    close(flat_volume(&flat), flat_all - 10.0 * (laid(Q, 2.0, 2.0, 6.0, 0.45) + 12.0), "the slot laid flat");
    assert_eq!(flat.bends.len(), 2);
    let row = &doc.bend_table(&o, None).unwrap()[0];
    assert_eq!((row.pieces, row.name.as_str()), (2, "f3:bend.0"));
    close(row.length, 90.0, "what's left of its line");
    // The bend's axis is at y = 56, z = 4. A window through its middle third, between planes through the axis at 30 and 60
    // degrees, from x = 40 to 50, and one from its start to 30 degrees, from x = 70 to 80.
    let ray = |d: f64| {
        let a = f64::to_radians(d);
        format!("[{}, {}]", 56.0 + 10.0 * a.sin(), 4.0 - 10.0 * a.cos())
    };
    let mut doc = Document::new();
    base(&mut doc);
    for (x, d0, d1) in [(40, 30.0, 60.0), (70, 0.0, 30.0)] {
        let s = add(&mut doc, &format!(r#"{{"type": "sketch", "plane": {{"origin": [{x}, 0, 0], "z": [1, 0, 0], "x": [0, 1, 0]}}, "regions": [{{"outer": {{"type": "path", "start": [56, 4], "moves": [{{"line_to": {}}}, {{"line_to": {}}}]}}}}]}}"#, ray(d0), ray(d1)));
        add(&mut doc, &format!(r#"{{"type": "extrude", "sketch": {}, "length": 10, "mode": "remove"}}"#, s.0));
    }
    let o = built(&mut doc);
    let third = Q / 3.0;
    close(volume(&o), 56.0 * 200.0 + 100.0 * section(Q, 2.0, 2.0, 16.0) - 20.0 * section(third, 2.0, 2.0, 0.0), "with windows");
    let flat = doc.flat_pattern(&o, None).unwrap();
    close(flat_volume(&flat), flat_all - 20.0 * laid(third, 2.0, 2.0, 0.0, 0.45), "the windows laid flat");
    // The first is across its middle line, the second isn't.
    assert_eq!(flat.bends.len(), 2);
}

/// A tab on the plate's edge beside the end of a bend: refused with nothing between them, and with a relief, cut clear of
/// it all the way out, and into the plate past the bend's start.
#[test]
fn a_tab_beside_a_bend_takes_a_relief() {
    let made = |relief: &str| {
        let mut doc = Document::new();
        plate(&mut doc);
        add(&mut doc, r#"{"type": "flange", "edges": {"near": [50, 60, 2]}, "length": 20, "alignment": "bend", "span": {"left": 0, "right": 40}, "relief": "tear"}"#);
        add(&mut doc, r#"{"type": "sketch", "regions": [{"outer": {"type": "rect", "x": 10, "y": 55, "w": 30, "h": 30}}]}"#);
        add(&mut doc, &format!(r#"{{"type": "tab", "sketch": 4{relief}}}"#));
        doc
    };
    assert!(failure(&mut made("")).contains("up against the end of a bend"));
    let base = 12000.0 + 60.0 * section(Q, 2.0, 2.0, 16.0) + 30.0 * 25.0 * 2.0;
    let flat = 12000.0 + 60.0 * laid(Q, 2.0, 2.0, 16.0, 0.45) + 30.0 * 25.0 * 2.0;
    for (relief, area) in [
        (r#", "relief": {"type": "rectangle", "width": 3, "depth": 4}"#, 3.0 * 29.0),
        (r#", "relief": "obround""#, 2.0 * 26.0 + PI / 2.0),
        (r#", "relief": "tear""#, 0.2 * 25.0),
    ] {
        let mut doc = made(relief);
        let o = built(&mut doc);
        close(volume(&o), base - 2.0 * area, relief);
        close(flat_volume(&doc.flat_pattern(&o, None).unwrap()), flat - 2.0 * area, &format!("{relief}: laid flat"));
    }
}

#[test]
fn what_the_choices_refuse_says_why() {
    let refused = |feature: &str, want: &str| {
        let mut doc = Document::new();
        plate(&mut doc);
        add(&mut doc, feature);
        let why = failure(&mut doc);
        assert!(why.contains(want), "{want}: {why}");
    };
    let one = r#""type": "flange", "edges": {"near": [50, 60, 2]}, "length": 20"#;
    refused(&format!(r#"{{{one}, "span": {{"left": 60, "right": 50}}}}"#), "doesn't fit on it");
    refused(&format!(r#"{{{one}, "span": {{"width": 120}}}}"#), "doesn't fit on it");
    refused(&format!(r#"{{{one}, "span": {{"left": 1}}, "relief": "obround"}}"#), "leaves no room for an obround relief");
    refused(&format!(r#"{{{one}, "span": {{"left": 9}}, "relief": {{"type": "obround", "width": 4, "depth": 1}}}}"#), "at least that deep");
    // An arc that leaves off at a corner.
    let mut doc = Document::new();
    add(&mut doc, r#"{"type": "sketch", "regions": [{"outer": {"type": "open_path", "start": [0, 0], "moves": [{"line_to": [30, 0]}, {"arc_to": [40, 10], "center": [30, 10], "ccw": true}, {"line_to": [70, 10]}]}}]}"#);
    add(&mut doc, r#"{"type": "sheet_metal", "sketch": 1, "thickness": 2, "depth": 20}"#);
    assert!(failure(&mut doc).contains("leaves an arc at an angle of 90.0000"));
    // Close to a corner another flange is on, but not at it.
    let two = r#""type": "flange", "edges": {"any": [{"near": [50, 60, 2]}, {"near": [100, 30, 2]}]}, "length": 20"#;
    refused(&format!(r#"{{{two}, "span": {{"left": 5, "right": 5}}}}"#), "short of a corner it shares");
    let read = |text: &str| read_op(&json::parse(text).unwrap(), &[]).map(|_| ()).unwrap_err().to_string();
    assert!(read(&format!(r#"{{{one}, "span": {{"left": 1, "right": 1, "width": 5}}}}"#)).contains("not all three"));
    assert!(read(&format!(r#"{{{one}, "relief": "slot"}}"#)).contains("\"rectangle\", \"obround\" or \"tear\""));
    assert!(read(&format!(r#"{{{one}, "relief": {{"type": "tear", "width": 1}}}}"#)).contains("a tear has no"));
    assert!(read(&format!(r#"{{{one}, "corners": [{{"between": [0, 1], "over": 2}}]}}"#)).contains("one of the two"));
    assert!(read(&format!(r#"{{{one}, "bends": [{{"bend": 0}}, {{"bend": 0}}]}}"#)).contains("twice"));
    assert!(read(r#"{"type": "tab", "sketch": 1, "span": {"left": 1}}"#).contains("unknown field"));
}

/// Where a plate goes on past the end of an edge, at an angle, round a corner or out past a corner turning in, it's cut
/// back beside the bend: all that's in the way, or as wide as a relief.
#[test]
fn a_plate_that_goes_on_past_its_flange_is_cut_back() {
    let fold = |outline: &str, near: &str, more: &str| {
        let mut doc = Document::new();
        add(&mut doc, &format!(r#"{{"type": "sketch", "regions": [{{"outer": {outline}}}]}}"#));
        add(&mut doc, r#"{"type": "sheet_metal", "sketch": 1, "thickness": 2}"#);
        let plate = volume(&doc.rebuild(None));
        add(&mut doc, &format!(r#"{{"type": "flange", "edges": {{"near": {near}}}, "length": 20{more}}}"#));
        let o = built(&mut doc);
        (volume(&o) - plate, flat_volume(&doc.flat_pattern(&o, None).unwrap()) - plate)
    };
    // One side of a hexagon with sides of 40, whose others go off at 60 degrees. Within 4 of the edge the plate goes on for
    // 2.3 either side, more than a relief 2 wide and 2 deeper, and within 3 for 1.7, which all goes.
    let h = 20.0 * 3f64.sqrt();
    let hexagon = format!(r#"{{"type": "polygon", "points": [[-20, {}], [20, {}], [40, 0], [20, {h}], [-20, {h}], [-40, 0]]}}"#, -h, -h);
    for (r, gone) in [(2.0, 12.0 - 2.0 * 3f64.sqrt()), (1.0, 4.5 / 3f64.sqrt())] {
        let (v, flat) = fold(&hexagon, &format!("[0, {h}, 2]"), &format!(r#", "bend_radius": {r}"#));
        let cut = (40.0 * (r + 2.0) + 2.0 * gone) * 2.0;
        close(v, 40.0 * section(Q, r, 2.0, 18.0 - r) - cut, "on a hexagon");
        close(flat, 40.0 * laid(Q, r, 2.0, 18.0 - r, 0.45) - cut, "on a hexagon, laid flat");
    }
    // Between two rounded corners.
    let round = r#"{"type": "rounded_rect", "cx": 0, "cy": 0, "w": 100, "h": 60, "r": 10}"#;
    let past = |x: f64| 10.0 * x - (x * (100.0 - x * x).sqrt() + 100.0 * (x / 10.0).asin()) / 2.0;
    let (v, _) = fold(round, "[0, 30, 2]", "");
    close(v, 80.0 * section(Q, 2.0, 2.0, 16.0) - (320.0 + 2.0 * (12.0 - past(2.0))) * 2.0, "between rounded corners");
    // At a corner turning in, the relief goes on beside the flange as far as that reaches laid flat, and just past it.
    let ell = r#"{"type": "polygon", "points": [[0, 0], [100, 0], [100, 30], [40, 30], [40, 60], [0, 60]]}"#;
    let long = Q * 4.0 + 16.0 + 0.2;
    let (v, flat) = fold(ell, "[70, 30, 2]", "");
    let cut = (240.0 + 2.0 * (2.0 + long)) * 2.0;
    close(v, 60.0 * section(Q, 2.0, 2.0, 16.0) - cut, "at an inside corner");
    close(flat, 60.0 * laid(Q, 2.0, 2.0, 16.0, 0.45) - cut, "at an inside corner, laid flat");
    // With the bend outside the edge nothing is cut back from it, but beside it still is.
    let (v, _) = fold(ell, "[70, 30, 2]", r#", "alignment": "bend""#);
    close(v, 60.0 * section(Q, 2.0, 2.0, 16.0) - 2.0 * (2.0 + long) * 2.0, "with the bend outside the edge");
}

/// Two flanges at a corner of 60 degrees each stop where the lines their bends start on cross, which is 4 times the
/// square root of 3 along for bends 4 back, and at 120 degrees 4 along. Hems at 120 stop clear of each other's ends.
#[test]
fn flanges_meet_at_corners_that_are_not_square() {
    let h = 40.0 * 3f64.sqrt();
    let two = |points: &str, near: [&str; 2], fold: &str| {
        let mut doc = Document::new();
        add(&mut doc, &format!(r#"{{"type": "sketch", "regions": [{{"outer": {{"type": "polygon", "points": {points}}}}}]}}"#));
        add(&mut doc, r#"{"type": "sheet_metal", "sketch": 1, "thickness": 2}"#);
        let plate = volume(&doc.rebuild(None));
        add(&mut doc, &format!(r#"{{{fold}, "edges": {{"any": [{{"near": {}}}, {{"near": {}}}]}}}}"#, near[0], near[1]));
        let o = built(&mut doc);
        doc.flat_pattern(&o, None).unwrap();
        volume(&o) - plate
    };
    let s3 = 3f64.sqrt();
    let flange = r#""type": "flange", "length": 20"#;
    // A triangle with sides of 80, folded on two. The strips cut back overlap at the corner in a rhombus 4 across.
    let v = two(&format!("[[0, 0], [80, 0], [40, {h}]]"), ["[40, 0, 2]", &format!("[60, {}, 2]", h / 2.0)], flange);
    let cut = 2.0 * (320.0 - 16.0 / s3) - 32.0 / s3;
    close(v, 2.0 * (80.0 - 4.0 * s3) * section(Q, 2.0, 2.0, 16.0) - cut * 2.0, "at 60 degrees");
    // A hexagon with sides of 40, on two beside each other, with the plate cut back past their far ends as well.
    let g = h / 2.0;
    let hexagon = format!("[[-20, {}], [20, {}], [40, 0], [20, {g}], [-20, {g}], [-40, 0]]", -g, -g);
    let near = [format!("[0, {g}, 2]"), format!("[30, {}, 2]", g / 2.0)];
    let v = two(&hexagon, [&near[0], &near[1]], flange);
    let cut = 320.0 - 16.0 / s3 + 2.0 * (12.0 - 2.0 * s3);
    close(v, 2.0 * 36.0 * section(Q, 2.0, 2.0, 16.0) - cut * 2.0, "at 120 degrees");
    // Hems that reach 10 back, and keep 0.2 between them.
    let v = two(&hexagon, [&near[0], &near[1]], r#""type": "hem", "kind": "straight", "length": 10, "gap": 1"#);
    let cut = 200.0 - 6.25 / s3 + 2.0 * (6.25 / s3 / 2.0);
    close(v, 2.0 * (40.0 - 10.2 * 2.0 / s3) * section(PI, 0.5, 2.0, 7.5) - cut * 2.0, "hems at 120 degrees");
}

/// Walls that only touch would come out as one solid, so a fold that ends right against another is refused, and so is a
/// flat whose parts meet with nothing between them.
#[test]
fn sheets_that_only_touch_are_refused() {
    // A lid from the top of one side, as long as from there to the inside of the other, 40 high.
    let lid = |length: f64| {
        let mut doc = Document::new();
        plate(&mut doc);
        add(&mut doc, r#"{"type": "flange", "edges": {"near": [0, 30, 2]}, "length": 30}"#);
        add(&mut doc, r#"{"type": "flange", "edges": {"near": [100, 30, 2]}, "length": 40}"#);
        add(&mut doc, &format!(r#"{{"type": "flange", "edges": {{"near": [2, 30, 30]}}, "length": {length}}}"#));
        doc
    };
    built(&mut lid(97.9));
    assert!(failure(&mut lid(98.0)).contains("lies against the part"));
    assert!(failure(&mut lid(98.5)).contains("runs into the part"));
    // Flanges on both sides of a slot. Laid flat each reaches a quarter turn at 2.9 and 16 on from 4 inside its edge.
    let slot = |width: f64| {
        let mut doc = Document::new();
        add(&mut doc, &format!(r#"{{"type": "sketch", "regions": [{{"outer": {{"type": "rect", "x": 0, "y": 0, "w": 100, "h": 60}}, "holes": [{{"type": "rect", "x": 30, "y": 15, "w": {width}, "h": 30}}]}}]}}"#));
        add(&mut doc, r#"{"type": "sheet_metal", "sketch": 1, "thickness": 2}"#);
        add(&mut doc, &format!(r#"{{"type": "flange", "edges": {{"any": [{{"near": [30, 30, 2]}}, {{"near": [{}, 30, 2]}}]}}, "length": 20}}"#, 30.0 + width));
        let o = built(&mut doc);
        doc.flat_pattern(&o, None).map(|f| flat_volume(&f)).map_err(|e| e.to_string())
    };
    let both = 2.0 * (Q * 2.9 + 12.0);
    assert!(slot(both + 0.1).is_ok());
    assert!(slot(both).unwrap_err().contains("lie against each other"));
    assert!(slot(both - 0.1).unwrap_err().contains("lie over each other"));
}
