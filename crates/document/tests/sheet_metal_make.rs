//! Turning a part into sheet metal, joining walls and ripping them, each checked against volumes worked out by hand, and
//! laid flat.

use coreshape::*;
use coreshape_document::*;
use coreshape::topo::Face;
use std::f64::consts::PI;

fn op(text: &str) -> Op {
    read_op(&json::parse(text).unwrap_or_else(|e| panic!("{text}: {e:?}")), &[]).unwrap_or_else(|e| panic!("{text}: {e}"))
}

fn made(features: &[&str]) -> Document {
    let mut doc = Document::new();
    for f in features {
        doc.add(op(f)).unwrap();
    }
    doc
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

fn flat_volume(doc: &Document, o: &Outcome) -> f64 {
    let flat = doc.flat_pattern(o, None).unwrap();
    validate(&flat.body).unwrap_or_else(|e| panic!("{e:?}"));
    mass_properties(&flat.body).volume
}

fn close(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() <= 1e-7 * want.abs().max(1.0), "{what}: got {got}, expected {want}");
}

const Q: f64 = PI / 2.0;

/// A bend's section at inner radius `r` in a sheet 2 thick, and what it is laid flat with the default k-factor.
fn bend(a: f64, r: f64) -> f64 {
    a * 2.0 * (r + 1.0)
}

fn strip(a: f64, r: f64) -> f64 {
    a * (r + 0.9) * 2.0
}

const BLOCK: [&str; 2] = [
    r#"{"type": "sketch", "regions": [{"outer": {"type": "rect", "x": 0, "y": 0, "w": 100, "h": 60}}]}"#,
    r#"{"type": "extrude", "sketch": 1, "length": 30}"#,
];
/// The block's bottom and sides kept, bent along the bottom's edges and ripped up the corners.
const TRAY: &str = r#"{"type": "convert", "faces": ["f2:start", "f2:side.0", "f2:side.1", "f2:side.2", "f2:side.3"], "bend_edges": {"on_face": "f2:start"}, "thickness": 2"#;

/// A solid block and a shelled one come out the same tray, which is the one four flanges with closed corners make. Each
/// bend is a quarter turn with the block's faces outside it, so each wall is cut back 4 for it, and at each corner the
/// wall listed later stops 2.2 from the edge, the thickness and the gap.
#[test]
fn a_block_and_a_shelled_box_become_trays() {
    let walls = (320.0 - 4.0 * 2.2) * 26.0 * 2.0;
    let base = 92.0 * 52.0 * 2.0;
    let shell = r#"{"type": "shell", "open": ["f2:end"], "thickness": 2}"#;
    let solid = made(&[BLOCK[0], BLOCK[1], &format!("{TRAY}}}")]);
    let shelled = made(&[BLOCK[0], BLOCK[1], shell, &format!("{TRAY}}}")]);
    for (mut doc, id) in [(solid, 3), (shelled, 4)] {
        let o = built(&mut doc);
        close(volume(&o), base + 288.0 * bend(Q, 2.0) + walls, "the tray");
        close(flat_volume(&doc, &o), base + 288.0 * strip(Q, 2.0) + walls, "laid flat");
        let b = o.body.as_ref().unwrap().aabb();
        assert!(b.min.dist(v3(0.0, 0.0, 0.0)) < 1e-9 && b.max.dist(v3(100.0, 60.0, 30.0)) < 1e-9, "its outside is the block's");
        // The side listed first keeps its edge at a corner, and the next stops short of its inside.
        let has = |p: Vec3| o.body.as_ref().unwrap().vertices.iter().any(|q| q.dist(p) < 1e-9);
        assert!(has(v3(100.0, 0.0, 30.0)) && has(v3(100.0, 2.2, 30.0)) && !has(v3(97.8, 0.0, 30.0)));
        let names: Vec<String> = doc.bend_table(&o, None).unwrap().into_iter().map(|r| r.name).collect();
        assert!(doc.bend_table(&o, None).unwrap().iter().all(|r| r.up), "the sides go up from the bottom");
        for f in o.body.as_ref().unwrap().faces.iter().filter(|f| FaceRef::from_tag(f.tag).name() == format!("f{id}:start")) {
            let Surface::Plane(p) = f.surface else { panic!("a wall's face is flat") };
            let mid = v3(50.0, 30.0, 15.0);
            assert!(f.outward_normal(p.origin).dot(mid - p.origin) < 0.0, "the faces kept are the outside ones");
        }
        assert_eq!(names, (0..4).map(|n| format!("f{id}:bend.{n}")).collect::<Vec<_>>());
    }
    let mut flanged = made(&[
        BLOCK[0],
        r#"{"type": "sheet_metal", "sketch": 1, "thickness": 2}"#,
        r#"{"type": "flange", "edges": {"on_face": "f2:end"}, "length": 30, "corner": "closed"}"#,
    ]);
    let o = built(&mut flanged);
    close(volume(&o), base + 288.0 * bend(Q, 2.0) + walls, "from flanges");
}

/// The sheet outside the faces: they're the insides of the bends, cut back by the radius alone, and at a corner the walls
/// lean apart, so one only stops the gap short.
#[test]
fn a_sheet_outside_the_faces() {
    let mut doc = made(&[BLOCK[0], BLOCK[1], &format!(r#"{TRAY}, "flip": true, "minimal_gap": 0.5}}"#)]);
    let o = built(&mut doc);
    let (base, walls) = (96.0 * 56.0 * 2.0, (320.0 - 4.0 * 0.5) * 28.0 * 2.0);
    close(volume(&o), base + 304.0 * bend(Q, 2.0) + walls, "outside");
    close(flat_volume(&doc, &o), base + 304.0 * strip(Q, 2.0) + walls, "laid flat");
    close(o.body.as_ref().unwrap().aabb().max.x, 102.0, "a thickness outside the block");
}

/// Holes in the faces come with them, and so does a notch across an edge that's bent, which leaves its bend in two.
#[test]
fn cuts_come_with_the_faces() {
    let cut = |sketch: &str, id: usize, length: f64| [sketch.to_string(), format!(r#"{{"type": "extrude", "sketch": {id}, "length": {length}, "mode": "remove"}}"#)];
    let a = cut(r#"{"type": "sketch", "plane": {"origin": [0, 0, -1]}, "regions": [{"outer": {"type": "circle", "cx": 60, "cy": 35, "r": 5}}]}"#, 3, 40.0);
    let b = cut(r#"{"type": "sketch", "plane": {"origin": [0, 0, -1]}, "regions": [{"outer": {"type": "rect", "x": 40, "y": -1, "w": 10, "h": 16}}]}"#, 5, 13.0);
    // The sides' names go on as they were.
    let mut doc = made(&[BLOCK[0], BLOCK[1], &a[0], &a[1], &b[0], &b[1], &format!("{TRAY}}}").replace(r#"{"on_face": "f2:start"}"#, r#"{"any": [{"between": ["f2:start", "f2:side.0"]}, {"between": ["f2:start", "f2:side.1"]}, {"between": ["f2:start", "f2:side.2"]}, {"between": ["f2:start", "f2:side.3"]}]}"#)]);
    let o = built(&mut doc);
    // The notch is 10 wide, 15 into the bottom and 12 up the side.
    let base = (92.0 * 52.0 - 25.0 * PI - 10.0 * 11.0) * 2.0;
    let walls = ((320.0 - 4.0 * 2.2) * 26.0 - 10.0 * 8.0) * 2.0;
    close(volume(&o), base + 278.0 * bend(Q, 2.0) + walls, "with a hole and a notch");
    close(flat_volume(&doc, &o), base + 278.0 * strip(Q, 2.0) + walls, "laid flat");
    let rows = doc.bend_table(&o, None).unwrap();
    assert_eq!(rows.iter().map(|r| r.pieces).collect::<Vec<_>>(), [2, 1, 1, 1]);
    close(rows[0].length, 82.0, "the notched bend");
}

/// A thin part that's bent already, kept by its faces on one side, flat and round, comes out as it was, whichever side.
#[test]
fn a_part_with_round_bends_comes_out_as_it_was() {
    let part = [
        r#"{"type": "sketch", "regions": [{"outer": {"type": "path", "start": [0, 0], "moves": [{"line_to": [50, 0]}, {"arc_to": [60, 10], "center": [50, 10], "ccw": true}, {"line_to": [60, 40]}, {"line_to": [58, 40]}, {"line_to": [58, 10]}, {"arc_to": [50, 2], "center": [50, 10], "ccw": false}, {"line_to": [0, 2]}]}}]}"#,
        r#"{"type": "extrude", "sketch": 1, "length": 30}"#,
    ];
    let want = 30.0 * (80.0 * 2.0 + bend(Q, 8.0));
    for faces in [r#"["f2:side.0", "f2:side.1", "f2:side.2"]"#, r#"["f2:side.6", "f2:side.5", "f2:side.4"]"#] {
        let mut doc = made(&[part[0], part[1], &format!(r#"{{"type": "convert", "faces": {faces}, "thickness": 2}}"#)]);
        let before = doc.rebuild(Some(1));
        close(volume(&before), want, "the part");
        let o = built(&mut doc);
        close(volume(&o), want, faces);
        close(flat_volume(&doc, &o), 30.0 * (80.0 * 2.0 + strip(Q, 8.0)), &format!("{faces}: laid flat"));
        let corners = |o: &Outcome| {
            let mut v: Vec<[i64; 3]> = o.body.as_ref().unwrap().vertices.iter().map(|p| [p.x, p.y, p.z].map(|c| (c * 1e6).round() as i64)).collect();
            v.sort_unstable();
            v
        };
        assert_eq!(corners(&before), corners(&o), "{faces}");
        assert_eq!(doc.bend_table(&o, None).unwrap()[0].name, "f3:bend.0");
    }
    // With the thickness outside, those faces are the insides.
    let mut doc = made(&[part[0], part[1], r#"{"type": "convert", "faces": ["f2:side.0", "f2:side.1", "f2:side.2"], "thickness": 2, "flip": true}"#]);
    let o = built(&mut doc);
    close(volume(&o), 30.0 * (80.0 * 2.0 + bend(Q, 10.0)), "outside them");
}

/// A step: at its inside corner the faces are the inside of the bend, and at its outside one the outside.
#[test]
fn a_step_bends_both_ways() {
    let mut doc = made(&[
        r#"{"type": "sketch", "regions": [{"outer": {"type": "polygon", "points": [[0, 0], [60, 0], [60, 20], [30, 20], [30, 50], [0, 50]]}}]}"#,
        r#"{"type": "extrude", "sketch": 1, "length": 40}"#,
        r#"{"type": "convert", "faces": ["f2:side.1", "f2:side.2", "f2:side.3"], "bend_edges": {"any": [{"between": ["f2:side.1", "f2:side.2"]}, {"between": ["f2:side.2", "f2:side.3"]}]}, "thickness": 2, "bends": [{"bend": 1, "bend_radius": 5}]}"#,
    ]);
    let o = built(&mut doc);
    // Cut back 4 at the outside corner, and 5, the radius, at the inside one.
    let walls = (16.0 + 21.0 + 25.0) * 2.0;
    close(volume(&o), 40.0 * (walls + bend(Q, 2.0) + bend(Q, 5.0)), "the step");
    close(flat_volume(&doc, &o), 40.0 * (walls + strip(Q, 2.0) + strip(Q, 5.0)), "laid flat");
    let rows = doc.bend_table(&o, None).unwrap();
    assert_eq!(rows.iter().map(|r| r.radius).collect::<Vec<_>>(), [2.0, 5.0]);
    assert_ne!(rows[0].up, rows[1].up);
}

const S3: f64 = 1.7320508075688772;

/// A triangular tube, each corner turning 120 degrees: with one corner a rip, it lays flat; with all three bent it closes
/// on itself, until one wall is ripped along a line.
#[test]
fn a_tube_needs_a_rip() {
    let prism = [
        r#"{"type": "sketch", "regions": [{"outer": {"type": "polygon", "points": [[0, 0], [60, 0], [30, "30 * sqrt(3)"]]}}]}"#,
        r#"{"type": "extrude", "sketch": 1, "length": 40}"#,
    ];
    let faces = r#""faces": ["f2:side.0", "f2:side.1", "f2:side.2"]"#;
    let turn = 2.0 * PI / 3.0;
    let back = 4.0 * S3;
    let mut doc = made(&[prism[0], prism[1], &format!(r#"{{"type": "convert", {faces}, "bend_edges": {{"any": [{{"between": ["f2:side.0", "f2:side.1"]}}, {{"between": ["f2:side.1", "f2:side.2"]}}]}}, "thickness": 2}}"#)]);
    let o = built(&mut doc);
    // Where it's ripped the third wall stops where its far side is the gap clear of the first wall's: 2 + 0.2 + 2 / 2 up.
    let walls = (180.0 - 4.0 * back - 3.2 / (S3 / 2.0)) * 2.0;
    close(volume(&o), 40.0 * (walls + 2.0 * bend(turn, 2.0)), "one corner ripped");
    close(flat_volume(&doc, &o), 40.0 * (walls + 2.0 * strip(turn, 2.0)), "laid flat");
    let mut doc = made(&[prism[0], prism[1], &format!(r#"{{"type": "convert", {faces}, "bend_edges": {{"parallel": [0, 0, 1]}}, "thickness": 2}}"#)]);
    let o = built(&mut doc);
    let whole = 40.0 * ((180.0 - 6.0 * back) * 2.0 + 3.0 * bend(turn, 2.0));
    close(volume(&o), whole, "all bent");
    let why = doc.flat_pattern(&o, None).unwrap_err().to_string();
    assert!(why.contains("closes on itself"), "{why}");
    // Up the middle of the wall on y = 0.
    doc.add(op(r#"{"type": "sketch", "plane": {"origin": [0, 0, 0], "z": [0, -1, 0], "x": [1, 0, 0]}, "regions": [{"outer": {"type": "open_path", "start": [30, -5], "moves": [{"line_to": [30, 45]}]}}]}"#)).unwrap();
    let rip = doc.add(op(r#"{"type": "rip", "sketch": 4}"#)).unwrap();
    let o = built(&mut doc);
    close(volume(&o), whole - 0.2 * 2.0 * 40.0, "ripped");
    close(flat_volume(&doc, &o), 40.0 * ((180.0 - 6.0 * back - 0.2) * 2.0 + 3.0 * strip(turn, 2.0)), "ripped and laid flat");
    doc.edit(rip, op(r#"{"type": "rip", "sketch": 4, "gap": 1.5}"#)).unwrap();
    let o = built(&mut doc);
    close(volume(&o), whole - 1.5 * 2.0 * 40.0, "a wider rip");
    let again = Document::load_text(&doc.save_text()).unwrap();
    assert_eq!(again.to_json(), doc.to_json());
}

/// A part turned into sheet metal goes on as any other does: a flange on it, its bends by name, and its dimensions.
#[test]
fn a_converted_part_goes_on_as_sheet_metal() {
    let mut doc = Document::new();
    doc.set_parameter("w", 100.0).unwrap();
    for f in [
        &BLOCK[0].replace(r#""w": 100"#, r#""w": "w""#),
        BLOCK[1],
        r#"{"type": "convert", "faces": ["f2:start", "f2:side.0", "f2:side.1"], "bend_edges": {"on_face": "f2:start"}, "thickness": 2, "bend_radius": 3, "k_factor": 0.4, "corner": "closed"}"#
            .replace(r#"{"on_face": "f2:start"}"#, r#"{"any": [{"between": ["f2:start", "f2:side.0"]}, {"between": ["f2:start", "f2:side.1"]}]}"#)
            .as_str(),
    ] {
        doc.add(op(f)).unwrap();
    }
    let o = built(&mut doc);
    let body = o.body.as_ref().unwrap();
    // The bottom, by its key, and the wall's edge left of it that isn't bent: a flange up from it, on the inside.
    let keys = doc_keys(body);
    assert!(keys.iter().any(|k| k == "f3:start[f2:start]") && keys.iter().any(|k| k == "f3:wall.0[f2:side.3]"), "{keys:?}");
    doc.add(op(r#"{"type": "flange", "edges": {"between": ["f3:end[f2:start]", "f3:wall.0[f2:side.3]"]}, "length": 20}"#)).unwrap();
    let mut before = None;
    for w in [100.0, 80.0] {
        doc.set_parameter("w", w).unwrap();
        let o = built(&mut doc);
        doc.flat_pattern(&o, None).unwrap();
        let rows = doc.bend_table(&o, None).unwrap();
        assert_eq!(rows.iter().map(|r| r.name.as_str()).collect::<Vec<_>>(), ["f3:bend.0", "f3:bend.1", "f4:bend.0"]);
        assert!(rows.iter().all(|r| r.radius == 3.0 && r.k_factor == 0.4));
        let mut names = doc_keys(o.body.as_ref().unwrap());
        names.sort();
        assert_eq!(before.get_or_insert(names.clone()), &names, "the same names at {w}");
    }
    let again = Document::load_text(&doc.save_text()).unwrap();
    assert_eq!(again.to_json(), doc.to_json());
}

fn doc_keys(body: &Body) -> Vec<String> {
    face_keys(body).iter().map(|k| k.text()).collect()
}

/// Two plates at a right angle, 7 and 5 short of where a bend of radius 3 between them starts: each is carried on to it.
/// Closer, one is cut back, and at 45 degrees and in line they join too.
#[test]
fn two_plates_join_at_a_bend() {
    let plate = r#"{"type": "sketch", "regions": [{"outer": {"type": "rect", "x": 0, "y": 0, "w": 50, "h": 30}}]}"#;
    let sheet = |n: usize| format!(r#"{{"type": "sheet_metal", "sketch": {n}, "thickness": 2}}"#);
    // Standing on x = 60 to 62, from z = `z0` up to 50.
    let upright = |z0: f64| format!(r#"{{"type": "sketch", "plane": {{"origin": [60, 0, 0], "z": [1, 0, 0], "x": [0, 1, 0]}}, "regions": [{{"outer": {{"type": "rect", "x": 0, "y": {z0}, "w": 30, "h": {}}}}}]}}"#, 50.0 - z0);
    let join = |z0: f64| format!(r#"{{"type": "join", "edges": {{"any": [{{"near": [50, 15, 2]}}, {{"near": [60, 15, {z0}]}}]}}, "bend_radius": 3}}"#);
    for z0 in [10.0, 3.0, 5.0] {
        let mut doc = made(&[plate, &sheet(1), &upright(z0), &sheet(3), &join(z0)]);
        let o = built(&mut doc);
        assert_eq!(o.bodies.len(), 1, "they're one part");
        // The flat wall runs to x = 57 and the upright one from z = 5, wherever it started.
        close(volume(&o), 30.0 * ((57.0 + 45.0) * 2.0 + bend(Q, 3.0)), "joined");
        close(flat_volume(&doc, &o), 30.0 * ((57.0 + 45.0) * 2.0 + strip(Q, 3.0)), "laid flat");
        assert_eq!(doc.bend_table(&o, None).unwrap()[0].name, "f5:bend.0");
    }
    // Picked on their other faces, it's the same join.
    let mut doc = made(&[plate, &sheet(1), &upright(10.0), &sheet(3), r#"{"type": "join", "edges": {"any": [{"near": [50, 15, 0]}, {"near": [62, 15, 10]}]}, "bend_radius": 3}"#]);
    let o = built(&mut doc);
    close(volume(&o), 30.0 * ((57.0 + 45.0) * 2.0 + bend(Q, 3.0)), "from the other faces");
    // A plate going up at 45 degrees from (70, 2) on its underside's line: the faces above meet at x = 70 - 0, z = 2.
    let half = (0.5f64).sqrt();
    let mut doc = made(&[
        plate,
        &sheet(1),
        &format!(r#"{{"type": "sketch", "plane": {{"origin": [70, 0, 2], "z": [{half}, 0, {}], "x": [0, 1, 0]}}, "regions": [{{"outer": {{"type": "rect", "x": 0, "y": 10, "w": 30, "h": 20}}}}]}}"#, -half),
        &sheet(3),
        &format!(r#"{{"type": "join", "edges": {{"any": [{{"near": [50, 15, 2]}}, {{"near": [{}, 15, {}]}}]}}, "bend_radius": 3}}"#, 70.0 + 10.0 * half, 2.0 + 10.0 * half),
    ]);
    let o = built(&mut doc);
    let back = 3.0 * (PI / 8.0).tan();
    let walls = (70.0 - back) + (30.0 - back);
    close(volume(&o), 30.0 * (walls * 2.0 + bend(PI / 4.0, 3.0)), "at 45 degrees");
    close(flat_volume(&doc, &o), 30.0 * (walls * 2.0 + strip(PI / 4.0, 3.0)), "at 45 degrees, laid flat");
    // In line, 10 apart: flat between them, only as wide as both.
    let mut doc = made(&[
        plate,
        &sheet(1),
        r#"{"type": "sketch", "regions": [{"outer": {"type": "rect", "x": 60, "y": 10, "w": 40, "h": 30}}]}"#,
        &sheet(3),
        r#"{"type": "join", "edges": {"any": [{"near": [50, 15, 2]}, {"near": [60, 25, 2]}]}}"#,
    ]);
    let o = built(&mut doc);
    close(volume(&o), 2.0 * (1500.0 + 1200.0 + 200.0), "in line");
    close(flat_volume(&doc, &o), 5800.0, "in line, laid flat");
}

#[test]
fn what_making_sheet_metal_refuses_says_why() {
    let block = |feature: &str, want: &str| {
        let why = failure(&mut made(&[BLOCK[0], BLOCK[1], feature]));
        assert!(why.contains(want), "{want}: {why}");
    };
    // Faces that hang together by nothing, an edge that isn't between two of them, and a face twice.
    block(r#"{"type": "convert", "faces": ["f2:start", "f2:end"], "thickness": 2}"#, "2 pieces that no bend joins");
    block(r#"{"type": "convert", "faces": ["f2:start", "f2:side.0"], "thickness": 2}"#, "2 pieces that no bend joins");
    block(r#"{"type": "convert", "faces": ["f2:start", "f2:side.0"], "bend_edges": {"between": ["f2:start", "f2:side.1"]}, "thickness": 2}"#, "isn't between two of the faces kept");
    block(r#"{"type": "convert", "faces": ["f2:start", "f2:start"], "thickness": 2}"#, "twice");
    block(r#"{"type": "convert", "faces": ["f2:start", "f2:side.0"], "bend_edges": {"between": ["f2:start", "f2:side.0"]}, "thickness": 2, "bend_radius": 80}"#, "taken up by its bends");
    block(r#"{"type": "convert", "faces": ["f2:start", "f2:side.0"], "bend_edges": {"between": ["f2:start", "f2:side.0"]}, "thickness": 2, "bends": [{"bend": 1, "bend_radius": 3}]}"#, "it has 1 bend,");
    // A round face that goes sharply into the flat one beside it, and one that's neither.
    let pin = |feature: &str, want: &str| {
        let why = failure(&mut made(&[r#"{"type": "solid", "shape": "cylinder", "radius": 20, "height": 30}"#, feature]));
        assert!(why.contains(want), "{want}: {why}");
    };
    pin(r#"{"type": "convert", "faces": ["f1:start", "f1:side.0"], "thickness": 2}"#, "doesn't go smoothly");
    pin(r#"{"type": "convert", "faces": ["f1:side.0"], "thickness": 2}"#, "needs a flat face");
    // Rips: across a bend, off the wall, and right across a plate.
    let line = |x: f64, z: f64| format!(r#"{{"type": "sketch", "plane": {{"origin": [0, 0, {z}]}}, "regions": [{{"outer": {{"type": "open_path", "start": [{x}, -10], "moves": [{{"line_to": [{x}, 70]}}]}}}}]}}"#);
    let plate = [BLOCK[0], r#"{"type": "sheet_metal", "sketch": 1, "thickness": 2}"#];
    let ripped = |line: &str, want: &str| {
        let why = failure(&mut made(&[plate[0], plate[1], r#"{"type": "flange", "edges": {"near": [50, 60, 2]}, "length": 20}"#, line, r#"{"type": "rip", "sketch": 4}"#]));
        assert!(why.contains(want), "{want}: {why}");
    };
    ripped(&line(50.0, 0.0), "isn't flat wall square through the sheet");
    ripped(&line(150.0, 0.0), "doesn't lie on a sheet metal wall");
    let why = failure(&mut made(&[plate[0], plate[1], &line(50.0, 2.0), r#"{"type": "rip", "sketch": 3}"#]));
    assert!(why.contains("cuts the part in two"), "{why}");
    // A block standing where the line goes, which stops short of the plate's far side.
    let why = failure(&mut made(&[
        plate[0],
        plate[1],
        r#"{"type": "sketch", "plane": {"origin": [0, 0, 2]}, "regions": [{"outer": {"type": "rect", "x": 45, "y": 10, "w": 10, "h": 10}}]}"#,
        r#"{"type": "extrude", "sketch": 3, "length": 5}"#,
        r#"{"type": "sketch", "regions": [{"outer": {"type": "open_path", "start": [50, -10], "moves": [{"line_to": [50, 40]}]}}]}"#,
        r#"{"type": "rip", "sketch": 5}"#,
    ]));
    assert!(why.contains("something standing on the wall"), "{why}");
    // Joins: edges that aren't parallel, and only one.
    let two = [plate[0], plate[1], r#"{"type": "sketch", "regions": [{"outer": {"type": "rect", "x": 120, "y": 0, "w": 40, "h": 60}}]}"#, r#"{"type": "sheet_metal", "sketch": 3, "thickness": 2}"#];
    let joined = |edges: &str, want: &str| {
        let why = failure(&mut made(&[two[0], two[1], two[2], two[3], &format!(r#"{{"type": "join", "edges": {edges}}}"#)]));
        assert!(why.contains(want), "{want}: {why}");
    };
    joined(r#"{"any": [{"near": [100, 30, 2]}, {"near": [140, 60, 2]}]}"#, "aren't parallel");
    joined(r#"{"near": [100, 30, 2]}"#, "1 edges are picked");
    joined(r#"{"any": [{"near": [100, 30, 2]}, {"near": [160, 30, 2]}]}"#, "end the same way");
}

struct Rng(u64);

impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 33) as f64 / (1u64 << 31) as f64
    }
    fn between(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.unit()
    }
}

/// How near two convex shapes come, by their corners against the lines between the other's.
fn apart(a: &[Vec2], b: &[Vec2]) -> f64 {
    let mut least = f64::MAX;
    for (p, q) in [(a, b), (b, a)] {
        for x in p {
            for i in 0..q.len() {
                for j in 0..i {
                    let d = q[i] - q[j];
                    let on = ((*x - q[j]).dot(d) / d.dot(d)).clamp(0.0, 1.0);
                    least = least.min(x.dist(q[j] + d * on));
                }
            }
        }
    }
    least
}

/// Boxes with a bottom and sides of any shape, corners of any angle in and out, listed in any order. The sheet stays
/// inside the block, or outside it, and at each corner the walls come just as
/// near as the gap, whatever the angle.
#[test]
fn walls_at_any_angle_are_ripped_by_the_gap() {
    let mut rng = Rng(11);
    let mut sided = 0;
    for case in 0..60 {
        let n = 3 + case % 5;
        // Points round about a circle, one of them pushed in now and then.
        let mut points: Vec<Vec2> = (0..n)
            .map(|i| {
                let a = 2.0 * PI * (i as f64 + rng.between(-0.22, 0.22)) / n as f64;
                v2(a.cos(), a.sin()) * rng.between(75.0, 100.0)
            })
            .collect();
        if n > 5 && case % 2 == 0 {
            points[2] = points[2] * 0.45;
        }
        let (t, gap, r) = (rng.between(0.8, 2.5), rng.between(0.1, 1.0), rng.between(0.5, 4.0));
        let flip = case % 3 == 0;
        let mut order: Vec<usize> = (0..n).collect();
        for i in (1..n).rev() {
            order.swap(i, (rng.unit() * (i + 1) as f64) as usize);
        }
        let list: Vec<String> = points.iter().map(|p| format!("[{}, {}]", p.x, p.y)).collect();
        let faces: Vec<String> = order.iter().map(|i| format!("\"f2:side.{i}\"")).collect();
        let edges: Vec<String> = (0..n).map(|i| format!(r#"{{"between": ["f2:start", "f2:side.{i}"]}}"#)).collect();
        let mut doc = made(&[
            &format!(r#"{{"type": "sketch", "regions": [{{"outer": {{"type": "polygon", "points": [{}]}}}}]}}"#, list.join(", ")),
            r#"{"type": "extrude", "sketch": 1, "length": 40}"#,
            &format!(
                r#"{{"type": "convert", "faces": [{}, "f2:start"], "bend_edges": {{"any": [{}]}}, "thickness": {t}, "minimal_gap": {gap}, "bend_radius": {r}, "flip": {flip}}}"#,
                faces.join(", "),
                edges.join(", ")
            ),
        ]);
        // With the sheet outside, its bends still round the corner off through the block, so that's looked at above them.
        let block = if flip {
            let up = format!(r#"{{"type": "sketch", "plane": {{"origin": [0, 0, 4]}}, "regions": [{{"outer": {{"type": "polygon", "points": [{}]}}}}]}}"#, list.join(", "));
            built_to(&mut made(&[&up, r#"{"type": "extrude", "sketch": 1, "length": 36}"#]), 2)
        } else {
            built_to(&mut doc, 2)
        };
        let o = built(&mut doc);
        let body = o.body.as_ref().unwrap();
        let sheet = volume(&o);
        let shared = mass_properties(&intersect(body, &block).unwrap()).volume;
        // The end of a wall that runs over sticks out at a sharp corner, as it's square through the sheet.
        let sharp = (0..n).any(|i| {
            let (a, b, c) = (points[i], points[(i + 1) % n], points[(i + 2) % n]);
            (a - b).dot(c - b) > 0.0 && (b - a).cross(c - b) > 0.0
        });
        if flip || !sharp {
            close(shared, if flip { 0.0 } else { sheet }, &format!("case {case}: which side of the faces it's on"));
            sided += 1;
        }
        // Sides on either side of a corner that turns in would lie over each other, laid flat, once they're out further
        // than the gap between them opens to.
        let turn = |i: usize| {
            let (a, b) = (points[(i + 1) % n] - points[i], points[(i + 2) % n] - points[(i + 1) % n]);
            -a.cross(b).atan2(a.dot(b))
        };
        let most = (0..n).map(turn).fold(f64::MIN, f64::max);
        match doc.flat_pattern(&o, None) {
            Ok(_) => assert!(most.sin() * 25.0 < gap, "case {case}"),
            Err(e) => assert!(most > 0.0 && e.to_string().contains("lie over each other"), "case {case}: {e}"),
        }
        // Each wall's section at the top.
        let sections: Vec<Vec<Vec2>> = (0..n)
            .map(|i| {
                let on = |f: &Face| {
                    let name = FaceRef::from_tag(f.tag).name();
                    (name == "f3:start" || name == "f3:end") && f.origin.between.iter().any(|b| FaceRef::from_tag(*b).name() == format!("f2:side.{i}"))
                };
                let p = body.faces.iter().filter(|f| on(f)).flat_map(|f| f.loops.iter().flatten()).map(|c| body.vertices[body.start_vertex(*c)]);
                p.filter(|p| (p.z - 40.0).abs() < 1e-6).map(|p| v2(p.x, p.y)).collect()
            })
            .collect();
        for i in 0..n {
            assert_eq!(sections[i].len(), 4, "case {case}: wall {i}");
            let j = (i + 1) % n;
            let d = apart(&sections[i], &sections[j]);
            assert!((d - gap).abs() < 1e-6, "case {case}: walls {i} and the next are {d} apart, not {gap}");
        }
    }
    assert!(sided > 35, "{sided}");
}

fn built_to(doc: &mut Document, upto: usize) -> Body {
    let o = doc.rebuild(Some(upto - 1));
    assert_eq!(o.failed, None);
    (**o.body.as_ref().unwrap()).clone()
}

/// A bent edge that stops short of the end of its wall, at a step in and at a corner cut off, has a relief beside it, as
/// deep as a flange's, unless what's past it is no wider than the relief.
#[test]
fn a_bend_that_ends_beside_its_wall_has_a_relief() {
    // The front is bent from x = 0 to 60. Past there the bottom goes on 20 further forward, or back at a slant.
    let r = |points: &str, relief: &str| {
        let mut doc = made(&[
            &format!(r#"{{"type": "sketch", "regions": [{{"outer": {{"type": "polygon", "points": {points}}}}}]}}"#),
            r#"{"type": "extrude", "sketch": 1, "length": 30}"#,
            &format!(r#"{{"type": "convert", "faces": ["f2:start", "f2:side.0"], "bend_edges": {{"between": ["f2:start", "f2:side.0"]}}, "thickness": 2{relief}}}"#),
        ]);
        let o = built(&mut doc);
        (volume(&o), flat_volume(&doc, &o))
    };
    let step = "[[0, 0], [60, 0], [60, -20], [100, -20], [100, 50], [0, 50]]";
    let rest = 60.0 * 26.0 * 2.0;
    // Cut back 4 along the bend, and beside it 2 wide and 2 deeper, all the way out beside the step.
    for (relief, gone) in [("", 2.0 * 26.0), (r#", "relief": {"type": "rectangle", "width": 3, "depth": 5}"#, 3.0 * 29.0), (r#", "relief": {"type": "obround", "width": 4, "depth": 4}"#, 4.0 * 26.0 + 2.0 * PI)] {
        let base = (60.0 * 46.0 + 40.0 * 70.0 - gone) * 2.0;
        let (v, flat) = r(step, relief);
        close(v, base + rest + 60.0 * bend(Q, 2.0), relief);
        close(flat, base + rest + 60.0 * strip(Q, 2.0), relief);
    }
    // Slanting back, all that's within 4 of the bent edge past its end goes, if it's no wider than 2, and at 45 degrees it's 4.
    let (v, _) = r("[[0, 0], [60, 0], [110, 50], [0, 50]]", "");
    let gone = 2.0 * 6.0 - 2.0;
    close(v, (60.0 * 46.0 + 50.0 * 50.0 / 2.0 - gone) * 2.0 + rest + 60.0 * bend(Q, 2.0), "a slant");
    let (v, _) = r("[[0, 0], [60, 0], [70, 40], [70, 50], [0, 50]]", "");
    close(v, (60.0 * 46.0 + 200.0 + 100.0 - 2.0) * 2.0 + rest + 60.0 * bend(Q, 2.0), "a steep slant");
}

/// Two ends of one part, in line, joined flat: the sheet closes on itself, and a rip elsewhere lets it be laid flat again.
#[test]
fn a_part_joined_to_itself() {
    let mut doc = made(&[
        r#"{"type": "sketch", "regions": [{"outer": {"type": "open_path", "start": [20, 0], "moves": [{"line_to": [0, 0]}, {"line_to": [0, 40]}, {"line_to": [60, 40]}, {"line_to": [60, 0]}, {"line_to": [30, 0]}]}}]}"#,
        r#"{"type": "sheet_metal", "sketch": 1, "thickness": 2, "depth": 25, "bend_radius": 3}"#,
        r#"{"type": "join", "edges": {"any": [{"near": [20, 0, 12.5]}, {"near": [30, 0, 12.5]}]}}"#,
    ]);
    let open = volume(&doc.rebuild(Some(1)));
    let o = built(&mut doc);
    close(volume(&o), open + 10.0 * 2.0 * 25.0, "joined");
    let why = doc.flat_pattern(&o, None).unwrap_err().to_string();
    assert!(why.contains("closes on itself"), "{why}");
    doc.add(op(r#"{"type": "sketch", "plane": {"origin": [0, 40, 0], "z": [0, 1, 0], "x": [1, 0, 0]}, "regions": [{"outer": {"type": "open_path", "start": [30, 5], "moves": [{"line_to": [30, -40]}]}}]}"#)).unwrap();
    doc.add(op(r#"{"type": "rip", "sketch": 4}"#)).unwrap();
    let o = built(&mut doc);
    close(volume(&o), open + (10.0 - 0.2) * 50.0, "ripped");
    flat_volume(&doc, &o);
}

/// Two bent edges either side of a corner that turns in: the bottom is cut back to where their bends' lines cross.
#[test]
fn bends_either_side_of_a_corner_that_turns_in() {
    let mut doc = made(&[
        r#"{"type": "sketch", "regions": [{"outer": {"type": "polygon", "points": [[0, 0], [100, 0], [100, 30], [40, 30], [40, 60], [0, 60]]}}]}"#,
        r#"{"type": "extrude", "sketch": 1, "length": 30}"#,
        r#"{"type": "convert", "faces": ["f2:start", "f2:side.2", "f2:side.3"], "bend_edges": {"any": [{"between": ["f2:start", "f2:side.2"]}, {"between": ["f2:start", "f2:side.3"]}]}, "thickness": 2}"#,
    ]);
    let o = built(&mut doc);
    let base = 4200.0 - 90.0 * 4.0 - 16.0;
    close(volume(&o), base * 2.0 + 89.8 * (bend(Q, 2.0) + 52.0), "round the inside of an L");
}

#[test]
fn joins_that_cannot_be_made_say_why() {
    let plate = r#"{"type": "sketch", "regions": [{"outer": {"type": "rect", "x": 0, "y": 0, "w": 50, "h": 30}}]}"#;
    let refused = |second: &str, thickness: f64, depth: &str, near: &str, want: &str| {
        let why = failure(&mut made(&[
            plate,
            r#"{"type": "sheet_metal", "sketch": 1, "thickness": 2}"#,
            second,
            &format!(r#"{{"type": "sheet_metal", "sketch": 3, "thickness": {thickness}{depth}}}"#),
            &format!(r#"{{"type": "join", "edges": {{"any": [{{"near": [50, 15, 2]}}, {{"near": {near}}}]}}}}"#),
        ]));
        assert!(why.contains(want), "{want}: {why}");
    };
    let upright = |w: f64, z0: f64| format!(r#"{{"type": "sketch", "plane": {{"origin": [60, 0, 0], "z": [1, 0, 0], "x": [0, 1, 0]}}, "regions": [{{"outer": {{"type": "rect", "x": 0, "y": {z0}, "w": {w}, "h": 40}}}}]}}"#);
    refused(&upright(40.0, 3.0), 2.0, "", "[60, 20, 3]", "wider than the one it's joined to");
    refused(&upright(30.0, 10.0), 1.5, "", "[60, 15, 10]", "different thickness");
    refused(r#"{"type": "sketch", "plane": {"origin": [0, 0, 5]}, "regions": [{"outer": {"type": "rect", "x": 60, "y": 0, "w": 40, "h": 30}}]}"#, 2.0, "", "[60, 15, 7]", "not in line");
    // One whose far side goes down through the plate.
    let round = r#"{"type": "sketch", "plane": {"origin": [0, 30, 0], "z": [0, -1, 0], "x": [1, 0, 0]}, "regions": [{"outer": {"type": "open_path", "start": [60, 10], "moves": [{"line_to": [60, 40]}, {"line_to": [20, 40]}, {"line_to": [20, -10]}]}}]}"#;
    refused(round, 2.0, r#", "depth": 30"#, "[60, 15, 10]", "run into each other");
}

/// It's laid flat from the first face listed, whichever that is.
#[test]
fn a_converted_part_is_laid_flat_from_the_first_face_listed() {
    for (faces, into) in [(r#"["f2:start", "f2:side.0"]"#, v3(0.0, 0.0, 1.0)), (r#"["f2:side.0", "f2:start"]"#, v3(0.0, 1.0, 0.0))] {
        let mut doc = made(&[BLOCK[0], BLOCK[1], &format!(r#"{{"type": "convert", "faces": {faces}, "bend_edges": {{"between": ["f2:start", "f2:side.0"]}}, "thickness": 2}}"#)]);
        let o = built(&mut doc);
        let flat = doc.flat_pattern(&o, None).unwrap();
        assert!(flat.frame.z.dist(into) < 1e-9 && flat.frame.origin.dot(into).abs() < 1e-9, "{faces}: {:?}", flat.frame);
    }
    // And in any order of three, with a cut into each since.
    let (z, y, x) = (("f2:start", v3(0.0, 0.0, 1.0)), ("f2:side.0", v3(0.0, 1.0, 0.0)), ("f2:side.1", v3(-1.0, 0.0, 0.0)));
    for order in [[z, y, x], [z, x, y], [y, z, x], [y, x, z], [x, y, z], [x, z, y]] {
        let faces: Vec<String> = order.iter().map(|f| format!("\"{}\"", f.0)).collect();
        let mut doc = made(&[
            BLOCK[0],
            BLOCK[1],
            &format!(r#"{{"type": "convert", "faces": [{}], "bend_edges": {{"any": [{{"between": ["f2:start", "f2:side.0"]}}, {{"between": ["f2:start", "f2:side.1"]}}]}}, "thickness": 2}}"#, faces.join(", ")),
            r#"{"type": "sketch", "plane": {"origin": [0, -5, 0], "z": [0, 1, 0], "x": [0, 0, 1]}, "regions": [{"outer": {"type": "circle", "cx": 15, "cy": 30, "r": 4}}]}"#,
            r#"{"type": "extrude", "sketch": 4, "length": 10, "mode": "remove"}"#,
            r#"{"type": "sketch", "regions": [{"outer": {"type": "circle", "cx": 50, "cy": 30, "r": 4}}]}"#,
            r#"{"type": "extrude", "sketch": 6, "length": 10, "mode": "remove"}"#,
        ]);
        let o = built(&mut doc);
        assert!(doc.flat_pattern(&o, None).unwrap().frame.z.dist(order[0].1) < 1e-9, "{faces:?}");
    }
    // With that one cut away, it's the next one's turn.
    let mut doc = made(&[
        BLOCK[0],
        BLOCK[1],
        r#"{"type": "convert", "faces": ["f2:side.0", "f2:start"], "bend_edges": {"between": ["f2:start", "f2:side.0"]}, "thickness": 2}"#,
        r#"{"type": "sketch", "plane": {"origin": [0, 0, 4]}, "regions": [{"outer": {"type": "rect", "x": -5, "y": -5, "w": 110, "h": 20}}]}"#,
        r#"{"type": "extrude", "sketch": 4, "length": 40, "mode": "remove"}"#,
    ]);
    let o = built(&mut doc);
    assert!(doc.flat_pattern(&o, None).unwrap().frame.z.dist(v3(0.0, 0.0, 1.0)) < 1e-9);
}
