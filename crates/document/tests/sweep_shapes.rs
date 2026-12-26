//! Sweeps round corners and along splines, ellipses and any edge of a part, and with the profile turning along the way:
//! solid, thin and as surfaces. Volumes against Pappus and closed formulas.

use coreshape::*;
use coreshape_document::*;
use std::f64::consts::PI;

fn vol(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn near(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} isn't {b}");
}

fn ok(doc: &mut Document) -> Outcome {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    for b in &o.bodies {
        validate(&b.body).unwrap_or_else(|e| panic!("{e:?}"));
    }
    o
}

fn feature(doc: &mut Document, text: &str) -> FeatureId {
    doc.add(read_op(&json::parse(text).unwrap(), &[]).unwrap()).unwrap()
}

/// The XZ plane, with sketch (u, v) at world (u, 0, v).
fn xz() -> Placement {
    Placement::new(point3(0.0, 0.0, 0.0), point3(0.0, -1.0, 0.0), point3(1.0, 0.0, 0.0))
}

fn circle(r: f64) -> Region {
    Region::new(Shape::Circle { cx: 0.0.into(), cy: 0.0.into(), r: r.into() })
}

fn rect(w: f64, h: f64) -> Region {
    Region::new(Shape::Rect { x: (-w / 2.0).into(), y: (-h / 2.0).into(), w: w.into(), h: h.into() })
}

fn open(start: [f64; 2], moves: Vec<Move>) -> Region {
    Region::new(Shape::OpenPath { start: point(start[0], start[1]), moves })
}

fn line(x: f64, y: f64) -> Move {
    Move::Line { to: point(x, y) }
}

fn through(list: &[[f64; 2]]) -> Move {
    Move::Spline { through: list.iter().map(|p| point(p[0], p[1])).collect() }
}

/// A profile and a path's sketch, and what sweeps them with these fields besides.
fn swept(profile: Region, plane: Placement, path: Vec<Region>, more: &str) -> Document {
    let mut doc = Document::new();
    let p = doc.add(Op::sketch(plane, vec![profile])).unwrap();
    let along = doc.add(Op::sketch(xz(), path)).unwrap();
    feature(&mut doc, &format!(r#"{{"type": "sweep", "sketch": {}, "path": {{"sketch": {}}}{more}}}"#, p.0, along.0));
    doc
}

#[test]
fn round_a_corner_solid_thin_and_as_a_surface() {
    let path = || vec![open([0.0, 0.0], vec![line(0.0, 10.0), line(12.0, 10.0)])];
    let o = ok(&mut swept(circle(1.0), Placement::xy(0.0), path(), ""));
    near(vol(&o.bodies[0].body), PI * 22.0, 1e-7, "solid");
    // Two sides and two ends: each half of the circle goes round the corner as one name on two faces.
    let body = &o.bodies[0].body;
    assert_eq!(find_faces(body, &FaceKey::parse("f3:side.0").unwrap()).len(), 4);
    assert_eq!(find_faces(body, &FaceKey::parse("f3:start").unwrap()).len(), 1);
    assert_eq!(find_faces(body, &FaceKey::parse("f3:end").unwrap()).len(), 1);
    let o = ok(&mut swept(circle(1.0), Placement::xy(0.0), path(), r#", "thin": {"thickness": 0.2, "side": "inside"}"#));
    near(vol(&o.bodies[0].body), PI * (1.0 - 0.64) * 22.0, 1e-7, "thin");
    let o = ok(&mut swept(circle(1.0), Placement::xy(0.0), path(), r#", "mode": "surface""#));
    assert!(o.bodies[0].body.sheet);
    near(mass_properties(&o.bodies[0].body).area, 2.0 * PI * 22.0, 1e-6, "surface");
}

#[test]
fn along_a_blocks_sharp_edges() {
    // A gutter round a block's top, as Onshape's sweep makes along its edges.
    let mut doc = Document::new();
    let block = doc.add(Op::solid(Primitive::Box { dx: 10.0.into(), dy: 6.0.into(), dz: 4.0.into() }, Placement::xy(0.0), Mode::Add)).unwrap();
    let plane = Placement::new(point3(5.0, 0.0, 4.0), point3(1.0, 0.0, 0.0), point3(0.0, 1.0, 0.0));
    let profile = doc.add(Op::sketch(plane, vec![rect(1.0, 1.0)])).unwrap();
    feature(&mut doc, &format!(r#"{{"type": "sweep", "sketch": {}, "path": {{"edges": {{"on_face": "f{}:end"}}}}, "mode": "new_body"}}"#, profile.0, block.0));
    let o = ok(&mut doc);
    near(vol(&o.bodies[1].body), 32.0, 1e-9, "round the block");
    // Added to the block, half of it is inside: a quarter of the section all round, but for the corners.
    let mut doc2 = Document::load_text(&doc.save_text()).unwrap();
    let Op::Sweep { sketch, path, thin, .. } = doc2.feature(FeatureId(3)).unwrap().op.clone() else { panic!() };
    doc2.edit(FeatureId(3), Op::Sweep { sketch, path, mode: Mode::Add, thin, regions: Vec::new() }).unwrap();
    let o = ok(&mut doc2);
    // The block and a box round its top edge by half a unit every way, less what neither fills in the middle above.
    let above = (11.0 * 7.0 - 9.0 * 5.0) * 0.5;
    let below = (11.0 * 7.0 - 60.0) * 0.5;
    near(vol(o.body.as_ref().unwrap()), 240.0 + above + below, 1e-9, "added");
}

#[test]
fn along_a_spline_and_an_ellipse() {
    let points = [[2.0, 8.0], [-3.0, 16.0], [4.0, 25.0]];
    let s = Spline::through(&[v3(0.0, 0.0, 0.0), v3(2.0, 8.0, 0.0), v3(-3.0, 16.0, 0.0), v3(4.0, 25.0, 0.0)]).unwrap();
    let (t0, t1) = s.domain();
    let d = s.derivative(t0).normalized();
    // A plane square to where it starts, in the world: the sketch's (u, v) is at (u, 0, v).
    let square = Placement::new(point3(0.0, 0.0, 0.0), point3(d.x, 0.0, d.y), point3(0.0, 1.0, 0.0));
    let length = s.length(t0, t1);
    let path = || vec![open([0.0, 0.0], vec![through(&points)])];
    near(vol(&ok(&mut swept(circle(1.0), square.clone(), path(), "")).bodies[0].body), PI * length, 1e-6, "solid");
    near(vol(&ok(&mut swept(circle(1.0), square.clone(), path(), r#", "thin": {"thickness": 0.25, "side": "outside"}"#)).bodies[0].body), PI * (1.5625 - 1.0) * length, 1e-6, "thin");
    near(mass_properties(&ok(&mut swept(circle(1.0), square, path(), r#", "mode": "surface""#)).bodies[0].body).area, 2.0 * PI * length, 1e-5, "surface");
    // From flat on the ground it's a profile at a slant, and carried so.
    near(vol(&ok(&mut swept(circle(1.0), Placement::xy(0.0), path(), "")).bodies[0].body), PI * length * d.y, 1e-6, "slanted");

    // Round an ellipse, all the way.
    let mut doc = Document::new();
    let plane = Placement::new(point3(12.0, 0.0, 0.0), point3(0.0, 1.0, 0.0), point3(1.0, 0.0, 0.0));
    let p = doc.add(Op::sketch(plane, vec![rect(2.0, 1.0)])).unwrap();
    let e = doc.add(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::Ellipse { cx: 0.0.into(), cy: 0.0.into(), rx: 12.0.into(), ry: 8.0.into(), degrees: 0.0.into() })])).unwrap();
    doc.add(Op::Sweep { sketch: p, path: SweepPath::Sketch(e), mode: Mode::Add, thin: None, regions: Vec::new() }).unwrap();
    let o = ok(&mut doc);
    let n = 4000;
    let rim: f64 = (0..n).map(|i| 2.0 * PI * (i as f64 + 0.5) / n as f64).map(|a| (12.0 * a.sin()).hypot(8.0 * a.cos()) * 2.0 * PI / n as f64).sum();
    near(vol(&o.bodies[0].body), 2.0 * rim, 1e-6, "oval ring");
}

#[test]
fn along_where_two_surfaces_meet() {
    // A bead along the saddle where a cross hole leaves a post.
    let mut doc = Document::new();
    doc.add(Op::solid(Primitive::Cylinder { radius: 10.0.into(), height: 40.0.into() }, Placement::xy(0.0), Mode::Add)).unwrap();
    let side = Placement::new(point3(-20.0, 0.0, 20.0), point3(1.0, 0.0, 0.0), point3(0.0, 1.0, 0.0));
    let hole = doc.add(Op::solid(Primitive::Cylinder { radius: 6.0.into(), height: 40.0.into() }, side, Mode::Remove)).unwrap();
    let before = vol(ok(&mut doc).body.as_ref().unwrap());
    let plane = Placement::new(point3(10.0, 0.0, 26.0), point3(0.0, 1.0, 0.0), point3(1.0, 0.0, 0.0));
    let p = doc.add(Op::sketch(plane, vec![circle(0.8)])).unwrap();
    // Of the two saddles, the one at +x: the edges between the post and the hole near it.
    let body = ok(&mut doc).body.clone().unwrap();
    let picks = edge_picks(&body, &face_keys(&body));
    let list: Vec<String> = (0..body.edges.len())
        .filter(|&e| matches!(body.edges[e].curve, Curve::Sampled(_)) && body.edges[e].eval_mid().x > 0.0)
        .map(|e| edge_select_value(&picks[e]).to_text())
        .collect();
    assert!(!list.is_empty());
    feature(&mut doc, &format!(r#"{{"type": "sweep", "sketch": {}, "path": {{"edges": {{"any": [{}]}}}}, "mode": "new_body"}}"#, p.0, list.join(", ")));
    let o = ok(&mut doc);
    // The rim's length by its own formula: y = 6 cos a, z = 6 sin a, x = sqrt(100 - y^2).
    let n = 20_000;
    let rim: f64 = (0..n)
        .map(|i| 2.0 * PI * (i as f64 + 0.5) / n as f64)
        .map(|a| {
            let (y, dy, dz) = (6.0 * a.cos(), -6.0 * a.sin(), 6.0 * a.cos());
            (dy * dy + dz * dz + (y * dy).powi(2) / (100.0 - y * y)).sqrt() * 2.0 * PI / n as f64
        })
        .sum();
    // Fitted to 1e-7 all over its 190 or so of sides.
    near(vol(&o.bodies[1].body), PI * 0.64 * rim, 2e-5, "bead");
    near(vol(&o.bodies[0].body), before, 1e-9, "the post is as it was");
    // It follows the hole down a little, keeping its place across the path, now above it by that.
    let lower = Placement::new(point3(-20.0, 0.0, 19.8), point3(1.0, 0.0, 0.0), point3(0.0, 1.0, 0.0));
    doc.edit(hole, Op::solid(Primitive::Cylinder { radius: 6.0.into(), height: 40.0.into() }, lower, Mode::Remove)).unwrap();
    let after = vol(&ok(&mut doc).bodies[1].body);
    assert!(after > 1.01 * PI * 0.64 * rim && after < 1.06 * PI * 0.64 * rim, "{after}");
}

#[test]
fn keeping_its_orientation_twisting_and_a_guide() {
    let path = || vec![open([0.0, 0.0], vec![through(&[[4.0, 9.0], [-2.0, 20.0]])])];
    let o = ok(&mut swept(rect(2.0, 3.0), Placement::xy(0.0), path(), r#", "orientation": "keep""#));
    near(vol(&o.bodies[0].body), 6.0 * 20.0, 1e-8, "kept");
    let straight = || vec![open([0.0, 0.0], vec![line(0.0, 20.0)])];
    for (how, turns) in [(r#", "twist_degrees": 90"#, 0.25), (r#", "twist_turns": 1.5"#, 1.5)] {
        let o = ok(&mut swept(rect(2.0, 3.0), Placement::xy(0.0), straight(), how));
        let body = &o.bodies[0].body;
        // Fitted to 1e-7 all over its 200 or so of sides.
        near(vol(body), 120.0, 2e-5, "twisted");
        let end = body.faces.iter().find(|f| f.tag.slot == coreshape::build::SLOT_END_CAP).unwrap();
        // The long side runs the way the twist has taken it.
        let long = end.loops[0].iter().map(|c| body.coedge_point(*c, 1.0) - body.coedge_point(*c, 0.0)).max_by(|a, b| a.norm().total_cmp(&b.norm())).unwrap().normalized();
        let a = turns * 2.0 * PI + PI / 2.0;
        near(long.cross(v3(a.cos(), a.sin(), 0.0)).norm(), 0.0, 1e-9, "turned");
    }
    // Each half turn of a side has a key of its own, which a longer twist doesn't move.
    let body = ok(&mut swept(rect(2.0, 3.0), Placement::xy(0.0), straight(), r#", "twist_turns": 1.5"#)).bodies[0].body.clone();
    assert_eq!(find_faces(&body, &FaceKey::parse("f3:side.0").unwrap()).len(), 3);
    assert_eq!(find_faces(&body, &FaceKey::parse("f3:side.0@f3.2").unwrap()).len(), 1);

    // A guide that leans out from the rim: a cone.
    let mut doc = swept(circle(1.0), Placement::xy(0.0), straight(), "");
    let guide = doc.add(Op::sketch(xz(), vec![open([1.0, 0.0], vec![line(3.0, 20.0)])])).unwrap();
    let s = feature(&mut doc, &format!(r#"{{"type": "sweep", "sketch": 1, "path": {{"sketch": 2}}, "guide": {}, "mode": "new_body"}}"#, guide.0));
    let o = ok(&mut doc);
    near(vol(&o.bodies[1].body), PI * 20.0 * (1.0 + 3.0 + 9.0) / 3.0, 1e-7, "cone");
    // It's held on to, as the path is.
    assert!(doc.delete(guide).is_err());
    assert_eq!(doc.dependents(guide), vec![s]);
    // And followed.
    doc.edit(guide, Op::sketch(xz(), vec![open([1.0, 0.0], vec![line(2.0, 20.0)])])).unwrap();
    near(vol(&ok(&mut doc).bodies[1].body), PI * 20.0 * (1.0 + 2.0 + 4.0) / 3.0, 1e-7, "slimmer cone");
}

#[test]
fn kept_to_a_face_along_its_edge() {
    // A lip along the slanting top edge of a cylinder cut off at an angle: it stands straight out of the side all round.
    let mut doc = Document::new();
    doc.add(Op::solid(Primitive::Cylinder { radius: 10.0.into(), height: 40.0.into() }, Placement::xy(0.0), Mode::Add)).unwrap();
    // Everything above z = 20 + x/2, taken off by a slab leaning so.
    let up = v3(-0.5, 0.0, 1.0).normalized();
    let plane = Placement::new(point3(0.0, 0.0, 20.0), point3(up.x, up.y, up.z), point3(0.0, 1.0, 0.0));
    let slab = doc.add(Op::sketch(plane, vec![rect(80.0, 80.0)])).unwrap();
    let cut = doc.add(Op::extrude(slab, 0.0, 60.0, Mode::Remove)).unwrap();
    // At x = 10 the edge runs along y.
    let at = Placement::new(point3(10.0, 0.0, 25.0), point3(0.0, 1.0, 0.0), point3(1.0, 0.0, 0.0));
    let p = doc.add(Op::sketch(at, vec![Region::new(Shape::Rect { x: (-0.5).into(), y: 0.0.into(), w: 2.0.into(), h: 0.5.into() })])).unwrap();
    let text = |more: &str| format!(r#"{{"type": "sweep", "sketch": {}, "path": {{"edges": {{"between": ["f1:side.0", "f{}:start"]}}}}, "mode": "new_body"{more}}}"#, p.0, cut.0);
    let with = |doc: &Document, more: &str| {
        let mut d = Document::load_text(&doc.save_text()).unwrap();
        feature(&mut d, &text(more));
        ok(&mut d).bodies[1].body.clone()
    };
    // Long edges at one distance from the axis: where the profile stands at one place on the way can lie so too.
    let on = |b: &Body, r: f64| {
        let points = |e: &Edge| (0..=20).map(|i| e.curve.eval(e.t0 + (e.t1 - e.t0) * i as f64 / 20.0)).collect::<Vec<Vec3>>();
        b.edges.iter().map(points).filter(|q| q.windows(2).map(|w| w[0].dist(w[1])).sum::<f64>() > 3.0 && q.iter().all(|q| (q.x.hypot(q.y) - r).abs() < 1e-6)).count()
    };
    let kept = with(&doc, r#", "keep_to_face": "f1:side.0""#);
    assert!(on(&kept, 11.5) >= 2 && on(&kept, 9.5) >= 2);
    assert_eq!(on(&with(&doc, ""), 11.5), 0);
}

#[test]
fn json_and_what_it_refuses() {
    let read = |text: &str| read_op(&json::parse(text).unwrap(), &[]);
    for more in ["", r#", "orientation": "keep""#, r#", "twist_degrees": "turn * 2""#, r#", "twist_turns": 3"#, r#", "guide": 7"#, r#", "keep_to_face": "f3:side.0@f4.2""#] {
        for path in [r#"[{"line": 10}]"#, r#"{"sketch": 2}"#, r#"{"edges": {"on_face": "f3:end"}}"#] {
            let text = format!(r#"{{"type": "sweep", "sketch": 1, "path": {path}, "mode": "add"{more}}}"#);
            let op = read(&text).unwrap();
            assert_eq!(read(&op_value(&op).to_text()).unwrap(), op, "{text}");
        }
    }
    // Follow is the default, and reads as nothing said.
    assert!(matches!(read(r#"{"type": "sweep", "sketch": 1, "path": {"sketch": 2}, "orientation": "follow"}"#).unwrap(), Op::Sweep { path: SweepPath::Sketch(_), .. }));
    let why = read(r#"{"type": "sweep", "sketch": 1, "path": {"sketch": 2}, "orientation": "keep", "guide": 7}"#).unwrap_err().to_string();
    assert!(why.contains("orientation and guide each say how"), "{why}");
    let why = read(r#"{"type": "sweep", "sketch": 1, "path": {"sketch": 2}, "orientation": "flat"}"#).unwrap_err().to_string();
    assert!(why.contains("\"follow\""), "{why}");
}

/// Steps take a turning too.
#[test]
fn steps_can_twist() {
    let mut doc = Document::new();
    let p = doc.add(Op::sketch(Placement::xy(0.0), vec![rect(2.0, 1.0)])).unwrap();
    feature(&mut doc, &format!(r#"{{"type": "sweep", "sketch": {}, "path": [{{"line": 5}}, {{"arc_radius": 6, "degrees": 90}}, {{"line": 4}}], "twist_degrees": 200}}"#, p.0));
    near(vol(&ok(&mut doc).bodies[0].body), 2.0 * (9.0 + 3.0 * PI), 1e-6, "twisted steps");
}

/// Names from before a dimension changes still hold after.
#[test]
fn names_stay_put_when_the_path_changes() {
    let path = |h: f64| vec![open([0.0, 0.0], vec![line(0.0, h), line(12.0, h), through(&[[20.0, h + 1.0], [28.0, h + 6.0]])])];
    let at = |h: f64| ok(&mut swept(rect(1.0, 1.0), Placement::xy(0.0), path(h), "")).bodies[0].body.clone();
    let (a, b) = (at(10.0), at(14.0));
    let (ka, kb) = (face_keys(&a), face_keys(&b));
    let text = |k: &[FaceKey]| k.iter().map(FaceKey::text).collect::<Vec<_>>();
    assert_eq!(text(&ka), text(&kb));
    // By which piece of the path they're on, and never by position. What's flat all the way is one face, under the first's name.
    let mut names = text(&ka);
    names.sort();
    let mut expected = ["f3:end", "f3:side.0", "f3:side.1", "f3:side.1@f3.1000", "f3:side.1@f3.2000", "f3:side.2", "f3:side.3", "f3:side.3@f3.1000", "f3:side.3@f3.2000", "f3:start"].map(|k| if k == "f3:side.1" || k == "f3:side.3" { format!("{k}@f3.0") } else { k.to_string() });
    expected.sort();
    assert_eq!(names, expected);
    // A key made before the change finds the same face after it.
    let middle = |b: &Body| find_faces(b, &FaceKey::parse("f3:side.1@f3.1000").unwrap());
    assert_eq!((middle(&a).len(), middle(&b).len()), (1, 1));
}
