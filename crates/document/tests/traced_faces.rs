//! Extruding the rims a shell leaves on a square-to-round duct, whose inner edges are curves the kernel holds as samples, and
//! projecting such an edge into a sketch: what the features make, what it's called and how it follows the dimensions.

use coreshape::*;
use coreshape_document::*;
use coreshape_sketch::{Geometry, Sketch};

fn ok(doc: &mut Document) -> Outcome {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    for b in &o.bodies {
        validate(&b.body).unwrap_or_else(|e| panic!("{e:?}"));
    }
    o
}

fn total(o: &Outcome) -> f64 {
    o.bodies.iter().map(|b| mass_properties(&b.body).volume).sum()
}

fn near(a: f64, b: f64, tol: f64, what: &str) {
    assert!((a - b).abs() <= tol, "{what}: {a} isn't {b}");
}

fn key(text: &str) -> FaceKey {
    FaceKey::parse(text).unwrap()
}

fn names(b: &Body) -> Vec<String> {
    let mut all: Vec<String> = face_keys(b).iter().map(|k| k.text()).collect();
    all.sort();
    all.dedup();
    all
}

/// A circle drawn as four quarter arcs, whose joints the loft's corners go to, at 0, 90, 180 and 270 degrees. A whole circle
/// is met straight out from the corners instead.
fn quartered(r: f64) -> Shape {
    let at = |x: f64, y: f64| [x.into(), y.into()];
    let arc = |x: f64, y: f64| Move::Arc { to: at(x, y), center: at(0.0, 0.0), ccw: true };
    Shape::Path { start: at(r, 0.0), moves: vec![arc(0.0, r), arc(-r, 0.0), arc(0.0, -r), arc(r, 0.0)] }
}

/// `f3` is the loft and `f4` the shell, open at both ends.
fn duct() -> Document {
    let mut doc = Document::new();
    doc.set_parameter("H", 100.0).unwrap();
    doc.set_parameter("t", 3.0).unwrap();
    let square = doc.add(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::Rect { x: (-60.0).into(), y: (-40.0).into(), w: 120.0.into(), h: 80.0.into() })])).unwrap();
    let up = Placement { origin: [0.0.into(), 0.0.into(), "H".into()], ..Placement::xy(0.0) };
    let round = doc.add(Op::sketch(up, vec![Region::new(quartered(40.0))])).unwrap();
    doc.add(Op::Loft { sections: vec![square.into(), round.into()], mode: Mode::Add, thin: None, shape: LoftShape::default() }).unwrap();
    doc.add(Op::Shell { open: vec![key("f3:start").face, key("f3:end").face], thickness: "t".into() }).unwrap();
    doc
}

fn carried(face: &str, start: f64, length: f64, mode: Mode, end: ExtrudeEnd) -> Op {
    Op::Extrude { sketch: None, start: start.into(), length: length.into(), mode, regions: Vec::new(), faces: vec![key(face)], end, opposite: false, thin: None }
}

/// A face's area from its mesh, which knows nothing of any fit.
fn area(o: &Outcome, text: &str) -> f64 {
    let body = o.body.as_ref().unwrap();
    let mesh = tessellate(body, &TessParams { chord: 1e-3, angle: 0.02 }).unwrap();
    let faces = find_faces(body, &key(text));
    assert_eq!(faces.len(), 1, "{text} among {:?}", names(body));
    let mut out = 0.0;
    for (t, f) in mesh.triangles.iter().zip(&mesh.face_of_triangle) {
        if *f as usize == faces[0] {
            let [a, b, c] = t.map(|i| mesh.positions[i as usize]);
            out += (b - a).cross(c - a).norm() / 2.0;
        }
    }
    out
}

#[test]
fn both_rims_carry_on_and_keep_their_names() {
    let mut doc = duct();
    let before = ok(&mut doc);
    let (hollow, square, round) = (total(&before), area(&before, "f3:start"), area(&before, "f3:end"));
    doc.add(carried("f3:start", 0.0, 5.0, Mode::Add, ExtrudeEnd::Blind)).unwrap();
    doc.add(carried("f3:end", 0.0, 5.0, Mode::Add, ExtrudeEnd::Blind)).unwrap();
    let o = ok(&mut doc);
    assert_eq!(o.bodies.len(), 1);
    // The mesh's chords cut 1e-3 off at the most, over 330 mm of rim.
    near(total(&o), hollow + 5.0 * (square + round), 2.0, "volume");
    let list = names(o.body.as_ref().unwrap());
    for want in ["f5:end[f3:start]", "f6:end[f3:end]"] {
        assert!(list.contains(&want.to_string()), "{want} among {list:?}");
    }
    // Each wall is named by the face across the edge it came from.
    assert!(list.iter().any(|n| n.starts_with("f5:wall.0[")) && list.iter().any(|n| n.starts_with("f6:wall.0[")), "{list:?}");
    assert!(!list.iter().any(|n| n == "f3:start" || n == "f3:end"), "{list:?}");
    // None of them moves when the dimensions do.
    for (name, value) in [("H", 120.0), ("t", 4.0)] {
        doc.set_parameter(name, value).unwrap();
        let o = ok(&mut doc);
        assert_eq!(names(o.body.as_ref().unwrap()), list, "with {name} = {value}");
    }
}

#[test]
fn as_a_part_of_its_own_inward_both_ways_and_up_to_something() {
    let mut doc = duct();
    let before = ok(&mut doc);
    let (hollow, square) = (total(&before), area(&before, "f3:start"));

    let mut own = doc.clone();
    own.add(carried("f3:start", 0.0, 5.0, Mode::NewBody, ExtrudeEnd::Blind)).unwrap();
    let o = ok(&mut own);
    assert_eq!(o.bodies.len(), 2);
    let ring = total(&o) - hollow;
    near(ring, 5.0 * square, 1.0, "a part of its own");

    // A cut from the rim goes in, and takes the same whether or not it starts outside.
    let cut = |start: f64, length: f64| {
        let mut doc = doc.clone();
        doc.add(Op::Extrude { sketch: None, start: start.into(), length: length.into(), mode: Mode::Remove, regions: Vec::new(), faces: vec![key("f3:start")], end: ExtrudeEnd::Blind, opposite: true, thin: None }).unwrap();
        total(&ok(&mut doc))
    };
    let (inward, both) = (cut(0.0, 5.0), cut(5.0, 10.0));
    near(inward, both, 1e-4, "cut in, and cut both ways");
    assert!(inward < hollow - 0.5 * ring && inward > hollow - ring, "{inward}");
    // Added both ways, what's outside is the rim's, and what's inside is only what the wall leans away from.
    let mut two = doc.clone();
    two.add(carried("f3:start", -5.0, 10.0, Mode::Add, ExtrudeEnd::Blind)).unwrap();
    near(total(&ok(&mut two)), hollow + ring + (ring - (hollow - inward)), 1e-4, "added both ways");

    // Up to a face of another part, square to the way and at a slant.
    for (tilt, long) in [(0.0, 7.0), (0.1, 7.0)] {
        let mut doc = doc.clone();
        let place = Placement::new(point3(0.0, 0.0, -7.0), point3(tilt, 0.0, -1.0), point3(1.0, 0.0, tilt));
        doc.add(Op::solid(Primitive::Box { dx: 1.0.into(), dy: 1.0.into(), dz: 1.0.into() }, place, Mode::NewBody)).unwrap();
        doc.add(carried("f3:start", 0.0, 0.0, Mode::NewBody, ExtrudeEnd::UpToFace(key("f5:start")))).unwrap();
        let o = ok(&mut doc);
        // The rim is the same turned half round, so at a slant it's as long on the whole.
        near(total(&o), hollow + 1.0 + long * ring / 5.0, 1e-3, "up to a face");
    }
}

#[test]
fn a_traced_edge_projects_into_a_sketch() {
    let mut doc = duct();
    let before = ok(&mut doc);
    let body = before.body.clone().unwrap();
    let mut s = Sketch::new();
    let from = json::parse(r#"{"edge": {"near": [-0.80065, -36.978507, 0], "tolerance": 0.001}}"#).unwrap();
    let edge = s.project(from);
    let sk = doc.add(Op::ConstrainedSketch { plane: Placement::xy(-20.0), sketch: { s.circle([100.0, 100.0], 1.0); s } }).unwrap();
    ok(&mut doc);
    let Op::ConstrainedSketch { plane, sketch } = doc.feature(sk).unwrap().op.clone() else { panic!() };
    let at = doc.features().iter().position(|f| f.id == sk).unwrap();
    let placed = doc.sketch_in_context(&sketch, &plane, at).unwrap().entity(edge).unwrap().geometry.clone();
    let Geometry::Spline(shape) = placed else { panic!("{placed:?}") };
    let spline = Spline::new(shape.degree, shape.knots.to_vec(), shape.points.iter().map(|p| v3(p[0], p[1], 0.0)).collect(), shape.weights.to_vec()).unwrap();
    let e = (0..body.edges.len()).find(|&e| matches!(body.edges[e].curve, Curve::Sampled(_)) && body.edges[e].eval_mid().dist(v3(-0.80065, -36.978507, 0.0)) < 0.001).unwrap();
    let (d0, d1) = spline.domain();
    for i in 0..=300 {
        let e = &body.edges[e];
        let p = e.curve.eval(e.t0 + (e.t1 - e.t0) * i as f64 / 300.0);
        assert!(spline.closest(v3(p.x, p.y, 0.0), d0, d1).1 < 1e-7);
    }
}
