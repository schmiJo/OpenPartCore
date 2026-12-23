//! Inch and pipe thread sizes, spot faces, counterdrills, holes that end up to something and holes on a cylinder's face,
//! each held against its volume worked out by hand or by adding up slices, with its callout.

use coreshape::*;
use coreshape_document::*;
use coreshape_sketch::Sketch;
use std::f64::consts::PI;

fn ok(doc: &mut Document) -> Outcome {
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    for b in &o.bodies {
        validate(&b.body).unwrap_or_else(|e| panic!("{e:?}"));
    }
    o
}

fn failure(doc: &mut Document) -> String {
    let o = doc.rebuild(None);
    let i = o.failed.unwrap_or_else(|| panic!("it should have failed: {:?}", o.steps));
    match &o.steps[i].state {
        StepState::Failed(why) => why.clone(),
        other => panic!("{other:?}"),
    }
}

fn op(text: &str) -> Op {
    read_op(&json::parse(text).unwrap(), &[]).unwrap_or_else(|e| panic!("{text}: {e}"))
}

fn feature(doc: &mut Document, text: &str) -> FeatureId {
    doc.add(op(text)).unwrap()
}

fn near(a: f64, b: f64, what: &str) {
    assert!((a - b).abs() < 1e-8 * b.abs().max(1.0), "{what}: {a} isn't {b}");
}

fn vol(o: &Outcome) -> f64 {
    o.bodies.iter().map(|b| mass_properties(&b.body).volume).sum()
}

/// The names of a feature's faces on the result.
fn names(o: &Outcome, f: FeatureId) -> Vec<String> {
    let mut out: Vec<String> = o.bodies.iter().flat_map(|b| b.body.faces.iter()).filter(|x| x.tag.feature == f.0).map(|x| FaceRef::from_tag(x.tag).name()).collect();
    out.sort();
    out.dedup();
    out
}

/// A block 60 by 40 by 20, from the origin up, and a sketch of points on its top.
fn block_with_points(points: &[(f64, f64)]) -> (Document, FeatureId, Vec<u32>) {
    let mut doc = Document::new();
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(0.0, 0.0, 60.0, 40.0))]));
    doc.with(Op::extrude(s, 0.0, 20.0, Mode::Add));
    let mut sketch = Sketch::new();
    let ids = points.iter().map(|(x, y)| sketch.point(*x, *y).0).collect();
    let at = doc.add(Op::ConstrainedSketch { plane: Placement::xy(20.0), sketch }).unwrap();
    (doc, at, ids)
}

const BLOCK: f64 = 60.0 * 40.0 * 20.0;

/// A cone's volume, from its base's radius and its height.
fn cone(r: f64, h: f64) -> f64 {
    PI * r * r * h / 3.0
}

/// A drill point's height, for a radius and an included angle in degrees.
fn point_height(r: f64, degrees: f64) -> f64 {
    r / (degrees / 2.0).to_radians().tan()
}

/// A wedge 40 along x and 40 deep, from y = 0 to -40, 5 high at x = 0 and rising at `degrees` to x = 40, turned `turn`
/// degrees about the upright through its middle, (20, -20). Gives the height of its top in the middle.
fn wedge(doc: &mut Document, degrees: f64, turn: f64) -> f64 {
    let rise = 40.0 * degrees.to_radians().tan();
    let (s, c) = turn.to_radians().sin_cos();
    let origin = [(20.0 - 20.0 * c - 20.0 * s).into(), (-20.0 - 20.0 * s + 20.0 * c).into(), 0.0.into()];
    let side = Placement::new(origin, [s.into(), (-c).into(), 0.0.into()], [c.into(), s.into(), 0.0.into()]);
    let outline = vec![[0.0.into(), 0.0.into()], [40.0.into(), 0.0.into()], [40.0.into(), (5.0 + rise).into()], [0.0.into(), 5.0.into()]];
    let s = doc.with(Op::sketch(side, vec![Region::new(Shape::polygon(outline))]));
    doc.with(Op::extrude(s, 0.0, 40.0, Mode::Add));
    5.0 + rise / 2.0
}


/// One hole at (20, 20) in the block's top, as `fields` say.
fn one(fields: &str) -> std::result::Result<(Document, FeatureId, Outcome), String> {
    let (mut doc, at, _) = block_with_points(&[(20.0, 20.0)]);
    let h = feature(&mut doc, &format!(r#"{{"type": "hole", "sketch": {}, {fields}}}"#, at.0));
    let o = doc.rebuild(None);
    if o.failed.is_some() {
        return Err(failure(&mut doc));
    }
    let o = ok(&mut doc);
    Ok((doc, h, o))
}

fn refused(fields: &str, why: &str) {
    match one(fields) {
        Ok(_) => panic!("{fields} was made"),
        Err(said) => assert!(said.contains(why), "{fields}: {said}"),
    }
}

/// A frustum's volume.
fn frustum(a: f64, b: f64, h: f64) -> f64 {
    PI * h * (a * a + a * b + b * b) / 3.0
}

#[test]
fn inch_sizes_fill_in_a_hole() {
    // A quarter inch screw at a normal fit: .281 in.
    let (_, _, o) = one(r#""size": "1/4", "end": "through_all""#).unwrap();
    let r = 0.281 * 25.4 / 2.0;
    near(vol(&o), BLOCK - PI * r * r * 20.0, "a 1/4 clearance hole");
    assert_eq!(o.holes[0].text, "1/4 in clearance, ⌀7.1374 through");
    for (fit, d) in [("close", 0.266), ("loose", 0.297)] {
        let (_, _, o) = one(&format!(r#""size": "1/4", "fit": "{fit}", "end": "through_all""#)).unwrap();
        near(vol(&o), BLOCK - PI * (d * 12.7f64).powi(2) * 20.0, fit);
    }
    // A socket head's counterbore: 7/16 across, as deep as the head is high, 1/4.
    let (_, _, o) = one(r#""size": "1/4", "style": "counterbore", "end": "through_all""#).unwrap();
    let c = 7.0 / 32.0 * 25.4;
    near(vol(&o), BLOCK - PI * (c * c * 6.35 + r * r * 13.65), "counterbored");
    assert_eq!(o.holes[0].text, "1/4 in clearance, ⌀7.1374 through, counterbore ⌀11.1125 6.35 deep");
    // A flat head's countersink: .531 across, at 82 degrees.
    let (_, _, o) = one(r#""size": "1/4", "style": "countersink", "end": "through_all""#).unwrap();
    let c = 0.531 * 12.7;
    let h = (c - r) / 41f64.to_radians().tan();
    near(vol(&o), BLOCK - frustum(c, r, h) - PI * r * r * (20.0 - h), "countersunk");
    assert_eq!(o.holes[0].text, "1/4 in clearance, ⌀7.1374 through, countersink ⌀13.4874 × 82°");
    // Tapped, coarse by default and fine by name: ISO 2306's drills, 5.1 and 5.5.
    for (size, drill, said, pitch) in [("1/4", 5.1, "1/4-20 UNC", 1.27), ("1/4-28 UNF", 5.5, "1/4-28 UNF", 25.4 / 28.0), ("#10-32", 4.1, "#10-32 UNF", 0.79375)] {
        let (_, _, o) = one(&format!(r#""size": "{size}", "tapped": {{"depth": 10}}, "depth": 14"#)).unwrap();
        near(vol(&o), BLOCK - PI * drill * drill / 4.0 * 14.0 - cone(drill / 2.0, point_height(drill / 2.0, 118.0)), size);
        assert_eq!(o.holes[0].text, format!("{said} tapped 10 deep, drill ⌀{drill} 14 deep, 118° point"));
        let t = o.holes[0].thread.clone().unwrap();
        assert_eq!((t.size.as_str(), t.depth, t.tapered()), (said, Some(10.0), false));
        near(t.pitch, pitch, "pitch");
    }
    refused(r##""size": "#12", "end": "through_all""##, "no clearance hole for #12");
    refused(r#""size": "9/16", "diameter": 15, "style": "counterbore", "end": "through_all""#, "no counterbore for 9/16 in");
    refused(r#""size": "1 1/2", "style": "spot_face", "end": "through_all""#, "no counterbore to take a spot face's diameter from for 1 1/2 in");
    refused(r#""size": "1/4", "tapped": {"pitch": 1}, "depth": 9"#, "pitch is in its name");
    refused(r#""size": "1/4-27", "tapped": true, "depth": 9"#, "isn't a size the hole tables know");
}

#[test]
fn pipe_threads_are_tapped_holes() {
    for (size, drill, said, major, tapered) in [
        ("1/4 NPT", 11.1125, "1/4-18 NPT", 13.716, true),
        ("G 1/4", 11.8, "G 1/4", 13.157, false),
        ("Rp1/4", 11.5, "Rp 1/4", 13.157, false),
    ] {
        let (_, _, o) = one(&format!(r#""size": "{size}", "tapped": true, "end": "through_all""#)).unwrap();
        near(vol(&o), BLOCK - PI * drill * drill / 4.0 * 20.0, size);
        assert_eq!(o.holes[0].text, format!("{said} tapped through, drill ⌀{drill} through"));
        let t = o.holes[0].thread.clone().unwrap();
        near(t.major, major, "major");
        assert_eq!((t.size.as_str(), t.depth, t.tapered()), (said, None, tapered));
    }
    refused(r#""size": "1/4 NPT", "end": "through_all""#, "is a pipe thread, which is for a tapped hole");
    refused(r#""size": "1/16 NPT", "tapped": true, "end": "through_all""#, "isn't a size");
}

#[test]
fn a_spot_face_goes_just_deep_enough_to_be_flat() {
    // On a face at 20 degrees, 10 out from the axis the face is 10 tan 20 = 3.64 lower: the spot face goes that deep and
    // up to a twentieth more. As the face is as much over the axis's level on one side as under it on the other, what goes is
    // a cylinder from there, and the hole's through the rest, down to the wedge's bottom.
    for turn in [0.0, 7.5] {
        let mut doc = Document::new();
        let z = wedge(&mut doc, 20.0, turn);
        let h = feature(&mut doc, r#"{"type": "hole", "plane": {"point": [0, 0, 100], "normal": [0, 0, 1]}, "points": [[20, -20]], "diameter": 8, "style": "spot_face", "cbore_diameter": 20, "end": "through_all"}"#);
        let before = {
            let mut plain = Document::new();
            wedge(&mut plain, 20.0, turn);
            vol(&ok(&mut plain))
        };
        let o = ok(&mut doc);
        let floor = o.bodies[0].body.faces.iter().position(|f| FaceRef::from_tag(f.tag) == h.hole_face(0, HoleFace::CboreFloor)).expect("a flat");
        let Surface::Plane(at) = &o.bodies[0].body.faces[floor].surface else { panic!() };
        let c = z - at.origin.z;
        let least = 10.0 * 20f64.to_radians().tan();
        assert!(c > least && c < least * 1.05, "{c} for {least}");
        near(vol(&o), before - PI * (100.0 * c + 16.0 * (z - c)), "a spot faced hole");
        assert!(o.holes[0].text.starts_with("⌀8 through, spot face ⌀20 3.7"), "{}", o.holes[0].text);
        // A flat all round.
        let flat = tessellate(&o.bodies[0].body, &TessParams::for_size(100.0)).unwrap();
        let area: f64 = flat.triangles.iter().zip(&flat.face_of_triangle).filter(|(_, f)| **f as usize == floor).map(|(t, _)| {
            let [a, b, c] = [flat.positions[t[0] as usize], flat.positions[t[1] as usize], flat.positions[t[2] as usize]];
            (b - a).cross(c - a).norm() / 2.0
        }).sum();
        assert!((area - PI * 84.0).abs() < 1.5, "its flat: {area}");
    }
    // As deep as it's told, on a flat face, where it would otherwise take nothing. A size gives its counterbore's diameter.
    let (_, h, o) = one(r#""size": "M6", "style": "spot_face", "cbore_depth": 1, "end": "through_all""#).unwrap();
    near(vol(&o), BLOCK - PI * (5.5 * 5.5 + 3.3 * 3.3 * 19.0), "1 deep");
    assert_eq!(o.holes[0].text, "M6 clearance, ⌀6.6 through, spot face ⌀11 1 deep");
    assert!(names(&o, h).iter().any(|n| n.contains(":cbore_floor.")));
    refused(r#""diameter": 6, "style": "spot_face", "cbore_diameter": 12, "end": "through_all""#, "already flat and square to it");
    refused(r#""diameter": 6, "style": "spot_face", "cbore_diameter": 5, "cbore_depth": 1, "end": "through_all""#, "a spot face has to be wider than its hole");
    // Beside a step down, what's below the step isn't cleaned up to: on a 30 by 40 land, sloping 10 degrees, at 5 from its edge.
    let mut doc = Document::new();
    let t = 10f64.to_radians().tan();
    let side = Placement::new([0.0.into(), 0.0.into(), 0.0.into()], [0.0.into(), (-1.0).into(), 0.0.into()], [1.0.into(), 0.0.into(), 0.0.into()]);
    let outline = [(0.0, 0.0), (60.0, 0.0), (60.0, 5.0), (30.0, 5.0), (30.0, 20.0), (0.0, 20.0 + 30.0 * t)].iter().map(|(x, y)| [(*x).into(), (*y).into()]).collect();
    let s = doc.with(Op::sketch(side, vec![Region::new(Shape::polygon(outline))]));
    doc.with(Op::extrude(s, 0.0, 40.0, Mode::Add));
    feature(&mut doc, r#"{"type": "hole", "plane": {"point": [0, 0, 100], "normal": [0, 0, 1]}, "points": [[25, -20]], "diameter": 6, "style": "spot_face", "cbore_diameter": 20, "end": "through_all"}"#);
    let o = ok(&mut doc);
    let c: f64 = o.holes[0].text.split("⌀20 ").nth(1).unwrap().trim_end_matches(" deep").parse().unwrap();
    assert!(c > 5.0 * t && c < 1.0, "{c}: down to the edge of the land, {}, and no further", 5.0 * t);
}

#[test]
fn a_counterdrill_has_its_drills_point_at_its_bottom() {
    let (_, h, o) = one(r#""diameter": 6, "style": "counterdrill", "cbore_diameter": 10, "cbore_depth": 5, "end": "through_all""#).unwrap();
    let step = 2.0 / 59f64.to_radians().tan();
    near(vol(&o), BLOCK - PI * 25.0 * 5.0 - frustum(5.0, 3.0, step) - PI * 9.0 * (15.0 - step), "counterdrilled");
    assert_eq!(o.holes[0].text, "⌀6 through, counterdrill ⌀10 5 deep × 118°");
    let n = names(&o, h);
    assert!(n.iter().any(|x| x.contains(":cbore.")) && n.iter().any(|x| x.contains(":csink.")) && !n.iter().any(|x| x.contains("cbore_floor")), "{n:?}");
    let (_, _, o) = one(r#""diameter": 6, "style": "counterdrill", "cbore_diameter": 10, "cbore_depth": 5, "csink_angle": 90, "depth": 12, "tip_angle": 180"#).unwrap();
    near(vol(&o), BLOCK - PI * 25.0 * 5.0 - frustum(5.0, 3.0, 2.0) - PI * 9.0 * 5.0, "at 90 degrees");
    assert_eq!(o.holes[0].text, "⌀6 12 deep, counterdrill ⌀10 5 deep × 90°, flat bottom");
    refused(r#""diameter": 6, "style": "counterdrill", "cbore_diameter": 10, "end": "through_all""#, "needs cbore_diameter and cbore_depth");
    refused(r#""diameter": 6, "style": "counterdrill", "cbore_diameter": 10, "cbore_depth": 5, "depth": 6"#, "counterdrill goes 6.2");
}

/// A bracket's fork seen from the front: a base 60 by 10, and a wall 10 thick up each side to 40, 30 deep, with
/// the right wall's inside leaning by `lean` in at the top. One body. Drilled from the left, at 25 up.
fn fork(lean: f64) -> (Document, FeatureId) {
    let mut doc = Document::new();
    let outline = [(0.0, 0.0), (60.0, 0.0), (60.0, 40.0), (50.0 - lean, 40.0), (50.0, 10.0), (10.0, 10.0), (10.0, 40.0), (0.0, 40.0)];
    let side = Placement::new([0.0.into(), 30.0.into(), 0.0.into()], [0.0.into(), (-1.0).into(), 0.0.into()], [1.0.into(), 0.0.into(), 0.0.into()]);
    let s = doc.with(Op::sketch(side, vec![Region::new(Shape::polygon(outline.iter().map(|(x, y)| [(*x).into(), (*y).into()]).collect()))]));
    let e = doc.with(Op::extrude(s, 0.0, 30.0, Mode::Add));
    (doc, e)
}

/// The plane on the fork's left, going in from it. Points on it are y and z.
const LEFT: &str = r#""plane": "right", "opposite": true"#;

#[test]
fn a_hole_goes_up_to_a_face_or_a_vertex() {
    let (mut doc, e) = fork(0.0);
    let whole = vol(&ok(&mut doc));
    let o = ok(&mut doc);
    let facing = |o: &Outcome, x: f64, n: f64| {
        let b = &o.bodies[0].body;
        let f = (0..b.faces.len()).find(|f| matches!(&b.faces[*f].surface, Surface::Plane(p) if (p.origin.x - x).abs() < 1e-9 && (p.z.x * if b.faces[*f].flipped { -1.0 } else { 1.0 } - n).abs() < 1e-9)).unwrap();
        FaceRef::from_tag(b.faces[f].tag).name()
    };
    let (inner, far) = (facing(&o, 50.0, -1.0), facing(&o, 10.0, 1.0));
    assert_eq!(far, format!("f{}:side.5", e.0));
    let points = r#""points": [[15, 25]]"#;
    // Up to the first wall's far side is through it, and up to the second's near side goes no further.
    for face in [&far, &inner] {
        let h = feature(&mut doc, &format!(r#"{{"type": "hole", {LEFT}, {points}, "diameter": 8, "end": {{"type": "up_to_face", "face": "{face}"}}}}"#));
        let o = ok(&mut doc);
        near(vol(&o), whole - PI * 16.0 * 10.0, face);
        assert_eq!(o.holes[0].text, "⌀8 through");
        assert_eq!(o.holes[0].start, v3(0.0, 15.0, 25.0));
        assert_eq!(names(&o, h), vec![format!("f{}:bore.0", h.0)]);
        doc.delete(h).unwrap();
    }
    // Up to a plane inside the second wall, square to it: flat, with no drill point, whatever tip_angle says, and as deep as it is.
    let h = feature(&mut doc, &format!(r#"{{"type": "hole", {LEFT}, {points}, "size": "M8", "tapped": true, "end": {{"type": "up_to_face", "face": {{"point": [55, 0, 0], "normal": [1, 0, 0]}}}}}}"#));
    let o = ok(&mut doc);
    near(vol(&o), whole - PI * 3.4 * 3.4 * 15.0, "up to a plane");
    assert_eq!(o.holes[0].text, "M8×1.25 tapped 55 deep, drill ⌀6.8 55 deep, flat bottom");
    assert_eq!(names(&o, h), vec![format!("f{}:bore.0", h.0), format!("f{}:floor.0", h.0)]);
    // Up to a corner, as deep as it is.
    doc.edit(h, op(&format!(r#"{{"type": "hole", {LEFT}, {points}, "diameter": 8, "end": {{"type": "up_to_vertex", "vertex": {{"point": ["50 + 2", 0, 3]}}}}}}"#))).unwrap();
    let o = ok(&mut doc);
    near(vol(&o), whole - PI * 16.0 * 12.0, "up to a place");
    assert_eq!(o.holes[0].text, "⌀8 52 deep, flat bottom");
    // Behind it, and at it.
    for (x, why) in [("-3", "3 behind where it starts"), ("0", "right where it starts")] {
        doc.edit(h, op(&format!(r#"{{"type": "hole", {LEFT}, {points}, "diameter": 8, "end": {{"type": "up_to_vertex", "vertex": {{"point": [{x}, 0, 3]}}}}}}"#))).unwrap();
        let said = failure(&mut doc);
        assert!(said.contains(why) && said.contains("hole 0 at (0, 15, 25)"), "{said}");
    }
    // A plane it runs along.
    doc.edit(h, op(&format!(r#"{{"type": "hole", {LEFT}, {points}, "diameter": 8, "end": {{"type": "up_to_face", "face": "top"}}}}"#))).unwrap();
    assert!(failure(&mut doc).contains("would never get there"));
}

#[test]
fn a_hole_ends_on_a_slanted_face() {
    // A slanted plane through (30, y, 25) in a solid block, leaning 1 in 2: the hole's end is as much past its axis's depth on
    // one side as short of it on the other.
    let mut doc = Document::new();
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(0.0, 0.0, 60.0, 30.0))]));
    doc.with(Op::extrude(s, 0.0, 40.0, Mode::Add));
    let whole = 60.0 * 30.0 * 40.0;
    let slant = r#"{"type": "up_to_face", "face": {"point": [30, 0, 25], "normal": [2, 0, 1]}}"#;
    let h = feature(&mut doc, &format!(r#"{{"type": "hole", {LEFT}, "points": [[15, 25]], "diameter": 8, "style": "counterbore", "cbore_diameter": 14, "cbore_depth": 6, "end": {slant}}}"#));
    let o = ok(&mut doc);
    near(vol(&o), whole - PI * (49.0 * 6.0 + 16.0 * 24.0), "up to a slant");
    let said = &o.holes[0].text;
    assert!(said.starts_with("⌀8 30 deep on its axis, counterbore ⌀14 6 deep, ending on "), "{said}");
    assert!(names(&o, h).contains(&format!("f{}:floor.0", h.0)));
    // Its thread, all the way, is as deep as its axis.
    doc.edit(h, op(&format!(r#"{{"type": "hole", {LEFT}, "points": [[15, 25]], "size": "M10", "tapped": true, "end": {slant}}}"#))).unwrap();
    assert_eq!(ok(&mut doc).holes[0].thread.as_ref().unwrap().depth, Some(30.0));
    // The rim meets the slant 28 in, so a counterbore 28 deep leaves nothing.
    doc.edit(h, op(&format!(r#"{{"type": "hole", {LEFT}, "points": [[15, 25]], "diameter": 8, "style": "counterbore", "cbore_diameter": 14, "cbore_depth": 28.5, "end": {slant}}}"#))).unwrap();
    assert!(failure(&mut doc).contains("counterbore goes 28.5"), "{}", failure(&mut doc));
    // At 27.5 its hole would be there, but the slant cuts the counterbore's own floor, 26.5 in at its rim.
    doc.edit(h, op(&format!(r#"{{"type": "hole", {LEFT}, "points": [[15, 25]], "diameter": 8, "style": "counterbore", "cbore_diameter": 14, "cbore_depth": 27.5, "end": {slant}}}"#))).unwrap();
    assert!(failure(&mut doc).contains("cuts across the hole's top"), "{}", failure(&mut doc));
}

#[test]
fn a_hole_goes_up_to_a_part() {
    // A plate, and a bar lying above it along y, 10 across its radius. A hole up through the plate to the bar stops on the bar.
    let mut doc = Document::new();
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(-30.0, -20.0, 60.0, 40.0))]));
    let plate = doc.with(Op::extrude(s, 0.0, 10.0, Mode::NewBody));
    let bar = Placement::new([0.0.into(), (-20.0).into(), 25.0.into()], [0.0.into(), 1.0.into(), 0.0.into()], [1.0.into(), 0.0.into(), 0.0.into()]);
    let bar = doc.with(Op::solid(Primitive::Cylinder { radius: 10.0.into(), height: 40.0.into() }, bar, Mode::NewBody));
    let bar_volume = PI * 100.0 * 40.0;
    let text = |part: FeatureId, more: &str| format!(r#"{{"type": "hole", "plane": "top", "opposite": true, "points": [[3, 0]], "diameter": 6, "end": {{"type": "up_to_part", "part": "f{}"}}{more}}}"#, part.0);
    let h = feature(&mut doc, &text(bar, ""));
    let o = ok(&mut doc);
    near(vol(&o), 24000.0 + bar_volume - PI * 90.0, "up to a bar");
    assert_eq!(o.holes[0].text, "⌀6 through");
    let bodies: Vec<f64> = o.bodies.iter().map(|b| mass_properties(&b.body).volume).collect();
    assert!(bodies.iter().any(|v| (v - bar_volume).abs() < 1e-7 * bar_volume), "the bar's left as it was: {bodies:?}");
    // It sits in a groove now filled, the bar being 2 into the plate: the end's round. Slices across the hole say how much goes.
    let sunk = |doc: &mut Document, z: f64| {
        let at = Placement::new([0.0.into(), (-20.0).into(), z.into()], [0.0.into(), 1.0.into(), 0.0.into()], [1.0.into(), 0.0.into(), 0.0.into()]);
        doc.edit(bar, Op::solid(Primitive::Cylinder { radius: 10.0.into(), height: 40.0.into() }, at, Mode::NewBody)).unwrap();
    };
    sunk(&mut doc, 16.0);
    let o = ok(&mut doc);
    let n = 20000;
    let gone: f64 = (0..n)
        .map(|k| {
            let u = -1.0 + (k as f64 + 0.5) * 2.0 / n as f64;
            let x = 3.0 + 3.0 * u;
            2.0 * 3.0 * (1.0 - u * u).sqrt() * (16.0 - (100.0 - x * x).sqrt()).min(10.0) * 6.0 / n as f64
        })
        .sum();
    let left = 24000.0 + bar_volume - gone;
    assert!((vol(&o) - left).abs() < 1e-5 * gone, "{} against {left}", vol(&o));
    let axis = 16.0 - 91f64.sqrt();
    assert!(o.holes[0].text.starts_with(&format!("⌀6 {} deep on its axis, ending on the face f{}:", (axis * 1e6).round() / 1e6, bar.0)), "{}", o.holes[0].text);
    // The other way there's no bar; up to itself is refused; and a part that's gone is named.
    doc.edit(h, op(&text(bar, "").replace(r#""opposite": true"#, r#""opposite": false"#))).unwrap();
    assert!(!failure(&mut doc).is_empty());
    doc.edit(h, op(&text(plate, ""))).unwrap();
    let said = failure(&mut doc);
    assert!(said.contains(&format!("part f{}", plate.0)), "{said}");
}

#[test]
fn a_hole_that_would_run_into_the_part_it_goes_up_to_is_refused() {
    // The other part has a V groove facing the hole, whose valley is within the hole: either slope, carried on past the
    // valley, is inside the part. A hole beside the valley only meets one slope, and ends on it.
    let mut doc = Document::new();
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(-30.0, -20.0, 60.0, 40.0))]));
    doc.with(Op::extrude(s, 0.0, 10.0, Mode::NewBody));
    let outline = [(-30.0, 12.0), (0.0, 27.0), (30.0, 12.0), (30.0, 40.0), (-30.0, 40.0)].iter().map(|(x, y): &(f64, f64)| [(*x).into(), (*y).into()]).collect();
    let side = Placement::new([0.0.into(), 20.0.into(), 0.0.into()], [0.0.into(), (-1.0).into(), 0.0.into()], [1.0.into(), 0.0.into(), 0.0.into()]);
    let s = doc.with(Op::sketch(side, vec![Region::new(Shape::polygon(outline))]));
    let v = doc.with(Op::extrude(s, 0.0, 40.0, Mode::NewBody));
    let text = |x: f64| format!(r#"{{"type": "hole", "plane": "top", "opposite": true, "points": [[{x}, 0]], "diameter": 6, "end": {{"type": "up_to_part", "part": "f{}"}}}}"#, v.0);
    let before = vol(&ok(&mut doc));
    let h = feature(&mut doc, &text(1.0));
    let said = failure(&mut doc);
    assert!(said.contains(&format!("would run into part f{}", v.0)), "{said}");
    doc.edit(h, op(&text(12.0))).unwrap();
    near(vol(&ok(&mut doc)), before - PI * 90.0, "beside the valley, through the plate alone");
}

#[test]
fn a_hole_goes_from_a_tubes_outside_to_its_bore() {
    // A tube 20 and 12 in radius, standing. A hole at a height, up to the bore's face, goes through one wall.
    let mut doc = Document::new();
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::circle(0.0, 0.0, 20.0)).hole(Shape::circle(0.0, 0.0, 12.0))]));
    let e = doc.with(Op::extrude(s, 0.0, 50.0, Mode::Add));
    let whole = vol(&ok(&mut doc));
    let o = ok(&mut doc);
    let round = |r: f64| {
        let b = &o.bodies[0].body;
        FaceRef::from_tag(b.faces.iter().find(|f| matches!(f.surface, Surface::Cylinder { radius, .. } if (radius - r).abs() < 1e-9)).unwrap().tag).name()
    };
    let (outer, bore) = (round(20.0), round(12.0));
    assert!(outer.starts_with(&format!("f{}:", e.0)));
    // What a hole r across takes between two cylinders, in slices across it.
    let wall = |r: f64, a: f64, b: f64| -> f64 {
        let n = 200000;
        (0..n)
            .map(|k| {
                let u = -1.0 + (k as f64 + 0.5) * 2.0 / n as f64;
                let y = r * u;
                2.0 * r * (1.0 - u * u).sqrt() * ((b * b - y * y).sqrt() - (a * a - y * y).sqrt()) * 2.0 * r / n as f64
            })
            .sum()
    };
    for (face, end) in [(&outer, format!(r#"{{"type": "up_to_face", "face": "{bore}"}}"#)), (&bore, format!(r#"{{"type": "up_to_face", "face": "{outer}"}}"#)), (&outer, r#""up_to_next""#.to_string())] {
        for degrees in [0.0, 37.0, 200.0] {
            let h = feature(&mut doc, &format!(r#"{{"type": "hole", "face": "{face}", "points": [[30, {degrees}]], "diameter": 6, "end": {end}}}"#));
            let o = ok(&mut doc);
            let gone = wall(3.0, 12.0, 20.0);
            assert!((whole - vol(&o) - gone).abs() < 1e-5 * gone, "{face} to {end} at {degrees}: {} against {gone}", whole - vol(&o));
            assert_eq!(o.holes[0].text, "⌀6 through");
            let a = (degrees as f64).to_radians();
            let (r, way) = if face == &outer { (20.0, -1.0) } else { (12.0, 1.0) };
            let out = v3(a.cos(), a.sin(), 0.0);
            assert!((o.holes[0].start - (out * r + v3(0.0, 0.0, 30.0))).norm() < 1e-9 && (o.holes[0].direction - out * way).norm() < 1e-12, "{:?}", o.holes[0]);
            doc.delete(h).unwrap();
        }
    }
}

#[test]
fn holes_on_a_cylinders_face_follow_it() {
    // A shaft whose radius and length are parameters, and a flat-bottomed hole 5 deep into its side.
    let mut doc = Document::new();
    doc.set_parameter("r", 15.0).unwrap();
    doc.set_parameter("long", 60.0).unwrap();
    let at = Placement::new([5.0.into(), 0.0.into(), 0.0.into()], [0.0.into(), 0.0.into(), 1.0.into()], [1.0.into(), 0.0.into(), 0.0.into()]);
    doc.with(Op::solid(Primitive::Cylinder { radius: "r".into(), height: "long".into() }, at, Mode::NewBody));
    let o = ok(&mut doc);
    let b = &o.bodies[0].body;
    let side = b.faces.iter().position(|f| matches!(f.surface, Surface::Cylinder { .. })).unwrap();
    let key = face_keys(b)[side].clone();
    let h = feature(&mut doc, &format!(r#"{{"type": "hole", "face": "{}", "points": [["long / 3", 90], [40, "-45 - 45"]], "diameter": 8, "depth": 5, "tip_angle": 180}}"#, key.text()));
    for (r, long) in [(15.0, 60.0), (22.0, 90.0)] {
        doc.set_parameter("r", r).unwrap();
        doc.set_parameter("long", long).unwrap();
        let o = ok(&mut doc);
        let n = 200000;
        let one: f64 = (0..n)
            .map(|k| {
                let u = -1.0 + (k as f64 + 0.5) * 2.0 / n as f64;
                2.0 * 4.0 * (1.0 - u * u).sqrt() * ((r * r - 16.0 * u * u).sqrt() - (r - 5.0)) * 8.0 / n as f64
            })
            .sum();
        let gone = PI * r * r * long - vol(&o);
        assert!((gone - 2.0 * one).abs() < 1e-5 * one, "{gone} against {}", 2.0 * one);
        assert!((o.holes[0].start - v3(5.0, r, long / 3.0)).norm() < 1e-9, "{:?}", o.holes[0]);
        assert!((o.holes[1].start - v3(5.0, -r, 40.0)).norm() < 1e-9, "{:?}", o.holes[1]);
        assert_eq!(o.holes[1].text, "⌀8 5 deep, flat bottom");
        assert!(names(&o, h).contains(&format!("f{}:floor.1", h.0)));
    }
    // A place picked on it, as the hole takes it, even now that the hole's in it.
    let o = ok(&mut doc);
    let [along, degrees] = on_cylinder(&o.bodies[0].body, &key, v3(5.0 + 22.0 * 30f64.to_radians().cos(), 11.0, 12.5)).unwrap();
    near(along, 12.5, "along");
    near(degrees, 30.0, "round");
    assert!(on_cylinder(&o.bodies[0].body, &key, v3(5.0, 0.0, 3.0)).is_err());
    let flat = FaceKey::parse(&format!("f{}:floor.0", h.0)).unwrap();
    assert!(on_cylinder(&o.bodies[0].body, &flat, v3(1.0, 0.0, 3.0)).unwrap_err().to_string().contains("isn't a cylinder's"));
    // Off its end, once it's shorter.
    doc.set_parameter("long", 30.0).unwrap();
    let said = failure(&mut doc);
    assert!(said.contains("hole 1") && said.contains("off the end of the face") && said.contains("from 0 to 30"), "{said}");
    doc.set_parameter("long", 60.0).unwrap();
    doc.edit(h, op(&format!(r#"{{"type": "hole", "face": "{}", "points": [], "diameter": 8, "depth": 5}}"#, key.text()))).unwrap();
    assert!(failure(&mut doc).contains("need points"));
    doc.edit(h, op(&format!(r#"{{"type": "hole", "face": "{}", "points": [[1, 2]], "diameter": 8, "depth": 5, "from_sketch": true}}"#, key.text()))).unwrap();
    assert!(failure(&mut doc).contains("from_sketch is for"));
}

#[test]
fn a_hole_is_made_again_when_what_it_goes_up_to_changes() {
    // The hole's scope is the plate, and it ends on a wall of another part that isn't in it.
    let mut doc = Document::new();
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(0.0, 0.0, 40.0, 40.0))]));
    let plate = doc.with(Op::extrude(s, 0.0, 30.0, Mode::NewBody));
    let block = |z: f64| Op::solid(Primitive::Box { dx: 40.0.into(), dy: 40.0.into(), dz: 10.0.into() }, Placement::xy(z), Mode::NewBody);
    let stop = doc.with(block(12.0));
    let h = feature(&mut doc, &format!(r#"{{"type": "hole", "plane": "top", "opposite": true, "points": [[20, 20]], "diameter": 6, "end": {{"type": "up_to_part", "part": "f{}"}}}}"#, stop.0));
    doc.set_scope(h, vec![BodyId::parse(&format!("f{}", plate.0)).unwrap()]).unwrap();
    for z in [12.0, 17.0] {
        doc.edit(stop, block(z)).unwrap();
        let o = ok(&mut doc);
        near(vol(&o), 48000.0 + 16000.0 - PI * 9.0 * z, "as deep as the block is high");
    }
    // What it goes up to can't go while it's there to need it.
    assert!(doc.feature(h).unwrap().op.references().contains(&stop));
}

#[test]
fn a_hole_is_made_again_when_the_round_face_its_on_moves() {
    // The cylinder is one part and the hole's scope is another beside it, so only the cylinder says where the hole goes.
    let mut doc = Document::new();
    let rod = |y: f64| Op::solid(Primitive::Cylinder { radius: 5.0.into(), height: 40.0.into() }, Placement::new([0.0.into(), y.into(), 0.0.into()], [0.0.into(), 0.0.into(), 1.0.into()], [1.0.into(), 0.0.into(), 0.0.into()]), Mode::NewBody);
    let a = doc.with(rod(0.0));
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(-30.0, -20.0, 20.0, 40.0))]));
    let block = doc.with(Op::extrude(s, 0.0, 40.0, Mode::NewBody));
    let o = ok(&mut doc);
    let b = &o.bodies.iter().find(|b| b.id.feature == a).unwrap().body;
    let side = b.faces.iter().position(|f| matches!(f.surface, Surface::Cylinder { .. })).unwrap();
    let key = face_keys(b)[side].text();
    let h = feature(&mut doc, &format!(r#"{{"type": "hole", "face": "{key}", "points": [[15, 0]], "diameter": 4, "end": "through_all"}}"#));
    doc.set_scope(h, vec![BodyId::parse(&format!("f{}", block.0)).unwrap()]).unwrap();
    for y in [0.0, 7.0] {
        doc.edit(a, rod(y)).unwrap();
        let o = ok(&mut doc);
        assert!((o.holes[0].start.y - y).abs() < 1e-9, "{:?} with the rod at {y}", o.holes[0]);
    }
    assert!(doc.feature(h).unwrap().op.references().contains(&a));
}

#[test]
fn a_hole_is_made_again_when_a_parameter_in_its_end_changes() {
    let mut doc = Document::new();
    doc.set_parameter("deep", 6.0).unwrap();
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(0.0, 0.0, 40.0, 40.0))]));
    doc.with(Op::extrude(s, 0.0, 30.0, Mode::NewBody));
    feature(&mut doc, r#"{"type": "hole", "plane": "top", "opposite": true, "points": [[20, 20]], "diameter": 6, "end": {"type": "up_to_vertex", "vertex": {"point": [1, 2, "deep"]}}}"#);
    for deep in [6.0, 11.0] {
        doc.set_parameter("deep", deep).unwrap();
        near(vol(&ok(&mut doc)), 48000.0 - PI * 9.0 * deep, "as deep as the parameter says");
    }
}

#[test]
fn a_hole_goes_up_to_a_plane_feature_and_follows_it() {
    let mut doc = Document::new();
    doc.set_parameter("h", 6.0).unwrap();
    let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::rect(0.0, 0.0, 40.0, 40.0))]));
    doc.with(Op::extrude(s, 0.0, 30.0, Mode::NewBody));
    let plane = feature(&mut doc, r#"{"type": "plane", "plane_type": "offset", "plane": "top", "distance": "h"}"#);
    let hole = feature(&mut doc, &format!(r#"{{"type": "hole", "plane": "top", "opposite": true, "points": [[20, 20]], "diameter": 6, "end": {{"type": "up_to_face", "face": {}}}}}"#, plane.0));
    for h in [6.0, 11.0] {
        doc.set_parameter("h", h).unwrap();
        near(vol(&ok(&mut doc)), 48000.0 - PI * 9.0 * h, "as deep as the plane is high");
    }
    assert!(doc.feature(hole).unwrap().op.references().contains(&plane));
}

#[test]
fn the_new_holes_save_and_load() {
    let (mut doc, at, _) = block_with_points(&[(20.0, 20.0)]);
    for text in [
        format!(r#"{{"type": "hole", "sketch": {}, "style": "spot_face", "size": "1/4-20 UNC", "cbore_diameter": 16, "end": {{"type": "up_to_vertex", "vertex": {{"point": [1, 2, "3 + 1"]}}}}}}"#, at.0),
        r#"{"type": "hole", "face": "f2:side.1", "points": [[1, "2 * 3"]], "style": "counterdrill", "diameter": 5, "cbore_diameter": 10, "cbore_depth": 2, "csink_angle": 100, "end": {"type": "up_to_face", "face": "f2:start"}}"#.to_string(),
        r#"{"type": "hole", "plane": "top", "points": [[1, 2]], "style": "simple", "size": "1/8 NPT", "tapped": true, "end": {"type": "up_to_part", "part": "f2"}}"#.to_string(),
        r#"{"type": "hole", "plane": "top", "points": [[1, 2]], "style": "simple", "diameter": 3, "end": {"type": "up_to_face", "face": "front"}}"#.to_string(),
    ] {
        let h = feature(&mut doc, &text);
        let back = Document::from_json(&doc.to_json()).unwrap();
        assert_eq!(back.feature(h).unwrap().op, op(&text), "{text}");
        assert!(matches!(&back.feature(h).unwrap().op, Op::Hole { .. }));
        doc.delete(h).unwrap();
    }
    for (text, why) in [
        (r#"{"type": "hole", "plane": "top", "face": "f2:side.1", "points": [[1, 2]], "diameter": 3, "depth": 2}"#, "and one of them"),
        (r#"{"type": "hole", "plane": "top", "points": [[1, 2]], "diameter": 3, "depth": 2, "end": {"type": "up_to_face", "face": "front"}}"#, "depth"),
        (r#"{"type": "hole", "plane": "top", "points": [[1, 2]], "diameter": 3, "end": "up_to_face"}"#, "face"),
        (r#"{"type": "hole", "plane": "top", "points": [[1, 2]], "diameter": 3, "end": "up"}"#, "expected blind"),
    ] {
        let e = read_op(&json::parse(text).unwrap(), &[]).unwrap_err().to_string();
        assert!(e.contains(why), "{text}: {e}");
    }
}

#[test]
fn a_countersink_into_a_round_face_is_its_cone() {
    // Into a shaft's side, from outside, where the face falls away from the countersink's rim, but for the two places along
    // the shaft where they touch: what goes is the cone up to the face, and the hole under it. Slices across the shaft's axis
    // at each distance from the hole's axis say how much. And from a bore outward, where the face stands proud of the rim.
    let slices = |radius: f64, inside: bool, r: f64, wide: f64, half: f64, deep: f64| -> f64 {
        // At (x, y) from the axis, x along the shaft: from the face, to the cone's or the hole's bottom.
        let n = 1200;
        let mut sum = 0.0;
        for i in 0..n {
            for j in 0..n {
                let (x, y) = (wide * (i as f64 + 0.5) / n as f64, wide * (j as f64 + 0.5) / n as f64);
                let rho = x.hypot(y);
                if rho >= wide {
                    continue;
                }
                let face = (radius - (radius * radius - y * y).sqrt()) * if inside { -1.0 } else { 1.0 };
                let bottom = if rho < r { deep } else { (wide - rho) / half.tan() };
                sum += (bottom - face).max(0.0);
            }
        }
        4.0 * sum * (wide / n as f64).powi(2)
    };
    for (angle, wide) in [(90.0, 12.0), (82.0, 9.0), (120.0, 14.0)] {
        let half = f64::to_radians(angle / 2.0);
        let mut doc = Document::new();
        let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::circle(0.0, 0.0, 15.0))]));
        let e = doc.with(Op::extrude(s, 0.0, 60.0, Mode::Add));
        let whole = vol(&ok(&mut doc));
        let h = feature(&mut doc, &format!(r#"{{"type": "hole", "face": "f{}:side.0", "points": [[30, 50]], "diameter": 6, "style": "countersink", "csink_diameter": {wide}, "csink_angle": {angle}, "depth": 10, "tip_angle": 180}}"#, e.0));
        let o = ok(&mut doc);
        let want = slices(15.0, false, 3.0, wide / 2.0, half, 10.0);
        assert!((whole - vol(&o) - want).abs() < 2e-3 * want, "shaft, {angle}: {} against {want}", whole - vol(&o));
        assert!(names(&o, h).contains(&format!("f{}:csink.0", h.0)));
        // A sleeve round the shaft, 3 clear of it, is over the hole and well behind it, and changes nothing.
        doc.delete(h).unwrap();
        let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::circle(0.0, 0.0, 25.0)).hole(Shape::circle(0.0, 0.0, 18.0))]));
        doc.with(Op::extrude(s, 0.0, 60.0, Mode::NewBody));
        let sleeved = vol(&ok(&mut doc));
        feature(&mut doc, &format!(r#"{{"type": "hole", "face": "f{}:side.0", "points": [[30, 50]], "diameter": 6, "style": "countersink", "csink_diameter": {wide}, "csink_angle": {angle}, "depth": 10, "tip_angle": 180}}"#, e.0));
        let gone = sleeved - vol(&ok(&mut doc));
        assert!((gone - want).abs() < 2e-3 * want, "shaft in a sleeve, {angle}: {gone} against {want}");
        // The same from a bore of 15 in a sleeve.
        let mut doc = Document::new();
        let s = doc.with(Op::sketch(Placement::xy(0.0), vec![Region::new(Shape::circle(0.0, 0.0, 40.0)).hole(Shape::circle(0.0, 0.0, 15.0))]));
        doc.with(Op::extrude(s, 0.0, 60.0, Mode::Add));
        let o = ok(&mut doc);
        let whole = vol(&o);
        let b = &o.bodies[0].body;
        let bore = b.faces.iter().position(|f| matches!(f.surface, Surface::Cylinder { radius, .. } if (radius - 15.0).abs() < 1e-9)).unwrap();
        feature(&mut doc, &format!(r#"{{"type": "hole", "face": "{}", "points": [[30, 50]], "diameter": 6, "style": "countersink", "csink_diameter": {wide}, "csink_angle": {angle}, "depth": 10, "tip_angle": 180}}"#, face_keys(b)[bore].text()));
        let o = ok(&mut doc);
        let want = slices(15.0, true, 3.0, wide / 2.0, half, 10.0);
        assert!((whole - vol(&o) - want).abs() < 2e-3 * want, "bore, {angle}: {} against {want}", whole - vol(&o));
    }
}
