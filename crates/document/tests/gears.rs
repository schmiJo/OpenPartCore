//! Gears: how they're read and written, their names, how two go in mesh, and how they're listed.

use coreshape::*;
use coreshape_document::json::parse;
use coreshape_document::*;

fn read(text: &str) -> std::result::Result<Op, String> {
    read_op(&parse(text).unwrap(), &[]).map_err(|e| e.to_string())
}

#[test]
fn a_gear_reads_back_as_it_was_written() {
    for text in [
        r#"{"type":"gear","module":1,"teeth":24,"width":8}"#,
        r#"{"type":"gear","plane":"f1:end","center":["a / 2",3],"module":"m","teeth":"z","width":"b","pressure_angle":25,"profile_shift":0.3,"backlash":"j","helix_angle":15,"hand":"left","addendum":0.9,"dedendum":1.2,"root_fillet":0.2,"bore":5,"phase":"180 / z","opposite":true,"mode":"new_body"}"#,
        r#"{"type":"gear","plane":4,"module":1,"teeth":48,"width":8,"internal":true,"rim":3}"#,
        r#"{"type":"gear","module":1,"teeth":48,"width":8,"internal":true,"outer_diameter":"d"}"#,
    ] {
        let op = read(text).unwrap();
        assert_eq!(read(&op_value(&op).to_text()).unwrap(), op, "{text}");
    }
}

#[test]
fn a_gear_written_wrong_is_refused_with_why() {
    for (more, why) in [
        (r#""wibble":1"#, "wibble"),
        (r#""internal":true"#, "takes one of \"outer_diameter\" and \"rim\""),
        (r#""internal":true,"rim":2,"outer_diameter":60"#, "takes one of"),
        (r#""rim":2"#, "\"internal\": true"),
        (r#""internal":true,"rim":2,"bore":5"#, "open inside its teeth"),
        (r#""hand":"up""#, "right or left"),
        (r#""mode":"surface""#, "a gear is a solid"),
        (r#""internal":1"#, "true or false"),
    ] {
        let said = read(&format!(r#"{{"type":"gear","module":1,"teeth":48,"width":8,{more}}}"#)).unwrap_err();
        assert!(said.contains(why), "{more}: {said}");
    }
    assert!(read(r#"{"type":"gear","module":1,"width":8}"#).unwrap_err().contains("teeth"));
}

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
    match &o.steps[o.failed.unwrap_or_else(|| panic!("it should have failed: {:?}", o.steps))].state {
        StepState::Failed(why) => why.clone(),
        other => panic!("{other:?}"),
    }
}

fn add(doc: &mut Document, text: &str) -> FeatureId {
    doc.add(read(text).unwrap_or_else(|e| panic!("{text}: {e}"))).unwrap()
}

/// Every pair of bodies, and none of them in another.
fn clear(o: &Outcome) {
    for (i, a) in o.bodies.iter().enumerate() {
        for b in &o.bodies[i + 1..] {
            let both = boolean::intersect(&a.body, &b.body).unwrap();
            assert!(both.faces.is_empty(), "{:?} and {:?} share {}", a.id, b.id, mass_properties(&both).volume);
        }
    }
}

fn near(a: Vec3, b: Vec3) {
    assert!(a.dist(b) < 1e-9, "{a:?} isn't {b:?}");
}

/// The middle of what a key picks: the mean of its faces' corners.
fn middle(o: &Outcome, key: &str) -> Vec3 {
    let body = o.body.as_ref().unwrap();
    let faces = find_faces(body, &FaceKey::parse(key).unwrap());
    assert!(!faces.is_empty(), "{key} is there");
    let ends: Vec<Vec3> = faces.iter().flat_map(|f| body.faces[*f].loops.iter().flatten()).flat_map(|c| [body.edges[c.edge].v0, body.edges[c.edge].v1]).map(|v| body.vertices[v]).collect();
    ends.iter().fold(Vec3::ZERO, |s, p| s + *p) * (1.0 / ends.len() as f64)
}

fn degrees(p: Vec3) -> f64 {
    p.y.atan2(p.x).to_degrees().rem_euclid(360.0)
}

#[test]
fn a_gears_faces_keep_their_names_when_its_teeth_change() {
    let mut doc = Document::new();
    doc.set_parameter("z", 20.0).unwrap();
    add(&mut doc, r#"{"type":"gear","module":1,"teeth":"z","width":5,"bore":4,"phase":10}"#);
    add(&mut doc, r#"{"type":"gear","module":1,"teeth":"z * 2","width":5,"center":[100,0],"internal":true,"rim":3,"mode":"new_body"}"#);
    // Something that takes its faces by name.
    add(&mut doc, r#"{"type":"hole","plane":"f1:end","points":[[5,0]],"diameter":1,"depth":2}"#);
    let every = |o: &Outcome| -> Vec<String> { face_keys(o.body.as_ref().unwrap()).iter().map(FaceKey::text).collect() };
    for z in [20.0, 31.0] {
        doc.set_parameter("z", z).unwrap();
        let o = ok(&mut doc);
        let all = every(&o);
        for name in ["f1:start", "f1:end", "f1:bore", "f1:tip@f1.1", "f1:left.3", "f1:right_foot.20", "f1:root.20", "f2:rim", "f2:tip@f2.40", "f2:left.40", "f2:root.1", "f3:bore.0"] {
            assert!(all.iter().any(|k| k == name), "{name} at {z} teeth in {all:?}");
        }
        assert!(!all.iter().any(|k| k.contains("side")), "{all:?}");
        for key in &all {
            assert_eq!(FaceKey::parse(key).unwrap().text(), *key);
        }
        let step = 360.0 / z;
        // Tooth 3 is two steps on from the phase, its left side further round than its right, and gap 3 past it.
        let at = |key: &str| degrees(middle(&o, key)) - 10.0 - 2.0 * step;
        assert!(at("f1:tip@f1.3").abs() < 1e-6 && (at("f1:root.3") - 0.5 * step).abs() < 1e-6);
        assert!(at("f1:left.3") > 0.0 && at("f1:right.3") < 0.0 && (at("f1:left.3") + at("f1:right.3")).abs() < 1e-6);
        assert!(at("f1:left_foot.3") > at("f1:left.3") && at("f1:left_foot.3") < 0.5 * step);
        // A ring's gap 3 is there, tooth 3 before it, and its left side, seen with its tip up, is the one gone past first.
        let at = |key: &str| degrees(middle(&o, key) - v3(100.0, 0.0, 0.0)) - step;
        assert!(at("f2:root.3").abs() < 1e-6 && (at("f2:tip@f2.3") + 0.25 * step).abs() < 1e-6);
        assert!(at("f2:left.3") < at("f2:tip@f2.3") && at("f2:right.3") > at("f2:tip@f2.3") && at("f2:right.3") < 0.0);
    }
    for bad in ["f1:left.0", "f1:left.501", "f1:rim.1", "f1:root"] {
        assert!(FaceKey::parse(bad).is_err(), "{bad}");
    }
    assert_eq!(FaceKey::parse("f1:tip.3").unwrap().face, FeatureId(1).hole_face(3, HoleFace::Tip));
}

#[test]
fn a_pair_put_in_mesh_by_the_phase_rule_stays_clear_as_it_turns() {
    let mut doc = Document::new();
    for (name, value) in [("m", 1.5), ("z1", 14.0), ("z2", 23.0), ("d", 35.0), ("p1", 0.0), ("lean", 0.0)] {
        doc.set_parameter(name, value).unwrap();
    }
    let far = "m * (z1 + z2) / 2 / cos(lean)";
    add(&mut doc, r#"{"type":"gear","module":"m","teeth":"z1","width":6,"backlash":0.02,"phase":"p1","helix_angle":"lean","mode":"new_body"}"#);
    add(&mut doc, &format!(r#"{{"type":"gear","module":"m","teeth":"z2","width":6,"backlash":0.02,"center":["{far} * cos(d)","{far} * sin(d)"],"phase":"d + 180 + ((d - p1) * z1 - 180) / z2","helix_angle":"lean","hand":"left","mode":"new_body"}}"#));
    for (lean, turn) in [(0.0, 0.0), (0.0, 0.3), (0.0, 0.7), (25.0, 0.4)] {
        doc.set_parameter("lean", lean).unwrap();
        doc.set_parameter("p1", turn * 360.0 / 14.0).unwrap();
        let o = ok(&mut doc);
        assert_eq!(o.bodies.len(), 2);
        clear(&o);
        // Half a tooth out, they run into each other.
        if turn == 0.3 {
            let off = Frame::rotation(Vec3::ZERO, v3(0.0, 0.0, 1.0), std::f64::consts::PI / 14.0);
            assert!(mass_properties(&boolean::intersect(&o.bodies[0].body.transformed(&off), &o.bodies[1].body).unwrap()).volume > 1.0);
        }
    }
}

#[test]
fn a_planetary_set_goes_together() {
    let mut doc = Document::new();
    doc.set_parameter("ps", 7.0).unwrap();
    let planet = |d: f64| format!("{d} + 180 + (({d} - ps) * 12 - 180) / 18");
    add(&mut doc, r#"{"type":"gear","module":1,"teeth":12,"width":5,"backlash":0.02,"phase":"ps","mode":"new_body"}"#);
    for d in [0.0, 120.0, 240.0] {
        add(&mut doc, &format!(r#"{{"type":"gear","module":1,"teeth":18,"width":5,"backlash":0.02,"center":["15 * cos({d})","15 * sin({d})"],"phase":"{}","mode":"new_body"}}"#, planet(d)));
    }
    add(&mut doc, &format!(r#"{{"type":"gear","module":1,"teeth":48,"width":5,"backlash":0.02,"internal":true,"rim":3,"phase":"0 - (0 - ({})) * 18 / 48","mode":"new_body"}}"#, planet(0.0)));
    for ps in [7.0, 16.0] {
        doc.set_parameter("ps", ps).unwrap();
        let o = ok(&mut doc);
        assert_eq!(o.bodies.len(), 5);
        clear(&o);
    }
}

#[test]
fn opposite_goes_the_other_way_with_its_teeth_where_they_were() {
    let gear = |more: &str| {
        let mut doc = Document::new();
        add(&mut doc, &format!(r#"{{"type":"gear","module":1,"teeth":15,"width":5,"phase":20,"helix_angle":10,{more}"mode":"new_body"}}"#));
        ok(&mut doc)
    };
    for ring in ["", r#""internal":true,"rim":2,"#] {
        let ring = if ring.is_empty() { ring.to_string() } else { ring.replace("rim\":2", "rim\":2,\"addendum\":0.4") };
        let (up, down) = (gear(&ring), gear(&format!("{ring}\"opposite\":true,")));
        let volume = |o: &Outcome| mass_properties(&o.bodies[0].body).volume;
        assert!((volume(&up) - volume(&down)).abs() < 1e-7 * volume(&up));
        assert_eq!((down.gears[0].axis, down.gears[0].hand()), (v3(0.0, 0.0, -1.0), Hand::Right));
        near(up.gears[0].tooth, down.gears[0].tooth);
        // On the plane the two are one and the same, names and all.
        let on = |o: &Outcome| -> Vec<(String, Vec3)> {
            let b = &o.bodies[0].body;
            b.faces.iter().filter(|f| f.tag.slot > 1).flat_map(|f| f.loops[0].iter().map(|c| (FaceKey { copies: f.origin.copies.clone(), ..FaceKey::plain(FaceRef::from_tag(f.tag)) }.text(), b.vertices[b.edges[c.edge].v0]))).filter(|(_, p)| p.z.abs() < 1e-12).collect()
        };
        let (a, b) = (on(&up), on(&down));
        for (name, p) in &a {
            assert!(b.iter().any(|(n, q)| n == name && p.dist(*q) < 1e-9), "{name} at {p:?}");
        }
        // The same hand, so but for where its rim is halved each is the other turned half a turn about a line in the plane: seen from its own start alike.
        let ends = |o: &Outcome, s: f64| o.bodies[0].body.vertices.iter().filter(|p| (p.z - 5.0 * s).abs() < 1e-9).map(|p| (p.y.atan2(p.x), p.x.hypot(p.y))).filter(|(_, r)| up.gears[0].sizes.outer_diameter.is_none_or(|d| (d - 2.0 * r).abs() > 1e-6)).collect::<Vec<_>>();
        let phase = 20f64.to_radians();
        for (angle, r) in ends(&up, 1.0) {
            assert!(ends(&down, -1.0).iter().any(|(b, q)| (q - r).abs() < 1e-9 && ((b - phase) + (angle - phase)).sin().abs() < 1e-9));
        }
    }
}

#[test]
fn gears_are_listed_where_they_are_with_their_copies() {
    let mut doc = Document::new();
    let g = add(&mut doc, r#"{"type":"gear","module":1,"teeth":18,"width":5,"center":[20,0],"bore":6,"helix_angle":20,"phase":30}"#);
    let o = ok(&mut doc);
    assert_eq!(o.gears.len(), 1);
    let made = o.gears[0].clone();
    assert_eq!((made.feature, made.hand(), made.internal(), made.phase), (g, Hand::Right, false, 30.0));
    near(made.center, v3(20.0, 0.0, 0.0));
    near(made.tooth, v3(30f64.to_radians().cos(), 0.5, 0.0));
    assert_eq!(o.gear_keys()[0].text(), "f1:tip");
    assert_eq!(find_faces(o.body.as_ref().unwrap(), &o.gear_keys()[0]).len(), 18);
    // A mirror's is the other hand, a pattern copies both, and a move takes all of them along.
    add(&mut doc, r#"{"type":"mirror","plane":"right"}"#);
    add(&mut doc, r#"{"type":"transform","motion":{"type":"translate","by":[0,0,7]}}"#);
    let o = ok(&mut doc);
    let keys: Vec<String> = o.gear_keys().iter().map(FaceKey::text).collect();
    assert_eq!(keys, ["f1:tip@f2.0", "f1:tip@f2.1"]);
    assert_eq!(o.gears[1].hand(), Hand::Left);
    near(o.gears[0].center, v3(20.0, 0.0, 7.0));
    near(o.gears[1].center, v3(-20.0, 0.0, 7.0));
    near(o.gears[1].tooth, v3(-30f64.to_radians().cos(), 0.5, 0.0));
    for (gear, key) in o.gears.iter().zip(&keys) {
        // Its first tooth is where it says, and its key picks its own tips.
        let tip = middle(&o, &if key.ends_with(".0") { "f1:tip@f1.1@f2.0".to_string() } else { "f1:tip@f1.1@f2.1".into() }) - gear.center;
        assert!(tip.x * gear.tooth.x > 0.0, "{tip:?}");
        assert_eq!(find_faces(o.body.as_ref().unwrap(), &FaceKey::parse(key).unwrap()).len(), 18);
    }
    // What's scaled isn't the gear it says any more.
    add(&mut doc, r#"{"type":"transform","motion":{"type":"scale","factor":2}}"#);
    assert!(ok(&mut doc).gears.is_empty());
}

#[test]
fn a_gear_saves_loads_and_joins_or_cuts_what_is_there() {
    let mut doc = Document::new();
    add(&mut doc, r#"{"type":"solid","shape":"cylinder","radius":15,"height":4}"#);
    add(&mut doc, r#"{"type":"gear","plane":"f1:end","module":1,"teeth":12,"width":6}"#);
    let o = ok(&mut doc);
    assert_eq!(o.bodies.len(), 1);
    assert!(o.steps[1].notes.iter().any(|n| n.contains("undercut") && n.contains("profile_shift")), "{:?}", o.steps[1].notes);
    let whole = mass_properties(&o.bodies[0].body).volume;
    let mut back = Document::from_json(&doc.to_json()).unwrap();
    assert_eq!(back.to_json(), doc.to_json());
    assert_eq!(mass_properties(&ok(&mut back).bodies[0].body).volume, whole);
    // The same gear taken out of the disc leaves its shape there.
    let mut cut = Document::new();
    add(&mut cut, r#"{"type":"solid","shape":"cylinder","radius":15,"height":4}"#);
    add(&mut cut, r#"{"type":"gear","plane":"f1:start","opposite":true,"module":1,"teeth":12,"width":4,"mode":"remove"}"#);
    let left = mass_properties(&ok(&mut cut).bodies[0].body).volume;
    let disc = std::f64::consts::PI * 225.0 * 4.0;
    assert!(((disc - left) / 4.0 - (whole - disc) / 6.0).abs() < 1e-6, "{left} {whole}");
}

#[test]
fn a_gear_that_cant_be_is_refused_with_what_to_change() {
    for (fields, why) in [
        (r#""teeth":12.5"#, "whole number from 3 to 500"),
        (r#""teeth":2"#, "whole number from 3 to 500"),
        (r#""teeth":20,"bore":18"#, "smaller than its root circle"),
        (r#""teeth":20,"helix_angle":-5"#, "\"hand\": \"left\""),
        (r#""teeth":20,"helix_angle":50"#, "at most 45"),
        (r#""teeth":20,"root_fillet":2"#, "at most"),
        (r#""teeth":40,"internal":true,"outer_diameter":40"#, "\"outer_diameter\" has to be above"),
    ] {
        let mut doc = Document::new();
        add(&mut doc, &format!(r#"{{"type":"gear","module":1,"width":5,{fields}}}"#));
        let said = failure(&mut doc);
        assert!(said.contains(why), "{fields}: {said}");
    }
}

#[test]
fn a_long_helical_gears_faces_past_half_a_turn_have_names_of_their_own() {
    let mut doc = Document::new();
    add(&mut doc, r#"{"type":"gear","module":1,"teeth":8,"width":60,"helix_angle":40,"bore":3}"#);
    let o = ok(&mut doc);
    // 60 along at 40 degrees on a pitch circle of 10.44 is a turn and a half and a bit.
    let body = o.body.as_ref().unwrap();
    let one = |key: &str| find_faces(body, &FaceKey::parse(key).unwrap()).len();
    for key in ["f1:left.3@f1.0", "f1:left.3@f1.1", "f1:left.3@f1.3", "f1:tip@f1.3", "f1:tip@f1.11", "f1:tip@f1.27"] {
        assert_eq!(one(key), 1, "{key}");
    }
    assert_eq!((one("f1:left.3"), one("f1:tip"), o.gears.len()), (4, 32, 1));
    let keys: std::collections::HashSet<String> = face_keys(body).iter().map(FaceKey::text).collect();
    assert_eq!(keys.len(), body.faces.len() - 1, "all but the bore's two halves have a key each");
}

#[test]
fn a_gears_tips_are_picked_as_one_and_its_step_file_reads_back() {
    let mut doc = Document::new();
    add(&mut doc, r#"{"type":"gear","module":1,"teeth":16,"width":5,"helix_angle":12,"bore":4}"#);
    let o = ok(&mut doc);
    let body = &o.bodies[0].body;
    // All the tips are one place to pick, as they're on one cylinder.
    assert_eq!(find_one(body, &FaceKey::parse("f1:tip").unwrap()).unwrap().len(), 16);
    let text = o.step_text("gear").unwrap();
    let back = &import::step::read_step(&text, 9).unwrap()[0];
    let (a, b) = (mass_properties(body).volume, mass_properties(back).volume);
    assert!((a - b).abs() < 1e-9 * a, "{a} {b}");
}
