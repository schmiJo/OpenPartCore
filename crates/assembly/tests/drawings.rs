//! Drawings that follow the model: dimensions on named faces, edges and corners against sizes that are known, before and after
//! a parameter changes, what's said of a place that has nothing at it any more, threads, and both languages.

use coreshape::*;
use coreshape_assembly::*;
use coreshape_document::{json, read_op, BodyId, Document, Expr};
use coreshape_drawing::*;

/// A document with parameters and features, as a file has them.
fn document(params: &[(&str, f64)], features: &[&str]) -> Document {
    let mut doc = Document::new();
    for (name, value) in params {
        doc.set_parameter(name, *value).unwrap();
    }
    for f in features {
        doc.add(read_op(&json::parse(f).unwrap(), &[]).unwrap()).unwrap();
    }
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    doc
}

/// A block w by 50 by 60 with a bore of diameter d along y at its middle, 30 up, and its two top edges along x rounded by 2.
fn bearing() -> Document {
    document(
        &[("w", 80.0), ("d", 28.0)],
        &[
            r#"{"type":"solid","shape":"box","dx":"w","dy":50,"dz":60}"#,
            r#"{"type":"hole","plane":"f1:side.0","points":[["w/2",30]],"diameter":"d","end":"through_all"}"#,
            r#"{"type":"fillet","edges":{"any":[{"between":["f1:end","f1:side.0"]},{"between":["f1:end","f1:side.2"]}]},"radius":2}"#,
        ],
    )
}

/// A project of a document and a drawing of it, with these views and no automatic dimensions.
fn drawn(doc: Document, views: &[&str]) -> (Project, TabId) {
    let mut p = Project::from_document(doc);
    let studio = p.tabs[0].id;
    let tab = p.add_drawing("Drawing", DrawingSource::Part { studio, body: None }, sheet(views)).unwrap();
    (p, tab)
}

fn sheet(views: &[&str]) -> Drawing {
    let mut d = Drawing { sheet: "A1".into(), scale: Some(1.0), auto_dimensions: false, ..Drawing::default() };
    for v in views {
        d.add_view(read_view_kind(&json::parse(v).unwrap()).unwrap(), None);
    }
    d
}

fn dimension(p: &mut Project, tab: TabId, view: u32, text: &str) -> u32 {
    let v = json::parse(text).unwrap();
    let offset = v.get("offset").and_then(json::Value::as_f64).unwrap_or(10.0);
    p.drawing_mut(tab).unwrap().drawing.add_dimension(view, read_dim_kind(&v).unwrap(), offset, None).unwrap()
}

/// What a drawing with this one dimension says: its text, or why there's none.
fn says(p: &mut Project, tab: TabId, view: u32, text: &str) -> String {
    let id = dimension(p, tab, view, text);
    let page = p.drawing_page(tab).unwrap();
    p.drawing_mut(tab).unwrap().drawing.dimensions.clear();
    assert!(page.warnings.is_empty(), "{:?}", page.warnings);
    if let Some(note) = page.notes.iter().find(|n| n.starts_with(&format!("dimension {id}: "))) {
        return note.clone();
    }
    p.drawing_mut(tab).unwrap().drawing.dimensions.clear();
    let without = p.drawing_page(tab).unwrap();
    let mut left: Vec<String> = page.texts.iter().map(|t| t.text.clone()).collect();
    for t in &without.texts {
        let at = left.iter().position(|x| *x == t.text).unwrap();
        left.remove(at);
    }
    left.join(" ")
}

fn change(p: &mut Project, name: &str, value: f64) {
    let studio = p.tabs[0].id;
    p.studio_mut(studio).unwrap().set_parameter(name, Expr::number(value)).unwrap();
}

const FRONT: &str = r#"{"type":"front"}"#;
const TOP: &str = r#"{"type":"top"}"#;

#[test]
fn a_diameter_on_a_named_face_is_right_in_every_view_and_follows_the_part() {
    let views = [
        FRONT,
        TOP,
        r#"{"type":"right"}"#,
        r#"{"type":"section","point":[40,0,0],"normal":[1,0,0]}"#,
        r#"{"type":"section","point":[0,25,0],"normal":[0,-1,0]}"#,
        r#"{"type":"section","point":[45,0,0],"normal":[1,0,0]}"#,
        r#"{"type":"iso"}"#,
        r#"{"type":"auxiliary","of":1,"normal":[1,0,1]}"#,
        r#"{"type":"back"}"#,
    ];
    let (mut p, tab) = drawn(bearing(), &views);
    for d in [28.0, 20.5] {
        change(&mut p, "d", d);
        // All on one page, as it takes a while to draw: four diameters and two radii on each view.
        let mut wanted = [0, 0];
        for view in 1..=views.len() as u32 {
            for near in [r#"{"face":"f2:bore.0"}"#, r#"{"edge":{"between":["f1:side.0","f2:bore.0"]}}"#] {
                // The front rim is cut away by the section across the bore.
                if view == 5 && near.contains("edge") {
                    continue;
                }
                for offset in [10, -10] {
                    dimension(&mut p, tab, view, &format!(r#"{{"type":"diameter","near":{near},"offset":{offset}}}"#));
                }
                dimension(&mut p, tab, view, &format!(r#"{{"type":"radius","near":{near}}}"#));
                wanted = [wanted[0] + 2, wanted[1] + 1];
            }
        }
        let page = p.drawing_page(tab).unwrap();
        assert_eq!(page.said(), Vec::<String>::new());
        let count = |text: String| page.texts.iter().filter(|t| t.text == text).count();
        assert_eq!([count(format!("\u{D8}{}", format_length(d))), count(format!("R{}", format_length(d / 2.0)))], wanted);
        p.drawing_mut(tab).unwrap().drawing.dimensions.clear();
    }
    assert!(says(&mut p, tab, 5, r#"{"type":"diameter","near":{"edge":{"between":["f1:side.0","f2:bore.0"]}}}"#).contains("is cut away in this section"));
    // In the section along the bore it's drawn across it: arrows 20.5 apart, 10 past the end at y = 50, square to it.
    dimension(&mut p, tab, 4, r#"{"type":"diameter","near":{"face":"f2:bore.0"}}"#);
    let page = p.drawing_page(tab).unwrap();
    let view = page.views.iter().find(|v| v.id == 4).unwrap();
    let mut tips: Vec<Vec3> = page.fills.iter().map(|f| view.to_model(f[0]).unwrap()).filter(|q| (q.y - 60.0).abs() < 1e-9).collect();
    tips.sort_by(|a, b| a.z.total_cmp(&b.z));
    assert_eq!(tips.len(), 2, "{tips:?}");
    assert!((tips[0].z - 19.75).abs() < 1e-9 && (tips[1].z - 40.25).abs() < 1e-9, "{tips:?}");
}

#[test]
fn a_place_beside_a_bore_does_not_take_the_fillet_nearby() {
    let (mut p, tab) = drawn(bearing(), &[r#"{"type":"section","point":[40,0,0],"normal":[1,0,0]}"#, FRONT]);
    // At the bore's corner, 28 across, and beside it. The fillet's circle is the only one seen face on.
    for near in ["[40,0,44]", "[40,0.4,44.3]"] {
        let said = says(&mut p, tab, 1, &format!(r#"{{"type":"diameter","near":{near}}}"#));
        assert!(said.contains("no circle face on there") && said.contains("\u{2300}28, \"near\": {\"face\":\"f2:bore.0\"}") && !said.contains("\u{2300}4"), "{said}");
    }
    // On the fillet itself it's the fillet's.
    assert_eq!(says(&mut p, tab, 1, r#"{"type":"radius","near":[40,0,58]}"#), "R2");
    // A diameter right by a fillet's arc and nearly as near a hole is the hole's. It used to be the fillet's, and that's said.
    let plate = document(
        &[],
        &[
            r#"{"type":"solid","shape":"box","dx":40,"dy":40,"dz":10}"#,
            r#"{"type":"hole","plane":"f1:end","points":[[8,8]],"diameter":10,"end":"through_all"}"#,
            r#"{"type":"fillet","edges":{"between":["f1:side.0","f1:side.3"]},"radius":4}"#,
        ],
    );
    // On the diagonal, 1.7 from the arc's middle at (4, 4): 2.3 from the arc, and 2.36 from the hole's rim.
    let k = 0.5f64.sqrt();
    let at = 4.0 - 1.7 * k;
    assert!(((8.0 - at) / k - 5.0 - 2.357).abs() < 1e-3);
    let (mut q, sheet) = drawn(plate, &[TOP]);
    dimension(&mut q, sheet, 1, &format!(r#"{{"type":"diameter","near":[{at},{at},10]}}"#));
    let page = q.drawing_page(sheet).unwrap();
    assert!(page.texts.iter().any(|t| t.text == "\u{D8}10") && page.warnings.iter().any(|w| !w.unclear && w.text.contains("taken for \u{2300}10") && w.text.contains("not the \u{2300}8")), "{:?}", page.warnings);
    // On the bore's rim seen face on, it's the bore's.
    assert_eq!(says(&mut p, tab, 2, r#"{"type":"diameter","near":[54,0,30]}"#), "\u{D8}28");
    // Halfway between the two, for a radius, either could be meant, and what it shows is said not to be clear.
    let id = dimension(&mut p, tab, 1, r#"{"type":"radius","near":[40,0,51.2]}"#);
    let page = p.drawing_page(tab).unwrap();
    let unclear: Vec<&Warning> = page.warnings.iter().filter(|w| w.unclear).collect();
    assert!(unclear.len() == 1 && unclear[0].dimension == id && unclear[0].text.contains("R14") && unclear[0].text.contains("R2,"), "{:?}", page.warnings);
}

#[test]
fn an_old_place_that_fits_two_circles_shows_what_it_did_and_says_so() {
    let doc = document(&[], &[r#"{"type":"solid","shape":"box","dx":40,"dy":40,"dz":20}"#, r#"{"type":"hole","plane":"f1:end","points":[[20,20]],"size":"M6","style":"counterbore","end":"through_all"}"#]);
    let (mut p, tab) = drawn(doc, &[TOP]);
    let id = dimension(&mut p, tab, 1, r#"{"type":"diameter","near":[20,20,20]}"#);
    let page = p.drawing_page(tab).unwrap();
    assert!(page.notes.is_empty(), "{:?}", page.notes);
    let [w] = page.warnings.as_slice() else { panic!("{:?}", page.warnings) };
    assert!(w.dimension == id && w.unclear && w.text.contains("\u{2300}11, \"near\": {\"face\":\"f2:cbore.0\"}") && w.text.contains("\u{2300}6.6, \"near\": {\"face\":\"f2:bore.0\"}"), "{}", w.text);
    assert_eq!(page.texts.iter().filter(|t| t.text.starts_with('\u{D8}')).count(), 1);
}

#[test]
fn distances_angles_and_ordinates_name_faces_edges_and_corners() {
    let (mut p, tab) = drawn(bearing(), &[FRONT, TOP]);
    let left = r#"{"face":"f1:side.3"}"#;
    let right = r#"{"edge":{"between":["f1:side.0","f1:side.1"]}}"#;
    let bore = r#"{"face":"f2:bore.0"}"#;
    let corner = r#"{"faces":["f1:start","f1:side.0","f1:side.1"]}"#;
    for w in [80.0, 97.0] {
        change(&mut p, "w", w);
        let half = format_length(w / 2.0);
        for (a, b, want) in [(left, right, format_length(w)), (left, bore, half.clone()), (bore, right, half.clone()), (left, corner, format_length(w)), (r#"{"face":"f1:start"}"#, bore, "30".into())] {
            for offset in [10, -10] {
                assert_eq!(says(&mut p, tab, 1, &format!(r#"{{"type":"distance","a":{a},"b":{b},"offset":{offset}}}"#)), want, "{a} to {b}");
            }
        }
        // The bore is seen side on from above, and its axis is a line.
        assert_eq!(says(&mut p, tab, 2, &format!(r#"{{"type":"distance","a":{left},"b":{bore}}}"#)), half);
        assert_eq!(says(&mut p, tab, 1, &format!(r#"{{"type":"ordinate","origin":{left},"points":[{bore},{right}]}}"#)), format!("0 {half} {}", format_length(w)));
        assert_eq!(says(&mut p, tab, 1, &format!(r#"{{"type":"angle","a":{left},"b":{{"face":"f1:start"}}}}"#)), "90\u{B0}");
    }
    for (view, text, why) in [
        (1, format!(r#"{{"a":{left},"b":{{"face":"f1:start"}}}}"#), "aren't parallel"),
        (2, format!(r#"{{"a":{left},"b":{{"face":"f1:end"}}}}"#), "doesn't see the face f1:end edge on"),
        (1, format!(r#"{{"a":{left},"b":{right},"along":"vertical"}}"#), "leave \"along\" out"),
        (1, format!(r#"{{"a":{left},"b":{left}}}"#), "are in line"),
        (1, r#"{"type":"diameter","near":{"face":"f1:end"}}"#.to_string(), "is flat, so it has no diameter"),
        (1, r#"{"type":"diameter","near":{"face":"f9:end"}}"#.to_string(), "the end face of feature 9 no longer exists"),
        (1, r#"{"type":"diameter","near":{"face":"f2:bore.0","instance":1}}"#.to_string(), "only for a drawing of an assembly"),
    ] {
        let said = says(&mut p, tab, view, &text);
        assert!(said.contains(why), "{text}: {said}");
    }
}

#[test]
fn an_angle_to_a_slanted_face_is_the_formulas() {
    // A corner taken off from (0, 30 - h) to (6, 30).
    let doc = document(
        &[("h", 6.0)],
        &[r#"{"type":"sketch","plane":{"origin":[0,0,0],"z":[0,-1,0],"x":[1,0,0]},"regions":[{"outer":{"type":"polygon","points":[[0,0],[40,0],[40,30],[6,30],[0,"30-h"]]}}]}"#, r#"{"type":"extrude","sketch":1,"length":10}"#],
    );
    let (mut p, tab) = drawn(doc, &[FRONT]);
    let studio = p.tabs[0].id;
    let body = p.studio_mut(studio).unwrap().rebuild(None).body.unwrap();
    let keys = coreshape_document::face_keys(&body);
    let slant = (0..body.faces.len()).find(|f| matches!(&body.faces[*f].surface, Surface::Plane(g) if g.z.x.abs() > 0.1 && g.z.z.abs() > 0.1)).unwrap();
    for h in [6.0f64, 9.0] {
        change(&mut p, "h", h);
        let got = says(&mut p, tab, 1, &format!(r#"{{"type":"angle","a":{{"face":"{}"}},"b":[6,0,30],"b2":[40,0,30]}}"#, keys[slant].text()));
        assert_eq!(got, format!("{}\u{B0}", format_length(180.0 - (h / 6.0).atan().to_degrees())));
    }
}

#[test]
fn a_place_with_nothing_at_it_any_more_is_said() {
    let (mut p, tab) = drawn(bearing(), &[FRONT]);
    let whole = dimension(&mut p, tab, 1, r#"{"a":[0,0,0],"b":[80,0,0],"along":"horizontal"}"#);
    let high = dimension(&mut p, tab, 1, r#"{"a":[0,0,0],"b":[0,0,60]}"#);
    let bore = dimension(&mut p, tab, 1, r#"{"type":"diameter","near":[54,0,30]}"#);
    let named = dimension(&mut p, tab, 1, r#"{"type":"diameter","near":{"face":"f2:bore.0"}}"#);
    let row = dimension(&mut p, tab, 1, r#"{"type":"ordinate","origin":[0,0,0],"points":[[40,0,30],[80,0,60]]}"#);
    assert_eq!(p.drawing_page(tab).unwrap().said(), Vec::<String>::new());
    let about = |p: &mut Project| -> Vec<u32> {
        let page = p.drawing_page(tab).unwrap();
        assert!(page.notes.is_empty(), "{:?}", page.notes);
        assert!(page.warnings.iter().all(|w| w.text.starts_with(&format!("dimension {}: its \"", w.dimension)) && !w.unclear));
        let mut ids: Vec<u32> = page.warnings.iter().map(|w| w.dimension).collect();
        ids.dedup();
        ids
    };
    // Wider, 80 is partway along the bottom edge, and the bore has moved from under its place.
    change(&mut p, "w", 100.0);
    assert_eq!(about(&mut p), vec![whole, bore, row]);
    // Narrower, 80 is past the end.
    change(&mut p, "w", 70.0);
    assert_eq!(about(&mut p), vec![whole, bore, row]);
    // A smaller bore about the same middle.
    change(&mut p, "w", 80.0);
    change(&mut p, "d", 27.9);
    assert_eq!(about(&mut p), vec![bore]);
    let _ = (high, named);
}

#[test]
fn a_malformed_place_is_refused_and_an_old_file_with_one_still_loads() {
    let read = |t: &str| read_dim_kind(&json::parse(t).unwrap()).unwrap_err().to_string();
    for (text, why) in [
        (r#"{"type":"diameter","near":"f7:side.1"}"#, r#"a face is written {"face": "f7:side.1"}"#),
        (r#"{"type":"diameter","near":7}"#, r#""near" is 7, which isn't a point: it's [x, y, z], a face"#),
        (r#"{"type":"diameter","near":[1,2]}"#, "isn't a point"),
        (r#"{"type":"diameter","near":{"face":"side"}}"#, "is not a face name"),
        (r#"{"type":"diameter","near":{"face":"f1:end","nth":2}}"#, r#"unknown field "nth" in "near""#),
        (r#"{"type":"diameter","near":{"face":"f1:end","instance":"3"}}"#, "an instance's id"),
        (r#"{"type":"distance","a":[0,0,0],"b":{"edge":{"betwen":["f1:end","f1:start"]}}}"#, r#""b": an edge selection is one of"#),
        (r#"{"type":"distance","a":[0,0,0],"b":[1,0,0],"near":[0,0,0]}"#, r#"unknown field "near" in a distance dimension; it takes a, b, along, offset, text"#),
        (r#"{"type":"distance","a":[0,0,0],"b":[1,0,0],"along":4}"#, r#""along" must be text"#),
        (r#"{"type":"chamfer","a":{"face":"f1:end"},"b":[1,0,0]}"#, "a chamfer's \"a\" is a point"),
        (r#"{"type":"angle","a":{"face":"f1:end"},"b":[1,0,0]}"#, "needs \"b2\""),
    ] {
        assert!(read(text).contains(why), "{text}: {}", read(text));
    }
    assert!(read_view_kind(&json::parse(r#"{"type":"front","radius":3}"#).unwrap()).unwrap_err().to_string().contains("unknown field \"radius\" in a front view"));
    assert!(read_breaks(&json::parse(r#"[{"along":"horizontal","from":[0,0,0],"too":[1,0,0]}]"#).unwrap()).unwrap_err().to_string().contains("unknown field \"too\""));
    let old = r#"{"sheet":"A3","projection":"first_angle","views":[{"id":1,"type":"front"}],"dimensions":[{"id":2,"view":1,"type":"diameter","near":"f7:side.1","offset":10}],"auto_dimensions":true,"title":{},"next_id":3}"#;
    let d = Drawing::from_json(&json::parse(old).unwrap()).unwrap();
    assert_eq!(d.to_json().to_text(), json::parse(old).unwrap().to_text(), "and is written as it was");
    let mut p = Project::from_document(bearing());
    let studio = p.tabs[0].id;
    let tab = p.add_drawing("Old", DrawingSource::Part { studio, body: None }, d).unwrap();
    assert!(p.drawing_page(tab).unwrap().notes[0].starts_with("dimension 2: "));
}

#[test]
fn named_dimensions_and_the_language_read_back() {
    let (mut p, tab) = drawn(bearing(), &[FRONT]);
    for text in [
        r#"{"type":"diameter","near":{"face":"f2:bore.0"}}"#,
        r#"{"type":"angle","a":{"face":"f1:side.3"},"b":{"face":"f1:start"}}"#,
        r#"{"type":"angle","a":{"face":"f1:side.3"},"b":[0,0,0],"b2":[80,0,0]}"#,
        r#"{"type":"angle","vertex":[0,0,0],"a":[80,0,0],"b":[0,0,60]}"#,
    ] {
        dimension(&mut p, tab, 1, text);
    }
    assert!(!p.save_text().contains("language"), "English isn't written, so old readers see nothing new");
    p.drawing_mut(tab).unwrap().drawing.language = Language::German;
    let mut back = Project::load_text(&p.save_text()).unwrap();
    assert_eq!(back.drawing(tab).unwrap(), p.drawing(tab).unwrap());
    assert_eq!(back.drawing_page(tab).unwrap(), p.drawing_page(tab).unwrap());
}

#[test]
fn both_languages_label_the_sections_and_the_title_block() {
    let views = [FRONT, r#"{"type":"section","point":[40,0,0],"normal":[1,0,0]}"#, r#"{"type":"detail","of":1,"center":[40,0,30],"radius":20}"#, r#"{"type":"auxiliary","of":1,"normal":[1,0,1]}"#];
    let (mut p, tab) = drawn(bearing(), &views);
    let texts = |p: &mut Project| p.drawing_page(tab).unwrap().texts.iter().map(|t| t.text.clone()).collect::<Vec<_>>();
    let english = texts(&mut p);
    p.drawing_mut(tab).unwrap().drawing.language = Language::German;
    let german = texts(&mut p);
    for (en, de) in [("SECTION A-A", "SCHNITT A-A"), ("DETAIL A (2:1)", "EINZELHEIT A (2:1)"), ("VIEW A", "ANSICHT A"), ("SCALE", "MASSSTAB"), ("MATERIAL", "WERKSTOFF"), ("DRAWN BY", "GEZEICHNET"), ("DRAWING NUMBER", "ZEICHNUNGSNUMMER"), ("DATE", "DATUM")] {
        assert!(english.iter().any(|t| t == en) && !english.iter().any(|t| t == de), "{en}");
        assert!(german.iter().any(|t| t == de) && !german.iter().any(|t| t == en), "{de}");
    }
    assert!(Language::parse("fr").is_err());
}

/// The lines one page has with a pen, by view, as model points.
fn lines(page: &Page, view: u32, pen: Pen) -> Vec<Vec<Vec3>> {
    let v = page.views.iter().find(|v| v.id == view).unwrap();
    let inside = |q: &Vec2| q.x > v.lo.x - 5.0 && q.x < v.hi.x + 5.0 && q.y > v.lo.y - 5.0 && q.y < v.hi.y + 5.0;
    page.lines.iter().filter(|(p, l)| *p == pen && l.iter().all(inside)).map(|(_, l)| l.iter().map(|q| v.to_model(*q).unwrap()).collect()).collect()
}

#[test]
fn threads_are_drawn_as_the_hole_says() {
    // An M8 hole 22 deep, tapped 16, at (12, 25) from the top, and one M6 tapped right through at (60, 25).
    let doc = document(
        &[],
        &[
            r#"{"type":"solid","shape":"box","dx":80,"dy":50,"dz":60}"#,
            r#"{"type":"hole","plane":"f1:end","points":[[12,25]],"size":"M8","tapped":{"depth":16},"depth":22}"#,
            r#"{"type":"hole","plane":"f1:end","points":[[60,25]],"size":"M6","tapped":true,"end":"through_all"}"#,
        ],
    );
    let (mut p, tab) = drawn(doc, &[TOP, r#"{"type":"section","point":[0,25,0],"normal":[0,-1,0]}"#, FRONT, r#"{"type":"bottom"}"#, r#"{"type":"section","point":[0,0,50],"normal":[0,0,1]}"#, r#"{"type":"section","point":[0,0,40],"normal":[0,0,1]}"#]);
    let page = p.drawing_page(tab).unwrap();
    // Seen end on: rings by center and radius, each three quarters round.
    let rings = |view: u32, pen: Pen| -> Vec<(f64, f64)> {
        let mut out: Vec<(f64, f64)> = Vec::new();
        for l in lines(&page, view, pen).iter().filter(|l| l.len() > 40) {
            for (x, r) in [(12.0, 4.0), (60.0, 3.0)] {
                if l.iter().all(|q| (v2(q.x - x, q.y - 25.0).norm() - r).abs() < 1e-9) {
                    let length: f64 = l.windows(2).map(|w| w[0].dist(w[1])).sum();
                    assert!((length / r - 1.5 * PI).abs() < 1e-2, "{length}");
                    out.push((x, r));
                }
            }
        }
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        out
    };
    assert_eq!(rings(1, Pen::Thin), vec![(12.0, 4.0), (60.0, 3.0)]);
    // From below, only the one that comes through is seen, and the other is hidden.
    assert_eq!(rings(4, Pen::Thin), vec![(60.0, 3.0)]);
    assert_eq!(rings(4, Pen::Hidden), vec![(12.0, 4.0)]);
    // Cut 10 down, both still have their threads; cut 20 down, the blind one's is above.
    assert_eq!(rings(5, Pen::Thin), vec![(12.0, 4.0), (60.0, 3.0)]);
    assert_eq!(rings(6, Pen::Thin), vec![(60.0, 3.0)]);
    // Cut along their axes: thin lines at the major diameter as deep as the thread goes, and a thick one across at 16.
    let sides = |view: u32, pen: Pen, x: f64| -> Vec<(f64, f64)> {
        lines(&page, view, pen).iter().filter(|l| l.iter().all(|q| (q.x - x).abs() < 1e-9)).map(|l| (l[0].z.min(l[l.len() - 1].z), l[0].z.max(l[l.len() - 1].z))).collect()
    };
    let is = |got: Vec<(f64, f64)>, want: (f64, f64)| assert!(got.len() == 1 && (got[0].0 - want.0).abs() < 1e-9 && (got[0].1 - want.1).abs() < 1e-9, "{got:?} against {want:?}");
    for (view, pen) in [(2, Pen::Thin), (3, Pen::Hidden)] {
        is(sides(view, pen, 8.0), (44.0, 60.0));
        is(sides(view, pen, 16.0), (44.0, 60.0));
        is(sides(view, pen, 57.0), (0.0, 60.0));
        is(sides(view, pen, 63.0), (0.0, 60.0));
    }
    let across = |view: u32, pen: Pen| lines(&page, view, pen).iter().filter(|l| l.iter().all(|q| (q.z - 44.0).abs() < 1e-9) && (l[0].x - l[l.len() - 1].x).abs() > 7.99).count();
    assert_eq!((across(2, Pen::Thick), across(3, Pen::Hidden)), (1, 1));
}

#[test]
fn a_copied_or_moved_hole_has_its_thread_where_it_is() {
    // Four M8 holes on a square of 40, made as one and copied round the middle, and then the whole part moved by 100.
    let doc = document(
        &[],
        &[
            r#"{"type":"solid","shape":"box","dx":60,"dy":60,"dz":20}"#,
            r#"{"type":"hole","plane":"f1:end","points":[[10,10]],"size":"M8","tapped":{"depth":12},"depth":15}"#,
            r#"{"type":"pattern","of":[2],"center":[30,30,0],"axis":[0,0,1],"count":4,"degrees":360}"#,
            r#"{"type":"transform","motion":{"type":"translate","by":[100,0,0]}}"#,
        ],
    );
    let (mut p, tab) = drawn(doc, &[TOP]);
    let page = p.drawing_page(tab).unwrap();
    let rings: Vec<Vec<Vec3>> = lines(&page, 1, Pen::Thin).into_iter().filter(|l| l.len() > 40).collect();
    assert_eq!(rings.len(), 4);
    for (x, y) in [(110.0, 10.0), (150.0, 10.0), (150.0, 50.0), (110.0, 50.0)] {
        assert!(rings.iter().any(|l| l.iter().all(|q| (v2(q.x - x, q.y - y).norm() - 4.0).abs() < 1e-9)), "no thread at {x}, {y}");
    }
}

#[test]
fn center_lines_go_along_holes_and_not_fillets() {
    let (mut p, tab) = drawn(bearing(), &[FRONT, TOP, r#"{"type":"right"}"#, r#"{"type":"section","point":[40,0,0],"normal":[1,0,0]}"#, r#"{"type":"section","point":[45,0,0],"normal":[1,0,0]}"#]);
    let page = p.drawing_page(tab).unwrap();
    // The fillets run along x at the top, seen side on from the front and above. The bore runs along y.
    assert_eq!(lines(&page, 2, Pen::Center).len(), 1);
    assert!(lines(&page, 1, Pen::Center).iter().flatten().all(|q| (q.z - 30.0).abs() < 18.0));
    for view in [3, 4, 5] {
        let found = lines(&page, view, Pen::Center);
        assert!(found.len() == 1 && found[0].iter().all(|q| (q.z - 30.0).abs() < 1e-9), "{view}: {found:?}");
    }
}

#[test]
fn automatic_dimensions_keep_off_text() {
    // Holes so close that their diameters' texts would lie on each other, and an own dimension where the width would go.
    let points: Vec<String> = (0..12).map(|k| format!("[{},{}]", 10 + 9 * (k % 6), 12 + 9 * (k / 6))).collect();
    let doc = document(&[], &[r#"{"type":"solid","shape":"box","dx":70,"dy":34,"dz":10}"#, &format!(r#"{{"type":"hole","plane":"f1:end","points":[{}],"diameter":5,"end":"through_all"}}"#, points.join(","))]);
    let (mut p, tab) = drawn(doc, &[TOP]);
    p.drawing_mut(tab).unwrap().drawing.auto_dimensions = true;
    dimension(&mut p, tab, 1, r#"{"a":[10,12,10],"b":[70,0,10],"along":"horizontal","offset":-8}"#);
    let page = p.drawing_page(tab).unwrap();
    // Every text lying flat, as a box, but for the title block's.
    let boxes: Vec<(String, Vec2, Vec2)> = page
        .texts
        .iter()
        .filter(|t| t.height == 3.5 && t.angle == 0.0)
        .map(|t| {
            let w = out::text_width(&t.text, t.height);
            let x = t.at.x - match t.align { Align::Left => 0.0, Align::Center => w / 2.0, Align::Right => w };
            (t.text.clone(), v2(x, t.at.y), v2(x + w, t.at.y + t.height))
        })
        .collect();
    assert_eq!(boxes.iter().filter(|b| b.0 == "\u{D8}5").count(), 12);
    for (i, a) in boxes.iter().enumerate() {
        for b in &boxes[i + 1..] {
            assert!(a.2.x <= b.1.x || b.2.x <= a.1.x || a.2.y <= b.1.y || b.2.y <= a.1.y, "{a:?} is over {b:?}");
        }
    }
}

#[test]
fn an_assemblys_dimensions_name_the_instance() {
    let mut p = Project::from_document(document(
        &[("d", 28.0)],
        &[
            r#"{"type":"solid","shape":"box","dx":80,"dy":50,"dz":60}"#,
            r#"{"type":"hole","plane":"f1:side.0","points":[[40,30]],"diameter":"d","end":"through_all"}"#,
            r#"{"type":"hole","plane":"f1:end","points":[[12,25]],"size":"M8","tapped":{"depth":16},"depth":22}"#,
            r#"{"type":"solid","shape":"cylinder","radius":"d/2-0.5","height":90,"mode":"new_body"}"#,
        ],
    ));
    let studio = p.tabs[0].id;
    let part = |f: u32| Source::Part { studio, body: BodyId { feature: coreshape_document::FeatureId(f), index: 0 } };
    let inner = p.add_assembly("Inner");
    let pin = p.assembly_mut(inner).unwrap().add_instance(part(4), "Pin".into(), Frame::WORLD);
    let outer = p.add_assembly("Outer");
    let along_y = Frame::new(v3(140.0, -20.0, 30.0), Vec3::Y, Vec3::X);
    let block = p.assembly_mut(outer).unwrap().add_instance(part(1), "Block".into(), Frame::translation(v3(100.0, 0.0, 0.0)));
    let sub = p.assembly_mut(outer).unwrap().add_instance(Source::Assembly { tab: inner }, "Sub".into(), along_y);
    let tab = p.add_drawing("Both", DrawingSource::Assembly { tab: outer }, sheet(&[FRONT, r#"{"type":"section","point":[140,0,0],"normal":[1,0,0]}"#, TOP])).unwrap();
    for d in [28.0, 21.0] {
        change(&mut p, "d", d);
        for view in 1..=3 {
            assert_eq!(says(&mut p, tab, view, &format!(r#"{{"type":"diameter","near":{{"face":"f2:bore.0","instance":{block}}}}}"#)), format!("\u{D8}{}", format_length(d)), "view {view}");
            assert_eq!(says(&mut p, tab, view, &format!(r#"{{"type":"diameter","near":{{"face":"f4:side.0","instance":[{sub},{pin}]}}}}"#)), format!("\u{D8}{}", format_length(d - 1.0)), "view {view}");
        }
    }
    // From the pin's end at y = -20 to the block's front at y = 0, and to a corner of the block.
    let start = format!(r#"{{"face":"f4:start","instance":[{sub},{pin}]}}"#);
    for to in [format!(r#"{{"face":"f1:side.0","instance":{block}}}"#), format!(r#"{{"faces":["f1:end","f1:side.0","f1:side.1"],"instance":{block}}}"#)] {
        assert_eq!(says(&mut p, tab, 2, &format!(r#"{{"type":"distance","a":{start},"b":{to}}}"#)), "20");
    }
    for (near, why) in [
        (r#"{"face":"f2:bore.0"}"#.to_string(), r#"say which instance it's on, as in {"face":"f2:bore.0","instance":3}"#.to_string()),
        (format!(r#"{{"face":"f4:side.0","instance":{sub}}}"#), "give a list of ids down to the part".into()),
        (r#"{"face":"f4:side.0","instance":77}"#.into(), "no part at instance 77".into()),
        (format!(r#"{{"face":"f4:side.0","instance":{block}}}"#), "isn't on the part that's drawn".into()),
    ] {
        let said = says(&mut p, tab, 1, &format!(r#"{{"type":"diameter","near":{near}}}"#));
        assert!(said.contains(&why), "{near}: {said}");
    }
    // The block's thread is drawn where the block is, 100 along x.
    let page = p.drawing_page(tab).unwrap();
    assert!(lines(&page, 3, Pen::Thin).iter().any(|l| l.len() > 40 && l.iter().all(|q| (v2(q.x - 112.0, q.y - 25.0).norm() - 4.0).abs() < 1e-9)));
}

/// The hatching's length times how far apart its lines are, which is the area it covers.
fn hatched(p: &Page) -> f64 {
    let slanted = |l: &[Vec2]| l.len() == 2 && ((l[1].x - l[0].x).abs() - (l[1].y - l[0].y).abs()).abs() < 1e-9 && l[0].dist(l[1]) > 1e-6;
    3.0 * p.lines.iter().filter(|(pen, l)| *pen == Pen::Thin && slanted(l)).map(|(_, l)| l[0].dist(l[1])).sum::<f64>()
}

#[test]
fn a_section_leaves_shafts_whole() {
    // A block with a bore of 20, a shaft of 24 in it, which bites into the block all round, and a pin in front of the plane.
    let mut p = Project::from_document(document(
        &[],
        &[
            r#"{"type":"solid","shape":"box","dx":40,"dy":40,"dz":40}"#,
            r#"{"type":"hole","plane":"f1:end","points":[[20,20]],"diameter":20,"end":"through_all"}"#,
            r#"{"type":"solid","shape":"cylinder","radius":12,"height":70,"mode":"new_body"}"#,
            r#"{"type":"solid","shape":"cylinder","radius":2,"height":9,"mode":"new_body"}"#,
        ],
    ));
    let studio = p.tabs[0].id;
    let part = |f: u32| Source::Part { studio, body: BodyId { feature: coreshape_document::FeatureId(f), index: 0 } };
    let inner = p.add_assembly("Inner");
    let shaft = p.assembly_mut(inner).unwrap().add_instance(part(3), "Shaft".into(), Frame::translation(v3(20.0, 20.0, -10.0)));
    let outer = p.add_assembly("Outer");
    p.assembly_mut(outer).unwrap().add_instance(part(1), "Block".into(), Frame::WORLD);
    let sub = p.assembly_mut(outer).unwrap().add_instance(Source::Assembly { tab: inner }, "Sub".into(), Frame::WORLD);
    let pin = p.assembly_mut(outer).unwrap().add_instance(part(4), "Pin".into(), Frame::translation(v3(80.0, -20.0, 0.0)));
    let tab = p.add_drawing("Cut", DrawingSource::Assembly { tab: outer }, sheet(&[r#"{"type":"section","point":[20,20,0],"normal":[0,-1,0]}"#])).unwrap();
    let mut area = |whole: Vec<Vec<u32>>| {
        p.drawing_mut(tab).unwrap().drawing.views[0].whole = whole;
        let page = p.drawing_page(tab).unwrap();
        (hatched(&page), page.notes.clone(), page.views.len())
    };
    // Everything cut: the block's two sides, 10 by 40 each, and the shaft, 24 by 70.
    let (all, notes, _) = area(vec![]);
    assert!((all - (800.0 + 24.0 * 70.0)).abs() < 60.0 && notes.is_empty(), "{all} {notes:?}");
    // The shaft whole: it isn't hatched, and it hides 2 of the 10 on either side, where it bites in.
    for whole in [vec![vec![sub]], vec![vec![sub, shaft]], vec![vec![sub], vec![pin]]] {
        let (left, notes, _) = area(whole);
        assert!((left - 640.0).abs() < 30.0 && notes.is_empty(), "{left} {notes:?}");
    }
    // The pin, all in front of the plane, isn't drawn, whole or not, so the view is as wide as the block.
    p.drawing_mut(tab).unwrap().drawing.views[0].whole = vec![vec![pin]];
    let page = p.drawing_page(tab).unwrap();
    let view = &page.views[0];
    assert!((view.hi.x - view.lo.x - 40.0).abs() < 1e-6, "{:?}", (view.lo, view.hi));
    // One that isn't there is said, and the rest is drawn.
    p.drawing_mut(tab).unwrap().drawing.views[0].whole = vec![vec![77], vec![sub]];
    let page = p.drawing_page(tab).unwrap();
    assert!(page.notes.iter().any(|n| n.contains("no part at instance 77 to leave whole")), "{:?}", page.notes);
    assert!((hatched(&page) - 640.0).abs() < 30.0);
    // And a file keeps them.
    let d = &p.drawing(tab).unwrap().drawing;
    assert_eq!(&Drawing::from_json(&d.to_json()).unwrap(), d);
    let mut both = d.clone();
    both.views[0].whole = vec![vec![3], vec![sub, shaft]];
    assert_eq!(Drawing::from_json(&json::parse(&both.to_json().to_text()).unwrap()).unwrap(), both);
}

/// A plate 100 by 60 by 2 with a hole, a wall of 20 up along its far edge, and one down along its right edge.
fn bracket() -> Document {
    document(
        &[],
        &[
            r#"{"type":"sketch","plane":{"origin":[0,0,0]},"regions":[{"outer":{"type":"polygon","points":[[0,0],[100,0],[100,60],[0,60]]}}]}"#,
            r#"{"type":"sheet_metal","sketch":1,"thickness":2}"#,
            r#"{"type":"flange","edges":{"near":[50,60,2]},"length":20}"#,
            r#"{"type":"flange","edges":{"between":["f2:side.1","f2:end"]},"length":20,"flip":true}"#,
            r#"{"type":"hole","plane":"f2:end","points":[[30,30]],"diameter":8,"end":"through_all"}"#,
        ],
    )
}

#[test]
fn a_flat_view_shows_the_part_laid_out_with_its_bends() {
    let doc = bracket();
    let o = doc.clone().rebuild(None);
    let flat = doc.flat_pattern(&o, None).unwrap();
    let (mut p, tab) = drawn(doc, &[FRONT, r#"{"type":"flat"}"#]);
    let page = p.drawing_page(tab).unwrap();
    assert!(page.notes.is_empty(), "{:?}", page.notes);
    let view = page.views.iter().find(|v| v.id == 2).unwrap();
    // As wide and high as the flat part, at 1:1.
    let ends: Vec<Vec2> = flat.outline.iter().flat_map(|e| match e {
        coreshape_document::FlatEdge::Line { a, b } | coreshape_document::FlatEdge::Arc { a, b, .. } => vec![*a, *b],
        coreshape_document::FlatEdge::Points(q) => q.clone(),
    }).collect();
    let wide = |f: &dyn Fn(&Vec2) -> f64| ends.iter().map(f).fold(f64::NEG_INFINITY, f64::max) - ends.iter().map(f).fold(f64::INFINITY, f64::min);
    assert!((view.hi.x - view.lo.x - wide(&|q| q.x)).abs() < 1e-6 && (view.hi.y - view.lo.y - wide(&|q| q.y)).abs() < 1e-6, "{view:?}");
    // A line along each bend, where the flat pattern has it, and what each says.
    assert_eq!(flat.bends.len(), 2);
    for b in &flat.bends {
        let [from, to] = [b.a, b.b].map(|q| view.to_sheet(flat.frame.to_world(v3(q.x, q.y, 0.0))));
        assert!(page.lines.iter().any(|(pen, l)| *pen == Pen::Center && l.len() == 2 && (l[0].dist(from) + l[1].dist(to) < 1e-6 || l[0].dist(to) + l[1].dist(from) < 1e-6)), "{b:?}");
        let says = format!("{} 90° R2", if b.up { "UP" } else { "DOWN" });
        let text = page.texts.iter().find(|t| t.text == says).unwrap_or_else(|| panic!("{says}: {:?}", page.texts));
        assert!(text.at.dist(from.lerp(to, 0.5)) < 1.5);
    }
    assert!(flat.bends[0].up != flat.bends[1].up);
    assert!(page.texts.iter().any(|t| t.text == "FLAT PATTERN"));
    // Dimensions between places on it, and none by names, which are of the bent part.
    let corner = |x: f64, y: f64| { let q = flat.frame.to_world(v3(x, y, 0.0)); format!("[{},{},{}]", q.x, q.y, q.z) };
    let hole = flat.outline.iter().find_map(|e| if let coreshape_document::FlatEdge::Arc { center, .. } = e { Some(*center) } else { None }).unwrap();
    assert_eq!(says(&mut p, tab, 2, &format!(r#"{{"type":"diameter","near":{}}}"#, corner(hole.x, hole.y))), "\u{D8}8");
    assert!(says(&mut p, tab, 2, r#"{"type":"diameter","near":{"face":"f5:bore.0"}}"#).contains("given as points, not names"));
    // In German, with the sizes it gives by itself.
    let drawing = &mut p.drawing_mut(tab).unwrap().drawing;
    (drawing.language, drawing.auto_dimensions) = (Language::German, true);
    assert_eq!(Drawing::from_json(&drawing.to_json()).unwrap(), *drawing);
    let page = p.drawing_page(tab).unwrap();
    for t in ["ABWICKLUNG", "HOCH 90° R2", "RUNTER 90° R2"] {
        assert!(page.texts.iter().any(|x| x.text == t), "{t}");
    }
    if let Ok(to) = std::env::var("PICTURES") {
        std::fs::write(format!("{to}/flat.png"), out::png(&page, 4.0)).unwrap();
    }
    // What has nothing to lay flat says so, and draws the rest.
    let (mut p, tab) = drawn(bearing(), &[FRONT, r#"{"type":"flat"}"#]);
    let page = p.drawing_page(tab).unwrap();
    assert!(page.views.len() == 1 && page.notes.iter().any(|n| n.contains("no sheet metal part to lay flat")), "{:?}", page.notes);
}
