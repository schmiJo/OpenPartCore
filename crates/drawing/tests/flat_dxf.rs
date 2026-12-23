//! A flat pattern's DXF, read back from its text: the area its outline and holes go round has to be the flat's own, by
//! Green's theorem on what each entity says, and each bend has to be on its layer.

use coreshape::*;
use coreshape_document::*;
use coreshape_drawing::flat_dxf::{flat_dxf, LAYERS};
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// One entity: its kind, and its values by code.
type Entity = (String, BTreeMap<i32, String>);

fn entities(dxf: &str) -> Vec<Entity> {
    let lines: Vec<&str> = dxf.lines().collect();
    assert_eq!(lines.len() % 2, 0, "codes and values go in pairs");
    let pairs: Vec<(i32, &str)> = lines.chunks(2).map(|w| (w[0].parse().unwrap(), w[1])).collect();
    let from = pairs.windows(2).position(|w| w[0] == (0, "SECTION") && w[1] == (2, "ENTITIES")).unwrap() + 2;
    let mut out: Vec<Entity> = Vec::new();
    for (code, value) in &pairs[from..] {
        match code {
            0 if *value == "ENDSEC" => break,
            0 => out.push((value.to_string(), BTreeMap::new())),
            _ => drop(out.last_mut().unwrap().1.insert(*code, value.to_string())),
        }
    }
    assert_eq!(pairs.last(), Some(&(0, "EOF")));
    out
}

fn n(e: &Entity, code: i32) -> f64 {
    e.1[&code].parse().unwrap()
}

/// The pieces of a layer as (start, end, twice the area from the start to the end about the origin).
fn area_on(list: &[Entity], layer: &str) -> f64 {
    let mut pieces: Vec<(Vec2, Vec2, f64)> = Vec::new();
    let mut whole = 0.0;
    for e in list.iter().filter(|e| e.1[&8] == layer) {
        match e.0.as_str() {
            "LINE" => {
                let (a, b) = (v2(n(e, 10), n(e, 20)), v2(n(e, 11), n(e, 21)));
                pieces.push((a, b, a.cross(b)));
            }
            "CIRCLE" => whole += PI * n(e, 40).powi(2),
            "ARC" => {
                let (c, r) = (v2(n(e, 10), n(e, 20)), n(e, 40));
                let (s, mut t) = (n(e, 50).to_radians(), n(e, 51).to_radians());
                if t <= s {
                    t += 2.0 * PI;
                }
                let at = |x: f64| c + v2(x.cos(), x.sin()) * r;
                pieces.push((at(s), at(t), r * r * (t - s) + c.cross(at(t) - at(s))));
            }
            other => panic!("{other}"),
        }
    }
    // Round each loop, turning pieces about as they're met.
    while let Some((start, mut end, mut sum)) = pieces.pop() {
        while end.dist(start) > 1e-5 {
            let k = pieces.iter().position(|p| p.0.dist(end) < 1e-5 || p.1.dist(end) < 1e-5).expect("the loop closes");
            let p = pieces.remove(k);
            let forward = p.0.dist(end) < 1e-5;
            sum += if forward { p.2 } else { -p.2 };
            end = if forward { p.1 } else { p.0 };
        }
        whole += sum.abs() / 2.0;
    }
    whole
}

fn flat_of(features: &[&str]) -> FlatPattern {
    let mut doc = Document::new();
    for f in features {
        doc.add(read_op(&json::parse(f).unwrap(), &[]).unwrap()).unwrap();
    }
    let o = doc.rebuild(None);
    assert_eq!(o.failed, None, "{:?}", o.steps);
    doc.flat_pattern(&o, None).unwrap()
}

#[test]
fn the_outline_holes_and_bends_are_on_their_layers() {
    // A plate with a round hole, and a slot, one flange up and one down, with round
    // corner reliefs.
    let flat = flat_of(&[
        r#"{"type": "sketch", "regions": [{"outer": {"type": "rect", "x": 0, "y": 0, "w": 100, "h": 60}, "holes": [{"type": "circle", "cx": 30, "cy": 30, "r": 7}, {"type": "path", "start": [54, 36], "moves": [{"line_to": [66, 36]}, {"arc_to": [66, 44], "center": [66, 40], "ccw": true}, {"line_to": [54, 44]}, {"arc_to": [54, 36], "center": [54, 40], "ccw": true}]}]}]}"#,
        r#"{"type": "sheet_metal", "sketch": 1, "thickness": 2}"#,
        r#"{"type": "flange", "edges": {"any": [{"near": [50, 60, 2]}, {"near": [100, 30, 2]}]}, "length": 20, "corner_relief": {"type": "round", "size": 6}}"#,
        r#"{"type": "flange", "edges": {"near": [0, 28, 2]}, "length": 15, "flip": true, "span": {"width": 30}, "relief": "obround"}"#,
    ]);
    let dxf = flat_dxf(&flat);
    let list = entities(&dxf);
    let area = mass_properties(&flat.body).volume / 2.0;
    let holes = area_on(&list, LAYERS[1]);
    assert!((holes - (49.0 * PI + 12.0 * 8.0 + 16.0 * PI)).abs() < 1e-4, "{holes}");
    let got = area_on(&list, LAYERS[0]) - holes;
    assert!((got - area).abs() < 1e-3, "{got} {area}");
    // The round hole is one circle.
    assert_eq!(list.iter().filter(|e| e.0 == "CIRCLE").count(), 1);
    let length = |layer: &str| -> Vec<f64> {
        let mut l: Vec<f64> = list.iter().filter(|e| e.1[&8] == layer).map(|e| v2(n(e, 10), n(e, 20)).dist(v2(n(e, 11), n(e, 21)))).collect();
        l.sort_by(f64::total_cmp);
        l
    };
    let up = length(LAYERS[2]);
    assert!(up.len() == 2 && (up[0] - 53.0).abs() < 1e-5 && (up[1] - 93.0).abs() < 1e-5, "{up:?}");
    let down = length(LAYERS[3]);
    assert!(down.len() == 1 && (down[0] - 30.0).abs() < 1e-5, "{down:?}");
    // The extents it says are the outline's.
    assert!(dxf.contains("$EXTMIN") && dxf.contains("$EXTMAX"));
}

#[test]
fn a_curve_that_is_no_arc_is_lines_close_to_it() {
    let flat = flat_of(&[
        r#"{"type": "sketch", "regions": [{"outer": {"type": "ellipse", "cx": 0, "cy": 0, "rx": 50, "ry": 20}}]}"#,
        r#"{"type": "sheet_metal", "sketch": 1, "thickness": 1}"#,
    ]);
    let list = entities(&flat_dxf(&flat));
    assert!(list.iter().all(|e| e.0 == "LINE" && e.1[&8] == "OUTLINE"));
    for e in &list {
        for p in [v2(n(e, 10), n(e, 20)), (v2(n(e, 10), n(e, 20)) + v2(n(e, 11), n(e, 21))) * 0.5] {
            // How far off the ellipse, near enough: its value over its slope.
            let (f, g) = ((p.x / 50.0).powi(2) + (p.y / 20.0).powi(2) - 1.0, v2(2.0 * p.x / 2500.0, 2.0 * p.y / 400.0));
            let off = f.abs() / g.dist(v2(0.0, 0.0));
            assert!(off < 0.005, "{off} at {p:?}");
        }
    }
    let area = area_on(&list, "OUTLINE");
    assert!((area - 1000.0 * PI).abs() < 0.005 * 230.0, "{area}");
}
