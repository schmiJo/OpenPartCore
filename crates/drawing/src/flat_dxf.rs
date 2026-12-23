//! A sheet metal flat pattern as a DXF, for a laser or a punch and a brake: its outline, its holes and its bend lines,
//! each on a layer of its own.

use coreshape::math::*;
use coreshape_document::{FlatEdge, FlatPattern};

/// The layer of the outline, of what's cut inside it, and of the lines of bends that go up and down, seen from the side
/// the drawing is of.
pub const LAYERS: [&str; 4] = ["OUTLINE", "HOLES", "BEND_UP", "BEND_DOWN"];

fn number(x: f64) -> String {
    let s = format!("{x:.6}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" || s.is_empty() {
        "0".to_string()
    } else {
        s.to_string()
    }
}

fn ends(e: &FlatEdge) -> (Vec2, Vec2) {
    match e {
        FlatEdge::Line { a, b } | FlatEdge::Arc { a, b, .. } => (*a, *b),
        FlatEdge::Points(p) => (p[0], *p.last().expect("a curve has points")),
    }
}

/// The least and most x and y of an edge.
fn extents(e: &FlatEdge) -> (Vec2, Vec2) {
    let mut points = match e {
        FlatEdge::Line { a, b } => vec![*a, *b],
        FlatEdge::Points(p) => p.clone(),
        FlatEdge::Arc { a, b, .. } => vec![*a, *b],
    };
    if let FlatEdge::Arc { center, radius, a, b, ccw } = e {
        let (from, to) = degrees(*center, *a, *b, *ccw);
        for quarter in 0..8 {
            let d = 90.0 * quarter as f64;
            if d > from && d < to {
                points.push(*center + v2(d.to_radians().cos(), d.to_radians().sin()) * *radius);
            }
        }
    }
    points.iter().fold((v2(f64::MAX, f64::MAX), v2(f64::MIN, f64::MIN)), |(lo, hi), p| (v2(lo.x.min(p.x), lo.y.min(p.y)), v2(hi.x.max(p.x), hi.y.max(p.y))))
}

/// An arc's angles in degrees, going anticlockwise from the first to the second, which is how a DXF has them.
fn degrees(center: Vec2, a: Vec2, b: Vec2, ccw: bool) -> (f64, f64) {
    let angle = |p: Vec2| (p.y - center.y).atan2(p.x - center.x).to_degrees().rem_euclid(360.0);
    let (from, to) = if ccw { (angle(a), angle(b)) } else { (angle(b), angle(a)) };
    (from, if to <= from { to + 360.0 } else { to })
}

/// The edges as closed loops, each a list of their places, by where they meet.
fn loops(edges: &[FlatEdge]) -> Vec<Vec<usize>> {
    let size = edges.iter().map(extents).fold(1.0f64, |s, (lo, hi)| s.max(lo.dist(hi)));
    let meets = |p: Vec2, q: Vec2| p.dist(q) <= 1e-6 * size;
    let mut left: Vec<usize> = (0..edges.len()).collect();
    let mut out = Vec::new();
    while let Some(first) = left.pop() {
        let mut lp = vec![first];
        let (start, mut at) = ends(&edges[first]);
        while !meets(at, start) {
            let Some(k) = left.iter().position(|&e| meets(ends(&edges[e]).0, at) || meets(ends(&edges[e]).1, at)) else { break };
            let e = left.remove(k);
            let (a, b) = ends(&edges[e]);
            at = if meets(a, at) { b } else { a };
            lp.push(e);
        }
        out.push(lp);
    }
    out
}

/// The flat pattern as an R12 DXF in millimetres, in its frame's x and y. Lines are LINEs, arcs ARCs and round holes
/// CIRCLEs, exactly; any other curve is LINEs between points along it, no more than 0.005 mm off it. A bend's line is the
/// middle of its strip.
pub fn flat_dxf(flat: &FlatPattern) -> String {
    let mut out = String::new();
    let mut pair = |code: i32, value: &str| out.push_str(&format!("{code}\n{value}\n"));
    let boxes: Vec<(Vec2, Vec2)> = flat.outline.iter().map(extents).collect();
    let whole = |list: &mut dyn Iterator<Item = usize>| list.fold((v2(f64::MAX, f64::MAX), v2(f64::MIN, f64::MIN)), |(lo, hi), e| {
        let (a, b) = boxes[e];
        (v2(lo.x.min(a.x), lo.y.min(a.y)), v2(hi.x.max(b.x), hi.y.max(b.y)))
    });
    let (lo, hi) = whole(&mut (0..boxes.len()));
    pair(0, "SECTION");
    pair(2, "HEADER");
    pair(9, "$ACADVER");
    pair(1, "AC1009");
    pair(9, "$MEASUREMENT");
    pair(70, "1");
    for (name, p) in [("$EXTMIN", lo), ("$EXTMAX", hi)] {
        pair(9, name);
        pair(10, &number(p.x));
        pair(20, &number(p.y));
    }
    pair(0, "ENDSEC");
    pair(0, "SECTION");
    pair(2, "TABLES");
    pair(0, "TABLE");
    pair(2, "LTYPE");
    pair(70, "2");
    for (name, dashes) in [("CONTINUOUS", &[][..]), ("DASHED", &[3.0, -1.5][..])] {
        pair(0, "LTYPE");
        pair(2, name);
        pair(70, "0");
        pair(3, name);
        pair(72, "65");
        pair(73, &dashes.len().to_string());
        pair(40, &number(dashes.iter().map(|d: &f64| d.abs()).sum()));
        for d in dashes {
            pair(49, &number(*d));
        }
    }
    pair(0, "ENDTAB");
    pair(0, "TABLE");
    pair(2, "LAYER");
    pair(70, &LAYERS.len().to_string());
    for (name, color) in LAYERS.into_iter().zip(["7", "1", "5", "3"]) {
        pair(0, "LAYER");
        pair(2, name);
        pair(70, "0");
        pair(62, color);
        pair(6, if name.starts_with("BEND") { "DASHED" } else { "CONTINUOUS" });
    }
    pair(0, "ENDTAB");
    pair(0, "ENDSEC");
    pair(0, "SECTION");
    pair(2, "ENTITIES");
    let line = |pair: &mut dyn FnMut(i32, &str), layer: &str, a: Vec2, b: Vec2| {
        pair(0, "LINE");
        pair(8, layer);
        for (codes, p) in [([10, 20, 30], a), ([11, 21, 31], b)] {
            pair(codes[0], &number(p.x));
            pair(codes[1], &number(p.y));
            pair(codes[2], "0");
        }
    };
    let loops = loops(&flat.outline);
    let spread = |l: &Vec<usize>| {
        let (lo, hi) = whole(&mut l.iter().copied());
        (hi.x - lo.x) * (hi.y - lo.y)
    };
    let outer = (0..loops.len()).max_by(|&a, &b| spread(&loops[a]).total_cmp(&spread(&loops[b])));
    for (k, lp) in loops.iter().enumerate() {
        let layer = if Some(k) == outer { LAYERS[0] } else { LAYERS[1] };
        // A whole circle, however many arcs it's in.
        if let FlatEdge::Arc { center, radius, .. } = &flat.outline[lp[0]] {
            let same = |e: &usize| matches!(&flat.outline[*e], FlatEdge::Arc { center: c, radius: r, .. } if c.dist(*center) <= 1e-9 * radius.max(1.0) && (r - radius).abs() <= 1e-9 * radius.max(1.0));
            if lp.iter().all(same) {
                pair(0, "CIRCLE");
                pair(8, layer);
                pair(10, &number(center.x));
                pair(20, &number(center.y));
                pair(30, "0");
                pair(40, &number(*radius));
                continue;
            }
        }
        for &e in lp {
            match &flat.outline[e] {
                FlatEdge::Line { a, b } => line(&mut pair, layer, *a, *b),
                FlatEdge::Points(p) => p.windows(2).for_each(|w| line(&mut pair, layer, w[0], w[1])),
                FlatEdge::Arc { center, radius, a, b, ccw } => {
                    let (from, to) = degrees(*center, *a, *b, *ccw);
                    pair(0, "ARC");
                    pair(8, layer);
                    pair(10, &number(center.x));
                    pair(20, &number(center.y));
                    pair(30, "0");
                    pair(40, &number(*radius));
                    pair(50, &number(from));
                    pair(51, &number(to.rem_euclid(360.0)));
                }
            }
        }
    }
    for b in &flat.bends {
        line(&mut pair, if b.up { LAYERS[2] } else { LAYERS[3] }, b.a, b.b);
    }
    pair(0, "ENDSEC");
    pair(0, "EOF");
    out
}
