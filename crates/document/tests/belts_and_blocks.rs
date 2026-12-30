//! Blends round plates whose outline is a belt round two discs, with a block standing in it or on it, and on L-shaped ones:
//! where the outline goes on hidden in the block, touches it, or has smooth edges and inward ones beside those that are
//! picked. Volumes are held to integrals over slices of the drawing.

use coreshape::{mass_properties, validate};
use coreshape_document::json::parse;
use coreshape_document::*;
use std::f64::consts::{FRAC_PI_2, TAU};

fn doc(sketch: &str, features: &str) -> Document {
    let text = format!(
        r#"{{"format":"coreshape-document","version":1,"next_id":20,"features":[
        {{"id":1,"name":"Outline","type":"constrained_sketch","plane":{{"origin":[0,0,0],"z":[0,0,1],"x":[1,0,0]}},"sketch":{{"format":"coreshape-sketch","version":1,"next_entity":9,"next_constraint":1,"entities":[{sketch}],"constraints":[]}}}},
        {features}]}}"#
    );
    Document::from_json(&parse(&text).unwrap()).unwrap()
}

fn line(id: usize, a: [f64; 2], b: [f64; 2]) -> String {
    format!(r#"{{"id":{id},"type":"line","start":[{},{}],"end":[{},{}]}}"#, a[0], a[1], b[0], b[1])
}

/// The volume and the last step's notes.
fn built(doc: &mut Document) -> (f64, Vec<String>) {
    let out = doc.rebuild(None);
    assert!(out.failed.is_none(), "{:?}", out.steps.last().map(|s| s.state.clone()));
    let volume = out.bodies.iter().map(|b| { validate(&b.body).unwrap(); mass_properties(&b.body).volume }).sum();
    (volume, out.steps.last().unwrap().notes.clone())
}

fn refused(doc: &mut Document) -> String {
    let out = doc.rebuild(None);
    assert!(out.failed.is_some());
    format!("{:?}", out.steps.last().unwrap().state)
}

/// Two discs with a belt round them: the first one's radius, about the origin, and the other's middle and radius.
#[derive(Clone, Copy)]
struct Belt {
    r: f64,
    at: [f64; 2],
    s: f64,
}

impl Belt {
    /// The two directions the straight sides face.
    fn sides(&self) -> [[f64; 2]; 2] {
        let d = self.at[0].hypot(self.at[1]);
        let (along, up) = ((self.r - self.s) / d, (1.0 - ((self.r - self.s) / d).powi(2)).sqrt());
        let u = [self.at[0] / d, self.at[1] / d];
        [1.0, -1.0].map(|k| [u[0] * along - u[1] * up * k, u[1] * along + u[0] * up * k])
    }

    fn sketch(&self) -> String {
        let [a, b] = self.sides();
        let first = |n: [f64; 2]| [n[0] * self.r, n[1] * self.r];
        let other = |n: [f64; 2]| [self.at[0] + n[0] * self.s, self.at[1] + n[1] * self.s];
        let arc = |id: usize, c: [f64; 2], r: f64, p: [f64; 2], q: [f64; 2]| format!(r#"{{"id":{id},"type":"arc","center":[{},{}],"radius":{r},"start":[{},{}],"end":[{},{}]}}"#, c[0], c[1], p[0], p[1], q[0], q[1]);
        [line(1, first(a), other(a)), arc(2, self.at, self.s, other(b), other(a)), line(3, other(b), first(b)), arc(4, [0.0, 0.0], self.r, first(a), first(b))].join(",")
    }

    /// How much of it there is below a height, moved in by this much all round.
    fn below(&self, inward: f64, top: f64) -> f64 {
        const N: usize = 20000;
        let discs = [([0.0, 0.0], self.r - inward), (self.at, self.s - inward)];
        let outline: Vec<[f64; 2]> = (0..N)
            .map(|i| {
                let (v, u) = (TAU * i as f64 / N as f64).sin_cos();
                let reach = |d: &([f64; 2], f64)| d.0[0] * u + d.0[1] * v + d.1;
                let d = if reach(&discs[0]) > reach(&discs[1]) { discs[0] } else { discs[1] };
                [d.0[0] + d.1 * u, d.0[1] + d.1 * v]
            })
            .collect();
        let mut kept: Vec<[f64; 2]> = Vec::new();
        for (i, a) in outline.iter().enumerate() {
            let b = outline[(i + 1) % N];
            if a[1] <= top {
                kept.push(*a);
            }
            if (a[1] - top) * (b[1] - top) < 0.0 {
                kept.push([a[0] + (b[0] - a[0]) * (top - a[1]) / (b[1] - a[1]), top]);
            }
        }
        (0..kept.len()).map(|i| { let (a, b) = (kept[i], kept[(i + 1) % kept.len()]); a[0] * b[1] - b[0] * a[1] }).sum::<f64>().abs() / 2.0
    }
}

/// What a round of this radius takes, where one that's `inward` in at some height takes this area there.
fn rounded(r: f64, area: impl Fn(f64) -> f64) -> f64 {
    const N: usize = 24;
    let h = FRAC_PI_2 / N as f64;
    (0..=N).map(|i| { let s = (i as f64 * h).sin(); (if i == 0 || i == N { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }) * area(r * (1.0 - s)) * r * s }).sum::<f64>() * h / 3.0
}

/// The same for a chamfer.
fn sloped(d: f64, area: impl Fn(f64) -> f64) -> f64 {
    const N: usize = 24;
    let h = d / N as f64;
    (0..=N).map(|i| (if i == 0 || i == N { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }) * area(i as f64 * h)).sum::<f64>() * h / 3.0
}

/// A block stands in the belt's side, and the straight side runs into the round one just behind its wall. The blend goes as
/// it would round the whole belt, and the wall is whole behind it.
#[test]
fn an_outline_that_joins_up_behind_a_wall() {
    // Round the other one the two ends pass each other, and each goes straight on to the wall, which takes a hair less.
    for (belt, within) in [(Belt { r: 5.0, at: [14.1, -4.4], s: 4.4 }, 2e-5), (Belt { r: 5.0, at: [16.0, -6.0], s: 3.0 }, 2e-4)] {
        let wall = 4.4;
        let with = |last: &str| {
            doc(&belt.sketch(), &format!(
                r#"{{"id":2,"name":"Plate","type":"extrude","sketch":1,"length":8,"mode":"new_body"}},
                {{"id":3,"name":"Block","type":"sketch","plane":{{"origin":[0,0,0],"z":[0,0,1],"x":[1,0,0]}},"regions":[{{"outer":{{"type":"rect","w":10,"h":6,"x":-3.2,"y":{wall}}}}}]}},
                {{"id":4,"name":"Add","type":"extrude","sketch":3,"length":8,"mode":"add"}}{last}"#
            ))
        };
        let whole = built(&mut with("")).0;
        let edges = r#""edges":{"between":["f2:end","f2:side.4"]}"#;
        let ring = |inward: f64| belt.below(0.0, wall) - belt.below(inward, wall);
        // Smaller ones end at the wall each on their own, before they'd meet.
        for size in [1.0, 1.5, 2.0] {
            for (kind, taken) in [("fillet", rounded(size, ring)), ("chamfer", sloped(size, ring))] {
                let name = if kind == "fillet" { "radius" } else { "distance" };
                let got = built(&mut with(&format!(r#",{{"id":5,"name":"Blend","type":"{kind}",{edges},"{name}":{size}}}"#))).0;
                assert!((whole - got - taken).abs() < within * taken, "{kind} {size}: took {} for {taken}", whole - got);
            }
        }
    }
}

/// A block on the plate touches its rim from inside at one point, right where the search for such a point looks first. The
/// round there once didn't close.
#[test]
fn a_block_that_touches_the_rim() {
    let belt = Belt { r: 5.0, at: [18.1, 6.4], s: 3.9 };
    let with = |last: &str| {
        doc(&belt.sketch(), &format!(
            r#"{{"id":2,"name":"Plate","type":"extrude","sketch":1,"length":8,"mode":"new_body"}},
            {{"id":3,"name":"Block","type":"sketch","plane":{{"origin":[0,0,2],"z":[0,0,1],"x":[1,0,0]}},"regions":[{{"outer":{{"type":"rect","w":10,"h":4,"x":-5,"y":0}}}}]}},
            {{"id":4,"name":"Add","type":"extrude","sketch":3,"length":12,"mode":"add"}}{last}"#
        ))
    };
    let whole = built(&mut with("")).0;
    let got = built(&mut with(r#",{"id":5,"name":"Round","type":"fillet","edges":{"between":["f2:end","f2:side.4"]},"radius":0.5}"#)).0;
    // All round, but for where the block stands on the rim, from y = 0 to 4 on the left.
    let half = |r: f64| (4.0 * (r * r - 16.0).sqrt() + r * r * (4.0 / r).asin()) / 2.0;
    let taken = rounded(0.5, |inward| belt.below(0.0, 1e3) - belt.below(inward, 1e3) - (half(5.0) - half(5.0 - inward)));
    assert!((whole - got - taken).abs() < 2e-5 * taken, "took {} for {taken}", whole - got);
}

/// Smooth edges picked beside sharp ones are left out, and the step says so. Alone they're refused.
#[test]
fn smooth_edges_picked_beside_sharp_ones() {
    let outline = [line(1, [0.0, 0.0], [22.0, 0.0]), r#"{"id":2,"type":"arc","center":[22,7],"radius":7,"start":[22,0],"end":[22,14]}"#.into(), line(3, [22.0, 14.0], [0.0, 14.0]), line(4, [0.0, 14.0], [0.0, 0.0])].join(",");
    let with = |blend: &str, edges: &str| doc(&outline, &format!(r#"{{"id":2,"name":"Plate","type":"extrude","sketch":1,"length":6,"mode":"new_body"}},{{"id":3,"name":"Blend",{blend},"edges":{edges}}}"#));
    let (smooth, other, sharp) = (r#"{"between":["f2:side.1","f2:side.2"]}"#, r#"{"between":["f2:side.2","f2:side.3"]}"#, r#"{"between":["f2:side.3","f2:side.4"]}"#);
    for blend in [r#""type":"fillet","radius":1"#, r#""type":"chamfer","distance":1"#, r#""type":"chamfer","distance":2,"distance2":1"#, r#""type":"fillet","radius":1,"rho":0.4"#] {
        let (alone, none) = built(&mut with(blend, sharp));
        assert!(none.is_empty(), "{none:?}");
        let (one, notes) = built(&mut with(blend, &format!(r#"{{"any":[{smooth},{sharp}]}}"#)));
        assert_eq!(one, alone, "{blend}");
        assert!(notes.len() == 1 && notes[0].contains("one of the edges it picks is smooth") && notes[0].contains("(22.0000, 0.0000, 3.0000)"), "{notes:?}");
        let (two, notes) = built(&mut with(blend, &format!(r#"{{"any":[{smooth},{sharp},{other}]}}"#)));
        assert_eq!(two, alone, "{blend}");
        assert!(notes.len() == 1 && notes[0].contains("2 of the edges it picks are smooth"), "{notes:?}");
        let why = refused(&mut with(blend, &format!(r#"{{"any":[{smooth},{other}]}}"#)));
        assert!(why.contains("smooth") || why.contains("tangent"), "{why}");
    }
}

/// A chamfer with two distances on an L's inward edge and the outward ones beside it is what they come to one after the
/// other, the inward one first, with any of them turned round.
#[test]
fn two_distances_where_inward_meets_outward() {
    let corners = [[0.0, 0.0], [30.0, 0.0], [30.0, 12.0], [14.0, 12.0], [14.0, 26.0], [0.0, 26.0]];
    let outline: Vec<String> = (0..6).map(|i| line(i + 1, corners[i], corners[(i + 1) % 6])).collect();
    let (up, top, other) = (r#"{"between":["f2:side.3","f2:side.4"]}"#, r#"{"between":["f2:end","f2:side.3"]}"#, r#"{"between":["f2:end","f2:side.4"]}"#);
    let with = |last: &str| doc(&outline.join(","), &format!(r#"{{"id":2,"name":"L","type":"extrude","sketch":1,"length":9,"mode":"new_body"}},{last}"#));
    let once = |edges: &str, more: &str| built(&mut with(&format!(r#"{{"id":3,"name":"C","type":"chamfer","edges":{{"any":[{edges}]}},"distance":2,"distance2":1{more}}}"#))).0;
    let after = |first: [u8; 2], rest: &str, then: [u8; 2]| {
        built(&mut with(&format!(
            r#"{{"id":3,"name":"A","type":"chamfer","edges":{up},"distance":{},"distance2":{}}},{{"id":4,"name":"B","type":"chamfer","edges":{{"any":[{rest}]}},"distance":{},"distance2":{}}}"#,
            first[0], first[1], then[0], then[1]
        ))).0
    };
    let near = |a: f64, b: f64| assert!((a - b).abs() < 1e-9, "{a} for {b}");
    near(once(&format!("{up},{top}"), ""), after([2, 1], top, [2, 1]));
    near(once(&format!("{up},{top}"), &format!(r#","flipped":{up}"#)), after([1, 2], top, [2, 1]));
    near(once(&format!("{up},{top}"), &format!(r#","flipped":{top}"#)), after([2, 1], top, [1, 2]));
    near(once(&format!("{top},{up},{other}"), ""), after([2, 1], &format!("{top},{other}"), [2, 1]));
    // The L is 5004 and the inward one fills in 9. The outward one takes a triangle of 1, and runs on to the filled-in slope: for
    // 14 along the wall and at the corner, and 10 where it ends on top.
    near(once(&format!("{up},{top}"), ""), 5004.0 + 9.0 - (14.0 + 14.0 + 10.0) / 3.0);
}

/// A belt round two circles, whose sides leave them a few ten-millionths of a radian off, as a solved sketch's do, and with a
/// last bit of one arc that's hardly there. The two sides' tubes are too nearly in line for Booleans, and the sliver is
/// shorter than its neighbours are out of line.
#[test]
fn a_belts_rim_is_rounded_past_a_sliver_at_a_slightly_kinked_joint() {
    let belt = |sliver: f64, off: f64, disc: bool| {
        let (big, small, apart) = (6.0f64, 5.0f64, 20.0f64);
        let a = ((big - small) / apart).acos();
        let at = |c: f64, r: f64, t: f64| format!("[{:?},{:?}]", c + r * t.cos(), r * t.sin());
        let d = at(0.0, big, -a - 0.5 * off);
        let outline = format!(
            r#"{{"type":"path","start":{d},"moves":[{{"arc_to":{},"center":[0,0],"ccw":false}},{{"arc_to":{},"center":[0,0],"ccw":false}},{{"line_to":{}}},{{"arc_to":{},"center":[{apart},0],"ccw":false}},{{"line_to":{d}}}]}}"#,
            at(0.0, big, a + off + sliver / big),
            at(0.0, big, a + off),
            at(apart, small, a - off),
            at(apart, small, -a + off),
        );
        let under = if disc {
            r#"{"id":3,"name":"Under","type":"sketch","plane":{"origin":[0,0,-3],"z":[0,0,1],"x":[1,0,0]},"regions":[{"outer":{"type":"circle","r":6}}]},
               {"id":4,"name":"Disc","type":"extrude","sketch":3,"length":3,"mode":"add"},"#
        } else {
            ""
        };
        let text = format!(
            r#"{{"format":"coreshape-document","version":1,"next_id":9,"features":[
            {{"id":1,"name":"S","type":"sketch","plane":{{"origin":[0,0,0],"z":[0,0,1],"x":[1,0,0]}},"regions":[{{"outer":{outline}}}]}},
            {{"id":2,"name":"Belt","type":"extrude","sketch":1,"length":4,"mode":"new_body"}},{under}
            {{"id":5,"name":"Rim","type":"fillet","edges":{{"between":["f2:end","f2:side.0"]}},"radius":1,"propagate":true}}]}}"#
        );
        let mut doc = Document::from_json(&json::parse(&text).unwrap()).unwrap();
        let o = doc.rebuild(None);
        assert_eq!(o.failed, None, "sliver {sliver}, off {off}, disc {disc}: {:?}", o.steps);
        validate(&o.bodies[0].body).unwrap_or_else(|e| panic!("{e:?}"));
        mass_properties(&o.bodies[0].body).volume
    };
    for disc in [false, true] {
        // Without a kink it's cylinders and tori, exactly.
        let exact = belt(1e-3, 0.0, disc);
        for sliver in [1.2e-6, 1.5e-6, 2e-6, 5e-6, 2e-5] {
            for off in [2e-7, -2e-7, 1e-6] {
                let v = belt(sliver, off, disc);
                assert!((v - exact).abs() < 1e-4, "sliver {sliver}, off {off}, disc {disc}: {v} isn't {exact}");
            }
        }
    }
}
