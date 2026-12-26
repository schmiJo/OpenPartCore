//! Fillets and chamfers round an outline where a line leaves a circle it nearly touches, at a kink of a fraction of a degree
//! and up. What's left at each height is the same outline, moved in or out by a known way, so its volume is a formula and an
//! integral over the height, worked out here without the kernel.

use coreshape::blend::{chamfer_with, fillet_with, BlendOptions};
use coreshape::*;
use std::f64::consts::PI;

const R: f64 = 16.522789159038723;
const W: f64 = 26.903346306880984;
const HIGH: f64 = 20.0;

/// A half circle on the left and a rectangle on the right. The top line touches the circle; the bottom one is at a kink of `a`
/// degrees to it, which goes in, or out where `inward` is false. From `z` = `low`.
fn part(a: f64, inward: bool) -> Profile {
    let t = a.to_radians();
    let (x, y) = (if inward { R * t.sin() } else { -R * t.sin() }, -R * t.cos());
    Profile::new(PathBuilder::new(v2(x, y)).line_to(v2(W, y)).line_to(v2(W, R)).line_to(v2(0.0, R)).arc_to(v2(x, y), v2(0.0, 0.0), true).close())
}

/// The area inside that outline moved in by `d`, or out where `d` is negative, but for its right side, which stays.
fn area(a: f64, inward: bool, d: f64) -> f64 {
    let (r, h) = (R - d, R * a.to_radians().cos() - d);
    // What the circle has below the line, from the middle to where they cross.
    let x = (r * r - h * h).max(0.0).sqrt();
    let segment = (r * r * (x / r).asin() + x * (r * r - x * x).sqrt()) / 2.0 - h * x;
    PI * r * r / 2.0 + W * (r + h) + if inward { segment } else { -segment }
}

/// Twice `f`'s integral from 0 to `to`, by Gauss's rule on many short stretches, after moving the steep end out of the way.
fn integral(to: f64, f: impl Fn(f64) -> f64) -> f64 {
    let n = 400;
    let nodes = [(-0.7745966692414834, 5.0 / 9.0), (0.0, 8.0 / 9.0), (0.7745966692414834, 5.0 / 9.0)];
    // t = to * u^2 has no steep end at 0.
    (0..n)
        .flat_map(|i| nodes.iter().map(move |(x, w)| ((i as f64 + (x + 1.0) / 2.0) / n as f64, w / 2.0 / n as f64)))
        .map(|(u, w)| f(to * u * u) * to * 2.0 * u * w)
        .sum()
}

/// How far in a blend's surface is at `t` from the face the edge is on.
fn way_in(fillet: bool, size: f64, t: f64) -> f64 {
    if fillet {
        size - (size * size - (size - t) * (size - t)).max(0.0).sqrt()
    } else {
        size - t
    }
}

/// The edges at a height, by which side of the outline they're on: the arc's, the bottom line's and the top line's.
fn around(b: &Body, z: f64) -> [Vec<usize>; 3] {
    let mut out = [Vec::new(), Vec::new(), Vec::new()];
    for (i, e) in b.edges.iter().enumerate() {
        let (p, m, q) = (e.curve.eval(e.t0), e.eval_mid(), e.curve.eval(e.t1));
        if [p, m, q].iter().any(|p| (p.z - z).abs() > 1e-9) || m.x > W - 1e-6 || m.y.abs() > R + 1e-6 || m.x < -R - 1e-6 {
            continue;
        }
        let k = match e.curve {
            Curve::Circle { .. } => 0,
            _ if m.y < 0.0 => 1,
            _ => 2,
        };
        out[k].push(i);
    }
    out
}

fn blended(b: &Body, edges: &[usize], fillet: bool, size: f64, propagate: bool) -> Result<Body> {
    let options = BlendOptions { propagate };
    let done = if fillet { fillet_with(b, edges, size, options, 9) } else { chamfer_with(b, edges, size, options, 9) }?;
    validate(&done).unwrap();
    Ok(done)
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

/// A chamfer round a circle carried on past its end, to where it meets the other, isn't quite the cone it is before it, which
/// is a few hundredths of a cubic millimetre at the largest kinks.
fn near(a: f64, fillet: bool) -> f64 {
    if fillet || a < 5.0 {
        1e-5
    } else {
        0.02
    }
}

const KINKS: [f64; 9] = [0.1, 0.333, 0.6, 1.0, 3.0, 6.3, 14.0, 28.0, 50.0];

#[test]
fn round_a_kink_of_any_size() {
    let mut bad = Vec::new();
    for a in KINKS {
        for inward in [true, false] {
            let b = extrude(&part(a, inward), &Frame::WORLD, HIGH, 1).unwrap();
            let all = around(&b, HIGH).concat();
            for (fillet, size) in [(true, 0.5), (true, 3.0), (false, 0.5), (false, 3.0)] {
                let want = HIGH * area(a, inward, 0.0) - integral(size, |t| area(a, inward, 0.0) - area(a, inward, way_in(fillet, size, t)));
                match blended(&b, &all, fillet, size, true) {
                    Ok(done) if (volume(&done) - want).abs() < near(a, fillet) => {}
                    Ok(done) => bad.push(format!("{a} inward {inward} fillet {fillet} {size}: {} for {want}", volume(&done))),
                    Err(why) => bad.push(format!("{a} inward {inward} fillet {fillet} {size}: {why}")),
                }
            }
        }
    }
    assert!(bad.is_empty(), "{} of {}:\n{}", bad.len(), KINKS.len() * 8, bad.join("\n"));
}

/// The same outline standing on a plate, blended where they meet, which puts material on.
#[test]
fn round_a_kink_at_the_foot_of_a_boss() {
    let mut bad = Vec::new();
    for a in KINKS {
        for inward in [true, false] {
            // The plate ends with the boss's right side, so the blend runs out there.
            let plate = box_solid(&Frame { origin: v3(-40.0, -40.0, -10.0), ..Frame::WORLD }, 40.0 + W, 80.0, 10.0, 1).unwrap();
            let boss = extrude(&part(a, inward), &Frame { origin: v3(0.0, 0.0, -5.0), ..Frame::WORLD }, 5.0 + HIGH, 2).unwrap();
            let b = union(&plate, &boss).unwrap();
            let all = around(&b, 0.0).concat();
            for (fillet, size) in [(true, 0.5), (true, 3.0), (false, 3.0)] {
                let want = volume(&b) + integral(size, |t| area(a, inward, -way_in(fillet, size, t)) - area(a, inward, 0.0));
                match blended(&b, &all, fillet, size, true) {
                    Ok(done) if (volume(&done) - want).abs() < near(a, fillet) => {}
                    Ok(done) => bad.push(format!("{a} inward {inward} fillet {fillet} {size}: {} for {want}", volume(&done))),
                    Err(why) => bad.push(format!("{a} inward {inward} fillet {fillet} {size}: {why}")),
                }
            }
        }
    }
    assert!(bad.is_empty(), "{} of {}:\n{}", bad.len(), KINKS.len() * 6, bad.join("\n"));
}

/// Picked on one side of the kink only, whichever it is: it goes on round a slight one and stops square at others, and it stops
/// at any where it's not to follow.
#[test]
fn from_one_side_of_a_kink() {
    for a in KINKS.into_iter().filter(|a| *a < 40.0) {
        let b = extrude(&part(a, true), &Frame::WORLD, HIGH, 1).unwrap();
        let [arc, line, top] = around(&b, HIGH);
        for (fillet, size) in [(true, 3.0), (false, 3.0)] {
            // The section taken away, and how far its middle is from the corner, both ways.
            let (section, middle) = if fillet { (size * size * (1.0 - PI / 4.0), size * (10.0 - 3.0 * PI) / (12.0 - 3.0 * PI)) } else { (size * size / 2.0, size / 3.0) };
            let round = HIGH * area(a, true, 0.0) - integral(size, |t| area(a, true, 0.0) - area(a, true, way_in(fillet, size, t)));
            let arc_alone = section * (R - middle) * (PI + a.to_radians());
            let stops = volume(&b) - arc_alone - section * W;
            // The bottom line starts where it leaves the circle.
            let start = R * a.to_radians().sin();
            // At a kink large enough to end on, it ends along the circle's wall, which leans over it, and not square.
            let leaning = |d: f64| (R * R - (R * a.to_radians().cos() - d).powi(2)).sqrt() - start;
            let over = if a < 10.0 { 0.0 } else { integral(size, |t| { let w = way_in(fillet, size, t); (0..400).map(|k| leaning(w * (k as f64 + 0.5) / 400.0)).sum::<f64>() * w / 400.0 }) };
            let line_alone = volume(&b) - section * (W - start) + over;
            for from in [&arc, &top, &line] {
                // From the line, a larger kink stops it at its own end.
                let stops = if std::ptr::eq(from, &line) { line_alone } else { stops };
                let done = blended(&b, from, fillet, size, true).unwrap();
                let want = if a < 0.8 { round } else { stops };
                assert!((volume(&done) - want).abs() < 1e-5, "{a} {fillet}: {} for {want}", volume(&done));
            }
            let done = blended(&b, &arc, fillet, size, false).unwrap();
            assert!((volume(&done) - (volume(&b) - arc_alone)).abs() < 1e-5, "{a} {fillet} not following: {}", volume(&done));
            let done = blended(&b, &line, fillet, size, false).unwrap();
            assert!((volume(&done) - line_alone).abs() < 1e-5, "{a} {fillet} the line's not following: {} for {line_alone}", volume(&done));
        }
    }
}

/// Two straight edges of 20 mm that meet at a corner, along the top and at the foot, going out and in. The blend's width goes
/// round the corner in a mitre, so its volume is that of its section along both, and a piece of the corner's angle.
#[test]
fn two_straight_edges_meet_in_a_mitre_at_any_angle() {
    let mut bad = Vec::new();
    for turn in [2.0f64, 10.0, 30.0, 45.0, 60.0, 80.0, 90.0, 100.0, 120.0, 140.0] {
        let t = turn.to_radians();
        for s in [1.0, -1.0] {
            // From the left to the origin and on, turned towards or away from the body, which is 8 mm deep there.
            let (b, bis) = (v2(20.0 * t.cos(), s * 20.0 * t.sin()), v2(-s * (t / 2.0).sin(), (t / 2.0).cos()));
            let outline = [v2(-20.0, 0.0), v2(0.0, 0.0), b, b + v2(-s * t.sin(), t.cos()) * 8.0, bis * (8.0 / (t / 2.0).cos()), v2(-20.0, 8.0)];
            let Ok(top) = extrude(&Profile::new(Wire::polygon(&outline)), &Frame::WORLD, 10.0, 1) else { continue };
            let plate = box_solid(&Frame { origin: v3(-60.0, -60.0, -10.0), ..Frame::WORLD }, 120.0, 120.0, 10.0, 2).unwrap();
            let boss = extrude(&Profile::new(Wire::polygon(&outline)), &Frame { origin: v3(0.0, 0.0, -5.0), ..Frame::WORLD }, 15.0, 1).unwrap();
            for (part, z, out) in [(&top, 10.0, -s), (&union(&plate, &boss).unwrap(), 0.0, s)] {
                let edges: Vec<usize> = (0..part.edges.len()).filter(|&i| [v3(-10.0, 0.0, z), v3(b.x / 2.0, b.y / 2.0, z)].iter().any(|p| part.edges[i].eval_mid().dist(*p) < 1e-6)).collect();
                assert_eq!(edges.len(), 2);
                for fillet in [true, false] {
                    let r = 2.0;
                    let sums = [1, 2].map(|k| integral(r, |t| way_in(fillet, r, t).powi(k)));
                    let want = 40.0 * sums[0] + out * (t / 2.0).tan() * sums[1];
                    match blended(part, &edges, fillet, r, true) {
                        Ok(done) if ((volume(&done) - volume(part)).abs() - want).abs() < 1e-5 => {}
                        Ok(done) => bad.push(format!("{turn} {s} at {z}, fillet {fillet}: {} for {want}", (volume(&done) - volume(part)).abs())),
                        Err(why) => bad.push(format!("{turn} {s} at {z}, fillet {fillet}: {why}")),
                    }
                }
            }
        }
    }
    assert!(bad.is_empty(), "{}:\n{}", bad.len(), bad.join("\n"));
}

/// Round the whole foot of bosses with three to eight sides, and the top of a pocket of the same outline.
#[test]
fn round_the_foot_of_a_many_sided_boss() {
    for n in 3..=8 {
        let (rad, half) = (12.0, PI / n as f64);
        let outline: Vec<Vec2> = (0..n).map(|k| v2(rad * (2.0 * half * k as f64).cos(), rad * (2.0 * half * k as f64).sin())).collect();
        let plate = box_solid(&Frame { origin: v3(-30.0, -30.0, -10.0), ..Frame::WORLD }, 60.0, 60.0, 10.0, 1).unwrap();
        let prism = extrude(&Profile::new(Wire::polygon(&outline)), &Frame { origin: v3(0.0, 0.0, -5.0), ..Frame::WORLD }, 15.0, 2).unwrap();
        for part in [union(&plate, &prism).unwrap(), subtract(&plate, &prism).unwrap()] {
            let edges: Vec<usize> = (0..part.edges.len()).filter(|&i| { let m = part.edges[i].eval_mid(); m.z.abs() < 1e-9 && m.x.hypot(m.y) < 13.0 }).collect();
            assert_eq!(edges.len(), n);
            for (fillet, r) in [(true, 1.0), (true, 2.5), (false, 1.0), (false, 2.5)] {
                let round = 2.0 * n as f64 * rad * half.sin();
                let want = integral(r, |t| { let w = way_in(fillet, r, t); round * w + n as f64 * half.tan() * w * w });
                let done = blended(&part, &edges, fillet, r, true).unwrap();
                let got = (volume(&done) - volume(&part)).abs();
                // Each corner is cut along a traced curve, held to a tolerance of its own.
                assert!((got - want).abs() < 5e-6 * n as f64, "{n} sides, fillet {fillet} {r}: {got} for {want}");
            }
        }
    }
}
