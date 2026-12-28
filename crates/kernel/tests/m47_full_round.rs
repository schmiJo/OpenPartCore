//! Full rounds: a face replaced by a round tangent to it and to the faces either side.

use coreshape::boolean::boolean;
use coreshape::*;
use std::f64::consts::PI;

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn near(what: &str, got: f64, want: f64) {
    assert!((got - want).abs() < 1e-7 * want.abs(), "{what}: {got} for {want}");
}

/// The faces that a point on them and the way they face there pick out.
fn face(b: &Body, p: Vec3, n: Vec3) -> usize {
    let index: Vec<usize> = (0..b.faces.len()).filter(|f| b.faces[*f].surface.sdf(p).abs() < 1e-9 && b.faces[*f].outward_normal(p).dot(n) > 0.999).collect();
    assert_eq!(index.len(), 1, "{p:?}");
    index[0]
}

fn made(what: &str, b: &Body, s1: &[usize], m: &[usize], s2: &[usize]) -> Body {
    let out = full_round(b, s1, m, s2, 9).unwrap_or_else(|e| panic!("{what}: {e}"));
    validate(&out).unwrap_or_else(|e| panic!("{what}: {e:?}"));
    // The other way round it's the same.
    near(what, volume(&full_round(b, s2, m, s1, 9).unwrap()), volume(&out));
    out
}

fn at(x: f64, y: f64, z: f64) -> Frame {
    Frame { origin: v3(x, y, z), ..Frame::WORLD }
}

/// What two rounds of a square corner take off, per length.
fn two(r: f64) -> f64 {
    2.0 * r * r * (1.0 - PI / 4.0)
}

#[test]
fn ribs_and_slots() {
    let rib = box_solid(&Frame::WORLD, 40.0, 10.0, 20.0, 1).unwrap();
    let (a, m, b) = (face(&rib, v3(20.0, 0.0, 10.0), -Vec3::Y), face(&rib, v3(20.0, 5.0, 20.0), Vec3::Z), face(&rib, v3(20.0, 10.0, 10.0), Vec3::Y));
    let out = made("a rib", &rib, &[a], &[m], &[b]);
    near("a rib", volume(&out), 8000.0 - two(5.0) * 40.0);
    let new: Vec<_> = out.faces.iter().filter(|f| f.tag.feature == 9).collect();
    assert!(new.len() == 1 && matches!(new[0].surface, Surface::Cylinder { radius, .. } if (radius - 5.0).abs() < 1e-9));

    // Sides that lean toward each other: the ball in the corner between three lines.
    let wedge = extrude(&Profile::new(Wire::polygon(&[v2(0.0, 0.0), v2(20.0, 0.0), v2(14.0, 20.0), v2(6.0, 20.0)])), &Frame::WORLD, 30.0, 1).unwrap();
    let lean = v3(-20.0, 6.0, 0.0).normalized();
    let out = made("a wedge", &wedge, &[face(&wedge, v3(3.0, 10.0, 15.0), lean)], &[face(&wedge, v3(10.0, 20.0, 15.0), Vec3::Y)], &[face(&wedge, v3(17.0, 10.0, 15.0), v3(-lean.x, lean.y, 0.0))]);
    // Half the angle at either top corner has a tangent of r over half the width.
    let half = (PI - 20f64.atan2(6.0)) / 2.0;
    let r = 4.0 * half.tan();
    near("a wedge", volume(&out), 30.0 * (280.0 - 2.0 * (4.0 * r - r * r * (PI / 2.0 - half))));

    let slot = boolean(&box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap(), &box_solid(&at(0.0, 10.0, 8.0), 40.0, 8.0, 20.0, 2).unwrap(), BoolOp::Subtract).unwrap();
    let out = made("a slot", &slot, &[face(&slot, v3(20.0, 10.0, 15.0), Vec3::Y)], &[face(&slot, v3(20.0, 14.0, 8.0), Vec3::Z)], &[face(&slot, v3(20.0, 18.0, 15.0), -Vec3::Y)]);
    near("a slot", volume(&out), 24000.0 - 3840.0 + two(4.0) * 40.0);
}

#[test]
fn rims_all_the_way_round() {
    let tube = boolean(&cylinder(&Frame::WORLD, 20.0, 30.0, 1).unwrap(), &cylinder(&Frame::WORLD, 14.0, 30.0, 2).unwrap(), BoolOp::Subtract).unwrap();
    let walls = |r: f64| (0..tube.faces.len()).filter(|f| matches!(tube.faces[*f].surface, Surface::Cylinder { radius, .. } if radius == r)).collect::<Vec<_>>();
    let top: Vec<usize> = (0..tube.faces.len()).filter(|f| matches!(tube.faces[*f].surface, Surface::Plane(_)) && tube.faces[*f].outward_normal(v3(17.0, 0.0, 30.0)).z > 0.5).collect();
    // One half of either wall is enough, as the rest carries on from it.
    for (a, b) in [(walls(20.0), walls(14.0)), (walls(20.0)[..1].to_vec(), walls(14.0)[..1].to_vec())] {
        near("a tube", volume(&made("a tube", &tube, &a, &top, &b)), PI * 204.0 * 27.0 + PI * PI * 9.0 * 17.0);
    }
    // A tray with round corners, and one with sharp ones where the rounds meet in mitres.
    let outer = extrude(&Profile::new(Wire::rounded_rect(40.0, 30.0, 8.0)), &Frame::WORLD, 20.0, 1).unwrap();
    let tray = boolean(&outer, &extrude(&Profile::new(Wire::rounded_rect(32.0, 22.0, 4.0)), &at(0.0, 0.0, 5.0), 20.0, 2).unwrap(), BoolOp::Subtract).unwrap();
    let rim = face(&tray, v3(0.0, 13.0, 20.0), Vec3::Z);
    let of = |b: &Body, t: u32| (0..b.faces.len()).filter(|f| b.faces[*f].tag.feature == t && b.faces[*f].outward_normal(v3(0.0, 0.0, 10.0)).z.abs() < 0.5).collect::<Vec<_>>();
    near("a tray", volume(&tray) - volume(&made("a tray", &tray, &of(&tray, 1), &[rim], &of(&tray, 2))), two(2.0) * (2.0 * 38.0 + 12.0 * PI));
    let sharp = boolean(&box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap(), &box_solid(&at(4.0, 4.0, 5.0), 32.0, 22.0, 20.0, 2).unwrap(), BoolOp::Subtract).unwrap();
    let rim = face(&sharp, v3(20.0, 2.0, 20.0), Vec3::Z);
    // Each half's middle runs as far from the wall's middle, so together they're the length of that.
    near("a sharp tray", volume(&sharp) - volume(&made("a sharp tray", &sharp, &of(&sharp, 1), &[rim], &of(&sharp, 2))), two(2.0) * 2.0 * (36.0 + 26.0));
}

#[test]
fn a_rib_on_a_wall() {
    let plate = box_solid(&Frame::WORLD, 60.0, 40.0, 10.0, 1).unwrap();
    let wall = boolean(&plate, &box_solid(&at(0.0, 0.0, 10.0), 10.0, 40.0, 30.0, 2).unwrap(), BoolOp::Union).unwrap();
    let b = boolean(&wall, &box_solid(&at(10.0, 15.0, 10.0), 50.0, 6.0, 15.0, 3).unwrap(), BoolOp::Union).unwrap();
    let out = made("a rib", &b, &[face(&b, v3(35.0, 15.0, 18.0), -Vec3::Y)], &[face(&b, v3(35.0, 18.0, 25.0), Vec3::Z)], &[face(&b, v3(35.0, 21.0, 18.0), Vec3::Y)]);
    near("a rib", volume(&out), 24000.0 + 12000.0 + 4500.0 - two(3.0) * 50.0);
}

#[test]
fn what_it_refuses_says_why() {
    let why = |b: &Body, s1: usize, m: usize, s2: usize| full_round(b, &[s1], &[m], &[s2], 9).unwrap_err().to_string();
    let rib = box_solid(&Frame::WORLD, 40.0, 10.0, 20.0, 1).unwrap();
    let f = |b: &Body, p: Vec3, n: Vec3| face(b, p, n);
    let (a, m, b, foot) = (f(&rib, v3(20.0, 0.0, 10.0), -Vec3::Y), f(&rib, v3(20.0, 5.0, 20.0), Vec3::Z), f(&rib, v3(20.0, 10.0, 10.0), Vec3::Y), f(&rib, v3(20.0, 5.0, 0.0), -Vec3::Z));
    assert!(why(&rib, a, m, foot).contains("doesn't meet"));
    assert!(why(&rib, a, m, a).contains("two of its three"));
    assert!(full_round(&rib, &[a], &[], &[b], 9).unwrap_err().to_string().contains("in the middle"));
    // A side too low for the ball to touch.
    let low = box_solid(&Frame::WORLD, 40.0, 10.0, 4.0, 1).unwrap();
    let said = why(&low, f(&low, v3(20.0, 0.0, 2.0), -Vec3::Y), f(&low, v3(20.0, 5.0, 4.0), Vec3::Z), f(&low, v3(20.0, 10.0, 2.0), Vec3::Y));
    assert!(said.contains("past where that face ends"), "{said}");
    // Narrower at one end than at the other.
    let taper = extrude(&Profile::new(Wire::polygon(&[v2(0.0, 0.0), v2(40.0, 2.0), v2(40.0, 8.0), v2(0.0, 10.0)])), &Frame::WORLD, 20.0, 1).unwrap();
    let n = v3(2.0, -40.0, 0.0).normalized();
    let said = why(&taper, f(&taper, v3(20.0, 1.0, 10.0), n), f(&taper, v3(20.0, 5.0, 20.0), Vec3::Z), f(&taper, v3(20.0, 9.0, 10.0), v3(n.x, -n.y, 0.0)));
    assert!(said.contains("width changes"), "{said}");
    // An L's top, of which these two sides only have one leg between them.
    let ell = extrude(&Profile::new(Wire::polygon(&[v2(0.0, 0.0), v2(40.0, 0.0), v2(40.0, 10.0), v2(10.0, 10.0), v2(10.0, 30.0), v2(0.0, 30.0)])), &Frame::WORLD, 20.0, 1).unwrap();
    let said = why(&ell, f(&ell, v3(20.0, 0.0, 10.0), -Vec3::Y), f(&ell, v3(20.0, 5.0, 20.0), Vec3::Z), f(&ell, v3(20.0, 10.0, 10.0), Vec3::Y));
    assert!(said.contains("doesn't take up all"), "{said}");
}

/// The two halves of a full round just touch along the middle. In sizes that have no exact binary number the radius came out
/// a last digit too big now and then, and the round over the end of an ear was refused.
#[test]
fn ears_in_tenths_of_a_millimetre() {
    let side = Frame::new(v3(24.0, 0.0, 0.0), Vec3::X, Vec3::Y);
    let ear = |a: f64, b: f64| extrude(&Profile::new(Wire::polygon(&[v2(-4.0, a), v2(4.0, a), v2(4.0, b), v2(-4.0, b)])), &side, 20.0, 1).unwrap();
    let sizes = [(54.0, 70.0), (54.1, 70.3), (2.3, 9.9), (52.6, 59.7), (31.1, 50.8), (50.0, 60.6), (43.8, 60.9)];
    let more = (0..60).map(|k| (54.0 + k as f64 / 10.0, 70.3 + (k * 7 % 23) as f64 / 10.0));
    for (a, b) in sizes.into_iter().chain(more) {
        let (body, h) = (ear(a, b), b - a);
        let m = (a + b) / 2.0;
        let [low, end, high] = [(v3(30.0, 0.0, a), -Vec3::Z), (v3(44.0, 0.0, m), Vec3::X), (v3(30.0, 0.0, b), Vec3::Z)].map(|(p, n)| face(&body, p, n));
        let what = format!("an ear from {a} to {b}");
        let out = made(&what, &body, &[low], &[end], &[high]);
        assert_eq!(out.faces.len(), 6, "{what}");
        near(&what, volume(&out), 8.0 * (20.0 * h - two(h / 2.0)));
    }
}
