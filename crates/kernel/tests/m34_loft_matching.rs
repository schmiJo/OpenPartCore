//! Which place on one section of a loft goes with which on the next, checked by where the side edges run and by an integral
//! of the straight lines between the matched points, which uses nothing of the kernel's.

use coreshape::profile::{Profile, Seg, SegGeom, Wire};
use coreshape::spline::Spline;
use coreshape::*;
use std::f64::consts::PI;
use std::sync::Arc;

fn at(x: f64, y: f64, z: f64) -> Frame {
    Frame { origin: v3(x, y, z), ..Frame::WORLD }
}

/// A plane at a height, with its x turned by some degrees.
fn turned(z: f64, degrees: f64) -> Frame {
    let a = degrees.to_radians();
    Frame::new(v3(0.0, 0.0, z), Vec3::Z, v3(a.cos(), a.sin(), 0.0))
}

/// A plane tilted about y by some degrees.
fn tilted(x: f64, z: f64, degrees: f64) -> Frame {
    let a = degrees.to_radians();
    Frame::new(v3(x, 0.0, z), v3(a.sin(), 0.0, a.cos()), v3(a.cos(), 0.0, -a.sin()))
}

fn circle(r: f64) -> Profile {
    Profile::new(Wire::circle(v2(0.0, 0.0), r))
}

fn ellipse(a: f64, b: f64) -> Profile {
    let c = Spline::ellipse_arc(Vec3::ZERO, Vec3::X, Vec3::Y, a, b, 0.0, 2.0 * PI).unwrap();
    Profile::new(Wire { segs: vec![Seg { geom: SegGeom::Spline(Arc::new(c)), id: 0 }] })
}

fn rect(w: f64, h: f64) -> Profile {
    Profile::new(Wire::rect_centered(w, h))
}

/// A regular polygon with its first corner at some degrees.
fn polygon(n: usize, r: f64, degrees: f64) -> Profile {
    Profile::new(Wire::polygon(&corners(n, r, degrees)))
}

fn corners(n: usize, r: f64, degrees: f64) -> Vec<Vec2> {
    (0..n).map(|i| (degrees.to_radians() + 2.0 * PI * i as f64 / n as f64).sin_cos()).map(|(s, c)| v2(r * c, r * s)).collect()
}

fn build(sections: &[(&Profile, Frame)]) -> Body {
    let body = loft(sections, 1).unwrap();
    check(&body);
    body
}

fn check(body: &Body) {
    validate(body).unwrap();
    let mesh = tessellate(body, &TessParams::for_size(body.aabb().diagonal())).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);
    let (by_mesh, volume) = (mesh.volume(), mass_properties(body).volume);
    assert!((by_mesh - volume).abs() < 0.01 * volume, "mesh {by_mesh}, integrated {volume}");
}

/// The angles, in degrees and in order, that the side edges of a loft between two planes leave the first at and come into the
/// second at, each about that section's own middle.
fn runs(body: &Body, from: Frame, to: Frame) -> Vec<(f64, f64)> {
    let seen = |p: Vec3, f: Frame| {
        let v = p - f.origin;
        (v.dot(f.z).abs() < 1e-6).then(|| v.dot(f.y).atan2(v.dot(f.x)).to_degrees())
    };
    let mut out = Vec::new();
    for e in &body.edges {
        for (a, b) in [(e.v0, e.v1), (e.v1, e.v0)] {
            if let (Some(a), Some(b)) = (seen(body.vertices[a], from), seen(body.vertices[b], to)) {
                if from.origin.dist(to.origin) > 0.0 && (body.vertices[e.v0] - body.vertices[e.v1]).norm() > 1.0 && seen(body.vertices[e.v0], from) != seen(body.vertices[e.v1], from) {
                    out.push((a, b));
                }
            }
        }
    }
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    out
}

fn apart(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(360.0);
    d.min(360.0 - d)
}

/// Every side edge goes straight out: it's at the same angle at both ends. Gives how many there are.
fn straight_out(body: &Body, from: Frame, to: Frame) -> usize {
    let list = runs(body, from, to);
    for (a, b) in &list {
        assert!(apart(*a, *b) < 1e-6, "{list:?}");
    }
    list.len()
}

/// The volume between a polygon and a level circle or ellipse, `h` above it, whose corners go to the places at eccentric
/// angles `at`: at a share s of the height, the cut is the straight mix of the two outlines, so its area is a quadratic in s.
/// Between two places up to a quarter turn apart the tangent of the angle from halfway, halved, goes evenly, and further
/// apart that of the angle quartered.
fn ruled(polygon: &[Vec2], middle: Vec2, (a, b): (f64, f64), at: &[f64], h: f64) -> f64 {
    let n = polygon.len();
    let (mut under, mut mixed) = (0.0, 0.0);
    for i in 0..n {
        let (p, q) = (polygon[i], polygon[(i + 1) % n]);
        under += 0.5 * p.cross(q);
        let from = at[i].to_radians();
        let sweep = (at[(i + 1) % n].to_radians() - from).rem_euclid(2.0 * PI);
        let part = if sweep > PI / 2.0 + 1e-9 { 4.0 } else { 2.0 };
        let on = |u: f64| {
            let t = from + sweep / 2.0 + part * ((sweep / 2.0 / part).tan() * (2.0 * u - 1.0)).atan();
            v2(middle.x + a * t.cos(), middle.y + b * t.sin())
        };
        let steps = 40_000;
        for j in 0..steps {
            let (u0, u1) = (j as f64 / steps as f64, (j + 1) as f64 / steps as f64);
            mixed += 0.5 * p.lerp(q, 0.5 * (u0 + u1)).cross(on(u1) - on(u0));
        }
    }
    h / 3.0 * (under + mixed + PI * a * b)
}

fn close(got: f64, want: f64, to: f64) {
    assert!((got - want).abs() < to * want.abs(), "{got} against {want}");
}

#[test]
fn a_square_s_corners_go_straight_out_to_a_circle() {
    let (low, high) = (at(0.0, 0.0, 0.0), at(0.0, 0.0, 40.0));
    let square = [v2(-20.0, -20.0), v2(20.0, -20.0), v2(20.0, 20.0), v2(-20.0, 20.0)];
    let want = ruled(&square, v2(0.0, 0.0), (15.0, 15.0), &[-135.0, -45.0, 45.0, 135.0], 40.0);
    assert!((want - 45_096.0137).abs() < 1e-3, "{want}");
    let up = build(&[(&rect(40.0, 40.0), low), (&circle(15.0), high)]);
    assert_eq!(straight_out(&up, low, high), 4);
    close(mass_properties(&up).volume, want, 1e-9);
    // The other way up, and with the circle drawn from another place: the same solid.
    let down = build(&[(&circle(15.0), low), (&rect(40.0, 40.0), high)]);
    assert_eq!(straight_out(&down, low, high), 4);
    close(mass_properties(&down).volume, want, 1e-9);
    for degrees in [10.0, 45.0, 77.0] {
        let b = build(&[(&rect(40.0, 40.0), low), (&circle(15.0), turned(40.0, degrees))]);
        assert_eq!(straight_out(&b, low, high), 4);
        close(mass_properties(&b).volume, want, 1e-9);
    }
    // Its level cuts, against the straight mix of the two outlines.
    for share in [0.25, 0.5, 0.8] {
        let layer = box_solid(&at(-30.0, -30.0, 40.0 * share - 0.005), 60.0, 60.0, 0.01, 9).unwrap();
        let got = mass_properties(&coreshape::boolean::intersect(&up, &layer).unwrap()).volume / 0.01;
        let circle_area = PI * 225.0;
        let mixed = want * 3.0 / 40.0 - 1600.0 - circle_area;
        let s: f64 = share;
        close(got, 1600.0 * (1.0 - s).powi(2) + 2.0 * mixed * s * (1.0 - s) + circle_area * s * s, 1e-6);
    }
}

#[test]
fn polygons_go_straight_out_to_circles_and_ellipses() {
    let (low, high) = (at(0.0, 0.0, 0.0), at(0.0, 0.0, 30.0));
    let boxy = |w: f64, h: f64| vec![v2(-w, -h), v2(w, -h), v2(w, h), v2(-w, h)];
    let shapes = [boxy(30.0, 15.0), boxy(50.0, 2.0), corners(6, 20.0, 0.0), corners(6, 20.0, 17.0), corners(3, 22.0, 90.0), corners(3, 22.0, 5.0), corners(5, 20.0, 0.0)];
    for shape in &shapes {
        let p = Profile::new(Wire::polygon(shape));
        for (a, b) in [(9.0, 9.0), (12.0, 7.0), (6.0, 14.0)] {
            let top = if a == b { circle(a) } else { ellipse(a, b) };
            let body = build(&[(&p, low), (&top, high)]);
            assert_eq!(straight_out(&body, low, high), shape.len());
            // The ellipse's own angle at a place seen at the corner's.
            let places: Vec<f64> = shape.iter().map(|c| (c.y / b).atan2(c.x / a).to_degrees()).collect();
            close(mass_properties(&body).volume, ruled(shape, v2(0.0, 0.0), (a, b), &places, 30.0), 1e-8);
        }
    }
}

#[test]
fn off_centre_and_tilted_circles_are_met_at_the_corners_own_angles() {
    let low = at(0.0, 0.0, 0.0);
    for high in [at(12.0, -7.0, 40.0), tilted(5.0, 40.0, 30.0), tilted(40.0, 40.0, 90.0)] {
        let body = build(&[(&rect(20.0, 20.0), low), (&circle(8.0), high)]);
        assert_eq!(straight_out(&body, low, high), 4);
    }
    // Moved off to one side, a level cut has the same area as straight up.
    let volume = |x: f64| mass_properties(&build(&[(&rect(20.0, 20.0), low), (&circle(8.0), at(x, 0.0, 40.0))])).volume;
    close(volume(15.0), volume(0.0), 1e-9);
}

#[test]
fn a_loft_that_was_straight_already_is_as_it_was() {
    // These corners are where the circle was always cut.
    let (low, high) = (at(0.0, 0.0, 0.0), at(0.0, 0.0, 30.0));
    let body = build(&[(&polygon(4, 20.0, 0.0), low), (&circle(15.0), high)]);
    assert_eq!(straight_out(&body, low, high), 4);
    // Circles turned against each other are a cone all the same.
    for degrees in [0.0, 30.0, 100.0] {
        let body = build(&[(&circle(15.0), low), (&circle(9.0), turned(30.0, degrees))]);
        close(mass_properties(&body).volume, PI * 30.0 / 3.0 * (225.0 + 135.0 + 81.0), 1e-9);
    }
}

#[test]
fn holes_go_straight_out_too() {
    let (low, high) = (at(0.0, 0.0, 0.0), at(0.0, 0.0, 40.0));
    let square = |s: f64| vec![v2(-s, -s), v2(s, -s), v2(s, s), v2(-s, s)];
    let places = [-135.0, -45.0, 45.0, 135.0];
    let solid = |s: f64, r: f64| ruled(&square(s), v2(0.0, 0.0), (r, r), &places, 40.0);
    // A wall: a square ring to a round one.
    let below = rect(40.0, 40.0).with_hole(Wire::rect_centered(36.0, 36.0));
    let above = circle(15.0).with_hole(Wire::circle(v2(0.0, 0.0), 13.0));
    let wall = build(&[(&below, low), (&above, high)]);
    assert_eq!(straight_out(&wall, low, high), 8);
    close(mass_properties(&wall).volume, solid(20.0, 15.0) - solid(18.0, 13.0), 1e-8);
    // A round bore through a square loft stays a cone, though the outline turns by half a corner.
    let bored = |p: Profile| p.with_hole(Wire::circle(v2(0.0, 0.0), 4.0));
    let twisted = build(&[(&bored(rect(40.0, 40.0)), low), (&bored(rect(40.0, 40.0)), turned(40.0, 45.0))]);
    let plain = build(&[(&rect(40.0, 40.0), low), (&rect(40.0, 40.0), turned(40.0, 45.0))]);
    close(mass_properties(&plain).volume - mass_properties(&twisted).volume, PI * 16.0 * 40.0, 1e-8);
    // On a rectangle's ring, both sides of the wall meet the round end's places together.
    let below = rect(60.0, 30.0).with_hole(Wire::rect_centered(56.0, 26.0));
    let ring = build(&[(&below, low), (&above, high)]);
    let list = runs(&ring, low, high);
    assert_eq!(list.len(), 8);
    let corner = 0.5f64.atan().to_degrees();
    assert!(list.iter().all(|r| (r.1.abs() - corner).abs() < 1e-6 || (r.1.abs() - (180.0 - corner)).abs() < 1e-6), "{list:?}");
}

#[test]
fn a_smooth_section_between_two_others_doesn_t_turn_them() {
    let planes = [at(0.0, 0.0, 0.0), at(0.0, 0.0, 20.0), at(0.0, 0.0, 40.0)];
    let body = build(&[(&rect(40.0, 40.0), planes[0]), (&circle(13.0), planes[1]), (&rect(18.0, 18.0), planes[2])]);
    assert_eq!(straight_out(&body, planes[0], planes[2]), 4);
    // The nozzle demo's kind: a rectangle through a circle to an ellipse.
    let body = build(&[(&rect(40.0, 30.0), planes[0]), (&circle(13.0), planes[1]), (&ellipse(18.0, 12.0), planes[2])]);
    assert_eq!(straight_out(&body, planes[0], planes[2]), 4);
    // Where the two ends do turn, the one between turns by its share.
    let body = build(&[(&rect(40.0, 40.0), planes[0]), (&circle(13.0), planes[1]), (&polygon(4, 13.0, 20.0), planes[2])]);
    let list = runs(&body, planes[0], planes[2]);
    assert!(list.iter().all(|r| (apart(r.0, r.1) - 25.0).abs() < 1e-6) && list.len() == 4, "{list:?}");
}

#[test]
fn corners_run_to_a_rounded_rectangle_s_corners_and_its_joints_to_the_sides() {
    let (low, high) = (at(0.0, 0.0, 0.0), at(0.0, 0.0, 10.0));
    let rounded = Profile::new(Wire::rounded_rect(40.0, 30.0, 6.0));
    // One size: the flat sides stay flat, and each corner goes to where the way out to it crosses its round.
    let same = build(&[(&rect(40.0, 30.0), low), (&rounded, high)]);
    assert_eq!(straight_out(&same, low, high), 12);
    let flat = same.faces.iter().filter(|f| matches!(f.surface, Surface::Plane(_))).count();
    assert_eq!(flat, 6);
    // The cut at a share s of the height is the straight mix of the two outlines, whose area is a quadratic in s. All that
    // differs is at the corners: from (20, 9) up to the corner and on to (14, 15), against the round between the two, on
    // which the half angle's tangent goes evenly.
    let on = |u: f64| {
        let t = PI / 4.0 + 2.0 * ((PI / 8.0).tan() * (2.0 * u - 1.0)).atan();
        v2(14.0 + 6.0 * t.cos(), 9.0 + 6.0 * t.sin())
    };
    let (mut below, mut above) = (0.0, 1.0);
    for _ in 0..60 {
        let u = 0.5 * (below + above);
        *(if v2(20.0, 15.0).cross(on(u)) < 0.0 { &mut below } else { &mut above }) = u;
    }
    let (steps, mut mixed) = (20_000, 1200.0 - 2.0 * 6.0 * (20.0 + 15.0));
    for (from, to, u0, u1) in [(v2(20.0, 9.0), v2(20.0, 15.0), 0.0, below), (v2(20.0, 15.0), v2(14.0, 15.0), below, 1.0)] {
        for j in 0..steps {
            let share = |by: f64| (j as f64 + by) / steps as f64;
            let round = |x: f64| on(u0 + (u1 - u0) * x);
            mixed += 4.0 * 0.5 * from.lerp(to, share(0.5)).cross(round(share(1.0)) - round(share(0.0)));
        }
    }
    let got = mass_properties(&same).volume;
    close(got, 10.0 / 3.0 * (1200.0 + mixed + rounded.area()), 1e-9);
    let back = build(&[(&rounded, low), (&rect(40.0, 30.0), high)]);
    close(mass_properties(&back).volume, got, 1e-9);
    // To a circle, its joints go straight out.
    let round = build(&[(&rounded, low), (&circle(9.0), high)]);
    assert_eq!(straight_out(&round, low, high), 8);
}

#[test]
fn an_outline_that_turns_back_on_itself_goes_by_length() {
    let l = Profile::new(Wire::polygon(&[v2(0.0, 0.0), v2(40.0, 0.0), v2(40.0, 8.0), v2(8.0, 8.0), v2(8.0, 40.0), v2(0.0, 40.0)]));
    let body = build(&[(&l, at(-13.0, -13.0, 0.0)), (&circle(15.0), at(0.0, 0.0, 40.0))]);
    assert_eq!(body.faces.len(), 8);
}

#[test]
fn guides_hold_their_places_and_the_corners_between_go_straight() {
    // One guide up a corner, in the plane through it and the axis: the others go straight out as if it weren't there.
    let (low, high) = (at(0.0, 0.0, 0.0), at(0.0, 0.0, 40.0));
    let (square, round) = (rect(40.0, 40.0), circle(15.0));
    let half = 0.5f64.sqrt();
    let upright = Frame::new(Vec3::ZERO, v3(half, -half, 0.0), v3(half, half, 0.0));
    let line = coreshape::profile::PathBuilder::new(v2(20.0 / half, 0.0)).line_to(v2(15.0, 40.0)).open();
    let sections = [Section::Outline(&square, low), Section::Outline(&round, high)];
    let options = LoftOptions { guides: vec![(&line, upright)], ..Default::default() };
    let body = loft_through(&sections, &options, 1).unwrap();
    check(&body);
    assert_eq!(straight_out(&body, low, high), 4);
    let plain = build(&[(&square, low), (&round, high)]);
    // The guide goes straight, so the loft is the plain one, but for the pace it goes at.
    close(mass_properties(&body).volume, mass_properties(&plain).volume, 1e-3);
}

#[test]
fn a_ring_through_squares_and_circles_doesn_t_twist() {
    let (square, round) = (rect(6.0, 6.0), circle(3.0));
    let frames: Vec<Frame> = (0..7)
        .map(|k| {
            let (s, c) = (2.0 * PI * k as f64 / 7.0).sin_cos();
            Frame::new(v3(20.0 * c, 20.0 * s, 0.0), v3(-s, c, 0.0), v3(c, s, 0.0))
        })
        .collect();
    let sections: Vec<Section> = frames.iter().enumerate().map(|(k, f)| Section::Outline(if k % 2 == 0 { &square } else { &round }, *f)).collect();
    let body = loft_through(&sections, &LoftOptions { closed: true, ..Default::default() }, 1).unwrap();
    check(&body);
    // From the first section to the one half round, a circle: each edge at the angle it set off at.
    assert_eq!(straight_out(&body, frames[0], frames[3]), 8);
}

#[test]
fn a_start_says_where_an_edge_runs() {
    let (low, high) = (at(0.0, 0.0, 0.0), at(0.0, 0.0, 40.0));
    let (square, round) = (rect(40.0, 40.0), circle(15.0));
    let square_at = [v2(-20.0, -20.0), v2(20.0, -20.0), v2(20.0, 20.0), v2(-20.0, 20.0)];
    let sections = [Section::Outline(&square, low), Section::Outline(&round, high)];
    let with = |starts: Vec<Option<Vec3>>| loft_through(&sections, &LoftOptions { starts, ..Default::default() }, 1);
    let on = |degrees: f64| {
        let (s, c) = degrees.to_radians().sin_cos();
        v3(15.0 * c, 15.0 * s, 40.0)
    };
    // Where it goes by itself, nothing changes at all.
    let plain = loft_through(&sections, &LoftOptions::default(), 1).unwrap();
    let text = |b: &Body| coreshape::export::step::write_step(b, "m");
    assert_eq!(text(&with(vec![None, Some(on(45.0))]).unwrap()), text(&plain));
    assert_eq!(text(&with(vec![Some(v3(20.0, 20.0, 0.0)), Some(on(45.0))]).unwrap()), text(&plain));
    // Given on the circle alone, the nearest corner goes there, and given on both, the corner that's given.
    for (corner, degrees, turn) in [(None, 60.0, 15.0), (None, 20.0, -25.0), (Some(v3(20.0, 20.0, 0.0)), 100.0, 55.0), (Some(v3(20.0, -20.0, 0.0)), 0.0, 45.0)] {
        let body = with(vec![corner, Some(on(degrees))]).unwrap();
        check(&body);
        let list = runs(&body, low, high);
        assert!(list.len() == 4 && list.iter().all(|r| ((r.1 - r.0 + 180.0).rem_euclid(360.0) - 180.0 - turn).abs() < 1e-6), "{list:?}");
        let places: Vec<f64> = [-135.0, -45.0, 45.0, 135.0].iter().map(|a| a + turn).collect();
        close(mass_properties(&body).volume, ruled(&square_at, v2(0.0, 0.0), (15.0, 15.0), &places, 40.0), 1e-8);
    }
    // In the middle of a side, that side is cut there.
    let body = with(vec![Some(v3(20.0, 0.0, 0.0)), Some(on(0.0))]).unwrap();
    check(&body);
    assert_eq!(straight_out(&body, low, high), 5);
    // Corner to corner of two squares, a quarter further round than they'd go.
    let small = rect(20.0, 20.0);
    let two = [Section::Outline(&square, low), Section::Outline(&small, high)];
    let starts = vec![Some(v3(20.0, 20.0, 0.0)), Some(v3(-10.0, 10.0, 40.0))];
    let body = loft_through(&two, &LoftOptions { starts, ..Default::default() }, 1).unwrap();
    check(&body);
    assert!(runs(&body, low, high).iter().all(|r| (apart(r.0, r.1) - 90.0).abs() < 1e-9));
}

#[test]
fn holes_turn_with_a_start_and_a_wall_keeps_its_sides_together() {
    let (low, high) = (at(0.0, 0.0, 0.0), at(0.0, 0.0, 40.0));
    let below = rect(40.0, 40.0).with_hole(Wire::rect_centered(36.0, 36.0));
    let above = circle(15.0).with_hole(Wire::circle(v2(0.0, 0.0), 13.0));
    let (s, c) = 65f64.to_radians().sin_cos();
    let options = LoftOptions { starts: vec![None, Some(v3(15.0 * c, 15.0 * s, 40.0))], ..Default::default() };
    let body = loft_through(&[Section::Outline(&below, low), Section::Outline(&above, high)], &options, 1).unwrap();
    check(&body);
    let list = runs(&body, low, high);
    assert!(list.len() == 8 && list.iter().all(|r| ((r.1 - r.0).rem_euclid(360.0) - 20.0).abs() < 1e-6), "{list:?}");
}

#[test]
fn starts_that_can_t_be_are_refused() {
    let (low, high) = (at(0.0, 0.0, 0.0), at(0.0, 0.0, 40.0));
    let (square, round) = (rect(40.0, 40.0), circle(15.0));
    let sections = [Section::Outline(&square, low), Section::Outline(&round, high)];
    let why = |options: LoftOptions| loft_through(&sections, &options, 1).unwrap_err().to_string();
    let starts = |a, b| LoftOptions { starts: vec![a, b], ..Default::default() };
    let off = why(starts(None, Some(v3(0.0, 0.0, 40.0))));
    assert!(off.contains("section 1's start") && off.contains("15.0000 off"), "{off}");
    assert!(why(LoftOptions { starts: vec![Some(v3(20.0, 20.0, 0.0))], ..Default::default() }).contains("2 sections and starts for 1"));
    let line = coreshape::profile::PathBuilder::new(v2(20.0, 0.0)).line_to(v2(15.0, 40.0)).open();
    let upright = Frame::new(Vec3::ZERO, v3(0.0, -1.0, 0.0), Vec3::X);
    let guided = LoftOptions { guides: vec![(&line, upright)], ..starts(None, Some(v3(15.0, 0.0, 40.0))) };
    assert!(why(guided).contains("along with guides"));
    let point = [Section::Outline(&square, low), Section::Point(v3(0.0, 0.0, 40.0))];
    let refused = loft_through(&point, &starts(None, Some(v3(0.0, 0.0, 40.0))), 1).unwrap_err().to_string();
    assert!(refused.contains("is a point"), "{refused}");
    // A place given to three decimals is near enough.
    assert!(loft_through(&sections, &starts(None, Some(v3(10.607, 10.607, 40.0))), 1).is_ok());
}

/// An arc of more than a quarter turn is one smooth span: where a loft bends on its way, two would leave a crease up the side,
/// which shows as one that can't be moved.
#[test]
fn sides_through_several_sections_have_no_crease() {
    let triangle = Profile::new(Wire::polygon(&[v2(20.0, 0.0), v2(-10.0, 17.0), v2(-10.0, -17.0)]));
    let wide = rect(60.0, 45.0);
    let round = circle(14.0);
    let three = |a: &Profile, b: &Profile, c: &Profile| build(&[(a, at(0.0, 0.0, 0.0)), (b, at(0.0, 0.0, 44.0)), (c, at(0.0, 0.0, 80.0))]);
    let pulled = LoftOptions { start: LoftEnd::Normal(1.0), ..Default::default() };
    let sections = [Section::Outline(&triangle, at(0.0, 0.0, 0.0)), Section::Outline(&round, at(0.0, 0.0, 44.0))];
    for (name, body) in [
        ("a nozzle", three(&wide, &round, &ellipse(22.0, 15.4))),
        ("a triangle and back", three(&triangle, &round, &triangle)),
        ("circles to a triangle", three(&round, &circle(10.0), &triangle)),
        ("a triangle set off square", loft_through(&sections, &pulled, 1).unwrap()),
    ] {
        let mut sides = 0;
        for f in &body.faces {
            if let Surface::Free { patch, .. } = &f.surface {
                sides += 1;
                assert!(patch.moved_by(1e-3).is_ok(), "{name}: {:?}", patch.moved_by(1e-3).err());
            }
        }
        assert!(sides >= 3, "{name}");
        // The circle's pieces are still on the circle drawn.
        if name == "a triangle set off square" {
            let mut on_it = 0;
            for e in &body.edges {
                let points: Vec<Vec3> = (0..=20).map(|i| e.curve.eval(e.t0 + (e.t1 - e.t0) * i as f64 / 20.0)).collect();
                if points.iter().all(|p| (p.z - 44.0).abs() < 1e-9) {
                    on_it += 1;
                    assert!(points.iter().all(|p| (p.x.hypot(p.y) - 14.0).abs() < 1e-12), "{points:?}");
                }
            }
            assert_eq!(on_it, 3);
        }
    }
}
