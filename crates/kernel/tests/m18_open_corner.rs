//! A shell opened at a face that a wall stands on: the wall comes down to the opening, and no further up than that.

use coreshape::boolean::{subtract, union};
use coreshape::build::{box_solid, cylinder};
use coreshape::mass::mass_properties;
use coreshape::math::{v3, Frame, Rng, Vec3};
use coreshape::tweak::{draft, shell};
use coreshape::validate::validate;
use coreshape::Body;

fn block(at: Vec3, size: Vec3, feature: u32) -> Body {
    box_solid(&Frame::new(at, Vec3::Z, Vec3::X), size.x, size.y, size.z, feature).unwrap()
}

/// The flat face facing up at a height.
fn top_at(body: &Body, z: f64) -> usize {
    let found: Vec<usize> = (0..body.faces.len())
        .filter(|&f| matches!(body.faces[f].surface, coreshape::Surface::Plane(_)))
        .filter(|&f| {
            let p = body.coedge_point(body.faces[f].loops[0][0], 0.5);
            (p.z - z).abs() < 1e-9 && body.faces[f].outward_normal(p).z > 1.0 - 1e-9
        })
        .collect();
    assert_eq!(found.len(), 1, "one face up at {z}");
    found[0]
}

fn volume(body: &Body) -> f64 {
    validate(body).unwrap();
    mass_properties(body).volume
}

fn hollow(body: &Body, open: &[f64], t: f64) -> f64 {
    let faces: Vec<usize> = open.iter().map(|&z| top_at(body, z)).collect();
    volume(&shell(body, &faces, t, 9).unwrap())
}

fn near(got: f64, want: f64, what: &str) {
    assert!((got - want).abs() < 1e-7 * want.abs().max(1.0), "{what}: {got}, not {want}");
}

#[test]
fn an_upright_on_a_foot() {
    let body = union(&block(Vec3::ZERO, v3(60.0, 30.0, 8.0), 1), &block(Vec3::ZERO, v3(8.0, 30.0, 58.0), 2)).unwrap();
    near(volume(&body), 60.0 * 30.0 * 8.0 + 8.0 * 30.0 * 50.0, "the whole part");
    for t in [1.0, 2.0, 3.0] {
        // The foot's hollow goes up to the opening, and the upright's on from there.
        let w = 30.0 - 2.0 * t;
        let hollowed = (60.0 - 2.0 * t) * w * (8.0 - t) + (8.0 - 2.0 * t) * w * (50.0 - t);
        near(hollow(&body, &[8.0], t), 26400.0 - hollowed, &format!("walls of {t}"));
    }
    near(hollow(&body, &[8.0], 2.0), 12672.0, "as worked out by hand");
    // With the upright's top open too, its hollow goes right through.
    near(hollow(&body, &[8.0, 58.0], 2.0), 12672.0 - 4.0 * 26.0 * 2.0, "both open");
    // Opened only at the upright's top, where nothing stands on it, it's what it always was.
    near(hollow(&body, &[58.0], 2.0), 26400.0 - 56.0 * 26.0 * 4.0 - 4.0 * 26.0 * 52.0, "the upright's top open");
}

#[test]
fn an_opening_with_several_walls_on_it() {
    // A channel between two uprights, and a tray's floor walled on all four sides.
    let foot = block(Vec3::ZERO, v3(60.0, 30.0, 8.0), 1);
    let one = union(&foot, &block(Vec3::ZERO, v3(8.0, 30.0, 28.0), 2)).unwrap();
    let two = union(&one, &block(v3(52.0, 0.0, 0.0), v3(8.0, 30.0, 28.0), 3)).unwrap();
    let t = 2.0;
    near(hollow(&two, &[8.0], t), volume(&two) - 56.0 * 26.0 * 6.0 - 2.0 * 4.0 * 26.0 * 18.0, "a channel");
    let tray = subtract(&block(Vec3::ZERO, v3(60.0, 40.0, 30.0), 1), &block(v3(8.0, 8.0, 8.0), v3(44.0, 24.0, 30.0), 2)).unwrap();
    // The rim's hollow is a ring 4 wide, up to 2 under the rim.
    let ring = 56.0 * 36.0 - 48.0 * 28.0;
    near(hollow(&tray, &[8.0], t), volume(&tray) - 56.0 * 36.0 * 6.0 - ring * 20.0, "a tray");
}

#[test]
fn round_and_slanted_walls_on_an_opening() {
    let plate = block(Vec3::ZERO, v3(60.0, 40.0, 8.0), 1);
    let boss = cylinder(&Frame::new(v3(30.0, 20.0, 0.0), Vec3::Z, Vec3::X), 9.0, 30.0, 2).unwrap();
    let body = union(&plate, &boss).unwrap();
    let pi = std::f64::consts::PI;
    let t = 2.0;
    near(hollow(&body, &[8.0], t), volume(&body) - 56.0 * 36.0 * 6.0 - pi * 49.0 * 20.0, "a round boss");

    // An upright whose side over the opening leans in or out. Its hollow follows that side, a wall's thickness square to it.
    let l = union(&block(Vec3::ZERO, v3(60.0, 30.0, 8.0), 1), &block(Vec3::ZERO, v3(12.0, 30.0, 38.0), 2)).unwrap();
    let side = (0..l.faces.len())
        .find(|&f| {
            let p = l.coedge_point(l.faces[f].loops[0][0], 0.5);
            l.faces[f].outward_normal(p).x > 0.99 && (l.face_aabb(f).max.x - 12.0).abs() < 1e-9
        })
        .unwrap();
    for degrees in [12.0f64, -12.0] {
        let a = degrees.to_radians();
        let body = draft(&l, &[side], Vec3::Z, v3(0.0, 0.0, 8.0), a).unwrap();
        // The side is at 12 - (z - 8) tan a, and the hollow's 2 / cos a short of it, from the opening up to 36.
        let at = |z: f64| 12.0 - (z - 8.0) * a.tan() - t / a.cos() - t;
        let hollowed = 56.0 * 26.0 * 6.0 + 26.0 * 28.0 * (at(8.0) + at(36.0)) / 2.0;
        near(hollow(&body, &[8.0], t), volume(&body) - hollowed, &format!("a side leaning {degrees} degrees"));
    }
}

#[test]
fn rounded_corners_between_the_walls() {
    // The tray again, with the upright corners of its pocket rounded: those rounds stand on the opening too.
    let tray = subtract(&block(Vec3::ZERO, v3(60.0, 40.0, 30.0), 1), &block(v3(8.0, 8.0, 8.0), v3(44.0, 24.0, 30.0), 2)).unwrap();
    let uprights: Vec<usize> = (0..tray.edges.len())
        .filter(|&e| {
            let (p, q) = (tray.vertices[tray.edges[e].v0], tray.vertices[tray.edges[e].v1]);
            (p.z - q.z).abs() > 20.0 && p.x > 1.0 && p.x < 59.0 && p.y > 1.0 && p.y < 39.0
        })
        .collect();
    assert_eq!(uprights.len(), 4);
    let body = coreshape::blend::fillet(&tray, &uprights, 5.0, 3).unwrap();
    let t = 2.0;
    // Seen from above, the hollow in the walls goes round a rectangle 48 by 28 whose corners are rounded by 7.
    let inner = 48.0 * 28.0 - (4.0 - std::f64::consts::PI) * 49.0;
    near(hollow(&body, &[8.0], t), volume(&body) - 56.0 * 36.0 * 6.0 - (56.0 * 36.0 - inner) * 20.0, "a tray with round corners");
}

/// Nothing within a wall's thickness of a face that stays may be hollowed out, and whatever's further in has to be.
#[test]
fn every_wall_is_as_thick_as_asked() {
    let mut rng = Rng::new(0x0C0);
    for case in 0..12 {
        let t = rng.range(0.8, 2.4);
        let (w, h) = (rng.range(6.0, 20.0), rng.range(12.0, 40.0));
        let (x, y) = (rng.range(0.0, 60.0 - w), rng.range(0.0, 10.0));
        let foot = block(Vec3::ZERO, v3(60.0, 30.0, 8.0), 1);
        let up = block(v3(x, y, 0.0), v3(w, 20.0, h), 2);
        let body = union(&foot, &up).unwrap();
        let done = shell(&body, &[top_at(&body, 8.0)], t, 9).unwrap();
        validate(&done).unwrap();
        let (outer, left) = (coreshape::boolean::classify::Index::new(&body), coreshape::boolean::classify::Index::new(&done));
        let inside = |i: &coreshape::boolean::classify::Index, p: Vec3| matches!(i.locate_in_body(p), coreshape::boolean::classify::BodyLoc::Inside);
        for _ in 0..400 {
            let p = v3(rng.range(0.0, 60.0), rng.range(0.0, 30.0), rng.range(0.0, h));
            if !inside(&outer, p) {
                assert!(!inside(&left, p), "case {case}: material outside the part at {p:?}");
                continue;
            }
            let hollow_foot = p.z < 8.0 && p.z > t && p.x > t && p.x < 60.0 - t && p.y > t && p.y < 30.0 - t;
            let hollow_up = p.z >= t && p.z < h - t && p.x > x + t && p.x < x + w - t && p.y > y + t && p.y < y + 20.0 - t;
            let edge = [p.z - 8.0, p.z - t, p.z - h + t, p.x - t, p.x - 60.0 + t, p.y - t, p.y - 30.0 + t, p.x - x - t, p.x - x - w + t, p.y - y - t, p.y - y - 20.0 + t];
            if edge.iter().any(|d| d.abs() < 1e-3) {
                continue;
            }
            assert_eq!(inside(&left, p), !(hollow_foot || hollow_up), "case {case}, walls of {t}: wrong at {p:?}");
        }
    }
}
