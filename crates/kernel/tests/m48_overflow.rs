//! Fillets told what to do where they run into an edge of a face beside their own.

use coreshape::boolean::{subtract, union};
use coreshape::*;
use std::f64::consts::PI;

fn at(x: f64, y: f64, z: f64) -> Frame {
    Frame { origin: v3(x, y, z), ..Frame::WORLD }
}

fn block(from: Vec3, size: Vec3, tag: u32) -> Body {
    box_solid(&at(from.x, from.y, from.z), size.x, size.y, size.z, tag).unwrap()
}

fn is_on(b: &Body, e: usize, p: Vec3) -> bool {
    b.edges[e].curve.closest(p, b.edges[e].t0, b.edges[e].t1).1 < 1e-6
}

fn edge_at(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).find(|&e| is_on(b, e, p)).unwrap()
}

fn has_edge_at(b: &Body, p: Vec3) -> bool {
    (0..b.edges.len()).any(|e| is_on(b, e, p))
}

fn told(b: &Body, p: Vec3, r: f64, overflow: Overflow) -> Result<Body> {
    let out = fillet_overflow(b, &[edge_at(b, p)], r, overflow, BlendOptions { propagate: true }, 9)?;
    validate(&out).unwrap();
    Ok(out)
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn close(got: f64, want: f64, tol: f64, what: &str) {
    assert!((got - want).abs() < tol, "{what}: {got} for {want}");
}

/// The mean of `f` over a stretch, in many small steps, times its length.
fn integral(from: f64, to: f64, f: impl Fn(f64) -> f64) -> f64 {
    const N: usize = 400_000;
    let h = (to - from) / N as f64;
    (0..N).map(|i| f(from + (i as f64 + 0.5) * h)).sum::<f64>() * h
}

/// What a round of radius `r` on a square edge takes, `down` from the top, up to `depth`.
fn corner_area(r: f64, depth: f64) -> f64 {
    integral(0.0, depth, |down| r - (r * r - (r - down) * (r - down)).max(0.0).sqrt())
}

#[test]
fn a_wall_too_short_along_a_straight_edge() {
    // A step 4 high on a wider block, its top edge and its foot, and a plate 4 thick.
    let step = union(&block(v3(0.0, 0.0, 0.0), v3(40.0, 30.0, 10.0), 1), &block(v3(0.0, 0.0, 10.0), v3(40.0, 15.0, 4.0), 2)).unwrap();
    let plate = block(v3(0.0, 0.0, 0.0), v3(40.0, 30.0, 4.0), 1);
    for r in [4.5, 5.0, 8.0, 12.0] {
        let moved = 40.0 * corner_area(r, 4.0);
        // With the edge kept, the round goes through it and touches the top: a circle round (r, r) moved in until it does.
        let half = (r * r - (r - 4.0) * (r - 4.0)).sqrt();
        let kept = 40.0 * integral(0.0, 4.0, |down| half - (r * r - (r - down) * (r - down)).max(0.0).sqrt());
        for (body, edge, far, sign) in [
            (&step, v3(20.0, 15.0, 14.0), v3(20.0, 15.0, 10.0), -1.0),
            (&step, v3(20.0, 15.0, 10.0), v3(20.0, 15.0, 14.0), 1.0),
            (&plate, v3(20.0, 0.0, 4.0), v3(20.0, 0.0, 0.0), -1.0),
        ] {
            let what = format!("radius {r} at {edge:?}");
            let out = told(body, edge, r, Overflow::Move).unwrap();
            close(volume(&out), volume(body) + sign * moved, 1e-4, &what);
            assert!(!has_edge_at(&out, far), "{what}");
            let out = told(body, edge, r, Overflow::Keep).unwrap();
            // The far edge is where it was, and that's what a plain fillet does.
            assert!(has_edge_at(&out, far), "{what}");
            close(volume(&out), volume(&fillet(body, &[edge_at(body, edge)], r, 9).unwrap()), 1e-12, &what);
            close(volume(&out), volume(body) + sign * kept, 1e-3, &what);
        }
    }
}

#[test]
fn a_wall_too_short_round_a_rim() {
    // A disc 4 thick and a hole through a plate 4 thick: at a depth, the round has moved in, or out, by so much.
    let disc = cylinder(&at(0.0, 0.0, 0.0), 20.0, 4.0, 1).unwrap();
    let holed = subtract(&block(v3(-30.0, -30.0, 0.0), v3(60.0, 60.0, 4.0), 1), &cylinder(&at(0.0, 0.0, -1.0), 10.0, 6.0, 2).unwrap()).unwrap();
    for r in [5.0, 8.0] {
        let gone = |down: f64| r - (r * r - (r - down) * (r - down)).sqrt();
        let less = integral(0.0, 4.0, |down| PI * (400.0 - (20.0 - gone(down)).powi(2)));
        let out = told(&disc, v3(12.0, 16.0, 4.0), r, Overflow::Move).unwrap();
        close(volume(&out), volume(&disc) - less, 1e-4, "a disc");
        let less = integral(0.0, 4.0, |down| PI * ((10.0 + gone(down)).powi(2) - 100.0));
        let out = told(&holed, v3(6.0, 8.0, 4.0), r, Overflow::Move).unwrap();
        close(volume(&out), volume(&holed) - less, 1e-4, "a hole");
    }
}

#[test]
fn a_hole_near_the_edge() {
    let drilled = |y: f64| subtract(&block(v3(0.0, 0.0, 0.0), v3(40.0, 30.0, 20.0), 1), &cylinder(&at(20.0, y, -1.0), 3.0, 30.0, 2).unwrap()).unwrap();
    for (y, r) in [(6.0, 4.0), (6.0, 5.0), (6.0, 5.9), (5.0, 2.5), (8.0, 7.0)] {
        let body = drilled(y);
        let rim = v3(20.0, y - 3.0, 20.0);
        // Moved: what the round takes, less what was the hole's already.
        let out = told(&body, v3(1.0, 0.0, 20.0), r, Overflow::Move).unwrap();
        let taken = integral(0.0, r, |x| {
            let hole = 2.0 * (9.0 - (x - y) * (x - y)).max(0.0).sqrt();
            (r - (r * r - (r - x) * (r - x)).sqrt()) * (40.0 - hole)
        });
        close(volume(&out), volume(&body) - taken, 1e-3, &format!("a hole at {y} cut by a round of {r}"));
        assert!(!has_edge_at(&out, rim));
        // Kept: the ball touches the wall, so its center is r in, and nearer the hole it's as high as leaves it r from the rim.
        let out = told(&body, v3(1.0, 0.0, 20.0), r, Overflow::Keep).unwrap();
        assert!(has_edge_at(&out, rim) && has_edge_at(&out, v3(20.0, y + 3.0, 20.0)));
        let center = |x: f64| {
            let rho = (x - 20.0).hypot(r - y);
            let over = if rho < 3.0 { (r * r - (3.0 - rho) * (3.0 - rho)).sqrt() } else { r };
            v3(x, r, 20.0 - over)
        };
        let mesh = tessellate(&out, &TessParams::for_size(40.0)).unwrap();
        let mut looked = 0;
        for f in out.faces.iter().filter(|f| f.tag.feature == 9) {
            for p in mesh.positions.iter().copied().filter(|p| f.surface.sdf(*p).abs() < 1e-5 && p.y < r && p.z > 20.0 - r && p.x > 1.0 && p.x < 39.0) {
                let far = |x: f64| center(x).dist(p);
                let near = (0..=4000).map(|k| p.x - 4.0 + k as f64 * 0.002).map(far).fold(f64::MAX, f64::min);
                close(near, r, 1e-3, &format!("the ball of {r} by a hole at {y}, at {p:?}"));
                looked += 1;
            }
        }
        assert!(looked > 20, "{looked}");
    }
}

#[test]
fn a_boss_that_a_plate_ends_beside() {
    // A boss of radius 6, 2 from the plate's side. Moved, the side rises to the round; kept, the round stays under the rim.
    let body = union(&block(v3(0.0, 0.0, 0.0), v3(40.0, 30.0, 10.0), 1), &cylinder(&at(20.0, 8.0, 10.0), 6.0, 15.0, 2).unwrap()).unwrap();
    for r in [3.0, 4.0] {
        let out = told(&body, v3(20.0, 14.0, 10.0), r, Overflow::Move).unwrap();
        let more = integral(6.0, 6.0 + r, |rho| {
            let round = if rho <= 8.0 { 2.0 * PI } else { 2.0 * PI - 2.0 * (8.0 / rho).acos() };
            (r - (r * r - (6.0 + r - rho).powi(2)).max(0.0).sqrt()) * rho * round
        });
        close(volume(&out), volume(&body) + more, 1e-3, &format!("radius {r}"));
        assert!(!has_edge_at(&out, v3(20.0, 0.0, 10.0)));
        let kept = told(&body, v3(20.0, 14.0, 10.0), r, Overflow::Keep).unwrap();
        assert!(has_edge_at(&kept, v3(20.0, 0.0, 10.0)));
        assert!(volume(&kept) < volume(&out));
    }
}

#[test]
fn nothing_in_the_way_makes_no_difference() {
    let body = block(v3(0.0, 0.0, 0.0), v3(40.0, 30.0, 20.0), 1);
    for p in [v3(20.0, 0.0, 20.0), v3(0.0, 0.0, 10.0)] {
        let plain = fillet(&body, &[edge_at(&body, p)], 3.0, 9).unwrap();
        for overflow in [Overflow::Keep, Overflow::Move] {
            assert_eq!(format!("{:?}", told(&body, p, 3.0, overflow).unwrap()), format!("{plain:?}"));
        }
    }
}

#[test]
fn what_it_refuses() {
    // A pocket's corners, which the ball would have to go round.
    let pocket = subtract(&block(v3(0.0, 0.0, 0.0), v3(40.0, 30.0, 20.0), 1), &block(v3(15.0, 3.0, 15.0), v3(10.0, 30.0, 10.0), 2)).unwrap();
    let why = told(&pocket, v3(1.0, 0.0, 20.0), 4.0, Overflow::Keep).unwrap_err().to_string();
    assert!(why.contains("stay as it is"), "{why}");
    assert!(told(&pocket, v3(1.0, 0.0, 20.0), 4.0, Overflow::Move).is_ok());
}

fn chamfered(b: &Body, p: Vec3, d: f64, overflow: Overflow) -> Result<Body> {
    let out = chamfer_overflow(b, &[edge_at(b, p)], d, overflow, BlendOptions { propagate: true }, 9)?;
    validate(&out).unwrap();
    Ok(out)
}

/// A chamfer wider than the wall beside it is high. Giving way, it stays at 45 degrees and the face past the wall is carried on
/// to it; kept, it goes to the wall's far edge. Without being told, it stays at 45 degrees.
#[test]
fn a_chamfer_wider_than_its_wall() {
    let h = 4.0;
    let step = union(&block(v3(0.0, 0.0, 0.0), v3(40.0, 30.0, 10.0), 1), &block(v3(0.0, 0.0, 10.0), v3(40.0, 15.0, h), 2)).unwrap();
    let plate = block(v3(0.0, 0.0, 0.0), v3(40.0, 30.0, h), 1);
    for d in [4.5, 6.0, 9.0] {
        let (moved, kept) = (40.0 * (d * h - h * h / 2.0), 40.0 * d * h / 2.0);
        let foot = v3(20.0, 15.0, 10.0);
        let top = v3(20.0, 30.0, h);
        close(volume(&chamfered(&step, foot, d, Overflow::Move).unwrap()) - volume(&step), moved, 1e-8, "foot of a step");
        close(volume(&chamfered(&step, foot, d, Overflow::Keep).unwrap()) - volume(&step), kept, 1e-8, "foot of a step, kept");
        close(volume(&plate) - volume(&chamfered(&plate, top, d, Overflow::Move).unwrap()), moved, 1e-8, "edge of a plate");
        close(volume(&plate) - volume(&chamfered(&plate, top, d, Overflow::Keep).unwrap()), kept, 1e-8, "edge of a plate, kept");
    }
    // Round a boss, by its area at each height.
    let boss = union(&block(v3(-30.0, -30.0, 0.0), v3(60.0, 60.0, 10.0), 1), &cylinder(&at(0.0, 0.0, 10.0), 8.0, h, 2).unwrap()).unwrap();
    for d in [4.5, 7.0] {
        let want = integral(0.0, h, |z| PI * ((8.0 + d - z).powi(2) - 64.0));
        close(volume(&chamfered(&boss, v3(8.0, 0.0, 10.0), d, Overflow::Move).unwrap()) - volume(&boss), want, 1e-5, "foot of a boss");
    }
    // Where nothing's in the way, all three are the same.
    let small = volume(&chamfer(&step, &[edge_at(&step, v3(20.0, 15.0, 10.0))], 2.0, 9).unwrap());
    for overflow in [Overflow::Keep, Overflow::Move] {
        assert_eq!(volume(&chamfered(&step, v3(20.0, 15.0, 10.0), 2.0, overflow).unwrap()), small);
    }
}

/// The same with two distances, one along the low wall and one across: as told by the slope they give, whichever is first.
#[test]
fn a_chamfer_with_two_distances_past_its_wall() {
    let h = 4.0;
    // `up` along the wall that has the point `on`, and `across` along the other.
    let two = |b: &Body, p: Vec3, on: Vec3, up: f64, across: f64| -> Result<Body> {
        let e = edge_at(b, p);
        let first = first_faces(b, &[e], &[]).unwrap().iter().find(|f| f.0 == e).unwrap().1;
        let walls_first = {
            let n = b.faces[first].outward_normal(p);
            n.dot(on - p).abs() < 1e-9
        };
        let (first, second) = if walls_first { (up, across) } else { (across, up) };
        let options = BlendOptions { propagate: true };
        let out = chamfer_two_moving(b, &[e], &TwoDistances { first, second, turned: vec![] }, options, 9)?;
        validate(&out).unwrap();
        // Turned round with its distances the other way it's the same.
        let again = chamfer_two_moving(b, &[e], &TwoDistances { first: second, second: first, turned: vec![e] }, options, 9)?;
        close(volume(&again), volume(&out), 1e-9, "turned round");
        assert!(chamfer_two(b, &[e], &TwoDistances { first, second, turned: vec![] }, options, 9).is_err());
        Ok(out)
    };
    let step = union(&block(v3(0.0, 0.0, 0.0), v3(40.0, 30.0, 10.0), 1), &block(v3(0.0, 0.0, 10.0), v3(40.0, 15.0, h), 2)).unwrap();
    let plate = block(v3(0.0, 0.0, 0.0), v3(40.0, 30.0, h), 1);
    let ledge = union(&block(v3(0.0, 0.0, 0.0), v3(40.0, 5.0, 20.0), 1), &block(v3(0.0, 5.0, 0.0), v3(40.0, h, 10.0), 2)).unwrap();
    let boss = union(&block(v3(-30.0, -30.0, 0.0), v3(60.0, 60.0, 10.0), 1), &cylinder(&at(0.0, 0.0, 10.0), 8.0, h, 2).unwrap()).unwrap();
    let disc = cylinder(&at(0.0, 0.0, 0.0), 20.0, h, 1).unwrap();
    for (up, across) in [(4.5, 9.0), (6.0, 2.0), (9.0, 5.0), (12.0, 12.5)] {
        // How far across the bevel still is, `z` along the low wall.
        let back = |z: f64| across * (1.0 - z / up);
        let area = across * h * (2.0 - h / up) / 2.0;
        close(volume(&two(&step, v3(20.0, 15.0, 10.0), v3(20.0, 15.0, 12.0), up, across).unwrap()) - volume(&step), 40.0 * area, 1e-8, "foot of a step");
        close(volume(&plate) - volume(&two(&plate, v3(20.0, 30.0, h), v3(20.0, 30.0, 1.0), up, across).unwrap()), 40.0 * area, 1e-8, "edge of a plate");
        if across < 10.0 {
            close(volume(&two(&ledge, v3(20.0, 5.0, 10.0), v3(20.0, 7.0, 10.0), up, across).unwrap()) - volume(&ledge), 40.0 * area, 1e-8, "along a ledge");
        }
        let want = integral(0.0, h, |z| PI * ((8.0 + back(z)).powi(2) - 64.0));
        close(volume(&two(&boss, v3(0.0, 8.0, 10.0), v3(0.0, 8.0, 12.0), up, across).unwrap()) - volume(&boss), want, 1e-5, "foot of a boss");
        let want = integral(0.0, h, |z| PI * (400.0 - (20.0 - back(z)).powi(2)));
        close(volume(&disc) - volume(&two(&disc, v3(0.0, 20.0, h), v3(0.0, 20.0, 1.0), up, across).unwrap()), want, 1e-5, "rim of a disc");
    }
    // Round a plate's whole top, with its corners: smaller by as much on every side at each height.
    let rim = plate.edges_where(|e, _| (plate.edge_midpoint(e).z - h).abs() < 1e-9);
    let top = first_faces(&plate, &rim, &[]).unwrap().iter().all(|f| plate.faces[f.1].outward_normal(v3(20.0, 15.0, h)).z > 0.5);
    assert!(top);
    let out = chamfer_two_moving(&plate, &rim, &TwoDistances { first: 5.0, second: 7.0, turned: vec![] }, BlendOptions { propagate: true }, 9).unwrap();
    validate(&out).unwrap();
    let want = integral(0.0, h, |z| (40.0 - 10.0 * (1.0 - z / 7.0)) * (30.0 - 10.0 * (1.0 - z / 7.0)));
    close(volume(&out), want, 1e-5, "a plate's whole top");
}

/// An ear whose flat sides run smoothly into its round tip, lower than the round at its foot. The ball rolls on and touches the
/// tip's round.
#[test]
fn a_ball_rolls_on_over_a_smooth_edge() {
    let plate = block(v3(-30.0, -10.0, -5.0), v3(60.0, 20.0, 5.0), 1);
    let (w, t) = (6.0, 4.0);
    for (h, r) in [(3.0, 5.0), (2.0, 6.0), (4.5, 5.0)] {
        // Its outline in x and z, along y.
        let up = Frame { origin: v3(0.0, t / 2.0, -1.0), x: v3(1.0, 0.0, 0.0), y: v3(0.0, 0.0, 1.0), z: v3(0.0, -1.0, 0.0) };
        let tip = v2(0.0, h + 1.0);
        let outline = PathBuilder::new(v2(-w, 0.0)).line_to(v2(w, 0.0)).line_to(v2(w, h + 1.0)).arc_to(v2(-w, h + 1.0), tip, true).close();
        let part = union(&plate, &extrude(&Profile::new(outline), &up, t, 2).unwrap()).unwrap();
        let foot = v3(w, 0.0, 0.0);
        let moved = told(&part, foot, r, Overflow::Move).unwrap();
        // The ball's middle is r over the plate and r outside the tip, and they touch on the line between the two middles.
        let x = ((w + r).powi(2) - (h - r).powi(2)).sqrt();
        let top = r + (h - r) * r / (w + r);
        let side = |z: f64| if z < h { w } else { (w * w - (z - h) * (z - h)).sqrt() };
        let want = t * integral(0.0, top, |z| x - (r * r - (z - r) * (z - r)).max(0.0).sqrt() - side(z));
        close(volume(&moved) - volume(&part), want, 1e-4, "ball on a tip");
        // Without being told it stops at that edge, which stays.
        let plain = fillet(&part, &[edge_at(&part, foot)], r, 9).unwrap();
        assert!(volume(&plain) < volume(&moved) - 1e-3);
    }
}

/// A floor that goes over a round into a ramp, with a slot cut down to the floor. Its walls run out to nothing along the round,
/// and there the chamfer ends on the floor. It takes off what it does with a deeper slot, where it fits all the way, above the
/// floor. The slot's end is round, which makes its rim an ellipse, or square.
#[test]
fn a_chamfer_runs_out_with_its_wall() {
    for (lean, bend, wide, d, round) in [(45.0f64, 8.0, 12.0, 1.2, true), (30.0, 10.0, 9.0, 0.8, true), (55.0, 7.0, 14.0, 1.0, true), (45.0, 8.0, 12.0, 1.2, false), (35.0, 12.0, 8.0, 0.5, true), (40.0, 6.0, 10.0, 1.5, true), (14.0, 9.0, 10.0, 1.2, true), (8.0, 9.0, 10.0, 1.2, true)] {
        let (s, c) = lean.to_radians().sin_cos();
        let (x, z) = (bend * s, bend * (1.0 - c));
        let up = 14.0;
        let far = x + (up - z) * c / s;
        // Seen from the front, extruded back.
        let front = Frame { origin: v3(0.0, 40.0, 0.0), x: v3(1.0, 0.0, 0.0), y: v3(0.0, 0.0, 1.0), z: v3(0.0, -1.0, 0.0) };
        let outline = PathBuilder::new(v2(-20.0, -8.0)).line_to(v2(far + 12.0, -8.0)).line_to(v2(far + 12.0, up)).line_to(v2(far, up)).line_to(v2(x, z)).arc_to(v2(0.0, 0.0), v2(0.0, bend), false).line_to(v2(-20.0, 0.0)).close();
        let ramp = extrude(&Profile::new(outline), &front, 40.0, 1).unwrap();
        let slot = |floor: f64| {
            let (a, b, end) = (20.0 - wide / 2.0, 20.0 + wide / 2.0, x + 1.5);
            let path = PathBuilder::new(v2(-30.0, a)).line_to(v2(end, a));
            let path = if round { path.arc_to(v2(end, b), v2(end, 20.0), true) } else { path.line_to(v2(end, b)) };
            let hole = extrude(&Profile::new(path.line_to(v2(-30.0, b)).close()), &at(0.0, 0.0, floor), 30.0, 2).unwrap();
            subtract(&ramp, &hole).unwrap()
        };
        let (part, deep) = (slot(0.0), slot(-3.0));
        let on = v3(x + 0.75, 20.0 - wide / 2.0, z + 0.75 * s / c);
        let all = |b: &Body| if round { vec![edge_at(b, on)] } else { vec![edge_at(b, on), edge_at(b, v3(x + 1.5, 20.0, z + 1.5 * s / c)), edge_at(b, v3(x + 0.75, 20.0 + wide / 2.0, z + 0.75 * s / c))] };
        let whole = chamfer(&deep, &all(&deep), d, 9).unwrap();
        let over = intersect(&subtract(&deep, &whole).unwrap(), &block(v3(-50.0, -50.0, 0.0), v3(150.0, 150.0, 60.0), 3)).unwrap();
        let ours = chamfer(&part, &all(&part), d, 9);
        if lean < 10.0 {
            // The wall is lower than the chamfer all along.
            assert!(ours.unwrap_err().to_string().contains("doesn't fit"));
            continue;
        }
        let out = ours.unwrap();
        validate(&out).unwrap();
        close(volume(&part) - volume(&out), volume(&over), 1e-5, &format!("{lean} {bend} {wide} {d} {round}"));
    }
}

/// The same where the ramp meets the floor in a sharp crease, at a slant, and the wall is lower than the chamfer from part of the
/// way round the slot's end on. It takes off what it does where the ramp goes on down with no floor there, above the floor.
#[test]
fn a_chamfer_comes_down_to_the_floor_past_a_smooth_edge() {
    for (slope, past, wide, d) in [(0.87, 1.47, 10.0, 1.0), (0.87, 1.47, 10.0, 2.0), (0.3, 1.47, 10.0, 1.0), (0.6, 0.4, 8.0, 0.7), (1.0, 1.47, 10.0, 1.0)] {
        let front = Frame { origin: v3(0.0, 40.0, 0.0), x: v3(1.0, 0.0, 0.0), y: v3(0.0, 0.0, 1.0), z: v3(0.0, -1.0, 0.0) };
        let slotted = |deep: f64| {
            let low = if deep > 0.0 { vec![v2(-8.0 / slope, -8.0)] } else { vec![v2(0.0, 0.0), v2(-20.0, 0.0), v2(-20.0, -8.0)] };
            let outline: Vec<Vec2> = [v2(30.0, -8.0), v2(30.0, 30.0 * slope)].into_iter().chain(low).collect();
            let ramp = extrude(&Profile::new(Wire::polygon(&outline)), &front, 40.0, 1).unwrap();
            let (a, b) = (20.0 - wide / 2.0, 20.0 + wide / 2.0);
            let slot = PathBuilder::new(v2(-60.0, a)).line_to(v2(past, a)).arc_to(v2(past, b), v2(past, 20.0), true).line_to(v2(-60.0, b)).close();
            subtract(&ramp, &extrude(&Profile::new(slot), &at(0.0, 0.0, -deep), 60.0, 2).unwrap()).unwrap()
        };
        let (part, deep) = (slotted(0.0), slotted(5.0));
        let on = v3(past / 2.0, 20.0 - wide / 2.0, past / 2.0 * slope);
        let whole = chamfer(&deep, &[edge_at(&deep, on)], d, 9).unwrap();
        let over = intersect(&subtract(&deep, &whole).unwrap(), &block(v3(-50.0, -50.0, 0.0), v3(150.0, 150.0, 60.0), 3)).unwrap();
        let out = chamfer(&part, &[edge_at(&part, on)], d, 9).unwrap();
        validate(&out).unwrap();
        close(volume(&part) - volume(&out), volume(&over), 1e-5, &format!("{slope} {past} {wide} {d}"));
        assert!(out.faces.iter().any(|f| f.tag.feature == 9), "the bevel keeps its name");
        assert!(out.faces.iter().all(|f| [1, 2, 9].contains(&f.tag.feature)));
    }
}

#[test]
fn a_plain_chamfer_keeps_its_angle_or_is_refused() {
    let (h, d) = (2.0, 5.0);
    let options = BlendOptions { propagate: true };
    let top = |b: &Body| b.edges_where(|i, _| (b.edge_midpoint(i).z - h).abs() < 1e-9);
    // All round a thin plate, with its corners, and all round a disc and a hole's rim.
    let plate = block(v3(0.0, 0.0, 0.0), v3(40.0, 30.0, h), 1);
    let disc = cylinder(&at(0.0, 0.0, 0.0), 20.0, h, 1).unwrap();
    let drilled = subtract(&block(v3(-20.0, -20.0, 0.0), v3(40.0, 40.0, h), 1), &cylinder(&at(0.0, 0.0, -1.0), 6.0, 10.0, 2).unwrap()).unwrap();
    let rim = vec![edge_at(&drilled, v3(6.0, 0.0, h))];
    // At each height, how far back it goes.
    let back = |z: f64| d - (h - z);
    let cases: [(&str, &Body, Vec<usize>, f64); 3] = [
        ("plate", &plate, top(&plate), integral(0.0, h, |z| (40.0 - 2.0 * back(z)) * (30.0 - 2.0 * back(z)))),
        ("disc", &disc, top(&disc), integral(0.0, h, |z| PI * (20.0 - back(z)).powi(2))),
        ("hole", &drilled, rim, integral(0.0, h, |z| 1600.0 - PI * (6.0 + back(z)).powi(2))),
    ];
    for (what, b, edges, want) in cases {
        let out = chamfer(b, &edges, d, 9).unwrap();
        validate(&out).unwrap();
        close(volume(&out), want, 1e-8, what);
        // Kept, it's flatter and takes off less.
        assert!(volume(&chamfer_overflow(b, &edges, d, Overflow::Keep, options, 9).unwrap()) > want + 1.0);
    }
    // Under the wall is a round face, which can't be carried on to it.
    let under = Frame { origin: v3(0.0, 40.0, 0.0), x: v3(1.0, 0.0, 0.0), y: v3(0.0, 0.0, 1.0), z: v3(0.0, -1.0, 0.0) };
    let bar = extrude(&Profile::new(PathBuilder::new(v2(-15.0, 0.0)).arc_to(v2(15.0, 0.0), v2(0.0, 20.0), true).line_to(v2(15.0, h)).line_to(v2(-15.0, h)).close()), &under, 40.0, 1).unwrap();
    let e = edge_at(&bar, v3(15.0, 20.0, h));
    let why = chamfer(&bar, &[e], d, 9).unwrap_err().to_string();
    assert!(why.contains("can't keep its angle"), "{why}");
    let kept = chamfer_overflow(&bar, &[e], d, Overflow::Keep, options, 9).unwrap();
    close(volume(&bar) - volume(&kept), 40.0 * d * h / 2.0, 1e-8, "kept over a round face");
}
