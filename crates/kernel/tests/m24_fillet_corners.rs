//! Fitted fillets at corners: three chains ending in a ball, two meeting in a mitre with the third edge left sharp, a
//! blend that narrows to nothing where its faces become tangent, and ends where the face across grows to take the blend,
//! at a reflex corner. Where the exact route has an answer, the fitted one has to agree with it, and a pad with upright
//! walls is held to a closed form worked out with none of the kernel.

use coreshape::profile::{PathBuilder, Profile, Wire};
use std::collections::HashSet;
use coreshape::rolling::fillet_fitted;
use coreshape::spline::Spline;
use coreshape::surface::Surface;
use coreshape::*;
use std::f64::consts::PI;

fn check(b: &Body) -> f64 {
    validate(b).unwrap();
    let mesh = tessellate(b, &TessParams::for_size(b.aabb().diagonal())).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);
    let v = mass_properties(b).volume;
    assert!((mesh.volume() - v).abs() < 0.01 * v.abs(), "mesh {} against {v}", mesh.volume());
    v
}

fn close(a: f64, b: f64, rel: f64, what: &str) {
    assert!((a - b).abs() <= rel * b.abs(), "{what}: {a} against {b}, off by {:e}", ((a - b) / b).abs());
}

fn edges_where(b: &Body, f: impl Fn(Vec3) -> bool) -> Vec<usize> {
    (0..b.edges.len()).filter(|&e| f(b.edge_midpoint(e))).collect()
}

fn near(p: Vec3, q: Vec3) -> bool {
    p.dist(q) < 1e-6
}

fn block() -> Body {
    box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap()
}

/// Both routes, which have to agree.
fn both(b: &Body, edges: &[usize], r: f64, what: &str) -> Body {
    let exact = fillet(b, edges, r, 2).unwrap();
    let fitted = fillet_fitted(b, edges, r, 2).unwrap();
    close(check(&fitted), check(&exact), 1e-9, what);
    assert_eq!(fitted.faces.len(), exact.faces.len(), "{what}: faces");
    fitted
}

#[test]
fn three_chains_ending_at_a_corner_meet_in_the_ball_that_touches_all_three_faces() {
    let b = block();
    let three = edges_where(&b, |m| near(m, v3(20.0, 30.0, 20.0)) || near(m, v3(40.0, 15.0, 20.0)) || near(m, v3(40.0, 30.0, 10.0)));
    let out = both(&b, &three, 3.0, "a corner");
    // The corner is that ball's own surface: a sphere of the radius, centered the radius in from each face.
    let balls: Vec<_> = out.faces.iter().filter_map(|f| match f.surface {
        Surface::Sphere { frame, radius } => Some((frame.origin, radius)),
        _ => None,
    }).collect();
    assert_eq!(balls.len(), 1);
    assert!(balls[0].0.dist(v3(37.0, 27.0, 17.0)) < 1e-9 && (balls[0].1 - 3.0).abs() < 1e-12, "{balls:?}");
    // Every edge of the block, so all eight corners at once, and a concave corner too.
    let all: Vec<usize> = (0..b.edges.len()).collect();
    both(&b, &all, 3.0, "every edge");
    let wire = Wire::polygon(&[v2(0.0, 0.0), v2(30.0, 0.0), v2(30.0, 20.0), v2(0.0, 20.0)]);
    let tray = boolean::subtract(&b, &extrude(&Profile::new(wire), &Frame { origin: v3(5.0, 5.0, 8.0), ..Frame::WORLD }, 20.0, 2).unwrap()).unwrap();
    let pocket_corner = edges_where(&tray, |m| near(m, v3(35.0, 25.0, 14.0)) || near(m, v3(35.0, 15.0, 8.0)) || near(m, v3(20.0, 25.0, 8.0)));
    assert_eq!(pocket_corner.len(), 3);
    both(&tray, &pocket_corner, 2.0, "a pocket's corner");
}

#[test]
fn two_chains_meeting_with_the_third_edge_left_sharp_meet_in_a_mitre() {
    let b = block();
    let two = edges_where(&b, |m| near(m, v3(20.0, 30.0, 20.0)) || near(m, v3(40.0, 15.0, 20.0)));
    both(&b, &two, 3.0, "two edges at a corner");
    let rim = edges_where(&b, |m| (m.z - 20.0).abs() < 1e-9);
    both(&b, &rim, 3.0, "the top rim");
    // At a reflex corner too, where the two meet past the corner. OpenCASCADE's fillet of the same rim comes to
    // 19365.722675188.
    let wire = Wire::polygon(&[v2(0.0, 0.0), v2(40.0, 0.0), v2(40.0, 15.0), v2(15.0, 15.0), v2(15.0, 40.0), v2(0.0, 40.0)]);
    let ell = extrude(&Profile::new(wire), &Frame::WORLD, 20.0, 1).unwrap();
    let rim = edges_where(&ell, |m| (m.z - 20.0).abs() < 1e-9);
    let out = both(&ell, &rim, 2.0, "an L's rim");
    close(check(&out), 19365.722675188, 1e-10, "an L's rim against OpenCASCADE");
    let two = edges_where(&ell, |m| near(m, v3(27.5, 15.0, 20.0)) || near(m, v3(15.0, 27.5, 20.0)));
    both(&ell, &two, 2.0, "the two edges at an L's reflex corner");
    // Where the two walls meet the shared face at different angles, as on a wedge, the deeper blend also cuts across the
    // other's wall.
    let wire = Wire::polygon(&[v2(0.0, 0.0), v2(40.0, 0.0), v2(30.0, 20.0), v2(0.0, 20.0)]);
    let wedge = extrude(&Profile::new(wire), &Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X), 30.0, 1).unwrap();
    let rim = edges_where(&wedge, |m| (m.z - 20.0).abs() < 1e-9);
    both(&wedge, &rim, 3.0, "a wedge's rim");
    let all: Vec<usize> = (0..wedge.edges.len()).collect();
    both(&wedge, &all, 2.0, "a wedge's every edge");
    // Inside a pocket, the walls' upright edges left sharp.
    let wire = Wire::polygon(&[v2(0.0, 0.0), v2(30.0, 0.0), v2(30.0, 20.0), v2(0.0, 20.0)]);
    let tray = boolean::subtract(&b, &extrude(&Profile::new(wire), &Frame { origin: v3(5.0, 5.0, 8.0), ..Frame::WORLD }, 20.0, 2).unwrap()).unwrap();
    let floor = edges_where(&tray, |m| (m.z - 8.0).abs() < 1e-9);
    assert_eq!(floor.len(), 4);
    both(&tray, &floor, 2.0, "a pocket's floor");
}

/// One side of an outline, by a parameter from 0 to 1: its point and its derivative.
type Side = Box<dyn Fn(f64) -> (Vec2, Vec2)>;

/// A convex outline of two lines and two splines, as a profile and as its four sides.
fn pad() -> (Profile, Vec<Side>) {
    let s1 = Spline::through(&[v3(40.0, 0.0, 0.0), v3(46.0, 12.0, 0.0), v3(40.0, 25.0, 0.0)]).unwrap();
    let s2 = Spline::through(&[v3(0.0, 25.0, 0.0), v3(-5.0, 12.0, 0.0), v3(0.0, 0.0, 0.0)]).unwrap();
    let line = |a: Vec2, b: Vec2| -> Side { Box::new(move |t: f64| (a + (b - a) * t, b - a)) };
    let spline = |s: Spline| -> Side {
        Box::new(move |t: f64| {
            let (t0, t1) = s.domain();
            let (p, d) = (s.eval(t0 + (t1 - t0) * t), s.derivative(t0 + (t1 - t0) * t) * (t1 - t0));
            (v2(p.x, p.y), v2(d.x, d.y))
        })
    };
    let path = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(40.0, 0.0)).spline_to(s1.clone()).line_to(v2(0.0, 25.0)).spline_to(s2.clone()).close();
    (Profile::new(path), vec![line(v2(0.0, 0.0), v2(40.0, 0.0)), spline(s1), line(v2(40.0, 25.0), v2(0.0, 25.0)), spline(s2)])
}

/// A side's offset by `d` to its left, at `t`: the point and its derivative, the side's second derivative by a difference
/// of its exact first.
fn offset(s: &Side, d: f64, t: f64) -> (Vec2, Vec2) {
    let perp = |v: Vec2| v2(-v.y, v.x);
    let (p, dp) = s(t);
    let h = 1e-5;
    let ddp = (s((t + h).min(1.0)).1 - s((t - h).max(0.0)).1) / ((t + h).min(1.0) - (t - h).max(0.0));
    let l = dp.norm();
    let n = perp(dp) / l;
    let dn = perp(ddp) / l - perp(dp) * (dp.dot(ddp) / (l * l * l));
    (p + n * d, dp + dn * d)
}

/// The corners of a convex outline moved in by `d`, each where one side's offset meets the next one's, with how far the
/// outline turns there.
fn corners_moved_in(sides: &[Side], d: f64) -> Vec<(Vec2, f64)> {
    let cut = cuts(sides, d);
    (0..sides.len())
        .map(|i| {
            let j = (i + 1) % sides.len();
            let (q, a) = offset(&sides[i], d, cut[i].1);
            let b = offset(&sides[j], d, cut[j].0).1;
            (q, (a.dot(b) / (a.norm() * b.norm())).clamp(-1.0, 1.0).acos())
        })
        .collect()
}

/// Where each side's offset by `d` meets its neighbours': (where it starts, where it stops).
fn cuts(sides: &[Side], d: f64) -> Vec<(f64, f64)> {
    let offset = |s: &Side, t: f64| offset(s, d, t);
    let n = sides.len();
    let mut cut = vec![(0.0, 1.0); n];
    for i in 0..n {
        let j = (i + 1) % n;
        let (mut a, mut b) = (1.0 - 1e-3, 1e-3);
        for _ in 0..50 {
            let ((qa, da), (qb, db)) = (offset(&sides[i], a), offset(&sides[j], b));
            let r = qa - qb;
            // [da, -db] (ea, eb) = -r
            let det = da.x * (-db.y) - (-db.x) * da.y;
            let (ea, eb) = ((-r.x * (-db.y) + db.x * -r.y) / det, (da.x * -r.y - da.y * -r.x) / det);
            a += ea;
            b += eb;
            if ea.abs() + eb.abs() < 1e-15 {
                break;
            }
        }
        cut[i].1 = a;
        cut[j].0 = b;
    }
    cut
}

/// The area and perimeter of a convex outline moved in by `d`, worked out from its sides with none of the kernel: each
/// side's offset curve, cut where it meets the next one's, and Green's theorem and arc length along them by Gauss-Legendre.
fn moved_in(sides: &[Side], d: f64) -> (f64, f64) {
    let cut = cuts(sides, d);
    let offset = |s: &Side, t: f64| offset(s, d, t);
    const X: [f64; 8] = [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498, 0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
    const W: [f64; 8] = [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620, 0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
    let (mut area, mut perimeter) = (0.0, 0.0);
    for (i, s) in sides.iter().enumerate() {
        let (lo, hi) = cut[i];
        let pieces = 256;
        for k in 0..pieces {
            let (a, b) = (lo + (hi - lo) * k as f64 / pieces as f64, lo + (hi - lo) * (k + 1) as f64 / pieces as f64);
            for (x, w) in X.iter().zip(W) {
                let t = (a + b) / 2.0 + (b - a) / 2.0 * x;
                let (q, dq) = offset(s, t);
                area += w * (b - a) / 2.0 * (q.x * dq.y - q.y * dq.x) / 2.0;
                perimeter += w * (b - a) / 2.0 * dq.norm();
            }
        }
    }
    (area, perimeter)
}

#[test]
fn a_spline_pads_rounded_rim_is_its_outline_moved_in_at_each_level() {
    // With upright walls, each level through a rim rounded at r, mitred at the outline's corners, is the outline moved in
    // by d = r - sqrt(r^2 - y^2), y up from where the rounding starts. With y = r sin(t), what's taken off is the integral
    // over t of (A - A(d)) r cos(t), which is smooth, by Gauss-Legendre.
    let (profile, sides) = pad();
    let (h, r) = (12.0, 2.0);
    let pad = extrude(&profile, &Frame::WORLD, h, 1).unwrap();
    let (area, _) = moved_in(&sides, 0.0);
    close(area * h, check(&pad), 1e-12, "the pad itself");
    const X: [f64; 8] = [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498, 0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
    const W: [f64; 8] = [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620, 0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
    let mut removed = 0.0;
    for k in 0..4 {
        let (a, b) = (PI / 2.0 * k as f64 / 4.0, PI / 2.0 * (k + 1) as f64 / 4.0);
        for (x, w) in X.iter().zip(W) {
            let t = (a + b) / 2.0 + (b - a) / 2.0 * x;
            removed += w * (b - a) / 2.0 * (area - moved_in(&sides, r * (1.0 - t.cos())).0) * r * t.cos();
        }
    }
    let rim = edges_where(&pad, |m| (m.z - h).abs() < 1e-9);
    assert_eq!(rim.len(), 4);
    let out = fillet_fitted(&pad, &rim, r, 2).unwrap();
    close(check(&out), area * h - removed, 1e-8, "the rim");
}

#[test]
fn a_spline_pad_with_every_edge_rounded_is_its_inner_body_grown_by_the_ball() {
    // A convex body with every edge rounded at r, corners and all, is the body moved in by r and then grown by a ball of
    // r. For a prism of height h, the body moved in is a prism of height h - 2 r over the outline moved in, of area A' and
    // perimeter P', and by Steiner, grown by the ball it's (A' + P' r + pi r^2)(h - 2 r) + 2 A' r + pi P' r^2 / 2 +
    // 4 pi r^3 / 3. The same holds level by level for the uprights alone: h (A' + P' r + pi r^2).
    let (profile, sides) = pad();
    let (h, r) = (12.0, 2.0);
    let pad = extrude(&profile, &Frame::WORLD, h, 1).unwrap();
    let (a1, p1) = moved_in(&sides, r);
    let up = edges_where(&pad, |m| (m.z - h / 2.0).abs() < 1e-9);
    close(check(&fillet_fitted(&pad, &up, r, 2).unwrap()), h * (a1 + p1 * r + PI * r * r), 1e-8, "the uprights");
    let all: Vec<usize> = (0..pad.edges.len()).collect();
    let out = fillet_fitted(&pad, &all, r, 2).unwrap();
    let want = (a1 + p1 * r + PI * r * r) * (h - 2.0 * r) + 2.0 * a1 * r + PI * p1 * r * r / 2.0 + 4.0 * PI * r.powi(3) / 3.0;
    close(check(&out), want, 1e-8, "every edge");
    // Eight ball corners, each a sphere of the radius.
    let balls = out.faces.iter().filter(|f| matches!(f.surface, Surface::Sphere { radius, .. } if (radius - r).abs() < 1e-12)).count();
    assert_eq!(balls, 8);
    // The same for the box, which the exact route makes on its own.
    let b = block();
    let all: Vec<usize> = (0..b.edges.len()).collect();
    let (a1, p1) = (34.0 * 24.0, 2.0 * (34.0 + 24.0));
    let want = (a1 + p1 * 3.0 + PI * 9.0) * 14.0 + 6.0 * a1 + PI * p1 * 9.0 / 2.0 + 36.0 * PI;
    close(check(&fillet(&b, &all, 3.0, 2).unwrap()), want, 1e-12, "the box by the exact route");
}

#[test]
fn fillets_one_feature_after_another_come_out_as_if_done_at_once() {
    // How people work: the uprights first, then the top rim, then the bottom, or the top rim first. With one radius, the
    // second fillet's ball rests in the first one's groove where it runs round its end, or up into where two of the
    // rim's fillets meet, its centre on that fillet's spine. It mustn't roll there: the chain stops, and a ball corner
    // takes the corner, its sphere cut back to where it touches the groove, so the result is every edge rounded at once,
    // held to Steiner's formula for the body moved in and grown by the ball.
    let (profile, sides) = pad();
    let (h, r) = (12.0, 2.0);
    let pad = extrude(&profile, &Frame::WORLD, h, 1).unwrap();
    let (a1, p1) = moved_in(&sides, r);
    let want = (a1 + p1 * r + PI * r * r) * (h - 2.0 * r) + 2.0 * a1 * r + PI * p1 * r * r / 2.0 + 4.0 * PI * r.powi(3) / 3.0;
    // Straight up, wherever they now end.
    let upright = |b: &Body| -> Vec<usize> {
        (0..b.edges.len())
            .filter(|&i| {
                let e = &b.edges[i];
                let (p, q) = (e.curve.eval(e.t0), e.curve.eval(e.t1));
                (p.x - q.x).abs() < 1e-9 && (p.y - q.y).abs() < 1e-9 && (p.z - q.z).abs() > 1e-6
            })
            .collect()
    };
    let at = |z: f64| move |b: &Body| edges_where(b, |m| (m.z - z).abs() < 1e-9);
    let ups = fillet(&pad, &upright(&pad), r, 2).unwrap();
    let top = fillet(&ups, &at(h)(&ups), r, 3).unwrap();
    close(check(&fillet(&top, &at(0.0)(&top), r, 4).unwrap()), want, 1e-8, "uprights, then the top, then the bottom");
    let top = fillet(&pad, &at(h)(&pad), r, 2).unwrap();
    let ups = fillet(&top, &upright(&top), r, 3).unwrap();
    close(check(&fillet(&ups, &at(0.0)(&ups), r, 4).unwrap()), want, 1e-8, "the top, then the uprights, then the bottom");
    // A block, where the exact route takes all but the uprights after the top: its fillets meet in mitres, and the ball
    // rests where the two rim fillets' spines cross.
    let (a, b, c, r) = (40.0, 30.0, 20.0, 3.0);
    let block = box_solid(&Frame::WORLD, a, b, c, 1).unwrap();
    let inner = |x: f64| x - 2.0 * r;
    let want = inner(a) * inner(b) * inner(c) + 2.0 * r * (inner(a) * inner(b) + inner(b) * inner(c) + inner(a) * inner(c)) + PI * r * r * (inner(a) + inner(b) + inner(c)) + 4.0 * PI * r.powi(3) / 3.0;
    let top = fillet(&block, &at(c)(&block), r, 2).unwrap();
    let ups = fillet(&top, &upright(&top), r, 3).unwrap();
    close(check(&fillet(&ups, &at(0.0)(&ups), r, 4).unwrap()), want, 1e-9, "a block's top, then its uprights, then its bottom");
}

#[test]
fn an_equal_tees_crotch_narrows_to_nothing_where_the_pipes_are_tangent() {
    let main = cylinder(&Frame::new(v3(-60.0, 0.0, 0.0), Vec3::X, Vec3::Y), 25.0, 120.0, 1).unwrap();
    let up = cylinder(&Frame::WORLD, 25.0, 70.0, 2).unwrap();
    let tee = boolean::union(&main, &up).unwrap();
    let crotch = edges_where(&tee, |m| ((m.y * m.y + m.z * m.z).sqrt() - 25.0).abs() < 1e-6 && ((m.x * m.x + m.y * m.y).sqrt() - 25.0).abs() < 1e-6);
    assert_eq!(crotch.len(), 4);
    let out = fillet(&tee, &crotch, 5.0, 3).unwrap();
    let v = check(&out);
    // What it adds is the tee closed by the ball: every point outside it that no ball of the radius reaches without
    // touching it. `examples/tee_oracle.rs` works that out with none of the kernel, at 333.050, 333.700 and 333.940 with
    // 10, 20 and 40 columns per unit, heading for about 334.08. OpenCASCADE refuses this fillet.
    let added = v - check(&tee);
    close(added, 334.08, 1e-4, "the crotch, against the ball's closing");
    // The crotch points stay as they were: both blends narrow to them.
    for p in [v3(0.0, 25.0, 0.0), v3(0.0, -25.0, 0.0)] {
        assert!(out.vertices.iter().any(|q| q.dist(p) < 1e-9));
    }
}

#[test]
fn a_blend_ending_at_a_reflex_corner_grows_the_face_across() {
    let wire = Wire::polygon(&[v2(0.0, 0.0), v2(40.0, 0.0), v2(40.0, 15.0), v2(15.0, 15.0), v2(15.0, 40.0), v2(0.0, 40.0)]);
    let l = extrude(&Profile::new(wire), &Frame::WORLD, 10.0, 1).unwrap();
    let e = edges_where(&l, |m| near(m, v3(27.5, 15.0, 10.0)));
    both(&l, &e, 3.0, "an L's top edge into its reflex corner");
    // A boss standing over the block's edge: its base fillet is cut by the block's side, which grows to take it.
    let b = block();
    let boss = cylinder(&Frame::new(v3(38.0, 15.0, 0.0), Vec3::Z, Vec3::X), 6.0, 28.0, 2).unwrap();
    let part = boolean::union(&b, &boss).unwrap();
    let base = edges_where(&part, |m| (m.z - 20.0).abs() < 1e-9 && ((m.x - 38.0).hypot(m.y - 15.0) - 6.0).abs() < 1e-6);
    let exact = fillet(&part, &base, 1.5, 3).unwrap();
    let fitted = fillet_fitted(&part, &base, 1.5, 3).unwrap();
    close(check(&fitted), check(&exact), 1e-9, "a boss over an edge");
}

#[test]
fn three_chamfers_at_a_corner_meet_at_a_point() {
    use coreshape::rolling::chamfer_fitted;
    // Each pair is cut along the line from where their sides on their shared face cross, to the one point where all three
    // meet, as the exact route's chamfers meet.
    let b = block();
    let all: Vec<usize> = (0..b.edges.len()).collect();
    let (exact, fitted) = (chamfer(&b, &all, 2.0, 2).unwrap(), chamfer_fitted(&b, &all, 2.0, 2).unwrap());
    // Each edge takes off d^2 / 2 along its length. At each corner the three overlap: two at a time by d^3 / 3, all three
    // by d^3 / 4, so each corner gives back 3 d^3 / 3 - d^3 / 4 = 3 d^3 / 4.
    let d: f64 = 2.0;
    close(check(&fitted), 24000.0 - d * d / 2.0 * 360.0 + 8.0 * 0.75 * d.powi(3), 1e-12, "a block's every edge");
    close(check(&exact), check(&fitted), 1e-12, "the same by the exact route");
    assert_eq!(fitted.faces.len(), 18);
    let wire = Wire::polygon(&[v2(0.0, 0.0), v2(40.0, 0.0), v2(30.0, 20.0), v2(0.0, 20.0)]);
    let wedge = extrude(&Profile::new(wire), &Frame::new(Vec3::ZERO, -Vec3::Y, Vec3::X), 30.0, 1).unwrap();
    let all: Vec<usize> = (0..wedge.edges.len()).collect();
    close(check(&chamfer_fitted(&wedge, &all, 2.0, 2).unwrap()), check(&chamfer(&wedge, &all, 2.0, 2).unwrap()), 1e-9, "a wedge's every edge");
    // A spline pad's every edge, which only the fitted route can do.
    let (profile, _) = pad();
    let pad = extrude(&profile, &Frame::WORLD, 12.0, 1).unwrap();
    let all: Vec<usize> = (0..pad.edges.len()).collect();
    let v = check(&chamfer_fitted(&pad, &all, 1.5, 2).unwrap());
    assert!(v < check(&pad));
}

#[test]
fn a_block_with_a_round_notch_rounds_to_its_outline_moved_in() {
    // A quarter of a rod of radius 8 out of the block's upright corner. Its outline moved in by d is the rectangle moved
    // in, less the rod's circle grown to 8 + d where it's left in that rectangle: with u and v measured in from the corner,
    // what's taken off is the integral from d to sqrt(R^2 - d^2) of sqrt(R^2 - u^2) - d. The exact route's Booleans refuse
    // this, as its tools meet tangentially where the arc meets the sides, and the fitted route does it.
    let b = block();
    let rod = cylinder(&Frame::new(v3(40.0, 30.0, -1.0), Vec3::Z, Vec3::X), 8.0, 22.0, 2).unwrap();
    let notched = boolean::subtract(&b, &rod).unwrap();
    let (h, r) = (20.0, 2.0);
    // Area and perimeter of the outline moved in by d, in closed form.
    let moved = |d: f64| -> (f64, f64) {
        let big = 8.0 + d;
        let reach = (big * big - d * d).sqrt();
        // The integral of sqrt(R^2 - u^2) is (u sqrt(R^2 - u^2) + R^2 asin(u / R)) / 2.
        let f = |u: f64| (u * (big * big - u * u).max(0.0).sqrt() + big * big * (u / big).asin()) / 2.0;
        let cut = f(reach) - f(d) - d * (reach - d);
        let area = (40.0 - 2.0 * d) * (30.0 - 2.0 * d) - cut;
        let perimeter = 2.0 * (40.0 - 2.0 * d) + 2.0 * (30.0 - 2.0 * d) - 2.0 * (reach - d) + big * (PI / 2.0 - 2.0 * (d / big).asin());
        (area, perimeter)
    };
    let (area, _) = moved(0.0);
    close(check(&notched), area * h, 1e-12, "the notched block");
    // Its rim, level by level, as for the pad.
    const X: [f64; 8] = [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498, 0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
    const W: [f64; 8] = [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620, 0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
    let mut removed = 0.0;
    for k in 0..8 {
        let (a, b) = (PI / 2.0 * k as f64 / 8.0, PI / 2.0 * (k + 1) as f64 / 8.0);
        for (x, w) in X.iter().zip(W) {
            let t = (a + b) / 2.0 + (b - a) / 2.0 * x;
            removed += w * (b - a) / 2.0 * (area - moved(r * (1.0 - t.cos())).0) * r * t.cos();
        }
    }
    let rim = edges_where(&notched, |m| (m.z - h).abs() < 1e-9);
    assert_eq!(rim.len(), 5);
    close(check(&fillet(&notched, &rim, r, 3).unwrap()), area * h - removed, 1e-8, "its rim");
    // Every edge, all of them convex: the block moved in by r and grown by the ball, by Steiner.
    let (a1, p1) = moved(r);
    let want = (a1 + p1 * r + PI * r * r) * (h - 2.0 * r) + 2.0 * a1 * r + PI * p1 * r * r / 2.0 + 4.0 * PI * r.powi(3) / 3.0;
    let all: Vec<usize> = (0..notched.edges.len()).collect();
    close(check(&fillet(&notched, &all, r, 3).unwrap()), want, 1e-8, "every edge");
}

#[test]
fn a_fitted_fillet_rolls_over_the_edge_of_a_face_it_runs_off() {
    // A boss 2 from a plate's edge, its base filleted at 5 by the fitted route: where the fillet's foot would leave the
    // plate, the ball rides on the plate's edge, touching the boss and the edge. What it adds is the part closed by the
    // ball: `examples/cliff_oracle.rs` works that out with none of the kernel, at 348.003, 348.242 and 348.327 with 10, 20
    // and 40 columns per unit, heading for about 348.374. OpenCASCADE adds 348.107, by its integral and its finest mesh
    // alike. The exact route kept the fillet to the plate, with a crease where it meets the plate's side, adding 367.08;
    // since 2026-12-02 it hands a run-off away from its ends to the fitted route, so a plain fillet rolls too.
    let plate = box_solid(&Frame { origin: v3(-30.0, -30.0, 0.0), ..Frame::WORLD }, 60.0, 60.0, 10.0, 1).unwrap();
    let boss = cylinder(&Frame::new(v3(-18.0, 0.0, 10.0), Vec3::Z, Vec3::X), 10.0, 10.0, 2).unwrap();
    let part = boolean::union(&plate, &boss).unwrap();
    let base = edges_where(&part, |m| (m.z - 10.0).abs() < 1e-9 && ((m.x + 18.0).hypot(m.y) - 10.0).abs() < 1e-6);
    let rolled = fillet_fitted(&part, &base, 5.0, 3).unwrap();
    close(check(&rolled) - check(&part), 348.374, 1e-4, "rolled over the plate's edge");
    // It doesn't reach past the plate's side.
    let least = rolled.vertices.iter().map(|p| p.x).fold(f64::MAX, f64::min);
    assert!(least >= -30.0 - 1e-9, "it reaches x = {least}");
    close(check(&fillet(&part, &base, 5.0, 3).unwrap()) - check(&part), 348.374, 1e-4, "a plain fillet rolls too");
}

/// Gauss-Legendre over `pieces` stretches of `lo..hi`.
fn integral(lo: f64, hi: f64, pieces: usize, f: &dyn Fn(f64) -> f64) -> f64 {
    const X: [f64; 8] = [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498, 0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
    const W: [f64; 8] = [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620, 0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
    let mut sum = 0.0;
    for k in 0..pieces {
        let (a, b) = (lo + (hi - lo) * k as f64 / pieces as f64, lo + (hi - lo) * (k + 1) as f64 / pieces as f64);
        for (x, w) in X.iter().zip(W) {
            sum += w * (b - a) / 2.0 * f((a + b) / 2.0 + (b - a) / 2.0 * x);
        }
    }
    sum
}

/// A convex prism of height `h` over the outline of `sides`, its top rim rounded at `big`, then its uprights and bottom rim at
/// `small`, no bigger. The prism is convex, so that's what balls of `small` inside it reach, which is K grown by the ball,
/// K being the prism moved in by `small`: the outline moved in by `small`, `h - 2 small` high, its top rim rounded at
/// `big - small` about the same axes and mitred alike, so each level through it is the outline moved in further by
/// d = rho (1 - cos t), at height rho sin t up the rounding. By Steiner, K grown by r is V + S r + M r^2 + 4 pi r^3 / 3,
/// M being the integral of mean curvature: half the sum of the curvatures over the smooth faces, and along each edge, its
/// length by half the angle between its faces' normals. Up the rounding, the curvatures are 1 / rho across and the level's
/// own curvature by cos t along, and the level turns all the way round less what it turns at its corners. The mitres are
/// edges, where normals (n1 cos t, sin t) and (n2 cos t, sin t) meet.
fn opened(sides: &[Side], h: f64, big: f64, small: f64) -> f64 {
    let (r, rho, height) = (small, big - small, h - 2.0 * small);
    let below = height - rho;
    let d = |t: f64| r + rho * (1.0 - t.cos());
    let (area, perimeter) = moved_in(sides, r);
    let pieces = 8;
    let v = area * below + integral(0.0, PI / 2.0, pieces, &|t| moved_in(sides, d(t)).0 * rho * t.cos());
    let s = area + moved_in(sides, r + rho).0 + perimeter * below + integral(0.0, PI / 2.0, pieces, &|t| moved_in(sides, d(t)).1 * rho);
    let rounding = integral(0.0, PI / 2.0, pieces, &|t| {
        let turned: f64 = corners_moved_in(sides, d(t)).iter().map(|c| c.1).sum();
        0.5 * (moved_in(sides, d(t)).1 + rho * t.cos() * (2.0 * PI - turned))
    });
    let mitres = integral(0.0, PI / 2.0, pieces, &|t| {
        let e = 1e-5;
        let (lo, hi) = ((t - e).max(0.0), (t + e).min(PI / 2.0));
        let (here, before, after) = (corners_moved_in(sides, d(t)), corners_moved_in(sides, d(lo)), corners_moved_in(sides, d(hi)));
        here.iter()
            .zip(before.iter().zip(&after))
            .map(|((_, turn), ((p, _), (q, _)))| {
                let angle = (t.cos().powi(2) * turn.cos() + t.sin().powi(2)).clamp(-1.0, 1.0).acos();
                let speed = ((*q - *p).norm() / (hi - lo)).hypot(rho * t.cos());
                angle / 2.0 * speed
            })
            .sum()
    });
    let m = PI * below + PI * perimeter / 4.0 + rounding + mitres;
    v + s * r + m * r * r + 4.0 * PI * r.powi(3) / 3.0
}

#[test]
fn a_second_fillet_of_a_smaller_radius_runs_on_up_between_the_first_ones() {
    // The top rim first, then the uprights at a smaller radius, then the bottom rim at that one too. Each upright's fillet
    // runs on up the mitre where two of the rim's fillets meet, narrowing to nothing at the top face's corner, where its
    // ball touches the top and both of them at one point. Up there the planes square to the mitre fold over before they
    // reach the ball's centre, so its stations follow the centre's own path instead.
    let upright = |b: &Body| -> Vec<usize> {
        (0..b.edges.len())
            .filter(|&i| {
                let e = &b.edges[i];
                let (p, q) = (e.curve.eval(e.t0), e.curve.eval(e.t1));
                (p.x - q.x).abs() < 1e-9 && (p.y - q.y).abs() < 1e-9 && (p.z - q.z).abs() > 1e-6
            })
            .collect()
    };
    let level = |b: &Body, z: f64| -> Vec<usize> {
        (0..b.edges.len())
            .filter(|&i| {
                let e = &b.edges[i];
                [e.curve.eval(e.t0), e.curve.eval(e.t1), b.edge_midpoint(i)].iter().all(|p| (p.z - z).abs() < 1e-9)
            })
            .collect()
    };
    let in_turn = |b: &Body, h: f64, big: f64, small: f64| -> f64 {
        let top = fillet(b, &level(b, h), big, 2).unwrap();
        let ups = fillet(&top, &upright(&top), small, 3).unwrap();
        check(&fillet(&ups, &level(&ups, 0.0), small, 4).unwrap())
    };
    let square = |a: f64, b: f64| -> Vec<Side> {
        let line = |p: Vec2, q: Vec2| -> Side { Box::new(move |t: f64| (p + (q - p) * t, q - p)) };
        vec![line(v2(0.0, 0.0), v2(a, 0.0)), line(v2(a, 0.0), v2(a, b)), line(v2(a, b), v2(0.0, b)), line(v2(0.0, b), v2(0.0, 0.0))]
    };
    // With equal radii it's every edge rounded at once.
    let a = 34.0 * 24.0 * 14.0 + 6.0 * (34.0 * 24.0 + 24.0 * 14.0 + 34.0 * 14.0) + 9.0 * PI * 72.0 + 36.0 * PI;
    close(opened(&square(40.0, 30.0), 20.0, 3.0, 3.0), a, 1e-12, "the closed form at one radius");
    let block = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    for small in [1.0, 1.5, 1.9, 1.999] {
        close(in_turn(&block, 20.0, 2.0, small), opened(&square(40.0, 30.0), 20.0, 2.0, small), 1e-10, &format!("a block's rim at 2, the rest at {small}"));
    }
    let (profile, sides) = pad();
    let pad = extrude(&profile, &Frame::WORLD, 12.0, 1).unwrap();
    for small in [1.0, 1.5, 1.9] {
        close(in_turn(&pad, 12.0, 2.0, small), opened(&sides, 12.0, 2.0, small), 1e-8, &format!("a spline pad's rim at 2, the rest at {small}"));
    }
}

/// A convex polytope's vertices and, for each half-space n . x <= d that has a face, its vertices in order round it,
/// counterclockwise seen from outside.
fn polytope(planes: &[(Vec3, f64)]) -> (Vec<Vec3>, Vec<(usize, Vec<usize>)>) {
    let mut points: Vec<Vec3> = Vec::new();
    let n = planes.len();
    for i in 0..n {
        for j in i + 1..n {
            for k in j + 1..n {
                let (a, b, c) = (planes[i].0, planes[j].0, planes[k].0);
                let det = a.dot(b.cross(c));
                if det.abs() < 1e-12 {
                    continue;
                }
                let p = (b.cross(c) * planes[i].1 + c.cross(a) * planes[j].1 + a.cross(b) * planes[k].1) / det;
                if planes.iter().all(|(m, d)| m.dot(p) <= d + 1e-9) && !points.iter().any(|q| q.dist(p) < 1e-9) {
                    points.push(p);
                }
            }
        }
    }
    let mut faces = Vec::new();
    for (i, (m, d)) in planes.iter().enumerate() {
        let mut on: Vec<usize> = (0..points.len()).filter(|&k| (m.dot(points[k]) - d).abs() < 1e-9).collect();
        if on.len() < 3 {
            continue;
        }
        let mid = on.iter().fold(Vec3::ZERO, |s, k| s + points[*k]) / on.len() as f64;
        let x = (points[on[0]] - mid).normalized();
        let y = m.cross(x);
        on.sort_by(|a, b| {
            let (p, q) = (points[*a] - mid, points[*b] - mid);
            p.dot(y).atan2(p.dot(x)).total_cmp(&q.dot(y).atan2(q.dot(x)))
        });
        faces.push((i, on));
    }
    (points, faces)
}

/// The polytope as a solid: each face filled and all sewn together.
fn polytope_solid(planes: &[(Vec3, f64)]) -> Body {
    let (points, faces) = polytope(planes);
    let sheets: Vec<Body> = faces
        .iter()
        .map(|(i, on)| {
            let origin = points[on[0]];
            let frame = Frame::new(origin, planes[*i].0, (points[on[1]] - origin).normalized());
            let local: Vec<Vec2> = on
                .iter()
                .map(|k| {
                    let q = frame.to_local(points[*k]);
                    v2(q.x, q.y)
                })
                .collect();
            fill(&Profile::new(Wire::polygon(&local)), &frame, 1).unwrap()
        })
        .collect();
    let refs: Vec<&Body> = sheets.iter().collect();
    sew(&refs, 1e-7).unwrap()
}

/// The volume of the polytope moved in by r and grown by a ball of r, by Steiner's formula: the volume, area and edges
/// of the polytope moved in, which is its half-spaces each moved in.
fn polytope_opened(planes: &[(Vec3, f64)], r: f64) -> f64 {
    let inner: Vec<(Vec3, f64)> = planes.iter().map(|(m, d)| (*m, d - r)).collect();
    let (points, faces) = polytope(&inner);
    let (mut volume, mut area, mut mean) = (0.0, 0.0, 0.0);
    for (i, on) in &faces {
        let (m, d) = inner[*i];
        let mut a = Vec3::ZERO;
        for k in 0..on.len() {
            a += points[on[k]].cross(points[on[(k + 1) % on.len()]]);
        }
        let a = a.dot(m) / 2.0;
        area += a;
        volume += d * a / 3.0;
    }
    for x in 0..faces.len() {
        for y in x + 1..faces.len() {
            let shared: HashSet<usize> = faces[x].1.iter().copied().filter(|k| faces[y].1.contains(k)).collect();
            if shared.len() == 2 {
                let ends: Vec<usize> = shared.into_iter().collect();
                let angle = inner[faces[x].0].0.dot(inner[faces[y].0].0).clamp(-1.0, 1.0).acos();
                mean += points[ends[0]].dist(points[ends[1]]) * angle / 2.0;
            }
        }
    }
    volume + area * r + mean * r * r + 4.0 * PI * r.powi(3) / 3.0
}

/// A block 20 by 20 by 10 with a pyramid on top up to `apex`, as half-spaces.
fn pyramid_on_block(apex: Vec3) -> Vec<(Vec3, f64)> {
    let inside = v3(10.0, 10.0, 5.0);
    let base = [v3(0.0, 0.0, 10.0), v3(20.0, 0.0, 10.0), v3(20.0, 20.0, 10.0), v3(0.0, 20.0, 10.0)];
    let mut planes = vec![(-Vec3::Z, 0.0), (-Vec3::X, 0.0), (Vec3::X, 20.0), (-Vec3::Y, 0.0), (Vec3::Y, 20.0)];
    for k in 0..4 {
        let (a, b) = (base[k], base[(k + 1) % 4]);
        let mut n = (b - a).cross(apex - a).normalized();
        if n.dot(inside - a) > 0.0 {
            n = -n;
        }
        planes.push((n, n.dot(a)));
    }
    planes
}

/// An octahedron, each face moved out by its offset, and tilted a little by `tilt` so no two edges are in line.
fn octahedron(offsets: [f64; 8], tilt: f64) -> Vec<(Vec3, f64)> {
    let mut planes = Vec::new();
    let mut k = 0;
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            for sz in [-1.0, 1.0] {
                let w = k as f64;
                let n = v3(sx * (1.0 + tilt * (0.7 * w).sin()), sy * (1.0 + tilt * (1.3 * w + 1.0).sin()), sz * (1.0 + tilt * (2.1 * w + 2.0).sin()));
                planes.push((n.normalized(), offsets[k]));
                k += 1;
            }
        }
    }
    planes
}

#[test]
fn four_or_more_fillets_at_a_corner_meet_as_balls_of_three_joined_by_short_blends() {
    // With every edge rounded, a convex polyhedron becomes what balls inside it reach: the polyhedron moved in, grown by
    // the ball, held here to Steiner's formula worked out with none of the kernel. Where four faces meet at a point, no
    // one ball touches them all unless they're even, as at an even pyramid's tip or an octahedron's corners: in general
    // the corner moved in has two corners of three faces joined by a short edge, so the blend has a ball for each and a
    // short blend between them along that edge, which the part doesn't have. The exact route used to leave a peak there.
    let r = 1.0;
    for (what, planes, faces) in [
        ("an even pyramid's tip, one ball touching four faces", pyramid_on_block(v3(10.0, 10.0, 20.0)), 34),
        ("a pyramid's tip off centre, two balls and a short blend", pyramid_on_block(v3(7.0, 12.0, 22.0)), 44),
        ("an octahedron", octahedron([10.0; 8], 0.0), 26),
    ] {
        let body = polytope_solid(&planes);
        let all: Vec<usize> = (0..body.edges.len()).collect();
        let out = fillet(&body, &all, r, 2).unwrap();
        close(check(&out), polytope_opened(&planes, r), 1e-12, what);
        assert_eq!(out.faces.len(), faces, "{what}: faces");
    }
    // Corners close together on a slant, where each ball's centre is past the short edge between them, along its line:
    // the exact route's blocks cut into the next corner there, 15 too much at radius 1, and it hands them over now.
    let planes = octahedron([10.0, 11.0, 9.5, 10.5, 10.2, 9.0, 11.5, 10.0], 0.15);
    let body = polytope_solid(&planes);
    let all: Vec<usize> = (0..body.edges.len()).collect();
    for r in [1.0, 2.5] {
        close(check(&fillet(&body, &all, r, 2).unwrap()), polytope_opened(&planes, r), 1e-12, &format!("a tilted octahedron at {r}"));
    }
    // Concave too: a hollow inside a block, every edge of it filled in, is the block less what balls in the hollow reach.
    for (what, planes) in [("an octahedral hollow", octahedron([6.0; 8], 0.0)), ("a tilted octahedral hollow", octahedron([6.0, 6.5, 5.5, 6.2, 6.1, 5.8, 6.4, 6.0], 0.15))] {
        let block = box_solid(&Frame { origin: v3(-15.0, -15.0, -15.0), ..Frame::WORLD }, 30.0, 30.0, 30.0, 1).unwrap();
        let hollow = boolean::subtract(&block, &polytope_solid(&planes)).unwrap();
        let inside: Vec<usize> = (0..hollow.edges.len()).filter(|&e| hollow.edge_midpoint(e).norm() < 14.0).collect();
        close(check(&fillet(&hollow, &inside, 1.0, 2).unwrap()), 27000.0 - polytope_opened(&planes, 1.0), 1e-12, what);
    }
}

#[test]
fn a_radius_that_varies_meets_a_ball_corner_at_the_radius_its_chains_have_there() {
    // A block's corner, each of its three edges going from 3 at the corner to 2 at its far end, measured from the corner.
    // Each blend's radius gets to 3 where it meets the corner's ball, a sphere of 3. The faces are square, so each section is
    // exactly the ball's: what's taken off is the integral of (1 - pi/4) r^2 along each edge from 3 from the corner to its
    // end, with r in a straight line from 3 to 2 over that, plus the corner, the cube of 3 less the ball's eighth.
    let (a, b, c) = (40.0, 30.0, 20.0);
    let block = box_solid(&Frame::WORLD, a, b, c, 1).unwrap();
    let corner = v3(a, b, c);
    let at_corner: Vec<usize> = (0..block.edges.len()).filter(|&e| block.vertices[block.edges[e].v0].dist(corner) < 1e-9 || block.vertices[block.edges[e].v1].dist(corner) < 1e-9).collect();
    let k = 1.0 - PI / 4.0;
    for (near, far) in [(3.0, 2.0), (2.0, 3.0)] {
        let out = fillet_radii(&block, &[(at_corner.clone(), Radius::Along { stations: vec![(0.0, near), (1.0, far)], start: Some(corner) })], 2).unwrap();
        let removed = k * (near * near + near * far + far * far) / 3.0 * ((a - near) + (b - near) + (c - near)) + near.powi(3) * (1.0 - PI / 6.0);
        close(check(&out), a * b * c - removed, 1e-8, &format!("{near} at the corner, {far} at the far ends"));
        let balls: Vec<f64> = out.faces.iter().filter_map(|f| match f.surface {
            Surface::Sphere { radius, .. } => Some(radius),
            _ => None,
        }).collect();
        assert_eq!(balls, vec![near]);
    }
}

#[test]
fn edges_coming_to_a_corner_with_different_radii_run_round_the_end_of_the_largest() {
    // A block's corner, one edge at R and the other two with a radius that varies, coming to the corner with r. R's blend goes
    // first, and the other two's run on round its end, along an arc of R on the face across. The faces are square all the
    // way, so what's taken off is the integral of (1 - pi/4) r^2 along each edge, and round the arc, by Pappus, the section's
    // area there by how far its centroid goes, r (5/6 - pi/4) / (1 - pi/4) in from the arc.
    let (a, b, c) = (40.0, 30.0, 20.0);
    let block = box_solid(&Frame::WORLD, a, b, c, 1).unwrap();
    let corner = v3(a, b, c);
    let k = 1.0 - PI / 4.0;
    let along = |d: Vec3| edges_where(&block, |m| (m - corner).cross(d).norm() < 1e-9);
    let (x, y, z) = (along(Vec3::X), along(Vec3::Y), along(Vec3::Z));
    let law = |near: f64, far: f64| Radius::Along { stations: vec![(0.0, near), (1.0, far)], start: Some(corner) };
    for (big, near, far) in [(3.0, 2.0, 1.0), (3.0, 1.0, 2.0)] {
        let out = fillet_radii(&block, &[(x.clone(), law(big, big)), (y.clone(), law(near, far)), (z.clone(), law(near, far))], 2).unwrap();
        let arc = PI / 2.0 * (big - near * (5.0 / 6.0 - PI / 4.0) / k) * k * near * near;
        let removed = k * big * big * a + k * (near * near + near * far + far * far) / 3.0 * ((b - big) + (c - big)) + arc;
        close(check(&out), a * b * c - removed, 1e-9, &format!("{big} and two from {near} to {far}"));
    }
    // With the two larger ones alike, they meet in a mitre, and the third runs on up it. Whichever edge is which and
    // whichever corner it's at, it's the same corner turned over.
    let mut volumes = Vec::new();
    for corner in [v3(0.0, 0.0, 0.0), v3(30.0, 30.0, 0.0), v3(0.0, 30.0, 30.0)] {
        let cube = box_solid(&Frame::WORLD, 30.0, 30.0, 30.0, 1).unwrap();
        let law = |near: f64, far: f64| Radius::Along { stations: vec![(0.0, near), (1.0, far)], start: Some(corner) };
        for last in [Vec3::X, Vec3::Z] {
            let here = edges_where(&cube, |m| [Vec3::X, Vec3::Y, Vec3::Z].iter().any(|d| (m - corner).cross(*d).norm() < 1e-9));
            let (one, two): (Vec<usize>, Vec<usize>) = here.iter().partition(|e| (cube.edge_midpoint(**e) - corner).cross(last).norm() < 1e-9);
            let out = fillet_radii(&cube, &[(one, law(2.0, 1.5)), (two, law(3.0, 2.0))], 2).unwrap();
            volumes.push(check(&out));
        }
    }
    for v in &volumes {
        close(*v, volumes[0], 1e-9, "the same corner turned over");
    }
    // One radius measured from the far end of one of the edges comes to the corner at 2 there and at 3 on the others.
    let here: Vec<usize> = x.iter().chain(&y).chain(&z).copied().collect();
    check(&fillet_radii(&block, &[(here, Radius::Along { stations: vec![(0.0, 3.0), (1.0, 2.0)], start: Some(v3(0.0, b, c)) })], 2).unwrap());
}

#[test]
fn a_radius_along_one_side_runs_smoothly_into_the_others_at_their_own() {
    // A rounded rectangle's rim, one straight side dipping from 2 to 1 halfway and back, the rest at 2. On a straight
    // edge between square faces each section is exactly the ball's, so what's left differs from the rim all at 2 by
    // (1 - pi/4) times the integral of 4 - r^2 along that side, 5 L / 3. Either set can be given first.
    let path = PathBuilder::new(v2(5.0, 0.0))
        .line_to(v2(45.0, 0.0))
        .arc_to(v2(50.0, 5.0), v2(45.0, 5.0), true)
        .line_to(v2(50.0, 25.0))
        .arc_to(v2(45.0, 30.0), v2(45.0, 25.0), true)
        .line_to(v2(5.0, 30.0))
        .arc_to(v2(0.0, 25.0), v2(5.0, 25.0), true)
        .line_to(v2(0.0, 5.0))
        .arc_to(v2(5.0, 0.0), v2(5.0, 5.0), true)
        .close();
    let pad = extrude(&Profile::new(path), &Frame::WORLD, 10.0, 1).unwrap();
    let rim = edges_where(&pad, |m| (m.z - 10.0).abs() < 1e-9);
    let side: Vec<usize> = rim.iter().copied().filter(|&e| pad.edge_midpoint(e).y.abs() < 1e-9).collect();
    let rest: Vec<usize> = rim.iter().copied().filter(|e| !side.contains(e)).collect();
    let want = check(&fillet(&pad, &rim, 2.0, 2).unwrap()) + (1.0 - PI / 4.0) * 5.0 * 40.0 / 3.0;
    let dip = Radius::Along { stations: vec![(0.0, 2.0), (0.5, 1.0), (1.0, 2.0)], start: None };
    close(check(&fillet_radii(&pad, &[(side.clone(), dip.clone()), (rest.clone(), Radius::Constant(2.0))], 2).unwrap()), want, 1e-8, "the dip given first");
    close(check(&fillet_radii(&pad, &[(rest, Radius::Constant(2.0)), (side, dip)], 2).unwrap()), want, 1e-8, "the rest given first");
}

#[test]
fn a_radius_varying_along_a_rim_passes_a_lofts_creased_rails() {
    // A rim whose chain is split where a loft's rails turn sharp, meeting itself in mitres, keeps its radius measured along
    // the whole rim: held at one radius it's the plain fillet exactly, and going up and down it comes out between.
    let square = Profile::new(Wire::polygon(&[v2(-10.0, -10.0), v2(10.0, -10.0), v2(10.0, 10.0), v2(-10.0, 10.0)]));
    let circle = Profile::new(Wire::circle(v2(0.0, 0.0), 7.0));
    // The rails run from the square's corners an eighth of the way round, to the circle at 0, 90, 180 and 270 degrees.
    let sections = [Section::Outline(&square, Frame::translation(Vec3::ZERO)), Section::Outline(&circle, Frame::translation(v3(0.0, 0.0, 20.0)))];
    let starts = vec![Some(v3(10.0, 10.0, 0.0)), Some(v3(7.0, 0.0, 20.0))];
    let lofted = loft_through(&sections, &LoftOptions { starts, ..Default::default() }, 1).unwrap();
    let rim = edges_where(&lofted, |m| (m.z - 20.0).abs() < 1e-9);
    let at = |r: f64| check(&fillet(&lofted, &rim, r, 2).unwrap());
    let held = fillet_radii(&lofted, &[(rim.clone(), Radius::Along { stations: vec![(0.0, 1.0), (1.0, 1.0)], start: None })], 2).unwrap();
    close(check(&held), at(1.0), 1e-12, "held at 1");
    let varied = check(&fillet_radii(&lofted, &[(rim.clone(), Radius::Along { stations: vec![(0.0, 1.0), (0.5, 1.5), (1.0, 1.0)], start: None })], 2).unwrap());
    assert!(varied < at(1.0) && varied > at(1.5), "{varied}");
}

#[test]
fn a_convex_fillet_meeting_a_concave_one_with_the_third_edge_sharp_fades_out_round_its_end() {
    // An L's inside corner and the edge of its end along the floor, the end's upright edge left sharp. The two never meet,
    // one above the floor and one below. The concave one goes first, and the convex one runs on round its end, along the
    // arc where it meets the end face, its radius going smoothly to nothing where that arc meets the edge left sharp.
    // OpenCASCADE makes 11992.072263498 at radius 2, its corner a patch of its own.
    let outline = Wire::polygon(&[v2(-10.0, -10.0), v2(30.0, -10.0), v2(30.0, 0.0), v2(0.0, 0.0), v2(0.0, 20.0), v2(-10.0, 20.0)]);
    let l = extrude(&Profile::new(outline), &Frame::new(Vec3::ZERO, v3(0.0, -1.0, 0.0), Vec3::X), -20.0, 1).unwrap();
    let inner = edges_where(&l, |m| m.x.abs() < 1e-9 && m.z.abs() < 1e-9);
    let floor_end = edges_where(&l, |m| m.y.abs() < 1e-9 && m.z.abs() < 1e-9 && m.x > 0.0);
    let out = fillet(&l, &[inner[0], floor_end[0]], 2.0, 2).unwrap();
    let v = check(&out);
    // Square to the edge at any place, it takes off a square as wide as the radius there less a quarter of a disc. Round the
    // quarter of a circle of radius r where it fades, as r (1 - x^2), that's further from the circle's middle and so longer.
    let r: f64 = 2.0;
    let fading = PI / 2.0 * r.powi(3) * ((1.0 - PI / 4.0) * 8.0 / 15.0 + (5.0 / 6.0 - PI / 4.0) * 16.0 / 35.0);
    let want = 12000.0 + (1.0 - PI / 4.0) * r * r * (20.0 - 28.0) - fading;
    assert!((v - want).abs() < 1e-5, "{v} against {want}");
    // The end's upright edge is still there, sharp, from where the fade ends to the top.
    let upright = edges_where(&out, |m| m.x.abs() < 1e-9 && m.y.abs() < 1e-9 && m.z > 2.0);
    assert_eq!(upright.len(), 1);
    let e = &out.edges[upright[0]];
    let low = e.curve.eval(e.t0).z.min(e.curve.eval(e.t1).z);
    assert!((low - 2.0).abs() < 1e-7, "it starts at {low}");
}

/// A pyramid with `n` sides, 10 out to its base's corners and 12 high, its planes and its tip.
fn pyramid(n: usize) -> (Vec<(Vec3, f64)>, Vec3) {
    let tip = v3(0.0, 0.0, 12.0);
    let at = |k: usize| {
        let a = TAU * (k as f64 + 0.5) / n as f64;
        v3(10.0 * a.cos(), 10.0 * a.sin(), 0.0)
    };
    let mut planes = vec![(-Vec3::Z, 0.0)];
    for k in 0..n {
        let m = (at(k + 1) - at(k)).cross(tip - at(k)).normalized();
        planes.push((m, m.dot(tip)));
    }
    (planes, tip)
}

/// By Simpson's rule, halving wherever it isn't settled.
fn adaptive(f: &mut dyn FnMut(f64) -> f64, a: f64, b: f64, tol: f64) -> f64 {
    #[allow(clippy::too_many_arguments)]
    fn go(f: &mut dyn FnMut(f64) -> f64, a: f64, fa: f64, m: f64, fm: f64, b: f64, fb: f64, whole: f64, tol: f64, depth: usize) -> f64 {
        let (l, r) = ((a + m) / 2.0, (m + b) / 2.0);
        let (fl, fr) = (f(l), f(r));
        let (left, right) = ((m - a) / 6.0 * (fa + 4.0 * fl + fm), (b - m) / 6.0 * (fm + 4.0 * fr + fb));
        let d = left + right - whole;
        if depth == 0 || d.abs() <= 15.0 * tol {
            return left + right + d / 15.0;
        }
        go(f, a, fa, l, fl, m, fm, left, tol / 2.0, depth - 1) + go(f, m, fm, r, fr, b, fb, right, tol / 2.0, depth - 1)
    }
    let pieces = 16;
    (0..pieces).map(|k| {
        let (x, y) = (a + (b - a) * k as f64 / pieces as f64, a + (b - a) * (k + 1) as f64 / pieces as f64);
        let m = (x + y) / 2.0;
        let (fx, fm, fy) = (f(x), f(m), f(y));
        go(f, x, fx, m, fm, y, fy, (y - x) / 6.0 * (fx + 4.0 * fm + fy), tol / pieces as f64, 24)
    }).sum()
}

#[test]
fn a_corner_of_four_or_more_edges_with_some_left_sharp_meets_in_mitres() {
    // Chamfering an edge of a convex solid takes off one more half-space, whichever others are chamfered, so every subset of
    // a pyramid's slanted edges has a closed form.
    let d = 1.0;
    for n in [4, 5] {
        let (planes, tip) = pyramid(n);
        let solid = polytope_solid(&planes);
        let slanted: Vec<usize> = (0..n).map(|k| edges_where(&solid, |m| near(m, (tip + v3(10.0 * (TAU * (k as f64 + 0.5) / n as f64).cos(), 10.0 * (TAU * (k as f64 + 0.5) / n as f64).sin(), 0.0)) * 0.5))[0]).collect();
        for mask in 1u32..1 << n {
            let picked: Vec<usize> = (0..n).filter(|k| mask >> k & 1 == 1).collect();
            let mut cut = planes.clone();
            for &k in &picked {
                // Between the side before the base's corner k and the one after it.
                let (a, b) = (planes[1 + (k + n - 1) % n].0, planes[1 + k].0);
                let edge = a.cross(b).normalized();
                let m = (a + b).normalized();
                // `d` from the edge, along one of its faces and into it.
                let into = a.cross(edge);
                let into = if into.dot(b) < 0.0 { into } else { -into };
                cut.push((m, m.dot(tip + into * d)));
            }
            let want = polytope_opened(&cut, 0.0);
            let edges: Vec<usize> = picked.iter().map(|k| slanted[*k]).collect();
            close(check(&chamfer(&solid, &edges, d, 2).unwrap()), want, 1e-10, &format!("{n} sides, chamfers on {picked:?}"));
        }
        // Filleting one, as if alone, leaves what a ball reaches between its two faces, which is convex, so some of them
        // leave what's in all of those: at each point of the base, how high that goes.
        let r = 1.0;
        let picked: Vec<usize> = (0..n - 1).collect();
        let pairs: Vec<[(Vec3, f64); 2]> = picked.iter().map(|k| [planes[1 + (k + n - 1) % n], planes[1 + k]]).collect();
        // How far a point is past the ball's reach between two planes: the ball's centre stays r inside both.
        let past = |p: Vec3, [a, b]: &[(Vec3, f64); 2]| -> f64 {
            let (x, y) = (a.0.dot(p) - a.1 + r, b.0.dot(p) - b.1 + r);
            let c = a.0.dot(b.0);
            // In the section, from the corner of the two planes moved in: within the angle of their normals, the distance.
            let (u, v) = ((x - c * y) / (1.0 - c * c), (y - c * x) / (1.0 - c * c));
            if u > 0.0 && v > 0.0 { (u * u + v * v + 2.0 * u * v * c).sqrt() - r } else { x.max(y) - r }
        };
        let lost = |x: f64, y: f64| -> f64 {
            let top = planes[1..].iter().map(|(m, d)| (d - m.x * x - m.y * y) / m.z).fold(f64::INFINITY, f64::min);
            if top <= 0.0 || pairs.iter().all(|q| past(v3(x, y, top), q) <= 0.0) {
                return 0.0;
            }
            let (mut lo, mut hi) = (0.0f64, top);
            if pairs.iter().any(|q| past(v3(x, y, 0.0), q) > 0.0) {
                return top;
            }
            for _ in 0..40 {
                let m = (lo + hi) / 2.0;
                if pairs.iter().all(|q| past(v3(x, y, m), q) <= 0.0) { lo = m } else { hi = m }
            }
            top - (lo + hi) / 2.0
        };
        // Round the tip, by angle and distance out.
        let out = |a: f64| 10.0 * (PI / n as f64).cos() / ((a + PI / n as f64).rem_euclid(TAU / n as f64) - PI / n as f64).cos();
        let want = adaptive(&mut |a| adaptive(&mut |t| t * lost(t * a.cos(), t * a.sin()), 0.0, out(a), 1e-7), 0.0, TAU, 1e-6);
        let edges: Vec<usize> = picked.iter().map(|k| slanted[*k]).collect();
        let removed = check(&solid) - check(&fillet(&solid, &edges, r, 2).unwrap());
        close(removed, want, 1e-5, &format!("{n} sides, all but one slanted edge filleted"));
    }
}

/// Steps 15, 10, 10 and 5 high round one point, and that point.
fn stepped_corner() -> (Body, Vec3) {
    let slab = |x: f64, y: f64, z: f64| box_solid(&Frame::translation(v3(x, y, 0.0)), 10.0, 10.0, z, 1).unwrap();
    let steps = [(-10.0, 0.0, 10.0), (0.0, -10.0, 10.0), (-10.0, -10.0, 5.0)].iter().fold(slab(0.0, 0.0, 15.0), |b, (x, y, z)| union(&b, &slab(*x, *y, *z)).unwrap());
    (steps, v3(0.0, 0.0, 10.0))
}

/// The edges that end at a point.
fn edges_at(b: &Body, p: Vec3) -> Vec<usize> {
    (0..b.edges.len()).filter(|&e| [b.edges[e].v0, b.edges[e].v1].iter().any(|v| b.vertices[*v].dist(p) < 1e-6)).collect()
}

/// The most the surface turns across any edge within `reach` of a point, in radians.
fn turn_near(b: &Body, p: Vec3, reach: f64) -> f64 {
    let uses = b.edge_uses();
    let mut worst = 0.0f64;
    for (e, edge) in b.edges.iter().enumerate() {
        let [x, y] = uses[e].as_slice() else { panic!("edge {e} isn't between two faces") };
        for k in 0..=16 {
            let q = edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k as f64 / 16.0);
            if q.dist(p) < reach {
                worst = worst.max(b.faces[x.0].outward_normal(q).cross(b.faces[y.0].outward_normal(q)).norm());
            }
        }
    }
    worst
}

#[test]
fn a_convex_edge_doesnt_carry_on_into_a_concave_one_in_line_with_it() {
    // Steps 15, 10, 10 and 5 high round one point. Three convex edges and three concave ones meet there, each convex one
    // straight on into a concave one, between the same planes.
    let (steps, corner) = stepped_corner();
    let edge = |d: Vec3, long: f64| edges_where(&steps, |m| near(m, corner + d * (long / 2.0)))[0];
    let (up, left, front) = (edge(Vec3::Z, 5.0), edge(-Vec3::X, 10.0), edge(-Vec3::Y, 10.0));
    let (down, right, back) = (edge(-Vec3::Z, 5.0), edge(Vec3::X, 10.0), edge(Vec3::Y, 10.0));
    let base = check(&steps);
    // Each takes off or adds its section's area all along.
    for (edges, long) in [(vec![up], -5.0), (vec![left], -10.0), (vec![back], 10.0), (vec![down], 5.0), (vec![up, left], -15.0), (vec![right, back], 20.0), (vec![up, left, front], -25.0), (vec![down, right, back], 25.0), (vec![up, down], 0.0)] {
        let name = format!("{edges:?}");
        close(check(&fillet(&steps, &edges, 1.0, 2).unwrap()), base + long * (1.0 - PI / 4.0), 1e-10, &name);
        close(check(&chamfer(&steps, &edges, 1.0, 2).unwrap()), base + long / 2.0, 1e-10, &name);
    }
}

#[test]
fn convex_and_concave_blends_meet_at_a_corner_in_a_smooth_patch() {
    // Turned inside out through the corner, the stepped one is itself, so what rounding all six edges takes off in one place
    // it adds in another, and what one set of edges takes off, the opposite ones add.
    let (steps, corner) = stepped_corner();
    let base = check(&steps);
    let here = edges_at(&steps, corner);
    assert_eq!(here.len(), 6);
    for r in [0.5, 2.0] {
        let out = fillet(&steps, &here, r, 2).unwrap();
        assert!((check(&out) - base).abs() < 1e-6, "{r}: {}", check(&out) - base);
        assert!(turn_near(&out, corner, 2.5 * r) < 1e-4, "{r} isn't smooth: {}", turn_near(&out, corner, 2.5 * r));
        let cut = chamfer(&steps, &here, r, 2).unwrap();
        close(check(&cut), base, 1e-12, "chamfered");
        // Six chamfers and the flat hexagon between them.
        assert_eq!(cut.faces.len(), steps.faces.len() + 7);
    }
    let along = |d: Vec3| here.iter().copied().find(|e| (steps.edge_midpoint(*e) - corner).normalized().dist(d) < 1e-9).unwrap();
    let (x, y, z) = (Vec3::X, Vec3::Y, Vec3::Z);
    for set in [vec![z, y], vec![z, -x, y], vec![z, y, -z], vec![x, -y, z, -x]] {
        let one: Vec<usize> = set.iter().map(|d| along(*d)).collect();
        let other: Vec<usize> = set.iter().map(|d| along(-*d)).collect();
        for (name, blend) in [("filleted", fillet as fn(&Body, &[usize], f64, u32) -> Result<Body>), ("chamfered", chamfer)] {
            let (a, b) = (check(&blend(&steps, &one, 1.0, 2).unwrap()) - base, check(&blend(&steps, &other, 1.0, 2).unwrap()) - base);
            assert!((a + b).abs() < 1e-5, "{set:?} {name}: {a} and {b}");
        }
        let out = fillet(&steps, &one, 1.0, 2).unwrap();
        assert!(turn_near(&out, corner, 1.8) < 1e-4, "{set:?} isn't smooth: {}", turn_near(&out, corner, 1.8));
    }
    // Every edge with a radius of its own, and one set's still changing as it gets there.
    let each: Vec<(Vec<usize>, Radius)> = here.iter().zip([0.5, 1.0, 1.5, 1.0, 0.5, 0.7]).map(|(e, r)| (vec![*e], Radius::Constant(r))).collect();
    let changing = vec![(here[..3].to_vec(), Radius::Constant(1.0)), (here[3..].to_vec(), Radius::Along { stations: vec![(0.0, 1.0), (1.0, 0.5)], start: Some(corner) })];
    for sets in [each, changing] {
        let out = fillet_radii(&steps, &sets, 2).unwrap();
        check(&out);
        assert!(turn_near(&out, corner, 2.0) < 1e-4, "{sets:?} isn't smooth: {}", turn_near(&out, corner, 2.0));
    }
}

#[test]
fn ten_fillets_meet_at_a_corner() {
    // More than balls are tried for, so they meet in a smooth patch.
    let (planes, tip) = pyramid(10);
    let solid = polytope_solid(&planes);
    let here = edges_at(&solid, tip);
    assert_eq!(here.len(), 10);
    let out = fillet(&solid, &here, 1.0, 2).unwrap();
    assert!(check(&out) < check(&solid));
    assert!(turn_near(&out, tip, 1.5) < 1e-4, "it isn't smooth: {}", turn_near(&out, tip, 1.5));
}

#[test]
fn ridges_and_valleys_of_a_roof_meet_in_a_smooth_patch() {
    // Gables crossing, with three ridges or four and a valley between each two that turn a corner. There's no closed form for
    // the corner, but OpenCASCADE has its own, and they can only differ there. Of the whole change in volume, that's 1.6% and
    // 1.8% for the fillets and 4.0% and 0.5% for the chamfers.
    let gable = |a: f64, from: f64| -> Body {
        let d = v3(a.cos(), a.sin(), 0.0);
        let frame = Frame { origin: d * from, x: Vec3::Z.cross(d), y: Vec3::Z, z: d };
        extrude(&Profile::new(Wire::polygon(&[v2(-10.0, 0.0), v2(10.0, 0.0), v2(0.0, 10.0)])), &frame, 20.0 - from, 1).unwrap()
    };
    let three = union(&gable(0.0, -20.0), &gable(PI / 2.0, 0.0)).unwrap();
    let four = union(&three, &gable(-PI / 2.0, 0.0)).unwrap();
    let top = v3(0.0, 0.0, 10.0);
    for (roof, edges, theirs) in [(&three, 5, [-11.008449, -15.412035]), (&four, 8, [-13.512567, -11.708969])] {
        let here = edges_at(roof, top);
        assert_eq!(here.len(), edges);
        let base = check(roof);
        let out = fillet(roof, &here, 1.0, 2).unwrap();
        close(check(&out) - base, theirs[0], 0.02, "filleted");
        assert!(turn_near(&out, top, 2.0) < 1e-4, "{edges} edges aren't smooth: {}", turn_near(&out, top, 2.0));
        close(check(&chamfer(roof, &here, 1.0, 2).unwrap()) - base, theirs[1], 0.05, "chamfered");
        // With just one of them picked, it runs out along the others.
        for e in &here {
            check(&fillet(roof, &[*e], 1.0, 2).unwrap());
            check(&chamfer(roof, &[*e], 1.0, 2).unwrap());
        }
    }
}

#[test]
fn some_of_the_edges_at_a_curved_tip_run_out_along_the_rest() {
    // A tip between four cylinders. Whichever corner round it the picking starts from, it comes out the same.
    let tip = v3(0.0, 0.0, 12.0);
    let solid = (0..4).fold(box_solid(&Frame::translation(v3(-15.0, -15.0, 0.0)), 30.0, 30.0, 14.0, 1).unwrap(), |b, k| {
        let a = TAU * k as f64 / 4.0;
        let d = v3(a.cos(), a.sin(), 0.0);
        let m = (d * 1.2 + Vec3::Z).normalized();
        let axis = Vec3::Z.cross(d);
        intersect(&b, &cylinder(&Frame::new(tip - m * 40.0 - axis * 60.0, axis, d), 40.0, 120.0, 10 + k as u32).unwrap()).unwrap()
    });
    let base = check(&solid);
    let mut here = edges_at(&solid, tip);
    assert_eq!(here.len(), 4);
    here.sort_by(|a, b| {
        let at = |e: usize| { let m = solid.edge_midpoint(e); m.y.atan2(m.x) };
        at(*a).total_cmp(&at(*b))
    });
    for set in [vec![0], vec![0, 1], vec![0, 2], vec![0, 1, 2]] {
        for (name, blend) in [("filleted", fillet as fn(&Body, &[usize], f64, u32) -> Result<Body>), ("chamfered", chamfer)] {
            let lost: Vec<f64> = (0..4).map(|k| {
                let edges: Vec<usize> = set.iter().map(|i| here[(i + k) % 4]).collect();
                base - check(&blend(&solid, &edges, 1.0, 50).unwrap())
            }).collect();
            assert!(lost.iter().all(|x| *x > 0.0 && (x - lost[0]).abs() < 1e-4), "{set:?} {name}: {lost:?}");
        }
    }
}
