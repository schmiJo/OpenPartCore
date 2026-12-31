//! Fillets on every edge of a pocket whose walls lean. Rounding its uprights first and all the rest after, as at other corners
//! where edges going in and out meet, is refused there. Then its inside edges are rounded together, and the others after them.

use coreshape::blend::edge_is_convex;
use coreshape::boolean::subtract;
use coreshape::profile::{Profile, Wire};
use coreshape::*;
use std::f64::consts::FRAC_PI_2;

const ON: BlendOptions = BlendOptions { propagate: true };

/// A block of 80 x 50 x 20 and a pocket of 60 x 30 at its mouth, down to 4 over its base, all walls leaning by `degrees`: the
/// block's inwards going up from the base, and the pocket's outwards.
fn tray(degrees: f64) -> Body {
    let block = extrude(&Profile::new(Wire::rect_centered(80.0, 50.0)), &Frame::WORLD, 20.0, 1).unwrap();
    let pocket = extrude(&Profile::new(Wire::rect_centered(60.0, 30.0)), &Frame { origin: v3(0.0, 0.0, 4.0), ..Frame::WORLD }, 30.0, 2).unwrap();
    let walls = |b: &Body| -> Vec<usize> { (0..b.faces.len()).filter(|&f| b.faces[f].surface.normal(Vec3::ZERO).z.abs() < 0.5).collect() };
    if degrees == 0.0 {
        return subtract(&block, &pocket).unwrap();
    }
    let block = draft(&block, &walls(&block), Vec3::Z, Vec3::ZERO, degrees.to_radians()).unwrap();
    let pocket = draft(&pocket, &walls(&pocket), -Vec3::Z, v3(0.0, 0.0, 20.0), degrees.to_radians()).unwrap();
    subtract(&block, &pocket).unwrap()
}

/// Three planes meeting at a corner, as normals and distances from the origin, with what's kept on their near sides.
struct Corner([(Vec3, f64); 3]);

impl Corner {
    fn moved_in(&self, by: f64) -> Corner {
        Corner(self.0.map(|(n, d)| (n, d - by)))
    }

    fn distance(&self, p: Vec3) -> f64 {
        p.dist(self.nearest(p))
    }

    /// The nearest point of what's kept: the point itself, or on a face, on an edge or at the corner.
    fn nearest(&self, p: Vec3) -> Vec3 {
        let on = |q: Vec3| self.0.iter().all(|(n, d)| n.dot(q) - d < 1e-9);
        if on(p) {
            return p;
        }
        let mut best = v3(f64::MAX, 0.0, 0.0);
        let mut take = |q: Vec3| {
            if on(q) && p.dist(q) < p.dist(best) {
                best = q;
            }
        };
        let meet = |m: [(Vec3, f64); 3]| {
            let [(a, x), (b, y), (c, z)] = m;
            (b.cross(c) * x + c.cross(a) * y + a.cross(b) * z) / a.dot(b.cross(c))
        };
        for i in 0..3 {
            let (n, d) = self.0[i];
            take(p - n * (n.dot(p) - d));
            let (m, e) = self.0[(i + 1) % 3];
            let along = n.cross(m);
            take(meet([(n, d), (m, e), (along, along.dot(p))]));
        }
        take(meet(self.0));
        best
    }
}

/// From 0 to 1, by two places in each of `n` stretches, which is right for a cubic.
fn integral(n: usize, f: &dyn Fn(f64) -> f64) -> f64 {
    let off = 0.5 / 3f64.sqrt();
    (0..n).map(|k| (f((k as f64 + 0.5 - off) / n as f64) + f((k as f64 + 0.5 + off) / n as f64)) / (2.0 * n as f64)).sum()
}

/// How far out something reaches from the z axis in a direction, at one height, where it's convex.
fn reach(within: impl Fn(f64) -> bool) -> f64 {
    let (mut lo, mut hi) = (0.0, 60.0);
    for _ in 0..34 {
        let m = (lo + hi) / 2.0;
        if within(m) {
            lo = m;
        } else {
            hi = m;
        }
    }
    lo
}

/// The volume of the tray with every edge rounded to `r`, by what a ball does and with none of the kernel: slices of a quarter
/// of it, each measured by its reach from the middle. Rounding what sticks out keeps what a ball inside can cover, which for a
/// corner of flat faces is what's within `r` of the corner moved in by `r`. The pocket's inside edges are the same with the
/// hollow for the solid. At its mouth the ball, inside the walls and touching the top, is centred `r` below it and
/// `r` from the rounded hollow, so `2r` from the hollow moved in by `r`, and what's inside its path goes too.
fn by_slices(degrees: f64, r: f64) -> f64 {
    const TURNS: usize = 100;
    let (s, c) = degrees.to_radians().sin_cos();
    let wall = |x: f64, y: f64, z: f64, up: f64| {
        let n = v3(x * c, y * c, up * s);
        move |out: f64| (n, n.dot(v3(x * out, y * out, z)))
    };
    let outside = |z_out: f64, up: f64| Corner([wall(1.0, 0.0, 0.0, 1.0)(40.0), wall(0.0, 1.0, 0.0, 1.0)(25.0), (v3(0.0, 0.0, up), up * z_out)]);
    let hollow = Corner([wall(1.0, 0.0, 20.0, -1.0)(30.0), wall(0.0, 1.0, 20.0, -1.0)(15.0), (v3(0.0, 0.0, -1.0), -4.0)]);
    let (below, above, small) = (outside(0.0, -1.0).moved_in(r), outside(20.0, 1.0).moved_in(r), hollow.moved_in(r));

    // A quarter of a slice, either way from the corner, by angles closer together near it, as that's where its reach bends.
    let area = |corner: f64, out: &dyn Fn(f64, Vec3) -> f64| -> f64 {
        [-corner, FRAC_PI_2 - corner]
            .iter()
            .map(|way| {
                integral(TURNS, &|x| {
                    let a = corner + way * x * x * x;
                    out(a, v3(a.cos(), a.sin(), 0.0)).powi(2) / 2.0 * way.abs() * 3.0 * x * x
                })
            })
            .sum()
    };
    let outer_corner = |z: f64| (25.0 - z * s / c).atan2(40.0 - z * s / c);
    let hollow_corner = |z: f64| (15.0 - (20.0 - z) * s / c).atan2(30.0 - (20.0 - z) * s / c);
    let slice = |z: f64| Vec3::Z * z;
    let full = |z: f64| area(outer_corner(z), &|_, d| reach(|m| if z < 10.0 { &below } else { &above }.distance(d * m + slice(z)) <= r));
    let hole = |z: f64| area(hollow_corner(z), &|_, d| reach(|m| small.distance(d * m + slice(z)) <= r));
    // The ball's centre round the mouth, and the way out from there, level.
    let path: Vec<Vec3> = (0..=40 * TURNS)
        .map(|k| {
            let a = FRAC_PI_2 * k as f64 / (40 * TURNS) as f64;
            let d = v3(a.cos(), a.sin(), 0.0);
            d * reach(|m| small.distance(d * m + slice(20.0 - r)) <= 2.0 * r)
        })
        .collect();
    let mouth = |z: f64| {
        let back = (r * r - (z - 20.0 + r).powi(2)).max(0.0).sqrt();
        // The path moved in by that much, as its reach at each angle.
        let inner: Vec<(f64, f64)> = path
            .windows(2)
            .map(|w| {
                let q = (w[0] + w[1]) / 2.0 - (w[1] - w[0]).cross(Vec3::Z).normalized() * back;
                (q.y.atan2(q.x), q.norm())
            })
            .collect();
        area(hollow_corner(z), &|a, d| {
            let i = inner.partition_point(|x| x.0 < a).clamp(1, inner.len() - 1);
            let ((a0, r0), (a1, r1)) = (inner[i - 1], inner[i]);
            let there = r0 + (r1 - r0) * (a - a0) / (a1 - a0);
            // Lower down than it touches the wall, a ball further down the wall covers what's between: one touching there, straight
            // out from the wall, has its centre no higher than the top allows.
            let q = d * there + slice(z);
            let wall = small.nearest(q);
            let touching = wall + (q - wall).normalized() * (2.0 * r);
            let hollow = reach(|m| small.distance(d * m + slice(z)) <= r);
            if touching.z > 20.0 - r { there.max(hollow) } else { hollow }
        })
    };
    // Slices closer together where a ball's side is nearly level: by the angle round the ball rather than the height.
    let bottom = |from: f64, f: &dyn Fn(f64) -> f64| integral(24, &|x| f(from + r * (1.0 - (x * FRAC_PI_2).cos())) * r * (x * FRAC_PI_2).sin() * FRAC_PI_2);
    let top = |to: f64, f: &dyn Fn(f64) -> f64| integral(24, &|x| f(to - r + r * (x * FRAC_PI_2).sin()) * r * (x * FRAC_PI_2).cos() * FRAC_PI_2);
    let between = |from: f64, to: f64, f: &dyn Fn(f64) -> f64| integral(10, &|x| f(from + (to - from) * x) * (to - from));
    let solid = bottom(0.0, &full) + between(r, 2.0 * r, &full) + between(2.0 * r, 10.0, &full) + between(10.0, 20.0 - r, &full) + top(20.0, &full);
    let empty = bottom(4.0, &hole) + between(4.0 + r, 20.0 - r, &hole) + top(20.0, &mouth);
    4.0 * (solid - empty)
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

/// The names of what a fillet made: which faces each round is between, in order.
fn names(b: &Body) -> Vec<Vec<FaceTag>> {
    let mut out: Vec<Vec<FaceTag>> = b.faces.iter().filter(|f| f.tag.feature == 9).map(|f| f.origin.between.clone()).collect();
    out.sort();
    out
}

fn all(b: &Body) -> Vec<usize> {
    (0..b.edges.len()).collect()
}

/// That each round is a ball's: at every place on it, a ball of its radius touching it there keeps clear of every flat face of the
/// part by its radius, on the side it's on, and touches one at least.
fn rolls(b: &Body, out: &Body, r: f64) {
    let mesh = tessellate(out, &TessParams { chord: 0.02, angle: 0.1 }).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);
    let uses = out.edge_uses();
    for (e, g) in out.edges.iter().enumerate() {
        let p = g.eval_mid();
        let (x, y) = (&out.faces[uses[e][0].0], &out.faces[uses[e][1].0]);
        let off = x.outward_normal(p).cross(y.outward_normal(p)).norm();
        assert!(off < 1e-5 && x.outward_normal(p).dot(y.outward_normal(p)) > 0.0, "{off:.2e} off tangent at {p:?}");
    }
    let mut looked = 0;
    for (t, f) in mesh.triangles.iter().zip(&mesh.face_of_triangle) {
        let face = &out.faces[*f as usize];
        if face.tag.feature != 9 {
            continue;
        }
        for p in t.map(|i| mesh.positions[i as usize]) {
            let n = face.outward_normal(p);
            let near = |side: f64| b.faces.iter().filter(|f| face.origin.between.contains(&f.tag)).map(|f| (f.surface.sdf(p + n * (side * r)).abs() - r).abs()).fold(f64::MAX, f64::min);
            let off = near(-1.0).min(near(1.0));
            assert!(off < 1e-5, "no ball touches the round at {p:?}: {off:.2e} off");
            looked += 1;
        }
    }
    assert!(looked > 1000, "{looked}");
}

#[test]
fn every_edge_of_a_tray_with_leaning_walls() {
    // With upright walls it never needed this, which shows the slices are right.
    let straight = tray(0.0);
    let direct = fillet_with(&straight, &all(&straight), 1.0, ON, 9).unwrap();
    let (made, sum) = (volume(&direct), by_slices(0.0, 1.0));
    println!("0 degrees, r 1: {made:.5}, by slices {sum:.5}");
    assert!((made - sum).abs() < 3e-3, "{made} against {sum}");

    let mut known = None;
    for (degrees, r) in [(3.0, 1.0), (10.0, 1.0), (3.0, 2.5), (10.0, 2.5)] {
        let b = tray(degrees);
        let out = fillet_with(&b, &all(&b), r, ON, 9).unwrap_or_else(|why| panic!("{degrees} degrees, r {r}: {why}"));
        validate(&out).unwrap();
        rolls(&b, &out, r);
        let (made, sum) = (volume(&out), by_slices(degrees, r));
        println!("{degrees} degrees, r {r}: {made:.5}, by slices {sum:.5}, was {:.5}", volume(&b));
        assert!((made - sum).abs() < 3e-3 * r * r, "{degrees} degrees, r {r}: {made} against {sum}");
        // The names are the ones it gets when it's done by hand in two goes, whatever the angle and the radius.
        let inside: Vec<usize> = all(&b).into_iter().filter(|&e| !edge_is_convex(&b, &b.edge_uses(), e).unwrap()).collect();
        assert_eq!(inside.len(), 8);
        let first = fillet_with(&b, &inside, r, ON, 9).unwrap();
        let left: Vec<usize> = (0..first.edges.len()).filter(|&e| edge_is_convex(&first, &first.edge_uses(), e) == Some(true)).collect();
        let by_hand = fillet_with(&first, &left, r, ON, 9).unwrap();
        assert_eq!(names(&out), names(&by_hand), "{degrees} degrees, r {r}");
        assert!((made - volume(&by_hand)).abs() < 1e-6);
        assert_eq!(names(&out), *known.get_or_insert_with(|| names(&out)), "{degrees} degrees, r {r}");
        // And the same every time, whichever way round the edges come.
        let back: Vec<usize> = all(&b).into_iter().rev().collect();
        let again = fillet_with(&b, &back, r, ON, 9).unwrap();
        assert_eq!(names(&again), names(&out));
        assert!((volume(&again) - made).abs() < 1e-6);
    }
}

/// Only the pocket's own edges.
#[test]
fn a_whole_pocket_with_leaning_walls() {
    for degrees in [3.0, 10.0] {
        let b = tray(degrees);
        let uses = b.edge_uses();
        let pocket: Vec<usize> = all(&b).into_iter().filter(|&e| uses[e].iter().any(|u| b.faces[u.0].tag.feature == 2)).collect();
        assert_eq!(pocket.len(), 12);
        let out = fillet_with(&b, &pocket, 1.0, ON, 9).unwrap();
        validate(&out).unwrap();
        // The block's own edges are as they were: 12 of them, between the same faces.
        let rounds = out.faces.iter().filter(|f| f.tag.feature == 9).count();
        let kept = out.edge_uses().iter().filter(|u| u.iter().all(|x| out.faces[x.0].tag.feature == 1)).count();
        // One round for each of the pocket's 4 uprights and 4 edges round its floor, one for each corner of the floor, and the
        // mouth's in two halves, as a face can't go all the way round.
        assert_eq!((rounds, kept), (4 + 4 + 4 + 2, 12));
        // It takes the same off as in the tray with all its edges rounded, less what comes off the block's.
        let block = extrude(&Profile::new(Wire::rect_centered(80.0, 50.0)), &Frame::WORLD, 20.0, 1).unwrap();
        let walls: Vec<usize> = (0..block.faces.len()).filter(|&f| block.faces[f].surface.normal(Vec3::ZERO).z.abs() < 0.5).collect();
        let block = draft(&block, &walls, Vec3::Z, Vec3::ZERO, f64::to_radians(degrees)).unwrap();
        let round_block = fillet_with(&block, &all(&block), 1.0, ON, 9).unwrap();
        let whole = by_slices(degrees, 1.0);
        let expected = whole + volume(&block) - volume(&round_block);
        assert!((volume(&out) - expected).abs() < 3e-3, "{} against {expected}", volume(&out));
    }
}

/// Where the rest can't be done after the inside edges either, it's still refused, and for the reason it was at first.
#[test]
fn what_cant_be_done_either_way_is_refused_as_before() {
    let b = tray(10.0);
    // The rim is 10 wide at its top, less what leaning takes: two rounds of 6 don't fit on it.
    let why = fillet_with(&b, &all(&b), 6.0, ON, 9).unwrap_err().to_string();
    println!("{why}");
    assert!(why.contains("a fillet of radius 6 doesn't fit on this edge at (25.4996, -10.4175, 4.0000)"), "{why}");
}

/// With one edge of the mouth picked and not the others, its round fades out round the ends of the uprights', and the other three
/// stay as sharp as they are with only the inside edges rounded.
#[test]
fn edges_that_werent_picked_stay_sharp() {
    let b = tray(10.0);
    let uses = b.edge_uses();
    let inside: Vec<usize> = all(&b).into_iter().filter(|&e| !edge_is_convex(&b, &uses, e).unwrap()).collect();
    let mouth: Vec<usize> = all(&b).into_iter().filter(|&e| uses[e].iter().any(|u| b.faces[u.0].tag.feature == 2) && !inside.contains(&e)).collect();
    assert_eq!((inside.len(), mouth.len()), (8, 4));
    // How much of an edge of the tray is still there as a sharp one.
    let sharp = |out: &Body, e: usize| -> f64 {
        let (from, to) = (b.edges[e].curve.eval(b.edges[e].t0), b.edges[e].curve.eval(b.edges[e].t1));
        let along = (to - from).normalized();
        let off = |p: Vec3| (p - from - along * (p - from).dot(along)).norm();
        let lines = out.edges.iter().filter(|x| matches!(x.curve, Curve::Line { .. }));
        lines.map(|x| (x.curve.eval(x.t0), x.curve.eval(x.t1))).filter(|(p, q)| off(*p) < 1e-6 && off(*q) < 1e-6).map(|(p, q)| p.dist(q)).sum()
    };
    for r in [0.5, 1.0, 2.0] {
        let only_inside = fillet_with(&b, &inside, r, ON, 9).unwrap();
        for &one in &mouth {
            let picked: Vec<usize> = inside.iter().copied().chain([one]).collect();
            let out = fillet_with(&b, &picked, r, ON, 9).unwrap();
            validate(&out).unwrap();
            assert_eq!(sharp(&out, one), 0.0);
            for &other in mouth.iter().filter(|&&e| e != one) {
                let (left, before) = (sharp(&out, other), sharp(&only_inside, other));
                assert!(before > 20.0 && (left - before).abs() < 1e-5, "r {r}: {left} of {before} left");
            }
            // What the two take and add by themselves, but for the two corners.
            let alone = volume(&fillet_with(&b, &[one], r, ON, 9).unwrap()) - volume(&b);
            let more = volume(&out) - volume(&only_inside) - alone;
            assert!(more.abs() < 0.1 * r * r * r, "r {r}: {more} at the corners");
        }
    }
}
