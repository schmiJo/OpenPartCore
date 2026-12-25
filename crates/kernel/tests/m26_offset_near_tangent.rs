//! Offset and shell of lofts whose side edges are sharp at one end and smooth at another, or in the middle. Each volume is
//! held against an integral over level cuts, which only asks the part's own side faces how far away they are, and uses none
//! of the edges the offset made.

use coreshape::boolean::subtract;
use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::surface::Surface;
use coreshape::*;
use std::f64::consts::{PI, TAU};

fn at(z: f64) -> Frame {
    Frame { origin: v3(0.0, 0.0, z), ..Frame::WORLD }
}

fn circle(r: f64) -> Profile {
    Profile::new(Wire::circle(v2(0.0, 0.0), r))
}

fn ellipse(a: f64, b: f64) -> Profile {
    let c = Spline::ellipse_arc(Vec3::ZERO, Vec3::X, Vec3::Y, a, b, 0.0, TAU).unwrap();
    Profile::new(PathBuilder::new(v2(a, 0.0)).spline_to(c).close())
}

fn rect(w: f64, h: f64) -> Profile {
    Profile::new(Wire::rect_centered(w, h))
}

/// The nozzle demo's loft: a rectangle through a circle to an ellipse.
fn nozzle() -> Body {
    loft(&[(&rect(60.0, 45.0), at(0.0)), (&circle(14.0), at(44.0)), (&ellipse(22.0, 15.4), at(80.0))], 1).unwrap()
}

fn duct() -> Body {
    loft(&[(&rect(120.0, 80.0), at(0.0)), (&circle(40.0), at(100.0))], 1).unwrap()
}

fn mirrored(b: &Body) -> Body {
    b.mirrored(&Mirror::new(Vec3::ZERO, Vec3::X))
}

fn gauss(n: usize) -> Vec<(f64, f64)> {
    // Newton on the Legendre polynomial's roots.
    (0..n)
        .map(|i| {
            let mut x = (PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
            let mut slope = 1.0;
            for _ in 0..60 {
                let (mut p, mut q) = (1.0, 0.0);
                for k in 0..n {
                    (p, q) = (((2 * k + 1) as f64 * x * p - k as f64 * q) / (k + 1) as f64, p);
                }
                slope = n as f64 * (x * p - q) / (x * x - 1.0);
                x -= p / slope;
            }
            (x, 2.0 / ((1.0 - x * x) * slope * slope))
        })
        .collect()
}

/// The volume between heights `lo` and `hi` of a loft up z about the z axis with its side faces moved out by `d`, by level
/// cuts. A cut's outline, from the axis, is where the side face there has its distance `d`, up to where the next face's has
/// it at the same place. `stops` are heights to break at.
fn moved_volume(part: &Body, d: f64, stops: &[f64]) -> f64 {
    let sides: Vec<usize> = (0..part.faces.len()).filter(|&f| !matches!(part.faces[f].surface, Surface::Plane(_))).collect();
    let uses = part.edge_uses();
    let out = |f: usize, p: Vec3| part.faces[f].surface.sdf(p) * if part.faces[f].flipped { -1.0 } else { 1.0 };
    // The side edges, each with its faces, the one before it going round first.
    let azimuth = |p: Vec3| p.y.atan2(p.x);
    let turn = |a: f64| (a + PI).rem_euclid(TAU) - PI;
    let (z0, z1) = (part.aabb().min.z, part.aabb().max.z);
    let rails: Vec<(usize, usize, usize)> = (0..part.edges.len())
        .filter(|&e| uses[e].iter().all(|u| sides.contains(&u.0)))
        .map(|e| {
            let (f, g) = (uses[e][0].0, uses[e][1].0);
            let p = part.edges[e].eval_mid();
            let c = |f: usize| {
                let mut m = Vec3::ZERO;
                for c in part.faces[f].loops.iter().flatten() {
                    m += part.coedge_point(*c, 0.5);
                }
                turn(azimuth(m) - azimuth(p))
            };
            if c(f) < c(g) { (e, f, g) } else { (e, g, f) }
        })
        .collect();
    assert_eq!(rails.len(), sides.len());
    let on_rail = |e: usize, z: f64| -> Vec3 {
        let e = &part.edges[e];
        let (mut lo, mut hi) = (e.t0, e.t1);
        let rising = e.curve.eval(hi).z > e.curve.eval(lo).z;
        for _ in 0..50 {
            let m = (lo + hi) / 2.0;
            if (e.curve.eval(m).z < z) == rising { lo = m } else { hi = m }
        }
        e.curve.eval((lo + hi) / 2.0)
    };
    let rule = gauss(12);
    let mut volume = 0.0;
    for w in stops.windows(2) {
        for (x, weight) in gauss(20) {
            let z = (w[0] + w[1]) / 2.0 + (w[1] - w[0]) / 2.0 * x;
            let level = z.clamp(z0, z1);
            let mut at: Vec<(f64, usize, usize, f64)> = rails
                .iter()
                .map(|&(e, f, g)| {
                    let p = on_rail(e, level);
                    (azimuth(p), f, g, p.x.hypot(p.y) + d)
                })
                .collect();
            at.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut area = 0.0;
            for i in 0..at.len() {
                let (a, b) = (at[i], at[(i + 1) % at.len()]);
                assert_eq!(a.2, b.1, "a side face runs from one side edge to the next");
                let width = (b.0 - a.0).rem_euclid(TAU);
                let middle = a.0 + width / 2.0;
                // From the middle of this face to the middle of the next.
                let next = at[(i + 2) % at.len()];
                let end = middle + width / 2.0 + (next.0 - b.0).rem_euclid(TAU) / 2.0;
                let mut start = b.3;
                let mut radius = |f: usize, phi: f64| -> f64 {
                    let e = v3(phi.cos(), phi.sin(), 0.0);
                    let mut r = start;
                    for _ in 0..50 {
                        let p = e * r + Vec3::Z * z;
                        let step = (out(f, p) - d) / part.faces[f].outward_normal(p).dot(e);
                        r -= step.clamp(-0.3 * r, 0.3 * r);
                        if step.abs() < 1e-11 { break }
                    }
                    start = r;
                    r
                };
                // Where the two faces cross, near the edge between them, if they cross by enough to tell.
                let edge = middle + width / 2.0;
                let mut gap = |phi: f64| radius(b.1, phi) - radius(b.2, phi);
                // It can be well round from the old one, where that twists about the axis.
                let mut cross = edge;
                let (step, reach) = (0.02, 0.45 * width.min((next.0 - b.0).rem_euclid(TAU)));
                let spots: Vec<(f64, f64)> = (0..=(2.0 * reach / step) as usize).map(|i| edge - reach + step * i as f64).map(|x| (x, gap(x))).collect();
                let nearest = spots.windows(2).filter(|w| w[0].1 * w[1].1 < 0.0).min_by(|x, y| (x[0].0 - edge).abs().total_cmp(&(y[0].0 - edge).abs()));
                if let Some(w) = nearest {
                    let (mut lo, mut hi) = (w[0].0, w[1].0);
                    for _ in 0..40 {
                        let m = (lo + hi) / 2.0;
                        if gap(m) * w[0].1 > 0.0 { lo = m } else { hi = m }
                    }
                    cross = (lo + hi) / 2.0;
                }
                // Finer toward the edge, as past its side a patch carries on along its tangent.
                for (f, from) in [(b.1, middle), (b.2, end)] {
                    let mut far = from;
                    for share in [0.3, 0.05, 0.0] {
                        let near = cross + (from - cross) * share;
                        for &(x, w) in &rule {
                            let r = radius(f, (near + far) / 2.0 + (far - near) / 2.0 * x);
                            area += r * r / 2.0 * w * (far - near).abs() / 2.0;
                        }
                        far = near;
                    }
                }
            }
            volume += area * weight * (w[1] - w[0]) / 2.0;
        }
    }
    volume
}

fn mesh_of(b: &Body) -> f64 {
    let mesh = tessellate(b, &TessParams { chord: 2e-3, angle: 0.06 }).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);
    mesh.volume()
}

fn check(b: &Body, want: f64, what: &str) {
    validate(b).unwrap();
    let props = mass_properties(b);
    println!("{what}: {} wanted {want} (relative {:.2e}), error estimate {:.1e}", props.volume, (props.volume - want) / want, props.volume_error);
    assert!((props.volume - want).abs() < 2e-7 * want, "{what}: {} against {want}", props.volume);
    assert!(props.volume_error < 1e-6 * want, "{what}: estimated error {}", props.volume_error);
    let mesh = mesh_of(b);
    assert!((mesh - want).abs() < 1e-3 * want, "{what}: mesh {mesh} against {want}");
}

#[test]
fn the_level_cuts_measure_the_part_itself() {
    for (part, stops) in [(nozzle(), vec![0.0, 44.0, 80.0]), (duct(), vec![0.0, 100.0])] {
        let v = mass_properties(&part).volume;
        let cuts = moved_volume(&part, 0.0, &stops);
        assert!((cuts - v).abs() < 2e-7 * v, "{cuts} against {v}");
    }
}

#[test]
fn a_nozzle_moves_out_and_in_to_its_true_volume() {
    for (part, name, by) in [(nozzle(), "nozzle", &[0.25, 1.5, -1.5][..]), (mirrored(&nozzle()), "mirrored", &[0.25][..])] {
        for &d in by {
            let want = moved_volume(&part, d, &[-d, 0f64.max(-d), 20.0, 43.0, 44.0, 45.0, 48.0, 60.0, 80f64.min(80.0 + d), 80.0 + d]);
            let moved = offset(&part, d).unwrap_or_else(|e| panic!("{name} by {d}: {e}"));
            check(&moved, want, &format!("{name} by {d}"));
        }
    }
}

#[test]
fn a_square_to_round_duct_shells() {
    let part = duct();
    let open: Vec<usize> = (0..part.faces.len()).filter(|&f| matches!(part.faces[f].surface, Surface::Plane(_))).collect();
    let v = mass_properties(&part).volume;
    for t in [1.0, 3.0, 5.0] {
        let cavity = moved_volume(&part, -t, &[0.0, 100.0]);
        check(&shell(&part, &open, t, 7).unwrap(), v - cavity, &format!("duct open at both ends, {t}"));
        let closed = moved_volume(&part, -t, &[t, 100.0 - t]);
        check(&shell(&part, &[], t, 7).unwrap(), v - closed, &format!("duct closed, {t}"));
    }
}

#[test]
fn out_and_back_is_where_it_started() {
    for part in [nozzle(), duct()] {
        let v = mass_properties(&part).volume;
        for d in [0.5, -0.5] {
            let there = offset(&part, d).unwrap();
            let back = offset(&there, -d).unwrap();
            check(&back, v, &format!("there and back by {d}"));
        }
    }
}

#[test]
fn a_moved_duct_takes_a_boolean() {
    let moved = offset(&duct(), 2.0).unwrap();
    let hole = cylinder(&Frame::new(v3(-200.0, 0.0, 50.0), Vec3::X, Vec3::Y), 10.0, 400.0, 3).unwrap();
    let cut = subtract(&moved, &hole).unwrap();
    let rest = coreshape::boolean::intersect(&moved, &hole).unwrap();
    let (a, b, c) = (mass_properties(&cut).volume, mass_properties(&rest).volume, mass_properties(&moved).volume);
    assert!((a + b - c).abs() < 1e-7 * c, "{a} + {b} against {c}");
}

#[test]
fn a_filleted_box_still_shells_and_a_plate_with_holes_still_goes_out_and_back() {
    let block = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    let round = fillet(&block, &(0..block.edges.len()).collect::<Vec<_>>(), 5.0, 2).unwrap();
    let v = mass_properties(&round).volume;
    // A box rounded all over by r is a box with a ball of r rolled round it.
    let of = |x: f64, y: f64, z: f64, r: f64| {
        let (a, b, c) = (x - 2.0 * r, y - 2.0 * r, z - 2.0 * r);
        a * b * c + 2.0 * r * (a * b + b * c + c * a) + PI * r * r * (a + b + c) + 4.0 / 3.0 * PI * r.powi(3)
    };
    assert!((v - of(40.0, 30.0, 20.0, 5.0)).abs() < 1e-7 * v);
    check(&shell(&round, &[], 2.0, 3).unwrap(), v - of(36.0, 26.0, 16.0, 3.0), "a filleted box's shell");
    let mut plate = box_solid(&Frame::WORLD, 60.0, 40.0, 8.0, 1).unwrap();
    for (k, (x, y)) in [(12.0, 10.0), (48.0, 10.0), (12.0, 30.0), (48.0, 30.0), (30.0, 20.0)].into_iter().enumerate() {
        plate = subtract(&plate, &cylinder(&Frame { origin: v3(x, y, -1.0), ..Frame::WORLD }, 3.0, 10.0, 10 + k as u32).unwrap()).unwrap();
    }
    let v = 60.0 * 40.0 * 8.0 - 5.0 * PI * 9.0 * 8.0;
    let out = offset(&plate, 1.0).unwrap();
    check(&out, 62.0 * 42.0 * 10.0 - 5.0 * PI * 4.0 * 10.0, "a plate with holes, out");
    check(&offset(&out, -1.0).unwrap(), v, "and back");
}

#[test]
fn a_dome_with_a_pole_moves() {
    // A bowl rounded over at a point: the moved sides still have a pole, where a side of their patches is all one place.
    let base = circle(10.0);
    let dome = loft_through(&[Section::Outline(&base, at(0.0)), Section::Point(v3(0.0, 0.0, 10.0))], &LoftOptions { end: LoftEnd::Round(1.0), ..Default::default() }, 1).unwrap();
    let v = mass_properties(&dome).volume;
    assert!(v.is_finite());
    for d in [0.5, -0.5] {
        let moved = offset(&dome, d).unwrap();
        validate(&moved).unwrap();
        let props = mass_properties(&moved);
        let mesh = mesh_of(&moved);
        assert!((mesh - props.volume).abs() < 1e-3 * mesh && props.volume_error < 1e-6 * mesh, "{d}: {} against {mesh}, to {}", props.volume, props.volume_error);
        assert!((props.volume - v) * d > 0.0);
    }
}
