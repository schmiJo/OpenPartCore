//! Gears, against the definition of an involute, against a rack that cuts them by brute force, and against each other in mesh.

use coreshape::boolean::{intersect, subtract};
use coreshape::gear::*;
use coreshape::profile::SegGeom;
use coreshape::surface::Surface;
use coreshape::*;
use std::f64::consts::{PI, TAU};

fn plain(module: f64, teeth: u32) -> GearShape {
    GearShape {
        module,
        teeth,
        width: 5.0,
        pressure_angle: 20f64.to_radians(),
        profile_shift: 0.0,
        backlash: 0.0,
        helix_angle: 0.0,
        addendum: None,
        dedendum: 1.25,
        root_fillet: None,
        body: GearBody::Outside { bore: None },
        phase: 0.0,
        turned_over: false,
    }
}

fn ring(module: f64, teeth: u32) -> GearShape {
    GearShape { body: GearBody::RingRim(2.0), ..plain(module, teeth) }
}

/// The area of a gear's section by cutting it with a rack: at each radius, how far round from a gap's middle some position of
/// the rack's tooth reaches. Nothing here is shared with the gear's own code.
fn cut_by_a_rack(g: &GearShape, s: &GearSizes) -> f64 {
    let (m, z, a) = (g.module, g.teeth as f64, g.pressure_angle);
    let (rp, r) = (m * z / 2.0, s.root_fillet);
    let depth = (g.dedendum - g.profile_shift) * m;
    let rack = (PI * m - (PI * m / 2.0 + 2.0 * g.profile_shift * m * a.tan() - g.backlash)) / 2.0;
    // Half the rack tooth's width at a depth inside the pitch circle.
    let (deep, beside) = (depth - r, rack - (depth - r) * a.tan() - r / a.cos());
    let wide = |y: f64| -> f64 {
        if y > depth {
            f64::NEG_INFINITY
        } else if y > deep + r * a.sin() {
            beside + (r * r - (y - deep) * (y - deep)).max(0.0).sqrt()
        } else {
            rack - y * a.tan()
        }
    };
    let (lo, hi) = (rp - depth, s.tip_diameter / 2.0);
    let reach = |radius: f64| -> f64 {
        // The point at an angle from the gap's middle, once the gear's turned by `by` and the rack's gone along `rp * by`.
        let inside = |angle: f64| {
            let gap = |by: f64| {
                let t = angle + by;
                wide(rp - radius * t.cos()) - (radius * t.sin() - rp * by).abs()
            };
            // The most anywhere in the roll, coarsely and then closely.
            let span = 3f64.min(12.0 / z.sqrt());
            let n = 800;
            let best = (0..=n).map(|i| -span + 2.0 * span * i as f64 / n as f64).max_by(|x, y| gap(*x).total_cmp(&gap(*y))).unwrap();
            let (mut c, mut w) = (best, 2.0 * span / n as f64);
            for _ in 0..40 {
                c = [c - w, c - w / 2.0, c, c + w / 2.0, c + w].into_iter().max_by(|x, y| gap(*x).total_cmp(&gap(*y))).unwrap();
                w *= 0.6;
            }
            gap(c) > 0.0
        };
        // From the tooth's middle in, the first place that's cut.
        let (mut kept, mut gone) = (PI / z, 0.0);
        for _ in 0..40 {
            let mid = 0.5 * (kept + gone);
            if inside(mid) { gone = mid } else { kept = mid }
        }
        gone
    };
    // Simpson's rule in the angle's square root near the floor, where the width goes up steeply.
    let n = 600;
    let f = |u: f64| {
        let radius = lo + (hi - lo) * u * u;
        2.0 * (PI - z * reach(radius)) * radius * (hi - lo) * 2.0 * u
    };
    let h = 1.0 / n as f64;
    let sum: f64 = (0..=n).map(|i| f(i as f64 * h) * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 }).sum();
    PI * lo * lo + sum * h / 3.0
}

#[test]
fn a_gear_is_what_a_rack_cuts_undercut_and_shifted_ones_too() {
    for (z, x, b, fillet) in [(3, 0.0, 0.0, None), (4, 0.2, 0.0, None), (24, 0.0, 0.0, None), (12, 0.0, 0.0, None), (6, 0.0, 0.05, None), (10, 0.5, 0.0, Some(0.2)), (20, 0.0, 0.1, Some(0.0)), (30, -0.4, 0.0, None), (15, 1.4, 0.0, None)] {
        let g = GearShape { profile_shift: x, backlash: b, root_fillet: fillet, addendum: (x > 1.0).then_some(0.7), ..plain(2.0, z) };
        let (body, s) = gear(&g, &Frame::WORLD, 1).unwrap_or_else(|e| panic!("{z} {x}: {e}"));
        validate(&body).unwrap();
        let (is, cut) = (mass_properties(&body).volume, 5.0 * cut_by_a_rack(&g, &s));
        assert!((is - cut).abs() < 1e-4 * cut, "{z} teeth, shift {x}: {is} against {cut}");
        // Where the straight part of the rack's flank ends further in than where the contact line touches the base circle.
        let least = 1.25 - z as f64 / 2.0 * g.pressure_angle.sin().powi(2) - s.root_fillet / 2.0 * (1.0 - g.pressure_angle.sin());
        assert_eq!(s.undercut.is_some(), x < least, "{z} {x}: {s:?}");
    }
}

/// How far a point is from the involutes of a gear's flanks: by the string's definition, the tangent to the base circle from
/// it is as long as the arc it's unrolled from.
#[test]
fn flanks_are_involutes_within_what_is_stated() {
    let mut worst = 0.0f64;
    for (g, z) in [(plain(1.0, 24), 24.0), (plain(3.0, 9), 9.0), (plain(0.5, 200), 200.0), (ring(2.0, 40), 40.0), (GearShape { profile_shift: 0.6, ..plain(10.0, 30) }, 30.0)] {
        let (profile, s) = gear_profile(&g).unwrap();
        let (rb, rp, a) = (s.base_diameter / 2.0, s.pitch_diameter / 2.0, g.pressure_angle);
        let wide = PI * g.module / 2.0 + 2.0 * g.profile_shift * g.module * a.tan();
        let base = wide / (2.0 * rp) + a.tan() - a;
        let wire = if matches!(g.body, GearBody::RingRim(_)) { &profile.holes[0] } else { &profile.outer };
        let mut seen = 0;
        for seg in &wire.segs {
            let Some(GearFace::Left(_) | GearFace::Right(_)) = GearFace::from_code(seg.id) else { continue };
            let SegGeom::Spline(c) = &seg.geom else { panic!("a flank is a spline") };
            seen += 1;
            let (t0, t1) = c.domain();
            for i in 0..=200 {
                let p = c.eval(t0 + (t1 - t0) * i as f64 / 200.0);
                let r = p.x.hypot(p.y);
                let string = (r * r - rb * rb).max(0.0).sqrt();
                // Round to the nearest tooth's middle, and from its flank's start on the base circle.
                let step = TAU / z;
                let from = p.y.atan2(p.x);
                let from = (from - (from / step).round() * step).abs();
                let arc = (base - from) * rb + string.atan2(rb) * rb;
                worst = worst.max((string - arc).abs());
            }
        }
        assert_eq!(seen, 2 * g.teeth as usize);
    }
    assert!(worst <= FLANK_FIT, "{worst:e}");
}

fn volume(b: &Body) -> f64 {
    if b.faces.is_empty() { 0.0 } else { mass_properties(b).volume }
}

/// How near a gear's left flanks come to another's flanks, and its right ones, both sections in one plane with the other's
/// axis at a place.
fn nearest(a: &GearShape, b: &GearShape, at: Vec2) -> [f64; 2] {
    let (pa, _) = gear_profile(a).unwrap();
    let (pb, _) = gear_profile(b).unwrap();
    let flanks = |p: &coreshape::profile::Profile| {
        let wire = if p.outer.segs.len() > 4 { &p.outer } else { &p.holes[0] };
        let side = |id| match GearFace::from_code(id) {
            Some(GearFace::Left(_)) => Some(0),
            Some(GearFace::Right(_)) => Some(1),
            _ => None,
        };
        wire.segs.iter().filter_map(|s| Some((side(s.id)?, s.clone()))).collect::<Vec<_>>()
    };
    let others = flanks(&pb);
    let mut least = [f64::INFINITY; 2];
    for (which, s) in flanks(&pa) {
        for (_, t) in &others {
            let SegGeom::Spline(c) = &t.geom else { panic!("a flank is a spline") };
            if (t.at(0.5) + at).dist(s.at(0.5)) > 4.0 * a.module {
                continue;
            }
            let (t0, t1) = c.domain();
            let far = |u: f64| {
                let p = s.at(u) - at;
                c.closest(v3(p.x, p.y, 0.0), t0, t1).1
            };
            let best = (0..=20).map(|i| i as f64 / 20.0).min_by(|x, y| far(*x).total_cmp(&far(*y))).unwrap();
            let (mut lo, mut hi) = ((best - 0.05).max(0.0), (best + 0.05).min(1.0));
            for _ in 0..30 {
                let (x, y) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                if far(x) < far(y) { hi = y } else { lo = x }
            }
            least[which] = least[which].min(far(0.5 * (lo + hi)));
        }
    }
    least
}

/// The phase rules, in radians, as the docs give them in degrees.
fn outside_phase(d: f64, p1: f64, z1: u32, z2: u32) -> f64 {
    d + PI + ((d - p1) * z1 as f64 - PI) / z2 as f64
}

fn planet_phase(d: f64, pr: f64, zr: u32, zp: u32) -> f64 {
    d - (d - pr) * zr as f64 / zp as f64
}

#[test]
fn a_pair_in_mesh_never_overlaps_and_its_gap_is_the_backlash() {
    let b = 0.04;
    for (z1, z2, d) in [(17, 32, 0.6), (8, 25, -1.9), (24, 24, 3.0)] {
        for k in 0..4 {
            let p1 = 0.2 + TAU / z1 as f64 * k as f64 / 4.0;
            let g1 = GearShape { backlash: b, phase: p1, ..plain(1.0, z1) };
            let g2 = GearShape { backlash: b, phase: outside_phase(d, p1, z1, z2), ..plain(1.0, z2) };
            let at = v2(d.cos(), d.sin()) * ((z1 + z2) as f64 / 2.0);
            let (one, _) = gear(&g1, &Frame::WORLD, 1).unwrap();
            let (two, _) = gear(&g2, &Frame { origin: v3(at.x, at.y, 0.0), ..Frame::WORLD }, 2).unwrap();
            assert_eq!(volume(&intersect(&one, &two).unwrap()), 0.0, "{z1} {z2} {k}");
            // Each side's gap, square to the flanks, is half of what both teeth are thinner by.
            for gap in nearest(&g1, &g2, at) {
                let want = b * 20f64.to_radians().cos();
                // So few teeth are undercut so far that at times no flank meets another, and the gap is only wider.
                assert!((gap - want).abs() < 1e-6 || (z1 == 8 && gap > want), "{z1} {z2} at {k}: {gap} against {want}");
            }
        }
    }
}

#[test]
fn a_ring_and_its_planet_mesh_without_overlap() {
    for (zr, zp, x) in [(48, 18, 0.0), (48, 12, 0.0), (30, 14, 0.0), (48, 18, 0.3)] {
        for (k, d) in [(0, 0.0), (1, 1.1), (2, -2.0)] {
            let pr = 0.1 + TAU / zr as f64 * k as f64 / 3.0;
            let r = GearShape { backlash: 0.02, profile_shift: x, phase: pr, ..ring(1.0, zr) };
            let p = GearShape { backlash: 0.02, profile_shift: x, phase: planet_phase(d, pr, zr, zp), ..plain(1.0, zp) };
            let at = v2(d.cos(), d.sin()) * ((zr - zp) as f64 / 2.0);
            let (outer, _) = gear(&r, &Frame::WORLD, 1).unwrap();
            let (planet, _) = gear(&p, &Frame { origin: v3(at.x, at.y, 0.0), ..Frame::WORLD }, 2).unwrap();
            assert_eq!(volume(&intersect(&outer, &planet).unwrap()), 0.0, "{zr} {zp} {k}");
            // From the ring, whose flanks go no further than the planet's foot.
            for gap in nearest(&r, &p, at) {
                let want = 0.02 * 20f64.to_radians().cos();
                assert!((gap - want).abs() < 1e-6, "{zr} {zp} at {k}: {gap} against {want}");
            }
        }
    }
}

#[test]
fn a_ring_is_its_blank_less_its_gaps() {
    // Its gaps, by the angle an involute gap has at each radius and an arc's at its floor, by Simpson's rule.
    for (z, x) in [(48, 0.0), (24, 0.0), (36, 0.5)] {
        let g = GearShape { profile_shift: x, backlash: 0.05, ..ring(2.0, z) };
        let (body, s) = gear(&g, &Frame::WORLD, 1).unwrap();
        validate(&body).unwrap();
        let (rp, rb, a) = (s.pitch_diameter / 2.0, s.base_diameter / 2.0, g.pressure_angle);
        let inv = |t: f64| t.tan() - t;
        let half = |r: f64| (PI * 2.0 / 2.0 + 2.0 * x * 2.0 * a.tan() + 0.05) / (2.0 * rp) + inv(a) - inv((rb / r).acos());
        let (tip, root, f) = (s.tip_diameter / 2.0, s.root_diameter / 2.0, s.root_fillet);
        let (c, middle) = (root - f, half(root - f) - f / rb);
        let touch = rb.hypot((c * c - rb * rb).sqrt() + f);
        let wide = |r: f64| if r < touch { half(r) } else { middle + (((r * r + c * c - f * f) / (2.0 * r * c)).min(1.0)).acos() };
        let simpson = |lo: f64, hi: f64, back: bool| {
            let n = 2000;
            // Square root spacing toward the floor.
            let at = |u: f64| if back { (hi - (hi - lo) * (1.0 - u) * (1.0 - u), 2.0 * (hi - lo) * (1.0 - u)) } else { (lo + (hi - lo) * u, hi - lo) };
            (0..=n).map(|i| { let (r, d) = at(i as f64 / n as f64); 2.0 * wide(r) * r * d * if i == 0 || i == n { 1.0 } else if i % 2 == 1 { 4.0 } else { 2.0 } }).sum::<f64>() / (3.0 * n as f64)
        };
        let gaps = z as f64 * (simpson(tip, touch, false) + simpson(touch, root, true));
        let want = 5.0 * (PI * ((root + 2.0).powi(2) - tip * tip) - gaps);
        let is = mass_properties(&body).volume;
        assert!((is - want).abs() < 1e-7 * want, "{z} {x}: {is} against {want}");
    }
}

#[test]
fn a_helical_gears_volume_is_its_sections_times_its_width_and_its_round_faces_are_cylinders() {
    for g in [
        GearShape { helix_angle: 0.35, body: GearBody::Outside { bore: Some(6.0) }, ..plain(1.0, 20) },
        GearShape { helix_angle: -0.7, width: 60.0, ..plain(1.0, 9) },
        GearShape { helix_angle: 0.2, ..ring(1.0, 40) },
        GearShape { helix_angle: 0.002, ..plain(1.0, 20) },
    ] {
        let (body, s) = gear(&g, &Frame::WORLD, 1).unwrap();
        validate(&body).unwrap();
        let area = gear_profile(&g).unwrap().0.area();
        let v = mass_properties(&body).volume;
        assert!((v - area * g.width).abs() < 1e-7 * v, "{v} against {}", area * g.width);
        assert!((s.pitch_diameter - g.teeth as f64 / g.helix_angle.cos()).abs() < 1e-12);
        for f in &body.faces {
            if let Some(GearFace::Bore | GearFace::Rim | GearFace::Tip(_) | GearFace::Root(_)) = f.tag.slot.checked_sub(2).and_then(GearFace::from_code) {
                assert!(matches!(f.surface, Surface::Cylinder { .. }));
            }
        }
        // Each end's section is the start's, turned by the width over the lead, the way a right-handed screw goes.
        let turn = g.width * g.helix_angle.tan() / (s.pitch_diameter / 2.0);
        let (top, _) = gear(&GearShape { phase: turn, helix_angle: g.helix_angle, ..g }, &Frame { origin: v3(0.0, 0.0, g.width), ..Frame::WORLD }, 2).unwrap();
        for p in body.vertices.iter().filter(|p| (p.z - g.width).abs() < 1e-9) {
            assert!(top.vertices.iter().any(|q| q.dist(*p) < 1e-9));
        }
    }
}

#[test]
fn helical_pairs_mesh_with_opposite_hands_and_rings_with_the_same() {
    let b = 0.03;
    let lean = 20f64.to_radians();
    let (z1, z2, d) = (14, 21, 0.4);
    for k in 0..3 {
        let p1 = TAU / z1 as f64 * k as f64 / 3.0;
        let g1 = GearShape { backlash: b, helix_angle: lean, phase: p1, ..plain(1.0, z1) };
        let g2 = GearShape { backlash: b, helix_angle: -lean, phase: outside_phase(d, p1, z1, z2), ..plain(1.0, z2) };
        let far = (z1 + z2) as f64 / 2.0 / lean.cos();
        let (one, _) = gear(&g1, &Frame::WORLD, 1).unwrap();
        let (two, _) = gear(&g2, &Frame { origin: v3(far * d.cos(), far * d.sin(), 0.0), ..Frame::WORLD }, 2).unwrap();
        assert_eq!(volume(&intersect(&one, &two).unwrap()), 0.0, "{k}");
        // With the same hand they'd run into each other, so the check above can tell.
        if k == 0 {
            let (wrong, _) = gear(&GearShape { helix_angle: lean, ..g2 }, &Frame { origin: v3(far * d.cos(), far * d.sin(), 0.0), ..Frame::WORLD }, 2).unwrap();
            assert!(volume(&intersect(&one, &wrong).unwrap()) > 0.01);
        }
        let (zr, zp) = (40, 16);
        let r = GearShape { backlash: b, helix_angle: lean, phase: p1, ..ring(1.0, zr) };
        let p = GearShape { backlash: b, helix_angle: lean, phase: planet_phase(d, p1, zr, zp), ..plain(1.0, zp) };
        let far = (zr - zp) as f64 / 2.0 / lean.cos();
        let (outer, _) = gear(&r, &Frame::WORLD, 1).unwrap();
        let (planet, _) = gear(&p, &Frame { origin: v3(far * d.cos(), far * d.sin(), 0.0), ..Frame::WORLD }, 2).unwrap();
        assert_eq!(volume(&intersect(&outer, &planet).unwrap()), 0.0, "ring, {k}");
    }
}

#[test]
fn a_gear_can_be_cut_and_the_whole_adds_up() {
    let (g, _) = gear(&plain(1.0, 20), &Frame::WORLD, 1).unwrap();
    let slot = box_solid(&Frame::translation(v3(-2.0, -20.0, -1.0)), 4.0, 40.0, 3.0, 2).unwrap();
    let (rest, taken) = (subtract(&g, &slot).unwrap(), intersect(&g, &slot).unwrap());
    let sum = volume(&rest) + volume(&taken);
    assert!((sum - volume(&g)).abs() < 1e-7 * sum);
}

#[test]
fn what_cant_be_made_is_refused_with_what_to_change() {
    let no = |g: GearShape, why: &str| {
        let said = gear(&g, &Frame::WORLD, 1).unwrap_err().to_string();
        assert!(said.contains(why), "{said}");
    };
    let g = plain(1.0, 20);
    no(GearShape { teeth: 2, ..g }, "from 3 to 500");
    no(GearShape { module: 0.0, ..g }, "module has to be");
    no(GearShape { width: -1.0, ..g }, "width");
    no(GearShape { backlash: 2.0, ..g }, "\"backlash\" has to be under 1.571");
    no(GearShape { root_fillet: Some(0.6), ..g }, "it can be at most 0.4");
    no(GearShape { dedendum: 2.4, ..g }, "\"dedendum\" can be at most");
    no(GearShape { addendum: Some(3.0), ..g }, "\"addendum\" can be at most");
    no(GearShape { body: GearBody::Outside { bore: Some(18.0) }, ..g }, "smaller than its root circle, 17.5 across");
    no(GearShape { body: GearBody::RingDiameter(20.0), ..g }, "\"outer_diameter\" has to be above that");
    no(GearShape { addendum: Some(1.0), ..ring(1.0, 24) }, "\"addendum\" can be at most 0.723");
    no(GearShape { pressure_angle: 10f64.to_radians(), dedendum: 1.8, ..plain(1.0, 5) }, "\"profile_shift\" of at least");
    // And taking the advice makes one.
    for (g, better) in [
        (GearShape { dedendum: 2.4, ..g }, GearShape { dedendum: 2.0, ..g }),
        (GearShape { addendum: Some(1.0), ..ring(1.0, 24) }, GearShape { addendum: Some(0.723), ..ring(1.0, 24) }),
        (GearShape { root_fillet: Some(0.6), ..g }, GearShape { root_fillet: Some(0.4), ..g }),
    ] {
        assert!(gear(&g, &Frame::WORLD, 1).is_err());
        gear(&better, &Frame::WORLD, 1).unwrap();
    }
}

#[test]
fn every_usual_gear_is_made() {
    for z in (3..60).chain([100, 137]) {
        for a in [14.5f64, 20.0, 25.0] {
            let g = GearShape { pressure_angle: a.to_radians(), ..plain(1.0, z) };
            match gear(&g, &Frame::WORLD, 1) {
                Ok((b, _)) => { validate(&b).unwrap(); }
                Err(e) => assert!(z < 8 && e.to_string().contains("profile_shift"), "{z} at {a}: {e}"),
            }
            // Where its flanks start on its base circle, and just either side of there.
            let least = 1.25 - z as f64 / 2.0 * a.to_radians().sin().powi(2) - 0.3 * (1.0 - a.to_radians().sin());
            for by in [-1e-3, -1e-5, 0.0, 1e-9, 1e-7, 1e-4] {
                if z % 7 == 3 && least.abs() < 0.9 {
                    let g = GearShape { profile_shift: least + by, root_fillet: Some(0.3), addendum: Some(0.4), ..g };
                    gear(&g, &Frame::WORLD, 1).unwrap_or_else(|e| panic!("{z} at {a}, shifted {least} and {by}: {e}"));
                }
            }
            if z >= 12 {
                gear(&GearShape { pressure_angle: a.to_radians(), ..ring(1.0, z) }, &Frame::WORLD, 1).unwrap_or_else(|e| panic!("a ring of {z} at {a}: {e}"));
            }
        }
    }
}

#[test]
fn a_shifted_pair_meshes_at_its_working_distance_with_its_backlashes_for_play() {
    let b = 0.03;
    // Shifts that cancel, equal ones, unequal ones, and a ring's.
    for (z1, x1, z2, x2, is_ring) in [(12, 0.4, 30, -0.4, false), (15, 0.3, 15, 0.3, false), (13, 0.5, 29, 0.1, false), (18, 0.2, 48, 0.5, true)] {
        let base = GearShape { backlash: b, addendum: Some(0.8), ..plain(1.0, z1) };
        let g1 = GearShape { profile_shift: x1, ..base };
        let g2 = GearShape { teeth: z2, profile_shift: x2, body: if is_ring { GearBody::RingRim(2.0) } else { base.body }, ..base };
        let (far, angle) = meshing(&g1, &g2).unwrap();
        assert_eq!(meshing(&g2, &g1).unwrap(), (far, angle));
        let sign = if is_ring { -1.0 } else { 1.0 };
        let (sum, shifts) = (z2 as f64 + sign * z1 as f64, x2 + sign * x1);
        assert_eq!(far == sum / 2.0, shifts == 0.0);
        // The textbook's condition: the working angle's involute function is the pressure angle's and the shifts' share.
        let a = 20f64.to_radians();
        let inv = |t: f64| t.tan() - t;
        assert!((inv(angle) - inv(a) - 2.0 * shifts / sum * a.tan()).abs() < 1e-12);
        assert!((far * angle.cos() - sum / 2.0 * a.cos()).abs() < 1e-12);
        // Measured on the sections, with the phase rules as they are: the same on both sides, and each what the backlashes'
        // mean leaves square to a flank, so that all the play is the sum of both.
        for (k, d) in [(0, 0.7), (1, -1.3)] {
            let p1 = 0.1 + TAU / z1 as f64 * k as f64 / 3.0;
            let (first, second) = if is_ring {
                (GearShape { phase: p1, ..g2 }, GearShape { phase: planet_phase(d, p1, z2, z1), ..g1 })
            } else {
                (GearShape { phase: p1, ..g1 }, GearShape { phase: outside_phase(d, p1, z1, z2), ..g2 })
            };
            for gap in nearest(&first, &second, v2(d.cos(), d.sin()) * far) {
                assert!((gap - b * a.cos()).abs() < 1e-6, "{z1} {z2}: {gap}");
            }
        }
    }
    let no = |a: GearShape, b: GearShape, why: &str| assert!(meshing(&a, &b).unwrap_err().to_string().contains(why));
    let g = plain(1.0, 20);
    no(g, plain(2.0, 20), "modules are 1 and 2");
    no(g, GearShape { pressure_angle: 0.4, ..g }, "pressure angles");
    no(ring(1.0, 40), ring(1.0, 50), "both have their teeth inside");
    no(GearShape { helix_angle: 0.3, ..g }, GearShape { helix_angle: 0.3, ..g }, "opposite hands");
    no(GearShape { helix_angle: 0.3, ..g }, GearShape { helix_angle: -0.3, ..ring(1.0, 50) }, "the same");
    no(GearShape { helix_angle: 0.3, ..g }, g, "helix angles");
    no(ring(1.0, 20), g, "too many to go inside");
    no(GearShape { profile_shift: -0.6, ..plain(1.0, 14) }, GearShape { profile_shift: -0.6, ..plain(1.0, 14) }, "closer than involute");
}
