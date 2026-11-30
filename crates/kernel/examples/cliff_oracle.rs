//! The volume a rolling ball of radius 5 adds round the base of a boss of radius 10 standing 2 from a plate's edge, where
//! it rolls over the plate's edge, worked out with none of the kernel.
//!
//! The plate is 60 by 60 by 10 about the origin, the boss's axis at x = -18, so the plate's edge at x = -30 is 2 from
//! it and the fillet's foot, at 15 from the axis, would run 3 past it. A point outside the part is added if no ball of
//! radius r reaches it without touching the part: if it's further than r from everything outside the part grown by r.
//! Columns over the ring round the boss where the fillet can be, by radius and angle about its axis, half of it.
//!
//! Usage: cliff_oracle [columns per unit] [the plate's edge's x]. With 10, 20 and 40 it gives 348.003, 348.242 and 348.327,
//! heading for about 348.374, which the kernel's fillet adds. With the edge at -40, out of the ball's reach, it gives
//! 374.374, 374.612 and 374.697, heading for the exact torus's 374.744.
fn main() {
    let (r, boss, ax, top) = (5.0f64, 10.0f64, -18.0f64, 10.0f64);
    let per: f64 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(10.0);
    // Where the plate's edge is, -30 unless given: further off, the ball never reaches it.
    let edge: f64 = std::env::args().nth(2).and_then(|s| s.parse().ok()).unwrap_or(-30.0);
    let rho_of = |x: f64, y: f64| ((x - ax) * (x - ax) + y * y).sqrt();
    let in_part = |x: f64, y: f64, z: f64| (x >= edge && z <= top && z >= 0.0) || (rho_of(x, y) <= boss && z >= top && z <= top + 10.0);
    // The boss grown, as a radius at each height below its top: upright above the plate, a rounded rim below it.
    let boss_radius = |z: f64| -> f64 {
        if z >= top {
            boss + r
        } else if z >= top - r {
            boss + (r * r - (z - top) * (z - top)).sqrt()
        } else {
            -1.0
        }
    };
    let in_boss_grown = |x: f64, y: f64, z: f64| rho_of(x, y) < boss_radius(z);
    // The plate grown: over the plate up to top + r, past its edge within r of the edge's line, and down its side.
    let plate_height = |x: f64| -> f64 {
        if x >= edge {
            top + r
        } else if x >= edge - r {
            top + (r * r - (x - edge) * (x - edge)).sqrt()
        } else {
            -1.0
        }
    };
    let in_plate_grown = |x: f64, _y: f64, z: f64| z < plate_height(x) && z > -r;
    let to_outside = |x: f64, y: f64, z: f64| -> f64 {
        let mut best = f64::INFINITY;
        let d3 = |a: (f64, f64, f64)| ((a.0 - x).powi(2) + (a.1 - y).powi(2) + (a.2 - z).powi(2)).sqrt();
        // The boss grown: its profile in the plane through its axis and the point.
        let rho = rho_of(x, y);
        let (ux, uy) = if rho > 1e-12 { ((x - ax) / rho, y / rho) } else { (1.0, 0.0) };
        let mut profile = vec![(boss + r, z.max(top))];
        let (dx, dz) = (rho - boss, z - top);
        let d = (dx * dx + dz * dz).sqrt();
        if d > 1e-12 {
            let (px, pz) = (boss + dx * r / d, top + dz * r / d);
            if pz <= top && px >= boss {
                profile.push((px, pz));
            }
        }
        profile.push((rho.min(boss), top - r));
        for (pr, pz) in profile {
            let q = (ax + ux * pr, uy * pr, pz);
            if !in_plate_grown(q.0, q.1, q.2) {
                best = best.min(d3(q));
            }
        }
        // The plate grown: its top, its rounded edge and its side.
        let mut faces: Vec<(f64, f64, f64)> = Vec::new();
        faces.push((x.max(edge), y, top + r));
        let (ex, ez) = (x - edge, z - top);
        let e = (ex * ex + ez * ez).sqrt();
        if e > 1e-12 {
            let (qx, qz) = (edge + ex * r / e, top + ez * r / e);
            if qx <= edge && qz >= top {
                faces.push((qx, y, qz));
            }
        }
        faces.push((edge - r, y, z.min(top)));
        for q in faces {
            if !in_boss_grown(q.0, q.1, q.2) {
                best = best.min(d3(q));
            }
        }
        // Where the two meet: round the grown boss by angle, at the height of the grown plate there.
        let at = |phi: f64| -> Option<(f64, f64, f64)> {
            let (cx, cy) = (ax + (boss + r) * phi.cos(), (boss + r) * phi.sin());
            let h = plate_height(cx);
            (h >= top).then_some((cx, cy, h))
        };
        let dist_at = |phi: f64| at(phi).map_or(f64::INFINITY, d3);
        let phi0 = y.atan2(x - ax);
        let (n, span) = (48, 0.8);
        let mut k_best = (f64::INFINITY, 0.0);
        for k in 0..=n {
            let phi = phi0 - span + 2.0 * span * k as f64 / n as f64;
            let d = dist_at(phi);
            if d < k_best.0 {
                k_best = (d, phi);
            }
        }
        if k_best.0.is_finite() {
            let (mut a, mut b) = (k_best.1 - 2.0 * span / n as f64, k_best.1 + 2.0 * span / n as f64);
            for _ in 0..60 {
                let (m1, m2) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
                if dist_at(m1) < dist_at(m2) {
                    b = m2;
                } else {
                    a = m1;
                }
            }
            best = best.min(dist_at((a + b) / 2.0));
        }
        best
    };
    let added = |x: f64, y: f64, z: f64| -> bool { !in_part(x, y, z) && (in_boss_grown(x, y, z) || in_plate_grown(x, y, z)) && to_outside(x, y, z) > r };
    let n_rho = (r * per).ceil() as usize;
    let n_theta = (std::f64::consts::PI * (boss + r) * per).ceil() as usize;
    let (dr, dt) = (r / n_rho as f64, std::f64::consts::PI / n_theta as f64);
    let column = |x: f64, y: f64| -> f64 {
        // From just above the plate, where what's added thins to nothing, or from below its top past its edge.
        let lo = if x >= edge { top + 1e-9 } else { top - r };
        let hi = top + r + 1.0;
        let m = 400;
        let step = (hi - lo) / m as f64;
        let mut sum = 0.0;
        let mut prev = added(x, y, lo);
        let mut start = if prev { Some(lo) } else { None };
        for k in 1..=m {
            let z = lo + step * k as f64;
            let now = added(x, y, z);
            if now != prev {
                let (mut a, mut b) = (z - step, z);
                for _ in 0..44 {
                    let c = (a + b) / 2.0;
                    if added(x, y, c) == prev {
                        a = c;
                    } else {
                        b = c;
                    }
                }
                let at = (a + b) / 2.0;
                if now {
                    start = Some(at);
                } else if let Some(s0) = start.take() {
                    sum += at - s0;
                }
            }
            prev = now;
        }
        if let Some(s0) = start {
            sum += hi - s0;
        }
        sum
    };
    let total: f64 = std::thread::scope(|s| {
        let parts: Vec<_> = (0..3)
            .map(|t| {
                s.spawn(move || {
                    let mut sum = 0.0;
                    for i in (t..n_rho).step_by(3) {
                        let rho = boss + (i as f64 + 0.5) * dr;
                        for j in 0..n_theta {
                            let theta = (j as f64 + 0.5) * dt;
                            sum += column(ax + rho * theta.cos(), rho * theta.sin()) * rho * dr * dt;
                        }
                    }
                    sum
                })
            })
            .collect();
        parts.into_iter().map(|p| p.join().unwrap()).sum()
    });
    println!("added by the ball, with {per} columns per unit: {:.6}", 2.0 * total);
}
