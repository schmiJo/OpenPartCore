//! The volume a rolling ball of radius 5 adds in the crotch of a tee, the run of radius 25 and the branch of radius 25 or
//! another, worked out with none of the kernel, to check the fitted fillet there, which OpenCASCADE refuses.
//!
//! A point outside the tee is added if no ball of radius r reaches it without touching the tee: if it's further than r
//! from everything outside the tee grown by r. Grown by r, the run is a cylinder of radius R + r about the x axis, and the
//! branch one of its own radius plus r about the z axis above z = 0, rounded below z = 0 down to z = -r as its bottom rim
//! is grown. Columns up from the run's surface, over a ring round the branch, by radius and angle, a quarter of it.
//!
//! Usage: tee_oracle [columns per unit] [branch radius]. With 10, 20 and 40 it gives 289.826, 290.277 and 290.439 for a
//! branch of 18, heading for about 290.53, where the kernel has 290.529, and 333.050, 333.700 and 333.940 for one of 25,
//! heading for about 334.08, where the kernel has 334.077.
fn main() {
    let (big, r) = (25.0f64, 5.0f64);
    let grown = big + r;
    let per: f64 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(25.0);
    // The branch's radius, the run's being `big`.
    let bb: f64 = std::env::args().nth(2).and_then(|s| s.parse().ok()).unwrap_or(big);
    let bgrown = bb + r;
    let in_tee = |x: f64, y: f64, z: f64| (y * y + z * z).sqrt() <= big || ((x * x + y * y).sqrt() <= bb && z >= 0.0);
    // The branch grown, as a radius at each height.
    let branch_radius = |z: f64| -> f64 {
        if z >= 0.0 {
            bgrown
        } else if z >= -r {
            bb + (r * r - z * z).sqrt()
        } else {
            -1.0
        }
    };
    let in_run = |x: f64, y: f64, z: f64| -> bool {
        let _ = x;
        (y * y + z * z).sqrt() < grown
    };
    let in_branch = |x: f64, y: f64, z: f64| -> bool { (x * x + y * y).sqrt() < branch_radius(z) };
    // How far a point inside the grown tee is from its outside.
    let to_outside = |x: f64, y: f64, z: f64| -> f64 {
        let mut best = f64::INFINITY;
        // On the run's surface, straight out from its axis, if that's not inside the branch.
        let ra = (y * y + z * z).sqrt();
        if ra > 1e-12 {
            let (qy, qz) = (y * grown / ra, z * grown / ra);
            if !in_branch(x, qy, qz) {
                best = best.min((grown - ra).abs());
            }
        }
        // On the branch's surface: its profile in the plane through the z axis and the point.
        let rb = (x * x + y * y).sqrt();
        let (ux, uy) = if rb > 1e-12 { (x / rb, y / rb) } else { (1.0, 0.0) };
        let mut profile: Vec<(f64, f64)> = Vec::new();
        // The upright side, from z = 0 up.
        profile.push((bgrown, z.max(0.0)));
        // The rounded rim below, about (bb, 0) of radius r, below z = 0.
        let (dx, dz) = (rb - bb, z);
        let d = (dx * dx + dz * dz).sqrt();
        if d > 1e-12 {
            let (px, pz) = (bb + dx * r / d, dz * r / d);
            if pz <= 0.0 && px >= bb {
                profile.push((px, pz));
            }
        }
        profile.push((bb, -r));
        // The flat bottom at z = -r.
        profile.push((rb.min(bb), -r));
        for (pr, pz) in profile {
            let (qx, qy, qz) = (ux * pr, uy * pr, pz);
            let dist = ((qx - x).powi(2) + (qy - y).powi(2) + (qz - z).powi(2)).sqrt();
            if !in_run(qx, qy, qz) && dist < best {
                best = dist;
            }
        }
        // Where the two grown surfaces meet: round the run's surface by its angle, at the x where the branch's is.
        let on_curve = |phi: f64, sign: f64| -> Option<(f64, f64, f64)> {
            let (cy, cz) = (grown * phi.cos(), grown * phi.sin());
            let br = branch_radius(cz);
            let xx = br * br - cy * cy;
            (br > 0.0 && xx >= 0.0).then(|| (sign * xx.sqrt(), cy, cz))
        };
        let dist_at = |phi: f64, sign: f64| on_curve(phi, sign).map_or(f64::INFINITY, |(a, b, c)| ((a - x).powi(2) + (b - y).powi(2) + (c - z).powi(2)).sqrt());
        // Only near the point's own angle round the run can the curve be within reach.
        let phi0 = z.atan2(y);
        for sign in [-1.0, 1.0] {
            let n = 48;
            let span = 0.8;
            let mut k_best = (f64::INFINITY, 0.0);
            for k in 0..=n {
                let phi = phi0 - span + 2.0 * span * k as f64 / n as f64;
                let d = dist_at(phi, sign);
                if d < k_best.0 {
                    k_best = (d, phi);
                }
            }
            if k_best.0.is_finite() {
                let (mut a, mut b) = (k_best.1 - 2.0 * span / n as f64, k_best.1 + 2.0 * span / n as f64);
                for _ in 0..60 {
                    let (m1, m2) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
                    if dist_at(m1, sign) < dist_at(m2, sign) {
                        b = m2;
                    } else {
                        a = m1;
                    }
                }
                best = best.min(dist_at((a + b) / 2.0, sign));
            }
        }
        best
    };
    let added = |x: f64, y: f64, z: f64| -> bool { !in_tee(x, y, z) && (in_run(x, y, z) || in_branch(x, y, z)) && to_outside(x, y, z) > r };
    // A quarter, x and y both positive, by symmetry; columns over the ring round the branch where the crotch can be, by
    // radius and angle about the branch's axis, so the ring's edges are the grid's.
    let n_rho = (r * per).ceil() as usize;
    let n_theta = (std::f64::consts::FRAC_PI_2 * bgrown * per).ceil() as usize;
    let (dr, dt) = (r / n_rho as f64, std::f64::consts::FRAC_PI_2 / n_theta as f64);
    let column = |x: f64, y: f64| -> f64 {
        let floor = if y < big { (big * big - y * y).sqrt() + 1e-9 } else { -r - 1.0 };
        let (lo, hi) = (floor, grown + 1.0);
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
                        let rho = bb + (i as f64 + 0.5) * dr;
                        for j in 0..n_theta {
                            let theta = (j as f64 + 0.5) * dt;
                            sum += column(rho * theta.cos(), rho * theta.sin()) * rho * dr * dt;
                        }
                    }
                    sum
                })
            })
            .collect();
        parts.into_iter().map(|p| p.join().unwrap()).sum()
    });
    println!("added by the ball, with {per} columns per unit: {:.6}", 4.0 * total);
}
