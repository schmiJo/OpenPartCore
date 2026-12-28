//! Parts that are as thick as each other and lie in the same planes, with rounded edges. The lines where their rounds run into
//! those planes cross, and the rounds touch there and cross in two curves.

use coreshape::math::{v3, Frame};
use coreshape::{extrude, fillet, Body, Profile, Wire};
use coreshape_assembly::overlap::overlap;

/// A bar with round ends, from the origin along y, and its edges rounded, on top and underneath.
#[derive(Clone, Copy, Debug)]
struct Bar {
    long: f64,
    radius: f64,
    thick: f64,
    rounds: [f64; 2],
}

impl Bar {
    fn body(&self) -> Body {
        let mut body = extrude(&Profile::new(Wire::rounded_rect(2.0 * self.radius, self.long + 2.0 * self.radius, self.radius)), &Frame { origin: v3(0.0, self.long / 2.0, -self.thick / 2.0), ..Frame::WORLD }, self.thick, 1).unwrap();
        for (top, r) in [(true, self.rounds[0]), (false, self.rounds[1])] {
            if r > 0.0 {
                let z = if top { self.thick / 2.0 } else { -self.thick / 2.0 };
                let edges: Vec<usize> = (0..body.edges.len()).filter(|e| { let e = &body.edges[*e]; [e.v0, e.v1].iter().all(|v| (body.vertices[*v].z - z).abs() < 1e-9) && (e.eval_mid().z - z).abs() < 1e-9 }).collect();
                body = fillet(&body, &edges, r, 5 + top as u32).unwrap();
            }
        }
        body
    }

    /// How much narrower it is all round at a height.
    fn less(&self, z: f64) -> f64 {
        let r = self.rounds[(z < 0.0) as usize];
        let into = z.abs() - (self.thick / 2.0 - r);
        if into <= 0.0 { 0.0 } else { r - (r * r - into * into).max(0.0).sqrt() }
    }

    /// Its outline at a height, in the world.
    fn outline(&self, z: f64, place: &Frame, sides: usize) -> Vec<[f64; 2]> {
        let r = self.radius - self.less(z);
        // Polygons with as much in them as the half circles they stand for.
        let step = std::f64::consts::PI / sides as f64;
        let r = r * (step / step.sin()).sqrt();
        (0..2 * (sides + 1))
            .map(|k| {
                let far = k <= sides;
                let t = (k % (sides + 1)) as f64 * step + if far { 0.0 } else { std::f64::consts::PI };
                let p = place.point(r * t.cos(), r * t.sin() + if far { self.long } else { 0.0 }, 0.0);
                [p.x, p.y]
            })
            .collect()
    }
}

/// The area two convex outlines share, both counterclockwise.
fn shared(a: &[[f64; 2]], b: &[[f64; 2]]) -> f64 {
    let mut left = a.to_vec();
    for i in 0..b.len() {
        let (p, q) = (b[i], b[(i + 1) % b.len()]);
        let side = |c: [f64; 2]| (q[0] - p[0]) * (c[1] - p[1]) - (q[1] - p[1]) * (c[0] - p[0]);
        if left.iter().all(|c| side(*c) >= 0.0) {
            continue;
        }
        let mut next = Vec::with_capacity(left.len() + 1);
        for k in 0..left.len() {
            let (c, d) = (left[k], left[(k + 1) % left.len()]);
            let (sc, sd) = (side(c), side(d));
            if sc >= 0.0 {
                next.push(c);
            }
            if sc * sd < 0.0 {
                let t = sc / (sc - sd);
                next.push([c[0] + (d[0] - c[0]) * t, c[1] + (d[1] - c[1]) * t]);
            }
        }
        left = next;
        if left.is_empty() {
            return 0.0;
        }
    }
    (0..left.len()).map(|k| { let (c, d) = (left[k], left[(k + 1) % left.len()]); c[0] * d[1] - c[1] * d[0] }).sum::<f64>() / 2.0
}

/// The volume two bars share, by slices, with those close together where the rounds are.
fn sliced(a: &Bar, b: &Bar, place: &Frame, each: usize, sides: usize) -> f64 {
    let half = a.thick / 2.0;
    let mut stops: Vec<f64> = [half, -half, 0.0].into_iter().chain([a, b].iter().flat_map(|x| [half - x.rounds[0], x.rounds[1] - half])).collect();
    stops.sort_by(f64::total_cmp);
    let mut sum = 0.0;
    for w in stops.windows(2).filter(|w| w[1] - w[0] > 1e-12) {
        // Evenly by the angle, as a round gets steep without end where it runs into the flat.
        let (m, h) = ((w[0] + w[1]) / 2.0, (w[1] - w[0]) / 2.0);
        for k in 0..each {
            let t = std::f64::consts::PI * (k as f64 + 0.5) / each as f64;
            let z = m - h * t.cos();
            // The weights of the rule of Fejer at these places.
            let weight = 2.0 / each as f64 * (1.0 - 2.0 * (1..=each / 2).map(|j| (2.0 * j as f64 * t).cos() / (4 * j * j - 1) as f64).sum::<f64>());
            sum += weight * h * shared(&a.outline(z, &Frame::WORLD, sides), &b.outline(z, place, sides));
        }
    }
    sum
}

fn turned(x: f64, y: f64, degrees: f64) -> Frame {
    let t = degrees.to_radians();
    Frame::new(v3(x, y, 0.0), v3(0.0, 0.0, 1.0), v3(t.cos(), t.sin(), 0.0))
}

/// Says why not, if the overlap isn't told or isn't what the slices give.
fn wrong(a: (&Bar, &Body), b: (&Bar, &Body), place: &Frame) -> Option<String> {
    let got = match overlap(a.1, &b.1.transformed(place)) {
        Ok(o) => o.map_or(0.0, |o| o.volume),
        Err(e) => return Some(format!("refused: {e}")),
    };
    // More and finer slices only where a few don't do.
    let mut due = 0.0;
    for (each, sides) in [(12, 300), (100, 4000)] {
        due = sliced(a.0, b.0, place, each, sides);
        if (got - due).abs() < 1e-4 * due + 1e-4 {
            return None;
        }
    }
    Some(format!("WRONG: {got} where the slices give {due}"))
}

#[test]
fn bars_that_cross_in_the_same_planes() {
    let a = Bar { long: 60.0, radius: 10.0, thick: 8.0, rounds: [1.0, 0.0] };
    let b = Bar { long: 40.0, radius: 9.0, thick: 8.0, rounds: [1.0, 1.0] };
    let bodies = [a.body(), b.body()];
    for along in [0.0, 10.0, 30.0, 45.0, 60.0] {
        for k in 0..15 {
            let degrees = 20.0 + 24.0 * k as f64;
            if let Some(why) = wrong((&a, &bodies[0]), (&b, &bodies[1]), &turned(0.0, along, degrees)) {
                panic!("{along} along, at {degrees} degrees: {why}");
            }
        }
    }
}
