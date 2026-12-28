//! Splines that close smoothly. Where a curve is, and which way it goes there, comes from the textbook's recursive formula here
//! and not from the solver's own evaluation.

use coreshape_sketch::rng::Rng;
use coreshape_sketch::*;

type P2 = [f64; 2];

fn basis(knots: &[f64], i: usize, p: usize, t: f64) -> f64 {
    if p == 0 {
        let last = knots[knots.len() - 1];
        return f64::from(knots[i] <= t && t < knots[i + 1] || t == last && knots[i] < last && knots[i + 1] == last);
    }
    let part = |num: f64, den: f64| if den > 0.0 { num / den } else { 0.0 };
    part(t - knots[i], knots[i + p] - knots[i]) * basis(knots, i, p - 1, t) + part(knots[i + p + 1] - t, knots[i + p + 1] - knots[i + 1]) * basis(knots, i + 1, p - 1, t)
}

/// The curve's place for `order` 0, or that derivative, by the textbook's differences of control points.
fn derivative(s: &SplineShape, order: usize, t: f64) -> P2 {
    let (mut points, mut knots, mut p) = (s.points.clone(), s.knots.clone(), s.degree);
    for _ in 0..order {
        points = (0..points.len() - 1)
            .map(|i| {
                let by = p as f64 / (knots[i + p + 1] - knots[i + 1]);
                [0, 1].map(|k| (points[i + 1][k] - points[i][k]) * by)
            })
            .collect();
        knots = knots[1..knots.len() - 1].to_vec();
        p -= 1;
    }
    let mut sum = [0.0; 2];
    for (i, q) in points.iter().enumerate() {
        let b = basis(&knots, i, p, t);
        sum = [sum[0] + b * q[0], sum[1] + b * q[1]];
    }
    sum
}

fn dist(a: P2, b: P2) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

fn shape(s: &Sketch, id: EntityId) -> SplineShape {
    match s.entity(id).unwrap().geometry {
        Geometry::Spline(ref shape) => (**shape).clone(),
        _ => panic!("not a spline"),
    }
}

fn kept(s: &SplineShape) -> Vec<P2> {
    s.through_at.iter().map(|t| derivative(s, 0, *t)).collect()
}

/// It comes back to where it started, and goes on there as it set off.
fn assert_closes(s: &SplineShape, within: f64) {
    let (a, b) = s.domain();
    let size = s.points.iter().map(|q| q[0].hypot(q[1])).fold(1.0, f64::max);
    for order in 0..s.degree.min(3) {
        let (x, y) = (derivative(s, order, a), derivative(s, order, b));
        assert!(dist(x, y) < within * size * (1.0 + x[0].hypot(x[1])), "derivative {order}: {x:?} and {y:?}");
    }
}

const POINTS: [P2; 6] = [[30.0, 0.0], [18.0, 22.0], [-12.0, 25.0], [-31.0, 3.0], [-14.0, -21.0], [16.0, -19.0]];

/// Points round a ring, unevenly.
fn ring(rng: &mut Rng, m: usize) -> Vec<P2> {
    (0..m)
        .map(|k| {
            let (a, r) = ((k as f64 + rng.range(-0.3, 0.3)) * std::f64::consts::TAU / m as f64, rng.range(18.0, 30.0));
            [r * a.cos(), r * a.sin()]
        })
        .collect()
}

#[test]
fn the_curve_through_points_closes_smoothly() {
    let mut rng = Rng::new(31);
    for case in 0..300 {
        let points = ring(&mut rng, 3 + case % 12);
        let s = SplineShape::through_closed(&points).unwrap();
        assert_eq!((s.points.len(), s.through_at.len()), (points.len() + 3, points.len()));
        for (a, b) in kept(&s).iter().zip(&points) {
            assert!(dist(*a, *b) < 1e-9, "case {case}: {a:?} for {b:?}");
        }
        assert_closes(&s, 1e-10);
    }
    // Which point it starts at makes no difference to the curve.
    let mut turned = POINTS.to_vec();
    turned.rotate_left(2);
    let (a, b) = (SplineShape::through_closed(&POINTS).unwrap(), SplineShape::through_closed(&turned).unwrap());
    let from = a.through_at[2];
    for k in 0..40 {
        let t = (a.domain().1 - from) * k as f64 / 40.0;
        assert!(dist(derivative(&a, 0, from + t), derivative(&b, 0, t)) < 1e-9);
    }
}

#[test]
fn a_moved_point_leaves_the_others_and_it_stays_closed() {
    let mut s = Sketch::new();
    let c = s.spline(SplineShape::through_closed(&POINTS).unwrap());
    // The point where it closes, and one half way round.
    s.constrain(Rule::VerticalDistance { a: ORIGIN.whole(), b: c.through(0), value: 6.0.into() });
    s.constrain(Rule::HorizontalDistance { a: c.through(3), b: ORIGIN.whole(), value: 36.0.into() });
    let solved = s.solve().unwrap();
    let now = shape(&solved.sketch, c);
    assert_closes(&now, 1e-9);
    let at = kept(&now);
    assert!((at[0][1].abs() - 6.0).abs() < 1e-7 && (at[3][0].abs() - 36.0).abs() < 1e-7, "{at:?}");
    for i in [1, 2, 4, 5] {
        assert!(dist(at[i], POINTS[i]) < 1e-6, "{i}: {:?}", at[i]);
    }
    // Six points in the plane, two coordinates of them held.
    assert_eq!(solved.analysis.dof, 10);
    assert!(solved.analysis.redundant.is_empty());
    let again = solved.sketch.solve().unwrap();
    assert_eq!(shape(&again.sketch, c), now);
}

#[test]
fn random_closed_curves_stay_closed_when_solved_and_dragged() {
    let mut rng = Rng::new(32);
    for case in 0..200 {
        let points = ring(&mut rng, 4 + case % 8);
        let mut s = Sketch::new();
        let c = s.spline(SplineShape::through_closed(&points).unwrap());
        let i = case % points.len();
        let to = [points[i][0] + rng.range(-3.0, 3.0), points[i][1] + rng.range(-3.0, 3.0)];
        let (dragged, _) = s.drag(Grab::Point(c.through(i as u32)), to).unwrap();
        let now = shape(&dragged, c);
        assert_closes(&now, 1e-9);
        for (k, (a, b)) in kept(&now).iter().zip(&points).enumerate() {
            assert!(dist(*a, if k == i { to } else { *b }) < 1e-5, "case {case}, point {k}");
        }
    }
}

#[test]
fn control_points_of_any_degree_can_be_held_closed() {
    let mut rng = Rng::new(33);
    for case in 0..200 {
        let p = 2 + case % 4;
        let n = p + 3 + case % 5;
        let points = ring(&mut rng, n);
        let mut knots = vec![0.0; p + 1];
        for _ in p + 1..n {
            knots.push(knots[knots.len() - 1] + rng.range(0.5, 2.0));
        }
        knots.extend(vec![knots[knots.len() - 1] + 1.0; p + 1]);
        let mut s = Sketch::new();
        let c = s.spline(SplineShape::new(p, knots, points, vec![1.0; n]).unwrap().closing().unwrap());
        let solved = s.solve().unwrap();
        assert_closes(&shape(&solved.sketch, c), 1e-8);
        assert_eq!(solved.analysis.dof, 2 * (n - p.min(3)), "case {case}");
        assert!(solved.analysis.redundant.is_empty());
        // Fixed where it is, nothing is left free and nothing is said twice.
        let mut fixed = solved.sketch.clone();
        let at = shape(&fixed, c).points.into_iter().flatten().collect();
        fixed.constrain(Rule::Fix { what: c.whole(), at });
        let held = fixed.solve().unwrap();
        assert_eq!(held.analysis.dof, 0);
        assert!(held.analysis.redundant.is_empty(), "case {case}: {:?}", held.analysis.redundant);
    }
}

#[test]
fn it_makes_a_region_without_corners() {
    let mut s = Sketch::new();
    let closed = SplineShape::through_closed(&POINTS).unwrap();
    s.spline(closed.clone());
    let solved = s.solve().unwrap().sketch;
    let regions = solved.regions().unwrap();
    assert_eq!(regions.len(), 1);
    // Its area by the textbook's formula round a fine polygon.
    let n = 20000;
    let (a, b) = closed.domain();
    let at: Vec<P2> = (0..n).map(|k| derivative(&closed, 0, a + (b - a) * k as f64 / n as f64)).collect();
    let area = (0..n).map(|k| at[k][0] * at[(k + 1) % n][1] - at[(k + 1) % n][0] * at[k][1]).sum::<f64>().abs() / 2.0;
    assert!((regions[0].area() - area).abs() < 1e-3, "{} and {area}", regions[0].area());
}

#[test]
fn it_is_saved_and_read() {
    let mut s = Sketch::new();
    let c = s.spline(SplineShape::through_closed(&POINTS).unwrap());
    let text = s.to_json();
    let back = Sketch::from_json(&text).unwrap();
    assert_eq!(shape(&back, c), shape(&s, c));
    assert!(shape(&back, c).closed);
    assert_eq!(back.to_json(), text);
    let mut open = Sketch::new();
    open.spline(SplineShape::through(&POINTS).unwrap());
    assert!(!open.to_json().to_text().contains("closed"));
}

#[test]
fn what_cannot_be_closed_is_refused() {
    let says = |r: Result<SplineShape, String>, why: &str| {
        let said = r.unwrap_err();
        assert!(said.contains(why), "{said}");
    };
    says(SplineShape::through_closed(&POINTS[..2]), "three");
    let mut twice = POINTS.to_vec();
    twice.push(POINTS[0]);
    says(SplineShape::through_closed(&twice), "goes back to the first by itself");
    let good = SplineShape::through_closed(&POINTS).unwrap();
    let mut uneven = good.weights.clone();
    uneven[2] = 2.0;
    says(SplineShape::new(3, good.knots.clone(), good.points.clone(), uneven).unwrap().closing(), "weights");
    says(good.clone().keeping(good.through_at[..5].to_vec()), "each once");
    let few = SplineShape::through(&POINTS[..5]).unwrap();
    says(few.closing(), "at least 6");
    // Fixed at places that don't close.
    let mut s = Sketch::new();
    let c = s.spline(good.clone());
    let mut at: Vec<f64> = good.points.iter().flatten().copied().collect();
    at[17] += 1.0;
    s.constrain(Rule::Fix { what: c.whole(), at });
    assert!(s.solve().unwrap_err().to_string().contains("don't close"));
}
