//! Splines that stay on the points they were drawn through. Where a point of a curve is comes from the textbook's recursive
//! formula here, and not from the solver's own evaluation.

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

fn place(s: &SplineShape, t: f64) -> P2 {
    let mut sum = [0.0; 3];
    for (i, (q, w)) in s.points.iter().zip(&s.weights).enumerate() {
        let b = basis(&s.knots, i, s.degree, t) * w;
        sum = [sum[0] + b * q[0], sum[1] + b * q[1], sum[2] + b];
    }
    [sum[0] / sum[2], sum[1] / sum[2]]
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

/// Where the curve is at each of its kept parameters.
fn kept(s: &Sketch, id: EntityId) -> Vec<P2> {
    let shape = shape(s, id);
    shape.through_at.iter().map(|t| place(&shape, *t)).collect()
}

const POINTS: [P2; 6] = [[0.0, 0.0], [12.0, 9.0], [25.0, 4.0], [38.0, 11.0], [50.0, 6.0], [61.0, 15.0]];

/// The curve through some points by chord length, kept on them.
fn through(points: &[P2]) -> SplineShape {
    let mut at = vec![0.0];
    points.windows(2).for_each(|w| at.push(at[at.len() - 1] + dist(w[0], w[1])));
    let shape = SplineShape::through(points).unwrap();
    // The last knot is that same sum.
    shape.keeping(at).unwrap()
}

fn assert_near(now: &[P2], then: &[P2], but: &[usize], within: f64) {
    for (i, (a, b)) in now.iter().zip(then).enumerate().filter(|(i, _)| !but.contains(i)) {
        assert!(dist(*a, *b) < within, "point {i} went from {b:?} to {a:?}");
    }
}

#[test]
fn a_point_that_is_dimensioned_moves_and_the_others_stay() {
    let mut s = Sketch::new();
    let c = s.spline(through(&POINTS));
    assert_near(&kept(&s, c), &POINTS, &[], 1e-9);
    s.constrain(Rule::VerticalDistance { a: ORIGIN.whole(), b: c.through(2), value: 10.0.into() });
    let solved = s.solve().unwrap();
    let now = kept(&solved.sketch, c);
    assert!((now[2][1] - 10.0).abs() < 1e-8 && (now[2][0] - 25.0).abs() < 1e-6, "{:?}", now[2]);
    assert_near(&now, &POINTS, &[2], 1e-6);
    // Six points in the plane, one coordinate of them held.
    assert_eq!(solved.analysis.dof, 11);
    assert!(solved.analysis.free.iter().all(|r| matches!(r.part, Part::Through(_))), "{:?}", solved.analysis.free);
    // Solved, it stays to the last bit.
    let again = solved.sketch.solve().unwrap();
    assert_eq!(shape(&again.sketch, c), shape(&solved.sketch, c));
}

#[test]
fn a_drag_takes_the_point_along_and_leaves_the_others() {
    let mut s = Sketch::new();
    let c = s.spline(through(&POINTS));
    for (i, to) in [(0, [-5.0, 3.0]), (3, [36.0, 20.0]), (5, [70.0, 0.0])] {
        let (moved, report) = s.drag(Grab::Point(c.through(i as u32)), to).unwrap();
        assert!(report.reached, "{report:?}");
        let now = kept(&moved, c);
        assert!(dist(now[i], to) < 1e-6);
        assert_near(&now, &POINTS, &[i], 1e-5);
    }
    // By its edge the whole thing goes, and keeps its form.
    let (moved, _) = s.drag(Grab::Edge { entity: c, at: [25.0, 4.0] }, [30.0, 10.0]).unwrap();
    let shifted = POINTS.map(|p| [p[0] + 5.0, p[1] + 6.0]);
    assert_near(&kept(&moved, c), &shifted, &[], 1e-5);
}

#[test]
fn ends_tangent_to_lines_stay_tangent_while_a_point_moves() {
    let mut s = Sketch::new();
    let c = s.spline(through(&POINTS));
    let first = shape(&s, c).points[1];
    let l = s.line([-first[0], -first[1]], [0.0, 0.0]);
    s.constrain(Rule::Coincident { a: l.end(), b: c.start() });
    s.constrain(Rule::Tangent { a: l, b: c });
    s.fix(l).unwrap();
    s.fix(c.through(1)).unwrap();
    s.constrain(Rule::VerticalDistance { a: ORIGIN.whole(), b: c.through(2), value: 7.0.into() });
    let solved = s.solve().unwrap().sketch;
    let (now, curve) = (kept(&solved, c), shape(&solved, c));
    assert!(dist(now[0], [0.0, 0.0]) < 1e-8 && dist(now[1], POINTS[1]) < 1e-8 && (now[2][1] - 7.0).abs() < 1e-8);
    let leg = curve.points[1];
    assert!((leg[0] * first[1] - leg[1] * first[0]).abs() / (first[0].hypot(first[1]) * leg[0].hypot(leg[1])) < 1e-8, "{leg:?} against {first:?}");
    // What nothing holds gives way only a little.
    assert_near(&now, &POINTS, &[2], 3.0);
}

/// The least the others can move is worked out here by projecting onto the equation by hand.
#[test]
fn others_give_way_by_least_squares() {
    // A control point held somewhere ties the points together, each with its own share in it.
    let mut s = Sketch::new();
    let start = through(&POINTS);
    let c = s.spline(start.clone());
    let to = [start.points[2][0] + 1.0, start.points[2][1] - 2.0];
    s.constrain(Rule::Fix { what: c.control(2), at: to.to_vec() });
    let now = kept(&s.solve().unwrap().sketch, c);
    // Control point 2 is a sum of shares of the through-points: found by moving each of those by one.
    let share: Vec<f64> = (0..6)
        .map(|i| {
            let mut one = POINTS;
            one[i][1] += 1.0;
            solve_through(&start, &one)[2][1] - start.points[2][1]
        })
        .collect();
    let all: f64 = share.iter().map(|x| x * x).sum();
    for i in 0..6 {
        let expected = [POINTS[i][0] + share[i] / all, POINTS[i][1] - 2.0 * share[i] / all];
        assert!(dist(now[i], expected) < 1e-6, "point {i}: {:?} against {expected:?}", now[i]);
    }
}

/// The control points that take a curve through these points at its kept parameters, by plain elimination.
fn solve_through(s: &SplineShape, points: &[P2]) -> Vec<P2> {
    let n = points.len();
    let mut m: Vec<Vec<f64>> = (0..n)
        .map(|k| {
            let row: Vec<f64> = (0..n).map(|i| basis(&s.knots, i, s.degree, s.through_at[k]) * s.weights[i]).collect();
            let all: f64 = row.iter().sum();
            row.iter().map(|b| b / all).chain(points[k]).collect()
        })
        .collect();
    for k in 0..n {
        let best = (k..n).max_by(|a, b| m[*a][k].abs().total_cmp(&m[*b][k].abs())).unwrap();
        m.swap(k, best);
        for r in (0..n).filter(|r| *r != k) {
            let f = m[r][k] / m[k][k];
            for j in k..n + 2 {
                m[r][j] -= f * m[k][j];
            }
        }
    }
    (0..n).map(|k| [m[k][n] / m[k][k], m[k][n + 1] / m[k][k]]).collect()
}

#[test]
fn random_curves_go_through_every_point_they_are_held_at() {
    let mut rng = Rng::new(77);
    for case in 0..300 {
        let degree = 1 + (rng.range(0.0, 5.0) as usize).min(4);
        let n = degree + 1 + rng.range(0.0, 8.0) as usize;
        let points: Vec<P2> = (0..n).map(|i| [10.0 * i as f64 + rng.range(-3.0, 3.0), rng.range(-15.0, 15.0)]).collect();
        // Knots by averaging, as the points then settle the curve, and parameters by chords.
        let mut at = vec![0.0];
        points.windows(2).for_each(|w| at.push(at[at.len() - 1] + dist(w[0], w[1])));
        let mut knots = vec![0.0; degree + 1];
        (1..n - degree).for_each(|j| knots.push(at[j..j + degree].iter().sum::<f64>() / degree as f64));
        knots.extend(vec![at[n - 1]; degree + 1]);
        let weights: Vec<f64> = (0..n).map(|_| if case % 3 == 0 { rng.range(0.5, 2.0) } else { 1.0 }).collect();
        let blank = SplineShape::new(degree, knots, points.clone(), weights).unwrap().keeping(at).unwrap();
        let curve = SplineShape { points: solve_through(&blank, &points), ..blank };
        let mut s = Sketch::new();
        let c = s.spline(curve);
        // Two or three of them go elsewhere, and the rest stay.
        let mut moved = points.clone();
        let mut held = Vec::new();
        for _ in 0..3 {
            let i = (rng.range(0.0, n as f64) as usize).min(n - 1);
            if !held.contains(&i) {
                held.push(i);
                moved[i] = [points[i][0] + rng.range(-4.0, 4.0), points[i][1] + rng.range(-9.0, 9.0)];
                s.constrain(Rule::Fix { what: c.through(i as u32), at: moved[i].to_vec() });
            }
        }
        let solved = s.solve().unwrap_or_else(|e| panic!("case {case}: {e}"));
        // What nothing holds moves a little with rounding, the more so the higher the degree, as the points then say less of
        // where the control points are.
        assert_near(&kept(&solved.sketch, c), &moved, &[], if degree <= 3 { 1e-4 } else { 1e-2 });
        for &i in &held {
            assert!(dist(kept(&solved.sketch, c)[i], moved[i]) < 1e-8, "case {case}, point {i}");
        }
        assert_eq!(solved.analysis.dof, 2 * (n - held.len()), "case {case}");
        assert!(solved.analysis.redundant.is_empty());
    }
}

#[test]
fn it_is_saved_and_read_and_named() {
    let mut s = Sketch::new();
    let c = s.spline(through(&POINTS));
    s.constrain(Rule::Coincident { a: c.through(3), b: ORIGIN.whole() });
    let text = s.to_json();
    let back = Sketch::from_json(&text).unwrap();
    assert_eq!(shape(&back, c), shape(&s, c));
    assert_eq!(back.to_json(), text);
    assert!(text.to_text().contains(&c.through(3).name()));
    assert_eq!(Ref::parse("7.t12").unwrap(), EntityId(7).through(12));
    assert!(Ref::parse("7.t").is_err() && Ref::parse("7.tx").is_err());
    // Without a list nothing about it is written, and there are no such points.
    let mut plain = Sketch::new();
    let d = plain.spline(SplineShape::through(&POINTS).unwrap());
    assert!(!plain.to_json().to_text().contains("through"));
    plain.constrain(Rule::Coincident { a: d.through(1), b: ORIGIN.whole() });
    assert!(plain.solve().unwrap_err().to_string().contains(".t1 is not a point"));
}

#[test]
fn lists_that_cannot_be_kept_to_are_refused() {
    let good = through(&POINTS);
    let (at, plain) = (good.through_at.clone(), SplineShape::through(&POINTS).unwrap());
    let refused = |list: Vec<f64>, why: &str| {
        let said = plain.clone().keeping(list).unwrap_err();
        assert!(said.contains(why), "{said}");
    };
    refused(at[..5].to_vec(), "needs as many");
    let mut falling = at.clone();
    falling.swap(2, 3);
    refused(falling, "rise");
    let mut short = at.clone();
    short[5] -= 0.5;
    refused(short, "at its ends");
    // All of them crowded into the first span say nothing of the last control points.
    let mut crowded = at.clone();
    (1..5).for_each(|i| crowded[i] = 0.1 * i as f64);
    refused(crowded, "settle");
}

/// Where the kept points of a curve go when its last leg is made level: the nearest answer, worked out on its own. The heights
/// are a linear problem with one condition, and across nothing has to move.
fn levelled(s: &SplineShape, points: &[P2]) -> Vec<P2> {
    let n = points.len();
    // How the height of the last control point but one goes by each point's: the curve through heights that are 1 at one of them.
    let by: Vec<f64> = (0..n)
        .map(|k| {
            let one: Vec<P2> = (0..n).map(|i| [0.0, f64::from(i == k)]).collect();
            let c = solve_through(s, &one);
            c[c.len() - 2][1]
        })
        .collect();
    let end = points[n - 1][1];
    let off = end - by.iter().zip(points).map(|(b, p)| b * p[1]).sum::<f64>();
    // The last point is held.
    let sum: f64 = by[..n - 1].iter().map(|b| b * b).sum();
    points.iter().enumerate().map(|(i, p)| if i == n - 1 { *p } else { [p[0], p[1] + off * by[i] / sum] }).collect()
}

fn levelled_by_a_tangent(points: &[P2]) -> Result<(Sketch, EntityId), SketchError> {
    let end = points[points.len() - 1];
    let mut s = Sketch::new();
    let c = s.spline(through(points));
    let l = s.line(end, [end[0] + 22.0, end[1]]);
    s.constrain(Rule::Fix { what: l.whole(), at: vec![end[0], end[1], end[0] + 22.0, end[1]] });
    s.constrain(Rule::Coincident { a: c.end(), b: l.start() });
    s.constrain(Rule::Tangent { a: c, b: l });
    Ok((s.solve()?.sketch, c))
}

#[test]
fn a_new_tangent_moves_the_points_no_further_than_it_has_to() {
    let points = [[-30.0, 5.0], [-14.0, 18.0], [10.0, -22.0], [28.0, 17.0]];
    let (solved, c) = levelled_by_a_tangent(&points).unwrap();
    assert_near(&kept(&solved, c), &levelled(&through(&points), &points), &[], 1e-5);
}

#[test]
fn random_curves_made_tangent_stay_as_near_as_they_can() {
    let mut rng = Rng::new(2028);
    for case in 0..400 {
        let mut at = [0.0, 0.0];
        let points: Vec<P2> = (0..rng.range(3.0, 9.0) as usize)
            .map(|_| {
                at = [at[0] + rng.range(-10.0, 30.0), at[1] + rng.range(-30.0, 30.0)];
                at
            })
            .collect();
        let best = levelled(&through(&points), &points);
        let (solved, c) = levelled_by_a_tangent(&points).unwrap_or_else(|e| panic!("case {case}: {e}"));
        let now = kept(&solved, c);
        let far = |q: &[P2]| q.iter().zip(&points).map(|(a, b)| dist(*a, *b).powi(2)).sum::<f64>().sqrt();
        assert!(far(&now) <= far(&best) * (1.0 + 1e-6) + 1e-6, "case {case}: moved {} where {} is enough", far(&now), far(&best));
    }
}
