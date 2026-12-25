//! A sheet through open curves: one face for each stretch of them, running from curve to curve, to a point at either end,
//! or round in a ring, straight across or along guides.
//!
//! The rows of control points across it, the guides' bend and the faces are a loft's between outlines: see `loft`. What
//! differs is that a curve has two ends. Before the first guide and past the last, the sheet moves as that guide does, and
//! along a guide at the curves' very ends the sheet's side is the guide, exactly. Between two sections and two guides at
//! their ends, that's a Coons patch.

use crate::error::{Error, Result};
use crate::loft::*;
use crate::math::*;
use crate::patch::{interpolation_knots, Collocation};
use crate::profile::Wire;
use crate::spline::Hom;
use crate::topo::Body;

/// What a sheet goes through: an open curve on a frame's XY plane, or a point, which only its first or last can be.
#[derive(Clone, Copy)]
pub enum OpenSection<'a> {
    Curve(&'a Wire, Frame),
    Point(Vec3),
}

/// A sheet through open curves in order, each on a frame's XY plane: one face for each stretch of them, named from the
/// first curve's segments, with nothing at either end. It faces to the right of the first curve, seen with the loft coming
/// toward you, as a sheet extruded from it does. Every other curve is taken from whichever of its ends leaves the sheet
/// least twisted. `start` and `end` say how it leaves the first and comes into the last.
pub fn loft_open(sections: &[(&Wire, Frame)], start: LoftEnd, end: LoftEnd, feature: u32) -> Result<Body> {
    let list: Vec<OpenSection> = sections.iter().map(|(w, f)| OpenSection::Curve(w, *f)).collect();
    loft_open_through(&list, &LoftOptions { start, end, ..Default::default() }, feature)
}

fn last_point(wire: &[Chain]) -> Vec3 {
    wire[wire.len() - 1].spans.last().and_then(|h| h.last()).map_or(Vec3::ZERO, |q| q.point())
}

fn turned(wire: &mut Vec<Chain>) {
    wire.reverse();
    for c in wire.iter_mut() {
        *c = c.reversed();
    }
}

/// Where a point is along a curve, as a piece's number plus how far through it.
fn place(wire: &[Chain], p: Vec3) -> f64 {
    wire.iter().map(|c| c.closest(p)).enumerate().min_by(|a, b| a.1 .2.total_cmp(&b.1 .2)).map_or(0.0, |(c, (x, _, _))| c as f64 + x)
}

/// Cuts the longest pieces in half until there are `count`.
fn cut_to(pieces: &mut Vec<Chain>, count: usize) {
    while pieces.len() < count {
        let longest = (0..pieces.len()).max_by(|&a, &b| pieces[a].length().total_cmp(&pieces[b].length())).unwrap_or(0);
        let (a, b) = pieces[longest].halves();
        pieces[longest] = a;
        pieces.insert(longest + 1, b);
    }
}

/// The pace a guide goes at with no sudden change of speed where its pieces join smoothly, whatever they're made of: how far
/// along it is where each piece ends, section to section. Without that, a sheet between two smooth guides that are made up
/// differently would have a crease across it at every joint.
fn pace(guide: &Guide, legs: usize) -> Vec<Vec<f64>> {
    let mut out: Vec<Vec<f64>> = Vec::with_capacity(legs);
    // The last piece's end: which way it goes, how fast for a width of 1, its length and the width it was given.
    let mut last: Option<(Vec3, f64, f64, f64)> = None;
    let (mut run, mut first) = (0.0, None);
    for k in 0..legs {
        let mut ends = Vec::new();
        for (h, _) in guide.portion(guide.at[k], guide.at[k + 1]) {
            let h = reweighted(&h, 1.0, 1.0);
            let p = h.len() - 1;
            let out_of = (h[1].point() - h[0].point()) * (p as f64 * h[1].w);
            let into = (h[p].point() - h[p - 1].point()) * (p as f64 * h[p - 1].w);
            let steps = 16;
            let on = |i: usize| bezier_at(&h, i as f64 / steps as f64).point();
            let length = (0..steps).map(|i| on(i).dist(on(i + 1))).sum::<f64>().max(1e-300);
            let unit = *first.get_or_insert(length);
            let by_length = length / unit;
            let width = match last {
                Some((way, speed, before, width)) if !turns(way, out_of) && speed > 1e-6 * before && out_of.norm() > 1e-6 * length => {
                    let w = width * out_of.norm() / speed;
                    // A piece that sets off much slower than it goes on isn't given next to no room for that.
                    if w > by_length / 4.0 && w < by_length * 4.0 { w } else { by_length }
                }
                _ => by_length,
            };
            last = Some((into, into.norm(), length, width));
            run += width;
            ends.push(run);
        }
        out.push(ends);
    }
    out
}

/// How far a guide is off a curve where it crosses that curve's plane, or `None` where it doesn't reach it: which of several
/// curves on one plane is a guide's own goes by this.
pub fn guide_misses(guide: (&Wire, Frame), curve: (&Wire, Frame)) -> Result<Option<f64>> {
    let along = Guide::of(guide.0, &guide.1)?;
    let line = curve.0.segs.iter().map(|s| Chain::of(s, &curve.1)).collect::<Result<Vec<_>>>()?;
    let size = line.iter().map(|c| c.length()).sum::<f64>().max(1.0);
    let off = |g: f64| line.iter().map(|c| c.closest(along.point(g)).2).fold(f64::INFINITY, f64::min);
    Ok(along.crossings(curve.1.origin, curve.1.z, 1e-6 * size).into_iter().map(off).min_by(f64::total_cmp))
}

/// A sheet through open curves in order, as `loft_open` makes, and also to a point, round in a ring, along guides, or
/// leaving its ends square or rounded: see `LoftOptions`.
pub fn loft_open_through(sections: &[OpenSection], options: &LoftOptions, feature: u32) -> Result<Body> {
    let bad = |why: String| Err(Error::InvalidProfile(format!("loft between open curves: {why}")));
    let n = sections.len();
    let (start, end, closed) = (options.start, options.end, options.closed);
    let guided = !options.guides.is_empty();
    if n < 2 {
        return bad(format!("it takes at least two curves, not {n}"));
    }
    if options.starts.iter().any(|s| s.is_some()) {
        return bad("open curves are matched by their ends, so its sections' starts can't be given".into());
    }
    let point_of = |k: usize| match sections[k] {
        OpenSection::Point(p) => Some(p),
        OpenSection::Curve(..) => None,
    };
    let is_point: Vec<bool> = (0..n).map(|k| point_of(k).is_some()).collect();
    let curves: Vec<usize> = (0..n).filter(|&k| !is_point[k]).collect();
    if curves.is_empty() {
        return bad("it needs a curve to go through, not only points".into());
    }
    if let Some(k) = (1..n - 1).find(|&k| is_point[k]) {
        return bad(format!("only its first and last sections can be points, and section {k} is one"));
    }
    if closed {
        if n < 3 {
            return bad(format!("a closed loft goes round through at least three sections, not {n}"));
        }
        if curves.len() < n {
            return bad("a closed loft can't go through a point".into());
        }
        if start != LoftEnd::Free || end != LoftEnd::Free {
            return bad("a closed loft has no ends to make square or round".into());
        }
    }
    for (end, k, name) in [(start, 0, "start"), (end, n - 1, "end")] {
        match end {
            LoftEnd::Round(_) if !is_point[k] => return bad(format!("only a point can be rounded over, and its {name} is a curve, which can be left square instead")),
            LoftEnd::Normal(_) if is_point[k] => return bad(format!("its {name} is a point, which has no plane to be square to: it can be rounded over instead")),
            LoftEnd::Normal(m) | LoftEnd::Round(m) if !(m.is_finite() && m > 0.0 && m <= 100.0) => return bad(format!("its {name}'s pull must be above 0 and at most 100, not {m}")),
            _ => {}
        }
    }
    // Each section's curve, as chains. A point's are made once it's known how many pieces the others have.
    let mut wires: Vec<Vec<Chain>> = Vec::with_capacity(n);
    for (k, section) in sections.iter().enumerate() {
        let OpenSection::Curve(wire, frame) = section else {
            wires.push(Vec::new());
            continue;
        };
        wire.check_open()?;
        if wire.is_closed() {
            return bad(format!("section {k} closes up, so it's an outline: open curves go with open curves, and outlines with outlines"));
        }
        wires.push(wire.segs.iter().map(|s| Chain::of(s, frame)).collect::<Result<_>>()?);
    }
    let first = curves[0];

    let size = {
        let some = point_of(0).unwrap_or_else(|| wires[first][0].start());
        let points = wires.iter().flatten().flat_map(|c| c.spans.iter().flatten().map(|q| q.point())).chain((0..n).filter_map(point_of));
        let (lo, hi) = points.fold((some, some), |(lo, hi), p| (lo.min(p), hi.max(p)));
        lo.dist(hi).max(1.0)
    };
    let tol = 1e-6 * size;
    let mut guides: Vec<Guide> = Vec::with_capacity(options.guides.len());
    {
        let stations: Vec<Station> = sections
            .iter()
            .map(|s| match s {
                OpenSection::Curve(_, f) => Station::Plane(*f),
                OpenSection::Point(p) => Station::Point(*p),
            })
            .collect();
        let lines: Vec<&[Chain]> = wires.iter().map(|w| &w[..]).collect();
        for (gi, (wire, frame)) in options.guides.iter().enumerate() {
            match located(Guide::of(wire, frame)?, gi, &stations, &lines, closed, (start, end), tol, "curve") {
                Ok(guide) => guides.push(guide),
                Err(why) => return bad(why),
            }
        }
    }

    // Which end of each curve goes with which of the first's. Guides say, where there are two of them or one runs along an
    // end. Without, which way round it runs goes by which way it runs, and only then by which ends are nearer, so that a
    // curve set off to one side isn't taken backward. Round a ring curves turn as they go, and it's by which ends are nearer.
    let backward = |a: &[Chain], b: &[Chain]| -> bool {
        let (a, b, c, d) = (a[0].start(), last_point(a), b[0].start(), last_point(b));
        let (this, other) = ((b - a).dot(d - c), a.dist(d) + b.dist(c) - a.dist(c) - b.dist(d));
        let straight = b.dist(a) * d.dist(c);
        if closed {
            other < -1e-9 * straight.sqrt()
        } else {
            this < -1e-6 * straight || (this.abs() <= 1e-6 * straight && other < 0.0)
        }
    };
    // Where a guide meets a curve: at its start, at its end, or between.
    let at_end = |wire: &[Chain], p: Vec3| -> i32 {
        if p.dist(wire[0].start()) <= tol {
            -1
        } else if p.dist(last_point(wire)) <= tol {
            1
        } else {
            0
        }
    };
    let places = |wire: &[Chain], guides: &[Guide], k: usize| -> Vec<f64> { guides.iter().map(|g| place(wire, g.meets(k))).collect() };
    {
        let mut order: Vec<(f64, Guide)> = places(&wires[first], &guides, first).into_iter().zip(guides).collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        guides = order.into_iter().map(|x| x.1).collect();
    }
    let mut led = false;
    for k in 1..n {
        if is_point[k] || k == first {
            continue;
        }
        let turn = if guides.len() > 1 {
            led = true;
            places(&wires[k], &guides, k).windows(2).all(|w| w[1] < w[0])
        } else {
            let led_by = guides.first().map(|g| (at_end(&wires[first], g.meets(first)), at_end(&wires[k], g.meets(k))));
            match led_by {
                Some((a, b)) if a * b != 0 => {
                    led = true;
                    a != b
                }
                _ => backward(&wires[k - 1], &wires[k]),
            }
        };
        if turn {
            turned(&mut wires[k]);
        }
    }
    if closed && !led && backward(&wires[n - 1], &wires[0]) {
        return bad("going on from the last curve round to the first turns it over, so the ring would have only one side".into());
    }

    // The same number of pieces in every section, by cutting the longest, between each two guides on their own.
    let mut guide_at: Vec<usize> = Vec::with_capacity(guides.len());
    if guided {
        let mut groups: Vec<Vec<Vec<Chain>>> = Vec::with_capacity(curves.len());
        for &k in &curves {
            let wire = &mut wires[k];
            let mut corners = Vec::with_capacity(guides.len());
            for g in &guides {
                let p = g.meets(k);
                let (c, (x, q, _)) = wire.iter().map(|c| c.closest(p)).enumerate().min_by(|a, b| a.1 .2.total_cmp(&b.1 .2)).unwrap();
                let after = if c + 1 < wire.len() { wire[c + 1].start() } else { last_point(wire) };
                if q.dist(wire[c].start()) <= tol || x <= 1e-9 {
                    corners.push(wire[c].start());
                } else if q.dist(after) <= tol || x >= 1.0 - 1e-9 {
                    corners.push(after);
                } else {
                    let (a, b) = wire[c].split_at(x);
                    corners.push(b.start());
                    wire[c] = a;
                    wire.insert(c + 1, b);
                }
            }
            let joint = |i: usize| if i < wire.len() { wire[i].start() } else { last_point(wire) };
            let at: Vec<usize> = corners.iter().map(|p| (0..=wire.len()).min_by(|&a, &b| joint(a).dist(*p).total_cmp(&joint(b).dist(*p))).unwrap()).collect();
            if at.windows(2).any(|w| w[1] <= w[0]) {
                return bad(format!("the guides meet section {k}'s curve in a different order from the first's, or two meet it at one place"));
            }
            let mut stops = vec![0];
            stops.extend(&at);
            stops.push(wire.len());
            groups.push(stops.windows(2).map(|w| wire[w[0]..w[1]].to_vec()).collect());
        }
        for g in 0..=guides.len() {
            let count = groups.iter().map(|s| s[g].len()).max().unwrap_or(0);
            for (s, &k) in groups.iter_mut().zip(&curves) {
                if s[g].is_empty() && count > 0 {
                    let which = if g == 0 { "first" } else { "last" };
                    return bad(format!("the {which} guide along the curves meets section {k}'s at its end and another's partway, so there'd be nothing beside it to go to"));
                }
                cut_to(&mut s[g], count);
            }
            if g < guides.len() {
                guide_at.push(guide_at.last().copied().unwrap_or(0) + count);
            }
        }
        for (s, &k) in groups.into_iter().zip(&curves) {
            wires[k] = s.into_iter().flatten().collect();
        }
    } else {
        let count = curves.iter().map(|&k| wires[k].len()).max().unwrap_or(1);
        for &k in &curves {
            cut_to(&mut wires[k], count);
        }
    }
    let count = wires[first].len();
    // A point, as that many pieces of nothing.
    for k in 0..n {
        if let Some(p) = point_of(k) {
            wires[k] = wires[first].iter().map(|c| Chain { spans: vec![vec![Hom::of(p, 1.0), Hom::of(p, 1.0)]], breaks: vec![0.0, 1.0], id: c.id }).collect();
        }
    }

    // How far apart they are, by how far their points move from one to the next, or along the guides.
    let mut params = vec![0.0];
    let stops = if closed { n + 1 } else { n };
    for k in 1..stops {
        let (a, b) = (&wires[k - 1], &wires[k % n]);
        let gap = (0..count).map(|i| a[i].start().dist(b[i].start())).sum::<f64>() + last_point(a).dist(last_point(b));
        if !(gap > MIN_FEATURE) {
            return bad("two neighbouring curves are in one place".into());
        }
        params.push(params[params.len() - 1] + gap / (count + 1) as f64);
    }
    let legs = stops - 1;
    let total = params[legs];
    params.iter_mut().for_each(|p| *p /= total);
    let mut cuts: Vec<Vec<f64>> = vec![Vec::new(); legs];
    if guided {
        let paces: Vec<Vec<Vec<f64>>> = guides.iter().map(|g| pace(g, legs)).collect();
        let reach = |p: &[Vec<f64>], k: usize| p[k].last().copied().unwrap_or(0.0);
        for k in 1..legs {
            params[k] = paces.iter().map(|p| reach(p, k - 1) / reach(p, legs - 1)).sum::<f64>() / paces.len() as f64;
        }
        for (g, p) in guides.iter_mut().zip(&paces) {
            let mut from = 0.0;
            let mut shares = Vec::with_capacity(legs);
            for (k, ends) in p.iter().enumerate() {
                let to = reach(p, k);
                let last = ends.len() - 1;
                shares.push(ends.iter().enumerate().map(|(i, e)| if i == last { 1.0 } else { (e - from) / (to - from) }).collect::<Vec<f64>>());
                cuts[k].extend(&shares[k][..last]);
                from = to;
            }
            g.ends = Some(shares);
        }
        for c in &mut cuts {
            c.sort_by(f64::total_cmp);
            c.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        }
        // With their end weights at 1, as bending needs.
        for &k in &curves {
            for h in wires[k].iter_mut().flat_map(|c| c.spans.iter_mut()) {
                *h = reweighted(h, 1.0, 1.0);
            }
        }
    }

    let hermite = closed || guided || start != LoftEnd::Free || end != LoftEnd::Free;
    let (degree_v, knots_v) = if hermite { (3, Vec::new()) } else { interpolation_knots(&params) };
    let collocation = if hermite { None } else { Collocation::new(&params, degree_v, &knots_v) };
    let middle = |k: usize| wires[k].iter().fold(last_point(&wires[k]), |m, c| m + c.start()) / (count + 1) as f64;
    let plane = |k: usize| match sections[k] {
        OpenSection::Curve(_, f) => f.z,
        OpenSection::Point(_) => Vec3::ZERO,
    };
    // How an end leaves, as a derivative of the homogeneous point whose weight doesn't change.
    let given = |end: LoftEnd, k: usize, values: &[Hom]| -> Option<Hom> {
        let weight = values[k].w;
        let next = if k == 0 { 1 } else { n - 2 };
        match end {
            LoftEnd::Free => None,
            LoftEnd::Normal(m) => {
                let z = plane(k);
                let way = if k == 0 { middle(1) - middle(0) } else { middle(k) - middle(k - 1) };
                Some(Hom { a: if z.dot(way) >= 0.0 { z } else { -z } * (m * total * weight), w: 0.0 })
            }
            LoftEnd::Round(m) => {
                let (axis, apex) = (plane(next), values[k].point());
                let flat = |v: Vec3| v - axis * v.dot(axis);
                let reach = (wires[next].iter().map(|c| flat(c.start() - apex).norm()).sum::<f64>() + flat(last_point(&wires[next]) - apex).norm()) / (count + 1) as f64;
                let out = flat(values[next].point() - apex) * (m * total / reach.max(1e-300));
                Some(Hom { a: out * (if k == 0 { weight } else { -weight }), w: 0.0 })
            }
        }
    };
    let mut pieces: Vec<Piece> = Vec::with_capacity(count);
    let mut before_bending: Vec<Vec<Vec<Vec<Hom>>>> = Vec::new();
    for i in 0..count {
        let degree = wires.iter().map(|w| w[i].degree()).max().unwrap_or(1);
        let mut breaks: Vec<f64> = wires.iter().flat_map(|w| w[i].breaks.iter().copied()).collect();
        breaks.sort_by(f64::total_cmp);
        breaks.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
        let mut lines: Vec<Vec<Hom>> = wires.iter().map(|w| w[i].control_points(degree, &breaks)).collect();
        // A point takes its neighbour's weights, so that an arc goes to it as a cone does.
        for k in 0..n {
            if let Some(p) = point_of(k) {
                let next = if k == 0 { 1 } else { n - 2 };
                for j in 0..lines[k].len() {
                    lines[k][j] = Hom::of(p, lines[next][j].w);
                }
            }
        }
        let mut knots = vec![0.0; degree + 1];
        for b in &breaks[1..breaks.len() - 1] {
            knots.extend(vec![*b; degree]);
        }
        knots.extend(vec![1.0; degree + 1]);
        let mut grid = Vec::with_capacity(lines[0].len());
        let mut columns = Vec::new();
        for j in 0..lines[0].len() {
            let values: Vec<Hom> = lines.iter().map(|l| l[j]).collect();
            let column = match &collocation {
                Some(_) if n == 2 => values,
                Some(c) => c.solve(&values),
                None => {
                    let Some(d) = hermite_derivatives(&params, &values, closed, given(start, 0, &values), given(end, n - 1, &values)) else {
                        return bad("these curves can't be interpolated".into());
                    };
                    let spans: Vec<Vec<(Vec<Hom>, f64, f64)>> = (0..legs)
                        .map(|k| {
                            let h = (params[k + 1] - params[k]) / 3.0;
                            let (a, b) = (values[k], values[(k + 1) % n]);
                            vec![(vec![a, hp(a, hs(d[k], h)), hm(b, hs(d[(k + 1) % n], h)), b], 0.0, 1.0)]
                        })
                        .collect();
                    let parts = pieces_of(&spans, &cuts);
                    let row = flatten(&parts, 3);
                    if guided {
                        columns.push(parts);
                    }
                    row
                }
            };
            if column.iter().any(|q| !(q.w > 1e-6)) {
                return bad("going through these curves would take a weight below zero, so they're too different".into());
            }
            grid.push(column);
        }
        before_bending.push(columns);
        pieces.push(Piece { degree, knots, grid, id: wires[first][i].id });
    }
    let mut degree_rows = 3;
    if guided {
        degree_rows = match bend(&mut pieces, &before_bending, &guides, &guide_at, &cuts, true) {
            Ok(degree) => degree,
            Err(why) => return bad(why),
        };
    }

    // Round a ring, two bands, each its own faces, from the first curve to the one halfway round and on back to it.
    let mut body = Body { sheet: true, ..Body::default() };
    let half = n / 2;
    let bands: Vec<(usize, usize, usize, usize)> = if closed { vec![(0, half, 0, 1), (half, n, 1, 0)] } else { vec![(0, n - 1, 0, 1)] };
    let stop_sections = if closed { [0, half] } else { [0, n - 1] };
    let mut vertex = vec![Vec::with_capacity(count + 1); 2];
    let tips = stop_sections.map(|k| point_of(k).map(|p| body.add_vertex(p)));
    for i in 0..=count {
        for (s, &k) in stop_sections.iter().enumerate() {
            let v = tips[s].unwrap_or_else(|| body.add_vertex(if i < count { wires[k][i].start() } else { last_point(&wires[k]) }));
            vertex[s].push(v);
        }
    }
    let rows = Rows { hermite, degree_v, knots_v: &knots_v, degree_rows, params: &params, cuts: &cuts, last: pieces[0].grid[0].len() - 1 };
    let ends = Ends { bands: &bands, sections: &stop_sections, vertex: &vertex, is_point: &is_point };
    let (_, _, patches) = add_sides(&mut body, &pieces, &rows, &ends, guided, true, feature)?;
    for band in patches {
        sides_keep_apart(&[band], true)?;
    }
    body.compute_shells();
    crate::sheet::finished(body)
}
