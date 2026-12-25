//! Dimensions as they're drawn: distances, diameters, radii, angles, chamfers and ordinate dimensions, and the automatic ones.
//! What each measures is worked out in `measure`.

use crate::measure::Measure;
use crate::place::Placed;
use crate::{format_length, out, Align, Along, Dimension, DimensionValue, Language, Page, Pen};
use coreshape::error::{Error, Result};
use coreshape::math::*;

fn wrong(why: &str) -> Error {
    Error::InvalidInput(why.into())
}

/// What a dimension says: its value with the language's decimal mark, or the text given with that in it.
fn shown(text: &Option<String>, value: String, language: Language) -> String {
    let value = language.number(value);
    match text {
        Some(t) => t.replace("<>", &value),
        None => value,
    }
}

/// Draws a dimension, giving the circle it's on, if it's a diameter or radius.
pub(crate) fn dimension(page: &mut Page, p: &Placed, d: &Dimension, m: &Measure) -> Result<Option<(Vec2, f64)>> {
    let language = page.language;
    match m {
        Measure::Linear { a, b, dir, value, is } => {
            let (sa, sb) = (p.sheet(*a), p.sheet(*b));
            linear(page, sa, sb, dir.unwrap_or_else(|| (sb - sa).normalized()), d.offset, &shown(&d.text, value.clone(), language));
            page.values.push(DimensionValue { dimension: d.id, values: vec![*is] });
            Ok(None)
        }
        Measure::Circle { circle, toward, diameter } => {
            let value = if *diameter { format!("\u{D8}{}", format_length(2.0 * circle.radius)) } else { format!("R{}", format_length(circle.radius)) };
            // Where on the rim it points: up right if there's a rim there, or where an arc is, the way of the place it was given
            // by first.
            let there = |t: f64| {
                let q = circle.center + v2(t.cos(), t.sin()) * circle.radius;
                circle.has(t) && p.circle.map_or(true, |(o, r)| q.dist(o) <= r)
            };
            let mut ways: Vec<f64> = Vec::new();
            if !circle.whole() && (toward.norm() - circle.radius).abs() < 0.2 * circle.radius {
                ways.push(toward.y.atan2(toward.x));
            }
            ways.push(PI / 4.0);
            ways.extend(circle.arcs.iter().map(|a| (a.0 + a.1) / 2.0));
            ways.extend((1..64).map(|k| PI / 4.0 + k as f64 * TAU / 64.0));
            let way = ways.into_iter().find(|t| there(*t)).ok_or_else(|| wrong("the detail shows too little of its circle"))?;
            // All the way across only where both ends are on the rim.
            let across = *diameter && there(way + PI);
            leader(page, p.sheet(circle.center), circle.radius * p.scale, d.offset.max(4.0), across, p.circle.is_some(), &shown(&d.text, value, language), way.to_degrees());
            page.values.push(DimensionValue { dimension: d.id, values: vec![if *diameter { 2.0 * circle.radius } else { circle.radius }] });
            Ok(Some((circle.center, circle.radius)))
        }
        Measure::Leader { tip, value, is } => {
            let (tip, way) = (p.sheet(*tip), v2(1.0, 1.0).normalized());
            page.arrow(tip, -way);
            shelf(page, vec![tip], tip + way * d.offset.abs().max(4.0), false, &shown(&d.text, value.clone(), language));
            page.values.push(DimensionValue { dimension: d.id, values: vec![*is] });
            Ok(None)
        }
        Measure::Angle { lines } => {
            angle(page, p, *lines, d)?;
            Ok(None)
        }
        Measure::Chamfer { a, b, from } => {
            let (fa, fb) = (*a, *b);
            if fa.dist(fb) < 1e-12 {
                return Err(wrong("the chamfer's two ends are at one place in this view"));
            }
            if p.piece(fa) != p.piece(fb) {
                return Err(wrong("the view's break is across the chamfer"));
            }
            let slope = fb - fa;
            // The way the chamfered edge ran, going into the corner that's gone.
            let into = match from {
                Some(from) => {
                    if from.dist(fa) < 1e-12 {
                        return Err(wrong("\"edge\" is at the chamfer's end \"a\" in this view"));
                    }
                    (fa - *from).normalized()
                }
                None if slope.x.abs() >= slope.y.abs() => v2(slope.x.signum(), 0.0),
                None => v2(0.0, slope.y.signum()),
            };
            let (leg, turn) = (slope.dot(into), slope.cross(into).abs());
            if !(leg > 1e-9 * slope.norm()) || !(turn > 1e-9 * slope.norm()) {
                return Err(wrong("the chamfer isn't at a slant to the edge it's measured along"));
            }
            let value = format!("{} \u{D7} {}\u{B0}", format_length(leg), format_length(turn.atan2(leg).to_degrees()));
            let middle = (p.sheet(fa) + p.sheet(fb)) * 0.5;
            let mut away = v2(-slope.y, slope.x).normalized();
            if away.dot(middle - p.at) < 0.0 {
                away = -away;
            }
            let end = middle + away * d.offset.abs().max(4.0);
            page.arrow(middle, -away);
            shelf(page, vec![middle], end, away.x < -1e-9, &shown(&d.text, value, language));
            page.values.push(DimensionValue { dimension: d.id, values: vec![leg, turn.atan2(leg).to_degrees()] });
            Ok(None)
        }
        Measure::Ordinate { origin, points, along } => {
            ordinate(page, p, *origin, points, *along, d)?;
            Ok(None)
        }
    }
}

/// An arrow on a dimension line's end: inside its extension lines, pointing out, or where there's no room, outside them,
/// pointing in, on a line of its own.
fn ends(page: &mut Page, a: Vec2, b: Vec2) {
    if a.dist(b) < 1e-9 {
        return;
    }
    let d = (b - a).normalized();
    if a.dist(b) >= 7.0 {
        page.arrow(a, -d);
        page.arrow(b, d);
    } else {
        page.arrow(a, d);
        page.arrow(b, -d);
        page.line(Pen::Thin, vec![a - d * 6.0, a]);
        page.line(Pen::Thin, vec![b, b + d * 6.0]);
    }
}

/// A linear dimension between two points on the sheet, measured along `dir`. Its line is `offset` past the farther point
/// to the left of `dir`, or with a negative offset, past the nearer one to the right.
fn linear(page: &mut Page, a: Vec2, b: Vec2, dir: Vec2, offset: f64, text: &str) {
    let normal = v2(-dir.y, dir.x);
    let line_at = if offset >= 0.0 { a.dot(normal).max(b.dot(normal)) + offset } else { a.dot(normal).min(b.dot(normal)) + offset };
    let foot = |p: Vec2| p + normal * (line_at - p.dot(normal));
    let (fa, fb) = (foot(a), foot(b));
    // Extension lines, from a millimetre off what's measured to two past the dimension line.
    for (p, f) in [(a, fa), (b, fb)] {
        let reach = f - p;
        if reach.norm() > 1.0 {
            let d = reach.normalized();
            page.line(Pen::Thin, vec![p + d, f + d * 2.0]);
        }
    }
    page.line(Pen::Thin, vec![fa, fb]);
    ends(page, fa, fb);
    let middle = (fa + fb) * 0.5;
    let mut angle = dir.y.atan2(dir.x).to_degrees();
    // Read from the bottom or the right, as ISO 129 has it.
    if angle > 90.0 + 1e-9 {
        angle -= 180.0;
    } else if angle <= -90.0 + 1e-9 {
        angle += 180.0;
    }
    let up = v2(-(angle.to_radians().sin()), angle.to_radians().cos());
    page.text(middle + up * 1.2, 3.5, text, Align::Center, angle);
}

/// A leader's end: a short line under its text, going the leader's way.
fn shelf(page: &mut Page, mut line: Vec<Vec2>, end: Vec2, leftward: bool, text: &str) {
    let width = out::text_width(text, 3.5) + 2.0;
    line.push(end);
    line.push(end + v2(if leftward { -width } else { width }, 0.0));
    page.line(Pen::Thin, line);
    if leftward {
        page.text(end + v2(-1.0, 1.2), 3.5, text, Align::Right, 0.0);
    } else {
        page.text(end + v2(1.0, 1.2), 3.5, text, Align::Left, 0.0);
    }
}

/// A diameter or radius on a circle seen face on: a leader through the center or from it, at `degrees` from the right,
/// with an arrow on the rim and the text out past it. With `short`, it starts just inside the rim, as in a detail the
/// center may not be shown.
#[allow(clippy::too_many_arguments)]
fn leader(page: &mut Page, center: Vec2, radius: f64, out: f64, across: bool, short: bool, text: &str, degrees: f64) {
    let d = v2(degrees.to_radians().cos(), degrees.to_radians().sin());
    let rim = center + d * radius;
    let start = match (across, short) {
        (true, _) => center - d * radius,
        (false, true) => rim - d * radius.min(5.0),
        (false, false) => center,
    };
    page.arrow(rim, d);
    if across {
        page.arrow(center - d * radius, -d);
    }
    shelf(page, vec![start], rim + d * out, d.x < 0.0, text);
}

/// The angle between two lines, each given by two points, on the side of where they cross that they're drawn on.
fn angle(page: &mut Page, p: &Placed, lines: [[Vec2; 2]; 2], d: &Dimension) -> Result<()> {
    if lines.iter().any(|l| l[0].dist(l[1]) < 1e-12) {
        return Err(wrong("one of its lines is seen end on in this view"));
    }
    let along = lines.map(|l| (l[1] - l[0]).normalized());
    let cross = along[0].cross(along[1]);
    if cross.abs() < 1e-9 {
        return Err(wrong("its two lines are parallel in this view"));
    }
    let vertex = lines[0][0] + along[0] * ((lines[1][0] - lines[0][0]).cross(along[1]) / cross);
    // Everything in one piece of the view, or what's drawn wouldn't be at the angle it says.
    let piece = p.piece(vertex);
    if piece.is_none() || lines.iter().flatten().any(|q| p.piece(*q) != piece) {
        return Err(wrong("the view's break is across the angle"));
    }
    // Each line goes the way it reaches farther, and covers from its near end to its far one, on the sheet.
    let rays = [0, 1].map(|k| {
        let t = lines[k].map(|q| (q - vertex).dot(along[k]) * p.scale);
        let turned = if t[0].abs() > t[1].abs() { t[0] < 0.0 } else { t[1] < 0.0 };
        let (dir, t) = if turned { (-along[k], [-t[0], -t[1]]) } else { (along[k], t) };
        (dir, t[0].min(t[1]).max(0.0), t[0].max(t[1]))
    });
    let value = rays[0].0.cross(rays[1].0).abs().atan2(rays[0].0.dot(rays[1].0));
    let o = p.sheet(vertex);
    let r = rays[0].1.max(rays[1].1) + d.offset.abs().max(4.0);
    for (dir, _, far) in rays {
        if far + 1.0 < r {
            page.line(Pen::Thin, vec![o + dir * (far + 1.0), o + dir * (r + 2.0)]);
        }
    }
    // Round from one to the other, the short way.
    let from = rays[0].0.y.atan2(rays[0].0.x);
    let turn = if rays[0].0.cross(rays[1].0) >= 0.0 { value } else { -value };
    let at = |t: f64| o + v2(t.cos(), t.sin()) * r;
    let arc = |a: f64, b: f64| {
        let n = ((b - a).abs() / 3f64.to_radians()).ceil().max(1.0) as usize;
        (0..=n).map(|k| at(a + (b - a) * k as f64 / n as f64)).collect::<Vec<_>>()
    };
    page.line(Pen::Thin, arc(from, from + turn));
    // The arrows lean in a little, along the chord they cover.
    let side = turn.signum();
    let lean = 3.0 / r;
    let inside = value * r >= 7.0;
    for (t, way) in [(from, -side), (from + turn, side)] {
        let out = if inside { way } else { -way };
        let back = at(t - out * lean);
        page.arrow(at(t), at(t) - back);
        if !inside {
            page.line(Pen::Thin, arc(t, t + way * 6.0 / r));
        }
    }
    let text = shown(&d.text, format!("{}\u{B0}", format_length(value.to_degrees())), page.language);
    let mid = from + turn / 2.0;
    let m = v2(mid.cos(), mid.sin());
    let away = r + 1.5 + m.x.abs() * out::text_width(&text, 3.5) / 2.0 + m.y.abs() * 1.75;
    page.text(o + m * away - v2(0.0, 1.75), 3.5, text, Align::Center, 0.0);
    page.values.push(DimensionValue { dimension: d.id, values: vec![value.to_degrees()] });
    Ok(())
}

/// Distances from an origin, each at the end of a line from its point, all in one row: above the points, or below with a
/// negative offset, or to their left, or right. Ones too close together are spread, their lines bent.
fn ordinate(page: &mut Page, p: &Placed, origin: Vec2, points: &[Vec2], along: Along, d: &Dimension) -> Result<()> {
    let up = match along {
        Along::Horizontal => true,
        Along::Vertical => false,
        Along::Aligned => return Err(wrong("an ordinate dimension is horizontal or vertical")),
    };
    let key = |q: Vec2| if up { q.x } else { q.y };
    let size = (p.lines.hi - p.lines.lo).norm();
    // The origin's own zero, and one for each place along that's different.
    let mut marks: Vec<(f64, Vec2)> = Vec::new();
    for q in std::iter::once(origin).chain(points.iter().copied()) {
        let value = key(q) - key(origin);
        if !marks.iter().any(|m| (m.0 - value).abs() < 1e-9 * size) {
            marks.push((value, q));
        }
    }
    marks.sort_by(|a, b| a.0.total_cmp(&b.0));
    let side = if d.offset >= 0.0 { 1.0 } else { -1.0 };
    // Away from the points, on the sheet, and along the row.
    let (away, row) = if up { (v2(0.0, side), v2(1.0, 0.0)) } else { (v2(-side, 0.0), v2(0.0, 1.0)) };
    let feet: Vec<Vec2> = marks.iter().map(|m| p.sheet(m.1)).collect();
    let level = feet.iter().map(|f| f.dot(away)).fold(f64::NEG_INFINITY, f64::max) + d.offset.abs().max(6.0);
    // Spread to a text's height apart, each run of crowded ones about the middle of where they want to be.
    let room = 5.0;
    let mut runs: Vec<(f64, usize)> = Vec::new();
    for f in &feet {
        runs.push((f.dot(row), 1));
        while let [.., a, b] = runs[..] {
            if b.0 - a.0 >= room * (a.1 + b.1) as f64 / 2.0 - 1e-9 {
                break;
            }
            runs.truncate(runs.len() - 2);
            let n = a.1 + b.1;
            // Where the joined run's middle has the least to move: each part's wanted middle, in its place in the run.
            let want = ((a.0 + room * b.1 as f64 / 2.0) * a.1 as f64 + (b.0 - room * a.1 as f64 / 2.0) * b.1 as f64) / n as f64;
            runs.push((want, n));
        }
    }
    let places: Vec<f64> = runs.iter().flat_map(|&(mid, n)| (0..n).map(move |k| mid + room * (k as f64 - (n as f64 - 1.0) / 2.0))).collect();
    for ((mark, foot), place) in marks.iter().zip(&feet).zip(places) {
        let end = row * place + away * level;
        let from = foot.dot(away);
        let line = |t: f64, across: f64| row * across + away * t;
        let mut run = vec![*foot + away];
        if (place - foot.dot(row)).abs() > 1e-9 {
            run.push(line((level - 4.0).max(from + 1.0), foot.dot(row)));
            run.push(line(level - 2.0, place));
        }
        run.push(end);
        page.line(Pen::Thin, run);
        let text = shown(&d.text, format_length(mark.0), page.language);
        // Along its line, its middle on the line.
        let (angle, align, drop) = match (up, side > 0.0) {
            (true, true) => (90.0, Align::Left, v2(1.75, 0.0)),
            (true, false) => (90.0, Align::Right, v2(1.75, 0.0)),
            (false, true) => (0.0, Align::Right, v2(0.0, -1.75)),
            (false, false) => (0.0, Align::Left, v2(0.0, -1.75)),
        };
        page.text(end + away + drop, 3.5, text, align, angle);
    }
    page.values.push(DimensionValue { dimension: d.id, values: marks.iter().map(|m| m.0).collect() });
    Ok(())
}

/// A text's box: its middle, and half its width and height along and across it.
struct TextBox {
    middle: Vec2,
    along: Vec2,
    half: Vec2,
}

impl TextBox {
    fn of(t: &crate::Text) -> TextBox {
        let along = v2(t.angle.to_radians().cos(), t.angle.to_radians().sin());
        let w = out::text_width(&t.text, t.height);
        let from = match t.align {
            Align::Left => w / 2.0,
            Align::Center => 0.0,
            Align::Right => -w / 2.0,
        };
        TextBox { middle: t.at + along * from + v2(-along.y, along.x) * (t.height / 2.0), along, half: v2(w / 2.0, t.height / 2.0) }
    }

    fn local(&self, q: Vec2) -> Vec2 {
        let d = q - self.middle;
        v2(d.dot(self.along), d.cross(self.along) * -1.0)
    }

    /// Whether a line goes through it, or within a gap of it.
    fn crossed(&self, a: Vec2, b: Vec2, gap: f64) -> bool {
        let (a, b) = (self.local(a), self.local(b));
        let (mut t0, mut t1) = (0.0f64, 1.0f64);
        for (p, q, h) in [(a.x, b.x, self.half.x + gap), (a.y, b.y, self.half.y + gap)] {
            let d = q - p;
            if d.abs() < 1e-12 {
                if p.abs() > h {
                    return false;
                }
                continue;
            }
            let (u, v) = ((-h - p) / d, (h - p) / d);
            (t0, t1) = (t0.max(u.min(v)), t1.min(u.max(v)));
        }
        t1 > t0
    }

    /// Whether two are over each other, or closer than a gap: apart, one of their four sides has the other beyond it.
    fn over(&self, o: &TextBox, gap: f64) -> bool {
        let d = o.middle - self.middle;
        [self, o].iter().all(|b| {
            [b.along, v2(-b.along.y, b.along.x)].iter().all(|n| {
                let wide = |x: &TextBox| x.half.x * x.along.dot(*n).abs() + x.half.y * x.along.cross(*n).abs();
                d.dot(*n).abs() < wide(self) + wide(o) + gap
            })
        })
    }
}

/// How often what's on one page runs into the text on the other: texts over each other, and lines and arrows through text.
fn clashes(on: &Page, new: &Page) -> usize {
    let texts = |p: &Page| p.texts.iter().map(TextBox::of).collect::<Vec<_>>();
    let (old, fresh) = (texts(on), texts(new));
    let through = |t: &TextBox, p: &Page| {
        let lines = p.lines.iter().flat_map(|l| l.1.windows(2)).filter(|w| t.crossed(w[0], w[1], 0.3)).count();
        let fills = p.fills.iter().filter(|f| f.windows(2).any(|w| t.crossed(w[0], w[1], 0.3))).count();
        lines + fills
    };
    let both = old.iter().map(|a| fresh.iter().filter(|b| a.over(b, 0.8)).count()).sum::<usize>();
    both + old.iter().map(|t| through(t, new)).sum::<usize>() + fresh.iter().map(|t| through(t, on)).sum::<usize>()
}

/// Puts the first of several ways to draw something on the page that runs into no text, or the one that runs into least.
fn clearest(page: &mut Page, ways: impl Iterator<Item = Page>) {
    let mut best: Option<(usize, Page)> = None;
    for way in ways {
        let n = clashes(page, &way);
        if best.as_ref().is_none_or(|b| n < b.0) {
            best = Some((n, way));
        }
        if n == 0 {
            break;
        }
    }
    if let Some((_, way)) = best {
        page.lines.extend(way.lines);
        page.fills.extend(way.fills);
        page.texts.extend(way.texts);
    }
}

/// A view's overall width below it and height to its right, and each circle's diameter once, each where it's clear of the
/// text that's there already.
pub(crate) fn automatic(page: &mut Page, p: &Placed, mut done: Vec<(Vec2, f64)>) {
    let (lo, hi) = (p.lines.lo, p.lines.hi);
    let (a, b) = p.bounds();
    let made = |draw: &dyn Fn(&mut Page)| {
        let mut page = Page::default();
        draw(&mut page);
        page
    };
    if b.x - a.x > 2.0 {
        let text = page.language.number(format_length(hi.x - lo.x));
        clearest(page, (0..8).map(|k| made(&|to| linear(to, a, v2(b.x, a.y), v2(1.0, 0.0), -8.0 - 7.0 * k as f64, &text))));
    }
    if b.y - a.y > 2.0 {
        // To the right, measured along y, with the line off to the right: left of a downward direction. Out past where
        // a section's cutting line ends.
        let text = page.language.number(format_length(hi.y - lo.y));
        clearest(page, (0..8).map(|k| made(&|to| linear(to, b, v2(b.x, a.y), v2(0.0, -1.0), 12.0 + 7.0 * k as f64, &text))));
    }
    // Circles round one center each get a leader going a different way: up right, up left, down left, down right. Where that runs
    // into some text, another of those, or one between them, or farther out.
    let ways = [45.0, 135.0, 225.0, 315.0];
    let between = [30.0, 60.0, 120.0, 150.0, 210.0, 240.0, 300.0, 330.0];
    let tol = 1e-9 * (hi - lo).norm().max(1.0);
    for c in &p.lines.circles {
        if !c.whole() || !p.shows_circle(c) || done.iter().any(|(o, r)| o.dist(c.center) < tol && (r - c.radius).abs() < tol) {
            continue;
        }
        let around = done.iter().filter(|(o, _)| o.dist(c.center) < tol).count();
        done.push((c.center, c.radius));
        if c.radius * p.scale >= 1.5 {
            let (center, radius, text) = (p.sheet(c.center), c.radius * p.scale, page.language.number(format!("\u{D8}{}", format_length(2.0 * c.radius))));
            let angles = (0..4).map(|k| ways[(around + k) % 4]).chain(between);
            let tries = [5.0, 10.0, 16.0, 24.0, 34.0].into_iter().flat_map(|out| angles.clone().map(move |way| (out, way)));
            clearest(page, tries.map(|(out, way)| made(&|to| leader(to, center, radius, out, true, false, &text, way))));
        }
    }
}
