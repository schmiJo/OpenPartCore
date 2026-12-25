//! The hole tables: what a screw's or a pipe's size makes of a hole. Every number is from a standard or a table of one,
//! and docs/KNOWN_LIMITS.md says where each was read. Metric ones are in millimetres, and so are ISO 2306's tap drills for
//! inch threads; the rest of an inch size's are in inches, as printed.

use crate::{up_to, Error, Result};

const INCH: f64 = 25.4;

/// A metric screw size's numbers, in millimetres, each from the standard named, as checked on 2026-11-22.
struct Metric {
    name: &'static str,
    major: f64,
    /// The coarse pitch, ISO 261, as ISO 2306's table 1 lists it.
    pitch: f64,
    /// Tap drills, ISO 2306 (table 7): for each pitch it lists for the size, coarse and fine, the drill. The coarse
    /// one is the major diameter less the pitch; some fine ones are rounded to a drill that's made.
    drills: &'static [(f64, f64)],
    /// Clearance holes, ISO 273: fine, medium and coarse.
    clearance: [f64; 3],
    /// A counterbore for an ISO 4762 socket head cap screw with no washer, DIN 974-1's series 1.
    cbore: f64,
    /// What a counterbore's depth adds to an ISO 4762 head's height, which is the major diameter, so the head sits
    /// just under the face: the allowance DIN 974-1 recommends. The standard leaves the depth to the designer.
    allowance: f64,
    /// A 90 degree countersink for an ISO 10642 countersunk socket head, DIN 74 form F. It's a little wider than the
    /// head, so the head sits just under the face.
    csink: Option<f64>,
}

#[allow(clippy::too_many_arguments)]
const fn metric(name: &'static str, major: f64, pitch: f64, drills: &'static [(f64, f64)], clearance: [f64; 3], cbore: f64, allowance: f64, csink: Option<f64>) -> Metric {
    Metric { name, major, pitch, drills, clearance, cbore, allowance, csink }
}

const METRIC: [Metric; 16] = [
    metric("M1.6", 1.6, 0.35, &[(0.35, 1.25)], [1.7, 1.8, 2.0], 3.5, 0.4, None),
    metric("M2", 2.0, 0.4, &[(0.4, 1.6)], [2.2, 2.4, 2.6], 4.4, 0.4, None),
    metric("M2.5", 2.5, 0.45, &[(0.45, 2.05), (0.35, 2.15)], [2.7, 2.9, 3.1], 5.5, 0.4, None),
    metric("M3", 3.0, 0.5, &[(0.5, 2.5), (0.35, 2.65)], [3.2, 3.4, 3.6], 6.5, 0.4, Some(6.94)),
    metric("M4", 4.0, 0.7, &[(0.7, 3.3), (0.5, 3.5)], [4.3, 4.5, 4.8], 8.0, 0.4, Some(9.18)),
    metric("M5", 5.0, 0.8, &[(0.8, 4.2), (0.5, 4.5)], [5.3, 5.5, 5.8], 10.0, 0.4, Some(11.47)),
    metric("M6", 6.0, 1.0, &[(1.0, 5.0), (0.75, 5.2)], [6.4, 6.6, 7.0], 11.0, 0.4, Some(13.71)),
    metric("M8", 8.0, 1.25, &[(1.25, 6.8), (1.0, 7.0), (0.75, 7.2)], [8.4, 9.0, 10.0], 15.0, 0.6, Some(18.25)),
    metric("M10", 10.0, 1.5, &[(1.5, 8.5), (1.25, 8.8), (1.0, 9.0), (0.75, 9.2)], [10.5, 11.0, 12.0], 18.0, 0.6, Some(22.73)),
    metric("M12", 12.0, 1.75, &[(1.75, 10.2), (1.5, 10.5), (1.25, 10.8), (1.0, 11.0)], [13.0, 13.5, 14.5], 20.0, 0.6, Some(27.21)),
    metric("M14", 14.0, 2.0, &[(2.0, 12.0), (1.5, 12.5), (1.25, 12.8), (1.0, 13.0)], [15.0, 15.5, 16.5], 24.0, 0.6, Some(31.19)),
    metric("M16", 16.0, 2.0, &[(2.0, 14.0), (1.5, 14.5), (1.0, 15.0)], [17.0, 17.5, 18.5], 26.0, 0.6, Some(33.99)),
    metric("M20", 20.0, 2.5, &[(2.5, 17.5), (2.0, 18.0), (1.5, 18.5), (1.0, 19.0)], [21.0, 22.0, 24.0], 33.0, 0.6, Some(40.71)),
    metric("M24", 24.0, 3.0, &[(3.0, 21.0), (2.0, 22.0), (1.5, 22.5), (1.0, 23.0)], [25.0, 26.0, 28.0], 40.0, 0.8, None),
    metric("M30", 30.0, 3.5, &[(3.5, 26.5), (3.0, 27.0), (2.0, 28.0), (1.5, 28.5), (1.0, 29.0)], [31.0, 33.0, 35.0], 50.0, 1.0, None),
    metric("M36", 36.0, 4.0, &[(4.0, 32.0), (3.0, 33.0), (2.0, 34.0), (1.5, 34.5)], [37.0, 39.0, 42.0], 58.0, 1.0, None),
];

/// An inch screw size's numbers: in inches, but for the tap drills, as checked on 2026-12-23.
struct Inch {
    name: &'static str,
    major: f64,
    /// Clearance holes, ASME B18.2.8's least diameters: close, normal and loose.
    clearance: Option<[f64; 3]>,
    /// A counterbore for an ASME B18.3 socket head cap screw. It's as deep as the head is high, which is the major diameter.
    cbore: Option<f64>,
    /// An 82 degree countersink, as wide as an ASME B18.3 flat countersunk socket head's sharp corner at its widest.
    csink: Option<f64>,
    /// Threads per inch and ISO 2306's tap drill in millimetres (tables 3 and 4), for the coarse thread and the fine.
    unc: Option<(f64, f64)>,
    unf: Option<(f64, f64)>,
}

#[allow(clippy::too_many_arguments)]
const fn inch(name: &'static str, major: f64, clearance: Option<[f64; 3]>, cbore: Option<f64>, csink: Option<f64>, unc: Option<(f64, f64)>, unf: Option<(f64, f64)>) -> Inch {
    Inch { name, major, clearance, cbore, csink, unc, unf }
}

#[rustfmt::skip]
const INCHES: [Inch; 26] = [
    inch("#0", 0.060, Some([0.067, 0.076, 0.094]), None, Some(0.138), None, Some((80.0, 1.25))),
    inch("#1", 0.073, None, None, Some(0.168), Some((64.0, 1.55)), Some((72.0, 1.55))),
    inch("#2", 0.086, Some([0.094, 0.102, 0.116]), Some(3.0 / 16.0), Some(0.197), Some((56.0, 1.85)), Some((64.0, 1.90))),
    inch("#3", 0.099, None, Some(7.0 / 32.0), Some(0.226), Some((48.0, 2.10)), Some((56.0, 2.15))),
    inch("#4", 0.112, Some([0.120, 0.128, 0.144]), Some(7.0 / 32.0), Some(0.255), Some((40.0, 2.35)), Some((48.0, 2.40))),
    inch("#5", 0.125, Some([0.141, 0.156, 0.172]), Some(1.0 / 4.0), Some(0.281), Some((40.0, 2.65)), Some((44.0, 2.70))),
    inch("#6", 0.138, Some([0.154, 0.170, 0.185]), Some(9.0 / 32.0), Some(0.307), Some((32.0, 2.85)), Some((40.0, 2.95))),
    inch("#8", 0.164, Some([0.180, 0.196, 0.213]), Some(5.0 / 16.0), Some(0.359), Some((32.0, 3.50)), Some((36.0, 3.50))),
    inch("#10", 0.190, Some([0.206, 0.221, 0.238]), Some(3.0 / 8.0), Some(0.411), Some((24.0, 3.90)), Some((32.0, 4.10))),
    inch("#12", 0.216, None, None, None, Some((24.0, 4.50)), Some((28.0, 4.70))),
    inch("1/4", 0.25, Some([0.266, 0.281, 0.297]), Some(7.0 / 16.0), Some(0.531), Some((20.0, 5.10)), Some((28.0, 5.50))),
    inch("5/16", 0.3125, Some([0.328, 0.344, 0.359]), Some(17.0 / 32.0), Some(0.656), Some((18.0, 6.60)), Some((24.0, 6.90))),
    inch("3/8", 0.375, Some([0.391, 0.406, 0.422]), Some(5.0 / 8.0), Some(0.781), Some((16.0, 8.00)), Some((24.0, 8.50))),
    inch("7/16", 0.4375, Some([0.453, 0.469, 0.484]), Some(23.0 / 32.0), Some(0.844), Some((14.0, 9.40)), Some((20.0, 9.90))),
    inch("1/2", 0.5, Some([0.531, 0.562, 0.609]), Some(13.0 / 16.0), Some(0.938), Some((13.0, 10.80)), Some((20.0, 11.50))),
    inch("9/16", 0.5625, None, None, None, Some((12.0, 12.20)), Some((18.0, 12.90))),
    inch("5/8", 0.625, Some([0.656, 0.688, 0.734]), Some(1.0), Some(1.188), Some((11.0, 13.50)), Some((18.0, 14.50))),
    inch("3/4", 0.75, Some([0.781, 0.812, 0.906]), Some(1.1875), Some(1.438), Some((10.0, 16.50)), Some((16.0, 17.50))),
    inch("7/8", 0.875, Some([0.906, 0.938, 1.031]), Some(1.375), Some(1.688), Some((9.0, 19.50)), Some((14.0, 20.40))),
    inch("1", 1.0, Some([1.031, 1.094, 1.156]), Some(1.625), Some(1.938), Some((8.0, 22.25)), Some((12.0, 23.25))),
    inch("1 1/8", 1.125, Some([1.156, 1.219, 1.312]), None, Some(2.188), Some((7.0, 25.00)), Some((12.0, 26.50))),
    inch("1 1/4", 1.25, Some([1.281, 1.344, 1.438]), None, Some(2.438), Some((7.0, 28.00)), Some((12.0, 29.50))),
    inch("1 3/8", 1.375, Some([1.438, 1.500, 1.609]), None, Some(2.688), Some((6.0, 30.75)), Some((12.0, 32.75))),
    inch("1 1/2", 1.5, Some([1.562, 1.625, 1.734]), None, Some(2.938), Some((6.0, 34.00)), Some((12.0, 36.00))),
    inch("1 3/4", 1.75, None, None, None, Some((5.0, 39.50)), None),
    inch("2", 2.0, None, None, None, Some((4.5, 45.00)), None),
];

/// An American taper pipe thread, ASME B1.20.1: its size, the pipe's outside diameter in inches, its threads per inch, and
/// the drill for tapping it without reaming it first, in inches.
const NPT: [(&str, f64, f64, f64); 13] = [
    // Letter drill R.
    ("1/8 NPT", 0.405, 27.0, 0.339),
    ("1/4 NPT", 0.540, 18.0, 7.0 / 16.0),
    ("3/8 NPT", 0.675, 18.0, 37.0 / 64.0),
    ("1/2 NPT", 0.840, 14.0, 23.0 / 32.0),
    ("3/4 NPT", 1.050, 14.0, 59.0 / 64.0),
    ("1 NPT", 1.315, 11.5, 1.0 + 5.0 / 32.0),
    ("1 1/4 NPT", 1.660, 11.5, 1.5),
    ("1 1/2 NPT", 1.900, 11.5, 1.0 + 47.0 / 64.0),
    ("2 NPT", 2.375, 11.5, 2.0 + 7.0 / 32.0),
    ("2 1/2 NPT", 2.875, 8.0, 2.625),
    ("3 NPT", 3.5, 8.0, 3.25),
    ("3 1/2 NPT", 4.0, 8.0, 3.75),
    ("4 NPT", 4.5, 8.0, 4.25),
];

/// Whitworth pipe threads: the size, the thread's major diameter in millimetres, its threads per inch, and ISO 2306's tap
/// drills for ISO 228's parallel G thread (table 5) and for ISO 7's (table 6), whose limits are its parallel Rp thread's.
const WHITWORTH: [(&str, f64, f64, f64, Option<(&str, f64)>); 12] = [
    ("G 1/8", 9.728, 28.0, 8.80, Some(("Rp 1/8", 8.60))),
    ("G 1/4", 13.157, 19.0, 11.80, Some(("Rp 1/4", 11.50))),
    ("G 3/8", 16.662, 19.0, 15.25, Some(("Rp 3/8", 15.00))),
    ("G 1/2", 20.955, 14.0, 19.00, Some(("Rp 1/2", 18.50))),
    ("G 5/8", 22.911, 14.0, 21.00, None),
    ("G 3/4", 26.441, 14.0, 24.50, Some(("Rp 3/4", 24.00))),
    ("G 7/8", 30.201, 14.0, 28.25, None),
    ("G 1", 33.249, 11.0, 30.75, Some(("Rp 1", 30.25))),
    ("G 1 1/4", 41.910, 11.0, 39.50, Some(("Rp 1 1/4", 39.00))),
    ("G 1 1/2", 47.803, 11.0, 45.00, Some(("Rp 1 1/2", 45.00))),
    ("G 1 3/4", 53.746, 11.0, 51.00, None),
    ("G 2", 59.614, 11.0, 57.00, Some(("Rp 2", 56.50))),
];

/// What a size's name says, in millimetres.
pub(super) struct Found {
    /// The size as a callout says it: `M6`, `#10`, `1/4 in`.
    pub name: String,
    pub major: f64,
    /// Close, normal and loose.
    pub clearance: Option<[f64; 3]>,
    /// How wide and how deep.
    pub cbore: Option<(f64, f64)>,
    pub csink: Option<f64>,
    /// The countersink's included angle in degrees, if nothing else is said.
    pub csink_angle: f64,
    /// Whether it's a pipe thread, which only a tapped hole has.
    pub pipe: bool,
    threads: Threads,
}

enum Threads {
    /// A metric size's, at any pitch.
    Metric(&'static Metric),
    /// The one its name says, or an inch size's coarse one, or fine if that's all it has.
    One(Thread),
}

/// A thread to tap.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Thread {
    /// What it's called, with its pitch: `M6×1`, `1/4-20 UNC`, `G 1/4`.
    pub words: String,
    /// The same, but for a metric one's pitch, which is said apart: `M6`.
    pub size: String,
    pub pitch: f64,
    pub drill: f64,
    pub note: Option<String>,
}

impl Found {
    /// The thread at a pitch, or at the usual one.
    pub fn thread(&self, pitch: Option<f64>) -> Result<Thread> {
        match &self.threads {
            Threads::One(t) => match pitch {
                None => Ok(t.clone()),
                Some(_) => Err(Error::InvalidInput(format!("{}'s pitch is in its name, as in 1/4-20 UNC and 1/4-28 UNF: it can't be given apart", t.words))),
            },
            Threads::Metric(s) => {
                let pitch = pitch.unwrap_or(s.pitch);
                if !(pitch >= 0.1 && pitch < s.major / 2.0) {
                    return Err(Error::InvalidInput(format!("{}'s thread can't have a pitch of {pitch}", s.name)));
                }
                // A fine pitch takes a bigger drill. A pitch ISO 2306 doesn't list for the size is drilled at the
                // major diameter less the pitch, as the ones it lists nearly all are.
                let listed = s.drills.iter().find(|(p, _)| (p - pitch).abs() < 1e-9).map(|(_, d)| *d);
                let drill = listed.unwrap_or(s.major - pitch);
                let note = listed
                    .is_none()
                    .then(|| format!("ISO 2306 lists no tap drill for {}×{}: it's drilled at the major diameter less the pitch, {}", s.name, up_to::short(pitch), up_to::short(drill)));
                Ok(Thread { words: format!("{}×{}", s.name, up_to::short(pitch)), size: s.name.to_string(), pitch, drill, note })
            }
        }
    }
}

/// The sizes the tables know: metric, then inch, then pipe threads, each smallest first.
pub fn hole_sizes() -> Vec<&'static str> {
    let mut out: Vec<&'static str> = METRIC.iter().map(|s| s.name).collect();
    out.extend(INCHES.iter().map(|s| s.name));
    out.extend(NPT.iter().map(|s| s.0));
    out.extend(WHITWORTH.iter().map(|s| s.0));
    out.extend(WHITWORTH.iter().filter_map(|s| s.4).map(|s| s.0));
    out
}

/// Threads per inch as they're written: 20, 11.5, 4.5.
fn per_inch(tpi: f64) -> String {
    up_to::short(tpi)
}

/// What's left of `text` after a size, which can have a hyphen where its name has a space: `1-1/4`.
fn after<'a>(text: &'a str, size: &str) -> Option<&'a str> {
    text.strip_prefix(size).or_else(|| text.strip_prefix(size.replace(' ', "-").as_str()))
}

/// Whether what follows a size says these threads per inch, or nothing.
fn says(rest: &str, tpi: f64) -> bool {
    let rest = rest.trim();
    rest.is_empty() || rest.strip_prefix('-').is_some_and(|n| n.trim() == per_inch(tpi) || (tpi.fract() == 0.5 && n.trim() == format!("{} 1/2", tpi.trunc())))
}

fn pipe(words: String, major: f64, tpi: f64, drill: f64) -> Found {
    let thread = Thread { size: words.clone(), words: words.clone(), pitch: INCH / tpi, drill, note: None };
    Found { name: words, major, clearance: None, cbore: None, csink: None, csink_angle: 90.0, pipe: true, threads: Threads::One(thread) }
}

/// The size a name says: `M6`; `#10`, `1/4`, `1/4-28` or `1/4-20 UNC`; `1/4 NPT` or `1/4-18 NPT`; `G 1/4` or `Rp 1/4`.
pub(super) fn find(name: &str) -> Result<Found> {
    find_in(name).ok_or_else(|| {
        Error::InvalidInput(format!(
            "\"{name}\" isn't a size the hole tables know: they're {}; inch sizes #0 to 2, as #10, 1/4 or 1 1/4, with a thread as 1/4-20 UNC or 1/4-28 UNF; and pipe threads as 1/4 NPT, G 1/4 or Rp 1/4",
            METRIC.iter().map(|s| s.name).collect::<Vec<_>>().join(", ")
        ))
    })
}

/// The metric size of a screw this wide, in millimetres.
pub(super) fn find_metric(diameter: f64) -> Result<Found> {
    if let Some(s) = METRIC.iter().find(|s| (s.major - diameter).abs() < 1e-6) {
        return find(s.name);
    }
    let below = METRIC.iter().rev().find(|s| s.major < diameter).map(|s| s.name);
    let above = METRIC.iter().find(|s| s.major > diameter).map(|s| s.name);
    let near = match (below, above) {
        (Some(a), Some(b)) => format!("the nearest are {a} and {b}"),
        (Some(a), None) => format!("the largest is {a}"),
        (None, b) => format!("the smallest is {}", b.unwrap_or(METRIC[0].name)),
    };
    Err(Error::InvalidInput(format!("a hole's \"metric\" size comes to {}, and the tables have no M{}: {near}", up_to::short(diameter), up_to::short(diameter))))
}

fn find_in(name: &str) -> Option<Found> {
    let text = name.trim().to_ascii_uppercase();
    if let Some(s) = METRIC.iter().find(|s| s.name == text) {
        return Some(Found {
            name: s.name.to_string(),
            major: s.major,
            clearance: Some(s.clearance),
            cbore: Some((s.cbore, s.major + s.allowance)),
            csink: s.csink,
            csink_angle: 90.0,
            pipe: false,
            threads: Threads::Metric(s),
        });
    }
    if let Some(rest) = text.strip_suffix("NPT") {
        let (size, od, tpi, drill) = NPT.iter().map(|s| (s.0.trim_end_matches(" NPT"), s.1, s.2, s.3)).find(|s| after(rest.trim(), s.0).is_some_and(|r| says(r, s.2)))?;
        return Some(pipe(format!("{size}-{} NPT", per_inch(tpi)), od * INCH, tpi, drill * INCH));
    }
    if let Some(rest) = text.strip_prefix("RP") {
        let ((name, drill), s) = WHITWORTH.iter().filter_map(|s| Some((s.4?, s))).find(|((name, _), _)| after(rest.trim(), &name[3..]) == Some(""))?;
        return Some(pipe(name.to_string(), s.1, s.2, drill));
    }
    if let Some(rest) = text.strip_prefix('G') {
        let s = WHITWORTH.iter().find(|s| after(rest.trim(), &s.0[2..]) == Some(""))?;
        return Some(pipe(s.0.to_string(), s.1, s.2, s.3));
    }
    let (rest, series) = match (text.strip_suffix("UNC"), text.strip_suffix("UNF")) {
        (Some(rest), _) => (rest, Some("UNC")),
        (_, Some(rest)) => (rest, Some("UNF")),
        _ => (text.as_str(), None),
    };
    let rest = rest.trim();
    // The coarse thread first, unless the fine one is asked for by name or by its threads per inch.
    for s in &INCHES {
        let Some(left) = after(rest, s.name) else { continue };
        for (which, thread) in [("UNC", s.unc), ("UNF", s.unf)] {
            let Some((tpi, drill)) = thread else { continue };
            if series.is_some_and(|asked| asked != which) || !says(left, tpi) {
                continue;
            }
            let words = format!("{}-{} {which}", s.name, per_inch(tpi));
            return Some(Found {
                name: if s.name.starts_with('#') { s.name.to_string() } else { format!("{} in", s.name) },
                major: s.major * INCH,
                clearance: s.clearance.map(|c| c.map(|x| x * INCH)),
                cbore: s.cbore.map(|d| (d * INCH, s.major * INCH)),
                csink: s.csink.map(|d| d * INCH),
                csink_angle: 82.0,
                pipe: false,
                threads: Threads::One(Thread { size: words.clone(), words, pitch: INCH / tpi, drill, note: None }),
            });
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every tap drill sits between the thread's least minor diameter and its major diameter, near the former, every
    /// clearance hole is wider than its screw and grows with the fit, and every counterbore and countersink is wider than
    /// the loosest hole. A digit typed wrong in a table shows here.
    #[test]
    fn the_tables_hang_together() {
        let sizes = hole_sizes();
        assert_eq!(sizes.len(), 16 + 26 + 13 + 12 + 9);
        let mut last = 0.0;
        for name in &sizes {
            let s = find(name).unwrap_or_else(|e| panic!("{name}: {e}"));
            if ["M1.6", "#0", "1/8 NPT", "G 1/8", "Rp 1/8"].contains(name) {
                last = 0.0;
            }
            assert!(s.major > last, "{name}: {} after {last}", s.major);
            last = s.major;
            let mut threads = vec![s.thread(None).unwrap()];
            if let Threads::Metric(m) = &s.threads {
                threads.extend(m.drills.iter().map(|(p, _)| s.thread(Some(*p)).unwrap()));
            }
            if let Ok(fine) = find(&format!("{name} UNF")) {
                threads.push(fine.thread(None).unwrap());
            }
            for t in threads {
                // How much of the thread's height the drill leaves: 5/8 of the sharp height is 1.0825 pitches on the
                // diameter. A Whitworth one is 1.2807 pitches high. A taper one is measured at the pipe's end, where its thread is
                // already narrower, so it's only loosely held.
                let full = if s.pipe { 1.2807 } else { 1.0825 };
                let left = (s.major - t.drill) / (full * t.pitch);
                let (lo, hi) = if t.words.ends_with("NPT") { (0.9, 1.6) } else { (0.65, 1.07) };
                assert!(left > lo && left < hi, "{name}: {t:?} leaves {left} of its thread");
            }
            if let Some([close, normal, loose]) = s.clearance {
                assert!(s.major < close && close < normal && normal < loose && loose < 1.0 + s.major * 1.6, "{name}");
                assert!(s.cbore.is_none_or(|(d, depth)| d > loose && d > s.major * 1.5 && d < s.major * 2.3 && depth >= s.major), "{name}");
                assert!(s.csink.is_none_or(|d| d > loose && d < s.major * 2.4), "{name}: {:?}", s.csink);
            }
        }
    }

    #[test]
    fn a_size_is_found_however_its_written() {
        let words = |name: &str| find(name).ok().map(|s| s.thread(None).unwrap().words);
        for (name, want) in [
            ("m6", "M6×1"),
            ("1/4", "1/4-20 UNC"),
            (" 1/4-20 ", "1/4-20 UNC"),
            ("1/4-28", "1/4-28 UNF"),
            ("1/4 unf", "1/4-28 UNF"),
            ("#0", "#0-80 UNF"),
            ("#1", "#1-64 UNC"),
            ("#10-32 UNF", "#10-32 UNF"),
            ("1", "1-8 UNC"),
            ("1-12", "1-12 UNF"),
            ("1-1/4", "1 1/4-7 UNC"),
            ("1 1/4-12 UNF", "1 1/4-12 UNF"),
            ("2-4 1/2 UNC", "2-4.5 UNC"),
            ("2-4.5", "2-4.5 UNC"),
            ("1/4 NPT", "1/4-18 NPT"),
            ("1/4-18 NPT", "1/4-18 NPT"),
            ("1-1/4 npt", "1 1/4-11.5 NPT"),
            ("G1/4", "G 1/4"),
            ("G 1 1/4", "G 1 1/4"),
            ("Rp1/2", "Rp 1/2"),
        ] {
            assert_eq!(words(name).as_deref(), Some(want), "{name}");
        }
        for name in ["", "M7", "1/4-27", "1/4-20 UNF", "#7", "1/16 NPT", "1/4-20 NPT", "Rp 5/8", "Rc 1/4", "G", "1/4 NPTF", "2 UNF", "1 1/4 1/2"] {
            assert_eq!(words(name), None, "{name}");
        }
    }
}
