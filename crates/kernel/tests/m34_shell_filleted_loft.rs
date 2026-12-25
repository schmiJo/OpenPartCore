//! Shells of a loft from a rectangle to a circle with one of its edges rounded. The fillet narrows to nothing at the round
//! end. Every shell is held against distances to the outside's own triangles and a ray cast through them, worked out here.

use coreshape::profile::{Profile, Wire};
use coreshape::*;

fn at(z: f64) -> Frame {
    Frame { origin: v3(0.0, 0.0, z), ..Frame::WORLD }
}

/// A loft from a rectangle to a circle above it, and the edge that runs up from the rectangle's corner at +x and +y.
fn duct(w: f64, d: f64, r: f64, h: f64) -> (Body, usize) {
    let b = loft(&[(&Profile::new(Wire::rect_centered(w, d)), at(0.0)), (&Profile::new(Wire::circle(v2(0.0, 0.0), r)), at(h))], 1).unwrap();
    let e = (0..b.edges.len())
        .find(|&i| {
            let m = b.edges[i].eval_mid();
            m.z > 1.0 && m.z < h - 1.0 && m.x > 0.0 && m.y > 0.0
        })
        .unwrap();
    (b, e)
}

fn caps(b: &Body, slots: &[u32]) -> Vec<usize> {
    (0..b.faces.len()).filter(|&f| b.faces[f].tag.feature == 1 && slots.contains(&b.faces[f].tag.slot)).collect()
}

type Triangle = [Vec3; 3];

fn triangles(b: &Body, chord: f64) -> Vec<(usize, Triangle)> {
    let mesh = tessellate(b, &TessParams { chord, angle: 0.2 }).unwrap();
    mesh.triangles.iter().zip(&mesh.face_of_triangle).map(|(t, f)| (*f as usize, t.map(|i| mesh.positions[i as usize]))).collect()
}

/// How far a point is from a triangle.
fn from_triangle(p: Vec3, [a, b, c]: &Triangle) -> f64 {
    let (a, b, c) = (*a, *b, *c);
    let n = (b - a).cross(c - a);
    if n.norm() > 1e-12 {
        let inside = [(a, b), (b, c), (c, a)].iter().all(|(u, v)| (*v - *u).cross(p - *u).dot(n) >= 0.0);
        if inside {
            return ((p - a).dot(n) / n.norm()).abs();
        }
    }
    [(a, b), (b, c), (c, a)]
        .iter()
        .map(|(u, v)| {
            let along = *v - *u;
            let t = if along.norm2() > 0.0 { ((p - *u).dot(along) / along.norm2()).clamp(0.0, 1.0) } else { 0.0 };
            p.dist(*u + along * t)
        })
        .fold(f64::INFINITY, f64::min)
}

/// Whether a ray from a point crosses a closed mesh an odd number of times.
fn inside(p: Vec3, mesh: &[(usize, Triangle)]) -> bool {
    let dir = v3(0.5377, 0.2861, 0.7931).normalized();
    let crossed = mesh.iter().filter(|(_, [a, b, c])| {
        let (e1, e2) = (*b - *a, *c - *a);
        let h = dir.cross(e2);
        let det = e1.dot(h);
        if det.abs() < 1e-14 {
            return false;
        }
        let s = p - *a;
        let u = s.dot(h) / det;
        let q = s.cross(e1);
        let v = dir.dot(q) / det;
        u >= 0.0 && v >= 0.0 && u + v <= 1.0 && e2.dot(q) / det > 0.0
    });
    crossed.count() % 2 == 1
}

/// That the walls are as thick as they should be: every place of the cavity is that far from the outside, and every place
/// inside the part is in the wall or in the cavity by how far from the outside it is. An open face doesn't count, and
/// nor do places so near one that what's past it decides.
fn walls_are(part: &Body, open: &[usize], shelled: &Body, t: f64, h: f64, what: &str) {
    const CHORD: f64 = 0.004;
    let slack = 6.0 * CHORD;
    assert_eq!(validate(shelled).err(), None, "{what}");
    let outside = triangles(part, CHORD);
    let walls: Vec<Triangle> = outside.iter().filter(|(f, _)| !open.contains(f)).map(|x| x.1).collect();
    let off = |p: Vec3| walls.iter().map(|w| from_triangle(p, w)).fold(f64::INFINITY, f64::min);
    let (bottom, top) = (if open.len() > 1 { t } else { 0.0 }, if open.is_empty() { h } else { h - t });
    let made = triangles(shelled, CHORD);
    let cavity: Vec<Vec3> = made.iter().filter(|(f, _)| shelled.faces[*f].tag.feature == 3).map(|(_, [a, b, c])| (*a + *b + *c) / 3.0).filter(|p| p.z > bottom && p.z < top).collect();
    assert!(cavity.len() > 100, "{what}: only {} places to look at", cavity.len());
    for p in cavity.iter().step_by((cavity.len() / 400).max(1)) {
        let far = off(*p);
        assert!((far - t).abs() < slack, "{what}: the wall is {far} thick at {p:?}, not {t}");
    }
    let (around, n) = (part.aabb(), 11);
    let size = around.max - around.min;
    let (mut deep, mut shallow) = (0, 0);
    for k in 0..n * n * n {
        let share = |i: usize, by: f64| (i as f64 + by) / n as f64;
        let p = around.min + v3(size.x * share(k % n, 0.47), size.y * share(k / n % n, 0.53), size.z * share(k / n / n, 0.51));
        if !(p.z > bottom && p.z < top) || !inside(p, &outside) {
            continue;
        }
        let far = off(p);
        if (far - t).abs() < slack {
            continue;
        }
        *(if far > t { &mut deep } else { &mut shallow }) += 1;
        assert_eq!(inside(p, &made), far < t, "{what}: {p:?} is {far} from the outside");
    }
    assert!(deep > 100 && shallow > 5, "{what}: only {deep} and {shallow} places to look at");
}

/// Rounds the edge, hollows the part out, and checks its walls and its faces' names.
fn check(size: (f64, f64, f64, f64), r: f64, t: f64, slots: &[u32]) -> Body {
    let (b, e) = duct(size.0, size.1, size.2, size.3);
    let part = fillet(&b, &[e], r, 2).unwrap();
    let open = caps(&part, slots);
    assert_eq!(open.len(), slots.len());
    let what = format!("{size:?}, a fillet of {r}, walls of {t}, {} open", open.len());
    let shelled = shell(&part, &open, t, 3).unwrap_or_else(|why| panic!("{what}: {why}"));
    walls_are(&part, &open, &shelled, t, size.3, &what);
    // The cavity's fillet is named for the one outside, while there's any of it left.
    let rounded = part.faces.iter().find(|f| f.tag.feature == 2).unwrap();
    let from = if rounded.origin.between.is_empty() { vec![rounded.tag] } else { rounded.origin.between.clone() };
    let within = shelled.faces.iter().filter(|f| f.tag.feature == 3 && f.tag.slot == rounded.tag.slot && f.origin.between == from).count();
    assert_eq!(within, usize::from(r > t), "{what}: the cavity's own fillet");
    shelled
}

const TOP: u32 = build::SLOT_END_CAP;
const BOTTOM: u32 = build::SLOT_START_CAP;

#[test]
fn a_fillet_bigger_than_the_walls_keeps_what_is_left_of_it_inside() {
    check((40.0, 40.0, 15.0, 40.0), 2.0, 1.0, &[]);
    check((40.0, 40.0, 15.0, 40.0), 4.0, 1.5, &[TOP]);
    check((60.0, 40.0, 15.0, 50.0), 4.0, 3.0, &[BOTTOM, TOP]);
    check((80.0, 30.0, 20.0, 40.0), 4.0, 1.0, &[TOP]);
}

#[test]
fn a_fillet_smaller_than_the_walls_leaves_a_sharp_corner_inside() {
    check((40.0, 40.0, 15.0, 40.0), 1.0, 1.5, &[]);
    check((60.0, 40.0, 15.0, 50.0), 2.0, 3.0, &[BOTTOM, TOP]);
}

/// The walls of a cavity pass its open face on their way out, nearer to it than it moves.
#[test]
fn a_cavity_may_come_near_the_face_it_opens_through() {
    check((60.0, 40.0, 15.0, 50.0), 1.0, 3.0, &[TOP]);
}

/// A rim rounded into the face to open leaves the wall no edge to end at. The refusal says to shell first, which works.
#[test]
fn opening_a_face_with_a_rounded_rim_says_to_shell_first() {
    let (b, _) = duct(40.0, 40.0, 15.0, 40.0);
    let rim = |b: &Body| {
        (0..b.edges.len())
            .find(|&i| {
                let m = b.edges[i].eval_mid();
                m.z.abs() < 1e-9 && m.x > 19.9 && m.y.abs() < 1.0
            })
            .unwrap()
    };
    for (r, t) in [(1.0, 1.5), (2.0, 3.0)] {
        let part = fillet(&b, &[rim(&b)], r, 2).unwrap();
        let why = shell(&part, &caps(&part, &[BOTTOM]), t, 3).unwrap_err().to_string();
        assert!(why.contains("shell the part first, and round that edge afterwards, by less than the wall's thickness"), "{why}");
        let shelled = shell(&b, &caps(&b, &[BOTTOM]), t, 3).unwrap();
        let done = fillet(&shelled, &[rim(&shelled)], r, 4).unwrap();
        assert_eq!(validate(&done).err(), None);
        assert!(mass_properties(&done).volume < mass_properties(&shelled).volume);
    }
}
