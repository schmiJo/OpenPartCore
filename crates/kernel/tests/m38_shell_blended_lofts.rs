//! Shells and offsets of lofted grips joined to other parts, with the joints rounded. Every wall is held against distances to
//! the outside's own triangles and a ray cast through them, worked out here.

use coreshape::boolean::{subtract, union};
use coreshape::profile::{PathBuilder, Profile};
use coreshape::spline::Spline;
use coreshape::surface::Surface;
use coreshape::*;
use std::f64::consts::TAU;

const BAR: u32 = 1;
const GRIP: u32 = 3;
const TOP: u32 = 5;
const BLEND: u32 = 4;
const SHELL: u32 = 9;

fn oval(a: f64, b: f64) -> Profile {
    let round = Spline::ellipse_arc(Vec3::ZERO, Vec3::X, Vec3::Y, a, b, 0.0, TAU).unwrap();
    Profile::new(PathBuilder::new(v2(a, 0.0)).spline_to(round).close())
}

/// Ovals up a grip that leans over a little more the higher it goes.
fn grip(low: f64, lean: f64) -> Body {
    let at = |y: f64, z: f64, a: f64| Frame::from_z(v3(0.0, y, z), v3(0.0, -a.sin(), a.cos()));
    let list = [(oval(15.0, 18.0), at(4.0 * lean, low, 0.05 * lean)), (oval(16.0, 20.0), at(2.0 * lean, low + 45.0, 0.1 * lean)), (oval(15.0, 17.0), at(-4.0 * lean, low + 85.0, 0.15 * lean))];
    loft(&list.iter().map(|(p, f)| (p, *f)).collect::<Vec<_>>(), GRIP).unwrap()
}

/// The edges between the faces of two features.
fn joints(b: &Body, one: u32, other: u32) -> Vec<usize> {
    let uses = b.edge_uses();
    (0..b.edges.len())
        .filter(|&e| {
            let of: Vec<u32> = uses[e].iter().map(|u| b.faces[u.0].tag.feature).collect();
            of.contains(&one) && of.contains(&other)
        })
        .collect()
}

/// A grip standing on a bar that runs across under it.
fn on_a_bar() -> Body {
    let bar = cylinder(&Frame::new(v3(0.0, -45.0, 0.0), Vec3::Y, Vec3::X), 21.0, 90.0, BAR).unwrap();
    union(&grip(5.0, 0.0), &bar).unwrap()
}

/// A leaning grip on a flat foot with rounded corners, whose sides are cut off partway along where it goes into the foot.
fn on_a_foot() -> Body {
    let foot = box_solid(&Frame { origin: v3(-30.0, -25.0, -20.0), ..Frame::WORLD }, 60.0, 50.0, 20.0, BAR).unwrap();
    let corners: Vec<usize> = (0..foot.edges.len()).filter(|&e| (foot.edges[e].eval_mid().z + 10.0).abs() < 1e-9).collect();
    union(&fillet(&foot, &corners, 8.0, 2).unwrap(), &grip(-7.0, 1.0)).unwrap()
}

fn handle(tilt: f64, r: f64) -> Body {
    const BEND: f64 = 0.17;
    let round = 100.0 / BEND;
    let at = |t: f64| {
        let a: f64 = tilt - BEND * t;
        Frame::from_z(v3(0.0, round * (a.cos() - tilt.cos()), round * (tilt.sin() - a.sin()) - 7.0), v3(0.0, -a.sin(), a.cos()))
    };
    let list = [(14.5, 18.0, 0.0), (14.0, 17.5, 0.2), (16.0, 20.5, 0.45), (15.5, 19.0, 0.7), (16.0, 19.0, 1.0)].map(|(a, b, t)| (oval(a, b), at(t)));
    let grip = loft(&list.iter().map(|(p, f)| (p, *f)).collect::<Vec<_>>(), GRIP).unwrap();
    let foot = box_solid(&Frame { origin: v3(-30.0, -35.0, -20.0), ..Frame::WORLD }, 60.0, 70.0, 20.0, BAR).unwrap();
    let bar = cylinder(&Frame::new(v3(0.0, -90.0, grip.aabb().max.z - 3.0), Vec3::Y, Vec3::X), 22.0, 150.0, TOP).unwrap();
    let rims: Vec<usize> = (0..bar.edges.len()).filter(|&e| bar.edges[e].v0 == bar.edges[e].v1).collect();
    let bar = fillet(&bar, &rims, 5.0, TOP + 1).unwrap();
    let part = union(&union(&foot, &grip).unwrap(), &bar).unwrap();
    fillet(&part, &joints(&part, TOP, GRIP), r, BLEND).unwrap()
}

fn blended(b: &Body, r: f64) -> Body {
    let edges = joints(b, BAR, GRIP);
    assert!(!edges.is_empty());
    fillet(b, &edges, r, BLEND).unwrap()
}

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

type Triangle = [Vec3; 3];

fn triangles(b: &Body, chord: f64) -> Vec<(usize, Triangle)> {
    let mesh = tessellate(b, &TessParams { chord, angle: 0.3 }).unwrap();
    assert_eq!(mesh.open_edge_count(), 0);
    mesh.triangles.iter().zip(&mesh.face_of_triangle).map(|(t, f)| (*f as usize, t.map(|i| mesh.positions[i as usize]))).collect()
}

fn from_triangle(p: Vec3, [a, b, c]: &Triangle) -> f64 {
    let (a, b, c) = (*a, *b, *c);
    let n = (b - a).cross(c - a);
    if n.norm() > 1e-12 && [(a, b), (b, c), (c, a)].iter().all(|(u, v)| (*v - *u).cross(p - *u).dot(n) >= 0.0) {
        return ((p - a).dot(n) / n.norm()).abs();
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

/// That a closed shell's walls are as thick as they should be: every place of the cavity's surface is that far from the
/// outside, and every place in the part is in the wall or in the cavity by how far from the outside it is. Where the outside
/// has a sharp corner going in, the cavity's own is sharp too, and so up to `reach` times as far from it.
fn walls_are(part: &Body, t: f64, reach: f64, what: &str) {
    const CHORD: f64 = 0.04;
    let slack = 3.0 * CHORD;
    let shelled = shell(part, &[], t, SHELL).unwrap_or_else(|why| panic!("{what}: {why}"));
    assert_eq!(validate(&shelled).err(), None, "{what}");
    assert_eq!(shelled.shells.len(), 2, "{what}");
    let outside = triangles(part, CHORD);
    let off = |p: Vec3| outside.iter().map(|(_, w)| from_triangle(p, w)).fold(f64::INFINITY, f64::min);
    let made = triangles(&shelled, CHORD);
    let cavity: Vec<&(usize, Triangle)> = made.iter().filter(|(f, _)| shelled.faces[*f].tag.feature == SHELL).collect();
    assert!(cavity.len() > 500, "{what}: only {} places to look at", cavity.len());
    for (f, [a, b, c]) in cavity.iter().step_by((cavity.len() / 500).max(1)) {
        let p = (*a + *b + *c) / 3.0;
        let far = off(p);
        assert!(far > t - slack && far < t * reach + slack, "{what}: the wall is {far} thick at {p:?} on {:?}, not {t}", shelled.faces[*f].tag);
    }
    let (around, n) = (part.aabb(), 11);
    let size = around.max - around.min;
    let (mut deep, mut shallow) = (0, 0);
    for k in 0..n * n * n {
        let share = |i: usize, by: f64| (i as f64 + by) / n as f64;
        let p = around.min + v3(size.x * share(k % n, 0.47), size.y * share(k / n % n, 0.53), size.z * share(k / n / n, 0.51));
        if !inside(p, &outside) {
            continue;
        }
        let far = off(p);
        if far > t - slack && far < t * reach + slack {
            continue;
        }
        *(if far > t { &mut deep } else { &mut shallow }) += 1;
        assert_eq!(inside(p, &made), far < t, "{what}: {p:?} is {far} from the outside");
    }
    assert!(deep > 100 && shallow > 5, "{what}: only {deep} and {shallow} places to look at");
    // What's left and what's taken out make up the part.
    let (whole, cavity, left) = (volume(part), volume(&offset(part, -t).unwrap()), volume(&shelled));
    assert!((whole - cavity - left).abs() < 1e-7 * whole, "{what}: {whole} less {cavity} isn't {left}");
}

/// The blend's sides are on the grip and the bar to within its fit, and level with them to about 2e-6, which counted as a
/// sharp edge between surfaces that hardly cross.
#[test]
fn a_grip_blended_into_a_bar_is_hollowed() {
    let bar = on_a_bar();
    walls_are(&blended(&bar, 9.0), 2.0, 1.0, "a blend of 9");
    walls_are(&blended(&bar, 4.0), 3.0, 1.0, "a blend of 4");
}

/// Without a blend the seams between the grip's sides stop at the bar. Inside they go on further, bent as they are.
#[test]
fn a_grip_on_a_bar_is_hollowed_with_a_sharp_joint() {
    walls_are(&on_a_bar(), 2.0, 1.45, "a sharp joint");
}

#[test]
fn a_grip_on_a_foot_is_hollowed() {
    let foot = on_a_foot();
    walls_are(&foot, 2.0, 1.6, "a sharp joint");
    walls_are(&blended(&foot, 2.0), 2.0, 1.0, "a blend of 2");
}

/// Both at once: a grip bent round a circle, from a foot up to a bar with rounded ends, blended into the bar. The blend is
/// level with the grip where the seams end, so it can't say how far they go. And its edges cross the lines where the grip's
/// sides change how they bend, which takes points far closer together there than anywhere else.
#[test]
fn a_handle_of_three_parts_is_hollowed() {
    for (tilt, r, t) in [(0.12, 10.0, 1.0), (0.25, 6.0, 2.0)] {
        walls_are(&handle(tilt, r), t, 1.6, &format!("a handle tilted by {tilt}"));
    }
}

/// Outward and back in again is the part it was, and so is a shell with one end open where a closed one's end wall goes.
#[test]
fn moving_a_blended_grip_out_and_open_shells() {
    let part = blended(&on_a_bar(), 9.0);
    let out = offset(&part, 1.0).unwrap();
    let back = offset(&out, -1.0).unwrap();
    assert!((volume(&back) - volume(&part)).abs() < 1e-7 * volume(&part), "{} came back as {}", volume(&part), volume(&back));
    let end = (0..part.faces.len()).find(|&f| part.faces[f].tag.feature == BAR && matches!(part.faces[f].surface, Surface::Plane(_))).unwrap();
    let t = 2.0;
    let open = shell(&part, &[end], t, SHELL).unwrap();
    assert_eq!(validate(&open).err(), None);
    // The end wall is a disk of the cavity's own radius there.
    let (closed, disk) = (volume(&shell(&part, &[], t, SHELL).unwrap()), std::f64::consts::PI * 19.0 * 19.0 * t);
    assert!((closed - disk - volume(&open)).abs() < 1e-6 * closed, "{closed} less {disk} isn't {}", volume(&open));
}

/// Whatever stops an offset or a shell, the refusal says where.
#[test]
fn refusals_name_a_place() {
    let block = |x: f64, y: f64, z: f64| box_solid(&Frame::WORLD, x, y, z, 1).unwrap();
    let tray = subtract(&block(40.0, 30.0, 10.0), &box_solid(&Frame { origin: v3(5.0, 5.0, 3.0), ..Frame::WORLD }, 30.0, 20.0, 20.0, 2).unwrap()).unwrap();
    let ball = sphere(&Frame { origin: v3(20.0, 20.0, 10.0), ..Frame::WORLD }, 8.0, 2).unwrap();
    let parts = [("a block", block(20.0, 20.0, 20.0)), ("a can", cylinder(&Frame::WORLD, 10.0, 25.0, 1).unwrap()), ("a ball", ball.clone()), ("a tray", tray), ("a dome", union(&block(40.0, 40.0, 10.0), &ball).unwrap()), ("a grip", blended(&on_a_foot(), 2.0))];
    let mut refused = 0;
    for (name, part) in &parts {
        for t in [12.0, 30.0] {
            for made in [shell(part, &[], t, SHELL), shell(part, &[0], t, SHELL), offset(part, -t)] {
                let Err(why) = made else { continue };
                refused += 1;
                assert!(why.to_string().contains("near ("), "{name}, {t}: {why}");
            }
        }
    }
    assert!(refused > 20, "only {refused} refused");
}
