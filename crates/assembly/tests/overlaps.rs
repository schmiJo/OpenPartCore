//! Whether placed parts overlap, when each is a few rounding errors from where it should be. Each pair touches or overlaps
//! by a volume with a formula, and is then nudged and tilted every way by up to a hundred-thousandth of a millimetre. A
//! nudge of `d` changes the volume by no more than `d` times the smaller area, whatever the answer was worked out from.

use coreshape::*;
use coreshape_assembly::overlap::{overlap, SLACK};
use coreshape_assembly::{Project, Source};
use coreshape_document::{BodyId, Mode, Op, Placement, Primitive};

fn up(z: f64) -> Frame {
    Frame::translation(v3(0.0, 0.0, z))
}

fn rod(r: f64, from: f64, to: f64, tag: u32) -> Body {
    cylinder(&up(from), r, to - from, tag).unwrap()
}

fn block(from: Vec3, size: Vec3, tag: u32) -> Body {
    box_solid(&Frame::translation(from), size.x, size.y, size.z, tag).unwrap()
}

/// A round housing with a seat and a smaller hole right through.
fn housing() -> Body {
    subtract(&subtract(&rod(22.0, 0.0, 18.0, 1), &rod(11.0, 8.0, 20.0, 2)).unwrap(), &rod(9.0, -1.0, 20.0, 3)).unwrap()
}

/// A ring that fits the seat, its lower face at a height.
fn ring(z: f64) -> Body {
    subtract(&rod(11.0, z, z + 7.0, 4), &rod(4.0, z - 1.0, z + 8.0, 5)).unwrap()
}

/// A cover as wide as the housing, with a spigot that has some room in the seat.
fn cover(z: f64) -> Body {
    let whole = union(&rod(22.0, z, z + 4.0, 6), &rod(10.9, z - 2.9, z + 1.0, 7)).unwrap();
    subtract(&whole, &rod(6.0, z - 5.0, z + 5.0, 8)).unwrap()
}

struct Case {
    name: &'static str,
    a: Body,
    b: Body,
    /// What they share before the second is nudged.
    shared: f64,
}

fn cases() -> Vec<Case> {
    let mut out = vec![];
    let mut add = |name, a: Body, b: Body, shared: f64| out.push(Case { name, a, b, shared });
    let seat = PI * (121.0 - 81.0);
    add("a ring in its seat", housing(), ring(8.0), 0.0);
    add("a ring sunk by a millimetre", housing(), ring(7.0), seat);
    add("a ring sunk by a tenth", housing(), ring(7.9), 0.1 * seat);
    let rim = PI * (484.0 - 121.0);
    add("a cover on a housing", housing(), cover(18.0), 0.0);
    add("a cover sunk by a millimetre", housing(), cover(17.0), rim);
    add("a cover sunk by a tenth", housing(), cover(17.9), 0.1 * rim);
    let plate = || block(v3(-20.0, -15.0, 0.0), v3(40.0, 30.0, 6.0), 1);
    add("blocks face to face", plate(), block(v3(-20.0, -15.0, 6.0), v3(40.0, 30.0, 5.0), 2), 0.0);
    add("blocks into each other", plate(), block(v3(-20.0, -15.0, 5.0), v3(40.0, 30.0, 5.0), 2), 1200.0);
    let holed = || subtract(&plate(), &rod(5.0, -1.0, 7.0, 3)).unwrap();
    add("a pin in its hole", holed(), rod(5.0, -10.0, 20.0, 4), 0.0);
    add("a pin as long as its hole", holed(), rod(5.0, 0.0, 6.0, 4), 0.0);
    add("two rods end to end", rod(5.0, 0.0, 10.0, 1), rod(5.0, 10.0, 20.0, 2), 0.0);
    add("two rods into each other", rod(5.0, 0.0, 10.0, 1), rod(5.0, 9.0, 20.0, 2), 25.0 * PI);
    let sunk = subtract(&plate(), &cone_frustum(&up(3.0), 4.0, 8.0, 4.0, 3).unwrap()).unwrap();
    add("a cone in its countersink", sunk, cone_frustum(&up(3.0), 4.0, 9.0, 5.0, 4).unwrap(), 0.0);
    let ball = |z: f64| sphere(&up(z), 7.0, 4).unwrap();
    add("a ball in its socket", subtract(&plate(), &sphere(&up(9.0), 7.0, 3).unwrap()).unwrap(), ball(9.0), 0.0);
    add("a rod lying on a block", plate(), cylinder(&Frame::new(v3(-10.0, 0.0, 10.0), Vec3::X, Vec3::Y), 4.0, 20.0, 5).unwrap(), 0.0);
    add("a ball on a block", plate(), ball(13.0), 0.0);
    add("two rods side by side", rod(5.0, 0.0, 10.0, 1), rod(3.0, 0.0, 10.0, 2).transformed(&Frame::translation(v3(8.0, 0.0, 0.0))), 0.0);
    add("a thin pin against the side of a hole", holed(), rod(3.0, -10.0, 20.0, 4).transformed(&Frame::translation(v3(2.0, 0.0, 0.0))), 0.0);
    let rounded = |from: f64, tag: u32| {
        let whole = block(v3(-20.0, -15.0, from), v3(40.0, 30.0, 6.0), tag);
        let edges: Vec<usize> = (0..whole.edges.len()).filter(|&e| (whole.vertices[whole.edges[e].v0] - whole.vertices[whole.edges[e].v1]).cross(Vec3::Y).norm() == 0.0).collect();
        fillet(&whole, &edges, 2.0, tag + 10).unwrap()
    };
    add("rounded blocks face to face", rounded(0.0, 1), rounded(6.0, 2), 0.0);
    // One is flush with where the other's rounding starts.
    add("a rounded block against a plain one", rounded(0.0, 1), block(v3(20.0, -15.0, 0.0), v3(10.0, 30.0, 4.0), 2), 0.0);
    out
}

/// How far any point of a body is from where a motion puts it, at most.
fn furthest(b: &Body, by: &Frame) -> f64 {
    let x = b.aabb();
    let mut most = 0.0f64;
    for k in 0..8 {
        let pick = |bit: usize, lo: f64, hi: f64| if k >> bit & 1 == 1 { hi } else { lo };
        let p = v3(pick(0, x.min.x, x.max.x), pick(1, x.min.y, x.max.y), pick(2, x.min.z, x.max.z));
        most = most.max(by.to_world(p).dist(p));
    }
    most
}

/// Every nudge along an axis, an edge or a corner of a cube, and tilts, each at some size.
fn nudges(size: f64) -> Vec<Frame> {
    let mut out = Vec::new();
    for x in [-1.0, 0.0, 1.0] {
        for y in [-1.0, 0.0, 1.0] {
            for z in [-1.0, 0.0, 1.0] {
                let d = v3(x, y, z);
                if d.norm() > 0.0 {
                    out.push(Frame::translation(d.normalized() * size));
                    // A tilt that takes the far end of the part about as far, with a nudge as well for half of them.
                    let tilt = Frame::rotation(v3(0.0, 0.0, 9.0), d, size / 25.0);
                    out.push(if x > 0.0 { Frame::translation(v3(z, x, y) * (0.3 * size)).compose(&tilt) } else { tilt });
                }
            }
        }
    }
    out
}

/// Every so many of the nudges are tried, so that a test run stays short. `ALL=` tries them all, in a quarter of an hour,
/// and `ALL=ball` those of the cases with that in their name.
const EVERY: usize = 23;

#[test]
fn parts_nudged_by_rounding_are_told_as_if_they_were_not() {
    let turned = Frame::new(v3(3.0, 34.0, -8.0), v3(0.3, -0.8, 0.52), v3(1.0, 0.2, 0.0));
    let all = std::env::var("ALL").ok();
    let every = if all.is_some() { 1 } else { EVERY };
    let only = all.unwrap_or_default();
    let mut wrong: Vec<String> = Vec::new();
    let mut turn = 0;
    for case in cases().into_iter().filter(|c| c.name.contains(&only)) {
        let clock = std::time::Instant::now();
        let area = mass_properties(&case.a).area.min(mass_properties(&case.b).area);
        for (world, at) in [("upright", Frame::WORLD), ("turned", turned)] {
            let a = case.a.transformed(&at);
            for size in [0.0, 1e-9, 1e-8, 1e-7, 1.6e-7, 5e-7, 1e-6, 3e-6, 1e-5] {
                let list = if size == 0.0 { vec![Frame::WORLD] } else { nudges(size) };
                let (mut untold, mut count) = (0, 0);
                let mut why_not = String::new();
                for by in list {
                    turn += 1;
                    if turn % every != 0 && size > 0.0 {
                        continue;
                    }
                    let b = case.b.transformed(&at.compose(&by));
                    let far = furthest(&case.b, &by);
                    count += 1;
                    match overlap(&a, &b) {
                        Ok(None) => {
                            if case.shared > 0.0 {
                                wrong.push(format!("{} {world} {size:e}: a real overlap missed", case.name));
                            }
                        }
                        Ok(Some(found)) => {
                            if (found.volume - case.shared).abs() > far * area + found.off_by + 1e-7 * area || found.off_by > 2.1e-5 * area {
                                wrong.push(format!("{} {world} {size:e}: {found:?} against {}", case.name, case.shared));
                            }
                            // What's told for sure goes by the corners of an upright box around the part, wherever it's turned to.
                            let in_world = furthest(&case.b.transformed(&at), &at.compose(&by).compose(&at.inverse()));
                            if case.shared == 0.0 && in_world <= SLACK {
                                wrong.push(format!("{} {world} {size:e}: an overlap of {found:?} made up", case.name));
                            }
                        }
                        Err(why) => {
                            untold += 1;
                            why_not = why;
                        }
                    }
                }
                if untold > 0 {
                    println!("{} {world} {size:e}: {untold} of {count} not told, as {why_not}", case.name);
                    if size <= 1e-6 {
                        wrong.push(format!("{} {world} {size:e}: {untold} of {count} not told, as {why_not}", case.name));
                    }
                }
            }
        }
        println!("{} {:?}", case.name, clock.elapsed());
    }
    assert!(wrong.is_empty(), "{} wrong:\n{}", wrong.len(), wrong[..wrong.len().min(40)].join("\n"));
}

#[test]
fn a_check_of_an_assembly_says_how_far_off_a_volume_can_be() {
    let mut p = Project::new();
    let studio = p.tabs[0].id;
    let rod = Op::solid(Primitive::Cylinder { radius: "22".into(), height: "18".into() }, Placement::xy(0.0), Mode::NewBody);
    let body = BodyId { feature: p.studio_mut(studio).unwrap().with(rod), index: 0 };
    let tab = p.add_assembly("Rods");
    let off = v3(1.2e-7, -1e-7, 0.0);
    // On top of each other, then the second a millimetre into the first.
    for (z, shared) in [(18.0, None), (17.0, Some(484.0 * PI))] {
        let a = p.assembly_mut(tab).unwrap();
        a.instances.clear();
        let source = Source::Part { studio, body };
        let ids = [Frame::WORLD, Frame::translation(v3(0.0, 0.0, z) + off)].map(|at| {
            let id = a.add_instance(source.clone(), "Rod".to_string(), at);
            a.instance_mut(id).unwrap().fixed = true;
            id
        });
        let (found, unknown) = p.interferences(tab).unwrap();
        assert!(unknown.is_empty(), "{unknown:?}");
        let Some(shared) = shared else {
            assert!(found.is_empty(), "{found:?}");
            continue;
        };
        assert_eq!(found.len(), 1);
        assert_eq!((found[0].a[0], found[0].b[0]), (ids[0], ids[1]));
        // Moved by the nudge, times the area of a rod.
        let most = off.norm() * (2.0 * 484.0 * PI + 44.0 * PI * 18.0);
        assert!((found[0].off_by - most).abs() < 1e-3 * most, "{found:?} for {most}");
        assert!((found[0].volume - shared).abs() < found[0].off_by, "{found:?} for {shared}");
    }
}
