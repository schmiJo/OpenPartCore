//! Two solids said to overlap clearly really do, and ordinary cuts are told that way.

use coreshape::boolean::{clearly_overlap, subtract};
use coreshape::build::{box_solid, cylinder};
use coreshape::mass::{mass_properties, volume_changed};
use coreshape::math::{v3, Frame, Rng, Vec3};
use coreshape::Body;

fn block(at: Vec3, size: Vec3, feature: u32) -> Body {
    box_solid(&Frame::new(at, Vec3::Z, Vec3::X), size.x, size.y, size.z, feature).unwrap()
}

#[test]
fn touching_or_apart_is_never_overlapping() {
    let a = block(Vec3::ZERO, v3(10.0, 10.0, 10.0), 1);
    for at in [v3(3.0, 3.0, 10.0), v3(10.0, 10.0, 3.0), v3(10.0, 10.0, 10.0), v3(20.0, 0.0, 0.0), v3(3.0, 3.0, 10.0 - 1e-6)] {
        let b = block(at, v3(4.0, 4.0, 4.0), 2);
        assert!(!clearly_overlap(&a, &b) && !clearly_overlap(&b, &a), "{at:?}");
    }
    // In a hole that just fits it, and in a wider one, where the boxes overlap all the way.
    for r in [2.0, 3.0] {
        let drilled = subtract(&a, &cylinder(&Frame::new(v3(5.0, 5.0, -1.0), Vec3::Z, Vec3::X), r, 12.0, 3).unwrap()).unwrap();
        let pin = cylinder(&Frame::new(v3(5.0, 5.0, 0.0), Vec3::Z, Vec3::X), 2.0, 10.0, 4).unwrap();
        assert!(!clearly_overlap(&drilled, &pin) && !clearly_overlap(&pin, &drilled), "a pin in a hole of radius {r}");
    }
}

#[test]
fn a_thin_walled_tool_is_seen_too() {
    let a = block(Vec3::ZERO, v3(60.0, 40.0, 30.0), 1);
    for wall in [0.3, 1.0] {
        let whole = block(v3(5.0, 5.0, 5.0), v3(50.0, 30.0, 40.0), 2);
        let tool = subtract(&whole, &block(v3(5.0 + wall, 5.0 + wall, 5.0 + wall), v3(50.0 - 2.0 * wall, 30.0 - 2.0 * wall, 50.0), 3)).unwrap();
        assert!(clearly_overlap(&a, &tool), "walls of {wall}");
        // Round a block that fits into it, its walls are nowhere inside.
        let core = block(v3(5.0 + wall, 5.0 + wall, 5.0 + wall), v3(50.0 - 2.0 * wall, 30.0 - 2.0 * wall, 30.0), 4);
        assert!(!clearly_overlap(&core, &tool), "a block within walls of {wall}");
    }
}

#[test]
fn what_is_said_to_overlap_changes_the_volume() {
    let mut rng = Rng::new(0x0E7);
    let (mut told, mut cut, mut deep) = (0, 0, 0);
    for case in 0..150 {
        let a = block(Vec3::ZERO, v3(10.0, 8.0, 6.0), 1);
        let at = v3(rng.range(-3.0, 11.0), rng.range(-3.0, 9.0), rng.range(-3.0, 7.0));
        let b = if case % 2 == 0 {
            block(at, v3(rng.range(0.1, 5.0), rng.range(0.1, 5.0), rng.range(0.1, 5.0)), 2)
        } else {
            let way = rng.unit_vector();
            let x = if way.x.abs() < 0.7 { way.cross(Vec3::X) } else { way.cross(Vec3::Y) };
            cylinder(&Frame::new(at, way, x), rng.range(0.2, 2.0), rng.range(0.5, 6.0), 2).unwrap()
        };
        let Ok(left) = subtract(&a, &b) else { continue };
        let lost = mass_properties(&a).volume - if left.faces.is_empty() { 0.0 } else { mass_properties(&left).volume };
        let clear = clearly_overlap(&a, &b);
        assert_eq!(clear, clearly_overlap(&a, &b), "case {case}: not the same twice");
        if clear {
            assert!(lost > 1e-6, "case {case}: only {lost:e} was cut away");
            assert!(left.faces.is_empty() || volume_changed(&a, &left, 1e-9), "case {case}");
        }
        told += usize::from(clear);
        cut += usize::from(lost > 1e-6);
        deep += usize::from(lost > 1.0);
    }
    assert!(told <= cut && told >= deep, "{told} told, {cut} cut, {deep} of them deep");
}
