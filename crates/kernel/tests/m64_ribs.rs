//! Rounding the edges round one side of a rib whose end leans.

use coreshape::boolean::union;
use coreshape::*;

fn edge_at(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).find(|&e| b.edges[e].curve.closest(p, b.edges[e].t0, b.edges[e].t1).1 < 1e-6).unwrap()
}

fn taken(b: &Body, places: &[Vec3], r: f64) -> f64 {
    let edges: Vec<usize> = places.iter().map(|p| edge_at(b, *p)).collect();
    let done = fillet(b, &edges, r, 9).unwrap();
    validate(&done).unwrap();
    mass_properties(b).volume - mass_properties(&done).volume
}

fn upright(y: f64, z: f64) -> Frame {
    Frame { origin: v3(0.0, y, z), x: v3(1.0, 0.0, 0.0), y: v3(0.0, 0.0, 1.0), z: v3(0.0, -1.0, 0.0) }
}

/// A rib on a plate, its end leaning by `degrees`: its foot and its end's edge.
fn leaning(degrees: f64) -> (Body, [Vec3; 2]) {
    let t = degrees.to_radians().tan();
    let plate = box_solid(&Frame { origin: v3(-60.0, -20.0, 0.0), ..Frame::WORLD }, 140.0, 40.0, 10.0, 1).unwrap();
    let outline = Wire::polygon(&[v2(-40.0, 0.0), v2(50.0 + 5.0 * t, 0.0), v2(50.0 - 15.0 * t, 20.0), v2(-40.0, 20.0)]);
    let rib = extrude(&Profile::new(outline), &upright(3.0, 5.0), 6.0, 2).unwrap();
    (union(&plate, &rib).unwrap(), [v3(-20.0, 3.0, 10.0), v3(50.0 - 7.0 * t, 3.0, 17.0)])
}

/// An upright end is made exactly, from a torus. One that leans hardly is all but the same.
#[test]
fn a_leaning_end_comes_out_as_an_upright_one() {
    let of = |degrees: f64| {
        let (b, places) = leaning(degrees);
        taken(&b, &places, 1.0)
    };
    let exact = of(0.0);
    assert!((of(0.1) - exact).abs() < 1e-3, "{} for {exact}", of(0.1));
    let list: Vec<f64> = [-30.0, 30.0, 60.0].iter().map(|d| of(*d)).collect();
    for (got, want) in list.iter().zip([-15.44095, -15.66407, -13.12653]) {
        assert!((got - want).abs() < 1e-3, "{got} for {want}");
    }
}

/// A gusset between a wall and a plate, `l` along the one and `h` up the other: any two of the edges round its side, and all.
#[test]
fn round_one_side_of_a_gusset() {
    for (l, h) in [(50.0, 50.0), (60.0, 20.0)] {
        let ell = Wire::polygon(&[v2(0.0, 0.0), v2(80.0, 0.0), v2(80.0, 8.0), v2(8.0, 8.0), v2(8.0, 80.0), v2(0.0, 80.0)]);
        let ell = extrude(&Profile::new(ell), &upright(20.0, 0.0), 40.0, 1).unwrap();
        let web = Wire::polygon(&[v2(4.0, 4.0), v2(8.0 + l * (1.0 + 4.0 / h), 4.0), v2(4.0, 8.0 + h * (1.0 + 4.0 / l))]);
        let b = union(&ell, &extrude(&Profile::new(web), &upright(3.0, 0.0), 6.0, 2).unwrap()).unwrap();
        let (wall, foot, slant) = (v3(8.0, 3.0, 8.0 + h / 2.0), v3(8.0 + l / 2.0, 3.0, 8.0), v3(8.0 + l / 2.0, 3.0, 8.0 + h / 2.0));
        for r in [0.5, 1.5] {
            let (inside, all) = (taken(&b, &[wall, foot], r), taken(&b, &[wall, foot, slant], r));
            let (a, z) = (taken(&b, &[foot, slant], r), taken(&b, &[wall, slant], r));
            assert!(all > inside, "{l} {h} {r}: {all}, {inside} without the slanted edge");
            // Turned round, it's the same part.
            if l == h {
                assert!((a - z).abs() < 1e-3, "{r}: {a} and {z}");
            }
        }
    }
}
