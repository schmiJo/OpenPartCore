//! Fillets whose end comes down smoothly onto the face across it: a foot between a wall's rounded corners, with the floor's
//! edge rounded too, and a rib's slanted edge above its foot's round.

use coreshape::boolean::union;
use coreshape::validate::validate;
use coreshape::*;

fn volume(b: &Body) -> f64 {
    mass_properties(b).volume
}

fn block(lo: Vec3, hi: Vec3, tag: u32) -> Body {
    let d = hi - lo;
    box_solid(&Frame { origin: lo, ..Frame::WORLD }, d.x, d.y, d.z, tag).unwrap()
}

/// The edge that goes through a point.
fn edge_at(b: &Body, p: Vec3) -> usize {
    (0..b.edges.len()).find(|&i| b.edges[i].curve.closest(p, b.edges[i].t0, b.edges[i].t1).1 < 1e-6).expect("an edge there")
}

/// A plate with a wall across the whole of its width. The wall's upright edges are rounded at the right end and, with `both`,
/// at the left one, and so is the plate's right edge, with `floor`.
fn wall(corner: f64, both: bool, floor: bool) -> Body {
    let plate = block(v3(-15.0, -25.0, -10.0), v3(15.0, 25.0, 0.0), 1);
    let wall = block(v3(-15.0, -9.0, -5.0), v3(15.0, 9.0, 30.0), 2);
    let upright: Vec<usize> = [15.0, -15.0][..if both { 2 } else { 1 }].iter().flat_map(|&x| [edge_at(&wall, v3(x, -9.0, 10.0)), edge_at(&wall, v3(x, 9.0, 10.0))]).collect();
    let b = union(&plate, &fillet(&wall, &upright, corner, 3).unwrap()).unwrap();
    if !floor {
        return b;
    }
    let edges = [edge_at(&b, v3(15.0, -20.0, 0.0)), edge_at(&b, v3(15.0, 20.0, 0.0))];
    fillet(&b, &edges, corner, 4).unwrap()
}

/// What a fillet at the wall's foot adds.
fn added(b: &Body, r: f64) -> f64 {
    let out = fillet(b, &[edge_at(b, v3(0.0, -9.0, 0.0))], r, 5).unwrap();
    validate(&out).unwrap();
    volume(&out) - volume(b)
}

/// Either end alone is made another way, so that both of them together can be told from those.
#[test]
fn a_foot_between_rounded_corners_ends_at_the_side_and_narrows_to_a_point() {
    for (corner, r) in [(0.5, 1.0), (1.5, 1.0), (1.5, 3.0), (4.0, 5.0)] {
        let whole = added(&wall(corner, true, true), r);
        let ends = added(&wall(corner, false, true), r) + added(&wall(corner, true, false), r) - added(&wall(corner, false, false), r);
        assert!((whole - ends).abs() < 1e-5 * whole, "corner {corner}, r {r}: {whole} and {ends}");
    }
}

/// Round the corner the ball's centre goes along an ellipse that bends to (corner + r) / sqrt 2. Tighter than the ball itself,
/// what it leaves folds over.
#[test]
fn a_ball_that_turns_tighter_than_itself_is_refused() {
    let b = wall(1.5, true, true);
    let foot = edge_at(&b, v3(0.0, -9.0, 0.0));
    assert!(fillet(&b, &[foot], 3.5, 5).is_ok());
    assert!(fillet(&b, &[foot], 4.0, 5).is_err());
}

/// A rib between a floor and a wall, with its foot rounded on both sides.
fn rib(foot: f64) -> Body {
    let base = union(&block(v3(0.0, -20.0, 0.0), v3(80.0, 20.0, 8.0), 1), &block(v3(0.0, -20.0, 4.0), v3(8.0, 20.0, 70.0), 2)).unwrap();
    let outline = Profile::new(Wire::polygon(&[v2(4.0, 4.0), v2(65.0, 4.0), v2(65.0, 8.0), v2(8.0, 55.0), v2(4.0, 55.0)]));
    let side = Frame::new(v3(0.0, 4.0, 0.0), v3(0.0, -1.0, 0.0), v3(1.0, 0.0, 0.0));
    let b = union(&base, &extrude(&outline, &side, 8.0, 3).unwrap()).unwrap();
    let feet = [edge_at(&b, v3(30.0, -4.0, 8.0)), edge_at(&b, v3(30.0, 4.0, 8.0))];
    fillet(&b, &feet, foot, 4).unwrap()
}

#[test]
fn a_ribs_slanted_edge_goes_down_over_its_foots_round_to_the_floor() {
    let b = rib(3.0);
    let slanted = |y: f64| edge_at(&b, v3(30.0, y, 8.0 + 47.0 * 35.0 / 57.0));
    let across = v3(47.0, 0.0, 57.0).normalized();
    for r in [0.5, 2.0, 3.0] {
        let one = fillet(&b, &[slanted(-4.0)], r, 5).unwrap();
        let two = fillet(&b, &[slanted(-4.0), slanted(4.0)], r, 5).unwrap();
        for out in [&one, &two] {
            validate(out).unwrap();
        }
        let (gone, both) = (volume(&b) - volume(&one), volume(&b) - volume(&two));
        assert!((both - 2.0 * gone).abs() < 1e-5, "r {r}: {gone} and {both}");
        // The straight part takes off as much as on a square edge, and the end past it some more.
        let straight = (1.0 - std::f64::consts::PI / 4.0) * r * r;
        assert!(gone > straight * 60.0 && gone < straight * 85.0, "r {r}: {gone}");
        // The ball that touches the new face is that far under the slope and beside the foot's round or the rib.
        let mesh = tess::tessellate(&one, &tess::TessParams::for_size(50.0)).unwrap();
        let mut seen = 0;
        for (k, t) in mesh.triangles.iter().enumerate() {
            if one.faces[mesh.face_of_triangle[k] as usize].tag.feature != 5 {
                continue;
            }
            for v in t {
                let c = mesh.positions[*v as usize] - mesh.normals[*v as usize] * r;
                let under = (v3(8.0, 0.0, 55.0) - c).dot(across);
                let beside = if c.z > 11.0 { c.y + 4.0 } else { v2(c.y + 7.0, c.z - 11.0).norm() - 3.0 };
                assert!((under - r).abs() < 1e-6 && (beside - r).abs() < 1e-6, "r {r}: {under} and {beside} at {c:?}");
                seen += 1;
            }
        }
        assert!(seen > 100);
    }
}
