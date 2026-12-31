//! All the edges of a tooth's tip, whose sides are round seats that come in pieces. A seam near the corner is no edge, so it
//! mustn't matter where it is.

use coreshape::validate::validate;
use coreshape::*;

const TIP: f64 = 30.0;
const SEAT: f64 = 4.0;

/// A tooth 7 high on a block. Its seats go round this far from the tip, and are cut at these angles from there.
fn tooth(seat: f64, cuts: &[f64]) -> Body {
    let tip = v2(TIP * 0.2f64.sin(), TIP * 0.2f64.cos());
    let lean: f64 = 0.15;
    let middle = tip + v2(lean.cos(), lean.sin()) * SEAT;
    let at = |a: f64| {
        let a = std::f64::consts::PI + lean + a;
        middle + v2(a.cos(), a.sin()) * SEAT
    };
    let over = |p: Vec2| v2(-p.x, p.y);
    let mut path = PathBuilder::new(over(tip)).arc_to(tip, v2(0.0, 0.0), false);
    for a in cuts.iter().chain(&[seat]) {
        path = path.arc_to(at(*a), middle, true);
    }
    let end = at(seat);
    let foot = v2(end.x + 3.0, end.y);
    path = path.line_to(foot).line_to(v2(foot.x, 10.0)).line_to(v2(-foot.x, 10.0)).line_to(over(foot)).line_to(over(end));
    for a in cuts.iter().rev() {
        path = path.arc_to(over(at(*a)), over(middle), true);
    }
    extrude(&Profile::new(path.arc_to(over(tip), over(middle), true).close()), &Frame::WORLD, 7.0, 1).unwrap()
}

/// The edges round the tip: the two rims, and the two upright ones.
fn round_the_tip(b: &Body) -> [Vec<usize>; 2] {
    let tip = b.faces.iter().find(|f| matches!(f.surface, Surface::Cylinder { radius, .. } if (radius - TIP).abs() < 1e-9)).unwrap();
    let (up, rims) = tip.loops[0].iter().map(|c| c.edge).partition(|&e| (b.edges[e].eval_mid().z - 3.5).abs() < 1e-9);
    [rims, up]
}

fn taken(b: &Body, out: Result<Body>, what: &str) -> f64 {
    let out = out.unwrap_or_else(|why| panic!("{what}: {why}"));
    validate(&out).unwrap();
    mass_properties(b).volume - mass_properties(&out).volume
}

#[test]
fn a_seam_beside_a_corner_changes_nothing() {
    let whole = tooth(1.2, &[]);
    for cuts in [&[0.15][..], &[0.05, 0.12, 0.4]] {
        let pieces = tooth(1.2, cuts);
        for size in [0.5, 1.0, 2.0] {
            let of = |b: &Body, pick: &dyn Fn([Vec<usize>; 2]) -> Vec<usize>| {
                let edges = pick(round_the_tip(b));
                let what = format!("{cuts:?}, size {size}, {} edges", edges.len());
                [taken(b, fillet(b, &edges, size, 5), &what), taken(b, chamfer(b, &edges, size, 5), &what)]
            };
            for pick in [&(|[rims, up]: [Vec<usize>; 2]| [rims, up].concat()) as &dyn Fn([Vec<usize>; 2]) -> Vec<usize>, &|[rims, up]| vec![rims[0], up[0]], &|[rims, up]| vec![rims[1], up[0], up[1]]] {
                let (a, b) = (of(&whole, pick), of(&pieces, pick));
                assert!(a.iter().zip(&b).all(|(a, b)| (a - b).abs() < 1e-6 * a), "{cuts:?}, size {size}: {a:?} and {b:?}");
            }
        }
    }
}

/// A seat that goes round by more than half a turn has to have a seam somewhere, and it's put out of the way.
#[test]
fn a_seam_that_has_to_stay_moves_out_of_the_way() {
    let turn = 3.3;
    let (halfway, beside) = (tooth(turn, &[turn / 2.0]), tooth(turn, &[turn - 3.14]));
    for r in [0.5, 1.0, 2.0] {
        let [a, b] = [&halfway, &beside].map(|b| {
            let edges = round_the_tip(b).concat();
            let out = fillet(b, &edges, r, 5).unwrap();
            // Every face keeps its name but for those rounded away.
            for f in &b.faces {
                assert!(out.faces.iter().any(|x| x.tag == f.tag || x.origin.also.contains(&f.tag)), "{:?}", f.tag);
            }
            taken(b, Ok(out), &format!("r {r}"))
        });
        assert!((a - b).abs() < 1e-6 * a, "r {r}: {a} and {b}");
    }
}
