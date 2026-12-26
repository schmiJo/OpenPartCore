//! Booleans on free-form faces: the work shared among several cores gives what one core gives, to the last bit, and the
//! quicker ways of asking something give what the plain ways do.

use coreshape::boolean::boolean;
use coreshape::fuzz::{make_pair, Category};
use coreshape::mass::{mass_properties, volume_changed};
use coreshape::{par, BoolOp};

/// Every number of a result, and its faces' names and loops, or the refusal's message. A float written out in full comes
/// out the same only for the same float.
fn all_of(category: Category, seed: u64) -> Vec<String> {
    let (Some(a), Some(b), _) = make_pair(category, seed) else { return Vec::new() };
    [BoolOp::Union, BoolOp::Subtract, BoolOp::Intersect]
        .into_iter()
        .map(|op| match boolean(&a, &b, op) {
            Ok(body) => {
                let edges: Vec<String> = body.edges.iter().map(|e| format!("{} {} {:?} {:?} {:?}", e.v0, e.v1, e.t0, e.t1, (0..=8).map(|i| e.curve.eval(e.t0 + (e.t1 - e.t0) * i as f64 / 8.0)).collect::<Vec<_>>())).collect();
                let faces: Vec<String> = body.faces.iter().map(|f| format!("{:?} {:?} {:?} {} {:?}", f.tag, f.origin, f.loops, f.flipped, f.chart)).collect();
                format!("{:?} {edges:?} {faces:?} {:?}", body.vertices, mass_properties(&body).volume)
            }
            Err(e) => format!("refused: {e}"),
        })
        .collect()
}

#[test]
fn one_core_and_several_give_the_same_to_the_last_bit() {
    let cases: Vec<(Category, u64)> = [Category::Lofts, Category::SplineRevolves, Category::SplineExtrusions].into_iter().flat_map(|c| (0..3).map(move |seed| (c, seed))).collect();
    let with = |threads: usize| -> Vec<Vec<String>> {
        par::set_threads(threads);
        cases.iter().map(|&(c, seed)| all_of(c, seed)).collect()
    };
    let one = with(1);
    assert!(one.iter().flatten().filter(|x| !x.starts_with("refused")).count() > 15);
    for threads in [3, 6] {
        for (k, (x, y)) in one.iter().zip(with(threads)).enumerate() {
            assert!(*x == y, "{:?} came out differently on {threads} threads", cases[k]);
        }
    }
}

/// Whether a volume changed is told from the changed faces alone where they settle it, and must be what the two volumes say.
#[test]
fn a_changed_volume_is_told_as_the_volumes_tell_it() {
    let (mut yes, mut no) = (0, 0);
    for category in [Category::Lofts, Category::SplineRevolves, Category::GeneralPrimitives, Category::GridPrisms] {
        for seed in 0..2 {
            let (Some(a), Some(b), _) = make_pair(category, seed) else { continue };
            for op in [BoolOp::Union, BoolOp::Subtract, BoolOp::Intersect] {
                let Ok(made) = boolean(&a, &b, op) else { continue };
                // The same body again, one cut from it twice over, and the one it was made from.
                let again = boolean(&made, &b, op).unwrap_or_else(|_| made.clone());
                for (x, y) in [(&a, &made), (&made, &a), (&made, &made), (&made, &again)] {
                    let (was, is) = (mass_properties(x).volume, mass_properties(y).volume);
                    let plain = (is - was).abs() > 1e-9 * was.abs().max(1.0);
                    assert_eq!(volume_changed(x, y, 1e-9), plain, "{category:?} {seed} {op:?}: {was} and {is}");
                    *if plain { &mut yes } else { &mut no } += 1;
                }
            }
        }
    }
    assert!(yes > 10 && no > 10, "{yes} changed, {no} didn't");
}
