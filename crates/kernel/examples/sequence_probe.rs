//! Fillets done one feature after another, the way people work, against all at once. Usage: sequence_probe
use coreshape::profile::{PathBuilder, Profile};
use coreshape::spline::Spline;
use coreshape::*;

fn report(name: &str, r: Result<Body>) -> Option<Body> {
    match r {
        Ok(b) => {
            let ok = validate(&b).is_ok();
            let mesh = tessellate(&b, &TessParams::for_size(b.aabb().diagonal())).map(|m| m.open_edge_count()).unwrap_or(usize::MAX);
            println!("  {name}: {:.6} valid {ok} open {mesh} faces {}", mass_properties(&b).volume, b.faces.len());
            Some(b)
        }
        Err(e) => {
            println!("  {name}: refused: {e}");
            None
        }
    }
}

fn edges_where(b: &Body, f: impl Fn(&Body, usize) -> bool) -> Vec<usize> {
    (0..b.edges.len()).filter(|&e| f(b, e)).collect()
}

fn flat_at(z: f64) -> impl Fn(&Body, usize) -> bool {
    move |b, e| {
        let ed = &b.edges[e];
        let (p, q) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
        (p.z - z).abs() < 1e-9 && (q.z - z).abs() < 1e-9 && (b.edge_midpoint(e).z - z).abs() < 1e-9
    }
}

fn upright(b: &Body, e: usize) -> bool {
    let ed = &b.edges[e];
    let (p, q) = (ed.curve.eval(ed.t0), ed.curve.eval(ed.t1));
    (p.x - q.x).abs() < 1e-9 && (p.y - q.y).abs() < 1e-9 && (p.z - q.z).abs() > 1e-6
}

fn run(name: &str, b: &Body, h: f64, r: f64) {
    println!("== {name}, radius {r}");
    let all: Vec<usize> = (0..b.edges.len()).collect();
    report("every edge at once", fillet(b, &all, r, 9));
    // Uprights first, then the top rim, then the bottom rim.
    if let Some(a) = report("uprights", fillet(b, &edges_where(b, upright), r, 9)) {
        if let Some(t) = report("  then the top rim", fillet(&a, &edges_where(&a, flat_at(h)), r, 10)) {
            report("    then the bottom rim", fillet(&t, &edges_where(&t, flat_at(0.0)), r, 11));
        }
    }
    // The top rim first, then the uprights.
    if let Some(t) = report("top rim", fillet(b, &edges_where(b, flat_at(h)), r, 9)) {
        let ups = edges_where(&t, upright);
        if let Some(u) = report(&format!("  then the uprights ({})", ups.len()), fillet(&t, &ups, r, 10)) {
            report("    then the bottom rim", fillet(&u, &edges_where(&u, flat_at(0.0)), r, 11));
        }
        let ups = edges_where(&t, upright);
        report("  then the uprights at half the radius", fillet(&t, &ups, r / 2.0, 10));
    }
}

fn main() {
    let block = box_solid(&Frame::WORLD, 40.0, 30.0, 20.0, 1).unwrap();
    run("block", &block, 20.0, 3.0);
    let s1 = Spline::through(&[v3(40.0, 0.0, 0.0), v3(46.0, 12.0, 0.0), v3(40.0, 25.0, 0.0)]).unwrap();
    let s2 = Spline::through(&[v3(0.0, 25.0, 0.0), v3(-5.0, 12.0, 0.0), v3(0.0, 0.0, 0.0)]).unwrap();
    let path = PathBuilder::new(v2(0.0, 0.0)).line_to(v2(40.0, 0.0)).spline_to(s1).line_to(v2(0.0, 25.0)).spline_to(s2).close();
    for h in [10.0, 12.0] {
        let pad = extrude(&Profile::new(path.clone()), &Frame::WORLD, h, 1).unwrap();
        run(&format!("spline pad {h} high"), &pad, h, 2.0);
    }
}
