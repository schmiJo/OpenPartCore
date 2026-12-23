//! For `scripts/check_step_sweeps.sh`: writes sweeps as STEP, with the volume each has here, and the paths and profiles that
//! OpenCASCADE can sweep for itself to compare.

use coreshape::export::step::write_step;
use coreshape::*;
use std::sync::Arc;

fn main() {
    let dir = std::env::args().nth(1).expect("a folder to write to");
    let plain = SweepOptions::default();
    let square = Profile::new(Wire::rect_centered(3.0, 2.0));
    let round = Profile::new(Wire::circle(v2(0.0, 0.0), 1.0));
    let line = |a: Vec3, b: Vec3| PathPiece::Line { from: a, to: b };
    let s = Spline::through(&[v3(0.0, 0.0, 0.0), v3(4.0, 3.0, 10.0), v3(-2.0, 9.0, 18.0), v3(-9.0, 4.0, 27.0)]).unwrap();
    let along = Frame::from_z(s.start(), s.derivative(s.domain().0));
    let spline = [PathPiece::Spline(Arc::new(s.clone()))];
    let bent = [v3(0.0, 0.0, 0.0), v3(0.0, 0.0, 12.0), v3(9.0, 3.0, 15.0), v3(11.0, 14.0, 12.0)];
    let bent: Vec<PathPiece> = bent.windows(2).map(|w| line(w[0], w[1])).collect();
    let half = [PathPiece::Arc { center: Vec3::ZERO, axis: Vec3::Z, from: v3(10.0, 0.0, 0.0), angle: PI }, line(v3(-10.0, 0.0, 0.0), v3(10.0, 0.0, 0.0))];
    let oval = [PathPiece::Spline(Arc::new(Spline::ellipse_arc(Vec3::ZERO, Vec3::X, Vec3::Y, 20.0, 12.0, 0.0, TAU).unwrap()))];
    let up = [line(Vec3::ZERO, v3(0.0, 0.0, 20.0))];
    let lean = Frame::from_z(Vec3::ZERO, v3(0.4, 0.0, 1.0));
    let guide = [PathPiece::Spline(Arc::new(Spline::through(&[v3(1.5, 0.0, 0.0), v3(1.8, 0.8, 8.0), v3(0.3, 2.2, 21.0)]).unwrap()))];
    let beside = Frame::new(v3(0.0, 0.0, 0.0), Vec3::X, Vec3::Y);
    let list: Vec<(&str, Result<Body>)> = vec![
        ("tube", sweep_path(&round, &along, &spline, &plain, 1)),
        ("hollow", sweep_path(&square.clone().with_hole(Wire::circle(v2(0.0, 0.0), 0.5)), &along, &spline, &plain, 1)),
        ("corners", sweep_path(&square, &Frame::WORLD, &bent, &plain, 1)),
        ("round_corners", sweep_path(&round, &Frame::WORLD, &bent, &plain, 1)),
        ("half_disc", sweep_path(&round, &beside, &half, &plain, 1)),
        ("oval", sweep_path(&square, &Frame::new(v3(20.0, 0.0, 0.0), Vec3::Y, Vec3::X), &oval, &plain, 1)),
        ("slanted", sweep_path(&round, &lean, &up, &plain, 1)),
        ("kept", sweep_path(&square, &Frame::WORLD, &spline, &SweepOptions { keep_orientation: true, ..plain }, 1)),
        ("twisted", sweep_path(&square, &Frame::WORLD, &up, &SweepOptions { twist: 5.0, ..plain }, 1)),
        ("guided", sweep_path(&square, &Frame::WORLD, &up, &SweepOptions { guide: Some(&guide), ..plain }, 1)),
    ];
    let mut expected = String::new();
    for (name, body) in list {
        let body = body.unwrap_or_else(|e| panic!("{name}: {e}"));
        std::fs::write(format!("{dir}/{name}.step"), write_step(&body, name)).unwrap();
        expected.push_str(&format!("{name} {} {}\n", mass_properties(&body).volume, body.faces.len()));
    }
    std::fs::write(format!("{dir}/expected.txt"), expected).unwrap();
    // The spline, for OpenCASCADE to go along itself.
    let mut text = String::new();
    for p in s.points() {
        text.push_str(&format!("p {} {} {}\n", p.x, p.y, p.z));
    }
    for k in s.knots() {
        text.push_str(&format!("k {k}\n"));
    }
    text.push_str(&format!("f {} {} {} {} {} {}\n", along.x.x, along.x.y, along.x.z, along.z.x, along.z.y, along.z.z));
    std::fs::write(format!("{dir}/path.txt"), text).unwrap();
}
