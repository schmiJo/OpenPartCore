//! For `scripts/check_step_sheets.sh`. `write <folder>` writes sheets as STEP, with what each should come to. `read <folder>`
//! reads whatever STEP files OpenCASCADE wrote there, and says what it finds in each.

use coreshape::export::step::{write_step, write_step_bodies};
use coreshape::import::step::read_step_all;
use coreshape::*;
use std::f64::consts::{PI, TAU};

fn arc(radius: f64, a0: f64, a1: f64) -> Wire {
    Wire { segs: vec![Seg { geom: SegGeom::Arc { center: v2(0.0, 0.0), radius, a0, a1 }, id: 0 }] }
}

fn write(dir: &str) {
    let panel = fill(&Profile::new(Wire::rect(0.0, 0.0, 10.0, 20.0)), &Frame::WORLD, 1).unwrap();
    let holed = fill(&Profile::new(Wire::circle(v2(0.0, 0.0), 10.0)).with_hole(Wire::circle(v2(2.0, 0.0), 3.0).reversed()), &Frame::WORLD, 1).unwrap();
    let tube = extrude_open(&Wire::circle(v2(0.0, 0.0), 5.0), &Frame::WORLD, 8.0, 1).unwrap();
    let dome = revolve_open(&arc(5.0, PI / 6.0, PI / 2.0), &Frame::WORLD, TAU, 1).unwrap();
    let ball = revolve_open(&arc(5.0, -PI / 2.0, PI / 2.0), &Frame::WORLD, TAU, 1).unwrap();
    let corner = Wire { segs: vec![Seg { geom: SegGeom::Line { a: v2(0.0, 0.0), b: v2(10.0, 0.0) }, id: 0 }, Seg { geom: SegGeom::Line { a: v2(10.0, 0.0), b: v2(10.0, 7.0) }, id: 1 }] };
    let panels = extrude_open(&corner, &Frame::WORLD, 5.0, 1).unwrap();
    let curve = Spline::through(&[v3(0.0, 0.0, 0.0), v3(5.0, 3.0, 0.0), v3(10.0, 0.0, 0.0), v3(15.0, 3.0, 0.0)]).unwrap();
    let length = curve.length(curve.domain().0, curve.domain().1);
    let wavy = extrude_open(&Wire { segs: vec![Seg { geom: SegGeom::Spline(std::sync::Arc::new(curve)), id: 0 }] }, &Frame::WORLD, 4.0, 1).unwrap();
    let wide = fill(&Profile::new(Wire::rect(0.0, 0.0, 40.0, 40.0)), &Frame::WORLD, 1).unwrap();
    let post = cylinder(&Frame::translation(v3(20.0, 20.0, -5.0)), 5.0, 10.0, 2).unwrap();
    let cut_hole = trim_sheet(&wide, &post, Keep::Outside).unwrap();
    let slanted = trim_sheet_by_plane(&tube, v3(0.0, 0.0, 4.0), v3(0.0, 0.5, 1.0), Keep::Outside).unwrap();
    let block = box_solid(&Frame::translation(v3(100.0, 0.0, 0.0)), 2.0, 3.0, 4.0, 2).unwrap();
    // What's done to a sheet: extended, trimmed by each other, joined, moved off itself, rounded and cut off, and healed.
    let tube_up = extend_sheet(&tube, &tube.boundary_edges(), 2.0).unwrap();
    let dome_down = extend_sheet(&dome, &dome.boundary_edges(), 1.0).unwrap();
    let wavy_out = extend_sheet(&wavy, &wavy.boundary_edges(), 1.5).unwrap();
    let flange = {
        let plate = fill(&Profile::new(Wire::rect(-10.0, -10.0, 20.0, 20.0)), &Frame::translation(v3(0.0, 0.0, 3.0)), 2).unwrap();
        mutual_trim(&plate, &tube, [true, true]).unwrap()
    };
    let flange_up = mass_properties(&flange).area > 400.0 - 25.0 * PI + 10.0 * PI * 4.0;
    let union = unite_sheets(&panel, &fill(&Profile::new(Wire::rect(5.0, 5.0, 10.0, 20.0)), &Frame::WORLD, 2).unwrap()).unwrap();
    let fold: Vec<usize> = (0..panels.edges.len()).filter(|e| !panels.boundary_edges().contains(e)).collect();
    let rounded = fillet_sheet(&panels, &fold, 2.0, BlendOptions { propagate: true }, 9).unwrap();
    let cut_off = chamfer_sheet(&panels, &fold, 2.0, BlendOptions { propagate: true }, 9).unwrap();
    let blend = rounded.faces.iter().position(|f| f.tag.feature == 9).unwrap();
    let healed = delete_sheet_faces(&rounded, &[blend]).unwrap();
    let parallel = |d: f64| offset_sheet(&wavy, d).unwrap();
    let (over, under) = (parallel(0.4), parallel(-0.4));
    // A parallel is longer or shorter by its turning, one way on one side and the other way on the other.
    let bent = {
        let c = Spline::through(&[v3(0.0, 0.0, 0.0), v3(5.0, 3.0, 0.0), v3(10.0, 0.0, 0.0), v3(15.0, 3.0, 0.0)]).unwrap();
        let turn = |t: f64| c.derivative(t).y.atan2(c.derivative(t).x);
        (turn(c.domain().1) - turn(c.domain().0)) * 0.4 * 4.0
    };
    let longer = mass_properties(&over).area > mass_properties(&under).area;
    // Lofts between open curves along rails: along arcs, flat between arcs, and the Coons patch in the tests. One to a point
    // reads back valid too, but OpenCASCADE's integral of it is 1.4e-3 out, and its mesh, refined, goes to the right one.
    let line = |a: (f64, f64), b: (f64, f64)| Wire { segs: vec![Seg { geom: SegGeom::Line { a: v2(a.0, a.1), b: v2(b.0, b.1) }, id: 0 }] };
    let cubic = |p: [(f64, f64); 4]| {
        let c = Spline::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], p.iter().map(|q| v3(q.0, q.1, 0.0)).collect(), vec![1.0; 4]).unwrap();
        Wire { segs: vec![Seg { geom: SegGeom::Spline(std::sync::Arc::new(c)), id: 0 }] }
    };
    let across_y = |y: f64| Frame { origin: v3(0.0, y, 0.0), x: Vec3::X, y: Vec3::Z, z: -Vec3::Y };
    let across_x = |x: f64| Frame { origin: v3(x, 0.0, 0.0), x: Vec3::Y, y: Vec3::Z, z: Vec3::X };
    let upright = |a: f64| { let x = v3(a.cos(), a.sin(), 0.0); Frame { origin: Vec3::ZERO, x, y: Vec3::Z, z: x.cross(Vec3::Z) } };
    let along = |curves: &[(Wire, Frame)], guides: &[(Wire, Frame)]| {
        let through: Vec<OpenSection> = curves.iter().map(|(w, f)| OpenSection::Curve(w, *f)).collect();
        loft_open_through(&through, &LoftOptions { guides: guides.iter().map(|(w, f)| (w, *f)).collect(), ..Default::default() }, 1).unwrap()
    };
    let quarter = [(line((5.0, 0.0), (5.0, 20.0)), upright(0.0)), (line((5.0, 0.0), (5.0, 20.0)), upright(PI / 2.0))];
    let arcs = [(arc(5.0, 0.0, PI / 2.0), Frame::WORLD), (arc(5.0, 0.0, PI / 2.0), Frame::translation(v3(0.0, 0.0, 20.0)))];
    let loft_tube = along(&quarter, &arcs);
    let side = |s: f64| (Wire { segs: vec![Seg { geom: SegGeom::Arc { center: v2(s * 5.0, 5.0), radius: 50f64.sqrt(), a0: if s > 0.0 { -PI / 4.0 } else { PI * 1.25 }, a1: if s > 0.0 { PI / 4.0 } else { PI * 0.75 } }, id: 0 }] }, Frame::WORLD);
    let loft_flat = along(&[(line((-10.0, 0.0), (10.0, 0.0)), across_y(0.0)), (line((-10.0, 0.0), (10.0, 0.0)), across_y(10.0))], &[side(-1.0), side(1.0)]);
    let loft_coons = along(
        &[(cubic([(0.0, 0.0), (10.0, 9.0), (28.0, 6.0), (40.0, 2.0)]), across_y(0.0)), (cubic([(0.0, 3.0), (14.0, -5.0), (25.0, 14.0), (40.0, 0.0)]), across_y(30.0))],
        &[(cubic([(0.0, 0.0), (8.0, 7.0), (20.0, 9.0), (30.0, 3.0)]), across_x(0.0)), (cubic([(0.0, 2.0), (12.0, -6.0), (18.0, -3.0), (30.0, 0.0)]), across_x(40.0))],
    );
    let list: Vec<(&str, &Body, f64)> = vec![
        ("loft_tube", &loft_tube, PI / 2.0 * 100.0),
        ("loft_flat", &loft_flat, 200.0 + 50.0 * (PI / 2.0 - 1.0)),
        ("loft_coons", &loft_coons, 1282.35178398),
        ("tube_extended", &tube_up, TAU * 5.0 * 12.0),
        ("dome_extended", &dome_down, TAU * 25.0 * (1.0 - (PI / 6.0 - 0.2).sin())),
        ("wavy_extended", &wavy_out, (length + 3.0) * 7.0),
        ("flange", &flange, 400.0 - 25.0 * PI + 10.0 * PI * if flange_up { 5.0 } else { 3.0 }),
        ("union", &union, 200.0 + 200.0 - 75.0),
        ("rounded", &rounded, (17.0 - 4.0 + PI) * 5.0),
        ("cut_off", &cut_off, (17.0 - 4.0 + 8.0f64.sqrt()) * 5.0),
        ("healed", &healed, 85.0),
        ("wavy_over", &over, length * 4.0 + if longer { bent.abs() } else { -bent.abs() }),
        ("wavy_under", &under, length * 4.0 - if longer { bent.abs() } else { -bent.abs() }),
        ("panel", &panel, 200.0),
        ("holed", &holed, PI * 91.0),
        ("tube", &tube, TAU * 5.0 * 8.0),
        ("dome", &dome, TAU * 5.0 * 2.5),
        ("ball", &ball, 100.0 * PI),
        ("panels", &panels, 85.0),
        ("wavy", &wavy, length * 4.0),
        ("cut_hole", &cut_hole, 1600.0 - PI * 25.0),
        ("slanted", &slanted, TAU * 5.0 * 4.0),
    ];
    let mut expected = String::new();
    for (name, body, area) in list {
        std::fs::write(format!("{dir}/{name}.step"), write_step(body, name)).unwrap();
        expected.push_str(&format!("{name} {area} {} {}\n", body.boundary_edges().len(), body.shells.len()));
    }
    // A sheet beside a solid, with both areas together.
    let both = write_step_bodies(&[&block, &panel], "both");
    std::fs::write(format!("{dir}/both.step"), both).unwrap();
    expected.push_str(&format!("both {} {} {}\n", mass_properties(&block).area + 200.0, panel.boundary_edges().len(), 2));
    std::fs::write(format!("{dir}/expected.txt"), expected).unwrap();
}

fn read(dir: &str) {
    let mut names: Vec<String> = std::fs::read_dir(dir).unwrap().filter_map(|e| e.ok()).map(|e| e.file_name().to_string_lossy().to_string()).filter(|n| n.starts_with("occt_") && n.ends_with(".step")).collect();
    names.sort();
    for name in names {
        let text = std::fs::read_to_string(format!("{dir}/{name}")).unwrap();
        match read_step_all(&text, 1) {
            Ok(bodies) => {
                let area: f64 = bodies.iter().map(|b| mass_properties(b).area).sum();
                let sheets = bodies.iter().filter(|b| b.sheet).count();
                let valid = bodies.iter().all(|b| validate(b).is_ok());
                let boundary: usize = bodies.iter().map(|b| b.boundary_edges().len()).sum();
                println!("{name} ok {area} {sheets} {} {valid} {boundary}", bodies.len());
            }
            Err(why) => println!("{name} refused {why}"),
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    match (args.get(1).map(String::as_str), args.get(2)) {
        (Some("write"), Some(dir)) => write(dir),
        (Some("read"), Some(dir)) => read(dir),
        _ => eprintln!("give write or read, and a folder"),
    }
}
