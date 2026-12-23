//! Draws a part with one of each kind of view and dimension, as SVG, PDF, DXF and PNG in the folder given: a long bracket
//! with a slanted end, a chamfer, a small slot and a row of holes.
use coreshape::boolean::{subtract, union};
use coreshape::*;
use coreshape_drawing::*;

fn main() {
    let dir = std::env::args().nth(1).unwrap_or_else(|| ".".into());
    let at = |x: f64, y: f64, z: f64| Frame { origin: v3(x, y, z), ..Frame::WORLD };
    // A bar 300 long, with a plate leaning at 30 degrees at its right end, holed square to its face.
    let bar = box_solid(&at(0.0, 0.0, 0.0), 300.0, 40.0, 15.0, 1).unwrap();
    let lean = Frame::new(v3(290.0, 0.0, 5.0), v3(30f64.to_radians().cos(), 0.0, -(30f64.to_radians().sin())), Vec3::Y);
    let plate = box_solid(&lean, 40.0, 70.0, 10.0, 2).unwrap();
    let mut part = union(&bar, &plate).unwrap();
    let o = lean.point(20.0, 50.0, -10.0);
    part = subtract(&part, &cylinder(&Frame::new(o, lean.z, lean.x), 9.0, 40.0, 3).unwrap()).unwrap();
    for (k, x) in [20.0, 45.0, 52.0, 250.0].into_iter().enumerate() {
        part = subtract(&part, &cylinder(&at(x, 20.0, -5.0), 2.5, 40.0, 4 + k as u32).unwrap()).unwrap();
    }
    // A 4 by 4 chamfer along the bar's top left edge.
    let wedge = Frame::new(v3(10.0, -5.0, 21.0), v3(-1.0, 0.0, 1.0), Vec3::Y);
    part = subtract(&part, &box_solid(&wedge, 50.0, 30.0, 20.0, 9).unwrap()).unwrap();
    let mut d = Drawing::default();
    d.title = Title { title: "Every kind".into(), part: "Bracket".into(), date: "2026-12-23".into(), ..Title::default() };
    d.sheet = "A2".into();
    let front = d.add_view(ViewKind::Front, None);
    let top = d.add_view(ViewKind::Top, None);
    let broken = |a: f64, b: f64| vec![Break { along: Along::Horizontal, from: v3(a, 0.0, 0.0), to: v3(b, 0.0, 0.0) }];
    d.views[0].breaks = broken(80.0, 230.0);
    d.views[1].breaks = broken(80.0, 230.0);
    d.add_view(ViewKind::Section { point: v3(0.0, 20.0, 0.0), normal: -Vec3::Y, letter: "A".into() }, None);
    d.views[2].breaks = broken(80.0, 230.0);
    let detail = d.add_view(ViewKind::Detail { of: front, center: v3(3.0, 0.0, 12.0), radius: 8.0, letter: "B".into() }, None);
    let aux = d.add_view(ViewKind::Auxiliary { of: front, normal: -lean.z, letter: "C".into() }, None);
    let p = Spot::At;
    d.add_dimension(detail, DimKind::Chamfer { a: p(v3(4.0, 0.0, 15.0)), b: p(v3(0.0, 0.0, 11.0)), edge: None }, 6.0, None).unwrap();
    d.add_dimension(detail, DimKind::Angle { a: [p(v3(4.0, 0.0, 15.0)), p(v3(8.0, 0.0, 15.0))], b: [p(v3(4.0, 0.0, 15.0)), p(v3(0.0, 0.0, 11.0))] }, 12.0, None).unwrap();
    d.add_dimension(front, DimKind::Angle { a: [p(v3(240.0, 0.0, 15.0)), p(v3(280.0, 0.0, 15.0))], b: [p(lean.point(0.0, 40.0, 0.0)), p(lean.point(0.0, 70.0, 0.0))] }, 12.0, None).unwrap();
    d.add_dimension(top, DimKind::Ordinate { origin: p(v3(0.0, 40.0, 0.0)), points: [20.0, 45.0, 52.0, 250.0].map(|x| p(v3(x, 20.0, 15.0))).to_vec(), along: Along::Horizontal }, 10.0, None).unwrap();
    d.add_dimension(aux, DimKind::Diameter { near: p(lean.point(20.0, 50.0, 0.0)) }, 6.0, None).unwrap();
    d.add_dimension(aux, DimKind::Distance { a: p(lean.point(0.0, 70.0, 0.0)), b: p(lean.point(20.0, 50.0, 0.0)), along: Along::Vertical }, 10.0, None).unwrap();
    let started = std::time::Instant::now();
    let page = page(&d, &part, &|_| Err(Error::InvalidInput("no references here".into()))).unwrap();
    println!("page in {:.2} s, scale {}, {} lines, {} texts, notes {:?}", started.elapsed().as_secs_f64(), format_scale(page.scale), page.lines.len(), page.texts.len(), page.notes);
    std::fs::write(format!("{dir}/kinds.svg"), out::svg(&page)).unwrap();
    std::fs::write(format!("{dir}/kinds.pdf"), out::pdf(&page)).unwrap();
    std::fs::write(format!("{dir}/kinds.dxf"), out::dxf(&page)).unwrap();
    std::fs::write(format!("{dir}/kinds.png"), out::png(&page, 4.0)).unwrap();
}
