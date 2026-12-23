//! Moving a sheet's boundary, against formulas for the area of what it comes to.

use coreshape::tess::open_only_at_boundary;
use coreshape::*;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

fn area(b: &Body) -> f64 {
    mass_properties(b).area
}

fn near(a: f64, b: f64, what: &str) {
    assert!((a - b).abs() < 1e-6 * b.abs().max(1.0), "{what}: {a} isn't {b}, off by {:.2e}", a - b);
}

fn sound(b: &Body) {
    assert!(b.sheet);
    validate(b).unwrap();
    let m = tessellate(b, &TessParams::for_size(b.aabb().diagonal())).unwrap();
    assert!(open_only_at_boundary(b, &m));
}

fn turned() -> Frame {
    Frame::new(v3(1.0, -2.0, 3.0), v3(0.3, 0.5, 1.0), v3(1.0, 0.2, 0.0))
}

fn line(a: Vec2, b: Vec2, id: u32) -> Seg {
    Seg { geom: SegGeom::Line { a, b }, id }
}

fn arc(center: Vec2, radius: f64, a0: f64, a1: f64, id: u32) -> Seg {
    Seg { geom: SegGeom::Arc { center, radius, a0, a1 }, id }
}

fn wire(segs: Vec<Seg>) -> Wire {
    Wire { segs }
}

/// The boundary edges whose middles, in this frame, pass a test.
fn edges(b: &Body, f: &Frame, pick: impl Fn(Vec3) -> bool) -> Vec<usize> {
    let list: Vec<usize> = b.boundary_edges().into_iter().filter(|e| pick(f.to_local(b.edges[*e].eval_mid()))).collect();
    assert!(!list.is_empty(), "no edge there");
    list
}

fn plate(w: f64, h: f64, f: &Frame) -> Body {
    fill(&Profile::new(Wire::rect(0.0, 0.0, w, h)), f, 1).unwrap()
}

#[test]
fn a_flat_panels_side_moves_over() {
    let f = turned();
    let p = plate(10.0, 6.0, &f);
    let right = edges(&p, &f, |q| q.x > 9.9);
    let out = extend_sheet(&p, &right, 2.5).unwrap();
    sound(&out);
    near(area(&out), 12.5 * 6.0, "out");
    assert_eq!((out.faces.len(), out.edges.len()), (1, 4));
    assert_eq!(out.faces[0].tag, p.faces[0].tag);
    let back = extend_sheet(&out, &edges(&out, &f, |q| q.x > 9.9), -2.5).unwrap();
    near(area(&back), 60.0, "back");
    for v in &back.vertices {
        assert!(p.vertices.iter().any(|w| w.dist(*v) < 1e-9));
    }
    // Every side at once, and two that meet.
    near(area(&extend_sheet(&p, &p.boundary_edges(), 1.0).unwrap()), 12.0 * 8.0, "all round");
    near(area(&extend_sheet(&p, &edges(&p, &f, |q| q.x > 9.9 || q.y > 5.9), 1.0).unwrap()), 11.0 * 7.0, "two");
    // In as far as it goes, and too far.
    assert!(extend_sheet(&p, &right, -10.0).is_err());
    assert!(extend_sheet(&p, &right, -11.0).is_err());
}

#[test]
fn slanted_and_round_neighbours_carry_on_as_they_are() {
    // A trapezium: the sides lean, so the far edge is longer than what it came from.
    let t = fill(&Profile::new(Wire::polygon(&[v2(0.0, 0.0), v2(10.0, 0.0), v2(8.0, 4.0), v2(1.0, 4.0)])), &Frame::WORLD, 1).unwrap();
    let bottom = edges(&t, &Frame::WORLD, |q| q.y < 0.1);
    let out = extend_sheet(&t, &bottom, 2.0).unwrap();
    // The bottom grows by 1/4 a side on the left and 1/2 on the right for each unit down.
    near(area(&out), 0.5 * (7.0 + 11.5) * 6.0, "trapezium");
    // A half disc's flat side: the arc goes on round.
    let half = fill(&Profile::new(wire(vec![arc(v2(0.0, 0.0), 5.0, 0.0, PI, 0), line(v2(-5.0, 0.0), v2(5.0, 0.0), 1)])), &Frame::WORLD, 1).unwrap();
    let flat = edges(&half, &Frame::WORLD, |q| q.y < 0.1);
    let out = extend_sheet(&half, &flat, 3.0).unwrap();
    let cap = 25.0 * (0.6f64).acos() - 3.0 * 4.0;
    near(area(&out), 25.0 * PI - 25.0 * 0.0 - (25.0 * (0.6f64).acos() - 12.0), "disc less a cap");
    assert!(cap > 0.0);
    // The arc's own edge, out and in.
    let round = edges(&half, &Frame::WORLD, |q| q.y > 1.0);
    let both = half.boundary_edges();
    near(area(&extend_sheet(&half, &round, -2.0).unwrap()), 4.5 * PI, "smaller half disc");
    let out = extend_sheet(&half, &both, 1.0).unwrap();
    let r: f64 = 6.0;
    near(area(&out), r * r * PI / 2.0 + (r * r * (1.0 / r).asin() + (r * r - 1.0).sqrt()), "both");
}

#[test]
fn a_hole_and_a_whole_disc() {
    let ring = fill(&Profile::new(Wire::circle(v2(0.0, 0.0), 8.0)).with_hole(Wire::circle(v2(0.0, 0.0), 3.0).reversed()), &turned(), 1).unwrap();
    let f = turned();
    let inner = edges(&ring, &f, |q| q.x.hypot(q.y) < 4.0);
    near(area(&extend_sheet(&ring, &inner, 1.0).unwrap()), PI * (64.0 - 4.0), "hole smaller");
    near(area(&extend_sheet(&ring, &inner, -1.0).unwrap()), PI * (64.0 - 16.0), "hole bigger");
    let e = extend_sheet(&ring, &inner, 3.5).unwrap_err().to_string();
    assert!(e.contains("shrink away"), "{e}");
    assert!(extend_sheet(&ring, &inner, -5.5).is_err());
    // A side pulled in past a hole altogether, so that neither crosses the other, and the hole is out in the open.
    let plate = fill(&Profile::new(Wire::rect(0.0, 0.0, 10.0, 6.0)).with_hole(Wire::circle(v2(8.0, 3.0), 1.0).reversed()), &f, 1).unwrap();
    let end = edges(&plate, &f, |q| q.x > 9.9);
    near(area(&extend_sheet(&plate, &end, -0.5).unwrap()), 57.0 - PI, "short of the hole");
    assert!(extend_sheet(&plate, &end, -2.0).is_err(), "through the hole");
    assert!(extend_sheet(&plate, &end, -5.0).is_err(), "past the hole");
}

#[test]
fn tubes_and_cones_and_curved_panels() {
    let f = turned();
    let tube = extrude_open(&Wire::circle(v2(0.0, 0.0), 4.0), &f, 10.0, 1).unwrap();
    let top = edges(&tube, &f, |q| q.z > 9.9);
    assert_eq!(top.len(), 2);
    let out = extend_sheet(&tube, &top, 3.0).unwrap();
    sound(&out);
    near(area(&out), TAU * 4.0 * 13.0, "tube");
    assert_eq!(out.faces.len(), 2);
    // Half of the rim only: that half grows, and the seams between them go on as its sides.
    let out = extend_sheet(&tube, &top[..1], 3.0).unwrap();
    sound(&out);
    near(area(&out), TAU * 4.0 * 10.0 + PI * 4.0 * 3.0, "half the rim");
    // A quarter of a cylinder, round by an arc's length.
    let panel = extrude_open(&wire(vec![arc(v2(0.0, 0.0), 5.0, 0.0, PI / 2.0, 0)]), &f, 6.0, 1).unwrap();
    let side = edges(&panel, &f, |q| q.x < 0.1);
    let out = extend_sheet(&panel, &side, 4.0).unwrap();
    near(area(&out), (2.5 * PI + 4.0) * 6.0, "round");
    // By a whole turn and an eighth it would come out looking as if it had gone an eighth.
    assert!(extend_sheet(&panel, &side, 5.0 * TAU * 1.125).is_err());
    // Past half a turn it takes two faces, and past a whole one it runs into itself.
    let out = extend_sheet(&panel, &side, 3.0 * PI).unwrap();
    sound(&out);
    near(area(&out), 5.5 * PI * 6.0, "past half a turn");
    let out = extend_sheet(&panel, &edges(&panel, &f, |_| true), 1.0).unwrap();
    near(area(&out), (2.5 * PI + 2.0) * 8.0, "every side");
    for d in [8.0 * PI, 9.0 * PI, 25.0 * PI] {
        assert!(extend_sheet(&panel, &side, d).is_err(), "{d}");
    }
    assert!(extend_sheet(&panel, &side, -9.0 * PI).is_err());
    // A cone from radius 3 to 6 over a height of 4, so 5 along its side: 5 more takes it to radius 9.
    let cone = revolve_open(&wire(vec![line(v2(3.0, 0.0), v2(6.0, 4.0), 0)]), &f, TAU, 1).unwrap();
    let wide = edges(&cone, &f, |q| q.z > 3.9);
    let out = extend_sheet(&cone, &wide, 5.0).unwrap();
    sound(&out);
    near(area(&out), PI * (3.0 + 9.0) * 10.0, "cone");
    let narrow = edges(&cone, &f, |q| q.z < 0.1);
    near(area(&extend_sheet(&cone, &narrow, 2.5).unwrap()), PI * (1.5 + 6.0) * 7.5, "cone in to its point");
    assert!(extend_sheet(&cone, &narrow, 5.0).is_err(), "to the point");
    assert!(extend_sheet(&cone, &narrow, 6.0).is_err(), "past the point");
}

#[test]
fn a_cones_straight_side_goes_out_square_to_itself() {
    // A cone panel laid flat is a piece of a ring, and its straight side moves over by the distance.
    let f = turned();
    let cone = revolve_open(&wire(vec![line(v2(3.0, 0.0), v2(6.0, 4.0), 0)]), &f, 1.0, 1).unwrap();
    let side = edges(&cone, &f, |q| q.y.atan2(q.x) > 0.9);
    let out = extend_sheet(&cone, &side, 1.0).unwrap();
    sound(&out);
    // The ring from slant 5 to 10, and next to it the strip between a radius and a line 1 off it.
    let strip = |r: f64| 0.5 * ((r * r - 1.0f64).sqrt() + r * r * (1.0 / r).asin());
    near(area(&out), 0.5 * (100.0 - 25.0) * 0.6 + strip(10.0) - strip(5.0), "cone's side");
    let back = extend_sheet(&out, &edges(&out, &f, |q| q.y.atan2(q.x) > 1.0), -1.0).unwrap();
    near(area(&back), area(&cone), "and back");
}

#[test]
fn balls_and_rings() {
    let f = turned();
    // A cap from 60 degrees up, brought down by an arc.
    let cap = revolve_open(&wire(vec![arc(v2(0.0, 0.0), 6.0, PI / 3.0, PI / 2.0, 0)]), &f, TAU, 1).unwrap();
    let rim = cap.boundary_edges();
    for down in [1.0, 6.0 * PI / 3.0, 9.0, -1.0] {
        let out = extend_sheet(&cap, &rim, down).unwrap_or_else(|e| panic!("{down}: {e}"));
        sound(&out);
        near(area(&out), TAU * 36.0 * (1.0 - (PI / 3.0 - down / 6.0).sin()), &format!("cap down {down}"));
    }
    // A torus's outer side, from one parallel to another.
    let (big, small) = (8.0, 2.0);
    let band = revolve_open(&wire(vec![arc(v2(big, 0.0), small, -0.5, 0.7, 0)]), &f, TAU, 1).unwrap();
    let area_of = |a: f64, b: f64| TAU * small * (big * (b - a) + small * (b.sin() - a.sin()));
    near(area(&band), area_of(-0.5, 0.7), "band");
    let top = edges(&band, &f, |q| q.z > 0.5);
    let out = extend_sheet(&band, &top, 1.2).unwrap();
    sound(&out);
    near(area(&out), area_of(-0.5, 1.3), "torus");
    // Round far enough that the tube takes more than half a turn.
    let out = extend_sheet(&band, &top, 5.0).unwrap();
    near(area(&out), area_of(-0.5, 3.2), "round the tube");
    // A torus's cut across the tube isn't followed by parallels, but comes back.
    let piece = revolve_open(&wire(vec![arc(v2(big, 0.0), small, -0.5, 0.7, 0)]), &f, 1.0, 1).unwrap();
    let side = edges(&piece, &f, |q| q.y.atan2(q.x) > 0.95);
    let out = extend_sheet(&piece, &side, 1.5).unwrap();
    sound(&out);
    assert!(area(&out) > area(&piece) + 1.5 * small * 1.2 * 0.95);
    let back = extend_sheet(&out, &edges(&out, &f, |q| q.y.atan2(q.x) > 1.05), -1.5).unwrap();
    near(area(&back), area(&piece), "back");
}

fn wavy(s: f64) -> Spline {
    Spline::through(&[v3(-s, 0.0, 0.0), v3(-s / 3.0, s / 2.0, 0.0), v3(s / 3.0, -s / 2.0, 0.0), v3(s, 0.0, 0.0)]).unwrap()
}

#[test]
fn swept_curves_carry_on_straight() {
    let f = turned();
    let c = wavy(6.0);
    let (t0, t1) = c.domain();
    let length = c.length(t0, t1);
    let panel = extrude_open(&wire(vec![Seg { geom: SegGeom::Spline(Arc::new(c.clone())), id: 0 }]), &f, 5.0, 1).unwrap();
    near(area(&panel), length * 5.0, "panel");
    let end = edges(&panel, &f, |q| q.x > 5.99);
    let out = extend_sheet(&panel, &end, 2.0).unwrap();
    sound(&out);
    near(area(&out), (length + 2.0) * 5.0, "end");
    let out = extend_sheet(&panel, &panel.boundary_edges(), 2.0).unwrap();
    sound(&out);
    near(area(&out), (length + 4.0) * 9.0, "all round");
    // What it's written down as reaches as far as the face does.
    for face in &out.faces {
        let Surface::Extruded { curve, .. } = &face.surface else { panic!() };
        near(curve.spline.length(curve.spline.domain().0, curve.spline.domain().1), length + 4.0, "its curve");
    }
    let back = extend_sheet(&out, &out.boundary_edges(), -2.0).unwrap();
    near(area(&back), length * 5.0, "back");
    // Turned about an axis: its end carries on as a cone does.
    let up = Spline::through(&[v3(4.0, 0.0, 0.0), v3(5.0, 2.0, 0.0), v3(4.5, 4.0, 0.0), v3(6.0, 6.0, 0.0)]).unwrap();
    let vase = revolve_open(&wire(vec![Seg { geom: SegGeom::Spline(Arc::new(up.clone())), id: 0 }]), &f, TAU, 1).unwrap();
    let d = up.derivative(up.domain().1).normalized();
    let out = extend_sheet(&vase, &edges(&vase, &f, |q| q.z > 5.9), 3.0).unwrap();
    sound(&out);
    near(area(&out) - area(&vase), PI * (6.0 + 6.0 + 3.0 * d.x) * 3.0, "vase");
}

/// A patch whose sides are straight and not square, bulging in the middle.
fn bulge() -> Body {
    let n = 4;
    let mut points = Vec::new();
    for i in 0..n {
        for j in 0..n {
            let inner = (1..3).contains(&i) && (1..3).contains(&j);
            points.push(v3(3.0 * i as f64 + 0.2 * j as f64, 3.0 * j as f64, if inner { 3.0 } else { 0.0 }));
        }
    }
    let knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let patch = Arc::new(coreshape::patch::Patch::new((3, 3), (knots.clone(), knots), (n, n), points, vec![1.0; n * n]).unwrap());
    let mut b = Body { sheet: true, ..Body::default() };
    let at = |u: f64, v: f64| patch.eval(u, v);
    let v: Vec<usize> = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)].iter().map(|x| b.add_vertex(at(x.0, x.1))).collect();
    let side = |along: bool, t: f64| Curve::Spline(Arc::new(patch.iso_curve(t, along).unwrap()));
    let lp = vec![b.add_edge(side(false, 0.0), 0.0, 1.0, v[0], v[1]), b.add_edge(side(true, 1.0), 0.0, 1.0, v[1], v[2]), b.add_edge(side(false, 1.0), 1.0, 0.0, v[2], v[3]), b.add_edge(side(true, 0.0), 1.0, 0.0, v[3], v[0])];
    b.add_face(Surface::Free { frame: Frame::WORLD, patch }, false, vec![lp], FaceTag { feature: 1, slot: 2 });
    b.compute_shells();
    validate(&b).unwrap();
    b
}

#[test]
fn a_free_form_patch_carries_on_along_its_tangents() {
    let b = bulge();
    let right = edges(&b, &Frame::WORLD, |q| q.x > 9.0);
    let out = extend_sheet(&b, &right, 2.0).unwrap();
    sound(&out);
    // What was there is still on it, and what's new meets it with one tangent plane.
    let (old, new) = (&b.faces[0].surface, &out.faces[0].surface);
    let Surface::Free { patch, .. } = old else { panic!() };
    for i in 0..=8 {
        for j in 0..=8 {
            let p = patch.eval(i as f64 / 8.0, j as f64 / 8.0);
            assert!(new.sdf(p).abs() < 1e-9);
            assert!(new.normal(p).dist(old.normal(p)) < 1e-7);
        }
    }
    // The strip is ruled, so its rulings are straight: each point of the new edge is on the tangent across the old side.
    let far = edges(&out, &Frame::WORLD, |q| q.x > 10.9);
    assert_eq!(far.len(), 1);
    for k in 1..8 {
        let p = out.coedge_point(Coedge { edge: far[0], reversed: false }, k as f64 / 8.0);
        let off = (0..=4000).map(|i| {
            let (q, du, _) = patch.derivs(1.0, i as f64 / 4000.0);
            let w = p - q;
            (w - du * (w.dot(du) / du.norm2())).norm()
        }).fold(f64::INFINITY, f64::min);
        assert!(off < 2e-3, "{off}");
    }
    // Its distance along the surface is what was asked: its area is a little over the side's length by 2.
    let back = extend_sheet(&out, &far, -2.0).unwrap();
    assert!((area(&back) - area(&b)).abs() < 1e-5 * area(&b), "{} {}", area(&back), area(&b));
    let all = extend_sheet(&b, &b.boundary_edges(), 1.0).unwrap();
    sound(&all);
}

#[test]
fn panels_at_a_fold() {
    let f = turned();
    let l = extrude_open(&wire(vec![line(v2(0.0, 0.0), v2(10.0, 0.0), 0), line(v2(10.0, 0.0), v2(10.0, 7.0), 1)]), &f, 5.0, 1).unwrap();
    // Both of the top edges: the fold goes on up between them.
    let top = edges(&l, &f, |q| q.z > 4.9);
    let out = extend_sheet(&l, &top, 2.0).unwrap();
    sound(&out);
    near(area(&out), 17.0 * 7.0, "both");
    assert_eq!((out.faces.len(), out.edges.len()), (2, 7));
    // One of them: that panel grows alone, with a side of its own along where the fold would be.
    let one = edges(&l, &f, |q| q.z > 4.9 && q.x < 9.0);
    let out = extend_sheet(&l, &one, 2.0).unwrap();
    sound(&out);
    near(area(&out), 10.0 * 7.0 + 7.0 * 5.0, "one");
    assert_eq!((out.faces.len(), out.edges.len()), (2, 8));
    // In, by itself, too.
    let out = extend_sheet(&l, &one, -2.0).unwrap();
    sound(&out);
    near(area(&out), 10.0 * 3.0 + 7.0 * 5.0, "one in");
    // Edges that meet at a slant go different ways at the fold, and each panel gets its own.
    let cut = trim_sheet_by_plane(&l, f.point(0.0, 0.0, 4.0), f.dir_to_world(v3(0.3, 0.1, 1.0)), Keep::Inside).unwrap();
    let was = area(&cut);
    let slant = edges(&cut, &f, |q| q.z > 0.1 && (q.x - 10.0).abs() < 1e-6 && q.y > 0.1 && q.y < 6.9 || q.z > 0.1 && q.y.abs() < 1e-6 && q.x > 0.1 && q.x < 9.9);
    assert_eq!(slant.len(), 2);
    let out = extend_sheet(&cut, &slant, 1.0).unwrap();
    sound(&out);
    // Each strip's area is its width by the average of its two sides' lengths, which lean as the uprights do.
    let strip = |run: f64, slope: f64| run * (1.0 + slope * slope).sqrt();
    near(area(&out) - was, strip(10.0, 0.3) + strip(7.0, 0.1), "slanted");
}

#[test]
fn only_a_sheets_boundary_moves() {
    let solid = box_solid(&Frame::WORLD, 1.0, 1.0, 1.0, 1).unwrap();
    assert!(extend_sheet(&solid, &[0], 1.0).unwrap_err().to_string().contains("sheet"));
    let l = extrude_open(&wire(vec![line(v2(0.0, 0.0), v2(10.0, 0.0), 0), line(v2(10.0, 0.0), v2(10.0, 7.0), 1)]), &Frame::WORLD, 5.0, 1).unwrap();
    let uses = l.edge_uses();
    let fold = (0..l.edges.len()).find(|e| uses[*e].len() == 2).unwrap();
    assert!(extend_sheet(&l, &[fold], 1.0).unwrap_err().to_string().contains("between two faces"));
    assert!(extend_sheet(&l, &[], 1.0).is_err());
    assert!(extend_sheet(&l, &[99], 1.0).is_err());
    for d in [0.0, f64::NAN, f64::INFINITY] {
        assert!(extend_sheet(&l, &l.boundary_edges(), d).is_err());
    }
}

#[test]
fn a_sheet_that_would_run_into_itself_is_refused() {
    // A U, whose arms lean in: carried up, they'd cross.
    let u = extrude_open(&wire(vec![line(v2(-1.0, 5.0), v2(-3.0, 0.0), 0), line(v2(-3.0, 0.0), v2(3.0, 0.0), 1), line(v2(3.0, 0.0), v2(1.0, 5.0), 2)]), &Frame::WORLD, 5.0, 1).unwrap();
    let tips = edges(&u, &Frame::WORLD, |q| q.y > 4.9);
    extend_sheet(&u, &tips, 2.0).unwrap();
    let e = extend_sheet(&u, &tips, 4.0).unwrap_err().to_string();
    assert!(e.contains("run into itself"), "{e}");
}

#[test]
fn up_to_a_solid_and_up_to_a_sheet() {
    let f = Frame::WORLD;
    let p = plate(10.0, 6.0, &f);
    let right = edges(&p, &f, |q| q.x > 9.9);
    // A cylinder standing across the way: the edge ends up on it.
    let post = cylinder(&Frame::translation(v3(20.0, 3.0, -5.0)), 6.0, 10.0, 2).unwrap();
    let out = extend_sheet_to(&p, &right, &post).unwrap();
    sound(&out);
    // The circle's middle is at 20 and the panel is 6 wide, 3 either side of it.
    near(area(&out), 20.0 * 6.0 - (3.0 * 27f64.sqrt() + 36.0 * 0.5f64.asin()), "post");
    // One too narrow for all of the edge to reach.
    let thin = cylinder(&Frame::translation(v3(20.0, 3.0, -5.0)), 2.0, 10.0, 2).unwrap();
    assert!(extend_sheet_to(&p, &right, &thin).is_err());
    // A slanted wall.
    let wall = extrude_open(&wire(vec![line(v2(12.0, -10.0), v2(18.0, 20.0), 0)]), &Frame::translation(v3(0.0, 0.0, -5.0)), 10.0, 3).unwrap();
    let out = extend_sheet_to(&p, &right, &wall).unwrap();
    sound(&out);
    near(area(&out), 6.0 * (12.0 + 13.0 * 0.2), "wall");
    // A tube up to a slanted plane's worth of a wall.
    let tube = extrude_open(&Wire::circle(v2(0.0, 0.0), 2.0), &f, 5.0, 1).unwrap();
    let roof = fill(&Profile::new(Wire::rect(-10.0, -10.0, 20.0, 20.0)), &Frame::new(v3(0.0, 0.0, 9.0), v3(0.4, 0.0, 1.0), Vec3::X), 3).unwrap();
    let out = extend_sheet_to(&tube, &edges(&tube, &f, |q| q.z > 4.9), &roof).unwrap();
    sound(&out);
    near(area(&out), TAU * 2.0 * 9.0, "roof");
}
