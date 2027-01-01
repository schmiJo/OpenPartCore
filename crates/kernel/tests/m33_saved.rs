//! Built imports as bytes: what's read back is what was written to the last bit, and anything else is refused.

use coreshape::blend::fillet_with_tools;
use coreshape::import::step::read_step_each;
use coreshape::profile::{PathBuilder, Profile, Wire};
use coreshape::saved::{body_bits, body_sum, header, read, write, Facts, Header, Part, SavedError, SavedImport, Use, VERSION};
use coreshape::spline::Spline;
use coreshape::*;
use std::f64::consts::TAU;
use std::sync::Arc;

/// Parts with every kind of surface and curve an import can have.
fn shapes() -> Vec<Body> {
    let at = |x: f64| Frame::translation(v3(x, 0.0, 0.0));
    let block = box_solid(&at(0.0), 20.0, 16.0, 10.0, 1).unwrap();
    let filleted = fillet_with_tools(&block, &[0, 1, 2], 2.0, 2).unwrap();
    let crossed = {
        let a = cylinder(&Frame::new(v3(0.0, 0.0, -15.0), Vec3::Z, Vec3::X), 6.0, 30.0, 1).unwrap();
        let b = cylinder(&Frame::new(v3(-15.0, 1.0, 0.0), Vec3::X, Vec3::Y), 4.0, 30.0, 2).unwrap();
        union(&a, &b).unwrap()
    };
    let oval = Spline::ellipse_arc(v3(0.0, 0.0, 0.0), Vec3::X, Vec3::Y, 8.0, 5.0, 0.0, TAU).unwrap();
    let extruded = extrude(&Profile::new(PathBuilder::new(v2(8.0, 0.0)).spline_to(oval).close()), &at(0.0), 12.0, 1).unwrap();
    let circle = |r: f64| Profile::new(Wire::circle(v2(0.0, 0.0), r));
    let lofted = loft(&[(&circle(6.0), at(0.0)), (&circle(3.0), Frame::translation(v3(1.0, 0.0, 9.0))), (&circle(5.0), Frame::translation(v3(0.0, 0.0, 20.0)))], 1).unwrap();
    let ball = subtract(&sphere(&at(0.0), 9.0, 1).unwrap(), &cone_frustum(&at(0.0), 4.0, 2.0, 20.0, 2).unwrap()).unwrap();
    vec![filleted, crossed, extruded, lofted, ball, torus(&at(0.0), 12.0, 3.0, 1).unwrap()]
}

fn saved() -> SavedImport {
    let list = shapes();
    let text = export::step::write_step_bodies(&list.iter().collect::<Vec<_>>(), "shapes");
    let step = read_step_each(&text, 4).unwrap();
    let mut out = SavedImport { header: Header { sha256: "0123456789abcdef".repeat(4), feature: 4, mode: 0 }, parts: Vec::new(), uses: Vec::new(), notes: vec!["left out ä thing".into()] };
    for (index, body, at) in step.uses() {
        let props = mass_properties(&body);
        let size = body.aabb().diagonal();
        let facts = Facts { props, report: validate(&body).unwrap(), points: reach_points(&body, &TessParams::for_size(size)) };
        // One without a mesh.
        let mesh = (index != 2).then(|| (size * 1e-3, Arc::new(tessellate(&body, &TessParams { chord: size * 1e-3, angle: 0.3 }).unwrap())));
        out.uses.push(Use { index: index as u32, part: out.parts.len(), at, name: (index != 1).then(|| format!("Teil {index} ß")) });
        out.parts.push(Part { body, facts, mesh });
    }
    // And the first once more, somewhere else.
    out.uses.push(Use { index: 9, part: 0, at: Frame::new(v3(50.0, 1.0 / 3.0, 0.0), Vec3::X, Vec3::Y), name: None });
    assert_eq!(out.parts.len(), 6);
    out
}

#[test]
fn whats_read_back_is_what_was_written_to_the_last_bit() {
    let a = saved();
    let kinds = |f: &dyn Fn(&Body) -> bool| a.parts.iter().any(|p| f(&p.body));
    assert!(kinds(&|b| b.faces.iter().any(|f| matches!(f.surface, Surface::Free { .. }))), "nothing free-form in this");
    assert!(kinds(&|b| b.edges.iter().any(|e| matches!(e.curve, Curve::Spline(_) | Curve::Sampled(_)))), "nothing curved freely in this");
    let bytes = write(&a).unwrap();
    assert_eq!(header(&bytes).unwrap(), a.header);
    let b = read(&bytes).unwrap();
    assert_eq!((&b.header, &b.notes, b.parts.len(), b.uses.len()), (&a.header, &a.notes, a.parts.len(), a.uses.len()));
    for (x, y) in a.parts.iter().zip(&b.parts) {
        assert!(body_bits(&x.body) == body_bits(&y.body));
        assert_eq!((x.facts.props, &x.facts.report, &x.facts.points), (y.facts.props, &y.facts.report, &y.facts.points));
        // Meshes keep 32 bits of each number.
        let (Some((c, m)), Some((d, n))) = (&x.mesh, &y.mesh) else {
            assert!(x.mesh.is_none() && y.mesh.is_none());
            continue;
        };
        assert_eq!((c, &m.triangles, &m.face_of_triangle, m.edge_lines.len()), (d, &n.triangles, &n.face_of_triangle, n.edge_lines.len()));
        let rounded = |p: &Vec3| v3(p.x as f32 as f64, p.y as f32 as f64, p.z as f32 as f64);
        assert!(m.positions.iter().map(rounded).eq(n.positions.iter().copied()) && m.normals.iter().map(rounded).eq(n.normals.iter().copied()));
        assert!(m.edge_lines.iter().flatten().map(rounded).eq(n.edge_lines.iter().flatten().copied()));
    }
    for (x, y) in a.uses.iter().zip(&b.uses) {
        assert_eq!((x.index, x.part, &x.name, x.at.origin, x.at.x, x.at.y, x.at.z), (y.index, y.part, &y.name, y.at.origin, y.at.x, y.at.y, y.at.z));
    }
    // And written again it's the same bytes.
    assert!(write(&b).unwrap() == bytes);
}

#[test]
fn a_bodys_sum_is_the_same_only_for_the_same_body() {
    let all = shapes();
    for (k, b) in all.iter().enumerate() {
        assert_eq!(body_sum(b), body_sum(&b.clone()));
        assert!(all[..k].iter().all(|x| body_sum(x) != body_sum(b)));
        // The last bit of one number, or one flag or name, from the first of it to the last.
        let mut others = vec![b.clone(); 4];
        others[0].vertices[0].x = f64::from_bits(b.vertices[0].x.to_bits() ^ 1);
        others[1].tolerance = f64::from_bits(b.tolerance.to_bits() ^ 1);
        others[2].sheet = !b.sheet;
        others[3].faces.last_mut().unwrap().tag.slot ^= 1;
        for o in &others {
            assert!(body_bits(o) != body_bits(b) && body_sum(o) != body_sum(b));
        }
    }
}

/// The same bytes as when `VERSION` was last raised. When this fails, importing, naming, measuring, meshing or the layout has
/// changed: raise `VERSION` in `saved.rs`, or apps go on showing what the old one made, and put the new hash here. Only for
/// one kind of machine, as another's sines differ in their last bit.
#[test]
#[cfg(all(target_arch = "x86_64", target_os = "linux"))]
fn the_version_goes_up_when_the_bytes_change() {
    let bytes = write(&saved()).unwrap();
    let hash = bytes.iter().fold(0xcbf29ce484222325u64, |h, b| (h ^ *b as u64).wrapping_mul(0x100000001b3));
    assert_eq!((VERSION, format!("{hash:016x}").as_str()), (1, "c36f60fe8d5208ea"), "see above");
}

#[test]
fn anything_else_is_refused_and_says_what_it_is() {
    let bytes = write(&saved()).unwrap();
    let why = |b: &[u8]| read(b).err();
    for n in (0..bytes.len()).step_by(bytes.len() / 300).chain([1, 8, 12, 16, 87, 88, bytes.len() - 1]) {
        assert_eq!(why(&bytes[..n]), Some(SavedError::CutOff), "{n} bytes of {}", bytes.len());
    }
    let changed = |at: usize, to: u8| {
        let mut b = bytes.clone();
        b[at] = to;
        b
    };
    assert_eq!(why(&changed(0, b'X')), Some(SavedError::Damaged));
    assert_eq!(why(b"ISO-10303-21;"), Some(SavedError::Damaged));
    assert_eq!(why(&changed(8, 200)), Some(SavedError::Version { found: 200, wanted: VERSION }));
    assert_eq!(header(&changed(8, 200)[..12]), Err(SavedError::Version { found: 200, wanted: VERSION }));
    assert_eq!(why(&changed(12, 77)), Some(SavedError::Target));
    assert_eq!(why(&[&bytes[..], &[0]].concat()), Some(SavedError::Damaged));
    let mut rng = Rng::new(11);
    for k in 0..400 {
        // Not in the version or the target, which say what they are, or a length, which can say it's cut off.
        let at = (rng.range(16.0, bytes.len() as f64) as usize).min(bytes.len() - 1);
        if (56..80).contains(&at) {
            continue;
        }
        assert_eq!(why(&changed(at, bytes[at] ^ 1 << (k % 8))), Some(SavedError::Damaged), "byte {at}");
    }
    let mut wrong = saved();
    wrong.header.sha256 = "not a hash".into();
    assert!(matches!(write(&wrong), Err(SavedError::NotSaveable(_))));
}
