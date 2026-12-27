//! What `faces_list` gives of a face's middle and its area, for queries to go by the same.

use coreshape::error::Result;
use coreshape::math::Vec3;
use coreshape::surface::Surface;
use coreshape::topo::Body;
use coreshape::{tessellate, TessParams};

/// What a body's facets say of its faces.
pub struct Facets {
    /// Each face's area by its facets, which fall short of a round edge.
    pub area: Vec<f64>,
    /// The middle of each face, on its surface.
    pub center: Vec<Vec3>,
}

impl Facets {
    pub fn of(body: &Body) -> Result<Facets> {
        let mesh = tessellate(body, &TessParams::for_size(body.aabb().diagonal()))?;
        let n = body.faces.len();
        let mut area = vec![0.0; n];
        let mut sum = vec![Vec3::ZERO; n];
        // How far from its axis each face is, over its area, and at most.
        let (mut away, mut reach) = (vec![0.0; n], vec![0.0f64; n]);
        let axes: Vec<_> = body.faces.iter().map(|f| f.surface.axis()).collect();
        for (t, &f) in mesh.triangles.iter().zip(&mesh.face_of_triangle) {
            let (a, b, c) = (mesh.positions[t[0] as usize], mesh.positions[t[1] as usize], mesh.positions[t[2] as usize]);
            let w = (b - a).cross(c - a).norm() / 2.0;
            area[f as usize] += w;
            sum[f as usize] += (a + b + c) * (w / 3.0);
            if let Some((o, z)) = axes[f as usize] {
                for q in [a, b, c] {
                    let r = (q - o).cross(z).norm();
                    away[f as usize] += r * w / 3.0;
                    reach[f as usize] = reach[f as usize].max(r);
                }
            }
        }
        let middle = |i: usize| {
            let face = &body.faces[i];
            let center = sum[i] * (1.0 / area[i].max(1e-300));
            match face.surface.axis().filter(|_| !matches!(face.surface, Surface::Cylinder { .. })) {
                // The middle of a face round an axis is well inside it, and what's nearest there can be past the face's end. So it's
                // the middle of how far out the face is and how far along, on the side the face is.
                Some((o, z)) => {
                    let side = center - o - z * (center - o).dot(z);
                    if side.norm() > 1e-6 * reach[i] {
                        face.surface.project(o + z * (center - o).dot(z) + side.normalized() * (away[i] / area[i].max(1e-300)))
                    } else {
                        face.surface.project(center)
                    }
                }
                None => face.surface.project(center),
            }
        };
        let center = (0..n).map(middle).collect();
        Ok(Facets { area, center })
    }
}

/// The areas of some of a body's faces: exact for a plane, cylinder, cone, sphere or torus, and for any other, which is slow to
/// measure, by its facets, which are asked for only if there is one.
pub fn shown_areas<'a>(body: &Body, faces: &[usize], facets: impl FnOnce() -> Result<&'a Facets>) -> Result<Vec<f64>> {
    let is_plain = |i: usize| matches!(body.faces[i].surface, Surface::Plane(_) | Surface::Cylinder { .. } | Surface::Cone { .. } | Surface::Sphere { .. } | Surface::Torus { .. });
    let plain: Vec<usize> = faces.iter().copied().filter(|&i| is_plain(i)).collect();
    let mut exact = coreshape::mass::face_areas(body, &plain).into_iter();
    let facets = if plain.len() < faces.len() { Some(facets()?) } else { None };
    Ok(faces.iter().map(|&i| if is_plain(i) { exact.next().unwrap_or(0.0) } else { facets.map_or(0.0, |f| f.area[i]) }).collect())
}
