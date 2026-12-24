//! A measurement: what a fresh browser instance would do with a saved STEP import, a step at a time, for Node to time. See
//! `src/saved.rs` and `scripts/time_saved.mjs`.

use coreshape::saved::{checksum, read, read_meshes, Saved};
use coreshape::{mass_properties, reach_points, tessellate, validate, Aabb, Body, Mesh, TessParams};
use std::cell::RefCell;

#[derive(Default)]
struct Held {
    bytes: Vec<u8>,
    saved: Saved,
    placed: Vec<Body>,
    whole: Body,
    meshes: Vec<Mesh>,
    buffers: (Vec<f32>, Vec<f32>, Vec<u32>, Vec<u32>, Vec<f32>),
}

thread_local! {
    static HELD: RefCell<Held> = RefCell::new(Held::default());
}

fn with(f: impl FnOnce(&mut Held) -> usize) -> usize {
    HELD.with(|h| f(&mut h.borrow_mut()))
}

#[no_mangle]
pub extern "C" fn room(n: usize) -> *const u8 {
    with(|h| {
        h.bytes = vec![0; n];
        h.bytes.as_ptr() as usize
    }) as *const u8
}

/// Only the checksum, which `solids` works out too.
#[no_mangle]
pub extern "C" fn sum() -> usize {
    with(|h| checksum(&h.bytes) as usize)
}

/// The number of parts read, or 0 if the bytes were refused.
#[no_mangle]
pub extern "C" fn solids() -> usize {
    with(|h| {
        h.saved = read(&h.bytes).unwrap_or_default();
        h.saved.parts.len()
    })
}

#[no_mangle]
pub extern "C" fn let_go_of_bytes() -> usize {
    with(|h| {
        h.bytes = Vec::new();
        0
    })
}

#[no_mangle]
pub extern "C" fn place() -> usize {
    with(|h| {
        h.placed = h.saved.placed(1);
        h.placed.len()
    })
}

#[no_mangle]
pub extern "C" fn whole() -> usize {
    with(|h| {
        h.whole = Body::side_by_side(&h.placed.iter().collect::<Vec<_>>());
        h.whole.faces.len()
    })
}

/// Each copy's bounds, from the points saved with its part.
#[no_mangle]
pub extern "C" fn bounds() -> usize {
    with(|h| {
        let mut all = Aabb::EMPTY;
        for u in &h.saved.uses {
            h.saved.facts[u.part].points.iter().for_each(|p| all.add(u.at.to_world(*p)));
        }
        all.diagonal() as usize
    })
}

/// A display mesh of each part, as fine as SchmiShape's engine makes it.
#[no_mangle]
pub extern "C" fn meshes() -> usize {
    with(|h| {
        let params = display(&h.saved);
        h.meshes = h.saved.parts.iter().map(|b| tessellate(b, &params).unwrap()).collect();
        h.meshes.iter().map(|m| m.triangles.len()).sum()
    })
}

/// The meshes from the bytes handed over, in place of `meshes`.
#[no_mangle]
pub extern "C" fn saved_meshes() -> usize {
    with(|h| {
        h.meshes = read_meshes(&h.bytes).unwrap_or_default();
        h.meshes.iter().map(|m| m.triangles.len()).sum()
    })
}

/// Each part's mesh moved to each of its places, in the buffers a page takes.
#[no_mangle]
pub extern "C" fn buffers() -> usize {
    with(|h| {
        let mut out: (Vec<f32>, Vec<f32>, Vec<u32>, Vec<u32>, Vec<f32>) = Default::default();
        let mut first_face = 0;
        for u in &h.saved.uses {
            let m = &h.meshes[u.part];
            let base = (out.0.len() / 3) as u32;
            for p in &m.positions {
                let q = u.at.to_world(*p);
                out.0.extend_from_slice(&[q.x as f32, q.y as f32, q.z as f32]);
            }
            for n in &m.normals {
                let q = u.at.dir_to_world(*n);
                out.1.extend_from_slice(&[q.x as f32, q.y as f32, q.z as f32]);
            }
            let start = out.2.len();
            out.2.resize(start + m.positions.len(), 0);
            for (t, f) in m.triangles.iter().zip(&m.face_of_triangle) {
                for v in t {
                    out.2[start + *v as usize] = f + first_face;
                    out.3.push(base + v);
                }
            }
            for line in &m.edge_lines {
                for s in line.windows(2) {
                    for p in s {
                        let q = u.at.to_world(*p);
                        out.4.extend_from_slice(&[q.x as f32, q.y as f32, q.z as f32]);
                    }
                }
            }
            first_face += h.saved.parts[u.part].faces.len() as u32;
        }
        h.buffers = out;
        h.buffers.3.len() / 3
    })
}

/// How many parts are valid.
#[no_mangle]
pub extern "C" fn check() -> usize {
    with(|h| h.saved.parts.iter().filter(|b| validate(b).is_ok()).count())
}

/// What the summary would measure, if it weren't saved.
#[no_mangle]
pub extern "C" fn measure() -> usize {
    with(|h| {
        let volumes: f64 = h.saved.parts.iter().map(|b| mass_properties(b).volume).sum();
        let points: usize = h.saved.parts.iter().map(|b| reach_points(b, &TessParams::for_size(b.aabb().diagonal())).len()).sum();
        volumes as usize + points
    })
}

fn display(saved: &Saved) -> TessParams {
    let boxes: Vec<Aabb> = saved.parts.iter().map(|b| b.aabb()).collect();
    let mut all = Aabb::EMPTY;
    for u in &saved.uses {
        let b = &boxes[u.part];
        for x in [b.min.x, b.max.x] {
            for y in [b.min.y, b.max.y] {
                for z in [b.min.z, b.max.z] {
                    all.add(u.at.to_world(coreshape::v3(x, y, z)));
                }
            }
        }
    }
    TessParams { chord: (all.diagonal() * 5e-4).max(1e-4), angle: 11f64.to_radians() }
}
