//! About how much memory bodies take, for whoever keeps some only as long as there's room.

use crate::curve::Curve;
use crate::surface::Surface;
use crate::topo::{Body, Coedge, Edge, Face};
use std::collections::HashSet;
use std::sync::Arc;

/// About how many bytes a body takes, with what's been worked out of its surfaces so far. Bodies share splines, patches and
/// traced curves: those in `seen` already, by where they are in memory, aren't counted again, and the rest go in.
pub fn body_memory(b: &Body, seen: &mut HashSet<usize>) -> usize {
    let mut sum = size_of::<Body>() + b.vertices.len() * 24 + b.shells.iter().map(|s| 24 + s.len() * 8).sum::<usize>();
    for e in &b.edges {
        sum += size_of::<Edge>();
        match &e.curve {
            Curve::Sampled(s) => {
                if seen.insert(Arc::as_ptr(s) as usize) {
                    sum += s.memory() + surface_memory(&s.surfaces.0, seen) + surface_memory(&s.surfaces.1, seen);
                }
            }
            Curve::Spline(s) => {
                if seen.insert(Arc::as_ptr(s) as usize) {
                    sum += s.memory();
                }
            }
            Curve::Line { .. } | Curve::Circle { .. } | Curve::Ellipse { .. } => {}
        }
    }
    for f in &b.faces {
        sum += size_of::<Face>() + f.loops.iter().map(|l| 24 + l.len() * size_of::<Coedge>()).sum::<usize>();
        sum += (f.origin.copies.len() + f.origin.between.len() + f.origin.also.len()) * 8 + surface_memory(&f.surface, seen);
    }
    sum
}

fn surface_memory(s: &Surface, seen: &mut HashSet<usize>) -> usize {
    match s {
        Surface::Extruded { curve, .. } | Surface::Revolved { curve, .. } if seen.insert(Arc::as_ptr(curve) as usize) => curve.spline.memory(),
        Surface::Free { patch, .. } if seen.insert(Arc::as_ptr(patch) as usize) => patch.memory(),
        _ => 0,
    }
}
