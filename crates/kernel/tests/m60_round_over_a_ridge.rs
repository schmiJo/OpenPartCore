//! Fillets on a chamfer along a slanted rim. Where the wall below turns from flat to round, the chamfer has a slight ridge
//! across it, which the ball gets over in a jump.

use coreshape::boolean::subtract;
use coreshape::profile::PathBuilder;
use coreshape::*;

const ON: BlendOptions = BlendOptions { propagate: true };
const CHAMFER: f64 = 1.5;

/// A block whose top falls by `slope` along x, and a slot down through it that's round at its high end and open at its low one.
struct Slot {
    slope: f64,
    half: f64,
}

impl Slot {
    /// The block with the slot's rim chamfered, and the edges where the chamfer meets the slot's wall.
    fn chamfered(&self) -> (Body, Vec<usize>) {
        let front = Frame { origin: v3(0.0, 20.0, 0.0), x: v3(1.0, 0.0, 0.0), y: v3(0.0, 0.0, 1.0), z: v3(0.0, -1.0, 0.0) };
        let outline = Wire::polygon(&[v2(0.0, 0.0), v2(32.0, 0.0), v2(32.0, 30.0 - 32.0 * self.slope), v2(0.0, 30.0)]);
        let block = extrude(&Profile::new(outline), &front, 40.0, 1).unwrap();
        let h = self.half;
        let shape = PathBuilder::new(v2(40.0, -h)).line_to(v2(40.0, h)).line_to(v2(14.0, h)).arc_to(v2(14.0, -h), v2(14.0, 0.0), true).close();
        let tool = extrude(&Profile::new(shape), &Frame { origin: v3(0.0, 0.0, -1.0), ..Frame::WORLD }, 40.0, 2).unwrap();
        let part = subtract(&block, &tool).unwrap();
        let rim = v3(14.0 - h, 0.0, 30.0 - (14.0 - h) * self.slope);
        let rim = (0..part.edges.len()).find(|&e| part.edges[e].curve.closest(rim, part.edges[e].t0, part.edges[e].t1).1 < 1e-7).unwrap();
        let part = chamfer_with(&part, &[rim], CHAMFER, ON, 3).unwrap();
        let uses = part.edge_uses();
        let of = |e: usize, feature: u32| uses[e].iter().any(|u| part.faces[u.0].tag.feature == feature);
        let edges = (0..part.edges.len()).filter(|&e| of(e, 3) && of(e, 2)).collect();
        (part, edges)
    }

    /// How far a place in the block is from the slot's wall.
    fn from_wall(&self, p: Vec3) -> f64 {
        (if p.x > 14.0 { p.y.abs() } else { v2(p.x - 14.0, p.y).norm() }) - self.half
    }
}

/// What a round takes off along these edges, from its section's area by the angle between the faces, which leaves out how the
/// edge bends.
fn taken_off(part: &Body, edges: &[usize], r: f64) -> f64 {
    const STEPS: usize = 400;
    let uses = part.edge_uses();
    let mut sum = 0.0;
    for &e in edges {
        let edge = &part.edges[e];
        let at = |k: f64| edge.curve.eval(edge.t0 + (edge.t1 - edge.t0) * k / STEPS as f64);
        for k in 0..STEPS {
            let p = at(k as f64 + 0.5);
            let [a, b] = [0, 1].map(|i| part.faces[uses[e][i].0].outward_normal(p));
            let turn = a.dot(b).clamp(-1.0, 1.0).acos();
            sum += at(k as f64).dist(at(k as f64 + 1.0)) * r * r * ((turn / 2.0).tan() - turn / 2.0);
        }
    }
    sum
}

/// The round is as asked: its volume is right, and a ball that touches it anywhere touches the wall and the chamfer too.
fn check(slot: &Slot, part: &Body, edges: &[usize], r: f64, out: Result<Body>) -> f64 {
    let what = format!("slope {}, half width {}, radius {r}", slot.slope, slot.half);
    let out = out.unwrap_or_else(|why| panic!("{what}: {why}"));
    validate(&out).unwrap_or_else(|why| panic!("{what}: {why:?}"));
    let (got, want) = (mass_properties(part).volume - mass_properties(&out).volume, taken_off(part, edges, r));
    assert!((got - want).abs() < 0.02 * want, "{what}: {got} for {want}");
    let chamfer = part.faces.iter().find(|f| f.tag.feature == 3 && matches!(f.surface, Surface::Free { .. })).unwrap();
    let mut looks = 0;
    for face in out.faces.iter().filter(|f| f.tag.feature == 4) {
        let Surface::Free { frame, patch } = &face.surface else { continue };
        let ((u0, u1), (v0, v1)) = patch.domain();
        for (i, j) in (0..=4).flat_map(|i| (0..=300).map(move |j| (i, j))) {
            let p = frame.to_world(patch.eval(u0 + (u1 - u0) * i as f64 / 4.0, v0 + (v1 - v0) * j as f64 / 300.0));
            // Past the block's end the chamfer's face goes on straight, which isn't a place to check.
            if p.x > 31.9 {
                continue;
            }
            // The centre by the round's own direction, then moved to where it's as far as asked from the wall and the chamfer, in
            // the section the point is in.
            let mut centre = p - face.outward_normal(p) * r;
            for _ in 0..12 {
                let to_slot = if centre.x > 14.0 { v3(0.0, centre.y, 0.0) } else { v3(centre.x - 14.0, centre.y, 0.0) }.normalized();
                let up = chamfer.outward_normal(centre);
                let (a, b, c) = (r - slot.from_wall(centre), chamfer.surface.sdf(centre).abs() - r, to_slot.dot(up));
                let det = 1.0 - c * c;
                centre = centre + to_slot * ((a - b * c) / det) + up * ((b - a * c) / det);
                let along = to_slot.cross(up).normalized();
                centre = centre + along * (p - centre).dot(along);
            }
            let (wall, slant, off) = (slot.from_wall(centre) - r, chamfer.surface.sdf(centre).abs() - r, p.dist(centre) - r);
            assert!(wall.abs() < 2e-6 && slant.abs() < 2e-6 && off.abs() < 2e-6, "{what}: {wall:e} off the wall, {slant:e} off the chamfer and {off:e} off the ball at {p:?}");
            looks += 1;
        }
    }
    assert!(looks > 1000, "{what}: only {looks} places");
    got
}

fn rounded(slope: f64, half: f64, radii: &[f64]) {
    let slot = Slot { slope, half };
    let (part, edges) = slot.chamfered();
    assert_eq!(edges.len(), 3);
    for &r in radii {
        check(&slot, &part, &edges, r, fillet_with(&part, &edges[..1], r, ON, 4));
    }
}

#[test]
fn on_a_shallow_slope() {
    rounded(0.3, 5.0, &[1.0, 2.0]);
}

#[test]
fn on_a_middling_slope() {
    rounded(0.5, 5.0, &[1.0, 1.5]);
}

#[test]
fn round_a_wider_slot() {
    rounded(0.5, 7.0, &[0.5, 3.0]);
}

#[test]
fn on_a_steep_slope() {
    rounded(0.7, 6.0, &[1.0, 2.0]);
}

/// Told what to do with edges in its way it's the same round, as there are none.
#[test]
fn told_to_keep_or_move_edges() {
    let slot = Slot { slope: 0.5, half: 5.0 };
    let (part, edges) = slot.chamfered();
    let [keep, moved] = [Overflow::Keep, Overflow::Move].map(|o| check(&slot, &part, &edges, 1.0, fillet_overflow(&part, &edges[..1], 1.0, o, ON, 4)));
    assert!((keep - moved).abs() < 1e-9, "{keep} and {moved}");
}
