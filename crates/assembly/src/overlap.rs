//! Whether two placed parts are in the same place, however slightly off a mate or a file has put them.
//!
//! Parts that touch are what an assembly is made of, and where each is placed is only right to some rounding, so nearly
//! every pair of faces that ought to lie on each other are really a ten-millionth of a millimetre apart, or into each other.
//! So two parts count as overlapping only if one would have to move by more than [`SLACK`] to be out of the other.
//!
//! Where a Boolean can't tell such faces apart, one part is laid exactly on the other and asked about there. That moves
//! it, and moving a part by `d` changes the volume it shares with another by no more than `d` times the area of either. So
//! each answer either holds for the parts where they really are, or comes with the most it can be off by, or isn't given.

use coreshape::boolean::{intersect, settle};
use coreshape::{mass_properties, Body, Error};

/// Parts that a move this small, in millimetres, takes out of each other only touch. It's how far a corner of the box
/// around the part goes. The mates in the assemblies looked at were off by up to half of this.
pub const SLACK: f64 = 2e-6;

/// The furthest a part is moved to lay it on another. Past [`SLACK`] that can still show that parts overlap, but not that they don't.
const FURTHEST: f64 = 2e-5;

/// Volumes below this are nothing, in cubic millimetres.
const NOTHING: f64 = 1e-9;

/// What two parts share.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Overlap {
    pub volume: f64,
    /// The most that `volume` can be off by because a part had to be moved to work it out. Zero if none was.
    pub off_by: f64,
}

fn shared(a: &Body, b: &Body) -> Result<f64, Error> {
    let common = intersect(a, b)?;
    Ok(if common.faces.is_empty() { 0.0 } else { mass_properties(&common).volume })
}

/// What two solids share, if they do more than touch. An error says why it couldn't be told.
pub fn overlap(a: &Body, b: &Body) -> Result<Option<Overlap>, String> {
    let direct = shared(a, b);
    if matches!(direct, Ok(volume) if volume <= NOTHING) {
        return Ok(None);
    }
    let area = mass_properties(a).area.min(mass_properties(b).area);
    let as_it_is = |volume: f64| Some(Overlap { volume, off_by: 0.0 });
    if let Ok(volume) = direct {
        // More than any move within the slack could undo.
        if volume > SLACK * area {
            return Ok(as_it_is(volume));
        }
    }
    // The faces that are nearest first, so that a part isn't moved further than it takes.
    let mut most_known: Option<f64> = None;
    let mut last = 0.0;
    for (most, gap) in [(SLACK / 10.0, 0.0), (SLACK, 0.0), (SLACK, SLACK / 4.0), (FURTHEST, 0.0)] {
        if direct.is_ok() && most > SLACK {
            break;
        }
        let Some(to) = settle(a, b, most, gap).filter(|to| to.moved != last) else { continue };
        last = to.moved;
        let Ok(volume) = shared(a, &b.transformed(&to.by)) else { continue };
        let off_by = to.moved * area;
        if volume <= NOTHING && to.moved <= SLACK {
            return Ok(None);
        }
        if direct.is_err() && volume > off_by {
            return Ok(Some(Overlap { volume, off_by }));
        }
        most_known = Some(most_known.map_or(volume + off_by, |m: f64| m.min(volume + off_by)));
    }
    match (direct, most_known) {
        (Ok(volume), _) => Ok(as_it_is(volume)),
        (Err(why), Some(most)) => Err(format!("they share at most {most:.1e} mm\u{b3}, but whether they do at all can't be told: {why}")),
        (Err(why), None) => Err(why.to_string()),
    }
}
