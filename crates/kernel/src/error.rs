//! Kernel errors. Each one says what went wrong in terms a caller can show.

use crate::math::{v3, Vec3};
use std::fmt;

#[derive(Clone, Debug, PartialEq)]
pub enum Error {
    /// A 2D profile is open, self-intersecting or otherwise unusable.
    InvalidProfile(String),
    /// An argument is out of range.
    InvalidInput(String),
    /// A body failed the validity checks. Holds one line per defect.
    InvalidBody(Vec<String>),
    /// The input is too close to a degenerate case to decide reliably.
    NearDegenerate(String),
    /// A valid request that this kernel does not implement.
    Unsupported(String),
    /// An internal consistency check failed. This is a kernel bug or limit.
    Internal(String),
}

impl Error {
    /// The same, saying where at its end, unless it already names a place. What it said before stays as it was.
    pub(crate) fn at(mut self, p: Vec3) -> Error {
        if self.place().is_some() || !p.is_finite() {
            return self;
        }
        if let Error::InvalidProfile(s) | Error::InvalidInput(s) | Error::NearDegenerate(s) | Error::Unsupported(s) | Error::Internal(s) = &mut self {
            // "on this edge at", but a comma after a reason.
            let comma = if s.ends_with("on this edge") { "" } else { "," };
            s.push_str(&format!("{comma} at ({:.4}, {:.4}, {:.4})", p.x, p.y, p.z));
        }
        self
    }

    /// The first place this names, written as "(x, y, z)", to four decimals. It's how a program finds which edge or corner
    /// a refusal is about.
    pub fn place(&self) -> Option<Vec3> {
        let (Error::InvalidProfile(s) | Error::InvalidInput(s) | Error::NearDegenerate(s) | Error::Unsupported(s) | Error::Internal(s)) = self else {
            return None;
        };
        s.split('(').skip(1).find_map(|rest| {
            let (inside, _) = rest.split_once(')')?;
            let numbers: Vec<f64> = inside.split(", ").map(|x| x.parse().ok().filter(|x: &f64| x.is_finite())).collect::<Option<_>>()?;
            match numbers.as_slice() {
                [x, y, z] => Some(v3(*x, *y, *z)),
                _ => None,
            }
        })
    }
}

pub type Result<T> = std::result::Result<T, Error>;

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::InvalidProfile(s) => write!(f, "invalid profile: {s}"),
            Error::InvalidInput(s) => write!(f, "invalid input: {s}"),
            Error::InvalidBody(v) => write!(f, "invalid body: {}", v.join("; ")),
            Error::NearDegenerate(s) => write!(f, "near-degenerate input: {s}"),
            Error::Unsupported(s) => write!(f, "unsupported: {s}"),
            Error::Internal(s) => write!(f, "internal error: {s}"),
        }
    }
}

impl std::error::Error for Error {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_place_goes_at_the_end_once_and_reads_back() {
        let p = v3(1.0, -2.5, 3.00004);
        let e = Error::InvalidInput("a fillet of radius 3 doesn't fit on this edge".into()).at(p);
        assert_eq!(e.to_string(), "invalid input: a fillet of radius 3 doesn't fit on this edge at (1.0000, -2.5000, 3.0000)");
        assert_eq!(e.place(), Some(v3(1.0, -2.5, 3.0)));
        assert_eq!(e.clone().at(Vec3::ZERO), e, "it has one already");
        let e = Error::Unsupported("it runs off (by a lot)".into());
        assert_eq!(e.place(), None);
        assert_eq!(e.at(p).to_string(), "unsupported: it runs off (by a lot), at (1.0000, -2.5000, 3.0000)");
    }
}
