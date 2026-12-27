//! What's wrong with a sketch as data, for a program that shows it where it belongs, such as at a line of text: the
//! constraint, the entities, and a word for the reason that stays the same however the message is put.

use crate::json::Value;
use crate::model::*;
use crate::solve::{ErrorKind, SketchError};

macro_rules! reasons {
    ($($(#[$doc:meta])* $name:ident = $word:literal,)*) => {
        /// Why something in a sketch is at fault. Words are only ever added: what one means doesn't change.
        #[derive(Clone, Copy, Debug, PartialEq, Eq)]
        pub enum Reason {
            $($(#[$doc])* $name,)*
        }

        impl Reason {
            pub const ALL: &'static [Reason] = &[$(Reason::$name),*];

            /// The word it has in JSON.
            pub fn word(self) -> &'static str {
                match self {
                    $(Reason::$name => $word,)*
                }
            }
        }
    };
}

reasons! {
    // Reading.
    /// A field that isn't known here.
    UnknownField = "unknown_field",
    /// A field that has to be there isn't.
    MissingField = "missing_field",
    /// There's no entity or constraint of this type.
    UnknownType = "unknown_type",
    /// A field's value isn't of the kind it has to be, or an expression can't be read or worked out.
    BadValue = "bad_value",
    /// A reference that isn't written like "7", "7.start" or "origin".
    BadReference = "bad_reference",
    /// A part of an entity where a whole one is needed.
    NotWhole = "not_whole",
    /// Two have the same id.
    IdTwice = "id_twice",
    /// A reference dimension of a kind that has no value.
    NoValue = "no_value",
    /// A spline whose points, knots, weights or degree don't go together.
    BadSpline = "bad_spline",
    /// What a projected entity is from can't be read.
    BadProjection = "bad_projection",
    /// A text placed by one point twice, or by a point that places another.
    PointTaken = "point_taken",
    /// A text in a font there isn't.
    UnknownFont = "unknown_font",

    // Checking.
    /// It refers to an entity that doesn't exist.
    NoSuchEntity = "no_such_entity",
    /// An expression uses a parameter that doesn't exist.
    NoSuchParameter = "no_such_parameter",
    NotAPoint = "not_a_point",
    NotALine = "not_a_line",
    /// Neither a circle nor an arc.
    NotACircle = "not_a_circle",
    /// Neither an ellipse nor an elliptical arc.
    NotAnEllipse = "not_an_ellipse",
    /// Neither a point nor a curve a point can be on.
    NotACurve = "not_a_curve",
    /// Neither of the two is a point, and one has to be.
    NeedsAPoint = "needs_a_point",
    /// Two that have to be of one kind, as for equal, and aren't.
    NotAlike = "not_alike",
    /// Two lines, where one has to be a curve.
    TwoLines = "two_lines",
    /// Two that have to have a point in common first, by a coincident constraint.
    NotJoined = "not_joined",
    /// It has no angle of its own.
    NoAngle = "no_angle",
    /// A size that has to be more than nothing.
    NotPositive = "not_positive",
    /// A number that's infinite, or beyond all sense.
    BadNumber = "bad_number",
    /// A fix with another number of values than its entity has.
    WrongCount = "wrong_count",
    /// The constraint doesn't take this kind of entity.
    NotSupported = "not_supported",
    /// A projected entity whose document hasn't placed it.
    NotPlaced = "not_placed",
    /// A projected entity whose edge or corner can't be found, or can't be projected.
    ProjectionLost = "projection_lost",
    /// Something nothing here can move: the origin, an axis or projected geometry.
    CantBeMoved = "cant_be_moved",

    // Solving.
    /// One of a smallest set of constraints that can't all hold.
    Conflict = "conflict",
    /// One of those still unmet when no solution was found from here.
    NoSolution = "no_solution",
    /// The entities shrink to nothing, by the constraint if it names one.
    Collapsed = "collapsed",

    // Regions, and picking from a sketch.
    /// A curve's end meets nothing, so nothing is closed.
    FreeEnd = "free_end",
    NoLength = "no_length",
    NoArea = "no_area",
    /// There are no curves to close a region.
    NoRegions = "no_regions",
    /// The region picked isn't there, or not any more.
    NoSuchRegion = "no_such_region",
    /// The point that picks a region is on the boundary of one, on these entities.
    OnABoundary = "on_a_boundary",
    /// The point that picks a region is in none.
    InNoRegion = "in_no_region",
    /// The same region or curve is picked twice.
    PickedTwice = "picked_twice",
    /// Curves so near to each other, or to an edge of the face, without meeting, that the regions can't be told.
    TooClose = "too_close",
    /// Curves picked for a path that branch.
    Branches = "branches",
    /// A curve closed by itself among several picked for a path.
    ClosedByItself = "closed_by_itself",
}

/// One thing at fault. Where several constraints are at fault together, there's one of these for each.
#[derive(Clone, Debug, PartialEq)]
pub struct Fault {
    pub constraint: Option<ConstraintId>,
    /// Those it's about, which needn't be all that the constraint names. The origin and the axes are left out.
    pub entities: Vec<EntityId>,
    /// Which of the regions picked, from 0, if it's about one.
    pub pick: Option<usize>,
    pub reason: Reason,
}

impl Fault {
    pub fn new(reason: Reason, entities: &[EntityId]) -> Fault {
        let mut own: Vec<EntityId> = Vec::with_capacity(entities.len());
        for &e in entities.iter().filter(|e| !e.is_reference() && e.face_edge().is_none() && e.other().is_none()) {
            if !own.contains(&e) {
                own.push(e);
            }
        }
        Fault { constraint: None, entities: own, pick: None, reason }
    }

    pub fn of(self, constraint: ConstraintId) -> Fault {
        Fault { constraint: Some(constraint), ..self }
    }

    pub fn at_pick(self, pick: usize) -> Fault {
        Fault { pick: Some(pick), ..self }
    }

    /// `{"constraint": 25, "entities": [3], "reason": "not_a_point"}`, without the constraint if it's about none.
    pub fn json_items(&self) -> Vec<(&'static str, Value)> {
        let mut items = Vec::with_capacity(4);
        items.extend(self.constraint.map(|c| ("constraint", Value::Num(c.0 as f64))));
        items.push(("entities", Value::Arr(self.entities.iter().map(|e| Value::Num(e.0 as f64)).collect())));
        items.extend(self.pick.map(|k| ("pick", Value::Num(k as f64))));
        items.push(("reason", Value::str(self.reason.word())));
        items
    }

    pub fn to_json(&self) -> Value {
        Value::obj(self.json_items())
    }
}

/// Something wrong found on the way, before it's known which constraint or entity it's in.
#[derive(Clone, Debug)]
pub(crate) struct Bad {
    pub message: String,
    pub fault: Fault,
}

pub(crate) fn bad(reason: Reason, entities: &[EntityId], message: impl Into<String>) -> Bad {
    Bad { message: message.into(), fault: Fault::new(reason, entities) }
}

impl Bad {
    /// The same in this constraint.
    pub fn of(self, id: u32) -> Bad {
        Bad { fault: self.fault.of(ConstraintId(id)), ..self }
    }

    /// The same in this entity, if it doesn't say which yet.
    pub fn within(mut self, id: EntityId) -> Bad {
        if self.fault.entities.is_empty() {
            self.fault = Fault { entities: Fault::new(self.fault.reason, &[id]).entities, ..self.fault };
        }
        self
    }

    pub fn error(self, kind: ErrorKind) -> SketchError {
        SketchError { kind, message: self.message, constraints: Vec::new(), entities: Vec::new(), faults: vec![self.fault] }
    }
}

impl From<Bad> for String {
    fn from(b: Bad) -> String {
        b.message
    }
}
