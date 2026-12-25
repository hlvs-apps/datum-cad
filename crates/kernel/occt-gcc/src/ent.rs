// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccEnt: lines and circles with the side on which a solution has to lie.
//!
//! The constructors that give a line a qualifier it cannot have (enclosing) are accepted, as in OCCT; the algorithms
//! refuse them with [`crate::Error::BadQualifier`].

use occt_gp::{Circ2d, Lin2d};

/// GccEnt_Position: where the solution lies as seen from the argument.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Position {
    /// Any side.
    #[default]
    Unqualified,
    /// The solution contains the argument.
    Enclosing,
    /// The solution lies inside the argument, on the left of a line or curve.
    Enclosed,
    /// Neither contains the other: on the right of a line or curve.
    Outside,
    /// The argument is a point or has no sides.
    NoQualifier,
}

impl Position {
    const NAMES: [(Position, &'static str); 5] = [
        (Position::Unqualified, "UNQUALIFIED"),
        (Position::Enclosing, "ENCLOSING"),
        (Position::Enclosed, "ENCLOSED"),
        (Position::Outside, "OUTSIDE"),
        (Position::NoQualifier, "NOQUALIFIER"),
    ];
    /// GccEnt::PositionToString
    pub fn as_str(self) -> &'static str {
        Self::NAMES[self as usize].1
    }
    /// GccEnt::PositionFromString: upper and lower case are the same.
    pub fn from_name(name: &str) -> Option<Position> {
        Self::NAMES
            .iter()
            .find(|(_, n)| n.eq_ignore_ascii_case(name))
            .map(|(p, _)| *p)
    }
}

macro_rules! qualified {
    ($(#[$doc:meta])* $name:ident, $ty:ty) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug)]
        pub struct $name {
            qualified: $ty,
            qualifier: Position,
        }

        impl $name {
            pub fn new(qualified: $ty, qualifier: Position) -> $name {
                $name { qualified, qualifier }
            }
            /// GccEnt::Unqualified
            pub fn unqualified(qualified: $ty) -> $name {
                $name::new(qualified, Position::Unqualified)
            }
            /// GccEnt::Enclosed
            pub fn enclosed(qualified: $ty) -> $name {
                $name::new(qualified, Position::Enclosed)
            }
            /// GccEnt::Outside
            pub fn outside(qualified: $ty) -> $name {
                $name::new(qualified, Position::Outside)
            }
            /// Qualified()
            pub fn qualified(&self) -> $ty {
                self.qualified
            }
            /// Qualifier()
            pub fn qualifier(&self) -> Position {
                self.qualifier
            }
            pub fn is_unqualified(&self) -> bool {
                self.qualifier == Position::Unqualified
            }
            pub fn is_enclosed(&self) -> bool {
                self.qualifier == Position::Enclosed
            }
            pub fn is_outside(&self) -> bool {
                self.qualifier == Position::Outside
            }
        }
    };
}

qualified!(
    /// GccEnt_QualifiedCirc
    QualifiedCirc,
    Circ2d
);
qualified!(
    /// GccEnt_QualifiedLin
    QualifiedLin,
    Lin2d
);

impl QualifiedCirc {
    /// GccEnt::Enclosing
    pub fn enclosing(qualified: Circ2d) -> QualifiedCirc {
        QualifiedCirc::new(qualified, Position::Enclosing)
    }
    pub fn is_enclosing(&self) -> bool {
        self.qualifier == Position::Enclosing
    }
}
