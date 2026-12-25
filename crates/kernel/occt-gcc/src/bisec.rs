// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccInt: the curve of the points that are equally far from two things (GccInt_Bisec and its six kinds).

use crate::error::{Error, Result};
use occt_gp::{Circ2d, Elips2d, Hypr2d, Lin2d, Parab2d, Pnt2d};

/// GccInt_IType
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IType {
    Lin,
    Cir,
    Ell,
    Par,
    Hpr,
    Pnt,
}

/// GccInt_BLine, BCirc, BElips, BHyper, BParab and BPoint.
#[derive(Clone, Copy, Debug)]
pub enum Bisec {
    Line(Lin2d),
    Circle(Circ2d),
    Ellipse(Elips2d),
    Hyperbola(Hypr2d),
    Parabola(Parab2d),
    Point(Pnt2d),
}

macro_rules! kind {
    ($($(#[$doc:meta])* $name:ident: $variant:ident -> $ty:ty;)*) => {
        $($(#[$doc])*
        pub fn $name(&self) -> Result<$ty> {
            match self {
                Bisec::$variant(v) => Ok(*v),
                _ => Err(Error::NotImplemented),
            }
        })*
    };
}

impl Default for Bisec {
    /// Stands for OCCT's null handle in an algorithm that has no result.
    fn default() -> Self {
        Bisec::Line(Lin2d::default())
    }
}

impl Bisec {
    /// ArcType()
    pub fn arc_type(&self) -> IType {
        match self {
            Bisec::Line(_) => IType::Lin,
            Bisec::Circle(_) => IType::Cir,
            Bisec::Ellipse(_) => IType::Ell,
            Bisec::Hyperbola(_) => IType::Hpr,
            Bisec::Parabola(_) => IType::Par,
            Bisec::Point(_) => IType::Pnt,
        }
    }
    kind! {
        /// The line, or OCCT's Standard_NotImplemented on another kind; so do the functions below.
        line: Line -> Lin2d;
        circle: Circle -> Circ2d;
        ellipse: Ellipse -> Elips2d;
        hyperbola: Hyperbola -> Hypr2d;
        parabola: Parabola -> Parab2d;
        point: Point -> Pnt2d;
    }
}
