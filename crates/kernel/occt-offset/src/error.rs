// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Error types for `occt-offset`.
//!
//! Port of `BRepOffset_Error.hxx` and `BRepOffsetSimple_Status` from
//! `BRepOffset_MakeSimpleOffset.hxx`.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use std::fmt;

/// Port of `BRepOffset_Error`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum OffsetError {
    #[default]
    NoError = 0,
    UnknownError = 1,
    BadNormalsOnGeometry = 2,
    C0Geometry = 3,
    NullOffset = 4,
    NotConnectedShell = 5,
    CannotTrimEdges = 6,
    CannotFuseVertices = 7,
    CannotExtentEdge = 8,
    UserBreak = 9,
    MixedConnectivity = 10,
}

impl OffsetError {
    /// Human-readable message for the error code.
    pub fn as_str(self) -> &'static str {
        match self {
            OffsetError::NoError => "No error",
            OffsetError::UnknownError => "Unknown error",
            OffsetError::BadNormalsOnGeometry => "Bad normals on geometry",
            OffsetError::C0Geometry => "C0 geometry",
            OffsetError::NullOffset => "Null offset",
            OffsetError::NotConnectedShell => "Not connected shell",
            OffsetError::CannotTrimEdges => "Cannot trim edges",
            OffsetError::CannotFuseVertices => "Cannot fuse vertices",
            OffsetError::CannotExtentEdge => "Cannot extend edge",
            OffsetError::UserBreak => "User break",
            OffsetError::MixedConnectivity => "Mixed connectivity",
        }
    }
}

/// Port of `BRepOffsetSimple_Status`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(i32)]
pub enum SimpleOffsetStatus {
    #[default]
    Ok = 0,
    NullInputShape = 1,
    ErrorOffsetComputation = 2,
    ErrorWallFaceComputation = 3,
    ErrorInvalidNbShells = 4,
    ErrorNonClosedShell = 5,
}

impl SimpleOffsetStatus {
    /// Matches `BRepOffset_MakeSimpleOffset::GetErrorMessage`.
    pub fn message(self) -> &'static str {
        match self {
            SimpleOffsetStatus::Ok => "",
            SimpleOffsetStatus::NullInputShape => "Null input shape",
            SimpleOffsetStatus::ErrorOffsetComputation => "Error during offset construction",
            SimpleOffsetStatus::ErrorWallFaceComputation => "Error during building wall face",
            SimpleOffsetStatus::ErrorInvalidNbShells => "Result contains two or more shells",
            SimpleOffsetStatus::ErrorNonClosedShell => "Result shell is not closed",
        }
    }
}

/// Fallible error type returned by `occt-offset` APIs.
#[derive(Debug, Clone)]
pub enum Error {
    Offset(OffsetError),
    Simple(SimpleOffsetStatus),
    NotDone(&'static str),
    Construction(&'static str),
    /// The named C++ function is not ported.
    NotImplemented(&'static str),
    /// Standard_NullObject
    NullObject(&'static str),
    /// Standard_NoSuchObject
    NoSuchObject(&'static str),
    /// Standard_DomainError
    Domain(&'static str),
    Geom(occt_geom::Error),
    Gp(occt_gp::Error),
    Topo(occt_topo::Error),
    BRepAdaptor(occt_brepadaptor::Error),
    BRepBuilder(occt_brepbuilder::Error),
    BRepBuilder2(occt_brepbuilder2::Error),
    GeomFill(occt_geomfill::Error),
    GeomInt(occt_geomint::Error),
    ShapeAnalysis(occt_shapeanalysis::Error),
    ShapeFix(occt_shapefix::Error),
    ShapeUpgrade(occt_shapeupgrade::Error),
    GProp(occt_gprop::Error),
    Bop(occt_bop::Error),
    Prim(occt_prim::Error),
    BRepAlgo(occt_brepalgo::Error),
    Bopds(occt_bopds::Error),
    IntTools(occt_inttools::Error),
    Classify(occt_classify::Error),
    Extrema(occt_extrema::Error),
    Sewing(occt_sewing::Error),
    Check(occt_check::Error),
    BRepFill(occt_brepfill::Error),
    Fillet(occt_fillet::Error),
    Bnd(occt_bnd::Error),
    Approx2(occt_approx2::Error),
    Approx(occt_approx::Error),
    Extrema2(occt_extrema2::Error),
    Int2d(occt_int2d::Error),
    ProjApprox(occt_projapprox::Error),
    IntAna(occt_intana::Error),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Offset(e) => write!(f, "offset error: {}", e.as_str()),
            Error::Simple(e) => write!(f, "simple offset error: {}", e.message()),
            Error::NotDone(m) => write!(f, "not done: {m}"),
            Error::Construction(m) => write!(f, "construction error: {m}"),
            Error::NotImplemented(m) => write!(f, "not implemented: {m}"),
            Error::NullObject(m) => write!(f, "null object: {m}"),
            Error::NoSuchObject(m) => write!(f, "no such object: {m}"),
            Error::Domain(m) => write!(f, "domain error: {m}"),
            Error::Geom(e) => write!(f, "geom: {e}"),
            Error::Gp(e) => write!(f, "gp: {e}"),
            Error::Topo(e) => write!(f, "topo: {e}"),
            Error::BRepAdaptor(e) => write!(f, "brepadaptor: {e}"),
            Error::BRepBuilder(e) => write!(f, "brepbuilder: {e}"),
            Error::BRepBuilder2(e) => write!(f, "brepbuilder2: {e}"),
            Error::GeomFill(e) => write!(f, "geomfill: {e}"),
            Error::GeomInt(e) => write!(f, "geomint: {e}"),
            Error::ShapeAnalysis(e) => write!(f, "shapeanalysis: {e}"),
            Error::ShapeFix(e) => write!(f, "shapefix: {e}"),
            Error::ShapeUpgrade(e) => write!(f, "shapeupgrade: {e}"),
            Error::GProp(e) => write!(f, "gprop: {e}"),
            Error::Bop(e) => write!(f, "bop: {e}"),
            Error::Prim(e) => write!(f, "prim: {e}"),
            Error::BRepAlgo(e) => write!(f, "brepalgo: {e}"),
            Error::Bopds(e) => write!(f, "bopds: {e}"),
            Error::IntTools(e) => write!(f, "inttools: {e}"),
            Error::Classify(e) => write!(f, "classify: {e}"),
            Error::Extrema(e) => write!(f, "extrema: {e}"),
            Error::Check(e) => write!(f, "check: {e}"),
            Error::Sewing(e) => write!(f, "sewing: {e}"),
            Error::Bnd(e) => write!(f, "bnd: {e}"),
            Error::BRepFill(e) => write!(f, "brepfill: {e}"),
            Error::Fillet(e) => write!(f, "fillet: {e}"),
            Error::Approx2(e) => write!(f, "approx2: {e}"),
            Error::Approx(e) => write!(f, "approx: {e}"),
            Error::Extrema2(e) => write!(f, "extrema2: {e}"),
            Error::Int2d(e) => write!(f, "int2d: {e}"),
            Error::ProjApprox(e) => write!(f, "projapprox: {e}"),
            Error::IntAna(e) => write!(f, "intana: {e}"),
        }
    }
}

impl std::error::Error for Error {}

macro_rules! from {
    ($($variant:ident($error:ty)),* $(,)?) => {
        $(impl From<$error> for Error {
            fn from(e: $error) -> Self {
                Error::$variant(e)
            }
        })*
    };
}
from!(
    Geom(occt_geom::Error),
    Gp(occt_gp::Error),
    Topo(occt_topo::Error),
    BRepAdaptor(occt_brepadaptor::Error),
    BRepBuilder(occt_brepbuilder::Error),
    BRepBuilder2(occt_brepbuilder2::Error),
    GeomFill(occt_geomfill::Error),
    GeomInt(occt_geomint::Error),
    ShapeAnalysis(occt_shapeanalysis::Error),
    ShapeFix(occt_shapefix::Error),
    ShapeUpgrade(occt_shapeupgrade::Error),
    GProp(occt_gprop::Error),
    Bop(occt_bop::Error),
    Prim(occt_prim::Error),
    BRepAlgo(occt_brepalgo::Error),
    Bopds(occt_bopds::Error),
    IntTools(occt_inttools::Error),
    Classify(occt_classify::Error),
    Extrema(occt_extrema::Error),
    Sewing(occt_sewing::Error),
    Check(occt_check::Error),
    BRepFill(occt_brepfill::Error),
    Fillet(occt_fillet::Error),
    Bnd(occt_bnd::Error),
    Approx2(occt_approx2::Error),
    Approx(occt_approx::Error),
    Extrema2(occt_extrema2::Error),
    Int2d(occt_int2d::Error),
    ProjApprox(occt_projapprox::Error),
    IntAna(occt_intana::Error),
);

/// What an infinite offset gives, or one that is no number: OCCT goes on with it, into the end of the program.
pub(crate) const NOT_A_SIZE: Error = Error::Domain("the offset is not a finite number");

pub type Result<T> = std::result::Result<T, Error>;
