// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2's global properties of shapes: GProp_GProps / GProp_PrincipalProps
//! (ModelingData/TKGeomBase/GProp) and BRepGProp (ModelingAlgorithms/TKTopAlgo/BRepGProp):
//! length, area and volume, centre of mass, matrix of inertia and principal properties of edges, faces and solids
//! read from B-Rep, computed with OCCT's Gauss (fixed order and adaptive) and Gauss-Kronrod integrations.
//!
//! - [`gprops`]: GProp_GProps (Add with density, Huygens), GProp_PrincipalProps.
//! - [`brep_gprop`]: BRepGProp::LinearProperties, SurfaceProperties, VolumeProperties, VolumePropertiesGK.
//! - [`face`], [`domain`]: BRepGProp_Face (integration orders, knots, normals), BRepGProp_Domain.
//! - [`gauss`]: BRepGProp_Gauss (the four Compute variants), with BRepGProp_Sinert / BRepGProp_Vinert in [`inert`].
//! - [`vinert_gk`]: BRepGProp_VinertGK with BRepGProp_TFunction / BRepGProp_UFunction.
//! - [`cinert`]: BRepGProp_Cinert / BRepGProp_EdgeTool.
//!
//! - [`mesh`]: BRepGProp_MeshProps / BRepGProp_MeshCinert, for faces without a surface and edges without a curve.
//!
//! Not ported: `UseTriangulation`, which takes the triangles of a face that has a surface too, and
//! BRep_Tool::PolygonOnSurface for an edge that has nothing but a polygon in the parameters of a surface.

pub mod brep_gprop;
pub mod cinert;
pub mod domain;
pub mod face;
pub mod gauss;
pub mod gprops;
pub mod inert;
pub mod mesh;
pub mod p_equation;
pub mod vinert_gk;

pub use brep_gprop::{
    linear_properties, surface_properties, surface_properties_eps, volume_properties,
    volume_properties_eps, volume_properties_gk, volume_properties_gk_plane,
};
pub use gprops::{GProps, PrincipalProps};

/// An OCCT exception raised on the BRepGProp paths, or a path this port does not cover.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    /// Standard_DomainError.
    Domain(&'static str),
    /// math_NotDone / StdFail_NotDone.
    NotDone(&'static str),
    /// Standard_ConstructionError.
    Construction(&'static str),
    /// Standard_NullObject.
    NullObject(&'static str),
    /// A path of OCCT this port does not cover.
    NotImplemented(&'static str),
    /// An exception from gp.
    Gp(occt_gp::Error),
    /// An exception from Geom / Geom2d.
    Geom(occt_geom::Error),
    /// An exception from the adaptors.
    Adaptor(occt_brepadaptor::Error),
    /// An exception from BRepCheck.
    Check(occt_check::Error),
    /// An exception from Bnd / BndLib.
    Bnd(occt_bnd::Error),
}

impl From<occt_geom::Error> for Error {
    fn from(e: occt_geom::Error) -> Self {
        Error::Geom(e)
    }
}
impl From<occt_brepadaptor::Error> for Error {
    fn from(e: occt_brepadaptor::Error) -> Self {
        Error::Adaptor(e)
    }
}
impl From<occt_check::Error> for Error {
    fn from(e: occt_check::Error) -> Self {
        Error::Check(e)
    }
}
impl From<occt_bnd::Error> for Error {
    fn from(e: occt_bnd::Error) -> Self {
        Error::Bnd(e)
    }
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Error::Domain(m) => write!(f, "Standard_DomainError: {m}"),
            Error::NotDone(m) => write!(f, "StdFail_NotDone: {m}"),
            Error::Construction(m) => write!(f, "Standard_ConstructionError: {m}"),
            Error::NullObject(m) => write!(f, "Standard_NullObject: {m}"),
            Error::NotImplemented(m) => write!(f, "not ported: {m}"),
            Error::Gp(e) => write!(f, "{e:?}"),
            Error::Geom(e) => write!(f, "{e}"),
            Error::Adaptor(e) => write!(f, "{e}"),
            Error::Check(e) => write!(f, "{e:?}"),
            Error::Bnd(e) => write!(f, "{e:?}"),
        }
    }
}

impl std::error::Error for Error {}

pub type Result<T> = std::result::Result<T, Error>;
