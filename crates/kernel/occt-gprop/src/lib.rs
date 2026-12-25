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
//! - [`cinert`]: BRepGProp_Cinert / BRepGProp_EdgeTool over BRepAdaptor_Curve.
//! - [`adaptor`]: private stand-ins for GeomAdaptor_Surface and Geom2dAdaptor_Curve.
//!
//! Not ported: the triangulation paths (BRepGProp_MeshProps, BRepGProp_MeshCinert; `UseTriangulation = true`, faces
//! without a surface, edges without geometry), and VolumePropertiesGK with `OnlyClosed = true` (it needs
//! BRepCheck_Shell). Those return `Error::NotImplemented`.

pub mod adaptor;
pub mod brep_gprop;
pub mod cinert;
pub mod domain;
pub mod face;
pub mod gauss;
pub mod gprops;
pub mod inert;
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
    /// An exception from BSplCLib / BSplSLib.
    Bspl(occt_bspl::Error),
}

impl From<occt_geom::Error> for Error {
    fn from(e: occt_geom::Error) -> Self {
        Error::Geom(e)
    }
}
impl From<occt_brepadaptor::Error> for Error {
    fn from(e: occt_brepadaptor::Error) -> Self {
        use occt_brepadaptor::Error as Adaptor;
        match e {
            Adaptor::Geom(e) => Error::Geom(e),
            Adaptor::Gp(e) => Error::Gp(e),
            Adaptor::NullObject(what) => Error::NullObject(what),
            Adaptor::NotImplemented(what) => Error::NotImplemented(what),
            Adaptor::Construction(what) => Error::Construction(what),
            Adaptor::Bnd(e) => e.into(),
            _ => Error::Domain("BRepAdaptor"),
        }
    }
}
impl From<occt_bndbase::Error> for Error {
    fn from(e: occt_bndbase::Error) -> Self {
        match e {
            occt_bndbase::Error::NotImplemented(what) => Error::NotImplemented(what),
            occt_bndbase::Error::Failure(what) => Error::Domain(what),
            _ => Error::Domain("Bnd_Box is void"),
        }
    }
}
impl From<occt_bndbase::bnd_box::VoidBox> for Error {
    fn from(e: occt_bndbase::bnd_box::VoidBox) -> Self {
        occt_bndbase::Error::from(e).into()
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
            Error::Bspl(e) => write!(f, "{e:?}"),
        }
    }
}

impl std::error::Error for Error {}

pub type Result<T> = std::result::Result<T, Error>;
