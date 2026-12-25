// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToGeom`: points, curves and surfaces of a file as geometry. `None`: OCCT gives back a null handle.
//!
//! `Geom_CartesianPoint`, `Geom_Direction`, `Geom_VectorWithMagnitude` and the placements are the values of `occt_gp` they
//! hold. `MakeYprRotation` is left out: it belongs to the kinematics.
#![allow(unused_variables, dead_code)] // Until the functions are ported.

use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::geom2d::{BSplineCurve2d, Circle2d, Curve2d, Ellipse2d, Hyperbola2d, Line2d, Parabola2d};
use occt_geom::{
    BSplineCurve, BSplineSurface, Circle, ConicalSurface, Curve, CylindricalSurface, Ellipse, Hyperbola, Line, Parabola, Plane,
    RectangularTrimmedSurface, SphericalSurface, Surface, SurfaceOfLinearExtrusion, SurfaceOfRevolution, ToroidalSurface,
    TrimmedCurve,
};
use occt_gp::{Ax1, Ax2, Ax2d, Dir, Dir2d, Pnt, Pnt2d, Trsf, Trsf2d, Vec2d, Vec3};

/// `StepToGeom::MakeAxis1Placement`.
pub fn make_axis1_placement(model: &StepModel, a: Ref<sg::Axis1Placement>, factors: &StepFactors) -> Result<Option<Ax1>> {
    Err(StepError::NotImplemented("StepToGeom::MakeAxis1Placement"))
}

/// `StepToGeom::MakeAxis2Placement`.
pub fn make_axis2_placement(model: &StepModel, a: Ref<sg::Axis2Placement3d>, factors: &StepFactors) -> Result<Option<Ax2>> {
    Err(StepError::NotImplemented("StepToGeom::MakeAxis2Placement"))
}

/// `StepToGeom::MakeAxis2Placement(StepGeom_SuParameters)`.
pub fn make_axis2_placement_su(model: &StepModel, p: Ref<sg::SuParameters>) -> Result<Option<Ax2>> {
    Err(StepError::NotImplemented("StepToGeom::MakeAxis2Placement(StepGeom_SuParameters)"))
}

/// `StepToGeom::MakeAxisPlacement`.
pub fn make_axis_placement(model: &StepModel, a: Ref<sg::Axis2Placement2d>, factors: &StepFactors) -> Result<Option<Ax2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeAxisPlacement"))
}

/// `StepToGeom::MakeBoundedCurve`.
pub fn make_bounded_curve(model: &StepModel, c: Ref<sg::BoundedCurve>, factors: &StepFactors) -> Result<Option<Curve>> {
    Err(StepError::NotImplemented("StepToGeom::MakeBoundedCurve"))
}

/// `StepToGeom::MakeBoundedCurve2d`.
pub fn make_bounded_curve2d(model: &StepModel, c: Ref<sg::BoundedCurve>, factors: &StepFactors) -> Result<Option<Curve2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeBoundedCurve2d"))
}

/// `StepToGeom::MakeBSplineCurve`.
pub fn make_bspline_curve(model: &StepModel, c: Ref<sg::BSplineCurve>, factors: &StepFactors) -> Result<Option<BSplineCurve>> {
    Err(StepError::NotImplemented("StepToGeom::MakeBSplineCurve"))
}

/// `StepToGeom::MakeBSplineCurve2d`.
pub fn make_bspline_curve2d(
    model: &StepModel,
    c: Ref<sg::BSplineCurve>,
    factors: &StepFactors,
) -> Result<Option<BSplineCurve2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeBSplineCurve2d"))
}

/// `StepToGeom::MakeCartesianPoint`.
pub fn make_cartesian_point(model: &StepModel, c: Ref<sg::CartesianPoint>, factors: &StepFactors) -> Result<Option<Pnt>> {
    Err(StepError::NotImplemented("StepToGeom::MakeCartesianPoint"))
}

/// `StepToGeom::MakeCartesianPoint2d`.
pub fn make_cartesian_point2d(model: &StepModel, c: Ref<sg::CartesianPoint>, factors: &StepFactors) -> Result<Option<Pnt2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeCartesianPoint2d"))
}

/// `StepToGeom::MakeCircle`.
pub fn make_circle(model: &StepModel, c: Ref<sg::Circle>, factors: &StepFactors) -> Result<Option<Circle>> {
    Err(StepError::NotImplemented("StepToGeom::MakeCircle"))
}

/// `StepToGeom::MakeCircle2d`.
pub fn make_circle2d(model: &StepModel, c: Ref<sg::Circle>, factors: &StepFactors) -> Result<Option<Circle2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeCircle2d"))
}

/// `StepToGeom::MakeConic`.
pub fn make_conic(model: &StepModel, c: Ref<sg::Conic>, factors: &StepFactors) -> Result<Option<Curve>> {
    Err(StepError::NotImplemented("StepToGeom::MakeConic"))
}

/// `StepToGeom::MakeConic2d`.
pub fn make_conic2d(model: &StepModel, c: Ref<sg::Conic>, factors: &StepFactors) -> Result<Option<Curve2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeConic2d"))
}

/// `StepToGeom::MakeCurve`.
pub fn make_curve(model: &StepModel, c: Ref<sg::Curve>, factors: &StepFactors) -> Result<Option<Curve>> {
    Err(StepError::NotImplemented("StepToGeom::MakeCurve"))
}

/// `StepToGeom::MakeCurve2d`.
pub fn make_curve2d(model: &StepModel, c: Ref<sg::Curve>, factors: &StepFactors) -> Result<Option<Curve2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeCurve2d"))
}

/// `StepToGeom::MakeEllipse`.
pub fn make_ellipse(model: &StepModel, c: Ref<sg::Ellipse>, factors: &StepFactors) -> Result<Option<Ellipse>> {
    Err(StepError::NotImplemented("StepToGeom::MakeEllipse"))
}

/// `StepToGeom::MakeEllipse2d`.
pub fn make_ellipse2d(model: &StepModel, c: Ref<sg::Ellipse>, factors: &StepFactors) -> Result<Option<Ellipse2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeEllipse2d"))
}

/// `StepToGeom::MakeHyperbola`.
pub fn make_hyperbola(model: &StepModel, c: Ref<sg::Hyperbola>, factors: &StepFactors) -> Result<Option<Hyperbola>> {
    Err(StepError::NotImplemented("StepToGeom::MakeHyperbola"))
}

/// `StepToGeom::MakeHyperbola2d`.
pub fn make_hyperbola2d(model: &StepModel, c: Ref<sg::Hyperbola>, factors: &StepFactors) -> Result<Option<Hyperbola2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeHyperbola2d"))
}

/// `StepToGeom::MakeLine`.
pub fn make_line(model: &StepModel, c: Ref<sg::Line>, factors: &StepFactors) -> Result<Option<Line>> {
    Err(StepError::NotImplemented("StepToGeom::MakeLine"))
}

/// `StepToGeom::MakeLine2d`.
pub fn make_line2d(model: &StepModel, c: Ref<sg::Line>, factors: &StepFactors) -> Result<Option<Line2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeLine2d"))
}

/// `StepToGeom::MakeParabola`.
pub fn make_parabola(model: &StepModel, c: Ref<sg::Parabola>, factors: &StepFactors) -> Result<Option<Parabola>> {
    Err(StepError::NotImplemented("StepToGeom::MakeParabola"))
}

/// `StepToGeom::MakeParabola2d`.
pub fn make_parabola2d(model: &StepModel, c: Ref<sg::Parabola>, factors: &StepFactors) -> Result<Option<Parabola2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeParabola2d"))
}

/// `StepToGeom::MakePolyline`.
pub fn make_polyline(model: &StepModel, c: Ref<sg::Polyline>, factors: &StepFactors) -> Result<Option<BSplineCurve>> {
    Err(StepError::NotImplemented("StepToGeom::MakePolyline"))
}

/// `StepToGeom::MakePolyline2d`.
pub fn make_polyline2d(model: &StepModel, c: Ref<sg::Polyline>, factors: &StepFactors) -> Result<Option<BSplineCurve2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakePolyline2d"))
}

/// `StepToGeom::MakeDirection`.
pub fn make_direction(model: &StepModel, d: Ref<sg::Direction>) -> Result<Option<Dir>> {
    Err(StepError::NotImplemented("StepToGeom::MakeDirection"))
}

/// `StepToGeom::MakeDirection2d`.
pub fn make_direction2d(model: &StepModel, d: Ref<sg::Direction>) -> Result<Option<Dir2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeDirection2d"))
}

/// `StepToGeom::MakeBoundedSurface`.
pub fn make_bounded_surface(model: &StepModel, s: Ref<sg::BoundedSurface>, factors: &StepFactors) -> Result<Option<Surface>> {
    Err(StepError::NotImplemented("StepToGeom::MakeBoundedSurface"))
}

/// `StepToGeom::MakeBSplineSurface`.
pub fn make_bspline_surface(
    model: &StepModel,
    s: Ref<sg::BSplineSurface>,
    factors: &StepFactors,
) -> Result<Option<BSplineSurface>> {
    Err(StepError::NotImplemented("StepToGeom::MakeBSplineSurface"))
}

/// `StepToGeom::MakeConicalSurface`.
pub fn make_conical_surface(
    model: &StepModel,
    s: Ref<sg::ConicalSurface>,
    factors: &StepFactors,
) -> Result<Option<ConicalSurface>> {
    Err(StepError::NotImplemented("StepToGeom::MakeConicalSurface"))
}

/// `StepToGeom::MakeCylindricalSurface`.
pub fn make_cylindrical_surface(
    model: &StepModel,
    s: Ref<sg::CylindricalSurface>,
    factors: &StepFactors,
) -> Result<Option<CylindricalSurface>> {
    Err(StepError::NotImplemented("StepToGeom::MakeCylindricalSurface"))
}

/// `StepToGeom::MakeElementarySurface`.
pub fn make_elementary_surface(
    model: &StepModel,
    s: Ref<sg::ElementarySurface>,
    factors: &StepFactors,
) -> Result<Option<Surface>> {
    Err(StepError::NotImplemented("StepToGeom::MakeElementarySurface"))
}

/// `StepToGeom::MakePlane`.
pub fn make_plane(model: &StepModel, s: Ref<sg::Plane>, factors: &StepFactors) -> Result<Option<Plane>> {
    Err(StepError::NotImplemented("StepToGeom::MakePlane"))
}

/// `StepToGeom::MakeRectangularTrimmedSurface`.
pub fn make_rectangular_trimmed_surface(
    model: &StepModel,
    s: Ref<sg::RectangularTrimmedSurface>,
    factors: &StepFactors,
) -> Result<Option<RectangularTrimmedSurface>> {
    Err(StepError::NotImplemented("StepToGeom::MakeRectangularTrimmedSurface"))
}

/// `StepToGeom::MakeSphericalSurface`.
pub fn make_spherical_surface(
    model: &StepModel,
    s: Ref<sg::SphericalSurface>,
    factors: &StepFactors,
) -> Result<Option<SphericalSurface>> {
    Err(StepError::NotImplemented("StepToGeom::MakeSphericalSurface"))
}

/// `StepToGeom::MakeSurface`.
pub fn make_surface(model: &StepModel, s: Ref<sg::Surface>, factors: &StepFactors) -> Result<Option<Surface>> {
    Err(StepError::NotImplemented("StepToGeom::MakeSurface"))
}

/// `StepToGeom::MakeSurfaceOfLinearExtrusion`.
pub fn make_surface_of_linear_extrusion(
    model: &StepModel,
    s: Ref<sg::SurfaceOfLinearExtrusion>,
    factors: &StepFactors,
) -> Result<Option<SurfaceOfLinearExtrusion>> {
    Err(StepError::NotImplemented("StepToGeom::MakeSurfaceOfLinearExtrusion"))
}

/// `StepToGeom::MakeSurfaceOfRevolution`.
pub fn make_surface_of_revolution(
    model: &StepModel,
    s: Ref<sg::SurfaceOfRevolution>,
    factors: &StepFactors,
) -> Result<Option<SurfaceOfRevolution>> {
    Err(StepError::NotImplemented("StepToGeom::MakeSurfaceOfRevolution"))
}

/// `StepToGeom::MakeSweptSurface`.
pub fn make_swept_surface(model: &StepModel, s: Ref<sg::SweptSurface>, factors: &StepFactors) -> Result<Option<Surface>> {
    Err(StepError::NotImplemented("StepToGeom::MakeSweptSurface"))
}

/// `StepToGeom::MakeToroidalSurface`.
pub fn make_toroidal_surface(
    model: &StepModel,
    s: Ref<sg::ToroidalSurface>,
    factors: &StepFactors,
) -> Result<Option<ToroidalSurface>> {
    Err(StepError::NotImplemented("StepToGeom::MakeToroidalSurface"))
}

/// `StepToGeom::MakeTransformation2d`.
pub fn make_transformation2d(
    model: &StepModel,
    t: Ref<sg::CartesianTransformationOperator2d>,
    factors: &StepFactors,
) -> Result<Option<Trsf2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeTransformation2d"))
}

/// `StepToGeom::MakeTransformation3d`.
pub fn make_transformation3d(
    model: &StepModel,
    t: Ref<sg::CartesianTransformationOperator3d>,
    factors: &StepFactors,
) -> Result<Option<Trsf>> {
    Err(StepError::NotImplemented("StepToGeom::MakeTransformation3d"))
}

/// `StepToGeom::MakeTrimmedCurve`.
pub fn make_trimmed_curve(model: &StepModel, c: Ref<sg::TrimmedCurve>, factors: &StepFactors) -> Result<Option<TrimmedCurve>> {
    Err(StepError::NotImplemented("StepToGeom::MakeTrimmedCurve"))
}

/// `StepToGeom::MakeTrimmedCurve2d`.
pub fn make_trimmed_curve2d(
    model: &StepModel,
    c: Ref<sg::TrimmedCurve>,
    factors: &StepFactors,
) -> Result<Option<BSplineCurve2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeTrimmedCurve2d"))
}

/// `StepToGeom::MakeVectorWithMagnitude`.
pub fn make_vector_with_magnitude(model: &StepModel, v: Ref<sg::Vector>, factors: &StepFactors) -> Result<Option<Vec3>> {
    Err(StepError::NotImplemented("StepToGeom::MakeVectorWithMagnitude"))
}

/// `StepToGeom::MakeVectorWithMagnitude2d`.
pub fn make_vector_with_magnitude2d(model: &StepModel, v: Ref<sg::Vector>) -> Result<Option<Vec2d>> {
    Err(StepError::NotImplemented("StepToGeom::MakeVectorWithMagnitude2d"))
}

/// `StepToGeom.cxx isValidReal`.
fn is_valid_real(value: f64) -> Result<bool> {
    Err(StepError::NotImplemented("StepToGeom.cxx isValidReal"))
}

/// `StepToGeom.cxx isValidPoint(gp_Pnt)`.
fn is_valid_point(point: &Pnt) -> Result<bool> {
    Err(StepError::NotImplemented("StepToGeom.cxx isValidPoint(gp_Pnt)"))
}

/// `StepToGeom.cxx isValidPoint(gp_Pnt2d)`.
fn is_valid_point2d(point: &Pnt2d) -> Result<bool> {
    Err(StepError::NotImplemented("StepToGeom.cxx isValidPoint(gp_Pnt2d)"))
}

/// `StepToGeom.cxx ExtractParameter`.
fn extract_parameter(
    model: &StepModel,
    curve: &Curve,
    trims: &[sg::TrimmingSelect],
    master_rep: i32,
    factor: f64,
    shift: f64,
    factors: &StepFactors,
) -> Result<Option<f64>> {
    Err(StepError::NotImplemented("StepToGeom.cxx ExtractParameter"))
}
