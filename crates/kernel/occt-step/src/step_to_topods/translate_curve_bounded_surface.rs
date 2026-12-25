// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateCurveBoundedSurface`.

use std::sync::Arc;

use super::translate_composite_curve::translate_composite_curve;
use super::turned_conic::with_meant_half;
use crate::entities::step_geom as sg;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use crate::step_to_geom::make_surface;
use crate::transfer::TransientProcess;
use occt_brepbuilder2::brep_lib::make_face;
use occt_geom::{HSurface, Surface};
use occt_gp::precision;
use occt_topo::{Builder, Face};

/// The surface of a face: a B-spline surface that is closed becomes a periodic one.
pub(super) fn face_surface(
    model: &StepModel,
    surface: Ref<sg::Surface>,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<HSurface>> {
    let Some(mut made) = make_surface(model, surface, factors)? else { return Ok(None) };
    if let Some(meant) = with_meant_half(model, surface, &made, tp, factors)? {
        made = meant;
    }
    let mut made = Arc::new(made);
    if model.cast::<sg::BSplineSurface>(surface).is_some() {
        if let Some(periodic) = occt_shapeprocess::shape_algo::convert_to_periodic(&made)? {
            tp.add_warning(surface, "Surface forced to be periodic");
            made = periodic;
        }
    }
    Ok(Some(made))
}

/// `IsKind(STANDARD_TYPE(Geom_BoundedSurface))`.
pub(super) fn is_bounded(surface: &Surface) -> bool {
    matches!(surface, Surface::BSpline(_) | Surface::Bezier(_) | Surface::RectangularTrimmed(_))
}

/// `StepToTopoDS_TranslateCurveBoundedSurface::Init`.
pub fn translate_curve_bounded_surface(
    model: &StepModel,
    surface: Ref<sg::CurveBoundedSurface>,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<Option<Face>> {
    let s = &model[surface];
    let made = match s.basis_surface {
        Some(basis) => face_surface(model, basis, tp, factors)?.map(|made| (basis, made)),
        None => None,
    };
    let Some((basis, made)) = made else {
        tp.add_fail(surface, "Basis surface not translated");
        return Ok(None);
    };
    let mut face = Builder.make_face(Some(made.clone()), precision::confusion());
    if s.implicit_outer {
        if is_bounded(&made) {
            face = make_face(&made, precision::confusion())?.face_result()?.clone();
        } else {
            tp.add_warning(surface, "Cannot make natural bounds on infinite surface");
        }
    }
    for curve in s.boundaries.iter().filter_map(|&b| model.cast::<sg::BoundaryCurve>(b)) {
        // OCCT works with the precision 1e-7 here, whatever the file says.
        let (wire, _) = translate_composite_curve(model, curve.into(), Some((basis, &made)), tp, precision::confusion(), factors)?;
        match wire {
            Some(wire) => Builder.add(&face, &wire)?,
            None => tp.add_warning(surface, "Boundary not translated"),
        }
    }
    Ok(Some(face))
}
