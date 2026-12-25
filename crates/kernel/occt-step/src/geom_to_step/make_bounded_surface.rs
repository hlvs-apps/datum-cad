// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeBoundedSurface`.

use super::make_bspline_surface_with_knots::make_bspline_surface_with_knots;
use super::make_bspline_surface_with_knots_and_rational_bspline_surface::make_bspline_surface_with_knots_and_rational_bspline_surface;
use super::make_rectangular_trimmed_surface::make_rectangular_trimmed_surface;
use crate::entities::step_geom::BoundedSurface;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_convert::geom_convert::surface_to_bspline_surface;
use occt_geom::{BSplineSurface, GeomSurface, Surface};

/// `None`: the surface is of another kind.
pub fn make_bounded_surface(model: &mut StepModel, s: &Surface, factors: &StepFactors) -> Result<Option<Ref<BoundedSurface>>> {
    let any = |model: &mut StepModel, s: &BSplineSurface| {
        if s.is_u_rational() || s.is_v_rational() {
            make_bspline_surface_with_knots_and_rational_bspline_surface(model, s, factors).into()
        } else {
            make_bspline_surface_with_knots(model, s, factors).into()
        }
    };
    Ok(match s {
        Surface::BSpline(s) if s.is_u_periodic() || s.is_v_periodic() => {
            let mut s = s.clone();
            s.set_u_not_periodic();
            s.set_v_not_periodic();
            Some(any(model, &s))
        }
        Surface::BSpline(s) => Some(any(model, s)),
        Surface::Bezier(_) => Some(any(model, &surface_to_bspline_surface(s)?)),
        Surface::RectangularTrimmed(s) => make_rectangular_trimmed_surface(model, s, factors)?.map(Into::into),
        _ => None,
    })
}
