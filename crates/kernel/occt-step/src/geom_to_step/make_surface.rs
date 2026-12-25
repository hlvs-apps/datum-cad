// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeSurface`.

use super::make_bounded_surface::make_bounded_surface;
use super::make_elementary_surface::make_elementary_surface;
use super::make_swept_surface::make_swept_surface;
use super::surface;
use crate::entities::step_geom::{self, OffsetSurface};
use crate::entities::{Logical, Ref};
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use occt_geom::Surface;

/// `None`: the surface cannot be written. That is so only if a surface it is made from cannot.
pub fn make_surface(model: &mut StepModel, s: &Surface, factors: &StepFactors) -> Result<Option<Ref<step_geom::Surface>>> {
    Ok(match s {
        Surface::Bezier(_) | Surface::BSpline(_) | Surface::RectangularTrimmed(_) => {
            make_bounded_surface(model, s, factors)?.map(Into::into)
        }
        Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => {
            make_elementary_surface(model, s, factors)?.map(Into::into)
        }
        Surface::LinearExtrusion(_) | Surface::Revolution(_) => make_swept_surface(model, s, factors)?.map(Into::into),
        Surface::Offset(s) => {
            let Some(basis) = make_surface(model, s.basis_surface(), factors)? else { return Ok(None) };
            let entity = model.make(OffsetSurface {
                base: surface(),
                basis_surface: Some(basis),
                distance: s.offset() / factors.length_factor,
                self_intersect: Logical::False,
            });
            Some(entity.into())
        }
    })
}
