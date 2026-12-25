// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeSphericalSurface`.

use super::elementary_surface;
use crate::entities::step_geom::SphericalSurface;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};

pub fn make_spherical_surface(
    model: &mut StepModel,
    s: &occt_geom::SphericalSurface,
    factors: &StepFactors,
) -> Ref<SphericalSurface> {
    let base = elementary_surface(model, s.position(), factors);
    model.make(SphericalSurface { base, radius: s.radius() / factors.length_factor })
}
