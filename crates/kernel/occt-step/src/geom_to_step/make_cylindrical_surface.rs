// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeCylindricalSurface`.

use super::elementary_surface;
use crate::entities::step_geom::CylindricalSurface;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};

pub fn make_cylindrical_surface(
    model: &mut StepModel,
    s: &occt_geom::CylindricalSurface,
    factors: &StepFactors,
) -> Ref<CylindricalSurface> {
    let base = elementary_surface(model, s.position(), factors);
    model.make(CylindricalSurface { base, radius: s.radius() / factors.length_factor })
}
