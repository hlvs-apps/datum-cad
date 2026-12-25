// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeToroidalSurface`.

use super::elementary_surface;
use crate::entities::step_geom::ToroidalSurface;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};

pub fn make_toroidal_surface(
    model: &mut StepModel,
    s: &occt_geom::ToroidalSurface,
    factors: &StepFactors,
) -> Ref<ToroidalSurface> {
    let base = elementary_surface(model, s.position(), factors);
    let fact = factors.length_factor;
    model.make(ToroidalSurface { base, major_radius: s.major_radius() / fact, minor_radius: s.minor_radius() / fact })
}
