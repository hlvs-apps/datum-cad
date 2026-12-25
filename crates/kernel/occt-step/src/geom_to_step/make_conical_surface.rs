// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeConicalSurface`.

use super::elementary_surface;
use crate::entities::step_geom::ConicalSurface;
use crate::entities::Ref;
use crate::error::{Result, StepError};
use crate::step_data::{StepFactors, StepModel};
use std::f64::consts::FRAC_PI_2;

/// A cone that opens against its axis cannot be written.
pub fn make_conical_surface(
    model: &mut StepModel,
    s: &occt_geom::ConicalSurface,
    factors: &StepFactors,
) -> Result<Ref<ConicalSurface>> {
    let base = elementary_surface(model, s.position(), factors);
    let semi_angle = s.semi_angle();
    if !(0. ..=FRAC_PI_2).contains(&semi_angle) {
        return Err(StepError::raised("Conicalsurface not STEP conformant"));
    }
    Ok(model.make(ConicalSurface { base, radius: s.ref_radius() / factors.length_factor, semi_angle }))
}
