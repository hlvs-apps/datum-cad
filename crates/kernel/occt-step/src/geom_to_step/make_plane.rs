// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakePlane`.

use super::elementary_surface;
use crate::entities::step_geom::Plane;
use crate::entities::Ref;
use crate::step_data::{StepFactors, StepModel};
use occt_gp::Pln;

pub fn make_plane(model: &mut StepModel, p: &Pln, factors: &StepFactors) -> Ref<Plane> {
    let base = elementary_surface(model, p.position(), factors);
    model.make(Plane { base })
}
