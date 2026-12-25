// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeBSplineSurfaceWithKnotsAndRationalBSplineSurface`.

use super::make_bspline_surface_with_knots::{knot_type_of, poles};
use crate::entities::step_geom::BSplineSurfaceWithKnotsAndRationalBSplineSurface;
use crate::entities::{Grid, Ref};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::BSplineSurface;

pub fn make_bspline_surface_with_knots_and_rational_bspline_surface(
    model: &mut StepModel,
    s: &BSplineSurface,
    factors: &StepFactors,
) -> Ref<BSplineSurfaceWithKnotsAndRationalBSplineSurface> {
    let base = poles(model, s, factors);
    model.make(BSplineSurfaceWithKnotsAndRationalBSplineSurface {
        base,
        u_multiplicities: s.u_multiplicities().to_vec(),
        v_multiplicities: s.v_multiplicities().to_vec(),
        u_knots: s.u_knots().to_vec(),
        v_knots: s.v_knots().to_vec(),
        knot_spec: knot_type_of(s),
        weights_data: Grid::new(s.nb_v_poles() as usize, s.weights().to_vec()),
    })
}
