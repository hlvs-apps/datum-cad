// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomToStep_MakeBSplineSurfaceWithKnots`.

use super::make_cartesian_point::make_cartesian_point;
use super::{bounded_surface, knot_type};
use crate::entities::step_geom::{BSplineSurface, BSplineSurfaceForm, BSplineSurfaceWithKnots, KnotType};
use crate::entities::{Grid, Logical, Ref};
use crate::step_data::{StepFactors, StepModel};
use occt_geom::GeomSurface;

/// What a surface with and one without weights have in common.
pub(super) fn poles(model: &mut StepModel, s: &occt_geom::BSplineSurface, factors: &StepFactors) -> BSplineSurface {
    let points = s.poles().iter().map(|p| Some(make_cartesian_point(model, p, factors.length_factor))).collect();
    BSplineSurface {
        base: bounded_surface(),
        u_degree: s.u_degree(),
        v_degree: s.v_degree(),
        control_points_list: Grid::new(s.nb_v_poles() as usize, points),
        surface_form: BSplineSurfaceForm::Unspecified,
        u_closed: s.is_u_closed().into(),
        v_closed: s.is_v_closed().into(),
        self_intersect: Logical::False,
    }
}

/// The kind of the knots, if it is the same in both directions.
pub(super) fn knot_type_of(s: &occt_geom::BSplineSurface) -> KnotType {
    let (u, v) = (s.u_knot_distribution(), s.v_knot_distribution());
    if u == v {
        knot_type(u)
    } else {
        KnotType::Unspecified
    }
}

pub fn make_bspline_surface_with_knots(
    model: &mut StepModel,
    s: &occt_geom::BSplineSurface,
    factors: &StepFactors,
) -> Ref<BSplineSurfaceWithKnots> {
    let base = poles(model, s, factors);
    model.make(BSplineSurfaceWithKnots {
        base,
        u_multiplicities: s.u_multiplicities().to_vec(),
        v_multiplicities: s.v_multiplicities().to_vec(),
        u_knots: s.u_knots().to_vec(),
        v_knots: s.v_knots().to_vec(),
        knot_spec: knot_type_of(s),
    })
}
