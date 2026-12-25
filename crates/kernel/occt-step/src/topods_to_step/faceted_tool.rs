// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_FacetedTool`.

use super::{curve_on_surface, FacetedError};
use crate::error::{OrNull, Result};
use occt_geom::geom2d::Curve2d;
use occt_geom::Surface;
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Explorer, Shape, ShapeEnum};

/// `TopoDSToStep_FacetedTool::CheckTopoDSShape`: whether the faces of a shape are flat and their edges straight. The first
/// edge whose curve on the surface is a line ends the search, as in OCCT: what comes after it is not looked at.
pub fn check_topods_shape(shape: &Shape) -> Result<std::result::Result<(), FacetedError>> {
    for face in Explorer::find(shape, ShapeEnum::Face) {
        let face = topods::face(&face)?;
        let surface = bt::surface(&face).0.or_null("the surface of a face")?;
        let is_flat = match &*surface {
            Surface::Plane(_) => true,
            Surface::BSpline(s) => (s.u_degree(), s.v_degree(), s.nb_u_poles(), s.nb_v_poles()) == (1, 1, 2, 2),
            Surface::Bezier(s) => (s.u_degree(), s.v_degree(), s.nb_u_poles(), s.nb_v_poles()) == (1, 1, 2, 2),
            _ => false,
        };
        if !is_flat {
            return Ok(Err(FacetedError::SurfaceNotPlane));
        }
        for edge in Explorer::find(&face, ShapeEnum::Edge) {
            let curve = curve_on_surface(&topods::edge(&edge)?, &face)?.0.or_null("the curve of an edge on a face")?;
            let is_straight = match &*curve {
                Curve2d::Line(_) => return Ok(Ok(())),
                Curve2d::BSpline(c) => (c.degree(), c.nb_poles()) == (1, 2),
                Curve2d::Bezier(c) => (c.degree(), c.nb_poles()) == (1, 2),
                _ => false,
            };
            if !is_straight {
                return Ok(Err(FacetedError::PCurveNotLinear));
            }
        }
    }
    Ok(Ok(()))
}
