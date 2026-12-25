// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomGridEval_Surface and GeomGridEval_Curve on an adaptor (ModelingData/TKG3d/GeomGridEval): the evaluators are in
//! occt-geom, here is the choice for adaptors that move a surface or hold none.

use crate::{CurveAdaptor, Result, SurfaceAdaptor};
pub use occt_geom::grid_eval::{curve_grid_geom, surface_grid_geom, Grid};
use occt_geom::grid_eval::{extrusion_grid, revolution_grid};
use occt_geom::{ConicalSurface, CylindricalSurface, HSurface, Plane, SphericalSurface, Surface, SurfaceType, ToroidalSurface};
use occt_gp::{Pnt, TrsfForm};
use std::sync::Arc;

/// GeomGridEval_Surface(Adaptor3d_Surface).EvaluateGrid(U, V).
pub fn surface_grid(s: &SurfaceAdaptor, us: &[f64], vs: &[f64]) -> Result<Grid> {
    match s {
        SurfaceAdaptor::Transformed(t) => {
            let Some(h) = t.geom_surface() else { return Ok(Grid::default()) };
            let mut g = surface_grid_geom(h, us, vs)?;
            if t.trsf().form() != TrsfForm::Identity {
                g.pts.iter_mut().for_each(|p| p.transform(t.trsf()));
            }
            return Ok(g);
        }
        SurfaceAdaptor::Geom(g) => {
            if let Some(h) = g.surface() {
                return Ok(surface_grid_geom(h, us, vs)?);
            }
        }
        SurfaceAdaptor::Revolution(r) => {
            if let Some(h) = elementary(s)? {
                return Ok(surface_grid_geom(&h, us, vs)?);
            }
            if let CurveAdaptor::Geom(g) = r.basis_curve() {
                if let Some(c) = g.curve() {
                    return Ok(revolution_grid(c, r.axe_of_revolution(), us, vs)?);
                }
            }
        }
        SurfaceAdaptor::Extrusion(e) => {
            if let Some(h) = elementary(s)? {
                return Ok(surface_grid_geom(&h, us, vs)?);
            }
            if let CurveAdaptor::Geom(g) = e.basis_curve() {
                if let Some(c) = g.curve() {
                    return Ok(extrusion_grid(c, e.direction().xyz(), us, vs)?);
                }
            }
        }
    }
    // GeomGridEval_OtherSurface
    if us.is_empty() || vs.is_empty() {
        return Ok(Grid::default());
    }
    let mut g = Grid::new(us.len(), vs.len());
    for &u in us {
        for &v in vs {
            g.pts.push(s.value(u, v)?);
        }
    }
    Ok(g)
}

/// CreateGeomSurfaceFromAdaptor for the swept adaptors whose GetType() recognises an elementary surface.
fn elementary(s: &SurfaceAdaptor) -> Result<Option<HSurface>> {
    Ok(Some(Arc::new(match s.get_type()? {
        SurfaceType::Plane => Surface::Plane(Plane::from_pln(&s.plane()?)),
        SurfaceType::Cylinder => Surface::Cylinder(CylindricalSurface::from_cylinder(&s.cylinder()?)),
        SurfaceType::Cone => Surface::Cone(ConicalSurface::from_cone(&s.cone()?)),
        SurfaceType::Sphere => Surface::Sphere(SphericalSurface::from_sphere(&s.sphere()?)),
        SurfaceType::Torus => Surface::Torus(ToroidalSurface::from_torus(&s.torus()?)),
        _ => return Ok(None),
    })))
}

/// GeomGridEval_Curve(Adaptor3d_Curve).EvaluateGrid.
pub fn curve_grid(c: &CurveAdaptor, ps: &[f64]) -> Result<Vec<Pnt>> {
    if let CurveAdaptor::Geom(g) = c {
        if let Some(c) = g.curve() {
            return Ok(curve_grid_geom(c, ps)?);
        }
    }
    ps.iter().map(|&p| c.d0(p)).collect()
}
