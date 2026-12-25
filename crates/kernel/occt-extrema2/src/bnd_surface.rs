// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomBndLib_Surface on an Adaptor3d_Surface: the evaluators are in occt-bnd, here is the choice between them.
//! BndLib_AddSurface::Add is `surface_box` added to a box.
//!
//! As in OCCT 8, the evaluator is chosen from the Geom surface behind the adaptor when there is one
//! (GeomAdaptor_Surface, or the transformed surface of a GeomAdaptor_TransformedSurface / BRepAdaptor_Surface,
//! trimmed surfaces unwrapped); the swept adaptors (GeomAdaptor_SurfaceOfRevolution / LinearExtrusion) have no
//! Geom surface and go by their GetType(): the elementary types they recognise, else GeomBndLib_OtherSurface.

use crate::grid_eval::surface_grid;
use crate::{Error, Result};
use occt_bnd::geom_bnd_surface::{
    adapted_surface_box, cone_box, cylinder_box, grid_box, plane_box, samples, sphere_box, torus_box,
};
use occt_bnd::BndBox;
use occt_brepadaptor::SurfaceAdaptor;
use occt_geom::SurfaceType;

/// GeomBndLib_Surface(S).Box(U1, U2, V1, V2, Tol).
pub fn surface_box(s: &SurfaceAdaptor, u1: f64, u2: f64, v1: f64, v2: f64, tol: f64) -> Result<BndBox> {
    let geom = match s {
        SurfaceAdaptor::Geom(g) => g.surface(),
        SurfaceAdaptor::Transformed(t) => t.geom_surface_transformed()?,
        SurfaceAdaptor::Extrusion(_) | SurfaceAdaptor::Revolution(_) => None,
    };
    if let Some(h) = geom {
        return Ok(adapted_surface_box(h, u1, u2, v1, v2, tol)?);
    }
    Ok(match s.get_type()? {
        SurfaceType::Plane => plane_box(&s.plane()?, u1, u2, v1, v2, tol),
        SurfaceType::Cylinder => cylinder_box(&s.cylinder()?, u1, u2, v1, v2, tol)?,
        SurfaceType::Cone => cone_box(&s.cone()?, u1, u2, v1, v2, tol)?,
        SurfaceType::Sphere => sphere_box(&s.sphere()?, u1, u2, v1, v2, tol),
        SurfaceType::Torus => torus_box(&s.torus()?, u1, u2, v1, v2, tol)?,
        SurfaceType::BezierSurface | SurfaceType::BSplineSurface => {
            return Err(Error::NotImplemented("GeomBndLib_Surface: spline adaptor without a Geom surface"))
        }
        _ => {
            // GeomBndLib_OtherSurface: ComputeNbUSamples and ComputeNbVSamples give 33 for these kinds.
            let g = surface_grid(s, &samples(u1, u2, 33), &samples(v1, v2, 33))?;
            grid_box(&g.pts, tol)
        }
    })
}

/// BndLib_AddSurface::Add(S, UMin, UMax, VMin, VMax, Tol, B).
pub fn add_surface(s: &SurfaceAdaptor, u1: f64, u2: f64, v1: f64, v2: f64, tol: f64, b: &mut BndBox) -> Result<()> {
    let r = surface_box(s, u1, u2, v1, v2, tol)?;
    b.add(&r);
    Ok(())
}
