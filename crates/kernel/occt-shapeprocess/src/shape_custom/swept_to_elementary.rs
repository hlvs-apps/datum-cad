// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeCustom_SweptToElementary.

use std::sync::Arc;

use occt_brepadaptor::{CurveAdaptor, SurfaceOfLinearExtrusionAdaptor, SurfaceOfRevolutionAdaptor};
use occt_brepbuilder2::modifier::{Modification, NewSurface};
use occt_geom::{ConicalSurface, CylindricalSurface, GeomAdaptorCurve, SphericalSurface, SurfaceType, ToroidalSurface};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisSurface;
use occt_topo::brep::Continuity;

use super::{copy_of_curve, failed, Answer, NewCurve};

pub struct SweptToElementary;

/// IsToConvert. A swept surface below a trim or an offset is not found, as in OCCT.
fn is_swept(s: &Surface) -> bool {
    matches!(s, Surface::Revolution(_) | Surface::LinearExtrusion(_))
}

/// The elementary surface that a swept surface is.
fn elementary(s: &Surface) -> occt_brepbuilder2::Result<Option<Surface>> {
    let adaptor = |c: &HCurve| -> occt_brepbuilder2::Result<CurveAdaptor> {
        Ok(CurveAdaptor::Geom(GeomAdaptorCurve::with_bounds(c, c.first_parameter(), c.last_parameter())?))
    };
    Ok(match s {
        Surface::Revolution(r) => {
            let a = SurfaceOfRevolutionAdaptor::new(adaptor(r.basis_curve())?, &r.axis())?;
            match a.get_type()? {
                SurfaceType::Cylinder => Some(Surface::Cylinder(CylindricalSurface::from_cylinder(&a.cylinder()?))),
                SurfaceType::Sphere => Some(Surface::Sphere(SphericalSurface::from_sphere(&a.sphere()?))),
                SurfaceType::Cone => Some(Surface::Cone(ConicalSurface::from_cone(&a.cone()?))),
                SurfaceType::Torus => Some(Surface::Torus(ToroidalSurface::from_torus(&a.torus()?))),
                _ => None,
            }
        }
        Surface::LinearExtrusion(e) => {
            let a = SurfaceOfLinearExtrusionAdaptor::new(adaptor(e.basis_curve())?, *e.direction());
            match a.get_type()? {
                SurfaceType::Cylinder => Some(Surface::Cylinder(CylindricalSurface::from_cylinder(&a.cylinder()?))),
                _ => None,
            }
        }
        _ => None,
    })
}

impl Modification for SweptToElementary {
    fn new_surface(&self, f: &Face) -> Answer<NewSurface> {
        let (Some(s), loc) = bt::surface(f) else { return Ok(None) };
        let Some(new) = elementary(&s)? else { return Ok(None) };
        Ok(Some(NewSurface { surface: Some(Arc::new(new)), loc, tol: bt::tolerance_face(f), rev_wires: false, rev_face: false }))
    }

    fn new_curve(&self, e: &Edge) -> Answer<NewCurve> {
        Ok(copy_of_curve(e, |s, _| is_swept(s)))
    }

    fn new_point(&self, _: &Vertex) -> Answer<(Pnt, f64)> {
        Ok(None)
    }

    fn new_curve2d(&self, e: &Edge, f: &Face, new_e: &Edge, new_f: Option<&Face>) -> Answer<(Option<HCurve2d>, f64)> {
        let old = bt::surface(f).0;
        if !old.as_deref().is_some_and(is_swept) && e.is_same(new_e) {
            return Ok(None);
        }
        let tol = bt::tolerance_edge(e);
        let Some(c) = pcurve(e, f).0 else { return Ok(Some((None, tol))) };
        let mut c = (*c).clone();
        let new = new_f.and_then(|f| bt::surface(f).0);
        if let (Some(Surface::Revolution(r)), Some(new)) = (old.as_deref(), &new) {
            let (u1, _, v1, _) = r.bounds();
            match &**new {
                Surface::Torus(_) => {
                    let mut sas = ShapeAnalysisSurface::new(new.clone()).map_err(failed)?;
                    let p = sas.value_of_uv(r.value(u1, v1)?, CONFUSION).map_err(failed)?;
                    c.translate(&Vec2d::new(p.x() - u1, p.y() - v1))?;
                }
                Surface::Sphere(s) => {
                    let (us, _, vs, _) = s.bounds();
                    let centre = s.position().location();
                    let to = |p: Pnt| Vec3::from_points(centre, &p);
                    let angle = to(s.value(us, vs)?).angle(&to(r.value(u1, v1)?))?;
                    c.translate(&Vec2d::new(0., vs - v1 + angle))?;
                }
                _ => {}
            }
        }
        Ok(Some((Some(Arc::new(c)), tol)))
    }

    fn new_parameter(&self, _: &Vertex, _: &Edge) -> Answer<(f64, f64)> {
        Ok(None)
    }

    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, _: &Edge, _: &Face, _: &Face) -> occt_brepbuilder2::Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
}
