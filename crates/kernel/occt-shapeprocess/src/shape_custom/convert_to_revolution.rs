// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeCustom_ConvertToRevolution.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_brepbuilder2::modifier::{Modification, NewSurface};
use occt_geom::{Circle, Line, OffsetSurface, RectangularTrimmedSurface, SurfaceOfRevolution, TrimmedCurve};
use occt_gp::{Ax1, Ax2, Ax3, Dir};
use occt_shapeanalysis::prelude::*;
use occt_topo::brep::Continuity;

use super::{copy_of_curve, Answer, NewCurve};

pub struct ConvertToRevolution;

/// IsToConvert: the sphere, torus, cylinder or cone that a surface is, or that lies below one trim or offset.
fn round_basis(s: &HSurface) -> Option<&HSurface> {
    let basis = match &**s {
        Surface::RectangularTrimmed(t) => t.basis_surface(),
        Surface::Offset(o) => o.basis_surface(),
        _ => s,
    };
    matches!(&**basis, Surface::Sphere(_) | Surface::Torus(_) | Surface::Cylinder(_) | Surface::Cone(_)).then_some(basis)
}

/// The surface of revolution for an elementary surface.
fn revolution(s: &Surface) -> occt_brepbuilder2::Result<Option<HSurface>> {
    let position: &Ax3 = match s {
        Surface::Sphere(s) => s.position(),
        Surface::Torus(s) => s.position(),
        Surface::Cylinder(s) => s.position(),
        Surface::Cone(s) => s.position(),
        _ => return Ok(None),
    };
    let (pos, dir, x) = (*position.location(), *position.direction(), *position.x_direction());
    let at = |r: f64| Pnt::from_xyz(pos.xyz().added(x.xyz().multiplied(r)));
    let across = x.crossed(&dir)?;
    let basis = match s {
        Surface::Sphere(s) => {
            let c = Curve::Circle(Circle::new(Ax2::new(pos, across, x)?, s.radius())?);
            Curve::Trimmed(TrimmedCurve::new(Arc::new(c), -PI / 2., PI / 2., true, true)?)
        }
        Surface::Torus(s) => Curve::Circle(Circle::new(Ax2::new(at(s.major_radius()), across, x)?, s.minor_radius())?),
        Surface::Cylinder(s) => Curve::Line(Line::new(Ax1::new(at(s.radius()), dir))),
        Surface::Cone(s) => {
            let n = Dir::from_xyz(dir.xyz().added(x.xyz().multiplied(s.semi_angle().tan())))?;
            Curve::Line(Line::new(Ax1::new(at(s.ref_radius()), n)))
        }
        _ => return Ok(None),
    };
    let mut axis = *position.axis();
    if !position.direct() {
        axis.reverse();
    }
    Ok(Some(Arc::new(Surface::Revolution(SurfaceOfRevolution::new(basis, &axis)))))
}

impl Modification for ConvertToRevolution {
    fn new_surface(&self, f: &Face) -> Answer<NewSurface> {
        let (Some(s), loc) = bt::surface(f) else { return Ok(None) };
        let Some(basis) = round_basis(&s) else { return Ok(None) };
        let Some(rev) = revolution(basis)? else { return Ok(None) };
        let surface = match &*s {
            Surface::RectangularTrimmed(t) => {
                let (u1, u2, v1, v2) = t.bounds();
                Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::with_bounds(rev, u1, u2, v1, v2)?))
            }
            Surface::Offset(o) => Arc::new(Surface::Offset(OffsetSurface::new(rev, o.offset(), false)?)),
            _ => rev,
        };
        Ok(Some(NewSurface { surface: Some(surface), loc, tol: bt::tolerance_face(f), rev_wires: false, rev_face: false }))
    }

    fn new_curve(&self, e: &Edge) -> Answer<NewCurve> {
        Ok(copy_of_curve(e, |s, _| round_basis(s).is_some()))
    }

    fn new_point(&self, _: &Vertex) -> Answer<(Pnt, f64)> {
        Ok(None)
    }

    fn new_curve2d(&self, e: &Edge, f: &Face, new_e: &Edge, _: Option<&Face>) -> Answer<(Option<HCurve2d>, f64)> {
        let s = bt::surface(f).0;
        let basis = s.as_ref().and_then(round_basis);
        if basis.is_none() && e.is_same(new_e) {
            return Ok(None);
        }
        let c = match pcurve(e, f).0 {
            Some(c) => {
                let mut c = (*c).clone();
                if matches!(basis.map(|b| &**b), Some(Surface::Sphere(_))) {
                    c.translate(&Vec2d::new(0., 2. * PI))?;
                }
                Some(Arc::new(c))
            }
            None => None,
        };
        Ok(Some((c, bt::tolerance_edge(e))))
    }

    fn new_parameter(&self, _: &Vertex, _: &Edge) -> Answer<(f64, f64)> {
        Ok(None)
    }

    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, _: &Edge, _: &Face, _: &Face) -> occt_brepbuilder2::Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
}
