// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeCustom_ConvertToBSpline.

use std::sync::Arc;

use occt_brepbuilder2::modifier::{Modification, NewSurface};
use occt_geom::{OffsetSurface, RectangularTrimmedSurface, Shape as Smoothness};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_construct::convert_surface_to_bspline;
use occt_topo::brep::Continuity;

use super::{copy_of_curve, failed, Answer, NewCurve};

/// Which surfaces become splines.
#[derive(Clone, Copy, Debug)]
pub struct ConvertToBSpline {
    pub extrusion: bool,
    pub revolution: bool,
    pub offset: bool,
    pub plane: bool,
}

impl Default for ConvertToBSpline {
    fn default() -> Self {
        ConvertToBSpline { extrusion: true, revolution: true, offset: true, plane: false }
    }
}

fn untrimmed(s: &HSurface) -> &HSurface {
    if let Surface::RectangularTrimmed(t) = &**s {
        t.basis_surface()
    } else {
        s
    }
}

impl ConvertToBSpline {
    fn is_to_convert(&self, s: &HSurface) -> bool {
        match &**untrimmed(s) {
            Surface::Offset(o) => self.offset || self.is_to_convert(o.basis_surface()),
            Surface::LinearExtrusion(_) => self.extrusion,
            Surface::Revolution(_) => self.revolution,
            Surface::Plane(_) => self.plane,
            _ => false,
        }
    }
}

impl Modification for ConvertToBSpline {
    fn new_surface(&self, f: &Face) -> Answer<NewSurface> {
        let (Some(s), loc) = bt::surface(f) else { return Ok(None) };
        let (mut u1, mut u2, mut v1, mut v2) = s.bounds();
        let (umin, umax, vmin, vmax) = occt_bnd::brep_bnd_lib::uv_bounds(f).map_err(failed)?;
        if precision::is_infinite(u1) || precision::is_infinite(u2) {
            (u1, u2) = (umin, umax);
        }
        if precision::is_infinite(v1) || precision::is_infinite(v2) {
            (v1, v2) = (vmin, vmax);
        }
        if !self.is_to_convert(&s) {
            return Ok(None);
        }
        let surf = untrimmed(&s);
        let convert = |s: &HSurface, cnt: Smoothness| -> occt_brepbuilder2::Result<HSurface> {
            let b = convert_surface_to_bspline(s, u1, u2, v1, v2, precision::approximation(), cnt, 10000, 15).map_err(failed)?;
            Ok(Arc::new(Surface::BSpline(b.ok_or_else(|| failed("ShapeConstruct::ConvertSurfaceToBSpline has no result"))?)))
        };
        let mut new = match &**surf {
            Surface::Offset(o) if !self.offset => {
                let b = convert(o.basis_surface(), surf.continuity())?;
                Arc::new(Surface::Offset(OffsetSurface::new(b, o.offset(), false)?))
            }
            Surface::Offset(_) => convert(surf, Smoothness::C0)?,
            _ => convert(surf, surf.continuity())?,
        };
        if let Surface::RectangularTrimmed(t) = &*s {
            let (a, b, c, d) = t.bounds();
            new = Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::with_bounds(new, a, b, c, d)?));
        }
        Ok(Some(NewSurface { surface: Some(new), loc, tol: bt::tolerance_face(f), rev_wires: false, rev_face: false }))
    }

    fn new_curve(&self, e: &Edge) -> Answer<NewCurve> {
        Ok(copy_of_curve(e, |s, _| self.is_to_convert(s)))
    }

    fn new_point(&self, _: &Vertex) -> Answer<(Pnt, f64)> {
        Ok(None)
    }

    fn new_curve2d(&self, e: &Edge, f: &Face, new_e: &Edge, _: Option<&Face>) -> Answer<(Option<HCurve2d>, f64)> {
        let converts = bt::surface(f).0.is_some_and(|s| self.is_to_convert(&s));
        if !converts && e.is_same(new_e) {
            return Ok(None);
        }
        Ok(Some((pcurve(e, f).0.map(|c| Arc::new((*c).clone())), bt::tolerance_edge(e))))
    }

    fn new_parameter(&self, _: &Vertex, _: &Edge) -> Answer<(f64, f64)> {
        Ok(None)
    }

    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, _: &Edge, _: &Face, _: &Face) -> occt_brepbuilder2::Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
}
