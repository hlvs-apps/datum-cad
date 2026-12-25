// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeCustom_DirectModification.

use std::sync::Arc;

use occt_brepbuilder::tools::is_really_closed;
use occt_brepbuilder2::modifier::{Modification, NewSurface};
use occt_gp::{gp2d, Trsf2d};
use occt_shapeanalysis::prelude::*;
use occt_topo::brep::Continuity;

use super::{copy_of_curve, Answer, NewCurve};

pub struct DirectModification;

/// What is wrong with an elementary surface: 1 for a left-handed system, 2 for a cone with a negative angle, 3 for both.
/// With it the surface itself, freed of trims.
fn is_indirect(s: &HSurface, l: &Location) -> Option<(i32, HSurface)> {
    let mut s = s;
    while let Surface::RectangularTrimmed(t) = &**s {
        occt_parallel::tick();
        s = t.basis_surface();
    }
    let (position, angle) = match &**s {
        Surface::Plane(p) => (p.position(), 0.),
        Surface::Cylinder(c) => (c.position(), 0.),
        Surface::Cone(c) => (c.position(), c.semi_angle()),
        Surface::Sphere(c) => (c.position(), 0.),
        Surface::Torus(c) => (c.position(), 0.),
        _ => return None,
    };
    let t = l.transformation();
    let is_mirrored = t.is_negative() != (t.vectorial_part().determinant() < 0.);
    let result = i32::from(is_mirrored == position.direct()) + if angle < 0. { 2 } else { 0 };
    (result != 0).then(|| (result, s.clone()))
}

impl Modification for DirectModification {
    fn new_surface(&self, f: &Face) -> Answer<NewSurface> {
        let (Some(s), loc) = bt::surface(f) else { return Ok(None) };
        let Some((kind, s)) = is_indirect(&s, &loc) else { return Ok(None) };
        let mut s = (*s).clone();
        let turned = kind != 2;
        if kind != 1 {
            s.v_reverse();
        }
        if kind != 3 {
            s.u_reverse();
        }
        Ok(Some(NewSurface { surface: Some(Arc::new(s)), loc, tol: bt::tolerance_face(f), rev_wires: turned, rev_face: turned }))
    }

    fn new_curve(&self, e: &Edge) -> Answer<NewCurve> {
        Ok(copy_of_curve(e, |s, l| is_indirect(s, l).is_some()))
    }

    fn new_point(&self, _: &Vertex) -> Answer<(Pnt, f64)> {
        Ok(None)
    }

    fn new_curve2d(&self, e: &Edge, f: &Face, new_e: &Edge, new_f: Option<&Face>) -> Answer<(Option<HCurve2d>, f64)> {
        let (s, loc) = bt::surface(f);
        let kind = s.and_then(|s| is_indirect(&s, &loc)).map_or(0, |r| r.0);
        if kind == 0 && e.is_same(new_e) {
            return Ok(None);
        }
        let (Some(c), first, last) = pcurve(e, f) else { return Ok(Some((None, bt::tolerance_edge(e)))) };
        let tol = bt::tolerance_edge(e);
        let mut c = (*c).clone();
        let mut mirror = |axis| -> occt_brepbuilder2::Result<()> {
            let mut t = Trsf2d::default();
            t.set_mirror_ax2d(&axis);
            c.transform(&t)?;
            Ok(())
        };
        if kind >= 2 {
            mirror(gp2d::OX2D)?;
        }
        if kind == 1 || kind == 2 {
            mirror(gp2d::OY2D)?;
        }
        let c = Arc::new(c);
        if let (true, Some(new_f)) = (kind != 0 && is_really_closed(e, f), new_f) {
            // The modifier asks for the curves of a seam one after the other; the first has to be there.
            if pcurve(&as_e(&new_e.as_shape().reversed()), new_f).0.is_none() {
                let old = pcurve(e, f).0;
                Builder.update_edge_pcurves_face(new_e, old, Some(c.clone()), new_f, tol)?;
                Builder.range_face(new_e, new_f, first, last)?;
            }
        }
        Ok(Some((Some(c), tol)))
    }

    fn new_parameter(&self, _: &Vertex, _: &Edge) -> Answer<(f64, f64)> {
        Ok(None)
    }

    fn continuity(&self, e: &Edge, f1: &Face, f2: &Face, _: &Edge, _: &Face, _: &Face) -> occt_brepbuilder2::Result<Continuity> {
        Ok(bt::continuity_faces(e, f1, f2))
    }
}
