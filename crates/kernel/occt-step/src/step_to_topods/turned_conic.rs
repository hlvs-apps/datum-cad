// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Which half of a circle or an ellipse a surface of revolution sweeps. Not a part of OCCT.
//!
//! Turned about one of its diameters, each half of such a curve sweeps the whole surface, and the two see it from different
//! sides. A file names the whole curve. `StepToGeom::MakeSurfaceOfRevolution` always takes the half on one side of the axis;
//! if the file means the other one, the curves on the surface do not fit and the faces are turned inside out. The curves on
//! the surface tell which one is meant.

use std::f64::consts::PI;
use std::sync::Arc;

use super::translate_edge::{get_cartesian_points, make_pcurve};
use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use crate::step_to_geom::{caught, make_curve};
use crate::transfer::TransientProcess;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Curve, GeomCurve, GeomSurface, OffsetSurface, Surface, SurfaceOfRevolution, TrimmedCurve};
use occt_gp::{elclib, precision, Pnt};
use occt_shapeanalysis::shape_analysis::ShapeAnalysisCurve;

/// The same surface as `made`, or the one below its offset, of another curve.
fn of_curve(made: &Surface, curve: Curve) -> Result<Option<Surface>> {
    Ok(match made {
        Surface::Revolution(r) => Some(Surface::Revolution(SurfaceOfRevolution::new(curve, &r.axis()))),
        Surface::Offset(o) => match of_curve(o.basis_surface(), curve)? {
            Some(basis) => Some(Surface::Offset(OffsetSurface::new(Arc::new(basis), o.offset(), true)?)),
            None => None,
        },
        _ => None,
    })
}

fn turned_curve(made: &Surface) -> Option<&Curve> {
    match made {
        Surface::Revolution(r) => Some(r.basis_curve()),
        Surface::Offset(o) => turned_curve(o.basis_surface()),
        _ => None,
    }
}

/// The surface with the half that the file means. `None`: `made` is no such surface, is right, or nothing tells.
pub(super) fn with_meant_half(
    model: &StepModel,
    surface: Ref<sg::Surface>,
    made: &Surface,
    tp: &TransientProcess,
    factors: &StepFactors,
) -> Result<Option<Surface>> {
    let mut turned = surface;
    while let Some(basis) = model.get::<sg::OffsetSurface>(turned).and_then(|o| o.basis_surface) {
        turned = basis;
    }
    let Some(swept) = model.get::<sg::SurfaceOfRevolution>(turned).and_then(|r| r.swept_curve) else { return Ok(None) };
    let Some(cut) = turned_curve(made).filter(|c| matches!(c, Curve::Trimmed(_))) else { return Ok(None) };
    // Where the half that was taken begins on the curve of the file.
    let Some(whole) = make_curve(model, swept, factors)? else { return Ok(None) };
    let start = cut.value(cut.first_parameter())?;
    let begin = match &whole {
        Curve::Circle(c) => elclib::parameter_circ(&c.circ(), &start),
        Curve::Ellipse(e) => elclib::parameter_elips(&e.elips()?, &start),
        _ => return Ok(None),
    };
    let Some(whole_surface) = of_curve(made, whole.clone())? else { return Ok(None) };

    let (mut nb_taken, mut nb_other) = (0, 0);
    for pcurve in tp.graph.sharings_of::<sg::Pcurve>(model, surface) {
        let Some(on_surface) = make_pcurve(model, pcurve, made, factors)? else { continue };
        for curve in tp.graph.sharings_of::<sg::SurfaceCurve>(model, pcurve) {
            let Some(in_space) = model[curve].curve3d else { continue };
            let Some(in_space) = caught(make_curve(model, in_space, factors))?.map(Arc::new) else { continue };
            for edge in tp.graph.sharings_of::<ss::EdgeCurve>(model, curve) {
                let (mut p1, mut p2) = (Pnt::default(), Pnt::default());
                if get_cartesian_points(model, edge, factors, &mut p1, &mut p2).is_err() {
                    continue;
                }
                let place = |p: &Pnt| ShapeAnalysisCurve::new().project(&in_space, p, precision::confusion(), false).2;
                let (t1, mut t2) = (place(&p1), place(&p2));
                if t2 - t1 < precision::p_confusion() && in_space.is_closed() {
                    t2 += in_space.last_parameter() - in_space.first_parameter();
                }
                let t = 0.5 * (t1 + t2);
                let Ok(at) = on_surface.value(t) else { continue };
                let (Ok(p), Ok(q)) = (whole_surface.value(at.x(), at.y()), in_space.value(t)) else { continue };
                // The number of halves behind the beginning.
                let halves = (at.y() - begin) / PI;
                if p.distance(&q) > 1e-3 * (1. + p1.distance(&p2)) || (halves - halves.round()).abs() < 1e-6 {
                    continue;
                }
                if halves.floor().rem_euclid(2.) == 0. {
                    nb_taken += 1;
                } else {
                    nb_other += 1;
                }
            }
        }
    }
    if nb_taken > 0 || nb_other == 0 {
        return Ok(None);
    }
    // As it lies in the file, so that the curves on the surface fit.
    let half = TrimmedCurve::new(Arc::new(whole), begin + PI, begin + 2. * PI, true, true)?;
    of_curve(made, Curve::Trimmed(half))
}
