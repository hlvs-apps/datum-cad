// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_GeometricTool`.

use std::sync::Arc;

use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::{EntityClass, Handle, Ref};
use crate::error::Result;
use crate::step_data::StepModel;
use occt_geom::{Curve, GeomCurve, HCurve};
use occt_gp::{elclib, precision};

/// `StepToTopoDS_GeometricTool::PCurve`: the next curve of `curve` on the surface behind number `last`, and its number. 0:
/// there is none.
pub fn pcurve(
    model: &StepModel,
    curve: Ref<sg::SurfaceCurve>,
    surface: Ref<sg::Surface>,
    last: i32,
) -> (i32, Handle<sg::Pcurve>) {
    for (i, &g) in (1..).zip(&model[curve].associated_geometry).skip(last.max(0) as usize) {
        if let Some(p) = model.cast::<sg::Pcurve>(g) {
            if model[p].basis_surface == Some(surface) {
                return (i, Some(p));
            }
        }
    }
    (0, None)
}

/// The two curves of `curve` if both lie on the surface.
fn both_on(model: &StepModel, curve: Ref<sg::SurfaceCurve>, surface: Ref<sg::Surface>) -> Option<[Ref<sg::Pcurve>; 2]> {
    let [a, b] = model[curve].associated_geometry[..] else { return None };
    let on = |g| model.cast::<sg::Pcurve>(g).filter(|&p| model[p].basis_surface == Some(surface));
    Some([on(a)?, on(b)?])
}

/// How often a loop goes along an edge.
fn nb_uses(model: &StepModel, edge: Ref<ss::Edge>, edge_loop: Ref<ss::EdgeLoop>) -> usize {
    model[edge_loop].edge_list.iter().flatten().filter(|&&oe| model[oe].edge_element == Some(edge)).count()
}

/// `StepToTopoDS_GeometricTool::IsSeamCurve`.
pub fn is_seam_curve(
    model: &StepModel,
    curve: Ref<sg::SurfaceCurve>,
    surface: Ref<sg::Surface>,
    edge: Ref<ss::Edge>,
    edge_loop: Ref<ss::EdgeLoop>,
) -> bool {
    model.is_kind(curve, sg::SeamCurve::CLASS)
        || (both_on(model, curve, surface).is_some() && nb_uses(model, edge, edge_loop) == 2)
}

/// `StepToTopoDS_GeometricTool::IsLikeSeam`: the two curves lie on the same surface, but one of them belongs to another
/// face. A cylinder may be two faces on one surface that is nearly closed.
pub fn is_like_seam(
    model: &StepModel,
    curve: Ref<sg::SurfaceCurve>,
    surface: Ref<sg::Surface>,
    edge: Ref<ss::Edge>,
    edge_loop: Ref<ss::EdgeLoop>,
) -> bool {
    let Some([a, b]) = both_on(model, curve, surface) else { return false };
    if nb_uses(model, edge, edge_loop) != 1 {
        return false;
    }
    // The point and the direction of a line.
    let line = |p: Ref<sg::Pcurve>| {
        let line = model.get::<sg::Line>(*model[model[p].reference_to_curve?].items.first()?)?;
        let direction = model[model[line.dir?].orientation?].direction_ratios.xyz;
        Some((model[line.pnt?].coordinates.xyz, direction))
    };
    let (Some((p1, d1)), Some((p2, d2))) = (line(a), line(b)) else { return false };
    let near = |x: f64, y: f64| (x - y).abs() < precision::p_confusion();
    (near(p1[0], p2[0]) || near(p1[1], p2[1])) && near(d1[0], d2[0]) && near(d1[1], d2[1])
}

/// `StepToTopoDS_GeometricTool::UpdateParam3d`: makes the ends of an edge on its curve go upwards. The curve may be turned
/// round. `false`: they do not fit the curve.
pub fn update_param3d(curve: &mut HCurve, w1: &mut f64, w2: &mut f64, preci: f64) -> Result<bool> {
    let (cf, cl) = (curve.first_parameter(), curve.last_parameter());
    let is_bounded = matches!(**curve, Curve::Bezier(_) | Curve::BSpline(_) | Curve::Trimmed(_));
    if is_bounded && !curve.is_closed() {
        for w in [&mut *w1, &mut *w2] {
            if *w < cf {
                *w = cf;
            } else if *w > cl {
                *w = cl;
            }
        }
    }
    if *w1 < *w2 {
        return Ok(true);
    }

    let conf = precision::p_confusion();
    if curve.is_periodic() {
        (*w1, *w2) = elclib::adjust_periodic(cf, cl, conf, *w1, *w2);
    } else if curve.is_closed() {
        if (*w2 - cf).abs() < conf {
            *w2 = cl;
        } else if (*w1 - cl).abs() < conf {
            *w1 = cf;
        } else {
            // The edge goes over the beginning of the curve.
            if curve.value(*w1)?.distance(&curve.value(cf)?) < preci {
                *w1 = cf;
            }
            if curve.value(*w2)?.distance(&curve.value(cl)?) < preci {
                *w2 = cl;
            }
            if (*w2 - *w1).abs() < conf {
                (*w1, *w2) = (cf, cl);
            } else if *w1 > *w2 {
                std::mem::swap(w1, w2);
            }
        }
    } else if let Curve::BSpline(b) = &**curve {
        // Closed within the tolerance.
        if b.start_point().distance(&b.end_point()) <= preci {
            if (*w2 - cf).abs() < conf {
                *w2 = cl;
            } else if (*w1 - cl).abs() < conf {
                *w1 = cf;
            } else {
                std::mem::swap(w1, w2);
            }
        } else if *w1 > *w2 {
            reverse(curve, w1, w2);
        }
        if *w1 == *w2 {
            (*w1, *w2) = (cf, cl);
            return Ok(false);
        }
    } else {
        if *w1 > *w2 {
            reverse(curve, w1, w2);
        }
        if *w1 == *w2 {
            *w1 -= conf;
            *w2 += conf;
        }
        return Ok(false);
    }
    Ok(true)
}

fn reverse(curve: &mut HCurve, w1: &mut f64, w2: &mut f64) {
    *w1 = curve.reversed_parameter(*w1);
    *w2 = curve.reversed_parameter(*w2);
    Arc::make_mut(curve).reverse();
}
