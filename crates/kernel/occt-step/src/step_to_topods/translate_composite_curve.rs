// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateCompositeCurve`.

use std::sync::Arc;

use super::translate_edge::make_pcurve;
use crate::destep::SurfaceCurveMode;
use crate::entities::step_geom as sg;
use crate::entities::{Handle, Ref};
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use crate::step_to_geom::{caught, make_curve};
use crate::transfer::TransientProcess;
use occt_brepbuilder::MakeEdge;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomCurve, HSurface};
use occt_gp::precision;
use occt_shapeanalysis::prelude::{as_e, decode_status, Status, TIter, WireData};
use occt_shapefix::ShapeFixWire;
use occt_topo::{Builder, Edge, Location, Wire};

/// How many composite curves may be parts of one another. OCCT runs out of stack at a curve that is a part of its part.
const DEEPEST: usize = 50;

/// `StepToTopoDS_TranslateCompositeCurve::Init`. The wire, and whether a segment goes to infinity. `on`: the surface that
/// the curve bounds.
pub fn translate_composite_curve(
    model: &StepModel,
    curve: Ref<sg::CompositeCurve>,
    on: Option<(Ref<sg::Surface>, &HSurface)>,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
) -> Result<(Option<Wire>, bool)> {
    let on = on.filter(|_| model.parameters.read_surface_curve_mode != SurfaceCurveMode::Force3d);
    let mut is_infinite = false;
    let wire = translate(model, curve, on, tp, preci, factors, &mut is_infinite, &mut Vec::new())?;
    Ok((wire, is_infinite))
}

/// `open`: the curves that this one is a part of.
fn translate(
    model: &StepModel,
    curve: Ref<sg::CompositeCurve>,
    on: Option<(Ref<sg::Surface>, &HSurface)>,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
    is_infinite: &mut bool,
    open: &mut Vec<Ref<sg::CompositeCurve>>,
) -> Result<Option<Wire>> {
    *is_infinite = false;
    let mut is_closed = false;
    let mut data = WireData::new();
    for &segment in &model[curve].segments {
        let Some(segment) = segment else {
            tp.add_fail(curve, "Null segment");
            return Ok(None);
        };
        let s = &model[segment];
        let Some(parent) = s.parent_curve else {
            tp.add_fail(curve, "Segment has null parent curve");
            return Ok(None);
        };
        is_closed = s.transition != sg::TransitionCode::Discontinuous;

        if let Some(inner) = model.cast::<sg::CompositeCurve>(parent) {
            if inner == curve || open.contains(&inner) || open.len() >= DEEPEST {
                tp.add_fail(segment, "Cyclic reference; segment dropped");
                continue;
            }
            open.push(curve);
            let wire = translate(model, inner, on, tp, preci, factors, is_infinite, open);
            open.pop();
            let Some(wire) = wire? else { continue };
            let at = data.nb_edges() + 1;
            for edge in TIter::of(&wire) {
                if s.same_sense {
                    data.add_edge(&as_e(&edge), 0);
                } else {
                    let place = if at > data.nb_edges() { 0 } else { at };
                    data.add_edge(&as_e(&edge.reversed()), place);
                }
            }
            continue;
        }

        // The curve in space and the one on the surface.
        let is_on = |p: Ref<sg::Pcurve>| on.filter(|(surface, _)| model[p].basis_surface == Some(*surface)).is_some();
        let mut curve3d: Handle<sg::Curve> = Some(parent);
        let mut on_surface: Handle<sg::Pcurve> = model.cast(parent);
        if let Some(p) = on_surface {
            curve3d = None;
            if !is_on(p) {
                on_surface = None;
            }
        } else if let Some(sc) = model.get::<sg::SurfaceCurve>(parent) {
            curve3d = sc.curve3d;
            for p in sc.associated_geometry.iter().filter_map(|&g| model.cast::<sg::Pcurve>(g)).filter(|&p| is_on(p)) {
                on_surface = Some(p);
                if s.same_sense {
                    break;
                }
            }
        }

        let mut edge: Option<Edge> = None;
        let mut goes_far = |first: f64, last: f64, tp: &mut TransientProcess| {
            if precision::is_negative_infinite(first) || precision::is_positive_infinite(last) {
                *is_infinite = true;
                tp.add_warning(curve, "Segment with infinite parameters");
            }
        };
        if let Some(c) = curve3d {
            let made = make_curve(model, c, factors).and_then(|c| {
                let Some(c) = c else { return Ok(None) };
                let (first, last) = (c.first_parameter(), c.last_parameter());
                let made = MakeEdge::curve_params(&Arc::new(c), first, last)?;
                Ok(if made.is_done() { Some((made.edge()?.clone(), first, last)) } else { None })
            });
            if let Some((made, first, last)) = caught(made)? {
                goes_far(first, last, tp);
                edge = Some(made);
            }
        }
        if let (Some(p), Some((_, surface))) = (on_surface, on) {
            if let Some(c) = make_pcurve(model, p, surface, factors)? {
                let (first, last) = (c.first_parameter(), c.last_parameter());
                if let Some(edge) = &edge {
                    let (b, l) = (Builder, Location::default());
                    b.update_edge_pcurve(edge, Some(c), Some(surface.clone()), &l, 0.)?;
                    b.range_on_surface(edge, Some(surface), &l, first, last)?;
                    b.same_range(edge, false)?;
                    b.same_parameter(edge, false)?;
                } else {
                    let made = MakeEdge::pcurve_params(&c, surface, first, last).map_err(Into::into);
                    let made = caught(made.and_then(|m| Ok(if m.is_done() { Some(m.edge()?.clone()) } else { None })))?;
                    if made.is_some() {
                        goes_far(first, last, tp);
                    }
                    edge = made;
                }
            }
        }
        let Some(edge) = edge else {
            tp.add_fail(curve3d.unwrap_or(parent), "Curve can not be translated");
            continue;
        };
        data.add_edge(&if s.same_sense { edge } else { edge.reversed() }, 0);
    }
    if data.nb_edges() <= 0 {
        tp.add_fail(curve, "Translation gives no result");
        return Ok(None);
    }

    let mut fix = ShapeFixWire::new();
    fix.load_wire_data(data);
    fix.set_precision(preci);
    fix.modes.closed_wire = is_closed;
    fix.fix_reorder(false)?;
    if decode_status(fix.statuses.reorder, Status::Done) {
        tp.add_warning(curve, "Segments were disordered; fixed");
    }
    fix.fix_connected(preci)?;
    if decode_status(fix.statuses.connected, Status::Fail) {
        tp.add_warning(curve, "Segments are not connected");
    }
    Ok(Some(fix.wire_data().wire()))
}
