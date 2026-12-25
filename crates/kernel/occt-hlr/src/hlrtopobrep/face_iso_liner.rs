// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRTopoBRep_FaceIsoLiner`: the iso lines of a face as edges.

use super::{is_at, Data};
use crate::{Error, Result};
use occt_bnd::brep_bnd_lib::uv_bounds;
use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::Geom2dAdaptorCurve;
use occt_gp::{precision, Ax2d, Dir2d, Pnt, Pnt2d};
use occt_inttools::hatch::{ErrorStatus, Hatcher, Intersector, PointOnHatching};
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::{top_exp, Builder, Edge, Explorer, Face, Vertex};
use std::sync::Arc;

const INTERSECTOR_CONFUSION: f64 = 1.0e-10;
const INTERSECTOR_TANGENCY: f64 = 1.0e-10;
const HATCHER_CONFUSION_2D: f64 = 1.0e-8;
const HATCHER_CONFUSION_3D: f64 = 1.0e-8;
const INFINITE: f64 = 100.0;

/// The bounds of a parameter, cut where they are infinite.
fn finite(min: f64, max: f64) -> (f64, f64) {
    match (precision::is_negative_infinite(min), precision::is_positive_infinite(max)) {
        (true, true) => (-INFINITE, INFINITE),
        (true, false) => (max - INFINITE, max),
        (false, true) => (min, min + INFINITE),
        (false, false) => (min, max),
    }
}

/// The borders of the face for the hatcher, and which of them are outlines inside it.
struct Borders {
    edges: Vec<Edge>,
    outline: Vec<bool>,
}

/// Perform(FI, F, DS, nbIsos)
pub fn perform(f: &Face, ds: &mut Data, nb_isos: i32) -> Result<()> {
    let tf = Face::from_shape_unchecked(f.as_shape().oriented(Orientation::Forward));
    let (u_min, u_max, v_min, v_max) = uv_bounds(&tf)?;
    let ((u_min, u_max), (v_min, v_max)) = (finite(u_min, u_max), finite(v_min, v_max));
    let delta_u = (u_max - u_min).abs();
    let delta_v = (v_max - v_min).abs();
    let confusion = delta_u.min(delta_v) * HATCHER_CONFUSION_3D;

    let intersector = Intersector::new(INTERSECTOR_CONFUSION, INTERSECTOR_TANGENCY);
    let mut hatcher = Hatcher::new(intersector, HATCHER_CONFUSION_2D, confusion, true, false);
    let mut borders = Borders { edges: Vec::new(), outline: Vec::new() };
    let mut add = |e: Edge, orientation: Orientation, outline: bool| -> Result<()> {
        let (pc, u1, u2, _) = brep_tool::curve_on_surface(&e, &tf);
        let pc = pc.ok_or(Error::NoSuchObject("HLRTopoBRep_FaceIsoLiner::Perform: a pcurve"))?;
        let whole = (pc.first_parameter() - u1).abs() <= precision::p_confusion()
            && (pc.last_parameter() - u2).abs() <= precision::p_confusion();
        let pc = if whole { pc } else { Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(pc, u1, u2, true, true)?)) };
        hatcher.add_element(Geom2dAdaptorCurve::new(&pc)?, orientation);
        borders.edges.push(e);
        borders.outline.push(outline);
        Ok(())
    };
    for e in Explorer::find(tf.as_shape(), ShapeEnum::Edge).map(Edge::from_shape_unchecked) {
        let (orientation, outline) = (e.orientation(), ds.is_out_l_face_edge(&tf, &e));
        add(e, orientation, outline)?;
    }
    for e in ds.face_int_l(&tf) {
        add(e.clone(), Orientation::Internal, true)?;
    }

    let surface = BRepAdaptorSurface::new(&tf, true)?;
    let tolerance = brep_tool::tolerance_face(&tf);
    // First the lines of constant U, then those of constant V.
    for (delta, min, along_v) in [(delta_u, u_min, true), (delta_v, v_min, false)] {
        let step = delta / nb_isos as f64;
        if step <= confusion || step.is_nan() {
            continue;
        }
        let mut prm = min + step / 2.0;
        // The ends of a piece without a point there are those of the piece before.
        let (mut v1, mut v2) = (Vertex::default(), Vertex::default());
        for _ in 0..nb_isos {
            let (ori, dir) = if along_v { (Pnt2d::new(prm, 0.0), Dir2d::DY) } else { (Pnt2d::new(0.0, prm), Dir2d::DX) };
            let iso = Arc::new(Curve2d::Line(Line2d::new(Ax2d::new(ori, dir))));
            let ind_h = hatcher.add_hatching(Geom2dAdaptorCurve::new(&iso)?);
            hatcher.trim(ind_h)?;
            if hatcher.trim_done(ind_h) && hatcher.status(ind_h) != Some(ErrorStatus::TrimFailure) {
                hatcher.compute_domains(ind_h)?;
            }
            if hatcher.is_done(ind_h) {
                for dom in hatcher.domains(ind_h) {
                    let (first, second) = (dom.first_point.as_ref(), dom.second_point.as_ref());
                    let u1 = first.map_or(v_min - INFINITE, |p| p.parameter());
                    let u2 = second.map_or(v_max + INFINITE, |p| p.parameter());
                    for (p, u, v) in [(first, u1, &mut v1), (second, u2, &mut v2)] {
                        let uv = iso.d0(u)?;
                        let at = surface.d0(uv.x(), uv.y())?;
                        if let Some(p) = p {
                            vertices(p, &at, tolerance, &borders, ds, v)?;
                        }
                    }
                    if !v1.is_null() && !v2.is_null() {
                        v1.set_orientation(Orientation::Forward);
                        v2.set_orientation(Orientation::Reversed);
                        let e = Builder.make_edge_empty();
                        Builder.update_edge_pcurve_face(&e, Some(iso.clone()), f, tolerance)?;
                        for (v, u) in [(&v1, u1), (&v2, u2)] {
                            Builder.add(&e, v)?;
                            Builder.update_vertex_on_edge(v, u, &e, tolerance)?;
                        }
                        ds.face_data(f).iso_l.push(e);
                    }
                }
                // After a line that cannot be cut to the face the next one is tried at the same parameter.
                prm += step;
            }
            hatcher.remove_hatching(ind_h);
        }
    }
    Ok(())
}

/// The vertices of the borders that meet the iso line at a point of it; the last stays in `v`.
fn vertices(p: &PointOnHatching, at: &Pnt, tol: f64, borders: &Borders, ds: &mut Data, v: &mut Vertex) -> Result<()> {
    for on in p.points() {
        let i = on.index() as usize - 1;
        *v = make_vertex(&borders.edges[i], at, on.parameter(), tol, ds)?;
        if borders.outline[i] {
            ds.add_out_v(v);
        }
    }
    Ok(())
}

/// MakeVertex(E, P, Par, Tol, DS)
fn make_vertex(e: &Edge, p: &Pnt, par: f64, tol: f64, ds: &mut Data) -> Result<Vertex> {
    let (vf, vl) = top_exp::vertices(e, false);
    for v in [vf, vl] {
        if is_at(p, &v)? {
            return Ok(v);
        }
    }
    ds.vertex_on_edge(e, p, par, tol, Orientation::Internal)
}
