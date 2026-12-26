// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_funk.cxx`.

use occt_bnd::brep_bnd_lib::uv_bounds;
use occt_extrema2::ext_ps::ProjectPointOnSurf;
use occt_extrema2::gen_ext_ps::ExtAlgo;
use occt_geom::{GeomCurve, GeomSurface};
use occt_gp::{precision, Dir, Pnt, Pnt2d, Vec3};
use occt_projapprox::{geom_proj_lib, Error as ProjError};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{top_exp, Builder, Edge, Explorer, Face, Orientation, ShapeEnum, State};

use crate::error::{Error, Result};
use crate::tool::{fun_tool_nggeom_f, fun_tool_proj_pon_bounded_f, fun_tool_value_on_face, ShapeClassifier};

/// `FUN_staPinF3d`, TopOpeBRepDS_funk.cxx line 44: the state of a point relative to the matter behind a face.
pub(crate) fn fun_sta_pin_f3d(p: &Pnt, f: &Face) -> Result<State> {
    let mut uv = Pnt2d::default();
    let mut d = 1.0e2;
    if !fun_tool_proj_pon_bounded_f(p, f, &mut uv, &mut d)? {
        return Ok(State::Unknown);
    }
    if d < brep_tool::tolerance_face(f) {
        return Ok(State::In);
    }
    let mut p_f = Pnt::default();
    fun_tool_value_on_face(&uv, f, &mut p_f)?;
    let mut nt_f = Dir::from_vec(fun_tool_nggeom_f(&uv, f)?)?;
    if f.orientation() == Orientation::Reversed {
        nt_f.reverse();
    }
    let pp_f = Dir::from_vec(Vec3::from_points(p, &p_f))?;
    Ok(if nt_f.dot(&pp_f) > 0.0 { State::In } else { State::Out })
}

/// `BRepTools::UVBounds(F, E, UMin, UMax, VMin, VMax)`: the box of the curve of one edge on a face, 0 without a curve.
fn uv_bounds_of_edge(f: &Face, e: &Edge) -> Result<(f64, f64, f64, f64)> {
    if brep_tool::curve_on_surface(e, f).0.is_none() {
        return Ok((0.0, 0.0, 0.0, 0.0));
    }
    // `uv_bounds` takes the edges of a face, which it turns FORWARD: this one has only that edge, as seen from F.
    // The edge stays as free as it was.
    let free = e.free();
    let bb = Builder;
    let w = bb.make_wire();
    bb.add(&w, &if f.orientation() == Orientation::Reversed { e.as_shape().reversed() } else { e.as_shape().clone() })?;
    let only = f.empty_copied().oriented(Orientation::Forward);
    bb.add(&only, &w)?;
    e.set_free(free);
    Ok(uv_bounds(&only)?)
}

/// `FUN_UNKFstasta`, TopOpeBRepDS_funk.cxx line 74: the states of the face `ff` before and after the edge `ee` relative
/// to `fs`, or to the solid of the classifier, from a point of `ff` on each side of the edge.
pub fn fun_unk_fstasta(
    ff: &Face,
    fs: &Face,
    ee: &Edge,
    e_eof_ff: bool,
    stateb: &mut State,
    statea: &mut State,
    p_classif: Option<&mut ShapeClassifier>,
) -> Result<()> {
    let bb = Builder;

    *stateb = State::Unknown;
    *statea = State::Unknown;
    let (cee, mut f_e, mut l_e) = brep_tool::curve_transformed(ee)?;
    let Some(cee) = cee else {
        return Ok(());
    };
    let sff = brep_tool::surface_transformed(ff)?.ok_or(Error::NullObject("FUN_UNKFstasta"))?;

    let tt_e = 0.41237118973;
    let par_e = (1.0 - tt_e) * f_e + tt_e * l_e;
    let ce = cee.d1(par_e)?;
    let (pe, ve) = (ce.p, ce.d1);

    let pon_s = ProjectPointOnSurf::new(&pe, &sff, ExtAlgo::Grad)?;
    if !pon_s.extrema().is_done() || pon_s.nb_points() == 0 {
        return Ok(());
    }

    let (u, v) = pon_s.parameters(1)?;
    let sd = sff.d1(u, v)?;
    let n = sd.d1u.crossed(&sd.d1v);

    // the bounds of FF
    let (fu_min, fu_max, fv_min, fv_max) = uv_bounds(ff)?;

    // the bounds of EE in FF
    let mut no_direction = false;
    let (eu_min, eu_max, ev_min, ev_max);
    if e_eof_ff {
        (eu_min, eu_max, ev_min, ev_max) = uv_bounds_of_edge(ff, ee)?;
    } else {
        // EE is not an edge of FF => EE is an edge of FS
        let mut cee_ffx = None;
        let mut an_exp = Explorer::find(ff, ShapeEnum::Edge);
        while an_exp.more() {
            occt_parallel::tick();
            if ee.is_same(an_exp.current()) {
                (cee_ffx, f_e, l_e, _) = brep_tool::curve_on_surface(ee, ff);
            }
            an_exp.next();
        }
        if cee_ffx.is_none() {
            cee_ffx = match geom_proj_lib::curve2d_fl(&cee, f_e, l_e, &sff) {
                // A line that stands on a plane has no direction there. The C++ goes on with one that is not a number,
                // and finds that the edge runs neither along U nor along V.
                Err(ProjError::Extrema(occt_extrema::Error::Gp(occt_gp::Error::Construction(_)))) => {
                    no_direction = true;
                    None
                }
                r => r?,
            };
        }
        if cee_ffx.is_none() && !no_direction {
            return Ok(());
        }

        let eex = bb.make_edge(Some(cee.clone()), brep_tool::tolerance_edge(ee));
        let (vf, vr) = top_exp::vertices(ee, false);
        if vf.is_null() || vr.is_null() {
            return Err(Error::NullObject("FUN_UNKFstasta: an edge without vertices"));
        }
        bb.add(&eex, &vf)?;
        bb.update_vertex_on_edge(&vf, f_e, &eex, brep_tool::tolerance_vertex(&vf))?;
        bb.add(&eex, &vr)?;
        bb.update_vertex_on_edge(&vr, l_e, &eex, brep_tool::tolerance_vertex(&vr))?;

        let ffx = bb.make_face(Some(sff.clone()), brep_tool::tolerance_face(ff));
        bb.update_edge_pcurve_face(&eex, cee_ffx, &ffx, brep_tool::tolerance_face(ff))?;
        (eu_min, eu_max, ev_min, ev_max) = uv_bounds_of_edge(&ffx, &eex)?;
    }

    let eiso_u = !no_direction && (ev_max - ev_min).abs() < precision::confusion();
    let eiso_v = !no_direction && (eu_max - eu_min).abs() < precision::confusion();
    let ttu = 1.0e-2;
    let paru = (ttu * (fu_max - fu_min)).abs();
    let ttv = 1.0e-2;
    let parv = (ttv * (fv_max - fv_min)).abs();

    let (du, dv) = match (eiso_v, eiso_u) {
        (true, _) => (Some(paru), None),
        (false, true) => (None, Some(parv)),
        (false, false) => (Some(paru), Some(parv)),
    };
    let mut pb = sff.d0(du.map_or(u, |d| u + d), dv.map_or(v, |d| v + d))?;
    let mut pa = sff.d0(du.map_or(u, |d| u - d), dv.map_or(v, |d| v - d))?;

    let v_ecro_n = ve.crossed(&n);
    let dot = if eiso_v { v_ecro_n.dot(&sd.d1u) } else { v_ecro_n.dot(&sd.d1v) };
    if dot < 0.0 {
        std::mem::swap(&mut pa, &mut pb);
    }

    if let Some(c) = p_classif {
        c.state_p3d_reference(&pb)?;
        *stateb = c.state();
        c.state_p3d_reference(&pa)?;
        *statea = c.state();
    } else {
        *stateb = fun_sta_pin_f3d(&pb, fs)?;
        *statea = fun_sta_pin_f3d(&pa, fs)?;
    }
    Ok(())
}
