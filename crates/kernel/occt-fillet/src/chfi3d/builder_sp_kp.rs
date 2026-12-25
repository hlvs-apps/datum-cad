// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_SpKP.cxx`: surfaces known in advance, cut at the bounds of the faces.

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::Arc;

use occt_blend::chfids::{AnySpine, ChFiDSCommonPoint, ChFiDSFaceInterference, HSpine, HSurfData, State as ChFiDSState};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, SurfaceAdaptor};
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HSurface, Plane, Surface};
use occt_gp::{elclib, precision, Pln, Pnt};
use occt_inttools::hatch::{Domain, Hatcher, Intersector, PointOnElement, PointOnHatching};
use occt_topo::{top_exp, Edge, Face, Orientation, State, Vertex};
use occt_topopebrep::ds::{self, DataStructure};

use super::builder_0::{cherche_element, edge_state, inter_plane_edge, kparticular};
use super::{unchecked, Builder};
use crate::brep_blend::{HArc, HDomain};
use crate::error::{Error, Result};

/// The arcs of a face by the index that they have in the hatcher.
type Arcs = BTreeMap<i32, HArc>;

/// A handle that the C++ uses without a look whether it is null.
fn there<T>(h: Option<T>, what: &'static str) -> Result<T> {
    h.ok_or(Error::NoSuchObject(what))
}

/// `CompTra`, ChFi3d_Builder_SpKP.cxx line 70: the transition from the start.
fn comp_tra(o1: Orientation, o2: Orientation, isfirst: bool) -> Orientation {
    let o = o1.compose(o2);
    if isfirst {
        o.reverse()
    } else {
        o
    }
}

/// `CompCommonPoint`, ChFi3d_Builder_SpKP.cxx line 89: fills the point when it is a vertex.
fn comp_common_point(fil_point: &mut ChFiDSCommonPoint, arc: &Edge, pe: &PointOnElement, or: Orientation) {
    let v = if pe.position() == Orientation::Forward {
        top_exp::first_vertex(arc, false)
    } else {
        top_exp::last_vertex(arc, false)
    };
    fil_point.set_vertex(v);
    fil_point.set_arc(precision::p_intersection(), arc.clone(), pe.parameter(), arc.orientation().compose(or));
}

/// `Copy()`: another object. A surface or curve that two pieces shared would be taken for the same one, and the edge
/// between two faces on one surface for its seam.
fn copy<T: Clone>(h: Option<&Arc<T>>) -> Option<Arc<T>> {
    h.map(|h| Arc::new(T::clone(h)))
}

/// `CpInterf`, ChFi3d_Builder_SpKP.cxx line 116: the same interference with a curve of its own.
fn cp_interf(dstr: &DataStructure, fi: &ChFiDSFaceInterference) -> ChFiDSFaceInterference {
    let mut new_f = fi.clone();
    let toc = dstr.curve(fi.line_index());
    let mut new_c = ds::Curve::new(copy(toc.curve()), toc.tolerance(), false);
    new_f.set_line_index(dstr.add_curve(&mut new_c));
    *new_f.change_pcurve_on_face() = copy(fi.p_curve_on_face());
    *new_f.change_pcurve_on_surf() = copy(fi.p_curve_on_surf());
    new_f
}

/// `CpSD`, ChFi3d_Builder_SpKP.cxx line 144: a new `SurfData` between the same faces, with a surface and curves of its
/// own and without vertices.
pub(super) fn cp_sd(dstr: &DataStructure, data: &HSurfData) -> HSurfData {
    let data = data.get();
    let tos = dstr.surface(data.surf());
    let surf = dstr.add_surface(&ds::Surface::new(copy(tos.surface()), tos.tolerance()));
    let new_data = HSurfData::default();
    new_data.change(|d| {
        d.change_surf(surf);
        d.change_index_of_s1(data.index_of_s1());
        d.change_index_of_s2(data.index_of_s2());
        *d.change_orientation() = data.orientation();
        *d.change_interference_on_s1() = cp_interf(dstr, data.interference_on_s1());
        *d.change_interference_on_s2() = cp_interf(dstr, data.interference_on_s2());
    });
    new_data
}

/// The parameter of the first or second point of a domain. An end without a point has that of a point without one, which
/// is what the release build of the C++ reads.
fn parameter_of(p: Option<&PointOnHatching>) -> f64 {
    p.map_or(f64::MAX, PointOnHatching::parameter)
}

/// `AdjustParam`, ChFi3d_Builder_SpKP.cxx line 162: the bounds of a domain in the period that starts at `wref`, and
/// whether it goes over that start.
pub(super) fn adjust_param(dom: &Domain, wref: f64, period: f64, pitol: f64) -> (f64, f64, bool) {
    let mut f = dom.first_point.as_ref().map_or(0.0, |p| p.parameter());
    let mut l = dom.second_point.as_ref().map_or(period, |p| p.parameter());
    if period == 0.0 {
        return (f, l, false);
    }
    f = elclib::in_period(f, wref - pitol, wref + period - pitol);
    l = elclib::in_period(l, wref + pitol, wref + period + pitol);
    if l < f {
        return (f - period, l, true);
    }
    (f, l, false)
}

/// `ComputeAbscissa`, ChFi3d_Builder_SpKP.cxx line 202.
fn compute_abscissa(c: &BRepAdaptorCurve, u: f64) -> Result<f64> {
    Ok(match c.get_type() {
        CurveType::Line => u,
        CurveType::Circle => c.circle()?.radius() * u,
        _ => 0.0,
    })
}

/// The next edge of the spine in a direction, `None` behind the end of an open one.
fn next_edge(spine: &AnySpine, ii: i32, sens: i32) -> Option<i32> {
    let nb = spine.nb_edges();
    let ii = ii + sens;
    if spine.is_periodic() {
        Some(if ii <= 0 {
            ii + nb
        } else if ii > nb {
            ii - nb
        } else {
            ii
        })
    } else {
        (1..=nb).contains(&ii).then_some(ii)
    }
}

/// `ParamOnSpine`, ChFi3d_Builder_SpKP.cxx line 217: the parameter on the spine of a parameter on a tangency line.
/// `pok` says whether it is good.
pub(super) fn param_on_spine(
    dstr: &DataStructure,
    ptg: f64,
    cd: &HSurfData,
    spine: &HSpine,
    iedge: i32,
    intf: bool,
    intl: bool,
    tol: f64,
    pok: &mut bool,
) -> Result<f64> {
    let spine = spine.get();
    let f = spine.first_parameter_of(iedge)?;
    let l = spine.last_parameter_of(iedge)?;
    let mut nl = compute_abscissa(&*spine.current_elementary_spine(iedge)?, ptg)? + f;
    if (nl >= f - tol || intf) && (nl <= l + tol || intl) {
        *pok = true;
        return Ok(nl);
    }
    // The plane that holds the section of the surface at this parameter.
    let cd = cd.get();
    let curve_of = |i: i32| dstr.curve(i).curve().cloned();
    let on_s1 = cd.interference_on_s1().line_index();
    let c3d = if on_s1 != 0 { curve_of(on_s1) } else { None };
    let c3d = there(
        c3d.or_else(|| curve_of(cd.interference_on_s2().line_index())),
        "ParamOnSpine: no curve",
    )?;
    let at = c3d.d1(ptg)?;
    let nlp = Pln::from_pnt_dir(at.p, unchecked::dir(&at.d1));
    let pln: HSurface = Surface::Plane(Plane::from_pln(&nlp)).into();
    let plan: SurfaceAdaptor = GeomAdaptorSurface::new(&pln)?.into();

    // The crossing of the plane and the spine.
    let sens = if nl <= f { -1 } else { 1 };
    let Some(mut ii) = next_edge(&spine, iedge, sens) else {
        *pok = true;
        return Ok(nl);
    };
    loop {
        occt_parallel::tick();
        let edge = spine.edges(ii)?;
        let o = edge.orientation();
        let first = (o == Orientation::Forward && sens == 1) || (o == Orientation::Reversed && sens == -1);
        let ce = BRepAdaptorCurve::new(edge)?;
        let tolc = ce.resolution(tol)?;
        let found = inter_plane_edge(&plan, &ce.into(), &mut nl, first, tolc)?;
        if found {
            nl = spine.absc_u_on(nl, ii)?;
        }
        let next = next_edge(&spine, ii, sens);
        *pok = found;
        match next {
            Some(n) if !found && !(spine.is_periodic() && n == iedge) => ii = n,
            _ => return Ok(nl),
        }
    }
}

/// `YaUnVoisin`, ChFi3d_Builder_SpKP.cxx line 336: the edge of the spine beside another one.
pub(super) fn ya_un_voisin(spine: &AnySpine, iedge: i32, isfirst: bool) -> Option<i32> {
    if spine.nb_edges() == 1 {
        return None;
    }
    next_edge(spine, iedge, if isfirst { -1 } else { 1 })
}

/// Ends the `SurfData` at a parameter on both sides, with points that lie on nothing else.
fn end_at(surf: &HSurface, sd: &HSurfData, par: f64, isfirst: bool) -> Result<()> {
    for i in 1..=2 {
        let pc = there(sd.get().interference(i).p_curve_on_surf().cloned(), "ChFi3d_Builder: no pcurve")?;
        let uv = pc.value(par)?;
        let p = surf.d0(uv.x(), uv.y())?;
        sd.change(|d| {
            d.change_interference(i).set_parameter(par, isfirst);
            let v = d.change_vertex(isfirst, i);
            v.reset();
            v.set_point(p);
        });
    }
    Ok(())
}

fn set_spine_param(sd: &HSurfData, par: f64, isfirst: bool) {
    sd.change(|d| if isfirst { d.set_first_spine_param(par) } else { d.set_last_spine_param(par) });
}

/// `ResetProl`, ChFi3d_Builder_SpKP.cxx line 510: ends the `SurfData` at the end of the edge.
pub(super) fn reset_prol(dstr: &DataStructure, cd: &HSurfData, spine: &HSpine, iedge: i32, isfirst: bool) -> Result<f64> {
    let spine = spine.get();
    let bc = spine.current_elementary_spine(iedge)?;
    let par = if isfirst { 0.0 } else { bc.last_parameter() - bc.first_parameter() };
    let surf = surface_of(dstr, cd)?;
    end_at(&surf, cd, par, isfirst)?;
    let sppar = if isfirst { spine.first_parameter_of(iedge)? } else { spine.last_parameter_of(iedge)? };
    set_spine_param(cd, sppar, isfirst);
    Ok(sppar)
}

fn surface_of(dstr: &DataStructure, cd: &HSurfData) -> Result<HSurface> {
    there(dstr.surface(cd.get().surf()).surface().cloned(), "ChFi3d_Builder: no surface")
}

/// `Tri`, ChFi3d_Builder_SpKP.cxx line 548: the indices of the domains of a hatching, sorted by their first parameters.
/// The domain that goes over the start of a closed line is made whole. `None` when the hatching is wrong.
pub(super) fn tri(h: &mut Hatcher, i_h: i32, wref: f64, period: f64, pitol: f64) -> Result<Option<Vec<i32>>> {
    // Without a line there is one domain in the C++, and it fails when it is asked for.
    let nbdom = if i_h == 0 { 1 } else { h.domains(i_h).len() as i32 };
    let mut ind: Vec<i32> = (1..=nbdom).collect();
    let mut invert = true;
    while invert {
        occt_parallel::tick();
        invert = false;
        for i in 1..ind.len() {
            let (f1, ..) = adjust_param(h.domain(i_h, ind[i - 1])?, wref, period, pitol);
            let (f2, ..) = adjust_param(h.domain(i_h, ind[i])?, wref, period, pitol);
            if f2 < f1 {
                ind.swap(i - 1, i);
                invert = true;
            }
        }
    }

    let (mut sans_first, mut sans_last) = (None, None);
    if ind.len() != 1 {
        for (k, &i) in ind.iter().enumerate() {
            let dom = h.domain(i_h, i)?;
            if dom.first_point.is_none() {
                sans_first = Some(i);
            }
            if dom.second_point.is_none() {
                sans_last = Some((k, i));
            }
        }
    }
    if let Some(sans_first) = sans_first {
        let Some((k, sans_last)) = sans_last else { return Ok(None) };
        let start = h.hatching_curve(i_h)?.first_parameter();
        let last = h.change_domain(i_h, sans_last)?;
        let mut ph = last.first_point.clone().unwrap_or_default();
        ph.set_parameter(start - period + ph.parameter());
        if last.first_point.is_some() {
            last.first_point = Some(ph.clone());
        }
        h.change_domain(i_h, sans_first)?.first_point = Some(ph);
        ind.remove(k);
    }
    Ok(Some(ind))
}

/// `FillSD`, ChFi3d_Builder_SpKP.cxx line 627: ends the `SurfData` at a point of a domain on the side `ons`, and on the
/// other side too when it is not on an edge there.
fn fill_sd(
    dstr: &DataStructure,
    cd: &HSurfData,
    m: &Arcs,
    dom: &Domain,
    pon_h: f64,
    is_first: bool,
    ons: i32,
    pitol: f64,
    bout: &Vertex,
) -> Result<()> {
    let opp = 3 - ons;
    let surf = surface_of(dstr, cd)?;
    let point_at = |side: i32| -> Result<Pnt> {
        let pc = there(cd.get().interference(side).p_curve_on_surf().cloned(), "FillSD: no pcurve")?;
        let uv = pc.value(pon_h)?;
        Ok(surf.d0(uv.x(), uv.y())?)
    };
    let end_side = |side: i32| -> Result<()> {
        let p = point_at(side)?;
        cd.change(|d| {
            d.change_interference(side).set_parameter(pon_h, is_first);
            d.change_vertex(is_first, side).set_point(p);
        });
        Ok(())
    };

    let ph = if is_first { dom.first_point.as_ref() } else { dom.second_point.as_ref() };
    if let Some(ph) = ph {
        let edge_of = |pe: &PointOnElement| -> Result<Option<Edge>> {
            Ok(there(m.get(&pe.index()), "FillSD: no arc")?.edge().cloned())
        };
        let points = ph.points();
        let mut pe = there(points.first(), "FillSD: no point")?;
        if let Some(second) = points.get(1) {
            // The first element is taken when its edge ends at the vertex of the spine, or else the second one. The loop
            // of the C++ over the others never comes to them.
            let at_bout = |e: Edge| {
                let (v1, v2) = top_exp::vertices(&e, false);
                v1.is_same(bout) || v2.is_same(bout)
            };
            if !edge_of(pe)?.is_some_and(at_bout) {
                pe = second;
            }
        }
        let Some(e) = edge_of(pe)? else { return Ok(()) };
        let transition = cd.get().interference(ons).transition();
        cd.change(|d| {
            let pons = d.change_vertex(is_first, ons);
            if pe.position() != Orientation::Internal {
                let o = if is_first { transition.reverse() } else { transition };
                comp_common_point(pons, &e, pe, o);
            } else {
                let tra = comp_tra(transition, e.orientation(), is_first);
                pons.set_arc(pitol, e.clone(), pe.parameter(), tra);
            }
        });
    }
    end_side(ons)?;
    if !cd.get().vertex(is_first, opp).is_on_arc() {
        end_side(opp)?;
    }
    Ok(())
}

/// A tangency line cut by the bounds of its face.
struct Hatched {
    h: Hatcher,
    ih: i32,
    line: Option<Geom2dAdaptorCurve>,
    arcs: Arcs,
}

impl Hatched {
    /// `None` when the line does not lie in the face. Without a pcurve nothing is cut.
    fn new(pc: Option<&HCurve2d>, i: &HDomain, pitol: f64, tol2d: f64, tolapp3d: f64) -> Result<Option<Hatched>> {
        let mut h = Hatcher::new(Intersector::new(pitol, pitol), tol2d, tolapp3d, false, false);
        let mut arcs = Arcs::new();
        let Some(pc) = pc else { return Ok(Some(Hatched { h, ih: 0, line: None, arcs })) };
        let line = Geom2dAdaptorCurve::new(pc)?;
        for arc in i.arcs() {
            let or = arc.edge().map_or(Orientation::Forward, |e| e.orientation());
            arcs.insert(h.add_element(arc.geom().clone(), or), arc.clone());
        }
        let ih = h.trim_curve(line.clone())?;
        h.compute_domains(ih)?;
        if !h.is_done(ih) || h.domains(ih).is_empty() {
            return Ok(None);
        }
        Ok(Some(Hatched { h, ih, line: Some(line), arcs }))
    }

    /// There is no line, or it lies in the face as a whole.
    fn is_whole(&self) -> bool {
        match (&self.line, self.h.domains(self.ih)) {
            (None, _) => true,
            (_, [only]) => only.first_point.is_none(),
            _ => false,
        }
    }

    /// The period of the line, 0 when it has none.
    fn period(&self) -> Result<f64> {
        Ok(match &self.line {
            Some(l) if l.is_periodic()? => l.period()?,
            _ => 0.0,
        })
    }

    fn domain(&self, i: i32) -> Result<&Domain> {
        Ok(self.h.domain(self.ih, i)?)
    }

    fn tri(&mut self, wref: f64, period: f64, pitol: f64) -> Result<Option<Vec<i32>>> {
        tri(&mut self.h, self.ih, wref, period, pitol)
    }
}

impl Builder {
    /// `ChFi3d_Builder::Trunc`, ChFi3d_Builder_SpKP.cxx line 371: ends the `SurfData` at the end of its edge when the
    /// next edge of the spine goes another way.
    pub fn trunc(
        &mut self,
        sd: &HSurfData,
        spine: &HSpine,
        s1: &SurfaceAdaptor,
        s2: &SurfaceAdaptor,
        iedge: i32,
        isfirst: bool,
        cntl_fi_on_s: i32,
    ) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();
        // The points and tangents on the edge and on the spine.
        let wtg = sd.get().interference_on_s1().parameter(isfirst);
        let wsp = param_on_spine(dstr, wtg, sd, spine, iedge, false, false, self.tolesp, &mut false)?;
        let sp = spine.get();
        let bc = sp.current_elementary_spine(iedge)?;
        let bout1 = end_of(bc.edge(), isfirst);
        let (edf, edl) = (bc.first_parameter(), bc.last_parameter());
        let edglen = edl - edf;
        let forward = sp.edges(iedge)?.orientation() == Orientation::Forward;
        let on_edge = bc.d1(if forward { wtg + edf } else { -wtg + edl })?;
        let (ped, mut ded) = (on_edge.p, on_edge.d1);
        if !forward {
            ded.reverse();
        }
        let (psp, dsp) = sp.d1(wsp)?;
        let surf = surface_of(dstr, sd)?;
        let on_side = |i: i32| -> Result<Pnt> {
            let pc = there(sd.get().interference(i).p_curve_on_surf().cloned(), "ChFi3d_Builder::Trunc: no pcurve")?;
            let uv = pc.value(wtg)?;
            Ok(surf.d0(uv.x(), uv.y())?)
        };
        let (p1, p2) = (on_side(1)?, on_side(2)?);
        let ang = unchecked::angle(&dsp, &ded);
        let dis1 = psp.distance(&ped);
        let dis2 = p1.distance(&p2);
        let mut tron = ang > PI / 18.0 || dis1 >= 0.1 * dis2;
        let ivois = ya_un_voisin(&sp, iedge, isfirst);
        if let (false, Some(ivois), Some(f1), Some(f2)) = (tron, ivois, s1.brep_face(), s2.brep_face()) {
            let d = sd.get();
            let goes_on = |on_s: i32, f: &Face| -> Result<bool> {
                let cp = d.vertex(isfirst, on_s);
                Ok(cp.is_on_arc() && self.search_face(Some(spine), cp, f, &mut Face::default())?)
            };
            if !(goes_on(1, f1)? || goes_on(2, f2)?) {
                let (bs1, bs2) = (BRepAdaptorSurface::from_surface(s1), BRepAdaptorSurface::from_surface(s2));
                let bs1 = there(bs1, "ChFi3d_Builder::Trunc: no face")?;
                let bs2 = there(bs2, "ChFi3d_Builder::Trunc: no face")?;
                tron = kparticular(spine, ivois, &bs1, &bs2)?;
            }
        }
        // A vertex where only the spine and its two faces meet.
        if !tron && ivois.is_some() && self.my_ve_map.find_from_key(&bout1)?.len() < 5 {
            tron = true;
        }
        if !tron {
            return Ok(());
        }

        let mut par = if isfirst { 0.0 } else { edglen };
        let mut d_par = 0.0;
        if cntl_fi_on_s != 0 {
            // A tangency line may end before the place of the cut. Its length must not become negative.
            let fi_par = sd.get().interference(cntl_fi_on_s).parameter(!isfirst);
            let is_the_case = if isfirst { par > fi_par } else { par < fi_par };
            if is_the_case {
                d_par = par - fi_par;
                par = fi_par;
            }
        }
        end_at(&surf, sd, par, isfirst)?;
        let at = if isfirst { sp.first_parameter_of(iedge)? } else { sp.last_parameter_of(iedge)? };
        set_spine_param(sd, at - d_par, isfirst);
        Ok(())
    }

    /// `ChFi3d_Builder::SplitKPart`, ChFi3d_Builder_SpKP.cxx line 749: cuts the `SurfData` of an edge into those that lie
    /// between the bounds of the faces. `intf` and `intl` say whether it is at an end of the spine, and get whether the
    /// surface goes on there. `false` when the surface does not lie on the faces.
    pub fn split_kpart(
        &mut self,
        data: &HSurfData,
        set_data: &mut Vec<HSurfData>,
        spine: &HSpine,
        iedge: i32,
        s1: &SurfaceAdaptor,
        i1: &HDomain,
        s2: &SurfaceAdaptor,
        i2: &HDomain,
        intf: &mut bool,
        intl: &mut bool,
    ) -> Result<bool> {
        // The tangency lines are the hatchings of the two faces.
        let pitol = precision::p_intersection();
        let line_on = |i: i32| data.get().interference(i).p_curve_on_face().cloned();
        let (c1, c2) = (line_on(1), line_on(2));
        let Some(mut h1) = Hatched::new(c1.as_ref(), i1, pitol, self.tol2d, self.tolapp3d)? else { return Ok(false) };
        let Some(mut h2) = Hatched::new(c2.as_ref(), i2, pitol, self.tol2d, self.tolapp3d)? else { return Ok(false) };

        let sp = spine.get();
        let support = sp.current_elementary_spine(iedge)?.edge().clone();
        let bout = [end_of(&support, true), end_of(&support, false)];
        let faces = [s1, s2].map(|s| s.brep_face().cloned().unwrap_or_default());

        // The surface is cut.
        let hds = self.hds();
        let dstr = hds.ds();
        let mut cd = data.clone();
        let (is1, is2) = (dstr.add_shape(&faces[0]), dstr.add_shape(&faces[1]));
        cd.change(|d| {
            d.change_index_of_s1(is1);
            d.change_index_of_s2(is2);
        });

        let wref = 0.0;
        // The side whose parameters give those on the spine.
        let mut on_s = 1;
        // The side whose length is looked at when the ends are on one face.
        let mut cntl_fi_on_s = 0;
        // Whether the surface ends at an edge with no face behind it.
        let ends_there = |cp: &ChFiDSCommonPoint, on_s: i32| -> Result<bool> {
            Ok(!self.search_face(Some(spine), cp, &faces[on_s as usize - 1], &mut Face::default())?)
        };

        if c1.is_none() && c2.is_none() {
            return Ok(false);
        } else if h1.is_whole() || h2.is_whole() {
            // Only the line of the other face is cut.
            let (whole, cut, i_whole, side) = if h1.is_whole() { (&c1, &mut h2, i1, 2) } else { (&c2, &mut h1, i2, 1) };
            if whole.is_none() {
                // The point of the degenerated edge has to lie in the face.
                let p2d = cd.get().get_2d_point(false, 3 - side);
                if i_whole.classify(p2d, 1.0e-8, false)? == State::Out {
                    return Ok(false);
                }
            }
            let Some(ind) = cut.tri(wref, 0.0, pitol)? else { return Ok(false) };
            for &i in &ind {
                let dom = cut.domain(i)?;
                let (f, l) = (parameter_of(dom.first_point.as_ref()), parameter_of(dom.second_point.as_ref()));
                fill_sd(dstr, &cd, &cut.arcs, dom, f, true, side, pitol, &bout[0])?;
                fill_sd(dstr, &cd, &cut.arcs, dom, l, false, side, pitol, &bout[1])?;
                set_data.push(cd.clone());
                cd = cp_sd(dstr, &cd);
            }
            let at_end = |sd: Option<&HSurfData>, first: bool, status: ChFiDSState| -> Result<bool> {
                let sd = there(sd, "ChFi3d_Builder::SplitKPart: no surface")?.get();
                let cp = sd.vertex(first, side);
                Ok(cp.is_on_arc() && status == ChFiDSState::OnSame && ends_there(cp, side)?)
            };
            if *intf {
                *intf = at_end(set_data.first(), true, sp.first_status())?;
            }
            if *intl {
                *intl = at_end(set_data.last(), false, sp.last_status())?;
            }
        } else {
            // When a line is a circle on a plane, one goes along the straight line of the other face.
            let period1 = h1.period()?;
            let period2 = if period1 != 0.0 { 0.0 } else { h2.period()? };
            let (ind1, ind2);
            if period1 != 0.0 {
                let Some(i2) = h2.tri(wref, 0.0, pitol)? else { return Ok(false) };
                let Some(i1) = h1.tri(wref, period1, pitol)? else { return Ok(false) };
                (ind1, ind2) = (i1, i2);
            } else {
                let Some(i1) = h1.tri(wref, 0.0, pitol)? else { return Ok(false) };
                let Some(i2) = h2.tri(wref, period2, pitol)? else { return Ok(false) };
                (ind1, ind2) = (i1, i2);
            }

            // Each domain of the first line with each of the second. The indices are those of the surface at a place.
            let tol2d = self.tol2d;
            let mut ion: Vec<(usize, usize)> = Vec::new();
            for (i, &d1) in ind1.iter().enumerate() {
                let dom1 = h1.domain(d1)?;
                let (mut f1, mut l1, acheval1) = adjust_param(dom1, wref, period1, pitol);
                for _ in 0..if acheval1 { 2 } else { 1 } {
                    for j in 0..ind2.len() {
                        // The C++ takes the domain by its place in the hatching, not in the sorted list.
                        let dom2 = h2.domain(j as i32 + 1)?;
                        let (mut f2, mut l2, acheval2) = adjust_param(dom2, wref, period2, pitol);
                        for _ in 0..if acheval2 { 2 } else { 1 } {
                            if f2 <= l1 && f1 <= l2 {
                                if f1 >= f2 - tol2d {
                                    fill_sd(dstr, &cd, &h1.arcs, dom1, f1, true, 1, pitol, &bout[0])?;
                                }
                                if f2 >= f1 - tol2d {
                                    fill_sd(dstr, &cd, &h2.arcs, dom2, f2, true, 2, pitol, &bout[0])?;
                                }
                                if l1 >= l2 - tol2d {
                                    fill_sd(dstr, &cd, &h2.arcs, dom2, l2, false, 2, pitol, &bout[1])?;
                                }
                                if l2 >= l1 - tol2d {
                                    fill_sd(dstr, &cd, &h1.arcs, dom1, l1, false, 1, pitol, &bout[1])?;
                                }
                                set_data.push(cd.clone());
                                cd = cp_sd(dstr, &cd);
                                ion.push((i, j));
                            }
                            f2 += period2;
                            l2 += period2;
                        }
                    }
                    f1 += period1;
                    l1 += period1;
                }
            }

            // The extensions. They are not cut, or the corners would not find intersections: the spines are longer than
            // the edges at the ends, and the surfaces are kept as long.
            for first in [true, false] {
                let at_end = if first { &mut *intf } else { &mut *intl };
                if !*at_end {
                    continue;
                }
                // The surface that is nearest to the end.
                let f = sp.first_parameter_of(iedge)?;
                let l = sp.last_parameter_of(iedge)?;
                sp.set_current(iedge)?;
                let mut nearest = None;
                let mut dist = f64::MAX;
                for (k, sd) in set_data.iter().enumerate() {
                    let d = sd.get();
                    for side in [1, 2] {
                        let cp = d.vertex(first, side);
                        if !cp.is_on_arc() || !ends_there(cp, side)? {
                            continue;
                        }
                        let ptg = d.interference(side).parameter(first);
                        // The C++ holds a reference to the current curve of the spine, and the search for a face may
                        // have made that of another edge the current one.
                        let ed = sp.current_elementary_spine(sp.current_index_of_elementary_spine())?;
                        let dsp = compute_abscissa(&ed, ptg)?;
                        let dsp = if first { dsp } else { -dsp - f + l };
                        if dsp.abs() < dist {
                            nearest = Some(k);
                            dist = dsp.abs();
                        }
                        break;
                    }
                }
                if first {
                    let k = nearest.unwrap_or(0);
                    set_data.drain(..k);
                    ion.drain(..k);
                } else {
                    let k = nearest.map_or(0, |k| k + 1);
                    set_data.truncate(k);
                    ion.truncate(k);
                }
                let (sd, (n1, n2)) = match if first { (set_data.first(), ion.first()) } else { (set_data.last(), ion.last()) }
                {
                    (Some(sd), Some(n)) => (sd.clone(), *n),
                    _ => return Ok(false),
                };
                let vertex = |side: i32| sd.get().vertex(first, side).clone();
                let status = if first { sp.first_status() } else { sp.last_status() };
                let on_arc = [vertex(1).is_on_arc(), vertex(2).is_on_arc()];
                if on_arc == [true, true] {
                    *at_end = ends_there(&vertex(1), 1)? && ends_there(&vertex(2), 2)?;
                } else if on_arc[0] || on_arc[1] {
                    // One side ends at an edge: the other one is brought to its end too.
                    let side = if on_arc[0] { 1 } else { 2 };
                    let opp = 3 - side;
                    if ends_there(&vertex(side), side)? {
                        let sov = vertex(opp);
                        let (h, n) = if opp == 1 { (&h1, ind1.get(n1)) } else { (&h2, ind2.get(n2)) };
                        let dom = h.domain(*there(n, "ChFi3d_Builder::SplitKPart: no domain")?)?;
                        let p = parameter_of(if first { dom.first_point.as_ref() } else { dom.second_point.as_ref() });
                        fill_sd(dstr, &sd, &h.arcs, dom, p, first, opp, pitol, &bout[if first { 0 } else { 1 }])?;
                        let cp = vertex(opp);
                        if !cp.is_on_arc() || !ends_there(&cp, opp)? {
                            sd.change(|d| {
                                *d.change_vertex(first, opp) = sov;
                                if status != ChFiDSState::OnSame {
                                    let par = d.interference(side).parameter(first);
                                    d.change_interference(opp).set_parameter(par, first);
                                }
                            });
                            if status != ChFiDSState::OnSame {
                                *at_end = false;
                            }
                        }
                    } else {
                        *at_end = false;
                    }
                }
                // The parameters on the spine come from the side of the face where both edges of the corner lie.
                if *at_end && status == ChFiDSState::OnSame {
                    let v = &bout[if first { 0 } else { 1 }];
                    let mut three_e = [Edge::default(), Edge::default(), support.clone()];
                    let mut other_end = Vertex::default();
                    cherche_element(v, &support, &faces[0], &mut three_e[0], &mut other_end)?;
                    cherche_element(v, &support, &faces[1], &mut three_e[1], &mut other_end)?;
                    on_s = if edge_state(&three_e, &self.my_ef_map)? == ChFiDSState::OnSame { 1 } else { 2 };
                    cntl_fi_on_s = 3 - on_s;
                }
            }
        }

        // Surfaces that lie in front of the edge or behind it as a whole.
        let (f, l) = (sp.first_parameter_of(iedge)?, sp.last_parameter_of(iedge)?);
        let abscissa = |sd: &HSurfData, first: bool| -> Result<f64> {
            compute_abscissa(&*sp.current_elementary_spine(iedge)?, sd.get().interference(on_s).parameter(first))
        };
        if !*intf {
            retain(set_data, |sd| Ok(!(abscissa(sd, false)? < -self.tolesp)))?;
        }
        if !*intl {
            retain(set_data, |sd| Ok(!(abscissa(sd, true)? > l - f + self.tolesp)))?;
        }

        // The parameters on the spine.
        for sd in set_data.iter() {
            let d = sd.get();
            let (ftg, ltg) = (d.interference(on_s).parameter(true), d.interference(on_s).parameter(false));
            let (mut pokdeb, mut pokfin) = (false, false);
            let mut fsp = param_on_spine(dstr, ftg, sd, spine, iedge, *intf, *intl, self.tolesp, &mut pokdeb)?;
            if !pokdeb {
                fsp = reset_prol(dstr, sd, spine, iedge, true)?;
            }
            let mut lsp = param_on_spine(dstr, ltg, sd, spine, iedge, *intf, *intl, self.tolesp, &mut pokfin)?;
            if !pokfin {
                lsp = reset_prol(dstr, sd, spine, iedge, false)?;
            }
            if sp.is_periodic() && lsp < fsp {
                if iedge == sp.nb_edges() {
                    lsp += sp.period()?;
                } else if iedge == 1 {
                    fsp -= sp.period()?;
                }
            }
            set_spine_param(sd, fsp, true);
            set_spine_param(sd, lsp, false);
        }

        match set_data.first() {
            // The spine gets longer.
            Some(sd) if *intf => {
                let w = sd.get().first_spine_param();
                spine.change(|s| s.set_first_parameter(w));
            }
            // The surface is cut at the start.
            _ => {
                let k = set_data.iter().position(|sd| sd.get().last_spine_param() > f);
                if let Some(sd) = k.and_then(|k| set_data.get(k)).cloned() {
                    if !(sd.get().first_spine_param() > f) {
                        self.trunc(&sd, spine, s1, s2, iedge, true, cntl_fi_on_s)?;
                    }
                }
                set_data.drain(..k.unwrap_or(set_data.len()));
            }
        }
        match set_data.last() {
            Some(sd) if *intl => {
                let w = sd.get().last_spine_param();
                spine.change(|s| s.set_last_parameter(w));
            }
            // The surface is cut at the end.
            _ => {
                let k = set_data.iter().rposition(|sd| sd.get().first_spine_param() < l);
                if let Some(sd) = k.and_then(|k| set_data.get(k)).cloned() {
                    if !(sd.get().last_spine_param() < l) {
                        self.trunc(&sd, spine, s1, s2, iedge, false, cntl_fi_on_s)?;
                    }
                }
                set_data.truncate(k.map_or(0, |k| k + 1));
            }
        }
        Ok(true)
    }
}

/// The vertex at the start or at the end of an edge of the spine, in the direction of the edge.
fn end_of(support: &Edge, isfirst: bool) -> Vertex {
    let (v1, v2) = top_exp::vertices(support, false);
    if isfirst == (support.orientation() == Orientation::Reversed) {
        v2
    } else {
        v1
    }
}

/// `Vec::retain` with a test that may fail.
fn retain(set_data: &mut Vec<HSurfData>, keep: impl Fn(&HSurfData) -> Result<bool>) -> Result<()> {
    let mut i = 0;
    while let Some(sd) = set_data.get(i) {
        occt_parallel::tick();
        if keep(sd)? {
            i += 1;
        } else {
            set_data.remove(i);
        }
    }
    Ok(())
}
