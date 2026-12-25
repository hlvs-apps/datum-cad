// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `FilletSurf_InternalBuilder.{hxx,cxx}`.

use std::ops::{Deref, DerefMut};
use std::rc::Rc;
use std::sync::Arc;

use occt_blend::blend_func::{BlendFuncConstRad, BlendFuncConstRadInv};
use occt_blend::chfids::{
    AnySpine, ChFiDSElSpine, ChFiDSFilSpine, ChFiDSSurfData, HElSpine, HSpine, HStripe, HSurfData,
};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_extrema2::curve::AdCurve;
use occt_extrema2::int_cs::HInter;
use occt_geom::geom2d::HCurve2d;
use occt_geom::{Circle, GeomAdaptorSurface, HCurve, HSurface, Plane, Shape as GeomAbsShape, TrimmedCurve};
use occt_gp::{elslib, Pln};
use occt_math::Vector;
use occt_topo::brep::tool as brep_tool;
use occt_topo::brep::Continuity;
use occt_topo::{topods, Face, Orientation, Shape};

use super::StatusType;
use crate::brep_blend::HDomain;
use crate::chfi3d::builder_0::{perform_el_spine, there};
use crate::chfi3d::builder_6::fil_vertex;
use crate::chfi3d::fil_builder::failure;
use crate::chfi3d::{unchecked, Builder, FilBuilder, FilletShape};
use crate::error::{Error, Result};

/// `FilletSurf_InternalBuilder`: the surfaces of a fillet of constant radius along a chain of edges, without a new shape.
pub struct InternalBuilder(FilBuilder);

impl Deref for InternalBuilder {
    type Target = FilBuilder;
    fn deref(&self) -> &FilBuilder {
        &self.0
    }
}

impl DerefMut for InternalBuilder {
    fn deref_mut(&mut self) -> &mut FilBuilder {
        &mut self.0
    }
}

impl InternalBuilder {
    /// `FilletSurf_InternalBuilder(S, FShape = ChFi3d_Polynomial, Ta = 1.0e-2, Tapp3d = 1.0e-4, Tapp2d = 1.0e-5)`.
    pub fn new(s: &Shape, f_shape: FilletShape, ta: f64, tapp3d: f64, tapp2d: f64) -> Self {
        let mut b = InternalBuilder(FilBuilder::new_fillet_surf(s, f_shape, ta));
        b.set_params(ta, tapp3d, tapp2d, tapp3d, tapp2d, 1.0e-3);
        b.set_continuity(GeomAbsShape::C2, ta);
        b
    }
}

/// `isinlist`, FilletSurf_InternalBuilder.cxx line 59.
fn isinlist(e: &Shape, l: &[Shape]) -> bool {
    l.iter().any(|s| e.is_same(s))
}

/// `IntPlanEdge`, FilletSurf_InternalBuilder.cxx line 72: the parameter where an edge comes nearest to the origin of a
/// plane that it cuts. An end of the edge that lies nearer to the plane than `tol3d` counts.
fn int_plan_edge(ed: &BRepAdaptorCurve, p: &Pln, tol3d: f64) -> Result<Option<f64>> {
    let or = p.location();
    let plan = GeomAdaptorSurface::new(&Arc::new(Plane::from_pln(p).into()))?;
    let mut dist = f64::MAX;
    let mut w = None;
    let intersection = HInter::perform(&AdCurve::new(ed.clone().into())?, &plan.into())?;
    if intersection.is_done() {
        for ip in &intersection.points {
            let d = ip.p.distance(or);
            if d < dist {
                w = Some(ip.w);
                dist = d;
            }
        }
    }
    // check if the extremities are not solution
    for at in [ed.first_parameter(), ed.last_parameter()] {
        let pnt = ed.d0(at)?;
        let (u, v) = elslib::parameters_pln(p, &pnt);
        if pnt.distance(&elslib::value_pln(u, v, p)) < tol3d {
            let d = pnt.distance(or);
            if d < dist {
                w = Some(at);
                dist = d;
            }
        }
    }
    Ok(w)
}

/// `ComputeEdgeParameter`, FilletSurf_InternalBuilder.cxx line 140: the parameter of an edge of the contour in the plane
/// across the guide at `pelsp`.
fn compute_edge_parameter(spine: &HSpine, ind: i32, pelsp: f64, tol3d: f64) -> Result<Option<f64>> {
    let spine = spine.get();
    let guide = there(spine.el_spine_by_index(ind)?, "ChFiDS_Spine::ElSpine")?.get();
    let d = guide.d1(pelsp)?;
    let pln = Pln::from_pnt_dir(d.p, unchecked::dir(&d.d1));
    int_plan_edge(&*spine.current_elementary_spine(ind)?, &pln, tol3d)
}

impl InternalBuilder {
    /// The only stripe.
    fn stripe(&self) -> Result<&HStripe> {
        there(self.my_list_stripe.first(), "FilletSurf_InternalBuilder: no contour")
    }

    fn spine(&self) -> Result<HSpine> {
        crate::chfi3d::builder::spine_of(self.stripe()?)
    }

    /// `myListStripe.First()->SetOfSurfData()->Value(Index)`.
    fn surf_data(&self, index: i32) -> Result<Rc<ChFiDSSurfData>> {
        Ok(crate::chfi3d::builder::surf_data_at(self.stripe()?.get().set_of_surf_data(), index)?.get())
    }

    /// `FilletSurf_InternalBuilder::Add`, FilletSurf_InternalBuilder.cxx line 180: creation of spine on a set of edges.
    ///
    ///  - 0: no problem
    ///  - 1: empty list
    ///  - 2: non g1 edges
    ///  - 3: non G1 adjacent faces
    ///  - 4: edge is not on the shape
    ///  - 5: edge is not alive
    pub fn add(&mut self, e: &[Shape], r: f64) -> Result<i32> {
        let Some(first) = e.first() else { return Ok(1) };
        // The C++ goes on through the list of the faces of the first edge instead of the list of edges: of these it looks
        // at the first one alone, and takes a third face for an edge that is not on the shape.
        if first.is_null() || !self.my_ef_map.contains(first) {
            return Ok(4);
        }
        let cured = topods::edge(first)?;
        let faces = self.my_ef_map.find_from_key(&cured)?;
        // check if the edge is a fracture edge
        let ff1 = topods::face(there(faces.first(), "FilletSurf_InternalBuilder: an edge without a face")?)?;
        let Some(at) = faces.iter().position(|f| !f.is_same(&ff1)) else { return Ok(5) };
        let ff2 = topods::face(&faces[at])?;
        if brep_tool::continuity_faces(&cured, &ff1, &ff2) != Continuity::C0 {
            return Ok(5);
        }
        if at + 1 < faces.len() {
            return Ok(4);
        }

        self.0.add(r, &cured.oriented(Orientation::Forward))?;
        let mut sp = self.spine()?;
        let periodic = sp.get().is_periodic();

        // It is checked if edges of list E are in the contour,
        // the edges that are not in the list are removed from the contour,
        // it is checked that the remainder is monoblock.
        for cured in e {
            if self.contains(&topods::edge(cured)?) == 0 {
                return Ok(2);
            }
        }

        let old = sp.get();
        let mut newsp = ChFiDSFilSpine::new();
        let mut debut = false;
        let mut premierquinyestpas = false;
        let mut yatrou = false;
        for i in 1..=old.nb_edges() {
            let cured = old.edges(i)?;
            if isinlist(cured, e) {
                debut = true;
                if premierquinyestpas {
                    yatrou = true;
                    break;
                }
                newsp.set_edges(cured);
            } else if debut {
                premierquinyestpas = true;
            }
        }
        if !periodic && yatrou {
            return Ok(2);
        }
        if yatrou {
            let (mut vraitrou, mut a_local_debut) = (false, false);
            // The hole is noted as 1, so the search goes down to the second edge.
            for i in (2..=old.nb_edges()).rev() {
                let cured = old.edges(i)?;
                if isinlist(cured, e) {
                    if vraitrou {
                        return Ok(2);
                    }
                    newsp.put_in_first(cured);
                } else if a_local_debut {
                    vraitrou = true;
                }
                a_local_debut = true;
            }
        }

        if newsp.nb_edges() != old.nb_edges() {
            newsp.load()?;
            newsp.set_radius(r)?;
            sp = HSpine::new(AnySpine::Fil(newsp));
            self.stripe()?.change(|s| s.set_spine(sp.clone()));
        }

        // ElSpine is immediately constructed
        let mut els = ChFiDSElSpine::new();
        {
            let sp = sp.get();
            let (first, last) = (sp.first_parameter(), sp.last_parameter()?);
            let (p_first, t_first) = sp.d1(first)?;
            let (p_last, t_last) = sp.d1(last)?;
            els.set_first_parameter(first);
            els.set_first_point_and_tgt(p_first, t_first);
            els.set_last_parameter(last);
            els.set_last_point_and_tgt(p_last, t_last);
        }
        let mut hels = HElSpine::new(els);
        perform_el_spine(&mut hels, &mut sp, self.my_conti, self.tolesp, false, None)?;
        sp.change(|s| s.append_el_spine(&hels))?;
        sp.change(|s| s.set_split_done(true));
        Ok(0)
    }

    /// Computes the surfaces along the contour, or only their sections. `PerformSetOfKGen` is enough.
    fn perform_contour(&mut self, simul: bool) -> Result<()> {
        let mut stripe = self.stripe()?.clone();
        stripe.change(|s| s.change_set_of_surf_data().clear());
        let spine = self.spine()?;
        let (mut ref_or1, mut ref_or2, mut ref_choix) = (Orientation::Forward, Orientation::Forward, 0);
        self.stripe_orientations(&spine, &mut ref_or1, &mut ref_or2, &mut ref_choix)?;
        stripe.change(|s| {
            s.set_orientation_on_s(ref_or1, 1);
            s.set_orientation_on_s(ref_or2, 2);
            s.set_choix(ref_choix);
        });
        self.perform_set_of_kgen(&mut stripe, simul)
    }

    /// `FilletSurf_InternalBuilder::Perform`, FilletSurf_InternalBuilder.cxx line 321.
    pub fn perform(&mut self) -> Result<()> {
        self.perform_contour(false)
    }

    /// `FilletSurf_InternalBuilder::Done`, FilletSurf_InternalBuilder.cxx line 599.
    pub fn done(&self) -> bool {
        self.0.done
    }

    /// `FilletSurf_InternalBuilder::NbSurface`, FilletSurf_InternalBuilder.cxx line 609: gives the number of NUBS
    /// surfaces of the Fillet.
    pub fn nb_surface(&self) -> Result<i32> {
        Ok(self.stripe()?.get().set_of_surf_data().len() as i32)
    }

    /// `FilletSurf_InternalBuilder::SurfaceFillet`, FilletSurf_InternalBuilder.cxx line 619: gives the NUBS surface of
    /// index Index.
    pub fn surface_fillet(&self, index: i32) -> Result<Option<HSurface>> {
        let isurf = self.surf_data(index)?.surf();
        Ok(self.hds().ds().surface(isurf).surface().cloned())
    }

    /// `FilletSurf_InternalBuilder::TolApp3d`, FilletSurf_InternalBuilder.cxx line 631: gives the 3d tolerance reached
    /// during approximation.
    pub fn tol_app3d(&self, index: i32) -> Result<f64> {
        let isurf = self.surf_data(index)?.surf();
        Ok(self.hds().ds().surface(isurf).tolerance())
    }

    /// `FilletSurf_InternalBuilder::SupportFace1`, FilletSurf_InternalBuilder.cxx line 642: the first support face
    /// relative to SurfaceFillet(Index).
    pub fn support_face1(&self, index: i32) -> Result<Face> {
        Ok(topods::face(&self.hds().ds().shape(self.surf_data(index)?.index_of_s1(), true))?)
    }

    /// `FilletSurf_InternalBuilder::SupportFace2`, FilletSurf_InternalBuilder.cxx line 653.
    pub fn support_face2(&self, index: i32) -> Result<Face> {
        Ok(topods::face(&self.hds().ds().shape(self.surf_data(index)?.index_of_s2(), true))?)
    }

    /// `FilletSurf_InternalBuilder::CurveOnFace1`, FilletSurf_InternalBuilder.cxx line 665: gives the 3d curve of
    /// SurfaceFillet(Index) on SupportFace1(Index).
    pub fn curve_on_face1(&self, index: i32) -> Result<Option<HCurve>> {
        let icurv = self.surf_data(index)?.interference_on_s1().line_index();
        Ok(self.hds().ds().curve(icurv).curve().cloned())
    }

    /// `FilletSurf_InternalBuilder::CurveOnFace2`, FilletSurf_InternalBuilder.cxx line 676.
    pub fn curve_on_face2(&self, index: i32) -> Result<Option<HCurve>> {
        let icurv = self.surf_data(index)?.interference_on_s2().line_index();
        Ok(self.hds().ds().curve(icurv).curve().cloned())
    }

    /// `FilletSurf_InternalBuilder::PCurveOnFace1`, FilletSurf_InternalBuilder.cxx line 686: gives the PCurve associated
    /// to CurveOnFace1(Index) on the support face.
    pub fn pcurve_on_face1(&self, index: i32) -> Result<Option<HCurve2d>> {
        Ok(self.surf_data(index)?.interference_on_s1().p_curve_on_face().cloned())
    }

    /// `FilletSurf_InternalBuilder::PCurve1OnFillet`, FilletSurf_InternalBuilder.cxx line 696: gives the PCurve associated
    /// to CurveOnFace1(Index) on the Fillet.
    pub fn pcurve1_on_fillet(&self, index: i32) -> Result<Option<HCurve2d>> {
        Ok(self.surf_data(index)?.interference_on_s1().p_curve_on_surf().cloned())
    }

    /// `FilletSurf_InternalBuilder::PCurveOnFace2`, FilletSurf_InternalBuilder.cxx line 705.
    pub fn pcurve_on_face2(&self, index: i32) -> Result<Option<HCurve2d>> {
        Ok(self.surf_data(index)?.interference_on_s2().p_curve_on_face().cloned())
    }

    /// `FilletSurf_InternalBuilder::PCurve2OnFillet`, FilletSurf_InternalBuilder.cxx line 714.
    pub fn pcurve2_on_fillet(&self, index: i32) -> Result<Option<HCurve2d>> {
        Ok(self.surf_data(index)?.interference_on_s2().p_curve_on_surf().cloned())
    }

    /// The parameter on an edge of the contour at the parameter `p` of the guide, 0 when there is none.
    fn edge_parameter(&self, p: f64, mut ind: i32) -> Result<f64> {
        let sp = self.spine()?;
        if sp.get().is_periodic() {
            ind = sp.get().index(p, true)?;
        }
        Ok(compute_edge_parameter(&sp, ind, p, self.tolapp3d)?.unwrap_or(0.0))
    }

    /// `FilletSurf_InternalBuilder::FirstParameter`, FilletSurf_InternalBuilder.cxx line 724: gives the parameter of the
    /// fillet on the first edge.
    pub fn first_parameter(&self) -> Result<f64> {
        self.edge_parameter(self.surf_data(1)?.first_spine_param(), 1)
    }

    /// `FilletSurf_InternalBuilder::LastParameter`, FilletSurf_InternalBuilder.cxx line 747: gives the parameter of the
    /// fillet on the last edge.
    pub fn last_parameter(&self) -> Result<f64> {
        let nb_edges = self.spine()?.get().nb_edges();
        self.edge_parameter(self.surf_data(self.nb_surface()?)?.last_spine_param(), nb_edges)
    }

    fn section_status(&self, index: i32, first: bool) -> Result<StatusType> {
        let sd = self.surf_data(index)?;
        Ok(match (sd.vertex(first, 1).is_on_arc(), sd.vertex(first, 2).is_on_arc()) {
            (true, true) => StatusType::TwoExtremityOnEdge,
            (false, false) => StatusType::NoExtremityOnEdge,
            _ => StatusType::OneExtremityOnEdge,
        })
    }

    /// `FilletSurf_InternalBuilder::StartSectionStatus`, FilletSurf_InternalBuilder.cxx line 777: how many ends of the
    /// start section of the fillet lie on an edge of their support face.
    pub fn start_section_status(&self) -> Result<StatusType> {
        self.section_status(1, true)
    }

    /// `FilletSurf_InternalBuilder::EndSectionStatus`, FilletSurf_InternalBuilder.cxx line 807.
    pub fn end_section_status(&self) -> Result<StatusType> {
        self.section_status(self.nb_surface()?, false)
    }

    /// `FilletSurf_InternalBuilder::Simulate`, FilletSurf_InternalBuilder.cxx line 832: computes only the sections used in
    /// the computation of the fillet.
    pub fn simulate(&mut self) -> Result<()> {
        self.perform_contour(true)
    }

    /// `FilletSurf_InternalBuilder::NbSection`, FilletSurf_InternalBuilder.cxx line 853: gives the number of sections
    /// relative to SurfaceFillet(IndexSurf).
    pub fn nb_section(&self, index_surf: i32) -> Result<i32> {
        Ok(there(self.sect(1, index_surf)?, "FilletSurf_InternalBuilder::NbSection")?.len() as i32)
    }

    /// `FilletSurf_InternalBuilder::Section`, FilletSurf_InternalBuilder.cxx line 864: gives the arc of circle
    /// corresponding to section number IndexSec of SurfaceFillet(IndexSurf).
    pub fn section(&self, index_surf: i32, index_sec: i32) -> Result<HCurve> {
        const NO_SECTION: &str = "FilletSurf_InternalBuilder::Section";
        let sect = there(self.sect(1, index_surf)?, NO_SECTION)?;
        let i = usize::try_from(index_sec).ok().and_then(|i| i.checked_sub(1));
        let sec = i.and_then(|i| sect.get(i)).ok_or(Error::OutOfRange(NO_SECTION))?;
        let (c, deb, fin) = sec.get_circ();
        let gc = Arc::new(Circle::from_circ(&there(c, NO_SECTION)?).into());
        Ok(Arc::new(TrimmedCurve::with_defaults(gc, deb, fin)?.into()))
    }
}

impl Builder {
    /// `FilletSurf_InternalBuilder::PerformSurf`, FilletSurf_InternalBuilder.cxx line 341: the surface between two faces,
    /// from the sections of a simulation. `false` when the walk fails.
    pub fn fillet_surf_perform_surf(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        s1: &BRepAdaptorSurface,
        i1: &HDomain,
        s2: &BRepAdaptorSurface,
        i2: &HDomain,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_on_s1: bool,
        rec_on_s2: bool,
        soldep: &Vector,
        intf: &mut i32,
        intl: &mut i32,
    ) -> Result<bool> {
        let mut data = there(seq_data.first(), "FilletSurf_InternalBuilder::PerformSurf: no SurfData")?.clone();
        let sp = spine.get();
        let fsp = sp.as_fil().ok_or(Error::Construction("PerformSurf : this is not the spine of a fillet"))?;
        if !fsp.is_constant() {
            return Err(Error::Construction("PerformSurf : no variable radiuses"));
        }
        let mut lin = None;
        let or = s1.face().orientation();
        let (surf1, surf2, curve) = (s1.to_surface(), s2.to_surface(), guide.get().adaptor());
        let mut func = BlendFuncConstRad::new(surf1.clone(), surf2.clone(), curve.clone());
        let mut f_inv = BlendFuncConstRadInv::new(surf1.clone(), surf2.clone(), curve);
        func.set(fsp.radius()?, choix);
        f_inv.set(fsp.radius()?, choix);
        func.set_section_shape(self.fil_shape()?);
        let p_first = *first;
        self.done = self.simul_data(
            &mut data,
            guide,
            None,
            &mut lin,
            &surf1,
            i1,
            &surf2,
            i2,
            &mut func,
            &mut f_inv,
            p_first,
            max_step,
            fleche,
            tol_guide,
            first,
            last,
            inside,
            appro,
            forward,
            soldep,
            20,
            rec_on_s1,
            rec_on_s2,
        )?;
        if !self.done {
            return Ok(false);
        }
        {
            let lin = there(lin.as_ref(), "FilletSurf_InternalBuilder::PerformSurf: no line")?;
            for (start, side, end) in [
                (true, 1, lin.start_point_on_first()),
                (false, 1, lin.end_point_on_first()),
                (true, 2, lin.start_point_on_second()),
                (false, 2, lin.end_point_on_second()),
            ] {
                if end.nb_point_on_rst() != 0 {
                    fil_vertex(&data, lin, start, side, side, self.tolapp3d)?;
                }
            }
        }
        self.done =
            self.complete_data(&mut data, &mut func, &mut lin, &surf1, &surf2, or, false, false, false, false, false)?;
        if !self.done {
            return Err(failure("PerformSurf : Failed approximation!"));
        }
        if !forward {
            *intf = 0;
            self.surface_ends(&data, spine, [s1, s2], true, intf)?;
        }
        *intl = 0;
        self.surface_ends(&data, spine, [s1, s2], false, intl)?;
        data.change(|d| {
            d.set_first_spine_param(*first);
            d.set_last_spine_param(*last);
        });
        Ok(true)
    }
}
