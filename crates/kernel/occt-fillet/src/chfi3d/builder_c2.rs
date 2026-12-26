// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_Builder_C2.cxx`: two stripes that end at a vertex, by intersection.

use occt_blend::chfids::{ChFiDSSurfData, HStripe, HSurfData};
use occt_bnd::BndBox;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface, CurveOnSurface, SurfaceAdaptor};
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve};
use occt_gp::{Pnt, Pnt2d};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{Edge, Explorer, Face, Orientation, ShapeEnum, Vertex};
use occt_topopebrep::ds::{Curve as DSCurve, DataStructure};

use super::builder::{spine_of, surf_data_at};
use super::builder_0::{
    bound_surf, compute_curves, computes_int_pc, enlarge_box_by_curve, enlarge_box_by_edge, enlarge_box_by_pcurve,
    enlarge_box_by_surf_data, fil_curve_in_ds, index_of_surf_data, index_point_in_ds, int_cs, is_in_front,
    set_point_tolerance, there,
};
use super::builder_2::edge_in_face;
use super::builder_c1::{
    add_ends, add_to_shape, add_to_surface, bound_around, curve_in_ds, face_in_ds, on_both, CurveEnd,
};
use super::Builder;
use crate::error::{Error, Result};

/// `Reduce`, ChFi3d_Builder_C2.cxx line 62: cuts a surface that ends at the vertex at both ends in two, so that each
/// adaptor holds the half at its end.
pub(crate) fn reduce_surfaces(p1: f64, p2: f64, hs1: &mut GeomAdaptorSurface, hs2: &mut GeomAdaptorSurface) -> Result<()> {
    let surf = there(hs1.surface().cloned(), "Reduce: no surface")?;
    let (ud, uf, vd, vf) = surf.bounds();
    let (milmoins, milplus) = (0.51 * vd + 0.49 * vf, 0.49 * vd + 0.51 * vf);
    let half = |v: (f64, f64)| GeomAdaptorSurface::with_bounds(&surf, ud, uf, v.0, v.1, 0.0, 0.0);
    let (first, last) = (half((vd, milmoins))?, half((milplus, vf))?);
    (*hs1, *hs2) = if p1 < p2 { (first, last) } else { (last, first) };
    Ok(())
}

/// `Reduce`, ChFi3d_Builder_C2.cxx line 85: the half of a curve at the end of the parameter `p1`.
pub(crate) fn reduce_curve(p1: f64, p2: f64, hc: &mut GeomAdaptorCurve) -> Result<()> {
    let (f, l) = (hc.first_parameter(), hc.last_parameter());
    let (milmoins, milplus) = (0.51 * f + 0.49 * l, 0.49 * f + 0.51 * l);
    let c = there(hc.curve().cloned(), "Reduce: no curve")?;
    *hc = if p1 < p2 {
        GeomAdaptorCurve::with_bounds(&c, f, milmoins)?
    } else {
        GeomAdaptorCurve::with_bounds(&c, milplus, l)?
    };
    Ok(())
}

/// The end of one of two stripes at a vertex.
#[derive(Clone)]
struct Corner {
    cd: HStripe,
    fd: HSurfData,
    isfirst: bool,
    /// The side on the common face of both fillets, and where the line there meets that of the other fillet.
    i_fa_co: i32,
    u_int_pc: f64,
    hs: GeomAdaptorSurface,
}

impl Corner {
    /// The side whose point lies on the pivot, the edge that both fillets end at.
    fn i_fa_arc(&self) -> i32 {
        3 - self.i_fa_co
    }

    fn sd(&self) -> std::rc::Rc<ChFiDSSurfData> {
        self.fd.get()
    }

    /// The point of a side on the surface of the fillet.
    fn on_surf(&self, on_s: i32, u: f64) -> Result<Pnt2d> {
        let sd = self.sd();
        Ok(there(sd.interference(on_s).p_curve_on_surf(), "ChFiDS_FaceInterference::PCurveOnSurf")?.value(u)?)
    }

    fn set_index_point(&self, ip: i32, on_s: i32) {
        self.cd.change(|c| c.set_index_point(ip, self.isfirst, on_s));
    }

    fn index_point(&self, on_s: i32) -> i32 {
        self.cd.get().index_point(self.isfirst, on_s)
    }

    /// Ends the line of a side at `u`.
    fn end_line(&self, on_s: i32, u: f64) {
        self.fd.change(|d| d.change_interference(on_s).set_parameter(u, self.isfirst));
    }

    /// Makes the common point of a side a point in the air. It keeps its tolerance when that is larger than `tol`.
    fn move_point(&self, on_s: i32, p: Pnt, tol: f64) {
        self.fd.change(|d| {
            let cp = d.change_vertex(self.isfirst, on_s);
            cp.reset();
            cp.set_point(p);
            cp.set_tolerance(tol);
        });
    }

    /// Ends the fillet with a curve of the data structure.
    fn set_curve(&self, icurv: i32, curve: &EndCurve, pcurve: &HCurve2d) {
        self.cd.change(|c| {
            c.set_parameters(self.isfirst, curve.first(), curve.last());
            c.set_curve(icurv, self.isfirst);
            *c.change_p_curve(self.isfirst) = Some(pcurve.clone());
        });
    }

    /// `ChFi3d_EnlargeBox` with the boxes of the side on the common face and of the other one.
    fn enlarge(&self, dstr: &DataStructure, cd: Option<&HStripe>, co: &mut BndBox, arc: &mut BndBox) -> Result<()> {
        let (b1, b2) = if self.i_fa_co == 1 { (co, arc) } else { (arc, co) };
        enlarge_box_by_surf_data(dstr, cd, &self.fd, b1, b2, self.isfirst)
    }
}

/// The intersection of two surfaces, in space and on both.
struct EndCurve {
    gc: HCurve,
    pgc1: HCurve2d,
    pgc2: HCurve2d,
    tolreached: f64,
}

impl EndCurve {
    fn first(&self) -> f64 {
        self.gc.first_parameter()
    }

    fn last(&self) -> f64 {
        self.gc.last_parameter()
    }

    fn store(&self, dstr: &DataStructure) -> i32 {
        dstr.add_curve(&mut DSCurve::new(Some(self.gc.clone()), self.tolreached, false))
    }
}

impl Builder {
    /// `ChFi3d_ComputeCurves` between two ends. `None` when it fails.
    fn meet(
        &self,
        hs1: &SurfaceAdaptor,
        hs2: &SurfaceAdaptor,
        pardeb: &[f64; 4],
        parfin: &[f64; 4],
    ) -> Result<Option<EndCurve>> {
        let (mut gc, mut pgc1, mut pgc2, mut tolreached) = (None, None, None, self.tolapp3d);
        if !compute_curves(
            hs1, hs2, pardeb, parfin, &mut gc, &mut pgc1, &mut pgc2, self.tolapp3d, self.tol2d, &mut tolreached, true,
        )? {
            return Ok(None);
        }
        const NO_CURVE: &str = "ChFi3d_ComputeCurves";
        let (gc, pgc1, pgc2) = (there(gc, NO_CURVE)?, there(pgc1, NO_CURVE)?, there(pgc2, NO_CURVE)?);
        Ok(Some(EndCurve { gc, pgc1, pgc2, tolreached }))
    }

    /// `ChFi3d_Builder::PerformTwoCornerbyInter`, ChFi3d_Builder_C2.cxx line 108: Performs PerformTwoCorner by
    /// intersection. In case of Biseau for all cases the path is used; 3D curve and 2 pcurves are approximated.
    pub fn perform_two_corner_by_inter(&mut self, index: i32) -> Result<bool> {
        self.done = false;
        let vtx = self.my_v_data_map.find_key(index)?;
        let hds = self.hds();
        let dstr = hds.ds();

        // Information on fillets is extracted
        //------------------------------------------------------
        let [corner1, corner2, ..] = self.my_v_data_map.find_from_index(index)? else {
            return Err(Error::NoSuchObject("PerformTwoCornerbyInter: not two stripes"));
        };
        let (corner1, corner2) = (corner1.clone(), corner2.clone());
        let mut sens1 = 0;
        let ifd1 = index_of_surf_data(&vtx, &corner1, &mut sens1)?;
        let (mut sens2, ifd2);
        if HStripe::is_same(&corner1, &corner2) {
            sens2 = -1;
            ifd2 = corner2.get().set_of_surf_data().len() as i32;
        } else {
            sens2 = 0;
            ifd2 = index_of_surf_data(&vtx, &corner2, &mut sens2)?;
        }
        let fd1 = surf_data_at(corner1.get().set_of_surf_data(), ifd1)?;
        let fd2 = surf_data_at(corner2.get().set_of_surf_data(), ifd2)?;

        // The concavities are analysed in case of different concavities,
        // preview an evolutionary connection of type ThreeCorner of R to 0.
        // Otherwise the opposite face
        // and the eventual intersection of 2 pcurves on this face are found.
        let (mut u_int_pc1, mut u_int_pc2) = (0.0, 0.0);
        let (mut i_fa_co1, mut i_fa_co2) = (0, 0);
        let (mut fa_co, mut same_side, mut okvisavis) = (Face::default(), false, false);
        // The second time the intersection of pcurves is calculated without restricting them by common points.
        for enlarge in [false, true] {
            let okinter_cc = is_in_front(
                dstr, &corner1, &corner2, ifd1, ifd2, sens1, sens2, &mut u_int_pc1, &mut u_int_pc2, &mut fa_co,
                &mut same_side, &mut i_fa_co1, &mut i_fa_co2, &mut okvisavis, &vtx, true, enlarge,
            )?;
            if !okvisavis || (enlarge && !okinter_cc) {
                return Ok(false);
            }
            if okinter_cc {
                break;
            }
        }

        // It is checked if the fillets have a commonpoint on a common arc.
        // This edge is the pivot of the bevel or of the kneecap.
        let (isfirst1, isfirst2) = (sens1 == 1, sens2 == 1);
        let cp1 = fd1.get().vertex(isfirst1, 3 - i_fa_co1).clone();
        let cp2 = fd2.get().vertex(isfirst2, 3 - i_fa_co2).clone();
        if !cp1.is_on_arc() || !cp2.is_on_arc() {
            return Ok(false);
        }
        if !cp1.arc()?.is_same(cp2.arc()?) {
            // look like OnSame + OnDiff case
            self.done = true;
            self.perform_more_three_corner(index, 2)?;
            return Ok(self.done);
        }
        // What the C++ does for a second pivot is not reached: it is the same edge here.
        let pivot = cp1.arc()?.clone();
        let (par_cp1, par_cp2) = (cp1.parameter_on_arc()?, cp2.parameter_on_arc()?);
        let hpivot = BRepAdaptorCurve::new(&pivot)?;
        let (psp1, psp2) = (hpivot.d0(par_cp1)?, hpivot.d0(par_cp2)?);
        let sameparam = psp1.distance(&psp2) < 10.0 * self.tolapp3d;

        let faces = self.my_ef_map.find_from_key(&pivot)?;
        for (fd, i_fa_co) in [(&fd1, i_fa_co1), (&fd2, i_fa_co2)] {
            let ff = face_in_ds(dstr, fd.get().index(3 - i_fa_co))?;
            if !faces.iter().any(|f| ff.is_same(f)) {
                return Ok(false);
            }
        }

        let hs1 = bound_surf(dstr, &fd1, i_fa_co1, 3 - i_fa_co1)?;
        let hs2 = bound_surf(dstr, &fd2, i_fa_co2, 3 - i_fa_co2)?;
        let c1 = Corner { cd: corner1, fd: fd1, isfirst: isfirst1, i_fa_co: i_fa_co1, u_int_pc: u_int_pc1, hs: hs1 };
        let c2 = Corner { cd: corner2, fd: fd2, isfirst: isfirst2, i_fa_co: i_fa_co2, u_int_pc: u_int_pc2, hs: hs2 };

        self.done = if sameparam {
            self.meet_at_one_point(dstr, c1, c2)?
        } else {
            // It is necessary to identify the border surface,
            let parcrois = is_first_vertex(&vtx, &pivot);
            let (sma, big) = if (parcrois && par_cp2 > par_cp1) || (!parcrois && par_cp2 < par_cp1) {
                (c1, c2)
            } else {
                (c2, c1)
            };
            self.meet_apart(dstr, sma, big)?
        };
        Ok(self.done)
    }

    /// The part of `PerformTwoCornerbyInter` for two fillets that end at the pivot in one point.
    fn meet_at_one_point(&self, dstr: &DataStructure, mut c1: Corner, mut c2: Corner) -> Result<bool> {
        let (co1, co2) = (c1.i_fa_co, c2.i_fa_co);
        let (arc1, arc2) = (c1.i_fa_arc(), c2.i_fa_arc());
        let (sd1, sd2) = (c1.sd(), c2.sd());
        // Side common face, calculation of Pardeb.
        computes_int_pc(
            sd1.interference(co1), sd2.interference(co2), &c1.hs, &c2.hs, &mut c1.u_int_pc, &mut c2.u_int_pc,
        )?;
        let uv = c1.on_surf(co1, c1.u_int_pc)?;
        let pardeb = on_both(&uv, &c2.on_surf(co2, c2.u_int_pc)?);
        let p_fa_co = c1.hs.value(uv.x(), uv.y())?;

        // Side arc, calculation of Parfin.
        let mut u_int_arc1 = sd1.interference(arc1).parameter(c1.isfirst);
        let mut u_int_arc2 = sd2.interference(arc2).parameter(c2.isfirst);
        computes_int_pc(
            sd1.interference(arc1), sd2.interference(arc2), &c1.hs, &c2.hs, &mut u_int_arc1, &mut u_int_arc2,
        )?;
        let parfin = on_both(&c1.on_surf(arc1, u_int_arc1)?, &c2.on_surf(arc2, u_int_arc2)?);

        if sd1.surf() == sd2.surf() {
            reduce_surfaces(c1.u_int_pc, c2.u_int_pc, &mut c1.hs, &mut c2.hs)?;
        }

        let (from, to) = if co1 == 1 { (&pardeb, &parfin) } else { (&parfin, &pardeb) };
        let Some(curve) = self.meet(&c1.hs.clone().into(), &c2.hs.clone().into(), from, to)? else {
            return Ok(false);
        };
        // CornerData are updated with results of the intersection.
        let tolerance = |on1: i32, on2: i32| {
            f64::max(sd1.vertex(c1.isfirst, on1).tolerance(), sd2.vertex(c2.isfirst, on2).tolerance())
        };
        let tolpco = tolerance(co1, co2);
        let tolparc = f64::max(tolerance(arc1, arc2), curve.tolreached);
        let icurv = curve.store(dstr);
        // Corner1
        c1.set_curve(icurv, &curve, &curve.pgc1);
        c1.move_point(co1, p_fa_co, f64::max(curve.tolreached, tolpco));
        c1.end_line(co1, c1.u_int_pc);
        c1.fd.change(|d| d.change_vertex(c1.isfirst, arc1).set_tolerance(tolparc));
        for on_s in [1, 2] {
            c1.set_index_point(index_point_in_ds(c1.sd().vertex(c1.isfirst, on_s), dstr)?, on_s);
        }
        // Corner2
        c2.set_curve(icurv, &curve, &curve.pgc2);
        c2.end_line(co2, c2.u_int_pc);
        for (on1, on2) in [(co1, co2), (arc1, arc2)] {
            let cp = c1.sd().vertex(c1.isfirst, on1).clone();
            c2.fd.change(|d| *d.change_vertex(c2.isfirst, on2) = cp);
        }
        if co1 != co2 {
            c2.cd.change(|c| c.set_orientation_curve(Orientation::Reversed, c2.isfirst));
        }
        c2.set_index_point(c1.index_point(co1), co2);
        c2.set_index_point(c1.index_point(arc1), arc2);
        // The tolerances of points are updated.
        let (mut bco, mut barc) = (BndBox::default(), BndBox::default());
        c1.enlarge(dstr, Some(&c1.cd), &mut bco, &mut barc)?;
        c2.enlarge(dstr, Some(&c2.cd), &mut bco, &mut barc)?;
        self.enlarge_by_arc(&c1, &mut barc)?;
        set_point_tolerance(dstr, &barc, c1.index_point(arc1))?;
        set_point_tolerance(dstr, &bco, c1.index_point(co1))?;
        Ok(true)
    }

    /// Puts the point of a fillet on the pivot into a box, as the faces at the pivot see it.
    fn enlarge_by_arc(&self, c: &Corner, barc: &mut BndBox) -> Result<()> {
        let sd = c.sd();
        let cparc = sd.vertex(c.isfirst, c.i_fa_arc());
        let faces = self.my_ef_map.find_from_key(cparc.arc()?)?;
        enlarge_box_by_edge(cparc.arc()?, faces, cparc.parameter_on_arc()?, barc)
    }

    /// The part of `PerformTwoCornerbyInter` for two fillets that end at the pivot in two points: finds the end point of
    /// the intersection Surf/Surf by the intersection of the tangency line of the small on the opposing face with the
    /// surface of the big, and finally intersects the big with the face at end between this point and the point on arc.
    fn meet_apart(&self, dstr: &DataStructure, mut sma: Corner, mut big: Corner) -> Result<bool> {
        let (sma_co, big_co) = (sma.i_fa_co, big.i_fa_co);
        let (sma_arc, big_arc) = (sma.i_fa_arc(), big.i_fa_arc());

        // Intersection of the big with the small :
        //------------------------------------

        // Pardeb (parameters of point PFaCo)
        // the intersection is checked
        computes_int_pc(
            sma.sd().interference(sma_co), big.sd().interference(big_co), &sma.hs, &big.hs, &mut sma.u_int_pc,
            &mut big.u_int_pc,
        )?;
        let uvi = sma.on_surf(sma_co, sma.u_int_pc)?;
        let pardeb = on_both(&uvi, &big.on_surf(big_co, big.u_int_pc)?);
        let p_fa_co = sma.hs.value(uvi.x(), uvi.y())?;

        // Parfin (parameters of point PMil)
        let sd = sma.sd();
        let fi_arc_sma = sd.interference(sma_arc);
        let ctg = curve_in_ds(dstr, fi_arc_sma.line_index())?;
        let mut wi = fi_arc_sma.parameter(sma.isfirst);
        let mut hctg = if sma.isfirst {
            let temp = if sma.u_int_pc < wi { sma.u_int_pc } else { wi };
            GeomAdaptorCurve::with_bounds(&ctg, temp, fi_arc_sma.last_parameter())?
        } else {
            let temp = if sma.u_int_pc > wi { sma.u_int_pc } else { wi };
            GeomAdaptorCurve::with_bounds(&ctg, fi_arc_sma.first_parameter(), temp)?
        };
        if sma.sd().surf() == big.sd().surf() {
            reduce_surfaces(sma.u_int_pc, big.u_int_pc, &mut sma.hs, &mut big.hs)?;
            reduce_curve(sma.u_int_pc, big.u_int_pc, &mut hctg)?;
        }
        let big_hs: SurfaceAdaptor = big.hs.clone().into();
        let mut uvi = Pnt2d::default();
        if !int_cs(&big_hs, &hctg.into(), &mut uvi, &mut wi)? {
            return Ok(false);
        }
        let on_sma = sma.on_surf(sma_arc, wi)?;
        let parfin = on_both(&on_sma, &uvi);
        let p_mil = sma.hs.value(on_sma.x(), on_sma.y())?;

        let Some(curve) = self.meet(&sma.hs.clone().into(), &big_hs, &pardeb, &parfin)? else {
            return Ok(false);
        };
        // SmaCD is updated, for it this is all.
        let tolpco = f64::max(
            sma.sd().vertex(sma.isfirst, sma_co).tolerance(),
            big.sd().vertex(big.isfirst, big_co).tolerance(),
        );
        let tolpmil = sma.sd().vertex(sma.isfirst, sma_arc).tolerance();
        let icurv = curve.store(dstr);
        sma.set_curve(icurv, &curve, &curve.pgc1);
        sma.move_point(sma_co, p_fa_co, f64::max(tolpco, curve.tolreached));
        sma.end_line(sma_co, sma.u_int_pc);
        sma.move_point(sma_arc, p_mil, f64::max(tolpmil, curve.tolreached));
        sma.end_line(sma_arc, wi);
        let ipoint_co = index_point_in_ds(sma.sd().vertex(sma.isfirst, sma_co), dstr)?;
        sma.set_index_point(ipoint_co, sma_co);
        let ipoint_mil = index_point_in_ds(sma.sd().vertex(sma.isfirst, sma_arc), dstr)?;
        sma.set_index_point(ipoint_mil, sma_arc);
        if sma_co == 2 {
            sma.cd.change(|c| c.set_orientation_curve(Orientation::Reversed, sma.isfirst));
        }

        // For BigCD the first results are met in the DS.
        big.set_index_point(ipoint_co, big_co);
        let psmaco = sma.sd().vertex(sma.isfirst, sma_co).clone();
        big.fd.change(|d| *d.change_vertex(big.isfirst, big_co) = psmaco);
        big.end_line(big_co, big.u_int_pc);
        add_ends(
            dstr, icurv, CurveEnd::point(ipoint_co, curve.first()), CurveEnd::point(ipoint_mil, curve.last()),
        )?;

        // the transition of curves of intersection on the Big
        let bsd = big.sd();
        let ofac = dstr.shape(bsd.index_of_s1(), true).orientation();
        let mut tracurv = ofac.compose(bsd.orientation());
        tracurv = tracurv.compose(bsd.interference_on_s1().transition());
        if !big.isfirst {
            tracurv = tracurv.reverse();
        }
        if big_co != 1 {
            tracurv = tracurv.reverse();
        }
        let isurf = bsd.surf();
        add_to_surface(dstr, isurf, fil_curve_in_ds(icurv, isurf, Some(&curve.pgc2), tracurv)?);

        // The tolerances of points are updated (beginning).
        let (mut bco, mut bmil, mut barc) = (BndBox::default(), BndBox::default(), BndBox::default());
        sma.enlarge(dstr, Some(&sma.cd), &mut bco, &mut bmil)?;
        enlarge_box_by_pcurve(&big_hs, &curve.pgc2, curve.first(), curve.last(), &mut bco, &mut bmil)?;

        // Intersection of the big with the face at end :
        // -------------------------------------------

        // Pardeb (parameters of PMil)
        // The intersection curve surface is tried again, now with representation
        // pcurve on face of the curve to be sure.
        let sd = sma.sd();
        let fi_arc_sma = sd.interference(sma_arc);
        let f = face_in_ds(dstr, sd.index(sma_arc))?;
        let mut hf = BRepAdaptorSurface::new(&f, true)?;
        let delt_sma = 0.05 * (fi_arc_sma.last_parameter() - fi_arc_sma.first_parameter());
        let pcpc = there(fi_arc_sma.p_curve_on_face(), "ChFiDS_FaceInterference::PCurveOnFace")?;
        let fsma = f64::max(pcpc.first_parameter(), wi - delt_sma);
        let lsma = f64::min(pcpc.last_parameter(), wi + delt_sma);
        if lsma < fsma {
            return Ok(false);
        }
        let c2df = Geom2dAdaptorCurve::with_bounds(pcpc, fsma, lsma)?;
        let hconsf = CurveOnSurface::new(c2df.into(), hf.to_surface())?;
        if !int_cs(&big_hs, &hconsf.into(), &mut uvi, &mut wi)? {
            return Ok(false);
        }
        let ppff1 = pcpc.value(wi)?;
        let pardeb = on_both(&ppff1, &uvi);

        // Parfin (parameters of the point cpend)
        let ptg = bsd.interference(big_arc).parameter(big.isfirst);
        let cpend = big.sd().vertex(big.isfirst, big_arc).clone();
        let mut etest: Edge = cpend.arc()?.clone();
        if brep_tool::is_closed_on_face(&etest, &f) {
            etest = etest.reversed();
        }
        let ppff2 = BRepAdaptorCurve2d::new(&etest, &f)?.adaptor().value(cpend.parameter_on_arc()?)?;
        let parfin = on_both(&ppff2, &big.on_surf(big_arc, ptg)?);

        // Intersection.
        // for the case when two chamfers are on two edges OnSame,
        // it is necessary to extend the surface carrying F, or at least
        // not to limit it.
        bound_around(&mut hf, &ppff1, &ppff2)?;
        let hf = hf.to_surface();
        let Some(curve) = self.meet(&hf, &big_hs, &pardeb, &parfin)? else {
            return Ok(false);
        };

        // End of update of the BigCD and the DS.
        let (w_first, w_last) = (curve.first(), curve.last());
        let icurv = curve.store(dstr);
        big.fd.change(|d| d.change_vertex(big.isfirst, big_arc).set_tolerance(curve.tolreached));
        let ipoint_arc = index_point_in_ds(big.sd().vertex(big.isfirst, big_arc), dstr)?;
        big.set_index_point(ipoint_arc, big_arc);
        add_ends(dstr, icurv, CurveEnd::point(ipoint_mil, w_first), CurveEnd::point(ipoint_arc, w_last))?;
        add_to_surface(dstr, isurf, fil_curve_in_ds(icurv, isurf, Some(&curve.pgc2), tracurv)?);
        big.cd.change(|c| c.in_ds(big.isfirst, 1));

        // Finally the information on faces is placed in the DS.
        let ishape = dstr.add_shape(&f);
        if sma.sd().surf() == isurf {
            tracurv = etest.orientation().compose(cpend.transition_on_arc()?);
        } else if let Some(e) = edge_in_face(&etest, &f.oriented(Orientation::Forward))? {
            tracurv = e.orientation().compose(cpend.transition_on_arc()?);
        }
        add_to_shape(dstr, ishape, fil_curve_in_ds(icurv, ishape, Some(&curve.pgc1), tracurv)?)?;

        // The tolerances of points are updated (end).
        big.enlarge(dstr, None, &mut bco, &mut barc)?;
        enlarge_box_by_pcurve(&big_hs, &curve.pgc2, w_first, w_last, &mut bmil, &mut barc)?;
        enlarge_box_by_pcurve(&hf, &curve.pgc1, w_first, w_last, &mut bmil, &mut barc)?;
        enlarge_box_by_curve(&curve.gc, w_first, w_last, &mut bmil, &mut barc)?;
        self.enlarge_by_arc(&big, &mut barc)?;

        set_point_tolerance(dstr, &bco, sma.index_point(sma_co))?;
        set_point_tolerance(dstr, &bmil, sma.index_point(sma_arc))?;
        set_point_tolerance(dstr, &barc, big.index_point(big_arc))?;
        Ok(true)
    }

    /// `ChFi3d_Builder::UpdateTolesp`, ChFi3d_Builder_C2.cxx line 814: Update tolesp field to fit it to range of
    /// parameter of spine curve.
    pub fn update_tolesp(&mut self) -> Result<()> {
        for st in &self.my_list_stripe {
            let current_stripe_tolesp = spine_of(st)?.get().get_tolesp();
            if self.tolesp > current_stripe_tolesp {
                self.tolesp = current_stripe_tolesp;
            }
        }
        Ok(())
    }
}

/// Does an edge that is oriented forward start at the vertex? `false` when it is not one of its vertices.
fn is_first_vertex(vtx: &Vertex, e: &Edge) -> bool {
    let mut expl = Explorer::find(&e.oriented(Orientation::Forward), ShapeEnum::Vertex);
    while expl.more() {
        occt_parallel::tick();
        if expl.current().is_same(vtx) {
            return expl.current().orientation() == Orientation::Forward;
        }
        expl.next();
    }
    false
}
