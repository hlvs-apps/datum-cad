// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_FilBuilder_C2.cxx`: two fillets at a vertex.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_blend::chfids::{
    ChFiDSCommonPoint, ChFiDSFaceInterference, ChFiDSRegul, ChFiDSStripe, ChFiDSSurfData, HStripe, HSurfData,
    State as ChFiDSState,
};
use occt_blend::chfikpart;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface, SurfaceAdaptor};
use occt_bspl::bsplclib;
use occt_convert::{geom2d_convert, ParameterisationType};
use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d, TrimmedCurve2d};
use occt_geom::CLProps;
use occt_geom::{GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, HCurve, SurfaceType};
use occt_gp::{Dir, Pnt2d, Vec2d};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{Edge, Face, Orientation, Vertex};
use occt_topopebrep::ds::{Curve as DSCurve, DataStructure};
use occt_topopebrep::Handle;

use super::builder::{end_on_surf, spine_of, surf_data_at, surface_in_ds};
use super::builder_0::{
    build_pcurve_vec, compute_arete, compute_pcurv_geom, fil_curve_in_ds, index_of_surf_data, index_point_in_ds,
    is_in_front, mkbound_curve, mkbound_geom, mkbound_points_curve, mkbound_vec2d, same_parameter, there,
};
use super::builder_2::edge_in_face;
use super::builder_c1::{add_to_shape, curve_in_ds, face_in_ds, remove_surf_data};
use super::ch_fi3d::{concave_side, next_side};
use super::Builder;
use crate::error::{Error, Result};
use crate::geom_fill::{Boundary, ConstrainedFilling};

/// `ToricRotule`, ChFi3d_FilBuilder_C2.cxx line 87: Test if it is a particular case of torus routine.
///
/// Three planes with two constant incident fillets of the same radius and the third face perpendicular to two others are
/// required. The radius comes back.
fn toric_rotule(
    fac: &BRepAdaptorSurface,
    s1: &BRepAdaptorSurface,
    s2: &BRepAdaptorSurface,
    c1: &HStripe,
    c2: &HStripe,
) -> Result<Option<f64>> {
    let tolesp = 1.0e-7;
    let (sp1, sp2) = (spine_of(c1)?.get(), spine_of(c2)?.get());
    let (Some(sp1), Some(sp2)) = (sp1.as_fil(), sp2.as_fil()) else {
        return Ok(None);
    };
    if !sp1.is_constant() || !sp2.is_constant() {
        return Ok(None);
    }
    if [fac, s1, s2].iter().any(|s| s.get_type() != SurfaceType::Plane) {
        return Ok(None);
    }
    let direction = |s: &BRepAdaptorSurface| -> Result<Dir> { Ok(*s.plane()?.position().direction()) };
    let (df, ds1, ds2) = (direction(fac)?, direction(s1)?, direction(s2)?);
    if df.dot(&ds1).abs() >= tolesp || df.dot(&ds2).abs() >= tolesp {
        return Ok(None);
    }
    let (r1, r2) = (sp1.radius()?, sp2.radius()?);
    Ok(((r1 - r2).abs() < tolesp).then_some(r1))
}

/// `RemoveSD`, ChFi3d_FilBuilder_C2.cxx line 123.
fn remove_sd(stripe: &HStripe, num1: i32, num2: i32) -> Result<()> {
    if stripe.get().set_of_surf_data().is_empty() {
        return Ok(());
    }
    remove_surf_data(stripe, num1, num2)
}

/// A stripe for a corner, with its one surface.
pub(crate) fn new_corner() -> (HStripe, HSurfData) {
    let corner = HStripe::new(ChFiDSStripe::new());
    let coin = HSurfData::new(ChFiDSSurfData::new());
    corner.change(|c| c.change_set_of_surf_data().push(coin.clone()));
    (corner, coin)
}

/// `ChFi3d_ComputePCurv` for the end of a fillet at a corner: the curve `c3d` between two points of the fillet, whose
/// curve on it goes into the stripe. The tolerance that is reached comes back.
pub(crate) fn end_curve_on_fillet(
    dstr: &DataStructure,
    c3d: &HCurve,
    points: [Pnt2d; 2],
    st: &HStripe,
    sd: &ChFiDSSurfData,
    isfirst: bool,
    range: (f64, f64),
    tol3d: f64,
    reverse: bool,
) -> Result<f64> {
    let mut pc = st.get().p_curve(isfirst).cloned();
    let mut tolr = 0.0;
    let surf = surface_in_ds(dstr, sd.surf())?;
    let [p1, p2] = &points;
    compute_pcurv_geom(c3d, p1, p2, &mut pc, &surf, range.0, range.1, tol3d, &mut tolr, reverse)?;
    st.change(|s| *s.change_p_curve(isfirst) = pc);
    Ok(tolr)
}

/// An end of the surface of a corner.
pub(crate) struct CornerEnd {
    pub c3d: HCurve,
    pub range: (f64, f64),
    pub tolreached: f64,
}

impl Builder {
    /// The curve at an end of a corner, `ChFi3d_ComputeArete` between its common points there. Its curve on the corner goes
    /// into the stripe. `c3d` stays when it finds none.
    pub(crate) fn corner_end(
        &self,
        dstr: &DataStructure,
        corner: &HStripe,
        coin: &HSurfData,
        first: bool,
        c3d: &mut Option<HCurve>,
    ) -> Result<CornerEnd> {
        let sd = coin.get();
        let pp1 = end_on_surf(sd.interference_on_s1(), first)?;
        let pp2 = end_on_surf(sd.interference_on_s2(), first)?;
        let mut pc = corner.get().p_curve(first).cloned();
        let (mut p1, mut p2, mut tolreached) = (0.0, 0.0, 0.0);
        compute_arete(
            sd.vertex(first, 1), &pp1, sd.vertex(first, 2), &pp2, &surface_in_ds(dstr, sd.surf())?, c3d, &mut pc, &mut p1,
            &mut p2, self.tolapp3d, self.tol2d, &mut tolreached, 0,
        )?;
        corner.change(|c| *c.change_p_curve(first) = pc);
        let c3d = there(c3d.clone(), "ChFi3d_ComputeArete")?;
        Ok(CornerEnd { c3d, range: (p1, p2), tolreached })
    }

    /// Stores the curve at an end of a corner in the data structure and in the stripe, with the indices of its points.
    /// `beside` is the surface at the other side of the curve, and whether that is a face. The index of the curve comes
    /// back.
    pub(crate) fn store_corner_end(
        &mut self,
        dstr: &DataStructure,
        corner: &HStripe,
        coin: &HSurfData,
        first: bool,
        end: &CornerEnd,
        points: [i32; 2],
        beside: (i32, bool),
    ) -> i32 {
        let icurv = dstr.add_curve(&mut DSCurve::new(Some(end.c3d.clone()), end.tolreached, false));
        self.note_corner_end(corner, coin, first, icurv, end.range, points, beside);
        icurv
    }

    /// The same for a curve that is in the data structure already.
    pub(crate) fn note_corner_end(
        &mut self,
        corner: &HStripe,
        coin: &HSurfData,
        first: bool,
        icurv: i32,
        range: (f64, f64),
        points: [i32; 2],
        beside: (i32, bool),
    ) {
        let mut regul = ChFiDSRegul::new();
        regul.set_curve(icurv);
        regul.set_s1(coin.get().surf(), false);
        regul.set_s2(beside.0, beside.1);
        self.my_regul.push(regul);
        corner.change(|c| {
            c.set_curve(icurv, first);
            c.set_parameters(first, range.0, range.1);
            c.set_index_point(points[0], first, 1);
            c.set_index_point(points[1], first, 2);
        });
    }

    /// Notes the surface that is made for a vertex, and its stripe.
    pub(crate) fn add_corner(&mut self, vtx: &Vertex, corner: HStripe, coin: &HSurfData) {
        let surf = coin.get().surf();
        match self.my_evi_map.change_seek(vtx) {
            Some(l) => l.push(surf),
            None => {
                self.my_evi_map.add(vtx, vec![surf]);
            }
        }
        self.my_list_stripe.push(corner);
    }

    /// `PerformMoreThreeCorner(Index, 2)`, after which the corner counts as done.
    fn more_three_corner_of_two(&mut self, index: i32) -> Result<()> {
        self.perform_more_three_corner(index, 2)?;
        self.done = true;
        Ok(())
    }

    /// `ChFi3d_FilBuilder::PerformTwoCorner`, ChFi3d_FilBuilder_C2.cxx line 143.
    pub fn fil_perform_two_corner(&mut self, index: i32) -> Result<()> {
        self.done = false;
        let vtx = self.my_v_data_map.find_key(index)?;
        let hds = self.hds();
        let dstr = hds.ds();
        // Necessary information on fillets is extracted
        //------------------------------------------------------
        let [st1, st2, ..] = self.my_v_data_map.find_from_index(index)? else {
            return Err(Error::NoSuchObject("PerformTwoCorner: not two stripes"));
        };
        let (st1, st2) = (st1.clone(), st2.clone());
        let (mut sens1, mut sens2) = (0, 0);
        let mut isd1 = index_of_surf_data(&vtx, &st1, &mut sens1)?;
        let mut isd2;
        if HStripe::is_same(&st1, &st2) {
            sens2 = -1;
            isd2 = st2.get().set_of_surf_data().len() as i32;
        } else {
            isd2 = index_of_surf_data(&vtx, &st2, &mut sens2)?;
        }

        // If two edges to rounded are tangent GeomPlate is called
        let dir1 = direction_at(&vtx, &st1, sens1)?;
        let dir2 = direction_at(&vtx, &st2, sens2)?;
        if dir1.angle(&dir2).abs() < PI / 180.0 {
            return self.more_three_corner_of_two(index);
        }

        let mut co = Facing::default();
        co.look(dstr, [&st1, &st2], [isd1, isd2], [sens1, sens2], &vtx)?;
        if !co.okvisavis {
            // one is not limited to the first or the last surfdata
            // to find the opposing data
            let nbsurf1 = st1.get().set_of_surf_data().len() as i32;
            let nbsurf2 = st2.get().set_of_surf_data().len() as i32;
            // The two surfaces at the vertex.
            let two = |nbsurf: i32, sens: i32| match nbsurf {
                1 => (1, 1),
                _ if sens == 1 => (1, 2),
                n => (n - 1, n),
            };
            let ((deb1, fin1), (deb2, fin2)) = (two(nbsurf1, sens1), two(nbsurf2, sens2));
            'search: for i1 in deb1..=fin1 {
                isd1 = i1;
                for i2 in deb2..=fin2 {
                    isd2 = i2;
                    co.look(dstr, [&st1, &st2], [isd1, isd2], [sens1, sens2], &vtx)?;
                    if co.okvisavis {
                        break 'search;
                    }
                }
            }
            if !co.okvisavis {
                return self.more_three_corner_of_two(index);
            }
            for (st, sens, isd, nbsurf, fin) in
                [(&st1, sens1, isd1, nbsurf1, fin1), (&st2, sens2, isd2, nbsurf2, fin2)]
            {
                if sens == 1 && isd != 1 {
                    remove_sd(st, 1, 1)?;
                }
                if sens != 1 && isd != nbsurf {
                    // The last one, `fin`. When both ends are those of one closed contour, it has moved forward by now;
                    // OCCT asks for a place behind the end then, which is the last one too.
                    let last = fin.min(st.get().set_of_surf_data().len() as i32);
                    remove_sd(st, last, last)?;
                }
            }
            isd1 = index_of_surf_data(&vtx, &st1, &mut sens1)?;
            isd2 = index_of_surf_data(&vtx, &st2, &mut sens2)?;
        }
        let side = |st: &HStripe, isd: i32, sens: i32, i: usize| -> Result<Side> {
            Ok(Side {
                st: st.clone(),
                sd: surf_data_at(st.get().set_of_surf_data(), isd)?,
                sens,
                i_fa_co: co.i_fa_co[i],
                u_int_pc: co.u_int_pc[i],
            })
        };
        let (s1, s2) = (side(&st1, isd1, sens1, 0)?, side(&st2, isd2, sens2, 1)?);

        // The concavities are analyzed and the opposite face and the
        // eventual intersection of 2 pcurves on this face are found.
        let stat1 = spine_of(&st1)?.get().status(s1.isfirst());
        let stat2 = spine_of(&st2)?.get().status(s2.isfirst());
        let c1biseau = stat1 == ChFiDSState::AllSame;
        let c1rotule = stat1 == ChFiDSState::OnSame && stat2 == ChFiDSState::OnSame;

        // It is checked if the fillets have a commonpoint on a common arc.
        // This edge is the pivot of the bevel or the knee.
        let (cp1, cp2) = (s1.cp(s1.i_fa_arc()), s2.cp(s2.i_fa_arc()));
        if !cp1.is_on_arc() {
            return self.more_three_corner_of_two(index);
        }
        let edge = cp1.arc()?.clone();
        let mut pivot = None;
        if cp2.is_on_arc() && edge.is_same(cp2.arc()?) {
            let curve = BRepAdaptorCurve::new(&edge)?;
            let par = [cp1.parameter_on_arc()?, cp2.parameter_on_arc()?];
            let sameparam = curve.d0(par[0])?.distance(&curve.d0(par[1])?) <= self.tolapp3d;
            pivot = Some(Pivot { edge, curve, par, sameparam });
        }
        let fa_co = BRepAdaptorSurface::new(&co.fa_co, true)?;
        let ff1 = face_in_ds(dstr, s1.sd.get().index(s1.i_fa_arc()))?;
        let ff2 = face_in_ds(dstr, s2.sd.get().index(s2.i_fa_arc()))?;
        if ff1.is_null() || ff2.is_null() {
            return self.more_three_corner_of_two(index);
        }
        let brs = [BRepAdaptorSurface::new(&ff1, true)?, BRepAdaptorSurface::new(&ff2, true)?];
        if let Some(pivot) = &pivot {
            let faces = self.my_ef_map.find_from_key(&pivot.edge)?;
            if [&ff1, &ff2].iter().any(|ff| !faces.iter().any(|f| ff.is_same(f))) {
                return self.more_three_corner_of_two(index);
            }
        }

        // bevel
        //------
        if c1biseau {
            self.done = self.perform_two_corner_by_inter(index)?;
            if !self.done {
                return self.more_three_corner_of_two(index);
            }
            return Ok(());
        }
        if c1rotule {
            let saved = [s1.saved(), s2.saved()];
            self.done = self.perform_two_corner_by_inter(index)?;
            if self.done {
                return Ok(());
            }
            for (s, saved) in [&s1, &s2].into_iter().zip(saved) {
                s.restore(saved);
            }
        }

        // new cornerdata is created
        //-------------------------------
        let (corner, coin) = new_corner();
        if co.same_side {
            self.turn_on_common_face(dstr, &corner, &coin, [&s1, &s2], &co.fa_co, &fa_co, &brs, pivot.as_ref())?;
        } else {
            // it is necessary to make difference with
            if !co.okinter_cc {
                return Err(Error::NotDone("TwoCorner : No intersection pc pc"));
            }
            let (sam, dif) = match (stat1, stat2) {
                (ChFiDSState::OnSame, ChFiDSState::OnDiff) => (&s1, &s2),
                (ChFiDSState::OnDiff, ChFiDSState::OnSame) => (&s2, &s1),
                _ => return Err(Error::NotDone("TwoCorner : Config unknown")),
            };
            self.close_inverted_corner(dstr, &corner, &coin, sam, dif)?;
        }
        self.add_corner(&vtx, corner, &coin);
        Ok(())
    }

    /// The part of `PerformTwoCorner` for two fillets of the same concavity: the corner turns around a point or an edge,
    /// from one fillet to the other, along their common face.
    fn turn_on_common_face(
        &mut self,
        dstr: &DataStructure,
        corner: &HStripe,
        coin: &HSurfData,
        [s1, s2]: [&Side; 2],
        common_face: &Face,
        fa_co: &BRepAdaptorSurface,
        brs: &[BRepAdaptorSurface; 2],
        pivot: Option<&Pivot>,
    ) -> Result<()> {
        let o_fa_co = common_face.orientation();
        // The face behind the pivot, when the corner has a line on it.
        let mut fa_piv = Face::default();
        let mut pctrans = Orientation::Forward;
        // The fillet whose common point does not lie on the pivot any more.
        let mut reset = None;

        if let Some(radius) = toric_rotule(fa_co, &brs[0], &brs[1], &s1.st, &s2.st)? {
            // Direct construction.
            // ---------------------
            let mut ori = o_fa_co;
            let mut off1 = brs[0].face().orientation();
            let ori_s = s1.st.get().orientation_on_s(s1.i_fa_co);
            let ori_sff1 = s1.st.get().orientation_on_s(s1.i_fa_arc());
            next_side(&mut ori, &mut off1, ori_s, ori_sff1, 1)?;
            let (mut op1, mut op2) = (Orientation::Forward, Orientation::Forward);
            if let Some(pivot) = pivot {
                concave_side(&brs[0], &brs[1], &pivot.edge, &mut op1, &mut op2)?;
            }
            self.done = coin.change(|coin| {
                chfikpart::compute_corner_rotule(
                    dstr, coin, &fa_co.to_surface(), &brs[0].to_surface(), &brs[1].to_surface(), o_fa_co, ori,
                    op1.reverse(), op2.reverse(), radius,
                )
            })?;
        } else {
            // Construction by filling remplissage
            // ----------------------------
            let (tol, tolang) = (self.tolapp3d, 2.0e-4);
            let bound = |s: &Side| {
                let u = s.u_arc();
                mkbound_geom(
                    &surface_in_ds(dstr, s.sd.get().surf())?, &s.on_surf(s.i_fa_co, u)?, &s.on_surf(s.i_fa_arc(), u)?,
                    tol, tolang, false,
                )
            };
            let (b1, b2) = (bound(s1)?, bound(s2)?);
            let mut p_curve_on_face = None;
            let on_common = |s: &Side| -> Result<(Pnt2d, Vec2d)> {
                let sd = s.sd.get();
                let pc = there(sd.interference(s.i_fa_co).p_curve_on_face(), "ChFiDS_FaceInterference::PCurveOnFace")?;
                let at = pc.d1(s.u_arc())?;
                Ok((at.p, at.d1))
            };
            let ((p2dfac1, v2dfac1), (p2dfac2, v2dfac2)) = (on_common(s1)?, on_common(s2)?);
            let h_fa_co = fa_co.to_surface();
            let bfac = mkbound_vec2d(
                &h_fa_co, &mut p_curve_on_face, s1.sens, &p2dfac1, &v2dfac1, s2.sens, &p2dfac2, &v2dfac2, tol, tolang,
            )?;
            let mut fil = ConstrainedFilling::new(8, 20);
            let mut p_curve_on_piv = None;
            let mut h_fa_piv = h_fa_co.clone();
            if pivot.is_some_and(|p| p.sameparam) {
                fil.init3(&bfac, &b2, &b1, true)?;
            } else {
                let pivot = there(pivot, "PerformTwoCorner: no pivot")?;
                let (from, to) = (f64::min(pivot.par[0], pivot.par[1]), f64::max(pivot.par[0], pivot.par[1]));
                let h_piv_trim = pivot.curve.trim(from, to, self.tolesp)?;
                let bpiv = Handle::new(Boundary::simple(h_piv_trim.into(), tol, tolang));
                fil.init4(&bfac, &b2, &bpiv, &b1, true)?;
                let d_arc = pivot.curve.d1(pivot.par[0])?.d1;
                let b1 = b1.get();
                let (_, dcf) = b1.d1(b1.bounds()?.1)?;
                let pivotverslebas = d_arc.dot(&dcf) <= 0.0;
                let pcfalenvers = pivot.par[0] > pivot.par[1];
                let behind = usize::from(pivotverslebas != pcfalenvers);
                fa_piv = brs[behind].face().oriented(Orientation::Forward);
                h_fa_piv = brs[behind].to_surface();
                reset = Some([s1, s2][behind]);
                if let Some(e) = edge_in_face(&pivot.edge, &fa_piv)? {
                    pctrans = e.orientation();
                }
                let mut pc = piece_of_pivot(&pivot.edge, &fa_piv, from, to, self.tol2d)?;
                if pcfalenvers {
                    pc.reverse();
                    pctrans = pctrans.reverse();
                }
                p_curve_on_piv = Some(Arc::new(Curve2d::BSpline(pc)));
            }
            self.done = self.complete_data_of_surface(
                &mut coin.clone(), &fil.surface()?, &h_fa_co, p_curve_on_face.as_ref(), &h_fa_piv,
                p_curve_on_piv.as_ref(), o_fa_co, true, false, false, false, false,
            )?;
        }
        if !self.done {
            return Ok(());
        }

        // Update 3 CornerData and the DS
        // ----------------------------------------
        if let Some(s) = reset {
            s.sd.change(|d| {
                let cp = d.change_vertex(s.isfirst(), s.i_fa_arc());
                let (pjyl, tolsav) = (*cp.point(), cp.tolerance());
                cp.reset();
                cp.set_point(pjyl);
                cp.set_tolerance(tolsav);
            });
        }
        let (cp1, cp2) = (s1.cp(s1.i_fa_arc()), s2.cp(s2.i_fa_arc()));
        coin.change(|c| {
            *c.change_vertex_first_on_s2() = cp1;
            *c.change_vertex_last_on_s2() = cp2;
        });
        let sameparam = pivot.is_some_and(|p| p.sameparam);

        // the corner to start,
        // -----------------------
        let point = |first: bool, on_s: i32| index_point_in_ds(coin.get().vertex(first, on_s), dstr);
        let (if1, if2, il1) = (point(true, 1)?, point(true, 2)?, point(false, 1)?);
        let il2 = if sameparam { if2 } else { point(false, 2)? };
        let mut c3d = None;
        let mut deb = self.corner_end(dstr, corner, coin, true, &mut c3d)?;
        // The C++ takes the range of the first curve for the second fillet too.
        let on_fillet = |s: &Side, end: &CornerEnd| {
            let u = s.u_arc();
            let points = [s.on_surf(s.i_fa_co, u)?, s.on_surf(s.i_fa_arc(), u)?];
            end_curve_on_fillet(
                dstr, &end.c3d, points, &s.st, &s.sd.get(), s.isfirst(), deb.range, self.tolapp3d, false,
            )
        };
        let tolr1 = on_fillet(s1, &deb)?;
        let mut fin = self.corner_end(dstr, corner, coin, false, &mut c3d)?;
        let tolr2 = on_fillet(s2, &fin)?;
        deb.tolreached = f64::max(deb.tolreached, tolr1);
        fin.tolreached = f64::max(fin.tolreached, tolr2);
        let icf = self.store_corner_end(dstr, corner, coin, true, &deb, [if1, if2], (s1.sd.get().surf(), false));
        let icl = self.store_corner_end(dstr, corner, coin, false, &fin, [il1, il2], (s2.sd.get().surf(), false));

        let i_common = dstr.add_shape(common_face);
        let i_piv = if sameparam { 0 } else { dstr.add_shape(&fa_piv) };
        coin.change(|c| {
            c.change_index_of_s1(i_common);
            c.change_index_of_s2(i_piv);
            if !sameparam {
                c.change_interference_on_s2().set_transition(pctrans);
            }
        });
        corner.change(|c| c.set_solid_index(s1.st.get().solid_index()));

        // then the starting Stripe, then the end Stripe
        // ------------------------
        for (s, first, icurv, end, points) in [(s1, true, icf, &deb, [if1, if2]), (s2, false, icl, &fin, [il1, il2])] {
            let u = s.u_arc();
            s.end_with(icurv, end.range, points, [coin.get().vertex(first, 1), coin.get().vertex(first, 2)]);
            s.sd.change(|d| d.change_interference(s.i_fa_co).set_parameter(u, s.isfirst()));
            if s.i_fa_co == 2 {
                s.st.change(|st| st.set_orientation_curve(Orientation::Reversed, s.isfirst()));
            }
        }
        Ok(())
    }

    /// The part of `PerformTwoCorner` for a fillet (`sam`) that ends at one of the other concavity (`dif`): a filling
    /// between both and the face that the second one ends at.
    fn close_inverted_corner(
        &mut self,
        dstr: &DataStructure,
        corner: &HStripe,
        coin: &HSurfData,
        sam: &Side,
        dif: &Side,
    ) -> Result<()> {
        let (ifacosam, ifaopsam) = (sam.i_fa_co, sam.i_fa_arc());
        let (ifacodif, ifaopdif) = (dif.i_fa_co, dif.i_fa_arc());
        let (uintpcsam, uintpcdif) = (sam.u_int_pc, dif.u_int_pc);
        // It is checked if surface ondiff has a point on arc from the side opposed
        // to the common face and if this arc is connected to the base face
        // opposed to common face of the surface onsame.
        let cpopdif = dif.cp(ifaopdif);
        if !cpopdif.is_on_arc() {
            return Err(Error::NotDone("TwoCorner : No point on restriction on surface OnDiff"));
        }
        let arcopdif: &Edge = cpopdif.arc()?;
        let i_fopsam = sam.sd.get().index(ifaopsam);
        let fopsam = face_in_ds(dstr, i_fopsam)?;
        if edge_in_face(arcopdif, &fopsam)?.is_none() {
            return Err(Error::NotDone("TwoCorner : No common face to loop the contour"));
        }
        let (tol, tolang) = (self.tolapp3d, 2.0e-4);
        let adaptor = |s: &Side| -> Result<SurfaceAdaptor> {
            Ok(GeomAdaptorSurface::new(&surface_in_ds(dstr, s.sd.get().surf())?)?.into())
        };
        let (ppopsam, ppcosam) = (sam.on_surf(ifaopsam, uintpcsam)?, sam.on_surf(ifacosam, uintpcsam)?);
        let hsurfsam = adaptor(sam)?;
        let mut pcsurfsam = None;
        let bsam = mkbound_points_curve(&hsurfsam, &mut pcsurfsam, &ppopsam, &ppcosam, tol, tolang, false)?;
        let (ppopdif, ppcodif) = (dif.on_surf(ifaopdif, dif.u_arc())?, dif.on_surf(ifacodif, uintpcdif)?);
        let hsurfdif = adaptor(dif)?;
        let mut pcsurfdif = None;
        let bdif = mkbound_points_curve(&hsurfdif, &mut pcsurfdif, &ppcodif, &ppopdif, tol, tolang, false)?;

        let ppfacsam;
        let v_vfacsam;
        {
            let sd = sam.sd.get();
            let fi = sd.interference(ifaopsam);
            ppfacsam = there(fi.p_curve_on_face(), "ChFiDS_FaceInterference::PCurveOnFace")?.d0(uintpcsam)?;
            v_vfacsam = curve_in_ds(dstr, fi.line_index())?.d1(uintpcsam)?.d1;
        }
        let par_on_arc = cpopdif.parameter_on_arc()?;
        let mut ppfacdif = BRepAdaptorCurve2d::new(arcopdif, &fopsam)?.adaptor().d0(par_on_arc)?;
        let sur_fopsam = BRepAdaptorSurface::new(&fopsam, true)?;
        if sur_fopsam.is_u_closed() {
            let uperiod = sur_fopsam.last_u_parameter() - sur_fopsam.first_u_parameter();
            if (ppfacsam.x() - ppfacdif.x()).abs() > uperiod / 2.0 {
                let shift = if ppfacdif.x() < ppfacsam.x() { uperiod } else { -uperiod };
                ppfacdif.set_x(ppfacdif.x() + shift);
            }
        }
        let v_vfacdif = BRepAdaptorCurve::new(arcopdif)?.d1(par_on_arc)?.d1;
        let hbr_fopsam = BRepAdaptorSurface::new(&fopsam, false)?.to_surface();
        let mut pc_fopsam = build_pcurve_vec(&hbr_fopsam, &ppfacsam, &v_vfacsam, &ppfacdif, &v_vfacdif, true)?;
        let bfac = mkbound_curve(&hbr_fopsam, there(pc_fopsam.as_ref(), "ChFi3d_BuildPCurve")?, tol, tolang, false)?;
        let mut fil = ConstrainedFilling::new(8, 20);
        fil.init3(&bsam, &bdif, &bfac, true)?;
        let osurfsam = sam.sd.get().orientation();
        self.done = self.complete_data_of_surface(
            &mut coin.clone(), &fil.surface()?, &hsurfsam, pcsurfsam.as_ref(), &hbr_fopsam, None, osurfsam, true, false,
            false, false, false,
        )?;
        if !self.done {
            return Err(Error::NotDone("concavites inverted : fail"));
        }

        // Update 3 CornerData and the DS
        // ----------------------------------------
        // the corner to start,
        // -----------------------
        coin.change(|c| {
            *c.change_vertex_last_on_s2() = cpopdif.clone();
            *c.change_vertex_first_on_s2() = cpopdif.clone();
        });
        let point = |first: bool, on_s: i32| index_point_in_ds(coin.get().vertex(first, on_s), dstr);
        let (if1, if2, il1) = (point(true, 1)?, point(true, 2)?, point(false, 1)?);
        let il2 = if2;

        // Gives a curve on a surface the parameters of the curve at an end of the corner.
        let fit = |end: &mut CornerEnd, pc: &mut Option<HCurve2d>, s: &SurfaceAdaptor| -> Result<()> {
            let mut tolr = 0.0;
            same_parameter(&GeomAdaptorCurve::new(&end.c3d)?.into(), pc, s, tol, &mut tolr)?;
            end.tolreached = f64::max(end.tolreached, tolr);
            Ok(())
        };
        let mut c3d = None;
        let mut deb = self.corner_end(dstr, corner, coin, true, &mut c3d)?;
        fit(&mut deb, &mut pc_fopsam, &hbr_fopsam)?;
        let icf = self.store_corner_end(dstr, corner, coin, true, &deb, [if1, if2], (i_fopsam, true));
        // place the pcurve on face in the DS
        let mut opc_fopsam = sam.sd.get().interference(ifaopsam).transition();
        if sam.isfirst() {
            opc_fopsam = opc_fopsam.reverse();
        }
        add_to_shape(dstr, i_fopsam, fil_curve_in_ds(icf, i_fopsam, pc_fopsam.as_ref(), opc_fopsam)?)?;

        let mut fin = self.corner_end(dstr, corner, coin, false, &mut c3d)?;
        fit(&mut fin, &mut pcsurfdif, &hsurfdif)?;
        let icl = self.store_corner_end(dstr, corner, coin, false, &fin, [il1, il2], (dif.sd.get().surf(), false));

        coin.change(|c| {
            c.change_index_of_s1(-sam.sd.get().surf());
            c.change_index_of_s2(0);
        });
        corner.change(|c| c.set_solid_index(sam.st.get().solid_index()));

        // then Stripe OnSame
        // ---------------------
        let c = coin.get();
        let intcoin1 = c.interference_on_s1();
        let isfirst = sam.isfirst();
        sam.st.change(|st| {
            st.set_curve(intcoin1.line_index(), isfirst);
            st.in_ds(isfirst, 1); // filDS already works from the corner.
            *st.change_p_curve(isfirst) = intcoin1.p_curve_on_face().cloned();
            st.set_index_point(if1, isfirst, ifaopsam);
            st.set_index_point(il1, isfirst, ifacosam);
            st.set_parameters(isfirst, intcoin1.first_parameter(), intcoin1.last_parameter());
            if ifaopsam == 2 {
                st.set_orientation_curve(Orientation::Reversed, isfirst);
            }
        });
        sam.sd.change(|sd| {
            *sd.change_vertex(isfirst, ifaopsam) = c.vertex_first_on_s1().clone();
            *sd.change_vertex(isfirst, ifacosam) = c.vertex_last_on_s1().clone();
            sd.change_interference_on_s1().set_parameter(uintpcsam, isfirst);
            sd.change_interference_on_s2().set_parameter(uintpcsam, isfirst);
        });

        // then Stripe OnDiff
        // ---------------------
        dif.end_with(icl, fin.range, [il1, il2], [c.vertex_last_on_s1(), c.vertex_last_on_s2()]);
        let isfirst = dif.isfirst();
        dif.st.change(|st| {
            *st.change_p_curve(isfirst) = pcsurfdif;
            if ifaopdif == 1 {
                st.set_orientation_curve(Orientation::Reversed, isfirst);
            }
        });
        dif.sd.change(|sd| sd.change_interference(ifacodif).set_parameter(uintpcdif, isfirst));
        Ok(())
    }
}

/// The direction in which the edge of a spine leaves the vertex.
fn direction_at(vtx: &Vertex, st: &HStripe, sens: i32) -> Result<Dir> {
    let spine = spine_of(st)?.get();
    let e = spine.edges(if sens == 1 { 1 } else { spine.nb_edges() })?;
    let par = brep_tool::parameter(vtx, e)?;
    let dir = CLProps::at(&BRepAdaptorCurve::new(e)?, par, 1, 1.0e-4)?.tangent()?;
    Ok(if sens == -1 { dir.reversed() } else { dir })
}

/// The piece of the pivot between two parameters, as a B-spline curve on a face whose parameter goes from 0 to 1.
fn piece_of_pivot(pivot: &Edge, face: &Face, from: f64, to: f64, tol2d: f64) -> Result<BSplineCurve2d> {
    let pcpivot = BRepAdaptorCurve2d::new(pivot, face)?;
    let pc = there(pcpivot.adaptor().curve(), "BRepAdaptor_Curve2d::Curve")?;
    let mut piece = match &**pc {
        Curve2d::BSpline(b) => geom2d_convert::split_bspline_curve_params(b, from, to, tol2d, true)?,
        _ => {
            let trc = TrimmedCurve2d::new(pc.clone(), from, to, true, true)?;
            geom2d_convert::curve_to_bspline_curve(&trc.into(), ParameterisationType::TgtThetaOver2)?
        }
    };
    let mut kk = piece.knots().to_vec();
    bsplclib::reparametrize(0.0, 1.0, &mut kk);
    piece.set_knots(&kk)?;
    Ok(piece)
}

/// What `ChFi3d_IsInFront` says about two surfaces of two stripes.
#[derive(Default)]
struct Facing {
    okinter_cc: bool,
    okvisavis: bool,
    same_side: bool,
    fa_co: Face,
    i_fa_co: [i32; 2],
    u_int_pc: [f64; 2],
}

impl Facing {
    fn look(&mut self, dstr: &DataStructure, st: [&HStripe; 2], isd: [i32; 2], sens: [i32; 2], vtx: &Vertex) -> Result<()> {
        let ([u1, u2], [i1, i2]) = (&mut self.u_int_pc, &mut self.i_fa_co);
        self.okinter_cc = is_in_front(
            dstr, st[0], st[1], isd[0], isd[1], sens[0], sens[1], u1, u2, &mut self.fa_co, &mut self.same_side, i1, i2,
            &mut self.okvisavis, vtx, true, false,
        )?;
        Ok(())
    }
}

/// The edge that both fillets end at.
struct Pivot {
    edge: Edge,
    curve: BRepAdaptorCurve,
    /// Where they end.
    par: [f64; 2],
    /// Is that one point?
    sameparam: bool,
}

/// One of the two fillets, at its end at the vertex.
struct Side {
    st: HStripe,
    sd: HSurfData,
    sens: i32,
    /// `IFaCo`, the side of it at the common face, and where the line there meets that of the other fillet.
    i_fa_co: i32,
    u_int_pc: f64,
}

type SavedSide = ([ChFiDSCommonPoint; 2], [ChFiDSFaceInterference; 2]);

impl Side {
    fn isfirst(&self) -> bool {
        self.sens == 1
    }

    /// `IFaArc`, the other side.
    fn i_fa_arc(&self) -> i32 {
        3 - self.i_fa_co
    }

    fn cp(&self, on_s: i32) -> ChFiDSCommonPoint {
        self.sd.get().vertex(self.isfirst(), on_s).clone()
    }

    /// Where the line on the other side ends.
    fn u_arc(&self) -> f64 {
        self.sd.get().interference(self.i_fa_arc()).parameter(self.isfirst())
    }

    /// The point of a line on the surface of the fillet.
    fn on_surf(&self, on_s: i32, u: f64) -> Result<Pnt2d> {
        let sd = self.sd.get();
        Ok(there(sd.interference(on_s).p_curve_on_surf(), "ChFiDS_FaceInterference::PCurveOnSurf")?.value(u)?)
    }

    fn saved(&self) -> SavedSide {
        let sd = self.sd.get();
        ([self.cp(1), self.cp(2)], [sd.interference_on_s1().clone(), sd.interference_on_s2().clone()])
    }

    fn restore(&self, ([cp1, cp2], [fi1, fi2]): SavedSide) {
        let isfirst = self.isfirst();
        self.sd.change(|d| {
            *d.change_vertex(isfirst, 1) = cp1;
            *d.change_vertex(isfirst, 2) = cp2;
            *d.change_interference_on_s1() = fi1;
            *d.change_interference_on_s2() = fi2;
        });
    }

    /// Ends the fillet with a curve of the data structure. `points` and `cp` are those on the common face and on the other
    /// side.
    fn end_with(&self, icurv: i32, range: (f64, f64), points: [i32; 2], cp: [&ChFiDSCommonPoint; 2]) {
        let isfirst = self.isfirst();
        self.st.change(|st| {
            st.set_curve(icurv, isfirst);
            st.set_index_point(points[0], isfirst, self.i_fa_co);
            st.set_index_point(points[1], isfirst, self.i_fa_arc());
            st.set_parameters(isfirst, range.0, range.1);
        });
        let cp = cp.map(ChFiDSCommonPoint::clone);
        self.sd.change(|d| {
            let [on_co, on_arc] = cp;
            *d.change_vertex(isfirst, self.i_fa_co) = on_co;
            *d.change_vertex(isfirst, self.i_fa_arc()) = on_arc;
        });
    }
}
