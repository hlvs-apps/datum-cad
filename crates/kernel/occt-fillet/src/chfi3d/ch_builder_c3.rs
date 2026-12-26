// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_ChBuilder_C3.cxx`: three chamfers at a vertex.

use std::sync::Arc;

use occt_blend::chfids::{ChFiDSFaceInterference, HStripe, HSurfData};
use occt_blend::chfikpart::{index_curve_in_ds, index_surface_in_ds};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, Plane};
use occt_geomint::IntSS;
use occt_gp::{precision, Ax3, Pnt, Pnt2d, Vec3};
use occt_topo::Orientation;
use occt_topopebrep::ds::{Curve as DSCurve, DataStructure};

use super::builder::surface_in_ds;
use super::builder_0::{
    boite, bound_surf as chfi3d_bound_surf, compute_curves, compute_pcurv_uv, computes_int_pc_point, index_point_in_ds,
    is_in_front, mkbound_geom, mkbound_points_curve, parameters, project_pcurv, projected, search_pivot, there, trim_curve,
};
use super::builder_c1::curve_in_ds;
use super::fil_builder::failure;
use super::fil_builder_c2::new_corner;
use super::fil_builder_c3::ThreeCorner;
use super::{unchecked, Builder};
use crate::error::{Error, Result};
use crate::geom_fill::ConstrainedFilling;

/// `CoPlanar`, ChFi3d_ChBuilder_C3.cxx line 64: do four points lie in a plane? The distance of `pnt_d` from the plane
/// through the three others tells.
pub(crate) fn co_planar(pnt_a: &Pnt, pnt_b: &Pnt, pnt_c: &Pnt, pnt_d: &Pnt) -> bool {
    let vec_ab = Vec3::from_points(pnt_a, pnt_b);
    let vec_ac = Vec3::from_points(pnt_a, pnt_c);
    let vec_ad = Vec3::from_points(pnt_a, pnt_d);

    let nor2_ab = vec_ab.square_magnitude();
    let nor2_ac = vec_ac.square_magnitude();
    let pro_ab_ac = vec_ab.dot(&vec_ac);

    let alpha = nor2_ab * nor2_ac - pro_ab_ac * pro_ab_ac;
    if alpha < precision::confusion() {
        return true;
    }

    let pro_ab_ad = vec_ab.dot(&vec_ad);
    let pro_ac_ad = vec_ac.dot(&vec_ad);
    let alpha1 = pro_ab_ad * nor2_ac - pro_ab_ac * pro_ac_ad;
    let alpha2 = pro_ac_ad * nor2_ab - pro_ab_ac * pro_ab_ad;
    let vec_dabc =
        vec_ab.multiplied(alpha1).added(&vec_ac.multiplied(alpha2)).subtracted(&vec_ad.multiplied(alpha));

    vec_dabc.magnitude() / alpha < precision::confusion()
}

/// `BoundSurf`, ChFi3d_ChBuilder_C3.cxx line 96: the surface cut a fifth beside two points of its parameters, so that it
/// can be crossed with others.
pub(crate) fn bound_surf(s: &HSurface, pdeb: &Pnt2d, pfin: &Pnt2d) -> Result<GeomAdaptorSurface> {
    let (uuu1, uuu2, vvv1, vvv2) = s.bounds();
    let (mut uu1, mut uu2, mut vv1, mut vv2) = (0.0, 0.0, 0.0, 0.0);
    boite(pdeb, pfin, &mut uu1, &mut uu2, &mut vv1, &mut vv2)?;
    let step = f64::max(uu2 - uu1, vv2 - vv1) * 0.2;
    Ok(GeomAdaptorSurface::with_bounds(
        s,
        f64::max(uu1 - step, uuu1),
        f64::min(uu2 + step, uuu2),
        f64::max(vv1 - step, vvv1),
        f64::min(vv2 + step, vvv2),
        0.0,
        0.0,
    )?)
}

/// `ComputeIntersection`, ChFi3d_ChBuilder_C3.cxx line 131: the curve between one of the three chamfers, `sd`, and the
/// surface of the corner, `sd_coin`, with its curves `pc1` and `pc2` on them. The ends `pdeb` and `pfin` and their
/// parameters on `sd` are known. `derudeb` and `dervdeb` are the derivatives of `sd` at `pdeb`, and `ptcoindeb` the
/// parameters of `pdeb` on the corner.
pub(crate) fn compute_intersection(
    dstr: &DataStructure,
    sd: &HSurfData,
    sd_coin: &HSurfData,
    pdeb: &Pnt,
    p2ddeb: &Pnt2d,
    pfin: &Pnt,
    p2dfin: &Pnt2d,
    gc: &mut Option<HCurve>,
    pc1: &mut Option<HCurve2d>,
    pc2: &mut Option<HCurve2d>,
    derudeb: &mut Vec3,
    dervdeb: &mut Vec3,
    ptcoindeb: &mut Pnt2d,
    tol3d: f64,
    tol2d: f64,
    tolreached: &mut f64,
) -> Result<bool> {
    // take the surface of the pivot SurfData and trim it to allow
    // the intersection computation if it's an analytic surface
    let hs1 = chfi3d_bound_surf(dstr, sd, 1, 2)?;

    let gpl = surface_in_ds(dstr, sd_coin.get().surf())?;
    let g_sd = surface_in_ds(dstr, sd.get().surf())?;

    // compute pardeb
    let d = g_sd.d1(p2ddeb.x(), p2ddeb.y())?;
    (*derudeb, *dervdeb) = (d.d1u, d.d1v);
    let (mut u, mut v) = (0.0, 0.0);
    parameters(&gpl, pdeb, &mut u, &mut v)?;
    let pardeb = [p2ddeb.x(), p2ddeb.y(), u, v];
    ptcoindeb.set_coord(u, v);

    // compute parfin
    parameters(&gpl, pfin, &mut u, &mut v)?;
    let parfin = [p2dfin.x(), p2dfin.y(), u, v];
    let cpf2 = Pnt2d::new(u, v);

    // Trims the chamfer surface to allow the intersection computation
    let hs2 = bound_surf(&gpl, ptcoindeb, &cpf2)?;

    // compute the intersection curves and pcurves
    compute_curves(&hs1.into(), &hs2.into(), &pardeb, &parfin, gc, pc1, pc2, tol3d, tol2d, tolreached, true)
}

/// The curve between a chamfer and the plane of the corner, with its curves on both, the tolerance and the normal of the
/// chamfer at its start.
struct Crossing {
    gc: HCurve,
    pc1: Option<HCurve2d>,
    pc2: Option<HCurve2d>,
    tolreached: f64,
    normal: Vec3,
}

/// An end of the corner whose surface is a plane: the curve to the chamfer there in the data structure, and its curve on
/// that chamfer.
type PlaneEnd = (i32, Option<HCurve2d>);

impl Builder {
    /// `ChFi3d_ChBuilder::PerformThreeCorner`, ChFi3d_ChBuilder_C3.cxx line 202: the corner between three chamfers.
    ///
    /// The switch `issmooth` of the C++ is always off, and the borders that it makes are left out.
    pub fn ch_perform_three_corner(&mut self, jndex: i32) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();
        let vtx = self.my_v_data_map.find_key(jndex)?;
        let touching = self.repaired.then_some(self.tolapp3d);
        let mut c = ThreeCorner::new(dstr, &vtx, self.my_v_data_map.find_from_index(jndex)?, touching)?;

        // Analysis of the concavities of the 3 chamfers:
        //        - 2 are the same and 1 is the other way round.
        //        - 3 are the same
        let mut corner_all_same = false;
        let mut okinter = true;
        let turned = |k: usize| c.oksea[k] && !c.sameside[k];
        let pivot;
        if let Some(k) = [(0, 2, 1), (1, 2, 0), (2, 1, 0)].into_iter().find(|&(_, a, b)| turned(a) && turned(b)) {
            pivot = k.0;
            // the intersection of the pcurves is computed without keeping them to their common point
            if !c.oksea[pivot] {
                let (a, b) = [(1, 2), (0, 2), (0, 1)][pivot];
                let (mut p1, mut p2, mut jf1, mut jf2) = (c.p[a][b], c.p[b][a], c.jf[a][b], c.jf[b][a]);
                okinter = is_in_front(
                    dstr,
                    &c.cd[a],
                    &c.cd[b],
                    c.i[a][b],
                    c.i[b][a],
                    c.sens[a],
                    c.sens[b],
                    &mut p1,
                    &mut p2,
                    &mut c.face[pivot],
                    &mut c.sameside[pivot],
                    &mut jf1,
                    &mut jf2,
                    &mut false,
                    &vtx,
                    false,
                    true,
                )?;
                (c.p[a][b], c.p[b][a]) = (p1, p2);
                (c.jf[a][b], c.jf[b][a]) = (jf1, jf2);
            }
        } else if c.oksea == [true; 3] {
            // 3 concavities are the same. Without a pivot, any will do.
            pivot = usize::try_from(search_pivot(&mut c.sens, &c.p, self.tol2d)?).unwrap_or(0);
            corner_all_same = true;
        } else {
            return Err(failure("FD en vis a vis non trouvees"));
        }
        let (deb, fin) = ThreeCorner::beside(pivot);
        if !okinter {
            return Err(failure("Echec intersection PCurves OnCommonFace"));
        }

        // When the lines cross on different surfaces of the pivot, the walk would go over to another surface and make a
        // corner of 3 or 5 sides. The C++ does not do that.
        if c.i[pivot][deb] != c.i[pivot][fin] {
            return Err(Error::Domain("coin mutant non programme"));
        }
        // The same for a corner that goes over to another face.
        if c.oksea[pivot] && (c.i[deb][pivot] != c.i[deb][fin] || c.i[fin][pivot] != c.i[fin][deb]) {
            return Err(Error::Domain("coin sur plusieurs faces non programme"));
        }

        let fddeb = c.sd(deb, pivot)?;
        let fdfin = c.sd(fin, pivot)?;
        let fdpiv = c.sd(pivot, deb)?;

        let fac = BRepAdaptorSurface::new(&c.face[pivot], true)?;
        let surf = chfi3d_bound_surf(dstr, &fdpiv, c.jf[pivot][deb], c.jf[pivot][fin])?;

        // Creation of a new Stripe for the corner
        let (corner, coin) = new_corner();

        // To be safe, the crossings of the lines of the chamfers on their common faces are looked at once more.
        let mut p3d = [Pnt::default(); 4];
        p3d[fin] = meet(dstr, &mut c, [pivot, deb], [&fdpiv, &fddeb])?;
        p3d[deb] = meet(dstr, &mut c, [pivot, fin], [&fdpiv, &fdfin])?;
        let psom = meet(dstr, &mut c, [deb, fin], [&fddeb, &fdfin])?;

        // The ends of the corner
        //------------------------------------
        // c1triangle: only the 3 points where the 3 chamfers cross are needed
        // otherwise: there are the 2 points where fdpiv crosses fddeb and fdfin, and with them 2 others are made on the
        //            common face
        //
        // p2d[deb] and p2d[fin] lie on the surface of the chamfer fdpiv.
        // p2d[pivot], p2d[3] (the same if c1triangle) lie on the face at the end of the chamfer fdpiv
        let on_face = |sd: &HSurfData, on_s: i32, u: f64| -> Result<Pnt2d> {
            let sd = sd.get();
            Ok(there(sd.interference(on_s).p_curve_on_face(), "ChFiDS_FaceInterference::PCurveOnFace")?.value(u)?)
        };
        let mut p2d = [Pnt2d::default(); 4];
        p2d[pivot] = on_face(&fddeb, c.jf[deb][fin], c.p[deb][pivot])?;
        p2d[3] = on_face(&fdfin, c.jf[fin][deb], c.p[fin][pivot])?;
        p2d[fin] = ThreeCorner::on_surf(&fdpiv, c.jf[pivot][deb], c.p[pivot][deb])?;
        p2d[deb] = ThreeCorner::on_surf(&fdpiv, c.jf[pivot][fin], c.p[pivot][fin])?;

        let d = fac.d1(p2d[pivot].x(), p2d[pivot].y())?;
        p3d[pivot] = d.p;
        let norpl = d.d1u.crossed(&d.d1v);
        p3d[3] = fac.d0(p2d[3].x(), p2d[3].y())?;

        let mut dist_min = p3d[3].distance(&p3d[fin]);
        let dist_tmp = p3d[pivot].distance(&p3d[deb]);
        let dist_deb_fin = p3d[pivot].distance(&p3d[3]);
        if dist_tmp > dist_min {
            dist_min = dist_tmp;
        }

        // The notion of a triangle is taken widely, so that no crushed surfaces are made with two corners that lie near
        // to each other. Mind that this makes a threshold.
        let c1triangle = corner_all_same && dist_deb_fin < 0.3 * dist_min;
        if c1triangle {
            p3d[pivot] = psom;
        }

        // The surface that carries the corner
        //--------------------------------------
        // If c1triangle or the 4 points p3d lie in a plane, it is the plane through the first 3 p3d.
        // Otherwise the method GeomFill_ConstrainedFilling makes it.
        self.done = false;
        let c1plan = c1triangle || co_planar(&p3d[0], &p3d[1], &p3d[2], &p3d[3]);
        let mut plane_ends: Option<[PlaneEnd; 2]> = None;
        if c1plan {
            plane_ends = Some(self.plane_corner(
                dstr,
                &c,
                [pivot, deb, fin],
                [&fdpiv, &fddeb, &fdfin],
                &coin,
                &p3d,
                &p2d,
                &norpl,
                c1triangle,
            )?);
            self.done = true;
        } else {
            // The contour to fill is made of isos on deb and fin and of two pcurves that are computed on the pivot and
            // the opposite face. The borders of the corner are segments.
            let (tol, tolang) = (self.tolapp3d, 2.0e-4);
            let (fac, surf) = (fac.to_surface(), surf.clone().into());
            let (mut p_curve_on_face, mut p_curve_on_piv) = (None, None);
            let bfac = mkbound_points_curve(&fac, &mut p_curve_on_face, &p2d[pivot], &p2d[3], tol, tolang, false)?;
            let bpiv = mkbound_points_curve(&surf, &mut p_curve_on_piv, &p2d[fin], &p2d[deb], tol, tolang, false)?;
            // or the 4 borders are of the type "FreeBoundary"
            let across = |a: usize, b: usize, sd: &HSurfData| {
                let p1 = ThreeCorner::on_surf(sd, c.jf[a][pivot], c.p[a][pivot])?;
                let p2 = ThreeCorner::on_surf(sd, c.jf[a][b], c.p[a][pivot])?;
                mkbound_geom(&surface_in_ds(dstr, sd.get().surf())?, &p1, &p2, tol, tolang, true)
            };
            let (bdeb, bfin) = (across(deb, fin, &fddeb)?, across(fin, deb, &fdfin)?);
            let mut fil = ConstrainedFilling::new(8, 20);
            fil.init4(&bpiv, &bfin, &bfac, &bdeb, false)?;

            // back to the direction from the face to the surface: S1 = face, S2 = surf
            let surfcoin = fil.surface()?.v_reversed().into();
            let o_piv = fdpiv.get().orientation();
            self.done = self.complete_data_of_surface(
                &mut coin.clone(),
                &surfcoin,
                &fac,
                p_curve_on_face.as_ref(),
                &surf,
                p_curve_on_piv.as_ref(),
                o_piv,
                false,
                false,
                false,
                false,
                false,
            )?;
        }

        if self.done {
            self.store_three_chamfers(
                dstr,
                &c,
                [pivot, deb, fin],
                [&fdpiv, &fddeb, &fdfin],
                &corner,
                &coin,
                c1triangle,
                plane_ends.as_ref(),
            )?;
        }

        // The stripes are cut and the indices brought up to date.
        //----------------------------------------------------
        c.truncate(deb, pivot)?;
        c.truncate(fin, pivot)?;
        c.truncate(pivot, deb)?;
        let solid = c.cd[pivot].get().solid_index();
        corner.change(|s| s.set_solid_index(solid));
        self.add_corner(&vtx, corner, &coin);
        Ok(())
    }

    /// The part of `PerformThreeCorner` for a corner that is a plane: the plane, its curves with the three chamfers and
    /// with the face, and its place in the data structure. The curves at its two ends come back.
    fn plane_corner(
        &self,
        dstr: &DataStructure,
        c: &ThreeCorner,
        [pivot, deb, fin]: [usize; 3],
        [fdpiv, fddeb, fdfin]: [&HSurfData; 3],
        coin: &HSurfData,
        p3d: &[Pnt; 4],
        p2d: &[Pnt2d; 4],
        norpl: &Vec3,
        c1triangle: bool,
    ) -> Result<[PlaneEnd; 2]> {
        // the plane
        let v1 = Vec3::from_points(&p3d[pivot], &p3d[deb]);
        let v2 = Vec3::from_points(&p3d[pivot], &p3d[fin]);
        let ndir = unchecked::dir(&v1.crossed(&v2));
        let xdir = unchecked::dir(&Vec3::from_points(&p3d[fin], &p3d[deb]));
        let mut plan_ax3 = Ax3::new(p3d[pivot], ndir, xdir)?;
        if plan_ax3.y_direction().dot(&unchecked::dir(&v1)) <= 0.0 {
            plan_ax3.y_reverse();
        }
        let plane = Plane::new(plan_ax3);
        coin.change(|d| d.change_surf(index_surface_in_ds(plane.clone().into(), dstr)));
        let gpl: HSurface = Arc::new(plane.into());

        // the orientation of the corner
        let mut norface = *norpl;
        if c.face[pivot].orientation() == Orientation::Reversed {
            norface.reverse();
        }
        let norcoin = Vec3::from_dir(&plan_ax3.x_direction().crossed(plan_ax3.y_direction())?);
        let or = if norcoin.dot(&norface) <= 0.0 { Orientation::Reversed } else { Orientation::Forward };
        coin.change(|d| *d.change_orientation() = or);

        // the intersections
        let cross = |sd: &HSurfData, from: (&Pnt, Pnt2d), to: (&Pnt, Pnt2d), what: &'static str| -> Result<Crossing> {
            let (mut gc, mut pc1, mut pc2, mut tolreached) = (None, None, None, 0.0);
            let (mut deru, mut derv) = (Vec3::default(), Vec3::default());
            if !compute_intersection(
                dstr,
                sd,
                coin,
                from.0,
                &from.1,
                to.0,
                &to.1,
                &mut gc,
                &mut pc1,
                &mut pc2,
                &mut deru,
                &mut derv,
                &mut Pnt2d::default(),
                self.tolapp3d,
                self.tol2d,
                &mut tolreached,
            )? {
                return Err(Error::NotDone(what));
            }
            Ok(Crossing { gc: there(gc, what)?, pc1, pc2, tolreached, normal: deru.crossed(&derv) })
        };
        let piv = cross(
            fdpiv,
            (&p3d[fin], p2d[fin]),
            (&p3d[deb], p2d[deb]),
            "echec calcul intersection coin-pivot",
        )?;

        // From the point on the face to that on the pivot.
        let p3dface = if c1triangle { &p3d[pivot] } else { &p3d[3] };
        let mut ends = [(0, None), (0, None)];
        for (end, (a, b, sd, from, to, what)) in ends.iter_mut().zip([
            (deb, fin, fddeb, &p3d[pivot], &p3d[fin], "echec calcul intersection coin-deb"),
            (fin, deb, fdfin, p3dface, &p3d[deb], "echec calcul intersection coin-face"),
        ]) {
            let par = if c1triangle { c.p[a][b] } else { c.p[a][pivot] };
            let p2d1 = ThreeCorner::on_surf(sd, c.jf[a][b], par)?;
            let p2d2 = ThreeCorner::on_surf(sd, c.jf[a][pivot], c.p[a][pivot])?;
            let x = cross(sd, (from, p2d1), (to, p2d2), what)?;
            *end = (dstr.add_curve(&mut DSCurve::new(Some(x.gc), x.tolreached, false)), x.pc1);
        }

        // !c1triangle: intersection of the corner with face[pivot]
        let mut on_face = None;
        if !c1triangle {
            let facebid = BRepAdaptorSurface::new(&c.face[pivot], true)?;
            let surfbid = there(facebid.geom_surface_transformed()?, "BRepAdaptor_Surface::GeomSurfaceTransformed")?;
            let mut inter = IntSS::new();
            inter.perform(&gpl, surfbid, precision::intersection(), true, false, false)?;
            if inter.is_done() && inter.nb_lines() == 1 {
                let mut gcface = None;
                trim_curve(inter.line(1)?, &p3d[pivot], p3dface, &mut gcface)?;
                let gcface = there(gcface, "ChFi3d_TrimCurve")?;
                let gac = GeomAdaptorCurve::new(&gcface)?.into();
                let gas = GeomAdaptorSurface::new(&gpl)?.into();
                let (mut facepc1, mut facepc2) = (None, None);
                project_pcurv(&gac, &facebid.to_surface(), &mut facepc1, self.tolapp3d, &mut 0.0)?;
                if self.repaired && facepc1.is_none() {
                    // OCCT leaves an edge on a spline face without its curve there.
                    facepc1 = projected(&gac, &facebid.to_surface(), self.tolapp3d, &mut 0.0)?;
                }
                project_pcurv(&gac, &gas, &mut facepc2, self.tolapp3d, &mut 0.0)?;
                on_face = Some((gcface, facepc1, facepc2));
            }
        }

        // the data of the corner, from the face to the pivot
        let opposite = |cosine: f64| if cosine <= 0.0 { Orientation::Forward } else { Orientation::Reversed };
        let mut fi1 = ChFiDSFaceInterference::new();
        let trans = opposite(norcoin.dot(norpl));
        if c1triangle {
            fi1.set_interference(0, trans, None, None);
        } else {
            let (gcface, facepc1, facepc2) =
                there(on_face, "ChFi3d_ChBuilder::PerformThreeCorner: the corner does not cross the face")?;
            fi1.set_interference(index_curve_in_ds(Some((*gcface).clone()), dstr), trans, facepc1, facepc2);
            fi1.set_first_parameter(gcface.first_parameter());
            fi1.set_last_parameter(gcface.last_parameter());
        }
        let mut fi2 = ChFiDSFaceInterference::new();
        let trans = opposite(norcoin.dot(&piv.normal)).reverse();
        fi2.set_interference(index_curve_in_ds(Some((*piv.gc).clone()), dstr), trans, piv.pc1, piv.pc2);
        fi2.set_first_parameter(piv.gc.first_parameter());
        fi2.set_last_parameter(piv.gc.last_parameter());
        coin.change(|d| {
            d.change_vertex_first_on_s1().set_point(p3d[pivot]);
            d.change_vertex_first_on_s2().set_point(p3d[fin]);
            d.change_vertex_last_on_s1().set_point(*p3dface);
            d.change_vertex_last_on_s2().set_point(p3d[deb]);
            *d.change_interference_on_s1() = fi1;
            *d.change_interference_on_s2() = fi2;
        });
        Ok(ends)
    }

    /// The part of `PerformThreeCorner` that brings the 4 stripes and the data structure up to date. `plane_ends` are the
    /// curves at the ends of a corner that is a plane.
    fn store_three_chamfers(
        &mut self,
        dstr: &DataStructure,
        c: &ThreeCorner,
        [pivot, deb, fin]: [usize; 3],
        [fdpiv, fddeb, fdfin]: [&HSurfData; 3],
        corner: &HStripe,
        coin: &HSurfData,
        c1triangle: bool,
        plane_ends: Option<&[PlaneEnd; 2]>,
    ) -> Result<()> {
        if c1triangle {
            coin.change(|d| *d.change_vertex_last_on_s1() = d.vertex_first_on_s1().clone());
        }
        let sd = coin.get();

        // first the corner,
        // -----------------------
        let point = |first: bool, on_s: i32| index_point_in_ds(sd.vertex(first, on_s), dstr);
        let (if1, if2) = (point(true, 1)?, point(true, 2)?);
        let il1 = if c1triangle { if1 } else { point(false, 1)? };
        let il2 = point(false, 2)?;
        let i_face = dstr.add_shape(&c.face[pivot]);
        coin.change(|d| {
            d.change_index_of_s1(i_face);
            d.change_index_of_s2(-fdpiv.get().surf());
        });

        let mut curves = [(0, (0.0, 0.0)); 2];
        let sides = [(true, fddeb, [if1, if2]), (false, fdfin, [il1, il2])];
        for (n, (first, beside, points)) in sides.into_iter().enumerate() {
            let beside = (beside.get().surf(), false);
            curves[n] = match plane_ends {
                Some(ends) => {
                    let icurv = ends[n].0;
                    let gc = curve_in_ds(dstr, icurv)?;
                    let range = (gc.first_parameter(), gc.last_parameter());
                    self.note_corner_end(corner, coin, first, icurv, range, points, beside);
                    (icurv, range)
                }
                None => {
                    let end = self.corner_end(dstr, corner, coin, first, &mut None)?;
                    (self.store_corner_end(dstr, corner, coin, first, &end, points, beside), end.range)
                }
            };
        }

        // then the stripe at the start and that at the end,
        // ----------------------------
        for (n, (a, b, fd, points)) in
            [(deb, fin, fddeb, [if1, if2]), (fin, deb, fdfin, [il1, il2])].into_iter().enumerate()
        {
            let at_start = n == 0;
            let isfirst = c.sens[a] == 1;
            let rev = c.jf[a][b] == 2;
            let (isurf1, isurf2) = if rev { (2, 1) } else { (1, 2) };
            let par = c.p[a][pivot];
            let par2 = if c1triangle { c.p[a][b] } else { par };
            let (icurv, (p1, p2)) = curves[n];
            let cd = &c.cd[a];
            cd.change(|s| {
                if rev {
                    s.set_orientation_curve(Orientation::Reversed, isfirst);
                }
                s.set_curve(icurv, isfirst);
                s.set_index_point(points[0], isfirst, isurf1);
                s.set_index_point(points[1], isfirst, isurf2);
                s.set_parameters(isfirst, p1, p2);
            });
            fd.change(|d| {
                *d.change_vertex(isfirst, isurf1) = sd.vertex(at_start, 1).clone();
                *d.change_vertex(isfirst, isurf2) = sd.vertex(at_start, 2).clone();
                d.change_interference(isurf1).set_parameter(par2, isfirst);
                d.change_interference(isurf2).set_parameter(par, isfirst);
            });
            let pc = match plane_ends {
                Some(ends) => ends[n].1.clone(),
                None => {
                    let (pp1, pp2) = (ThreeCorner::on_surf(fd, 1, par)?, ThreeCorner::on_surf(fd, 2, par)?);
                    let mut pc = cd.get().p_curve(isfirst).cloned();
                    compute_pcurv_uv(&pp1, &pp2, &mut pc, p1, p2, rev)?;
                    pc
                }
            };
            cd.change(|s| *s.change_p_curve(isfirst) = pc);
        }

        // and at last the pivot.
        // ------------------
        let fi = coin.get().interference_on_s2().clone();
        let isfirst = c.sens[pivot] == 1;
        let rev = c.jf[pivot][deb] == 2;
        let (isurf1, isurf2) = if rev { (2, 1) } else { (1, 2) };
        c.cd[pivot].change(|s| {
            if rev {
                s.set_orientation_curve(Orientation::Reversed, isfirst);
            }
            s.set_curve(fi.line_index(), isfirst);
            *s.change_p_curve(isfirst) = fi.p_curve_on_face().cloned();
            s.set_index_point(if2, isfirst, isurf1);
            s.set_index_point(il2, isfirst, isurf2);
            s.set_parameters(isfirst, fi.first_parameter(), fi.last_parameter());
            s.in_ds(isfirst, 1); // filDS already does it from the corner.
        });
        fdpiv.change(|d| {
            *d.change_vertex(isfirst, isurf1) = sd.vertex_first_on_s2().clone();
            *d.change_vertex(isfirst, isurf2) = sd.vertex_last_on_s2().clone();
            d.change_interference(isurf1).set_parameter(c.p[pivot][deb], isfirst);
            d.change_interference(isurf2).set_parameter(c.p[pivot][fin], isfirst);
        });
        Ok(())
    }
}

/// `ChFi3d_ComputesIntPC` for the chamfers `a` and `b`: where their lines come nearest. The parameters are kept.
fn meet(
    dstr: &DataStructure,
    c: &mut ThreeCorner,
    [a, b]: [usize; 2],
    [sda, sdb]: [&HSurfData; 2],
) -> Result<Pnt> {
    let (sda, sdb) = (sda.get(), sdb.get());
    let whole = |i: i32| -> Result<GeomAdaptorSurface> { Ok(GeomAdaptorSurface::new(&surface_in_ds(dstr, i)?)?) };
    let (mut pa, mut pb, mut p) = (c.p[a][b], c.p[b][a], Pnt::default());
    computes_int_pc_point(
        sda.interference(c.jf[a][b]),
        sdb.interference(c.jf[b][a]),
        &whole(sda.surf())?,
        &whole(sdb.surf())?,
        &mut pa,
        &mut pb,
        &mut p,
    )?;
    (c.p[a][b], c.p[b][a]) = (pa, pb);
    Ok(p)
}
