// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_FilBuilder_C3.cxx`: three fillets at a vertex.
//!
//! `SearchPivot` and `SearchFD` of the C++ are copies of `ChFi3d_SearchPivot` and `ChFi3d_SearchFD`: the second one fills
//! its indices also when it finds nothing, and `PerformThreeCorner` does not look at them then.

use std::sync::Arc;

use occt_blend::blend::{BlendFuncInv, BlendFunction};
use occt_blend::blend_func::{BlendFuncConstRad, BlendFuncConstRadInv, BlendFuncEvolRad, BlendFuncEvolRadInv};
use occt_blend::chfids::{ChFiDSElSpine, HElSpine, HStripe, HSurfData};
use occt_blend::chfikpart;
use occt_bnd::BndBox;
use occt_brepadaptor::{BRepAdaptorSurface, SurfaceAdaptor};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{Curve2dD1, GeomAdaptorSurface, SurfaceType};
use occt_geomfill::law::{LawFunc, LawS};
use occt_gp::{precision, Dir, Pnt, Pnt2d, Vec3};
use occt_math::Vector;
use occt_topo::{Face, Orientation, Vertex};
use occt_topopebrep::ds::DataStructure;

use super::builder::{end_on_surf, surf_data_at, surface_in_ds};
use super::builder_0::{
    circular_spine, enlarge_box_by_surf_data, extr_spine_carac, index_of_surf_data, index_point_in_ds, is_in_front, mkbound_geom,
    mkbound_points_curve, mkbound_vec2d, same_parameter_geom, search_fd, search_pivot, set_point_tolerance, spine_curve,
    there, vertex_pnt,
};
use super::builder_c1::{curve_in_ds, remove_surf_data};
use super::ch_fi3d::next_side;
use super::fil_builder_c2::{end_curve_on_fillet, new_corner};
use super::touching::lines_touch;
use super::{unchecked, Builder};
use crate::brep_blend::{Domain, HDomain};
use crate::error::{Error, Result};
use crate::geom_fill::ConstrainedFilling;

/// `ToricCorner`, ChFi3d_FilBuilder_C3.cxx line 219: Test if this is a particular case of a torus corner (or spherical
/// limited by isos).
fn toric_corner(f: &Face, rd: f64, rf: f64, v: &Vec3) -> Result<bool> {
    if (rd - rf).abs() > precision::confusion() {
        return Ok(false);
    }
    let bs = BRepAdaptorSurface::new(f, true)?;
    if bs.get_type() != SurfaceType::Plane {
        return Ok(false);
    }
    let pln = bs.plane()?;
    let v = unchecked::dir(v);
    let along = |d: &Dir| d.dot(&v).abs() <= precision::confusion();
    Ok(along(pln.position().x_direction()) && along(pln.position().y_direction()))
}

/// The boxes of the four ends of the surface of a corner.
struct Boxes {
    boxes: [BndBox; 4],
    /// `c1pointu`: both ends on the face are one point.
    pointed: bool,
}

/// An end of the surface of a corner: at its start or not, on the face (1) or on the pivot (2).
type Place = (bool, i32);

impl Boxes {
    fn at(&self, (first, on_s): Place) -> usize {
        match (first, on_s) {
            (true, 1) => 0,
            (false, 1) => usize::from(!self.pointed),
            (true, _) => 2,
            (false, _) => 3,
        }
    }

    fn add(&mut self, place: Place, p: &Pnt) {
        let i = self.at(place);
        self.boxes[i].add_pnt(p);
    }

    /// `ChFi3d_EnlargeBox` with the boxes of two ends.
    fn enlarge(
        &mut self,
        dstr: &DataStructure,
        st: &HStripe,
        sd: &HSurfData,
        [p1, p2]: [Place; 2],
        isfirst: bool,
    ) -> Result<()> {
        let (i1, i2) = (self.at(p1), self.at(p2));
        let (mut b1, mut b2) = (self.boxes[i1].clone(), self.boxes[i2].clone());
        enlarge_box_by_surf_data(dstr, Some(st), sd, &mut b1, &mut b2, isfirst)?;
        self.boxes[i1] = b1;
        self.boxes[i2] = b2;
        Ok(())
    }
}

/// The three fillets or chamfers at a vertex and where their lines meet.
pub(crate) struct ThreeCorner {
    /// `CD`, `Index`, `sens`: the stripes, their surfaces at the vertex and their directions.
    pub cd: Vec<HStripe>,
    pub index: [i32; 3],
    pub sens: [i32; 3],
    /// `face[k]` is the common face of the two fillets that are not `k`.
    pub face: [Face; 3],
    pub sameside: [bool; 3],
    pub oksea: [bool; 3],
    /// `i[a][b]`, `p[a][b]`, `jf[a][b]`: the surface, the parameter and the side of fillet `a` where it meets fillet `b`.
    pub i: [[i32; 3]; 3],
    pub p: [[f64; 3]; 3],
    pub jf: [[i32; 3]; 3],
}

impl ThreeCorner {
    /// `touching`: lines on a common face that run in one direction meet where they are so near to each other, also when the
    /// intersection of curves finds no crossing, or one far from the vertex.
    pub fn new(dstr: &DataStructure, vtx: &Vertex, stripes: &[HStripe], touching: Option<f64>) -> Result<Self> {
        let cd = stripes.get(..3).ok_or(Error::NoSuchObject("PerformThreeCorner: not three stripes"))?.to_vec();
        let (mut index, mut sens) = ([0; 3], [0; 3]);
        for ii in 0..3 {
            index[ii] = index_of_surf_data(vtx, &cd[ii], &mut sens[ii])?;
        }
        // It is checked if one of CD is not present twice in which
        // case it is necessary to modify the return of IndexOfSurfData
        // that takes the first solution.
        let twice = [(0, 1), (1, 2), (0, 2)].into_iter().find(|&(a, b)| HStripe::is_same(&cd[a], &cd[b]));
        if let Some((_, b)) = twice {
            index[b] = cd[b].get().set_of_surf_data().len() as i32;
            sens[b] = -1;
        }
        let mut c = Self {
            cd,
            index,
            sens,
            face: Default::default(),
            sameside: [false; 3],
            oksea: [false; 3],
            i: [[0; 3]; 3],
            p: [[0.0; 3]; 3],
            jf: [[0; 3]; 3],
        };
        for (a, b, k) in [(0, 1, 2), (0, 2, 1), (1, 2, 0)] {
            let (mut i1, mut i2, mut p1, mut p2, mut jf1, mut jf2) = (0, 0, 0.0, 0.0, 0, 0);
            c.oksea[k] = search_fd(
                dstr, &c.cd[a], &c.cd[b], c.sens[a], c.sens[b], &mut i1, &mut i2, &mut p1, &mut p2, c.index[a],
                c.index[b], &mut c.face[k], &mut c.sameside[k], &mut jf1, &mut jf2,
            )?;
            if let Some(tol3d) = touching.filter(|_| i1 != 0 && i2 != 0) {
                let known = c.oksea[k].then_some([p1, p2]);
                if known.is_none() {
                    // The search went on after the first two surfaces with a common face: that face and the sides once more.
                    is_in_front(
                        dstr, &c.cd[a], &c.cd[b], i1, i2, c.sens[a], c.sens[b], &mut p1, &mut p2, &mut c.face[k],
                        &mut c.sameside[k], &mut jf1, &mut jf2, &mut false, vtx, false, false,
                    )?;
                }
                let line = |cd: &HStripe, i: i32, jf: i32| -> Result<_> {
                    let sd = surf_data_at(cd.get().set_of_surf_data(), i)?.get();
                    let fi = sd.interference(jf);
                    Ok((fi.p_curve_on_face().cloned(), [fi.first_parameter(), fi.last_parameter()]))
                };
                let (l1, l2) = (line(&c.cd[a], i1, jf1)?, line(&c.cd[b], i2, jf2)?);
                let lines = [(l1.0.as_ref(), l1.1), (l2.0.as_ref(), l2.1)];
                if let Some(on) = lines_touch(&c.face[k], &vertex_pnt(vtx)?, lines, known, tol3d)? {
                    c.oksea[k] = true;
                    [p1, p2] = on;
                }
            }
            (c.i[a][b], c.i[b][a]) = (i1, i2);
            (c.p[a][b], c.p[b][a]) = (p1, p2);
            (c.jf[a][b], c.jf[b][a]) = (jf1, jf2);
        }
        Ok(c)
    }

    /// The surface of fillet `a` where it meets fillet `b`.
    pub fn sd(&self, a: usize, b: usize) -> Result<HSurfData> {
        surf_data_at(self.cd[a].get().set_of_surf_data(), self.i[a][b])
    }

    /// The other fillets, `deb` and `fin`, beside a pivot.
    pub fn beside(pivot: usize) -> (usize, usize) {
        ((pivot + 1) % 3, (pivot + 2) % 3)
    }

    /// The point `u` of the line of the surface `sd` on the side `on_s`, on the fillet.
    pub fn on_surf(sd: &HSurfData, on_s: i32, u: f64) -> Result<Pnt2d> {
        let sd = sd.get();
        Ok(there(sd.interference(on_s).p_curve_on_surf(), "ChFiDS_FaceInterference::PCurveOnSurf")?.value(u)?)
    }

    /// The point where fillet `a` ends at the pivot, on the common face with fillet `b`, and the direction there.
    fn on_face(&self, a: usize, b: usize, pivot: usize) -> Result<Curve2dD1> {
        let sd = self.sd(a, pivot)?.get();
        let pc = there(
            sd.interference(self.jf[a][b]).p_curve_on_face(),
            "ChFiDS_FaceInterference::PCurveOnFace",
        )?;
        Ok(pc.d1(self.p[a][pivot])?)
    }

    /// `ChFi3d_ExtrSpineCarac` for fillet `a` where it meets fillet `b`.
    fn section(&self, dstr: &DataStructure, a: usize, b: usize, jf: i32) -> Result<Section> {
        let mut s = Section::default();
        extr_spine_carac(
            dstr, &self.cd[a], self.i[a][b], self.p[a][b], jf, self.sens[a], &mut s.p, &mut s.v, &mut s.r,
        )?;
        Ok(s)
    }

    /// The data corners are truncated and index is updated.
    pub fn truncate(&mut self, a: usize, b: usize) -> Result<()> {
        let (i, index) = (self.i[a][b], self.index[a]);
        if i < index {
            remove_surf_data(&self.cd[a], i + 1, index)?;
            self.index[a] = i;
        } else if i > index {
            remove_surf_data(&self.cd[a], index, i - 1)?;
            self.i[a][b] = index;
        }
        Ok(())
    }
}

/// A section of a fillet: its centre or a point of it, the direction of the spine there, and the radius.
#[derive(Clone, Copy, Default)]
struct Section {
    p: Pnt,
    v: Vec3,
    r: f64,
}

/// What the corner is made of: the face opposite of the pivot and the surface of the pivot, with the points where the
/// corner starts and ends on both.
struct Sides {
    fac: BRepAdaptorSurface,
    surf: GeomAdaptorSurface,
    pfac: [Curve2dD1; 2],
    psurf: [Pnt2d; 2],
    /// Which solution of the four a rolling ball between both has to take, and the orientations of both for it.
    choix: i32,
    or: [Orientation; 2],
}

impl Builder {
    /// `ChFi3d_FilBuilder::PerformThreeCorner`, ChFi3d_FilBuilder_C3.cxx line 241: Calculate fillet on a top with three
    /// edges incident carrying each edge.
    pub fn fil_perform_three_corner(&mut self, jndex: i32) -> Result<()> {
        let hds = self.hds();
        let dstr = hds.ds();
        let vtx = self.my_v_data_map.find_key(jndex)?;
        let touching = self.repaired.then_some(self.tolapp3d);
        let mut c = ThreeCorner::new(dstr, &vtx, self.my_v_data_map.find_from_index(jndex)?, touching)?;
        let (tol2d, tolapp3d) = (self.tol2d, self.tolapp3d);

        // Analyze concavities of 3 fillets :
        //        - 2 concavities identic and 1 inverted.
        //        - 3 concavities identic
        let turned = |k: usize| c.oksea[k] && !c.sameside[k];
        let mut pivdif = true;
        let mut c1pointu = false;
        let mut pivot;
        if let Some(k) = (0..3).find(|&k| turned((k + 1) % 3) && turned((k + 2) % 3)) {
            pivot = k;
        } else if c.oksea == [true; 3] {
            // 3 concavities identic.
            let Ok(k) = usize::try_from(search_pivot(&mut c.sens, &c.p, tol2d)?) else {
                return self.perform_more_three_corner(jndex, 3);
            };
            pivot = k;
            pivdif = false;
            c1pointu = (0..3).all(|a| (c.p[a][(a + 1) % 3] - c.p[a][(a + 2) % 3]).abs() <= tol2d);
        } else {
            return self.perform_more_three_corner(jndex, 3);
        }
        let (mut deb, mut fin) = ThreeCorner::beside(pivot);
        let base_face = |a: usize| -> Result<i32> { Ok(c.sd(a, pivot)?.get().index(3 - c.jf[a][pivot])) };
        if base_face(fin)? != base_face(deb)? || c.i[pivot][deb] != c.i[pivot][fin] {
            // several base faces, or surfdata on the pivot
            return self.perform_more_three_corner(jndex, 3);
        }

        let mut c1toric = false;
        let mut c1spheric = false;
        let mut filling = false;
        if c1pointu {
            let mut q = [Section::default(); 3];
            for ii in 0..3 {
                let jj = (ii + 1) % 3;
                q[jj] = c.section(dstr, jj, ii, 1)?;
            }
            for ii in 0..3 {
                let (jj, kk) = ThreeCorner::beside(ii);
                if toric_corner(&c.face[ii], q[jj].r, q[kk].r, &q[ii].v)? {
                    c1toric = true;
                    (pivot, deb, fin) = (ii, jj, kk);
                    break;
                }
            }
            if !c1toric {
                c1spheric = (q[0].r - q[1].r).abs() < tolapp3d && (q[0].r - q[2].r).abs() < tolapp3d;
            }
        }

        //  Previously to avoid loops the points were always located
        //  inside, which could impede the construction of the
        //  guideline of the corner which now is a circle.
        let at_deb = c.section(dstr, deb, pivot, c.jf[deb][pivot])?;
        let at_fin = c.section(dstr, fin, pivot, c.jf[fin][pivot])?;
        let at_dp = c.section(dstr, pivot, deb, 0)?;
        let at_fp = c.section(dstr, pivot, fin, 0)?;
        // in cas of allsame it is checked that points on the face are not
        // too close, which can stop the work.
        if !pivdif {
            let ptestdeb = c.section(dstr, deb, pivot, c.jf[deb][fin])?.p;
            let ptestfin = c.section(dstr, fin, pivot, c.jf[fin][deb])?.p;
            let distest = ptestdeb.distance(&ptestfin);
            if distest < (at_dp.r + at_fp.r) * 0.05 {
                filling = true;
            }
            if distest < (at_dp.r + at_fp.r) * 0.005 {
                c1pointu = true;
            }
        }
        if !c1pointu {
            if !pivdif {
                c1pointu = (c.p[deb][pivot] - c.p[deb][fin]).abs() <= tol2d
                    && (c.p[fin][pivot] - c.p[fin][deb]).abs() <= tol2d;
            }
            if (c.p[pivot][deb] - c.p[pivot][fin]).abs() <= tol2d {
                c1toric = toric_corner(&c.face[pivot], at_deb.r, at_fin.r, &at_dp.v)?;
            }
        }
        // there is a pivot, the start and the end CD (finally !?!) :
        // -------------------------------------------------------------
        // the criterions determining if the corner is a torus or a sphere
        // are based only on the configuration of sections at end and the
        // nature of faces, it is necessary to make tests to
        // determine if a more detailed analysis of incident fillets
        // is necessare to provide tangency between them and
        // the corner (in particular in the case with variable radius).
        let sides = Sides::new(dstr, &c, [pivot, deb, fin])?;
        let (corner, coin) = new_corner();
        let o_face = c.face[pivot].orientation();
        let o_piv = c.sd(pivot, deb)?.get().orientation();
        let [pfac1, pfac2] = [&sides.pfac[0], &sides.pfac[1]].map(|at| at.p);
        let [psurf1, psurf2] = sides.psurf;

        self.done = false;
        if c1toric || c1spheric {
            // Direct Construction.
            // ---------------------
            let [o1, o2] = sides.or;
            let (fac, surf) = (sides.fac.to_surface(), sides.surf.clone().into());
            self.done = coin.change(|coin| {
                if c1toric {
                    chfikpart::compute_corner_torus(
                        dstr, coin, &fac, &surf, o_face, o_piv, o1, o2, at_deb.r, at_dp.r, pfac1, pfac2, psurf1, psurf2,
                    )
                } else {
                    chfikpart::compute_corner_sphere(
                        dstr, coin, &fac, &surf, o_face, o_piv, o1, o2, at_dp.r, pfac1, psurf1, psurf2,
                    )
                }
            })?;
        } else if c1pointu {
            filling = true;
        }
        if !self.done {
            if !filling {
                filling = !self.roll_around_corner(&coin, &sides, &at_deb, &at_fin, (at_dp.r + at_fp.r) / 2.0, o_face)?;
            }
            if filling {
                self.fill_corner(dstr, &c, [pivot, deb, fin], &coin, &sides, c1pointu, o_piv)?;
            }
        }
        if !c1pointu {
            c.p[deb][fin] = c.p[deb][pivot];
            c.p[fin][deb] = c.p[fin][pivot];
        }

        if self.done {
            self.store_three_corner(dstr, &c, [pivot, deb, fin], &corner, &coin, c1pointu)?;
        }

        // The data corners are truncated and index is updated.
        //----------------------------------------------------
        c.truncate(deb, pivot)?;
        c.truncate(fin, pivot)?;
        // it is necessary to take into account mutant corners.
        c.truncate(pivot, deb)?;
        let solid = c.cd[pivot].get().solid_index();
        corner.change(|s| s.set_solid_index(solid));
        self.add_corner(&vtx, corner, &coin);
        Ok(())
    }

    /// The part of `PerformThreeCorner` that rolls a ball between the face and the surface of the pivot. The guideline is
    /// a circle when there is one: if its nature is changed it is necessary to reset points Pdeb and Pfin at the inside.
    /// `false` when the corner has to be filled.
    fn roll_around_corner(
        &mut self,
        coin: &HSurfData,
        sides: &Sides,
        deb: &Section,
        fin: &Section,
        radpondere: f64,
        o_fac: Orientation,
    ) -> Result<bool> {
        let mut locfleche = self.fleche;
        let (mut w_first, mut w_last) = (0.0, 0.0);
        let circle = circular_spine(&mut w_first, &mut w_last, &deb.p, &deb.v, &fin.p, &fin.v, radpondere)?;
        let spinecoin = if let Some(c) = circle {
            locfleche = radpondere * (w_last - w_first) * self.fleche;
            c
        } else {
            // This is a bad case when the intersection of
            // section planes is done out of the sector.
            (w_first, w_last) = (0.0, 1.0);
            spine_curve(&deb.p, &mut deb.v.clone(), &fin.p, &mut fin.v.clone(), radpondere)?
        };
        let pasmax = (w_last - w_first) * 0.05;
        let mut spine = ChFiDSElSpine::new();
        spine.set_curve(&spinecoin)?;
        spine.set_first_parameter(w_first - pasmax);
        spine.set_last_parameter(w_last + pasmax);
        let tol_guide = spine.resolution(self.tolapp3d);
        let guide = spine.adaptor();
        let cornerspine = HElSpine::new(spine);

        // The fillet is calculated - from beginning to end
        //                       - from the face to the surface
        let (fac, surf): (SurfaceAdaptor, SurfaceAdaptor) = (sides.fac.to_surface(), sides.surf.clone().into());
        let choix = sides.choix;
        let shape = self.fil_shape()?;
        let (rdeb, rfin) = (deb.r, fin.r);
        let (mut func, mut finv): (Box<dyn BlendFunction>, Box<dyn BlendFuncInv>);
        if (rdeb - rfin).abs() <= self.tolapp3d {
            let mut f = BlendFuncConstRad::new(fac.clone(), surf.clone(), guide.clone());
            let mut fi = BlendFuncConstRadInv::new(fac.clone(), surf.clone(), guide);
            f.set(rdeb, choix);
            f.set_section_shape(shape);
            fi.set(rdeb, choix);
            (func, finv) = (Box::new(f), Box::new(fi));
        } else {
            let law = LawFunc::BSpFunc(LawS::build(w_first, rdeb, w_last, rfin)?);
            let mut f = BlendFuncEvolRad::new(fac.clone(), surf.clone(), guide.clone(), law.clone());
            let mut fi = BlendFuncEvolRadInv::new(fac.clone(), surf.clone(), guide, law);
            f.set_choix(choix);
            f.set_section_shape(shape);
            fi.set_choix(choix);
            (func, finv) = (Box::new(f), Box::new(fi));
        }

        // Try to not classify on the face for cases of reentering fillets which naturally depass
        // the border.
        let whole = GeomAdaptorSurface::new(there(sides.fac.geom_surface(), "BRepAdaptor_Surface::Surface")?)?;
        let i_fac: HDomain = Domain::from_surface(&whole.into())?;
        let i_surf: HDomain = Domain::from_surface(&surf)?;
        let (pfac1, psurf1) = (&sides.pfac[0].p, &sides.psurf[0]);
        let soldep = Vector::from_slice(1, &[pfac1.x(), pfac1.y(), psurf1.x(), psurf1.y()]);
        let (mut gd1, mut gd2, mut gf1, mut gf2) = (false, false, false, false);
        let mut lin = None;
        let (mut ffi, mut lla) = (w_first, w_last + pasmax);
        let (mut intf, mut intl) = (3, 3);
        let mut coin = coin.clone();
        // No spine: ComputeData does not need it in this case.
        self.done = self.compute_data(
            &mut coin, &cornerspine, None, &mut lin, &fac, &i_fac, &surf, &i_surf, func.as_mut(), finv.as_mut(), w_first,
            pasmax, locfleche, tol_guide, &mut ffi, &mut lla, false, false, true, &soldep, &mut intf, &mut intl, &mut gd1,
            &mut gd2, &mut gf1, &mut gf2, false, true,
        )?;
        if !(self.done && gf2) {
            return Ok(false);
        }
        self.done = self.complete_data(
            &mut coin, func.as_mut(), &mut lin, &fac, &surf, o_fac, gd1, false, gf1, false, false,
        )?;
        Ok(self.done)
    }

    /// The part of `PerformThreeCorner` that fills the corner: the contour to be fillet consists of straight lines uv in
    /// beginning and end of two pcurves (only one if c1pointu) calculated as possible on piv and the opposite face.
    fn fill_corner(
        &mut self,
        dstr: &DataStructure,
        c: &ThreeCorner,
        [pivot, deb, fin]: [usize; 3],
        coin: &HSurfData,
        sides: &Sides,
        c1pointu: bool,
        o_piv: Orientation,
    ) -> Result<()> {
        let (tol, tolang) = (self.tolapp3d, 2.0e-4);
        let (fac, surf): (SurfaceAdaptor, SurfaceAdaptor) = (sides.fac.to_surface(), sides.surf.clone().into());
        let mut p_curve_on_face = None;
        let mut bfac = None;
        if !c1pointu {
            let [d1, d2] = &sides.pfac;
            bfac = Some(mkbound_vec2d(
                &fac, &mut p_curve_on_face, c.sens[deb], &d1.p, &d1.d1, c.sens[fin], &d2.p, &d2.d1, tol, tolang,
            )?);
        }
        let mut p_curve_on_piv = None;
        let [psurf1, psurf2] = &sides.psurf;
        let bpiv = mkbound_points_curve(&surf, &mut p_curve_on_piv, psurf1, psurf2, tol, tolang, false)?;
        // The straight line across the end of a fillet.
        let across = |a: usize, b: usize| {
            let sd = c.sd(a, pivot)?;
            let par2 = if c1pointu { c.p[a][b] } else { c.p[a][pivot] };
            let p1 = ThreeCorner::on_surf(&sd, c.jf[a][pivot], c.p[a][pivot])?;
            let p2 = ThreeCorner::on_surf(&sd, c.jf[a][b], par2)?;
            mkbound_geom(&surface_in_ds(dstr, sd.get().surf())?, &p1, &p2, tol, tolang, false)
        };
        let (bdeb, bfin) = (across(deb, fin)?, across(fin, deb)?);

        let mut fil = ConstrainedFilling::new(11, 20);
        match &bfac {
            None => fil.init3(&bpiv, &bfin, &bdeb, true)?,
            Some(bfac) => fil.init4(&bpiv, &bfin, bfac, &bdeb, true)?,
        }
        // revert to direction face surface
        let surfcoin = Arc::new(fil.surface()?.v_reversed());
        self.done = self.complete_data_of_surface(
            &mut coin.clone(), &surfcoin, &fac, p_curve_on_face.as_ref(), &surf, p_curve_on_piv.as_ref(), o_piv, false,
            false, false, false, false,
        )?;
        Ok(())
    }

    /// The part of `PerformThreeCorner` that updates 4 Stripes and the DS.
    fn store_three_corner(
        &mut self,
        dstr: &DataStructure,
        c: &ThreeCorner,
        [pivot, deb, fin]: [usize; 3],
        corner: &HStripe,
        coin: &HSurfData,
        c1pointu: bool,
    ) -> Result<()> {
        let fdpiv = c.sd(pivot, deb)?;
        if c1pointu {
            coin.change(|d| *d.change_vertex_last_on_s1() = d.vertex_first_on_s1().clone());
        }
        let sd = coin.get();
        let mut boxes = Boxes { boxes: Default::default(), pointed: c1pointu };
        for place in [(true, 1), (true, 2), (false, 1), (false, 2)] {
            boxes.add(place, sd.vertex(place.0, place.1).point());
        }

        // the start corner,
        // -----------------------
        let point = |first: bool, on_s: i32| index_point_in_ds(sd.vertex(first, on_s), dstr);
        let (if1, if2) = (point(true, 1)?, point(true, 2)?);
        let il1 = if c1pointu { if1 } else { point(false, 1)? };
        let il2 = point(false, 2)?;
        let i_face = if c1pointu { 0 } else { dstr.add_shape(&c.face[pivot]) };
        coin.change(|d| {
            d.change_index_of_s1(i_face);
            d.change_index_of_s2(-fdpiv.get().surf());
        });

        let mut c3d = None;
        let mut icurv = [0; 2];
        let mut ranges = [(0.0, 0.0); 2];
        for (n, (first, a, points)) in [(true, deb, [if1, if2]), (false, fin, [il1, il2])].into_iter().enumerate() {
            let end = self.corner_end(dstr, corner, coin, first, &mut c3d)?;
            let beside = c.sd(a, pivot)?.get().surf();
            icurv[n] = self.store_corner_end(dstr, corner, coin, first, &end, points, (beside, false));
            ranges[n] = end.range;
            boxes.enlarge(dstr, corner, coin, [(first, 1), (first, 2)], first)?;
        }

        // then CornerData of the beginning, then the end CornerData,
        // --------------------------------
        for (n, (a, b, points)) in [(deb, fin, [if1, if2]), (fin, deb, [il1, il2])].into_iter().enumerate() {
            let at_start = n == 0;
            let fd = c.sd(a, pivot)?;
            let cd = &c.cd[a];
            let isfirst = c.sens[a] == 1;
            let rev = c.jf[a][b] == 2;
            // The side on the face, and the one at the pivot.
            let (isurf1, isurf2) = if rev { (2, 1) } else { (1, 2) };
            let (parpp1, parpp2) = if rev { (c.p[a][pivot], c.p[a][b]) } else { (c.p[a][b], c.p[a][pivot]) };
            let pp = [ThreeCorner::on_surf(&fd, 1, parpp1)?, ThreeCorner::on_surf(&fd, 2, parpp2)?];
            cd.change(|s| {
                if rev {
                    s.set_orientation_curve(Orientation::Reversed, isfirst);
                }
                s.set_curve(icurv[n], isfirst);
                s.set_index_point(points[0], isfirst, isurf1);
                s.set_index_point(points[1], isfirst, isurf2);
                s.set_parameters(isfirst, ranges[n].0, ranges[n].1);
            });
            let ends = [sd.vertex(at_start, 1).clone(), sd.vertex(at_start, 2).clone()];
            fd.change(|d| {
                let [p1, p2] = ends;
                *d.change_vertex(isfirst, isurf1) = p1;
                *d.change_vertex(isfirst, isurf2) = p2;
                d.change_interference_on_s1().set_parameter(parpp1, isfirst);
                d.change_interference_on_s2().set_parameter(parpp2, isfirst);
            });
            let cref = curve_in_ds(dstr, icurv[n])?;
            let tolr = end_curve_on_fillet(dstr, &cref, pp, cd, &fd.get(), isfirst, ranges[n], self.tolapp3d, rev)?;
            dstr.change_curve(icurv[n], |c| c.set_tolerance(f64::max(tolr, c.tolerance())));
            let places = if rev { [(at_start, 2), (at_start, 1)] } else { [(at_start, 1), (at_start, 2)] };
            boxes.enlarge(dstr, cd, &fd, places, isfirst)?;
        }

        // anf finally the pivot.
        // ------------------
        let cd = &c.cd[pivot];
        let isfirst = c.sens[pivot] == 1;
        let rev = c.jf[pivot][deb] == 2;
        let (isurf1, isurf2) = if rev { (2, 1) } else { (1, 2) };
        let fi = coin.get().interference_on_s2().clone();
        let i_ccoinpiv = fi.line_index();
        let mut c2d_on_piv = fi.p_curve_on_face().cloned();
        let mut tolr = 0.0;
        same_parameter_geom(
            &curve_in_ds(dstr, i_ccoinpiv)?, &mut c2d_on_piv, &surface_in_ds(dstr, fdpiv.get().surf())?,
            fi.first_parameter(), fi.last_parameter(), self.tolapp3d, &mut tolr,
        )?;
        coin.change(|d| d.change_interference_on_s2().set_pcurve_on_face(c2d_on_piv.clone()));
        dstr.change_curve(i_ccoinpiv, |c| c.set_tolerance(f64::max(c.tolerance(), tolr)));
        cd.change(|s| {
            if rev {
                s.set_orientation_curve(Orientation::Reversed, isfirst);
            }
            s.set_curve(i_ccoinpiv, isfirst);
            *s.change_p_curve(isfirst) = c2d_on_piv;
            s.set_index_point(if2, isfirst, isurf1);
            s.set_index_point(il2, isfirst, isurf2);
            s.set_parameters(isfirst, fi.first_parameter(), fi.last_parameter());
            s.in_ds(isfirst, 1); // filDS already does it from the corner.
        });
        let ends = [sd.vertex_first_on_s2().clone(), sd.vertex_last_on_s2().clone()];
        fdpiv.change(|d| {
            let [p1, p2] = ends;
            *d.change_vertex(isfirst, isurf1) = p1;
            *d.change_vertex(isfirst, isurf2) = p2;
            d.change_interference(isurf1).set_parameter(c.p[pivot][deb], isfirst);
            d.change_interference(isurf2).set_parameter(c.p[pivot][fin], isfirst);
        });
        let places = if rev { [(false, 2), (true, 2)] } else { [(true, 2), (false, 2)] };
        boxes.enlarge(dstr, cd, &fdpiv, places, isfirst)?;

        // To end the tolerances of points are rescaled.
        for (place, ip) in [((true, 1), if1), ((true, 2), if2), ((false, 1), il1), ((false, 2), il2)] {
            set_point_tolerance(dstr, &boxes.boxes[boxes.at(place)], ip)?;
        }
        Ok(())
    }
}

impl Sides {
    /// HSurfaces and other suitable tools are constructed.
    fn new(dstr: &DataStructure, c: &ThreeCorner, [pivot, deb, fin]: [usize; 3]) -> Result<Self> {
        let fac = BRepAdaptorSurface::new(&c.face[pivot], true)?;
        let sd = c.sd(pivot, deb)?;
        let ppp1 = end_on_surf(sd.get().interference_on_s1(), true)?;
        let ppp2 = end_on_surf(sd.get().interference_on_s2(), false)?;
        let ((mut uu1, mut vv1), (mut uu2, mut vv2)) = (ppp1.coord(), ppp2.coord());
        let on = surface_in_ds(dstr, sd.get().surf())?;
        let mut surf = GeomAdaptorSurface::with_bounds(&on, uu1, uu2, vv1, vv2, 0.0, 0.0)?;
        match surf.get_type() {
            SurfaceType::Cylinder => {
                let h = vv2 - vv1;
                vv1 -= 0.5 * h;
                vv2 += 0.5 * h;
                surf = GeomAdaptorSurface::with_bounds(&on, uu1, uu2, vv1, vv2, 0.0, 0.0)?;
            }
            SurfaceType::Torus => {
                let h = uu2 - uu1;
                uu1 -= 0.1 * h;
                uu2 += 0.1 * h;
                surf = GeomAdaptorSurface::with_bounds(&on, uu1, uu2, vv1, vv2, 0.0, 0.0)?;
            }
            SurfaceType::BezierSurface | SurfaceType::BSplineSurface => surf = GeomAdaptorSurface::new(&on)?,
            _ => {}
        }
        let pfac = [c.on_face(deb, fin, pivot)?, c.on_face(fin, deb, pivot)?];
        let on_pivot =
            |b: usize| ThreeCorner::on_surf(&c.sd(pivot, b)?, c.jf[pivot][b], c.p[pivot][b]);
        let psurf = [on_pivot(deb)?, on_pivot(fin)?];

        // From the fillet at the start to the corner.
        let cd = c.cd[deb].get();
        let (os1, os2, choix) = (cd.orientation_on_s(1), cd.orientation_on_s(2), cd.choix());
        let (mut o1, mut o2) = (c.face[pivot].orientation(), sd.get().orientation());
        let (mut choix, other_way) = if c.jf[deb][fin] == 1 {
            (next_side(&mut o1, &mut o2, os1, os2, choix)?, 1)
        } else {
            (next_side(&mut o2, &mut o1, os1, os2, -choix)?, -1)
        };
        if c.sens[deb] == other_way {
            choix += if choix % 2 == 1 { 1 } else { -1 };
        }
        Ok(Self { fac, surf, pfac, psurf, choix, or: [o1, o2] })
    }
}
