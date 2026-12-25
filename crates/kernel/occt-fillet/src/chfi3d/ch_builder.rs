// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_ChBuilder.{hxx,cxx}`: chamfers.

use std::f64::consts::PI;
use std::ops::{Deref, DerefMut};
use std::rc::Rc;

use occt_blend::blend::{BlendFuncInv, BlendFunction};
use occt_blend::blend_func::{
    BlendFuncChAsym, BlendFuncChAsymInv, BlendFuncChamfInv, BlendFuncChamfer, BlendFuncConstThroat,
    BlendFuncConstThroatInv, BlendFuncConstThroatWithPenetration, BlendFuncConstThroatWithPenetrationInv,
};
use occt_blend::chfids::{
    AnySpine, ChFiDSChamfSpine, ChFiDSCircSection, ChFiDSMap, ChamfMethod, ChamfMode, HElSpine, HSpine, HStripe,
    HSurfData, State as ChFiDSState,
};
use occt_blend::linear::{std_max, std_min};
use occt_brepadaptor::{BRepAdaptorCurve2d, BRepAdaptorSurface};
use occt_brepbuilder::tools::is_really_closed;
use occt_extrema2::gen_locate_ext_ps::GenLocateExtPS;
use occt_geom::{GeomAdaptorSurface, SurfaceType};
use occt_gp::{elslib, Lin, Pnt, Pnt2d, Vec3};
use occt_math::Vector;
use occt_topo::{topods, Builder as BRepBuilder, Edge, Face, Orientation, Shape, State, Vertex};

use super::builder::{end_on_surf, spine_of, surface_in_ds};
use super::builder_0::{evalconti, index_of_surf_data, there};
use super::ch_fi3d::concave_side;
use super::fil_builder::{failure, longer, whole_length};
use super::unchecked::normalize;
use super::{Builder, BuilderKind};
use crate::brep_blend::{HDomain, Walking};
use crate::error::{Error, Result};

/// `ChFi3d_ChBuilder`: chamfers.
pub struct ChBuilder(Builder);

impl Deref for ChBuilder {
    type Target = Builder;
    fn deref(&self) -> &Builder {
        &self.0
    }
}

impl DerefMut for ChBuilder {
    fn deref_mut(&mut self) -> &mut Builder {
        &mut self.0
    }
}

impl ChBuilder {
    /// `ChFi3d_ChBuilder(S, Ta = 1.0e-2)`.
    pub fn new(s: &Shape, ta: f64) -> Self {
        ChBuilder(Builder::new(s, ta, BuilderKind::Ch(ChamfMode::ClassicChamfer)))
    }

    /// `SetMode(theMode)`.
    pub fn set_mode(&mut self, mode: ChamfMode) {
        self.0.kind = BuilderKind::Ch(mode);
    }

    /// `Mode()`.
    pub fn mode(&self) -> Result<ChamfMode> {
        self.0.ch_mode()
    }
}

impl Builder {
    /// `myMode` of `ChFi3d_ChBuilder`.
    pub(crate) fn ch_mode(&self) -> Result<ChamfMode> {
        match self.kind {
            BuilderKind::Ch(mode) => Ok(mode),
            _ => Err(Error::Domain("ChFi3d_ChBuilder: a builder of fillets")),
        }
    }
}

/// `occ::down_cast<ChFiDS_ChamfSpine>(Spine)`.
fn chamf_spine(spine: &AnySpine) -> Result<&ChFiDSChamfSpine> {
    spine.as_chamf().ok_or(Error::Construction("this is not the spine of a chamfer"))
}

/// `SearchCommonFaces`, ChFi3d_ChBuilder.cxx line 67: the first two faces at an edge, twice the same one at a seam.
pub fn search_common_faces(ef_map: &ChFiDSMap, e: &Edge, f1: &mut Face, f2: &mut Face) -> Result<()> {
    f1.nullify();
    f2.nullify();
    for it in ef_map.find_from_key(e)? {
        let fc = topods::face(it)?;
        if f1.is_null() {
            *f1 = fc;
        } else if !fc.is_same(f1) {
            *f2 = fc;
            break;
        }
    }

    if !f1.is_null() && f2.is_null() && is_really_closed(e, f1) {
        *f2 = f1.clone();
    }
    Ok(())
}

/// `ExtentSpineOnCommonFace`, ChFi3d_ChBuilder.cxx line 105: makes the spines of two chamfers longer, by what their
/// distances `dis1` and `dis2` on the common face ask for. Both spines run through `v`; `isfirst` says that a spine
/// starts there.
pub fn extent_spine_on_common_face(
    spine1: &HSpine,
    spine2: &HSpine,
    v: &Vertex,
    dis1: f64,
    dis2: f64,
    isfirst1: bool,
    isfirst2: bool,
) -> Result<()> {
    let tolesp = 1.0e-7;

    // alpha, the opening angle between two tangents of two guidelines in V is found
    let (mut d1plus, mut d2plus) = (0.0, 0.0);
    let tangent = |spine: &HSpine, isfirst: bool| -> Result<Vec3> {
        let sp = spine.get();
        let (_, mut tg) = sp.d1(sp.absc_vertex(v)?)?;
        normalize(&mut tg);
        if isfirst {
            tg.reverse();
        }
        Ok(tg)
    };
    let tg1 = tangent(spine1, isfirst1)?;
    let tg2 = tangent(spine2, isfirst2)?;

    let cosalpha = tg1.dot(&tg2);
    let sinalpha = (1.0 - cosalpha * cosalpha).sqrt();

    // a1+a2 = alpha
    let temp = cosalpha + dis2 / dis1;
    if temp.abs() > tolesp {
        let tga1 = sinalpha / temp;
        d1plus = dis1 / tga1;
    }
    let temp = cosalpha + dis1 / dis2;
    if temp.abs() > tolesp {
        let tga2 = sinalpha / temp;
        d2plus = dis2 / tga2;
    }

    // extension by the calculated distance
    let extend = |spine: &HSpine, isfirst: bool, dplus: f64| -> Result<()> {
        if isfirst {
            longer(spine, true, -dplus, 0.0)
        } else {
            let param = whole_length(spine)?;
            longer(spine, false, dplus + param, param)
        }
    };
    if d1plus > 0.0 {
        d1plus *= 3.0;
        extend(spine1, isfirst1, d1plus)?;
    }
    if d2plus > 0.0 {
        d2plus *= 1.5;
        extend(spine2, isfirst2, d2plus)?;
    }
    Ok(())
}

impl ChBuilder {
    /// A contour that starts at an edge and follows the edges that are tangent to it. `None` when the edge is in a
    /// contour already, does not belong to the shape, or gives no contour.
    fn new_contour(&mut self, e: &Edge, mode: Option<ChamfMode>, offset: f64, f: &Face) -> Result<Option<HStripe>> {
        if self.contains(e) != 0 || !self.my_ef_map.contains(e) {
            return Ok(None);
        }
        let mut chamf = ChFiDSChamfSpine::with_tol(self.tolesp);
        if let Some(mode) = mode {
            chamf.set_mode(mode);
        }
        chamf.set_edges(&e.oriented(Orientation::Forward));
        let spine = HSpine::new(AnySpine::Chamf(chamf));
        let stripe = HStripe::default();
        stripe.change(|s| s.set_spine(spine.clone()));
        Ok(self.perform_element(&spine, offset, f)?.then_some(stripe))
    }

    /// Adds a contour, writes its distances with `set` and looks at its ends.
    fn append_contour(&mut self, stripe: HStripe, set: impl FnOnce(&mut ChFiDSChamfSpine)) -> Result<()> {
        let spine = spine_of(&stripe)?;
        spine.change(|s| s.load())?;
        self.my_list_stripe.push(stripe);
        spine.change(|s| s.as_chamf_mut().map(set));
        self.perform_extremity(&spine)
    }

    /// `ChFi3d_ChBuilder::Add`, ChFi3d_ChBuilder.cxx line 201: a contour that starts at an edge and follows the edges
    /// that are tangent to it.
    pub fn add_edge(&mut self, e: &Edge) -> Result<()> {
        if let Some(stripe) = self.new_contour(e, None, -1.0, &Face::default())? {
            let spine = spine_of(&stripe)?;
            self.perform_extremity(&spine)?;
            spine.change(|s| s.load())?;
            self.my_list_stripe.push(stripe);
        }
        Ok(())
    }

    /// `ChFi3d_ChBuilder::Add`, ChFi3d_ChBuilder.cxx line 232: the same with a distance for both faces.
    pub fn add(&mut self, dis: f64, e: &Edge) -> Result<()> {
        let mode = self.mode()?;
        match self.new_contour(e, Some(mode), -1.0, &Face::default())? {
            Some(stripe) => self.append_contour(stripe, |csp| csp.set_dist(dis)),
            None => Ok(()),
        }
    }

    /// Reads or changes the guideline of a contour.
    fn on_contour<R>(&self, ic: i32, f: impl FnOnce(&mut ChFiDSChamfSpine) -> Result<R>) -> Result<R> {
        self.value(ic)?.change(|s| f(there(s.as_chamf_mut(), "ChFi3d_ChBuilder: not the spine of a chamfer")?))
    }

    /// The first edge of a contour that `f` belongs to: its index, `f` and the other face of it, and the two faces of
    /// the first edge.
    fn edge_with_face(&self, ic: i32, f: &Face) -> Result<(i32, [Face; 2], [Face; 2])> {
        let sp = self.value(ic)?.get();
        let (mut f1, mut f2) = (Face::default(), Face::default());
        let (mut first_f1, mut first_f2) = (Face::default(), Face::default());
        for i in 1..=sp.nb_edges() {
            search_common_faces(&self.my_ef_map, sp.edges(i)?, &mut f1, &mut f2)?;
            if i == 1 {
                (first_f1, first_f2) = (f1.clone(), f2.clone());
            }
            if f1.is_same(f) || f2.is_same(f) {
                if f2.is_same(f) {
                    f2 = f1;
                    f1 = f.clone();
                }
                return Ok((i, [f1, f2], [first_f1, first_f2]));
            }
        }
        Err(Error::Domain("the face is not common to any of edges of the contour"))
    }

    /// `ChFi3d_ChBuilder::SetDist`, ChFi3d_ChBuilder.cxx line 268: the distance of a contour. One of its edges must
    /// belong to `f`.
    pub fn set_dist(&mut self, dis: f64, ic: i32, f: &Face) -> Result<()> {
        if ic > self.nb_elements() {
            return Ok(());
        }
        self.edge_with_face(ic, f)?;
        self.on_contour(ic, |csp| {
            csp.set_dist(dis);
            Ok(())
        })
    }

    /// `ChFi3d_ChBuilder::GetDist`, ChFi3d_ChBuilder.cxx line 312.
    pub fn get_dist(&self, ic: i32, dis: &mut f64) -> Result<()> {
        *dis = self.on_contour(ic, |csp| Ok(csp.get_dist()?))?;
        Ok(())
    }

    /// `ChFi3d_ChBuilder::Add`, ChFi3d_ChBuilder.cxx line 326: a contour with the distance `dis1` on the face `f` and
    /// `dis2` on the other one.
    pub fn add_dists(&mut self, dis1: f64, dis2: f64, e: &Edge, f: &Face) -> Result<()> {
        let mode = self.mode()?;
        let offset =
            if mode == ChamfMode::ConstThroatWithPenetrationChamfer { std_min(dis1, dis2) } else { -1.0 };
        match self.new_contour(e, Some(mode), offset, f)? {
            Some(stripe) => self.append_contour(stripe, |csp| csp.set_dists(dis1, dis2)),
            None => Ok(()),
        }
    }

    /// `ChFi3d_ChBuilder::SetDists`, ChFi3d_ChBuilder.cxx line 368: the distances of a contour, `dis1` on the side of
    /// the face `f`.
    pub fn set_dists(&mut self, dis1: f64, dis2: f64, ic: i32, f: &Face) -> Result<()> {
        if ic > self.nb_elements() {
            return Ok(());
        }
        let (i, faces, first_faces) = self.edge_with_face(ic, f)?;
        let sp = self.value(ic)?.get();
        let side = |[f1, f2]: &[Face; 2], i: i32| -> Result<i32> {
            let (sb1, sb2) = (BRepAdaptorSurface::new(f1, true)?, BRepAdaptorSurface::new(f2, true)?);
            concave_side(&sb1, &sb2, sp.edges(i)?, &mut Orientation::Forward, &mut Orientation::Forward)
        };
        let choix = side(&faces, i)?;
        let choix_conge = side(&first_faces, 1)?;
        self.on_contour(ic, |csp| {
            if choix_conge % 2 != choix % 2 {
                csp.set_dists(dis2, dis1);
            } else {
                csp.set_dists(dis1, dis2);
            }
            Ok(())
        })
    }

    /// `ChFi3d_ChBuilder::Dists`, ChFi3d_ChBuilder.cxx line 428.
    pub fn dists(&self, ic: i32, dis1: &mut f64, dis2: &mut f64) -> Result<()> {
        (*dis1, *dis2) = self.on_contour(ic, |csp| Ok(csp.dists()?))?;
        Ok(())
    }

    /// `ChFi3d_ChBuilder::AddDA`, ChFi3d_ChBuilder.cxx line 445: a contour with a distance on the face `f` and the
    /// angle of the chamfer to it.
    pub fn add_da(&mut self, dis1: f64, angle: f64, e: &Edge, f: &Face) -> Result<()> {
        match self.new_contour(e, None, -1.0, f)? {
            Some(stripe) => self.append_contour(stripe, |csp| csp.set_dist_angle(dis1, angle)),
            None => Ok(()),
        }
    }

    /// `ChFi3d_ChBuilder::SetDistAngle`, ChFi3d_ChBuilder.cxx line 480. One of the edges of the contour must belong to
    /// `f`.
    pub fn set_dist_angle(&mut self, dis: f64, angle: f64, ic: i32, f: &Face) -> Result<()> {
        if ic > self.nb_elements() {
            return Ok(());
        }
        self.edge_with_face(ic, f)?;
        self.on_contour(ic, |csp| {
            csp.set_dist_angle(dis, angle);
            Ok(())
        })
    }

    /// `ChFi3d_ChBuilder::GetDistAngle`, ChFi3d_ChBuilder.cxx line 530.
    pub fn get_dist_angle(&self, ic: i32, dis: &mut f64, angle: &mut f64) -> Result<()> {
        (*dis, *angle) = self.on_contour(ic, |csp| Ok(csp.get_dist_angle()?))?;
        Ok(())
    }

    /// `ChFi3d_ChBuilder::IsChamfer`, ChFi3d_ChBuilder.cxx line 546.
    pub fn is_chamfer(&self, ic: i32) -> Result<ChamfMethod> {
        self.on_contour(ic, |csp| Ok(csp.is_chamfer()))
    }

    /// `ChFi3d_ChBuilder::ResetContour`, ChFi3d_ChBuilder.cxx line 564.
    pub fn reset_contour(&mut self, ic: i32) -> Result<()> {
        if ic <= self.nb_elements() {
            self.value(ic)?.change(|s| s.reset(true))?;
        }
        Ok(())
    }
}

/// `Section(Param, U1, V1, U2, V2, Pdeb, Pfin, C)` of the functions of chamfers, which `Blend_Function` does not have.
trait ChamferFunction: BlendFunction {
    fn section(&mut self, w: f64, u1: f64, v1: f64, u2: f64, v2: f64) -> Result<(f64, f64, Lin)>;
}

macro_rules! chamfer_functions {
    ($($t:ty),*) => {
        $(impl ChamferFunction for $t {
            fn section(&mut self, w: f64, u1: f64, v1: f64, u2: f64, v2: f64) -> Result<(f64, f64, Lin)> {
                Ok(self.section_lin(w, u1, v1, u2, v2)?)
            }
        })*
    };
}

chamfer_functions!(BlendFuncChamfer, BlendFuncConstThroat, BlendFuncConstThroatWithPenetration, BlendFuncChAsym);

/// The functions of the chamfer of a contour between two faces.
struct Chamfering {
    func: Box<dyn ChamferFunction>,
    f_inv: Box<dyn BlendFuncInv>,
    /// The guide on the offset faces, for a throat that goes into one of the faces.
    offset_h_guide: Option<HElSpine>,
}

/// Makes a function and its inverse, and gives both the same sizes.
macro_rules! chamfering {
    ($func:ty, $inv:ty, $s1:expr, $s2:expr, $guide:expr, $a:expr, $b:expr, $choix:expr) => {{
        let mut func = <$func>::new($s1.to_surface(), $s2.to_surface(), $guide.get().adaptor());
        let mut f_inv = <$inv>::new($s1.to_surface(), $s2.to_surface(), $guide.get().adaptor());
        func.set($a, $b, $choix);
        f_inv.set($a, $b, $choix);
        Chamfering { func: Box::new(func), f_inv: Box::new(f_inv), offset_h_guide: None }
    }};
}

impl Chamfering {
    fn new(
        chsp: &ChFiDSChamfSpine,
        h_guide: &HElSpine,
        s1: &BRepAdaptorSurface,
        s2: &BRepAdaptorSurface,
        choix: i32,
    ) -> Result<Self> {
        Ok(match chsp.is_chamfer() {
            ChamfMethod::Sym => {
                let dis = chsp.get_dist()?;
                if chsp.mode() == ChamfMode::ClassicChamfer {
                    chamfering!(BlendFuncChamfer, BlendFuncChamfInv, s1, s2, h_guide, dis, dis, choix)
                } else {
                    chamfering!(BlendFuncConstThroat, BlendFuncConstThroatInv, s1, s2, h_guide, dis, dis, choix)
                }
            }
            ChamfMethod::TwoDist => {
                let (dis1, dis2) = chsp.dists()?;
                if chsp.mode() == ChamfMode::ClassicChamfer {
                    chamfering!(BlendFuncChamfer, BlendFuncChamfInv, s1, s2, h_guide, dis1, dis2, choix)
                } else {
                    let mut offset = None;
                    for (els, els_offset) in chsp.el_spines().iter().zip(chsp.offset_el_spines()) {
                        if HElSpine::is_same(els, h_guide) {
                            offset = Some(els_offset.clone());
                        }
                    }
                    let offset = there(offset, "ChFi3d_ChBuilder: construction of offset guide failed")?;
                    let throat = std_max(dis1, dis2);
                    let mut c = chamfering!(
                        BlendFuncConstThroatWithPenetration,
                        BlendFuncConstThroatWithPenetrationInv,
                        s1,
                        s2,
                        offset,
                        throat,
                        throat,
                        choix
                    );
                    c.offset_h_guide = Some(offset);
                    c
                }
            }
            ChamfMethod::DistAngle => {
                let (dis, angle) = chsp.get_dist_angle()?;
                chamfering!(BlendFuncChAsym, BlendFuncChAsymInv, s1, s2, h_guide, dis, angle, choix)
            }
        })
    }
}

/// `isec.Set(line, p1, p2)`.
fn lin_section((p1, p2, line): (f64, f64, Lin)) -> ChFiDSCircSection {
    let mut section = ChFiDSCircSection::new();
    section.set_lin(line, p1, p2);
    section
}

impl Builder {
    /// `ChFi3d_ChBuilder::SimulKPart`, ChFi3d_ChBuilder.cxx line 655: the sections of a plane or a cone.
    pub fn ch_simul_kpart(&self, sd: &HSurfData) -> Result<()> {
        let hds = self.hds();
        let s = surface_in_ds(hds.ds(), sd.get().surf())?;
        let (p1f, p1l, p2f, p2l) = {
            let sd = sd.get();
            let (fi1, fi2) = (sd.interference_on_s1(), sd.interference_on_s2());
            (end_on_surf(fi1, true)?, end_on_surf(fi1, false)?, end_on_surf(fi2, true)?, end_on_surf(fi2, false)?)
        };
        let (v1, v2) = (p1f.y(), p2f.y());
        let u1 = std_max(p1f.x(), p2f.x());
        let u2 = std_min(p1l.x(), p2l.x());
        let a_s = GeomAdaptorSurface::new(&s)?;
        let sec = match a_s.get_type() {
            SurfaceType::Plane => {
                let pl = a_s.plane()?;
                Some([u1, u2].map(|u| lin_section((v1, v2, elslib::plane_u_iso(pl.position(), u)))).to_vec())
            }
            SurfaceType::Cone => {
                let ang = u2 - u1;
                let co = a_s.cone()?;
                let (rad, sang) = (co.ref_radius(), co.semi_angle());
                let n = ((36.0 * ang / PI + 1.0) as i32).max(2);
                let at = |i: i32| u1 + f64::from(i - 1) * (u2 - u1) / f64::from(n - 1);
                let iso = |i: i32| lin_section((v1, v2, elslib::cone_u_iso(co.position(), rad, sang, at(i))));
                Some((1..=n).map(iso).collect())
            }
            _ => None,
        };
        sd.change(|d| match sec {
            Some(sec) => d.set_simul(Rc::new(sec)),
            None => d.reset_simul(),
        });
        Ok(())
    }

    /// `ChFi3d_ChBuilder::SimulSurf`, ChFi3d_ChBuilder.cxx line 717: the sections between two faces.
    pub fn ch_simul_surf(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        s1: &BRepAdaptorSurface,
        i1: &HDomain,
        s2: &BRepAdaptorSurface,
        i2: &HDomain,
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
        let sp = spine.get();
        let chsp = chamf_spine(&sp)?;

        // Flexible parameters!
        let (la, fi) = (h_guide.get().last_parameter(), h_guide.get().first_parameter());
        let longueur = la - fi;
        let max_step = longueur * 0.05;
        // As ElSpine is parameterized by a curvilinear quasi-abscissa, the min radius is estimated as 1/D2 max;
        let mut radiusspine = 0.0;
        for i in 0..=20 {
            let w = fi + f64::from(i) * max_step;
            let temp = h_guide.get().d2(w)?.d2.square_magnitude();
            if temp > radiusspine {
                radiusspine = temp;
            }
        }

        let mut lin = None;
        let p_first = *first;
        if *intf != 0 {
            *first = chsp.first_parameter_of(1)?;
        }
        if *intl != 0 {
            *last = chsp.last_parameter_of(chsp.nb_edges())?;
        }

        let size = match chsp.is_chamfer() {
            ChamfMethod::Sym => chsp.get_dist()?,
            ChamfMethod::TwoDist => {
                let (dis1, dis2) = chsp.dists()?;
                std_max(dis1, dis2)
            }
            ChamfMethod::DistAngle => {
                let (dis, angle) = chsp.get_dist_angle()?;
                std_max(dis, dis * angle.tan())
            }
        };
        let radius = std_max(size, radiusspine);
        let locfleche = radius * 1.0e-2; // graphic criterion

        let mut chamfering = Chamfering::new(chsp, h_guide, s1, s2, choix)?;
        let Chamfering { func, f_inv, offset_h_guide } = &mut chamfering;
        self.done = self.simul_data(
            data,
            h_guide,
            offset_h_guide.as_ref(),
            &mut lin,
            &s1.to_surface(),
            i1,
            &s2.to_surface(),
            i2,
            &mut **func,
            &mut **f_inv,
            p_first,
            max_step,
            locfleche,
            tol_guide,
            first,
            last,
            inside,
            appro,
            forward,
            soldep,
            4,
            rec_on_s1,
            rec_on_s2,
        )?;
        if !self.done {
            return Ok(false);
        }
        let lin = there(lin, "ChFi3d_ChBuilder::SimulSurf: no line")?;
        let mut sec = Vec::with_capacity(lin.nb_points());
        for p in lin.points() {
            let ((u1, v1), (u2, v2)) = (p.parameters_on_s1()?, p.parameters_on_s2()?);
            sec.push(lin_section(func.section(p.parameter(), u1, v1, u2, v2)?));
        }
        self.simulated(data, &lin, sec, spine, [s1, s2], !forward || inside, intf, intl)?;
        Ok(true)
    }

    /// `ChFi3d_ChBuilder::PerformFirstSection`, ChFi3d_ChBuilder.cxx line 1319: solves for the section at a parameter of
    /// the guide, from the points that lie at the distances along the faces, and says where its two contacts lie.
    pub fn ch_perform_first_section(
        &self,
        spine: &HSpine,
        h_guide: &HElSpine,
        choix: i32,
        s1: &mut BRepAdaptorSurface,
        s2: &mut BRepAdaptorSurface,
        i1: &HDomain,
        i2: &HDomain,
        par: f64,
        sol_dep: &mut Vector,
        pos1: &mut State,
        pos2: &mut State,
    ) -> Result<bool> {
        let sp = spine.get();
        let chsp = chamf_spine(&sp)?;
        let tol_guide = h_guide.get().resolution(self.tolapp3d);

        let Chamfering { mut func, .. } = Chamfering::new(chsp, h_guide, s1, s2, choix)?;
        let (surf1, surf2) = (s1.to_surface(), s2.to_surface());
        let mut the_walk = Walking::new(surf1.clone(), surf2.clone(), i1.clone(), i2.clone(), h_guide.get());

        // calculate an approximate starting solution
        let gui = h_guide.get().d1(par)?;
        let (ptgui, d1gui) = (gui.p, gui.d1);
        func.set_param(par)?;
        let (mut tg_f, mut tg_l, ..) = func.tangent(sol_dep[1], sol_dep[2], sol_dep[3], sol_dep[4])?;

        let (mut rev1, mut rev2) = (false, false);
        let sign = tg_f.crossed(&d1gui).dot(&tg_l);
        if choix % 2 == 1 {
            rev1 = true;
        } else {
            rev2 = true;
        }
        if sign < 0.0 {
            rev1 = !rev1;
            rev2 = !rev2;
        }
        if rev1 {
            tg_f.reverse();
        }
        if rev2 {
            tg_l.reverse();
        }

        let (dis1, dis2) = match chsp.is_chamfer() {
            ChamfMethod::Sym => {
                let dis = chsp.get_dist()?;
                (dis, dis)
            }
            ChamfMethod::TwoDist => chsp.dists()?,
            ChamfMethod::DistAngle => {
                let (dis1, angle) = chsp.get_dist_angle()?;
                let tmpcos = tg_f.dot(&tg_l);
                let tmpsin = (1.0 - tmpcos * tmpcos).sqrt();
                (dis1, dis1 / (tmpcos + tmpsin / angle.tan()))
            }
        };
        let pt1 = Pnt::from_xyz(ptgui.xyz().added(tg_f.xyz().multiplied(dis1)));
        let pt2 = Pnt::from_xyz(ptgui.xyz().added(tg_l.xyz().multiplied(dis2)));

        let tol = self.tolesp * 1.0e2;
        let mut proj1 = GenLocateExtPS::new(&surf1, tol, tol);
        proj1.perform(&pt1, sol_dep[1], sol_dep[2], false)?;
        let mut proj2 = GenLocateExtPS::new(&surf2, tol, tol);
        proj2.perform(&pt2, sol_dep[3], sol_dep[4], false)?;
        if proj1.is_done() {
            (sol_dep[1], sol_dep[2]) = proj1.point()?.parameter();
        }
        if proj2.is_done() {
            (sol_dep[3], sol_dep[4]) = proj2.point()?.parameter();
        }

        Ok(the_walk.perform_first_section(&mut *func, par, sol_dep, self.tolapp3d, tol_guide, pos1, pos2)?)
    }

    /// `ChFi3d_ChBuilder::PerformSurf`, ChFi3d_ChBuilder.cxx line 1618: the surface between two faces. `false` when the
    /// walk fails and another way may do.
    pub fn ch_perform_surf(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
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
        let mut data = there(seq_data.first(), "ChFi3d_ChBuilder::PerformSurf: no SurfData")?.clone();
        let sp = spine.get();
        let chsp = chamf_spine(&sp)?;
        let (mut gd1, mut gd2, mut gf1, mut gf2) = (false, false, false, false);
        let mut lin = None;
        let or = s1.face().orientation();
        let p_first = *first;
        if *intf != 0 {
            *first = chsp.first_parameter_of(1)?;
        }
        if *intl != 0 {
            *last = chsp.last_parameter_of(chsp.nb_edges())?;
        }

        let Chamfering { mut func, mut f_inv, .. } = Chamfering::new(chsp, h_guide, s1, s2, choix)?;
        let (surf1, surf2) = (s1.to_surface(), s2.to_surface());
        self.done = self.compute_data(
            &mut data,
            h_guide,
            Some(spine),
            &mut lin,
            &surf1,
            i1,
            &surf2,
            i2,
            &mut *func,
            &mut *f_inv,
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
            intf,
            intl,
            &mut gd1,
            &mut gd2,
            &mut gf1,
            &mut gf2,
            rec_on_s1,
            rec_on_s2,
        )?;
        if !self.done {
            return Ok(false);
        }
        self.done = self.complete_data(&mut data, &mut *func, &mut lin, &surf1, &surf2, or, gd1, gd2, gf1, gf2, false)?;
        if !self.done {
            return Err(failure("PerformSurf : Fail of approximation!"));
        }
        Ok(true)
    }

    /// `ChFi3d_ChBuilder::ExtentOneCorner`, ChFi3d_ChBuilder.cxx line 1953: makes the spine longer at a vertex where one
    /// contour ends.
    pub fn ch_extent_one_corner(&mut self, v: &Vertex, s: &HStripe) -> Result<()> {
        let coeff = 0.5;
        let spine = spine_of(s)?;
        let mut sens = 0;
        index_of_surf_data(v, s, &mut sens)?;
        if spine.get().is_tangency_extremity(sens == 1) {
            return Ok(()); // No extension on queue
        }
        let d_u = whole_length(&spine)?;
        if sens == 1 {
            longer(&spine, true, -d_u * coeff, 0.0)
        } else {
            longer(&spine, false, d_u * (1.0 + coeff), d_u)
        }
    }

    /// The ends of contours at a vertex. A contour that ends there with both ends comes twice; `other_end` says that it
    /// is its other end the second time.
    fn chamfer_ends(&self, v: &Vertex, ls: &[HStripe], other_end: bool) -> Result<Vec<ChamferEnd>> {
        let mut ends = Vec::with_capacity(ls.len());
        for (k, stripe) in ls.iter().enumerate() {
            let mut sens = 0;
            index_of_surf_data(v, stripe, &mut sens)?;
            if other_end && ls.iter().take(k).any(|s| HStripe::is_same(s, stripe)) {
                sens = -sens;
            }
            let isfirst = sens == 1;
            let spine = spine_of(stripe)?;
            let sp = spine.get();
            let chsp = chamf_spine(&sp)?;
            let i_edge = if isfirst { 1 } else { sp.nb_edges() };
            let (mut f1, mut f2) = (Face::default(), Face::default());
            self.ch_conex_faces(&spine, i_edge, &mut f1, &mut f2)?;
            let d = match chsp.is_chamfer() {
                ChamfMethod::Sym => [chsp.get_dist()?; 2],
                ChamfMethod::TwoDist => chsp.dists()?.into(),
                ChamfMethod::DistAngle => {
                    // an approximate calculation of distance 2 is done
                    let (tmd, tmpang) = chsp.get_dist_angle()?;
                    [tmd, tmd * tmpang.tan()]
                }
            };
            ends.push(ChamferEnd { spine: spine.clone(), isfirst, f: [f1, f2], d });
        }
        Ok(ends)
    }

    /// `ChFi3d_ChBuilder::ExtentTwoCorner`, ChFi3d_ChBuilder.cxx line 1982: makes the spines of two contours longer at
    /// their common vertex.
    pub fn ch_extent_two_corner(&mut self, v: &Vertex, ls: &[HStripe]) -> Result<()> {
        // The C++ looks at the second contour itself, not yet set, to see whether it is the first one again.
        let ends = self.chamfer_ends(v, ls, false)?;
        let [e0, e1] = &ends[..] else {
            return Err(Error::OutOfRange("ChFi3d_ChBuilder::ExtentTwoCorner: not two contours"));
        };
        let (dis0, dis1) = common_face(e0, e1);
        let state = |e: &ChamferEnd| e.spine.get().status(e.isfirst);
        if state(e0) == ChFiDSState::AllSame {
            // it is necessary that two chamfers touch the face at end
            for stripe in ls {
                self.ch_extent_one_corner(v, stripe)?;
            }
        } else if state(e0) == ChFiDSState::OnSame && state(e1) == ChFiDSState::OnSame {
            extent_spine_on_common_face(&e0.spine, &e1.spine, v, dis0, dis1, e0.isfirst, e1.isfirst)?;
        }
        Ok(())
    }

    /// `ChFi3d_ChBuilder::ExtentThreeCorner`, ChFi3d_ChBuilder.cxx line 2111: the same for three contours.
    pub fn ch_extent_three_corner(&mut self, v: &Vertex, ls: &[HStripe]) -> Result<()> {
        let ends = self.chamfer_ends(v, ls, true)?;
        let [e0, e1, e2] = &ends[..] else {
            return Err(Error::OutOfRange("ChFi3d_ChBuilder::ExtentThreeCorner: not three contours"));
        };
        let pairs = [(e0, e1), (e1, e2), (e2, e0)];
        for (ei, ej) in pairs {
            let (disi, disj) = common_face(ei, ej);
            extent_spine_on_common_face(&ei.spine, &ej.spine, v, disi, disj, ei.isfirst, ej.isfirst)?;
        }
        Ok(())
    }

    /// `ChFi3d_ChBuilder::SetRegul`, ChFi3d_ChBuilder.cxx line 2218: writes on the edges between two chamfers that they
    /// meet there smoothly, when they do.
    pub fn ch_set_regul(&mut self) -> Result<()> {
        let seuil = PI / 360.0;
        let seuil2 = seuil * seuil;
        for reg in &self.my_regul {
            let Some(e) = self.my_coup.new_edges(reg.curve()).first() else { continue };
            if !(reg.is_surface1() && reg.is_surface2()) {
                continue;
            }
            let (Some(f1), Some(f2)) =
                (self.my_coup.new_faces(reg.s1())?.first(), self.my_coup.new_faces(reg.s2())?.first())
            else {
                continue;
            };
            let (e, f1, f2) = (topods::edge(e)?, topods::face(f1)?, topods::face(f2)?);
            let mut pc = BRepAdaptorCurve2d::new(&e, &f1)?;
            let t = 0.5 * (pc.first_parameter() + pc.last_parameter());
            let normal = |pc: &BRepAdaptorCurve2d, f: &Face| -> Result<Vec3> {
                let uv: Pnt2d = pc.value(t)?;
                let d = BRepAdaptorSurface::new(f, false)?.d1(uv.x(), uv.y())?;
                Ok(d.d1u.crossed(&d.d1v))
            };
            let mut n1 = normal(&pc, &f1)?;
            pc.initialize(&e, &f2)?;
            let mut n2 = normal(&pc, &f2)?;
            if n1.square_magnitude() > 1.0e-14 && n2.square_magnitude() > 1.0e-14 {
                normalize(&mut n1);
                normalize(&mut n2);
                let sina2 = n1.crossed(&n2).square_magnitude();
                if sina2 < seuil2 {
                    let cont = evalconti(&e, &f1, &f2)?;
                    BRepBuilder.continuity_faces(&e, &f1, &f2, cont)?;
                }
            }
        }
        Ok(())
    }

    /// `ChFi3d_ChBuilder::ConexFaces`, ChFi3d_ChBuilder.cxx line 2283: the two faces of an edge of the contour, the one
    /// with the first distance first.
    pub fn ch_conex_faces(&self, spine: &HSpine, i_edge: i32, f1: &mut Face, f2: &mut Face) -> Result<()> {
        let sp = spine.get();
        let faces = |i: i32| -> Result<(Face, Face)> {
            let (mut f1, mut f2) = (Face::default(), Face::default());
            search_common_faces(&self.my_ef_map, sp.edges(i)?, &mut f1, &mut f2)?;
            Ok((f1, f2))
        };
        let side = |f1: &Face, f2: &Face, i: i32| -> Result<i32> {
            let (sb1, sb2) = (BRepAdaptorSurface::new(f1, true)?, BRepAdaptorSurface::new(f2, true)?);
            concave_side(&sb1, &sb2, sp.edges(i)?, &mut Orientation::Forward, &mut Orientation::Forward)
        };

        // calculate the reference orientation
        let (ff1, ff2) = faces(1)?;
        let rc = side(&ff1.oriented(Orientation::Forward), &ff2.oriented(Orientation::Forward), 1)?;

        // calculate the connected faces
        let (fa, fb) = faces(i_edge)?;
        let choix = side(&fa, &fb, i_edge)?;
        (*f1, *f2) = if rc % 2 != choix % 2 { (fb, fa) } else { (fa, fb) };
        Ok(())
    }
}

/// A chamfer at the vertex where it ends.
struct ChamferEnd {
    spine: HSpine,
    /// It starts there.
    isfirst: bool,
    f: [Face; 2],
    /// The distance on each of the faces.
    d: [f64; 2],
}

/// The distances of two chamfers on the first face that both have. Without one, 0: then no spine gets longer.
fn common_face(a: &ChamferEnd, b: &ChamferEnd) -> (f64, f64) {
    for (fa, &da) in a.f.iter().zip(&a.d) {
        for (fb, &db) in b.f.iter().zip(&b.d) {
            if fa.is_same(fb) {
                return (da, db);
            }
        }
    }
    (0.0, 0.0)
}
