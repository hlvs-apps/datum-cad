// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFi3d_FilBuilder.{hxx,cxx}`: fillets.

use std::f64::consts::PI;
use std::ops::{Deref, DerefMut};
use std::rc::Rc;

use occt_blend::blend::{
    BlendCurvPointFuncInv, BlendFuncInv, BlendFunction, BlendPoint, BlendRstRstFunction,
    BlendSurfCurvFuncInv, BlendSurfPointFuncInv, BlendSurfRstFunction,
};
use occt_blend::blend_func::{
    BlendFuncConstRad, BlendFuncConstRadInv, BlendFuncEvolRad, BlendFuncEvolRadInv, SectionShape,
};
use occt_blend::chfids::{
    AnySpine, ChFiDSCircSection, ChFiDSFilSpine, ErrorStatus, HElSpine, HSpine, HStripe, HSurfData, State as ChFiDSState,
    TypeOfConcavity,
};
use occt_blend::linear::{std_max, std_min};
use occt_brepadaptor::{BRepAdaptorSurface, CurveAdaptor, CurveOnSurface};
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, SurfaceType};
use occt_geomfill::law::{HLawFunction, LawFunc, LawFunction};
use occt_gp::{elslib, precision, Circ, Pnt, Pnt2d, XY};
use occt_math::function::Function;
use occt_math::{FunctionRoot, Vector};
use occt_topo::{topods, Builder as BRepBuilder, Edge, Face, Orientation, Shape, State, Vertex};

use super::builder_0::{edge_from_v1, evalconti, index_of_surf_data};
use super::builder_6::fil_vertex;
use super::{Builder, BuilderKind, FilletShape, SearchSing};
use crate::brep_blend::{
    CurvPointRadInv, HArc, HDomain, Line, RstRstConstRad, RstRstEvolRad, SurfCurvConstRadInv, SurfCurvEvolRadInv,
    SurfPointConstRadInv, SurfPointEvolRadInv, SurfRstConstRad, SurfRstEvolRad, Walking,
};
use crate::error::{Error, Result};

/// `ChFi3d_FilBuilder`: fillets.
pub struct FilBuilder(Builder);

impl Deref for FilBuilder {
    type Target = Builder;
    fn deref(&self) -> &Builder {
        &self.0
    }
}

impl DerefMut for FilBuilder {
    fn deref_mut(&mut self) -> &mut Builder {
        &mut self.0
    }
}

fn section_shape(f_shape: FilletShape) -> SectionShape {
    match f_shape {
        FilletShape::Rational => SectionShape::Rational,
        FilletShape::QuasiAngular => SectionShape::QuasiAngular,
        FilletShape::Polynomial => SectionShape::Polynomial,
    }
}

impl FilBuilder {
    /// `ChFi3d_FilBuilder(S, FShape = ChFi3d_Rational, Ta = 1.0e-2)`.
    pub fn new(s: &Shape, f_shape: FilletShape, ta: f64) -> Self {
        FilBuilder(Builder::new(s, ta, BuilderKind::Fil(section_shape(f_shape))))
    }

    /// The base class part of the constructor of `FilletSurf_InternalBuilder`.
    pub(crate) fn new_fillet_surf(s: &Shape, f_shape: FilletShape, ta: f64) -> Self {
        FilBuilder(Builder::new(s, ta, BuilderKind::FilletSurf(section_shape(f_shape))))
    }

    /// `SetFilletShape(FShape)`.
    pub fn set_fillet_shape(&mut self, f_shape: FilletShape) {
        if let BuilderKind::Fil(s) | BuilderKind::FilletSurf(s) = &mut self.0.kind {
            *s = section_shape(f_shape);
        }
    }

    /// `GetFilletShape()`.
    pub fn get_fillet_shape(&self) -> FilletShape {
        match self.0.fil_shape() {
            Ok(SectionShape::QuasiAngular) => FilletShape::QuasiAngular,
            Ok(SectionShape::Polynomial) => FilletShape::Polynomial,
            _ => FilletShape::Rational,
        }
    }
}

impl Builder {
    /// `myShape` of `ChFi3d_FilBuilder`.
    pub(crate) fn fil_shape(&self) -> Result<SectionShape> {
        match self.kind {
            BuilderKind::Fil(s) | BuilderKind::FilletSurf(s) => Ok(s),
            BuilderKind::Ch(_) => Err(Error::Domain("ChFi3d_FilBuilder: a builder of chamfers")),
        }
    }
}

/// A handle that the C++ uses without a look whether it is null.
fn there<T>(h: Option<T>, what: &'static str) -> Result<T> {
    h.ok_or(Error::NoSuchObject(what))
}

/// `Standard_Failure`: a walk or an approximation of a surface without a second way failed.
pub(crate) fn failure(what: &str) -> Error {
    Error::Message(what.to_string())
}

/// `occ::down_cast<ChFiDS_FilSpine>(Spine)`.
fn fil_spine(spine: &AnySpine) -> Result<&ChFiDSFilSpine> {
    spine.as_fil().ok_or(Error::Construction("PerformSurf : this is not the spine of a fillet"))
}

/// `fsp->Law(HGuide)`.
fn law_of(fsp: &ChFiDSFilSpine, h_guide: &HElSpine) -> Result<LawFunc> {
    Ok(LawFunc::from_composite(there(fsp.law(h_guide), "ChFi3d_FilBuilder: no law")?.clone()))
}

/// `MaxRad`, ChFi3d_FilBuilder.cxx line 77: the radius of an edge, or the largest of the contour when it changes.
pub(crate) fn max_rad(fsp: &ChFiDSFilSpine, e: &Edge) -> Result<f64> {
    let ie = fsp.index_of_edge(e);
    if fsp.is_constant_on_index(ie)? {
        Ok(fsp.radius_on_index(ie)?)
    } else {
        Ok(fsp.max_rad_from_seq_and_laws()?)
    }
}

/// `SimulParams`, ChFi3d_FilBuilder.cxx line 112: `(MaxStep, Fleche)`, the step and the deflection of a simulation.
fn simul_params(h_guide: &HElSpine, fsp: &ChFiDSFilSpine) -> Result<(f64, f64)> {
    let guide = h_guide.get();
    let (la, fi) = (guide.last_parameter(), guide.first_parameter());
    let longueur = la - fi;
    let mut radiussect = 0.0;
    if fsp.is_constant() {
        radiussect = fsp.radius()?;
    } else {
        let mut lc = law_of(fsp, h_guide)?;
        for i in 0..=5 {
            let temp = lc.value(fi + f64::from(i) * longueur * 0.2)?;
            if temp > radiussect {
                radiussect = temp;
            }
        }
    }
    Ok((longueur * 0.05, radiussect * 0.05))
}

/// A section of a simulation.
pub(crate) fn circ_section((p1, p2, ci): (f64, f64, Circ)) -> ChFiDSCircSection {
    let mut section = ChFiDSCircSection::new();
    section.set_circ(ci, p1, p2);
    section
}

/// `petitchoix`: the choice of the functions with a restriction, from the orientation of the face and the choice of the
/// fillet.
fn petit_choix(or: Orientation, choix: i32) -> i32 {
    let petitchoix = if or == Orientation::Reversed { 3 } else { 1 };
    if choix % 2 == 0 {
        petitchoix + 1
    } else {
        petitchoix
    }
}

fn pnt2d((u, v): (f64, f64)) -> Pnt2d {
    Pnt2d::new(u, v)
}

/// The functions of a ball that rolls between two faces.
enum Rolling {
    Const(Box<(BlendFuncConstRad, BlendFuncConstRadInv)>),
    Evol(Box<(BlendFuncEvolRad, BlendFuncEvolRadInv)>),
}

impl Rolling {
    fn new(
        fsp: &ChFiDSFilSpine,
        h_guide: &HElSpine,
        s1: &BRepAdaptorSurface,
        s2: &BRepAdaptorSurface,
        choix: i32,
        shape: SectionShape,
    ) -> Result<Self> {
        let (s1, s2, guide) = (s1.to_surface(), s2.to_surface(), h_guide.get().adaptor());
        if fsp.is_constant() {
            let mut func = BlendFuncConstRad::new(s1.clone(), s2.clone(), guide.clone());
            let mut f_inv = BlendFuncConstRadInv::new(s1, s2, guide);
            func.set(fsp.radius()?, choix);
            f_inv.set(fsp.radius()?, choix);
            func.set_section_shape(shape);
            Ok(Rolling::Const(Box::new((func, f_inv))))
        } else {
            let law = law_of(fsp, h_guide)?;
            let mut func = BlendFuncEvolRad::new(s1.clone(), s2.clone(), guide.clone(), law.clone());
            let mut f_inv = BlendFuncEvolRadInv::new(s1, s2, guide, law);
            func.set_choix(choix);
            f_inv.set_choix(choix);
            func.set_section_shape(shape);
            Ok(Rolling::Evol(Box::new((func, f_inv))))
        }
    }

    fn functions(&mut self) -> (&mut dyn BlendFunction, &mut dyn BlendFuncInv) {
        match self {
            Rolling::Const(f) => (&mut f.0, &mut f.1),
            Rolling::Evol(f) => (&mut f.0, &mut f.1),
        }
    }

    /// `Func.Section(..)` at a section of the walk.
    fn section(&mut self, p: &BlendPoint) -> Result<ChFiDSCircSection> {
        let ((u1, v1), (u2, v2)) = (p.parameters_on_s1()?, p.parameters_on_s2()?);
        let w = p.parameter();
        Ok(circ_section(match self {
            Rolling::Const(f) => f.0.section_circ(w, u1, v1, u2, v2)?,
            Rolling::Evol(f) => f.0.section_circ(w, u1, v1, u2, v2)?,
        }))
    }
}

/// A support that is a restriction of a face, and the face whose restriction it was at first.
#[derive(Clone, Copy)]
struct Restriction<'a> {
    hs: &'a BRepAdaptorSurface,
    i: &'a HDomain,
    pc: &'a HArc,
    h_sref: &'a BRepAdaptorSurface,
    p_cref: &'a HArc,
}

impl Restriction<'_> {
    /// `Adaptor3d_CurveOnSurface` with `Load(PC, HS)`.
    fn curve(&self) -> Result<CurveAdaptor> {
        Ok(CurveOnSurface::new(self.pc.curve().clone(), self.hs.to_surface())?.into())
    }
}

/// The functions of a ball that rolls between a face and a restriction.
enum RollingRst {
    Const(Box<(SurfRstConstRad, BlendFuncConstRadInv, SurfPointConstRadInv, SurfCurvConstRadInv)>),
    Evol(Box<(SurfRstEvolRad, BlendFuncEvolRadInv, SurfPointEvolRadInv, SurfCurvEvolRadInv)>),
}

impl RollingRst {
    /// `evol_ref`: the simulation with a law does not give the function the first face of the restriction.
    fn new(
        fsp: &ChFiDSFilSpine,
        h_guide: &HElSpine,
        face: &BRepAdaptorSurface,
        or: Orientation,
        rst: &Restriction<'_>,
        choix: i32,
        shape: SectionShape,
        evol_ref: bool,
    ) -> Result<Self> {
        let (s, guide, hc) = (face.to_surface(), h_guide.get().adaptor(), rst.curve()?);
        let (s_rst, pc) = (rst.hs.to_surface(), rst.pc.curve().clone());
        let (s_ref, p_cref) = (rst.h_sref.to_surface(), rst.p_cref.curve());
        let petitchoix = petit_choix(or, choix);
        if fsp.is_constant() {
            let mut func = SurfRstConstRad::new(s.clone(), s_rst, pc, guide.clone())?;
            func.set_restriction(&s_ref, p_cref)?;
            let mut finvc = SurfCurvConstRadInv::new(s.clone(), hc, guide.clone());
            let mut finvp = SurfPointConstRadInv::new(s.clone(), guide.clone());
            let mut finv = BlendFuncConstRadInv::new(s, s_ref, guide);
            finv.set_curve(false, p_cref)?;
            let rad = fsp.radius()?;
            finv.set(rad, choix);
            finvc.set(rad, petitchoix);
            finvp.set(rad, petitchoix);
            func.set(rad, petitchoix);
            func.set_section_shape(shape);
            Ok(RollingRst::Const(Box::new((func, finv, finvp, finvc))))
        } else {
            let law = law_of(fsp, h_guide)?;
            let mut func = SurfRstEvolRad::new(s.clone(), s_rst, pc, guide.clone(), law.clone())?;
            if evol_ref {
                func.set_restriction(&s_ref, p_cref)?;
            }
            let mut finvc = SurfCurvEvolRadInv::new(s.clone(), hc, guide.clone(), law.clone());
            let mut finvp = SurfPointEvolRadInv::new(s.clone(), guide.clone(), law.clone());
            let mut finv = BlendFuncEvolRadInv::new(s, s_ref, guide, law);
            finv.set_curve(false, p_cref)?;
            finv.set_choix(choix);
            finvc.set_choix(petitchoix);
            finvp.set_choix(petitchoix);
            func.set_choix(petitchoix);
            func.set_section_shape(shape);
            Ok(RollingRst::Evol(Box::new((func, finv, finvp, finvc))))
        }
    }

    fn functions(
        &mut self,
    ) -> (
        &mut dyn BlendSurfRstFunction,
        &mut dyn BlendFuncInv,
        &mut dyn BlendSurfPointFuncInv,
        &mut dyn BlendSurfCurvFuncInv,
    ) {
        match self {
            RollingRst::Const(f) => (&mut f.0, &mut f.1, &mut f.2, &mut f.3),
            RollingRst::Evol(f) => (&mut f.0, &mut f.1, &mut f.2, &mut f.3),
        }
    }

    fn section(&mut self, p: &BlendPoint) -> Result<ChFiDSCircSection> {
        let (u, v) = p.parameters_on_s()?;
        let (w, param) = (p.parameter_on_c()?, p.parameter());
        Ok(circ_section(match self {
            RollingRst::Const(f) => f.0.section_circ(param, u, v, w)?,
            RollingRst::Evol(f) => f.0.section_circ(param, u, v, w)?,
        }))
    }
}

/// The functions of a ball that rolls between two restrictions.
enum RollingRstRst {
    Const(Box<(RstRstConstRad, SurfCurvConstRadInv, CurvPointRadInv, SurfCurvConstRadInv, CurvPointRadInv)>),
    Evol(Box<(RstRstEvolRad, SurfCurvEvolRadInv, CurvPointRadInv, SurfCurvEvolRadInv, CurvPointRadInv)>),
}

impl RollingRstRst {
    fn new(
        fsp: &ChFiDSFilSpine,
        h_guide: &HElSpine,
        rst1: &Restriction<'_>,
        or1: Orientation,
        rst2: &Restriction<'_>,
        or2: Orientation,
        choix: i32,
        shape: SectionShape,
    ) -> Result<Self> {
        let guide = h_guide.get().adaptor();
        let (hc1, hc2) = (rst1.curve()?, rst2.curve()?);
        let (s1, s2) = (rst1.hs.to_surface(), rst2.hs.to_surface());
        let (pc1, pc2) = (rst1.pc.curve().clone(), rst2.pc.curve().clone());
        let (s_ref1, s_ref2) = (rst1.h_sref.to_surface(), rst2.h_sref.to_surface());
        let (p_cref1, p_cref2) = (rst1.p_cref.curve(), rst2.p_cref.curve());
        let ch1 = if or1 == Orientation::Reversed { 3 } else { 1 };
        let ch2 = if or2 == Orientation::Reversed { 3 } else { 2 };
        let mut finvp1 = CurvPointRadInv::new(guide.clone(), hc2.clone());
        let mut finvp2 = CurvPointRadInv::new(guide.clone(), hc1.clone());
        finvp1.set_choix(choix);
        finvp2.set_choix(choix);
        if fsp.is_constant() {
            let mut func = RstRstConstRad::new(s1, pc1, s2, pc2, guide.clone())?;
            func.set_restriction(&s_ref1, p_cref1, &s_ref2, p_cref2)?;
            let mut finv1 = SurfCurvConstRadInv::new(s_ref1, hc2, guide.clone());
            let mut finv2 = SurfCurvConstRadInv::new(s_ref2, hc1, guide);
            finv1.set_curve(p_cref1)?;
            finv2.set_curve(p_cref2)?;
            let rad = fsp.radius()?;
            finv1.set(rad, ch1);
            finv2.set(rad, ch2);
            func.set(rad, choix);
            func.set_section_shape(shape);
            Ok(RollingRstRst::Const(Box::new((func, finv1, finvp1, finv2, finvp2))))
        } else {
            let law = law_of(fsp, h_guide)?;
            let mut func = RstRstEvolRad::new(s1, pc1, s2, pc2, guide.clone(), law.clone())?;
            func.set_restriction(&s_ref1, p_cref1, &s_ref2, p_cref2)?;
            let mut finv1 = SurfCurvEvolRadInv::new(s_ref1, hc2, guide.clone(), law.clone());
            let mut finv2 = SurfCurvEvolRadInv::new(s_ref2, hc1, guide, law);
            finv1.set_curve(p_cref1)?;
            finv2.set_curve(p_cref2)?;
            finv1.set_choix(ch1);
            finv2.set_choix(ch2);
            func.set_choix(choix);
            func.set_section_shape(shape);
            Ok(RollingRstRst::Evol(Box::new((func, finv1, finvp1, finv2, finvp2))))
        }
    }

    fn functions(
        &mut self,
    ) -> (
        &mut dyn BlendRstRstFunction,
        &mut dyn BlendSurfCurvFuncInv,
        &mut dyn BlendCurvPointFuncInv,
        &mut dyn BlendSurfCurvFuncInv,
        &mut dyn BlendCurvPointFuncInv,
    ) {
        match self {
            RollingRstRst::Const(f) => (&mut f.0, &mut f.1, &mut f.2, &mut f.3, &mut f.4),
            RollingRstRst::Evol(f) => (&mut f.0, &mut f.1, &mut f.2, &mut f.3, &mut f.4),
        }
    }

    fn section(&mut self, p: &BlendPoint) -> Result<ChFiDSCircSection> {
        let (u, v, param) = (p.parameter_on_c1()?, p.parameter_on_c2()?, p.parameter());
        Ok(circ_section(match self {
            RollingRstRst::Const(f) => f.0.section_circ(param, u, v)?,
            RollingRstRst::Evol(f) => f.0.section_circ(param, u, v)?,
        }))
    }
}

/// What a walk between a face and a restriction gets of the caller.
struct RstWalk<'a> {
    first: &'a mut f64,
    last: &'a mut f64,
    decroch: &'a mut bool,
    inside: bool,
    appro: bool,
    forward: bool,
    rec_p: bool,
    rec_s: bool,
    rec_rst: bool,
    soldep: &'a Vector,
}

impl FilBuilder {
    /// `ChFi3d_FilBuilder::Add`, ChFi3d_FilBuilder.cxx line 197: a contour that starts at an edge and follows the edges
    /// that are tangent to it.
    pub fn add_edge(&mut self, e: &Edge) -> Result<()> {
        if self.contains(e) != 0 || !self.my_ef_map.contains(e) {
            return Ok(());
        }
        let mut fil = ChFiDSFilSpine::with_tol(self.tolesp);
        fil.set_edges(&e.oriented(Orientation::Forward));
        let spine = HSpine::new(AnySpine::Fil(fil));
        let stripe = HStripe::default();
        stripe.change(|s| s.set_spine(spine.clone()));
        if self.perform_element(&spine, -1.0, &Face::default())? {
            self.perform_extremity(&spine)?;
            spine.change(|s| s.load())?;
            self.my_list_stripe.push(stripe);
        }
        Ok(())
    }

    /// `ChFi3d_FilBuilder::Add`, ChFi3d_FilBuilder.cxx line 222: the same with a radius.
    pub fn add(&mut self, radius: f64, e: &Edge) -> Result<()> {
        self.add_edge(e)?;
        let ic = self.contains(e);
        if ic != 0 {
            self.set_radius_on_edge(radius, ic, e)?;
        }
        Ok(())
    }

    /// Reads or changes the guideline of a contour, `None` when there is no such contour.
    fn on_contour<R>(&self, ic: i32, f: impl FnOnce(&mut ChFiDSFilSpine) -> Result<R>) -> Result<Option<R>> {
        if ic > self.nb_elements() {
            return Ok(None);
        }
        let of = |s: &mut AnySpine| f(there(s.as_fil_mut(), "ChFi3d_FilBuilder: not the spine of a fillet")?);
        self.value(ic)?.change(of).map(Some)
    }

    /// `ChFi3d_FilBuilder::SetRadius`, ChFi3d_FilBuilder.cxx line 234: a law on an edge of a contour.
    pub fn set_radius_law(&mut self, c: &HLawFunction, ic: i32, iin_c: i32) -> Result<()> {
        self.on_contour(ic, |fsp| {
            fsp.set_radius_law(c, iin_c);
            Ok(())
        })?;
        Ok(())
    }

    /// `ChFi3d_FilBuilder::IsConstant`, ChFi3d_FilBuilder.cxx line 245.
    pub fn is_constant(&mut self, ic: i32) -> Result<bool> {
        Ok(self.on_contour(ic, |fsp| Ok(fsp.is_constant()))?.unwrap_or(false))
    }

    /// `ChFi3d_FilBuilder::Radius`, ChFi3d_FilBuilder.cxx line 257: -1 when there is no such contour.
    pub fn radius(&mut self, ic: i32) -> Result<f64> {
        Ok(self.on_contour(ic, |fsp| Ok(fsp.radius()?))?.unwrap_or(-1.0))
    }

    /// `ChFi3d_FilBuilder::ResetContour`, ChFi3d_FilBuilder.cxx line 269: forgets the radii.
    pub fn reset_contour(&mut self, ic: i32) -> Result<()> {
        self.on_contour(ic, |fsp| Ok(fsp.reset(true)?))?;
        Ok(())
    }

    /// `ChFi3d_FilBuilder::SetRadius`, ChFi3d_FilBuilder.cxx line 280.
    pub fn set_radius_on_edge(&mut self, radius: f64, ic: i32, e: &Edge) -> Result<()> {
        self.on_contour(ic, |fsp| Ok(fsp.set_radius_on_edge(radius, e)?))?;
        Ok(())
    }

    /// `ChFi3d_FilBuilder::UnSet`, ChFi3d_FilBuilder.cxx line 291.
    pub fn unset_edge(&mut self, ic: i32, e: &Edge) -> Result<()> {
        self.on_contour(ic, |fsp| Ok(fsp.unset_radius_on_edge(e)?))?;
        Ok(())
    }

    /// `ChFi3d_FilBuilder::SetRadius`, ChFi3d_FilBuilder.cxx line 302.
    pub fn set_radius_on_vertex(&mut self, radius: f64, ic: i32, v: &Vertex) -> Result<()> {
        self.on_contour(ic, |fsp| Ok(fsp.set_radius_on_vertex(radius, v)?))?;
        Ok(())
    }

    /// `ChFi3d_FilBuilder::UnSet`, ChFi3d_FilBuilder.cxx line 313.
    pub fn unset_vertex(&mut self, ic: i32, v: &Vertex) -> Result<()> {
        self.on_contour(ic, |fsp| Ok(fsp.unset_radius_on_vertex(v)?))?;
        Ok(())
    }

    /// `ChFi3d_FilBuilder::SetRadius`, ChFi3d_FilBuilder.cxx line 324: a radius at a place from 0 to 1 on an edge.
    pub fn set_radius(&mut self, uand_r: &XY, ic: i32, iin_c: i32) -> Result<()> {
        self.on_contour(ic, |fsp| Ok(fsp.set_radius_at(uand_r, iin_c)?))?;
        Ok(())
    }

    /// `ChFi3d_FilBuilder::IsConstant`, ChFi3d_FilBuilder.cxx line 335.
    pub fn is_constant_on_edge(&mut self, ic: i32, e: &Edge) -> Result<bool> {
        Ok(self.on_contour(ic, |fsp| Ok(fsp.is_constant_on_index(fsp.index_of_edge(e))?))?.unwrap_or(false))
    }

    /// `ChFi3d_FilBuilder::Radius`, ChFi3d_FilBuilder.cxx line 347: -1 when there is no such contour.
    pub fn radius_on_edge(&mut self, ic: i32, e: &Edge) -> Result<f64> {
        Ok(self.on_contour(ic, |fsp| Ok(fsp.radius_on_edge(e)?))?.unwrap_or(-1.0))
    }

    /// `ChFi3d_FilBuilder::GetBounds`, ChFi3d_FilBuilder.cxx line 359: the bounds of the law on an edge.
    pub fn get_bounds(&mut self, ic: i32, e: &Edge, f: &mut f64, l: &mut f64) -> Result<bool> {
        let bounds = self.on_contour(ic, |fsp| Ok(fsp.change_law(e)?.bounds()?))?;
        if let Some(b) = bounds {
            (*f, *l) = b;
        }
        Ok(bounds.is_some())
    }

    /// `ChFi3d_FilBuilder::GetLaw`, ChFi3d_FilBuilder.cxx line 376: `None` when there is no such contour.
    pub fn get_law(&mut self, ic: i32, e: &Edge) -> Result<Option<HLawFunction>> {
        self.on_contour(ic, |fsp| Ok(HLawFunction::new(fsp.change_law(e)?.clone())))
    }

    /// `ChFi3d_FilBuilder::SetLaw`, ChFi3d_FilBuilder.cxx line 388.
    pub fn set_law(&mut self, ic: i32, e: &Edge, l: &HLawFunction) -> Result<()> {
        self.on_contour(ic, |fsp| {
            *fsp.change_law(e)? = (**l).clone();
            Ok(())
        })?;
        Ok(())
    }
}

// `ChFi3d_ChBuilder` has the same functions.
impl Builder {
    /// `ChFi3d_FilBuilder::Simulate`, ChFi3d_FilBuilder.cxx line 402: computes the sections of a contour.
    pub fn simulate(&mut self, ic: i32) -> Result<()> {
        let Some(mut stripe) = self.stripe(ic) else { return Ok(()) };
        self.perform_set_of_surf(&mut stripe, true)
    }

    /// The contour with an index from 1.
    fn stripe(&self, ic: i32) -> Option<HStripe> {
        usize::try_from(ic).ok().and_then(|i| self.my_list_stripe.get(i.checked_sub(1)?)).cloned()
    }

    /// `ChFi3d_FilBuilder::NbSurf`, ChFi3d_FilBuilder.cxx line 439: 0 when there is no such contour.
    pub fn nb_surf(&self, ic: i32) -> Result<i32> {
        Ok(self.stripe(ic).map_or(0, |s| s.get().set_of_surf_data().len() as i32))
    }

    /// `ChFi3d_FilBuilder::Sect`, ChFi3d_FilBuilder.cxx line 455: the sections of a surface of a contour after
    /// `simulate`.
    pub fn sect(&self, ic: i32, is: i32) -> Result<Option<Rc<Vec<ChFiDSCircSection>>>> {
        let Some(stripe) = self.stripe(ic) else { return Ok(None) };
        let stripe = stripe.get();
        let i = usize::try_from(is).ok().and_then(|i| i.checked_sub(1));
        let sd = i.and_then(|i| stripe.set_of_surf_data().get(i)).ok_or(Error::OutOfRange("ChFi3d_FilBuilder::Sect"))?;
        Ok(sd.get().simul().cloned())
    }

    /// `ChFi3d_FilBuilder::SimulKPart`, ChFi3d_FilBuilder.cxx line 475: the sections of a cylinder, a torus or a sphere.
    pub fn fil_simul_kpart(&self, sd: &HSurfData) -> Result<()> {
        let hds = self.hds();
        let surf = there(hds.ds().surface(sd.get().surf()).surface().cloned(), "ChFi3d_FilBuilder::SimulKPart: no surface")?;
        let at = |on_s: i32, first: bool| -> Result<Pnt2d> {
            let sd = sd.get();
            let fi = sd.interference(on_s);
            Ok(there(fi.p_curve_on_surf(), "ChFi3d_FilBuilder::SimulKPart: no pcurve")?.value(fi.parameter(first))?)
        };
        let (p1f, p1l, p2f, p2l) = (at(1, true)?, at(1, false)?, at(2, true)?, at(2, false)?);
        // The circles of a torus or a sphere, each at an angle.
        let round = |iso: &dyn Fn(f64) -> Circ| {
            let (v1, v2) = (p1f.y(), p2f.y());
            let u1 = std_max(p1f.x(), p2f.x());
            let u2 = std_min(p1l.x(), p2l.x());
            let ang = u2 - u1;
            let n = ((36.0 * ang / PI + 1.0) as i32).max(2);
            let at = |i: i32| u1 + f64::from(i - 1) * (u2 - u1) / f64::from(n - 1);
            (1..=n).map(|i| circ_section((v1, v2, iso(at(i))))).collect::<Vec<_>>()
        };
        let surf = GeomAdaptorSurface::new(&surf)?;
        let sec = match surf.get_type() {
            SurfaceType::Cylinder => {
                let cy = surf.cylinder()?;
                let (u1, u2) = (p1f.x(), p2f.x());
                let v1 = std_max(p1f.y(), p2f.y());
                let v2 = std_min(p1l.y(), p2l.y());
                let iso = |v: f64| circ_section((u1, u2, elslib::cylinder_v_iso(cy.position(), cy.radius(), v)));
                Some(vec![iso(v1), iso(v2)])
            }
            SurfaceType::Torus => {
                let to = surf.torus()?;
                let (majr, minr) = (to.major_radius(), to.minor_radius());
                Some(round(&|u| elslib::torus_u_iso(to.position(), majr, minr, u)))
            }
            SurfaceType::Sphere => {
                let sp = surf.sphere()?;
                Some(round(&|u| elslib::sphere_u_iso(sp.position(), sp.radius(), u)))
            }
            _ => None,
        };
        sd.change(|d| match sec {
            Some(sec) => d.set_simul(Rc::new(sec)),
            None => d.reset_simul(),
        });
        Ok(())
    }

    /// `ChFi3d_FilBuilder::SimulSurf`, ChFi3d_FilBuilder.cxx line 558: the sections between two faces.
    pub fn fil_simul_surf(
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
        let fsp = fil_spine(&sp)?;
        let mut lin = None;
        let (max_step, locfleche) = simul_params(h_guide, fsp)?;
        let p_first = *first;
        if *intf != 0 {
            *first = fsp.first_parameter_of(1)?;
        }
        if *intl != 0 {
            *last = fsp.last_parameter_of(fsp.nb_edges())?;
        }
        let mut rolling = Rolling::new(fsp, h_guide, s1, s2, choix, self.fil_shape()?)?;
        let (func, f_inv) = rolling.functions();
        self.done = self.simul_data(
            data,
            h_guide,
            None,
            &mut lin,
            &s1.to_surface(),
            i1,
            &s2.to_surface(),
            i2,
            func,
            f_inv,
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
        let lin = there(lin, "ChFi3d_FilBuilder::SimulSurf: no line")?;
        let sec = lin.points().iter().map(|p| rolling.section(p)).collect::<Result<Vec<_>>>()?;
        self.simulated(data, &lin, sec, spine, [s1, s2], !forward || inside, intf, intl)?;
        Ok(true)
    }

    /// After the walk of a simulation between two faces: keeps the sections and the ends of the line, and says in `intf`
    /// and `intl` whether the surface ends there or goes on over the next face.
    pub(crate) fn simulated(
        &self,
        data: &HSurfData,
        lin: &Line,
        sec: Vec<ChFiDSCircSection>,
        spine: &HSpine,
        [s1, s2]: [&BRepAdaptorSurface; 2],
        reverse: bool,
        intf: &mut i32,
        intl: &mut i32,
    ) -> Result<()> {
        let of = |p: &BlendPoint| -> Result<[Pnt2d; 2]> { Ok([pnt2d(p.parameters_on_s1()?), pnt2d(p.parameters_on_s2()?)]) };
        let [pf1, pf2] = of(lin.point(1)?)?;
        let [pl1, pl2] = of(lin.point(lin.nb_points())?)?;
        data.change(|d| {
            d.set_simul(Rc::new(sec));
            d.set_2d_points(pf1, pl1, pf2, pl2);
        });
        self.simulated_ends(data, lin, 1)?;

        if *intf != 0 && reverse {
            self.surface_ends(data, spine, [s1, s2], true, intf)?;
        }
        if *intl != 0 {
            self.surface_ends(data, spine, [s1, s2], false, intl)?;
        }
        Ok(())
    }

    /// Says in `at_end` whether a surface that ends on an edge of a face ends there, or goes on over the next face.
    pub(crate) fn surface_ends(
        &self,
        data: &HSurfData,
        spine: &HSpine,
        [s1, s2]: [&BRepAdaptorSurface; 2],
        start: bool,
        at_end: &mut i32,
    ) -> Result<()> {
        let d = data.get();
        for (on_s, s) in [(1, s1), (2, s2)] {
            let cp = d.vertex(start, on_s);
            if cp.is_on_arc() {
                let goes_on = self.search_face(Some(spine), cp, s.face(), &mut Face::default())?;
                *at_end = i32::from(!goes_on);
                if !goes_on {
                    break;
                }
            }
        }
        Ok(())
    }

    /// The four vertices of a simulated surface. The first side of the line lies on the support `on_s`.
    fn simulated_ends(&self, data: &HSurfData, lin: &Line, on_s: i32) -> Result<()> {
        for (start, side) in [(true, 1), (false, 1), (true, 2), (false, 2)] {
            fil_vertex(data, lin, start, side, if side == 1 { on_s } else { 3 - on_s }, self.tolapp3d)?;
        }
        Ok(())
    }

    /// `ChFi3d_FilBuilder::SimulSurf` with a restriction as the support that is not `on_s`, for lines 788 and 1020.
    fn fil_simul_rst(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        (hs, i, or): (&BRepAdaptorSurface, &HDomain, Orientation),
        rst: &Restriction<'_>,
        on_s: i32,
        tol_guide: f64,
        walk: RstWalk<'_>,
    ) -> Result<()> {
        let sp = spine.get();
        let fsp = fil_spine(&sp)?;
        let mut lin = None;
        let (max_step, locfleche) = simul_params(h_guide, fsp)?;
        let p_first = *walk.first;
        let mut rolling = RollingRst::new(fsp, h_guide, hs, or, rst, choix, self.fil_shape()?, false)?;
        let (func, finv, finvp, finvc) = rolling.functions();
        self.done = self.simul_data_rst(
            data,
            h_guide,
            &mut lin,
            &hs.to_surface(),
            i,
            &rst.hs.to_surface(),
            rst.pc,
            rst.i,
            walk.decroch,
            func,
            finv,
            finvp,
            finvc,
            p_first,
            max_step,
            locfleche,
            tol_guide,
            walk.first,
            walk.last,
            walk.soldep,
            4,
            walk.inside,
            walk.appro,
            walk.forward,
            walk.rec_p,
            walk.rec_s,
            walk.rec_rst,
        )?;
        if !self.done {
            return Err(failure("SimulSurf : Failed process!"));
        }
        let lin = there(lin, "ChFi3d_FilBuilder::SimulSurf: no line")?;
        let sec = lin.points().iter().map(|p| rolling.section(p)).collect::<Result<Vec<_>>>()?;
        let of = |p: &BlendPoint| -> Result<[Pnt2d; 2]> { Ok([pnt2d(p.parameters_on_s()?), pnt2d(p.parameters_on_s2()?)]) };
        let [pf, ppcf] = of(lin.point(1)?)?;
        let [pl, ppcl] = of(lin.point(lin.nb_points())?)?;
        data.change(|d| {
            d.set_simul(Rc::new(sec));
            if on_s == 1 {
                d.set_2d_points(pf, pl, ppcf, ppcl);
            } else {
                d.set_2d_points(ppcf, ppcl, pf, pl);
            }
        });
        self.simulated_ends(data, &lin, on_s)
    }

    /// `ChFi3d_FilBuilder::PerformSurf` with a restriction as the support that is not `on_s`, for lines 1721 and 1894.
    fn fil_perform_rst(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        (hs, i, or): (&BRepAdaptorSurface, &HDomain, Orientation),
        rst: &Restriction<'_>,
        on_s: i32,
        (max_step, fleche, tol_guide): (f64, f64, f64),
        walk: RstWalk<'_>,
    ) -> Result<()> {
        let mut data = there(seq_data.first(), "ChFi3d_FilBuilder::PerformSurf: no SurfData")?.clone();
        let sp = spine.get();
        let fsp = fil_spine(&sp)?;
        let mut lin = None;
        let p_first = *walk.first;
        let mut rolling = RollingRst::new(fsp, h_guide, hs, or, rst, choix, self.fil_shape()?, true)?;
        let (func, finv, finvp, finvc) = rolling.functions();
        let (s, s_rst) = (hs.to_surface(), rst.hs.to_surface());
        self.done = self.compute_data_rst(
            &mut data,
            h_guide,
            &mut lin,
            &s,
            i,
            &s_rst,
            rst.pc,
            rst.i,
            walk.decroch,
            func,
            finv,
            finvp,
            finvc,
            p_first,
            max_step,
            fleche,
            tol_guide,
            walk.first,
            walk.last,
            walk.soldep,
            walk.inside,
            walk.appro,
            walk.forward,
            walk.rec_p,
            walk.rec_s,
            walk.rec_rst,
        )?;
        self.walked(spine)?;
        let or = hs.face().orientation();
        let (s1, s2) = if on_s == 1 { (&s, &s_rst) } else { (&s_rst, &s) };
        self.done = self.complete_data_rst(&mut data, func, &mut lin, s1, s2, or, on_s == 2)?;
        self.approximated()?;
        if func.get_minimal_distance()? <= 100.0 * self.tolapp3d {
            self.fil_split_surf(seq_data, &there(lin, "ChFi3d_FilBuilder::PerformSurf: no line")?)?;
        }
        Ok(())
    }

    /// After a walk that has no second way.
    fn walked(&self, spine: &HSpine) -> Result<()> {
        if !self.done {
            spine.change(|s| s.set_error_status(ErrorStatus::WalkingFailure));
            return Err(failure("PerformSurf : Failed processing!"));
        }
        Ok(())
    }

    /// After `CompleteData`.
    pub(crate) fn approximated(&self) -> Result<()> {
        if !self.done {
            return Err(failure("PerformSurf : Failed approximation!"));
        }
        Ok(())
    }

    /// `ChFi3d_FilBuilder::SimulSurf`, ChFi3d_FilBuilder.cxx line 788: the support 1 is a restriction.
    pub fn fil_simul_surf_rst1(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        pc1: &HArc,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &HArc,
        decroch1: &mut bool,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        or2: Orientation,
        _fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
        soldep: &Vector,
    ) -> Result<()> {
        let rst = Restriction { hs: hs1, i: i1, pc: pc1, h_sref: h_sref1, p_cref: p_cref1 };
        let walk = RstWalk { first, last, decroch: decroch1, inside, appro, forward, rec_p, rec_s, rec_rst, soldep };
        self.fil_simul_rst(data, h_guide, spine, choix, (hs2, i2, or2), &rst, 2, tol_guide, walk)
    }

    /// `ChFi3d_FilBuilder::SimulSurf`, ChFi3d_FilBuilder.cxx line 1020: the support 2 is a restriction.
    pub fn fil_simul_surf_rst2(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        pc2: &HArc,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &HArc,
        decroch2: &mut bool,
        _fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
        soldep: &Vector,
    ) -> Result<()> {
        let rst = Restriction { hs: hs2, i: i2, pc: pc2, h_sref: h_sref2, p_cref: p_cref2 };
        let walk = RstWalk { first, last, decroch: decroch2, inside, appro, forward, rec_p, rec_s, rec_rst, soldep };
        self.fil_simul_rst(data, h_guide, spine, choix, (hs1, i1, or1), &rst, 1, tol_guide, walk)
    }

    /// `ChFi3d_FilBuilder::SimulSurf`, ChFi3d_FilBuilder.cxx line 1252: both supports are restrictions.
    pub fn fil_simul_surf_rst_rst(
        &mut self,
        data: &mut HSurfData,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        pc1: &HArc,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &HArc,
        decroch1: &mut bool,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        pc2: &HArc,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &HArc,
        decroch2: &mut bool,
        or2: Orientation,
        _fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p1: bool,
        rec_rst1: bool,
        rec_p2: bool,
        rec_rst2: bool,
        soldep: &Vector,
    ) -> Result<()> {
        let sp = spine.get();
        let fsp = fil_spine(&sp)?;
        let mut lin = None;
        let (max_step, locfleche) = simul_params(h_guide, fsp)?;
        let p_first = *first;
        let rst1 = Restriction { hs: hs1, i: i1, pc: pc1, h_sref: h_sref1, p_cref: p_cref1 };
        let rst2 = Restriction { hs: hs2, i: i2, pc: pc2, h_sref: h_sref2, p_cref: p_cref2 };
        let mut rolling = RollingRstRst::new(fsp, h_guide, &rst1, or1, &rst2, or2, choix, self.fil_shape()?)?;
        let (func, finv1, finvp1, finv2, finvp2) = rolling.functions();
        self.done = self.simul_data_rst_rst(
            data,
            h_guide,
            &mut lin,
            &hs1.to_surface(),
            pc1,
            i1,
            decroch1,
            &hs2.to_surface(),
            pc2,
            i2,
            decroch2,
            func,
            finv1,
            finvp1,
            finv2,
            finvp2,
            p_first,
            max_step,
            locfleche,
            tol_guide,
            first,
            last,
            soldep,
            4,
            inside,
            appro,
            forward,
            rec_p1,
            rec_rst1,
            rec_p2,
            rec_rst2,
        )?;
        if !self.done {
            return Err(failure("SimulSurf : Failed processing!"));
        }
        let lin = there(lin, "ChFi3d_FilBuilder::SimulSurf: no line")?;
        let sec = lin.points().iter().map(|p| rolling.section(p)).collect::<Result<Vec<_>>>()?;
        data.change(|d| d.set_simul(Rc::new(sec)));
        self.simulated_ends(data, &lin, 1)
    }

    /// `ChFi3d_FilBuilder::PerformFirstSection`, ChFi3d_FilBuilder.cxx line 1500: solves for the section at a parameter of the guide,
    /// and says where its two contacts lie on the faces.
    pub fn fil_perform_first_section(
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
        let fsp = fil_spine(&sp)?;
        let tol_guide = h_guide.get().resolution(self.tolapp3d);
        let mut rolling = Rolling::new(fsp, h_guide, s1, s2, choix, self.fil_shape()?)?;
        let mut the_walk = Walking::new(s1.to_surface(), s2.to_surface(), i1.clone(), i2.clone(), h_guide.get());
        Ok(the_walk.perform_first_section(rolling.functions().0, par, sol_dep, self.tolapp3d, tol_guide, pos1, pos2)?)
    }

    /// `ChFi3d_FilBuilder::PerformSurf`, ChFi3d_FilBuilder.cxx line 1538: the surface between two faces. `false` when the walk
    /// fails and another way may do.
    pub fn fil_perform_surf(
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
        let mut data = there(seq_data.first(), "ChFi3d_FilBuilder::PerformSurf: no SurfData")?.clone();
        let sp = spine.get();
        let fsp = fil_spine(&sp)?;
        let (mut gd1, mut gd2, mut gf1, mut gf2) = (false, false, false, false);
        let mut lin = None;
        let or = s1.face().orientation();
        let p_first = *first;
        if *intf != 0 {
            *first = fsp.first_parameter_of(1)?;
        }
        if *intl != 0 {
            *last = fsp.last_parameter_of(fsp.nb_edges())?;
        }
        let mut rolling = Rolling::new(fsp, h_guide, s1, s2, choix, self.fil_shape()?)?;
        let (func, f_inv) = rolling.functions();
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
            func,
            f_inv,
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
        self.done = self.complete_data(&mut data, func, &mut lin, &surf1, &surf2, or, gd1, gd2, gf1, gf2, false)?;
        self.approximated()?;
        if func.get_minimal_distance()? <= 100.0 * self.tolapp3d {
            self.fil_split_surf(seq_data, &there(lin, "ChFi3d_FilBuilder::PerformSurf: no line")?)?;
        }
        Ok(true)
    }

    /// `ChFi3d_FilBuilder::PerformSurf`, ChFi3d_FilBuilder.cxx line 1721: the support 1 is a restriction.
    pub fn fil_perform_surf_rst1(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        pc1: &HArc,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &HArc,
        decroch1: &mut bool,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        or2: Orientation,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
        soldep: &Vector,
    ) -> Result<()> {
        let rst = Restriction { hs: hs1, i: i1, pc: pc1, h_sref: h_sref1, p_cref: p_cref1 };
        let walk = RstWalk { first, last, decroch: decroch1, inside, appro, forward, rec_p, rec_s, rec_rst, soldep };
        let steps = (max_step, fleche, tol_guide);
        self.fil_perform_rst(seq_data, h_guide, spine, choix, (hs2, i2, or2), &rst, 2, steps, walk)
    }

    /// `ChFi3d_FilBuilder::PerformSurf`, ChFi3d_FilBuilder.cxx line 1894: the support 2 is a restriction.
    pub fn fil_perform_surf_rst2(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        pc2: &HArc,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &HArc,
        decroch2: &mut bool,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p: bool,
        rec_s: bool,
        rec_rst: bool,
        soldep: &Vector,
    ) -> Result<()> {
        let rst = Restriction { hs: hs2, i: i2, pc: pc2, h_sref: h_sref2, p_cref: p_cref2 };
        let walk = RstWalk { first, last, decroch: decroch2, inside, appro, forward, rec_p, rec_s, rec_rst, soldep };
        let steps = (max_step, fleche, tol_guide);
        self.fil_perform_rst(seq_data, h_guide, spine, choix, (hs1, i1, or1), &rst, 1, steps, walk)
    }

    /// `ChFi3d_FilBuilder::PerformSurf`, ChFi3d_FilBuilder.cxx line 2068: both supports are restrictions.
    pub fn fil_perform_surf_rst_rst(
        &mut self,
        seq_data: &mut Vec<HSurfData>,
        h_guide: &HElSpine,
        spine: &HSpine,
        choix: i32,
        hs1: &BRepAdaptorSurface,
        i1: &HDomain,
        pc1: &HArc,
        h_sref1: &BRepAdaptorSurface,
        p_cref1: &HArc,
        decroch1: &mut bool,
        or1: Orientation,
        hs2: &BRepAdaptorSurface,
        i2: &HDomain,
        pc2: &HArc,
        h_sref2: &BRepAdaptorSurface,
        p_cref2: &HArc,
        decroch2: &mut bool,
        or2: Orientation,
        max_step: f64,
        fleche: f64,
        tol_guide: f64,
        first: &mut f64,
        last: &mut f64,
        inside: bool,
        appro: bool,
        forward: bool,
        rec_p1: bool,
        rec_rst1: bool,
        rec_p2: bool,
        rec_rst2: bool,
        soldep: &Vector,
    ) -> Result<()> {
        let mut data = there(seq_data.first(), "ChFi3d_FilBuilder::PerformSurf: no SurfData")?.clone();
        let sp = spine.get();
        let fsp = fil_spine(&sp)?;
        let mut lin = None;
        let p_first = *first;
        let rst1 = Restriction { hs: hs1, i: i1, pc: pc1, h_sref: h_sref1, p_cref: p_cref1 };
        let rst2 = Restriction { hs: hs2, i: i2, pc: pc2, h_sref: h_sref2, p_cref: p_cref2 };
        let mut rolling = RollingRstRst::new(fsp, h_guide, &rst1, or1, &rst2, or2, choix, self.fil_shape()?)?;
        let (func, finv1, finvp1, finv2, finvp2) = rolling.functions();
        let (s1, s2) = (hs1.to_surface(), hs2.to_surface());
        self.done = self.compute_data_rst_rst(
            &mut data,
            h_guide,
            &mut lin,
            &s1,
            pc1,
            i1,
            decroch1,
            &s2,
            pc2,
            i2,
            decroch2,
            func,
            finv1,
            finvp1,
            finv2,
            finvp2,
            p_first,
            max_step,
            fleche,
            tol_guide,
            first,
            last,
            soldep,
            inside,
            appro,
            forward,
            rec_p1,
            rec_rst1,
            rec_p2,
            rec_rst2,
        )?;
        self.walked(spine)?;
        let or = hs1.face().orientation();
        self.done = self.complete_data_rst_rst(&mut data, func, &mut lin, &s1, &s2, or)?;
        self.approximated()?;
        if func.get_minimal_distance()? <= 100.0 * self.tolapp3d {
            self.fil_split_surf(seq_data, &there(lin, "ChFi3d_FilBuilder::PerformSurf: no line")?)?;
        }
        Ok(())
    }

    /// `ChFi3d_FilBuilder::SplitSurf`, ChFi3d_FilBuilder.cxx line 2274: cuts the surface where it shrinks to a point.
    pub fn fil_split_surf(&mut self, seq_data: &mut Vec<HSurfData>, line: &Rc<Line>) -> Result<()> {
        let nbpnt = line.nb_points();
        if nbpnt < 3 {
            return Ok(());
        }
        let hds = self.hds();
        let dstr = hds.ds();
        let ref_ = there(seq_data.first(), "ChFi3d_FilBuilder::SplitSurf: no SurfData")?.clone();
        let surf = dstr.surface(ref_.get().surf());
        let surf = there(surf.surface(), "ChFi3d_FilBuilder::SplitSurf: no surface")?;
        let (u_first, u_last, ..) = surf.bounds();
        let courbe1: HCurve = surf.u_iso(u_first)?.into();
        let courbe2: HCurve = surf.u_iso(u_last)?.into();
        let mut fonc = SearchSing::new(&courbe1, &courbe2);

        // (1) Finds vi so that iso v=vi is punctual
        let (v_first, v_last) = {
            let d = ref_.get();
            let (i1, i2) = (d.interference_on_s1(), d.interference_on_s2());
            (std_min(i1.first_parameter(), i2.first_parameter()), std_max(i1.last_parameter(), i2.last_parameter()))
        };
        // The width of the fillet at a section. Behind the last one the C++ reads the last one.
        let point = |ii: usize| -> Result<(f64, f64)> {
            let p = line.point(ii.min(nbpnt))?;
            Ok((p.parameter(), p.point_on_s1().distance(&p.point_on_s2())))
        };
        // (1.1) Finds the first point inside
        let mut ii = 1;
        while ii <= nbpnt && point(ii)?.0 < v_first {
            occt_parallel::tick();
            ii += 1;
        }
        if ii == 1 {
            ii += 1;
        }
        let (mut b, mut courant) = point(ii)?;
        let (mut a, mut precedant) = point(ii - 1)?;
        ii += 1;

        // (1.2) Find a minimum by "points"
        let mut les_vi: Vec<f64> = Vec::new();
        while ii <= nbpnt && point(ii)?.0 <= v_last {
            occt_parallel::tick();
            while ii <= nbpnt && point(ii)?.0 < v_last && point(ii)?.0 - b < precision::p_confusion() {
                occt_parallel::tick();
                ii += 1;
            }
            let (c, suivant) = point(ii)?;
            if courant < precedant && courant < suivant {
                // (1.3) Find the exact minimum
                let resol = FunctionRoot::new_bounded(&mut fonc, (a + c) / 2.0, self.tol2d, a, c, 50);
                if resol.is_done() {
                    let racine = resol.root()?;
                    let mut val = 0.0;
                    fonc.value(racine, &mut val);
                    // The solutions keep away from the ends and from each other.
                    let from = les_vi.last().copied().unwrap_or(v_first);
                    if val < self.tolapp3d && racine > from + self.tol2d && racine < v_last - self.tol2d {
                        les_vi.push(racine);
                    }
                }
            }
            // update if non duplication
            a = b;
            precedant = courant;
            b = c;
            courant = suivant;
            ii += 1;
        }

        // (2) Update of the sequence of SurfData
        for (k, &t) in les_vi.iter().enumerate() {
            // (2.0) copy and insertion
            let sd = HSurfData::default();
            sd.change(|d| d.copy(&ref_.get()));
            seq_data.insert(k, sd.clone());
            let isurf = dstr.add_surface(&dstr.surface(ref_.get().surf()));
            let mut c1 = dstr.curve(sd.get().interference_on_s1().line_index());
            let mut c2 = dstr.curve(sd.get().interference_on_s2().line_index());
            let ic1 = dstr.add_curve(&mut c1);
            let ic2 = dstr.add_curve(&mut c2);

            // (2.1) Modification of common Point
            let (p1, p2) = (courbe1.d0(t)?, courbe2.d0(t)?);
            let p3d = Pnt::from_xyz(p1.xyz().added(p2.xyz()).divided(2.0));
            let vertex_tol = p1.distance(&p2) + std_max(c1.tolerance(), c2.tolerance());
            sd.change(|d| {
                d.change_surf(isurf);
                d.change_interference_on_s1().set_line_index(ic1);
                d.change_interference_on_s2().set_line_index(ic2);
            });
            for (part, first) in [(&sd, false), (&ref_, true)] {
                part.change(|d| {
                    for on_s in [1, 2] {
                        let v = d.change_vertex(first, on_s);
                        v.reset();
                        v.set_point(p3d);
                        v.set_tolerance(vertex_tol);
                        // (2.2) Modification of interferences
                        d.change_interference(on_s).set_parameter(t, first);
                    }
                    // Parameters on ElSpine
                    if first {
                        d.set_first_spine_param(t);
                    } else {
                        d.set_last_spine_param(t);
                    }
                });
            }
        }
        Ok(())
    }

    /// `ChFi3d_FilBuilder::ExtentOneCorner`, ChFi3d_FilBuilder.cxx line 2440: makes the spine longer at a vertex where
    /// one contour ends.
    pub fn fil_extent_one_corner(&mut self, v: &Vertex, s: &HStripe) -> Result<()> {
        let mut coeff = 0.5;
        let spine = spine_of(s)?;
        let mut sens = 0;
        index_of_surf_data(v, s, &mut sens)?;
        let start = sens == 1;
        let d_u = whole_length(&spine)?;
        if spine.get().is_tangency_extremity(start) {
            return Ok(()); // No extension in the queue
        }
        if spine.get().status(start) == ChFiDSState::FreeBoundary {
            coeff *= 2.0; // It is necessary to go to the end and to evaluate the length
        }
        if start {
            longer(&spine, true, -d_u * coeff, 0.0)
        } else {
            longer(&spine, false, d_u * (1.0 + coeff), d_u)
        }
    }

    /// `ChFi3d_FilBuilder::ExtentTwoCorner`, ChFi3d_FilBuilder.cxx line 2473: the same for two contours, which get longer
    /// by the same length.
    pub fn fil_extent_two_corner(&mut self, v: &Vertex, ls: &[HStripe]) -> Result<()> {
        let coeff = 0.3;
        let mut eval = 0.0;
        for stripe in ls {
            let spine = spine_of(stripe)?;
            let mut d_u = whole_length(&spine)? * coeff;
            let sp = spine.get();
            let fsp = fil_spine(&sp)?;
            let mut rad =
                if fsp.is_constant() { fsp.radius()? } else { max_rad(fsp, &edge_from_v1(v, stripe, &mut 0)?)? };
            rad *= 1.5;
            if rad > d_u {
                d_u = rad;
            }
            if d_u > eval {
                eval = d_u;
            }
        }

        // One applies
        let mut ff = true;
        let mut before = ls.last();
        for stripe in ls {
            let mut sens = 0;
            index_of_surf_data(v, stripe, &mut sens)?;
            // A contour that ends there with both ends comes twice.
            if !ff && before.is_some_and(|b| HStripe::is_same(b, stripe)) {
                sens = -sens;
            }
            before = Some(stripe);
            let spine = spine_of(stripe)?;
            if !spine.get().is_tangency_extremity(sens == 1) {
                if sens == 1 {
                    longer(&spine, true, -eval, 0.0)?;
                } else {
                    let d_u = whole_length(&spine)?;
                    longer(&spine, false, d_u + eval, d_u)?;
                }
                ff = false;
            }
        }
        Ok(())
    }

    /// `ChFi3d_FilBuilder::ExtentThreeCorner`, ChFi3d_FilBuilder.cxx line 2546: the same for three contours. A convex
    /// one that ends on the same face stays as long as it is.
    pub fn fil_extent_three_corner(&mut self, v: &Vertex, ls: &[HStripe]) -> Result<()> {
        let coeff = 0.1;
        for (k, stripe) in ls.iter().enumerate() {
            let mut sens = 0;
            index_of_surf_data(v, stripe, &mut sens)?;
            if ls.iter().take(k).any(|s| HStripe::is_same(s, stripe)) {
                sens = -sens;
            }
            let start = sens == 1;
            let spine = spine_of(stripe)?;
            let sp = spine.get();
            if sp.is_tangency_extremity(start) {
                return Ok(()); // No extension on queue
            }
            let d_u = whole_length(&spine)?;
            if sp.type_of_concavity() != TypeOfConcavity::Convex || sp.status(start) != ChFiDSState::OnSame {
                if start {
                    longer(&spine, true, -d_u * coeff, 0.0)?;
                } else {
                    longer(&spine, false, d_u * (1.0 + coeff), d_u)?;
                }
            }
        }
        Ok(())
    }

    /// `ChFi3d_FilBuilder::SetRegul`, ChFi3d_FilBuilder.cxx line 2595: writes on the edges of the result how smooth the
    /// faces meet there.
    pub fn fil_set_regul(&mut self) -> Result<()> {
        let hds = self.hds();
        for reg in &self.my_regul {
            let Some(e) = self.my_coup.new_edges(reg.curve()).first() else { continue };
            let face = |is_surface: bool, i: i32| -> Result<Option<Shape>> {
                Ok(if is_surface {
                    self.my_coup.new_faces(i)?.first().cloned()
                } else {
                    self.my_coup.merged(&hds.shape(i, true), State::In).first().cloned()
                })
            };
            let (f1, f2) = (face(reg.is_surface1(), reg.s1())?, face(reg.is_surface2(), reg.s2())?);
            if let (Some(f1), Some(f2)) = (f1, f2) {
                let (e, f1, f2) = (topods::edge(e)?, topods::face(&f1)?, topods::face(&f2)?);
                let cont = evalconti(&e, &f1, &f2)?;
                BRepBuilder.continuity_faces(&e, &f1, &f2, cont)?;
            }
        }
        Ok(())
    }
}

fn spine_of(stripe: &HStripe) -> Result<HSpine> {
    there(stripe.get().spine().cloned(), "ChFi3d_FilBuilder: no spine")
}

/// `Spine->LastParameter(Spine->NbEdges())`.
pub(crate) fn whole_length(spine: &HSpine) -> Result<f64> {
    let spine = spine.get();
    Ok(spine.last_parameter_of(spine.nb_edges())?)
}

/// Moves an end of the spine. From `tgt` on it goes along its tangent.
pub(crate) fn longer(spine: &HSpine, start: bool, par: f64, tgt: f64) -> Result<()> {
    spine.change(|s| {
        if start {
            s.set_first_parameter(par);
            s.set_first_tgt(tgt)
        } else {
            s.set_last_parameter(par);
            s.set_last_tgt(tgt)
        }
    })?;
    Ok(())
}
