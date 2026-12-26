// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepDS_BuildTool.{hxx,cxx}`.
//!
//! `FUN_reversePC` is not called by anything and left out.

use std::rc::Rc;
use std::sync::Arc;

use occt_extrema::ext_pc::ExtPC;
use occt_extrema::geom_api::ProjectPointOnCurve;
use occt_extrema2::ext_ps::ProjectPointOnSurf;
use occt_extrema2::gen_ext_ps::ExtAlgo;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d, OffsetCurve2d, TrimmedCurve2d};
use occt_geom::trimmed_curve::TrimmedCurve;
use occt_geom::{Curve as GCurve, GeomAdaptorCurve, GeomCurve, GeomSurface, HCurve, HSurface, Surface as GSurface};
use occt_gp::{elclib, precision, D2d, Dir2d, Pnt2d, Vec2d};
use occt_topo::brep::tool as brep_tool;
use occt_topo::{
    top_exp, topods, Builder as BRepBuilder, Edge, Explorer, Face, Location, Orientation, Shape, ShapeEnum, Vertex,
};

use crate::ds::{Curve, DataStructure, HDataStructure, Point, Surface};
use crate::error::{Error, Result};
use crate::tool::{basis_curve2d, basis_surface_of_face, shape_tool, CurveTool, GeomTool, OutCurveType};

/// Makes and changes the shapes of the result.
#[derive(Clone, Debug)]
pub struct BuildTool {
    curve_tool: CurveTool,
    over_write: bool,
    translate: bool,
}

impl Default for BuildTool {
    /// `TopOpeBRepDS_BuildTool()`.
    fn default() -> Self {
        Self::with_out_curve_type(OutCurveType::Approx)
    }
}

/// `myBuilder`: it has no state.
const BUILDER: BRepBuilder = BRepBuilder;

impl BuildTool {
    /// `TopOpeBRepDS_BuildTool(GT)`.
    pub fn new(gt: &GeomTool) -> Self {
        Self { curve_tool: CurveTool::new(gt), over_write: true, translate: true }
    }

    /// `TopOpeBRepDS_BuildTool(O)`.
    pub fn with_out_curve_type(o: OutCurveType) -> Self {
        Self::new(&GeomTool::new(o, true, true, true))
    }

    pub fn get_geom_tool(&self) -> &GeomTool {
        self.curve_tool.get_geom_tool()
    }

    pub fn change_geom_tool(&mut self) -> &mut GeomTool {
        self.curve_tool.change_geom_tool()
    }

    /// `OverWrite()`.
    pub fn over_write(&self) -> bool {
        self.over_write
    }

    /// `OverWrite(O)`.
    pub fn set_over_write(&mut self, o: bool) {
        self.over_write = o;
    }

    /// `Translate()`.
    pub fn translate(&self) -> bool {
        self.translate
    }

    /// `Translate(T)`.
    pub fn set_translate(&mut self, t: bool) {
        self.translate = t;
    }

    /// `Approximation()`.
    pub fn approximation(&self) -> bool {
        self.get_geom_tool().type_c3d() != OutCurveType::BSpline1
    }
}

/// `FUN_UisoLineOnSphe`, TopOpeBRepDS_BuildTool.cxx line 62: is the curve a line of constant U on a sphere? A null curve
/// is not.
pub fn fun_uiso_line_on_sphe(f: &Shape, pc: &HCurve2d) -> Result<bool> {
    let sss = basis_surface_of_face(&topods::face(f)?).ok_or(Error::NullObject("FUN_UisoLineOnSphe"))?;
    let lll = basis_curve2d(pc);
    Ok(match (&*sss, &*lll) {
        (GSurface::Sphere(_), Curve2d::Line(l)) => {
            l.direction().x().abs() < precision::parametric(precision::confusion())
        }
        _ => false,
    })
}

/// `FUN_getUV`, TopOpeBRepDS_BuildTool.cxx line 557: the parameters of a point of the curve on the surface.
pub fn fun_get_uv(surf: &HSurface, c3d: &HCurve, par3d: f64, u0: &mut f64, v0: &mut f64) -> Result<bool> {
    let p3d = c3d.d0(par3d)?;
    let pons = ProjectPointOnSurf::new(&p3d, surf, ExtAlgo::Grad)?;
    if pons.nb_points() < 1 {
        return Ok(false);
    }
    (*u0, *v0) = pons.lower_distance_parameters()?;
    Ok(true)
}

/// The curve with another line under its trims and offsets: the C++ changes the line itself.
fn with_basis_line(pc: &HCurve2d, line: &Line2d) -> Result<HCurve2d> {
    Ok(match &**pc {
        Curve2d::Trimmed(t) => {
            let basis = with_basis_line(t.basis_curve(), line)?;
            let (u1, u2) = (t.first_parameter(), t.last_parameter());
            Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(basis, u1, u2, true, true)?))
        }
        Curve2d::Offset(o) => {
            let basis = with_basis_line(o.basis_curve(), line)?;
            Arc::new(Curve2d::Offset(OffsetCurve2d::new(basis, o.offset(), false)?))
        }
        Curve2d::Line(_) => Arc::new(Curve2d::Line(line.clone())),
        _ => return Err(Error::NullObject("FUN_makeUisoLineOnSphe: no Geom2d_Line")),
    })
}

/// `FUN_makeUisoLineOnSphe`, TopOpeBRepDS_BuildTool.cxx line 602: puts the line of constant U where the curve `c3d` is on
/// the sphere of `f`, with its parameters.
pub fn fun_make_uiso_line_on_sphe(f: &Face, c3d: &HCurve, pc_new: &mut HCurve2d, tol3d: f64) -> Result<bool> {
    // p3df,p3dl : C3d first and last parameters
    let p3df = c3d.first_parameter();
    let p3dl = c3d.last_parameter();

    // u0,v0 : C3d(par3d) UV parameters
    let (deltainf, deltasup) = (0.243234, 0.543345);
    let par3dinf = (1.0 - deltainf) * p3df + deltainf * p3dl;
    let par3dsup = (1.0 - deltasup) * p3df + deltasup * p3dl;
    let (mut uinf, mut vinf, mut usup, mut vsup) = (0.0, 0.0, 0.0, 0.0);
    let surf = brep_tool::surface_transformed(f)?.ok_or(Error::NullObject("FUN_makeUisoLineOnSphe"))?;
    if !fun_get_uv(&surf, c3d, par3dinf, &mut uinf, &mut vinf)? {
        return Ok(false);
    }
    if !fun_get_uv(&surf, c3d, par3dsup, &mut usup, &mut vsup)? {
        return Ok(false);
    }
    let tol = precision::parametric(tol3d);
    if (uinf - usup).abs() > tol {
        return Ok(false);
    }

    let isvgrowing = vsup - vinf > -tol;
    let vdir = Dir2d::from_d(if isvgrowing { D2d::Y } else { D2d::NY });

    let mut origin = Pnt2d::new(uinf, vinf);
    origin.translate(&Vec2d::from_dir(&vdir).scaled(p3df - par3dinf));
    *pc_new = with_basis_line(pc_new, &Line2d::from_pnt_dir(origin, vdir))?;
    Ok(true)
}

/// `TopOpeBRepDS_SetThePCurve`, TopOpeBRepDS_BuildTool.cxx line 1149: gives the edge a curve on the face, a second one
/// where it has one and the face is not plane.
pub fn set_the_pcurve(b: &BRepBuilder, e: &mut Edge, f: &Face, o: Orientation, c: &HCurve2d) -> Result<()> {
    // check if there is already a pcurve on non planar faces
    let planar = matches!(brep_tool::surface(f).0.as_deref(), Some(GSurface::Plane(_)));
    let oc = if planar { None } else { brep_tool::curve_on_surface(e, f).0 };
    let c = Some(Arc::clone(c));
    if oc.is_none() {
        b.update_edge_pcurve_face(e, c, f, precision::confusion())?;
    } else if !brep_tool::degenerated(e) {
        if o == Orientation::Reversed {
            b.update_edge_pcurves_face(e, oc, c, f, precision::confusion())?;
        } else {
            b.update_edge_pcurves_face(e, c, oc, f, precision::confusion())?;
        }
    }
    Ok(())
}

/// The INTERNAL vertices of an edge.
fn internal_vertices(e: &Shape) -> Result<Vec<Vertex>> {
    let mut r = Vec::new();
    let mut exi = Explorer::find(e, ShapeEnum::Vertex);
    while exi.more() {
        occt_parallel::tick();
        if exi.current().orientation() == Orientation::Internal {
            r.push(topods::vertex(exi.current())?);
        }
        exi.next();
    }
    Ok(r)
}

/// `Project`, TopOpeBRepDS_BuildTool.cxx line 1031: the parameter of a vertex on a curve; `None` when it is not on it.
fn project(c: &HCurve, v: &Vertex) -> Result<Option<f64>> {
    let p = brep_tool::pnt(v);
    let tol = brep_tool::tolerance_vertex(v);
    let gac = GeomAdaptorCurve::new(c)?;
    let extrema = ExtPC::new(&p, &gac, 1.0e-10)?;
    if extrema.is_done() {
        for i in 1..=extrema.nb_ext()? {
            if extrema.is_min(i)? {
                let epoc = extrema.point(i)?;
                if p.distance(&epoc.value()) <= tol {
                    return Ok(Some(epoc.parameter()));
                }
            }
        }
    }
    Ok(None)
}

impl BuildTool {
    /// `TopOpeBRepDS_BuildTool::MakeVertex`, TopOpeBRepDS_BuildTool.cxx line 150.
    pub fn make_vertex(&self, v: &mut Shape, p: &Point) -> Result<()> {
        *v = BUILDER.make_vertex(p.point(), p.tolerance()).into_shape();
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::MakeEdge(E, C)`, TopOpeBRepDS_BuildTool.cxx line 157: a degenerated edge where the curve is
    /// null. What the C++ does for closed curves and with the range is switched off there.
    pub fn make_edge_of_curve(&self, e: &mut Shape, c: &Curve) -> Result<()> {
        match c.curve() {
            None => self.make_degenerated(e)?,
            Some(gc) => *e = BUILDER.make_edge(Some(Arc::clone(gc)), c.tolerance()).into_shape(),
        }
        Ok(())
    }

    fn make_degenerated(&self, e: &mut Shape) -> Result<()> {
        let ee = BUILDER.make_edge_empty();
        BUILDER.degenerated(&ee, true)?;
        *e = ee.into_shape();
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::MakeEdge`, TopOpeBRepDS_BuildTool.cxx line 214: a degenerated edge gets its curve on the
    /// surface of the first interference.
    pub fn make_edge_in_ds(&self, e: &mut Shape, c: &Curve, bds: &DataStructure) -> Result<()> {
        if c.curve().is_some() {
            return self.make_edge_of_curve(e, c);
        }
        self.make_degenerated(e)?;

        // An edge with a PCurve, connected to the BDS Curve
        let sci = c.get_sci1().ok_or(Error::NullObject("TopOpeBRepDS_BuildTool::MakeEdge"))?;
        let dss = bds.surface(sci.get().support());
        BUILDER.update_edge_pcurve(
            &topods::edge(e)?,
            c.curve1(),
            dss.surface(),
            &Location::default(),
            dss.tolerance(),
        )?;
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::MakeEdge`, TopOpeBRepDS_BuildTool.cxx line 249.
    pub fn make_edge_from_curve(&self, e: &mut Shape, c: &HCurve, tol: f64) -> Result<()> {
        *e = BUILDER.make_edge(Some(Arc::clone(c)), tol).into_shape();
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::MakeEdge(E)`, TopOpeBRepDS_BuildTool.cxx line 258.
    pub fn make_edge_empty(&self, e: &mut Shape) {
        *e = BUILDER.make_edge_empty().into_shape();
    }

    /// `TopOpeBRepDS_BuildTool::MakeWire`, TopOpeBRepDS_BuildTool.cxx line 265.
    pub fn make_wire(&self, w: &mut Shape) -> Result<()> {
        *w = BUILDER.make_wire().into_shape();
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::MakeFace`, TopOpeBRepDS_BuildTool.cxx line 272.
    pub fn make_face(&self, f: &mut Shape, s: &Surface) -> Result<()> {
        *f = BUILDER.make_face(s.surface().cloned(), s.tolerance()).into_shape();
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::MakeShell`, TopOpeBRepDS_BuildTool.cxx line 279.
    pub fn make_shell(&self, sh: &mut Shape) -> Result<()> {
        *sh = BUILDER.make_shell().into_shape();
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::MakeSolid`, TopOpeBRepDS_BuildTool.cxx line 286.
    pub fn make_solid(&self, s: &mut Shape) -> Result<()> {
        *s = BUILDER.make_solid().into_shape();
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::CopyEdge`, TopOpeBRepDS_BuildTool.cxx line 293: a copy without vertices, with the range of
    /// the edge.
    ///
    /// The range of the seam of a whole sphere is -pi/2, +pi/2. That of its empty copy is that of its circle, 0, 2pi. So
    /// the range is set.
    pub fn copy_edge(&self, ein: &Shape, eou: &mut Shape) -> Result<()> {
        let (f, l) = brep_tool::range(&topods::edge(ein)?);
        *eou = ein.empty_copied();
        BUILDER.range(&topods::edge(eou)?, f, l, false)?;
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::GetOrientedEdgeVertices`, TopOpeBRepDS_BuildTool.cxx line 320.
    pub fn get_oriented_edge_vertices(
        &self,
        e: &mut Edge,
        vmin: &mut Vertex,
        vmax: &mut Vertex,
        parmin: &mut f64,
        parmax: &mut f64,
    ) -> Result<()> {
        if e.orientation() == Orientation::Forward {
            (*vmin, *vmax) = top_exp::vertices(e, false);
        } else {
            (*vmax, *vmin) = top_exp::vertices(e, false);
        }
        if !vmin.is_null() && !vmax.is_null() {
            *parmin = brep_tool::parameter(vmin, e)?;
            *parmax = brep_tool::parameter(vmax, e)?;
        }
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::UpdateEdgeCurveTol`, TopOpeBRepDS_BuildTool.cxx line 343. The faces and the tolerances of
    /// the approximation do not count: the new tolerance is always 1e-7.
    pub fn update_edge_curve_tol(
        &self,
        f1: &Face,
        f2: &Face,
        e: &mut Edge,
        c3dnew: &HCurve,
        tol3d: f64,
        tol2d1: f64,
        tol2d2: f64,
        newtol: &mut f64,
        newparmin: &mut f64,
        newparmax: &mut f64,
    ) -> Result<()> {
        let _ = (f1, f2, tol3d, tol2d1, tol2d2);
        *newtol = 1.0e-7;

        let (mut vmin, mut vmax) = (Vertex::default(), Vertex::default());
        let (mut parmin, mut parmax) = (0.0, 0.0);
        self.get_oriented_edge_vertices(e, &mut vmin, &mut vmax, &mut parmin, &mut parmax)?;
        if vmin.is_null() || vmax.is_null() {
            return Err(Error::NullObject("TopOpeBRepDS_BuildTool::UpdateEdgeCurveTol"));
        }

        let at_least_new = |t: f64| if *newtol > t { *newtol } else { t };
        let tolmin = at_least_new(brep_tool::tolerance_vertex(&vmin));
        let tolmax = at_least_new(brep_tool::tolerance_vertex(&vmax));

        if matches!(&**c3dnew, GCurve::Trimmed(_) | GCurve::BSpline(_)) {
            *newparmin = c3dnew.first_parameter();
            *newparmax = c3dnew.last_parameter();
        } else {
            *newparmin = parmin;
            *newparmax = parmax;
        }

        if vmin.orientation() == Orientation::Forward {
            BUILDER.update_vertex_on_edge(&vmin, *newparmin, e, tolmin)?;
            BUILDER.update_vertex_on_edge(&vmax, *newparmax, e, tolmax)?;
        } else {
            BUILDER.update_vertex_on_edge(&vmin, *newparmax, e, tolmin)?;
            BUILDER.update_vertex_on_edge(&vmax, *newparmin, e, tolmax)?;
        }

        self.curve3d(e, c3dnew, *newtol)?;

        // The INTERNAL vertices of E get their parameters on the new curve by projection.
        for vi in internal_vertices(e)? {
            let p = brep_tool::pnt(&vi);
            let tolvi = shape_tool::tolerance(&vi)?;
            let dm = ProjectPointOnCurve::with_range(&p, c3dnew, *newparmin, *newparmax)?;
            if dm.nb_points() > 0 {
                BUILDER.update_vertex_on_edge(&vi, dm.lower_distance_parameter()?, e, tolvi)?;
            }
        }
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::ApproxCurves`, TopOpeBRepDS_BuildTool.cxx line 471: a new curve in the data structure,
    /// approximated from `c`, a B-spline of degree 1. `make_curves` may put shorter curves into `c`.
    pub fn approx_curves(&self, c: &mut Curve, e: &mut Edge, inew_c: &mut i32, hds: &Rc<HDataStructure>) -> Result<()> {
        *inew_c = hds.make_curve(c, &mut Curve::default());
        let mut new_c = hds.curve(*inew_c);

        let f1 = topods::face(new_c.shape1())?;
        let f2 = topods::face(new_c.shape2())?;

        let mut c3d = c.curve().cloned().ok_or(Error::NullObject("TopOpeBRepDS_BuildTool::ApproxCurves"))?;
        let (mut pc1, mut pc2) = (c.curve1(), c.curve2());

        // Vmin,Vmax = bounding vertices of edge <E>
        // and their parameters parmin,parmax .
        let (mut vmin, mut vmax) = (Vertex::default(), Vertex::default());
        let (mut parmin, mut parmax) = (0.0, 0.0);
        self.get_oriented_edge_vertices(e, &mut vmin, &mut vmax, &mut parmin, &mut parmax)?;

        let (mut c3dnew, mut pc1new, mut pc2new) = (None, None, None);
        let (mut tolreached3d, mut tolreached2d) = (0.0, 0.0);
        let approx_made = self.curve_tool.make_curves(
            parmin,
            parmax,
            &mut c3d,
            &mut pc1,
            &mut pc2,
            &f1,
            &f2,
            &mut c3dnew,
            &mut pc1new,
            &mut pc2new,
            &mut tolreached3d,
            &mut tolreached2d,
        )?;
        if !c.curve().is_some_and(|old| Arc::ptr_eq(old, &c3d)) {
            *c.change_curve() = Some(Arc::clone(&c3d));
            c.set_curve1(pc1.clone());
            c.set_curve2(pc2.clone());
        }

        let (mut newtol, mut newparmin, mut newparmax) = (0.0, 0.0, 0.0);
        if !approx_made {
            // if approx failed than leave old curves of degree 1
            newtol = brep_tool::tolerance_edge(e);
            newparmin = parmin;
            newparmax = parmax;
            c3dnew = Some(c3d);
            pc1new = pc1;
            pc2new = pc2;
        } else if let Some(c3dnew) = &c3dnew {
            self.update_edge_curve_tol(
                &f1,
                &f2,
                e,
                c3dnew,
                tolreached3d,
                tolreached2d,
                tolreached2d,
                &mut newtol,
                &mut newparmin,
                &mut newparmax,
            )?;
        }

        if c3dnew.is_some() {
            new_c.define_curve(c3dnew, newtol, false);
            new_c.set_range(newparmin, newparmax);
        }
        if pc1new.is_some() {
            new_c.set_curve1(pc1new);
        }
        if pc2new.is_some() {
            new_c.set_curve2(pc2new);
        }
        hds.change_curve(*inew_c, |c| *c = new_c);
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::ComputePCurves`, TopOpeBRepDS_BuildTool.cxx line 654.
    pub fn compute_pcurves(
        &self,
        c: &Curve,
        e: &mut Edge,
        new_c: &mut Curve,
        comppc1: bool,
        comppc2: bool,
        compc3d: bool,
    ) -> Result<()> {
        let f1 = topods::face(new_c.shape1())?;
        let f2 = topods::face(new_c.shape2())?;

        // get bounding vertices Vmin,Vmax supported by the new edge <E>
        // and their corresponding parameters parmin,parmax .
        let (mut vmin, mut vmax) = (Vertex::default(), Vertex::default());
        let (mut parmin, mut parmax) = (0.0, 0.0);
        self.get_oriented_edge_vertices(e, &mut vmin, &mut vmax, &mut parmin, &mut parmax)?;

        let Some(c3d) = c.curve() else {
            if comppc1 || comppc2 {
                // The projection of a null curve
                return Err(Error::NullObject("GeomAdaptor_Curve::Load"));
            }
            let mut tol = precision::confusion();
            let r1 = shape_tool::resolution3d_of_face(&f1, precision::confusion())?;
            let r2 = shape_tool::resolution3d_of_face(&f2, precision::confusion())?;
            tol = tol.max(r1);
            tol = tol.max(r2);
            new_c.set_tolerance(tol);
            return Ok(());
        };

        let mut c3dnew = Arc::clone(c3d);

        if c3d.is_periodic() {
            // ellipse on cone : periodize parmin,parmax
            let period = c3d.last_parameter() - c3d.first_parameter();
            let (f, l) =
                if vmin.orientation() == Orientation::Forward { (parmin, parmax) } else { (parmax, parmin) };
            (parmin, parmax) = elclib::adjust_periodic(f, f + period, precision::p_confusion(), f, l);
            if compc3d {
                c3dnew = Arc::new(GCurve::Trimmed(TrimmedCurve::new(Arc::clone(c3d), parmin, parmax, true, true)?));
            }
        }

        let tolreached3d = c.tolerance();
        let mut tolreached2d1 = c.tolerance();
        let mut tolreached2d2 = c.tolerance();

        let mut pc1new = None;
        if comppc1 {
            pc1new = CurveTool::make_pcurve_on_face(&f1, &c3dnew, &mut tolreached2d1, 0.0, 0.0)?;
        }
        let mut pc2new = None;
        if comppc2 {
            pc2new = CurveTool::make_pcurve_on_face(&f2, &c3dnew, &mut tolreached2d2, 0.0, 0.0)?;
        }

        let (mut newtol, mut newparmin, mut newparmax) = (0.0, 0.0, 0.0);
        self.update_edge_curve_tol(
            &f1,
            &f2,
            e,
            &c3dnew,
            tolreached3d,
            tolreached2d1,
            tolreached2d2,
            &mut newtol,
            &mut newparmin,
            &mut newparmax,
        )?;

        for (f, pc) in [(&f1, &mut pc1new), (&f2, &mut pc2new)] {
            if let Some(pc) = pc {
                if fun_uiso_line_on_sphe(f, pc)? {
                    fun_make_uiso_line_on_sphe(f, &c3dnew, pc, newtol)?;
                }
            }
        }

        new_c.set_curve(Some(c3dnew), newtol);
        new_c.set_range(newparmin, newparmax);
        if pc1new.is_some() {
            new_c.set_curve1(pc1new);
        }
        if pc2new.is_some() {
            new_c.set_curve2(pc2new);
        }
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::PutPCurves`, TopOpeBRepDS_BuildTool.cxx line 793.
    pub fn put_pcurves(&self, new_c: &Curve, e: &mut Edge, comppc1: bool, comppc2: bool) -> Result<()> {
        if let Some(pc1) = new_c.curve1().filter(|_| comppc1) {
            self.pcurve(&mut new_c.shape1().clone(), e, &pc1)?;
        }
        if let Some(pc2) = new_c.curve2().filter(|_| comppc2) {
            self.pcurve(&mut new_c.shape2().clone(), e, &pc2)?;
        }
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::RecomputeCurves`, TopOpeBRepDS_BuildTool.cxx line 816. The C++ does not use the old edge.
    pub fn recompute_curves(
        &self,
        c: &mut Curve,
        old_e: &Edge,
        e: &mut Edge,
        inew_c: &mut i32,
        hds: &Rc<HDataStructure>,
    ) -> Result<()> {
        let _ = old_e;
        let gt = self.curve_tool.get_geom_tool();
        let (compc3d, comppc1, comppc2) = (gt.comp_c3d(), gt.comp_pc1(), gt.comp_pc2());
        let iswalk = c.is_walk();
        let approx = self.approximation();

        if comppc1 && c.shape1().is_null() {
            return Err(Error::Program("TopOpeBRepDS_BuildTool::RecomputeCurve 2"));
        }
        if comppc2 && c.shape2().is_null() {
            return Err(Error::Program("TopOpeBRepDS_BuildTool::RecomputeCurve 3"));
        }
        let (vmin, vmax) = top_exp::vertices(e, false);
        if vmin.is_null() {
            return Err(Error::Program("TopOpeBRepDS_BuildTool::RecomputeCurve 4"));
        }
        if vmax.is_null() {
            return Err(Error::Program("TopOpeBRepDS_BuildTool::RecomputeCurve 5"));
        }
        if iswalk && compc3d && c.curve().is_none() && (approx || comppc1 || comppc2) {
            return Err(Error::Program("TopOpeBRepDS_BuildTool::RecomputeCurve 1"));
        }

        if iswalk && approx {
            self.approx_curves(c, e, inew_c, hds)?;
            self.put_pcurves(&hds.curve(*inew_c), e, comppc1, comppc2)?;
        } else if comppc1 || comppc2 {
            *inew_c = hds.make_curve(c, &mut Curve::default());
            let mut new_c = hds.curve(*inew_c);
            if iswalk {
                new_c.set_curve1(c.curve1());
                new_c.set_curve2(c.curve2());
            } else {
                self.compute_pcurves(c, e, &mut new_c, comppc1, comppc2, compc3d)?;
            }
            hds.change_curve(*inew_c, |c| c.clone_from(&new_c));
            self.put_pcurves(&new_c, e, comppc1, comppc2)?;
        }
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::CopyFace`, TopOpeBRepDS_BuildTool.cxx line 895.
    pub fn copy_face(&self, fin: &Shape, fou: &mut Shape) -> Result<()> {
        *fou = fin.empty_copied();
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::AddEdgeVertex(Ein, Eou, V)`, TopOpeBRepDS_BuildTool.cxx line 902: with the parameters that
    /// the vertex has on the edge `ein`.
    pub fn add_edge_vertex_from(&self, ein: &Shape, eou: &mut Shape, v: &Shape) -> Result<()> {
        BUILDER.add(eou, v)?;
        let v1 = topods::vertex(v)?;
        BUILDER.transfert_vertex(&topods::edge(ein)?, &topods::edge(eou)?, &v1, &v1)?;
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::AddEdgeVertex`, TopOpeBRepDS_BuildTool.cxx line 915.
    pub fn add_edge_vertex(&self, e: &mut Shape, v: &Shape) -> Result<()> {
        Ok(BUILDER.add(e, v)?)
    }

    /// `TopOpeBRepDS_BuildTool::AddWireEdge`, TopOpeBRepDS_BuildTool.cxx line 922.
    pub fn add_wire_edge(&self, w: &mut Shape, e: &Shape) -> Result<()> {
        Ok(BUILDER.add(w, e)?)
    }

    /// `TopOpeBRepDS_BuildTool::AddFaceWire`, TopOpeBRepDS_BuildTool.cxx line 929.
    pub fn add_face_wire(&self, f: &mut Shape, w: &Shape) -> Result<()> {
        Ok(BUILDER.add(f, w)?)
    }

    /// `TopOpeBRepDS_BuildTool::AddShellFace`, TopOpeBRepDS_BuildTool.cxx line 936.
    pub fn add_shell_face(&self, sh: &mut Shape, f: &Shape) -> Result<()> {
        Ok(BUILDER.add(sh, f)?)
    }

    /// `TopOpeBRepDS_BuildTool::AddSolidShell`, TopOpeBRepDS_BuildTool.cxx line 943.
    pub fn add_solid_shell(&self, s: &mut Shape, sh: &Shape) -> Result<()> {
        Ok(BUILDER.add(s, sh)?)
    }

    /// `TopOpeBRepDS_BuildTool::Parameter`, TopOpeBRepDS_BuildTool.cxx line 950: the parameter of a vertex on an edge. On a
    /// periodic curve the last vertex comes after the first.
    pub fn parameter(&self, e: &Shape, v: &Shape, p: f64) -> Result<()> {
        let e = topods::edge(e)?;
        let v = topods::vertex(v)?;
        let mut p = p;

        let (c, _, f, _) = brep_tool::curve(&e);
        if let Some(c) = c.filter(|c| c.is_periodic()) {
            let per = c.period()?;
            let mut ex_v = Explorer::find(&e, ShapeEnum::Vertex);
            while ex_v.more() && !ex_v.current().is_same(&v) {
                occt_parallel::tick();
                ex_v.next();
            }
            if ex_v.more() && ex_v.current().orientation() == Orientation::Reversed && p < f {
                p = elclib::in_period(p, f, f + per);
            }
        }

        BUILDER.update_vertex_on_edge(&v, p, &e, 0.0)?;
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::Range`, TopOpeBRepDS_BuildTool.cxx line 997.
    pub fn range(&self, e: &Shape, first: f64, last: f64) -> Result<()> {
        Ok(BUILDER.range(&topods::edge(e)?, first, last, false)?)
    }

    /// `TopOpeBRepDS_BuildTool::UpdateEdge`, TopOpeBRepDS_BuildTool.cxx line 1006: brings a range that is the wrong way
    /// round on a periodic curve into the period that starts where `ein` starts.
    pub fn update_edge(&self, ein: &Shape, eou: &mut Shape) -> Result<()> {
        let (cin, _, f1, l1) = brep_tool::curve(&topods::edge(ein)?);
        let (cou, _, f2, l2) = brep_tool::curve(&topods::edge(eou)?);
        let (Some(_), Some(cou)) = (cin, cou) else {
            return Ok(());
        };
        if cou.is_periodic() && l2 <= f2 {
            let (f2n, l2n) = elclib::adjust_periodic(f1, l1, precision::p_confusion(), f2, l2);
            self.range(eou, f2n, l2n)?;
        }
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::Parameter`, TopOpeBRepDS_BuildTool.cxx line 1058: the parameter of a vertex by projection
    /// on the curve. An error when it is not on it: the C++ then takes a number that was never written.
    pub fn parameter_on_curve(&self, c: &Curve, e: &mut Shape, v: &mut Shape) -> Result<()> {
        const NAME: &str = "TopOpeBRepDS_BuildTool::Parameter: the vertex is not on the curve";
        let c3d = c.curve().ok_or(Error::NullObject("TopOpeBRepDS_BuildTool::Parameter"))?;
        let newparam = project(c3d, &topods::vertex(v)?)?.ok_or(Error::Failure(NAME))?;
        self.parameter(e, v, newparam)
    }

    /// `TopOpeBRepDS_BuildTool::Curve3D`, TopOpeBRepDS_BuildTool.cxx line 1069.
    pub fn curve3d(&self, e: &mut Shape, c: &HCurve, tol: f64) -> Result<()> {
        Ok(BUILDER.update_edge_curve(&topods::edge(e)?, Some(Arc::clone(c)), &Location::default(), tol)?)
    }

    /// `TopOpeBRepDS_BuildTool::TranslateOnPeriodic`, TopOpeBRepDS_BuildTool.cxx line 1078: moves the curve into the
    /// bounds of the face, by the period of its surface.
    pub fn translate_on_periodic(&self, f: &mut Shape, e: &mut Shape, pc: &mut Option<HCurve2d>) -> Result<()> {
        const NULL: Error = Error::NullObject("TopOpeBRepDS_BuildTool::TranslateOnPeriodic");
        let pc = pc.as_mut().ok_or(NULL)?;
        // get range C3Df,C3Dl of 3d curve C3D of E
        let (c3d, c3df, c3dl) = brep_tool::curve_transformed(&topods::edge(e)?)?;
        let c3d = c3d.ok_or(NULL)?;

        let (first, mut last) = (c3df, c3dl);
        if c3d.is_periodic() && last < first {
            last += (first - last).abs();
        }

        // if <PC> is U isoline on sphere, a special parametrization
        // is to provide, we compute <PC> (which is a line) bounds
        // with C3D bounds.
        let uiso_line_on_sphe = fun_uiso_line_on_sphe(f, pc)?;

        let t = (first + last) * 0.5;
        let ptest = pc.d0(t)?;
        let (u1, v1) = (ptest.x(), ptest.y());
        let (mut u2, mut v2) = (u1, v1);

        if uiso_line_on_sphe {
            let p3dtest = GeomAdaptorCurve::with_bounds(&c3d, c3d.first_parameter(), c3d.last_parameter())?.d0(t)?;
            let surf = brep_tool::surface_transformed(&topods::face(f)?)?.ok_or(NULL)?;
            let pons = ProjectPointOnSurf::new(&p3dtest, &surf, ExtAlgo::Grad)?;
            if pons.nb_points() >= 1 {
                (u2, v2) = pons.lower_distance_parameters()?;
            }
        } else {
            shape_tool::adjust_on_periodic(f, &mut u2, &mut v2)?;
        }
        let (du, dv) = (u2 - u1, v2 - v1);

        if du != 0.0 || dv != 0.0 {
            // translate curve PC of du,dv
            Arc::make_mut(pc).translate(&Vec2d::new(du, dv))?;
        }
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::PCurve`, TopOpeBRepDS_BuildTool.cxx line 1188.
    pub fn pcurve(&self, f: &mut Shape, e: &mut Shape, pc: &HCurve2d) -> Result<()> {
        let ff = topods::face(f)?;
        let mut ee = topods::edge(e)?;
        let mut pct = Some(Arc::clone(pc));

        // recompute twice the pcurve boundaries if OverWrite
        // if the pcurve <PC> is U isoline on sphere -> to avoid.
        let overwrite = !fun_uiso_line_on_sphe(f, pc)? && self.over_write;

        if self.translate {
            self.translate_on_periodic(f, e, &mut pct)?;
        }

        if overwrite {
            BUILDER.update_edge_pcurve_face(&ee, pct, &ff, 0.0)?;
        } else if let Some(pct) = &pct {
            set_the_pcurve(&BUILDER, &mut ee, &ff, e.orientation(), pct)?;
        }

        // parameters on the new 2d curve
        for vi in internal_vertices(e)? {
            let tolvi = shape_tool::tolerance(&vi)?;
            let newpar = brep_tool::parameter(&vi, &ee)?;
            BUILDER.update_vertex_on_edge_face(&vi, newpar, &ee, &ff, tolvi)?;
        }
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::PCurve`, TopOpeBRepDS_BuildTool.cxx line 1243.
    ///
    /// Where the edge starts at another parameter than the curve `cds`, this moves `pc`. In the C++ `pc` is the curve of
    /// the interference itself: the caller has to put it back there, for the next edge of the same curve is moved from
    /// where this one was left.
    pub fn pcurve_of_curve(&self, f: &mut Shape, e: &mut Shape, cds: &Curve, pc: &mut HCurve2d) -> Result<()> {
        let ff = topods::face(f)?;
        let mut ee = topods::edge(e)?;

        let (c, _, cf, _) = brep_tool::curve(&ee);
        if let (Some(c), Some((cds_min, _)), Curve2d::Line(line2d)) = (c, cds.range(), &**pc) {
            let deca = (cf - cds_min).abs() > precision::p_confusion();
            if deca && c.is_periodic() {
                let surf = brep_tool::surface(&ff).0.ok_or(Error::NullObject("TopOpeBRepDS_BuildTool::PCurve"))?;
                let dir2d = *line2d.direction();
                if surf.is_u_periodic() && dir2d.is_parallel(&Dir2d::DX, precision::angular()) {
                    let delta = (cds_min - cf) * dir2d.x();
                    Arc::make_mut(pc).translate(&Vec2d::new(delta, 0.0))?;
                } else if surf.is_v_periodic() && dir2d.is_parallel(&Dir2d::DY, precision::angular()) {
                    let delta = (cds_min - cf) * dir2d.y();
                    Arc::make_mut(pc).translate(&Vec2d::new(0.0, delta))?;
                }
            }
        }

        set_the_pcurve(&BUILDER, &mut ee, &ff, e.orientation(), pc)
    }

    /// `TopOpeBRepDS_BuildTool::Orientation`, TopOpeBRepDS_BuildTool.cxx line 1294.
    pub fn set_orientation(&self, s: &mut Shape, o: Orientation) -> Result<()> {
        s.set_orientation(o);
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::Orientation`, TopOpeBRepDS_BuildTool.cxx line 1301.
    pub fn orientation(&self, s: &Shape) -> Result<Orientation> {
        Ok(s.orientation())
    }

    /// `TopOpeBRepDS_BuildTool::Closed`, TopOpeBRepDS_BuildTool.cxx line 1308.
    pub fn closed(&self, s: &mut Shape, b: bool) -> Result<()> {
        s.set_closed(b);
        Ok(())
    }

    /// `TopOpeBRepDS_BuildTool::UpdateSurface`, TopOpeBRepDS_BuildTool.cxx line 1320: another surface for a face.
    pub fn update_surface(&self, f: &Shape, su: &HSurface) -> Result<()> {
        let f = topods::face(f)?;
        let tol = brep_tool::tolerance_face(&f);
        Ok(BUILDER.update_face(&f, Some(Arc::clone(su)), &Location::default(), tol)?)
    }

    /// `TopOpeBRepDS_BuildTool::UpdateSurface`, TopOpeBRepDS_BuildTool.cxx line 1329: gives the edge the curve it has on
    /// `old_f` on `new_f` too.
    pub fn update_surface_of_edge(&self, e: &Shape, old_f: &Shape, new_f: &Shape) -> Result<()> {
        let e = topods::edge(e)?;
        let old_f = topods::face(old_f)?;
        let pc = brep_tool::curve_on_surface(&e, &old_f).0;
        let tol = brep_tool::tolerance_face(&old_f);
        Ok(BUILDER.update_edge_pcurve_face(&e, pc, &topods::face(new_f)?, tol)?)
    }
}
