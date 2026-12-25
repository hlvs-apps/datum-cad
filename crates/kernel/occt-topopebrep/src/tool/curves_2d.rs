// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepTool_2d.{hxx,cxx}`: curves of edges on faces, found or made.
//!
//! The curves that are made are remembered from `fc2d_prepare` on, for each thread, as in the C++. Only
//! `TopOpeBRep_DSFiller`, for a boolean of two bodies, calls it there: in a fillet nothing is remembered.

use std::cell::RefCell;
use std::sync::Arc;

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, CurveAdaptor};
use occt_geom::geom2d::{GeomCurve2d, HCurve2d};
use occt_geom::{GeomSurface, HCurve};
use occt_gp::{Dir2d, Pnt2d, Vec2d};
use occt_projapprox::projected_curve::ProjectedCurve;
use occt_topo::brep::tool as bt;
use occt_topo::{
    top_exp, topods, Edge, Face, IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, Orientation, Shape,
    ShapeEnum,
};

use crate::error::{Error, Result};
use crate::tool::{ftol_face_tolerances3d, make_pcurve, uviso, CurveTool, C2DF};

/// What the C++ keeps in its `GLOBAL_` pointers.
struct Prepared {
    /// `GLOBAL_pmosloc2df`: the curves made for an edge.
    curves: IndexedDataMapOfShape<Vec<C2DF>>,
    /// `GLOBAL_pidmoslosc2df`: the faces of an edge, filled when they are asked for.
    faces: IndexedDataMapOfShapeListOfShape,
    s1: Shape,
    s2: Shape,
}

thread_local! {
    static PREPARED: RefCell<Option<Prepared>> = const { RefCell::new(None) };
}

/// `FC2D_Prepare(S1, S2)`: from now on curves are remembered, and faces of an edge are looked for in the two shapes.
pub fn fc2d_prepare(s1: &Shape, s2: &Shape) {
    PREPARED.with_borrow_mut(|p| {
        *p = Some(Prepared {
            curves: IndexedDataMapOfShape::new(),
            faces: IndexedDataMapOfShapeListOfShape::new(),
            s1: s1.clone(),
            s2: s2.clone(),
        });
    });
}

/// `FC2D_FancestorE(E)`: a face with the edge in the shapes that were prepared, a null one when there is none.
fn fc2d_fancestor_e(e: &Edge) -> Result<Face> {
    PREPARED.with_borrow_mut(|p| {
        let p = p.as_mut().ok_or(Error::NullObject("FC2D_FancestorE"))?;
        if p.faces.is_empty() {
            top_exp::map_shapes_and_ancestors(&p.s1, ShapeEnum::Edge, ShapeEnum::Face, &mut p.faces);
            top_exp::map_shapes_and_ancestors(&p.s2, ShapeEnum::Edge, ShapeEnum::Face, &mut p.faces);
        }
        match p.faces.seek(e).and_then(|l| l.first()) {
            Some(f) => Ok(topods::face(f)?),
            None => Ok(Face::default()),
        }
    })
}

/// `FC2D_HasC3D(E)`: has the edge a 3D curve?
pub fn fc2d_has_c3d(e: &Edge) -> bool {
    bt::curve(e).0.is_some()
}

/// `FC2D_HasCurveOnSurface`: has the edge a pcurve on the face, or was one made for it?
pub fn fc2d_has_curve_on_surface(e: &Edge, f: &Face) -> Result<bool> {
    let mut c2d = None;
    Ok(fc2d_has_old_curve_on_surface_of(e, f, &mut c2d)? || fc2d_has_new_curve_on_surface_of(e, f, &mut c2d)?)
}

/// `FC2D_HasOldCurveOnSurface`: the pcurve of the edge on the face, its range and the tolerance of the edge.
pub fn fc2d_has_old_curve_on_surface(
    e: &Edge,
    f: &Face,
    c2d: &mut Option<HCurve2d>,
    f2d: &mut f64,
    l2d: &mut f64,
    tol: &mut f64,
) -> Result<bool> {
    *tol = bt::tolerance_edge(e);
    (*c2d, *f2d, *l2d, _) = bt::curve_on_surface(e, f);
    Ok(c2d.is_some())
}

/// `FC2D_HasOldCurveOnSurface` without the range.
pub fn fc2d_has_old_curve_on_surface_of(e: &Edge, f: &Face, c2d: &mut Option<HCurve2d>) -> Result<bool> {
    fc2d_has_old_curve_on_surface(e, f, c2d, &mut 0.0, &mut 0.0, &mut 0.0)
}

/// `FC2D_PNewCurveOnSurface(E, F)`: gives the curve that was made for the edge on the face, if there is one, to `then`.
fn fc2d_p_new_curve_on_surface<R>(e: &Edge, f: &Face, then: impl FnOnce(&mut C2DF) -> R) -> Option<R> {
    PREPARED.with_borrow_mut(|p| {
        let curves = p.as_mut()?.curves.change_seek(e)?;
        curves.iter_mut().find(|c| c.is_face(f)).map(then)
    })
}

/// Puts another curve in the place of the one that was made for the edge on the face, if there is one.
pub(crate) fn fc2d_change_new_curve(e: &Edge, f: &Face, c2d: &HCurve2d) {
    fc2d_p_new_curve_on_surface(e, f, |c| {
        let (_, f2d, l2d, tol) = c.pc();
        c.set_pc(Some(Arc::clone(c2d)), f2d, l2d, tol);
    });
}

/// `FC2D_HasNewCurveOnSurface`: the curve that was made for the edge on the face.
pub fn fc2d_has_new_curve_on_surface(
    e: &Edge,
    f: &Face,
    c2d: &mut Option<HCurve2d>,
    f2d: &mut f64,
    l2d: &mut f64,
    tol: &mut f64,
) -> Result<bool> {
    let Some(new) = fc2d_p_new_curve_on_surface(e, f, |c| c.pc()) else {
        return Ok(false);
    };
    (*c2d, *f2d, *l2d, *tol) = new;
    Ok(true)
}

/// `FC2D_HasNewCurveOnSurface` without the range.
pub fn fc2d_has_new_curve_on_surface_of(e: &Edge, f: &Face, c2d: &mut Option<HCurve2d>) -> Result<bool> {
    fc2d_has_new_curve_on_surface(e, f, c2d, &mut 0.0, &mut 0.0, &mut 0.0)
}

/// `FC2D_AddNewCurveOnSurface`: remembers a curve, in the place of all others of the edge. 1 when it does not.
pub fn fc2d_add_new_curve_on_surface(
    c2d: Option<&HCurve2d>,
    e: &Edge,
    f: &Face,
    f2d: f64,
    l2d: f64,
    tol: f64,
) -> i32 {
    let Some(c2d) = c2d else {
        return 1;
    };
    PREPARED.with_borrow_mut(|p| {
        let Some(p) = p.as_mut() else {
            return 1;
        };
        let i = p.curves.add(e, Vec::new());
        *p.curves.change_from_index(i) = vec![C2DF::new(Some(Arc::clone(c2d)), f2d, l2d, tol, f)];
        0
    })
}

/// `BRep_Tool::Curve(E, L, f, l)` moved by `L`.
fn curve3d_of(e: &Edge) -> Result<Option<(HCurve, f64, f64)>> {
    let (c, f, l) = bt::curve_transformed(e)?;
    Ok(c.map(|c| (c, f, l)))
}

/// `FC2D_make2d(E, F, f2d, l2d, tol, trim3d = false)`: makes the curve of the edge on the face from its 3D curve, or
/// from its curve on another face. `trim3d`: only the part in the range of the edge.
fn fc2d_make2d(
    e: &Edge,
    f: &Face,
    f2d: &mut f64,
    l2d: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    fc2d_make2d_beside(e, f, None, f2d, l2d, tol, trim3d)
}

/// `FC2D_MakeCurveOnSurface(E, F, f, l, tol, trim3d = false)`: makes a curve and remembers it.
pub fn fc2d_make_curve_on_surface(
    e: &Edge,
    f: &Face,
    first: &mut f64,
    l: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    let c2d = fc2d_make2d(e, f, first, l, tol, trim3d)?;
    fc2d_add_new_curve_on_surface(c2d.as_ref(), e, f, *first, *l, *tol);
    Ok(c2d)
}

/// `FC2D_CurveOnSurface(E, F, f, l, tol, trim3d = false)`: the pcurve of the edge on the face; one is made when there
/// is none.
pub fn fc2d_curve_on_surface(
    e: &Edge,
    f: &Face,
    first: &mut f64,
    l: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    let mut c2d = None;
    if fc2d_has_old_curve_on_surface(e, f, &mut c2d, first, l, tol)?
        || fc2d_has_new_curve_on_surface(e, f, &mut c2d, first, l, tol)?
    {
        return Ok(c2d);
    }
    fc2d_make_curve_on_surface(e, f, first, l, tol, trim3d)
}

/// `FC2D_EditableCurveOnSurface(E, F, f, l, tol, trim3d = false)`: the same; the C++ copies the pcurve of the edge, so
/// that it can be changed.
pub fn fc2d_editable_curve_on_surface(
    e: &Edge,
    f: &Face,
    first: &mut f64,
    l: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    fc2d_curve_on_surface(e, f, first, l, tol, trim3d)
}

/// `FC2D_translate(C2D, E, F, EF)`: moves a line along u or v on a periodic surface to where the pcurve of `EF`
/// starts.
fn fc2d_translate(c2d: &mut HCurve2d, f: &Face, ef: &Edge) -> Result<()> {
    let s1 = bt::surface(f).0.ok_or(Error::NullObject("FC2D_translate"))?;
    let isperio = s1.is_u_periodic() || s1.is_v_periodic();
    let (mut isuiso, mut isviso, mut d2d, mut o2d) = (false, false, Dir2d::DX, Pnt2d::default());
    let is_iso = uviso(Some(c2d), &mut isuiso, &mut isviso, &mut d2d, &mut o2d);
    if isperio && is_iso && !ef.is_null() {
        let (p1, _) = bt::uv_points_face(ef, &f.oriented(Orientation::Forward));
        let factor = if isuiso { p1.x() - o2d.x() } else { p1.y() - o2d.y() };
        if factor.abs() > 1.0e-6 {
            let transl = if isviso { Vec2d::new(0.0, 1.0) } else { Vec2d::new(1.0, 0.0) };
            Arc::make_mut(c2d).translate(&transl.multiplied(factor))?;
        }
    }
    Ok(())
}

/// `FC2D_make2d(E, F, EF, f2d, l2d, tol, trim3d = false)`: the same, moved to the pcurve of the edge `ef`.
fn fc2d_make2d_beside(
    e: &Edge,
    f: &Face,
    ef: Option<&Edge>,
    f2d: &mut f64,
    l2d: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    let (old, first, last, _) = bt::curve_on_surface(e, f);
    if old.is_some() {
        (*f2d, *l2d) = (first, last);
        return Ok(old);
    }
    let mut c2d = if let Some((c, f3d, l3d)) = curve3d_of(e)? {
        let (first, last) = if trim3d { (f3d, l3d) } else { (0.0, 0.0) };
        let c2d = CurveTool::make_pcurve_on_face(f, &c, tol, first, last)?;
        (*f2d, *l2d) = (f3d, l3d);
        c2d
    } else {
        let fe = fc2d_fancestor_e(e)?;
        if fe.is_null() {
            return Ok(None);
        }
        let bas = BRepAdaptorSurface::new(f, false)?;
        let ac = BRepAdaptorCurve::on_face(e, &fe)?;
        let mut tolin = 0.0;
        ftol_face_tolerances3d(f, &fe, &mut tolin)?;
        let projcurv = ProjectedCurve::new(&bas.to_surface(), &CurveAdaptor::from(ac), tolin)?;
        let c2d = make_pcurve(&projcurv)?;
        (*f2d, *l2d) = bt::range(e);
        c2d
    };
    if let (Some(c2d), Some(ef)) = (&mut c2d, ef) {
        fc2d_translate(c2d, f, ef)?;
    }
    Ok(c2d)
}

/// `FC2D_CurveOnSurface(E, F, EF, f2d, l2d, tol, trim3d = false)`: the pcurve of the edge on the face; one that is made
/// is moved to the pcurve of the edge `ef`.
pub fn fc2d_curve_on_surface_beside(
    e: &Edge,
    f: &Face,
    ef: &Edge,
    f2d: &mut f64,
    l2d: &mut f64,
    tol: &mut f64,
    trim3d: bool,
) -> Result<Option<HCurve2d>> {
    let mut c2d = None;
    if fc2d_has_old_curve_on_surface(e, f, &mut c2d, f2d, l2d, tol)? {
        return Ok(c2d);
    }
    if fc2d_has_new_curve_on_surface(e, f, &mut c2d, f2d, l2d, tol)? {
        if let Some(c2d) = &mut c2d {
            fc2d_translate(c2d, f, ef)?;
        }
        fc2d_p_new_curve_on_surface(e, f, |c| c.set_pc(c2d.clone(), *f2d, *l2d, *tol));
        return Ok(c2d);
    }
    let c2d = fc2d_make2d_beside(e, f, Some(ef), f2d, l2d, tol, trim3d)?;
    fc2d_add_new_curve_on_surface(c2d.as_ref(), e, f, *f2d, *l2d, *tol);
    Ok(c2d)
}
