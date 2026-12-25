// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBool/BRepFill/BRepFill_Sweep.{hxx,cxx}`.
//!
//! SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0
//!
//! Original copyright:
//! Copyright (c) 1998-1999 Matra Datavision
//! Copyright (c) 1999-2014 OPEN CASCADE SAS

use std::sync::Arc;

use occt_approx2::approx_curve_on_surface::ApproxCurveOnSurface;
use occt_approx2::approx_same_parameter::SameParameter;
use occt_approx2::geomlib::tools::same_range as geomlib_same_range;
use occt_bnd::BndBox;
use occt_brepadaptor::brep::BRepAdaptorCurve;
use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder::make_face::MakeFace;
use occt_brepbuilder::brep_lib::check_same_range;
use occt_brepbuilder2::brep_lib::regularity::{encode_regularity, encode_regularity_edge};
use occt_brepbuilder2::find_surface::FindSurface;
use occt_brepbuilder2::gcpnts::abscissa::AbscissaPoint;
use occt_brepbuilder2::make_wire::MakeWire;
use occt_brepbuilder2::reshape::Substitution;
use occt_brepadaptor::wire_explorer::WireExplorer;
use occt_check::edge::EdgeCheck;
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, SurfaceAdaptor};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{
    Curve, CurveType, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve,
    GeomSurface, HCurve, HSurface, Plane, Shape as GeomShape, Surface,
};
use occt_geomfill::geomlib::planar_surface;
use occt_geomfill::geomlib_extend::extend_surf_by_length;
use occt_geomfill::sweep::{ApproxStyle, Sweep as GeomFillSweep};
use occt_gp::precision::{angular, confusion, p_confusion};
use occt_gp::{Dir2d, Pnt, Pnt2d, Vec2d, Vec3};
use occt_projapprox::check_curve_on_surface::CheckCurveOnSurface;
use occt_topo::brep::tool;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::top_exp;
use occt_topo::top_tools::{IndexedDataMapOfShape, IndexedDataMapOfShapeListOfShape, MapOfShape};
use occt_topo::top_loc::Location;
use occt_topo::topods::{self, Builder, Edge, Face, Iterator as TIterator, Shape, Shell, Vertex, Wire};

use crate::enums::TransitionStyle;
use crate::helpers::bind;
use crate::location_law::LocationLaw;
use crate::section_law::SectionLaw;
use crate::{Error, Result};

mod corner;

// ---------------------------------------------------------------------------
// Simple 2D shape table (1-based indexing matching OCCT HArray2<TopoDS_Shape>)
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
pub struct ShapeGrid {
    rows: usize,
    cols: usize,
    data: Vec<Shape>,
}

impl ShapeGrid {
    pub fn new(rows: usize, cols: usize) -> Self {
        Self {
            rows,
            cols,
            data: vec![Shape::default(); rows * cols],
        }
    }

    pub fn nb_rows(&self) -> usize {
        self.rows
    }

    pub fn nb_cols(&self) -> usize {
        self.cols
    }

    /// 1-based `(row, col)` getter.
    pub fn get(&self, row: usize, col: usize) -> &Shape {
        &self.data[(row - 1) * self.cols + (col - 1)]
    }

    /// 1-based `(row, col)` mutable getter.
    pub fn get_mut(&mut self, row: usize, col: usize) -> &mut Shape {
        &mut self.data[(row - 1) * self.cols + (col - 1)]
    }

    /// 1-based `(row, col)` setter.
    pub fn set(&mut self, row: usize, col: usize, s: Shape) {
        self.data[(row - 1) * self.cols + (col - 1)] = s;
    }
}

/// OCCT's `Tapes` (by an edge of the section) and `Rails` (by a vertex): what an earlier sweep along the same path made.
pub type TapeMap = IndexedDataMapOfShape<ShapeGrid>;

// ---------------------------------------------------------------------------
// Private helpers matching anonymous functions in BRepFill_Sweep.cxx
// ---------------------------------------------------------------------------

/// `NumberOfPoles` in `BRepFill_Sweep.cxx`.
fn number_of_poles(w: &Wire) -> Result<i32> {
    let mut nb_points = 0;
    let mut iter = TIterator::of(w.as_shape());
    while iter.more() {
        let c = BRepAdaptorCurve::new(&topods::edge(iter.value())?)?;
        iter.next();
        if (c.first_parameter() - c.last_parameter()).abs() < f64::MIN_POSITIVE {
            continue;
        }
        nb_points += match c.get_type() {
            CurveType::BezierCurve | CurveType::BSplineCurve => match c.nb_poles()? {
                n if n >= 2 => n,
                _ => 0,
            },
            CurveType::Line => 2,
            CurveType::Circle | CurveType::Ellipse | CurveType::Hyperbola | CurveType::Parabola => 4,
            _ => 15 + c.nb_intervals(GeomShape::C3)?,
        };
    }
    Ok(nb_points)
}

/// `HasPCurves` in `BRepFill_Sweep.cxx`.
fn has_pcurves(e: &Edge) -> bool {
    let (c2d, _, _, _, _) = tool::curve_on_surface_first(e);
    c2d.is_some()
}

/// `Box` in `BRepFill_Sweep.cxx`.
fn box_of_section(sec: &mut dyn occt_geomfill::section::SectionLaw, u: f64) -> Result<BndBox> {
    let (nb_poles, _, _) = sec.section_shape();
    let mut poles = vec![Pnt::new(0.0, 0.0, 0.0); nb_poles];
    let mut weights = vec![1.0_f64; nb_poles];
    sec.d0(u, &mut poles, &mut weights)?;
    let mut b = BndBox::new();
    for p in &poles {
        b.add_pnt(p);
    }
    Ok(b)
}

/// `Couture` in `BRepFill_Sweep.cxx`.
fn couture(e: &Edge, s: &HSurface, loc: &Location) -> Option<HCurve2d> {
    let l = loc.predivided(e.as_shape().location());
    let e_is_reversed = e.as_shape().orientation() == Orientation::Reversed;
    let tsh = e.as_shape().tshape()?;
    let te = tsh.edge_data()?;
    for cr in &te.curves {
        if let occt_topo::brep::CurveRepresentation::CurveOnClosedSurface {
            g,
            pcurve,
            pcurve2,
            surface,
            ..
        } = cr
        {
            let same_surf = match surface {
                Some(cs) => Arc::ptr_eq(cs, s),
                None => false,
            };
            if same_surf && g.location == l {
                return if e_is_reversed {
                    Some(pcurve2.clone())
                } else {
                    Some(pcurve.clone())
                };
            }
        } else if let occt_topo::brep::CurveRepresentation::CurveOnSurface {
            g,
            pcurve,
            surface,
            ..
        } = cr
        {
            let same_surf = match surface {
                Some(cs) => Arc::ptr_eq(cs, s),
                None => false,
            };
            if same_surf && g.location == l {
                return Some(pcurve.clone());
            }
        }
    }
    None
}

/// `CheckSameParameter` in `BRepFill_Sweep.cxx`: do both curves run together within `tol3d`, and how far apart are they?
fn check_same_parameter(c3d: &GeomAdaptorCurve, pcurve: &HCurve2d, s: &GeomAdaptorSurface, tol3d: f64) -> Result<(bool, f64)> {
    const NBP: i32 = 45;
    let mut tol_reached = 0.0;
    let f = c3d.first_parameter();
    let l = c3d.last_parameter();
    let step = 1.0 / f64::from(NBP - 1);
    for i in 0..NBP {
        let t = step * f64::from(i);
        let t = (1.0 - t) * f + t * l;
        let p2d = pcurve.value(t)?;
        let d2 = s.value(p2d.x(), p2d.y())?.square_distance(&c3d.value(t)?);
        if tol_reached < d2 {
            tol_reached = d2;
        }
    }
    let tol_reached = tol_reached.sqrt();
    Ok(if tol_reached > tol3d { (false, tol_reached * 2.0) } else { (true, (tol_reached * 2.0).max(confusion())) })
}

/// `SameParameter` in `BRepFill_Sweep.cxx`: the 2D curve is fitted to the edge's; an edge without 2D curves gets a new
/// 3D curve instead. The tolerance reached, or none when it failed.
fn same_parameter(e: &Edge, pcurve: &mut HCurve2d, surf: &HSurface, tol3d: f64) -> Result<Option<f64>> {
    let (c3d, f, l) = tool::curve_transformed(e)?;
    let hc3d = GeomAdaptorCurve::with_bounds(&c3d.ok_or(Error::NullObject("BRepFill_Sweep: an edge without a curve"))?, f, l)?;
    let s = GeomAdaptorSurface::new(surf)?;
    let (ok, tol_reached) = check_same_parameter(&hc3d, pcurve, &s, tol3d)?;
    if ok {
        return Ok(Some(tol_reached));
    }
    let c2d = Curve2dAdaptor::Geom(Geom2dAdaptorCurve::new(pcurve)?);
    if !has_pcurves(e) {
        let mut app = ApproxCurveOnSurface::init(
            c2d.clone(),
            SurfaceAdaptor::Geom(s.clone()),
            c2d.first_parameter(),
            c2d.last_parameter(),
            confusion(),
        );
        app.perform(10, 10, GeomShape::C1, true, false)?;
        if let (true, true, Some(c)) = (app.is_done(), app.has_result(), app.curve3d()) {
            let error = app.max_error_3d();
            Builder.update_edge_curve(e, Some(Arc::new(Curve::BSpline(c.clone()))), &Location::default(), error)?;
            return Ok(Some(error));
        }
    }
    let sp = SameParameter::with_adaptors(CurveAdaptor::Geom(hc3d), c2d, SurfaceAdaptor::Geom(s), tol3d)?;
    if !sp.is_same_parameter() {
        if !sp.is_done() {
            return Ok(None);
        }
        if let Some(c) = sp.curve2d() {
            *pcurve = c.clone();
        }
    }
    // Curves that already run together leave no curve on the surface: no distance can be told, which counts as a failure.
    let Some(on_surface) = sp.curve_on_surface() else { return Ok(None) };
    let mut check = CheckCurveOnSurface::new(sp.curve3d(), p_confusion());
    check.perform(on_surface);
    let mut res_tol = check.max_distance();
    if res_tol > tol3d {
        if res_tol > tol_reached {
            return Ok(None);
        }
    } else {
        res_tol = res_tol.max(confusion()) * 1.05;
    }
    Ok(Some(1.1 * res_tol))
}

/// `CorrectSameParameter` in `BRepFill_Sweep.cxx`: the tolerance of the edge covers its curves on both faces.
fn correct_same_parameter(edge: &Edge, face1: &Face, face2: &Face) -> Result<()> {
    const NCONTROL: i32 = 23;
    if tool::degenerated(edge) {
        return Ok(());
    }
    let (c3d, fpar, lpar) = tool::curve_transformed(edge)?;
    let c3d = c3d.ok_or(Error::NullObject("BRepFill_Sweep: an edge without a curve"))?;
    let other = if face1.is_same(face2.as_shape()) { edge.reversed() } else { edge.clone() };
    let on = [BRepAdaptorCurve::on_face(edge, face1)?, BRepAdaptorCurve::on_face(&other, face2)?];
    let mut max_sq_dist = 0.0;
    let delta = (lpar - fpar) / f64::from(NCONTROL);
    for i in 0..=NCONTROL {
        let param = fpar + f64::from(i) * delta;
        let pnt = c3d.value(param)?;
        for c in &on {
            let d = pnt.square_distance(&c.d0(param)?);
            if d > max_sq_dist {
                max_sq_dist = d;
            }
        }
    }
    Builder.update_edge_tol(edge, max_sq_dist.sqrt())?;
    Ok(())
}

/// `Oriente` in `BRepFill_Sweep.cxx`.
fn oriente(s: &HSurface, e: &mut Edge) -> Result<()> {
    let (u_first, _, v_first, _) = s.bounds();
    let (c, f, l, _) = tool::curve_on_surface_sl(e, Some(s), &Location::default());
    let c = c.ok_or(Error::NullObject("BRepFill_Sweep: an edge without a 2D curve"))?;
    let d1 = c.d1((f + l) / 2.0)?;
    let p = d1.p;
    let d = d1.d1;
    let u_ref = Vec2d::new(1.0, 0.0);
    let v_ref = Vec2d::new(0.0, 1.0);
    let is_u_iso = d.is_parallel(&v_ref, 0.1)?;
    let (is_first, is_opposite) = if is_u_iso {
        *e = e.oriented(Orientation::Reversed);
        (
            (p.x() - u_first).abs() < confusion(),
            d.is_opposite(&v_ref, 0.1)?,
        )
    } else {
        *e = e.oriented(Orientation::Forward);
        (
            (p.y() - v_first).abs() < confusion(),
            d.is_opposite(&u_ref, 0.1)?,
        )
    };
    if !is_first {
        *e = e.reversed();
    }
    if is_opposite {
        *e = e.reversed();
    }
    Ok(())
}

/// `UpdateEdgeOnPlane` in `BRepFill_Sweep.cxx`.
fn update_edge_on_plane(f: &Face, e: &Edge) -> Result<()> {
    let bb = Builder;
    let (c2d, _, _, _) = tool::curve_on_surface(e, f);
    let (s, _) = tool::surface(f);
    let loc = Location::default();
    let mut tol = tool::tolerance_edge(e);
    bb.update_edge_pcurve(e, c2d, s.as_ref(), &loc, tol)?;
    tol = tol.max(EdgeCheck::new(e)?.tolerance()?);
    bb.update_edge_tol(e, tol)?;
    tol *= 1.01;
    let (vf, vl) = top_exp::vertices(e, false);
    if !vf.is_null() && tool::tolerance_vertex(&vf) < tol {
        bb.update_vertex_tol(&vf, tol)?;
    }
    if !vl.is_null() && tool::tolerance_vertex(&vl) < tol {
        bb.update_vertex_tol(&vl, tol)?;
    }
    Ok(())
}

/// Set `TEdge` tolerance directly (bypassing `max` semantics of `Builder::update_edge_tol`).
fn force_edge_tol(e: &Edge, tol: f64) {
    if let Some(tsh) = e.as_shape().tshape() {
        if let Some(mut te) = tsh.edge_data_mut() {
            te.tolerance = tol;
        }
    }
}

/// Adds an edge to the wire. The wire may take a copy with vertices of its own: `ee_map` remembers it.
fn add_to_wire(b: &mut MakeWire, e: &Edge, is_plan: bool, ee_map: &mut IndexedDataMapOfShape<Shape>) -> Result<()> {
    if is_plan && tool::degenerated(e) {
        return Ok(());
    }
    b.add_edge(e)?;
    if !tool::degenerated(e) {
        let mut new_edge = Shape::default();
        let mut it = TIterator::of(b.wire()?.as_shape());
        while it.more() {
            new_edge = it.value().clone();
            it.next();
        }
        if !e.is_same(&new_edge) {
            bind(ee_map, e.as_shape(), new_edge);
        }
    }
    Ok(())
}

/// `BuildFace` in `BRepFill_Sweep.cxx`: a face from a surface and its four borders, U and V in turn. A flat one gets a
/// plane instead of the surface.
#[allow(clippy::too_many_arguments)]
fn build_face(
    s: &HSurface,
    edges: [&Edge; 4],
    ee_map: &mut IndexedDataMapOfShape<Shape>,
    exch_uv: bool,
    u_reverse: bool,
) -> Result<Face> {
    let bb = Builder;
    let [e1, e2, e3, e4] = edges;
    let tols = edges.map(tool::tolerance_edge);
    let tol = tols[0].min(tols[1]).min(tols[2].min(tols[3]));

    let mut the_plane: Option<Plane> = None;
    if !e1.is_same(e3.as_shape()) && !e2.is_same(e4.as_shape()) {
        // (A seam is never flat.)
        if let Some(p) = planar_surface(s, tol)? {
            the_plane = Some(Plane::from_pln(&p));
        } else {
            for e in edges {
                force_edge_tol(e, confusion());
            }
            let mut mw = MakeWire::new();
            for e in edges {
                mw.add_edge(e)?;
            }
            let wire = mw.wire()?;
            if number_of_poles(wire)? <= 100 {
                let fs = FindSurface::new(wire.as_shape(), -1.0, true, false)?;
                if let (true, Some(Surface::Plane(p))) = (fs.found(), fs.surface().map(|h| &**h)) {
                    the_plane = Some(*p);
                }
            }
            for (e, t) in edges.into_iter().zip(tols) {
                bb.update_edge_tol(e, t)?;
            }
        }
    }
    let is_plan = the_plane.is_some();

    let mut b = MakeWire::new();
    let mut o1 = e1.clone();
    oriente(s, &mut o1)?;
    if !is_plan || !tool::degenerated(&o1) {
        b.add_edge(&o1)?;
    }
    let mut o2 = e2.clone();
    oriente(s, &mut o2)?;
    add_to_wire(&mut b, &o2, is_plan, ee_map)?;
    for (e, twin, twin_o) in [(e3, e1, &o1), (e4, e2, &o2)] {
        let o = if e.is_same(twin.as_shape()) {
            twin_o.reversed()
        } else {
            let mut o = e.clone();
            oriente(s, &mut o)?;
            o
        };
        add_to_wire(&mut b, &o, is_plan, ee_map)?;
    }
    let ww = b.wire()?.clone();

    let mut f = Face::default();
    if let Some(mut plane) = the_plane {
        let (u1, u2, v1, v2) = s.bounds();
        let d = s.d1((u1 + u2) / 2.0, (v1 + v2) / 2.0)?;
        let np = Vec3::from_dir(plane.pln().axis().direction());
        if d.d1u.crossed(&d.d1v).dot(&np) < 0.0 {
            plane.u_reverse();
        }
        let hp: HSurface = Arc::new(Surface::Plane(plane));
        let mkf = MakeFace::surface_wire(&hp, &ww, true)?;
        if mkf.is_done() {
            let loc = Location::default();
            for (e, t) in edges.into_iter().zip(tols) {
                bb.update_edge_pcurve(e, None, Some(s), &loc, t)?;
            }
            f = mkf.face_result()?.clone();
            for e in edges {
                update_edge_on_plane(&f, e)?;
            }
        }
    } else {
        f = bb.make_face(Some(s.clone()), confusion());
        bb.add(f.as_shape(), ww.as_shape())?;
    }
    if exch_uv {
        f = f.reversed();
    }
    if u_reverse {
        f = f.reversed();
    }
    Ok(f)
}

/// `BuildVertex` in `BRepFill_Sweep.cxx`.
fn build_vertex(iso: &HCurve, is_first: bool, first: f64, last: f64) -> Result<Vertex> {
    let val = if is_first { first } else { last };
    let p = iso.value(val)?;
    Ok(Builder.make_vertex(&p, confusion()))
}

/// `NullEdge` in `BRepFill_Sweep.cxx`.
fn null_edge(v: &Vertex) -> Result<Edge> {
    let bb = Builder;
    let e = bb.make_edge_empty();
    let vf = v.oriented(Orientation::Forward);
    let vr = vf.reversed();
    bb.add(e.as_shape(), vf.as_shape())?;
    bb.add(e.as_shape(), vr.as_shape())?;
    bb.degenerated(&e, true)?;
    Ok(e)
}

/// `BuildEdge(S, isUiso, ValIso, VFirst, VLast, Tol)` in `BRepFill_Sweep.cxx`.
fn build_edge_iso(
    s: &HSurface,
    is_u_iso: bool,
    val_iso: f64,
    v_first: &Vertex,
    v_last: &Vertex,
    tol: f64,
) -> Result<Edge> {
    let bb = Builder;
    let iso: HCurve = Arc::new(if is_u_iso {
        s.u_iso(val_iso)?
    } else {
        s.v_iso(val_iso)?
    });
    let mut sing = false;
    if v_first.as_shape().is_same(v_last.as_shape()) {
        let mut t = tool::tolerance_vertex(v_first);
        if tol > t {
            t = tol;
        }
        let mid = (iso.first_parameter() + iso.last_parameter()) / 2.0;
        let p = iso.value(mid)?;
        if p.distance(&tool::pnt(v_first)) < t {
            let ac = GeomAdaptorCurve::new(&iso)?;
            sing = AbscissaPoint::length_all(&ac, Some(t / 4.0))? < t;
        }
    }

    let e = if sing {
        let ee = null_edge(v_first)?;
        bb.degenerated(&ee, true)?;
        ee
    } else {
        let p1 = iso.first_parameter();
        let p2 = iso.last_parameter();
        let pt1 = iso.value(p1)?;
        let pt2 = iso.value(p2)?;
        let t1 = tool::tolerance_vertex(v_first);
        let t2 = tool::tolerance_vertex(v_last);
        let pf = tool::pnt(v_first);
        let pl = tool::pnt(v_last);
        let p11 = pt1.distance(&pf);
        let p22 = pt2.distance(&pl);
        let p12 = pt1.distance(&pl);
        let p21 = pt2.distance(&pf);
        let fwd = p11 < p12 && p22 < p21;
        if fwd {
            if p11 >= t1 {
                bb.update_vertex_tol(v_first, 1.01 * p11)?;
            }
            if p22 >= t2 {
                bb.update_vertex_tol(v_last, 1.01 * p22)?;
            }
        } else {
            if p12 >= t2 {
                bb.update_vertex_tol(v_last, 1.01 * p12)?;
            }
            if p21 >= t1 {
                bb.update_vertex_tol(v_first, 1.01 * p21)?;
            }
        }
        let mk_e = if fwd {
            MakeEdge::curve_vertices_params(&iso, v_first, v_last, p1, p2)?
        } else {
            MakeEdge::curve_vertices_params(&iso, v_last, v_first, p1, p2)?
        };
        if !mk_e.is_done() {
            return Err(Error::Construction("BRepFill_Sweep::BuildEdge"));
        }
        mk_e.edge()?.clone()
    };

    let ga_s = GeomAdaptorSurface::new(s)?;
    let (u_min, _, v_min, _) = s.bounds();
    let l2d: HCurve2d = if is_u_iso {
        let p = Pnt2d::new(val_iso, v_min - iso.first_parameter());
        let d = Dir2d::new(0.0, 1.0)?;
        Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p, d)))
    } else {
        let p = Pnt2d::new(u_min - iso.first_parameter(), val_iso);
        let d = Dir2d::new(1.0, 0.0)?;
        Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p, d)))
    };

    let loc = Location::default();
    bb.update_edge_pcurve(&e, Some(l2d.clone()), Some(s), &loc, confusion())?;
    if sing {
        bb.range_on_surface(&e, Some(s), &loc, iso.first_parameter(), iso.last_parameter())?;
    }

    let ga_iso = GeomAdaptorCurve::new(&iso)?;
    let (_, the_tol) = check_same_parameter(&ga_iso, &l2d, &ga_s, 1.0e-4)?;
    bb.update_edge_tol(&e, the_tol)?;
    Ok(e)
}

/// `UpdateEdge(E, S, isUiso, ValIso)` in `BRepFill_Sweep.cxx`.
fn update_edge_iso(e: &mut Edge, s: &HSurface, is_u_iso: bool, val_iso: f64) -> Result<()> {
    let bb = Builder;
    let loc = Location::default();
    let (u_first, u_last, v_first, v_last) = s.bounds();
    let iso: HCurve = Arc::new(if is_u_iso {
        s.u_iso(val_iso)?
    } else {
        s.v_iso(val_iso)?
    });
    let mut sing = false;
    let (vf, vl) = top_exp::vertices(e, false);
    if !vf.is_null() && vf.as_shape().is_same(vl.as_shape()) {
        let t = tool::tolerance_vertex(&vf);
        let mid = (iso.first_parameter() + iso.last_parameter()) / 2.0;
        let pmid = iso.value(mid)?;
        if pmid.distance(&tool::pnt(&vf)) < t {
            let ac = GeomAdaptorCurve::new(&iso)?;
            sing = AbscissaPoint::length_all(&ac, Some(t / 4.0))? < t;
        }
    }

    let (l_line, mut f2d, mut l2d) = if is_u_iso {
        let p = Pnt2d::new(val_iso, 0.0);
        let d = Dir2d::new(0.0, 1.0)?;
        (Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p, d))), v_first, v_last)
    } else {
        let p = Pnt2d::new(0.0, val_iso);
        let d = Dir2d::new(1.0, 0.0)?;
        (Arc::new(Curve2d::Line(Line2d::from_pnt_dir(p, d))), u_first, u_last)
    };
    let mut cl: HCurve2d = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(
        l_line.clone(),
        f2d,
        l2d,
        true,
        true,
    )?));

    let tol = 1.0e-4;
    let (mut first, mut last) = tool::range(e);
    let mut reverse = false;
    if !vf.is_null() && !vf.as_shape().is_same(vl.as_shape()) {
        let p2d = cl.value(f2d)?;
        let p_on_s = s.value(p2d.x(), p2d.y())?;
        reverse = p_on_s.distance(&tool::pnt(&vl)) < p_on_s.distance(&tool::pnt(&vf));
    } else if !sing {
        let dc3d = BRepAdaptorCurve::new(e)?.d1(first)?;
        let dcl = cl.d1(f2d)?;
        let ds = s.d1(dcl.p.x(), dcl.p.y())?;
        let mut v3d = Vec3::default();
        v3d.set_linear_form_a2(dcl.d1.x(), &ds.d1u, dcl.d1.y(), &ds.d1v);
        reverse = dc3d.d1.angle(&v3d)? > tol;
    }

    if reverse {
        let rev_c2d = l_line.reversed();
        let tr = TrimmedCurve2d::new(Arc::new(rev_c2d), -l2d, -f2d, true, true)?;
        f2d = tr.first_parameter();
        l2d = tr.last_parameter();
        cl = Arc::new(Curve2d::Trimmed(tr));
    }

    if sing {
        bb.update_edge_curve(e, None, &loc, 0.0)?;
        bb.degenerated(e, true)?;
        bb.range(e, f2d, l2d, false)?;
        first = f2d;
        last = l2d;
    }

    if first != f2d || last != l2d {
        let c2d_res = geomlib_same_range(p_confusion(), &cl, f2d, l2d, first, last)?;
        if let Some(c2d) = c2d_res {
            cl = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(
                c2d, first, last, true, true,
            )?));
        }
    }

    // Update vertex tolerances
    let (vf2, vl2) = top_exp::vertices(e, false);
    if !vf2.is_null() {
        let p2d = cl.value(first)?;
        let p_on_s = s.value(p2d.x(), p2d.y())?;
        bb.update_vertex_tol(&vf2, p_on_s.distance(&tool::pnt(&vf2)))?;
    }
    if !vl2.is_null() {
        let p2d = cl.value(last)?;
        let p_on_s = s.value(p2d.x(), p2d.y())?;
        bb.update_vertex_tol(&vl2, p_on_s.distance(&tool::pnt(&vl2)))?;
    }

    if !sing {
        if let Some(r) = same_parameter(e, &mut cl, s, tol)? {
            bb.update_edge_tol(e, r)?;
        }
    }

    match couture(e, s, &loc) {
        None => {
            bb.update_edge_pcurve(e, Some(cl), Some(s), &loc, confusion())?;
        }
        Some(pcurve) => {
            let mut ee = e.clone();
            oriente(s, &mut ee)?;
            if ee.as_shape().orientation() == Orientation::Reversed {
                bb.update_edge_pcurves(e, Some(cl), Some(pcurve), Some(s), &loc, confusion())?;
            } else {
                bb.update_edge_pcurves(e, Some(pcurve), Some(cl), Some(s), &loc, confusion())?;
            }
        }
    }

    if !tool::same_range(e) {
        bb.range_on_surface(e, Some(s), &loc, first, last)?;
    }
    Ok(())
}

/// `IsDegen` in `BRepFill_Sweep.cxx`.
fn is_degen(s: &HSurface, tol: f64) -> Result<bool> {
    let nb = 5;
    let (u_min, u_max, v_min, v_max) = s.bounds();

    // Check iso-U length
    let t = (u_min + u_max) / 2.0;
    let p1 = s.value(t, v_min)?;
    let p2 = s.value(t, (v_min + v_max) / 2.0)?;
    let p3 = s.value(t, v_max)?;
    let mut b = (p1.distance(&p2) + p2.distance(&p3)) < tol;
    let dt_u = (u_max - u_min) / (nb + 1) as f64;
    let mut ii = 1;
    while b && ii <= nb {
        let tu = u_min + ii as f64 * dt_u;
        let iso: HCurve = Arc::new(s.u_iso(tu)?);
        let ac = GeomAdaptorCurve::new(&iso)?;
        let l = AbscissaPoint::length_all(&ac, Some(tol / 4.0))?;
        b = l <= tol;
        ii += 1;
    }
    if b {
        return Ok(true);
    }

    // Check iso-V length
    let t = (v_min + v_max) / 2.0;
    let p1 = s.value(u_min, t)?;
    let p2 = s.value((u_min + u_max) / 2.0, t)?;
    let p3 = s.value(u_max, t)?;
    b = (p1.distance(&p2) + p2.distance(&p3)) < tol;
    let dt_v = (v_max - v_min) / (nb + 1) as f64;
    ii = 1;
    while b && ii <= nb {
        let tv = v_min + ii as f64 * dt_v;
        let iso: HCurve = Arc::new(s.v_iso(tv)?);
        let ac = GeomAdaptorCurve::new(&iso)?;
        let l = AbscissaPoint::length_all(&ac, Some(tol / 4.0))?;
        b = l <= tol;
        ii += 1;
    }
    Ok(b)
}

/// `ReverseEdgeInFirstOrLastWire` in `BRepFill_Sweep.cxx`.
fn reverse_edge_in_wire(wire: &mut Wire, edge: &Shape) {
    if wire.as_shape().is_null() {
        return;
    }
    let mut found = None;
    let mut it = TIterator::of(wire.as_shape());
    while it.more() {
        if it.value().is_same(edge) {
            found = Some(it.value().clone());
            break;
        }
        it.next();
    }
    if let Some(e) = found {
        let bb = Builder;
        wire.as_shape().set_free(true);
        let _ = bb.remove(wire.as_shape(), &e);
        let _ = bb.add(wire.as_shape(), &e.reversed());
    }
}

/// `ReverseModifiedEdges` in `BRepFill_Sweep.cxx`.
fn reverse_modified_edges(wire: &mut Wire, emap: &MapOfShape) {
    if wire.as_shape().is_null() || emap.is_empty() {
        return;
    }
    let bb = Builder;
    let mut ledges = Vec::new();
    let mut it = TIterator::of(wire.as_shape());
    while it.more() {
        ledges.push(it.value().clone());
        it.next();
    }
    wire.as_shape().set_free(true);
    for e in &ledges {
        let _ = bb.remove(wire.as_shape(), e);
    }
    for mut e in ledges {
        if emap.contains(&e) {
            e = e.reversed();
        }
        let _ = bb.add(wire.as_shape(), &e);
    }
}

/// `Substitute` in `BRepFill_Sweep.cxx`.
fn substitute_edge(sub: &mut Substitution, old: &Edge, new_e: &Edge) {
    let (ov1, ov2) = top_exp::vertices(old, false);
    let (nv1, nv2) = top_exp::vertices(new_e, false);
    if !ov1.is_null() && !nv1.is_null() && !sub.is_copied(ov1.as_shape()) {
        sub.substitute(ov1.as_shape(), &[nv1.oriented(Orientation::Forward).into_shape()]);
    }
    if !ov2.is_null() && !nv2.is_null() && !sub.is_copied(ov2.as_shape()) {
        sub.substitute(ov2.as_shape(), &[nv2.oriented(Orientation::Forward).into_shape()]);
    }
    if !sub.is_copied(old.as_shape()) {
        sub.substitute(old.as_shape(), &[new_e.oriented(Orientation::Forward).into_shape()]);
    }
}

// ---------------------------------------------------------------------------
// BRepFill_Sweep
// ---------------------------------------------------------------------------

/// What a sweep leaves behind.
pub struct SweepResult {
    pub is_done: bool,
    pub shape: Shape,
    pub error: f64,
    /// `SubShape()`: a face for every edge of the section and of the path.
    pub faces: ShapeGrid,
    /// `InterFaces()`: the edges along the path.
    pub u_edges: ShapeGrid,
    /// `Sections()`: the edges across the path.
    pub sections: ShapeGrid,
    /// `Tape(i)`: the faces of one edge of the section.
    pub tapes: Vec<Shell>,
}

/// Port of OCCT 8.0.2 `BRepFill_Sweep`.
pub struct Sweep<'a> {
    sec: &'a mut dyn SectionLaw,
    loc: &'a mut LocationLaw,
    kpart: bool,
    is_done: bool,
    error: f64,
    my_shape: Shape,
    first_shape: Wire,
    last_shape: Wire,
    my_faces: ShapeGrid,
    my_u_edges: ShapeGrid,
    my_v_edges: ShapeGrid,
    my_tapes: Vec<Shell>,
    my_v_edges_modified: IndexedDataMapOfShape<Shape>,
    /// The faces that fill round corners.
    my_aux_shape: Vec<Shape>,
    my_tol3d: f64,
    my_bound_tol: f64,
    my_tol2d: f64,
    my_tol_angular: f64,
    my_ang_min: f64,
    my_ang_max: f64,
    my_approx_style: ApproxStyle,
    my_continuity: GeomShape,
    my_degmax: i32,
    my_segmax: i32,
    my_force_approx_c1: bool,
}

impl<'a> Sweep<'a> {
    pub fn new(sec: &'a mut dyn SectionLaw, loc: &'a mut LocationLaw, with_kpart: bool) -> Self {
        let mut s = Self {
            sec,
            loc,
            kpart: with_kpart,
            is_done: false,
            error: 0.0,
            my_shape: Shape::default(),
            first_shape: Wire::default(),
            last_shape: Wire::default(),
            my_faces: ShapeGrid::new(0, 0),
            my_u_edges: ShapeGrid::new(0, 0),
            my_v_edges: ShapeGrid::new(0, 0),
            my_tapes: Vec::new(),
            my_v_edges_modified: IndexedDataMapOfShape::new(),
            my_aux_shape: Vec::new(),
            my_tol3d: 1.0e-4,
            my_bound_tol: 1.0,
            my_tol2d: 1.0e-5,
            my_tol_angular: 1.0e-2,
            my_ang_min: 1.0e-2,
            my_ang_max: 6.0,
            my_approx_style: ApproxStyle::Location,
            my_continuity: GeomShape::C2,
            my_degmax: 11,
            my_segmax: 30,
            my_force_approx_c1: false,
        };
        s.set_angular_control(1.0e-2, 6.0);
        s
    }

    pub fn set_bounds(&mut self, first: &Wire, last: &Wire) -> Result<()> {
        self.first_shape = first.clone();
        self.last_shape = last.clone();
        for w in [first, last] {
            if w.is_null() {
                continue;
            }
            let mut wexp = WireExplorer::new(w)?;
            while wexp.more() {
                let e = wexp.current();
                if !check_same_range(e, p_confusion()) {
                    Builder.same_range(e, false)?;
                    Builder.same_parameter(e, false)?;
                }
                wexp.next()?;
            }
        }
        Ok(())
    }

    pub fn set_tolerance(&mut self, tol3d: f64, bound_tol: f64, tol2d: f64, tol_angular: f64) {
        self.my_tol3d = tol3d;
        self.my_bound_tol = bound_tol;
        self.my_tol2d = tol2d;
        self.my_tol_angular = tol_angular;
    }

    pub fn set_angular_control(&mut self, min_angle: f64, max_angle: f64) {
        self.my_ang_min = min_angle.max(angular());
        #[allow(clippy::approx_constant)]
        {
            self.my_ang_max = max_angle.min(6.28);
        }
    }

    pub fn set_force_approx_c1(&mut self, force: bool) {
        self.my_force_approx_c1 = force;
    }

    pub fn into_result(self) -> SweepResult {
        SweepResult {
            is_done: self.is_done,
            shape: self.my_shape,
            error: self.error,
            faces: self.my_faces,
            u_edges: self.my_u_edges,
            sections: self.my_v_edges,
            tapes: self.my_tapes,
        }
    }

    /// The path's own continuity and number of spans bound the approximation.
    fn correct_approx_parameters(&mut self) -> Result<()> {
        let mut new_cont = self.my_continuity;
        let mut new_segmax = self.my_segmax;
        let mut iter = TIterator::of(self.loc.wire().as_shape());
        while iter.more() {
            let ac = BRepAdaptorCurve::new(&topods::edge(iter.value())?)?;
            let cont = ac.continuity()?;
            let nb_interv = ac.nb_intervals(GeomShape::CN)?;
            if (cont as i32) < (new_cont as i32) {
                new_cont = cont;
            }
            if nb_interv > new_segmax {
                new_segmax = nb_interv;
            }
            iter.next();
        }
        self.my_continuity = new_cont;
        self.my_segmax = new_segmax;
        Ok(())
    }

    fn merge_vertex(&self, v1: &Vertex, v2: &mut Vertex) -> bool {
        let mut tol = tool::tolerance_vertex(v1).max(tool::tolerance_vertex(v2));
        if tol < self.my_tol3d {
            tol = self.my_tol3d;
        }
        if tool::pnt(v1).distance(&tool::pnt(v2)) <= tol {
            *v2 = v1.clone();
            return true;
        }
        false
    }

    fn update_vertex(
        &mut self,
        ipath: usize,
        isec: usize,
        err_app: f64,
        param: f64,
        v: &Vertex,
    ) -> Result<()> {
        let sv = self.sec.vertex(isec, param)?;
        let stol = self.sec.vertex_tol(isec - 1, param)?;
        let vv = self.loc.perform_vertex(ipath, &sv, err_app + stol, 0)?;
        let p1 = tool::pnt(&vv);
        let p2 = tool::pnt(v);
        let tol = tool::tolerance_vertex(&vv) + p1.distance(&p2);
        if tol > tool::tolerance_vertex(v) {
            Builder.update_vertex_tol(v, tol)?;
        }
        Ok(())
    }

    fn rebuild_top_or_bottom_edge(
        &self,
        a_new_edge: &Edge,
        an_edge: &mut Edge,
        reversed_edges: &mut MapOfShape,
    ) -> Result<()> {
        let (a_new_curve, mut fpar, mut lpar) = tool::curve_transformed(a_new_edge)?;
        let id = Location::default();
        let mut to_reverse = false;
        let is_degen = tool::degenerated(a_new_edge);
        if is_degen {
            let (f, l) = tool::range(a_new_edge);
            fpar = f;
            lpar = l;
        } else {
            let (v1, v2) = top_exp::vertices(an_edge, false);
            if !v1.as_shape().is_same(v2.as_shape()) {
                let (nv1, nv2) = top_exp::vertices(a_new_edge, false);
                let v1_id = v1.located(id.clone());
                if !v1_id.as_shape().is_same(nv1.as_shape()) {
                    if v1_id.as_shape().is_same(nv2.as_shape()) {
                        to_reverse = true;
                    } else {
                        let p1 = tool::pnt(&v1_id);
                        let np1 = tool::pnt(&nv1);
                        let tol_sum = tool::tolerance_vertex(&v1_id) + tool::tolerance_vertex(&nv1);
                        if !p1.is_equal(&np1, tol_sum) {
                            to_reverse = true;
                        }
                    }
                }
            } else {
                let (old_c, old_f, old_l) = tool::curve_transformed(an_edge)?;
                if let (Some(oc), Some(nc)) = (old_c, a_new_curve.as_ref()) {
                    let od1 = oc.d1(0.5 * (old_f + old_l))?;
                    let nd1 = nc.d1(0.5 * (fpar + lpar))?;
                    if od1.d1.dot(&nd1.d1) < 0.0 {
                        to_reverse = true;
                    }
                }
            }
        }

        let _ = an_edge.located(id.clone());
        *an_edge = an_edge.located(id.clone());
        force_edge_tol(an_edge, tool::tolerance_edge(a_new_edge));
        let bb = Builder;
        bb.range(an_edge, fpar, lpar, false)?;
        bb.update_edge_curve(an_edge, a_new_curve, &id, confusion())?;

        // Copy CurveOnSurface representations from a_new_edge
        let reps: Vec<(Option<HCurve2d>, Option<HSurface>, Location)> =
            if let Some(tsh) = a_new_edge.as_shape().tshape() {
                if let Some(te) = tsh.edge_data() {
                    te.curves
                        .iter()
                        .filter_map(|cr| match cr {
                            occt_topo::brep::CurveRepresentation::CurveOnSurface {
                                g,
                                pcurve,
                                surface,
                                ..
                            } => Some((
                                Some(pcurve.clone()),
                                surface.clone(),
                                a_new_edge.as_shape().location().multiplied(&g.location),
                            )),
                            occt_topo::brep::CurveRepresentation::CurveOnClosedSurface {
                                g,
                                pcurve,
                                surface,
                                ..
                            } => Some((
                                Some(pcurve.clone()),
                                surface.clone(),
                                a_new_edge.as_shape().location().multiplied(&g.location),
                            )),
                            _ => None,
                        })
                        .collect()
                } else {
                    Vec::new()
                }
            } else {
                Vec::new()
            };
        for (pc, sf, loc) in reps {
            bb.update_edge_pcurve(an_edge, pc, sf.as_ref(), &loc, confusion())?;
        }

        an_edge.as_shape().set_free(true);
        let (mut v1, mut v2) = top_exp::vertices(an_edge, false);
        let e_fwd = an_edge.oriented(Orientation::Forward);
        let _ = bb.remove(e_fwd.as_shape(), v1.as_shape());
        let _ = bb.remove(e_fwd.as_shape(), v2.as_shape());
        v1 = v1.located(id.clone());
        v2 = v2.located(id);
        if to_reverse {
            v2 = v2.oriented(Orientation::Forward);
            v1 = v1.oriented(Orientation::Reversed);
        }
        bb.add(e_fwd.as_shape(), v1.as_shape())?;
        bb.add(e_fwd.as_shape(), v2.as_shape())?;
        if to_reverse {
            *an_edge = an_edge.reversed();
            reversed_edges.add(an_edge.as_shape());
        }
        bb.degenerated(an_edge, is_degen)?;
        Ok(())
    }

    pub fn build(
        &mut self,
        reversed_edges: &mut MapOfShape,
        tapes: &mut TapeMap,
        rails: &mut TapeMap,
        transition: TransitionStyle,
        continuity: GeomShape,
        approx: ApproxStyle,
        degmax: i32,
        segmax: i32,
    ) -> Result<()> {
        self.my_continuity = continuity;
        self.my_approx_style = approx;
        self.my_degmax = degmax;
        self.my_segmax = segmax;
        self.correct_approx_parameters()?;

        if self.sec.is_vertex() {
            self.is_done = self.build_wire()?;
            return Ok(());
        }

        let nb_trous = self.loc.nb_holes(self.my_tol3d)?;
        let nb_path = self.loc.nb_law();
        let nb_law = self.sec.nb_law();
        if nb_path == 0 || nb_law == 0 {
            self.is_done = false;
            return Ok(());
        }

        let mut nb_part = 1usize;
        let trous: Vec<usize> = self.loc.holes().to_vec();
        if nb_trous > 0 {
            nb_part += nb_trous;
            if trous.last() == Some(&(nb_path + 1)) {
                nb_part -= 1;
            }
        }

        self.my_u_edges = ShapeGrid::new(nb_law + 1, nb_path);
        self.my_v_edges = ShapeGrid::new(nb_law, nb_path + 1);
        self.my_faces = ShapeGrid::new(nb_law, nb_path);
        let bb = Builder;
        self.my_tapes = (0..nb_law).map(|_| bb.make_shell()).collect();

        let mut bounds = ShapeGrid::new(nb_law, 2);
        if nb_part == 1 {
            let extend = if nb_trous == 1 { self.eval_extrapol(1, transition)? } else { 0.0 };
            self.is_done = self.build_shell(1, nb_path + 1, reversed_edges, tapes, rails, [extend, extend])?;
        } else {
            let mut i_first = 1usize;
            self.is_done = true;
            for ii in 1..=nb_part {
                if !self.is_done {
                    break;
                }
                let i_last = if ii > nb_trous {
                    nb_path + 1
                } else {
                    trous[ii - 1]
                };
                let extend = [self.eval_extrapol(i_first, transition)?, self.eval_extrapol(i_last, transition)?];
                self.is_done = self.build_shell(i_first, i_last, reversed_edges, tapes, rails, extend)?;
                if self.is_done && i_first > 1 {
                    corner::translate(&self.my_v_edges, i_first, &mut bounds, 2);
                    self.is_done = self.perform_corner(i_first, transition, &bounds)?;
                }
                i_first = i_last;
                corner::translate(&self.my_v_edges, i_first, &mut bounds, 1);
            }
        }
        if !self.is_done {
            return Ok(());
        }
        // The ends of a closed path meet in a corner too.
        if self.loc.is_closed() && trous.last() == Some(&(nb_path + 1)) {
            corner::translate(&self.my_v_edges, nb_path + 1, &mut bounds, 1);
            corner::translate(&self.my_v_edges, 1, &mut bounds, 2);
            if !self.perform_corner(1, transition, &bounds)? {
                self.is_done = false;
                return Ok(());
            }
            let first = self.my_v_edges.clone();
            corner::translate(&first, 1, &mut self.my_v_edges, nb_path + 1);
        }

        // Build shell
        let shell = bb.make_shell();
        let mut nb_faces = 0usize;
        for ipath in 1..=nb_path {
            for isec in 1..=nb_law {
                let f = self.my_faces.get(isec, ipath);
                if !f.is_null() && f.shape_type() == ShapeEnum::Face {
                    bb.add(shell.as_shape(), f)?;
                    nb_faces += 1;
                }
            }
        }
        if if nb_trous > 0 {
            nb_faces < nb_law
        } else {
            nb_faces == 0
        } {
            self.is_done = false;
            return Ok(());
        }

        for f in &self.my_aux_shape {
            bb.add(shell.as_shape(), f)?;
        }

        // Substitute modified V-edges
        let mut shell_shape = shell.into_shape();
        if !self.my_v_edges_modified.is_empty() {
            let mut a_sub = Substitution::new();
            for (old_e, new_e) in self.my_v_edges_modified.iter() {
                substitute_edge(&mut a_sub, &topods::edge(old_e)?, &topods::edge(new_e)?);
            }
            a_sub.build(&shell_shape)?;
            if a_sub.is_copied(&shell_shape) {
                if let Ok(list) = a_sub.copy(&shell_shape) {
                    if let Some(first) = list.first() {
                        shell_shape = first.clone();
                    }
                }
            }
            for grid in [&mut self.my_faces, &mut self.my_v_edges, &mut self.my_u_edges] {
                for r in 1..=grid.nb_rows() {
                    for c in 1..=grid.nb_cols() {
                        let s = grid.get(r, c).clone();
                        if !s.is_null() && a_sub.is_copied(&s) {
                            if let Ok(list) = a_sub.copy(&s) {
                                if let Some(first) = list.first() {
                                    grid.set(r, c, first.clone());
                                }
                            }
                        }
                    }
                }
            }
        }

        // Ensure SameParameter on U-edges
        let u_rows = self.my_u_edges.nb_rows();
        let u_cols = self.my_u_edges.nb_cols();
        for ii in 1..=u_rows {
            if self.sec.is_u_closed() && ii == u_rows {
                continue;
            }
            for jj in 1..=u_cols {
                let s = self.my_u_edges.get(ii, jj);
                let an_edge = match topods::edge(s) {
                    Ok(e) => e,
                    Err(_) => continue,
                };
                if an_edge.as_shape().is_null() || tool::degenerated(&an_edge) {
                    continue;
                }
                let mut i1 = ii - 1;
                let mut i2 = ii;
                if i1 == 0 && self.sec.is_u_closed() {
                    i1 = self.my_faces.nb_rows();
                }
                if i2 > self.my_faces.nb_rows() {
                    i2 = 0;
                }
                let f1 = if i1 != 0 {
                    topods::face(self.my_faces.get(i1, jj)).ok()
                } else {
                    None
                };
                let f2 = if i2 != 0 {
                    topods::face(self.my_faces.get(i2, jj)).ok()
                } else {
                    None
                };
                if let (Some(f1), Some(f2)) = (f1, f2) {
                    correct_same_parameter(&an_edge, &f1, &f2)?;
                }
            }
        }

        // Populate tapes
        for ii in 1..=nb_law {
            for jj in 1..=nb_path {
                let af = self.my_faces.get(ii, jj);
                if !af.is_null() && af.shape_type() == ShapeEnum::Face {
                    bb.add(self.my_tapes[ii - 1].as_shape(), af)?;
                }
            }
        }

        // Closed check
        if self.loc.is_closed() && self.sec.is_u_closed() {
            let mut ef_map = IndexedDataMapOfShapeListOfShape::new();
            top_exp::map_shapes_and_ancestors(
                &shell_shape,
                ShapeEnum::Edge,
                ShapeEnum::Face,
                &mut ef_map,
            );
            let mut closed = true;
            for i in 1..=ef_map.extent() {
                if !closed {
                    break;
                }
                if let Ok(e) = topods::edge(ef_map.find_key(i)) {
                    if tool::degenerated(&e) {
                        continue;
                    }
                    closed = ef_map.find_from_index(i).len() > 1;
                }
            }
            shell_shape.set_closed(closed);
        }

        self.my_shape = shell_shape;
        Ok(())
    }

    fn build_wire(&mut self) -> Result<bool> {
        let nb_path = self.loc.nb_law();
        let vclose = self.loc.is_closed() && self.loc.is_g1(0, self.my_tol3d, 1.0e-4)? >= 0;
        self.error = 0.0;
        let bb = Builder;
        let wire = bb.make_wire();
        self.my_faces = ShapeGrid::new(1, nb_path);
        self.my_u_edges = ShapeGrid::new(2, nb_path);
        self.my_v_edges = ShapeGrid::new(1, nb_path + 1);

        for ipath in 1..=nb_path {
            let (surf, exch_uv, u_rev, err) = {
                let loc_law = self.loc.law_mut(ipath)?;
                let mut sw = GeomFillSweep::new(loc_law.as_mut(), self.kpart);
                sw.set_tolerance(
                    self.my_tol3d,
                    self.my_bound_tol,
                    self.my_tol2d,
                    self.my_tol_angular,
                );
                sw.set_force_approx_c1(self.my_force_approx_c1);
                let sec_law = self.sec.law_mut(1)?;
                sw.build(
                    sec_law,
                    self.my_approx_style,
                    self.my_continuity,
                    self.my_degmax,
                    self.my_segmax,
                )?;
                if !sw.is_done() {
                    return Ok(false);
                }
                let surf = sw.surface().cloned().ok_or(Error::Failure("Sweep: null surface"))?;
                (surf, sw.exchange_uv(), sw.u_reversed(), sw.error_on_surface())
            };
            let s: HSurface = Arc::new(surf);
            let (u1, u2, v1, v2) = s.bounds();
            let (iso_curve, first, last) = if exch_uv {
                let val = if u_rev { v2 } else { v1 };
                (s.v_iso(val)?, u1, u2)
            } else {
                let val = if u_rev { u2 } else { u1 };
                (s.u_iso(val)?, v1, v2)
            };
            let iso: HCurve = Arc::new(iso_curve);

            if ipath < nb_path {
                let v = build_vertex(&iso, false, first, last)?;
                self.my_v_edges.set(1, ipath + 1, v.into_shape());
            } else if vclose {
                let v = topods::vertex(self.my_v_edges.get(1, 1))?;
                if v.is_null() {
                    // (One closed edge: its vertex is made after this.)
                    return Err(Error::NullObject("BRep_Tool:: TopoDS_Vertex hasn't gp_Pnt"));
                }
                self.my_v_edges.set(1, ipath + 1, v.as_shape().clone());
                let p1 = iso.value(last)?;
                let t = p1.distance(&tool::pnt(&v));
                bb.update_vertex_tol(&v, t)?;
            } else if !self.last_shape.as_shape().is_null() {
                self.my_v_edges
                    .set(1, nb_path, self.first_shape.as_shape().clone());
            } else {
                let v = build_vertex(&iso, false, first, last)?;
                self.my_v_edges.set(1, nb_path + 1, v.into_shape());
            }

            if ipath > 1 {
                let p1 = iso.value(first)?;
                if let Ok(v) = topods::vertex(self.my_v_edges.get(1, ipath)) {
                    let t = p1.distance(&tool::pnt(&v));
                    bb.update_vertex_tol(&v, t)?;
                }
            }
            if ipath == 1 {
                if !self.first_shape.as_shape().is_null() {
                    self.my_v_edges
                        .set(1, 1, self.first_shape.as_shape().clone());
                } else {
                    let v = build_vertex(&iso, true, first, last)?;
                    self.my_v_edges.set(1, 1, v.into_shape());
                }
            }

            let vf = topods::vertex(self.my_v_edges.get(1, ipath))?;
            let vl = topods::vertex(self.my_v_edges.get(1, ipath + 1))?;
            let mk_e = MakeEdge::curve_vertices_params(
                &iso,
                &vf,
                &vl,
                iso.first_parameter(),
                iso.last_parameter(),
            )?;
            if !mk_e.is_done() {
                return Ok(false);
            }
            let e = mk_e.edge()?.clone();
            bb.update_edge_tol(&e, err)?;
            bb.add(wire.as_shape(), e.as_shape())?;
            self.my_faces.set(1, ipath, e.into_shape());
        }
        self.my_shape = wire.into_shape();
        Ok(true)
    }

    fn build_shell(
        &mut self,
        i_first: usize,
        i_last: usize,
        reversed_edges: &mut MapOfShape,
        tapes: &mut TapeMap,
        rails: &mut TapeMap,
        [extend_first, extend_last]: [f64; 2],
    ) -> Result<bool> {
        let bb = Builder;
        let nb_path = i_last - i_first;
        let nb_law = self.sec.nb_law();
        let const_section = self.sec.is_constant();
        let uclose = self.sec.is_u_closed();
        let global_vclose =
            self.loc.is_closed() && self.loc.is_g1(0, self.my_tol3d, 1.0e-4)? >= 0;
        let vclose = global_vclose && self.sec.is_v_closed() && nb_path == self.loc.nb_law();
        self.error = 0.0;

        let idx = |r: usize, c: usize, cols: usize| (r - 1) * cols + (c - 1);
        let mut exch_uv = vec![false; nb_law * nb_path];
        let mut u_reverse = vec![false; nb_law * nb_path];
        let mut degenerated = vec![false; nb_law * nb_path];
        let mut tab_err = vec![0.0_f64; nb_law * nb_path];
        let mut tab_s: Vec<Option<HSurface>> = vec![None; nb_law * nb_path];

        let mut u_edge = ShapeGrid::new(nb_law + 1, nb_path);
        let mut v_edge = ShapeGrid::new(nb_law, nb_path + 1);
        let mut vertex = ShapeGrid::new(nb_law + 1, nb_path + 1);

        let mut sec_vertex = vec![Vertex::default(); nb_law + 1];
        let mut v_error = vec![0.0_f64; nb_law + 1];
        let mut vi = vec![0.0_f64; nb_path + 1];

        let (_, length) = self.loc.curvilinear_bounds(self.loc.nb_law())?;
        let (sec_deb, sec_end) = self.sec.law(1)?.get_domain();
        let sec_dom = sec_end - sec_deb;
        if i_first > 1 {
            let (_, ll) = self.loc.curvilinear_bounds(i_first - 1)?;
            vi[0] = sec_deb + (ll / length) * sec_dom;
        } else {
            vi[0] = sec_deb;
        }

        if const_section {
            for isec in 1..=nb_law + 1 {
                v_error[isec - 1] = self.sec.vertex_tol(isec - 1, 0.0)?;
                sec_vertex[isec - 1] = self.sec.vertex(isec, 0.0)?;
            }
        }

        // (1.2) Calculate surfaces
        for ipath in 1..=nb_path {
            let i_path = i_first + ipath - 1;
            let (lf, ll_dom) = self.loc.law(i_path)?.get_domain();
            let (_, ll_curv) = self.loc.curvilinear_bounds(i_path)?;
            vi[ipath] = sec_deb + (ll_curv / length) * sec_dom;

            let loc_law = self.loc.law_mut(i_path)?;
            let mut sw = GeomFillSweep::new(loc_law.as_mut(), self.kpart);
            sw.set_tolerance(
                self.my_tol3d,
                self.my_bound_tol,
                self.my_tol2d,
                self.my_tol_angular,
            );
            sw.set_force_approx_c1(self.my_force_approx_c1);
            if !const_section {
                sw.set_domain(lf, ll_dom, vi[ipath - 1], vi[ipath]);
            }

            for isec in 1..=nb_law {
                let sec_law = self.sec.law_mut(isec)?;
                sw.build(
                    sec_law,
                    self.my_approx_style,
                    self.my_continuity,
                    self.my_degmax,
                    self.my_segmax,
                )?;
                if !sw.is_done() {
                    return Ok(false);
                }
                let mut surf = sw
                    .surface()
                    .cloned()
                    .ok_or(Error::Failure("BRepFill_Sweep: null surface"))?;
                for (len, after) in [(extend_first, false), (extend_last, true)] {
                    if len > 0.0 && ipath == if after { nb_path } else { 1 } {
                        surf = extend_surf_by_length(&surf, len, 1, sw.exchange_uv(), after)?;
                    }
                }
                let k = idx(isec, ipath, nb_path);
                tab_s[k] = Some(Arc::new(surf));
                tab_err[k] = sw.error_on_surface();
                exch_uv[k] = sw.exchange_uv();
                u_reverse[k] = sw.u_reversed();
                if sw.error_on_surface() > self.error {
                    self.error = sw.error_on_surface();
                }
            }
        }

        // (2) Construction of edges
        reverse_modified_edges(&mut self.first_shape, reversed_edges);
        reverse_modified_edges(&mut self.last_shape, reversed_edges);

        let mut is_built = vec![false; nb_law];
        let mut start_edges = vec![Edge::default(); nb_law];

        if !self.first_shape.as_shape().is_null() && i_first == 1 {
            let first_copy = self.first_shape.clone();
            self.sec.init_wire_iter(&first_copy)?;
            for isec in 1..=nb_law {
                let e = self.sec.current_edge()?;
                let (vf, vl) = top_exp::vertices(&e, false);
                v_edge.set(isec, 1, e.as_shape().clone());
                let v_next = if e.as_shape().orientation() == Orientation::Reversed {
                    vf.clone()
                } else {
                    vl.clone()
                };
                vertex.set(isec + 1, 1, v_next.as_shape().clone());
                let err1 = tab_err[idx(isec, 1, nb_path)];
                self.update_vertex(i_first - 1, isec + 1, err1, vi[0], &v_next)?;

                start_edges[isec - 1] = e.clone();
                if let Some(tape) = tapes.seek(e.as_shape()) {
                    is_built[isec - 1] = true;
                    for j in 1..=nb_path + 1 {
                        v_edge.set(isec, j, tape.get(1, j).reversed());
                    }
                    let (i_f, i_l) = (isec + 1, isec);
                    for j in 1..=nb_path {
                        u_edge.set(i_f, j, tape.get(2, j).clone());
                        u_edge.set(i_l, j, tape.get(3, j).clone());
                    }
                    for j in 1..=nb_path + 1 {
                        vertex.set(i_f, j, tape.get(4, j).clone());
                        vertex.set(i_l, j, tape.get(5, j).clone());
                    }
                    for j in 1..=nb_path {
                        self.my_faces.set(isec, j, tape.get(6, j).clone());
                    }
                    if uclose && isec == 1 {
                        for j in 1..=nb_path {
                            u_edge.set(nb_law + 1, j, u_edge.get(1, j).clone());
                        }
                        for j in 1..=nb_path + 1 {
                            vertex.set(nb_law + 1, j, vertex.get(1, j).clone());
                        }
                    }
                    if uclose && isec == nb_law {
                        for j in 1..=nb_path {
                            u_edge.set(1, j, u_edge.get(nb_law + 1, j).clone());
                        }
                        for j in 1..=nb_path + 1 {
                            vertex.set(1, j, vertex.get(nb_law + 1, j).clone());
                        }
                    }
                } else {
                    tapes.add(e.as_shape(), ShapeGrid::new(6, nb_path + 1));
                    if let Some(rail) = rails.seek(vf.as_shape()) {
                        let ind = if e.as_shape().orientation() == Orientation::Reversed {
                            isec + 1
                        } else {
                            isec
                        };
                        for j in 1..=nb_path {
                            u_edge.set(ind, j, rail.get(1, j).clone());
                        }
                        for j in 1..=nb_path + 1 {
                            vertex.set(ind, j, rail.get(2, j).clone());
                        }
                    }
                    if let Some(rail) = rails.seek(vl.as_shape()) {
                        let ind = if e.as_shape().orientation() == Orientation::Forward {
                            isec + 1
                        } else {
                            isec
                        };
                        for j in 1..=nb_path {
                            u_edge.set(ind, j, rail.get(1, j).clone());
                        }
                        for j in 1..=nb_path + 1 {
                            vertex.set(ind, j, rail.get(2, j).clone());
                        }
                    }
                }
            }

            if let Ok(ve11) = topods::edge(v_edge.get(1, 1)) {
                let (vf, vl) = top_exp::vertices(&ve11, false);
                let v11 = if ve11.as_shape().orientation() == Orientation::Reversed {
                    vl
                } else {
                    vf
                };
                vertex.set(1, 1, v11.as_shape().clone());
                let err11 = tab_err[idx(1, 1, nb_path)];
                self.update_vertex(i_first - 1, 1, err11, vi[0], &v11)?;
            }
        }

        // First section vertices
        for isec in 1..=nb_law + 1 {
            let (s_ref, urev, ex) = if isec > nb_law {
                let k = idx(nb_law, 1, nb_path);
                (tab_s[k].as_ref().unwrap(), u_reverse[k], exch_uv[k])
            } else {
                let k = idx(isec, 1, nb_path);
                (tab_s[k].as_ref().unwrap(), u_reverse[k], exch_uv[k])
            };
            let (mut uf, mut ul, mut vf_p, mut vl_p) = s_ref.bounds();
            if urev {
                if ex {
                    std::mem::swap(&mut vf_p, &mut vl_p);
                } else {
                    std::mem::swap(&mut uf, &mut ul);
                }
            }
            let (u, v) = if isec != nb_law + 1 {
                (uf, vf_p)
            } else if ex {
                (uf, vl_p)
            } else {
                (ul, vf_p)
            };
            let p = s_ref.value(u, v)?;
            let vtol = self.sec.vertex_tol(isec - 1, vi[0])?;
            if vertex.get(isec, 1).is_null() {
                vertex.set(isec, 1, bb.make_vertex(&p, vtol).into_shape());
            } else {
                let vx = topods::vertex(vertex.get(isec, 1))?.located(Location::default());
                bb.update_vertex(&vx, &p, vtol)?;
                vertex.set(isec, 1, vx.into_shape());
            }
        }

        // Last section preexisting edges/vertices
        if !self.last_shape.as_shape().is_null() && i_last == self.loc.nb_law() + 1 {
            let last_copy = self.last_shape.clone();
            self.sec.init_wire_iter(&last_copy)?;
            for isec in 1..=nb_law {
                let e = self.sec.current_edge()?;
                if v_edge.get(isec, nb_path + 1).is_null() {
                    v_edge.set(isec, nb_path + 1, e.as_shape().clone());
                }
                if vertex.get(isec + 1, nb_path + 1).is_null() {
                    if let Ok(ve) = topods::edge(v_edge.get(isec, nb_path + 1)) {
                        let (vf, vl) = top_exp::vertices(&ve, false);
                        let vv = if ve.as_shape().orientation() == Orientation::Reversed {
                            vf
                        } else {
                            vl
                        };
                        vertex.set(isec + 1, nb_path + 1, vv.into_shape());
                    }
                }
                if let Ok(vv) = topods::vertex(vertex.get(isec + 1, nb_path + 1)) {
                    let err = tab_err[idx(isec, nb_path, nb_path)];
                    self.update_vertex(i_last - 1, isec + 1, err, vi[nb_path], &vv)?;
                }
            }
            if vertex.get(1, nb_path + 1).is_null() {
                if let Ok(ve) = topods::edge(v_edge.get(1, nb_path + 1)) {
                    let (vf, vl) = top_exp::vertices(&ve, false);
                    let vv = if ve.as_shape().orientation() == Orientation::Reversed {
                        vl
                    } else {
                        vf
                    };
                    vertex.set(1, nb_path + 1, vv.into_shape());
                }
            }
            if let Ok(vv) = topods::vertex(vertex.get(1, nb_path + 1)) {
                let err = tab_err[idx(1, nb_path, nb_path)];
                self.update_vertex(i_last - 1, 1, err, vi[nb_path], &vv)?;
            }
        }

        // Last section vertices
        for isec in 1..=nb_law + 1 {
            let (s_ref, urev, ex) = if isec > nb_law {
                let k = idx(nb_law, nb_path, nb_path);
                (tab_s[k].as_ref().unwrap(), u_reverse[k], exch_uv[k])
            } else {
                let k = idx(isec, nb_path, nb_path);
                (tab_s[k].as_ref().unwrap(), u_reverse[k], exch_uv[k])
            };
            let (mut uf, mut ul, mut vf_p, mut vl_p) = s_ref.bounds();
            if urev {
                if ex {
                    std::mem::swap(&mut vf_p, &mut vl_p);
                } else {
                    std::mem::swap(&mut uf, &mut ul);
                }
            }
            let (u, v) = if isec == nb_law + 1 {
                (ul, vl_p)
            } else if ex {
                (ul, vf_p)
            } else {
                (uf, vl_p)
            };
            let p = s_ref.value(u, v)?;
            let vtol = self.sec.vertex_tol(isec - 1, vi[nb_path])?;
            if vertex.get(isec, nb_path + 1).is_null() {
                vertex.set(isec, nb_path + 1, bb.make_vertex(&p, vtol).into_shape());
            } else {
                let vx = topods::vertex(vertex.get(isec, nb_path + 1))?.located(Location::default());
                bb.update_vertex(&vx, &p, vtol)?;
                vertex.set(isec, nb_path + 1, vx.into_shape());
            }
        }

        // ---------- Creation of vertices and edges ----------
        for ipath in 1..=nb_path {
            let i_path = i_first + ipath - 1;
            for isec in 1..=nb_law {
                if is_built[isec - 1] {
                    continue;
                }
                let k = idx(isec, ipath, nb_path);
                let s = tab_s[k].as_ref().unwrap().clone();
                let ex = exch_uv[k];
                let (mut uf, mut ul, mut vf_p, mut vl_p) = s.bounds();
                if u_reverse[k] {
                    if ex {
                        std::mem::swap(&mut vf_p, &mut vl_p);
                    } else {
                        std::mem::swap(&mut uf, &mut ul);
                    }
                }

                // (2.1) New vertices
                if isec == 1 {
                    if ipath == 1 && vertex.get(1, 1).is_null() {
                        let vv = if const_section {
                            self.loc.perform_vertex(i_path - 1, &sec_vertex[0], v_error[0], 0)?
                        } else {
                            let sv = self.sec.vertex(1, vi[0])?;
                            let st = self.sec.vertex_tol(0, vi[0])?;
                            self.loc.perform_vertex(i_path - 1, &sv, st, 0)?
                        };
                        vertex.set(1, 1, vv.into_shape());
                    }
                    if vclose && ipath == nb_path {
                        vertex.set(1, ipath + 1, vertex.get(1, 1).clone());
                    } else if vertex.get(1, ipath + 1).is_null() {
                        let vv = if const_section {
                            self.loc.perform_vertex(
                                i_path,
                                &sec_vertex[0],
                                tab_err[k] + v_error[0],
                                0,
                            )?
                        } else {
                            let sv = self.sec.vertex(1, vi[ipath])?;
                            let st = self.sec.vertex_tol(0, vi[ipath])?;
                            self.loc.perform_vertex(i_path, &sv, tab_err[k] + st, 0)?
                        };
                        let v1 = topods::vertex(vertex.get(1, ipath))?;
                        let mut v2 = vv;
                        if self.merge_vertex(&v1, &mut v2) {
                            u_edge.set(1, ipath, null_edge(&v1)?.into_shape());
                        }
                        vertex.set(1, ipath + 1, v2.into_shape());
                    }
                }

                if ipath == 1 {
                    if uclose && isec == nb_law {
                        vertex.set(isec + 1, 1, vertex.get(1, 1).clone());
                    } else if vertex.get(isec + 1, 1).is_null() {
                        let vv = if const_section {
                            self.loc.perform_vertex(
                                i_path - 1,
                                &sec_vertex[isec],
                                tab_err[k] + v_error[isec],
                                0,
                            )?
                        } else {
                            let sv = self.sec.vertex(isec + 1, vi[0])?;
                            let st = self.sec.vertex_tol(isec, vi[0])?;
                            self.loc.perform_vertex(i_path - 1, &sv, tab_err[k] + st, 0)?
                        };
                        let v1 = topods::vertex(vertex.get(isec, 1))?;
                        let mut v2 = vv;
                        if self.merge_vertex(&v1, &mut v2) {
                            v_edge.set(isec, 1, null_edge(&v1)?.into_shape());
                        }
                        vertex.set(isec + 1, 1, v2.into_shape());
                    }
                }

                if uclose && isec == nb_law {
                    vertex.set(isec + 1, ipath + 1, vertex.get(1, ipath + 1).clone());
                } else if vclose && ipath == nb_path {
                    vertex.set(isec + 1, ipath + 1, vertex.get(isec + 1, 1).clone());
                } else if vertex.get(isec + 1, ipath + 1).is_null() {
                    let vv = if const_section {
                        self.loc.perform_vertex(
                            i_path,
                            &sec_vertex[isec],
                            tab_err[k] + v_error[isec],
                            0,
                        )?
                    } else {
                        let sv = self.sec.vertex(isec + 1, vi[ipath])?;
                        let st = self.sec.vertex_tol(isec, vi[ipath])?;
                        self.loc.perform_vertex(i_path, &sv, tab_err[k] + st, 0)?
                    };
                    vertex.set(isec + 1, ipath + 1, vv.into_shape());
                }

                // Singular cases
                let mut v_cur = topods::vertex(vertex.get(isec + 1, ipath + 1))?;
                let v_prev_u = topods::vertex(vertex.get(isec, ipath + 1))?;
                let v_prev_v = topods::vertex(vertex.get(isec + 1, ipath))?;
                let singv = self.merge_vertex(&v_prev_u, &mut v_cur);
                let singu = self.merge_vertex(&v_prev_v, &mut v_cur);
                vertex.set(isec + 1, ipath + 1, v_cur.into_shape());

                if singu || singv {
                    degenerated[k] = is_degen(&s, self.my_tol3d.max(tab_err[k]))?;
                }
                if degenerated[k] {
                    if u_edge.get(isec + 1, ipath).is_null() {
                        if singu {
                            let vv = topods::vertex(vertex.get(isec + 1, ipath))?;
                            u_edge.set(isec + 1, ipath, null_edge(&vv)?.into_shape());
                        } else {
                            u_edge.set(isec + 1, ipath, u_edge.get(isec, ipath).clone());
                        }
                    }
                    if v_edge.get(isec, ipath + 1).is_null() {
                        if singv {
                            let vv = topods::vertex(vertex.get(isec, ipath + 1))?;
                            v_edge.set(isec, ipath + 1, null_edge(&vv)?.into_shape());
                        } else {
                            v_edge.set(isec, ipath + 1, v_edge.get(isec, ipath).clone());
                        }
                    }
                } else {
                    if ex {
                        std::mem::swap(&mut uf, &mut vf_p);
                        std::mem::swap(&mut ul, &mut vl_p);
                    }

                    // (2.2) Iso-u
                    if isec == 1 && u_edge.get(1, ipath).is_null() {
                        let v1 = topods::vertex(vertex.get(1, ipath))?;
                        let v2 = topods::vertex(vertex.get(1, ipath + 1))?;
                        let v2_use = if !v1.as_shape().is_same(v2.as_shape())
                            && tool::pnt(&v1).distance(&tool::pnt(&v2)) <= self.my_tol3d
                        {
                            vertex.set(1, ipath + 1, v1.as_shape().clone());
                            v1.clone()
                        } else {
                            v2
                        };
                        let e_new = build_edge_iso(&s, !ex, uf, &v1, &v2_use, self.my_tol3d)?;
                        u_edge.set(1, ipath, e_new.into_shape());
                    } else {
                        if u_edge.get(isec, ipath).is_null() {
                            return Ok(false);
                        }
                        let mut ue = topods::edge(u_edge.get(isec, ipath))?;
                        update_edge_iso(&mut ue, &s, !ex, uf)?;
                        u_edge.set(isec, ipath, ue.into_shape());
                    }

                    if uclose && isec == nb_law {
                        if u_edge.get(1, ipath).is_null() {
                            let v1 = topods::vertex(vertex.get(isec + 1, ipath))?;
                            let v2 = topods::vertex(vertex.get(isec + 1, ipath + 1))?;
                            let e_new = build_edge_iso(&s, !ex, ul, &v1, &v2, self.my_tol3d)?;
                            u_edge.set(isec + 1, ipath, e_new.into_shape());
                        } else {
                            let mut ue = topods::edge(u_edge.get(1, ipath))?;
                            update_edge_iso(&mut ue, &s, !ex, ul)?;
                            u_edge.set(1, ipath, ue.as_shape().clone());
                            u_edge.set(isec + 1, ipath, ue.into_shape());
                        }
                    } else if u_edge.get(isec + 1, ipath).is_null() {
                        let v1 = topods::vertex(vertex.get(isec + 1, ipath))?;
                        let v2 = topods::vertex(vertex.get(isec + 1, ipath + 1))?;
                        let e_new = build_edge_iso(&s, !ex, ul, &v1, &v2, self.my_tol3d)?;
                        u_edge.set(isec + 1, ipath, e_new.into_shape());
                    } else {
                        let mut ue = topods::edge(u_edge.get(isec + 1, ipath))?;
                        update_edge_iso(&mut ue, &s, !ex, ul)?;
                        u_edge.set(isec + 1, ipath, ue.into_shape());
                    }

                    // (2.3) Iso-v
                    if ipath == 1 {
                        let v1 = topods::vertex(vertex.get(isec, 1))?;
                        let v2 = topods::vertex(vertex.get(isec + 1, 1))?;
                        let new_first_edge =
                            build_edge_iso(&s, ex, vf_p, &v1, &v2, self.my_tol3d)?;
                        if v_edge.get(isec, ipath).is_null() {
                            v_edge.set(isec, ipath, new_first_edge.into_shape());
                        } else {
                            let mut ve = topods::edge(v_edge.get(isec, ipath))?;
                            self.rebuild_top_or_bottom_edge(
                                &new_first_edge,
                                &mut ve,
                                reversed_edges,
                            )?;
                            if reversed_edges.contains(ve.as_shape()) {
                                reverse_edge_in_wire(&mut self.first_shape, ve.as_shape());
                                start_edges[isec - 1] = start_edges[isec - 1].reversed();
                            }
                            v_edge.set(isec, ipath, ve.into_shape());
                        }
                    } else {
                        let mut ve = topods::edge(v_edge.get(isec, ipath))?;
                        update_edge_iso(&mut ve, &s, ex, vf_p)?;
                        v_edge.set(isec, ipath, ve.into_shape());
                    }

                    if vclose && ipath == nb_path {
                        if v_edge.get(isec, 1).is_null() {
                            let v1 = topods::vertex(vertex.get(isec, ipath + 1))?;
                            let v2 = topods::vertex(vertex.get(isec + 1, ipath + 1))?;
                            let e_new = build_edge_iso(&s, ex, vl_p, &v1, &v2, self.my_tol3d)?;
                            v_edge.set(isec, ipath + 1, e_new.into_shape());
                        } else {
                            let mut ve = topods::edge(v_edge.get(isec, 1))?;
                            update_edge_iso(&mut ve, &s, ex, vl_p)?;
                            v_edge.set(isec, 1, ve.as_shape().clone());
                            v_edge.set(isec, ipath + 1, ve.into_shape());
                        }
                    } else if v_edge.get(isec, ipath + 1).is_null() {
                        let v1 = topods::vertex(vertex.get(isec, ipath + 1))?;
                        let v2 = topods::vertex(vertex.get(isec + 1, ipath + 1))?;
                        let e_new = build_edge_iso(&s, ex, vl_p, &v1, &v2, self.my_tol3d)?;
                        v_edge.set(isec, ipath + 1, e_new.into_shape());
                    } else if ipath != nb_path
                        || vclose
                        || (global_vclose && i_last == self.loc.nb_law() + 1)
                    {
                        let mut ve = topods::edge(v_edge.get(isec, ipath + 1))?;
                        update_edge_iso(&mut ve, &s, ex, vl_p)?;
                        v_edge.set(isec, ipath + 1, ve.into_shape());
                    } else {
                        let v1 = topods::vertex(vertex.get(isec, ipath + 1))?;
                        let v2 = topods::vertex(vertex.get(isec + 1, ipath + 1))?;
                        let new_last_edge =
                            build_edge_iso(&s, ex, vl_p, &v1, &v2, self.my_tol3d)?;
                        let mut ve = topods::edge(v_edge.get(isec, ipath + 1))?;
                        self.rebuild_top_or_bottom_edge(
                            &new_last_edge,
                            &mut ve,
                            reversed_edges,
                        )?;
                        if reversed_edges.contains(ve.as_shape()) {
                            reverse_edge_in_wire(&mut self.last_shape, ve.as_shape());
                        }
                        v_edge.set(isec, ipath + 1, ve.into_shape());
                    }
                }
            }
        }

        let has_degen = degenerated.iter().any(|&d| d);

        // (3) Construction of Faces
        for ipath in 1..=nb_path {
            let i_path = i_first + ipath - 1;
            for isec in 1..=nb_law {
                let k = idx(isec, ipath, nb_path);
                if degenerated[k] {
                    if u_edge.get(isec, ipath).is_same(u_edge.get(isec + 1, ipath)) {
                        self.my_faces
                            .set(isec, i_path, u_edge.get(isec, ipath).clone());
                    } else {
                        self.my_faces
                            .set(isec, i_path, v_edge.get(isec, ipath).clone());
                    }
                } else if self.my_faces.get(isec, i_path).is_null() {
                    let s = tab_s[k].as_ref().unwrap();
                    let ue1 = topods::edge(u_edge.get(isec, ipath))?;
                    let ve1 = topods::edge(v_edge.get(isec, ipath))?;
                    let ue2 = topods::edge(u_edge.get(isec + 1, ipath))?;
                    let ve2 = topods::edge(v_edge.get(isec, ipath + 1))?;
                    let f = build_face(s, [&ue1, &ve1, &ue2, &ve2], &mut self.my_v_edges_modified, exch_uv[k], u_reverse[k])?;
                    self.my_faces.set(isec, i_path, f.into_shape());
                }
            }
        }

        // (3.1) Reverse faces built earlier
        for ipath in 1..=nb_path {
            for isec in 1..=nb_law {
                if is_built[isec - 1] {
                    let f = self.my_faces.get(isec, ipath).reversed();
                    self.my_faces.set(isec, ipath, f);
                }
            }
        }

        // (4) History and Continuity
        if has_degen {
            let comp = bb.make_compound();
            for isec in 1..=nb_law + 1 {
                for ipath in 1..=nb_path + 1 {
                    let i_path = i_first + ipath - 1;
                    if ipath <= nb_path {
                        self.my_u_edges
                            .set(isec, i_path, u_edge.get(isec, ipath).clone());
                    }
                    if isec <= nb_law {
                        self.my_v_edges
                            .set(isec, i_path, v_edge.get(isec, ipath).clone());
                    }
                    if ipath <= nb_path && isec <= nb_law {
                        let af = self.my_faces.get(isec, i_path);
                        if !af.is_null() && af.shape_type() == ShapeEnum::Face {
                            bb.add(comp.as_shape(), af)?;
                        }
                    }
                }
            }
            let _ = encode_regularity(comp.as_shape(), self.my_tol_angular);
        } else {
            for isec in 1..=nb_law + 1 {
                let is_g1 = if isec > 1 {
                    (self.sec.continuity(isec - 1, self.my_tol_angular)? as i32)
                        >= (GeomShape::G1 as i32)
                } else {
                    false
                };
                for ipath in 1..=nb_path {
                    let i_path = i_first + ipath - 1;
                    self.my_u_edges
                        .set(isec, i_path, u_edge.get(isec, ipath).clone());
                    if is_g1 {
                        let ff_s = if isec == nb_law + 1 {
                            self.my_faces.get(1, i_path)
                        } else {
                            self.my_faces.get(isec, i_path)
                        };
                        if let (Ok(ue), Ok(fp), Ok(ff)) = (
                            topods::edge(self.my_u_edges.get(isec, i_path)),
                            topods::face(self.my_faces.get(isec - 1, i_path)),
                            topods::face(ff_s),
                        ) {
                            let _ = bb.continuity_faces(&ue, &fp, &ff, occt_geom::Shape::G1);
                        }
                    }
                }
            }

            let nbpath_g1 = if vclose { nb_path + 1 } else { nb_path };
            for ipath in 1..=nb_path + 1 {
                let i_path = i_first + ipath - 1;
                let is_g1 = if ipath > 1 && ipath <= nbpath_g1 {
                    self.loc
                        .is_g1(i_path - 1, self.my_tol3d, self.my_tol_angular)?
                        >= 0
                } else {
                    false
                };
                for isec in 1..=nb_law {
                    self.my_v_edges
                        .set(isec, i_path, v_edge.get(isec, ipath).clone());
                    if is_g1 {
                        let ff_s = if ipath == nb_path + 1 {
                            self.my_faces.get(isec, 1)
                        } else {
                            self.my_faces.get(isec, i_path)
                        };
                        if let (Ok(ve), Ok(fp), Ok(ff)) = (
                            topods::edge(self.my_v_edges.get(isec, i_path)),
                            topods::face(self.my_faces.get(isec, i_path - 1)),
                            topods::face(ff_s),
                        ) {
                            let _ = encode_regularity_edge(&ve, &ff, &fp, self.my_tol_angular);
                        }
                    }
                }
            }
        }

        // (5) Update Tapes and Rails
        if i_first == 1 && !tapes.is_empty() {
            for isec in 1..=nb_law {
                let se = &start_edges[isec - 1];
                if let Some(t) = tapes.change_seek(se.as_shape()) {
                    for j in 1..=nb_path + 1 {
                        t.set(1, j, self.my_v_edges.get(isec, j).clone());
                        t.set(4, j, vertex.get(isec, j).clone());
                        t.set(5, j, vertex.get(isec + 1, j).clone());
                    }
                    for j in 1..=nb_path {
                        t.set(2, j, self.my_u_edges.get(isec, j).clone());
                        t.set(3, j, self.my_u_edges.get(isec + 1, j).clone());
                        t.set(6, j, self.my_faces.get(isec, j).clone());
                    }
                }
                let (vf, vl) = top_exp::vertices(se, true);
                for (v, row) in [(vf, isec), (vl, isec + 1)] {
                    if rails.contains(v.as_shape()) {
                        continue;
                    }
                    let mut arr = ShapeGrid::new(2, nb_path + 1);
                    for j in 1..=nb_path {
                        arr.set(1, j, self.my_u_edges.get(row, j).clone());
                    }
                    for j in 1..=nb_path + 1 {
                        arr.set(2, j, vertex.get(row, j).clone());
                    }
                    rails.add(v.as_shape(), arr);
                }
            }
        }

        Ok(true)
    }
}
