// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffset_Tool.{hxx,cxx}`: what the offset algorithms share: intersection of two faces, larger faces, larger
//! edges.
//!
//! The static functions of the class `BRepOffset_Tool` are free functions here, among those of the file.

use std::f64::consts::PI;
use std::mem::discriminant;
use std::sync::Arc;

use occt_approx2::approx_curve::ApproxCurve3d;
use occt_approx2::geomlib::{extend_curve_to_point, extend_surf_by_length, u_iso, v_iso};
use occt_bnd::{BndBox, BndBox2d};
use occt_bopds::{AlgoTools2D, PaveFiller, DS};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface, Curve2dAdaptor, CurveAdaptor, WireExplorer};
use occt_brepalgo::{HAsDes, Image};
use occt_brepbuilder::{MakeEdge, MakeVertex};
use occt_brepbuilder2::brep_lib;
use occt_brepbuilder2::gcpnts::{AbscissaPoint, QuasiUniformDeflection};
use occt_classify::fclass2d::FClass2d;
use occt_convert::geom2d_convert::CompCurveToBSplineCurve2d;
use occt_convert::geom_convert::CompCurveToBSplineCurve;
use occt_convert::ParameterisationType;
use occt_extrema::ExtPC;
use occt_brepextrema::DistShapeShape;
use occt_extrema2::curve::AdCurve;
use occt_extrema2::ext_pc2d::ExtPC2d;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{
    CurveType, Curve, Geom2dAdaptorCurve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface,
    RectangularTrimmedSurface, Surface, SurfaceType, TrimmedCurve,
};
use occt_geomint::IntSS;
use occt_gp::{elclib, elslib, gp, precision, Ax2d, Ax3, Dir2d, Pln, Pnt, Pnt2d, Vec2d, Vec3};
use occt_int2d::GInter;
use occt_inttools::{Context, FaceFace};
use occt_projapprox::geom2d_convert_approx::ApproxCurve2dConvert;
use occt_projapprox::projected_curve::ProjectedCurve;
use occt_projapprox::{geom_api, geom_proj_lib};
use occt_shapeanalysis::shape_custom::convert_to_line2d;
use occt_topo::brep::{tool as bt, Continuity, CurveRepresentation, PointRepresentation};
use occt_topo::topods::Iterator;
use occt_topo::{
    top_exp, Builder, Edge, Explorer, Face, IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, Location, MapOfShape,
    Orientation, Shape, ShapeEnum, State, Vertex, Wire,
};

use crate::analyse::Analyse;
use crate::enums::TypeOfConcavity;
use crate::error::{
    Error::{Construction, Domain, NoSuchObject, NullObject},
    Result,
};
use crate::shape_maps::{DataMapOfShapeListOfShape, DataMapOfShapeShape};

/// TheInfini: how far surfaces are made larger. Of the 15 digits of a number, those behind 1.0e-7 are lost when
/// surfaces of 1.0e+8 meet, and Precision::Confusion is 1.0e-7.
pub const THE_INFINI: f64 = 1.0e7;

/// The tolerance of the functions that OCCT gives as a default argument (Extrema_ExtPC, Extrema_ExtPC2d).
const TOL_F: f64 = 1.0e-10;

pub(crate) fn as_edge(s: &Shape) -> Edge {
    Edge::from_shape_unchecked(s.clone())
}
pub(crate) fn as_face(s: &Shape) -> Face {
    Face::from_shape_unchecked(s.clone())
}
pub(crate) fn as_vertex(s: &Shape) -> Vertex {
    Vertex::from_shape_unchecked(s.clone())
}

/// BRep_Tool::Surface(F)
fn surface_of(f: &Face) -> Result<HSurface> {
    bt::surface_transformed(f)?.ok_or(NullObject("BRep_Tool::Surface"))
}
/// BRep_Tool::Surface(F, L)
pub(crate) fn surface_and_location(f: &Face) -> Result<(HSurface, Location)> {
    let (s, l) = bt::surface(f);
    Ok((s.ok_or(NullObject("BRep_Tool::Surface"))?, l))
}
/// BRep_Tool::CurveOnSurface(E, F, First, Last). `occt-topo` gives none where the projection onto a plane fails; here
/// that is an error.
pub(crate) fn curve_on_surface(e: &Edge, f: &Face) -> Result<(Option<HCurve2d>, f64, f64)> {
    let (c, first, last, stored) = bt::curve_on_surface(e, f);
    if let Some(c) = c {
        // A projection onto a plane is a new curve every time.
        return Ok((Some(if stored { c } else { Arc::new(Arc::unwrap_or_clone(c)) }), first, last));
    }
    let (s, l) = bt::surface(f);
    Ok(bt::curve_on_plane(e, s.as_ref(), &l)?)
}
/// `curve_on_surface`, where the pcurve has to be there.
pub(crate) fn pcurve_of(e: &Edge, f: &Face) -> Result<(HCurve2d, f64, f64)> {
    let (c, first, last) = curve_on_surface(e, f)?;
    Ok((c.ok_or(NullObject("BRep_Tool::CurveOnSurface"))?, first, last))
}
/// BRep_Tool::Curve(E, First, Last), where the curve has to be there.
fn curve_of(e: &Edge) -> Result<(HCurve, f64, f64)> {
    let (c, first, last) = bt::curve_transformed(e)?;
    Ok((c.ok_or(NullObject("BRep_Tool::Curve"))?, first, last))
}
/// BRepAdaptor_Curve(E) as an Adaptor3d_Curve.
fn edge_adaptor(e: &Edge) -> Result<CurveAdaptor> {
    Ok(BRepAdaptorCurve::new(e)?.into())
}
/// The basis surface of a Geom_RectangularTrimmedSurface, or the surface itself.
pub(crate) fn untrimmed(s: &HSurface) -> HSurface {
    match s.as_ref() {
        Surface::RectangularTrimmed(t) => t.basis_surface().clone(),
        _ => s.clone(),
    }
}
/// The basis curve of a Geom_TrimmedCurve, or the curve itself.
pub(crate) fn untrimmed_curve(c: HCurve) -> HCurve {
    match c.as_ref() {
        Curve::Trimmed(t) => t.basis_curve().clone(),
        _ => c,
    }
}
/// The basis curve of a Geom2d_TrimmedCurve, or the curve itself.
pub(crate) fn untrimmed_curve2d(c: HCurve2d) -> HCurve2d {
    match c.as_ref() {
        Curve2d::Trimmed(t) => t.basis_curve().clone(),
        _ => c,
    }
}
/// The orientations as the side asks for them.
fn on_side(o: (Orientation, Orientation), side: State) -> (Orientation, Orientation) {
    if side == State::Out {
        (o.0.reverse(), o.1.reverse())
    } else {
        o
    }
}

/// `BRepOffset_Tool::EdgeVertices`: the first and the last vertex, taking the orientation of the edge into account.
pub fn edge_vertices(e: &Edge) -> (Vertex, Vertex) {
    if e.orientation() == Orientation::Reversed {
        let (v2, v1) = top_exp::vertices(e, false);
        (v1, v2)
    } else {
        top_exp::vertices(e, false)
    }
}

/// `FindPeriod`: (umin, umax, vmin, vmax), the box of points on the pcurves.
pub fn find_period(f: &Face) -> Result<(f64, f64, f64, f64)> {
    let mut b = BndBox2d::default();
    let mut bounds = (0., 0., 0., 0.);
    for e in Explorer::find(f, ShapeEnum::Edge) {
        let (c, mut pf, pl, _) = bt::curve_on_surface(&as_edge(&e), f);
        let Some(c) = c else { return Ok(bounds) };
        let pc = Geom2dAdaptorCurve::with_bounds(&c, pf, pl)?;
        let nbp = if pc.get_type() == CurveType::Line { 2 } else { 20 };
        let step = (pl - pf) / nbp as f64;
        b.add_pnt(&pc.d0(pf)?);
        for _ in 2..nbp {
            pf += step;
            b.add_pnt(&pc.d0(pf)?);
        }
        b.add_pnt(&pc.d0(pl)?);
        let (umin, vmin, umax, vmax) = b.get().map_err(|_| Construction("Bnd_Box2d is void"))?;
        bounds = (umin, umax, vmin, vmax);
    }
    Ok(bounds)
}

/// `PutInBounds`: moves the pcurve by whole periods into the bounds of the face.
pub fn put_in_bounds(f: &Face, e: &Edge, c2d: &mut HCurve2d) -> Result<()> {
    let (first, last) = bt::range(e);
    let s = untrimmed(&surface_and_location(f)?.0);
    let periodic = [s.is_u_periodic(), s.is_v_periodic()];
    if periodic == [false, false] {
        return Ok(());
    }
    // A face without edges has no bounds.
    if !Explorer::find(f, ShapeEnum::Edge).more() {
        return Ok(());
    }
    let (umin, umax, vmin, vmax) = find_period(f)?;
    for (in_v, min, max) in [(false, umin, umax), (true, vmin, vmax)] {
        if !periodic[in_v as usize] {
            continue;
        }
        let period = if in_v { s.v_period()? } else { s.u_period()? };
        let eps = period * 1.0e-6;
        let coord = |p: Pnt2d| if in_v { p.y() } else { p.x() };
        let way = |d: f64| if in_v { Vec2d::new(0., d) } else { Vec2d::new(d, 0.) };
        let pf = coord(c2d.value(first)?);
        let pl = coord(c2d.value(last)?);
        let pm = coord(c2d.value(0.34 * first + 0.66 * last)?);
        let mut min_c = pf.min(pl).min(pm);
        let mut max_c = pf.max(pl).max(pm);
        let mut d = 0.;
        if min_c < min - eps {
            d = (((min - min_c) / period) as i32 + 1) as f64 * period;
        }
        if min_c > max + eps {
            d = -(((min_c - max) / period) as i32 + 1) as f64 * period;
        }
        if d != 0. {
            Arc::make_mut(c2d).translate(&way(d))?;
            min_c += d;
            max_c += d;
        }
        // The curve as well inside as it can lie. What was moved above moves once more when no period brings it nearer.
        if max_c > max + 100. * eps {
            let d1 = max_c - max;
            let d2 = min - min_c + period;
            if d2 < d1 {
                d = -period;
            }
            if d != 0. {
                Arc::make_mut(c2d).translate(&way(d))?;
            }
        }
    }
    Ok(())
}

/// `BRepOffset_Tool::Gabarit`: the longest side of the box of a curve.
pub fn gabarit(a_curve: &HCurve) -> Result<f64> {
    let mut b = BndBox::default();
    occt_bnd::geom_bnd_lib::add_curve(&GeomAdaptorCurve::new(a_curve)?, precision::confusion(), &mut b)?;
    let (xmin, ymin, zmin, xmax, ymax, zmax) = b.get().map_err(|_| Construction("Bnd_Box is void"))?;
    Ok((xmax - xmin).max(ymax - ymin).max(zmax - zmin))
}

/// The nearest of the solutions of `Extrema_ExtPC`: (square distance, parameter).
fn nearest(p: &Pnt, c: &AdCurve) -> Result<Option<(f64, f64)>> {
    let extr = ExtPC::new(p, c, TOL_F)?;
    if !extr.is_done() || extr.nb_ext()? < 1 {
        return Ok(None);
    }
    let mut best = (precision::REAL_LAST, 0.);
    for i in 1..=extr.nb_ext()? {
        let dist2 = extr.square_distance(i)?;
        if dist2 < best.0 {
            best = (dist2, extr.point(i)?.parameter());
        }
    }
    Ok(Some(best))
}

/// `BuildPCurves`: gives the edge a pcurve on the face when it has none.
pub fn build_pcurves(e: &Edge, f: &Face) -> Result<()> {
    if bt::curve_on_surface(e, f).0.is_some() {
        return Ok(());
    }
    let tolerance = precision::confusion();
    let a_s = BRepAdaptorSurface::new(f, false)?;
    let ac = edge_adaptor(e)?;

    // Is the edge a part of a border of a B-spline or Bezier surface?
    let the_surf = surface_of(f)?;
    let kind = match the_surf.as_ref() {
        Surface::Offset(o) => o.basis_surface().clone(),
        _ => the_surf.clone(),
    };
    if matches!(kind.as_ref(), Surface::Bezier(_) | Surface::BSpline(_)) {
        let fpoint = ac.value(ac.first_parameter())?;
        let lpoint = ac.value(ac.last_parameter())?;
        let the_face = brep_lib::make_face(&the_surf, precision::confusion())?.face_result()?.clone();
        let tol_proj = 1.0e-4;
        for border in Explorer::find(&the_face, ShapeEnum::Edge) {
            let border = as_edge(&border);
            let a_curve = AdCurve::new(edge_adaptor(&border)?)?;
            let Some((dist2, u1)) = nearest(&fpoint, &a_curve)? else { continue };
            if dist2 > tol_proj * tol_proj {
                continue;
            }
            let Some((dist2, u2)) = nearest(&lpoint, &a_curve)? else { continue };
            if dist2 > tol_proj * tol_proj {
                continue;
            }
            let (u1, u2) = if u2 < u1 { (u2, u1) } else { (u1, u2) };
            let (c2d, ..) = pcurve_of(&border, &the_face)?;
            let mut c2d: HCurve2d = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(c2d, u1, u2, true, true)?));
            if the_surf.is_u_periodic() || the_surf.is_v_periodic() {
                put_in_bounds(f, e, &mut c2d)?;
            }
            Builder.update_edge_pcurve_face(e, Some(c2d), f, bt::tolerance_edge(e))?;
            brep_lib::same_range(e, 1.0e-5)?;
            return Ok(());
        }
    }

    let proj = ProjectedCurve::new(&a_s.to_surface(), &ac, tolerance)?;
    let mut c2d = proj.geom2d()?;
    if a_s.is_u_periodic() || a_s.is_v_periodic() {
        if let Some(c) = &mut c2d {
            put_in_bounds(f, e, c)?;
        }
    }
    if c2d.is_none() {
        return Err(Construction("BRepOffset_Tool::BuildPCurves"));
    }
    Builder.update_edge_pcurve_face(e, c2d, f, bt::tolerance_edge(e))?;
    Ok(())
}

/// `BRepOffset_Tool::OrientSection`: the orientations of the section edge in `f1` and in `f2`.
pub fn orient_section(e: &Edge, f1: &Face, f2: &Face) -> Result<(Orientation, Orientation)> {
    let s1 = surface_of(f1)?;
    let s2 = surface_of(f2)?;
    let (c1, ..) = pcurve_of(e, f1)?;
    let (c2, ..) = pcurve_of(e, f2)?;
    let (c, l, first, last) = bt::curve(e);
    let c = c.ok_or(NullObject("BRep_Tool::Curve"))?;

    let ba_curve = edge_adaptor(e)?;
    let ap = AbscissaPoint::new(&ba_curve, AbscissaPoint::length_all(&ba_curve, None)? / 2., first)?;
    let par_on_c = if ap.is_done() { ap.parameter()? } else { AlgoTools2D::intermediate_point(first, last) };

    let mut t1 = c.dn(par_on_c, 1)?.transformed(l.transformation());
    if t1.square_magnitude() > gp::resolution() {
        t1.normalize()?;
    }
    let normal = |s: &HSurface, c: &HCurve2d, f: &Face| -> Result<Vec3> {
        let p = c.value(par_on_c)?;
        let d = s.d1(p.x(), p.y())?;
        let n = d.d1u.crossed(&d.d1v);
        Ok(if f.orientation() == Orientation::Reversed { n.reversed() } else { n })
    };
    let dn1 = normal(&s1, &c1, f1)?;
    let dn2 = normal(&s2, &c2, f2)?;

    let orientation = |own: &Vec3, other: &Vec3, f: &Face| {
        let prod = own.dot(&other.crossed(&t1));
        let o = if prod < 0. { Orientation::Forward } else { Orientation::Reversed };
        if f.orientation() == Orientation::Reversed {
            o.reverse()
        } else {
            o
        }
    };
    Ok((orientation(&dn1, &dn2, f1), orientation(&dn2, &dn1, f2)))
}

/// `BRepOffset_Tool::FindCommonShapes`: the edges and the vertices that both faces have. True when there are any.
pub fn find_common_shapes(the_f1: &Face, the_f2: &Face, the_le: &mut Vec<Shape>, the_lv: &mut Vec<Shape>) -> bool {
    let found_edges = find_common_shapes_of_type(the_f1, the_f2, ShapeEnum::Edge, the_le);
    let found_verts = find_common_shapes_of_type(the_f1, the_f2, ShapeEnum::Vertex, the_lv);
    found_edges || found_verts
}

/// `BRepOffset_Tool::FindCommonShapes` with a type: the list is emptied first.
pub fn find_common_shapes_of_type(
    the_s1: &Shape,
    the_s2: &Shape,
    the_type: ShapeEnum,
    the_lsc: &mut Vec<Shape>,
) -> bool {
    the_lsc.clear();
    let mut ms = MapOfShape::new();
    for s in Explorer::find(the_s1, the_type) {
        ms.add(&s);
    }
    if ms.is_empty() {
        return false;
    }
    let mut fence = MapOfShape::new();
    for s2 in Explorer::find(the_s2, the_type) {
        if ms.contains(&s2) && fence.add(&s2) {
            the_lsc.push(s2);
        }
    }
    !the_lsc.is_empty()
}

/// `ToSmall`: whether the ends and a point between them lie together.
pub fn to_small(c: &HCurve) -> Result<bool> {
    let tol = 10. * precision::confusion();
    let m = c.first_parameter() * 0.668 + c.last_parameter() * 0.332;
    let p1 = c.value(c.first_parameter())?;
    let p2 = c.value(c.last_parameter())?;
    let p3 = c.value(m)?;
    // An infinite curve has distances that are NaN: it is small.
    let apart = |a: &Pnt, b: &Pnt| a.distance(b) > tol;
    Ok(!apart(&p1, &p2) && !apart(&p2, &p3))
}

/// `IsOnSurface`: whether points of the curve lie on an elementary surface, and the distance of the last one looked at.
/// The points go from the start of the curve backwards, as in C++.
pub fn is_on_surface(c: &HCurve, s: &HSurface, tol_conf: f64) -> Result<(bool, f64)> {
    let f = c.first_parameter();
    let l = c.last_parameter();
    let n = 5;
    let du = (f - l) / (n - 1) as f64;
    let a_s = GeomAdaptorSurface::new(s)?;
    let on: Box<dyn Fn(&Pnt) -> Pnt> = match a_s.get_type() {
        SurfaceType::Plane => {
            let ax = *a_s.plane()?.position();
            Box::new(move |p| {
                let (u, v) = elslib::plane_parameters(&ax, p);
                elslib::plane_value(u, v, &ax)
            })
        }
        SurfaceType::Cylinder => {
            let cyl = a_s.cylinder()?;
            let (ax, rad) = (*cyl.position(), cyl.radius());
            Box::new(move |p| {
                let (u, v) = elslib::cylinder_parameters(&ax, rad, p);
                elslib::cylinder_value(u, v, &ax, rad)
            })
        }
        SurfaceType::Cone => {
            let cone = a_s.cone()?;
            let (ax, rad, alp) = (*cone.position(), cone.ref_radius(), cone.semi_angle());
            Box::new(move |p| {
                let (u, v) = elslib::cone_parameters(&ax, rad, alp, p);
                elslib::cone_value(u, v, &ax, rad, alp)
            })
        }
        SurfaceType::Sphere => {
            let sph = a_s.sphere()?;
            let (ax, rad) = (*sph.position(), sph.radius());
            Box::new(move |p| {
                let (u, v) = elslib::sphere_parameters(&ax, rad, p);
                elslib::sphere_value(u, v, &ax, rad)
            })
        }
        SurfaceType::Torus => {
            let tore = a_s.torus()?;
            let (ax, r1, r2) = (*tore.position(), tore.major_radius(), tore.minor_radius());
            Box::new(move |p| {
                let (u, v) = elslib::torus_parameters(&ax, r1, r2, p);
                elslib::torus_value(u, v, &ax, r1, r2)
            })
        }
        _ => return Ok((false, 0.)),
    };
    let mut tol_reached = 0.;
    for i in 0..n {
        let p = c.value(f + i as f64 * du)?;
        tol_reached = p.distance(&on(&p));
        if tol_reached > tol_conf {
            return Ok((false, tol_reached));
        }
    }
    Ok((true, tol_reached))
}

/// The end of `PipeInter` and `InterOrExtent`: the section edge in both lists, oriented for the side.
fn append_section(e: &Edge, f1: &Face, f2: &Face, side: State, l1: &mut Vec<Shape>, l2: &mut Vec<Shape>) -> Result<()> {
    let (o1, o2) = on_side(orient_section(e, f1, f2)?, side);
    l1.push(e.as_shape().oriented(o1));
    l2.push(e.as_shape().oriented(o2));
    Ok(())
}

/// `BRepOffset_Tool::PipeInter`: the intersection of the surfaces, with the pcurves that it gives.
pub fn pipe_inter(f1: &Face, f2: &Face, l1: &mut Vec<Shape>, l2: &mut Vec<Shape>, side: State) -> Result<()> {
    l1.clear();
    l2.clear();
    let s1 = surface_of(f1)?;
    let s2 = surface_of(f2)?;
    let mut inter = IntSS::new();
    inter.perform(&s1, &s2, precision::confusion(), true, true, true)?;
    if !inter.is_done() {
        return Ok(());
    }
    for i in 1..=inter.nb_lines() {
        let ci = inter.line(i)?;
        if to_small(ci)? {
            continue;
        }
        let e = MakeEdge::curve(ci)?.edge()?.clone();
        let on_s1 = if inter.has_line_on_s1(i)? { inter.line_on_s1(i)?.cloned() } else { None };
        let on_s2 = if inter.has_line_on_s2(i)? { inter.line_on_s2(i)?.cloned() } else { None };
        for (c2, f) in [(on_s1, f1), (on_s2, f2)] {
            match c2 {
                Some(mut c2) => {
                    put_in_bounds(f, &e, &mut c2)?;
                    Builder.update_edge_pcurve_face(&e, Some(c2), f, bt::tolerance_edge(&e))?;
                }
                None => build_pcurves(&e, f)?,
            }
        }
        append_section(&e, f1, f2, side, l1, l2)?;
    }
    Ok(())
}

/// `IsAutonomVertex`: whether the vertex does not lie on a border of one of the faces.
pub fn is_autonom_vertex_of_faces(the_vertex: &Shape, the_pds: &DS, the_face1: &Face, the_face2: &Face) -> Result<bool> {
    let nv = the_pds.index(the_vertex);
    for f in [the_face1, the_face2] {
        let nf = the_pds.index(f);
        if nf < 0 {
            return Err(NoSuchObject("BOPDS_DS::FaceInfo"));
        }
        if the_pds.face_info(nf).is_some_and(|info| info.vertices_on().contains(&nv)) {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `IsAutonomVertex`: whether the vertex is new and comes from the intersection of faces, not of vertices or edges.
pub fn is_autonom_vertex(a_vertex: &Shape, p_ds: &DS) -> Result<bool> {
    let mut index = p_ds.index(a_vertex);
    if index == -1 {
        for i in p_ds.nb_source_shapes()..p_ds.nb_shapes() {
            if p_ds.shape(i as i32).is_same(a_vertex) {
                index = i as i32;
                break;
            }
        }
    }
    if !p_ds.is_new_shape(index) {
        return Ok(false);
    }
    let of_vertices = p_ds.interf_vv().iter().any(|vv| vv.has_index_new() && vv.index_new() == index);
    let of_edges = || {
        p_ds.interf_ee().iter().any(|ee| ee.common_part().shape_type() == ShapeEnum::Vertex && ee.index_new() == index)
    };
    let of_edge_and_face = || {
        p_ds.interf_ef().iter().any(|ef| ef.common_part().shape_type() == ShapeEnum::Vertex && ef.index_new() == index)
    };
    Ok(!of_vertices && !of_edges() && !of_edge_and_face())
}

/// `AreConnex`: whether two wires have an end in common.
pub fn are_connex(w1: &Wire, w2: &Wire) -> Result<bool> {
    let (v11, v12) = top_exp::wire_vertices(w1);
    let (v21, v22) = top_exp::wire_vertices(w2);
    Ok(v11.is_same(&v21) || v11.is_same(&v22) || v12.is_same(&v21) || v12.is_same(&v22))
}

/// `AreClosed`: whether two edges have both ends in common.
pub fn are_closed(e1: &Edge, e2: &Edge) -> Result<bool> {
    let (v11, v12) = top_exp::vertices(e1, false);
    let (v21, v22) = top_exp::vertices(e2, false);
    Ok((v11.is_same(&v21) && v12.is_same(&v22)) || (v11.is_same(&v22) && v12.is_same(&v21)))
}

/// `BSplineEdges`: whether both curves are B-splines, and the angle between them at `par1`, `par2`: 0 is the start of
/// the edge, else it is the end. The angle is 0 for other curves.
pub fn bspline_edges(e1: &Edge, e2: &Edge, par1: i32, par2: i32) -> Result<(bool, f64)> {
    let (c1, first1, last1) = curve_of(e1)?;
    let (c2, first2, last2) = curve_of(e2)?;
    let (c1, c2) = (untrimmed_curve(c1), untrimmed_curve(c2));
    if !matches!((c1.as_ref(), c2.as_ref()), (Curve::BSpline(_), Curve::BSpline(_))) {
        return Ok((false, 0.));
    }
    let der1 = c1.d1(if par1 == 0 { first1 } else { last1 })?.d1;
    let der2 = c2.d1(if par2 == 0 { first2 } else { last2 })?.d1;
    let angle = if der1.magnitude() <= gp::resolution() || der2.magnitude() <= gp::resolution() {
        PI / 2.
    } else {
        der1.angle(&der2)?
    };
    Ok((true, angle))
}

/// `AngleWireEdge`: by how much the edge turns away from the wire at their common vertex. For curves that are no
/// B-splines C++ goes on with a number that was never written; here it is 0.
pub fn angle_wire_edge(a_wire: &Wire, an_edge: &Edge) -> Result<f64> {
    let (mut v11, mut v12) = top_exp::wire_vertices(a_wire);
    let (v21, v22) = top_exp::vertices(an_edge, false);
    let cv = if v11.is_same(&v21) || v11.is_same(&v22) { v11.clone() } else { v12.clone() };
    let mut first_edge = Edge::default();
    for e in Iterator::of(a_wire) {
        first_edge = as_edge(&e);
        let (v1, v2) = top_exp::vertices(&first_edge, false);
        if v1.is_same(&cv) || v2.is_same(&cv) {
            (v11, v12) = (v1, v2);
            break;
        }
    }
    Ok(if v11.is_same(&cv) && v21.is_same(&cv) {
        PI - bspline_edges(&first_edge, an_edge, 0, 0)?.1
    } else if v11.is_same(&cv) && v22.is_same(&cv) {
        bspline_edges(&first_edge, an_edge, 0, 1)?.1
    } else if v12.is_same(&cv) && v21.is_same(&cv) {
        bspline_edges(&first_edge, an_edge, 1, 0)?.1
    } else {
        PI - bspline_edges(&first_edge, an_edge, 1, 1)?.1
    })
}

/// `ReconstructPCurves`: projects the curve of the edge again on every surface it has a pcurve on.
pub fn reconstruct_pcurves(an_edge: &Edge) -> Result<()> {
    let (c3d, f, l) = curve_of(an_edge)?;
    let ts = an_edge.tshape().ok_or(NullObject("ReconstructPCurves"))?.clone();
    let curves = ts.edge_data().ok_or(NullObject("ReconstructPCurves"))?.curves.clone();
    for (i, rep) in curves.iter().enumerate() {
        if !rep.is_curve_on_surface() {
            continue;
        }
        let surf = rep.surface().ok_or(NullObject("ReconstructPCurves"))?;
        let the_loc = an_edge.location().multiplied(rep.location());
        let the_surf = Arc::new(surf.transformed(the_loc.transformation())?);
        if let Some(pc) = geom_proj_lib::curve2d_fl(&c3d, f, l, &the_surf)? {
            let mut te = ts.edge_data_mut().ok_or(NullObject("ReconstructPCurves"))?;
            match &mut te.curves[i] {
                CurveRepresentation::CurveOnSurface { pcurve, .. }
                | CurveRepresentation::CurveOnClosedSurface { pcurve, .. } => *pcurve = pc,
                _ => {}
            }
        }
    }
    Ok(())
}

/// `ConcatPCurves`: the pcurve of both edges in one, with its first and last parameter.
pub fn concat_pcurves(e1: &Edge, e2: &Edge, f: &Face, after: bool) -> Result<(Option<HCurve2d>, f64, f64)> {
    let (c1, first1, last1) = pcurve_of(e1, f)?;
    let (c2, mut first2, mut last2) = pcurve_of(e2, f)?;
    let (c1, c2) = (untrimmed_curve2d(c1), untrimmed_curve2d(c2));
    if Arc::ptr_eq(&c1, &c2) {
        return Ok((Some(c1), first1.min(first2), last1.max(last2)));
    }
    let of_one_kind = discriminant(c1.as_ref()) == discriminant(c2.as_ref());
    if of_one_kind && !matches!(c1.as_ref(), Curve2d::Bezier(_) | Curve2d::BSpline(_) | Curve2d::Trimmed(_) | Curve2d::Offset(_)) {
        let p1 = c2.value(first2)?;
        let p2 = c2.value(last2)?;
        (first2, last2) = match c1.as_ref() {
            Curve2d::Line(l) => {
                let l = l.lin2d();
                (elclib::parameter_lin2d(&l, &p1), elclib::parameter_lin2d(&l, &p2))
            }
            Curve2d::Circle(c) => {
                let c = c.circ2d();
                (elclib::parameter_circ2d(&c, &p1), elclib::parameter_circ2d(&c, &p2))
            }
            Curve2d::Ellipse(e) => {
                let e = e.elips2d();
                (elclib::parameter_elips2d(&e, &p1)?, elclib::parameter_elips2d(&e, &p2)?)
            }
            Curve2d::Parabola(p) => {
                let p = p.parab2d();
                (elclib::parameter_parab2d(&p, &p1), elclib::parameter_parab2d(&p, &p2))
            }
            Curve2d::Hyperbola(h) => {
                let h = h.hypr2d();
                (elclib::parameter_hypr2d(&h, &p1), elclib::parameter_hypr2d(&h, &p2))
            }
            _ => (first2, last2),
        };
        return Ok((Some(c1), first1.min(first2), last1.max(last2)));
    }
    let tc1 = Curve2d::Trimmed(TrimmedCurve2d::new(c1, first1, last1, true, true)?);
    let tc2 = Curve2d::Trimmed(TrimmedCurve2d::new(c2, first2, last2, true, true)?);
    let mut concat = CompCurveToBSplineCurve2d::with_curve(&tc1, ParameterisationType::TgtThetaOver2)?;
    concat.add(&tc2, precision::confusion(), after)?;
    let mut new_curve = concat.bspline_curve().ok_or(NullObject("ConcatPCurves"))?.clone();
    if new_curve.continuity() < Continuity::C1 {
        let approx = ApproxCurve2dConvert::from_geom(
            &Arc::new(Curve2d::BSpline(new_curve.clone())),
            1.0e-7,
            Continuity::C1,
            16,
            14,
        )?;
        if let (true, Some(c)) = (approx.has_result(), approx.curve()) {
            new_curve = c.clone();
        }
    }
    let (first, last) = (new_curve.first_parameter(), new_curve.last_parameter());
    Ok((Some(Arc::new(Curve2d::BSpline(new_curve))), first, last))
}

/// `Glue`: one edge for two that follow each other; null when their curves do not touch.
#[allow(clippy::too_many_arguments)]
pub fn glue(
    e1: &Edge,
    e2: &Edge,
    vfirst: &Vertex,
    vlast: &Vertex,
    after: bool,
    f1: &Face,
    add_pcurve1: bool,
    f2: &Face,
    add_pcurve2: bool,
    the_glue_tol: f64,
) -> Result<Edge> {
    let (c1, first1, last1) = curve_of(e1)?;
    let (c2, first2, last2) = curve_of(e2)?;
    let (c1, c2) = (untrimmed_curve(c1), untrimmed_curve(c2));
    let canonic = matches!(
        c1.as_ref(),
        Curve::Line(_) | Curve::Circle(_) | Curve::Ellipse(_) | Curve::Hyperbola(_) | Curve::Parabola(_)
    );
    let new_edge = if Arc::ptr_eq(&c1, &c2) {
        MakeEdge::curve_vertices_params(&c1, vfirst, vlast, first1.min(first2), last1.max(last2))?
    } else if canonic && discriminant(c1.as_ref()) == discriminant(c2.as_ref()) {
        MakeEdge::curve_vertices(&c1, vfirst, vlast)?
    } else {
        let tc1 = Curve::Trimmed(TrimmedCurve::with_defaults(c1, first1, last1)?);
        let tc2 = Curve::Trimmed(TrimmedCurve::with_defaults(c2, first2, last2)?);
        let mut concat = CompCurveToBSplineCurve::with_curve(&tc1, ParameterisationType::TgtThetaOver2)?;
        if !concat.add(&tc2, the_glue_tol, after, true, 0)? {
            return Ok(Edge::default());
        }
        let mut new_curve: HCurve = Arc::new(Curve::BSpline(concat.bspline_curve().ok_or(NullObject("Glue"))?.clone()));
        if new_curve.continuity() < Continuity::C1 {
            let adaptor = CurveAdaptor::Geom(GeomAdaptorCurve::new(&new_curve)?);
            let approx = ApproxCurve3d::new(&adaptor, 1.0e-7, Continuity::C1, 16, 14)?;
            if let (true, Some(c)) = (approx.has_result(), approx.curve()) {
                new_curve = Arc::new(Curve::BSpline(c.clone()));
            }
        }
        let (fparam, lparam) = (new_curve.first_parameter(), new_curve.last_parameter());
        MakeEdge::curve_vertices_params(&new_curve, vfirst, vlast, fparam, lparam)?
    };
    let new_edge = new_edge.edge()?.clone();
    for (add, f) in [(add_pcurve1, f1), (add_pcurve2, f2)] {
        if add {
            let (pc, first, last) = concat_pcurves(e1, e2, f, after)?;
            Builder.update_edge_pcurve_face(&new_edge, pc, f, 0.)?;
            Builder.range_face(&new_edge, f, first, last)?;
        }
    }
    Ok(new_edge)
}

/// A section edge of the pave filler, and the pcurves of its curve on both faces.
struct SectionEdge {
    edge: Edge,
    pcurves: [Option<HCurve2d>; 2],
}

/// The section edges of all face/face interferences, in their order.
fn section_edges(p_ds: &DS) -> Result<Vec<SectionEdge>> {
    let mut out = Vec::new();
    for bc in p_ds.interf_ff().iter().flat_map(|ff| ff.curves()) {
        for pb in bc.pave_blocks() {
            let n_sect = pb.borrow().edge();
            if n_sect < 0 {
                return Err(NoSuchObject("BOPDS_PaveBlock::Edge"));
            }
            out.push(SectionEdge {
                edge: as_edge(p_ds.shape(n_sect)),
                pcurves: [bc.curve().first_curve2d().cloned(), bc.curve().second_curve2d().cloned()],
            });
        }
    }
    Ok(out)
}

/// `CheckIntersFF`: of the section edges, those of the connected part that lies nearest to `ref_edge`.
pub fn check_inters_ff(p_ds: &DS, ref_edge: &Edge, true_edges: &mut IndexedMapOfShape) -> Result<()> {
    let edges = Builder.make_compound();
    let sections = section_edges(p_ds)?;
    if sections.is_empty() {
        return Ok(());
    }
    for s in &sections {
        Builder.add(&edges, &s.edge)?;
    }
    let comp_list = occt_bop::tools::make_connexity_blocks_compounds(&edges, ShapeEnum::Vertex, ShapeEnum::Edge);
    let mut nearest_compound = Shape::default();
    if comp_list.len() == 1 {
        nearest_compound = comp_list[0].clone();
    } else {
        let ba_curve = edge_adaptor(ref_edge)?;
        let p_ref = ba_curve.value((ba_curve.first_parameter() + ba_curve.last_parameter()) / 2.)?;
        let v_ref = MakeVertex::new(&p_ref);
        let mut min_dist = precision::REAL_LAST;
        for a_compound in &comp_list {
            let projector = DistShapeShape::new(&v_ref, a_compound, ExtFlag::MinMax, ExtAlgo::Grad, 1)?;
            if !projector.is_done() || projector.nb_solution() == 0 {
                continue;
            }
            let a_dist = projector.value()?;
            if a_dist < min_dist {
                min_dist = a_dist;
                nearest_compound = a_compound.clone();
            }
        }
    }
    if !nearest_compound.is_null() {
        top_exp::map_shapes(&nearest_compound, ShapeEnum::Edge, true_edges);
    }
    Ok(())
}

/// `AssembleEdge`: one edge for a chain of edges; null when they cannot be joined.
pub fn assemble_edge(
    p_ds: &DS,
    f1: &Face,
    f2: &Face,
    add_pcurve1: bool,
    add_pcurve2: bool,
    edges_for_concat: &[Shape],
) -> Result<Edge> {
    let mut cur_edge = as_edge(edges_for_concat.first().ok_or(NoSuchObject("AssembleEdge"))?);
    let mut glue_tol = precision::confusion();
    for an_edge in &edges_for_concat[1..] {
        let an_edge = as_edge(an_edge);
        let mut after = false;
        let (vfirst, vlast);
        if are_closed(&cur_edge, &an_edge)? {
            let (v1, v2) = top_exp::vertices(&cur_edge, false);
            let autonom_v1 = is_autonom_vertex_of_faces(&v1, p_ds, f1, f2)?;
            let autonom_v2 = is_autonom_vertex_of_faces(&v2, p_ds, f1, f2)?;
            if autonom_v1 {
                (vfirst, vlast) = (v2.clone(), v2);
            } else if autonom_v2 {
                after = true;
                (vfirst, vlast) = (v1.clone(), v1);
            } else {
                return Ok(Edge::default());
            }
        } else {
            let Some(cv) = top_exp::common_vertex(&cur_edge, &an_edge) else { return Ok(Edge::default()) };
            if !is_autonom_vertex_of_faces(&cv, p_ds, f1, f2)? {
                return Ok(Edge::default());
            }
            glue_tol = bt::try_tolerance_vertex(&cv)?;
            let (v11, v12) = top_exp::vertices(&cur_edge, false);
            let (v21, v22) = top_exp::vertices(&an_edge, false);
            (vfirst, vlast) = if v11.is_same(&cv) && v21.is_same(&cv) {
                (v22, v12)
            } else if v11.is_same(&cv) && v22.is_same(&cv) {
                (v21, v12)
            } else if v12.is_same(&cv) && v21.is_same(&cv) {
                (v11, v22)
            } else {
                (v11, v21)
            };
        }
        let new_edge = glue(&cur_edge, &an_edge, &vfirst, &vlast, after, f1, add_pcurve1, f2, add_pcurve2, glue_tol)?;
        if new_edge.is_null() {
            return Ok(new_edge);
        }
        cur_edge = new_edge;
    }
    Ok(cur_edge)
}

/// Whether the surface under the face is a plane, and whether it is another elementary surface.
fn plane_or_elementary(f: &Face) -> Result<(bool, bool)> {
    let s = untrimmed(&surface_of(f)?);
    Ok(match s.as_ref() {
        Surface::Plane(_) => (true, false),
        Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_) => (false, true),
        _ => (false, false),
    })
}

/// Of several section edges the one that lies in the direction of the reference edge, for `inter_3d`.
fn edge_of_least_angle(l1: &[Shape], ref_edge: &Edge) -> Result<Option<Edge>> {
    let mut min_angle_edge = None;
    let mut min_angle = precision::infinite();
    let ref_curve = edge_adaptor(ref_edge)?;
    let ref_pnt = ref_curve.value((ref_curve.first_parameter() + ref_curve.last_parameter()) / 2.)?;
    for an_edge in l1 {
        let an_edge = as_edge(an_edge);
        let curve = AdCurve::new(edge_adaptor(&an_edge)?)?;
        let a = curve.adaptor();
        let mid_pnt = a.value((a.first_parameter() + a.last_parameter()) / 2.)?;
        let ref_to_mid = Vec3::from_points(&ref_pnt, &mid_pnt);
        let projector = ExtPC::new(&ref_pnt, &curve, TOL_F)?;
        if !projector.is_done() {
            continue;
        }
        let mut imin = 0;
        let mut min_sq_dist = precision::infinite();
        for ind in 1..=projector.nb_ext()? {
            let sq_dist = projector.square_distance(ind)?;
            if sq_dist < min_sq_dist {
                min_sq_dist = sq_dist;
                imin = ind;
            }
        }
        if imin != 0 {
            let ref_to_proj = Vec3::from_points(&ref_pnt, &projector.point(imin)?.value());
            let angle = ref_to_proj.angle(&ref_to_mid)?;
            if angle < min_angle {
                min_angle = angle;
                min_angle_edge = Some(an_edge);
            }
        }
    }
    Ok(min_angle_edge)
}

/// The edges in wires of touching edges, for `inter_3d`: of several edges that touch a wire the one that turns least
/// goes in first.
fn chains_of_edges(l1: &[Shape]) -> Result<Vec<Wire>> {
    let mut wseq: Vec<Wire> = Vec::new();
    let mut edges = l1.to_vec();
    let wire_of = |e: &Shape| -> Result<Wire> {
        let w = Builder.make_wire();
        Builder.add(&w, e)?;
        Ok(w)
    };
    while !edges.is_empty() {
        occt_parallel::tick();
        let a_wire = wire_of(&edges[0])?;
        let mut found = None;
        for w in &wseq {
            if are_connex(w, &a_wire)? {
                found = Some(w);
                break;
            }
        }
        let Some(res_wire) = found else {
            wseq.push(a_wire);
            edges.remove(0);
            continue;
        };
        let mut candidates = vec![0];
        for j in 1..edges.len() {
            if are_connex(res_wire, &wire_of(&edges[j])?)? {
                candidates.push(j);
            }
        }
        let mut best = candidates[0];
        if candidates.len() > 1 {
            let mut min_angle = precision::REAL_LAST;
            for &j in &candidates {
                let angle = angle_wire_edge(res_wire, &as_edge(&edges[j]))?;
                if angle < min_angle {
                    min_angle = angle;
                    best = j;
                }
            }
        }
        Builder.add(res_wire, &edges[best])?;
        edges.remove(best);
    }
    Ok(wseq)
}

/// The edges of a wire one after the other, for `inter_3d`.
fn edges_in_order(a_wire: &Wire, p_ds: &DS) -> Result<Vec<Shape>> {
    let mut chain = Vec::new();
    if !a_wire.closed() {
        let mut wexp = WireExplorer::new(a_wire)?;
        while wexp.more() {
            occt_parallel::tick();
            chain.push(wexp.current().as_shape().clone());
            wexp.next()?;
        }
        return Ok(chain);
    }
    let mut start: Option<(Edge, Vertex)> = None;
    let mut elist: Vec<Edge> = Vec::new();
    for e in Iterator::of(a_wire) {
        let an_edge = as_edge(&e);
        if start.is_some() {
            elist.push(an_edge);
            continue;
        }
        let (v1, v2) = top_exp::vertices(&an_edge, false);
        if !is_autonom_vertex(&v1, p_ds)? {
            start = Some((an_edge, v2));
        } else if !is_autonom_vertex(&v2, p_ds)? {
            start = Some((an_edge, v1));
        } else {
            elist.push(an_edge);
        }
    }
    let (start_edge, mut start_vertex) = match start {
        Some(s) => s,
        None if elist.is_empty() => return Err(NoSuchObject("BRepOffset_Tool::Inter3D")),
        None => {
            let e = elist.remove(0);
            let (v1, _) = top_exp::vertices(&e, false);
            (e, v1)
        }
    };
    chain.push(start_edge.into_shape());
    while !elist.is_empty() {
        occt_parallel::tick();
        let next = elist.iter().enumerate().find_map(|(i, e)| {
            let (v1, v2) = top_exp::vertices(e, false);
            if v1.is_same(&start_vertex) {
                Some((i, v2))
            } else if v2.is_same(&start_vertex) {
                Some((i, v1))
            } else {
                None
            }
        });
        // C++ looks for ever when no edge goes on from here.
        let (i, v) = next.ok_or(Construction("BRepOffset_Tool::Inter3D"))?;
        start_vertex = v;
        chain.push(elist.remove(i).into_shape());
    }
    Ok(chain)
}

/// `BRepOffset_Tool::Inter3D`: `ref_edge`, `ref_face1`, `ref_face2` may be null shapes.
#[allow(clippy::too_many_arguments)]
pub fn inter_3d(
    f1: &Face,
    f2: &Face,
    l_int1: &mut Vec<Shape>,
    l_int2: &mut Vec<Shape>,
    side: State,
    ref_edge: &Edge,
    ref_face1: &Face,
    ref_face2: &Face,
) -> Result<()> {
    // Two planes without borders meet without a pave filler.
    let mut bas1 = BRepAdaptorSurface::new(f1, false)?;
    let mut bas2 = BRepAdaptorSurface::new(f2, false)?;
    if bas1.get_type() == SurfaceType::Plane && bas2.get_type() == SurfaceType::Plane {
        bas1.initialize(f1, true)?;
        if is_inf(bas1.last_u_parameter()) && is_inf(bas1.last_v_parameter()) {
            bas2.initialize(f2, true)?;
            if is_inf(bas2.last_u_parameter()) && is_inf(bas2.last_v_parameter()) {
                return perform_planes(f1, f2, side, l_int1, l_int2);
            }
        }
    }

    for f in [f1, f2] {
        brep_lib::build_curves3d(f, 1.0e-5, Continuity::C1, 14, 0)?;
    }
    update_vertex_tolerances(f1)?;
    update_vertex_tolerances(f2)?;

    let mut pf = PaveFiller::as_occt();
    pf.set_arguments(vec![f1.as_shape().clone(), f2.as_shape().clone()]);
    pf.perform();
    // Damaged numbers: the filler stops before it has its data, and OCCT ends on the next line.
    if pf.ds_opt().is_none() {
        return Err(NullObject("BRepOffset_Tool::Inter3D: the pave filler did not start").into());
    }

    let mut true_edges = IndexedMapOfShape::new();
    if !ref_edge.is_null() {
        check_inters_ff(pf.ds(), ref_edge, &mut true_edges)?;
    }

    l_int1.clear();
    l_int2.clear();
    for SectionEdge { edge, pcurves } in section_edges(pf.ds())? {
        if !true_edges.is_empty() && !true_edges.contains(&edge) {
            continue;
        }
        let (c3d, first, last) = bt::curve_transformed(&edge)?;
        let tol_edge = bt::tolerance_edge(&edge);
        for (f, c2d) in [f1, f2].into_iter().zip(pcurves) {
            if AlgoTools2D::has_curve_on_surface(&edge, f) {
                continue;
            }
            let mut c2d = c2d.ok_or(NullObject("BRepOffset_Tool::Inter3D"))?;
            if let Some(c3d) = &c3d {
                let ctx = Some(pf.context_mut());
                c2d = if c3d.is_periodic() {
                    AlgoTools2D::adjust_pcurve_on_face(f, first, last, &c2d, ctx)?
                } else {
                    let trim: HCurve = Arc::new(Curve::Trimmed(TrimmedCurve::with_defaults(c3d.clone(), first, last)?));
                    AlgoTools2D::adjust_pcurve_on_face_curve(f, &trim, &c2d, ctx)?
                };
            }
            Builder.update_edge_pcurve_face(&edge, Some(c2d), f, tol_edge)?;
        }
        append_section(&edge, f1, f2, side, l_int1, l_int2)?;
    }

    let same_par_tol = precision::confusion();
    let (plane1, elementary1) = plane_or_elementary(f1)?;
    let (plane2, elementary2) = plane_or_elementary(f2)?;
    let (add_pcurve1, add_pcurve2) = (!plane1, !plane2);
    let both_elementary = elementary1 && elementary2;

    if l_int1.len() > 1 && !both_elementary && !ref_face1.is_null() {
        // Edges out of range go, when the reference edge is open and one of its faces is closed.
        let (v1, v2) = top_exp::vertices(ref_edge, false);
        if !v1.is_same(&v2) {
            let s1 = surface_of(ref_face1)?;
            let s2 = surface_of(ref_face2)?;
            if s1.is_u_closed() || s1.is_v_closed() || s2.is_u_closed() || s2.is_v_closed() {
                if let Some(kept) = edge_of_least_angle(l_int1, ref_edge)? {
                    let keep: Vec<bool> = l_int1.iter().map(|e| e.is_same(&kept)).collect();
                    for l in [&mut *l_int1, &mut *l_int2] {
                        let mut k = keep.iter();
                        l.retain(|_| k.next().copied().unwrap_or(true));
                    }
                }
            }
        }
    }

    if l_int1.len() <= 1 || both_elementary {
        for e in l_int1.iter() {
            brep_lib::same_parameter_shape(e, same_par_tol, true)?;
        }
        return Ok(());
    }

    let mut chains = Vec::new();
    if true_edges.is_empty() {
        for w in chains_of_edges(l_int1)? {
            chains.push(edges_in_order(&w, pf.ds())?);
        }
    } else {
        chains.push(true_edges.keys().iter().rev().cloned().collect());
    }
    let mut eseq: Vec<Shape> = Vec::new();
    for chain in &chains {
        let assembled = assemble_edge(pf.ds(), f1, f2, add_pcurve1, add_pcurve2, chain)?;
        if !assembled.is_null() {
            eseq.push(assembled.into_shape());
        } else if true_edges.is_empty() {
            eseq.extend(chain.iter().rev().cloned());
        } else {
            eseq.extend(chain.iter().cloned());
        }
    }

    if eseq.len() < l_int1.len() {
        l_int1.clear();
        l_int2.clear();
        for an_edge in &eseq {
            let an_edge = as_edge(an_edge);
            brep_lib::same_parameter_shape(&an_edge, same_par_tol, true)?;
            let edge_tol = bt::tolerance_edge(&an_edge);
            if edge_tol > 1.0e-2 {
                continue;
            }
            if edge_tol >= 1.0e-4 {
                reconstruct_pcurves(&an_edge)?;
                brep_lib::same_parameter_shape(&an_edge, same_par_tol, true)?;
            }
            append_section(&an_edge, f1, f2, side, l_int1, l_int2)?;
        }
    }
    Ok(())
}

/// `BRepOffset_Tool::TryProject`: the edges that lie on the face `f1`, oriented for both faces. True when all do.
pub fn try_project(
    f1: &Face,
    f2: &Face,
    edges: &[Shape],
    l_int1: &mut Vec<Shape>,
    l_int2: &mut Vec<Shape>,
    side: State,
    tol_conf: f64,
) -> Result<bool> {
    l_int1.clear();
    l_int2.clear();
    let mut ok = true;
    let bouchon = surface_of(f1)?;
    for e in edges {
        let cur_e = as_edge(e);
        let (mut c, mut l, mut first, mut last) = bt::curve(&cur_e);
        if c.is_none() {
            brep_lib::build_curve3d(&cur_e, bt::tolerance_edge(&cur_e), Continuity::C1, 14, 0)?;
            (c, l, first, last) = bt::curve(&cur_e);
        }
        // An edge without a curve in space can be degenerated.
        let Some(c) = c else { continue };
        let mut c = Curve::Trimmed(TrimmedCurve::with_defaults(c, first, last)?);
        if !l.is_identity() {
            c.transform(l.transformation())?;
        }
        let (on_surface, tol_reached) = is_on_surface(&Arc::new(c), &bouchon, tol_conf)?;
        if on_surface {
            Builder.update_edge_tol(&cur_e, tol_reached)?;
            build_pcurves(&cur_e, f1)?;
            append_section(&cur_e, f1, f2, side, l_int1, l_int2)?;
        } else {
            ok = false;
        }
    }
    Ok(ok)
}

/// `BRepOffset_Tool::InterOrExtent`: the intersection of the surfaces, planes without their bounds.
pub fn inter_or_extent(f1: &Face, f2: &Face, l1: &mut Vec<Shape>, l2: &mut Vec<Shape>, side: State) -> Result<()> {
    l1.clear();
    l2.clear();
    let surface = |f: &Face| -> Result<HSurface> {
        let s = surface_of(f)?;
        let basis = untrimmed(&s);
        Ok(if matches!(basis.as_ref(), Surface::Plane(_)) { basis } else { s })
    };
    let mut inter = IntSS::new();
    inter.perform(&surface(f1)?, &surface(f2)?, precision::confusion(), true, false, false)?;
    if !inter.is_done() {
        return Ok(());
    }
    for i in 1..=inter.nb_lines() {
        let ci = inter.line(i)?;
        if to_small(ci)? {
            continue;
        }
        let e = MakeEdge::curve(ci)?.edge()?.clone();
        build_pcurves(&e, f1)?;
        build_pcurves(&e, f2)?;
        append_section(&e, f1, f2, side, l1, l2)?;
    }
    Ok(())
}

/// `ExtentEdge`: the new edge. A line or a conic stays as it is and only loses its vertices; another curve goes on along
/// its tangents to the border of the surface.
pub fn extent_edge(f: &Face, ef: &Face, e: &Edge) -> Result<Edge> {
    let ce = BRepAdaptorCurve::new(e)?;
    let ne = e.empty_copied();
    if matches!(
        ce.get_type(),
        CurveType::Line | CurveType::Circle | CurveType::Ellipse | CurveType::Hyperbola | CurveType::Parabola
    ) {
        return Ok(ne);
    }
    let p_max = 1.0e2;
    let (s, _) = surface_and_location(f)?;
    let (umin, umax, vmin, vmax) = s.bounds();
    let (umin, vmin) = (umin.max(-p_max), vmin.max(-p_max));
    let (umax, vmax) = (umax.min(p_max), vmax.min(p_max));
    let (c2d, ..) = pcurve_of(e, f)?;

    // Where the tangent meets the border: `along` is -1 at the start and 1 at the end.
    let target = |u: f64, along: f64| -> Result<Pnt> {
        let d = c2d.d1(u)?;
        let (p, tang) = (d.p, d.d1);
        let mut tx = precision::infinite();
        let mut ty = precision::infinite();
        if tang.x().abs() > precision::confusion() {
            tx = ((umax - p.x()) / tang.x()).abs().min(((umin - p.x()) / tang.x()).abs());
        }
        if tang.y().abs() > precision::confusion() {
            ty = ((vmax - p.y()) / tang.y()).abs().min(((vmin - p.y()) / tang.y()).abs());
        }
        let tang = tang.multiplied(tx.min(ty));
        Ok(Pnt::new(p.x() + along * tang.x(), p.y() + along * tang.y(), 0.))
    };
    let pf = target(ce.first_parameter(), -1.)?;
    let pl = target(ce.last_parameter(), 1.)?;

    let xoy = Pln::new(Ax3::from_ax2(&gp::XOY));
    let mut ext_c = geom_api::to3d(&c2d, &xoy)?;
    if !matches!(ext_c.as_ref(), Curve::Bezier(_) | Curve::BSpline(_) | Curve::Trimmed(_)) {
        return Ok(ne);
    }
    extend_curve_to_point(&mut ext_c, &pf, 1, false)?;
    extend_curve_to_point(&mut ext_c, &pl, 1, true)?;
    let cne2d = geom_api::to2d(&ext_c, &xoy)?.ok_or(NullObject("GeomAPI::To2d"))?;

    let mut ne = Builder.make_edge_empty();
    let (first, last) = (cne2d.first_parameter(), cne2d.last_parameter());
    Builder.update_edge_pcurve_face(&ne, Some(cne2d), ef, bt::tolerance_edge(e))?;
    Builder.range(&ne, first, last, false)?;
    ne.set_orientation(e.orientation());
    Ok(ne)
}

/// `ProjectVertexOnEdge`: gives the vertex a parameter on the edge, at an end of it or where it lies nearest.
pub fn project_vertex_on_edge(v: &Vertex, e: &Edge, tol_conf: f64) -> Result<bool> {
    let p = bt::try_pnt(v)?;
    let c = AdCurve::new(edge_adaptor(e)?)?;
    let a = c.adaptor();
    let mut u = None;
    let end = match v.orientation() {
        Orientation::Forward => Some(a.first_parameter()),
        Orientation::Reversed => Some(a.last_parameter()),
        _ => None,
    };
    if let Some(end) = end {
        if end.abs() < precision::infinite() && a.value(end)?.is_equal(&p, tol_conf) {
            u = Some(end);
        }
    }
    if u.is_none() {
        let proj = ExtPC::new(&p, &c, TOL_F)?;
        if proj.is_done() && proj.nb_ext()? > 0 {
            let mut dist2_min = proj.square_distance(1)?;
            let mut best = proj.point(1)?.parameter();
            for i in 2..=proj.nb_ext()? {
                let dist2 = proj.square_distance(i)?;
                if dist2 < dist2_min {
                    dist2_min = dist2;
                    best = proj.point(i)?.parameter();
                }
            }
            u = Some(best);
        }
    }
    let Some(u) = u else { return Ok(false) };
    let ee = e.oriented(Orientation::Forward);
    Builder.update_vertex_on_edge(&v.oriented(Orientation::Internal), u, &ee, bt::tolerance_edge(e))?;
    Ok(true)
}

/// Where a pcurve and a point of another meet: the parameter of the nearest point, when it is as good as on the curve.
fn parameter_on_pcurve(p: &Pnt2d, c: &Geom2dAdaptorCurve) -> Result<Option<f64>> {
    let extr = ExtPC2d::new(p, c, TOL_F)?;
    if !extr.is_done() || extr.nb_ext()? <= 0 {
        return Ok(None);
    }
    let mut dist2_min = extr.square_distance(1)?;
    let mut index_min = 1;
    for ind in 2..=extr.nb_ext()? {
        let dist2 = extr.square_distance(ind)?;
        if dist2 < dist2_min {
            dist2_min = dist2;
            index_min = ind;
        }
    }
    if dist2_min <= precision::square_confusion() {
        return Ok(Some(extr.point(index_min)?.parameter()));
    }
    Ok(None)
}

/// `BRepOffset_Tool::Inter2d`: the vertices where two edges meet in the face. Of several only the first and the last
/// along `e1` stay.
pub fn inter2d(f: &Face, e1: &Edge, e2: &Edge, lv: &mut Vec<Shape>, tol_conf: f64) -> Result<()> {
    lv.clear();
    // The pcurves of a longer edge can be missing.
    build_pcurves(e1, f)?;
    build_pcurves(e2, f)?;
    let nb_pc = |e: &Edge| if bt::is_closed_on_face(e, f) { 2 } else { 1 };
    let (nb_pc1, nb_pc2) = (nb_pc(e1), nb_pc(e2));
    let s = surface_of(f)?;

    let mut ya_sol = false;
    for itry in 0..2 {
        if ya_sol {
            break;
        }
        for i in 1..=nb_pc1 {
            let (c1, mut f1, mut l1) = pcurve_of(&if i == 1 { e1.clone() } else { e1.reversed() }, f)?;
            for j in 1..=nb_pc2 {
                let (c2, mut f2, mut l2) = pcurve_of(&if j == 1 { e2.clone() } else { e2.reversed() }, f)?;
                let mut found: Option<(f64, f64, Pnt2d)> = None;
                if itry == 1 {
                    (f1, l1) = (c1.first_parameter(), c1.last_parameter());
                    (f2, l2) = (c2.first_parameter(), c2.last_parameter());
                }
                let ac1 = Geom2dAdaptorCurve::with_bounds(&c1, f1, l1)?;
                let ac2 = Geom2dAdaptorCurve::with_bounds(&c2, f2, l2)?;

                if itry == 0 {
                    let ends1 = [(f1, c1.value(f1)?), (l1, c1.value(l1)?)];
                    let ends2 = [(f2, c2.value(f2)?), (l2, c2.value(l2)?)];
                    for (u1, p1) in &ends1 {
                        for (u2, p2) in &ends2 {
                            if u1.abs() < precision::infinite()
                                && u2.abs() < precision::infinite()
                                && p1.is_equal(p2, tol_conf)
                            {
                                ya_sol = true;
                                found = Some((*u1, *u2, *p1));
                            }
                        }
                    }
                    if !ya_sol {
                        for (u1, p1) in &ends1 {
                            if let Some(u2) = parameter_on_pcurve(p1, &ac2)? {
                                ya_sol = true;
                                found = Some((*u1, u2, *p1));
                                break;
                            }
                        }
                    }
                    if !ya_sol {
                        for (u2, p2) in &ends2 {
                            if let Some(u1) = parameter_on_pcurve(p2, &ac1)? {
                                ya_sol = true;
                                found = Some((u1, *u2, *p2));
                                break;
                            }
                        }
                    }
                }

                if !ya_sol {
                    let mut inter = GInter::new();
                    inter.perform(&ac1, &ac2, tol_conf, tol_conf)?;
                    if !inter.is_empty()? {
                        if inter.nb_points()? > 0 {
                            ya_sol = true;
                            let p = inter.point(1)?;
                            found = Some((p.param_on_first(), p.param_on_second(), *p.value()));
                        } else if inter.nb_segments()? > 0 {
                            ya_sol = true;
                            let seg = inter.segment(1)?;
                            let (int_p1, int_p2) = (seg.first_point()?, seg.last_point()?);
                            let u1 = (int_p1.param_on_first() + int_p2.param_on_first()) / 2.;
                            let u2 = (int_p1.param_on_second() + int_p2.param_on_second()) / 2.;
                            let (p1, p2) = (c1.value(u1)?, c2.value(u2)?);
                            let p = Pnt2d::new((p1.x() + p2.x()) / 2., (p1.y() + p2.y()) / 2.);
                            found = Some((u1, u2, p));
                        }
                    }
                }
                if let Some((u1, u2, p2d)) = found {
                    let v = MakeVertex::new(&s.value(p2d.x(), p2d.y())?).oriented(Orientation::Internal);
                    Builder.update_vertex_on_edge(&v, u1, &e1.oriented(Orientation::Forward), tol_conf)?;
                    Builder.update_vertex_on_edge(&v, u2, &e2.oriented(Orientation::Forward), tol_conf)?;
                    lv.push(v.into_shape());
                }
            }
        }
    }

    if lv.len() > 1 {
        let (mut vf, mut vl) = (Shape::default(), Shape::default());
        let mut u_min = precision::infinite();
        let mut u_max = -precision::infinite();
        for cv in lv.iter() {
            let u = bt::parameter(&as_vertex(cv), &e1.oriented(Orientation::Forward))?;
            if u < u_min {
                vf = cv.clone();
                u_min = u;
            }
            if u > u_max {
                vl = cv.clone();
                u_max = u;
            }
        }
        *lv = vec![vf, vl];
    }
    Ok(())
}

/// `SelectEdge`: only the edge whose ends lie nearest to those of `e` stays.
pub fn select_edge(_: &Face, _: &Face, e: &Edge, l_int: &mut Vec<Shape>) -> Result<()> {
    let ends = |e: &Edge| -> Result<(Pnt, Pnt)> {
        let (first, last) = bt::range(e);
        let ad = edge_adaptor(e)?;
        Ok((ad.value(first)?, ad.value(last)?))
    };
    let (p_first, p_last) = ends(e)?;
    let mut d_u = 1.0e100;
    let mut ge = Shape::default();
    for ei in l_int.iter() {
        let (p1, p2) = ends(&as_edge(ei))?;
        let tmp = p1.distance(&p_first) + p2.distance(&p_last);
        if tmp <= d_u {
            d_u = tmp;
            ge = ei.clone();
        }
    }
    *l_int = vec![ge];
    Ok(())
}

/// `MakeFace`: the face of a surface between bounds, with a side that is a point where the surface has one there.
#[allow(clippy::too_many_arguments)]
pub fn make_face(
    s: &HSurface,
    um: f64,
    u_max: f64,
    vm: f64,
    v_max: f64,
    uclosed: bool,
    vclosed: bool,
    is_vmin_degen: bool,
    is_vmax_degen: bool,
) -> Result<Face> {
    let (u_min, v_min) = (um, vm);
    let umininf = precision::is_negative_infinite(u_min);
    let umaxinf = precision::is_positive_infinite(u_max);
    let vmininf = precision::is_negative_infinite(v_min);
    let vmaxinf = precision::is_positive_infinite(v_max);

    let (mut vmindegen, mut vmaxdegen) = (is_vmin_degen, is_vmax_degen);
    if let Surface::Cone(conical) = untrimmed(s).as_ref() {
        let the_cone = conical.cone()?;
        let (_, vapex) = elslib::parameters_cone(&the_cone, &the_cone.apex());
        if (v_min - vapex).abs() <= precision::confusion() {
            vmindegen = true;
        }
        if (v_max - vapex).abs() <= precision::confusion() {
            vmaxdegen = true;
        }
    }

    let b = Builder;
    let tol = precision::confusion();
    let vertex = |missing: bool, u: f64, v: f64| -> Result<Vertex> {
        Ok(if missing { Vertex::default() } else { b.make_vertex(&s.value(u, v)?, tol) })
    };
    let v00 = vertex(umininf || vmininf, u_min, v_min)?;
    let mut v01 = vertex(umininf || vmaxinf, u_min, v_max)?;
    let mut v10 = vertex(umaxinf || vmininf, u_max, v_min)?;
    let mut v11 = vertex(umaxinf || vmaxinf, u_max, v_max)?;
    if uclosed {
        v10 = v00.clone();
        v11 = v01.clone();
    }
    if vclosed {
        v01 = v00.clone();
        v11 = v10.clone();
    }
    if vmindegen {
        v10 = v00.clone();
    }
    if vmaxdegen {
        v11 = v01.clone();
    }

    let line = |missing: bool, p: Pnt2d, d| -> Option<HCurve2d> {
        (!missing).then(|| Arc::new(Curve2d::Line(Line2d::new(Ax2d::new(p, d)))))
    };
    let lumin = line(umininf, Pnt2d::new(u_min, 0.), Dir2d::DY);
    let lumax = line(umaxinf, Pnt2d::new(u_max, 0.), Dir2d::DY);
    let lvmin = line(vmininf, Pnt2d::new(0., v_min), Dir2d::DX);
    let lvmax = line(vmaxinf, Pnt2d::new(0., v_max), Dir2d::DX);

    let tol_apex = 1.0e-5;
    let hasiso = matches!(
        s.as_ref(),
        Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_)
    );
    let (mut cumin, mut cumax, mut cvmin, mut cvmax) = (None, None, None, None);
    if hasiso {
        if !umininf {
            cumin = Some(Arc::new(s.u_iso(u_min)?));
        }
        if !umaxinf {
            cumax = Some(Arc::new(s.u_iso(u_max)?));
        }
        if !vmininf {
            let c = Arc::new(s.v_iso(v_min)?);
            if gabarit(&c)? <= tol_apex {
                vmindegen = true;
            }
            cvmin = Some(c);
        }
        if !vmaxinf {
            let c = Arc::new(s.v_iso(v_max)?);
            if gabarit(&c)? <= tol_apex {
                vmaxdegen = true;
            }
            cvmax = Some(c);
        }
    }

    let f = b.make_face(Some(s.clone()), tol);

    let edge = |c: Option<HCurve>| if c.is_some() { b.make_edge(c, tol) } else { b.make_edge_empty() };
    let ends = |e: &Edge, first: Option<&Vertex>, last: Option<&Vertex>| -> Result<()> {
        if let Some(v) = first {
            b.add(e, &v.oriented(Orientation::Forward))?;
        }
        if let Some(v) = last {
            b.add(e, &v.oriented(Orientation::Reversed))?;
        }
        Ok(())
    };
    let (mut eumin, mut eumax, mut evmin, mut evmax) = (Edge::default(), Edge::default(), Edge::default(), Edge::default());
    if !umininf {
        eumin = edge(cumin);
        if uclosed {
            b.update_edge_pcurves_face(&eumin, lumax.clone(), lumin, &f, tol)?;
        } else {
            b.update_edge_pcurve_face(&eumin, lumin, &f, tol)?;
        }
        ends(&eumin, (!vmininf).then_some(&v00), (!vmaxinf).then_some(&v01))?;
        b.range(&eumin, v_min, v_max, false)?;
    }
    if !umaxinf {
        if uclosed {
            eumax = eumin.clone();
        } else {
            eumax = edge(cumax);
            b.update_edge_pcurve_face(&eumax, lumax, &f, tol)?;
            ends(&eumax, (!vmininf).then_some(&v10), (!vmaxinf).then_some(&v11))?;
            b.range(&eumax, v_min, v_max, false)?;
        }
    }
    if !vmininf {
        evmin = edge(if vmindegen { None } else { cvmin });
        if vclosed {
            b.update_edge_pcurves_face(&evmin, lvmin, lvmax.clone(), &f, tol)?;
        } else {
            b.update_edge_pcurve_face(&evmin, lvmin, &f, tol)?;
        }
        ends(&evmin, (!umininf).then_some(&v00), (!umaxinf).then_some(&v10))?;
        b.range(&evmin, u_min, u_max, false)?;
        if vmindegen {
            b.degenerated(&evmin, true)?;
        }
    }
    if !vmaxinf {
        if vclosed {
            evmax = evmin.clone();
        } else {
            evmax = edge(if vmaxdegen { None } else { cvmax });
            b.update_edge_pcurve_face(&evmax, lvmax, &f, tol)?;
            ends(&evmax, (!umininf).then_some(&v01), (!umaxinf).then_some(&v11))?;
            b.range(&evmax, u_min, u_max, false)?;
            if vmaxdegen {
                b.degenerated(&evmax, true)?;
            }
        }
    }

    eumin.set_orientation(Orientation::Reversed);
    evmax.set_orientation(Orientation::Reversed);
    let wire = |edges: &[&Edge]| -> Result<Wire> {
        let w = b.make_wire();
        for e in edges {
            b.add(&w, e)?;
        }
        b.add(&f, &w)?;
        Ok(w)
    };
    if !umininf && !umaxinf && vmininf && vmaxinf {
        wire(&[&eumin])?;
        wire(&[&eumax])?;
        f.set_closed(uclosed);
    } else if umininf && umaxinf && !vmininf && !vmaxinf {
        wire(&[&evmin])?;
        wire(&[&evmax])?;
        f.set_closed(vclosed);
    } else if !umininf || !umaxinf || !vmininf || !vmaxinf {
        let sides = [(umininf, &eumin), (vmininf, &evmin), (umaxinf, &eumax), (vmaxinf, &evmax)];
        let edges: Vec<&Edge> = sides.into_iter().filter(|(missing, _)| !missing).map(|(_, e)| e).collect();
        let w = wire(&edges)?;
        w.set_closed(edges.len() == 4);
        f.set_closed(uclosed && vclosed);
    }
    Ok(f)
}

/// The bounds that `enlarge_geometry` works on, and the sides that are points.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EnlargedBounds {
    pub u1: f64,
    pub u2: f64,
    pub v1: f64,
    pub v2: f64,
    pub is_v1degen: bool,
    pub is_v2degen: bool,
}

/// In which directions and by how much a surface gets larger. A length of -1 is a part of the surface's own length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Enlargement {
    pub u: bool,
    pub vfirst: bool,
    pub vlast: bool,
    pub len_before_ufirst: f64,
    pub len_after_ulast: f64,
    pub len_before_vfirst: f64,
    pub len_after_vlast: f64,
}

/// The length of a curve times `coeff`, or the length given.
fn lengths(iso: HCurve, coeff: f64, before: f64, after: f64) -> Result<(f64, f64)> {
    let default = AbscissaPoint::length_all(&GeomAdaptorCurve::new(&iso)?, None)? * coeff;
    let of = |l: f64| if l == -1. { default } else { l };
    Ok((of(before), of(after)))
}

/// `EnlargeGeometry`: true when the surface was made larger. `face` are the bounds of the face (uf1, uf2, vf1, vf2).
pub fn enlarge_geometry(
    s: &mut HSurface,
    b: &mut EnlargedBounds,
    face: (f64, f64, f64, f64),
    coeff: f64,
    how: &Enlargement,
) -> Result<bool> {
    let tol_apex = 1.0e-5;
    let (uf1, uf2, vf1, vf2) = face;
    let is_point = |c: Curve| -> Result<bool> { Ok(gabarit(&Arc::new(c))? <= tol_apex) };
    let surface = s.clone();
    match surface.as_ref() {
        Surface::RectangularTrimmed(t) => {
            let mut bs = t.basis_surface().clone();
            enlarge_geometry(&mut bs, b, face, coeff, how)?;
            if !how.vfirst {
                b.v1 = vf1;
            }
            if !how.vlast {
                b.v2 = vf2;
            }
            *s = if how.vfirst && how.vlast {
                bs
            } else {
                Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::with_bounds(bs, b.u1, b.u2, b.v1, b.v2)?))
            };
            Ok(true)
        }
        Surface::Offset(o) => {
            let mut surf = o.basis_surface().clone();
            let changed = enlarge_geometry(&mut surf, b, face, coeff, how)?;
            let mut offset = o.clone();
            offset.set_basis_surface(surf, false)?;
            *s = Arc::new(Surface::Offset(offset));
            Ok(changed)
        }
        Surface::LinearExtrusion(_) | Surface::Revolution(_) => {
            let (mut u1, mut u2, mut v1, mut v2) = surface.bounds();
            let (mut du_first, mut du_last, mut dv_first, mut dv_last) = (0., 0., 0., 0.);
            let (mut enlarge_u, mut enlarge_v) = (how.u, true);
            let (mut enlarge_ufirst, mut enlarge_ulast) = (how.u, how.u);
            let (mut enlarge_vfirst, mut enlarge_vlast) = (how.vfirst, how.vlast);
            if precision::is_infinite(u1) || precision::is_infinite(u2) {
                let du = uf2 - uf1;
                u1 = uf1 - du;
                u2 = uf2 + du;
                enlarge_u = false;
            } else if surface.is_u_closed() {
                enlarge_u = false;
            } else {
                let viso = Arc::new(v_iso(&surface, vf1)?);
                (du_first, du_last) = lengths(viso, coeff, how.len_before_ufirst, how.len_after_ulast)?;
                if is_point(u_iso(&surface, uf1)?)? {
                    enlarge_ufirst = false;
                }
                if is_point(u_iso(&surface, uf2)?)? {
                    enlarge_ulast = false;
                }
            }
            if precision::is_infinite(v1) || precision::is_infinite(v2) {
                let dv = vf2 - vf1;
                v1 = vf1 - dv;
                v2 = vf2 + dv;
                enlarge_v = false;
            } else if surface.is_v_closed() {
                enlarge_v = false;
            } else {
                let uiso = Arc::new(u_iso(&surface, uf1)?);
                (dv_first, dv_last) = lengths(uiso, coeff, how.len_before_vfirst, how.len_after_vlast)?;
                if is_point(v_iso(&surface, vf1)?)? {
                    enlarge_vfirst = false;
                    b.is_v1degen = true;
                }
                if is_point(v_iso(&surface, vf2)?)? {
                    enlarge_vlast = false;
                    b.is_v2degen = true;
                }
            }
            let trimmed = RectangularTrimmedSurface::with_bounds(surface.clone(), u1, u2, v1, v2)?;
            let mut a_surf: HSurface = Arc::new(Surface::RectangularTrimmed(trimmed));
            if enlarge_u {
                if enlarge_ufirst && du_first != 0. {
                    extend_surf_by_length(&mut a_surf, du_first, 1, true, false)?;
                }
                if enlarge_ulast && du_last != 0. {
                    extend_surf_by_length(&mut a_surf, du_last, 1, true, true)?;
                }
            }
            if enlarge_v {
                if enlarge_vfirst && dv_first != 0. {
                    extend_surf_by_length(&mut a_surf, dv_first, 1, false, false)?;
                }
                if enlarge_vlast && dv_last != 0. {
                    extend_surf_by_length(&mut a_surf, dv_last, 1, false, true)?;
                }
            }
            *s = a_surf;
            (b.u1, b.u2, b.v1, b.v2) = s.bounds();
            Ok(true)
        }
        Surface::Bezier(_) | Surface::BSpline(_) => {
            let mut enlarge_u = how.u && !surface.is_u_closed();
            let mut enlarge_v = !surface.is_v_closed();
            let (duf, dvf) = (uf2 - uf1, vf2 - vf1);
            let (u1, u2, v1, v2) = surface.bounds();
            let uiso1 = Arc::new(u_iso(&surface, u1)?);
            let uiso2 = Arc::new(u_iso(&surface, u2)?);
            let viso1 = Arc::new(v_iso(&surface, v1)?);
            let viso2 = Arc::new(v_iso(&surface, v2)?);
            let point_u1 = gabarit(&uiso1)? <= tol_apex;
            let point_u2 = gabarit(&uiso2)? <= tol_apex;
            let point_v1 = gabarit(&viso1)? <= tol_apex;
            let point_v2 = gabarit(&viso2)? <= tol_apex;
            if point_v1 || point_v2 {
                enlarge_u = false;
            }
            if point_u1 || point_u2 {
                enlarge_v = false;
            }
            let mut a_surf = surface.clone();
            let (mut du_first, mut du_last, mut dv_first, mut dv_last) = (0., 0., 0., 0.);
            let (mut enlarge_vfirst, mut enlarge_vlast) = (how.vfirst, how.vlast);
            if enlarge_u {
                (du_first, du_last) = lengths(viso1, coeff, how.len_before_ufirst, how.len_after_ulast)?;
            }
            if enlarge_v {
                (dv_first, dv_last) = lengths(uiso1, coeff, how.len_before_vfirst, how.len_after_vlast)?;
                if point_v1 {
                    enlarge_vfirst = false;
                    b.is_v1degen = true;
                }
                if point_v2 {
                    enlarge_vlast = false;
                    b.is_v2degen = true;
                }
            }
            if enlarge_u {
                if !point_u1 && uf1 - u1 < duf && du_first != 0. {
                    extend_surf_by_length(&mut a_surf, du_first, 1, true, false)?;
                }
                if !point_u2 && u2 - uf2 < duf && du_last != 0. {
                    extend_surf_by_length(&mut a_surf, du_last, 1, true, true)?;
                }
            }
            if enlarge_v {
                if enlarge_vfirst && vf1 - v1 < dvf && dv_first != 0. {
                    extend_surf_by_length(&mut a_surf, dv_first, 1, false, false)?;
                }
                if enlarge_vlast && v2 - vf2 < dvf && dv_last != 0. {
                    extend_surf_by_length(&mut a_surf, dv_last, 1, false, true)?;
                }
            }
            *s = a_surf;
            (b.u1, b.u2, b.v1, b.v2) = s.bounds();
            Ok(true)
        }
        _ => {
            // Nothing beyond the bounds of the surface.
            let (uu1, uu2, vv1, vv2) = surface.bounds();
            b.u1 = uu1.max(b.u1);
            b.v1 = vv1.max(b.v1);
            b.u2 = uu2.min(b.u2);
            b.v2 = vv2.min(b.v2);
            Ok(false)
        }
    }
}

/// `UpdatePCurves`: the pcurves of the edges of `f` go over to the surface of `bf`. Both faces have to be FORWARD.
pub fn update_pcurves(f: &Face, bf: &Face) -> Result<()> {
    let b = Builder;
    let mut emap = IndexedMapOfShape::new();
    top_exp::map_shapes(f, ShapeEnum::Edge, &mut emap);
    for ce in emap.iter() {
        let ce = as_edge(ce).oriented(Orientation::Forward);
        let (c2, mut first, mut last, _) = bt::curve_on_surface(&ce, f);
        let Some(c2) = c2 else { continue };
        if bt::is_closed_on_face(&ce, f) {
            let c2r;
            (c2r, first, last, _) = bt::curve_on_surface(&ce.reversed(), f);
            b.update_edge_pcurves_face(&ce, None, None, f, bt::tolerance_edge(&ce))?;
            b.update_edge_pcurves_face(&ce, Some(c2), c2r, bf, bt::tolerance_edge(&ce))?;
        } else {
            b.update_edge_pcurve_face(&ce, None, f, bt::tolerance_edge(&ce))?;
            b.update_edge_pcurve_face(&ce, Some(c2), bf, bt::tolerance_edge(&ce))?;
        }
        b.range(&ce, first, last, false)?;
    }
    Ok(())
}

/// `CompactUVBounds`: (umin, umax, vmin, vmax), from points on the pcurves, so that they do not cover more than a
/// period.
pub fn compact_uv_bounds(f: &Face) -> Result<(f64, f64, f64, f64)> {
    let n = 33;
    let mut b = BndBox2d::default();
    for e in Explorer::find(f, ShapeEnum::Edge) {
        let e = as_edge(&e);
        let c = BRepAdaptorCurve2d::new(&e, f)?;
        let (u1, u2) = bt::range(&e);
        let mut u = u1;
        let du = (u2 - u1) / (n - 1) as f64;
        for _ in 1..n {
            b.add_pnt(&c.d0(u)?);
            u += du;
        }
        b.add_pnt(&c.d0(u2)?);
    }
    match b.get() {
        Ok((umin, vmin, umax, vmax)) => Ok((umin, umax, vmin, vmax)),
        Err(_) => Ok(surface_of(f)?.bounds()),
    }
}

/// `BRepOffset_Tool::CheckBounds`: (enlarge_u, enlarge_vfirst, enlarge_vlast): not where the face goes on tangentially
/// on both sides, and not where a side is a point.
pub fn check_bounds(f: &Face, analyse: &Analyse) -> Result<(bool, bool, bool)> {
    let (mut enlarge_u, mut enlarge_vfirst, mut enlarge_vlast) = (true, true, true);
    let (mut ubound, mut vbound) = (0, 0);
    let (mut ufirst, mut ulast) = (precision::REAL_LAST, precision::REAL_FIRST);
    let (mut vfirst, mut vlast) = (precision::REAL_LAST, precision::REAL_FIRST);
    let (uf1, uf2, vf1, vf2) = compact_uv_bounds(f)?;

    let the_surf = untrimmed(&surface_of(f)?);
    if matches!(
        the_surf.as_ref(),
        Surface::LinearExtrusion(_) | Surface::Revolution(_) | Surface::Bezier(_) | Surface::BSpline(_)
    ) {
        for an_edge in Explorer::find(f, ShapeEnum::Edge) {
            let an_edge = as_edge(&an_edge);
            let l = analyse.edge_type(&an_edge)?;
            let degenerated = bt::degenerated(&an_edge);
            if l.is_empty() && !degenerated {
                continue;
            }
            let ot = l.first().ok_or(NoSuchObject("BRepOffset_Tool::CheckBounds"))?.kind();
            if ot != TypeOfConcavity::Tangential && !degenerated {
                continue;
            }
            let (a_curve, fpar, lpar) = pcurve_of(&an_edge, f)?;
            let a_curve = untrimmed_curve2d(a_curve);
            let the_line = match a_curve.as_ref() {
                Curve2d::Line(l) => Some(l.clone()),
                Curve2d::Bezier(_) | Curve2d::BSpline(_) => {
                    convert_to_line2d(&a_curve, fpar, lpar, precision::confusion())?.map(|l| l.line)
                }
                _ => None,
            };
            let Some(the_line) = the_line else { continue };
            let lin = the_line.lin2d();
            let (dir, at) = (lin.direction(), lin.location());
            if dir.is_parallel(&Dir2d::DX, precision::angular()) {
                vbound += 1;
                if degenerated {
                    if (at.y() - vf1).abs() <= precision::confusion() {
                        enlarge_vfirst = false;
                    } else {
                        enlarge_vlast = false;
                    }
                } else {
                    vfirst = at.y().min(vfirst);
                    vlast = at.y().max(vlast);
                }
            } else if dir.is_parallel(&Dir2d::DY, precision::angular()) {
                ubound += 1;
                ufirst = at.x().min(ufirst);
                ulast = at.x().max(ulast);
            }
        }
    }

    let near = |a: f64, b: f64| (a - b).abs() <= precision::confusion();
    if ubound >= 2 && near(uf1, ufirst) && near(uf2, ulast) {
        enlarge_u = false;
    }
    if vbound >= 2 && near(vf1, vfirst) && near(vf2, vlast) {
        enlarge_vfirst = false;
        enlarge_vlast = false;
    }
    Ok((enlarge_u, enlarge_vfirst, enlarge_vlast))
}

/// C++ changes the basis of an offset surface in place: the face and its edges have the larger surface from then on.
fn replace_surface(f: &Face, old: &HSurface, new: &HSurface) -> Result<()> {
    replace_surface_of_edges(f, old, new)?;
    let ts = f.tshape().ok_or(NullObject("BRepOffset_Tool::EnLargeFace"))?;
    let mut tf = ts.face_data_mut().ok_or(NullObject("BRepOffset_Tool::EnLargeFace"))?;
    tf.surface = Some(new.clone());
    Ok(())
}

/// The part of `replace_surface` for the edges and vertices of a shape.
fn replace_surface_of_edges(s: &Shape, old: &HSurface, new: &HSurface) -> Result<()> {
    let is_old = |s: &Option<HSurface>| s.as_ref().is_some_and(|s| Arc::ptr_eq(s, old));
    for e in Explorer::find(s, ShapeEnum::Edge) {
        let ts = e.tshape().ok_or(NullObject("BRepOffset_Tool::EnLargeFace"))?;
        let mut te = ts.edge_data_mut().ok_or(NullObject("BRepOffset_Tool::EnLargeFace"))?;
        for rep in te.curves.iter_mut() {
            match rep {
                CurveRepresentation::CurveOnSurface { surface, .. }
                | CurveRepresentation::CurveOnClosedSurface { surface, .. }
                | CurveRepresentation::PolygonOnSurface { surface, .. }
                | CurveRepresentation::PolygonOnClosedSurface { surface, .. } => {
                    if is_old(surface) {
                        *surface = Some(new.clone());
                    }
                }
                CurveRepresentation::CurveOn2Surfaces { surface, surface2, .. } => {
                    for s in [surface, surface2] {
                        if is_old(s) {
                            *s = Some(new.clone());
                        }
                    }
                }
                CurveRepresentation::Curve3D { .. }
                | CurveRepresentation::Polygon3D { .. }
                | CurveRepresentation::PolygonOnTriangulation { .. }
                | CurveRepresentation::PolygonOnClosedTriangulation { .. } => {}
            }
        }
    }
    for v in Explorer::find(s, ShapeEnum::Vertex) {
        let ts = v.tshape().ok_or(NullObject("BRepOffset_Tool::EnLargeFace"))?;
        let mut tv = ts.vertex_data_mut().ok_or(NullObject("BRepOffset_Tool::EnLargeFace"))?;
        for rep in tv.points.iter_mut() {
            if let PointRepresentation::OnCurveOnSurface { surface, .. } | PointRepresentation::OnSurface { surface, .. } = rep {
                if is_old(surface) {
                    *surface = Some(new.clone());
                }
            }
        }
    }
    Ok(())
}

/// `BRepOffset_Tool::EnLargeFace`: whether the surface was changed, and the new face. C++ defaults: `update_pcurve`
/// false, `enlarge_*` true, `the_extension_mode` 1, `the_len_*` -1.
#[allow(clippy::too_many_arguments)]
pub fn enlarge_face(
    f: &Face,
    change_geom: bool,
    update_pcurve: bool,
    enlarge_u: bool,
    enlarge_vfirst: bool,
    enlarge_vlast: bool,
    the_extension_mode: i32,
    the_len_before_ufirst: f64,
    the_len_after_ulast: f64,
    the_len_before_vfirst: f64,
    the_len_after_vlast: f64,
) -> Result<(bool, Face)> {
    let (mut s, l) = surface_and_location(f)?;
    let face = if s.is_u_periodic() || s.is_v_periodic() {
        compact_uv_bounds(f)?
    } else {
        occt_bnd::brep_bnd_lib::uv_bounds(f)?
    };
    let (uf1, uf2, vf1, vf2) = face;
    let mut b = EnlargedBounds::default();
    let coeff;
    if the_extension_mode == 1 {
        (b.u1, b.v1) = (-THE_INFINI, -THE_INFINI);
        (b.u2, b.v2) = (THE_INFINI, THE_INFINI);
        coeff = 0.25;
    } else {
        let (du, dv) = (uf2 - uf1, vf2 - vf1);
        (b.u1, b.u2) = (uf1 - 10. * du, uf2 + 10. * du);
        (b.v1, b.v2) = (vf1 - 10. * dv, vf2 + 10. * dv);
        coeff = 1.;
    }

    let mut surface_change = false;
    if change_geom {
        let how = Enlargement {
            u: enlarge_u,
            vfirst: enlarge_vfirst,
            vlast: enlarge_vlast,
            len_before_ufirst: the_len_before_ufirst,
            len_after_ulast: the_len_after_ulast,
            len_before_vfirst: the_len_before_vfirst,
            len_after_vlast: the_len_after_vlast,
        };
        let old = s.clone();
        surface_change = enlarge_geometry(&mut s, &mut b, face, coeff, &how)?;
        if matches!(old.as_ref(), Surface::Offset(_)) {
            replace_surface(f, &old, &s)?;
        }
    } else {
        let (us1, us2, vs1, vs2) = s.bounds();
        b.u1 = us1.max(b.u1);
        b.u2 = b.u2.min(us2);
        b.v1 = vs1.max(b.v1);
        b.v2 = vs2.min(b.v2);
    }

    let alpha = 0.1;
    let (uperiodic, vperiodic) = (s.is_u_periodic(), s.is_v_periodic());
    if uperiodic {
        let period = s.u_period()?;
        let delta = period - (uf2 - uf1);
        b.u1 = uf1 - alpha * delta;
        b.u2 = uf2 + alpha * delta;
        if b.u2 - b.u1 > period {
            b.u2 = b.u1 + period;
        }
    }
    if vperiodic {
        let period = s.v_period()?;
        let delta = period - (vf2 - vf1);
        b.v1 = vf1 - alpha * delta;
        b.v2 = vf2 + alpha * delta;
        if b.v2 - b.v1 > period {
            b.v2 = b.v1 + period;
        }
    }

    // A cone ends at its apex. vf1 and vf2 are taken to lie on the same side of it.
    if let Surface::Cone(conical) = untrimmed(&s).as_ref() {
        let the_cone = conical.cone()?;
        let (_, vapex) = elslib::parameters_cone(&the_cone, &the_cone.apex());
        if b.v1 < vapex && vapex < b.v2 {
            let tol_apex = 1.0e-5;
            if vapex - vf1 >= tol_apex || vapex - vf2 >= tol_apex {
                b.v2 = vapex;
            } else {
                b.v1 = vapex;
            }
        }
    }

    if !enlarge_u {
        (b.u1, b.u2) = (uf1, uf2);
    }
    if !enlarge_vfirst {
        b.v1 = vf1;
    }
    if !enlarge_vlast {
        b.v2 = vf2;
    }

    let (mut uclosed, mut vclosed) = occt_brepbuilder::tools::detect_closedness(f)?;
    if uclosed && !uperiodic && (the_len_before_ufirst != 0. || the_len_after_ulast != 0.) {
        uclosed = false;
    }
    if vclosed && !vperiodic && (the_len_before_vfirst != 0. && the_len_after_vlast != 0.) {
        vclosed = false;
    }

    let mut bf = make_face(&s, b.u1, b.u2, b.v1, b.v2, uclosed, vclosed, b.is_v1degen, b.is_v2degen)?;
    bf.set_location(l.clone());
    if surface_change && update_pcurve {
        update_pcurves(&f.oriented(Orientation::Forward), &bf)?;
        Builder.update_face(f, Some(s), &l, bt::tolerance_face(f))?;
    }
    bf.set_orientation(f.orientation());
    Ok((surface_change, bf))
}

/// `TryParameter`: whether the vertex lies at an end of the old edge that is a point of the new edge too, at the same
/// parameter. It gets that parameter there.
pub fn try_parameter(oe: &Edge, v: &Vertex, ne: &Edge, tol_conf: f64) -> Result<bool> {
    let oc = edge_adaptor(oe)?;
    let nc = edge_adaptor(ne)?;
    let (nf, nl) = (nc.first_parameter(), nc.last_parameter());
    let p = bt::try_pnt(v)?;
    let mut u = None;
    for o in [oc.first_parameter(), oc.last_parameter()] {
        if p.distance(&oc.value(o)?) < tol_conf && o > nf && o < nl && p.distance(&nc.value(o)?) < tol_conf {
            u = Some(o);
        }
    }
    let Some(u) = u else { return Ok(false) };
    Builder.update_vertex_on_edge(&v.oriented(Orientation::Internal), u, ne, bt::tolerance_edge(ne))?;
    Ok(true)
}

/// `BRepOffset_Tool::MapVertexEdges`: the edges at each vertex.
pub fn map_vertex_edges(s: &Shape, mev: &mut DataMapOfShapeListOfShape) -> Result<()> {
    let mut deja_vu = MapOfShape::new();
    for e in Explorer::find(&s.oriented(Orientation::Forward), ShapeEnum::Edge) {
        if deja_vu.add(&e) {
            let (v1, v2) = top_exp::vertices(&as_edge(&e), false);
            mev.bound_or_default(&v1).push(e.clone());
            if !v1.is_same(&v2) {
                mev.bound_or_default(&v2).push(e);
            }
        }
    }
    Ok(())
}

/// `BRepOffset_Tool::BuildNeighbour`: the edge that the wire has beside each edge at its first and its last vertex.
pub fn build_neighbour(
    w: &Wire,
    f: &Face,
    n_on_v1: &mut DataMapOfShapeShape,
    n_on_v2: &mut DataMapOfShapeShape,
) -> Result<()> {
    let mut wexp = WireExplorer::with_face(&w.oriented(Orientation::Forward), &f.oriented(Orientation::Forward))?;
    let first = wexp.current().clone();
    if first.is_null() {
        return Ok(());
    }
    let mut link = |prec: &Edge, cur: &Edge| {
        let (vp1, vp2) = top_exp::vertices(prec, false);
        let (v1, v2) = top_exp::vertices(cur, false);
        for (own, cur_at_v1) in [(&v1, true), (&v2, false)] {
            for (previous, prec_at_v1) in [(&vp1, true), (&vp2, false)] {
                if own.is_same(previous) {
                    if prec_at_v1 { &mut *n_on_v1 } else { &mut *n_on_v2 }.bind(prec, cur.as_shape().clone());
                    if cur_at_v1 { &mut *n_on_v1 } else { &mut *n_on_v2 }.bind(cur, prec.as_shape().clone());
                }
            }
        }
    };
    let mut prec = first.clone();
    wexp.next()?;
    while wexp.more() {
        occt_parallel::tick();
        let cur = wexp.current().clone();
        link(&prec, &cur);
        prec = cur;
        wexp.next()?;
    }
    link(&first, &prec);
    Ok(())
}

/// `BRepOffset_Tool::ExtentFace`: the larger face. `const_shapes`: edges that stay, and their images; `to_build`: edges
/// to be made again, and the face to meet there.
pub fn extent_face(
    f: &Face,
    const_shapes: &mut DataMapOfShapeShape,
    to_build: &mut DataMapOfShapeShape,
    side: State,
    tol_conf: f64,
) -> Result<Face> {
    let b = Builder;
    let mut build = DataMapOfShapeShape::new();
    let old = bt::surface(f).0;
    let (surface_change, ef) = enlarge_face(f, true, false, true, true, true, 1, -1., -1., -1., -1.)?;
    if let (Some(old), Some(new)) = (old, bt::surface(f).0) {
        // Edges made with a face beside this one have pcurves on its surface, too.
        if !Arc::ptr_eq(&old, &new) {
            for (_, x) in const_shapes.iter() {
                replace_surface_of_edges(x, &old, &new)?;
            }
        }
    }
    let mut nf = ef.empty_copied();
    nf.set_orientation(Orientation::Forward);

    if surface_change {
        // The pcurves of the edges go to the larger surface.
        let fforward = f.oriented(Orientation::Forward);
        let mut emap = IndexedMapOfShape::new();
        top_exp::map_shapes(&fforward, ShapeEnum::Edge, &mut emap);
        for ce in emap.iter() {
            let ce = as_edge(ce).oriented(Orientation::Forward);
            let (c2, mut first, mut last, _) = bt::curve_on_surface(&ce, &fforward);
            let Some(c2) = c2 else { continue };
            let ecs = const_shapes.seek(&ce).map(as_edge);
            if let Some(ecs) = &ecs {
                (first, last) = bt::range(ecs);
            }
            let tol = bt::tolerance_edge(&ce);
            if bt::is_closed_on_face(&ce, &fforward) {
                let c2r;
                (c2r, first, last, _) = bt::curve_on_surface(&ce.reversed(), &fforward);
                b.update_edge_pcurves_face(&ce, Some(c2.clone()), c2r.clone(), &ef, tol)?;
                if let Some(ecs) = &ecs {
                    b.update_edge_pcurves_face(ecs, Some(c2), c2r, &ef, bt::tolerance_edge(&ce))?;
                }
            } else {
                b.update_edge_pcurve_face(&ce, Some(c2.clone()), &ef, tol)?;
                if let Some(ecs) = &ecs {
                    b.update_edge_pcurve_face(ecs, Some(c2), &ef, bt::tolerance_edge(&ce))?;
                }
            }
            b.range(&ce, first, last, false)?;
            if let Some(ecs) = &ecs {
                b.range(ecs, first, last, false)?;
            }
        }
    }

    for w in Explorer::find(&f.oriented(Orientation::Forward), ShapeEnum::Wire) {
        let w = Wire::from_shape_unchecked(w);
        let mut mve = DataMapOfShapeListOfShape::new();
        let mut n_on_v1 = DataMapOfShapeShape::new();
        let mut n_on_v2 = DataMapOfShapeShape::new();
        map_vertex_edges(&w, &mut mve)?;
        build_neighbour(&w, f, &mut n_on_v1, &mut n_on_v2)?;
        let edges: Vec<Edge> =
            Explorer::find(&w.oriented(Orientation::Forward), ShapeEnum::Edge).map(|e| as_edge(&e)).collect();

        // The edges.
        let (mut l_int1, mut l_int2) = (Vec::new(), Vec::new());
        for e in &edges {
            if const_shapes.is_bound(e) {
                to_build.unbind(e);
            }
            if let Some(face) = to_build.seek(e).map(as_face) {
                let loe = [e.as_shape().clone()];
                if try_project(&face, &ef, &loe, &mut l_int2, &mut l_int1, side, tol_conf)? && !l_int1.is_empty() {
                    to_build.unbind(e);
                }
            }
        }
        for e in &edges {
            if const_shapes.is_bound(e) {
                to_build.unbind(e);
            }
            let Some(face) = to_build.seek(e).map(as_face) else { continue };
            let (_, stop_face) = enlarge_face(&face, false, false, true, true, true, 1, -1., -1., -1., -1.)?;
            let null_face = Face::default();
            inter_3d(&ef, &stop_face, &mut l_int1, &mut l_int2, side, e, &null_face, &null_face)?;
            // A plane that stays beside a cylinder that gets smaller has no intersection with it.
            if l_int1.is_empty() {
                continue;
            }
            if l_int1.len() > 1 {
                // Several edges: the intersection goes over a seam.
                select_edge(f, &ef, e, &mut l_int1)?;
            }
            let ne = as_edge(&l_int1[0]);
            if let Some(mut te) = ne.tshape().and_then(|t| t.edge_data_mut()) {
                te.tolerance *= 10.;
            }
            let same = ne.orientation() == e.orientation();
            let o = if same { Orientation::Forward } else { Orientation::Reversed };
            build.bind(e, ne.as_shape().oriented(o));
            for n_on_v in [&n_on_v1, &n_on_v2] {
                let beside = as_edge(n_on_v.find(e)?);
                if !to_build.is_bound(&beside) && !const_shapes.is_bound(&beside) && !build.is_bound(&beside) {
                    let ne = extent_edge(f, &ef, &beside)?;
                    build.bind(&beside, ne.as_shape().oriented(Orientation::Forward));
                }
            }
        }

        // The vertices.
        for e in &edges {
            let Some(be) = build.seek(e).map(as_edge) else { continue };
            let (v1, v2) = top_exp::vertices(e, false);
            let be_reversed = be.orientation() == Orientation::Reversed;
            let be_forward = be.orientation() == Orientation::Forward;
            for (ve, at_start) in [(&v1, true), (&v2, false)] {
                let beside = as_edge(if at_start { n_on_v1.find(e)? } else { n_on_v2.find(e)? });
                // The orientation of the vertex on the new edge.
                let oriented = |v: &Vertex| {
                    let forward = at_start != be_reversed;
                    v.oriented(if forward { Orientation::Forward } else { Orientation::Reversed })
                };
                let v = match build.seek(&beside).map(as_edge) {
                    Some(b_beside) if to_build.is_bound(e) || to_build.is_bound(&beside) => {
                        if e.is_same(&beside) {
                            if at_start {
                                top_exp::first_vertex(&be, false)
                            } else {
                                top_exp::last_vertex(&be, false)
                            }
                        } else if let Some(v) = build.seek(ve).map(as_vertex) {
                            if mve.find(ve)?.len() > 2 {
                                let v = oriented(&v);
                                project_vertex_on_edge(&v, &be, tol_conf)?;
                                v
                            } else {
                                v
                            }
                        } else {
                            let mut lv = Vec::new();
                            inter2d(&ef, &be, &b_beside, &mut lv, precision::confusion())?;
                            let end = if at_start == be_forward { lv.first() } else { lv.last() };
                            let Some(v) = end else { return Ok(nf) };
                            as_vertex(v)
                        }
                    }
                    _ => {
                        let v = oriented(&const_shapes.seek(ve).map_or(ve.clone(), as_vertex));
                        if !try_parameter(e, &v, &be, tol_conf)? {
                            project_vertex_on_edge(&v, &be, tol_conf)?;
                        }
                        v
                    }
                };
                const_shapes.bind(ve, v.as_shape().clone());
                build.bind(ve, v.into_shape());
            }
        }

        // The wire.
        let eps = precision::confusion();
        let nw = b.make_wire();
        for e in &edges {
            let (v1, v2) = top_exp::vertices(e, false);
            let mut ne;
            if let Some(be) = build.seek(e).map(as_edge) {
                let (first, last) = bt::range(&be);
                let or_forward = be.orientation() == Orientation::Forward;
                let nv1 = as_vertex(const_shapes.find(&v1)?);
                let nv2 = as_vertex(const_shapes.find(&v2)?);
                let internal = Orientation::Internal;
                let mut u1 = bt::parameter(&nv1.oriented(internal), &be.oriented(internal))?;
                let mut u2 = bt::parameter(&nv2.oriented(internal), &be.oriented(Orientation::Forward))?;
                // A copy, to get rid of the vertices that the edge has already.
                ne = be.empty_copied().oriented(Orientation::Forward);
                // From the first vertex to the last, or the other way round.
                let along;
                if nv1.is_same(&nv2) {
                    along = or_forward;
                    (u1, u2) = if or_forward { (first, last) } else { (last, first) };
                    if or_forward && u1 > u2 {
                        if (u1 - last).abs() < eps {
                            u1 = first;
                        }
                        if (u2 - first).abs() < eps {
                            u2 = last;
                        }
                    } else if !or_forward && u2 > u1 {
                        if (u2 - last).abs() < eps {
                            u2 = first;
                        }
                        if (u1 - first).abs() < eps {
                            u1 = last;
                        }
                    }
                } else {
                    along = if or_forward { u1 <= u2 } else { u2 > u1 };
                }
                let (start, end, from, to) = if along { (&nv1, &nv2, u1, u2) } else { (&nv2, &nv1, u2, u1) };
                b.add(&ne, &start.oriented(Orientation::Forward))?;
                b.add(&ne, &end.oriented(Orientation::Reversed))?;
                b.range(&ne, from, to, false)?;
                if or_forward || along {
                    const_shapes.bind(e, ne.as_shape().clone());
                    ne.set_orientation(e.orientation());
                } else {
                    const_shapes.bind(e, ne.as_shape().oriented(Orientation::Reversed));
                    ne.set_orientation(e.orientation().reverse());
                }
                build.unbind(e);
            } else if let Some(c) = const_shapes.seek(e).map(as_edge) {
                ne = c;
                build_pcurves(&ne, &nf)?;
                let reversed = ne.orientation() == Orientation::Reversed;
                ne.set_orientation(if reversed { e.orientation().reverse() } else { e.orientation() });
            } else {
                ne = e.clone();
                const_shapes.bind(e, ne.as_shape().oriented(Orientation::Forward));
            }
            b.add(&nw, &ne)?;
        }
        b.add(&nf, &nw.oriented(w.orientation()))?;
    }
    nf.set_orientation(f.orientation());
    occt_brepbuilder::tools::update(&nf);
    Ok(nf)
}

/// `BRepOffset_Tool::Deboucle3D`: the shape without the shells that have free borders which are not in `boundary`. Null
/// when nothing stays.
pub fn deboucle_3d(s: &Shape, boundary: &MapOfShape) -> Result<Shape> {
    if s.is_null() {
        return Err(NullObject("BRepOffset_Tool::Deboucle3D"));
    }
    match s.shape_type() {
        ShapeEnum::Shell => {
            let mut map = IndexedDataMapOfShapeListOfShape::new();
            top_exp::map_shapes_and_ancestors(s, ShapeEnum::Edge, ShapeEnum::Face, &mut map);
            for (an_edge, a_lf) in map.iter() {
                if a_lf.len() >= 2 {
                    continue;
                }
                if an_edge.orientation() == Orientation::Internal {
                    let a_face = a_lf.first().ok_or(NoSuchObject("BRepOffset_Tool::Deboucle3D"))?;
                    if a_face.orientation() != Orientation::Internal {
                        continue;
                    }
                }
                if !boundary.contains(an_edge) && !bt::degenerated(&as_edge(an_edge)) {
                    return Ok(Shape::default());
                }
            }
            Ok(s.clone())
        }
        ShapeEnum::Compound | ShapeEnum::Solid => {
            let ss = if s.shape_type() == ShapeEnum::Compound {
                Builder.make_compound().into_shape()
            } else {
                Builder.make_solid().into_shape()
            };
            let mut nb_sub = 0;
            for cur_s in Iterator::of(s) {
                let sub_shape = deboucle_3d(&cur_s, boundary)?;
                if !sub_shape.is_null() {
                    Builder.add(&ss, &sub_shape)?;
                    nb_sub += 1;
                }
            }
            Ok(if nb_sub == 0 { Shape::default() } else { ss })
        }
        _ => Ok(Shape::default()),
    }
}

/// `IsInOut`: whether all points of the pcurve have the state.
pub fn is_in_out(fc: &FClass2d, ac: &Geom2dAdaptorCurve, s: State) -> Result<bool> {
    let def = 100. * precision::confusion();
    let qu = QuasiUniformDeflection::new_all(&Curve2dAdaptor::Geom(ac.clone()), def, Continuity::C1)?;
    for i in 1..=qu.nb_points()? {
        if fc.perform(&ac.value(qu.parameter(i)?)?, true)? != s {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `BRepOffset_Tool::CorrectOrientation`: a new edge that lies outside the face it was made from turns round, when the
/// offset goes outwards.
pub fn correct_orientation(
    si: &Shape,
    new_edges: &IndexedMapOfShape,
    as_des: &HAsDes,
    init_offset: &mut Image,
    offset: f64,
) -> Result<()> {
    for fi in Explorer::find(si, ShapeEnum::Face) {
        for of in init_offset.image(&fi) {
            let mut loe = as_des.descendant(&of);
            if !loe.iter().any(|oe| new_edges.contains(oe)) {
                continue;
            }
            let fc = FClass2d::new(&as_face(&fi).oriented(Orientation::Forward), precision::confusion())?;
            for oe in loe.iter_mut() {
                if !new_edges.contains(oe) {
                    continue;
                }
                let (co2d, f, l) = pcurve_of(&as_edge(oe), &as_face(&of))?;
                let ac = Geom2dAdaptorCurve::with_bounds(&co2d, f, l)?;
                if offset > 0. && is_in_out(&fc, &ac, State::Out)? {
                    oe.reverse();
                }
            }
            as_des.set_descendant(&of, loe);
        }
    }
    Ok(())
}

/// `BRepOffset_Tool::CheckPlanesNormals`: whether both faces are planes that look in one direction. C++ default:
/// `the_tol_ang` = 1.0e-8.
pub fn check_planes_normals(the_face1: &Face, the_face2: &Face, the_tol_ang: f64) -> Result<bool> {
    let bas1 = BRepAdaptorSurface::new(the_face1, false)?;
    let bas2 = BRepAdaptorSurface::new(the_face2, false)?;
    if bas1.get_type() != SurfaceType::Plane || bas2.get_type() != SurfaceType::Plane {
        return Ok(false);
    }
    let normal = |bas: &BRepAdaptorSurface, f: &Face| -> Result<occt_gp::Dir> {
        let dn = *bas.plane()?.position().direction();
        Ok(if f.orientation() == Orientation::Reversed { dn.reversed() } else { dn })
    };
    Ok(normal(&bas1, the_face1)?.angle(&normal(&bas2, the_face2)?) < the_tol_ang)
}

/// `PerformPlanes`: the line where two planes meet, as an edge with vertices at its ends.
pub fn perform_planes(
    the_face1: &Face,
    the_face2: &Face,
    the_side: State,
    the_l1: &mut Vec<Shape>,
    the_l2: &mut Vec<Shape>,
) -> Result<()> {
    the_l1.clear();
    the_l2.clear();
    let mut ff = FaceFace::new();
    ff.set_as_occt(true);
    ff.set_parameters(true, true, true, precision::confusion());
    ff.perform(the_face1, the_face2, &mut Context::new())?;
    if !ff.is_done() {
        return Ok(());
    }
    // Two planes have one line at most.
    let Some(ic) = ff.lines()?.first() else { return Ok(()) };
    let b = Builder;
    let tol = ic.tolerance();
    let e = b.make_edge(ic.curve().cloned(), tol);
    let (tf, tl, pf, pl) = ic.bounds()?.ok_or(Domain("IntTools_Curve::Bounds"))?;
    b.add(&e, &b.make_vertex(&pf, tol))?;
    b.add(&e, &b.make_vertex(&pl, tol).oriented(Orientation::Reversed))?;
    b.update_edge_pcurve_face(&e, ic.first_curve2d().cloned(), the_face1, tol)?;
    b.update_edge_pcurve_face(&e, ic.second_curve2d().cloned(), the_face2, tol)?;
    b.range(&e, tf, tl, false)?;

    let (o1, o2) = on_side(orient_section(&e, the_face1, the_face2)?, the_side);
    brep_lib::same_parameter_shape(&e, precision::confusion(), true)?;
    the_l1.push(e.as_shape().oriented(o1));
    the_l2.push(e.as_shape().oriented(o2));
    Ok(())
}

/// `IsInf`: whether the value is close to `THE_INFINI`.
pub fn is_inf(the_val: f64) -> bool {
    the_val > THE_INFINI * 0.9
}

/// `UpdateVertexTolerances`: the tolerance of each vertex reaches the ends of its edges, in space and on the face.
pub fn update_vertex_tolerances(the_face: &Face) -> Result<()> {
    let mut ve_map = IndexedDataMapOfShapeListOfShape::new();
    top_exp::map_shapes_and_ancestors(the_face, ShapeEnum::Vertex, ShapeEnum::Edge, &mut ve_map);
    for (a_vertex, elist) in ve_map.iter() {
        let a_vertex = as_vertex(a_vertex);
        let pnt_vtx = bt::try_pnt(&a_vertex)?;
        for an_edge in elist {
            let an_edge = as_edge(an_edge);
            let (v1, v2) = top_exp::vertices(&an_edge, false);
            let (fpar, lpar) = bt::range(&an_edge);
            let param = if v1.is_same(&a_vertex) { fpar } else { lpar };
            let reach = |c: &BRepAdaptorCurve| -> Result<()> {
                Builder.update_vertex_tol(&a_vertex, pnt_vtx.distance(&c.d0(param)?))?;
                if v1.is_same(&v2) {
                    Builder.update_vertex_tol(&a_vertex, pnt_vtx.distance(&c.d0(lpar)?))?;
                }
                Ok(())
            };
            if !bt::degenerated(&an_edge) {
                reach(&BRepAdaptorCurve::new(&an_edge)?)?;
            }
            reach(&BRepAdaptorCurve::on_face(&an_edge, the_face)?)?;
        }
    }
    Ok(())
}
