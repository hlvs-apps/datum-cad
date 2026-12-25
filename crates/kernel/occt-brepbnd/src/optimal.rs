// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBndLib::AddOptimal (BRepBndLib.cxx): the tight box of a shape. Faces that can stick out no farther than their
//! edges are boxed by the edges. For the others the extreme points of the surface over the exact range of its
//! parameters count, unless such a point lies outside the outline of the face.

use crate::error::Result;
use occt_bnd::brep_bnd_lib::{min_max, polygon_of_edge};
use occt_bnd::geom_bnd_lib::add_curve_optimal;
use occt_bnd::geom_bnd_lib2d::add_curve2d_optimal_range;
use occt_bnd::geom_bnd_surface::{add_surface_optimal, add_surface_optimal_range};
use occt_bnd::{BndBox, BndBox2d};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, CurveAdaptor, SurfaceAdaptor};
use occt_classify::fclass2d::FClass2d;
use occt_extrema2::ext_ss::ExtSS;
use occt_geom::geom2d::GeomCurve2d;
use occt_geom::{CurveType, Geom2dAdaptorCurve, GeomAdaptorSurface, GeomSurface, Plane, Surface, SurfaceType};
use occt_gp::{elclib, elslib, gp, precision, Ax3, Dir, Pln, Pnt, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Explorer, Face, Orientation, Shape, ShapeEnum, State, Vertex};
use std::sync::Arc;

/// std::max
fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}
/// std::min
fn min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// UMin, UMax, VMin, VMax.
type Part = [f64; 4];

fn each<'a>(s: &'a Shape, find: ShapeEnum, avoid: ShapeEnum) -> impl Iterator<Item = Shape> + 'a {
    let mut ex = Explorer::new(s, find, avoid);
    std::iter::from_fn(move || {
        let found = ex.more().then(|| ex.current().clone())?;
        ex.next();
        Some(found)
    })
}

/// B.Update with what Get gives: the enlargement of a part does not enlarge the whole box.
fn update(b: &mut BndBox, part: &BndBox) -> Result<()> {
    if !part.is_void() {
        let (x0, y0, z0, x1, y1, z1) = part.get()?;
        b.update(x0, y0, z0, x1, y1, z1);
    }
    Ok(())
}

/// BRepBndLib::AddOptimal(S, B, useTriangulation, useShapeTolerance)
pub fn add_optimal(s: &Shape, b: &mut BndBox, use_triangulation: bool, use_shape_tolerance: bool) -> Result<()> {
    let given = |tolerance: f64| if use_shape_tolerance { tolerance } else { 0. };
    for f in each(s, ShapeEnum::Face, ShapeEnum::Shape) {
        let f = Face::from_shape_unchecked(f);
        let mut own = BndBox::new();
        if !(use_triangulation && add_triangulation(&f, &mut own)) {
            if bt::surface(&f).0.is_none() {
                continue;
            }
            add_face(&f, given(bt::tolerance_face(&f)), &given, &mut own)?;
        }
        update(b, &own)?;
    }
    for e in each(s, ShapeEnum::Edge, ShapeEnum::Face) {
        let e = Edge::from_shape_unchecked(e);
        let tolerance = given(bt::tolerance_edge(&e));
        let mut own = BndBox::new();
        if let Some((points, deflection)) = use_triangulation.then(|| polygon_of_edge(&e)).flatten() {
            points.iter().for_each(|p| own.add_pnt(p));
            own.enlarge(deflection + tolerance);
        } else if bt::is_geometric_edge(&e) {
            add_curve_optimal(&CurveAdaptor::from(BRepAdaptorCurve::new(&e)?), tolerance, &mut own)?;
        }
        update(b, &own)?;
    }
    for v in each(s, ShapeEnum::Vertex, ShapeEnum::Edge) {
        let v = Vertex::from_shape_unchecked(v);
        let mut own = BndBox::new();
        own.add_pnt(&bt::pnt(&v));
        own.enlarge(given(bt::tolerance_vertex(&v)));
        update(b, &own)?;
    }
    Ok(())
}

/// The box of the mesh of a face, enlarged by its deflection. False where it has none.
fn add_triangulation(f: &Face, b: &mut BndBox) -> bool {
    let (Some(t), l) = bt::triangulation(f) else { return false };
    let t = t.read();
    let found = min_max(&t, b, l.transformation(), false);
    if found {
        b.enlarge(t.deflection + bt::tolerance_face(f));
    }
    found
}

fn add_face(f: &Face, tolerance: f64, given: &impl Fn(f64) -> f64, own: &mut BndBox) -> Result<()> {
    let bs = BRepAdaptorSurface::new(f, false)?.to_surface();
    if can_use_edges(&bs)? {
        if each(f.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape).next().is_none() {
            add_surface_optimal(&BRepAdaptorSurface::new(f, true)?.to_surface(), tolerance, own)?;
        } else {
            add_edges(f, given, own)?;
        }
        return Ok(());
    }
    let (part, is_natural_restriction) = find_exact_uv_bounds(f, tolerance)?;
    let [u1, u2, v1, v2] = part;
    add_surface_optimal_range(&bs, u1, u2, v1, v2, tolerance, own)?;
    if !is_natural_restriction {
        let mut edges = BndBox::new();
        add_edges(f, given, &mut edges)?;
        adjust_face_box(f, &bs, part, own, &edges, tolerance)?;
    }
    Ok(())
}

/// The tight boxes of the edges of a face.
fn add_edges(f: &Face, given: &impl Fn(f64) -> f64, b: &mut BndBox) -> Result<()> {
    for e in each(f.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape) {
        let e = Edge::from_shape_unchecked(e);
        if bt::degenerated(&e) || !bt::is_geometric_edge(&e) {
            continue;
        }
        let mut own = BndBox::new();
        add_curve_optimal(&CurveAdaptor::from(BRepAdaptorCurve::new(&e)?), given(bt::tolerance_edge(&e)), &mut own)?;
        b.add(&own);
    }
    Ok(())
}

/// CanUseEdges: whether a face on this surface sticks out no farther than its edges.
fn can_use_edges(s: &SurfaceAdaptor) -> Result<bool> {
    Ok(match s.get_type()? {
        SurfaceType::Plane | SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::SurfaceOfExtrusion => true,
        SurfaceType::SurfaceOfRevolution => s.basis_curve()?.get_type() == CurveType::Line,
        SurfaceType::OffsetSurface => can_use_edges(&s.basis_surface()?)?,
        SurfaceType::BSplineSurface => {
            let b = s.bspline()?;
            (b.u_degree() == 1 && b.nb_u_knots() == 2) || (b.v_degree() == 1 && b.nb_v_knots() == 2)
        }
        SurfaceType::BezierSurface => {
            let b = s.bezier()?;
            b.u_degree() == 1 || b.v_degree() == 1
        }
        _ => false,
    })
}

/// FindExactUVBounds: the range of the parameters of a face, and whether it is the whole surface.
fn find_exact_uv_bounds(f: &Face, tol: f64) -> Result<(Part, bool)> {
    let mut forward = f.clone();
    forward.set_orientation(Orientation::Forward);
    let s = BRepAdaptorSurface::new(&forward, false)?.to_surface();
    let whole = [s.first_u_parameter(), s.last_u_parameter(), s.first_v_parameter(), s.last_v_parameter()];
    let tol_u = max(s.u_resolution(tol)?, precision::p_confusion());
    let tol_v = max(s.v_resolution(tol)?, precision::p_confusion());
    if bt::natural_restriction(&forward) || is_bounded_by_isolines(&forward, &s, whole, tol_u, tol_v)? {
        return Ok((whole, true));
    }

    let mut b = BndBox2d::new();
    for e in each(forward.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape) {
        let (Some(c), t1, t2, _) = bt::curve_on_surface(&Edge::from_shape_unchecked(e), &forward) else { continue };
        add_curve2d_optimal_range(&Geom2dAdaptorCurve::new(&c)?, t1, t2, max(tol_u, tol_v), &mut b)?;
    }
    let [mut u1, mut u2, mut v1, mut v2] = whole;
    if !b.is_void() {
        (u1, v1, u2, v2) = b.get()?;
    }
    if let (Some(s), _) = bt::surface(f) {
        let (umin, umax, vmin, vmax) = s.bounds();
        (u1, u2) = within(u1, u2, umin, umax, s.is_u_periodic().then(|| s.u_period()).transpose()?);
        (v1, v2) = within(v1, v2, vmin, vmax, s.is_v_periodic().then(|| s.v_period()).transpose()?);
    }
    Ok(([u1, u2, v1, v2], false))
}

/// A range inside the bounds of the surface, or no longer than its period.
fn within(a: f64, b: f64, lower: f64, upper: f64, period: Option<f64>) -> (f64, f64) {
    match period {
        None => (max(lower, a), min(upper, b)),
        Some(p) if b - a > p => {
            let delta = b - a - p;
            (a + delta / 2., b - delta / 2.)
        }
        Some(_) => (a, b),
    }
}

/// Whether the outline is two isolines each way, on the bounds of the surface.
fn is_bounded_by_isolines(f: &Face, s: &SurfaceAdaptor, [umin, umax, vmin, vmax]: Part, tol_u: f64, tol_v: f64) -> Result<bool> {
    let (is_u_periodic, is_v_periodic) = (s.is_u_periodic()?, s.is_v_periodic()?);
    let (mut nu, mut nv) = (0, 0);
    for (i, e) in each(f.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape).enumerate() {
        if i >= 4 {
            break;
        }
        let (Some(c), t1, t2, _) = bt::curve_on_surface(&Edge::from_shape_unchecked(e), f) else { break };
        let d = c.d1((t1 + t2) / 2.)?;
        let square = d.d1.square_magnitude();
        if square < gp::resolution() {
            break;
        }
        let length = square.sqrt();
        let (mut u, mut v) = (d.p.x(), d.p.y());
        if is_u_periodic {
            u = elclib::in_period(u, umin, umax);
        }
        if is_v_periodic {
            v = elclib::in_period(v, vmin, vmax);
        }
        // How much of the direction goes along the isoline.
        let (count, along) = if (u - umin).abs() <= tol_u || (u - umax).abs() <= tol_u {
            (&mut nu, d.d1.y() / length)
        } else if (v - vmin).abs() <= tol_v || (v - vmax).abs() <= tol_v {
            (&mut nv, d.d1.x() / length)
        } else {
            break;
        };
        if 1. - along.abs() > precision::p_confusion() {
            break;
        }
        *count += 1;
        if *count > 2 {
            break;
        }
    }
    Ok(nu == 2 && nv == 2)
}

/// IsModifySize: whether the point of the face nearest to a side of its box lies outside the outline.
fn is_modify_size(s: &SurfaceAdaptor, side: &Pln, corner: &Pnt, part: Part, classifier: &FClass2d, tol_u: f64, tol_v: f64) -> Result<bool> {
    let (u, v) = elslib::plane_parameters(side.position(), corner);
    let range = |x: f64| if 0. > x { (x, 0.) } else { (0., x) };
    let ((u1, u2), (v1, v2)) = (range(u), range(v));
    let plane = Arc::new(Surface::Plane(Plane::from_pln(side)));
    let plane = SurfaceAdaptor::Geom(GeomAdaptorSurface::with_bounds(&plane, u1, u2, v1, v2, 0., 0.)?);
    let extrema = ExtSS::with_ranges(&plane, s, [u1, u2, v1, v2], part, tol_u, tol_v)?;
    if !extrema.is_done() {
        return Ok(false);
    }
    let nb = extrema.nb_ext()?;
    if nb == 0 {
        return Ok(true);
    }
    let mut nearest = None;
    let mut d_min = f64::MAX;
    for i in 1..=nb {
        let d = extrema.square_distance(i)?;
        if d < d_min {
            nearest = Some(i);
            d_min = d;
        }
    }
    let Some(i) = nearest else { return Ok(false) };
    let (u, v) = extrema.points(i)?.1.parameter();
    Ok(classifier.perform(&Pnt2d::new(u, v), true)? != State::In)
}

/// AdjustFaceBox: a side of the box of the surface goes back to the edges where the surface sticks out beyond them only
/// outside the outline.
fn adjust_face_box(f: &Face, s: &SurfaceAdaptor, part: Part, face_box: &mut BndBox, edge_box: &BndBox, tol: f64) -> Result<()> {
    if edge_box.is_void() {
        return Ok(());
    }
    if face_box.is_void() {
        *face_box = *edge_box;
        return Ok(());
    }
    let (x0, y0, z0, x1, y1, z1) = face_box.get()?;
    let (mut lo, mut hi) = ([x0, y0, z0], [x1, y1, z1]);
    let (x0, y0, z0, x1, y1, z1) = edge_box.get()?;
    let (edge_lo, edge_hi) = ([x0, y0, z0], [x1, y1, z1]);
    let tol_u = max(s.u_resolution(tol)?, precision::p_confusion());
    let tol_v = max(s.v_resolution(tol)?, precision::p_confusion());
    let classifier = FClass2d::new(f, max(tol_u, tol_v))?;
    let point = |c: [f64; 3]| Pnt::new(c[0], c[1], c[2]);
    let mut is_modified = false;
    for k in 0..3 {
        let axis = [Dir::DX, Dir::DY, Dir::DZ][k];
        let look = |from: [f64; 3], mut corner: [f64; 3]| {
            corner[k] = from[k];
            let side = Pln::new(Ax3::from_pnt_dir(point(from), axis));
            is_modify_size(s, &side, &point(corner), part, &classifier, tol_u, tol_v)
        };
        if edge_lo[k] > lo[k] && look(lo, hi)? {
            lo[k] = edge_lo[k];
            is_modified = true;
        }
        if edge_hi[k] < hi[k] && look(hi, lo)? {
            hi[k] = edge_hi[k];
            is_modified = true;
        }
    }
    if is_modified {
        face_box.set_void();
        face_box.update(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
    }
    Ok(())
}
