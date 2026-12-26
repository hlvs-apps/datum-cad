// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBndLib::AddOptimal (BRepBndLib.cxx): the tight box of a shape. Faces that can stick out no farther than their
//! edges are boxed by the edges. For the others the extreme points of the surface over the exact range of its
//! parameters count, unless such a point lies outside the outline of the face.

use crate::error::Result;
use occt_bnd::brep_bnd_lib::{min_max, polygon_of_edge};
use occt_bnd::geom_bnd_lib::add_curve_optimal;
use occt_bnd::geom_bnd_lib2d::add_curve2d_optimal_range;
use occt_bnd::geom_bnd_surface::{add_surface_optimal, add_surface_optimal_range, coordinates, peaks, surface_behind, Part};
use occt_bnd::optimal::SurfacePeaks;
use occt_bnd::{BndBox, BndBox2d};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, CurveAdaptor, SurfaceAdaptor};
use occt_classify::fclass2d::FClass2d;
use occt_geom::geom2d::{Curve2d, GeomCurve2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve, GeomAdaptorSurface, GeomSurface, SurfaceType};
use occt_gp::{elclib, gp, precision, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Explorer, Face, Orientation, Shape, ShapeEnum, State, Vertex};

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
        // Its triangles are all that a face without a surface has. BRepBndLib::Add takes them in any case, OCCT's
        // AddOptimal leaves the face out where it was told to use no triangles.
        let is_free = bt::surface(&f).0.is_none();
        if !((use_triangulation || is_free) && add_triangulation(&f, &mut own)) {
            if is_free {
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
    let UvBounds { part: [u1, u2, v1, v2], outline } = find_exact_uv_bounds(f, tolerance)?;
    add_surface_optimal_range(&bs, u1, u2, v1, v2, tolerance, own)?;
    if let Some(outline) = outline {
        let mut edges = BndBox::new();
        add_edges(f, given, &mut edges)?;
        adjust_face_box(f, &bs, outline, own, &edges, tolerance)?;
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

/// CanUseEdges: whether a face on this surface sticks out no farther than its edges. It does not where a straight line in
/// the surface goes through every point. OCCT takes an offset surface for one if its basis is one; but only the offset of
/// a plane, a cylinder, a cone or a drawn curve has such lines again.
pub(crate) fn can_use_edges(s: &SurfaceAdaptor) -> Result<bool> {
    Ok(match s.get_type()? {
        SurfaceType::Plane | SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::SurfaceOfExtrusion => true,
        SurfaceType::SurfaceOfRevolution => s.basis_curve()?.get_type() == CurveType::Line,
        SurfaceType::OffsetSurface => has_straight_offsets(&s.basis_surface()?)?,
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

fn has_straight_offsets(s: &SurfaceAdaptor) -> Result<bool> {
    Ok(match s.get_type()? {
        SurfaceType::Plane | SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::SurfaceOfExtrusion => true,
        SurfaceType::OffsetSurface => has_straight_offsets(&s.basis_surface()?)?,
        _ => false,
    })
}

/// What FindExactUVBounds says about a face.
struct UvBounds {
    /// The range of the parameters, inside the bounds of the surface.
    part: Part,
    /// None when the face is the whole surface.
    outline: Option<Outline>,
}

/// Where the outline of a face lies.
struct Outline {
    range: Part,
    /// Whether it goes farther than the bounds of the surface.
    goes_beyond: bool,
}

/// FindExactUVBounds.
fn find_exact_uv_bounds(f: &Face, tol: f64) -> Result<UvBounds> {
    let mut forward = f.clone();
    forward.set_orientation(Orientation::Forward);
    let s = BRepAdaptorSurface::new(&forward, false)?.to_surface();
    let whole = [s.first_u_parameter(), s.last_u_parameter(), s.first_v_parameter(), s.last_v_parameter()];
    let tol_u = max(s.u_resolution(tol)?, precision::p_confusion());
    let tol_v = max(s.v_resolution(tol)?, precision::p_confusion());
    if bt::natural_restriction(&forward) || is_bounded_by_isolines(&forward, &s, whole, tol_u, tol_v)? {
        return Ok(UvBounds { part: whole, outline: None });
    }

    let widened = max(tol_u, tol_v);
    let mut b = BndBox2d::new();
    for e in each(forward.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape) {
        let (Some(c), t1, t2, _) = bt::curve_on_surface(&Edge::from_shape_unchecked(e), &forward) else { continue };
        add_curve2d_optimal_range(&Geom2dAdaptorCurve::new(&c)?, t1, t2, widened, &mut b)?;
    }
    let [mut u1, mut u2, mut v1, mut v2] = whole;
    if !b.is_void() {
        (u1, v1, u2, v2) = b.get()?;
    }
    let mut goes_beyond = false;
    let mut range = whole;
    if let (Some(s), _) = bt::surface(f) {
        let (umin, umax, vmin, vmax) = s.bounds();
        let (u, v) = ([umin, umax], [vmin, vmax]);
        for (first, [a, b], bounds, period) in [
            (0, [u1, u2], u, s.is_u_periodic().then(|| s.u_period()).transpose()?),
            (2, [v1, v2], v, s.is_v_periodic().then(|| s.v_period()).transpose()?),
        ] {
            let inside = within([a, b], bounds, period);
            // The outline itself, without its tolerance.
            let own = [a + widened, b - widened];
            let far = 1e-4 * (bounds[1] - bounds[0]);
            let is_far = period.is_none() && (own[0] < bounds[0] - far || own[1] > bounds[1] + far);
            goes_beyond |= is_far;
            let [a, b] = if is_far { [min(own[0], inside[0]), max(own[1], inside[1])] } else { inside };
            (range[first], range[first + 1]) = (a, b);
            if first == 0 {
                (u1, u2) = (inside[0], inside[1]);
            } else {
                (v1, v2) = (inside[0], inside[1]);
            }
        }
    }
    Ok(UvBounds { part: [u1, u2, v1, v2], outline: Some(Outline { range, goes_beyond }) })
}

/// A range inside the bounds of the surface, or no longer than its period.
fn within([a, b]: [f64; 2], [lower, upper]: [f64; 2], period: Option<f64>) -> [f64; 2] {
    match period {
        None => [max(lower, a), min(upper, b)],
        Some(p) if b - a > p => {
            let delta = b - a - p;
            [a + delta / 2., b - delta / 2.]
        }
        Some(_) => [a, b],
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

/// AdjustFaceBox: where the surface sticks out beyond the edges, but outside the outline, a side of its box goes back to
/// the edges, or to the farthest place inside the outline that sticks out.
///
/// OCCT looks for the point of the surface nearest to the side (Extrema_ExtSS) and asks where that one lies. Where there
/// is none near the side it gets the one at the other end and leaves the side where it is; and where the nearest one is
/// outside, it goes back to the edges though another may be inside.
///
/// An outline that goes farther than the bounds of its surface says where the face is, and the surface goes on there. The
/// box of the surface ends at the bounds; then every side is looked at.
fn adjust_face_box(f: &Face, s: &SurfaceAdaptor, outline: Outline, face_box: &mut BndBox, edge_box: &BndBox, tol: f64) -> Result<()> {
    if edge_box.is_void() {
        return Ok(());
    }
    if face_box.is_void() {
        *face_box = *edge_box;
        return Ok(());
    }
    let corners = |b: &BndBox| b.get().map(|(x0, y0, z0, x1, y1, z1)| [[x0, y0, z0], [x1, y1, z1]]);
    let (mut sides, edges) = (corners(face_box)?, corners(edge_box)?);
    let gap = max(tol, precision::confusion());
    let mut inside: Option<Inside> = None;
    let mut is_modified = false;
    for (end, k) in (0..3).flat_map(|k| [(0, k), (1, k)]) {
        // How far out the sides are: the least coordinates with the other sign.
        let sign = if end == 0 { -1. } else { 1. };
        let (top, edge) = (sign * sides[end][k], sign * edges[end][k]);
        if !outline.goes_beyond && top <= edge {
            continue;
        }
        let inside = match &mut inside {
            Some(i) => i,
            None => inside.insert(Inside::new(f, s, outline.range, tol)?),
        };
        let found = inside.farthest(k, sign, edge - gap)?;
        let reached = found.map_or(edge, |place| max(edge, place + gap));
        // The place that made the side, found a second time, gives other last digits.
        if found.is_none() || (top - reached).abs() > gap {
            sides[end][k] = sign * reached;
            is_modified = true;
        }
    }
    if is_modified {
        let [lo, hi] = sides;
        face_box.set_void();
        face_box.update(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
    }
    Ok(())
}

/// The surface of a face inside its outline.
struct Inside {
    outline: FClass2d,
    surface: GeomAdaptorSurface,
    peaks: SurfacePeaks,
}

impl Inside {
    fn new(f: &Face, s: &SurfaceAdaptor, range: Part, tol: f64) -> Result<Self> {
        let tol_u = max(s.u_resolution(tol)?, precision::p_confusion());
        let tol_v = max(s.v_resolution(tol)?, precision::p_confusion());
        let outline = FClass2d::new(f, max(tol_u, tol_v))?;
        let surface = surface_behind(s)?;
        let lines = polygons_of(f)?;
        let period = if s.is_u_periodic()? { s.u_period()? } else { 0. };
        let peaks = peaks(&surface, range, |us, vs| points_inside(&lines, us, vs, period))?;
        Ok(Inside { outline, surface, peaks })
    }

    /// How far out the places inside the outline are that are farther out than those around them, along a coordinate
    /// with a sign. None where none is farther out than `beyond`.
    fn farthest(&self, coordinate: usize, sign: f64, beyond: f64) -> Result<Option<f64>> {
        let value = |u: f64, v: f64| Ok(coordinates(&self.surface.d0(u, v)?));
        let is_inside = |u: f64, v: f64| -> Result<bool> { Ok(self.outline.perform(&Pnt2d::new(u, v), true)? == State::In) };
        self.peaks.farthest(value, coordinate, sign, beyond, is_inside)
    }
}

/// The curves of the edges on the face as polygons.
fn polygons_of(f: &Face) -> Result<Vec<Vec<Pnt2d>>> {
    const POINTS: i32 = 200;
    let mut lines = Vec::new();
    for e in each(f.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape) {
        let (Some(c), t1, t2, _) = bt::curve_on_surface(&Edge::from_shape_unchecked(e), f) else { continue };
        let last = if matches!(&*c, Curve2d::Line(_)) { 1 } else { POINTS };
        let at = |i: i32| c.value(t1 + (t2 - t1) * f64::from(i) / f64::from(last));
        lines.push((0..=last).map(at).collect::<std::result::Result<Vec<_>, _>>()?);
    }
    Ok(lines)
}

/// Which points of a grid of parameters, all V of the first U first, lie inside the polygons together, or a period to the
/// left or right of a place inside: those with an odd number of lines beside them.
fn points_inside(lines: &[Vec<Pnt2d>], us: &[f64], vs: &[f64], period: f64) -> Vec<bool> {
    let mut crossed: Vec<Vec<f64>> = vec![Vec::new(); vs.len()];
    for (p, q) in lines.iter().flat_map(|l| l.windows(2)).map(|s| (s[0], s[1])) {
        let (low, high) = (min(p.y(), q.y()), max(p.y(), q.y()));
        let rows = vs.partition_point(|v| *v < low)..vs.partition_point(|v| *v < high);
        for row in rows {
            crossed[row].push(p.x() + (q.x() - p.x()) * (vs[row] - p.y()) / (q.y() - p.y()));
        }
    }
    crossed.iter_mut().for_each(|c| c.sort_by(f64::total_cmp));
    let is_odd = |row: usize, u: f64| crossed[row].partition_point(|x| *x < u) % 2 == 1;
    let is_inside = |u: f64, row: usize| is_odd(row, u) || (period > 0. && (is_odd(row, u - period) || is_odd(row, u + period)));
    us.iter().flat_map(|u| (0..vs.len()).map(|row| is_inside(*u, row))).collect()
}
