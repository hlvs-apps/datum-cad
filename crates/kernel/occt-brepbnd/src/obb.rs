// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBndLib::AddOBB (BRepBndLib_1.cxx): a turned box round a shape. Shapes of planes and straight lines, and meshed
//! ones, are boxed by their points (Bnd_OBB::ReBuild); the others along their axes of inertia.

use crate::error::Result;
use crate::optimal::add_optimal;
use occt_bnd::brep_bnd_lib::add;
use occt_bnd::{BndBox, BndObb};
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface, CurveAdaptor, SurfaceAdaptor};
use occt_geom::{CurveType, GeomAdaptorCurve, HCurve, Shape as Continuity, SurfaceType};
use occt_gp::{precision, Ax3, Dir, Pnt, Trsf, TrsfForm, XYZ};
use occt_gprop::brep_gprop::{linear_properties, surface_properties, volume_properties};
use occt_gprop::GProps;
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Explorer, Face, Location, Shape, ShapeEnum, Vertex};

/// BRepBndLib::AddOBB(S, OBB, IsTriangulationUsed, IsOptimal, IsShapeToleranceUsed)
pub fn add_obb(s: &Shape, obb: &mut BndObb, use_triangulation: bool, is_optimal: bool, use_shape_tolerance: bool) -> Result<()> {
    if check_points(s, use_triangulation, is_optimal, use_shape_tolerance, obb)? {
        return Ok(());
    }
    compute_pca(s, obb, use_triangulation, is_optimal, use_shape_tolerance)
}

/// IsLinear
fn is_linear(c: &CurveAdaptor) -> Result<bool> {
    Ok(match c.get_type() {
        CurveType::OffsetCurve => match basis_of_offset(c)? {
            Some(basis) => is_linear(&CurveAdaptor::Geom(GeomAdaptorCurve::new(&basis)?))?,
            None => false,
        },
        CurveType::BSplineCurve | CurveType::BezierCurve => c.degree()? == 1 && c.continuity()? != Continuity::C0,
        CurveType::Line => true,
        _ => false,
    })
}

/// The basis of the offset curve behind an adaptor, as it lies before the adaptor moves it: whether it is straight does
/// not depend on that.
fn basis_of_offset(c: &CurveAdaptor) -> Result<Option<HCurve>> {
    let geom = match c {
        CurveAdaptor::Geom(g) => g,
        CurveAdaptor::BRep(b) => b.geom_curve(),
        CurveAdaptor::Transformed(t) => t.curve(),
        CurveAdaptor::OnSurface(_) | CurveAdaptor::Comp(_) | CurveAdaptor::Spine(_) => return Ok(None),
    };
    Ok(Some(geom.offset_curve()?.basis_curve().clone()))
}

/// IsPlanar
fn is_planar(s: &SurfaceAdaptor) -> Result<bool> {
    Ok(match s.get_type()? {
        SurfaceType::OffsetSurface => is_planar(&s.basis_surface()?)?,
        SurfaceType::SurfaceOfExtrusion => is_linear(&s.basis_curve()?)?,
        SurfaceType::BSplineSurface | SurfaceType::BezierSurface => {
            s.u_degree()? == 1 && s.v_degree()? == 1 && s.u_continuity()? != Continuity::C0 && s.v_continuity()? != Continuity::C0
        }
        SurfaceType::Plane => true,
        _ => false,
    })
}

/// PointsForOBB: the points a box of the shape has to hold, each with its tolerance. `None` where the shape has parts that
/// no points stand for.
fn points_for_obb(s: &Shape, use_triangulation: bool) -> Result<Option<Vec<(Pnt, f64)>>> {
    let mut points = Vec::new();
    let mut ex = Explorer::new(s, ShapeEnum::Vertex, ShapeEnum::Shape);
    while ex.more() {
        occt_parallel::tick();
        let v = Vertex::from_shape_unchecked(ex.current().clone());
        points.push((bt::pnt(&v), bt::tolerance_vertex(&v)));
        ex.next();
    }
    if points.is_empty() {
        return Ok(None);
    }
    let mut ex = Explorer::new(s, ShapeEnum::Face, ShapeEnum::Shape);
    while ex.more() {
        occt_parallel::tick();
        let f = Face::from_shape_unchecked(ex.current().clone());
        ex.next();
        // The vertices of a planar face with straight edges say all.
        if is_planar(&BRepAdaptorSurface::new(&f, false)?.to_surface())? && has_straight_edges(&f)? {
            continue;
        }
        let (Some(t), l) = bt::triangulation(&f) else { return Ok(None) };
        if !use_triangulation {
            return Ok(None);
        }
        let t = t.read();
        points.extend(t.nodes.iter().map(|p| (p.transformed(l.transformation()), t.deflection)));
    }
    let mut ex = Explorer::new(s, ShapeEnum::Edge, ShapeEnum::Face);
    while ex.more() {
        occt_parallel::tick();
        let e = Edge::from_shape_unchecked(ex.current().clone());
        ex.next();
        if bt::is_geometric_edge(&e) && is_linear(&BRepAdaptorCurve::new(&e)?.into())? {
            continue;
        }
        let (Some(p), l) = bt::polygon3d(&e) else { return Ok(None) };
        if !use_triangulation {
            return Ok(None);
        }
        points.extend(p.nodes.iter().map(|q| (q.transformed(l.transformation()), p.deflection)));
    }
    Ok(Some(points))
}

fn has_straight_edges(f: &Face) -> Result<bool> {
    let mut ex = Explorer::new(f.as_shape(), ShapeEnum::Edge, ShapeEnum::Shape);
    while ex.more() {
        occt_parallel::tick();
        let e = Edge::from_shape_unchecked(ex.current().clone());
        if bt::is_geometric_edge(&e) && !is_linear(&BRepAdaptorCurve::new(&e)?.into())? {
            return Ok(false);
        }
        ex.next();
    }
    Ok(true)
}

/// CheckPoints: the box round the points of the shape and the corners of the box before. False where points do not do.
fn check_points(s: &Shape, use_triangulation: bool, is_optimal: bool, use_shape_tolerance: bool, obb: &mut BndObb) -> Result<bool> {
    let Some(found) = points_for_obb(s, use_triangulation)? else { return Ok(false) };
    let (mut points, mut tolerances): (Vec<Pnt>, Vec<f64>) = found.into_iter().unzip();
    if let Some(corners) = obb.vertices() {
        points.extend(corners);
        tolerances.resize(points.len(), 0.);
    }
    obb.rebuild(&points, use_shape_tolerance.then_some(&tolerances[..]), is_optimal)?;
    Ok(!obb.is_void())
}

/// ComputeProperties: the mass of the solids, of the free faces, of the free edges and of the free vertices together.
fn compute_properties(s: &Shape) -> Result<GProps> {
    let mut common = GProps::default();
    let kinds = [
        (ShapeEnum::Solid, ShapeEnum::Shape),
        (ShapeEnum::Face, ShapeEnum::Solid),
        (ShapeEnum::Edge, ShapeEnum::Face),
        (ShapeEnum::Vertex, ShapeEnum::Edge),
    ];
    for (find, avoid) in kinds {
        let mut ex = Explorer::new(s, find, avoid);
        while ex.more() {
            occt_parallel::tick();
            let part = ex.current();
            let own = match find {
                ShapeEnum::Solid => volume_properties(part, true, false)?,
                ShapeEnum::Face => surface_properties(part, true)?,
                ShapeEnum::Edge => linear_properties(part, true)?,
                _ => GProps::new(bt::pnt(&Vertex::from_shape_unchecked(part.clone()))),
            };
            common.add(&own, 1.)?;
            ex.next();
        }
    }
    Ok(common)
}

/// IsWCS: whether a direction is an axis of the world.
fn is_axis(d: &Dir) -> bool {
    let toler = precision::angular() * precision::angular();
    let (x, y, z) = (d.x(), d.y(), d.z());
    x * x + y * y < toler || x * x + z * z < toler || y * y + z * z < toler
}

/// ComputePCA: the box along the axes of inertia.
fn compute_pca(s: &Shape, obb: &mut BndObb, use_triangulation: bool, is_optimal: bool, use_shape_tolerance: bool) -> Result<()> {
    let common = compute_properties(s)?;
    let principal = common.principal_properties()?;
    let first = Dir::from_vec(*principal.first_axis_of_inertia())?;
    let second = Dir::from_vec(*principal.second_axis_of_inertia())?;
    // To the coordinates in which the axes of inertia are the axes of the world.
    let mut to_local = Trsf::default();
    if !is_axis(&first) || !is_axis(&second) {
        let third = Dir::from_vec(*principal.third_axis_of_inertia())?;
        to_local.set_transformation_to(&Ax3::new(common.centre_of_mass(), third, first)?);
    }
    let is_turned = to_local.form() != TrsfForm::Identity;
    let moved = if is_turned { s.moved(&Location::new(&to_local)) } else { s.clone() };
    let mut b = BndBox::new();
    if is_optimal {
        add_optimal(&moved, &mut b, use_triangulation, use_shape_tolerance)?;
    } else {
        add(&moved, &mut b, true)?;
    }
    if b.is_void() {
        return Ok(());
    }
    let (p_min, p_max) = (b.corner_min()?.xyz(), b.corner_max()?.xyz());
    let mut center = p_min.added(p_max).divided(2.);
    let half = p_max.subtracted(p_min).divided(2.);
    let half = [half.x, half.y, half.z];
    let mut axes = [XYZ::new(1., 0., 0.), XYZ::new(0., 1., 0.), XYZ::new(0., 0., 1.)];
    if is_turned {
        let back = to_local.inverted()?;
        back.transforms(&mut center);
        let m = back.h_vectorial_part();
        axes = [m.column(1)?, m.column(2)?, m.column(3)?];
    }
    if obb.is_void() {
        obb.set_center(&center);
        for k in 0..3 {
            obb.set_component(k, &Dir::from_xyz(axes[k])?, half[k]);
        }
        obb.set_aa_box(!is_turned);
        return Ok(());
    }
    let Some(corners) = obb.vertices() else { return Ok(()) };
    let mut points = corners.to_vec();
    let ext: [XYZ; 3] = std::array::from_fn(|k| axes[k].multiplied(half[k]));
    for i in 0..8 {
        let at = (0..3).fold(center, |p, k| if i >> k & 1 == 0 { p.subtracted(ext[k]) } else { p.added(ext[k]) });
        points.push(Pnt::from_xyz(at));
    }
    obb.rebuild(&points, None, false)?;
    Ok(())
}
