// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeStepEdge`.

use std::sync::Arc;

use super::make_step_vertex::make_step_vertex;
use super::{topological_item, MakeEdgeError, Tool};
use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::{Handle, Ref};
use crate::error::{OrNull, Result};
use crate::geom_to_step::curve;
use crate::geom_to_step::make_curve::make_curve;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorSurface};
use occt_brepbuilder::tools::compare_vertices;
use occt_geom::{BSplineCurve, Curve, CurveType, GeomCurve, HCurve, Line, SurfaceType};
use occt_gp::{precision, Dir, Pnt, Vec3};
use occt_shapeanalysis::shape_analysis::ShapeAnalysisCurve;
use occt_topo::brep::tool as bt;
use occt_topo::top_exp;
use occt_topo::{Edge, Orientation, Vertex};

/// How many points a curve gets that an edge has only on a surface.
const NB_POINTS: i32 = 21;

/// With which a vertex is projected onto a curve (`TopoDSToStep_Root::Tolerance`).
const TOLERANCE: f64 = 0.0001;

/// `TopoDSToStep_MakeStepEdge::Init`.
pub fn make_step_edge(
    model: &mut StepModel,
    e: &Edge,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<std::result::Result<Ref<ss::TopologicalRepresentationItem>, MakeEdgeError>> {
    if model.parameters.write_nonmanifold {
        if let Some(edge) = fp.find_typed::<ss::EdgeCurve>(model, e) {
            return Ok(Ok(edge.into()));
        }
    }
    if tool.is_bound(e) {
        return Ok(Ok(tool.find(model, e).or_null("the entity of an edge")?));
    }
    if tool.current_face.is_null() {
        return None.or_null("the face of an edge");
    }
    // Two faces on one surface may share an edge with two curves on it. Such an edge is only a seam where one face has it
    // twice.
    let is_seam = bt::is_closed_on_face(e, &tool.current_face) && nb_uses(e, tool) >= 2;

    if matches!(e.orientation(), Orientation::Internal | Orientation::External) {
        fp.add_warning(e, " Edge(internal/external) from Non Manifold Topology");
        return Ok(Err(MakeEdgeError::NonManifoldEdge));
    }

    let (first, last) = top_exp::vertices(e, false);
    let mut v1 = make_step_vertex(model, &first, tool, fp, factors)?;
    let mut v2 = make_step_vertex(model, &last, tool, fp, factors)?;

    let adaptor = BRepAdaptorCurve::new(e)?;
    let geometry = match adaptor.curve().curve() {
        Some(c) => {
            let mut c = c.transformed(adaptor.trsf())?;
            if c.is_periodic() {
                let (swap, short) = short_edge(&c, &adaptor, &first, &last)?;
                if swap {
                    std::mem::swap(&mut v1, &mut v2);
                }
                c = short.unwrap_or(c);
            }
            c
        }
        None => curve_from_surface(&adaptor, tool)?,
    };
    let mut geometry = make_curve(model, &geometry, factors)?;

    // The curves on the surfaces come in with the faces.
    if tool.pcurve_mode {
        geometry = Some(surface_curve(model, geometry, is_seam));
    }

    let base = ss::Edge { base: topological_item(), edge_start: model.cast(v1), edge_end: model.cast(v2) };
    let entity = model.make(ss::EdgeCurve { base, edge_geometry: geometry, same_sense: true });
    tool.bind(e, entity);
    Ok(Ok(entity.into()))
}

/// How often the current face uses an edge.
fn nb_uses(e: &Edge, tool: &Tool) -> usize {
    occt_topo::Explorer::find(&tool.current_face, occt_topo::ShapeEnum::Edge).filter(|s| e.is_same(s)).count()
}

fn surface_curve(model: &mut StepModel, curve3d: Handle<sg::Curve>, is_seam: bool) -> Ref<sg::Curve> {
    let base = sg::SurfaceCurve {
        base: curve(),
        curve3d,
        associated_geometry: vec![sg::PcurveOrSurface::default(); 2],
        master_representation: sg::PreferredSurfaceCurveRepresentation::PcurveS1,
    };
    if is_seam {
        model.make(sg::SeamCurve { base }).into()
    } else {
        model.make(base).into()
    }
}

/// How far a parameter goes forward on a periodic curve.
fn forward(mut d: f64, period: f64) -> f64 {
    if d <= 0. {
        d += (d.abs() / period).ceil() * period;
    }
    d
}

/// A file does not say which part of a curve an edge has: a reader projects the vertices on it. On a short edge of a closed
/// curve that may give the other part. Then the vertices change places (the first answer), and of a spline only the piece
/// is taken (the second) if the vertices lie on one another.
fn short_edge(c: &Curve, adaptor: &BRepAdaptorCurve, first: &Vertex, last: &Vertex) -> Result<(bool, Option<Curve>)> {
    let period = c.period()?;
    let (u1, u2) = (adaptor.first_parameter(), adaptor.last_parameter());
    let dpar = forward(u2 - u1, period);

    let shared: HCurve = Arc::new(c.clone());
    let project = |v| -> Result<f64> { Ok(ShapeAnalysisCurve::new().project(&shared, &bt::pnt(v), TOLERANCE, false)?.2) };
    let p1 = project(first)?;
    let du = forward(project(last)? - p1, period);
    let is_short = |d: f64| d > precision::p_confusion() && d <= 0.1 * period;
    let swap = (is_short(du) && dpar > 0.5 * period) || (is_short(dpar) && du > 0.5 * period);

    let Curve::BSpline(spline) = c else { return Ok((swap, None)) };
    let (from, to) = (adaptor.d0(u1)?, adaptor.d0(u2)?);
    let middle = adaptor.d0((u1 + u2) * 0.5)?;
    let size = from.distance(&middle).max(to.distance(&middle)).max(from.distance(&to));
    let is_small = size <= bt::tolerance_vertex(first) || size <= bt::tolerance_vertex(last);
    if !(compare_vertices(first, last) && is_small && is_short(dpar)) {
        return Ok((swap, None));
    }
    let mut piece = spline.clone();
    piece.segment(u1, u2, precision::p_confusion())?;
    Ok((swap, Some(Curve::BSpline(piece))))
}

/// The curve in space of an edge that has only one on a surface: a line, or a polyline.
fn curve_from_surface(adaptor: &BRepAdaptorCurve, tool: &Tool) -> Result<Curve> {
    let surface = BRepAdaptorSurface::new(&tool.current_face, true)?;
    let (u1, u2) = (adaptor.first_parameter(), adaptor.last_parameter());
    if surface.get_type() == SurfaceType::Plane && adaptor.get_type() == CurveType::Line {
        let from = adaptor.d0(u1)?;
        let v = Vec3::from_points(&from, &adaptor.d0(u2)?);
        return Ok(Curve::Line(Line::from_pnt_dir(from, Dir::from_vec(v)?)));
    }
    Ok(Curve::BSpline(polyline(adaptor, NB_POINTS, None)?))
}

/// A spline of degree 1 through points on an edge. `ends` take the place of the first and the last point.
pub(super) fn polyline(adaptor: &BRepAdaptorCurve, nb: i32, ends: Option<(Pnt, Pnt)>) -> Result<BSplineCurve> {
    let (u1, u2) = (adaptor.first_parameter(), adaptor.last_parameter());
    let knots: Vec<f64> = (0..nb).map(|i| u1 + f64::from(i) * (u2 - u1) / f64::from(nb - 1)).collect();
    let mut points = knots.iter().map(|&u| adaptor.d0(u)).collect::<std::result::Result<Vec<_>, _>>()?;
    let mut mults = vec![1; knots.len()];
    if let [first, .., last] = &mut mults[..] {
        (*first, *last) = (2, 2);
    }
    if let (Some(ends), [first, .., last]) = (ends, &mut points[..]) {
        (*first, *last) = ends;
    }
    Ok(BSplineCurve::new(points, knots, mults, 1, false)?)
}
