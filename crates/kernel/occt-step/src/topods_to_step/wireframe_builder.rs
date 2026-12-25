// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_WireframeBuilder`: the edges of a shape as trimmed curves.

use super::curve_on_surface;
use super::make_step_edge::polyline;
use crate::entities::step_geom as sg;
use crate::entities::{Handle, Ref, ToAny};
use crate::error::{OrNull, Result};
use crate::geom_to_step::bounded_curve;
use crate::geom_to_step::make_cartesian_point::make_cartesian_point;
use crate::geom_to_step::make_curve::make_curve;
use crate::geom_to_step::make_line::make_line;
use crate::step_data::{MemberClass, SelectMember, StepFactors, StepModel};
use occt_brepadaptor::BRepAdaptorCurve;
use occt_geom::geom2d::Curve2d;
use occt_geom::{Curve, Line, Surface};
use occt_gp::{precision, Dir, Pnt, Vec3};
use occt_topo::brep::tool as bt;
use occt_topo::topods::Iterator as TIter;
use occt_topo::{topods, Edge, Explorer, Face, IndexedDataMapOfShape, Orientation, Shape, ShapeEnum, Vertex};

/// How many points a curve gets that an edge has only on a surface.
const NB_POINTS: i32 = 23;

/// The curves in the order in which they are written, and which edge became which.
#[derive(Default)]
struct Curves {
    of_edge: IndexedDataMapOfShape<Ref<sg::Curve>>,
    list: Vec<Ref<sg::Curve>>,
}

/// `TopoDSToStep_WireframeBuilder::Init`. An empty list is `IsDone() == false`.
pub fn build_wireframe(model: &mut StepModel, shape: &Shape, factors: &StepFactors) -> Result<Vec<Ref<sg::Curve>>> {
    let mut curves = Curves::default();
    from_shape(model, shape, &mut curves, factors)?;
    Ok(curves.list)
}

/// `MakeTrimmedCurve`. A trim is a point and a parameter.
fn trimmed_curve(
    model: &mut StepModel,
    basis: Handle<sg::Curve>,
    points: [Handle<sg::CartesianPoint>; 2],
    parameters: [f64; 2],
) -> Ref<sg::Curve> {
    let mut trim = |i: usize| {
        let parameter = model.make(SelectMember::named_real(MemberClass::Trimming, "PARAMETER_VALUE", parameters[i]));
        vec![sg::TrimmingSelect(points[i].to_any()), sg::TrimmingSelect(parameter.to_any())]
    };
    let (trim1, trim2) = (trim(0), trim(1));
    let entity = model.make(sg::TrimmedCurve {
        base: bounded_curve(),
        basis_curve: basis,
        trim1,
        trim2,
        sense_agreement: true,
        master_representation: sg::TrimmingPreference::Parameter,
    });
    entity.into()
}

/// `GetTrimmedCurveFromEdge`.
fn from_edge(model: &mut StepModel, e: &Edge, f: &Face, curves: &mut Curves, factors: &StepFactors) -> Result<()> {
    if matches!(e.orientation(), Orientation::Internal | Orientation::External) {
        return Ok(());
    }
    let e = e.oriented(Orientation::Forward);
    let adaptor = match BRepAdaptorCurve::new(&e) {
        Err(occt_brepadaptor::Error::NullObject(_)) => return Ok(()),
        adaptor => adaptor?,
    };

    let (mut first, mut last) = (Vertex::default(), Vertex::default());
    for v in Explorer::find(&e, ShapeEnum::Vertex) {
        match v.orientation() {
            Orientation::Forward => first = topods::vertex(&v)?,
            Orientation::Reversed => last = topods::vertex(&v)?,
            _ => {}
        }
    }
    let point = |model: &mut StepModel, p: &Pnt| Some(make_cartesian_point(model, p, factors.length_factor));
    let mut points = [None, None];
    for (point_of, v) in points.iter_mut().zip([&first, &last]) {
        if !v.is_null() {
            *point_of = point(model, &bt::pnt(v));
        }
    }

    let (curve, from, to) = bt::curve_transformed(&e)?;
    let made = if let Some(curve) = curve {
        let basis = if let Curve::Trimmed(c) = &*curve { c.basis_curve() } else { &curve };
        let Some(basis) = make_curve(model, basis, factors)? else { return Ok(()) };
        if first.is_null() && last.is_null() && precision::is_infinite(from) && precision::is_infinite(to) {
            curves.list.push(basis);
            return Ok(());
        }
        for (point_of, u) in points.iter_mut().zip([from, to]) {
            if point_of.is_none() {
                *point_of = point(model, &adaptor.d0(u)?);
            }
        }
        Some(trimmed_curve(model, Some(basis), points, [adaptor.first_parameter(), adaptor.last_parameter()]))
    } else if is_line_on_plane(&e, f)? {
        let start = adaptor.d0(adaptor.first_parameter())?;
        let v = Vec3::from_points(&start, &adaptor.d0(adaptor.last_parameter())?);
        let length = v.magnitude();
        if length >= precision::confusion() {
            let line = make_line(model, &Line::from_pnt_dir(start, Dir::from_vec(v)?).lin(), factors)?;
            Some(trimmed_curve(model, Some(line.into()), points, [0., length]))
        } else {
            // An edge without length gets no curve, unless it had one before.
            curves.of_edge.seek(&e).copied()
        }
    } else {
        if first.is_null() || last.is_null() {
            return None.or_null("a vertex of an edge");
        }
        let line = polyline(&adaptor, NB_POINTS, Some((bt::pnt(&first), bt::pnt(&last))))?;
        make_curve(model, &Curve::BSpline(line), factors)?
    };
    let Some(made) = made else { return Ok(()) };
    if let Some(there) = curves.of_edge.change_seek(&e) {
        *there = made;
    } else {
        curves.of_edge.add(&e, made);
    }
    curves.list.push(made);
    Ok(())
}

fn is_line_on_plane(e: &Edge, f: &Face) -> Result<bool> {
    if f.is_null() {
        return Ok(false);
    }
    let surface = bt::surface(f).0.or_null("the surface of a face")?;
    let curve = curve_on_surface(e, f)?.0;
    Ok(matches!(&*surface, Surface::Plane(_)) && matches!(curve.as_deref(), Some(Curve2d::Line(_))))
}

/// `GetTrimmedCurveFromFace`, and the same for the edges of a wire or one edge, which have no face.
fn from_edges(model: &mut StepModel, s: &Shape, f: &Face, curves: &mut Curves, factors: &StepFactors) -> Result<()> {
    Explorer::find(s, ShapeEnum::Edge).try_for_each(|e| from_edge(model, &topods::edge(&e)?, f, curves, factors))
}

/// `GetTrimmedCurveFromShape`.
fn from_shape(model: &mut StepModel, s: &Shape, curves: &mut Curves, factors: &StepFactors) -> Result<()> {
    match s.shape_type() {
        ShapeEnum::Edge | ShapeEnum::Wire => from_edges(model, s, &Face::default(), curves, factors),
        ShapeEnum::Face => from_edges(model, s, &topods::face(s)?, curves, factors),
        ShapeEnum::Shell => TIter::of(s).try_for_each(|f| from_edges(model, &f, &topods::face(&f)?, curves, factors)),
        ShapeEnum::Solid => {
            let shells = TIter::of(s).filter(|s| s.shape_type() == ShapeEnum::Shell);
            shells.into_iter().try_for_each(|s| from_shape(model, &s, curves, factors))
        }
        ShapeEnum::Compound => TIter::of(s).try_for_each(|s| from_shape(model, &s, curves, factors)),
        ShapeEnum::CompSolid | ShapeEnum::Vertex | ShapeEnum::Shape => Ok(()),
    }
}
