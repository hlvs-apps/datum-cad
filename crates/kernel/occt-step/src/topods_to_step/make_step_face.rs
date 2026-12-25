// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeStepFace`.

use std::f64::consts::PI;
use std::sync::Arc;

use super::make_step_wire::make_step_wire;
use super::{curve_on_surface, topological_item, MakeFaceError, Tool};
use crate::entities::step_geom as sg;
use crate::entities::step_repr::{DefinitionalRepresentation, Representation, RepresentationContext};
use crate::entities::step_shape as ss;
use crate::entities::{text, Handle, Ref, ToAny};
use crate::error::{OrNull, Result, StepError};
use crate::geom_to_step::curve;
use crate::geom_to_step::make_curve::make_curve2d;
use crate::geom_to_step::make_surface::make_surface;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_convert::units::radian_to_degree;
use occt_convert::ParameterisationType::TgtThetaOver2;
use occt_geom::geom2d::{Curve2d, TrimmedCurve2d};
use occt_geom::{Circle, Curve, Shape as Continuity, Surface, SurfaceOfRevolution, ToroidalSurface};
use occt_gp::{precision, Ax2, Pnt};
use occt_shapeanalysis::shape_analysis::get_face_uv_bounds;
use occt_shapeanalysis::shape_construct::{convert_curve_to_bspline, curve_to_bspline_2d};
use occt_topo::brep::tool as bt;
use occt_topo::{topods, Explorer, Face, Orientation, ShapeEnum};

type Made = Result<std::result::Result<Ref<ss::TopologicalRepresentationItem>, MakeFaceError>>;

/// `TopoDSToStep_MakeStepFace::Init`.
pub fn make_step_face(
    model: &mut StepModel,
    f: &Face,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Made {
    let forward = f.oriented(Orientation::Forward);
    tool.current_face = forward.clone();

    if model.parameters.write_nonmanifold {
        // A face between two solids is written once more, turned over.
        if let Some(there) = fp.find_typed::<ss::AdvancedFace>(model, f) {
            let mut other = model[there].clone();
            other.base.same_sense = !other.base.same_sense;
            return Ok(Ok(model.make(other).into()));
        }
    }
    if tool.is_bound(f) {
        return Ok(Ok(tool.find(model, f).or_null("the entity of a face")?));
    }
    if matches!(f.orientation(), Orientation::Internal | Orientation::External) {
        fp.add_warning(f, " Face from Non Manifold Topology");
        return Ok(Err(MakeFaceError::NonManifoldFace));
    }
    if !Explorer::find(&forward, ShapeEnum::Wire).more() {
        fp.add_warning(f, " Face without wire not mapped");
        return Ok(Err(MakeFaceError::InfiniteFace));
    }
    match translate(model, f, &forward, tool, fp, factors) {
        Err(e) if !e.is_unported() && !matches!(e, StepError::Limit(_)) => {
            fp.add_fail(f, e.to_string());
            Ok(Err(MakeFaceError::Other))
        }
        made => made,
    }
}

fn translate(
    model: &mut StepModel,
    f: &Face,
    forward: &Face,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Made {
    let Some(mut surface) = bt::surface_transformed(forward)? else {
        fp.add_warning(f, " Face without geometry not mapped");
        return Ok(Err(MakeFaceError::Other));
    };
    // A face of a file may not lie on a trimmed surface.
    if let Surface::RectangularTrimmed(s) = &*surface {
        let basis = s.basis_surface().clone();
        surface = basis;
    }
    let entity = match without_spindle(&surface, f)? {
        Some(surface) => make_surface(model, &surface, factors)?,
        None => make_surface(model, &surface, factors)?,
    };

    let mut bounds = Vec::new();
    for wire in Explorer::find(forward, ShapeEnum::Wire) {
        let wire = topods::wire(&wire)?;
        let Ok(bound) = make_step_wire(model, &wire, tool, fp, factors)? else {
            fp.add_warning(f, " a Wire not mapped");
            continue;
        };
        // In a shape the wires of a face that is turned over are turned over with it, in a file they are not.
        let wanted = if !tool.faceted && f.orientation() == Orientation::Reversed {
            Orientation::Reversed
        } else {
            Orientation::Forward
        };
        let bound = model.cast(bound);
        let orientation = wire.orientation() == wanted;
        bounds.push(Some(model.make(ss::FaceBound { base: topological_item(), bound, orientation })));
    }

    if !tool.faceted && tool.pcurve_mode {
        for edge in Explorer::find(forward, ShapeEnum::Edge) {
            pcurve(model, &topods::edge(&edge)?, forward, &surface, entity, tool, factors)?;
        }
    }

    if bounds.is_empty() {
        fp.add_warning(f, " No Wires of this Face were mapped");
        return Ok(Err(MakeFaceError::NoWireMapped));
    }
    let face = model.make(ss::AdvancedFace {
        base: ss::FaceSurface {
            base: ss::Face { base: topological_item(), bounds },
            face_geometry: entity,
            same_sense: f.orientation() == Orientation::Forward,
        },
    });
    tool.bind(f, face);
    Ok(Ok(face.into()))
}

/// A torus whose tube is thicker than its ring, also below an offset surface, as a surface of revolution: other programs
/// cannot read it otherwise. OCCT changes the offset surface of the shape itself, here it stays as it is.
fn without_spindle(surface: &Surface, f: &Face) -> Result<Option<Surface>> {
    let revolved = |torus: &ToroidalSurface| -> Result<Option<Surface>> {
        if torus.major_radius() >= torus.minor_radius() {
            return Ok(None);
        }
        let axes = torus.position();
        let (dir, x) = (axes.direction(), axes.x_direction());
        let (_, _, vf, vl) = get_face_uv_bounds(f)?;
        let center = Pnt::from_xyz(axes.location().xyz().added(x.xyz().multiplied(torus.major_radius())));
        let circle = Circle::new(Ax2::new(center, x.crossed(dir)?, *x)?, torus.minor_radius())?;
        let mut basis = Curve::Circle(circle);
        // A piece of the circle is made a spline, so that the surface does not cut itself.
        if vl - vf - 2. * PI < -precision::p_confusion() {
            let tol = precision::approximation();
            basis = Curve::BSpline(convert_curve_to_bspline(&Arc::new(basis), vf, vl, tol, Continuity::C1, 100, 9)?);
        }
        let mut axis = *axes.axis();
        if !axes.direct() {
            axis.reverse();
        }
        Ok(Some(Surface::Revolution(SurfaceOfRevolution::new(basis, &axis))))
    };
    match surface {
        Surface::Torus(torus) => revolved(torus),
        Surface::Offset(offset) => {
            let Surface::Torus(torus) = &**offset.basis_surface() else { return Ok(None) };
            let Some(basis) = revolved(torus)? else { return Ok(None) };
            let mut offset = offset.clone();
            offset.set_basis_surface(Arc::new(basis), false)?;
            Ok(Some(Surface::Offset(offset)))
        }
        _ => Ok(None),
    }
}

/// Adds the curve of an edge on the surface of the face to the entity of the edge.
fn pcurve(
    model: &mut StepModel,
    e: &occt_topo::Edge,
    f: &Face,
    surface: &Surface,
    entity: Handle<sg::Surface>,
    tool: &Tool,
    factors: &StepFactors,
) -> Result<()> {
    let (Some(mut c), first, last) = curve_on_surface(e, f)? else { return Ok(()) };
    // A wire that became a vertex has no entities for its edges.
    if bt::degenerated(e) || !tool.is_bound(e) {
        return Ok(());
    }
    let geometry = model.get::<ss::EdgeCurve>(tool.find(model, e)).or_null("the entity of an edge")?.edge_geometry;
    if geometry.is_none() {
        return Ok(());
    }
    if matches!(&*c, Curve2d::Hyperbola(_) | Curve2d::Parabola(_))
        && matches!(surface, Surface::Sphere(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Torus(_))
    {
        c = Arc::new(Curve2d::Trimmed(TrimmedCurve2d::new(c, first, last, true, true)?));
    }
    if matches!(&*c, Curve2d::Trimmed(_) | Curve2d::Bezier(_)) {
        c = Arc::new(Curve2d::BSpline(curve_to_bspline_2d(&c, TgtThetaOver2)?));
    }
    let c = radian_to_degree(&c, surface, factors.length_factor, factors.factor_radian_degree)?;
    let c = make_curve2d(model, &c)?;

    let context = model.make(sg::GeometricRepresentationContextAndParametricRepresentationContext {
        base: RepresentationContext { context_identifier: text("2D SPACE"), context_type: text("") },
        coordinate_space_dimension: 2,
    });
    let representation = model.make(DefinitionalRepresentation {
        base: Representation { name: text(""), items: vec![c.map(Into::into)], context_of_items: Some(context.into()) },
    });
    let made = model.make(sg::Pcurve { base: curve(), basis_surface: entity, reference_to_curve: Some(representation) });
    let made = sg::PcurveOrSurface(made.to_any());

    let edge = model.cast::<sg::SurfaceCurve>(geometry).or_null("the surface curve of an edge")?;
    let is_seam = model.is_kind(edge, <sg::SeamCurve as crate::entities::EntityClass>::CLASS);
    let list = &mut model[edge].associated_geometry;
    list.resize(2, sg::PcurveOrSurface::default());
    if list[0].0.is_none() {
        list[0] = made;
        if is_seam {
            list[1] = made;
        }
    } else if list[1].0.is_none() || is_seam {
        list[1] = made;
    }
    Ok(())
}
