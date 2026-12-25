// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_Builder`: solids, shells and sets of geometry.
//!
//! `SetPrecision` and `SetMaxTol` are the parameters `preci` and `max_tol`; functions that do not use the second one do not
//! get it. What gets no `NmTool` makes one of its own.

use std::sync::Arc;

use super::translate_composite_curve::translate_composite_curve;
use super::translate_curve_bounded_surface::{is_bounded, translate_curve_bounded_surface};
use super::translate_edge::translate_edge;
use super::translate_face::{translate_face_surface, translate_tessellated_face, translate_tessellated_surface_set};
use super::translate_shell::{translate_shell, translate_tessellated_shell};
use super::translate_solid::translate_tessellated_solid;
use super::{NmTool, Tool};
use crate::entities::step_geom as sg;
use crate::entities::step_shape as ss;
use crate::entities::step_visual as sv;
use crate::entities::{EntityClass, Handle, Ref, ToAny};
use crate::error::Result;
use crate::step_control::ActorRead;
use crate::step_data::{StepFactors, StepModel};
use crate::step_to_geom::{caught, make_cartesian_point, make_curve, make_surface};
use crate::transfer::TransientProcess;
use occt_brepbuilder::MakeEdge;
use occt_brepbuilder2::brep_lib::{make_face, make_face_bounds};
use occt_geom::{GeomCurve, GeomSurface, Surface};
use occt_gp::precision;
use occt_shapefix::ShapeFixShapeTolerance;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Explorer, Face, Shape, ShapeEnum, Solid};

/// The solid of an outer shell and voids. `None`: there is no outer shell; `what` names the entity in the message. `turned`:
/// whether voids are turned as the file says.
fn solid_of_shells(
    model: &StepModel,
    solid: Ref<ss::ManifoldSolidBrep>,
    voids: &[Handle<ss::OrientedClosedShell>],
    what: &str,
    turned: bool,
    tool: &mut Tool,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
) -> Result<Option<Solid>> {
    let b = Builder;
    let mut nm_tool = NmTool::default();
    let outer = match model[solid].outer {
        Some(outer) => translate_shell(model, outer.into(), tool, &mut nm_tool, tp, preci, factors)?,
        None => None,
    };
    let Some(shell) = outer else {
        tp.add_warning(solid, format!(" OuterShell from {what} not mapped to TopoDS"));
        return Ok(None);
    };
    shell.set_closed(true);
    let made = b.make_solid();
    b.add(&made, &shell)?;
    for &void in voids {
        let Some(void) = void else {
            // OCCT adds the last shell once more.
            tp.add_warning(solid, format!(" A Void from {what} not mapped to TopoDS"));
            continue;
        };
        match translate_shell(model, void.into(), tool, &mut nm_tool, tp, preci, factors)? {
            Some(mut shell) => {
                shell.set_closed(true);
                if turned && !model[void].orientation {
                    shell.reverse();
                }
                b.add(&made, &shell)?;
            }
            None => tp.add_warning(void, format!(" A Void from {what} not mapped to TopoDS")),
        }
    }
    Ok(Some(made))
}

/// `StepToTopoDS_Builder::Init(StepShape_ManifoldSolidBrep)`.
pub fn manifold_solid_brep(
    model: &StepModel,
    solid: Ref<ss::ManifoldSolidBrep>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let mut tool = Tool::default();
    let made = solid_of_shells(model, solid, &[], "ManifoldSolidBrep", false, &mut tool, tp, preci, factors)?;
    if let Some(made) = &made {
        reset_preci(model, made, max_tol);
    }
    Ok(made.map(Solid::into_shape))
}

/// `StepToTopoDS_Builder::Init(StepShape_BrepWithVoids)`.
pub fn brep_with_voids(
    model: &StepModel,
    solid: Ref<ss::BrepWithVoids>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let (mut tool, voids) = (Tool::default(), &model[solid].voids);
    let made = solid_of_shells(model, solid.into(), voids, "BrepWithVoids", true, &mut tool, tp, preci, factors)?;
    if let Some(made) = &made {
        reset_preci(model, made, max_tol);
    }
    Ok(made.map(Solid::into_shape))
}

/// `StepToTopoDS_Builder::Init(StepShape_FacetedBrep)`.
pub fn faceted_brep(
    model: &StepModel,
    solid: Ref<ss::FacetedBrep>,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let mut tool = Tool::default();
    let made = solid_of_shells(model, solid.into(), &[], "FacetedBrep", false, &mut tool, tp, preci, factors)?;
    Ok(made.map(Solid::into_shape))
}

/// `StepToTopoDS_Builder::Init(StepShape_FacetedBrepAndBrepWithVoids)`. The orientation of the voids is not looked at.
pub fn faceted_brep_and_brep_with_voids(
    model: &StepModel,
    solid: Ref<ss::FacetedBrepAndBrepWithVoids>,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let (mut tool, voids) = (Tool::default(), &model[solid].voids);
    let what = "FacetedBrepAndBrepWithVoids";
    let made = solid_of_shells(model, solid.into(), voids, what, false, &mut tool, tp, preci, factors)?;
    Ok(made.map(Solid::into_shape))
}

/// `StepToTopoDS_Builder::Init(StepShape_ShellBasedSurfaceModel)`. The shell, or a compound of several. A null shape: the
/// only shell cannot be read.
pub fn shell_based_surface_model(
    model: &StepModel,
    shells: Ref<ss::ShellBasedSurfaceModel>,
    tp: &mut TransientProcess,
    nm_tool: &mut NmTool,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let mut tool = Tool::default();
    let boundary = &model[shells].sbsm_boundary;
    let all = Builder.make_compound();
    let mut last = Shape::default();
    for &shell in boundary {
        let is_closed = model.is_kind(shell, ss::ClosedShell::CLASS);
        if !is_closed && !model.is_kind(shell, ss::OpenShell::CLASS) {
            continue;
        }
        let Some(faces) = model.cast::<ss::ConnectedFaceSet>(shell) else { continue };
        match translate_shell(model, faces, &mut tool, nm_tool, tp, preci, factors)? {
            Some(made) => {
                made.set_closed(is_closed);
                Builder.add(&all, &made)?;
                last = made;
            }
            None => {
                let what = if is_closed { "ClosedShell" } else { "OpenShell" };
                tp.add_warning(faces, format!(" {what} from ShellBasedSurfaceModel not mapped to TopoDS"));
            }
        }
    }
    reset_preci(model, &all, max_tol);
    reset_preci(model, &last, max_tol);
    Ok(Some(if boundary.len() > 1 { all.into_shape() } else { last }))
}

/// The first of some shapes, or a compound of all if there are more.
struct FirstOrAll {
    all: Shape,
    result: Option<Shape>,
}

impl FirstOrAll {
    fn new() -> Self {
        Self { all: Builder.make_compound().into_shape(), result: None }
    }

    fn add(&mut self, shape: Shape) -> Result<()> {
        Builder.add(&self.all, &shape)?;
        self.result = Some(if self.result.is_none() { shape } else { self.all.clone() });
        Ok(())
    }
}

/// `StepToTopoDS_Builder::Init(StepShape_EdgeBasedWireframeModel)`: a wire for each set of edges.
pub fn edge_based_wireframe_model(
    model: &StepModel,
    edges: Ref<ss::EdgeBasedWireframeModel>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let boundary = &model[edges].ebwm_boundary;
    if boundary.is_empty() {
        tp.add_warning(edges, "List of boundaries is empty");
        return Ok(None);
    }
    let (mut tool, mut nm_tool, mut made) = (Tool::default(), NmTool::default(), FirstOrAll::new());
    for set in boundary.iter().copied().flatten() {
        let edges = &model[set].ces_edges;
        if edges.is_empty() {
            tp.add_warning(set, "No edges in connected_edge_set");
            continue;
        }
        let mut wire = None;
        for edge in edges.iter().copied().flatten() {
            match translate_edge(model, edge, &mut tool, &mut nm_tool, tp, preci, factors)? {
                Some(edge) if !edge.is_null() => Builder.add(wire.get_or_insert_with(|| Builder.make_wire()), &edge)?,
                _ => {}
            }
        }
        if let Some(wire) = wire {
            wire.set_closed(bt::is_closed(&wire));
            made.add(wire.into_shape())?;
        }
    }
    if let Some(made) = &made.result {
        reset_preci(model, made, max_tol);
    }
    Ok(made.result)
}

/// `StepToTopoDS_Builder::Init(StepShape_FaceBasedSurfaceModel)`: a shell for each set of faces.
pub fn face_based_surface_model(
    model: &StepModel,
    faces: Ref<ss::FaceBasedSurfaceModel>,
    tp: &mut TransientProcess,
    preci: f64,
    max_tol: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let boundary = &model[faces].fbsm_faces;
    if boundary.is_empty() {
        tp.add_warning(faces, "List of faces is empty");
        return Ok(None);
    }
    let (mut tool, mut nm_tool, mut made) = (Tool::default(), NmTool::default(), FirstOrAll::new());
    for set in boundary.iter().copied().flatten() {
        let faces = &model[set].cfs_faces;
        if faces.is_empty() {
            tp.add_warning(set, "No faces in connected_face_set");
            continue;
        }
        let mut shell = None;
        for face in faces.iter().filter_map(|&f| model.cast::<ss::FaceSurface>(f)) {
            if let Some(face) = translate_face_surface(model, face, &mut tool, &mut nm_tool, tp, preci, factors)? {
                Builder.add(shell.get_or_insert_with(|| Builder.make_shell()), &face)?;
            }
        }
        if let Some(shell) = shell {
            shell.set_closed(bt::is_closed(&shell));
            made.add(shell.into_shape())?;
        }
    }
    if let Some(made) = &made.result {
        reset_preci(model, made, max_tol);
    }
    Ok(made.result)
}

/// `StepToTopoDS_Builder::Init(StepShape_GeometricSet)`: a compound of what the elements of a set became. `set` gets the
/// messages about elements that are null; `actor` translates those that are neither points, curves nor surfaces.
pub fn geometric_set(
    model: &StepModel,
    set: Handle<ss::GeometricSet>,
    elements: &[ss::GeometricSetSelect],
    actor: &mut ActorRead,
    is_manifold: bool,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    let b = Builder;
    let all = b.make_compound();
    for (i, element) in (1..).zip(elements) {
        let Some(entity) = element.to_any() else {
            if let Some(set) = set {
                tp.add_warning(set, format!("Entity {i} is a Null entity"));
            }
            continue;
        };
        if let Some(found) = tp.shape_result(entity).filter(|s| !s.is_null()).cloned() {
            b.add(&all, &found)?;
            continue;
        }
        let made: Option<Shape> = if let Some(curve) = model.cast::<sg::CompositeCurve>(entity) {
            let (wire, is_infinite) = translate_composite_curve(model, curve, None, tp, preci, factors)?;
            match wire {
                Some(wire) if is_infinite => {
                    let edges = b.make_compound();
                    for edge in Explorer::find(&wire, ShapeEnum::Edge) {
                        b.add(&edges, &edge)?;
                    }
                    Some(edges.into_shape())
                }
                wire => wire.map(|w| w.into_shape()),
            }
        } else if let Some(curve) = model.cast::<sg::Curve>(entity) {
            match caught(make_curve(model, curve, factors))? {
                Some(c) => {
                    let (first, last) = (c.first_parameter(), c.last_parameter());
                    let made = MakeEdge::curve_params(&Arc::new(c), first, last)?;
                    if made.is_done() { Some(made.edge()?.as_shape().clone()) } else { None }
                }
                None => None,
            }
        } else if let Some(point) = model.cast::<sg::CartesianPoint>(entity) {
            let point = make_cartesian_point(model, point, factors)?;
            point.map(|p| b.make_vertex(&p, precision::confusion()).into_shape())
        } else if let Some(surface) = model.cast::<sg::CurveBoundedSurface>(entity) {
            translate_curve_bounded_surface(model, surface, tp, factors)?.map(Face::into_shape)
        } else if let Some(composite) = model.get::<sg::RectangularCompositeSurface>(entity) {
            let patches = b.make_compound();
            for patch in composite.segments.iter().copied().flatten() {
                let Some(surface) = model[patch].parent_surface else { continue };
                if let Some(face) = translate_bounded_surf(model, surface.into(), preci, factors)? {
                    b.add(&patches, &face)?;
                }
            }
            Some(patches.into_shape())
        } else if let Some(surface) = model.cast::<sg::Surface>(entity) {
            translate_bounded_surf(model, surface, preci, factors)?.map(Face::into_shape)
        } else if model.is_kind(entity, sg::GeometricRepresentationItem::CLASS) {
            let binder = actor.transfer_shape(model, entity, tp, factors, is_manifold, false)?;
            binder.and_then(|b| b.shape_result().cloned())
        } else {
            tp.add_warning(entity, " Entity is not a Curve, Point, Surface or GeometricRepresentationItem");
            None
        };
        match made.filter(|s| !s.is_null()) {
            Some(made) => {
                b.add(&all, &made)?;
                tp.set_shape_result(entity, &made)?;
            }
            None => tp.add_warning(entity, " Entity not mapped to TopoDS"),
        }
    }
    Ok(Some(all.into_shape()))
}

/// The shape of a tessellated item, or a warning.
fn mapped<T>(made: Option<Shape>, item: Ref<T>, what: &str, tp: &mut TransientProcess) -> Option<Shape> {
    if made.is_none() {
        tp.add_warning(item, format!(" {what} not mapped to TopoDS"));
    }
    made
}

/// `StepToTopoDS_Builder::Init(StepVisual_TessellatedSolid)`. With the shape: whether it has surfaces that could be read
/// (`theHasGeom`).
pub fn tessellated_solid(
    model: &StepModel,
    solid: Ref<sv::TessellatedSolid>,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    let (made, geom) = translate_tessellated_solid(model, solid, &mut NmTool::default(), only_without_brep, tp, factors)?;
    Ok((mapped(made, solid, "TessellatedSolid", tp), geom))
}

/// `StepToTopoDS_Builder::Init(StepVisual_TessellatedShell)`.
pub fn tessellated_shell(
    model: &StepModel,
    shell: Ref<sv::TessellatedShell>,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    let (made, geom) = translate_tessellated_shell(model, shell, &mut NmTool::default(), only_without_brep, tp, factors)?;
    Ok((mapped(made, shell, "TessellatedShell", tp), geom))
}

/// `StepToTopoDS_Builder::Init(StepVisual_TessellatedFace)`.
pub fn tessellated_face(
    model: &StepModel,
    face: Ref<sv::TessellatedFace>,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    let (made, geom) = translate_tessellated_face(model, face, &mut NmTool::default(), only_without_brep, tp, factors)?;
    Ok((mapped(made, face, "TessellatedFace", tp), geom))
}

/// `StepToTopoDS_Builder::Init(StepVisual_TessellatedSurfaceSet)`. It has no surfaces.
pub fn tessellated_surface_set(
    model: &StepModel,
    set: Ref<sv::TessellatedSurfaceSet>,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    let made = translate_tessellated_surface_set(model, set, &mut NmTool::default(), tp, factors)?;
    Ok((mapped(made, set, "TessellatedSurfaceSet", tp), false))
}

/// `StepToTopoDS_Builder.cxx ResetPreci`: no tolerance beyond `max_tol`, if the parameters say so.
fn reset_preci(model: &StepModel, shape: &Shape, max_tol: f64) {
    if model.parameters.read_max_precision_forced {
        ShapeFixShapeTolerance::new().limit_tolerance(shape, precision::confusion(), max_tol, ShapeEnum::Shape);
    }
}

/// `StepToTopoDS_Builder.cxx TranslateBoundedSurf`: the face of a surface that has an end. `None`: it has none, or cannot
/// be made.
fn translate_bounded_surf(
    model: &StepModel,
    surface: Ref<sg::Surface>,
    tol_degen: f64,
    factors: &StepFactors,
) -> Result<Option<Face>> {
    let Some(made) = make_surface(model, surface, factors)?.filter(is_bounded) else { return Ok(None) };
    let made = Arc::new(made);
    let face = match &*made {
        Surface::RectangularTrimmed(t) => {
            let (u1, u2, v1, v2) = made.bounds();
            make_face_bounds(t.basis_surface(), u1, u2, v1, v2, tol_degen)?
        }
        _ => make_face(&made, tol_degen)?,
    };
    Ok(Some(face.face_result()?.clone()))
}
