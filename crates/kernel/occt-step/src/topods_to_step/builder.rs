// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_Builder`: a shell or a face with all that is in it.

use super::make_step_face::make_step_face;
use super::make_tessellated_item::{make_tessellated_face, make_tessellated_shell};
use super::{topological_item, BuilderError, Tool};
use crate::destep::Tessellated;
use crate::entities::step_shape as ss;
use crate::entities::step_visual as sv;
use crate::entities::{Handle, Ref};
use crate::error::{OrNull, Result};
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::{topods, Explorer, Shape, ShapeEnum};

/// `Value` and `TessellatedValue`. One of them may be missing.
#[derive(Clone, Copy, Debug, Default)]
pub struct Built {
    pub item: Handle<ss::TopologicalRepresentationItem>,
    pub tessellated: Handle<sv::TessellatedItem>,
}

/// `TopoDSToStep_Builder::Init`. `tessellated`: whether the triangulations are written, or only those of what has no
/// geometry.
pub fn build(
    model: &mut StepModel,
    shape: &Shape,
    tool: &mut Tool,
    fp: &mut FinderProcess,
    tessellated: Tessellated,
    factors: &StepFactors,
) -> Result<std::result::Result<Built, BuilderError>> {
    if tool.is_bound(shape) {
        let item = tool.find(model, shape).or_null("the entity of a shell")?;
        return Ok(Ok(Built { item: Some(item), tessellated: None }));
    }
    let mut built = Built::default();
    let wanted = |item: Handle<_>| match tessellated {
        Tessellated::On => true,
        Tessellated::OnNoBRep => item.is_none(),
        Tessellated::Off => false,
    };
    let error = match shape.shape_type() {
        ShapeEnum::Shell => {
            // The orientation of the shell goes into the faces: a file has no place for it.
            let mut cfs_faces = Vec::new();
            for face in Explorer::find(shape, ShapeEnum::Face) {
                if let Ok(face) = make_step_face(model, &topods::face(&face)?, tool, fp, factors)? {
                    cfs_faces.push(model.cast::<ss::Face>(model.cast::<ss::FaceSurface>(face)));
                }
            }
            if !cfs_faces.is_empty() {
                let base = ss::ConnectedFaceSet { base: topological_item(), cfs_faces };
                let set: Ref<ss::ConnectedFaceSet> =
                    if shape.closed() { model.make(ss::ClosedShell { base }).into() } else { model.make(ss::OpenShell { base }).into() };
                tool.bind(shape, set);
                built.item = Some(set.into());
            }
            if wanted(built.item) {
                built.tessellated = make_tessellated_shell(model, &topods::shell(shape)?, tool, fp, factors)?;
            }
            BuilderError::NoFaceMapped
        }
        ShapeEnum::Face => {
            let face = topods::face(shape)?;
            if let Ok(made) = make_step_face(model, &face, tool, fp, factors)? {
                built.item = model.cast::<ss::FaceSurface>(made).map(Into::into);
            }
            if wanted(built.item) {
                built.tessellated = make_tessellated_face(model, &face, tool, fp, true, factors)?;
            }
            BuilderError::Other
        }
        _ => BuilderError::Other,
    };
    let is_done = built.item.is_some() || built.tessellated.is_some();
    Ok(if is_done { Ok(built) } else { Err(error) })
}
