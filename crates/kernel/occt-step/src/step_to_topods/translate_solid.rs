// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateSolid`.

use super::translate_face::own_shape;
use super::translate_shell::tessellated_faces;
use super::NmTool;
use crate::entities::step_visual as sv;
use crate::entities::Ref;
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_topo::{Builder, Shape, ShapeEnum};

/// `StepToTopoDS_TranslateSolid::Init`. With the solid: whether it has surfaces that could be read (`theHasGeom`).
pub fn translate_tessellated_solid(
    model: &StepModel,
    solid: Ref<sv::TessellatedSolid>,
    nm_tool: &mut NmTool,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    let s = &model[solid];
    let linked = own_shape(tp, s.geometric_link, ShapeEnum::Solid);
    let is_new = linked.is_none();
    let shell = Builder.make_shell();
    let texts = [
        " Tessellated face if not mapped to TopoDS",
        " Face is not of TessellatedFace Type; not mapped to TopoDS",
    ];
    let all_have_geom = tessellated_faces(model, &s.items, nm_tool, only_without_brep, tp, factors, texts, |face| {
        if is_new {
            Builder.add(&shell, face)?;
        }
        Ok(())
    })?;
    let made = match linked {
        Some(linked) => linked,
        None => {
            let made = Builder.make_solid();
            Builder.add(&made, &shell)?;
            made.into_shape()
        }
    };
    Ok((Some(made), !is_new && all_have_geom))
}
