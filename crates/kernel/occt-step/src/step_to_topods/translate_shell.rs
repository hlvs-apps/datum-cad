// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepToTopoDS_TranslateShell`.

use super::translate_face::{own_shape, translate_face_surface, translate_tessellated_face};
use super::{NmTool, Tool};
use crate::entities::step_shape as ss;
use crate::entities::step_visual as sv;
use crate::entities::{Handle, Ref};
use crate::error::Result;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::TransientProcess;
use occt_topo::brep::tool as bt;
use occt_topo::{Builder, Shape, ShapeEnum};

/// `CfsFacesValue(1)` to `CfsFacesValue(NbCfsFaces())`: an oriented shell has those of the shell that it turns.
fn faces_of(model: &StepModel, faces: Ref<ss::ConnectedFaceSet>) -> &[Handle<ss::Face>] {
    // More of them in each other are a ring.
    const DEEPEST: usize = 100;
    let mut at = faces;
    for _ in 0..DEEPEST {
        let inner = if let Some(s) = model.get::<ss::OrientedClosedShell>(at) {
            s.closed_shell_element.map(Into::into)
        } else if let Some(s) = model.get::<ss::OrientedOpenShell>(at) {
            s.open_shell_element.map(Into::into)
        } else {
            return &model[at].cfs_faces;
        };
        match inner {
            Some(inner) => at = inner,
            None => break,
        }
    }
    &[]
}

/// `StepToTopoDS_TranslateShell::Init(StepShape_ConnectedFaceSet)`.
pub fn translate_shell(
    model: &StepModel,
    faces: Ref<ss::ConnectedFaceSet>,
    tool: &mut Tool,
    nm_tool: &mut NmTool,
    tp: &mut TransientProcess,
    preci: f64,
    factors: &StepFactors,
) -> Result<Option<Shape>> {
    if let Some(found) = tool.find(faces) {
        return Ok(Some(found.clone()));
    }
    let shell = Builder.make_shell();
    for &face in faces_of(model, faces) {
        let Some(face_surface) = model.cast::<ss::FaceSurface>(face) else {
            let text = " Face is not of FaceSurface Type; not mapped to TopoDS";
            match face {
                Some(face) => tp.add_warning(face, text),
                None => tp.add_warning(faces, text),
            }
            continue;
        };
        match translate_face_surface(model, face_surface, tool, nm_tool, tp, preci, factors)? {
            Some(face) => Builder.add(&shell, &face)?,
            None => tp.add_warning(face_surface, " a Face from Shell not mapped to TopoDS"),
        }
    }
    shell.set_closed(bt::is_closed(&shell));
    tool.bind(faces, &shell, tp)?;
    Ok(Some(shell.into_shape()))
}

/// The items of a shell or a solid: gives the faces they belong to their triangulations. `add` gets the faces. Whether all
/// of them have surfaces.
pub(super) fn tessellated_faces(
    model: &StepModel,
    items: &[Handle<sv::TessellatedStructuredItem>],
    nm_tool: &mut NmTool,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
    texts: [&str; 2],
    mut add: impl FnMut(&Shape) -> Result<()>,
) -> Result<bool> {
    let mut all_have_geom = true;
    for item in items.iter().copied().flatten() {
        let Some(face) = model.cast::<sv::TessellatedFace>(item) else {
            tp.add_warning(item, texts[1]);
            continue;
        };
        match translate_tessellated_face(model, face, nm_tool, only_without_brep, tp, factors)? {
            (Some(made), has_geom) => {
                add(&made)?;
                all_have_geom &= has_geom;
            }
            (None, _) => tp.add_warning(item, texts[0]),
        }
    }
    Ok(all_have_geom)
}

/// `StepToTopoDS_TranslateShell::Init(StepVisual_TessellatedShell)`.
pub fn translate_tessellated_shell(
    model: &StepModel,
    shell: Ref<sv::TessellatedShell>,
    nm_tool: &mut NmTool,
    only_without_brep: bool,
    tp: &mut TransientProcess,
    factors: &StepFactors,
) -> Result<(Option<Shape>, bool)> {
    let s = &model[shell];
    let linked = own_shape(tp, s.topological_link, ShapeEnum::Shell);
    let is_new = linked.is_none();
    let made = linked.unwrap_or_else(|| Builder.make_shell().into_shape());
    let texts = [
        " Triangulated face if not mapped to TopoDS",
        " Face is not of TriangulatedFace Type; not mapped to TopoDS",
    ];
    let all_have_geom = tessellated_faces(model, &s.items, nm_tool, only_without_brep, tp, factors, texts, |face| {
        if is_new {
            Builder.add(&made, face)?;
        }
        Ok(())
    })?;
    made.set_closed(bt::is_closed(&made));
    Ok((Some(made), !is_new && all_have_geom))
}
