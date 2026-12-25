// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeBrepWithVoids`.

use super::builder::build;
use super::{add_results, closed_shell, tessellated_solid, topological_item, Tool};
use crate::destep::Tessellated;
use crate::entities::step_shape as ss;
use crate::entities::step_visual::TessellatedItem;
use crate::entities::{Handle, Ref};
use crate::error::{Result, StepError};
use crate::geom_to_step::item;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_classify::brep_class3d::outer_shell;
use occt_topo::topods::Iterator as TIter;
use occt_topo::{ShapeEnum, Solid};

/// A shell inside of a solid.
pub(super) fn void(model: &mut StepModel, shell: Ref<ss::ClosedShell>, orientation: bool) -> Handle<ss::OrientedClosedShell> {
    let base = ss::ClosedShell { base: ss::ConnectedFaceSet { base: topological_item(), cfs_faces: Vec::new() } };
    Some(model.make(ss::OrientedClosedShell { base, closed_shell_element: Some(shell), orientation }))
}

/// `TopoDSToStep_MakeBrepWithVoids(TopoDS_Solid)`. Both are `None`: not done. The tessellated item is there if the
/// parameters of the model ask for one.
pub fn make_brep_with_voids(
    model: &mut StepModel,
    s: &Solid,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<(Handle<ss::BrepWithVoids>, Handle<TessellatedItem>)> {
    let pcurve_mode = model.parameters.write_surface_curve_mode;
    // Without geometry it cannot be told which one is outside.
    let outer_shell = match outer_shell(s).map_err(StepError::from) {
        Err(e) if e.is_unported() => return Err(e),
        found => found.ok().flatten(),
    };

    let mut outer = None;
    let mut voids = Vec::new();
    let mut shells = Vec::new();
    // The builder of the C++ keeps its results from one shell to the next.
    let mut has_item = false;
    let mut last = None;
    for shell in TIter::of(s).filter(|s| s.shape_type() == ShapeEnum::Shell) {
        let is_outer = outer_shell.as_ref().map(|o| o.is_equal(&shell));
        // Voids are turned over: in a file every shell looks out of the material that it alone would hold.
        let turned = if is_outer == Some(false) { shell.reversed() } else { shell.clone() };
        let mut tool = Tool::new(false, pcurve_mode);
        let wanted = match model.parameters.write_tessellated {
            Tessellated::OnNoBRep if has_item => Tessellated::Off,
            wanted => wanted,
        };
        let built = build(model, &turned, &mut tool, fp, wanted, factors)?;
        add_results(fp, &tool)?;
        let Ok(built) = built else { continue };
        has_item |= built.item.is_some();
        last = built.tessellated.or(last);
        shells.extend(last);
        let closed = closed_shell(model, built.item);
        match (is_outer, closed) {
            (Some(true), Some(_)) => outer = closed,
            (Some(false), Some(closed)) => voids.push(void(model, closed, false)),
            _ => {}
        }
    }

    let brep = (!voids.is_empty()).then(|| {
        let base = ss::ManifoldSolidBrep { base: ss::SolidModel { base: item() }, outer: outer.map(Into::into) };
        model.make(ss::BrepWithVoids { base, voids })
    });
    let solid = (!shells.is_empty()).then(|| tessellated_solid(model, &shells, brep.map(Into::into)));
    Ok((brep, solid))
}
