// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeManifoldSolidBrep`.

use super::builder::build;
use super::{add_results, closed_shell, tessellated_solid, Tool};
use crate::entities::step_shape as ss;
use crate::entities::step_visual::TessellatedItem;
use crate::entities::Handle;
use crate::error::Result;
use crate::geom_to_step::item;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_classify::brep_class3d::outer_shell;
use occt_topo::{Shell, Solid};

type Made = Result<(Handle<ss::ManifoldSolidBrep>, Handle<TessellatedItem>)>;

fn make(model: &mut StepModel, s: &Shell, fp: &mut FinderProcess, factors: &StepFactors) -> Made {
    let mut tool = Tool::new(false, model.parameters.write_surface_curve_mode);
    let built = build(model, s, &mut tool, fp, model.parameters.write_tessellated, factors)?;
    add_results(fp, &tool)?;
    let Ok(built) = built else { return Ok((None, None)) };
    let brep = closed_shell(model, built.item).map(|outer| {
        model.make(ss::ManifoldSolidBrep { base: ss::SolidModel { base: item() }, outer: Some(outer.into()) })
    });
    Ok((brep, built.tessellated))
}

/// `TopoDSToStep_MakeManifoldSolidBrep(TopoDS_Shell)`. Both are `None`: not done. The tessellated item is there if the
/// parameters of the model ask for one.
pub fn make_manifold_solid_brep_of_shell(model: &mut StepModel, s: &Shell, fp: &mut FinderProcess, factors: &StepFactors) -> Made {
    let made = make(model, s, fp, factors)?;
    if made.0.is_none() && made.1.is_none() {
        fp.add_warning(s, " Closed Shell not mapped to ManifoldSolidBrep");
    }
    Ok(made)
}

/// `TopoDSToStep_MakeManifoldSolidBrep(TopoDS_Solid)`: of the outer shell.
pub fn make_manifold_solid_brep(model: &mut StepModel, s: &Solid, fp: &mut FinderProcess, factors: &StepFactors) -> Made {
    let Some(outer) = outer_shell(s)? else {
        fp.add_warning(s, " Outer Shell is null; not mapped to ManifoldSolidBrep ");
        return Ok((None, None));
    };
    let (brep, shell) = make(model, &outer, fp, factors)?;
    if brep.is_none() && shell.is_none() {
        fp.add_warning(&outer, " Outer Shell of Solid not mapped to ManifoldSolidBrep");
    }
    let solid = shell.map(|shell| tessellated_solid(model, &[shell], brep));
    Ok((brep, solid))
}
