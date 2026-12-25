// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeFacetedBrep`.

use super::builder::build;
use super::{add_results, tessellated_solid, Tool};
use crate::entities::step_shape as ss;
use crate::entities::step_visual::TessellatedItem;
use crate::entities::Handle;
use crate::error::Result;
use crate::geom_to_step::item;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_classify::brep_class3d::outer_shell;
use occt_topo::{Shell, Solid};

type Made = Result<(Handle<ss::FacetedBrep>, Handle<TessellatedItem>)>;

fn make(model: &mut StepModel, s: &Shell, fp: &mut FinderProcess, factors: &StepFactors, not_mapped: &str) -> Made {
    if !s.closed() {
        fp.add_warning(s, " Shell not closed; not mapped to FacetedBrep");
        return Ok((None, None));
    }
    let mut tool = Tool::new(true, model.parameters.write_surface_curve_mode);
    let built = build(model, s, &mut tool, fp, model.parameters.write_tessellated, factors)?;
    add_results(fp, &tool)?;
    let Ok(built) = built else {
        fp.add_warning(s, not_mapped);
        return Ok((None, None));
    };
    let outer = model.cast::<ss::ClosedShell>(built.item);
    let base = ss::ManifoldSolidBrep { base: ss::SolidModel { base: item() }, outer: outer.map(Into::into) };
    Ok((Some(model.make(ss::FacetedBrep { base })), built.tessellated))
}

/// `TopoDSToStep_MakeFacetedBrep(TopoDS_Shell)`. Without a brep: not done. The tessellated item is there if the parameters
/// of the model ask for one.
pub fn make_faceted_brep_of_shell(model: &mut StepModel, s: &Shell, fp: &mut FinderProcess, factors: &StepFactors) -> Made {
    make(model, s, fp, factors, " Closed Shell not mapped to FacetedBrep")
}

/// `TopoDSToStep_MakeFacetedBrep(TopoDS_Solid)`: of the outer shell. The test for a tessellated shell is the wrong way round
/// in OCCT: it follows a null handle where there is none, and forgets one that is there.
pub fn make_faceted_brep(model: &mut StepModel, s: &Solid, fp: &mut FinderProcess, factors: &StepFactors) -> Made {
    let Some(outer) = outer_shell(s)? else {
        fp.add_warning(s, " Solid contains no Outer Shell to be mapped to FacetedBrep");
        return Ok((None, None));
    };
    let (brep, shell) = make(model, &outer, fp, factors, " Closed Outer Shell from Solid not mapped to FacetedBrep")?;
    let solid = shell.map(|shell| tessellated_solid(model, &[shell], brep.map(Into::into)));
    Ok((brep, solid))
}
