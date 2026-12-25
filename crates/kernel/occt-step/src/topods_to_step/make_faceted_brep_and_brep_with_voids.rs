// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeFacetedBrepAndBrepWithVoids`.

use super::builder::build;
use super::make_brep_with_voids::void;
use super::{add_results, Tool};
use crate::destep::Tessellated;
use crate::entities::step_shape as ss;
use crate::entities::Handle;
use crate::error::{OrNull, Result};
use crate::geom_to_step::item;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_classify::brep_class3d::outer_shell;
use occt_topo::topods::Iterator as TIter;
use occt_topo::{ShapeEnum, Solid};

/// `TopoDSToStep_MakeFacetedBrepAndBrepWithVoids(TopoDS_Solid)`. OCCT never asks for the tessellation here, and it writes
/// edges with curves, not polygons.
pub fn make_faceted_brep_and_brep_with_voids(
    model: &mut StepModel,
    s: &Solid,
    fp: &mut FinderProcess,
    factors: &StepFactors,
) -> Result<Handle<ss::FacetedBrepAndBrepWithVoids>> {
    let mut outer = None;
    let mut voids = Vec::new();
    if let Some(outer_shell) = outer_shell(s)? {
        for shell in TIter::of(s).filter(|s| s.shape_type() == ShapeEnum::Shell) {
            if !shell.closed() {
                fp.add_warning(&shell, " Shell from Solid not closed; not mapped to FacetedBrepAndBrepWithVoids");
                continue;
            }
            let mut tool = Tool::new(false, model.parameters.write_surface_curve_mode);
            let built = build(model, &shell, &mut tool, fp, Tessellated::Off, factors)?;
            add_results(fp, &tool)?;
            let Ok(built) = built else {
                fp.add_warning(&shell, " Shell from Solid not mapped to FacetedBrepAndBrepWithVoids");
                continue;
            };
            let closed = model.cast::<ss::ClosedShell>(built.item);
            if outer_shell.is_equal(&shell) {
                outer = closed;
            } else {
                voids.push(void(model, closed.or_null("a closed shell")?, true));
            }
        }
    }
    if voids.is_empty() {
        fp.add_warning(s, " Solid contains no Shell to be mapped to FacetedBrepAndBrepWithVoids");
        return Ok(None);
    }
    let base = ss::ManifoldSolidBrep { base: ss::SolidModel { base: item() }, outer: outer.map(Into::into) };
    Ok(Some(model.make(ss::FacetedBrepAndBrepWithVoids { base, voids })))
}
