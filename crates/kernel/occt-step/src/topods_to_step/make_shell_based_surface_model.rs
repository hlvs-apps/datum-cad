// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `TopoDSToStep_MakeShellBasedSurfaceModel`.

use super::builder::build;
use super::{add_result, add_results, topological_item, Tool};
use crate::destep::{StepSchema, Tessellated};
use crate::entities::step_shape as ss;
use crate::entities::step_visual::TessellatedItem;
use crate::entities::{Handle, Ref, ToAny};
use crate::error::Result;
use crate::geom_to_step::item;
use crate::step_data::{StepFactors, StepModel};
use crate::transfer::FinderProcess;
use occt_topo::topods::Iterator as TIter;
use occt_topo::{Face, Shape, ShapeEnum, Shell, Solid};

/// What came out, and whether it is done: a face of which nothing could be written is not. The tessellated item is there if
/// the parameters of the model ask for one.
type Made = Result<(Handle<ss::ShellBasedSurfaceModel>, Handle<TessellatedItem>)>;

/// Only files of the schema AP242 can hold a tessellation.
fn wanted(model: &StepModel, s: &Shape, fp: &mut FinderProcess) -> Tessellated {
    if model.parameters.write_schema == StepSchema::Ap242Dis {
        return model.parameters.write_tessellated;
    }
    fp.add_warning(s, " Tessellation can not be exported into not AP242");
    Tessellated::Off
}

fn surface_model(model: &mut StepModel, shells: Vec<ss::Shell>) -> Ref<ss::ShellBasedSurfaceModel> {
    model.make(ss::ShellBasedSurfaceModel { base: item(), sbsm_boundary: shells })
}

/// `TopoDSToStep_MakeShellBasedSurfaceModel(TopoDS_Face)`.
pub fn make_shell_based_surface_model_of_face(model: &mut StepModel, s: &Face, fp: &mut FinderProcess, factors: &StepFactors) -> Made {
    let wanted = wanted(model, s, fp);
    let mut tool = Tool::new(false, model.parameters.write_surface_curve_mode);
    let built = build(model, s, &mut tool, fp, wanted, factors)?;
    add_results(fp, &tool)?;
    let Ok(built) = built else {
        fp.add_warning(s, " Single Face not mapped to ShellBasedSurfaceModel");
        return Ok((None, None));
    };
    let made = model.cast::<ss::FaceSurface>(built.item).map(|face| {
        let base = ss::ConnectedFaceSet { base: topological_item(), cfs_faces: vec![Some(face.into())] };
        let shell = model.make(ss::OpenShell { base });
        surface_model(model, vec![ss::Shell(shell.to_any())])
    });
    Ok((made, built.tessellated))
}

/// `TopoDSToStep_MakeShellBasedSurfaceModel(TopoDS_Shell)`.
pub fn make_shell_based_surface_model_of_shell(model: &mut StepModel, s: &Shell, fp: &mut FinderProcess, factors: &StepFactors) -> Made {
    let wanted = wanted(model, s, fp);
    let mut tool = Tool::new(false, model.parameters.write_surface_curve_mode);
    let built = build(model, s, &mut tool, fp, wanted, factors)?;
    let mut result = (None, None);
    if let Ok(built) = built {
        if let Some(shell) = built.item {
            let made = surface_model(model, vec![ss::Shell(shell.to_any())]);
            add_result(fp, s, made)?;
            result.0 = Some(made);
        }
        result.1 = built.tessellated;
    } else {
        fp.add_warning(s, " Shell not mapped to ShellBasedSurfaceModel");
    }
    add_results(fp, &tool)?;
    Ok(result)
}

/// `TopoDSToStep_MakeShellBasedSurfaceModel(TopoDS_Solid)`: of all shells. OCCT makes a set of the tessellated shells, too,
/// but hands it to nobody; it is left out here.
pub fn make_shell_based_surface_model(model: &mut StepModel, s: &Solid, fp: &mut FinderProcess, factors: &StepFactors) -> Made {
    // The message goes to no shape.
    let wanted = wanted(model, &Shape::default(), fp);
    let mut shells = Vec::new();
    for shell in TIter::of(s).filter(|s| s.shape_type() == ShapeEnum::Shell) {
        let mut tool = Tool::new(false, model.parameters.write_surface_curve_mode);
        let built = build(model, &shell, &mut tool, fp, wanted, factors)?;
        add_results(fp, &tool)?;
        match built {
            Ok(built) => shells.extend(built.item.map(|item| ss::Shell(item.to_any()))),
            Err(_) => fp.add_warning(&shell, " Shell from Solid not mapped to ShellBasedSurfaceModel"),
        }
    }
    if shells.is_empty() {
        fp.add_warning(s, " Solid contains no Shell to be mapped to ShellBasedSurfaceModel");
        return Ok((None, None));
    }
    Ok((Some(surface_model(model, shells)), None))
}
