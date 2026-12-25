// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The functions of `topods_to_step` one by one, and `ActorWrite` in every mode: the same text as from OCCT
//! (`oracle/step_topods_write.cpp`).

use occt_step::destep::{Parameters, StepModelType, StepSchema, Tessellated};
use occt_step::entities::ToAny;
use occt_step::step_control::ActorWrite;
use occt_step::step_data::{StepFactors, StepModel, StepWriter};
use occt_step::topods_to_step::faceted_tool::check_topods_shape;
use occt_step::topods_to_step::make_brep_with_voids::make_brep_with_voids;
use occt_step::topods_to_step::make_faceted_brep::make_faceted_brep_of_shell;
use occt_step::topods_to_step::make_faceted_brep_and_brep_with_voids::make_faceted_brep_and_brep_with_voids;
use occt_step::topods_to_step::make_geometric_curve_set::make_geometric_curve_set;
use occt_step::topods_to_step::make_manifold_solid_brep::{make_manifold_solid_brep, make_manifold_solid_brep_of_shell};
use occt_step::topods_to_step::make_shell_based_surface_model::{
    make_shell_based_surface_model, make_shell_based_surface_model_of_shell,
};
use occt_step::topods_to_step::FacetedError;
use occt_step::transfer::FinderProcess;
use occt_step::Result;
use occt_testkit::golden;
use occt_topo::{topods, Explorer, Shape, ShapeEnum};
use serde_json::{json, Value};

fn text(model: &StepModel) -> Value {
    let mut writer = StepWriter::new(model);
    writer.send_model().unwrap();
    String::from_utf8(writer.finish().0).unwrap().into()
}

fn model(tessellated: u64) -> StepModel {
    let write_tessellated = [Tessellated::Off, Tessellated::On, Tessellated::OnNoBRep][tessellated as usize];
    StepModel::new(Parameters { write_schema: StepSchema::Ap242Dis, write_tessellated, ..Parameters::from_static() })
}

fn made<A: ToAny, B: ToAny>(
    tessellated: u64,
    make: impl FnOnce(&mut StepModel, &mut FinderProcess, &StepFactors) -> Result<(A, B)>,
) -> Value {
    let mut model = model(tessellated);
    match make(&mut model, &mut FinderProcess::default(), &StepFactors::default()) {
        Ok((a, b)) if a.to_any().is_none() && b.to_any().is_none() => Value::Null,
        Ok((a, b)) => {
            model.add_with_refs(a);
            model.add_with_refs(b);
            text(&model)
        }
        Err(e) => format!("EXCEPTION {e}").into(),
    }
}

fn check_class(s: &Shape, name: &str, tessellated: u64) -> Value {
    let part = |kind| Explorer::find(s, kind).current().clone();
    let shell = || topods::shell(&part(ShapeEnum::Shell)).unwrap();
    let solid = || topods::solid(&part(ShapeEnum::Solid)).unwrap();
    let none = None::<occt_step::entities::Ref>;
    match name {
        "GeometricCurveSet" => made(tessellated, |m, _, f| Ok((make_geometric_curve_set(m, s, f)?, none))),
        "ManifoldSolidBrep of shell" => made(tessellated, |m, fp, f| make_manifold_solid_brep_of_shell(m, &shell(), fp, f)),
        "FacetedBrep of shell" => made(tessellated, |m, fp, f| make_faceted_brep_of_shell(m, &shell(), fp, f)),
        "ShellBasedSurfaceModel of shell" => {
            made(tessellated, |m, fp, f| make_shell_based_surface_model_of_shell(m, &shell(), fp, f))
        }
        "ManifoldSolidBrep" => made(tessellated, |m, fp, f| make_manifold_solid_brep(m, &solid(), fp, f)),
        "BrepWithVoids" => made(tessellated, |m, fp, f| make_brep_with_voids(m, &solid(), fp, f)),
        "FacetedBrepAndBrepWithVoids" => {
            made(tessellated, |m, fp, f| Ok((make_faceted_brep_and_brep_with_voids(m, &solid(), fp, f)?, none)))
        }
        "ShellBasedSurfaceModel" => made(tessellated, |m, fp, f| make_shell_based_surface_model(m, &solid(), fp, f)),
        "faceted" => json!(match check_topods_shape(s).unwrap() {
            Ok(()) => 0,
            Err(FacetedError::SurfaceNotPlane) => 1,
            Err(FacetedError::PCurveNotLinear) => 2,
        }),
        _ => panic!("no class {name}"),
    }
}

const MODES: [StepModelType; 8] = [
    StepModelType::AsIs,
    StepModelType::ManifoldSolidBrep,
    StepModelType::BrepWithVoids,
    StepModelType::FacetedBrep,
    StepModelType::FacetedBrepAndBrepWithVoids,
    StepModelType::ShellBasedSurfaceModel,
    StepModelType::GeometricCurveSet,
    StepModelType::Hybrid,
];

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_entities_as_occt() {
    let (mut nb, mut wrong) = (0, Vec::new());
    let mut check = |title: String, rust: Value, occt: &Value| {
        nb += 1;
        if rust != *occt {
            wrong.push(title.clone());
            let lines = |v: &Value| v.as_str().unwrap_or("nothing").lines().map(str::to_string).collect::<Vec<_>>();
            let (a, b) = (lines(&rust), lines(occt));
            let at = (0..a.len().max(b.len())).find(|&i| a.get(i) != b.get(i)).unwrap_or(0);
            println!("{title}, line {}:\n  Rust {:?}\n  OCCT {:?}", at + 1, a.get(at), b.get(at));
        }
    };
    for case in golden("step_topods_write") {
        let tessellated = case["tessellated"].as_u64().unwrap();
        let title = format!("{} {tessellated}", case["name"]);
        let read = || occt_topo::brep_tools::read(case["input"].as_str().unwrap()).unwrap().shape;
        for (name, occt) in case["made"].as_object().unwrap() {
            check(format!("{title} {name}"), check_class(&read(), name, tessellated), occt);
        }
        for (i, mode) in MODES.into_iter().enumerate() {
            let shape = read();
            let mut actor = ActorWrite { mode, ..ActorWrite::default() };
            check(format!("{title} recognized as {mode:?}"), actor.recognize(&shape).unwrap().into(), &case["recognized"][i]);
            if mode == StepModelType::FacetedBrep {
                continue;
            }
            let mut model = model(tessellated);
            let all = actor.transfer(&mut model, &shape, &mut FinderProcess::default()).unwrap().unwrap();
            all.transients().for_each(|e| model.add_with_refs(e));
            check(format!("{title} as {mode:?}"), text(&model), &case["transferred"][i]);
        }
    }
    println!("{nb} compared, {} differ", wrong.len());
    assert!(nb > 0 && wrong.is_empty(), "{wrong:#?}");
}
