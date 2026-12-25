// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What `geom_to_step` makes of curves, surfaces, placements and transformations: the same text as from OCCT
//! (`oracle/step_geom_write.cpp`).

use occt_step::destep::Parameters;
use occt_step::entities::{Any, Handle};
use occt_step::geom_to_step::make_axis1_placement::make_axis1_placement2d;
use occt_step::geom_to_step::make_axis2_placement2d::make_axis2_placement2d_of_space;
use occt_step::geom_to_step::make_axis2_placement3d::make_axis2_placement3d_of_trsf;
use occt_step::geom_to_step::make_cartesian_transformation_operator::make_cartesian_transformation_operator;
use occt_step::geom_to_step::make_curve::{make_curve, make_curve2d};
use occt_step::geom_to_step::make_polyline::{make_polyline, make_polyline2d};
use occt_step::geom_to_step::make_surface::make_surface;
use occt_step::step_data::{StepFactors, StepModel, StepWriter};
use occt_gp::{Ax2, Ax2d, Dir, Dir2d, Pnt, Pnt2d};
use occt_step::{Result, StepError};
use occt_testkit::{f, golden};
use occt_topo::brep::tool;
use occt_topo::top_exp::Explorer;
use occt_topo::topods::Iterator;
use occt_topo::{topods, Shape, ShapeEnum};
use serde_json::Value;

/// The text of a file with what `make` makes, or what stands for the error or for no result.
fn written(make: impl FnOnce(&mut StepModel) -> Result<Handle<Any>>) -> Value {
    let mut model = StepModel::new(Parameters::default());
    match make(&mut model) {
        Ok(None) => Value::Null,
        Ok(entity) => {
            model.add_with_refs(entity);
            let mut writer = StepWriter::new(&model);
            writer.send_model().unwrap();
            String::from_utf8(writer.finish().0).unwrap().into()
        }
        Err(StepError::Raised(text)) => format!("EXCEPTION {text}").into(),
        Err(e) => format!("ERROR {e}").into(),
    }
}

fn answer(s: &Shape, factors: &StepFactors) -> Value {
    match s.shape_type() {
        ShapeEnum::Edge => {
            let curve = tool::curve(&topods::edge(s).unwrap()).0.unwrap();
            written(|m| Ok(make_curve(m, &curve, factors)?.map(Into::into)))
        }
        ShapeEnum::Vertex => {
            let t = s.location().transformation();
            let mut a = Ax2::from_pnt_dir(Pnt::new(1., 2., 3.), Dir::new(1., 2., 2.).unwrap());
            a.transform(t);
            let p = Pnt2d::new(a.location().x(), a.location().y());
            let d = Dir2d::new(a.x_direction().x() + 2., a.x_direction().y()).unwrap();
            let points = [*a.location(), Pnt::new(4., 5., 6.).transformed(t)];
            let points2d = [p, Pnt2d::new(points[1].x(), points[1].z())];
            Value::Array(vec![
                written(|m| Ok(Some(make_axis2_placement3d_of_trsf(m, t, factors)?.into()))),
                written(|m| Ok(Some(make_cartesian_transformation_operator(m, t, factors)?.into()))),
                written(|m| Ok(Some(make_axis1_placement2d(m, &Ax2d::new(p, d)).into()))),
                written(|m| Ok(Some(make_axis2_placement2d_of_space(m, &a, factors).into()))),
                written(|m| Ok(Some(make_polyline(m, &points, factors).into()))),
                written(|m| Ok(Some(make_polyline2d(m, &points2d).into()))),
            ])
        }
        _ => {
            let face = topods::face(s).unwrap();
            let edge = Explorer::find(s, ShapeEnum::Edge);
            if edge.more() {
                let curve = tool::curve_on_surface(&topods::edge(edge.current()).unwrap(), &face).0.unwrap();
                return written(|m| Ok(make_curve2d(m, &curve)?.map(Into::into)));
            }
            let surface = tool::surface(&face).0.unwrap();
            written(|m| Ok(make_surface(m, &surface, factors)?.map(Into::into)))
        }
    }
}

fn compare(name: &str) {
    let (mut nb, mut wrong) = (0, 0);
    for (round, case) in golden(name).iter().enumerate() {
        let input = occt_topo::brep_tools::read(case["input"].as_str().unwrap()).unwrap().shape;
        let mut factors = StepFactors::default();
        factors.initialize(f(&case["unit"]), 1., 1.);
        for (i, (part, occt)) in Iterator::of(&input).zip(case["output"].as_array().unwrap()).enumerate() {
            nb += 1;
            let rust = answer(&part, &factors);
            if rust != *occt {
                wrong += 1;
                if wrong < 4 {
                    println!("round {round}, part {i}:\n{rust:#}\nOCCT:\n{occt:#}");
                }
            }
        }
    }
    println!("{nb} compared, {wrong} differ");
    assert!(nb > 100 && wrong == 0);
}

#[test]
fn same_text_as_occt() {
    compare("step_geom_write");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_text_as_occt_many() {
    compare("step_geom_write_many");
}
