// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What `StepToGeom` makes of points, curves, surfaces, placements and transformations: the same shapes as OCCT, written
//! as text. The inputs come from `oracle/step_geom_inputs.py`, the outputs from `oracle/step_to_geom.cpp`.

use std::sync::Arc;

use occt_geom::geom2d::{Curve2d, Line2d};
use occt_geom::{GeomCurve, Curve, Line, Plane, Surface};
use occt_gp::{Ax3, Pnt, Trsf};
use occt_step::destep::Parameters;
use occt_step::entities::{step_geom as sg, Any, Ref};
use occt_step::step_data::{StepFactors, StepModel};
use occt_step::step_file::step_file_read;
use occt_step::step_to_geom as to_geom;
use occt_step::Result;
use occt_testkit::{f, golden, ulps};
use occt_topo::{Builder, Compound, Face, Shape};
use serde_json::Value;

struct Case {
    occt: Vec<String>,
    all: Compound,
    plane: Face,
    log: Vec<String>,
}

impl Case {
    fn add(&self, shape: &Shape) {
        Builder.add(&self.all, shape).unwrap();
    }
    fn point(&self, p: Pnt) {
        self.add(&Builder.make_vertex(&p, 1e-7));
    }
    fn curve(&self, c: Curve) {
        self.add(&Builder.make_edge(Some(Arc::new(c)), 1e-7));
    }
    fn curve2d(&self, c: Curve2d) {
        let e = Builder.make_edge_empty();
        Builder.update_edge_pcurve_face(&e, Some(Arc::new(c)), &self.plane, 1e-7).unwrap();
        self.add(&e);
    }
    fn surface(&self, s: Surface) {
        self.add(&Builder.make_face(Some(Arc::new(s)), 1e-7));
    }
    fn run<T>(&mut self, i: i32, kind: &str, made: Result<Option<T>>, add: impl Fn(&Self, T)) {
        // OCCT divided by zero.
        let wrong = format!("{i} {kind} wrong");
        if self.occt.contains(&wrong) {
            return self.log.push(wrong);
        }
        let what = match made {
            Ok(Some(x)) => {
                add(self, x);
                "done"
            }
            Ok(None) => "none",
            Err(_) => "raised",
        };
        self.log.push(format!("{i} {kind} {what}"));
    }
    fn both(&mut self, i: i32, kind: &str, p: Option<Pnt>, q: Option<Pnt>) {
        let word = |p: Option<Pnt>| if p.is_some() { "done" } else { "none" };
        for p in [p, q].into_iter().flatten() {
            self.point(p);
        }
        self.log.push(format!("{i} {kind} {} {}", word(p), word(q)));
    }
    fn trsf(&mut self, i: i32, kind: &str, made: Result<Option<Trsf>>) {
        let what = match made {
            Ok(Some(t)) => {
                let v = (0..12).map(|k| t.value(k / 4 + 1, k % 4 + 1).unwrap());
                let text: String = v.map(|x| occt_topo::brep_tools::fmt::g(x, 17) + " ").collect();
                format!("{text}{} {}", occt_topo::brep_tools::fmt::g(t.scale_factor(), 17), t.form() as i32)
            }
            Ok(None) => "none".into(),
            Err(_) => "raised".into(),
        };
        self.log.push(format!("{i} {kind} {what}"));
    }
}

fn translate(text: &str, factors: &StepFactors, occt: Vec<String>) -> (Vec<String>, String) {
    let mut model = StepModel::new(Parameters::from_static());
    step_file_read(text.as_bytes().to_vec(), &mut model).unwrap();
    let plane = Builder.make_face(Some(Arc::new(Surface::Plane(Plane::new(Ax3::default())))), 1e-7);
    let mut c = Case { occt, all: Builder.make_compound(), plane, log: Vec::new() };
    let m = &model;
    for (i, e) in (1..).zip(model.entities().collect::<Vec<Ref<Any>>>()) {
        if let Some(x) = m.cast::<sg::Curve>(e) {
            c.run(i, "c3", to_geom::make_curve(m, x, factors), Case::curve);
            c.run(i, "c2", to_geom::make_curve2d(m, x, factors), Case::curve2d);
        } else if let Some(x) = m.cast::<sg::Surface>(e) {
            c.run(i, "s", to_geom::make_surface(m, x, factors), Case::surface);
        } else if let Some(x) = m.cast::<sg::CartesianPoint>(e) {
            let p = to_geom::make_cartesian_point(m, x, factors).unwrap();
            let q = to_geom::make_cartesian_point2d(m, x, factors).unwrap();
            c.both(i, "p", p, q.map(|q| Pnt::new(q.x(), q.y(), 0.)));
        } else if let Some(x) = m.cast::<sg::Direction>(e) {
            let p = to_geom::make_direction(m, x).unwrap();
            let q = to_geom::make_direction2d(m, x).unwrap();
            c.both(i, "d", p.map(|d| Pnt::new(d.x(), d.y(), d.z())), q.map(|q| Pnt::new(q.x(), q.y(), 0.)));
        } else if let Some(x) = m.cast::<sg::Vector>(e) {
            let p = to_geom::make_vector_with_magnitude(m, x, factors).unwrap();
            let q = to_geom::make_vector_with_magnitude2d(m, x).unwrap();
            c.both(i, "v", p.map(|d| Pnt::new(d.x(), d.y(), d.z())), q.map(|q| Pnt::new(q.x(), q.y(), 0.)));
        } else if let Some(x) = m.cast::<sg::Axis1Placement>(e) {
            c.run(i, "a1", to_geom::make_axis1_placement(m, x, factors), |c, a| c.curve(Curve::Line(Line::new(a))));
        } else if let Some(x) = m.cast::<sg::Axis2Placement3d>(e) {
            let made = to_geom::make_axis2_placement(m, x, factors);
            c.run(i, "a3", made, |c, a| c.surface(Surface::Plane(Plane::new(Ax3::from_ax2(&a)))));
        } else if let Some(x) = m.cast::<sg::SuParameters>(e) {
            let made = to_geom::make_axis2_placement_su(m, x);
            c.run(i, "su", made, |c, a| c.surface(Surface::Plane(Plane::new(Ax3::from_ax2(&a)))));
        } else if let Some(x) = m.cast::<sg::Axis2Placement2d>(e) {
            c.run(i, "a2", to_geom::make_axis_placement(m, x, factors), |c, a| c.curve2d(Curve2d::Line(Line2d::new(a))));
        } else if let Some(x) = m.cast::<sg::CartesianTransformationOperator3d>(e) {
            c.trsf(i, "t3", to_geom::make_transformation3d(m, x, factors));
        } else if let Some(x) = m.cast::<sg::CartesianTransformationOperator2d>(e) {
            c.trsf(i, "t2", to_geom::make_transformation2d(m, x, factors).map(|t| t.map(|t| Trsf::from_trsf2d(&t))));
        }
    }
    (c.log, occt_topo::brep_tools::write(&c.all))
}

/// How far the numbers of two lines are from each other. `None`: something else is different.
fn ulps_between(a: &str, b: &str) -> Option<u64> {
    let (a, b): (Vec<&str>, Vec<&str>) = (a.split(' ').collect(), b.split(' ').collect());
    if a.len() != b.len() {
        return None;
    }
    let mut most = 0;
    for (a, b) in a.iter().zip(&b).filter(|(a, b)| a != b) {
        most = most.max(ulps(a.parse().ok()?, b.parse().ok()?));
    }
    Some(most)
}

/// `last_digit`: in how many lines a number may differ in the last digit, since the projection of a point on a hyperbola
/// solves an equation of the fourth degree. `degenerate`: entities, and what follows from them, that OCCT makes with numbers
/// that are none, of an ellipse without a second radius and of a curve that is scaled by zero.
fn compare(name: &str, last_digit: usize, degenerate: usize) {
    let (mut wrong, mut compared, mut nearly) = (Vec::new(), 0, 0);
    for (i, case) in golden(name).iter().enumerate() {
        let mut factors = StepFactors::default();
        factors.initialize(f(&case["factors"][0]), f(&case["factors"][1]), 1.);
        let occt: Vec<String> = case["log"].as_array().unwrap().iter().map(|l: &Value| l.as_str().unwrap().into()).collect();
        let (log, brep) = translate(case["input"].as_str().unwrap(), &factors, occt.clone());
        compared += log.len();
        assert_eq!(log.len(), occt.len());
        // A line whose vector has no length is none here, where OCCT divides by zero and then trims it.
        let same = |a: &str, b: &str| a == b || (b.ends_with("c2 raised") && a.ends_with("c2 none")) || (b.ends_with("wrong") && a.ends_with("raised"));
        for (a, b) in log.iter().zip(&occt).filter(|(a, b)| !same(a, b)) {
            wrong.push(format!("case {i}: {a} instead of {b}"));
        }
        let lines = brep.lines().zip(case["brep"].as_str().unwrap().lines());
        for (n, (a, b)) in (1..).zip(lines).filter(|(_, (a, b))| a != b) {
            match ulps_between(a, b) {
                // The ends of an edge have only 15 digits.
                Some(u) if u <= 8 => nearly += 1,
                _ => {
                    wrong.push(format!("case {i} line {n}: {a:?} instead of {b:?}"));
                    break;
                }
            }
        }
    }
    eprintln!("{name}: {compared} entities, {nearly} lines with a last digit that differs");
    assert!(wrong.len() <= degenerate, "{} differ: {:#?}", wrong.len(), &wrong[..wrong.len().min(12)]);
    assert!(nearly <= last_digit, "{nearly} lines differ in a last digit");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_geometry_as_occt() {
    compare("step_to_geom", 0, 0);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn same_geometry_as_occt_for_many_files() {
    compare("step_to_geom_many", 2, 3);
}

/// A circle of 1 inch and its offset by half an inch: the distance is a length of the file as the radius is.
#[test]
fn the_distance_of_an_offset_curve_is_in_the_unit_of_the_file() {
    let text = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=DIRECTION('',(0.,0.,1.));\n\
        #3=DIRECTION('',(1.,0.,0.));\n#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n#5=CIRCLE('',#4,1.);\n\
        #6=OFFSET_CURVE_3D('',#5,-0.5,.F.,#2);\nENDSEC;\nEND-ISO-10303-21;\n";
    let mut model = StepModel::new(Parameters::from_static());
    step_file_read(text.as_bytes().to_vec(), &mut model).unwrap();
    let mut inches = StepFactors::default();
    inches.initialize(25.4, 1., 1.);
    let made = to_geom::make_curve(&model, model.cast(model.value(6)).unwrap(), &inches).unwrap().unwrap();
    let radius = made.value(1.).unwrap().distance(&Pnt::new(0., 0., 0.));
    assert!((radius - 1.5 * 25.4).abs() < 1e-12, "{radius}");
}

/// Curves and surfaces that are made of each other, which OCCT follows until it has no stack left.
#[test]
fn rings_and_chains_give_nothing() {
    let file = |data: &str| format!("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n{data}ENDSEC;\nEND-ISO-10303-21;\n");
    let ring = file(
        "#1=OFFSET_SURFACE('',#2,1.,.F.);\n#2=OFFSET_SURFACE('',#1,1.,.F.);\n#3=DIRECTION('',(1.,0.,0.));\n\
         #4=OFFSET_CURVE_3D('',#5,1.,.F.,#3);\n#5=SURFACE_CURVE('',#4,(),.CURVE_3D.);\n\
         #6=RECTANGULAR_TRIMMED_SURFACE('',#6,0.,1.,0.,1.,.T.,.T.);\n",
    );
    let (log, _) = translate(&ring, &StepFactors::default(), Vec::new());
    assert!(log.iter().all(|l| l.ends_with("none") || l.contains(" d ")), "{log:?}");
    let chain: String = (1..100_000).map(|i| format!("#{i}=OFFSET_SURFACE('',#{},1.,.F.);\n", i + 1)).collect();
    let mut model = StepModel::new(Parameters::from_static());
    step_file_read(file(&chain).into_bytes(), &mut model).unwrap();
    let first = model.cast(model.value(1)).unwrap();
    assert!(matches!(to_geom::make_surface(&model, first, &StepFactors::default()), Ok(None)));
}
