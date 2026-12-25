// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Contap_Contour on every face of the bodies of oracle/hlr_common.hxx.

mod common;

use common::bodies_and_cases;
use occt_gp::{Dir, Pnt, Vec3};
use occt_hlr::brep_top_adaptor::Tool;
use occt_hlr::contap::{ContapLine, Contour, IType, View};
use occt_testkit::{f, fa, fs, Agreement};
use occt_topo::top_abs::Orientation;
use occt_topo::{Explorer, Face, ShapeEnum};
use serde_json::Value;

fn numbers(l: &ContapLine) -> Vec<f64> {
    let kind = match l.type_contour() {
        IType::Lin => 0,
        IType::Circle => 1,
        IType::Walking => 2,
        IType::Restriction => 3,
    };
    let mut v = vec![kind as f64, l.transition_on_s() as i32 as f64];
    match l.type_contour() {
        IType::Lin => {
            let k = l.line().unwrap();
            let (p, d) = (k.location(), k.direction());
            v.extend([p.x(), p.y(), p.z(), d.x(), d.y(), d.z()]);
        }
        IType::Circle => {
            let k = l.circle().unwrap();
            let (p, d, xa) = (*k.location(), *k.axis().direction(), k.x_axis());
            let x = xa.direction();
            v.extend([p.x(), p.y(), p.z(), d.x(), d.y(), d.z(), x.x(), x.y(), x.z(), k.radius()]);
        }
        IType::Walking => {
            for i in 1..=l.nb_pnts() {
                let p = l.point(i).unwrap();
                let (a, b) = p.parameters_on_s2();
                v.extend([p.value().x(), p.value().y(), p.value().z(), a, b]);
            }
        }
        IType::Restriction => {}
    }
    v
}

fn vertices(l: &ContapLine) -> Vec<Vec<f64>> {
    let flag = |b: bool| b as i32 as f64;
    l.svtx
        .iter()
        .map(|p| {
            let (a, b) = p.parameters();
            let q = p.value();
            let mut v = vec![p.parameter_on_line(), q.x(), q.y(), q.z(), a, b];
            v.extend([flag(p.is_on_arc()), flag(p.is_vertex()), flag(p.is_multiple()), flag(p.is_internal())]);
            if p.is_on_arc() {
                v.extend([
                    p.parameter_on_arc().unwrap(),
                    p.transition_on_line().unwrap().transition_type() as i32 as f64,
                    p.transition_on_arc().unwrap().transition_type() as i32 as f64,
                ]);
            } else {
                v.extend([0.0; 3]);
            }
            v
        })
        .collect()
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn contours() {
    compare("hlr_contour");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn draft_contours() {
    compare("hlr_contour_draft");
}

fn compare(golden: &str) {
    let (bodies, cases) = bodies_and_cases(golden);
    let mut agree = Agreement::default();
    let (mut faces, mut wrong) = (0, Vec::new());
    for c in &cases {
        let (on, view) = (c["on"].as_str().unwrap(), c["view"].as_str().unwrap());
        let z: [f64; 3] = fa(&c["z"]);
        let z = Vec3::new(z[0], z[1], z[2]);
        let from = if c["persp"].as_bool().unwrap() {
            View::Eye(Pnt::from_xyz(z.xyz().multiplied(f(&c["focus"]))))
        } else {
            // gp_Dir(Vecz), then Init(gp_Vec) and Set(gp_Dir), as HLRTopoBRep_OutLiner does.
            let d = Dir::from_vec(z).unwrap();
            let d = Dir::from_vec(Vec3::from_dir(&d)).unwrap();
            c.get("draft").map_or(View::Direction(d), |a| View::draft(d, f(a)))
        };
        let want = c["faces"].as_array().unwrap();
        let shapes: Vec<_> = Explorer::find(&bodies[on], ShapeEnum::Face).collect();
        let view = if let Some(a) = c.get("draft") { format!("{view} with a draft of {a}") } else { view.to_string() };
        assert_eq!(shapes.len(), want.len());
        for (i, (s, want)) in shapes.iter().zip(want).enumerate() {
            faces += 1;
            let at = format!("{on} from {view}, face {i}");
            let face = Face::from_shape_unchecked(s.oriented(Orientation::Forward));
            let mut t = Tool::new(&face).unwrap();
            let mut k = Contour::new(from);
            if let Err(e) = k.perform(&t.surface, &mut t.topol_tool) {
                wrong.push(format!("{at}: {e}"));
                continue;
            }
            let want: &Vec<Value> = want.as_array().unwrap();
            let got = k.lines();
            let sizes = |l: Vec<(usize, usize)>| l;
            let a = sizes(got.iter().map(|l| (numbers(l).len(), l.nb_vertex())).collect());
            let b = sizes(want.iter().map(|w| (fs(&w["l"]).len(), w["v"].as_array().unwrap().len())).collect());
            if a != b {
                wrong.push(format!("{at}: lines {a:?}, OCCT {b:?}"));
                continue;
            }
            for (j, (l, w)) in got.iter().zip(want).enumerate() {
                for (n, (x, y)) in numbers(l).iter().zip(fs(&w["l"])).enumerate() {
                    agree.check(|| format!("{at}, line {j}[{n}]"), *x, y);
                }
                for (n, (x, y)) in vertices(l).iter().zip(w["v"].as_array().unwrap()).enumerate() {
                    for (m, (x, y)) in x.iter().zip(fs(y)).enumerate() {
                        agree.check(|| format!("{at}, line {j}, vertex {n}[{m}]"), *x, y);
                    }
                }
            }
        }
    }
    assert!(wrong.is_empty(), "{} of {faces} faces have other lines:\n{}", wrong.len(), wrong.join("\n"));
    agree.assert_within(golden, 0);
}
