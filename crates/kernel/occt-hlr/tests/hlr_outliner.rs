// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! HLRTopoBRep_OutLiner on the bodies of oracle/hlr_common.hxx: the outlined shapes as BRepTools' text.

mod common;

use common::{bodies_and_cases, first_difference, projector, report};
use occt_hlr::brep_top_adaptor::MapOfShapeTool;
use occt_hlr::hlrtopobrep::OutLiner;
use occt_testkit::fs;
use occt_topo::{top_exp, Edge, Explorer, Face, Shape, ShapeEnum};

fn flags(l: &OutLiner, original: &Shape) -> Vec<f64> {
    let d = l.data_structure();
    let mut v = Vec::new();
    let faces = |s: &Shape| Explorer::find(s, ShapeEnum::Face).collect::<Vec<_>>();
    for (f, g) in faces(l.outlined_shape()).iter().zip(faces(original)) {
        let g = Face::from_shape_unchecked(g);
        for e in Explorer::find(f, ShapeEnum::Edge) {
            let e = Edge::from_shape_unchecked(e);
            let (v1, v2) = top_exp::vertices(&e, false);
            let mut bits = [d.is_int_l_face_edge(&g, &e), d.is_out_l_face_edge(&g, &e), d.is_iso_l_face_edge(&g, &e)].to_vec();
            for v in [v1, v2] {
                bits.push(!v.is_null() && d.is_out_v(&v));
                bits.push(!v.is_null() && d.is_int_v(&v));
            }
            v.push(bits.iter().enumerate().map(|(i, b)| (*b as i32) << i).sum::<i32>() as f64);
        }
    }
    v
}

fn compare(golden: &str, nb_iso: i32) {
    let (bodies, cases) = bodies_and_cases(golden);
    let mut wrong = Vec::new();
    for c in &cases {
        let on = c["on"].as_str().unwrap();
        let at = format!("{on} from {}", c["view"].as_str().unwrap());
        let mut l = OutLiner::new(bodies[on].clone());
        l.set_as_occt(true);
        if let Err(e) = l.fill(&projector(c), &mut MapOfShapeTool::default(), nb_iso) {
            if c.get("throws").is_none() {
                wrong.push(format!("{at}: {e}"));
            }
            continue;
        }
        let Some(want) = c.get("outlined") else {
            wrong.push(format!("{at}: OCCT throws {}", c["throws"]));
            continue;
        };
        let want = want.as_str().unwrap();
        let got = occt_topo::brep_tools::write(l.outlined_shape());
        if let Some(d) = first_difference(want, &got) {
            wrong.push(format!("{at}: {d}"));
        } else if flags(&l, &bodies[on]) != fs(&c["flags"]) {
            wrong.push(format!("{at}: flags"));
        }
    }
    report("outlined shapes", cases.len(), &wrong);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn outlined_shapes() {
    compare("hlr_outliner", 0);
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn outlined_shapes_with_iso_lines() {
    compare("hlr_outliner_iso", 3);
}
