// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! HLRBRep_PolyAlgo and HLRBRep_PolyHLRToShape on the bodies of oracle/hlr_polygons.cpp with OCCT's meshes.

mod common;

use common::{bodies_and_cases, cpu_ms, first_difference, projector, report};
use occt_hlr::hlrbrep::{PolyAlgo, PolyHlrToShape, TypeOfResultingEdge as Kind};
use occt_testkit::fs;
use occt_topo::{Explorer, Shape, ShapeEnum};
use serde_json::Value;
use std::collections::BTreeMap;

fn drawing(c: &Value, bodies: &BTreeMap<String, Shape>) -> occt_hlr::Result<PolyAlgo> {
    let mut a = PolyAlgo::new();
    for n in c["on"].as_array().unwrap() {
        a.load(&bodies[n.as_str().unwrap()]);
    }
    a.set_projector(projector(c));
    a.update()?;
    Ok(a)
}

fn numbers(a: &PolyAlgo) -> Vec<Vec<f64>> {
    let one = |(shell, bp): (usize, &occt_hlr::hlralgo::BiPoint)| {
        let mut n: Vec<f64> = bp.pnt.iter().chain(&bp.pnt_p).flat_map(|p| [p.x(), p.y(), p.z()]).collect();
        let st = a.hide(shell, bp);
        n.extend([bp.shape_index as f64, (bp.flags & 15) as f64, st.nb_visible_part() as f64]);
        for k in 1..=st.nb_visible_part() {
            let (p1, _, p2, _) = st.visible_part(k);
            n.extend([p1, p2]);
        }
        n
    };
    a.segments().map(one).collect()
}

fn compare_shapes(a: &PolyAlgo, c: &Value, first: &Shape) -> Option<String> {
    let text = |s: occt_hlr::Result<Option<Shape>>| s.unwrap().map_or(String::new(), |s| occt_shapediff::brep_write::write(&s));
    let t = PolyHlrToShape::new(a);
    let mut got = Vec::new();
    for kind in [Kind::OutLine, Kind::Rg1Line, Kind::RgNLine, Kind::Sharp] {
        got.push(text(t.compound(None, kind, true)));
        got.push(text(t.compound(None, kind, false)));
    }
    let face = Explorer::find(first, ShapeEnum::Face);
    let of = if face.more() { face } else { Explorer::find(first, ShapeEnum::Edge) }.current().clone();
    got.extend([Kind::OutLine, Kind::Sharp].map(|k| text(t.compound(Some(&of), k, true))));
    let all = PolyHlrToShape::shown(a);
    got.extend([Kind::OutLine, Kind::Sharp].map(|k| text(all.compound(None, k, true))));
    // The outlined shape holds the mesh, which the golden leaves out.
    let outlined = a.out_lined_shape(first).unwrap().unwrap();
    got.push(occt_shapediff::brep_write::write_with(&outlined, false, false));
    let want = ["lines", "of_a_face", "shown"].iter().flat_map(|k| c[k].as_array().unwrap()).chain([&c["outlined"]]);
    want.zip(&got).enumerate().find_map(|(i, (w, g))| first_difference(w.as_str().unwrap_or(""), g).map(|d| format!("text {i}: {d}")))
}

#[test]
fn a_few_segments() {
    compare("hlr_polygons_few");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn segments() {
    compare("hlr_polygons");
}

fn compare(golden: &str) {
    let (bodies, cases) = bodies_and_cases(golden);
    let mut wrong = Vec::new();
    let mut nb = 0;
    for c in &cases {
        let at = format!("{} from {}", c["on"], c["view"]);
        let a = match drawing(c, &bodies) {
            Ok(a) => a,
            Err(e) => {
                wrong.push(format!("{at}: {e}"));
                continue;
            }
        };
        let Some(want) = c.get("segments") else {
            wrong.push(format!("{at}: OCCT throws {}", c["throws"]));
            continue;
        };
        let got = numbers(&a);
        nb += got.len();
        let mut want = fs(want).into_iter();
        let want: Vec<Vec<f64>> = std::iter::from_fn(|| {
            let mut n: Vec<f64> = want.by_ref().take(15).collect();
            let more = 2 * *n.get(14)? as usize;
            n.extend(want.by_ref().take(more));
            Some(n)
        })
        .collect();
        if got != want {
            let i = want.iter().zip(&got).position(|(a, b)| a != b).unwrap_or(0);
            let bad = want.iter().zip(&got).filter(|(a, b)| a != b).count();
            wrong.push(format!("{at}: {bad} of {} segments ({} here), number {i}: OCCT {:?}, here {:?}", want.len(), got.len(), want.get(i), got.get(i)));
            continue;
        }
        if c.get("lines").is_some() {
            wrong.extend(compare_shapes(&a, c, &bodies[c["on"][0].as_str().unwrap()]).map(|d| format!("{at}: {d}")));
        }
    }
    report(&format!("drawings with {nb} segments"), cases.len(), &wrong);
}

/// The processor time of a drawing of each group in ms; `hlr_polygons time` prints the same for OCCT.
#[test]
#[ignore = "a measurement"]
fn time() {
    let (bodies, cases) = bodies_and_cases("hlr_polygons");
    for c in cases.chunk_by(|a, b| a["on"] == b["on"]) {
        let t = cpu_ms();
        for c in c {
            let d = PolyHlrToShape::new(&drawing(c, &bodies).unwrap());
            for (kind, visible) in [(Kind::Sharp, true), (Kind::OutLine, true), (Kind::Sharp, false), (Kind::OutLine, false)] {
                d.compound(None, kind, visible).unwrap();
            }
        }
        println!("{} {:.3}", c[0]["on"], (cpu_ms() - t) / c.len() as f64);
    }
}
