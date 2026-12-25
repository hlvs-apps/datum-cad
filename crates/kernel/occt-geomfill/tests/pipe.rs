// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomFill_Pipe against OCCT (oracle/geomfill_pipe.cpp): the surface as BRepTools writes it, digit for digit.

use occt_brepadaptor::CurveAdaptor;
use occt_geom::{Curve, GeomAdaptorCurve, HCurve, Shape, TrimmedCurve};
use occt_geomfill::pipe::Pipe;
use occt_shapediff::{compare_texts, Options};
use occt_testkit::{fs, golden};
use occt_topo::brep::tool;
use occt_topo::topods::Iterator;
use occt_topo::{brep_tools, Builder, Edge};
use std::sync::Arc;

fn compare(name: &str) {
    let cases = golden(name);
    let (mut same, mut thrown, mut fails) = (0, 0, Vec::new());
    for (k, c) in cases.iter().enumerate() {
        let input = occt_shapediff::read_text(c["in"].as_str().unwrap()).unwrap();
        let curves: Vec<HCurve> = Iterator::of(&input)
            .map(|e| {
                let (curve, _, f, l) = tool::curve(&Edge::from_shape_unchecked(e.clone()));
                Arc::new(Curve::Trimmed(TrimmedCurve::with_defaults(curve.unwrap(), f, l).unwrap()))
            })
            .collect();
        let a = fs(&c["a"]);
        let prm = fs(&c["prm"]);
        let run = || -> occt_geomfill::Result<Pipe> {
            let mut pipe = if prm[0] >= 5. {
                Pipe::round(&curves[0], a[0])?
            } else {
                let ad: Vec<CurveAdaptor> =
                    curves.iter().map(|c| CurveAdaptor::Geom(GeomAdaptorCurve::new(c).unwrap())).collect();
                Pipe::between(&ad[0], &ad[1], &ad[2], a[0])
            };
            if prm[0] >= 5. {
                pipe.perform(1.0e-4, false, Shape::C1, 11, 30)?;
            } else {
                let conti = [Shape::C0, Shape::C1, Shape::C2, Shape::G1][prm[2] as usize];
                pipe.perform(a[1], prm[1] != 0., conti, 11, 30)?;
            }
            Ok(pipe)
        };
        let pipe = match (run(), c.get("x")) {
            (Ok(p), None) => p,
            (Err(_), Some(_)) => {
                thrown += 1;
                continue;
            }
            (r, x) => {
                fails.push(format!("case {k} kind {}: rust {:?}, occt throws: {}", prm[0], r.err(), x.is_some()));
                continue;
            }
        };
        assert_eq!(pipe.is_done() as i64, c["done"].as_i64().unwrap(), "case {k}");
        let Some(surface) = pipe.surface() else { continue };
        let text = brep_tools::write(&Builder.make_face(Some(surface.clone()), 1e-7));
        let occt = c["out"].as_str().unwrap();
        let facts = pipe.exchange_uv() as i64 == c["exch"].as_i64().unwrap() && pipe.error_on_surf() == fs(&c["err"])[0];
        if text == occt && facts {
            same += 1;
        } else {
            let r = compare_texts(occt, &text, &Options::default()).unwrap();
            let first: Vec<String> = r.largest(2).iter().map(|d| d.line()).collect();
            let error = [pipe.error_on_surf(), fs(&c["err"])[0]];
            fails.push(format!("case {k} kind {}: {:?} errors {error:?} {first:?}", prm[0], r.verdict));
        }
    }
    eprintln!("{} cases: {same} digit for digit, {thrown} refused on both sides", cases.len());
    assert!(fails.is_empty(), "{} differ: {:#?}", fails.len(), &fails[..fails.len().min(20)]);
}

#[test]
fn some_pipes() {
    compare("geomfill_pipe_small");
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn pipes() {
    compare("geomfill_pipe");
}
