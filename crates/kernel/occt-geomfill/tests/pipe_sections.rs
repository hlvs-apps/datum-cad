// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomFill_Pipe with given sections against OCCT (oracle/geomfill_pipe_sections.cpp), digit for digit.

use occt_brepadaptor::CurveAdaptor;
use occt_geom::geom2d::{BezierCurve2d, Curve2d};
use occt_geom::{Curve, GeomAdaptorCurve, HCurve, TrimmedCurve};
use occt_geomfill::pipe::Pipe;
use occt_geomfill::trihedron::TrihedronKind;
use occt_gp::{Dir, Pnt2d};
use occt_shapediff::{brep_write, compare_texts, Options};
use occt_testkit::{fs, golden};
use occt_topo::brep::tool;
use occt_topo::topods::Iterator;
use occt_topo::{Builder, Edge, Face, ShapeEnum};
use std::sync::Arc;

fn run(c: &serde_json::Value) -> occt_geomfill::Result<Pipe> {
    let input = occt_shapediff::read_text(c["in"].as_str().unwrap()).unwrap();
    let mut curves: Vec<HCurve> = Vec::new();
    let mut support = None;
    for s in Iterator::of(&input) {
        if s.shape_type() == ShapeEnum::Face {
            support = tool::surface(&Face::from_shape_unchecked(s.clone())).0;
            continue;
        }
        let (curve, _, f, l) = tool::curve(&Edge::from_shape_unchecked(s.clone()));
        curves.push(Arc::new(Curve::Trimmed(TrimmedCurve::with_defaults(curve.unwrap(), f, l)?)));
    }
    let [kind, a, b] = fs(&c["prm"])[..] else { panic!("prm") };
    let [radius, x, y, z] = fs(&c["a"])[..] else { panic!("a") };
    let ad = |i: usize| GeomAdaptorCurve::new(&curves[i]).map(CurveAdaptor::Geom);
    let mut pipe = match kind as i32 {
        k @ 0..=4 => {
            use TrihedronKind::*;
            Pipe::with_section(&curves[0], &curves[1], [CorrectedFrenet, Fixed, Frenet, ConstantNormal, Darboux][k as usize])?
        }
        5 => {
            let poles = fs(&c["pole"]).chunks_exact(2).map(|p| Pnt2d::new(p[0], p[1])).collect();
            let path = Arc::new(Curve2d::Bezier(BezierCurve2d::new(poles)?));
            Pipe::on_surface(&path, &support.unwrap(), &curves[1])?
        }
        6 => Pipe::with_direction(&curves[0], &curves[1], &Dir::new(x, y, z)?)?,
        7 => Pipe::with_sections(&curves[0], &curves[1..])?,
        8 => Pipe::from_to(&curves[0], &curves[1], &curves[2])?,
        9 => Pipe::with_guide(&curves[0], &ad(1)?, &curves[2], a != 0., b != 0.)?,
        _ => {
            let mut pipe = Pipe::between(&ad(0)?, &ad(1)?, &ad(2)?, radius);
            pipe.perform_sections(a != 0., b != 0.)?;
            return Ok(pipe);
        }
    };
    pipe.perform_sections(false, false)?;
    Ok(pipe)
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn pipes_of_sections() {
    let cases = golden("geomfill_pipe_sections");
    let only: Option<usize> = std::env::var("CASE").ok().and_then(|c| c.parse().ok());
    let (mut same, mut thrown, mut fails) = (0, 0, Vec::new());
    for (k, c) in cases.iter().enumerate().filter(|(k, _)| only.is_none_or(|o| o == *k)) {
        let prm = &c["prm"];
        let pipe = match (run(c), c.get("x")) {
            (Ok(p), None) => p,
            (Err(_), Some(_)) => {
                thrown += 1;
                continue;
            }
            (r, x) => {
                fails.push(format!("case {k} {prm}: rust {:?}, occt throws: {}", r.err(), x.is_some()));
                continue;
            }
        };
        if pipe.is_done() as i64 != c["done"].as_i64().unwrap() {
            fails.push(format!("case {k} {prm}: done {}", pipe.is_done()));
            continue;
        }
        let Some(surface) = pipe.surface() else {
            same += 1;
            continue;
        };
        let text = brep_write::write(&Builder.make_face(Some(surface.clone()), 1e-7));
        let occt = c["out"].as_str().unwrap();
        let error = [pipe.error_on_surf(), fs(&c["err"])[0]];
        if text == occt && error[0] == error[1] && pipe.exchange_uv() as i64 == c["exch"].as_i64().unwrap() {
            same += 1;
        } else {
            let r = compare_texts(occt, &text, &Options::default()).unwrap();
            let first: Vec<String> = r.largest(2).iter().map(|d| d.line()).collect();
            fails.push(format!("case {k} {prm}: {:?} errors {error:?} {first:?}", r.verdict));
        }
    }
    eprintln!("{} cases: {same} digit for digit, {thrown} refused on both sides", cases.len());
    assert!(fails.is_empty(), "{} differ: {:#?}", fails.len(), &fails[..fails.len().min(40)]);
}
