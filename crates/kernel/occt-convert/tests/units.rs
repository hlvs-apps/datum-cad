// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Curves in the parameters of a surface in other units, against `oracle/convert_units.cpp`.

use occt_convert::units::{degree_to_radian, mirror_pcurve, radian_to_degree};
use occt_geom::geom2d::{Curve2d, GeomCurve2d};
use occt_testkit::{f, fs, golden, Agreement};
use occt_topo::brep::tool;
use occt_topo::{topods, Explorer, ShapeEnum};

fn points(c: &Curve2d) -> Vec<f64> {
    [0.1, 0.3, 0.5, 0.7, 0.9]
        .iter()
        .flat_map(|&t| {
            let p = c.d0(t).unwrap();
            [p.x(), p.y()]
        })
        .collect()
}

#[test]
fn same_curves_as_occt() {
    let mut same = Agreement::default();
    for case in golden("convert_units") {
        let input = occt_topo::brep_tools::read(case["input"].as_str().unwrap()).unwrap().shape;
        let (length, angle) = (f(&case["length"]), f(&case["angle"]));
        for (i, (face, occt)) in topods::Iterator::of(&input).zip(case["output"].as_array().unwrap()).enumerate() {
            let edge = topods::edge(Explorer::find(&face, ShapeEnum::Edge).current()).unwrap();
            let face = topods::face(&face).unwrap();
            let curve = tool::curve_on_surface(&edge, &face).0.unwrap();
            let surface = tool::surface(&face).0.unwrap();
            let rust = [
                radian_to_degree(&curve, &surface, length, angle).unwrap(),
                degree_to_radian(&curve, &surface, length, angle).unwrap(),
                mirror_pcurve(&curve).unwrap(),
            ];
            for (k, (r, o)) in rust.iter().zip(occt.as_array().unwrap()).enumerate() {
                same.check_all(&format!("length {length}, face {i}, function {k}"), &points(r), &fs(o));
            }
        }
    }
    same.assert_within("convert_units", 0);
}
