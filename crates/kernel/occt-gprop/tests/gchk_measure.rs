// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Volumes and areas of bodies made of a spline outline, pulled up or turned, against integrals along the outline that
//! need no kernel (`oracle/gchk_measure.cpp`).
use occt_gprop::brep_gprop::{surface_properties_eps, volume_properties, volume_properties_eps};
use occt_gprop::surface_properties;
use occt_testkit::{f, fs, golden};

/// How far the port and OCCT are off, relative: [plain volume, plain area, volume and area with a tolerance of 1e-6].
fn errors() -> Vec<(String, [f64; 4], [f64; 4])> {
    golden("gchk_measure")
        .iter()
        .map(|c| {
            let s = occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
            let (v, a, occt, eps) = (f(&c["volume"]), f(&c["area"]), fs(&c["occt"]), fs(&c["eps"]));
            let off = |x: f64, right: f64| (x / right - 1.0).abs();
            let ours = [
                off(volume_properties(&s, false, false).unwrap().mass(), v),
                off(surface_properties(&s, false).unwrap().mass(), a),
                off(volume_properties_eps(&s, 1e-6, false, false).unwrap().0.mass(), v),
                off(surface_properties_eps(&s, 1e-6, false).unwrap().0.mass(), a),
            ];
            (c["name"].as_str().unwrap().into(), ours, [off(occt[0], v), off(occt[1], a), off(eps[0], v), off(eps[1], a)])
        })
        .collect()
}

#[test]
fn a_spline_outline_pulled_up_or_turned_has_the_volume_and_area_of_the_formula() {
    let mut bad = vec![];
    for (name, ours, occt) in errors() {
        let say = |x: [f64; 4]| x.map(|x| format!("{x:.1e}")).join(" ");
        eprintln!("{name}: {} OCCT {}", say(ours), say(occt));
        for (i, limit) in [2e-4, 1e-4, 2e-5, 2e-5].into_iter().enumerate() {
            if ours[i] > limit {
                bad.push(format!("{name} [{i}]: {:.1e}, OCCT {:.1e}", ours[i], occt[i]));
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
