// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! HLRAppli_ReflectLines on the bodies of oracle/hlr_common.hxx.

mod common;

use common::{bodies_and_cases, first_difference, report};
use occt_gp::{Dir, Pnt};
use occt_hlr::hlrappli::ReflectLines;
use occt_hlr::hlrbrep::TypeOfResultingEdge as Kind;
use occt_testkit::fa;

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn reflect_lines() {
    let (bodies, cases) = bodies_and_cases("hlr_reflect");
    let mut wrong = Vec::new();
    for c in &cases {
        let on = c["on"].as_str().unwrap();
        let axes = fa(&c["axes"]);
        let [nx, ny, nz, x, y, z, ux, uy, uz] = axes;
        let mut r = ReflectLines::new(&bodies[on]);
        r.set_as_occt(true);
        r.set_axes(&Dir::new(nx, ny, nz).unwrap(), &Pnt::new(x, y, z), &Dir::new(ux, uy, uz).unwrap()).unwrap();
        r.perform().unwrap();
        let lines =
            [(Kind::OutLine, true, true), (Kind::OutLine, false, true), (Kind::Sharp, true, true), (Kind::Rg1Line, true, true), (Kind::Sharp, false, false)];
        for ((typ, visible, in_3d), want) in lines.iter().zip(c["lines"].as_array().unwrap()) {
            let got = match r.compound_of_3d_edges(*typ, *visible, *in_3d) {
                Ok(s) => s.as_ref().map_or(String::new(), occt_topo::brep_tools::write),
                Err(e) => e.to_string(),
            };
            // The axes of ReflectLines turn a view from the front into (0 1 0).
            let from = if axes == [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0] { "front".into() } else { c["axes"].to_string() };
            wrong.extend(first_difference(want.as_str().unwrap_or(""), &got).map(|d| format!("{on} from {from} {typ:?} visible {visible} 3d {in_3d}: {d}")));
        }
    }
    report("reflected shapes", cases.len(), &wrong);
}
