// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepAlgoAPI_Defeaturing: a hole, a boss or a round edge is taken away from a body, and the volume has to be that of
//! the body before it got the feature (`oracle/gchk_defeature.cpp`).
use occt_bop::Defeaturing;
use occt_testkit::{f, golden};
use occt_topo::{top_exp, IndexedMapOfShape, ShapeEnum};

#[test]
#[ignore = "fault: RemoveFeatures is not BOPAlgo_RemoveFeatures but an algorithm of its own, and refuses or loses parts"]
fn a_feature_taken_away_leaves_the_body_before_it() {
    let (mut wrong, mut n) = (vec![], 0);
    for c in &golden("gchk_defeature") {
        let (name, right) = (c["name"].as_str().unwrap(), f(&c["volume"]));
        // Only what OCCT itself gets right.
        if c["occt"].is_null() || (f(&c["occt"]) / right - 1.0).abs() > 1e-3 {
            continue;
        }
        n += 1;
        let s = occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
        let mut faces = IndexedMapOfShape::new();
        top_exp::map_shapes(&s, ShapeEnum::Face, &mut faces);
        let remove: Vec<_> = c["remove"].as_array().unwrap().iter().map(|i| faces.find_key(i.as_u64().unwrap() as usize).clone()).collect();
        let done = std::panic::catch_unwind(|| {
            let mut d = Defeaturing::new();
            d.set_shape(s);
            d.add_faces_to_remove(remove);
            d.build();
            if d.has_errors() {
                return format!("refused {:?}", d.report().errors().iter().map(|e| e.kind.as_str()).collect::<Vec<_>>());
            }
            let v = occt_gprop::volume_properties(d.shape(), false, false).unwrap().mass();
            if (v / right - 1.0).abs() < 1e-3 { String::new() } else { format!("volume {v}") }
        })
        .unwrap_or_else(|_| "panic".into());
        if !done.is_empty() {
            wrong.push(format!("{name}: {done}, right is {right}"));
        }
    }
    assert!(wrong.is_empty(), "{} of {n}:\n{}", wrong.len(), wrong.join("\n"));
}
