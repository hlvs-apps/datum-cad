// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepFill_OffsetAncestors against goldens/offset2d_ancestors.json (oracle/offset2d_ancestors.cpp).

use occt_brepfill::offset_ancestors::OffsetAncestors;
use occt_brepfill::offset_wire::OffsetWire;
use occt_mat2d::JoinType;
use occt_testkit::{fs, golden};
use occt_topo::top_exp::{map_shapes, map_shapes_all};
use occt_topo::top_tools::IndexedMapOfShape;
use occt_topo::{brep_tools, topods, Face, ShapeEnum};

fn ancestors(f: &Face, open: bool, join: JoinType, d: f64) -> Option<Vec<f64>> {
    let mut w = OffsetWire::new(f, join, open).ok()?;
    if w.perform(d, 0.0).is_err() || !w.is_done() || w.shape().is_null() {
        return None;
    }
    let a = OffsetAncestors::of(&mut w);
    let (mut spine, mut edges) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
    map_shapes_all(w.spine(), &mut spine, true, true);
    map_shapes(w.shape(), ShapeEnum::Edge, &mut edges);
    let of = |e| {
        let e = topods::edge(e).unwrap();
        if a.has_ancestor(&e) {
            spine.find_index(a.ancestor(&e).unwrap()) as f64
        } else {
            0.0
        }
    };
    Some(edges.iter().map(of).collect())
}

#[test]
fn edges_come_from_the_same_shapes() {
    let mut n = 0;
    for c in golden("offset2d_ancestors") {
        let name = c["name"].as_str().unwrap();
        let mut r = c["r"].as_array().unwrap().iter();
        for open in [false, true] {
            for join in [JoinType::Arc, JoinType::Intersection] {
                for d in [0.6, 2.0] {
                    let Some(want) = r.next() else { break };
                    let f = topods::face(&brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape).unwrap();
                    let want = want.is_array().then(|| fs(want));
                    assert_eq!(ancestors(&f, open, join, d), want, "{name} open={open} {join:?} {d}");
                    n += 1;
                }
            }
        }
    }
    println!("{n} parallels");
    assert!(n > 100);
}
