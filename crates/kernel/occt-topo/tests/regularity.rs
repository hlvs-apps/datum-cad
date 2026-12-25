// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The regularity of an edge between two faces is the same from both sides (`BRep_CurveOn2Surfaces::IsRegularity`).

use std::sync::Arc;

use occt_geom::{Plane, Surface};
use occt_gp::{Ax3, Dir, Pnt};
use occt_topo::brep::{tool, Continuity};
use occt_topo::topods::Builder;

#[test]
fn a_regularity_is_found_from_both_faces() {
    let b = Builder;
    let face = |z: f64| {
        let at = Ax3::from_pnt_dir(Pnt::new(0.0, 0.0, z), Dir::new(0.0, 0.0, 1.0).unwrap());
        b.make_face(Some(Arc::new(Surface::Plane(Plane::new(at)))), 1e-7)
    };
    let (f1, f2, f3) = (face(0.0), face(1.0), face(2.0));
    let e = b.make_edge_empty();
    b.continuity_faces(&e, &f1, &f2, Continuity::G1).unwrap();
    assert_eq!(tool::continuity_faces(&e, &f1, &f2), Continuity::G1);
    assert_eq!(tool::continuity_faces(&e, &f2, &f1), Continuity::G1);
    assert!(!tool::has_continuity_faces(&e, &f1, &f3));

    // Set from the other side it changes the one that is there.
    b.continuity_faces(&e, &f2, &f1, Continuity::C2).unwrap();
    assert_eq!(tool::continuity_faces(&e, &f1, &f2), Continuity::C2);
    assert_eq!(e.tshape().unwrap().edge_data().unwrap().curves.len(), 1);
}
