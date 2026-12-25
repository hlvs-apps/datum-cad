// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The continuity of an edge between two faces does not depend on which face is named first.

use occt_geom::{Plane, Shape as Continuity, Surface};
use occt_gp::{Dir, Pnt};
use occt_topo::brep::tool;
use occt_topo::Builder;
use std::sync::Arc;

#[test]
fn continuity_is_the_same_from_both_sides() {
    let plane = |z: f64| Arc::new(Surface::Plane(Plane::from_pnt_dir(Pnt::new(0.0, 0.0, z), Dir::DZ)));
    let (f1, f2) = (Builder.make_face(Some(plane(0.0)), 1e-7), Builder.make_face(Some(plane(1.0)), 1e-7));
    let e = Builder.make_edge_empty();
    assert_eq!(tool::continuity_faces(&e, &f1, &f2), Continuity::C0);
    Builder.continuity_faces(&e, &f1, &f2, Continuity::G1).unwrap();
    assert_eq!(tool::continuity_faces(&e, &f1, &f2), Continuity::G1);
    assert_eq!(tool::continuity_faces(&e, &f2, &f1), Continuity::G1);
    Builder.continuity_faces(&e, &f2, &f1, Continuity::G2).unwrap();
    assert_eq!(tool::continuity_faces(&e, &f1, &f2), Continuity::G2);
}
