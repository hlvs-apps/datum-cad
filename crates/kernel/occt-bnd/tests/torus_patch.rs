// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The box of a patch of a torus holds the patch, whatever way the torus leans and however thick its tube is. OCCT's
//! does not (DEPARTURES.md). The answer comes from points on the patch.

use occt_bnd::bndlib::add_torus_range;
use occt_bnd::BndBox;
use occt_gp::{Ax3, Dir, Pnt, Torus};
use std::f64::consts::PI;

#[test]
fn the_box_holds_every_point_of_the_patch() {
    let mut state = 0x7E57u64;
    // splitmix64
    let mut random = |lo: f64, hi: f64| {
        state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        lo + (hi - lo) * ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    };
    for case in 0..2000 {
        let mut dir = || Dir::new(random(-1.0, 1.0), random(-1.0, 1.0), random(-1.0, 1.0)).unwrap();
        let (axis, x) = (dir(), dir());
        let place = Ax3::new(Pnt::new(1.0, -2.0, 3.0), axis, x).unwrap();
        // A ring, or a tube so thick that it runs over the axis.
        let (major, minor) = (random(0.1, 9.0), random(0.1, 9.0));
        let torus = Torus::new(place, major, minor).unwrap();
        let (u1, v1) = (random(-7.0, 7.0), random(-7.0, 7.0));
        let (u2, v2) = (u1 + random(0.01, 2.0 * PI), v1 + random(0.01, 2.0 * PI));
        let mut b = BndBox::new();
        add_torus_range(&torus, u1, u2, v1, v2, 1e-7, &mut b).unwrap();
        for i in 0..=60 {
            for j in 0..=60 {
                let (u, v) = (u1 + (u2 - u1) * f64::from(i) / 60.0, v1 + (v2 - v1) * f64::from(j) / 60.0);
                let p = occt_gp::elslib::torus_value(u, v, torus.position(), major, minor);
                assert!(!b.is_out_pnt(&p), "case {case}: {torus:?} {u1} {u2} {v1} {v2}: {p:?} lies outside of {b:?}");
            }
        }
    }
}
