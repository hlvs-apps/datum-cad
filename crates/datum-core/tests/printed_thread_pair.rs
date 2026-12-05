//! The printed pair `screw(hole, thread)` joins: its engagement re-check is defensive only.

use datum_core::printed_thread::{validate, validate_pair, Kind};

// Value: protects=the claim that justifies `screw()`'s pair check being a defensive re-check (every printed screw the builder accepts already engages its printed hole); fails_when=`validate(Kind::Screw, …)` stops judging the printed crest's engagement, so the pair check becomes the only guard while its comment says it cannot fire; why_new=no test tied the two checks together; seam=none; no_claim=does not cover the hole builder's bought-screw check
#[test]
fn every_printed_screw_the_builder_accepts_engages_its_printed_hole() {
    let mut accepted = 0;
    for d10 in 50..=300 {
        let d = f64::from(d10) / 10.0;
        for p100 in 25..=400 {
            let p = f64::from(p100) / 100.0;
            if validate(Kind::Screw, d, p, 20.0).is_ok() {
                accepted += 1;
                assert!(
                    validate_pair(d, p).is_ok(),
                    "M{d} x {p}: the builder accepts it, the pair check refuses it"
                );
            }
        }
    }
    assert!(
        accepted > 100,
        "the grid must cover accepted screws: {accepted}"
    );
}
