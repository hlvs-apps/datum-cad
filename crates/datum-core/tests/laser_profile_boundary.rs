//! CutProfile's public kernel-data boundary rejects unusable contours before
//! the manufacturing writers can turn them into cutter paths.
use datum_core::laser::CutProfile;

fn rectangular_loops(rects: &[[f64; 4]]) -> Vec<f64> {
    let mut records = vec![3.0]; // sheet thickness
    for (id, &[x0, y0, x1, y1]) in rects.iter().enumerate() {
        for (x, y) in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)] {
            records.extend_from_slice(&[id as f64, x, y, 0.0]);
        }
    }
    records
}

// Value: protects=invalid numeric records and physically overlapping or touching cut loops cannot be serialized;
// fails_when=a damaged kernel response is accepted, an intersecting hole is cut, or disjoint interior holes are refused;
// why_new=well-formed physical solids cannot supply malformed boundary records to the production API; seam=none; no_claim=kernel extraction.
#[test]
fn only_complete_finite_contours_with_disjoint_interior_holes_are_accepted() {
    let outline = [0.0, 0.0, 12.0, 10.0];
    let hole = [2.0, 2.0, 4.0, 4.0];
    let valid = rectangular_loops(&[hole, [6.0, 2.0, 9.0, 4.0], outline]);
    assert!(CutProfile::from_records(&valid, 0.0).is_ok());
    let mut truncated = valid.clone();
    truncated.pop();
    let mut nonfinite = valid.clone();
    nonfinite[2] = f64::NAN;
    let mut missing_loop = valid;
    missing_loop[1] = 2.0;
    for invalid in [
        truncated,
        nonfinite,
        missing_loop,
        rectangular_loops(&[[0.0, 2.0, 4.0, 4.0], outline]), // hole touches the outline
        rectangular_loops(&[hole, [3.0, 3.0, 5.0, 5.0], outline]), // two holes cross
        rectangular_loops(&[hole, [4.0, 2.0, 6.0, 4.0], outline]), // two holes share an edge
    ] {
        assert!(
            CutProfile::from_records(&invalid, 0.0).is_err(),
            "accepted {invalid:?}"
        );
    }
}
