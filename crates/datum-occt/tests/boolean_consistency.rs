//! B16 — a boolean COMMON that contradicts the point classifier is never believed.
//!
//! The frame builder's envelope check found a support (a 52-face post with seat pegs)
//! "colliding as a whole" with a point-path sweep of the track section: OCCT's exact
//! `BRepAlgoAPI_Common` returned the ENTIRE post (102 223 mm³) as the common part, while
//! every interior point of the post classifies OUTSIDE the sweep and the real overlap (the
//! pegs entering the track) is 165.5 mm³. `common_volume` — what every collision,
//! interference and insertion check measures — now verifies a common holding half of an
//! operand against the classifier and recomputes an inconsistent one with a small fuzzy
//! value.
//!
//! The fixture is the two solids exactly as the frame builder's `datum assembly -o`
//! exported them (gzipped STEP: the sweep's 56 B-spline faces, the post's 52 faces).

use datum_core::geom::{GeometryBackend, PointClass};
use datum_occt::OcctBackend;
use std::io::Read;

/// Unpack the fixture into the test's scratch dir; returns its path.
fn fixture() -> std::path::PathBuf {
    let gz = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/b16_post_in_swept_track.step.gz"
    );
    let mut text = Vec::new();
    flate2::read::GzDecoder::new(std::fs::File::open(gz).expect("the fixture"))
        .read_to_end(&mut text)
        .expect("gunzip the fixture");
    let dir = std::path::PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join(format!("boolean_consistency_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("scratch dir");
    let path = dir.join("post_in_swept_track.step");
    std::fs::write(&path, text).expect("write the STEP");
    path
}

#[test]
fn a_post_beside_a_swept_track_overlaps_only_by_its_pegs() {
    let mut b = OcctBackend::new();
    let (bodies, _) = b.import_assembly(&fixture()).expect("import the pair");
    assert_eq!(bodies.len(), 2);
    let vols: Vec<f64> = bodies.iter().map(|h| b.volume(*h).unwrap()).collect();
    // The sweep is the big one.
    let (track, post) = if vols[0] > vols[1] {
        (bodies[0], bodies[1])
    } else {
        (bodies[1], bodies[0])
    };
    let post_vol = b.volume(post).unwrap();
    assert!((post_vol - 102_223.2).abs() < 1.0, "{post_vol}");
    // The post's interior is OUTSIDE the track (the classifier was always right).
    let bb = b.measure_bbox(post).unwrap();
    let c = [0, 1, 2].map(|k| (bb.min[k] + bb.max[k]) / 2.0);
    assert_eq!(
        b.classify_points(track, &[c], 1e-3).unwrap(),
        vec![PointClass::Outside]
    );
    // The common is the pegs' overlap only — in both operand orders.
    for (x, y) in [(post, track), (track, post)] {
        let v = b.common_volume(x, y).expect("a consistent common");
        assert!(
            v > 160.0 && v < 170.0,
            "common {v} (the whole post is 102223)"
        );
    }
}

#[test]
fn a_part_truly_inside_another_is_still_a_whole_overlap() {
    // The verification never refutes a genuine whole-operand common.
    let mut b = OcctBackend::new();
    let big = b.box3(50.0, 50.0, 50.0).unwrap();
    let small = b.box3(10.0, 10.0, 10.0).unwrap();
    let small = b.translate(small, 20.0, 20.0, 20.0).unwrap();
    assert!((b.common_volume(small, big).unwrap() - 1000.0).abs() < 1e-6);
    assert!((b.common_volume(big, small).unwrap() - 1000.0).abs() < 1e-6);
    // Half inside: half the small box.
    let half = b.box3(10.0, 10.0, 10.0).unwrap();
    let half = b.translate(half, 45.0, 20.0, 20.0).unwrap();
    assert!((b.common_volume(half, big).unwrap() - 500.0).abs() < 1e-6);
}
