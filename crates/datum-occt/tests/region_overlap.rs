//! `region_overlap` (the EXACT area a FEM region selects on the part's surface, which the
//! mesh selection is checked against) on a region of several solids: the area inside the
//! region's UNION — the mesh selects a facet inside ANY region solid once, so surface inside
//! two overlapping (or flush, touching) region solids must count once too.

use datum_core::geom::{GeometryBackend, Handle};
use datum_occt::OcctBackend;

/// The box `lo..hi`.
fn block(b: &mut OcctBackend, lo: [f64; 3], hi: [f64; 3]) -> Handle {
    let r = b
        .box3(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2])
        .expect("box");
    b.translate(r, lo[0], lo[1], lo[2]).expect("place box")
}

// Value: protects=the exact overlap area of a multi-solid region counts the part's surface inside two of its solids once (the mesh selection's rule), while disjoint solids still add up; fails_when=the area is summed solid by solid, so two overlapping region solids (or two touching ones the part's face lies flush between) count their shared surface twice and the run reads RegionUnderResolved INDETERMINATE; why_new=common_volume got its internal-overlap fix but region_overlap, its sibling, had no multi-solid test; seam=none; no_claim=curved region solids, the mesh selection itself.
#[test]
fn overlapping_region_solids_count_the_shared_surface_once() {
    let mut b = OcctBackend::new();
    let part = block(&mut b, [0.0, 0.0, 0.0], [40.0, 30.0, 20.0]);
    let parts = [
        // A and B overlap over x 10..20; both hold the top and the front / back strip.
        block(&mut b, [-5.0, -5.0, 15.0], [20.0, 35.0, 25.0]),
        block(&mut b, [10.0, -5.0, 15.0], [35.0, 35.0, 25.0]),
        // C is apart from every other: a patch of the right face.
        block(&mut b, [38.0, 10.0, 12.0], [45.0, 20.0, 18.0]),
        // D and E touch at x = 40, flush with the part's right face (ON both).
        block(&mut b, [30.0, 10.0, -5.0], [40.0, 20.0, 5.0]),
        block(&mut b, [40.0, 10.0, -5.0], [50.0, 20.0, 5.0]),
    ];
    let region = b.compound(&parts).expect("region");
    let (area, bbox) = b.region_overlap(part, region).expect("overlap");
    // A ∪ B = x -5..35: top 35 x 30, front + back 35 x 5 each, left 30 x 5.
    let ab = 35.0 * 30.0 + 2.0 * 35.0 * 5.0 + 30.0 * 5.0;
    // C: the right face, y 10..20, z 12..18.
    let c = 10.0 * 6.0;
    // D ∪ E: the bottom x 30..40 × y 10..20, the right face y 10..20 × z 0..5.
    let de = 10.0 * 10.0 + 10.0 * 5.0;
    let want = ab + c + de;
    assert!(
        (area - want).abs() < 1e-6,
        "area {area} want {want} (summed solid by solid: {})",
        want + 400.0 + 50.0
    );
    let bbox = bbox.expect("a box");
    for (got, want) in bbox.min.iter().zip([0.0, 0.0, 0.0]) {
        assert!((got - want).abs() < 1e-6, "{bbox:?}");
    }
    for (got, want) in bbox.max.iter().zip([40.0, 30.0, 20.0]) {
        assert!((got - want).abs() < 1e-6, "{bbox:?}");
    }

    // One solid, and disjoint solids, measure as before.
    let (one, _) = b.region_overlap(part, parts[2]).expect("overlap");
    assert!((one - c).abs() < 1e-6, "area {one} want {c}");
    let apart = b.compound(&[parts[0], parts[2]]).expect("region");
    let (two, _) = b.region_overlap(part, apart).expect("overlap");
    let a = 20.0 * 30.0 + 2.0 * 20.0 * 5.0 + 30.0 * 5.0;
    assert!((two - (a + c)).abs() < 1e-6, "area {two} want {}", a + c);
}
