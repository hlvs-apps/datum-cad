//! `region_overlap` (the EXACT area a FEM region selects on the part's surface, which the
//! mesh selection is checked against) on a region of several solids: the area inside the
//! region's UNION — the mesh selects a facet inside ANY region solid once, so surface inside
//! two overlapping (or flush, touching) region solids must count once too. Then on faces whose
//! surface, or whose outline alone, has many spline spans.

use std::f64::consts::PI;
use std::path::Path;

use datum_core::geom::{circle_outline, GeometryBackend, Handle, ProfileAxis};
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

/// Within `rel` of `want`.
fn close(got: f64, want: f64, rel: f64, what: &str) {
    assert!((got - want).abs() <= rel * want, "{what}: {got} for {want}");
}

// Value: protects=a region on a spline wall of several spans has the wall's exact area there, and a face selected by a region its exact area and centre; fails_when=either is integrated across the knots by one rule (OCCT's own: 189.00 mm^2 for 188.50 on the sleeve, 252.00 for 251.33 on the wall, its middle 0.007 mm off the axis); why_new=the regions above lie on flat faces; seam=none; no_claim=the area the mesh selects.
#[test]
fn a_region_on_a_spline_wall_has_its_closed_form_area() {
    let mut b = OcctBackend::new();
    // O10 x 8, its wall one periodic B-spline face of three spans.
    let file = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/periodic_bspline_cylinder.step"
    );
    let (part, _) = b.import_step(Path::new(file)).expect("import");
    let sleeve = b.cylinder(20.0, 6.0).expect("sleeve");
    let sleeve = b.translate(sleeve, 0.0, 0.0, 1.0).expect("place");
    let (area, bbox) = b.region_overlap(part, sleeve).expect("overlap");
    close(area, 60.0 * PI, 1e-9, "the sleeve");
    let bbox = bbox.expect("a box");
    assert!((bbox.min[2] - 1.0).abs() < 1e-6 && (bbox.max[2] - 7.0).abs() < 1e-6);

    let all = block(&mut b, [-10.0, -10.0, -10.0], [10.0, 10.0, 20.0]);
    let faces = b.faces_in_region(part, all).expect("faces");
    assert_eq!(faces.len(), 3);
    let wall = (faces.iter())
        .max_by(|a, b| a.area.total_cmp(&b.area))
        .expect("a wall");
    close(wall.area, 80.0 * PI, 1e-9, "the wall");
    for (got, want) in wall.centroid.iter().zip([0.0, 0.0, 4.0]) {
        assert!((got - want).abs() < 1e-9, "{:?}", wall.centroid);
    }
}

/// `offset_spline_wall.step`: a sheet, 10 mm high, extruded from the OFFSET (2 mm inwards) of a closed
/// spline of 20 spans (radius 20 +- 3 mm, five waves). It is 129.10778254107 mm long: the length of
/// the spline, summed span by span, less 2 pi x 2 mm.
// Value: protects=the wall extruded from an offset curve, which an imported STEP can bring, has its exact area, for a FEM region as for a selected face; fails_when=its spans are not found (the kernel tells one for the whole wall, so that its area is only known to 1.1e-4 of itself and the region is an error, W0804); why_new=the wall above is a spline itself, whose spans the kernel tells; seam=none; no_claim=a wall REVOLVED from such a curve (no STEP file here has one).
#[test]
fn a_region_on_a_wall_of_an_offset_curve_has_its_area() {
    let mut b = OcctBackend::new();
    let file = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/offset_spline_wall.step"
    );
    let (wall, _) = b.import_step(Path::new(file)).expect("import");
    let length = 129.10778254107;
    let slab = block(&mut b, [-30.0, -30.0, 2.0], [30.0, 30.0, 7.0]);
    let (area, _) = b.region_overlap(wall, slab).expect("overlap");
    close(area, 5.0 * length, 1e-9, "the region");
    let all = block(&mut b, [-30.0, -30.0, -1.0], [30.0, 30.0, 11.0]);
    let faces = b.faces_in_region(wall, all).expect("faces");
    assert_eq!(faces.len(), 1);
    close(faces[0].area, 10.0 * length, 1e-9, "the wall");
}

/// A ring of section O10 about a radius of 20, cut flat at x = 14, inside its hole: two lenses,
/// each in one curve of 23 spline spans.
fn cut_ring(b: &mut OcctBackend) -> Handle {
    let section = b
        .profile_outline(&circle_outline((20.0, 0.0), 5.0))
        .expect("section");
    let ring = b
        .revolve_profile(section, ProfileAxis::Y, 2.0 * PI)
        .expect("ring");
    let kept = block(b, [14.0, -30.0, -10.0], [30.0, 30.0, 10.0]);
    b.intersect(ring, kept).expect("cut ring")
}

/// The area of both lenses. At the height 5 sin t the ring lies between the radii 20 -+ 5 cos t; the
/// integrand is periodic and smooth, so that equal steps are exact.
fn lenses() -> f64 {
    let steps = 200;
    let half = |r: f64| (r * r - 14.0 * 14.0).sqrt();
    (0..steps)
        .map(|i| {
            let w = 5.0 * (2.0 * PI * f64::from(i) / f64::from(steps)).cos();
            (half(20.0 + w) - half(20.0 - w)) * w * 2.0 * PI / f64::from(steps)
        })
        .sum()
}

// Value: protects=a FLAT face whose outline has many spline spans has its exact area, for a FEM region as for a spring's bearing; fails_when=its boundary is integrated across the spans by one rule (OCCT's own: 1.5e-6 of the area off here, 0.5 % on the ground end of a compression spring, 12 % on an imported outline of 16 waves); why_new=a flat face was taken to be measured right by any rule; seam=none; no_claim=how close the kernel's section is to the ring's (its own tolerance, 1e-7 mm).
#[test]
fn a_region_on_a_flat_face_with_a_spline_outline_has_its_area() {
    let mut b = OcctBackend::new();
    let part = cut_ring(&mut b);
    let slab = block(&mut b, [13.0, -30.0, -10.0], [14.0, 30.0, 10.0]);
    let (area, _) = b.region_overlap(part, slab).expect("overlap");
    close(area, lenses(), 1e-7, "the region on the cut");
    let out = [-1.0, 0.0, 0.0];
    let (bearing, _, _) = b
        .planar_bearing(part, slab, [14.0, 0.0, 0.0], out, out, 0.025)
        .expect("bearing")
        .expect("it stands on the slab");
    close(bearing, lenses(), 1e-7, "its bearing");
}
