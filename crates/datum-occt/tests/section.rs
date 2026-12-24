//! `datum draw --section` against the REAL OCCT kernel: the backend `section` op (kept
//! half + cut faces) and the drawing-level `project_sections` (range check, HLR of the
//! kept half, page-frame cut faces).
//!
//! The fixture is a 40×30×20 block with a Ø10 blind hole drilled from the top (z 8..20)
//! at (20, 15). Assertions are on measured geometry (volumes, cut-face area/perimeter,
//! which edges are VISIBLE) — never bytes.

use datum_core::draw::{project_sections, FaceSegment, ProjectedSection, SectionAxis, SectionSpec};
use datum_core::geom::{EdgeKind, GeometryBackend, Handle};
use datum_occt::OcctBackend;
use std::f64::consts::PI;

fn holed_block(b: &mut OcctBackend) -> Handle {
    let block = b.box3(40.0, 30.0, 20.0).expect("block");
    let drill = b.cylinder(10.0, 13.0).expect("drill");
    let drill = b.translate(drill, 20.0, 15.0, 8.0).expect("place drill");
    b.cut(block, drill).expect("drill the blind hole")
}

const PART_VOLUME: f64 = 40.0 * 30.0 * 20.0 - PI * 25.0 * 12.0;

/// The signed shoelace area of an oriented face boundary in its page frame.
fn face_area(face: &[FaceSegment]) -> f64 {
    0.5 * face
        .iter()
        .map(|&((x1, y1), (x2, y2))| x1 * y2 - x2 * y1)
        .sum::<f64>()
}

fn face_perimeter(face: &[FaceSegment]) -> f64 {
    face.iter()
        .map(|&((x1, y1), (x2, y2))| ((x2 - x1).powi(2) + (y2 - y1).powi(2)).sqrt())
        .sum()
}

fn one(b: &mut OcctBackend, part: Handle, axis: SectionAxis, offset: f64) -> ProjectedSection {
    let mut v = project_sections(b, part, &[SectionSpec { axis, offset }]).expect("section");
    v.remove(0)
}

/// True iff some VISIBLE section edge runs (within 1e-3) from `a` to `b` (either way).
fn has_visible_edge(sec: &ProjectedSection, a: (f64, f64), b: (f64, f64)) -> bool {
    let near = |p: (f64, f64), q: (f64, f64)| (p.0 - q.0).abs() < 1e-3 && (p.1 - q.1).abs() < 1e-3;
    sec.segments.iter().any(|s| {
        s.kind == EdgeKind::Visible
            && ((near(s.a, a) && near(s.b, b)) || (near(s.a, b) && near(s.b, a)))
    })
}

#[test]
fn z_section_keeps_the_lower_half_and_hatches_the_ring_around_the_hole() {
    let mut b = OcctBackend::new();
    let part = holed_block(&mut b);
    // The raw backend op: keep z <= 12.
    let cut = b.section(part, 2, 12.0, false).expect("section");
    let vol = b.volume(cut.remainder).expect("remainder volume");
    let expected = 40.0 * 30.0 * 12.0 - PI * 25.0 * 4.0;
    assert!(
        (vol - expected).abs() < 0.5,
        "kept z<=12: {vol} vs {expected}"
    );
    let bb = b.measure_bbox(cut.remainder).expect("bbox");
    assert!(
        (bb.max[2] - 12.0).abs() < 1e-6,
        "kept the LOWER half: {bb:?}"
    );
    assert_eq!(
        cut.faces.len(),
        1,
        "one cut face (a rectangle with a round hole)"
    );
    for seg in &cut.faces[0] {
        assert!((seg[0][2] - 12.0).abs() < 1e-9 && (seg[1][2] - 12.0).abs() < 1e-9);
    }

    // The drawing-level section (plan view from +Z: page = (x, y)).
    let sec = one(&mut b, part, SectionAxis::Z, 12.0);
    let area = face_area(&sec.faces[0]).abs();
    let expected_area = 1200.0 - PI * 25.0;
    assert!(
        (area - expected_area).abs() < 0.5,
        "cut area {area} vs {expected_area}"
    );
    let perim = face_perimeter(&sec.faces[0]);
    assert!(
        (perim - (140.0 + PI * 10.0)).abs() < 0.2,
        "perimeter {perim}"
    );
    // Seen from +Z the hole's cut circle is VISIBLE (the eye is on the removed side).
    let circle_visible = sec.segments.iter().any(|s| {
        s.kind == EdgeKind::Visible
            && [s.a, s.b]
                .iter()
                .all(|p| (((p.0 - 20.0).powi(2) + (p.1 - 15.0).powi(2)).sqrt() - 5.0).abs() < 0.05)
    });
    assert!(circle_visible, "the cut hole circle must be a visible edge");
    assert!(
        has_visible_edge(&sec, (0.0, 0.0), (40.0, 0.0)),
        "the outline is visible"
    );
}

#[test]
fn x_section_keeps_x_below_the_plane_and_shows_the_hole_notch() {
    let mut b = OcctBackend::new();
    let part = holed_block(&mut b);
    let cut = b.section(part, 0, 20.0, false).expect("section");
    let vol = b.volume(cut.remainder).expect("volume");
    assert!((vol - PART_VOLUME / 2.0).abs() < 0.5, "{vol}");
    assert!((b.measure_bbox(cut.remainder).unwrap().max[0] - 20.0).abs() < 1e-6);

    // View from +X: page-x = +Y, page-y = +Z. The face is the 30×20 rectangle minus the
    // 10×12 notch of the hole.
    let sec = one(&mut b, part, SectionAxis::X, 20.0);
    assert_eq!(sec.faces.len(), 1);
    let area = face_area(&sec.faces[0]).abs();
    assert!(
        (area - (600.0 - 120.0)).abs() < 1e-6,
        "U-shaped cut face area {area}"
    );
    // The notch walls and floor lie ON the cut face: visible only if the eye is on the
    // removed (+X) side.
    assert!(
        has_visible_edge(&sec, (10.0, 8.0), (10.0, 20.0)),
        "{:?}",
        sec.segments
    );
    assert!(has_visible_edge(&sec, (20.0, 8.0), (20.0, 20.0)));
    assert!(has_visible_edge(&sec, (10.0, 8.0), (20.0, 8.0)));
}

// Value: protects=a section that passes a hair beside the poles of a ball: either half, and the one round face
// it cuts; fails_when=the section takes the kernel's first result, which loses the circle there, and is
// refused (E0417) although a second one is right; why_new=the planes of the other tests meet no curved face
// near a pole; seam=OcctCtx::section, LineSearch; no_claim=a ball that is only a part of a face
#[test]
fn a_ball_is_cut_a_hair_beside_its_middle() {
    for (radius, axis, offset) in [
        (5.985311222652662, 0, -1e-4),
        (9.940965397839086, 0, -3e-4),
        (7.631701660917003, 1, -1e-4),
    ] {
        let mut b = OcctBackend::new();
        let ball = b.sphere(2.0 * radius).expect("ball");
        for above in [false, true] {
            let cut = b.section(ball, axis, offset, above).expect("section");
            // The part of the ball up to the height `h` over its middle.
            let h: f64 = if above { -offset } else { offset };
            let want = std::f64::consts::PI
                * (2.0 / 3.0 * radius.powi(3) + radius * radius * h - h.powi(3) / 3.0);
            let got = b.volume(cut.remainder).expect("volume");
            assert!((got - want).abs() < 1e-6 * want, "{got}, not {want}");
            assert_eq!(cut.faces.len(), 1);
            let round = (radius * radius - h * h).sqrt();
            for p in cut.faces[0].iter().flatten() {
                assert!((p[axis] - offset).abs() < 1e-6, "{p:?}");
                let from_middle = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2] - h * h).sqrt();
                assert!((from_middle - round).abs() < 1e-4, "{p:?}");
            }
        }
    }
}

#[test]
fn y_section_keeps_y_above_the_plane_seen_from_the_front() {
    let mut b = OcctBackend::new();
    let part = holed_block(&mut b);
    let cut = b.section(part, 1, 15.0, true).expect("section");
    let vol = b.volume(cut.remainder).expect("volume");
    assert!((vol - PART_VOLUME / 2.0).abs() < 0.5, "{vol}");
    assert!(
        (b.measure_bbox(cut.remainder).unwrap().min[1] - 15.0).abs() < 1e-6,
        "kept y>=15"
    );

    // View from −Y (front-like): page-x = +X, page-y = +Z.
    let sec = one(&mut b, part, SectionAxis::Y, 15.0);
    let area = face_area(&sec.faces[0]).abs();
    assert!((area - (800.0 - 120.0)).abs() < 1e-6, "{area}");
    assert!(
        has_visible_edge(&sec, (15.0, 8.0), (15.0, 20.0)),
        "{:?}",
        sec.segments
    );
    assert!(has_visible_edge(&sec, (25.0, 8.0), (25.0, 20.0)));
}

#[test]
fn a_plane_on_a_face_is_nudged_and_one_outside_the_part_is_e0484() {
    let mut b = OcctBackend::new();
    let part = holed_block(&mut b);
    // z = 8 is the hole's floor: the raw kernel op refuses the ambiguous cut ...
    assert!(b.section_plane_on_face(part, 2, 8.0).expect("probe"));
    assert!(!b.section_plane_on_face(part, 2, 12.0).expect("probe"));
    let err = b
        .section(part, 2, 8.0, false)
        .expect_err("the raw op refuses an on-face plane");
    assert_eq!(err.code.as_deref(), Some("E0484"), "{err:?}");
    assert!(
        err.message.contains("coincides with a planar face"),
        "{}",
        err.message
    );
    // ... and `project_sections` nudges it to z = 8.01, which cuts through the bottom of
    // the hole: a rectangle with the round hole in it.
    let sec = one(&mut b, part, SectionAxis::Z, 8.0);
    assert!(
        sec.nudged() && (sec.cut_offset - 8.01).abs() < 1e-12,
        "{}",
        sec.cut_offset
    );
    assert_eq!(sec.label(), "SECTION Z=8 (CUT AT Z=8.01: PLANE ON A FACE)");
    let area: f64 = sec.faces.iter().map(|f| face_area(f).abs()).sum();
    assert!(
        (area - (1200.0 - PI * 25.0)).abs() < 0.5,
        "the ring around the hole: {area}"
    );
    // Outside the extent: refused before any cut, naming the extent (never nudged in).
    let err = project_sections(
        &mut b,
        part,
        &[SectionSpec {
            axis: SectionAxis::X,
            offset: 41.0,
        }],
    )
    .expect_err("outside the part");
    assert_eq!(err.code.as_deref(), Some("E0484"));
    assert!(
        err.message.contains("X extent is 0..40 mm"),
        "{}",
        err.message
    );
}

#[test]
fn a_compound_is_sectioned_per_solid_and_a_gap_cuts_no_material() {
    let mut b = OcctBackend::new();
    let a = b.box3(10.0, 10.0, 10.0).expect("a");
    let c = b.box3(10.0, 10.0, 10.0).expect("c");
    let c = b.translate(c, 20.0, 0.0, 0.0).expect("place c");
    let both = b.compound(&[a, c]).expect("compound");
    // x = 5 cuts box `a`; box `c` (x 20..30) lies wholly on the removed side.
    let cut = b.section(both, 0, 5.0, false).expect("section through a");
    assert!((b.volume(cut.remainder).unwrap() - 500.0).abs() < 1e-6);
    assert_eq!(cut.faces.len(), 1);
    // x = 25 cuts `c` and keeps `a` whole.
    let cut = b.section(both, 0, 25.0, false).expect("section through c");
    assert!((b.volume(cut.remainder).unwrap() - 1500.0).abs() < 1e-6);
    // x = 15 is inside the overall extent but in the GAP: no material is cut.
    let err = project_sections(
        &mut b,
        both,
        &[SectionSpec {
            axis: SectionAxis::X,
            offset: 15.0,
        }],
    )
    .expect_err("a gap cuts nothing");
    assert_eq!(err.code.as_deref(), Some("E0484"));
    assert!(err.message.contains("cuts no material"), "{}", err.message);
    // x = 10 lies on box `a`'s +X face: the +0.01 nudge lands in the GAP (no material),
    // so the plane falls back to x = 9.99 and cuts `a`.
    let sec = one(&mut b, both, SectionAxis::X, 10.0);
    assert!((sec.cut_offset - 9.99).abs() < 1e-12, "{}", sec.cut_offset);
    let area: f64 = sec.faces.iter().map(|f| face_area(f).abs()).sum();
    assert!(
        (area - 100.0).abs() < 1e-6,
        "one 10x10 cut face of box a: {area}"
    );
}

#[test]
fn sections_are_deterministic_and_do_not_disturb_the_part() {
    let run = || {
        let mut b = OcctBackend::new();
        let part = holed_block(&mut b);
        let specs = [
            SectionSpec {
                axis: SectionAxis::X,
                offset: 20.0,
            },
            SectionSpec {
                axis: SectionAxis::Z,
                offset: 12.0,
            },
        ];
        let secs = project_sections(&mut b, part, &specs).expect("sections");
        // The part itself is untouched by the (non-destructive) section booleans.
        let vol = b.volume(part).expect("part volume");
        (format!("{secs:?}"), vol)
    };
    let (a, va) = run();
    let (b, vb) = run();
    assert_eq!(a, b, "same part + planes => identical section data");
    assert!((va - PART_VOLUME).abs() < 1e-6 && va.to_bits() == vb.to_bits());
}

#[test]
fn a_face_tilted_off_the_plane_is_not_mistaken_for_a_coplanar_face() {
    // A 20 mm cube tilted 0.001° about +Y: its bottom face's NORMAL is within 1e-10 of −Z
    // and its plane passes through the origin, but the TRIMMED face dips to z ≈ −3.5e-4
    // mm, so `z = 0` genuinely cuts material (a thin wedge) — it must NOT be refused as
    // "on a face" (a plane-origin + normal test would refuse it).
    let mut b = OcctBackend::new();
    let cube = b.box3(20.0, 20.0, 20.0).expect("cube");
    let tilted = b
        .rotate(cube, 0.0, 1.0, 0.0, 0.001_f64.to_radians())
        .expect("tilt");
    let result = project_sections(
        &mut b,
        tilted,
        &[SectionSpec {
            axis: SectionAxis::Z,
            offset: 0.0,
        }],
    );
    if let Err(e) = &result {
        assert!(
            !e.message.contains("coincides with a planar face"),
            "{}",
            e.message
        );
    }
}
