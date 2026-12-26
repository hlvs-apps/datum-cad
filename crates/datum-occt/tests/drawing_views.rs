//! The four standard `datum draw` views against the REAL OCCT kernel: each view must be
//! the part seen FROM the side it is named after (third-angle), and the title block's
//! `overall` must be the TIGHT extent of the part.
//!
//! Fixture: a 40×30×20 block with a 10×8×5 POCKET open on the TOP face (x 15..25,
//! y 18..26, z 15..20 — toward the back, so the page orientation is checkable) and a
//! 5×7×6 POCKET open on the RIGHT (+X) face (x 35..40, y 20..27, z 7..13). A view seen
//! from the correct side draws each pocket's mouth as VISIBLE edges; seen from the
//! opposite side (the old TOP-from-below / RIGHT-from-the-left bug) it is dashed.

use datum_core::draw::{project_drawing, ProjectedView, ViewDir};
use datum_core::geom::{circle_outline, EdgeKind, GeometryBackend, Handle, Segment2D};
use datum_occt::OcctBackend;

fn pocketed_block(b: &mut OcctBackend) -> Handle {
    let block = b.box3(40.0, 30.0, 20.0).expect("block");
    let top = b.box3(10.0, 8.0, 6.0).expect("top pocket tool");
    let top = b
        .translate(top, 15.0, 18.0, 15.0)
        .expect("place top pocket");
    let side = b.box3(6.0, 7.0, 6.0).expect("side pocket tool");
    let side = b
        .translate(side, 35.0, 20.0, 7.0)
        .expect("place side pocket");
    let part = b.cut(block, top).expect("cut the top pocket");
    b.cut(part, side).expect("cut the side pocket")
}

fn view(views: &[ProjectedView], dir: ViewDir) -> &ProjectedView {
    views
        .iter()
        .find(|v| v.dir == dir)
        .expect("the view is present")
}

/// True iff some segment of `kind` runs (within 1e-3) from `a` to `b` (either way).
fn has_edge(v: &ProjectedView, kind: EdgeKind, a: (f64, f64), b: (f64, f64)) -> bool {
    let near = |p: (f64, f64), q: (f64, f64)| (p.0 - q.0).abs() < 1e-3 && (p.1 - q.1).abs() < 1e-3;
    v.segments.iter().any(|s| {
        s.kind == kind && ((near(s.a, a) && near(s.b, b)) || (near(s.a, b) && near(s.b, a)))
    })
}

#[test]
fn top_is_seen_from_above_and_right_from_plus_x() {
    let mut b = OcctBackend::new();
    let part = pocketed_block(&mut b);
    let (drawing, warnings) =
        project_drawing(&mut b, part, "views".to_string(), "test".to_string()).expect("draw");
    assert!(warnings.is_empty(), "every view projects: {warnings:?}");

    // TOP: page-X = +X, page-up = +Y (the back of the part at the top of the view). The
    // top pocket's mouth (z = 20) is VISIBLE from above, at its true (x, y) position.
    let top = view(&drawing.views, ViewDir::Top);
    for (a, c) in [
        ((15.0, 18.0), (25.0, 18.0)),
        ((25.0, 18.0), (25.0, 26.0)),
        ((25.0, 26.0), (15.0, 26.0)),
        ((15.0, 26.0), (15.0, 18.0)),
    ] {
        assert!(
            has_edge(top, EdgeKind::Visible, a, c),
            "TOP must show the top pocket mouth {a:?}->{c:?} as a VISIBLE edge (seen from \
             above, back at the top)"
        );
    }

    // RIGHT: page-X = +Y (the part's front edge on the left, next to FRONT), page-up = +Z.
    // The side pocket's mouth (x = 40) is VISIBLE from +X.
    let right = view(&drawing.views, ViewDir::Right);
    for (a, c) in [
        ((20.0, 7.0), (27.0, 7.0)),
        ((27.0, 7.0), (27.0, 13.0)),
        ((27.0, 13.0), (20.0, 13.0)),
        ((20.0, 13.0), (20.0, 7.0)),
    ] {
        assert!(
            has_edge(right, EdgeKind::Visible, a, c),
            "RIGHT must show the side pocket mouth {a:?}->{c:?} as a VISIBLE edge (seen \
             from +X, front edge on the left)"
        );
    }

    // FRONT (unchanged): page-X = +X, page-up = +Z; the top pocket is hidden behind the
    // front face (dashed), its floor at z = 15 spanning x 15..25.
    let front = view(&drawing.views, ViewDir::Front);
    assert!(
        has_edge(front, EdgeKind::Hidden, (15.0, 15.0), (25.0, 15.0)),
        "FRONT draws the top pocket floor as a HIDDEN edge"
    );
}

#[test]
fn the_title_block_overall_is_the_tight_extent() {
    // A Ø20×40 cylinder that is lofted through three circles, tilted 30° about X. Its exact
    // extents are analytic: along a unit direction u its support is
    //   max(u·c0, u·c1) + 10·|u⊥|   (c0 = 0, c1 = 40a, a the tilted axis).
    // The wall is a B-spline, and the conservative box holds that by its poles, which lie
    // outside of it.
    let mut b = OcctBackend::new();
    let circle = circle_outline((0.0, 0.0), 10.0);
    let bottom = b.profile_outline(&circle).expect("circle");
    let [middle, top] = [20.0, 40.0].map(|z| b.translate(bottom, 0.0, 0.0, z).expect("placed"));
    let wall = b.loft(&[bottom, middle, top]).expect("lofted");
    let part = b
        .rotate(wall, 1.0, 0.0, 0.0, 30f64.to_radians())
        .expect("tilt");

    let (s, c) = (30f64.to_radians().sin(), 30f64.to_radians().cos());
    let ey = 40.0 * s + 20.0 * c;
    let ez = 40.0 * c + 20.0 * s;

    // Guard: the fixture really separates the two boxes, so this test proves something. (The Rust kernel has
    // only the tight one.)
    #[cfg(not(feature = "rust-kernel"))]
    {
        let loose = b.measure_bbox(part).expect("loose bbox");
        assert!(
            loose.max[1] - loose.min[1] > ey + 1.0 && loose.max[2] - loose.min[2] > ez + 1.0,
            "the conservative box must be loose on this fixture: {loose:?}"
        );
    }

    let (drawing, _) =
        project_drawing(&mut b, part, "tilted".to_string(), "test".to_string()).expect("draw");
    let (w, d, h) = drawing.overall.expect("measured overall");
    assert!((w - 20.0).abs() < 1e-3, "X extent {w} vs 20");
    assert!((d - ey).abs() < 1e-3, "Y extent {d} vs {ey}");
    assert!((h - ez).abs() < 1e-3, "Z extent {h} vs {ez}");
}

fn length(segments: &[Segment2D], kind: EdgeKind) -> f64 {
    let of = segments.iter().filter(|s| s.kind == kind);
    of.map(|s| (s.b.0 - s.a.0).hypot(s.b.1 - s.a.1)).sum()
}

/// Seen from above: a wide plate, a small block below it that it hides, and a block beside it.
#[test]
fn bodies_hide_each_other_and_keep_their_own_lines() {
    let mut b = OcctBackend::new();
    let plate = b.box3(40.0, 40.0, 5.0).unwrap();
    let block = b.box3(10.0, 10.0, 10.0).unwrap();
    let below = b.translate(block, 10.0, 10.0, -30.0).unwrap();
    let beside = b.translate(block, 60.0, 0.0, 0.0).unwrap();
    let (dir, up) = ([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]);
    let bodies = [plate, below, beside];
    let all = b.project_hlr_bodies(&bodies, &[], dir, up).unwrap();
    assert_eq!(all.bodies.len(), 3);
    assert!(all.lines.is_empty());
    let seen = |i: usize| length(&all.bodies[i], EdgeKind::Visible);
    assert!((seen(0) - 160.0).abs() < 1e-3, "{}", seen(0));
    assert_eq!(seen(1), 0.0, "the plate is over it");
    assert!((length(&all.bodies[1], EdgeKind::Hidden) - 40.0).abs() < 1e-3);
    assert!((seen(2) - 40.0).abs() < 1e-3, "{}", seen(2));

    // Together they are the drawing of the three as one shape.
    let one = b.compound(&bodies).unwrap();
    let drawn = b.project_hlr(one, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0).unwrap();
    let mut mine: Vec<_> = all.bodies.concat();
    mine = datum_core::geom::canonicalize_segments(mine);
    assert_eq!(mine, drawn);
}

/// Seen from the front, a line through two blocks shows between them, and in the open.
#[test]
fn a_line_is_hidden_by_the_bodies_it_runs_through() {
    let mut b = OcctBackend::new();
    let block = b.box3(10.0, 10.0, 10.0).unwrap();
    let above = b.translate(block, 0.0, 0.0, 30.0).unwrap();
    let line = [[5.0, 5.0, 5.0], [5.0, 5.0, 50.0]];
    let all = b
        .project_hlr_bodies(&[block, above], &[line], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0])
        .unwrap();
    let mut seen: Vec<_> = (all.lines.iter())
        .filter(|s| s.kind == EdgeKind::Visible)
        .map(|s| [s.a, s.b])
        .collect();
    seen.sort_by(|a, b| a[0].1.total_cmp(&b[0].1));
    assert_eq!(
        seen,
        [[(5.0, 10.0), (5.0, 30.0)], [(5.0, 40.0), (5.0, 50.0)]]
    );
    // It hides nothing and adds nothing to the bodies.
    let without = b
        .project_hlr_bodies(&[block, above], &[], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0])
        .unwrap();
    assert_eq!(all.bodies, without.bodies);
}

/// The way of a bolt into a bore of a plate, as an exploded view draws it: it runs into the hole
/// that one looks into, and not over the material round it.
#[test]
fn a_line_into_a_bore_is_seen_as_far_as_one_sees_into_it() {
    let mut b = OcctBackend::new();
    let plate = b.box3(40.0, 40.0, 10.0).unwrap();
    let drill = b.cylinder(6.0, 30.0).unwrap();
    let drill = b.translate(drill, 20.0, 20.0, -5.0).unwrap();
    let plate = b.cut(plate, drill).unwrap();
    let line = [[20.0, 20.0, 5.0], [20.0, 20.0, 40.0]];
    let iso = datum_core::draw::ViewDir::Iso;
    let ((dx, dy, dz), (ux, uy, uz)) = (iso.dir(), iso.up());
    let all = b
        .project_hlr_bodies(&[plate], &[line], [dx, dy, dz], [ux, uy, uz])
        .unwrap();
    let (seen, hidden) = (
        length(&all.lines, EdgeKind::Visible),
        length(&all.lines, EdgeKind::Hidden),
    );
    // Of 35 mm the 30 above the plate, and a little of the 5 in it.
    let on_paper = (2.0f64 / 3.0).sqrt();
    assert!(
        (seen + hidden - 35.0 * on_paper).abs() < 1e-3,
        "{seen} {hidden}"
    );
    assert!(seen > 30.0 * on_paper + 0.5, "{seen}");
    assert!(hidden > 0.5, "{hidden}");
}
