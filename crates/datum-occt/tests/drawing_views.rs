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
use datum_core::geom::{EdgeKind, GeometryBackend, Handle};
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
    // A Ø20×40 cylinder with both rims filleted R2, tilted 30° about X. Its exact extents
    // are analytic: the filleted cylinder is an R8 cylinder over z 2..38 grown by an R2
    // ball, so along a unit direction u its support is
    //   max(u·c0, u·c1) + 8·|u⊥| + 2   (c0 = 2a, c1 = 38a, a the tilted axis).
    // The fillet tori make the conservative `BRepBndLib::Add` box visibly loose (it boxes
    // their B-spline/UV extent), which is exactly the reported bug.
    let mut b = OcctBackend::new();
    let cyl = b.cylinder(20.0, 40.0).expect("cylinder");
    let rounded = b.fillet(cyl, 2.0).expect("fillet the rims");
    let part = b
        .rotate(rounded, 1.0, 0.0, 0.0, 30f64.to_radians())
        .expect("tilt");

    // Guard: the fixture really separates the two boxes, so this test proves something.
    let loose = b.measure_bbox(part).expect("loose bbox");
    assert!(
        loose.max[0] - loose.min[0] > 20.05,
        "the conservative box must be loose on this fixture: {loose:?}"
    );

    let (drawing, _) =
        project_drawing(&mut b, part, "tilted".to_string(), "test".to_string()).expect("draw");
    let (w, d, h) = drawing.overall.expect("measured overall");
    let (s, c) = (30f64.to_radians().sin(), 30f64.to_radians().cos());
    let ey = 36.0 * s + 16.0 * c + 4.0;
    let ez = 36.0 * c + 16.0 * s + 4.0;
    assert!((w - 20.0).abs() < 1e-3, "X extent {w} vs 20");
    assert!((d - ey).abs() < 1e-3, "Y extent {d} vs {ey}");
    assert!((h - ez).abs() < 1e-3, "Z extent {h} vs {ez}");
}
