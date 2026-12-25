//! The bridge by itself: the arena, and shapes whose measures are known from a formula.
#![cfg(feature = "kernel")]

use std::f64::consts::PI;

use datum_kernel::{measure_bbox, measure_bbox_tight, new_ctx, Digests, OcctCtx, UniquePtr};

fn ctx() -> UniquePtr<OcctCtx> {
    new_ctx(Digests {
        mesh_key: |_, _| false,
        face_key: |_| [0; 32],
    })
}

/// `x` is `y` but for a billionth.
#[track_caller]
fn near(x: f64, y: f64) {
    assert!((x - y).abs() <= 1e-9 * y.abs().max(1.0), "{x} is not {y}");
}

#[test]
fn a_released_shape_has_a_stale_handle_also_when_its_place_is_taken_again() {
    let mut c = ctx();
    let a = c.pin_mut().box3(1.0, 1.0, 1.0).unwrap();
    let mark = (c.arena_len(), c.arena_epoch());
    let b = c.pin_mut().box3(2.0, 1.0, 1.0).unwrap();
    c.pin_mut().arena_truncate(mark.0, mark.1).unwrap();
    let d = c.pin_mut().box3(3.0, 1.0, 1.0).unwrap();
    assert_ne!(b, d);
    assert!(c.volume(b).unwrap_err().what().contains("stale"));
    near(c.volume(a).unwrap(), 1.0);
    near(c.volume(d).unwrap(), 3.0);
    // A mark between the two is of no use any more: the arena below it was filled again.
    assert!(c.arena_mark_live(mark.0, mark.1));
    assert!(!c.arena_mark_live(mark.0 + 1, mark.1));
    let refused = c.pin_mut().arena_truncate(mark.0 + 1, mark.1).unwrap_err();
    assert!(refused.what().contains("stale"));
    let nowhere = c.volume(99 | (7 << 32)).unwrap_err();
    assert!(nowhere.what().contains("out of range"));
}

#[test]
fn a_bundle_takes_shapes_and_their_histories_into_another_arena() {
    let (mut from, mut to) = (ctx(), ctx());
    let outside = from.pin_mut().box3(1.0, 1.0, 1.0).unwrap();
    let mark = (from.arena_len(), from.arena_epoch());
    let a = from.pin_mut().box3(2.0, 2.0, 2.0).unwrap();
    let b = from.pin_mut().translate(a, 5.0, 0.0, 0.0).unwrap();
    let both = from.pin_mut().compound(&[a, b]).unwrap();
    let foreign = from
        .pin_mut()
        .locate(outside, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, 0.0)
        .unwrap();
    let mut left = Vec::new();
    let bundle = from
        .pin_mut()
        .arena_export(mark.0, mark.1, &mut left)
        .unwrap();
    assert_eq!(left, [a, b, both, foreign]);
    assert!(from.volume(a).is_err());
    // In an arena that is not empty the handles are others.
    to.pin_mut().sphere(1.0).unwrap();
    let new = to.pin_mut().arena_import(bundle).unwrap();
    near(to.volume(new[2]).unwrap(), 16.0);
    let (mut operands, mut faces) = (Vec::new(), Vec::new());
    assert_eq!(
        to.face_history(new[2], &mut operands, &mut faces).unwrap(),
        4
    );
    assert_eq!(operands, [new[0], new[1]]);
    // Six faces of each, in their order.
    let expected: Vec<u32> = (0..12).flat_map(|k| [k / 6, k % 6]).collect();
    assert_eq!(faces, expected);
    // The operand of the last one stayed behind, so nothing is known of its faces.
    operands.clear();
    assert_eq!(
        to.face_history(new[3], &mut operands, &mut Vec::new())
            .unwrap(),
        0
    );
    assert!(operands.is_empty());
}

#[test]
fn a_kept_shape_and_its_instances_share_nothing() {
    let mut c = ctx();
    let a = c.pin_mut().cylinder(2.0, 3.0).unwrap();
    let slot = c.pin_mut().memo_keep(a).unwrap();
    let one = c.pin_mut().memo_instance(slot).unwrap();
    let two = c.pin_mut().memo_instance(slot).unwrap();
    let moved = c
        .pin_mut()
        .locate(a, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 9.0)
        .unwrap();
    let mut shared = Vec::new();
    c.pairs_share(&[a, one, a, a], &[one, two, moved, 77], 3, &mut shared)
        .unwrap();
    assert_eq!(shared, [0, 0, 1, 1]);
    // An empty cut has no part that could be copied.
    let nothing = c.pin_mut().cut(a, a).unwrap();
    assert!(c.pin_mut().memo_keep(nothing).is_err());
}

#[test]
fn primitives_have_the_volumes_and_areas_of_their_formulas() {
    let mut c = ctx();
    let box_ = c.pin_mut().box3(2.0, 3.0, 4.0).unwrap();
    let cylinder = c.pin_mut().cylinder(4.0, 5.0).unwrap();
    let cone = c.pin_mut().cone(3.0, 0.0, 4.0).unwrap();
    let sphere = c.pin_mut().sphere(6.0).unwrap();
    let wedge = c.pin_mut().revolve(2.0, 5.0, PI / 2.0).unwrap();
    let ring = c.pin_mut().revolve(2.0, 5.0, 2.0 * PI).unwrap();
    let triangle = c
        .pin_mut()
        .profile(&[0.0, 0.0, 3.0, 0.0, 0.0, 4.0])
        .unwrap();
    let prism = c.pin_mut().extrude(triangle, 10.0).unwrap();
    for (h, volume, area) in [
        (box_, 24.0, 52.0),
        (cylinder, 20.0 * PI, 28.0 * PI),
        (cone, 12.0 * PI, 24.0 * PI),
        (sphere, 36.0 * PI, 36.0 * PI),
        (wedge, 5.0 * PI, 7.0 * PI + 20.0),
        (ring, 20.0 * PI, 28.0 * PI),
        (prism, 60.0, 132.0),
    ] {
        near(c.volume(h).unwrap(), volume);
        near(c.pin_mut().surface_area(h).unwrap(), area);
        assert!(c.pin_mut().brep_check_valid(h).unwrap());
        assert!(!c.open_surface(h).unwrap());
    }
    assert!(c.open_surface(triangle).unwrap());
    for refused in [
        c.pin_mut().box3(1.0, 0.0, 1.0),
        c.pin_mut().cylinder(f64::INFINITY, 1.0),
        c.pin_mut().cone(0.0, 0.0, 1.0),
        c.pin_mut().sphere(f64::NAN),
        c.pin_mut().revolve(1.0, 1.0, 7.0),
        c.pin_mut().profile(&[0.0, 0.0, 1.0, 0.0]),
        c.pin_mut().extrude(triangle, -1.0),
    ] {
        assert!(refused.is_err());
    }
}

#[test]
fn moves_keep_volumes_and_boxes_follow() {
    let mut c = ctx();
    let a = c.pin_mut().box3(1.0, 2.0, 3.0).unwrap();
    let moved = c.pin_mut().translate(a, 10.0, 0.0, 0.0).unwrap();
    let turned = c.pin_mut().rotate(moved, 0.0, 0.0, 2.0, PI / 2.0).unwrap();
    let also = c.pin_mut().rotate_z(moved, PI / 2.0).unwrap();
    let placed = c
        .pin_mut()
        .locate(a, 0.0, 0.0, 1.0, PI / 2.0, 0.0, 10.0, 0.0)
        .unwrap();
    let mirrored = c.pin_mut().mirror(moved, 1.0, 0.0, 0.0).unwrap();
    let corners = [
        (turned, [-2.0, 10.0, 0.0], [0.0, 11.0, 3.0]),
        (also, [-2.0, 10.0, 0.0], [0.0, 11.0, 3.0]),
        (placed, [-2.0, 10.0, 0.0], [0.0, 11.0, 3.0]),
        (mirrored, [-11.0, 0.0, 0.0], [-10.0, 2.0, 3.0]),
    ];
    for (h, low, high) in corners {
        near(c.volume(h).unwrap(), 6.0);
        let b = measure_bbox_tight(c.pin_mut(), h).unwrap();
        for (found, known) in [b.min_x, b.min_y, b.min_z, b.max_x, b.max_y, b.max_z]
            .into_iter()
            .zip(low.into_iter().chain(high))
        {
            near(found, known);
        }
        let wide = measure_bbox(c.pin_mut(), h).unwrap();
        assert!(wide.min_x <= b.min_x && wide.max_z >= b.max_z);
        assert!((wide.max_z - b.max_z) < 1e-6);
    }
    let along = c.pin_mut().bounding_extent(a, 0.0, 3.0, 4.0).unwrap();
    assert!((along - (2.0 * 0.6 + 3.0 * 0.8)).abs() < 1e-6);
    assert!(c.pin_mut().rotate(a, 0.0, 0.0, 0.0, 1.0).is_err());
    assert!(c
        .pin_mut()
        .locate(a, 0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0)
        .is_ok());
}

#[test]
fn booleans_give_what_formulas_say_and_tell_where_faces_come_from() {
    let mut c = ctx();
    let block = c.pin_mut().box3(10.0, 10.0, 10.0).unwrap();
    let pin = c.pin_mut().cylinder(4.0, 20.0).unwrap();
    let pin = c.pin_mut().translate(pin, 5.0, 5.0, -5.0).unwrap();
    let (hole, all) = (40.0 * PI, 80.0 * PI);
    let cut = c.pin_mut().cut(block, pin).unwrap();
    let common = c.pin_mut().intersect(block, pin).unwrap();
    let fused = c.pin_mut().fuse(block, pin).unwrap();
    near(c.volume(cut).unwrap(), 1000.0 - hole);
    near(c.volume(common).unwrap(), hole);
    near(c.volume(fused).unwrap(), 1000.0 - hole + all);
    // Seven faces: the six of the block and the wall of the pin, none of them new.
    let (mut operands, mut faces) = (Vec::new(), Vec::new());
    assert_eq!(c.face_history(cut, &mut operands, &mut faces).unwrap(), 4);
    assert_eq!(operands, [block, pin]);
    let mut from: Vec<u32> = faces.as_chunks::<2>().0.iter().map(|f| f[0]).collect();
    from.sort_unstable();
    assert_eq!(from, [0, 0, 0, 0, 0, 0, 1]);
    // The operands are as they were.
    near(c.volume(block).unwrap(), 1000.0);
    assert!(c.pin_mut().cut(block, 12345).is_err());
    assert!(c.pin_mut().fuse_many(&[block]).is_err());
}

#[test]
fn a_batch_gives_what_the_calls_give_whatever_the_threads() {
    let make = |c: &mut UniquePtr<OcctCtx>| {
        let block = c.pin_mut().box3(10.0, 10.0, 10.0).unwrap();
        let ball = c.pin_mut().sphere(8.0).unwrap();
        [block, ball]
    };
    let mut alone = ctx();
    let [block, ball] = make(&mut alone);
    let known = [
        alone.pin_mut().cut(block, ball).unwrap(),
        alone.pin_mut().intersect(block, ball).unwrap(),
        alone.pin_mut().fuse(block, ball).unwrap(),
    ];
    let known = known.map(|h| alone.volume(h).unwrap());
    for threads in [1, 4] {
        let mut c = ctx();
        let [block, ball] = make(&mut c);
        let (mut ok, mut handles, mut errors) = (Vec::new(), Vec::new(), Vec::new());
        let (a, b) = ([block, block, 99, block], [ball; 4]);
        c.pin_mut()
            .booleans(
                &[0, 1, 0, 2],
                &a,
                &b,
                threads,
                &mut ok,
                &mut handles,
                &mut errors,
            )
            .unwrap();
        assert_eq!(ok, [1, 1, 0, 1]);
        assert!(errors[2].contains("out of range") && errors[0].is_empty());
        let volumes: Vec<f64> = handles.iter().map(|&h| c.volume(h).unwrap()).collect();
        assert_eq!(volumes, known);
        let (mut codes, mut errors) = (Vec::new(), Vec::new());
        c.pin_mut()
            .cut_measures(
                &[block, 99],
                &[ball, ball],
                threads,
                &mut codes,
                &mut errors,
            )
            .unwrap();
        assert_eq!(codes[..3], [1.0, 1.0, known[0]]);
        assert_eq!(codes[5..], [3.0, 0.0, 0.0, 0.0, 0.0]);
        assert_eq!(errors.len(), 6);
    }
}

/// A corner of an outline with a line, and one with the arc of a circle through (`ax`, `ay`).
fn line(x: f64, y: f64) -> [f64; 7] {
    [x, y, 0.0, 0.0, 0.0, 0.0, 0.0]
}
fn arc(x: f64, y: f64, ax: f64, ay: f64) -> [f64; 7] {
    [x, y, 1.0, ax, ay, 0.0, 0.0]
}

#[test]
fn outlines_have_true_arcs_and_holes_and_turn_about_a_line_of_their_plane() {
    let mut c = ctx();
    let disc = [arc(12.0, 0.0, 10.0, 2.0), arc(8.0, 0.0, 10.0, -2.0)];
    let disc = c.pin_mut().profile_outline(disc.as_flattened()).unwrap();
    near(c.pin_mut().surface_area(disc).unwrap(), 4.0 * PI);
    // A disc turned about the Y axis is a ring: 2 pi R times its area. The same from a line on the other side.
    for (x, down) in [(0.0, 1.0), (20.0, -1.0)] {
        let ring = c
            .pin_mut()
            .revolve_profile(disc, x, 0.0, 0.0, down, 2.0 * PI)
            .unwrap();
        near(c.volume(ring).unwrap(), 80.0 * PI * PI);
        let half = c
            .pin_mut()
            .revolve_profile(disc, x, 0.0, 0.0, down, PI)
            .unwrap();
        near(c.volume(half).unwrap(), 40.0 * PI * PI);
        // It starts at +X and turns counterclockwise, whichever way the line runs.
        let b = measure_bbox_tight(c.pin_mut(), half).unwrap();
        // (The kernel's tight box may be 1e-7 mm larger than the body.)
        assert!((b.max_y - 12.0).abs() < 2e-7 && b.min_y.abs() < 2e-7);
    }
    let across = c.pin_mut().revolve_profile(disc, 10.5, 0.0, 0.0, 1.0, 1.0);
    assert!(across
        .unwrap_err()
        .what()
        .contains("crosses the revolve axis"));
    // A plate with a round hole, which runs clockwise.
    let plate = [
        line(0.0, 0.0),
        line(20.0, 0.0),
        line(20.0, 20.0),
        line(0.0, 20.0),
    ];
    let hole = [arc(8.0, 10.0, 10.0, 12.0), arc(12.0, 10.0, 10.0, 8.0)];
    let corners = [&plate[..], &hole[..]].concat();
    let holed = c
        .pin_mut()
        .profile_area(corners.as_flattened(), &[4, 2])
        .unwrap();
    let holed = c.pin_mut().extrude(holed, 3.0).unwrap();
    near(c.volume(holed).unwrap(), 3.0 * (400.0 - 4.0 * PI));
    // The parabola of a Bezier curve of degree 2 has two thirds of the triangle's area.
    let bow = [line(3.0, 0.0), [0.0, 0.0, 2.0, 1.5, 4.0, 0.0, 0.0]];
    let bow = c.pin_mut().profile_outline(bow.as_flattened()).unwrap();
    near(c.pin_mut().surface_area(bow).unwrap(), 4.0);
    let flat = [arc(0.0, 0.0, 1.0, 0.0), line(2.0, 0.0), line(2.0, 2.0)];
    let flat = c
        .pin_mut()
        .profile_outline(flat.as_flattened())
        .unwrap_err();
    assert!(flat.what().contains("collinear"));
}
