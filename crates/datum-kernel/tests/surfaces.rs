//! Patches and the solids made of them, against formulas.
#![cfg(feature = "kernel")]

use datum_kernel::{new_ctx, Digests, OcctCtx, UniquePtr};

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

/// The flat patch with these corners: along u from `a` to `b`, along v from `a` to `c`.
fn flat(c: &mut UniquePtr<OcctCtx>, a: [f64; 3], b: [f64; 3], d: [f64; 3], e: [f64; 3]) -> usize {
    c.pin_mut()
        .surface_patch(2, [a, b, d, e].as_flattened())
        .unwrap()
}

/// The six sides of a box, some of them facing in.
fn sides(c: &mut UniquePtr<OcctCtx>, [x, y, z]: [f64; 3]) -> Vec<usize> {
    let p = |i: u8| {
        let at = |bit: u8, size: f64| if i & bit == 0 { 0.0 } else { size };
        [at(1, x), at(2, y), at(4, z)]
    };
    [
        [0, 1, 2, 3],
        [4, 5, 6, 7],
        [0, 1, 4, 5],
        [2, 3, 6, 7],
        [0, 2, 4, 6],
        [1, 3, 5, 7],
    ]
    .map(|[a, b, d, e]| flat(c, p(a), p(b), p(d), p(e)))
    .to_vec()
}

#[test]
fn a_patch_of_degree_one_to_three_is_the_surface_of_its_net() {
    let mut c = ctx();
    // A net of 5 x 4 poles in a plane, as far apart as the knots of a clamped cubic want them or not: flat.
    let net: Vec<[f64; 3]> = (0..4)
        .flat_map(|v| (0..5).map(move |u| [f64::from(u * u), f64::from(v), 0.0]))
        .collect();
    let patch = c.pin_mut().surface_patch(5, net.as_flattened()).unwrap();
    near(c.pin_mut().surface_area(patch).unwrap(), 48.0);
    let mut kinds = Vec::new();
    c.pin_mut().face_surface_types(patch, &mut kinds).unwrap();
    assert_eq!(kinds, [6]);
    // A quarter of it, from the middle of both ranges on: the net of u is no straight measure, that of v is.
    let part = c
        .pin_mut()
        .trim_surface(patch, 0.0, 1.0, 0.25, 0.75)
        .unwrap();
    near(c.pin_mut().surface_area(part).unwrap(), 24.0);
    let part = c.pin_mut().trim_surface(part, 0.0, 1.0, 0.5, 1.0).unwrap();
    near(c.pin_mut().surface_area(part).unwrap(), 12.0);
    assert!(c.pin_mut().trim_surface(patch, 0.5, 0.5, 0.0, 1.0).is_err());
    assert!(c.pin_mut().trim_surface(patch, 0.0, 1.1, 0.0, 1.0).is_err());

    let mut refused =
        |cols: usize, net: &[f64]| assert!(c.pin_mut().surface_patch(cols, net).is_err());
    refused(0, &[]);
    refused(1, &[0.0; 6]);
    refused(2, &[0.0; 6]);
    refused(2, &[0.0; 13]);
    refused(2, &[0.0; 12]);
    refused(
        2,
        &[
            0.0,
            0.0,
            f64::NAN,
            1.0,
            0.0,
            0.0,
            0.0,
            1.0,
            0.0,
            1.0,
            1.0,
            0.0,
        ],
    );
}

#[test]
fn six_sides_are_sewn_to_a_box_that_knows_them() {
    let mut c = ctx();
    let sides = sides(&mut c, [2.0, 3.0, 4.0]);
    let solid = c.pin_mut().stitch(&sides).unwrap();
    near(c.volume(solid).unwrap(), 24.0);
    assert!(c.pin_mut().valid_single_solid(solid).unwrap());
    let (mut operands, mut faces) = (Vec::new(), Vec::new());
    assert_eq!(c.face_history(solid, &mut operands, &mut faces).unwrap(), 4);
    assert_eq!(operands, sides);
    let mut from: Vec<u32> = faces.chunks(2).map(|row| row[0]).collect();
    from.sort_unstable();
    assert_eq!(from, [0, 1, 2, 3, 4, 5]);

    let open = c.pin_mut().stitch(&sides[..5]).unwrap_err();
    assert!(open.what().contains("4 free edges"), "{}", open.what());
    assert!(c.pin_mut().stitch(&sides[..1]).is_err());
}

#[test]
fn a_patch_is_thickened_to_the_side_of_its_normal_and_stays_a_wall() {
    let mut c = ctx();
    let patch = flat(
        &mut c,
        [0.0; 3],
        [5.0, 0.0, 0.0],
        [0.0, 4.0, 0.0],
        [5.0, 4.0, 0.0],
    );
    for thickness in [1.5, -1.5] {
        let solid = c.pin_mut().thicken(patch, thickness).unwrap();
        near(c.volume(solid).unwrap(), 30.0);
        let (low, high) = {
            let b = datum_kernel::measure_bbox_tight(c.pin_mut(), solid).unwrap();
            (b.min_z, b.max_z)
        };
        assert!(
            (low - thickness.min(0.0)).abs() < 1e-6 && (high - thickness.max(0.0)).abs() < 1e-6
        );
        let (mut operands, mut faces) = (Vec::new(), Vec::new());
        c.face_history(solid, &mut operands, &mut faces).unwrap();
        assert_eq!(operands, [patch]);
        assert_eq!(faces.chunks(2).filter(|row| *row == [0, 0]).count(), 1);
    }
    assert!(c.pin_mut().thicken(patch, 0.0).is_err());
    let solid = c.pin_mut().box3(1.0, 1.0, 1.0).unwrap();
    assert!(c.pin_mut().thicken(solid, 1.0).is_err());
}
