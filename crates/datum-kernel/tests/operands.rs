//! Booleans whose operands have several solids, against formulas: solids that overlap count once, and solids
//! that touch stay the bodies they are. (Which face each face was: the tests in `src/groups.rs`.)
#![cfg(feature = "kernel")]

use std::f64::consts::PI;

use datum_kernel::{new_ctx, Digests, OcctCtx, UniquePtr};

const CUT: u8 = 0;
const INTERSECT: u8 = 1;
const FUSE: u8 = 2;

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

/// Builds shapes; a box and a cylinder by their place and size.
struct Build(UniquePtr<OcctCtx>);

impl Build {
    fn cube(&mut self, at: [f64; 3], size: [f64; 3]) -> usize {
        let h = self.0.pin_mut().box3(size[0], size[1], size[2]).unwrap();
        self.at(h, at)
    }
    fn pin(&mut self, at: [f64; 3], diameter: f64, height: f64) -> usize {
        let h = self.0.pin_mut().cylinder(diameter, height).unwrap();
        self.at(h, at)
    }
    fn at(&mut self, h: usize, [x, y, z]: [f64; 3]) -> usize {
        self.0.pin_mut().translate(h, x, y, z).unwrap()
    }
    fn union(&mut self, parts: &[usize]) -> usize {
        self.0.pin_mut().compound(parts).unwrap()
    }
    fn boolean(&mut self, op: u8, a: usize, b: usize) -> usize {
        let mut c = self.0.pin_mut();
        match op {
            CUT => c.cut(a, b),
            INTERSECT => c.intersect(a, b),
            _ => c.fuse(a, b),
        }
        .unwrap()
    }
    /// Volume, area, solids and faces of `h`, which is valid.
    #[track_caller]
    fn is(&mut self, h: usize, volume: f64, area: f64, solids: usize, faces: usize) {
        near(self.0.volume(h).unwrap(), volume);
        near(self.0.pin_mut().surface_area(h).unwrap(), area);
        assert!(self.0.pin_mut().brep_check_valid(h).unwrap());
        assert_eq!(
            self.0.pin_mut().solids_of(h).unwrap().len(),
            solids,
            "solids"
        );
        assert_eq!(self.0.face_total(h).unwrap(), faces, "faces");
    }
}

/// Two boxes of 20 x 20 x 20 that run through each other by 10 x 15 x 15, and a pin of 6 mm along z through
/// both: over a height of 20 through the one, from 5 to 25 through the other.
#[test]
fn two_boxes_through_each_other_are_cut_and_fused_and_intersected_as_one_body() {
    let b = &mut Build(ctx());
    let one = b.cube([0.0; 3], [20.0; 3]);
    let two = b.cube([10.0, 5.0, 5.0], [20.0; 3]);
    let both = b.union(&[one, two]);
    let pin = b.pin([14.0, 10.0, -10.0], 6.0, 60.0);
    let (disc, wall) = (9.0 * PI, 6.0 * PI);
    // Together: the volume and the surface of both without what they share.
    let volume = 16000.0 - 10.0 * 15.0 * 15.0;
    let area = 4800.0 - 2.0 * (15.0 * 15.0 + 2.0 * 10.0 * 15.0);
    let faces = 12;

    let cut = b.boolean(CUT, both, pin);
    let bored = area - 2.0 * disc + 25.0 * wall;
    b.is(cut, volume - 25.0 * disc, bored, 1, faces + 1);
    let left = b.boolean(CUT, pin, both);
    b.is(left, 35.0 * disc, 4.0 * disc + 35.0 * wall, 2, 6);
    let fused = [b.boolean(FUSE, both, pin), b.boolean(FUSE, pin, both)];
    let grown = area + 35.0 * wall;
    for fused in fused {
        b.is(fused, volume + 35.0 * disc, grown, 1, faces + 4);
    }
    // The pin within both, whose wall is one face.
    for (x, y) in [(both, pin), (pin, both)] {
        let shared = b.boolean(INTERSECT, x, y);
        b.is(shared, 25.0 * disc, 2.0 * disc + 25.0 * wall, 1, 3);
    }
}

/// The two examples of issue #92 whose cut was wrong without a word, and the third.
#[test]
fn a_slot_of_two_boxes_and_a_bore_through_a_doubled_hub_are_cut_whole() {
    let b = &mut Build(ctx());
    let slots = [
        b.cube([1.0, 2.0, 0.0], [5.0, 1.0, 3.0]),
        b.cube([1.0, 2.0, 2.0], [2.0, 3.0, 3.0]),
    ];
    let slots = b.union(&slots);
    let block = b.cube([0.0, 1.0, 1.0], [5.0, 5.0, 3.0]);
    let slotted = b.boolean(CUT, block, slots);
    // In the block: 4 x 1 x 2 of the one, 2 x 3 x 2 of the other, 2 x 1 x 1 in both.
    near(b.0.volume(slotted).unwrap(), 75.0 - 8.0 - 12.0 + 2.0);

    let hub = b.pin([0.0; 3], 9.0, 2.0);
    let arm = b.cube([-38.0, -7.0, 0.0], [38.0, 14.0, 2.0]);
    let lever = b.boolean(FUSE, hub, arm);
    let doubled = b.union(&[lever, hub]);
    let bore = b.pin([0.0; 3], 4.0, 2.0);
    let bored = b.boolean(CUT, doubled, bore);
    // The arm, and the half of the hub beside it.
    let whole = 38.0 * 14.0 * 2.0 + PI * 4.5 * 4.5;
    near(b.0.volume(bored).unwrap(), whole - PI * 4.0 * 2.0);
    assert_eq!(b.0.pin_mut().solids_of(bored).unwrap().len(), 1);
    let pin = b.pin([0.0; 3], 3.0, 2.0);
    let shared = b.boolean(INTERSECT, bored, pin);
    near(b.0.volume(shared).unwrap(), 0.0);

    // A box and three boxes that overlap each other in it: 3 x 3 x 1 of nine cells of 1.
    let plate = b.cube([0.0; 3], [3.0, 3.0, 1.0]);
    let three = [
        b.cube([-1.0, 0.0, -1.0], [3.0, 3.0, 3.0]),
        b.cube([1.0, 0.0, -1.0], [3.0, 2.0, 3.0]),
        b.cube([0.0, 1.0, -1.0], [3.0, 3.0, 3.0]),
    ];
    let three = b.union(&three);
    for (x, y) in [(plate, three), (three, plate)] {
        let shared = b.boolean(INTERSECT, x, y);
        near(b.0.volume(shared).unwrap(), 9.0);
        near(b.0.pin_mut().surface_area(shared).unwrap(), 18.0 + 12.0);
        assert_eq!(b.0.pin_mut().solids_of(shared).unwrap().len(), 1);
    }
}

/// A ball within a box, and boxes within each other: the inner one adds nothing, wherever the tool is.
#[test]
fn a_solid_inside_another_one_of_its_operand_is_no_matter() {
    let b = &mut Build(ctx());
    let outer = b.cube([-10.0; 3], [20.0; 3]);
    let ball = b.0.pin_mut().sphere(8.0).unwrap();
    let inner = b.cube([-3.0; 3], [6.0; 3]);
    for (x, y) in [
        (outer, ball),
        (ball, outer),
        (outer, inner),
        (inner, outer),
        (outer, outer),
    ] {
        let both = b.union(&[x, y]);
        // Beside the inner one, through its middle, and only its corner.
        for (at, length) in [([7.0, 7.0, -20.0], 20.0), ([0.0, 0.0, -20.0], 20.0)] {
            let pin = b.pin(at, 2.0, 40.0);
            let cut = b.boolean(CUT, both, pin);
            b.is(
                cut,
                8000.0 - PI * length,
                2400.0 + 2.0 * PI * (length - 1.0),
                1,
                7,
            );
            let shared = b.boolean(INTERSECT, both, pin);
            near(b.0.volume(shared).unwrap(), PI * length);
            assert_eq!(b.0.pin_mut().solids_of(shared).unwrap().len(), 1);
            let fused = b.boolean(FUSE, both, pin);
            near(b.0.volume(fused).unwrap(), 8000.0 + PI * length);
            assert_eq!(b.0.pin_mut().solids_of(fused).unwrap().len(), 1);
        }
    }
}

/// Two boxes that touch, and a plug in the hole of a plate, stay two bodies, and no line is drawn into a face.
#[test]
fn solids_that_touch_stay_apart_in_a_cut_and_are_welded_by_a_fuse() {
    let b = &mut Build(ctx());
    let large = b.cube([0.0; 3], [20.0; 3]);
    let small = b.cube([20.0, 5.0, 5.0], [5.0; 3]);
    let both = b.union(&[large, small]);
    let pin = b.pin([10.0, 10.0, -10.0], 6.0, 60.0);
    let (disc, wall) = (9.0 * PI, 6.0 * PI);
    let cut = b.boolean(CUT, both, pin);
    b.is(
        cut,
        8125.0 - 20.0 * disc,
        2550.0 - 2.0 * disc + 20.0 * wall,
        2,
        13,
    );
    let fused = b.boolean(FUSE, both, pin);
    let area = 2550.0 - 50.0 + 40.0 * wall;
    b.is(fused, 8125.0 + 40.0 * disc, area, 1, 11 + 4);

    // The plug stands out of the hole on both sides, so the boxes of the two lie in each other.
    let plate = b.cube([-10.0, -10.0, 0.0], [20.0, 20.0, 5.0]);
    let plug = b.pin([0.0, 0.0, -2.0], 8.0, 9.0);
    let holed = b.boolean(CUT, plate, plug);
    let plugged = b.union(&[holed, plug]);
    let bore = b.pin([6.0, 6.0, -5.0], 2.0, 20.0);
    let cut = b.boolean(CUT, plugged, bore);
    let volume = 2000.0 - 80.0 * PI - 5.0 * PI + 144.0 * PI;
    near(b.0.volume(cut).unwrap(), volume);
    assert_eq!(b.0.pin_mut().solids_of(cut).unwrap().len(), 2);
    assert_eq!(b.0.face_total(cut).unwrap(), 8 + 3);
}

/// A tool that misses leaves a base of solids that overlap as it is.
#[test]
fn a_miss_leaves_the_base_as_it_is() {
    let b = &mut Build(ctx());
    let one = b.cube([0.0; 3], [20.0; 3]);
    let two = b.cube([10.0, 5.0, 5.0], [20.0; 3]);
    let both = b.union(&[one, two]);
    let beside = b.cube([100.0, 0.0, 0.0], [1.0; 3]);
    let cut = b.boolean(CUT, both, beside);
    b.is(cut, 16000.0, 4800.0, 2, 12);
    let shared = b.boolean(INTERSECT, both, beside);
    near(b.0.volume(shared).unwrap(), 0.0);
}

#[test]
fn a_swept_body_and_the_pieces_of_a_shape() {
    let b = &mut Build(ctx());
    let block = b.cube([0.0; 3], [2.0, 3.0, 4.0]);
    // Its box drawn along: what its outline sweeps over, and itself.
    let swept = b.0.pin_mut().prism_solid(block, 10.0, 0.0, 0.0).unwrap();
    near(b.0.volume(swept).unwrap(), 144.0);
    let slanted = b.0.pin_mut().prism_solid(block, 1.0, 1.0, 1.0).unwrap();
    near(b.0.volume(slanted).unwrap(), 24.0 + 12.0 + 8.0 + 6.0);
    assert!(b.0.pin_mut().prism_solid(block, 0.0, 0.0, 0.0).is_err());
    // A post along its axis, and askew, where its wall looks both ahead and back.
    let post = b.pin([0.0; 3], 10.0, 10.0);
    let longer = b.0.pin_mut().prism_solid(post, 0.0, 0.0, -5.0).unwrap();
    near(b.0.volume(longer).unwrap(), 25.0 * PI * 15.0);
    let askew = b.0.pin_mut().prism_solid(post, 3.0, 2.0, 5.0).unwrap_err();
    assert!(askew.what().starts_with("E0417"), "{}", askew.what());

    let mut pieces = |parts: &[usize]| {
        let all = b.union(parts);
        b.0.pin_mut().connected_pieces(all).unwrap()
    };
    assert_eq!(pieces(&[block]), 1);
    assert_eq!(pieces(&[block, swept]), 1);
    let touching = b.cube([2.0, 0.0, 0.0], [1.0; 3]);
    let apart = b.cube([20.0, 0.0, 0.0], [1.0; 3]);
    let ball = b.0.pin_mut().sphere(1.0).unwrap();
    let ball = b.at(ball, [1.0, 1.0, 1.0]);
    // A ball inside, cut out: a cavity is no piece, and a ball in the cavity is one.
    let hollow = b.boolean(CUT, block, ball);
    let core = b.0.pin_mut().sphere(0.5).unwrap();
    let core = b.at(core, [1.0, 1.0, 1.0]);
    let mut pieces = |parts: &[usize]| {
        let all = b.union(parts);
        b.0.pin_mut().connected_pieces(all).unwrap()
    };
    assert_eq!(pieces(&[block, touching]), 1);
    assert_eq!(pieces(&[block, apart, touching]), 2);
    assert_eq!(pieces(&[hollow]), 1);
    assert_eq!(pieces(&[hollow, core, apart]), 3);

    let two = b.union(&[block, apart]);
    let mut single = |h| b.0.pin_mut().valid_single_solid(h).unwrap();
    assert!(single(block) && single(hollow) && !single(two));
}
