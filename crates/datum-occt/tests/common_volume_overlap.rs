//! `common_volume` of COMPOUNDS against the real kernel. It sums the commons solid by solid
//! (one boolean of two big compounds ran out of memory); that sum is the compounds' common
//! only while no two solids of one operand overlap each other inside the other operand. A
//! `union` compound's members may overlap, and counting their shared volume once per pair
//! over-reports the common — a containment check (`lost = v - common`, the reseat check
//! `common >= fraction * vol`) would then pass on lost material.

use datum_core::geom::{GeometryBackend, Handle};
use datum_occt::OcctBackend;

fn block(b: &mut OcctBackend, at: [f64; 3], size: [f64; 3]) -> Handle {
    let h = b.box3(size[0], size[1], size[2]).expect("box");
    b.translate(h, at[0], at[1], at[2]).expect("move")
}

// Value: protects=common_volume counts volume shared by two overlapping solids of one compound operand once; fails_when=the pairwise sum counts an operand's internal overlap once per pair (the 1500 mm³ union reads 2000 mm³, more than either operand holds); why_new=no test had an operand whose own solids overlap; seam=none; no_claim=compounds of non-solid shapes.
#[test]
fn overlapping_solids_of_one_operand_are_counted_once() {
    let mut b = OcctBackend::new();
    // Two 10 mm cubes overlapping by half: their union is 15 x 10 x 10 = 1500 mm³.
    let left = block(&mut b, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let right = block(&mut b, [5.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let pair = b.compound(&[left, right]).expect("compound");
    // A slab covering the whole union, and one covering only its overlap region.
    let slab = block(&mut b, [-1.0, -1.0, -1.0], [17.0, 12.0, 12.0]);
    let middle = block(&mut b, [5.0, -1.0, -1.0], [5.0, 12.0, 12.0]);

    for (x, y) in [(pair, slab), (slab, pair)] {
        let v = b.common_volume(x, y).expect("common");
        assert!(
            (v - 1500.0).abs() < 1e-6,
            "common {v} (want the union's 1500)"
        );
    }
    for (x, y) in [(pair, middle), (middle, pair)] {
        let v = b.common_volume(x, y).expect("common");
        assert!(
            (v - 500.0).abs() < 1e-6,
            "common {v} (want the overlap's 500)"
        );
    }

    // Both operands self-overlapping compounds: the right one is the same pair moved by
    // 2.5 mm in x, so the unions [0,15] and [2.5,17.5] share 12.5 x 10 x 10.
    let left2 = block(&mut b, [2.5, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let right2 = block(&mut b, [7.5, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let pair2 = b.compound(&[left2, right2]).expect("compound");
    let v = b.common_volume(pair, pair2).expect("common");
    assert!((v - 1250.0).abs() < 1e-6, "common {v} (want 1250)");
}

// Value: protects=disjoint solids of a compound still sum solid by solid; fails_when=the overlap grouping fuses or drops solids that only touch, or changes the per-pair sum; why_new=the overlap case above always fuses; seam=none; no_claim=performance of the grouping on large compounds.
#[test]
fn touching_solids_still_sum_pair_by_pair() {
    let mut b = OcctBackend::new();
    // Two cubes sharing a face (no shared volume) inside one slab.
    let left = block(&mut b, [0.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let right = block(&mut b, [10.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let pair = b.compound(&[left, right]).expect("compound");
    let slab = block(&mut b, [5.0, 0.0, 0.0], [10.0, 10.0, 10.0]);
    let v = b.common_volume(pair, slab).expect("common");
    assert!((v - 1000.0).abs() < 1e-6, "common {v}");
}
