// Written for datum, not from Open CASCADE Technology: see NOTICE.
//! The maps of shapes: which number a key has after others were taken out.

use occt_gp::Pnt;
use occt_topo::topods::{Builder, Shape};
use occt_topo::{IndexedDataMapOfShape, IndexedMapOfShape};

/// Keys that come and go in no order: the maps hold the same as plain lists do. (The last key takes the place of the
/// one that goes.)
#[test]
fn maps_after_many_removals_are_as_lists() {
    let b = Builder;
    let all: Vec<Shape> = (0..400).map(|i| b.make_vertex(&Pnt::new(f64::from(i), 0.0, 0.0), 1e-7).into_shape()).collect();
    let (mut keys, mut data) = (IndexedMapOfShape::new(), IndexedDataMapOfShape::new());
    let mut list: Vec<usize> = Vec::new();
    let mut state = 7u64;
    for step in 0..20_000usize {
        state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        // (Now few, now many of them are in.)
        let k = (state >> 33) as usize % (100 * (step / 5000 + 1));
        match list.iter().position(|x| *x == k) {
            Some(at) => {
                assert_eq!(keys.find_index(&all[k]), at + 1);
                assert!(keys.remove_key(&all[k]));
                data.remove_from_index(at + 1);
                list.swap_remove(at);
            }
            None => {
                assert_eq!(data.find_index(&all[k]), 0);
                keys.add(&all[k]);
                data.add(&all[k], k);
                list.push(k);
            }
        }
        if step % 97 == 0 {
            for (k, shape) in all.iter().enumerate() {
                let at = list.iter().position(|x| *x == k).map_or(0, |at| at + 1);
                assert_eq!((keys.find_index(shape), data.find_index(shape)), (at, at), "step {step}, key {k}");
            }
            assert_eq!(data.values(), list);
        }
    }
}
