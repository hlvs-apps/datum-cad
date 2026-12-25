// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `BOPTools_BoxTree.hxx`, `BOPTools_BoxSelector.hxx`, and `BOPTools_PairSelector.hxx` (OCCT 8.0.2).
//! A two-dimensional tree is one whose boxes have no height.
//!
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0, following OCCT 8.0.2.

pub use occt_bnd::bvh::BvhBox3;
use occt_bnd::bvh::{BoxSet, PairTraverse, Traverse};
use occt_bnd::{BndBox, BndBox2d};

use crate::error::{Error, Result};

/// The numbers of boxes, to be found by what they meet (`BOPTools_BoxTree`).
#[derive(Debug, Clone, Default)]
pub struct BoxTree(BoxSet<i32>);

/// `BOPTools_BoxSelector`.
struct Selector<'a> {
    set: &'a BoxSet<i32>,
    query: &'a BvhBox3,
    out: &'a mut Vec<i32>,
}

impl Traverse for Selector<'_> {
    /// Whether the node lies inside the box that is asked for.
    type Metric = bool;
    fn look(&mut self, cmin: &[f64; 3], cmax: &[f64; 3]) -> Option<bool> {
        let (inside, overlap) = self.query.contains_minmax(*cmin, *cmax);
        overlap.then_some(inside)
    }
    fn accept_metric(&self, inside: &bool) -> bool {
        *inside
    }
    fn accept(&mut self, i: usize, inside: &bool) -> bool {
        let meets = *inside || !self.query.is_out(self.set.bvh_box(i));
        if meets {
            self.out.push(*self.set.element(i));
        }
        meets
    }
}

/// `BOPTools_PairSelector`.
struct PairSelector<'a> {
    sets: [&'a BoxSet<i32>; 2],
    same: bool,
    out: &'a mut Vec<(i32, i32)>,
}

impl PairTraverse for PairSelector<'_> {
    type Metric = ();
    fn look(&mut self, amin: &[f64; 3], amax: &[f64; 3], bmin: &[f64; 3], bmax: &[f64; 3]) -> Option<()> {
        (!BvhBox3::from_minmax(*amin, *amax).is_out_minmax(*bmin, *bmax)).then_some(())
    }
    fn accept(&mut self, i: usize, j: usize) -> bool {
        if self.same && i >= j || self.sets[0].bvh_box(i).is_out(self.sets[1].bvh_box(j)) {
            return false;
        }
        self.out.push((*self.sets[0].element(i), *self.sets[1].element(j)));
        true
    }
}

impl BoxTree {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_capacity(n: usize) -> Self {
        Self(BoxSet::with_capacity(n))
    }

    pub fn clear(&mut self) {
        self.0.clear();
    }

    pub fn add(&mut self, element: i32, bvh: BvhBox3) {
        self.0.add(element, bvh);
    }

    /// Adds a box. One that holds nothing is an error, as in OCCT.
    pub fn add_bnd(&mut self, element: i32, bx: &BndBox) -> Result<()> {
        self.add(element, solid(bx)?);
        Ok(())
    }

    /// Adds a box of the parameter plane.
    pub fn add_bnd_2d(&mut self, element: i32, bx: &BndBox2d) -> Result<()> {
        self.add(element, flat(bx)?);
        Ok(())
    }

    /// `select` for a tree of boxes of the parameter plane.
    pub fn select_2d(&self, query: &BndBox2d) -> Result<Vec<i32>> {
        let mut out = Vec::new();
        self.select_box(&flat(query)?, &mut out);
        Ok(out)
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }

    pub fn build(&mut self) {
        self.0.build();
    }

    /// Appends the numbers of all boxes that meet `query_box`, in OCCT's order.
    pub fn select_box(&self, query_box: &BvhBox3, out: &mut Vec<i32>) {
        self.0.select(&mut Selector { set: &self.0, query: query_box, out });
    }

    /// `select_box` for a `Bnd_Box`.
    pub fn select(&self, query: &BndBox) -> Result<Vec<i32>> {
        let mut out = Vec::new();
        self.select_box(&solid(query)?, &mut out);
        Ok(out)
    }

    /// Appends the pairs of boxes that meet, in OCCT's order. For a tree with itself (`same`) each pair comes once.
    pub fn select_pairs(tree1: &BoxTree, tree2: &BoxTree, same: bool, out: &mut Vec<(i32, i32)>) {
        tree1.0.select_pairs(&tree2.0, &mut PairSelector { sets: [&tree1.0, &tree2.0], same, out });
    }
}

const VOID: Error = Error::Construction("Bnd_Box is void");

/// `Bnd_Tools::Bnd2BVH(Bnd_Box)`.
fn solid(b: &BndBox) -> Result<BvhBox3> {
    BvhBox3::from_bnd(b).ok_or(VOID)
}

/// `Bnd_Tools::Bnd2BVH(Bnd_Box2d)`.
fn flat(b: &BndBox2d) -> Result<BvhBox3> {
    let (xmin, ymin, xmax, ymax) = b.get().map_err(|_| VOID)?;
    Ok(BvhBox3::from_minmax([xmin, ymin, 0.0], [xmax, ymax, 0.0]))
}
