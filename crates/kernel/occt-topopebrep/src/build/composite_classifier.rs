// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_CompositeClassifier.{hxx,cxx}`.

use occt_topo::{Shape, State};

use super::{BlockBuilder, HLoop, LoopClassifier};
use crate::error::Result;

/// Compares loops that are shapes or blocks of elements. An implementation writes the comparison of shapes and
/// elements, and calls [`composite_compare`] in its [`LoopClassifier::compare`].
pub trait CompositeClassifier: LoopClassifier {
    /// `myBlockBuilder`.
    fn block_builder(&self) -> &BlockBuilder;

    /// `CompareShapes(B1, B2)`: the state of the shape `B1` in `B2`.
    fn compare_shapes(&mut self, b1: &Shape, b2: &Shape) -> Result<State>;

    /// `CompareElementToShape(E, B)`: the state of the element `E` in the shape `B`.
    fn compare_element_to_shape(&mut self, e: &Shape, b: &Shape) -> Result<State>;

    /// `ResetShape(B)`: gets ready to compare elements with the shape `B`.
    fn reset_shape(&mut self, b: &Shape) -> Result<()>;

    /// `ResetElement(E)`: gets ready to compare elements with the element `E`.
    fn reset_element(&mut self, e: &Shape) -> Result<()>;

    /// `CompareElement(E)`: adds the element `E` to the comparison. `false`: no more are needed.
    fn compare_element(&mut self, e: &Shape) -> Result<bool>;

    /// `State()`: the result of the comparison.
    fn state(&mut self) -> Result<State>;
}

/// `TopOpeBRepBuild_CompositeClassifier::Compare(L1, L2)`.
pub fn composite_compare<C: CompositeClassifier + ?Sized>(c: &mut C, l1: &HLoop, l2: &HLoop) -> Result<State> {
    let (l1, l2) = (l1.get(), l2.get());
    let mut state = State::Unknown;
    match (l1.is_shape(), l2.is_shape()) {
        (true, true) => state = c.compare_shapes(l1.shape(), l2.shape())?,
        (false, true) => {
            let mut bit1 = *l1.block_iterator();
            bit1.initialize();
            while state == State::Unknown && bit1.more() {
                occt_parallel::tick();
                let s1 = c.block_builder().element_at(&bit1)?.clone();
                state = c.compare_element_to_shape(&s1, l2.shape())?;
                bit1.next();
            }
        }
        (true, false) => {
            c.reset_shape(l1.shape())?;
            let mut bit2 = *l2.block_iterator();
            bit2.initialize();
            while bit2.more() {
                occt_parallel::tick();
                let s2 = c.block_builder().element_at(&bit2)?.clone();
                if !c.compare_element(&s2)? {
                    break;
                }
                bit2.next();
            }
            state = c.state()?;
        }
        (false, false) => {
            let mut bit1 = *l1.block_iterator();
            bit1.initialize();
            while state == State::Unknown && bit1.more() {
                occt_parallel::tick();
                let s1 = c.block_builder().element_at(&bit1)?.clone();
                c.reset_element(&s1)?;
                let mut bit2 = *l2.block_iterator();
                bit2.initialize();
                while bit2.more() {
                    occt_parallel::tick();
                    let s2 = c.block_builder().element_at(&bit2)?.clone();
                    c.compare_element(&s2)?;
                    bit2.next();
                }
                state = c.state()?;
                bit1.next();
            }
        }
    }
    Ok(state)
}
