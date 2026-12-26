// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `TopOpeBRepBuild_BlockBuilder.{hxx,cxx}`.

use std::collections::BTreeMap;

use occt_topo::Shape;

use super::{BlockIterator, ShapeSetClass};
use crate::error::{Error, Result};
use crate::maps::IndexedMapOfOrientedShape;

const OUT_OF_RANGE: Error = Error::Failure("OutOfRange");

/// The blocks of connected elements of a shape set. A block is a range of indices into the map of the elements.
#[derive(Clone, Debug, Default)]
pub struct BlockBuilder {
    oriented_shape_map_is_valid: BTreeMap<i32, bool>,
    oriented_shape_map: IndexedMapOfOrientedShape,
    /// The first index of each block, and behind them the index after the last block.
    blocks: Vec<i32>,
    /// From 1.
    block_index: usize,
    is_done: bool,
    blocks_is_regular: Vec<bool>,
}

impl BlockBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    /// `TopOpeBRepBuild_BlockBuilder(SS)`.
    pub fn from_shape_set(ss: &mut dyn ShapeSetClass) -> Result<Self> {
        let mut b = Self::new();
        b.make_block(ss)?;
        Ok(b)
    }

    /// `MakeBlock(SS)`: from each start element that is not in a block yet, takes its neighbours, their neighbours and
    /// so on. A block is regular when no more than two elements meet anywhere in it.
    pub fn make_block(&mut self, ss: &mut dyn ShapeSetClass) -> Result<()> {
        self.oriented_shape_map.clear();
        self.oriented_shape_map_is_valid.clear();
        self.blocks.clear();
        self.blocks_is_regular.clear();

        ss.base_mut().init_start_elements();
        while ss.base().more_start_elements() {
            occt_parallel::tick();
            let e = ss.base().start_element()?.clone();
            let extent = self.oriented_shape_map.extent();
            let mut eindex = self.add_element(&e);
            if eindex > extent {
                self.blocks.push(eindex);
                let mut is_regular = true;
                while eindex <= self.oriented_shape_map.extent() {
                    occt_parallel::tick();
                    let e1 = self.oriented_shape_map.find_key(eindex).ok_or(OUT_OF_RANGE)?.clone();
                    is_regular = is_regular && ss.base().max_number_sub_shape(&e1) <= 2;
                    ss.init_neighbours(&e1)?;
                    while ss.base().more_neighbours() {
                        occt_parallel::tick();
                        let n = ss.base().neighbour()?.clone();
                        self.add_element(&n);
                        ss.next_neighbour()?;
                    }
                    eindex += 1;
                }
                self.blocks_is_regular.push(is_regular);
            }
            ss.base_mut().next_start_element();
        }

        self.blocks.push(self.oriented_shape_map.extent() + 1);
        self.is_done = true;
        Ok(())
    }

    pub fn init_block(&mut self) {
        self.block_index = 1;
    }

    pub fn more_block(&self) -> bool {
        self.block_index < self.blocks.len()
    }

    pub fn next_block(&mut self) {
        self.block_index += 1;
    }

    pub fn block_iterator(&self) -> Result<BlockIterator> {
        let first = self.block_index.checked_sub(1).and_then(|i| self.blocks.get(i));
        match (first, self.blocks.get(self.block_index)) {
            (Some(&lower), Some(&next)) => Ok(BlockIterator::new(lower, next - 1)),
            _ => Err(OUT_OF_RANGE),
        }
    }

    /// `Element(BI)`.
    pub fn element_at(&self, bi: &BlockIterator) -> Result<&Shape> {
        if !bi.more() {
            return Err(OUT_OF_RANGE);
        }
        self.oriented_shape_map.find_key(bi.value()).ok_or(OUT_OF_RANGE)
    }

    /// `Element(I)`.
    pub fn element(&self, i: i32) -> Result<&Shape> {
        self.oriented_shape_map.find_key(i).ok_or(OUT_OF_RANGE)
    }

    /// `Element(S)`: the index of an element.
    pub fn element_index(&self, s: &Shape) -> Result<i32> {
        match self.oriented_shape_map.find_index(s) {
            0 => Err(OUT_OF_RANGE),
            i => Ok(i),
        }
    }

    /// `ElementIsValid(BI)`.
    pub fn element_at_is_valid(&self, bi: &BlockIterator) -> bool {
        bi.more() && self.element_is_valid(bi.value())
    }

    /// `ElementIsValid(I)`.
    pub fn element_is_valid(&self, i: i32) -> bool {
        self.oriented_shape_map_is_valid.get(&i).copied().unwrap_or(false)
    }

    pub fn add_element(&mut self, s: &Shape) -> i32 {
        let i = self.oriented_shape_map.add(s);
        self.oriented_shape_map_is_valid.insert(i, true);
        i
    }

    /// `SetValid(BI, isvalid)`.
    pub fn set_valid_at(&mut self, bi: &BlockIterator, is_valid: bool) {
        if bi.more() {
            self.oriented_shape_map_is_valid.insert(bi.value(), is_valid);
        }
    }

    /// `SetValid(I, isvalid)`.
    pub fn set_valid(&mut self, i: i32, is_valid: bool) {
        if let Some(v) = self.oriented_shape_map_is_valid.get_mut(&i) {
            *v = is_valid;
        }
    }

    pub fn current_block_is_regular(&self) -> Result<bool> {
        let i = self.block_index.checked_sub(1).ok_or(OUT_OF_RANGE)?;
        self.blocks_is_regular.get(i).copied().ok_or(OUT_OF_RANGE)
    }
}
