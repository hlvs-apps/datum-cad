//! Files, read.

// Gone with the last function that is only declared.
#![allow(unused_variables, clippy::ptr_arg)]

use std::pin::Pin;

use crate::context::OcctCtx;
use crate::error::{not_yet, Result};
use crate::types::ImportResult;

/// How many documents are open in the STEP reader and writer. Here a document is a value that ends with the
/// call it was made for, so there is none.
pub fn xcaf_open_documents() -> usize {
    0
}

impl OcctCtx {
    /// Every shape of a STEP file, as one. (`path` is only its name.)
    pub fn import_step(&mut self, path: &str, bytes: &[u8]) -> Result<usize> {
        not_yet("import_step")
    }

    /// The solids of a STEP file, in the order of their centres (z, y, x). `E0448` when there is
    /// none, `E0466` when two cannot be told apart. `left_out`: the products with a surface beside
    /// the solids.
    pub fn import_assembly(
        &mut self,
        path: &str,
        bytes: &[u8],
        left_out: &mut Vec<String>,
    ) -> Result<Vec<usize>> {
        not_yet("import_assembly")
    }

    /// Every solid of a STEP file where it stands, in the order of the file: their handles, and the
    /// names on the way to each.
    pub fn inspect_step(
        &mut self,
        path: &str,
        out_handles: &mut Vec<usize>,
    ) -> Result<Vec<String>> {
        not_yet("inspect_step")
    }
}

/// One product of a STEP file by its name. `reusable`: whether its bytes tell all of it, so that it
/// may be cached.
pub fn import_step_product(
    ctx: Pin<&mut OcctCtx>,
    path: &str,
    product: &str,
    snapshot: &[u8],
    reusable: &mut bool,
) -> Result<ImportResult> {
    not_yet("import_step_product")
}

/// The same, and the bytes of the products `others` out of the same reading: how many each has,
/// `u64::MAX` for one that is not there or does not read back exactly.
pub fn import_step_product_with(
    ctx: Pin<&mut OcctCtx>,
    path: &str,
    product: &str,
    snapshot: &[u8],
    others: &[String],
    reusable: &mut bool,
    other_bytes: &mut Vec<u8>,
    other_lens: &mut Vec<u64>,
) -> Result<ImportResult> {
    not_yet("import_step_product_with")
}

/// The mesh of an STL file.
pub fn import_stl(ctx: Pin<&mut OcctCtx>, path: &str) -> Result<ImportResult> {
    not_yet("import_stl")
}
