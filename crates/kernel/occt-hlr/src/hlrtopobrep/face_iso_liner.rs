// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRTopoBRep_FaceIsoLiner`: the iso lines of a face as edges.

use super::Data;
use crate::{Error, Result};
use occt_topo::Face;

/// Perform(FI, F, DS, nbIsos)
pub fn perform(_f: &Face, _ds: &mut Data, _nb_isos: i32) -> Result<()> {
    Err(Error::NotImplemented("HLRTopoBRep_FaceIsoLiner::Perform"))
}
