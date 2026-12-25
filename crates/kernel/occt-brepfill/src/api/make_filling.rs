// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepOffsetAPI_MakeFilling (TKOffset/BRepOffsetAPI).
//!
//! SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

use std::ops::{Deref, DerefMut};

use occt_topo::Face;

use crate::filling::{Filling, FillingSettings};
use crate::Result;

/// BRepOffsetAPI_MakeFilling: a [`Filling`], whose methods it passes on. OCCT's `Shape()` throws when `Build()` has not
/// been called; here [`Filling::face`] is null then.
#[derive(Clone, Default)]
pub struct MakeFilling {
    filling: Filling,
}

impl MakeFilling {
    pub fn new(settings: FillingSettings) -> Self {
        MakeFilling { filling: Filling::new(settings) }
    }
    /// Shape() after Build().
    pub fn shape(&self) -> Result<&Face> {
        if !self.filling.is_done() {
            return Err(crate::Error::NotDone("BRep_API: command not done"));
        }
        Ok(self.filling.face())
    }
}

impl Deref for MakeFilling {
    type Target = Filling;
    fn deref(&self) -> &Filling {
        &self.filling
    }
}
impl DerefMut for MakeFilling {
    fn deref_mut(&mut self) -> &mut Filling {
        &mut self.filling
    }
}
