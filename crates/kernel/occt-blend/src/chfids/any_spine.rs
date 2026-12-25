// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `occ::handle<ChFiDS_Spine>` to an object of any of its three classes, with the virtual functions.

use std::ops::{Deref, DerefMut};

use super::{ChFiDSChamfSpine, ChFiDSFilSpine, ChFiDSSpine, HElSpine};
use crate::error::Result;

/// A `ChFiDS_Spine`, `ChFiDS_FilSpine` or `ChFiDS_ChamfSpine`.
#[derive(Clone)]
pub enum AnySpine {
    Spine(ChFiDSSpine),
    Fil(ChFiDSFilSpine),
    Chamf(ChFiDSChamfSpine),
}

impl Deref for AnySpine {
    type Target = ChFiDSSpine;
    fn deref(&self) -> &ChFiDSSpine {
        match self {
            AnySpine::Spine(s) => s,
            AnySpine::Fil(s) => s,
            AnySpine::Chamf(s) => s,
        }
    }
}

impl DerefMut for AnySpine {
    fn deref_mut(&mut self) -> &mut ChFiDSSpine {
        match self {
            AnySpine::Spine(s) => s,
            AnySpine::Fil(s) => s,
            AnySpine::Chamf(s) => s,
        }
    }
}

impl AnySpine {
    /// `occ::down_cast<ChFiDS_FilSpine>`.
    pub fn as_fil(&self) -> Option<&ChFiDSFilSpine> {
        match self {
            AnySpine::Fil(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_fil_mut(&mut self) -> Option<&mut ChFiDSFilSpine> {
        match self {
            AnySpine::Fil(s) => Some(s),
            _ => None,
        }
    }

    /// `occ::down_cast<ChFiDS_ChamfSpine>`.
    pub fn as_chamf(&self) -> Option<&ChFiDSChamfSpine> {
        match self {
            AnySpine::Chamf(s) => Some(s),
            _ => None,
        }
    }

    pub fn as_chamf_mut(&mut self) -> Option<&mut ChFiDSChamfSpine> {
        match self {
            AnySpine::Chamf(s) => Some(s),
            _ => None,
        }
    }

    /// `Reset(AllData = false)`, virtual.
    pub fn reset(&mut self, all_data: bool) -> Result<()> {
        match self {
            AnySpine::Fil(s) => s.reset(all_data),
            _ => (**self).reset(all_data),
        }
    }

    /// `AppendElSpine(Els)`, virtual.
    pub fn append_el_spine(&mut self, els: &HElSpine) -> Result<()> {
        match self {
            AnySpine::Fil(s) => s.append_el_spine(els),
            _ => {
                (**self).append_el_spine(els);
                Ok(())
            }
        }
    }
}
