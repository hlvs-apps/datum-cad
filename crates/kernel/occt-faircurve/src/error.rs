// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1996-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! The exceptions of FairCurve, and the errors of the crates below.

#[derive(Clone, Debug)]
pub enum Error {
    /// Standard_NullValue
    NullValue(&'static str),
    /// Standard_NegativeValue
    NegativeValue(&'static str),
    Gp(occt_gp::Error),
    Math(occt_math::Error),
    Geom(occt_geom::Error),
    Approx2(occt_approx2::Error),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{self:?}")
    }
}

impl std::error::Error for Error {}

macro_rules! from_err {
    ($($t:ty => $v:ident),* $(,)?) => {
        $(impl From<$t> for Error {
            fn from(e: $t) -> Self {
                Error::$v(e)
            }
        })*
    };
}
from_err!(
    occt_gp::Error => Gp,
    occt_math::Error => Math,
    occt_geom::Error => Geom,
    occt_approx2::Error => Approx2,
);

pub type Result<T> = std::result::Result<T, Error>;
