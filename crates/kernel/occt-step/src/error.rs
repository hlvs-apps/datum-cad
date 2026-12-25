// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What stands for the exceptions of the C++.

use std::fmt;

pub type Result<T> = std::result::Result<T, StepError>;

#[derive(Clone, Debug, PartialEq)]
pub enum StepError {
    /// The C++ function of this name is not ported.
    NotImplemented(&'static str),
    /// A handle is null where the C++ follows it: there the program crashes or `Standard_NullObject` is thrown.
    Null(&'static str),
    /// `Interface_InterfaceMismatch`, `Interface_InterfaceError`, `Standard_TypeMismatch`, `Standard_OutOfRange` and
    /// the like, with the text of the exception.
    Raised(String),
    /// The file cannot be opened, read or written.
    File(String),
    /// The text is no STEP file, or the parser found no way to go on.
    Syntax(String),
    /// The file is larger or deeper than this reader takes on.
    Limit(String),
    /// An error of another crate of the kernel: the name of the crate and what it says.
    Kernel(&'static str, String),
}

impl StepError {
    pub fn raised(text: impl Into<String>) -> Self {
        Self::Raised(text.into())
    }

    /// Whether it says that something is not ported. Where the C++ catches exceptions, this one goes on.
    pub fn is_unported(&self) -> bool {
        match self {
            Self::NotImplemented(_) => true,
            // `Standard_NotImplemented` of the geometry is an exception of OCCT.
            Self::Kernel(name, text) => !matches!(*name, "occt_gp" | "occt_geom") && text.contains("NotImplemented"),
            _ => false,
        }
    }
}

impl fmt::Display for StepError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotImplemented(name) => write!(f, "{name} is not implemented"),
            Self::Null(what) => write!(f, "{what} is missing"),
            Self::Raised(text) | Self::File(text) | Self::Limit(text) => f.write_str(text),
            Self::Syntax(text) => write!(f, "not a STEP file: {text}"),
            Self::Kernel(name, text) => write!(f, "{name}: {text}"),
        }
    }
}

impl std::error::Error for StepError {}

macro_rules! from_kernel {
    ($($krate:ident)*) => { $(
        impl From<$krate::Error> for StepError {
            fn from(e: $krate::Error) -> Self {
                Self::Kernel(stringify!($krate), format!("{e:?}"))
            }
        }
    )* };
}
from_kernel!(
    occt_gp occt_geom occt_topo occt_approx2 occt_bnd occt_brepadaptor occt_brepbuilder occt_brepbuilder2 occt_check
    occt_classify occt_geomfill occt_gprop occt_projapprox occt_shapeanalysis occt_shapefix occt_shapeprocess occt_shapeupgrade
);

/// Follows a handle, or says what is missing.
pub trait OrNull<T> {
    fn or_null(self, what: &'static str) -> Result<T>;
}

impl<T> OrNull<T> for Option<T> {
    fn or_null(self, what: &'static str) -> Result<T> {
        self.ok_or(StepError::Null(what))
    }
}
