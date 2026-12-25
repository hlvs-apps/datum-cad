// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `STEPCAFControl`: files with names, colours, layers and assemblies.
//!
//! In place of an XCAF document there is a small tree of products, [`Document`]. Left out, because nothing here has a place
//! for them: dimensions and tolerances (`ReadGDTs`, `writeDGTs`, `STEPCAFControl_GDTProperty`), materials, views, validation
//! properties, metadata and `STEPCAFControl_Controller`.

mod color;
mod document;
mod extern_file;
mod reader;
mod writer;

pub use color::Color;
pub use document::{
    ColorRgba, ColorType, Component, Document, InstanceStyle, Label, Layer, Product, Style, Styled, SubShape,
};
pub use extern_file::{path_beside, ExternFile, Files};
pub use reader::Reader;
pub use writer::Writer;
