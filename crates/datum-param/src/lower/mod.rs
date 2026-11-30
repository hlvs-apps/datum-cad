//! The IR → [`crate::model::ParamModel`] LOWERING: a parametric compile of a datum design
//! (`datum_core::param::compile_parametric` + `check_bindings`) as a neutral parametric
//! model.
//!
//! - [`cx`]: the lowering state ([`cx::LowerCx`]) — parameters, guards, every IR number's
//!   model expression, frozen bodies.
//! - [`part`]: one part's shape tree as a component's bodies and features
//!   ([`part::lower_part`]), in the part's own modeling frame.

pub mod cx;
pub mod part;

#[cfg(test)]
mod tests;
