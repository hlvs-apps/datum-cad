//! The IR → [`crate::model::ParamModel`] LOWERING: a parametric compile of a datum design
//! (`datum_core::param::compile_parametric` + `check_bindings`) as a neutral parametric
//! model.
//!
//! - [`cx`]: the lowering state ([`cx::LowerCx`]) — parameters, guards, every IR number's
//!   model expression, frozen bodies.
//! - [`assembly`]: a deliverable as the component tree — distinct parts, occurrences at the
//!   solved poses, sub-assemblies, purchased / reference parts, connectors as data
//!   ([`assembly::lower_deliverable`]).
//! - [`joints`]: the joints that place the occurrences, their frames as expressions, and the
//!   check that every pose follows the parameters like datum's solve (`W0920` where not).
//! - [`part`]: one part's shape tree as a component's bodies and features
//!   ([`part::lower_part`]), in the part's own modeling frame.

pub mod anchor;
pub mod assembly;
pub mod cx;
pub mod joints;
pub mod part;
pub mod threads;

#[cfg(test)]
mod tests;
#[cfg(test)]
mod text_tests;
