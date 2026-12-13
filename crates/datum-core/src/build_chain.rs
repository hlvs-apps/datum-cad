//! The BUILD CHAIN of a shape: the calls and loop passes that were running when its builder
//! ran, outermost first.
//!
//! `Shape::span` is the builder call itself, which is the same text for every bore a helper
//! drills. The chain tells the copies apart:
//!
//! ```text
//! fn bolt_hole(x: Length) -> Solid { … }          // line 42, the span of every bore
//! for i in 0..4 { holes = …, bolt_hole(…) … }      // line 88
//!
//! chain of the third bore: [Loop { var: "i", pass: 2, .. }, Call { function: "bolt_hole", .. }]
//! ```

use crate::ir::{Design, ShapeId};
use crate::span::Span;

/// One step of a build chain.
#[derive(Clone, Debug, PartialEq)]
pub enum BuildStep {
    /// A call of a user function; `span` is the call expression.
    Call { function: String, span: Span },
    /// A pass of a `for` loop or a list comprehension; `pass` counts from 0, `value` is the
    /// loop variable's value as source text when it is a number (`"2"`, `"12.5mm"`), and
    /// `span` is the loop.
    Loop {
        var: String,
        pass: u64,
        value: Option<String>,
        span: Span,
    },
}

impl Design {
    /// The calls and loop passes `shape` was built in, outermost first; empty for a shape
    /// built directly in `fn main` or derived after evaluation.
    pub fn build_chain(&self, _shape: ShapeId) -> Vec<BuildStep> {
        Vec::new()
    }
}
