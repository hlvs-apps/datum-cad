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
//!
//! The evaluator enters a step before it runs the body of a call or of a loop pass and leaves
//! it afterwards; [`Design::add_shape`] notes the steps running at that moment. An argument
//! is built by the caller, so its shapes do not carry the call it is passed to; a parameter's
//! default is built because of the call, so its shapes do.

use std::collections::BTreeMap;
use std::sync::Arc;

use crate::ir::{Design, ShapeId};
use crate::span::Span;
use crate::units::{Dimension, Quantity};

/// One step of a build chain.
#[derive(Clone, Debug, PartialEq)]
pub enum BuildStep {
    /// A call of a user function; `function` is spelled as at the call (`lib::head` for
    /// another module's) and `span` is the call expression.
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
    pub fn build_chain(&self, shape: ShapeId) -> Vec<BuildStep> {
        self.build_chains
            .of_shape
            .get(shape.0)
            .map(Chain::steps)
            .unwrap_or_default()
    }

    /// Whether [`Design::build_chain`] is the same for `a` and `b`, without writing either
    /// out: shapes of one pass share their chain, and a chain can have many thousand steps.
    pub fn same_build_chain(&self, a: ShapeId, b: ShapeId) -> bool {
        let none = Chain::default();
        let chain = |s: ShapeId| self.build_chains.of_shape.get(s.0).unwrap_or(&none);
        chain(a).same_steps(chain(b))
    }
}

/// The steps running at one moment, innermost first. Every shape built in the same pass
/// shares its nodes, and the passes of one loop share everything outside the loop.
#[derive(Clone, Default)]
pub(crate) struct Chain(Option<Arc<Node>>);

struct Node {
    step: Step,
    /// How many steps the chain has up to here.
    length: usize,
    outer: Chain,
}

/// A [`BuildStep`] as the evaluator notes it. The value is kept as a number: most passes
/// are never asked about, and writing every one out made an empty counted loop several times
/// slower.
#[derive(PartialEq)]
pub(crate) enum Step {
    Call {
        function: String,
        span: Span,
    },
    Loop {
        var: String,
        pass: u64,
        value: Option<Quantity>,
        span: Span,
    },
}

impl Step {
    fn spelled(&self) -> BuildStep {
        match self {
            Step::Call { function, span } => BuildStep::Call {
                function: function.clone(),
                span: *span,
            },
            Step::Loop {
                var,
                pass,
                value,
                span,
            } => BuildStep::Loop {
                var: var.clone(),
                pass: *pass,
                value: value.as_ref().map(value_text),
                span: *span,
            },
        }
    }
}

impl Chain {
    /// This chain with `step` running inside it.
    pub(crate) fn with(&self, step: Step) -> Chain {
        Chain(Some(Arc::new(Node {
            step,
            length: self.0.as_ref().map_or(0, |n| n.length) + 1,
            outer: self.clone(),
        })))
    }

    /// Ends where the two meet in a shared node, which for equal ones is nearly always the
    /// first.
    fn same_steps(&self, other: &Chain) -> bool {
        let (mut a, mut b) = (self, other);
        loop {
            let (x, y) = match (&a.0, &b.0) {
                (None, None) => return true,
                (Some(x), Some(y)) => (x, y),
                _ => return false,
            };
            if Arc::ptr_eq(x, y) {
                return true;
            }
            if x.length != y.length || x.step != y.step {
                return false;
            }
            (a, b) = (&x.outer, &y.outer);
        }
    }

    fn steps(&self) -> Vec<BuildStep> {
        let mut out = Vec::new();
        let mut at = self;
        while let Some(node) = &at.0 {
            out.push(node.step.spelled());
            at = &node.outer;
        }
        out.reverse();
        out
    }
}

/// By hand because the derived drop recurses once per step, and nested loops in a recursive
/// function make a chain far longer than the stack allows.
impl Drop for Chain {
    fn drop(&mut self) {
        let mut next = self.0.take();
        while let Some(mut node) = next.and_then(Arc::into_inner) {
            next = node.outer.0.take();
        }
    }
}

/// The chain of every shape of a design, kept beside [`Design::shapes`] and not in
/// [`crate::ir::Shape`], whose printed form the IR snapshots freeze.
#[derive(Clone, Default)]
pub(crate) struct BuildChains {
    /// By `ShapeId.0`. A shape past the end has no chain.
    of_shape: Vec<Chain>,
    /// The steps running now; empty outside evaluation, so a shape added later has none.
    running: Chain,
}

impl BuildChains {
    /// Notes the running steps for the shape about to get `id`. Filling up to `id` first
    /// keeps the table aligned when a shape was pushed or removed without it.
    pub(crate) fn record(&mut self, id: ShapeId) {
        self.of_shape.resize(id.0, Chain::default());
        self.of_shape.push(self.running.clone());
    }

    /// The steps running now.
    pub(crate) fn running(&self) -> &Chain {
        &self.running
    }

    /// Makes `chain` the running one and returns the one it replaces, which the caller MUST
    /// put back on every path out, an abort included.
    #[must_use = "the replaced chain must be put back"]
    pub(crate) fn run_in(&mut self, chain: Chain) -> Chain {
        std::mem::replace(&mut self.running, chain)
    }

    pub(crate) fn put_back(&mut self, outer: Chain) {
        self.running = outer;
    }
}

/// Two evaluations of one source share no nodes, so each shape's chain would be walked to its
/// end: 7 s for 60 000 shapes below 12 000 steps. A walk therefore stops at a pair of nodes
/// an earlier one passed; had anything outside that pair differed, the comparison would be
/// over. `running` is where the evaluator stands and no part of the design.
impl PartialEq for BuildChains {
    fn eq(&self, other: &BuildChains) -> bool {
        let mut passed: BTreeMap<*const Node, *const Node> = BTreeMap::new();
        let mut same = |a: &Chain, b: &Chain| {
            let (mut a, mut b) = (a, b);
            loop {
                let (x, y) = match (&a.0, &b.0) {
                    (None, None) => return true,
                    (Some(x), Some(y)) => (x, y),
                    _ => return false,
                };
                let at = (Arc::as_ptr(x), Arc::as_ptr(y));
                if at.0 == at.1 || passed.insert(at.0, at.1) == Some(at.1) {
                    return true;
                }
                if x.step != y.step {
                    return false;
                }
                (a, b) = (&x.outer, &y.outer);
            }
        };
        self.of_shape.len() == other.of_shape.len()
            && self
                .of_shape
                .iter()
                .zip(&other.of_shape)
                .all(|(a, b)| same(a, b))
    }
}

/// A loop variable's value as source text. Rounded to 12 digits: an angle is held
/// in radians, so the `30deg` of the source would read `29.999999999999996deg`.
fn value_text(q: &Quantity) -> String {
    let round = |v: f64| format!("{v:.11e}").parse().unwrap_or(v);
    match q.dim {
        Dimension::Angle => format!("{}deg", crate::ir::trim_float(round(q.value.to_degrees()))),
        dim => crate::ir::format_quantity(&Quantity::new(round(q.value), dim)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pass(n: u64) -> Step {
        Step::Loop {
            var: String::new(),
            pass: n,
            value: None,
            span: Span::new(0, 0),
        }
    }

    /// `shapes` shapes, each in its own pass below the same 200 000 steps: far more than one
    /// stack frame per step allows, and hopeless to walk again for every shape.
    fn table(outermost: u64, shapes: usize) -> BuildChains {
        let deep = [outermost]
            .into_iter()
            .chain(0..200_000)
            .fold(Chain::default(), |c, n| c.with(pass(n)));
        let mut t = BuildChains::default();
        for i in 0..shapes {
            let outer = t.run_in(deep.with(pass(i as u64)));
            t.record(ShapeId(i));
            t.put_back(outer);
        }
        t
    }

    // value: protects=a deeply nested source can neither overflow the stack nor stall when
    // its design is compared or dropped; fails_when=drop recurses, or a comparison walks the
    // shared steps once per shape
    #[test]
    fn deep_chains_are_compared_and_dropped_without_recursion_or_rewalking() {
        let a = table(7, 20_000);
        assert!(a == table(7, 20_000));
        assert!(a != table(8, 20_000));
        assert!(a != table(7, 19_999));
        let kept = a.of_shape[3].clone();
        drop(a);
        assert_eq!(kept.steps().len(), 200_002);
    }
}
