//! The parameters of the exported function in a parametric run: which are free, and which follow
//! others by their default formula.

use super::{EvalOut, Evaluator};
use crate::param::{ExprId, ParamKind, Sym};
use crate::span::Span;
use crate::units::Quantity;

impl Evaluator<'_> {
    /// Bind the free parameter `name` to `q`: its own `Param` leaf.
    pub(super) fn free_param(
        &mut self,
        name: &str,
        q: Quantity,
        span: Span,
    ) -> EvalOut<(Sym<ExprId>, ParamKind)> {
        let (nodes, guards) = self
            .param
            .as_ref()
            .map_or((0, 0), |st| (st.nodes(), st.guard_count()));
        let leaf = self
            .param
            .as_mut()
            .map_or(Sym::Const, |st| st.leaf(name, q));
        self.charge_param(nodes, guards, span)?;
        self.entry_bound.insert(name.to_string(), q);
        let kind = match leaf {
            Sym::Tracked(leaf) => ParamKind::Free { leaf },
            other => ParamKind::Derived { expr: other },
        };
        Ok((leaf, kind))
    }

    /// Bind the parameter `name` to the value `q` of its default, tracked as `sym`. A default that
    /// reads no parameter is a constant however it is written (`five() + 2mm`, the width of a fixed
    /// text), so the parameter is free: else the numbers made from it would be constants. A `hidden`
    /// one is no parameter of the export.
    pub(super) fn default_param(
        &mut self,
        name: &str,
        q: Quantity,
        sym: Sym<ExprId>,
        hidden: bool,
        span: Span,
    ) -> EvalOut<(Sym<ExprId>, ParamKind)> {
        if !hidden && self.param.is_some() && sym == Sym::Const {
            return self.free_param(name, q, span);
        }
        Ok((sym, ParamKind::Derived { expr: sym }))
    }
}
