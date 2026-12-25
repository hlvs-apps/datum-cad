// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeUpgrade_Tool: what all tools of ShapeUpgrade have in common.

use occt_shapeanalysis::prelude::*;

#[derive(Clone)]
pub struct ShapeUpgradeTool {
    context: Option<HReShape>,
    precision: f64,
    min_tol: f64,
    max_tol: f64,
}

impl Default for ShapeUpgradeTool {
    fn default() -> Self {
        ShapeUpgradeTool { context: None, precision: CONFUSION, min_tol: CONFUSION, max_tol: 1. }
    }
}

impl ShapeUpgradeTool {
    pub fn set_context(&mut self, context: HReShape) {
        self.context = Some(context);
    }

    pub fn has_context(&self) -> bool {
        self.context.is_some()
    }

    /// The context; a new one when none was set.
    pub fn context(&mut self) -> HReShape {
        self.context.get_or_insert_with(HReShape::new).clone()
    }

    pub fn set_precision(&mut self, preci: f64) {
        self.precision = preci;
        if self.max_tol < preci {
            self.max_tol = preci;
        }
        if self.min_tol > preci {
            self.min_tol = preci;
        }
    }

    pub fn precision(&self) -> f64 {
        self.precision
    }

    pub fn set_min_tolerance(&mut self, tol: f64) {
        self.min_tol = tol;
    }

    pub fn min_tolerance(&self) -> f64 {
        self.min_tol
    }

    pub fn set_max_tolerance(&mut self, tol: f64) {
        self.max_tol = tol;
    }

    pub fn max_tolerance(&self) -> f64 {
        self.max_tol
    }

    /// LimitTolerance: no more than the largest tolerance.
    pub fn limit_tolerance(&self, tol: f64) -> f64 {
        if tol < self.max_tol {
            tol
        } else {
            self.max_tol
        }
    }
}
