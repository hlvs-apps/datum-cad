// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_Root: what all tools of ShapeFix have in common.

use occt_gp::precision;
use occt_shapeanalysis::shape_build::HReShape;
use occt_shapeanalysis::shape_extend::HMessages;
use occt_topo::Shape;

#[derive(Clone)]
pub struct ShapeFixRoot {
    context: Option<HReShape>,
    precision: f64,
    min_tol: f64,
    max_tol: f64,
    /// Where the tool says what it did, when somebody wants to know.
    pub messages: Option<HMessages>,
}

impl Default for ShapeFixRoot {
    fn default() -> Self {
        let p = precision::confusion();
        ShapeFixRoot { context: None, precision: p, min_tol: p, max_tol: p, messages: None }
    }
}

impl ShapeFixRoot {
    pub fn new() -> Self {
        Self::default()
    }
    /// Set: takes over everything of another tool.
    pub fn set(&mut self, root: &ShapeFixRoot) {
        *self = root.clone();
    }
    pub fn set_context(&mut self, context: Option<HReShape>) {
        self.context = context;
    }
    pub fn context(&self) -> Option<&HReShape> {
        self.context.as_ref()
    }
    /// SendWarning, SendFail.
    pub fn warn(&self, s: &Shape, message: &'static str) {
        if let Some(m) = &self.messages {
            m.send(s, message);
        }
    }
    pub fn set_precision(&mut self, preci: f64) {
        self.precision = preci;
        if self.max_tol < self.precision {
            self.max_tol = self.precision;
        }
        if self.min_tol > self.precision {
            self.min_tol = self.precision;
        }
    }
    pub fn precision(&self) -> f64 {
        self.precision
    }
    pub fn set_min_tolerance(&mut self, mintol: f64) {
        self.min_tol = mintol;
    }
    pub fn min_tolerance(&self) -> f64 {
        self.min_tol
    }
    pub fn set_max_tolerance(&mut self, maxtol: f64) {
        self.max_tol = maxtol;
    }
    pub fn max_tolerance(&self) -> f64 {
        self.max_tol
    }
    /// LimitTolerance: no more than the largest tolerance.
    pub fn limit_tolerance(&self, toler: f64) -> f64 {
        if toler < self.max_tol {
            toler
        } else {
            self.max_tol
        }
    }
    /// NeedFix: a mode of -1 leaves it to `need`.
    pub fn need_fix(flag: i32, need: bool) -> bool {
        if flag < 0 {
            need
        } else {
            flag > 0
        }
    }
}
