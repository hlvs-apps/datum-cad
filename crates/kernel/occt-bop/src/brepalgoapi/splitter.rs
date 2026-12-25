// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepAlgoAPI_Splitter`: the pieces of the objects, cut by the tools.

use std::ops::{Deref, DerefMut};

use occt_bopds::PaveFiller;
use occt_topo::Shape;

use crate::bopalgo::Splitter;
use crate::brepalgoapi::builder_algo::BuilderAlgo;
use crate::error::BopAlertKind;

/// The options and the result are those of `BuilderAlgo`.
#[derive(Default)]
pub struct SplitterApi {
    base: BuilderAlgo,
    tools: Vec<Shape>,
}

impl Deref for SplitterApi {
    type Target = BuilderAlgo;
    fn deref(&self) -> &BuilderAlgo {
        &self.base
    }
}

impl DerefMut for SplitterApi {
    fn deref_mut(&mut self) -> &mut BuilderAlgo {
        &mut self.base
    }
}

impl SplitterApi {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_tools(&mut self, tools: Vec<Shape>) {
        self.tools = tools;
    }

    pub fn build(&mut self) {
        if self.start() {
            let args = self.arguments().iter().chain(&self.tools).cloned().collect();
            if let Some(pf) = self.base.intersect_shapes(args, None) {
                self.build_from(pf);
            }
        }
    }

    /// The pieces from intersections that were computed before.
    pub fn build_with_filler(&mut self, pf: PaveFiller) {
        if self.start() {
            self.build_from(pf);
        }
    }

    fn start(&mut self) -> bool {
        self.base.clear();
        if self.arguments().is_empty() || self.arguments().len() + self.tools.len() < 2 {
            self.report_mut().add_error(BopAlertKind::TooFewArguments);
        }
        !self.has_errors()
    }

    fn build_from(&mut self, pf: PaveFiller) {
        let mut b = Splitter::new();
        b.set_arguments(self.arguments().to_vec());
        b.set_tools(self.tools.clone());
        self.base.set_options_of(&mut b.tp.builder);
        b.perform_with_filler(pf);
        self.base.take_result(&mut b.tp.builder);
    }
}
