// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What `BOPAlgo_CheckerSI` overrides and reaches in the pave filler it is derived from: `Init` with the pairs of
//! one argument with itself (`BOPDS_IteratorSI`), and the pairs, the data structure and the context afterwards.

use occt_inttools::Context;
use occt_topo::ShapeEnum;

use crate::bopalgo::alerts::AlertKind;
use crate::bopalgo::pave_filler::PaveFiller;
use crate::bopds::{IteratorSI, DS};
use crate::error::Result;

impl PaveFiller {
    /// Makes this the pave filler of `BOPAlgo_CheckerSI`: the sub-shapes of its one argument are intersected with
    /// each other, up to the kind of pair `level` (`BOPAlgo_CheckerSI::SetLevelOfCheck`).
    pub fn set_self_check(&mut self, level: i32) {
        self.self_check = Some(level);
        self.non_destructive = true;
        self.avoid_build_pcurve = true;
    }

    /// `BOPAlgo_CheckerSI::Init`.
    pub(crate) fn init_self_check(&mut self, level: i32) -> Result<()> {
        self.clear();
        let fuzz = self.options.fuzzy_value();
        let mut ds = DS::new();
        ds.set_arguments(self.arguments.clone());
        ds.init_with(fuzz, self.options.run_parallel())?;
        self.context = Context::new();
        let mut pairs = IteratorSI::new();
        pairs.prepare(&ds, Some(&mut self.context), self.options.use_obb(), fuzz)?;
        pairs.update_by_level_of_check(level);
        self.ds = Some(ds);
        self.iterator = Some(pairs.into_iterator());
        Ok(())
    }

    /// The pairs of sub-shapes of two kinds whose boxes meet, as `myIterator` gives them.
    pub fn pairs_of(&mut self, t1: ShapeEnum, t2: ShapeEnum) -> Vec<(i32, i32)> {
        match (&self.ds, &mut self.iterator) {
            (Some(ds), Some(it)) => it.collect_pairs(ds, t1, t2),
            _ => Vec::new(),
        }
    }

    /// `myDS` and `myContext`; none before `perform`.
    pub fn ds_and_context(&mut self) -> Option<(&mut DS, &mut Context)> {
        self.ds.as_mut().map(|ds| (ds, &mut self.context))
    }

    pub fn add_error(&mut self, kind: AlertKind) {
        self.options.add_error(kind);
    }

    pub fn errors(&self) -> Vec<AlertKind> {
        self.options.report().errors().iter().map(|a| a.kind).collect()
    }

    pub fn run_parallel(&self) -> bool {
        self.options.run_parallel()
    }
}
