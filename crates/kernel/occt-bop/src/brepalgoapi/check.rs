// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKBO/BRepAlgoAPI/BRepAlgoAPI_Check.{hxx,cxx}`: whether one or two shapes
//! are fit for a boolean: their types, small edges, self-intersections and validity.
//! Licensed under LGPL-2.1-only WITH OCCT-exception-1.0.

use occt_check::Analyzer;
use occt_topo::Shape;

use crate::bopalgo::argument_analyzer::{ArgumentAnalyzer, CheckResult, CheckStatus};
use crate::bopalgo::operation::Operation;

/// `BRepAlgoAPI_Check`
#[derive(Clone, Debug)]
pub struct Check {
    shapes: [Shape; 2],
    test_small_edges: bool,
    test_self_inter: bool,
    operation: Operation,
    run_parallel: bool,
    fuzzy_value: f64,
    faulty: Vec<CheckResult>,
}

impl Check {
    /// `BRepAlgoAPI_Check(S, bTestSE, bTestSI)`: one shape, checked at once.
    pub fn one(s: Shape, test_small_edges: bool, test_self_inter: bool) -> Check {
        Self::two(s, Shape::default(), Operation::Unknown, test_small_edges, test_self_inter)
    }

    /// `BRepAlgoAPI_Check(S1, S2, Op, bTestSE, bTestSI)`: two shapes for an operation, checked at once.
    pub fn two(s1: Shape, s2: Shape, op: Operation, test_small_edges: bool, test_self_inter: bool) -> Check {
        let mut c = Check {
            shapes: [s1, s2],
            test_small_edges,
            test_self_inter,
            operation: op,
            run_parallel: occt_bopds::Options::get_parallel_mode(),
            fuzzy_value: occt_gp::precision::confusion(),
            faulty: Vec::new(),
        };
        c.perform();
        c
    }

    pub fn set_run_parallel(&mut self, flag: bool) {
        self.run_parallel = flag;
    }
    pub fn set_fuzzy_value(&mut self, fuzz: f64) {
        self.fuzzy_value = fuzz.max(occt_gp::precision::confusion());
    }

    /// `Perform()`, again after an option was changed.
    pub fn perform(&mut self) {
        let mut a = ArgumentAnalyzer::as_occt();
        a.set_shape1(self.shapes[0].clone());
        a.set_shape2(self.shapes[1].clone());
        a.operation = self.operation;
        a.argument_type_mode = true;
        a.small_edge_mode = self.test_small_edges;
        a.self_inter_mode = self.test_self_inter;
        a.set_run_parallel(self.run_parallel);
        a.set_fuzzy_value(self.fuzzy_value);
        a.perform();
        self.faulty = a.check_result().to_vec();
        // A shape that cannot be checked is not valid.
        let bad = |s: &Shape| {
            !s.is_null() && !Analyzer::new(s, true).and_then(|a| a.is_valid_shape()).unwrap_or(false)
        };
        let bad = [bad(&self.shapes[0]), bad(&self.shapes[1])];
        if bad.contains(&true) {
            let mut r = CheckResult::new(CheckStatus::NotValid);
            for i in 0..2 {
                if bad[i] {
                    r.shapes[i] = self.shapes[i].clone();
                }
            }
            self.faulty.push(r);
        }
    }

    pub fn is_valid(&self) -> bool {
        self.faulty.is_empty()
    }
    /// `Result()`
    pub fn result(&self) -> &[CheckResult] {
        &self.faulty
    }
}
