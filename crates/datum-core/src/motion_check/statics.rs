//! Continuous statics uses an affine branch only where the connector topology
//! guarantees one. Sampled equilibria can witness failures on other branches.

use crate::assembly::{AssemblyGraph, SolveResult};
use crate::diag::{Diagnostic, Label};
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle};
use crate::ir::{Design, MechKind};
use crate::spring_statics::{DriverEffort, Equilibrium, FinishedStatics, StopSiteId};

/// Certified effort extrema over one driver interval.
#[derive(Clone, Debug, PartialEq)]
pub enum StaticsRange {
    Stop {
        site: StopSiteId,
        lower: f64,
        upper: f64,
    },
    Drive {
        effort: DriverEffort,
        lower: f64,
        upper: f64,
    },
}

pub(super) struct SweepContext<'a> {
    pub design: &'a Design,
    pub graph: &'a AssemblyGraph,
    pub model: &'a FinishedStatics,
    pub base: &'a SolveResult,
    pub members: &'a [Option<Handle>],
    pub drivers: &'a [usize],
}

impl SweepContext<'_> {
    pub(super) fn check(
        &self,
        driver: usize,
        samples: &[f64],
        unsolved: Option<f64>,
        backend: &mut impl GeometryBackend,
    ) -> (Vec<StaticsRange>, Vec<Diagnostic>) {
        let design = self.design;
        let graph = self.graph;
        let Some(joint) = design.mech_joints.get(driver) else {
            return Default::default();
        };
        let Some((&lo, &hi)) = samples.first().zip(samples.last()) else {
            return Default::default();
        };
        let annotate = |d: Diagnostic, q| {
            d.with_label(Label::new(
                joint.span,
                format!("{} #{driver} at {q:.6}", joint.kind.form()),
            ))
        };
        let bounded = self.branch_bounded(driver, lo, hi);
        let mut endpoints = Vec::new();
        // Check the refined samples and their midpoints even when a branch
        // certificate is unavailable. Neither implies a bound in a driver cell.
        let mut diagnostics = Vec::new();
        let midpoints = samples.windows(2).filter_map(|pair| {
            let [a, b] = pair else { return None };
            (a != b).then_some((a + b) * 0.5)
        });
        let all_samples = samples.iter().copied().chain(midpoints);
        let sample_points: Vec<_> = if bounded {
            [lo, hi].into_iter().chain(unsolved).collect()
        } else {
            all_samples.collect()
        };
        for q in sample_points {
            match self.model.settle(design, graph, &[(driver, 0, q)]) {
                Ok(Some(equilibrium)) => {
                    let verified = FinishedStatics::verify(
                        design,
                        graph,
                        self.base,
                        self.members,
                        equilibrium,
                        backend,
                    );
                    if verified.status() != Status::Pass {
                        diagnostics
                            .extend(verified.diagnostics.into_iter().map(|d| annotate(d, q)));
                        return (Vec::new(), diagnostics);
                    }
                    if q == lo || q == hi {
                        if let Some(eq) = verified.equilibrium {
                            // A zero-width interval has only one endpoint.
                            if endpoints.last().is_none_or(|(last, _)| *last != q) {
                                endpoints.push((q, eq));
                            }
                        }
                    }
                }
                Ok(None) => {}
                Err(d) => return (Vec::new(), vec![annotate(d, q)]),
            }
        }
        if !bounded {
            return (Vec::new(), vec![
                Diagnostic::warning(
                    format!("settled branch travel and stop reactions have no certified bound over {lo:.6}..{hi:.6}; constrain interacting or unswept coordinates"),
                    joint.span,
                ).with_code("W0830"),
            ]);
        }
        let Some(((_, a), (_, b))) = endpoints.first().zip(endpoints.last()) else {
            return (
                Vec::new(),
                vec![
                    Diagnostic::warning("settled motion endpoints are unmeasured", joint.span)
                        .with_code("W0830"),
                ],
            );
        };
        (range(a, b), diagnostics)
    }

    pub(super) fn branch_bounded(&self, driver: usize, lo: f64, hi: f64) -> bool {
        lo == hi || self.affine_rail(driver)
    }

    fn affine_rail(&self, driver: usize) -> bool {
        if self.drivers != [driver] {
            return false;
        }
        if !self
            .design
            .mech_joints
            .get(driver)
            .is_some_and(|j| j.kind == MechKind::Rail)
        {
            return false;
        }
        let clusters = crate::retention::rigid_clusters(self.design, self.graph);
        let mut active = self.graph.edges.iter().filter(|e| {
            self.design
                .connectors
                .get(e.connector)
                .is_some_and(|c| c.kind.mech_joint() == Some(driver))
        });
        let Some(edge) = active.next() else {
            return false;
        };
        let (Some(a), Some(b)) = (clusters.get(edge.a), clusters.get(edge.b)) else {
            return false;
        };
        if active.next().is_some() || a == b || clusters.iter().any(|c| c != a && c != b) {
            return false;
        }
        // Exclude redundant closure rows as well: for example a second rail
        // can share the sampled translation, yet change reaction uniqueness.
        self.graph.edges.len() == self.graph.parts.len().saturating_sub(1)
            && self.graph.edges.iter().all(|e| {
                e == edge || {
                    self.design.connectors.get(e.connector).is_some_and(|c| {
                        matches!(
                            c.kind,
                            crate::ir::ConnectorKind::Glued | crate::ir::ConnectorKind::Attach
                        ) && clusters.get(e.a) == clusters.get(e.b)
                    })
                }
            })
    }
}

/// A rail translates both rigid clusters. Every gap and spring length is
/// affine, so contacts occur only at the two ends or are invariant. The
/// generalized spring force is monotone in the rail coordinate, including
/// the piecewise-linear transition to slack. Dead-load work is affine.
fn range(a: &Equilibrium, b: &Equilibrium) -> Vec<StaticsRange> {
    let mut bounds = Vec::new();
    for (a, b) in a.stops.iter().zip(&b.stops) {
        if let Some((u, v)) = a.bounds.upper.zip(b.bounds.upper) {
            bounds.push(StaticsRange::Stop {
                site: a.site,
                lower: a.bounds.lower.min(b.bounds.lower),
                upper: u.max(v),
            });
        }
    }
    for (a, b) in a.drivers.iter().zip(&b.drivers) {
        if let Some((u, v)) = a.effort.value().zip(b.effort.value()) {
            bounds.push(StaticsRange::Drive {
                effort: *a,
                lower: u.min(v),
                upper: u.max(v),
            });
        }
    }
    bounds
}
