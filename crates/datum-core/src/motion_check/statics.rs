//! Continuous statics uses an affine branch only where the connector topology
//! guarantees one. Sampled equilibria can witness failures on other branches.

use crate::assembly::{AssemblyGraph, SolveResult};
use crate::diag::{Diagnostic, Label};
use crate::discharge::Status;
use crate::geom::{GeometryBackend, Handle};
use crate::ir::{ConnectorKind, Design, MechKind};
use crate::spring::SpringKind;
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
    pub affine_translation: bool,
}

impl SweepContext<'_> {
    /// `kinematic`: the settled branch is certified to be the kinematic one over the
    /// sweep ([`Self::kinematic_branch`]) — its travel is bounded; only reactions and driver
    /// efforts can still lack a bound.
    pub(super) fn check(
        &self,
        driver: usize,
        samples: &[f64],
        unsolved: Option<f64>,
        kinematic: bool,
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
        let mut sample_points: Vec<_> = if bounded {
            [lo, hi].into_iter().chain(unsolved).collect()
        } else {
            all_samples.collect()
        };
        sample_points.sort_by(f64::total_cmp);
        sample_points.dedup();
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
                        let status = verified.status();
                        let at_sample = verified.diagnostics.into_iter().map(|d| annotate(d, q));
                        if status == Status::Fail {
                            return (Vec::new(), at_sample.collect());
                        }
                        if diagnostics.is_empty() {
                            diagnostics.extend(at_sample);
                        }
                        continue;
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
        if !diagnostics.is_empty() {
            return (Vec::new(), diagnostics);
        }
        if !bounded {
            // A kinematic branch's travel is bounded; with no stop and no driver effort asked
            // for, nothing is left without a bound.
            if kinematic && !self.efforts_asked() {
                return (Vec::new(), Vec::new());
            }
            return (Vec::new(), vec![
                Diagnostic::warning(
                    if kinematic {
                        format!("settled stop reactions and driver efforts have no certified bound over {lo:.6}..{hi:.6}; constrain interacting or unswept coordinates")
                    } else {
                        format!("settled branch travel and stop reactions have no certified bound over {lo:.6}..{hi:.6}; constrain interacting or unswept coordinates")
                    },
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
        let mut bounds = range(a, b);
        if lo != hi && !self.affine_rail(driver) {
            // Pinned joints within a rigid side may also report efforts. Their
            // reactions are not the derivative along the swept translation.
            bounds.retain(|bound| {
                matches!(bound, StaticsRange::Drive { effort, .. } if effort.joint == driver)
            });
        }
        (bounds, diagnostics)
    }

    /// Whether the settled branch of `driver` is the KINEMATIC one at every sample and every
    /// interval's midpoint: no `spring_stop` (a unilateral contact could switch between
    /// samples), and at each of them the equilibrium settles with every direction its
    /// constraints leave free a decoupled neutral mode ([`Equilibrium::kinematic`]). Every
    /// other coordinate is then fixed by the loops' closure and the driver, so the branch
    /// moves as the loop solver's would, and the sweep's travel bounds (its samples, their
    /// midpoints, the subdivision) certify it as they certify any loop. The settles are the
    /// sweep's own (the model caches them). `Some(determined)`: which members stand where
    /// the loops and the driver put them — every member no neutral mode moves at any of
    /// those poses (one a neutral mode moves stands at its modeled coordinate only, and may
    /// be anywhere along the mode).
    pub(super) fn kinematic_branch(&self, driver: usize, samples: &[f64]) -> Option<Vec<bool>> {
        if !self.design.spring_stops.is_empty() || samples.len() < 2 {
            return None;
        }
        let midpoints = samples.windows(2).map(|w| 0.5 * (w[0] + w[1]));
        let points: Vec<f64> = samples.iter().copied().chain(midpoints).collect();
        use rayon::prelude::*;
        let neutral: Vec<Option<Vec<usize>>> = points
            .par_iter()
            .map(|&q| {
                match self
                    .model
                    .settle(self.design, self.graph, &[(driver, 0, q)])
                {
                    Ok(Some(e)) if e.kinematic() => Some(e.neutral_members),
                    _ => None,
                }
            })
            .collect();
        let mut determined = vec![true; self.graph.parts.len()];
        for members in neutral {
            for m in members? {
                if let Some(d) = determined.get_mut(m) {
                    *d = false;
                }
            }
        }
        Some(determined)
    }

    /// Whether any stop reaction or driver effort is asked for: a `spring_stop`, or a
    /// drive-effort obligation.
    fn efforts_asked(&self) -> bool {
        !self.design.spring_stops.is_empty()
            || self.design.obligations.iter().any(|o| {
                o.predicate.as_ref().is_some_and(|p| {
                    matches!(
                        p.metric,
                        crate::ir::Metric::DriveForce(..)
                            | crate::ir::Metric::DriveTorque(..)
                            | crate::ir::Metric::StopReaction(_)
                    )
                })
            })
    }

    pub(super) fn branch_bounded(&self, driver: usize, lo: f64, hi: f64) -> bool {
        lo == hi || self.affine_rail(driver) || self.affine_drive()
    }

    fn affine_drive(&self) -> bool {
        // The driver is the only relative motion of the two rigid groups.
        // Gaps are affine and the elastic slopes are nonnegative in
        // compression, so the derivative of stored energy along the driver
        // is monotone. Dead-load work has constant slope. This certificate
        // excludes unilateral support changes and independently applied
        // reactions; the extrema of this one effort occur at the endpoints.
        if !self.affine_translation
            || self.graph.edges.iter().any(|edge| {
                self.design.connectors.get(edge.connector).is_none_or(|c| {
                    matches!(c.kind, ConnectorKind::Nested | ConnectorKind::Rest { .. })
                })
            })
        {
            return false;
        }
        let bindings = crate::spring::SpringBindings::new(self.design, self.graph);
        self.design.spring_stops.iter().all(|stop| {
            [stop.support, stop.hit]
                .iter()
                .any(|&end| bindings.owner(end) == crate::spring::Owner::Missing)
        }) && self.design.spring_sites.iter().all(|site| {
            matches!(bindings.resolve(site), Ok(None))
                || self
                    .design
                    .springs
                    .get(site.spring.0)
                    .is_some_and(|spring| {
                        matches!(
                            spring.kind,
                            SpringKind::Compression(_)
                                | SpringKind::PrintedCoil(_)
                                | SpringKind::Leaf(_)
                                | SpringKind::Ring(_)
                        )
                    })
        })
    }

    pub(super) fn affine_rail(&self, driver: usize) -> bool {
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
