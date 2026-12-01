//! Shared reporting and write verdict for the spring proofs of each emitted root.

use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};

use datum_core::assembly;
use datum_core::assembly_collision::SpringCollisionReport;
use datum_core::diag::{render_all_mapped, SourceMap};
use datum_core::discharge::{self, Status};
use datum_core::insertion::InsertionOrder;
use datum_core::ir::{Design, MechKind, ShapeId};
use datum_core::joint::{self, JointReport};
use datum_core::motion_check::MotionReport;
use datum_core::spring::SpringBindings;
use datum_core::spring_pose::Effort;

static INDETERMINATE_ALLOWED: AtomicBool = AtomicBool::new(false);

pub(crate) fn written_exit(code: ExitCode) -> ExitCode {
    if code == ExitCode::SUCCESS && INDETERMINATE_ALLOWED.load(Ordering::Relaxed) {
        eprintln!("error: written with --allow-indeterminate, but a spring check is INDETERMINATE");
        crate::status_exit(Status::Indeterminate)
    } else {
        code
    }
}

pub(crate) fn allow_write(status: Status) -> Result<(), ExitCode> {
    match status {
        Status::Pass => Ok(()),
        Status::Fail => {
            eprintln!("error: a spring check failed — nothing was written");
            Err(ExitCode::FAILURE)
        }
        Status::Indeterminate if crate::ALLOW_INDETERMINATE.load(Ordering::Relaxed) => {
            INDETERMINATE_ALLOWED.store(true, Ordering::Relaxed);
            eprintln!(
                "warning: a spring check is INDETERMINATE; writing anyway (--allow-indeterminate)"
            );
            Ok(())
        }
        Status::Indeterminate => {
            eprintln!("error: a spring check is INDETERMINATE — nothing was written (pass --allow-indeterminate to write anyway)");
            Err(crate::status_exit(status))
        }
    }
}

pub(crate) fn check_roots(
    design: &Design,
    roots: &[ShapeId],
    source: &SourceMap,
    mounting: Option<(&JointReport, &[(usize, InsertionOrder)])>,
) -> Status {
    if design.spring_sites.is_empty() {
        return Status::Pass;
    }
    let mut status = Status::Pass;
    let mut seen = std::collections::BTreeSet::new();
    let roots = if roots.is_empty() {
        vec![None]
    } else {
        roots.iter().copied().map(Some).collect()
    };
    for (i, root) in roots
        .iter()
        .copied()
        .enumerate()
        .filter(|(_, r)| seen.insert(*r))
    {
        let scoped = joint::scoped_design(design, root);
        let graph = assembly::build_graph(&scoped);
        if graph.parts.len() < 2 {
            continue;
        }
        let bindings = SpringBindings::new(&scoped, &graph);
        if scoped
            .spring_sites
            .iter()
            .all(|s| matches!(bindings.resolve(s), Ok(None)))
        {
            continue;
        }
        if roots.len() > 1 {
            println!("Springs in emitted pose #{}:", i + 1);
        }
        let check = datum_core::mechanism::check_view(&scoped);
        let collisions = crate::collision_report(&check, &scoped, &graph);
        let motion = crate::motion_report(&check, &scoped, &graph);
        let order = mounting.map(|(joints, orders)| {
            if let Some((_, order)) = orders.iter().find(|(i, _)| {
                joints
                    .scopes
                    .get(*i)
                    .is_some_and(|s| s.root == root && s.graph == graph)
            }) {
                return order.clone();
            }
            let solved = assembly::solve(&scoped, &graph);
            let joints = joints.for_deliverable(root, i == 0);
            crate::insertion_order_with(
                &check,
                &graph,
                &solved,
                &crate::uncertified_joints(&joints),
            )
        });
        if !motion.sweeps.is_empty() {
            crate::print_motion(&scoped, &graph, &motion);
        }
        status = joint::worst(
            status,
            render(
                &scoped,
                source,
                &collisions.springs,
                &motion,
                order.as_ref(),
            ),
        );
    }
    status
}

/// Print the build pose and certified travel using the same evidence in every command.
pub(crate) fn render(
    design: &Design,
    source: &SourceMap,
    collision: &SpringCollisionReport,
    motion: &MotionReport,
    order: Option<&InsertionOrder>,
) -> Status {
    if collision.poses.is_empty() && collision.diagnostics.is_empty() {
        return Status::Pass;
    }
    let mut status = joint::worst(collision.status(), motion.status());
    let mut diags = collision.diagnostics.clone();
    for d in motion
        .spring_diagnostics
        .iter()
        .chain(motion.sweeps.iter().flat_map(|s| &s.spring_diagnostics))
    {
        if !diags.contains(d) {
            diags.push(d.clone());
        }
    }
    let first_site = collision
        .poses
        .first()
        .and_then(|p| design.spring_sites.get(p.site.0));
    if let Some(site) = first_site {
        if let Some(error) = &motion.error {
            diags.push(site.diagnostic(design, error, "W0830"));
        }
        if let Some(order) = order {
            let mount = if order.has_no_order() {
                Status::Fail
            } else if order.is_indeterminate() {
                Status::Indeterminate
            } else {
                Status::Pass
            };
            status = joint::worst(status, mount);
            if mount != Status::Pass {
                if order.chain_diagnostics.is_empty() {
                    let code = if mount == Status::Fail {
                        "E0840"
                    } else {
                        "W0832"
                    };
                    diags.push(site.diagnostic(design, &order.detail, code));
                } else {
                    for d in &order.chain_diagnostics {
                        if !diags.contains(d) {
                            diags.push(d.clone());
                        }
                    }
                }
            }
        }
    }
    if !diags.is_empty() {
        eprint!("{}", render_all_mapped(&diags, source));
    }

    for pose in &collision.poses {
        let Effort::Force(force) = pose.force else {
            continue;
        };
        let guide = pose
            .guide
            .map_or(String::new(), |s| format!(", guide {}", s.tag()));
        print!(
            "spring #{}: {:.6} N at {:.6} mm | bearing {}, clearance {}, strength {} ({:.6}/{:.6} MPa){guide}",
            pose.site.0, force, pose.length, pose.bearing.tag(), pose.clearance.tag(),
            pose.strength.tag(), pose.corrected_stress, pose.stress_limit
        );
        let mut swept = false;
        for sweep in &motion.sweeps {
            let Some(range) = sweep.springs.iter().find(|s| s.site == pose.site) else {
                continue;
            };
            let Some(driver) = design.mech_joints.get(sweep.joint) else {
                continue;
            };
            swept = true;
            let unit = if driver.kind == MechKind::Pivot {
                "rad"
            } else {
                "mm"
            };
            let coord = |[lo, hi]: [f64; 2]| {
                if lo == hi {
                    format!("{lo:.6} {unit}")
                } else {
                    format!("{lo:.6}..{hi:.6} {unit}")
                }
            };
            let evidence = if range.certified {
                "certified"
            } else {
                "uncertified"
            };
            let [min, max] = range.force;
            let [at_min, at_max] = range.force_at;
            print!(
                " | {evidence} force range for {} #{}: {min:.6} N at {} to {max:.6} N at {}",
                driver.kind.form(),
                sweep.joint,
                coord(at_min),
                coord(at_max)
            );
        }
        if !swept && motion.status() == Status::Pass && collision.status() == Status::Pass {
            print!(" | fixed at this pose");
        }
        println!();
    }
    status
}

/// Print only the obligations that must be discharged before a geometry write.
pub(crate) fn force_obligations(design: &Design, roots: &[ShapeId], source: &SourceMap) -> Status {
    if design.spring_sites.is_empty() {
        return Status::Pass;
    }
    #[cfg(feature = "occt")]
    let mut backend = datum_occt::OcctBackend::new();
    #[cfg(not(feature = "occt"))]
    let mut backend = datum_core::geom::StubBackend::new();
    let report = discharge::discharge_spring_forces(design, roots, &mut backend);
    if report.results.is_empty() {
        return Status::Pass;
    }
    crate::print_obligation_results(&report, source);
    if report.has_hard_failure() {
        Status::Fail
    } else if report.indeterminate() > 0 {
        Status::Indeterminate
    } else {
        Status::Pass
    }
}
