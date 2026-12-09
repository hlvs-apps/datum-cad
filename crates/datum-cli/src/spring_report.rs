//! Shared reporting and write verdict for the spring proofs of each emitted root.

use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};

use datum_core::assembly;
use datum_core::assembly_collision::{measure_spring_collisions, SpringCollisionReport};
use datum_core::diag::{render_all_mapped, SourceMap};
use datum_core::discharge::{self, Status};
use datum_core::insertion::InsertionOrder;
use datum_core::ir::{Design, ShapeId};
use datum_core::joint::{self, JointReport};
use datum_core::motion_check::{MotionReport, StaticsRange};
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

/// The spring checks of every emitted root (`roots`, or the whole design when there is
/// none), each reported in root order under `Springs in emitted pose #N:` when there are
/// several. `mounting`: the gate's joint report and insertion orders (`verify` and the
/// pre-write gate), else no mounting order and no settled retention is checked.
///
/// The roots are MEASURED concurrently ([`measure_roots`]: one thread and one kernel backend
/// each — a root's results are a function of that root alone, exactly those of a fresh
/// backend) and then REPORTED one after another in root order, so the output is the same
/// byte for byte whatever the scheduling.
pub(crate) fn check_roots(
    design: &Design,
    roots: &[ShapeId],
    source: &SourceMap,
    mounting: Option<(&JointReport, &[(usize, InsertionOrder)])>,
) -> Status {
    if design.spring_sites.is_empty() && !datum_core::spring_statics::requested(design) {
        return Status::Pass;
    }
    let mut seen = std::collections::BTreeSet::new();
    let roots: Vec<Option<ShapeId>> = if roots.is_empty() {
        vec![None]
    } else {
        roots.iter().copied().map(Some).collect()
    };
    let several = roots.len() > 1;
    let distinct: Vec<(usize, Option<ShapeId>)> = roots
        .iter()
        .copied()
        .enumerate()
        .filter(|(_, r)| seen.insert(*r))
        .collect();
    let mut status = Status::Pass;
    for check in measure_roots(design, &distinct, mounting)
        .into_iter()
        .flatten()
    {
        status = joint::worst(status, check.report(source, several));
    }
    status
}

/// One emitted root's spring checks, MEASURED: everything [`RootCheck::report`] prints.
#[derive(Debug)]
struct RootCheck<'d> {
    /// The root's index among the emitted roots (`Springs in emitted pose #index+1`).
    index: usize,
    /// The design scoped to the root, and its graph.
    scoped: std::borrow::Cow<'d, Design>,
    graph: assembly::AssemblyGraph,
    springs: SpringCollisionReport,
    motion: MotionReport,
    /// The mounting order (with the gate's `mounting` only).
    order: Option<InsertionOrder>,
    /// The settled retention (with the gate's `mounting` and a settled equilibrium only).
    retention: Option<SettledRetention>,
}

/// The settled assembly's retention verdict: its diagnostics, and whether a part is
/// definitely loose or still pending.
#[derive(Debug)]
struct SettledRetention {
    diagnostics: Vec<datum_core::Diagnostic>,
    definite_loose: bool,
    pending: bool,
}

/// Measure every root of `roots` (index, root), each on its own thread (the first on this
/// one), and return the checks in the order of `roots` (`None`: nothing to report for that
/// root). Each thread has its own kernel backend ([`crate::with_check_backend`] is
/// thread-local), its own retention memo and a stack as large as the compile thread's; a
/// root whose thread cannot be spawned is measured here, after the first. A panic is
/// re-raised unchanged.
fn measure_roots<'d>(
    design: &'d Design,
    roots: &[(usize, Option<ShapeId>)],
    mounting: Option<(&JointReport, &[(usize, InsertionOrder)])>,
) -> Vec<Option<RootCheck<'d>>> {
    let Some((&(first, first_root), rest)) = roots.split_first() else {
        return Vec::new();
    };
    std::thread::scope(|scope| {
        let spawned: Vec<_> = rest
            .iter()
            .map(|&(i, root)| {
                std::thread::Builder::new()
                    .name(format!("datum-springs-{}", i + 1))
                    .stack_size(crate::COMPILE_STACK_BYTES)
                    .spawn_scoped(scope, move || measure_root(design, i, root, mounting))
            })
            .collect();
        let mut out = Vec::with_capacity(roots.len());
        out.push(measure_root(design, first, first_root, mounting));
        for (handle, &(i, root)) in spawned.into_iter().zip(rest) {
            out.push(match handle {
                Ok(handle) => match handle.join() {
                    Ok(check) => check,
                    Err(panic) => std::panic::resume_unwind(panic),
                },
                Err(_) => measure_root(design, i, root, mounting),
            });
        }
        out
    })
}

/// Measure root `root` (the `i`-th emitted root): its spring poses, its motion, its mounting
/// order and settled retention (with `mounting`). `None` when the root has no spring check
/// to report.
fn measure_root<'d>(
    design: &'d Design,
    i: usize,
    root: Option<ShapeId>,
    mounting: Option<(&JointReport, &[(usize, InsertionOrder)])>,
) -> Option<RootCheck<'d>> {
    let scoped = joint::scoped_design(design, root);
    let graph = assembly::build_graph(&scoped);
    let settled = datum_core::spring_statics::requested(&scoped);
    if graph.parts.is_empty() || (!settled && graph.parts.len() < 2) {
        return None;
    }
    let bindings = SpringBindings::new(&scoped, &graph);
    if !settled
        && scoped
            .spring_sites
            .iter()
            .all(|s| matches!(bindings.resolve(s), Ok(None)))
    {
        return None;
    }
    let check = datum_core::mechanism::check_view(&scoped);
    #[cfg(feature = "occt")]
    let springs =
        crate::with_check_backend(|backend| measure_spring_collisions(&scoped, &graph, backend));
    #[cfg(not(feature = "occt"))]
    let springs =
        measure_spring_collisions(&scoped, &graph, &mut datum_core::geom::StubBackend::new());
    let motion = crate::motion_report(&check, &scoped, &graph);
    if springs.poses.is_empty()
        && springs.diagnostics.is_empty()
        && !motion.statics.applies()
        && (!settled || motion.error.is_none())
    {
        return None;
    }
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
        crate::insertion_order_with(&check, &graph, &solved, &crate::uncertified_joints(&joints))
    });
    let retention = (mounting.is_some() && motion.statics.equilibrium.is_some()).then(|| {
        let solved = assembly::solve(&scoped, &graph);
        let mut loose =
            assembly::loose_parts_with_preload(&scoped, &graph, &solved, &motion.statics.stops);
        let retained = crate::retention_report(
            &datum_core::mechanism::retention_view(&scoped),
            &graph,
            &solved,
            &loose,
        );
        datum_core::retention::apply_retention(&mut loose, &retained);
        let mut diagnostics = datum_core::retention::retention_diagnostics(&scoped, &retained);
        diagnostics.extend(datum_core::retention::preload_diagnostics(
            &scoped,
            &graph,
            &loose,
            &retained,
            &motion.statics,
        ));
        SettledRetention {
            diagnostics,
            definite_loose: loose.has_definite_loose(),
            pending: loose.has_pending(),
        }
    });
    Some(RootCheck {
        index: i,
        scoped,
        graph,
        springs,
        motion,
        order,
        retention,
    })
}

impl RootCheck<'_> {
    /// Print the measured root (its header when `several` roots were emitted) and return
    /// its verdict.
    fn report(&self, source: &SourceMap, several: bool) -> Status {
        if several {
            println!("Springs in emitted pose #{}:", self.index + 1);
        }
        if !self.motion.sweeps.is_empty() {
            crate::print_motion(&self.scoped, &self.graph, &self.motion);
        }
        let mut status = Status::Pass;
        if let Some(retention) = &self.retention {
            if !retention.diagnostics.is_empty() {
                eprint!("{}", render_all_mapped(&retention.diagnostics, source));
            }
            if retention.definite_loose {
                eprintln!("error: the settled assembly has loose parts");
                status = Status::Fail;
            } else if retention.pending {
                status = Status::Indeterminate;
            }
        }
        joint::worst(
            status,
            render(
                &self.scoped,
                source,
                &self.springs,
                &self.motion,
                self.order.as_ref(),
            ),
        )
    }
}

/// Print the build pose and certified travel using the same evidence in every command.
pub(crate) fn render(
    design: &Design,
    source: &SourceMap,
    collision: &SpringCollisionReport,
    motion: &MotionReport,
    order: Option<&InsertionOrder>,
) -> Status {
    if collision.poses.is_empty()
        && collision.diagnostics.is_empty()
        && !motion.statics.applies()
        && (!datum_core::spring_statics::requested(design) || motion.error.is_none())
    {
        return Status::Pass;
    }
    let mut status = joint::worst(collision.status(), motion.status());
    let mut diags = collision.diagnostics.clone();
    diags.extend(motion.statics.diagnostics.iter().cloned());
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
    if let Some(error) = &motion.error {
        diags.push(motion_error_diagnostic(design, first_site, error));
    }
    if let Some(site) = first_site {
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
        let effort_unit = match pose.force {
            Effort::Force(_) => "N",
            Effort::Torque(_) => "N·mm",
            Effort::GeometryOnly => "",
        };
        if pose.general {
            let kind = design
                .spring_sites
                .get(pose.site.0)
                .and_then(|s| design.springs.get(s.spring.0))
                .map(|s| s.kind);
            use datum_core::spring::{strip::StripSpring, SpringKind};
            let label = match kind {
                Some(SpringKind::Extension(_)) => "extension",
                Some(SpringKind::Torsion(_)) => "torsion",
                Some(SpringKind::Strip(StripSpring::Disc(_))) => "disc",
                Some(SpringKind::Strip(StripSpring::Wave(_))) => "wave",
                Some(SpringKind::Ring(_)) => "O-ring",
                Some(SpringKind::Leaf(_)) => "printed leaf",
                Some(SpringKind::PrintedCoil(_)) => "printed coil",
                Some(SpringKind::Flexure(_)) => "living hinge",
                _ => "spring",
            };
            let (effort, unit) = match pose.force {
                Effort::Force(value) => (format!("{value:.6} N"), "mm"),
                Effort::Torque(value) => (format!("{value:.6} N·mm"), "rad"),
                Effort::GeometryOnly => ("geometry only".into(), "mm"),
            };
            let (deformation, suffix) = match kind {
                Some(SpringKind::Leaf(leaf)) => (leaf.travel(pose.length), " deflection"),
                _ => (pose.length, ""),
            };
            print!(
                "spring #{} ({label}): {effort} at {deformation:.6} {unit}{suffix} | {} {}, clearance {}",
                pose.site.0,
                if label == "living hinge" { "roots" } else { "bearing" },
                pose.bearing.tag(),
                pose.clearance.tag()
            );
            if !matches!(pose.force, Effort::GeometryOnly) {
                let measure = if matches!(label, "printed leaf" | "printed coil" | "living hinge") {
                    " strain"
                } else {
                    " MPa"
                };
                print!(
                    ", strength {} ({:.6}/{:.6}{measure})",
                    pose.strength.tag(),
                    pose.corrected_stress,
                    pose.stress_limit
                );
            }
        } else if let Effort::Force(force) = pose.force {
            let guide = pose
                .guide
                .map_or(String::new(), |s| format!(", guide {}", s.tag()));
            print!(
            "spring #{}: {:.6} N at {:.6} mm | bearing {}, clearance {}, strength {} ({:.6}/{:.6} MPa){guide}",
            pose.site.0, force, pose.length, pose.bearing.tag(), pose.clearance.tag(),
            pose.strength.tag(), pose.corrected_stress, pose.stress_limit
        );
        }
        let mut swept = false;
        for sweep in &motion.sweeps {
            let Some(range) = sweep.springs.iter().find(|s| s.site == pose.site) else {
                continue;
            };
            let Some(driver) = design.mech_joints.get(sweep.joint) else {
                continue;
            };
            swept = true;
            let unit = if driver.kind.is_angular() {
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
            if pose.force == Effort::GeometryOnly {
                print!(
                    " | {evidence} gland height for {} #{}: {:.6}..{:.6} mm",
                    driver.kind.form(),
                    sweep.joint,
                    range.length[0],
                    range.length[1]
                );
                continue;
            }
            let metric = if matches!(pose.force, Effort::Torque(_)) {
                "torque"
            } else {
                "force"
            };
            print!(
                " | {evidence} {metric} range for {} #{}: {min:.6} {effort_unit} at {} to {max:.6} {effort_unit} at {}",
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
    for stop in &motion.statics.stops {
        let s = &stop.state;
        let effort =
            if let Some(value) = s.reaction.value().filter(|_| stop.bearing == Status::Pass) {
                format!("{value:.6} N")
            } else {
                "indeterminate reaction".into()
            };
        let contact = if stop.preload_held {
            "active, preload-held"
        } else if s.active {
            "active"
        } else {
            "open"
        };
        print!(
            "stop #{}: {effort} | {contact}, finished gap {:.6} mm, bearing {}",
            s.site.0,
            s.gap,
            stop.bearing.tag()
        );
        if stop.bearing == Status::Pass {
            if let Some(upper) = s.bounds.upper {
                print!(" | pose bounds {:.6}..{upper:.6} N", s.bounds.lower);
            }
            for sweep in &motion.sweeps {
                for bound in &sweep.statics {
                    if let StaticsRange::Stop { site, lower, upper } = bound {
                        if *site == s.site {
                            print!(" | certified {lower:.6}..{upper:.6} N over driver #{} [{:.6}, {:.6}]", sweep.joint, sweep.lo, sweep.hi);
                        }
                    }
                }
            }
        }
        println!();
    }
    if let Some(eq) = &motion.statics.equilibrium {
        for d in &eq.drivers {
            let unit = if d.rotational { "N·mm" } else { "N" };
            let effort = d.effort.value().map_or_else(
                || "indeterminate effort".to_string(),
                |v| format!("{v:.6} {unit}"),
            );
            print!("drive #{}: {effort}", d.joint);
            for sweep in &motion.sweeps {
                for bound in &sweep.statics {
                    if let StaticsRange::Drive {
                        effort,
                        lower,
                        upper,
                    } = bound
                    {
                        if effort.joint == d.joint && effort.component == d.component {
                            print!(" | certified {lower:.6}..{upper:.6} {unit} over driver #{} [{:.6}, {:.6}]", sweep.joint, sweep.lo, sweep.hi);
                        }
                    }
                }
            }
            println!();
        }
    }
    status
}

/// The motion check's failure as a localized `W0830`. It sits on the first
/// posed spring; without one (the check view never reached a pose), on the
/// first declared spring, else on the stop, load or drive obligation that
/// requested the settled check, so an INDETERMINATE verdict always names its
/// code, place and reason.
fn motion_error_diagnostic(
    design: &Design,
    first_site: Option<&datum_core::spring::SpringSite>,
    error: &str,
) -> datum_core::diag::Diagnostic {
    if let Some(site) = first_site.or_else(|| design.spring_sites.first()) {
        return site.diagnostic(design, error, "W0830");
    }
    let span = design
        .spring_stops
        .first()
        .map(|s| s.span)
        .or_else(|| design.applied_loads.first().map(|l| l.span))
        .or_else(|| {
            design
                .obligations
                .iter()
                .find(|o| {
                    o.predicate.as_ref().is_some_and(|p| {
                        matches!(
                            p.metric,
                            datum_core::ir::Metric::DriveForce(..)
                                | datum_core::ir::Metric::DriveTorque(..)
                        )
                    })
                })
                .map(|o| o.span)
        })
        .unwrap_or(datum_core::span::Span::new(0, 0));
    datum_core::diag::Diagnostic::warning(error, span).with_code("W0830")
}

/// Print only the obligations that must be discharged before a geometry write.
pub(crate) fn force_obligations(design: &Design, roots: &[ShapeId], source: &SourceMap) -> Status {
    if !design.obligations.iter().any(discharge::is_spring_metric) {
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
    if !report.warnings.is_empty() {
        eprint!("{}", render_all_mapped(&report.warnings, source));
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

/// The requested printed-spring FEM cross-checks. `spring_checks_run` says the
/// command also runs the spring checks, which report a finished-geometry
/// finding that stopped the FEM themselves: it still fails here, printed once.
pub(crate) fn fem_status(
    design: &Design,
    roots: &[ShapeId],
    source: &SourceMap,
    run: bool,
    dir: Option<&std::path::Path>,
    spring_checks_run: bool,
) -> Status {
    if design.fem_springs.is_empty() {
        return Status::Pass;
    }
    #[cfg(feature = "occt")]
    let mut backend = datum_occt::OcctBackend::new();
    #[cfg(not(feature = "occt"))]
    let mut backend = datum_core::geom::StubBackend::new();
    let mut status = Status::Pass;
    for check in datum_core::fem_run::check_springs(design, roots, run, dir, &mut backend) {
        match check.result {
            Ok(r) => {
                if let Some(analytic) = r.analytical_root_strain {
                    println!(
                        "PASS: spring #{} FEM | root strain {:.6} (analytic {analytic:.6}), deflection {:.6} mm (analytic {:.6} mm), observed safety factor {:.6}",
                        r.site.0, r.strain_screen, r.displacement, r.analytical_displacement, r.safety_factor,
                    );
                } else {
                    println!(
                        "PASS: spring #{} FEM | deflection {:.6} mm (analytic {:.6} mm), strain {:.6}, safety factor {:.6}",
                        r.site.0, r.displacement, r.analytical_displacement, r.strain_screen, r.safety_factor,
                    );
                }
            }
            Err(d) => {
                let verdict = if d.severity == datum_core::Severity::Error {
                    Status::Fail
                } else {
                    Status::Indeterminate
                };
                status = joint::worst(status, verdict);
                if !(check.geometry_finding && spring_checks_run) {
                    eprint!("{}", render_all_mapped(&[d], source));
                }
            }
        }
        // The field export, as `datum simulate -o DIR` reports a load case's.
        match check.vtu {
            Some(Ok(path)) => println!("wrote {}", path.display()),
            Some(Err(d)) => {
                status = Status::Fail;
                eprint!("{}", render_all_mapped(&[d], source));
            }
            None => {}
        }
    }
    status
}

#[cfg(test)]
mod tests {
    use super::motion_error_diagnostic;

    /// A settled check whose view never reached a spring pose still names its
    /// code, place and reason (never a bare INDETERMINATE).
    #[test]
    fn a_motion_error_without_a_posed_spring_is_a_localized_w0830() {
        let source = include_str!("../../../examples/spring_plunger.datum");
        let result = std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(move || datum_core::pipeline::compile(source))
            .unwrap()
            .join()
            .unwrap();
        let mut design = result.design.expect("the plunger example compiles");
        let site = design.spring_sites.first().expect("a spring").span;
        let stop = design.spring_stops.first().expect("a stop").span;

        let d = motion_error_diagnostic(&design, None, "geometry could not be built");
        assert_eq!(d.code.as_deref(), Some("W0830"));
        assert_eq!(d.span, site);
        assert_eq!(d.message, "geometry could not be built");

        design.spring_sites.clear();
        let d = motion_error_diagnostic(&design, None, "geometry could not be built");
        assert_eq!(d.code.as_deref(), Some("W0830"));
        assert_eq!(d.severity, datum_core::Severity::Warning);
        assert_eq!(d.span, stop);
    }

    // Value: protects=the spring checks of several emitted roots, measured CONCURRENTLY (one
    // thread and kernel backend each), equal those measured one after another on one thread,
    // and come back in root order — with and without the gate's mounting order and settled
    // retention; fails_when=a root's measurement reads state another root's thread left (a
    // shared backend, memo or global) or the threads' results are collected out of order;
    // why_new=`measure_roots`; seam=the per-thread check backend; no_claim=the printed text
    // (`RootCheck::report` prints it from exactly these values).
    #[test]
    fn roots_measured_concurrently_equal_roots_measured_in_turn() {
        let source = include_str!("../../../examples/spring_plunger.datum");
        let two = source.replace(
            "emit plunger(10N);",
            "emit plunger(10N);\n    emit plunger(4N);",
        );
        assert_ne!(two, source, "the example's emit moved");
        let result = std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(move || datum_core::pipeline::compile(&two))
            .unwrap()
            .join()
            .unwrap();
        assert!(result.accepted(), "{:?}", result.diagnostics);
        let design = result.design.expect("the two plungers compile");
        let roots: Vec<(usize, Option<datum_core::ir::ShapeId>)> = result
            .emits
            .iter()
            .enumerate()
            .map(|(i, e)| (i, e.shape))
            .collect();
        assert_eq!(roots.len(), 2);
        let joints = datum_core::joint::JointReport::default();
        for mounting in [None, Some((&joints, &[][..]))] {
            let concurrent = format!("{:?}", super::measure_roots(&design, &roots, mounting));
            // In turn, on one fresh thread (a fresh check backend, like the first root's).
            let in_turn = std::thread::scope(|scope| {
                std::thread::Builder::new()
                    .stack_size(crate::COMPILE_STACK_BYTES)
                    .spawn_scoped(scope, || {
                        let checks: Vec<_> = roots
                            .iter()
                            .map(|&(i, root)| super::measure_root(&design, i, root, mounting))
                            .collect();
                        format!("{checks:?}")
                    })
                    .unwrap()
                    .join()
                    .unwrap()
            });
            assert!(concurrent.contains("index: 1"), "both roots measured");
            assert_eq!(
                concurrent.contains("order: Some("),
                mounting.is_some(),
                "the mounting order with the gate's mounting only"
            );
            assert_eq!(
                concurrent.contains("retention: Some("),
                mounting.is_some(),
                "the settled retention with the gate's mounting only"
            );
            assert_eq!(concurrent, in_turn, "mounting: {}", mounting.is_some());
        }
    }
}
