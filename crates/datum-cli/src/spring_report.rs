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
use datum_core::profile::Stamp;
use datum_core::ride_assembly::note;
use datum_core::spring::SpringBindings;
use datum_core::spring_pose::Effort;

use crate::mounting_pose::Orders;
use crate::verdict_cache::{Hit, Prefill, Unit};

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
/// With [`root_threads`] = 1 (the default unless memory and cores leave room for more) each
/// root is measured and reported in turn, the previous root's kernel state dropped first
/// ([`release_previous_root`]). With more, up to that many roots are MEASURED at
/// once ([`measure_roots`]: a thread and kernel backend each — a root's results are a function
/// of that root alone, exactly those of a fresh backend) and then REPORTED one after another
/// in root order, so the output is the same byte for byte whatever the scheduling. Unless
/// `DATUM_CONCURRENT_PHASES=off` ([`crate::phases::concurrent`]), a root with a mounting
/// order to search searches it on its own lane — one more thread and backend per root —
/// beside its motion check ([`measure_root`]).
pub(crate) fn check_roots(
    design: &Design,
    roots: &[ShapeId],
    source: &SourceMap,
    mounting: Option<(&JointReport, &[(usize, InsertionOrder)])>,
) -> Status {
    if design.spring_sites.is_empty() && !datum_core::spring_statics::requested(design) {
        return Status::Pass;
    }
    let orders = mounting.map(|(joints, gate)| Orders::new(design, roots, joints, gate));
    let orders = orders.as_ref();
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
    // The verdict cache: a root whose report is stored (an earlier command on the unchanged
    // design, or `datum assembly`'s [`prefill_from_assembly`]) is printed again, not measured.
    let digest = crate::verdict_cache::Digest::of(design, source);
    let units: Vec<Option<Unit>> = distinct
        .iter()
        .map(|&(i, root)| root_unit(digest.as_ref(), root, i, several, mounting))
        .collect();
    let mut hits: Vec<Option<Hit<Status>>> = units
        .iter()
        .map(|u| u.as_ref().and_then(Unit::lookup))
        .collect();
    let todo: Vec<(usize, Option<ShapeId>)> = distinct
        .iter()
        .zip(&hits)
        .filter(|(_, hit)| hit.is_none())
        .map(|(root, _)| *root)
        .collect();
    let mut status = Status::Pass;
    let threads = root_threads(design, &todo);
    let lanes = crate::phases::concurrent();
    if distinct.len() > 1 && datum_core::ride_assembly::profiling() {
        eprintln!(
            "[assembly-profile] spring checks: {} emitted roots, {} to measure, {threads} \
             measured at once",
            distinct.len(),
            todo.len()
        );
    }
    if threads <= 1 {
        // In turn: each root's measurement is reported (and dropped, with its kernel state)
        // before the next.
        let mut measured = false;
        for (n, &(i, root)) in distinct.iter().enumerate() {
            if let Some(hit) = hits[n].take() {
                status = joint::worst(status, hit.replay());
                continue;
            }
            if measured {
                release_previous_root();
            }
            measured = true;
            let check = || {
                measure_root(design, i, root, orders, lanes)
                    .map_or(Status::Pass, |check| check.report(source, several))
            };
            let s = match &units[n] {
                Some(unit) => unit.record(check),
                None => check(),
            };
            status = joint::worst(status, s);
        }
        return status;
    }
    // Measured at once (printing nothing but profile lines: a measurement that printed more
    // stores no report, which would lack it), then reported in root order. Captured only when
    // a report may be stored.
    let measure = || measure_roots(design, &todo, orders, threads, lanes);
    let (measured, storable) = if units.iter().any(Option::is_some) {
        let (measured, printed) = crate::verdict_cache::capture(measure);
        (measured, printed.is_some_and(|p| p.is_empty()))
    } else {
        (measure(), false)
    };
    let mut measured = measured.into_iter();
    for (n, hit) in hits.into_iter().enumerate() {
        if let Some(hit) = hit {
            status = joint::worst(status, hit.replay());
            continue;
        }
        let check = measured.next().flatten();
        let report = || check.map_or(Status::Pass, |c| c.report(source, several));
        let s = match units[n].as_ref().filter(|_| storable) {
            Some(unit) => unit.record(report),
            None => report(),
        };
        status = joint::worst(status, s);
    }
    status
}

/// The verdict-cache unit of root `root` (`index` among the emitted roots, `several` of them
/// reported) of the design `digest` names, checked with `mounting`: everything
/// [`measure_root`] and [`RootCheck::report`] read besides the design and the source.
fn root_unit(
    digest: Option<&crate::verdict_cache::Digest>,
    root: Option<ShapeId>,
    index: usize,
    several: bool,
    mounting: Option<(&JointReport, &[(usize, InsertionOrder)])>,
) -> Option<Unit> {
    Unit::new(
        "spring-root",
        format!("spring checks of emitted root #{}", index + 1),
        digest,
        &(root, index, several, mounting),
    )
}

/// The environment variable that bounds how many emitted roots [`check_roots`] measures at
/// once: a number `n` ≥ 1 (`1`: one after another), or `auto` / unset (as many as the
/// available memory and the cores allow, [`root_threads`]). Scheduling only — the verdicts
/// and the printed report are the same for every value. Each measured root may also search
/// its mounting order on a lane with its OWN backend ([`measure_root`], unless
/// `DATUM_CONCURRENT_PHASES=off`), so the least memory is `1` together with
/// `DATUM_CONCURRENT_PHASES=off`.
pub(crate) const ROOT_THREADS_ENV: &str = "DATUM_SPRING_ROOT_THREADS";

/// How many of the distinct emitted `roots` to measure at once: [`ROOT_THREADS_ENV`], else as
/// many as the available memory and the cores allow ([`crate::memory::concurrent_jobs`], each
/// root assumed to hold [`crate::memory::job_bytes`] of its leaf members); always within
/// `1..=roots.len()`.
fn root_threads(design: &Design, roots: &[(usize, Option<ShapeId>)]) -> usize {
    root_threads_from(
        std::env::var(ROOT_THREADS_ENV).ok().as_deref(),
        roots.len(),
        || {
            let needs: Vec<u64> = roots
                .iter()
                .map(|&(_, root)| {
                    let parts = root.map_or(design.shapes.len(), |root| {
                        assembly::leaf_members(design, root).len()
                    });
                    crate::memory::job_bytes(parts)
                })
                .collect();
            crate::memory::concurrent_jobs(
                &needs,
                &crate::memory::Memory::now(),
                crate::memory::cores(),
            )
        },
    )
}

/// [`root_threads`] with the variable's value `asked` and the memory bound `auto`.
fn root_threads_from(asked: Option<&str>, roots: usize, auto: impl FnOnce() -> usize) -> usize {
    if roots < 2 {
        return 1;
    }
    let n = match asked.map(str::trim) {
        // An unreadable value is the safe choice: one root after another.
        Some(v) if !v.is_empty() && !v.eq_ignore_ascii_case("auto") => v.parse().unwrap_or(1),
        _ => auto(),
    };
    n.clamp(1, roots)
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

/// Measure every root of `roots` (index, root) with up to `threads` roots at once, and return
/// the checks in the order of `roots` (`None`: nothing to report for that root). This thread
/// measures the first root, then each worker (this one and `threads - 1` spawned ones) takes
/// the next unmeasured root in root order until none is left. Each thread has its own kernel
/// backend ([`crate::with_check_backend`] is thread-local; dropped before the worker's next
/// root, [`release_previous_root`]), its own retention memo and a stack as large as the
/// compile thread's; a worker that cannot be spawned leaves its roots to the others. A panic
/// is re-raised unchanged.
fn measure_roots<'d>(
    design: &'d Design,
    roots: &[(usize, Option<ShapeId>)],
    mounting: Option<&Orders<'_>>,
    threads: usize,
    lanes: bool,
) -> Vec<Option<RootCheck<'d>>> {
    use std::sync::atomic::AtomicUsize;
    if roots.is_empty() {
        return Vec::new();
    }
    let next = AtomicUsize::new(1);
    // The roots one worker measured, each with its position in `roots`.
    let work = |mut done: Vec<(usize, Option<RootCheck<'d>>)>| loop {
        let at = next.fetch_add(1, Ordering::Relaxed);
        let Some(&(i, root)) = roots.get(at) else {
            return done;
        };
        if !done.is_empty() {
            release_previous_root();
        }
        done.push((at, measure_root(design, i, root, mounting, lanes)));
    };
    let mut measured = std::thread::scope(|scope| {
        let spawned: Vec<_> = (1..threads.min(roots.len()))
            .filter_map(|w| {
                std::thread::Builder::new()
                    .name(format!("datum-springs-{w}"))
                    .stack_size(crate::COMPILE_STACK_BYTES)
                    .spawn_scoped(scope, || work(Vec::new()))
                    .ok()
            })
            .collect();
        let (i, root) = roots[0];
        let mut measured = work(vec![(0, measure_root(design, i, root, mounting, lanes))]);
        for handle in spawned {
            match handle.join() {
                Ok(done) => measured.extend(done),
                Err(panic) => std::panic::resume_unwind(panic),
            }
        }
        measured
    });
    // Every position was taken by exactly one worker.
    measured.sort_by_key(|(at, _)| *at);
    debug_assert!(measured.iter().map(|(at, _)| *at).eq(0..roots.len()));
    measured.into_iter().map(|(_, check)| check).collect()
}

/// Drop this thread's check backend before it measures another root: the kernel state of the
/// root it measured last (its check view, meshes and probes — a different scoped design, so
/// nothing the next root could reuse) is not carried into the next root's peak. The next
/// root's results are those of a fresh backend, as every root's are.
fn release_previous_root() {
    #[cfg(feature = "occt")]
    crate::release_check_backend();
}

/// Whether root `scoped` (its `graph`) gets its spring checks measured at all — else
/// [`measure_root`] reports nothing, before measuring anything.
fn measured_at_all(scoped: &Design, graph: &assembly::AssemblyGraph) -> bool {
    let settled = datum_core::spring_statics::requested(scoped);
    if graph.parts.is_empty() || (!settled && graph.parts.len() < 2) {
        return false;
    }
    let bindings = SpringBindings::new(scoped, graph);
    settled
        || !scoped
            .spring_sites
            .iter()
            .all(|s| matches!(bindings.resolve(s), Ok(None)))
}

/// Whether a measured root has a spring check to report (its spring poses and motion).
fn has_report(scoped: &Design, springs: &SpringCollisionReport, motion: &MotionReport) -> bool {
    let settled = datum_core::spring_statics::requested(scoped);
    !(springs.poses.is_empty()
        && springs.diagnostics.is_empty()
        && !motion.statics.applies()
        && (!settled || motion.error.is_none()))
}

/// The gate's insertion order of root `root` over `graph` (the scope proven for exactly that
/// deliverable), when the gate solved one.
pub(crate) fn gate_order<'a>(
    scopes: &[datum_core::joint::JointScope],
    orders: &'a [(usize, InsertionOrder)],
    root: Option<ShapeId>,
    graph: &assembly::AssemblyGraph,
) -> Option<&'a InsertionOrder> {
    orders
        .iter()
        .find(|(i, _)| {
            scopes
                .get(*i)
                .is_some_and(|s| s.root == root && s.graph == *graph)
        })
        .map(|(_, o)| o)
}

/// The joints the mounting search of root `root` (the `i`-th emitted root) leaves
/// uncertified.
fn root_uncertified(joints: &JointReport, root: Option<ShapeId>, i: usize) -> Vec<usize> {
    crate::uncertified_joints(&joints.for_deliverable(root, i == 0))
}

/// Measure root `root` (the `i`-th emitted root): its spring poses, its motion, its mounting
/// order and settled retention (with `mounting`). `None` when the root has no spring check
/// to report. `lanes` ([`crate::phases::concurrent`]): a mounting order to search is
/// searched on its own lane beside the motion check, and the motion check's spring half runs
/// on its side lane — the same order and motion either way.
fn measure_root<'d>(
    design: &'d Design,
    i: usize,
    root: Option<ShapeId>,
    mounting: Option<&Orders<'_>>,
    lanes: bool,
) -> Option<RootCheck<'d>> {
    let scoped = joint::scoped_design(design, root);
    let graph = assembly::build_graph(&scoped);
    if !measured_at_all(&scoped, &graph) {
        return None;
    }
    let check = datum_core::mechanism::check_view(&scoped);
    let step = |what: &str, t0| note(&format!("springs: pose #{}: {what}", i + 1), t0);
    let t0 = Stamp::now();
    #[cfg(feature = "occt")]
    let springs =
        crate::with_check_backend(|backend| measure_spring_collisions(&scoped, &graph, backend));
    #[cfg(not(feature = "occt"))]
    let springs =
        measure_spring_collisions(&scoped, &graph, &mut datum_core::geom::StubBackend::new());
    step("spring collisions", t0);
    // The mounting order (with the gate's `mounting`): the gate's own order of this
    // deliverable, else searched on the check view and settled (`mounting_pose`).
    let cached = mounting.and_then(|orders| orders.gate_order(root, &graph));
    let search = |orders: &Orders<'_>| {
        let t0 = Stamp::now();
        let order = orders.order(i, || {
            let solved = assembly::solve(&scoped, &graph);
            crate::insertion_order_with(&check, &graph, &solved, &orders.uncertified(i))
        });
        step("mounting order", t0);
        order
    };
    // With spring poses to report the root is reported whatever its motion gives, so a
    // mounting order to search is searched BESIDE the motion check: on its own lane (a thread
    // and its own kernel backend, `phases`) — it reads the check view, the graph, its solve
    // and the joint report, nothing the motion check computes, and every check computes on a
    // fresh backend exactly what it computes on a shared one, so the order is the one searched
    // after the motion check. Without `lanes`: after it, on this thread.
    let reported = !springs.poses.is_empty() || !springs.diagnostics.is_empty();
    let lane_orders = mounting.filter(|_| reported && cached.is_none());
    let (motion, order, retention) = std::thread::scope(|scope| {
        let mut lane = crate::phases::Lane::new(lanes);
        let searched = lane_orders.map(|orders| lane.add(move || search(orders)));
        lane.start(scope, &format!("datum-springs-order-{}", i + 1));
        let t0 = Stamp::now();
        let motion = crate::motion_report(&check, &scoped, &graph, lanes);
        step("motion", t0);
        if !has_report(&scoped, &springs, &motion) {
            return None;
        }
        let order = match (searched, cached) {
            (Some(job), _) => Some(job.get()),
            (None, Some(order)) => Some(order.clone()),
            (None, None) => mounting.map(search),
        };
        let t0 = Stamp::now();
        let retention = settled_retention(&scoped, &graph, &motion, mounting.is_some());
        step("settled retention", t0);
        Some((motion, order, retention))
    })?;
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

/// The settled assembly's retention (with the gate's mounting check and a settled
/// equilibrium only): the retention proofs on the retention view, then the preload.
fn settled_retention(
    scoped: &Design,
    graph: &assembly::AssemblyGraph,
    motion: &MotionReport,
    mounting: bool,
) -> Option<SettledRetention> {
    (mounting && motion.statics.equilibrium.is_some()).then(|| {
        let solved = assembly::solve(scoped, graph);
        let mut loose =
            assembly::loose_parts_with_preload(scoped, graph, &solved, &motion.statics.stops);
        let retained = crate::retention_report(
            &datum_core::mechanism::retention_view(scoped),
            graph,
            &solved,
            &loose,
        );
        datum_core::retention::apply_retention(&mut loose, &retained);
        let mut diagnostics = datum_core::retention::retention_diagnostics(scoped, &retained);
        diagnostics.extend(datum_core::retention::preload_diagnostics(
            scoped,
            graph,
            &loose,
            &retained,
            &motion.statics,
        ));
        SettledRetention {
            diagnostics,
            definite_loose: loose.has_definite_loose(),
            pending: loose.has_pending(),
        }
    })
}

impl RootCheck<'_> {
    /// Print the measured root (its header when `several` roots were emitted) and return
    /// its verdict.
    fn report(&self, source: &SourceMap, several: bool) -> Status {
        RootReport {
            index: self.index,
            scoped: &self.scoped,
            graph: &self.graph,
            springs: &self.springs,
            motion: &self.motion,
            order: self.order.as_ref(),
            retention: self.retention.as_ref(),
        }
        .report(source, several)
    }
}

/// A root's spring checks as [`RootCheck::report`] prints them, borrowed (also from what
/// `datum assembly` measured, [`prefill_from_assembly`]).
struct RootReport<'a> {
    index: usize,
    scoped: &'a Design,
    graph: &'a assembly::AssemblyGraph,
    springs: &'a SpringCollisionReport,
    motion: &'a MotionReport,
    order: Option<&'a InsertionOrder>,
    retention: Option<&'a SettledRetention>,
}

impl RootReport<'_> {
    /// Print the root (its header when `several` roots were emitted) and return its verdict.
    fn report(&self, source: &SourceMap, several: bool) -> Status {
        if several {
            println!("Springs in emitted pose #{}:", self.index + 1);
        }
        if !self.motion.sweeps.is_empty() {
            crate::print_motion(self.scoped, self.graph, self.motion);
        }
        let mut status = Status::Pass;
        if let Some(retention) = self.retention {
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
        if let Some(order) = self.order.filter(|o| o.mounting_pose.is_some()) {
            println!("mounting order: {}", order.detail);
        }
        joint::worst(
            status,
            render(self.scoped, source, self.springs, self.motion, self.order),
        )
    }
}

/// The [`Prefill`] of the deliverable `root` that `datum assembly` checks: the verdict-cache
/// unit [`check_roots`] looks up for that root of `design` (`roots`: the emitted ones) under
/// the gate's `mounting`, and how `check_roots` would pick its order. `None` when
/// `check_roots` reports nothing for the design or nothing is cached.
pub(crate) fn prefill_for(
    digest: Option<&crate::verdict_cache::Digest>,
    design: &Design,
    roots: &[ShapeId],
    root: Option<ShapeId>,
    mounting: (&JointReport, &[(usize, InsertionOrder)]),
) -> Option<Prefill> {
    if design.spring_sites.is_empty() && !datum_core::spring_statics::requested(design) {
        return None;
    }
    // `check_roots`'s roots, `several` and index (the first emit of the root).
    let all: Vec<Option<ShapeId>> = if roots.is_empty() {
        vec![None]
    } else {
        roots.iter().copied().map(Some).collect()
    };
    let index = all.iter().position(|r| *r == root)?;
    let several = all.len() > 1;
    let unit = root_unit(digest, root, index, several, Some(mounting))?;
    Some(Prefill {
        unit,
        root,
        index,
        several,
        scope_root: joint::scoped_design(design, root).scope_root,
        scopes: mounting.0.scopes.clone(),
        orders: mounting.1.to_vec(),
        uncertified: root_uncertified(mounting.0, root, index),
    })
}

/// What `datum assembly` measured for one deliverable, as [`prefill_from_assembly`] reads it.
pub(crate) struct Assembled<'a> {
    /// The design scoped to the deliverable, its graph, and the check view the collision,
    /// motion and insertion checks ran on.
    pub(crate) design: &'a Design,
    pub(crate) graph: &'a assembly::AssemblyGraph,
    pub(crate) check: &'a Design,
    /// The collision check's spring report.
    pub(crate) springs: &'a SpringCollisionReport,
    /// The motion check (settled or not), when one ran.
    pub(crate) motion: Option<&'a MotionReport>,
    /// The insertion order reported, whether it is the gate's, and the joints the search
    /// left uncertified.
    pub(crate) order: &'a InsertionOrder,
    pub(crate) order_from_gate: bool,
    pub(crate) uncertified: &'a [usize],
    /// The retention diagnostics (with the preload's when settled) and the loose parts once
    /// the retention proofs applied.
    pub(crate) retention: &'a [datum_core::Diagnostic],
    pub(crate) loose: &'a assembly::LooseReport,
}

/// Store the spring check [`check_roots`] would report for the deliverable `datum assembly`
/// just checked (this thread's [`Prefill`]), built from the assembly's own measurements —
/// only when each value is PROVABLY the one `check_roots` would measure: the same function
/// on equal inputs (the design scoped to the same root, its graph and check view; the motion
/// check; the settled retention proofs; the springs measured on the finished design; the
/// mounting search with the same uncertified joints), or an equal value (the gate's order, an
/// empty spring report). Both settle an order the same way over the same emitted roots
/// ([`Orders`]). Anything else stores nothing (`check_roots` then measures). Rendered
/// silently: the assembly's own report is unchanged.
pub(crate) fn prefill_from_assembly(a: Assembled<'_>, source: &SourceMap) {
    let Some(p) = Prefill::take() else {
        return;
    };
    // The same scoped design (both are the compiled design with this scope root).
    if a.design.scope_root != p.scope_root {
        return;
    }
    if !measured_at_all(a.design, a.graph) {
        p.unit.record_silently(|| Status::Pass);
        return;
    }
    // `check_roots` runs the motion check whenever it measures a root; the assembly ran the
    // same `motion_report(check view, design, graph)` — when it ran one.
    let Some(motion) = a.motion else {
        return;
    };
    // `check_roots` measures the springs with `measure_spring_collisions` on the finished
    // design: the collision check's report is exactly that, or both are the empty report.
    let springs_same = if a.design.spring_sites.is_empty() || a.graph.parts.len() < 2 {
        *a.springs == SpringCollisionReport::default()
    } else {
        datum_core::assembly_collision::springs_as_measured(a.check, a.design, a.graph)
    };
    if !springs_same {
        return;
    }
    if !has_report(a.design, a.springs, motion) {
        p.unit.record_silently(|| Status::Pass);
        return;
    }
    // The order: the gate's own (equal), or the same search with the same uncertified joints.
    let order_same = match gate_order(&p.scopes, &p.orders, p.root, a.graph) {
        Some(o) => o == a.order,
        None => !a.order_from_gate && p.uncertified == a.uncertified,
    };
    if !order_same {
        return;
    }
    // The settled retention: the assembly's proofs are `check_roots`'s when it settled.
    let retention = match &motion.statics.equilibrium {
        None => None,
        Some(_) if datum_core::spring_statics::requested(a.design) => Some(SettledRetention {
            diagnostics: a.retention.to_vec(),
            definite_loose: a.loose.has_definite_loose(),
            pending: a.loose.has_pending(),
        }),
        Some(_) => return,
    };
    let report = RootReport {
        index: p.index,
        scoped: a.design,
        graph: a.graph,
        springs: a.springs,
        motion,
        order: Some(a.order),
        retention: retention.as_ref(),
    };
    p.unit.record_silently(|| report.report(source, p.several));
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

    // Value: protects=`DATUM_SPRING_ROOT_THREADS`: a number bounds the roots measured at once
    // (within 1..=roots), `auto` / unset / empty asks the memory bound, an unreadable value
    // means one root after another, and a single root never asks; fails_when=a value of 0
    // or above the root count reaches the pool, a typo runs every root at once, or the memory
    // bound is consulted for one root; why_new=the review's unbounded per-root threads;
    // seam=`root_threads_from`; no_claim=the memory bound itself (`memory::concurrent_jobs`).
    #[test]
    fn the_root_thread_count_is_bounded_and_a_bad_value_means_one_at_a_time() {
        let auto = || 2;
        assert_eq!(super::root_threads_from(None, 3, auto), 2);
        assert_eq!(super::root_threads_from(Some("auto"), 3, auto), 2);
        assert_eq!(super::root_threads_from(Some(" AUTO "), 3, auto), 2);
        assert_eq!(super::root_threads_from(Some(""), 3, auto), 2);
        assert_eq!(super::root_threads_from(Some("1"), 3, auto), 1);
        assert_eq!(super::root_threads_from(Some("3"), 3, auto), 3);
        assert_eq!(
            super::root_threads_from(Some("8"), 3, auto),
            3,
            "at most one per root"
        );
        assert_eq!(
            super::root_threads_from(Some("0"), 3, auto),
            1,
            "at least one"
        );
        assert_eq!(super::root_threads_from(Some("many"), 3, auto), 1);
        assert_eq!(super::root_threads_from(Some("-2"), 3, auto), 1);
        assert_eq!(super::root_threads_from(None, 3, || 9), 3);
        assert_eq!(super::root_threads_from(None, 3, || 0), 1);
        let never = || -> usize { panic!("one root needs no memory bound") };
        assert_eq!(super::root_threads_from(None, 1, never), 1);
        assert_eq!(super::root_threads_from(Some("4"), 1, never), 1);
    }

    // Value: protects=the spring checks of several emitted roots, measured CONCURRENTLY by a
    // bounded pool (each worker thread with its own kernel backend, a worker taking the next
    // root when it is done — so one backend may measure several roots in turn), equal those
    // measured one after another on one fresh thread, and come back in root order — with and
    // without the gate's mounting order and settled retention, for every pool size, and with
    // each root's mounting order searched on its own lane (thread and backend) beside its
    // motion check or after it on the root's thread;
    // fails_when=a root's measurement reads state another root's thread left (a shared
    // backend, memo or global), a root is measured twice or not at all, the results are
    // collected out of order, or the lane's order differs from the one searched after the
    // motion check; why_new=`measure_roots`, the per-root order lane; seam=the per-thread
    // check backend; no_claim=the printed text (`RootCheck::report` prints it from exactly
    // these values).
    #[test]
    fn roots_measured_concurrently_equal_roots_measured_in_turn() {
        let source = include_str!("../../../examples/spring_plunger.datum");
        let three = source.replace(
            "emit plunger(10N);",
            "emit plunger(10N);\n    emit plunger(4N);\n    emit plunger(7N);",
        );
        assert_ne!(three, source, "the example's emit moved");
        let result = std::thread::Builder::new()
            .stack_size(64 << 20)
            .spawn(move || datum_core::pipeline::compile(&three))
            .unwrap()
            .join()
            .unwrap();
        assert!(result.accepted(), "{:?}", result.diagnostics);
        let design = result.design.expect("the three plungers compile");
        let roots: Vec<(usize, Option<datum_core::ir::ShapeId>)> = result
            .emits
            .iter()
            .enumerate()
            .map(|(i, e)| (i, e.shape))
            .collect();
        assert_eq!(roots.len(), 3);
        let joints = datum_core::joint::JointReport::default();
        let shapes: Vec<_> = roots.iter().filter_map(|&(_, root)| root).collect();
        // Its own store per run: every run searches every order again.
        let store = |on: bool| on.then(|| super::Orders::new(&design, &shapes, &joints, &[]));
        for mounting in [false, true] {
            // In turn, on one fresh thread (a fresh check backend, like the first root's).
            let in_turn = std::thread::scope(|scope| {
                std::thread::Builder::new()
                    .stack_size(crate::COMPILE_STACK_BYTES)
                    .spawn_scoped(scope, || {
                        let orders = store(mounting);
                        let checks: Vec<_> = roots
                            .iter()
                            .map(|&(i, root)| {
                                super::measure_root(&design, i, root, orders.as_ref(), false)
                            })
                            .collect();
                        format!("{checks:?}")
                    })
                    .unwrap()
                    .join()
                    .unwrap()
            });
            assert!(in_turn.contains("index: 2"), "every root measured");
            assert_eq!(
                in_turn.contains("order: Some("),
                mounting,
                "the mounting order with the gate's mounting only"
            );
            assert_eq!(
                in_turn.contains("retention: Some("),
                mounting,
                "the settled retention with the gate's mounting only"
            );
            // 1: this thread alone; 2: a worker measures two roots in turn on one backend;
            // 3 and more: a thread per root — each root with its mounting order searched on
            // its own lane beside the motion check, and without.
            for threads in 1..=4 {
                for lanes in [true, false] {
                    let orders = store(mounting);
                    let pooled = format!(
                        "{:?}",
                        super::measure_roots(&design, &roots, orders.as_ref(), threads, lanes)
                    );
                    assert_eq!(
                        pooled, in_turn,
                        "threads: {threads}, lanes: {lanes}, mounting: {mounting}"
                    );
                }
            }
        }
    }
}
