//! The independent checks of `datum assembly`, run side by side.
//!
//! `datum assembly` runs its checks in a fixed order (settled motion → retention →
//! collision → motion → accessibility → insertion order → dovetails) and prints each one's
//! section in that order. Several of them read nothing another one computes: the
//! collision check, the insertion-order search and the dovetail proofs depend only on the
//! design, its graph and solve (and the joint report). A [`Lane`] runs such checks one after
//! the other on its own thread — with its OWN kernel backend (the `CHECK_BACKEND` of the
//! thread its checks run on), so a later check on the lane reuses the views an earlier one
//! lowered — and its parallel batches on a rayon pool of its own ([`lane_pool`]), while the
//! main thread runs the motion check and the retention proofs (which reuse the motion
//! check's retention memo) on the shared one. The motion check splits once more: its spring
//! half runs on a side lane of its own (`datum_core::motion_check::check_motion_on_lanes`,
//! the backend from `crate::lane_backend`). Each check is a [`Job`]: the report waits for it
//! where it prints it.
//!
//! The lanes today: the main thread (the motion check's rigid half, retention,
//! accessibility), the motion check's side lane (its spring half), `datum-collision` (the
//! collision check, then the dovetail proofs, which lower the same design) and
//! `datum-insertion` (the insertion-order search). A later check that needs a lane of its own
//! (the spring checks of an emitted root beside its motion check, say) adds a [`Lane`] and
//! reads its [`Job`] where it reports it; a view shared between lanes would be handed in where
//! a lane's backend is made. The backends share their collision meshes already: a part's mesh
//! is built once per process and handed to every backend that meshes the same content
//! (`datum_occt::shared_meshes`).
//!
//! Each lane holds its own lowered views, so the lanes cost memory: a [`Plan`] runs as many
//! as the available memory holds (`crate::memory::lanes_that_fit`; `DATUM_ASSEMBLY_LANES`
//! sets the count) — the insertion search's lane last given up, the spring half's first —
//! and every check without a lane runs on the main thread at its place in the report.
//!
//! The report is identical either way: every check is a deterministic function of its
//! inputs, and what a backend keeps between checks (the lowering memo, the geometry memo,
//! the collision meshes, the persistent geometry cache) is exact — a check on a fresh
//! backend computes exactly what it computes on one shared with the checks before it
//! (`crates/datum-cli/tests/cli_concurrent_phases.rs` compares every lane, one lane and the
//! sequence with the sequential reference on every example, byte for byte). Only the wall
//! time differs, and the peak memory (the views each running lane lowered).
//!
//! `DATUM_CONCURRENT_PHASES=off` (or `0` / `false` / `no`) runs every check on the main
//! thread at its place in the report, exactly as before — the reference mode (with
//! `DATUM_SHARED_MESHES=off`, every backend also meshes its own parts).

use std::panic::AssertUnwindSafe;
use std::sync::mpsc::{channel, Receiver};
use std::sync::Arc;
use std::thread::Scope;

/// The environment variable that runs every check on the main thread, in report order
/// (`off` / `0` / `false` / `no`, case-insensitive).
pub const CONCURRENT_PHASES_ENV: &str = "DATUM_CONCURRENT_PHASES";

/// The stack of a lane's thread (virtual memory — committed only as touched): the
/// lowering recurses over the design's shape tree, as on the compile thread.
const LANE_STACK_BYTES: usize = 256 * 1024 * 1024;

/// Whether the independent checks run on their own threads ([`CONCURRENT_PHASES_ENV`]
/// unset or anything but an explicit off).
pub fn concurrent() -> bool {
    concurrent_from(std::env::var(CONCURRENT_PHASES_ENV).ok().as_deref())
}

/// [`concurrent`] for an explicit [`CONCURRENT_PHASES_ENV`] value (`None` = unset).
pub fn concurrent_from(value: Option<&str>) -> bool {
    !matches!(
        value.map(|v| v.trim().to_ascii_lowercase()).as_deref(),
        Some("off" | "0" | "false" | "no")
    )
}

/// The environment variable that sets how many lanes `datum assembly` runs beside the main
/// thread ([`Plan::first`]: `0` – `3`, more is `3`, an unreadable value `0`); unset or
/// `auto`: as many as the available memory holds ([`crate::memory::lanes_that_fit`]).
/// Scheduling only: the report is the same for every value.
pub const ASSEMBLY_LANES_ENV: &str = "DATUM_ASSEMBLY_LANES";

/// Which of `datum assembly`'s independent checks run on a lane of their own beside the main
/// thread; every other one runs on the main thread at its place in the report. The report is
/// the same for every plan (each check computes on a fresh backend exactly what it computes
/// on a shared one) — only the wall time and the memory differ.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Plan {
    /// The insertion-order search, on `datum-insertion`.
    pub insertion: bool,
    /// The collision check, then the dovetail proofs, on `datum-collision`.
    pub collision: bool,
    /// The motion check's spring half, on its side lane (`crate::lane_backend`).
    pub springs: bool,
}

/// The lanes a [`Plan`] can run.
pub const LANES: usize = 3;

impl Plan {
    /// The first `lanes` lanes in the order they are given up last: the insertion search
    /// (alone a longer check than any other), the collision check (which also meshes every
    /// part for the others), the spring half (the lane holding the most: it lowers the
    /// design itself again, beside the main thread's).
    pub fn first(lanes: usize) -> Plan {
        Plan {
            insertion: lanes >= 1,
            collision: lanes >= 2,
            springs: lanes >= 3,
        }
    }

    /// How many lanes run.
    pub fn lanes(self) -> usize {
        usize::from(self.insertion) + usize::from(self.collision) + usize::from(self.springs)
    }

    /// Whether a check of the report (not only the motion check's spring half) runs on a
    /// lane: then the main thread runs its own checks before it waits on the lanes, and the
    /// check view is lowered ahead.
    pub fn checks_on_lanes(self) -> bool {
        self.insertion || self.collision
    }
}

/// The plan of `datum assembly` for a design of `parts` parts: no lane when
/// [`concurrent`] is off; else [`ASSEMBLY_LANES_ENV`] lanes, or as many as the available memory
/// holds ([`crate::memory::lanes_that_fit`]).
pub fn plan(parts: usize) -> Plan {
    plan_from(
        concurrent(),
        std::env::var(ASSEMBLY_LANES_ENV).ok().as_deref(),
        || crate::memory::lanes_that_fit(parts, &crate::memory::Memory::now()),
    )
}

/// [`plan`] for explicit switches (`asked`: the [`ASSEMBLY_LANES_ENV`] value) and the memory
/// bound `fit`.
pub fn plan_from(concurrent: bool, asked: Option<&str>, fit: impl FnOnce() -> usize) -> Plan {
    if !concurrent {
        return Plan::default();
    }
    let lanes = match asked.map(str::trim) {
        // An unreadable value is the choice that needs the least memory: no lane.
        Some(v) if !v.is_empty() && !v.eq_ignore_ascii_case("auto") => v.parse().unwrap_or(0),
        _ => fit(),
    };
    Plan::first(lanes.min(LANES))
}

/// A check's work: callable from its lane or, when the lane never ran it, from the reader.
type Work<'scope, T> = Arc<dyn Fn() -> T + Send + Sync + 'scope>;

/// A check whose result the report reads later ([`Job::get`]).
pub enum Job<'scope, T> {
    /// Already computed (nothing to run).
    Ready(T),
    /// Queued on a [`Lane`]: its result (or its panic) arrives on the channel.
    Queued(Receiver<std::thread::Result<T>>, Work<'scope, T>),
    /// Run when the result is read, on the reading thread — the sequential order.
    Later(Work<'scope, T>),
}

impl<T> Job<'_, T> {
    /// The check's result: received from its lane (a panic there is raised here
    /// unchanged), or computed now on this thread (sequential, or a lane that never ran
    /// it).
    pub fn get(self) -> T {
        match self {
            Job::Ready(t) => t,
            Job::Queued(rx, work) => match rx.recv() {
                Ok(Ok(t)) => t,
                Ok(Err(panic)) => std::panic::resume_unwind(panic),
                Err(_) => work(),
            },
            Job::Later(work) => work(),
        }
    }
}

/// Checks that run one after the other on ONE thread with one backend, in the order they
/// were [`add`](Self::add)ed; each result is readable as soon as its check is done. Not
/// concurrent, a lane runs nothing itself: each check runs when its [`Job`] is read.
pub struct Lane<'scope> {
    concurrent: bool,
    /// Each check, sending its result; `false` when it panicked (the lane stops there).
    tasks: Vec<Box<dyn FnOnce() -> bool + Send + 'scope>>,
}

impl<'scope> Lane<'scope> {
    /// An empty lane (`concurrent`: whether [`start`](Self::start) gives it a thread).
    pub fn new(concurrent: bool) -> Self {
        Lane {
            concurrent,
            tasks: Vec::new(),
        }
    }

    /// Queue `work` after the lane's earlier checks.
    pub fn add<T: Send + 'scope>(
        &mut self,
        work: impl Fn() -> T + Send + Sync + 'scope,
    ) -> Job<'scope, T> {
        let work: Work<'scope, T> = Arc::new(work);
        if !self.concurrent {
            return Job::Later(work);
        }
        let (tx, rx) = channel();
        let theirs = Arc::clone(&work);
        self.tasks.push(Box::new(move || {
            let result = std::panic::catch_unwind(AssertUnwindSafe(|| theirs()));
            let ok = result.is_ok();
            // A reader that is gone no longer wants the result.
            let _ = tx.send(result);
            ok
        }));
        Job::Queued(rx, work)
    }

    /// Start the lane's thread (named `name`). A thread that cannot be spawned leaves
    /// every check to its reader (each [`Job::get`] runs it).
    pub fn start<'env>(self, scope: &'scope Scope<'scope, 'env>, name: &str) {
        if self.tasks.is_empty() {
            return;
        }
        let tasks = self.tasks;
        let pool_name = name.to_string();
        let _ = std::thread::Builder::new()
            .name(name.into())
            .stack_size(LANE_STACK_BYTES)
            .spawn_scoped(scope, move || {
                let run = move || {
                    for task in tasks {
                        let ok = task();
                        // What the check freed goes back to the system, not on top of the
                        // checks still running (`memory::give_back_freed`).
                        crate::memory::give_back_freed();
                        if !ok {
                            break;
                        }
                    }
                    // The lane's backend goes with its checks (not with its thread).
                    #[cfg(feature = "occt")]
                    {
                        crate::release_check_backend();
                        crate::memory::give_back_freed();
                    }
                };
                match lane_pool(&pool_name) {
                    Some(pool) => pool.install(run),
                    None => run(),
                }
            });
    }
}

/// Lower the check view `view` on this thread's check backend BEFORE the lanes start, when
/// they will run (`lanes`) and the persistent geometry cache is on. Every lane lowers the
/// check view first; side by side they would build the same geometry three times over,
/// sharing the cores. Lowered here alone, it has every worker of the parallel lowering
/// (`datum_core::geom::parallel`) to itself and leaves its costly results in the cache, so
/// each lane then lowers the view from the cache — and this thread's own check finds it in
/// its backend's lowering memo. Nothing is read from the result: the checks lower the view
/// themselves, at their place, and get what they always get (a lowering is a deterministic
/// function of the design; the cache and the memo serve exactly what a build makes). A
/// lowering that fails or panics here leaves this thread a fresh backend, and the check that
/// lowers the view next reports it in its place.
#[cfg(feature = "occt")]
pub fn lower_check_view_ahead(lanes: bool, view: &datum_core::ir::Design) {
    use datum_core::geom::GeometryBackend;
    if !lanes {
        return;
    }
    let t = datum_core::profile::Stamp::now();
    let lowered = std::panic::catch_unwind(AssertUnwindSafe(|| {
        crate::with_check_backend(|backend| {
            backend.geom_cache_enabled().then(|| {
                datum_core::geom::lower_with_placements_with_warnings(view, backend).is_ok()
            })
        })
    }));
    match lowered {
        Ok(Some(true)) => {
            datum_core::ride_assembly::note("assembly: the check view lowered ahead", t);
        }
        Ok(None) => {}
        Ok(Some(false)) | Err(_) => crate::release_check_backend(),
    }
}

/// Without the kernel there is nothing to lower ahead.
#[cfg(not(feature = "occt"))]
pub fn lower_check_view_ahead(_lanes: bool, _view: &datum_core::ir::Design) {}

/// A lane's own rayon pool: as many threads as the global pool (so `RAYON_NUM_THREADS`
/// bounds it too), each with a lane's stack. A lane's parallel batches run there, never
/// queued behind another lane's: rayon's workers take a job injected from outside their pool
/// only once no worker has any stealable work left, so a lane sharing the global pool with
/// the motion sweep's pairs would wait for them between every batch. The lane's checks run
/// on one of its workers (the CHECK_BACKEND of that thread). `None` (no pool could be
/// built): the lane runs on its own thread, its batches on the global pool — the same
/// results.
pub fn lane_pool(name: &str) -> Option<rayon::ThreadPool> {
    let name = name.to_string();
    rayon::ThreadPoolBuilder::new()
        .num_threads(rayon::current_num_threads())
        .stack_size(LANE_STACK_BYTES)
        .thread_name(move |i| format!("{name}-{i}"))
        .build()
        .ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_switch_reads_explicit_offs_only() {
        assert!(concurrent_from(None));
        assert!(concurrent_from(Some("on")));
        assert!(concurrent_from(Some("1")));
        for off in ["off", "0", "false", "no", " OFF ", "No"] {
            assert!(!concurrent_from(Some(off)), "{off}");
        }
    }

    // Value: protects=the lanes `datum assembly` runs: none in sequence, the asked count
    // (clamped to the three lanes, an unreadable count the least memory: none) or the memory
    // bound, given up springs first, then the collision check, the insertion search last;
    // fails_when=an explicit count is ignored or the memory bound is read when a count is
    // given, a count over three or a bad one starts lanes it should not, or the order of the
    // lanes changes; why_new=the lanes ran unconditionally before; seam=`plan_from`;
    // no_claim=the memory bound itself (`memory::lanes_that_fit`).
    #[test]
    fn the_plan_takes_the_asked_lanes_else_what_the_memory_holds() {
        let all = Plan {
            insertion: true,
            collision: true,
            springs: true,
        };
        let never = || -> usize { panic!("the memory is not read for an explicit count") };
        assert_eq!(plan_from(false, None, never), Plan::default());
        assert_eq!(plan_from(false, Some("3"), never), Plan::default());
        assert_eq!(plan_from(true, Some("3"), never), all);
        assert_eq!(plan_from(true, Some(" 7 "), never), all);
        assert_eq!(plan_from(true, Some("0"), never), Plan::default());
        assert_eq!(plan_from(true, Some("lots"), never), Plan::default());
        assert_eq!(plan_from(true, Some("-1"), never), Plan::default());
        assert_eq!(plan_from(true, None, || 3), all);
        assert_eq!(plan_from(true, Some("auto"), || 9), all);
        assert_eq!(plan_from(true, Some(""), || 0), Plan::default());
        assert_eq!(
            plan_from(true, None, || 1),
            Plan {
                insertion: true,
                ..Plan::default()
            }
        );
        let two = plan_from(true, Some("2"), never);
        assert_eq!(
            two,
            Plan {
                insertion: true,
                collision: true,
                springs: false
            }
        );
        assert!(two.checks_on_lanes());
        for n in 0..=LANES {
            assert_eq!(Plan::first(n).lanes(), n);
            assert_eq!(Plan::first(n).checks_on_lanes(), n > 0);
        }
    }

    /// Both modes give every job its own result, whatever the lanes and the reading
    /// order; not concurrent, every job runs on the reading thread, when it is read.
    #[test]
    fn jobs_return_their_results_in_both_modes() {
        for concurrent in [false, true] {
            let main = std::thread::current().id();
            let got = std::thread::scope(|scope| {
                let mut lanes = [Lane::new(concurrent), Lane::new(concurrent)];
                let jobs: Vec<Job<'_, (u64, bool)>> = (1..=6u64)
                    .map(|n| {
                        lanes[(n % 2) as usize]
                            .add(move || ((1..=n).product(), std::thread::current().id() == main))
                    })
                    .collect();
                for (i, lane) in lanes.into_iter().enumerate() {
                    lane.start(scope, &format!("test-lane-{i}"));
                }
                let mut out: Vec<(u64, bool)> = jobs.into_iter().rev().map(Job::get).collect();
                out.reverse();
                out
            });
            let products: Vec<u64> = got.iter().map(|g| g.0).collect();
            assert_eq!(products, vec![1, 2, 6, 24, 120, 720]);
            assert!(
                got.iter().all(|g| g.1 == !concurrent),
                "{concurrent}: {got:?}"
            );
        }
        assert_eq!(Job::<u8>::Ready(7).get(), 7);
    }

    /// A lane's checks run in their order, one at a time, on one thread.
    #[test]
    fn a_lane_runs_its_checks_in_order_on_one_thread() {
        let log = std::sync::Mutex::new(Vec::new());
        std::thread::scope(|scope| {
            let mut lane = Lane::new(true);
            let log = &log;
            let jobs: Vec<Job<'_, std::thread::ThreadId>> = (0..4)
                .map(|i| {
                    lane.add(move || {
                        log.lock().unwrap_or_else(|e| e.into_inner()).push(i);
                        std::thread::current().id()
                    })
                })
                .collect();
            lane.start(scope, "test-lane");
            let threads: Vec<_> = jobs.into_iter().map(Job::get).collect();
            assert!(threads.windows(2).all(|w| w[0] == w[1]));
            assert_ne!(threads[0], std::thread::current().id());
        });
        assert_eq!(
            log.into_inner().unwrap_or_else(|e| e.into_inner()),
            vec![0, 1, 2, 3]
        );
    }

    /// A job whose lane never started runs on the reader.
    #[test]
    fn a_lane_that_is_never_started_leaves_its_checks_to_the_reader() {
        let mut lane = Lane::new(true);
        let job = lane.add(|| 41 + 1);
        drop(lane);
        assert_eq!(job.get(), 42);
    }

    #[test]
    fn a_panic_in_a_job_reaches_the_reader() {
        let caught = std::panic::catch_unwind(|| {
            std::thread::scope(|scope| {
                let mut lane = Lane::new(true);
                let job: Job<'_, u8> = lane.add(|| panic!("boom"));
                lane.start(scope, "test-panic");
                job.get()
            })
        });
        assert!(caught.is_err());
    }
}
