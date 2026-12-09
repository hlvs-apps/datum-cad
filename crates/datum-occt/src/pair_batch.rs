//! Batched pair queries ([`GeometryBackend::pair_queries_until`]): many INDEPENDENT kernel
//! queries answered CONCURRENTLY on one context, in input order.
//!
//! Every query is one call of the shim's `OcctCtx::pair_query`, a `const` method: it places
//! its operands exactly as `locate` does (a location on the shared shape, nothing pushed)
//! and measures them with the bodies of `distance` / `separation` / `common_volume`, so its
//! answer is the serial calls' answer bit for bit ([`pair_query_serial`]). It only READS
//! the arena and the shapes' shared TShapes: OCCT's distance, classifiers, box and mass
//! properties read them, and every boolean of `common_volume` is non-destructive and
//! single-threaded — it copies what it would modify (the trust model of the geometry cache
//! and the memo, which hand the same TShapes to later operations). Nothing in a query
//! meshes: BRepMesh writes triangulations into shared faces and never runs here.
//!
//! The answers are DETERMINISTIC whatever the thread count or schedule: each query is
//! computed whole by one thread from the same inputs, and the answers are stored at their
//! query's index. BRepExtrema's own parallel distance cuts its work by the size of OCCT's
//! default thread pool (a constant of the process), never by which threads are free.
//!
//! [`GeometryBackend::pair_queries_until`]: datum_core::geom::GeometryBackend::pair_queries_until
//! [`pair_query_serial`]: datum_core::geom::pair_query_serial

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::OnceLock;

use datum_core::geom::{GeometryError, PairAnswer, PairMeasure, PairQuery};

use super::ffi;

/// The stack of a kernel worker: the compile thread's (`datum-cli`'s `COMPILE_STACK_BYTES`),
/// where every kernel call ran before — a deep kernel recursion must not find a smaller
/// stack on a worker. Virtual memory: pages are committed only as they are touched.
const WORKER_STACK_BYTES: usize = 256 * 1024 * 1024;

/// The pool the batches run on: as many threads as rayon's global pool (so
/// `RAYON_NUM_THREADS` bounds it too), each with a [`WORKER_STACK_BYTES`] stack. `None`
/// when it cannot be built: the batches then run on the calling thread, one query after
/// the other (the same answers).
fn pool() -> Option<&'static rayon::ThreadPool> {
    static POOL: OnceLock<Option<rayon::ThreadPool>> = OnceLock::new();
    POOL.get_or_init(|| {
        rayon::ThreadPoolBuilder::new()
            .num_threads(rayon::current_num_threads())
            .stack_size(WORKER_STACK_BYTES)
            .thread_name(|i| format!("datum-kernel-{i}"))
            .build()
            .ok()
    })
    .as_ref()
}

/// The context, shared READ-ONLY by the workers of one batch.
struct Shared<'a>(&'a ffi::OcctCtx);

// SAFETY: the workers call nothing through it but `pair_query`, a `const` method that
// reads the arena (`at`) and runs read-only kernel queries and non-destructive,
// single-threaded booleans on the shapes (see the module docs and `shim.h`). The batch
// borrows the backend mutably for its whole run ([`answer_until`] is only reached through
// `&mut OcctBackend`), so nothing pushes, truncates or meshes on the context meanwhile.
unsafe impl Sync for Shared<'_> {}

impl Shared<'_> {
    /// The answer to one query (never panics: every kernel failure is its message).
    fn answer(&self, q: &PairQuery) -> PairAnswer {
        let mut place = [0.0f64; 16];
        for (k, at) in [q.a_at, q.b_at].into_iter().enumerate() {
            if let Some(p) = at {
                place[8 * k..8 * k + 8].copy_from_slice(&[
                    1.0, p.axis[0], p.axis[1], p.axis[2], p.angle, p.trans[0], p.trans[1],
                    p.trans[2],
                ]);
            }
        }
        let (measure, apart_above) = match q.measure {
            PairMeasure::Distance => (0, 0.0),
            PairMeasure::Separation => (1, 0.0),
            PairMeasure::CommonVolume => (2, 0.0),
            PairMeasure::SeparationThenCommon { apart_above } => (3, apart_above),
        };
        let raw = self
            .0
            .pair_query(q.a.0, q.b.0, &place, measure, apart_above);
        PairAnswer {
            first: if raw.first_ok {
                Ok(raw.first)
            } else {
                Err(GeometryError::new(raw.first_error))
            },
            then: match raw.then_state {
                0 => None,
                1 => Some(Ok(raw.then)),
                _ => Some(Err(GeometryError::new(raw.then_error))),
            },
        }
    }
}

/// Answer `queries` on `ctx` concurrently (see [`GeometryBackend::pair_queries_until`]):
/// the workers take the queries IN ORDER from a shared counter, so the earliest ones are
/// measured first; once an answer satisfies `stop`, no query after the earliest such one is
/// started (the answers after it may be `None`). Every query up to that one is answered:
/// a query is skipped only when a smaller index already stopped, so the first stopping
/// query — and everything before it — is always measured.
///
/// [`GeometryBackend::pair_queries_until`]: datum_core::geom::GeometryBackend::pair_queries_until
pub(crate) fn answer_until(
    ctx: &cxx::UniquePtr<ffi::OcctCtx>,
    queries: &[PairQuery],
    stop: &(dyn Fn(&PairAnswer) -> bool + Sync),
) -> Vec<Option<PairAnswer>> {
    let Some(ctx) = ctx.as_ref() else {
        let gone = || PairAnswer {
            first: Err(GeometryError::new("the OCCT context is gone")),
            then: None,
        };
        return queries.iter().map(|_| Some(gone())).collect();
    };
    let shared = Shared(ctx);
    let n = queries.len();
    let slots: Vec<OnceLock<PairAnswer>> = (0..n).map(|_| OnceLock::new()).collect();
    let next = AtomicUsize::new(0);
    let first_stop = AtomicUsize::new(usize::MAX);
    let work = || loop {
        let i = next.fetch_add(1, Ordering::Relaxed);
        if i >= n || i > first_stop.load(Ordering::Relaxed) {
            break;
        }
        let a = shared.answer(&queries[i]);
        if stop(&a) {
            first_stop.fetch_min(i, Ordering::Relaxed);
        }
        let _ = slots[i].set(a);
    };
    match pool() {
        Some(pool) if n > 1 && pool.current_num_threads() > 1 => {
            let workers = pool.current_num_threads().min(n);
            pool.scope(|s| {
                for _ in 0..workers {
                    s.spawn(|_| work());
                }
            });
        }
        _ => work(),
    }
    slots.into_iter().map(OnceLock::into_inner).collect()
}
