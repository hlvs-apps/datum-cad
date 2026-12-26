// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The work limit: no operation of the kernel runs for ever. Not in OCCT.
//!
//! Work is counted, not time, so the same input gives the same answer on every computer. Loops and evaluations call
//! [`tick`]. Who starts an operation runs it in [`limited`]. Work beyond the limit ends it by a panic whose payload is
//! [`TooMuchWork`]; it unwinds to `limited`, which returns it as an error. Without `limited` nothing is refused.
//!
//! With `OCCT_WHERE` in the environment the place where an operation is stopped is written to stderr.
//!
//! The answer does not depend on the number of threads either:
//!
//! * The count belongs to a thread, there is nothing that threads share. An item of a parallel loop starts with the count
//!   the loop started with, as if it were the only item. At the end of the loop the work of all items is added up in their
//!   order. So the operation is stopped at the same item as on one thread, and work that one thread would not have done
//!   is not counted.
//! * Items tell each other what they have done. One that would be over the limit together with those before it is
//!   stopped at once, not only at the join: the items of a loop together take about the memory of one operation, not each
//!   of them. On one thread it would have been stopped as well.
//! * What is kept for later (a cache of a thread, a value behind a `OnceLock`) is made by whoever needs it first, and with
//!   threads that is somebody else each time. So it is made in [`aside`]: with a count of its own and the same limit.

use std::any::Any;
use std::cell::{Cell, RefCell};
use std::panic::{catch_unwind, resume_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering::Relaxed};
use std::sync::Arc;

/// The payload of the panic that ends an operation, and the error of [`limited`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TooMuchWork {
    pub limit: u64,
}

impl std::fmt::Display for TooMuchWork {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "stopped after {} steps of work", self.limit)
    }
}

impl std::error::Error for TooMuchWork {}

/// The payload of the panic that ends an item of a parallel loop nobody waits for any more: an earlier one has failed.
struct Abandoned;

/// After so many ticks a thread looks up: is its item still wanted?
const LOOK: i64 = 1 << 14;
/// The limit when nobody has set one.
const NONE: i64 = i64::MAX;
/// The largest single table in bytes, whatever the limit of work is: see [`room`].
const LARGEST_TABLE: usize = 1 << 30;

thread_local! {
    /// Ticks until the thread looks up.
    static SOON: Cell<i64> = const { Cell::new(LOOK) };
    /// Ticks that are left after those.
    static LATER: Cell<i64> = const { Cell::new(NONE - LOOK) };
    static LIMIT: Cell<i64> = const { Cell::new(NONE) };
    /// The item of a parallel loop that the thread is running.
    static ITEM: RefCell<Option<Item>> = const { RefCell::new(None) };
    /// The work of the item that the others have been told of. Below 0 while the thread counts something else.
    static TOLD: Cell<i64> = const { Cell::new(-1) };
}

/// One step of work: about what a point on a curve costs, or the step of a loop that does little (20 to 100 ns).
#[inline(always)]
pub fn tick() {
    count(1);
}

/// Several steps of work at once.
#[inline(always)]
pub fn ticks(n: usize) {
    count(i64::try_from(n).unwrap_or(NONE));
}

#[inline(always)]
fn count(n: i64) {
    // (Both are positive or 0, so this cannot go over the end of the numbers.)
    let left = SOON.get() - n;
    SOON.set(left);
    if left < 0 {
        look_up();
    }
}

#[cold]
#[inline(never)]
fn look_up() {
    let left = SOON.get() + LATER.get();
    if std::thread::panicking() {
        // Something is being dropped. A second panic would end the program.
        SOON.set(LOOK);
        return;
    }
    if left < 0 {
        SOON.set(0);
        LATER.set(0);
        if std::env::var_os("OCCT_WHERE").is_some() {
            eprintln!("{}", std::backtrace::Backtrace::force_capture());
        }
        // No hook is called: this is no fault of the kernel.
        resume_unwind(Box::new(TooMuchWork { limit: LIMIT.get() as u64 }));
    }
    SOON.set(left.min(LOOK));
    LATER.set(left - left.min(LOOK));
    ITEM.with_borrow(|item| {
        let Some(item) = item else { return };
        if item.is_abandoned() {
            resume_unwind(Box::new(Abandoned));
        }
        let told = TOLD.get();
        if told < 0 {
            return;
        }
        let used = used() as i64;
        let own = used - item.items.base;
        item.items.tell(item.index, own - told);
        TOLD.set(own);
        if used.saturating_add(item.items.before(item.index)) > item.items.limit {
            // The work up to this item is more than may be done, whatever it still does.
            SOON.set(0);
            LATER.set(0);
            resume_unwind(Box::new(TooMuchWork { limit: item.items.limit as u64 }));
        }
    });
}

/// Room for `n` things of the type `T`, where `n` comes out of a file or of a ratio of lengths. It counts as work, and a
/// table of more than a gigabyte is too much whatever the limit is. A negative number gives 0.
pub fn room<T>(n: impl TryInto<i64>) -> usize {
    let n = n.try_into().unwrap_or(i64::MAX).max(0) as usize;
    let bytes = n.saturating_mul(size_of::<T>().max(1));
    if bytes > LARGEST_TABLE {
        resume_unwind(Box::new(TooMuchWork { limit: LIMIT.get() as u64 }));
    }
    ticks(bytes / 256);
    n
}

/// The work of the thread's operation up to now.
pub fn used() -> u64 {
    (LIMIT.get() - LATER.get() - SOON.get()) as u64
}

/// The operation may do so much more: for one that learns the size of its operands on the way.
pub fn allow(more: u64) {
    let more = i64::try_from(more).unwrap_or(NONE).min(NONE - LIMIT.get());
    LIMIT.set(LIMIT.get() + more);
    LATER.set(LATER.get() + more);
}

/// What the thread has counted, for a while in which it counts something else. Put back even when that panics.
struct Before {
    soon: i64,
    later: i64,
    limit: i64,
    told: i64,
}

impl Before {
    fn start(limit: i64, used: i64) -> Self {
        let left = limit - used;
        Before {
            soon: SOON.replace(left.min(LOOK)),
            later: LATER.replace(left - left.min(LOOK)),
            limit: LIMIT.replace(limit),
            told: TOLD.replace(-1),
        }
    }
}

impl Drop for Before {
    fn drop(&mut self) {
        SOON.set(self.soon);
        LATER.set(self.later);
        LIMIT.set(self.limit);
        TOLD.set(self.told);
    }
}

/// Runs an operation that may do `limit` steps of work. Any other panic goes on to the caller.
///
/// Inside another operation it counts for that one, too, once it is done.
pub fn limited<R>(limit: u64, work: impl FnOnce() -> R) -> Result<R, TooMuchWork> {
    let (done, used) = {
        let _before = Before::start(i64::try_from(limit).unwrap_or(NONE), 0);
        let done = catch_unwind(AssertUnwindSafe(work));
        (done, used())
    };
    count(used as i64);
    done.map_err(|panic| match panic.downcast::<TooMuchWork>() {
        Ok(too_much) => *too_much,
        Err(other) => resume_unwind(other),
    })
}

/// Makes something that is kept for later and that other items or other threads use as well: a cache. Its work does not
/// count for the one that happened to need it first, but it has the same limit. Whoever looks into the cache calls
/// [`tick`], whether or not there is something in it.
pub fn aside<R>(work: impl FnOnce() -> R) -> R {
    let _before = Before::start(LIMIT.get(), 0);
    work()
}

/// What [`aside`] does, for work that is not in one function.
pub struct Aside(#[allow(dead_code)] Before);

impl Aside {
    pub fn begin() -> Self {
        Aside(Before::start(LIMIT.get(), 0))
    }
}

/// The items of one parallel loop, as far as they may be abandoned.
pub(crate) struct Items {
    limit: i64,
    /// What the calling thread had counted at the beginning.
    base: i64,
    /// The first item that failed. Those behind it are not wanted any more, those before it are.
    failed: AtomicUsize,
    /// What the items have told of their work, as a Fenwick tree: the sum of those before one is found in a few steps.
    told: Box<[AtomicU64]>,
    outer: Option<Item>,
}

#[derive(Clone)]
struct Item {
    items: Arc<Items>,
    index: usize,
}

impl Item {
    fn is_abandoned(&self) -> bool {
        self.index > self.items.failed.load(Relaxed) || self.items.outer.as_ref().is_some_and(Item::is_abandoned)
    }
}

/// How an item of a parallel loop ended, and its work.
pub(crate) struct Outcome<R> {
    pub(crate) index: usize,
    work: i64,
    done: Result<R, Box<dyn Any + Send>>,
}

impl Items {
    pub(crate) fn new(count: usize) -> Arc<Self> {
        Arc::new(Items {
            limit: LIMIT.get(),
            base: used() as i64,
            failed: AtomicUsize::new(usize::MAX),
            told: (0..count).map(|_| AtomicU64::new(0)).collect(),
            outer: ITEM.with_borrow(Clone::clone),
        })
    }

    /// The item has done `more`.
    fn tell(&self, index: usize, more: i64) {
        let mut at = index + 1;
        while at <= self.told.len() {
            self.told[at - 1].fetch_add(more.max(0) as u64, Relaxed);
            at += at & at.wrapping_neg();
        }
    }

    /// What the items before this one have told: they have done at least so much.
    fn before(&self, index: usize) -> i64 {
        let (mut at, mut sum) = (index, 0u64);
        while at > 0 {
            sum = sum.saturating_add(self.told[at - 1].load(Relaxed));
            at &= at - 1;
        }
        i64::try_from(sum).unwrap_or(NONE)
    }

    /// Runs one item. The second answer says whether the ones behind it are still wanted.
    pub(crate) fn run<R>(self: &Arc<Self>, index: usize, work: impl FnOnce() -> R) -> (Outcome<R>, bool) {
        let before = Before::start(self.limit, self.base);
        let outer = ITEM.replace(Some(Item { items: self.clone(), index }));
        TOLD.set(0);
        let done = catch_unwind(AssertUnwindSafe(work));
        ITEM.set(outer);
        let work = used() as i64 - self.base;
        self.tell(index, work - TOLD.get());
        drop(before);
        if done.is_err() {
            self.failed.fetch_min(index, Relaxed);
        }
        let wanted = done.is_ok();
        (Outcome { index, work, done }, wanted)
    }

    /// The results in the order of the items, or the panic of the first item that failed. Adds up the work.
    pub(crate) fn finish<R>(mut outcomes: Vec<Outcome<R>>) -> Vec<R> {
        outcomes.sort_unstable_by_key(|o| o.index);
        let mut results = Vec::with_capacity(outcomes.len());
        for outcome in outcomes {
            // (An item on one thread would have been stopped in its middle.)
            count(outcome.work.max(0));
            match outcome.done {
                Ok(r) => results.push(r),
                Err(panic) => resume_unwind(panic),
            }
        }
        results
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{map_inside, map_mut, set_threads, threads};

    /// Loops in loops whose items do `work(i, j)` steps, or panic where that is `None`.
    fn operation(limit: u64, outer: usize, inner: usize, work: impl Fn(usize, usize) -> Option<u64> + Sync) -> String {
        let ran = catch_unwind(AssertUnwindSafe(|| {
            limited(limit, || {
                ticks(5);
                map_mut(true, true, &mut vec![(); outer], &mut (), || ticks(77), |_, i, _| {
                    tick();
                    map_inside(true, &mut vec![(); inner], &mut (), || ticks(7), |_, j, _| match work(i, j) {
                        Some(u64::MAX) => loop {
                            tick();
                        },
                        Some(n) => (0..n).for_each(|_| tick()),
                        None => resume_unwind(Box::new(format!("item {i} {j}"))),
                    });
                });
                used()
            })
        }));
        match ran {
            Ok(Ok(used)) => format!("{used} steps"),
            Ok(Err(e)) => e.to_string(),
            Err(panic) => panic.downcast_ref::<String>().cloned().unwrap_or("another panic".into()),
        }
    }

    /// The answer is that of one thread, with any limit, wherever an item fails or never ends.
    #[test]
    fn the_answer_does_not_depend_on_the_threads() {
        let _turn = crate::tests::turn();
        type Work = fn(usize, usize) -> Option<u64>;
        let honest: Work = |i, j| Some((i * 7919 + j * 104729) as u64 % 5000);
        let fails: Work = |i, j| if (i, j) == (5, 3) { None } else { Some((i * 7919 + j * 104729) as u64 % 5000) };
        let hangs: Work = |i, j| match (i, j) {
            (4, 6) => Some(u64::MAX),
            (4, 7) | (9, 0) => None,
            _ => Some(1000),
        };
        let fails_first: Work = |i, j| match (i, j) {
            (4, 6) => None,
            (4, 7) | (6, 0) => Some(u64::MAX),
            _ => Some(1000),
        };
        for (what, work) in [honest, fails, hangs, fails_first].into_iter().enumerate() {
            for limit in [0, 4, 5, 6, 1000, 30_000, 45_999, 100_000, 200_000, 214_317, 300_000] {
                set_threads(1);
                let one = operation(limit, 12, 8, work);
                for n in [2, 3, 24] {
                    set_threads(n);
                    for _ in 0..5 {
                        assert_eq!(operation(limit, 12, 8, work), one, "work {what}, limit {limit}, {n} threads");
                    }
                }
            }
        }
        set_threads(0);
        assert!(threads() > 0);
    }

    /// An item that would be over the limit with what those before it have done does not go on until the join.
    #[test]
    fn items_that_are_too_much_together_are_stopped_at_once() {
        let _turn = crate::tests::turn();
        const LIMIT: u64 = 1_000_000;
        set_threads(2);
        let (first_done, second) = (AtomicUsize::new(0), AtomicUsize::new(0));
        let ran = limited(LIMIT, || {
            map_mut(true, true, &mut [(); 2], &mut (), || (), |_, i, _| {
                if i == 0 {
                    (0..3 * LIMIT / 4).for_each(|_| tick());
                    first_done.store(1, Relaxed);
                } else {
                    while first_done.load(Relaxed) == 0 {
                        std::thread::yield_now();
                    }
                    loop {
                        tick();
                        second.fetch_add(1, Relaxed);
                    }
                }
            });
        });
        set_threads(0);
        assert_eq!(ran, Err(TooMuchWork { limit: LIMIT }));
        assert!(second.load(Relaxed) as u64 <= LIMIT / 4 + 2 * LOOK as u64, "{}", second.load(Relaxed));
    }

    #[test]
    fn work_is_stopped_exactly_at_the_limit() {
        let run = |limit, n| limited(limit, || (0..n).for_each(|_| tick())).map(|_| ());
        for limit in [0, 1, 100, LOOK as u64 - 1, LOOK as u64, LOOK as u64 + 1, 100_000] {
            assert_eq!(run(limit, limit), Ok(()));
            assert_eq!(run(limit, limit + 1), Err(TooMuchWork { limit }));
        }
    }

    #[test]
    fn a_cache_has_a_count_of_its_own() {
        let used = limited(1000, || {
            tick();
            aside(|| ticks(900));
            aside(|| ticks(900));
            allow(500);
            ticks(1400);
            used()
        });
        assert_eq!(used, Ok(1401));
        assert_eq!(limited(1000, || aside(|| ticks(1001))), Err(TooMuchWork { limit: 1000 }));
    }

    #[test]
    fn a_thread_counts_on_after_a_stop() {
        let before = used();
        assert!(limited(10, || ticks(11)).is_err());
        assert!(limited(10, || ticks(usize::MAX)).is_err());
        assert_eq!(used(), before + 20);
        assert_eq!(limited(1000, || (limited(10, || ticks(3)), used())), Ok((Ok(()), 3)));
    }

    #[test]
    fn dropping_does_not_panic_twice() {
        struct Busy;
        impl Drop for Busy {
            fn drop(&mut self) {
                (0..3 * LOOK).for_each(|_| tick());
            }
        }
        let stopped = limited(100, || {
            let _busy = Busy;
            ticks(101);
        });
        assert_eq!(stopped, Err(TooMuchWork { limit: 100 }));
    }

    #[test]
    fn a_table_has_a_largest_size() {
        assert_eq!(limited(1 << 30, || room::<f64>(1000)), Ok(1000));
        assert_eq!(limited(1 << 30, || room::<f64>(-3)), Ok(0));
        assert!(limited(1 << 30, || room::<f64>(1u64 << 40)).is_err());
        assert!(limited(1 << 30, || room::<f64>(u64::MAX)).is_err());
        assert!(limited(100, || room::<f64>(100_000)).is_err());
    }
}
