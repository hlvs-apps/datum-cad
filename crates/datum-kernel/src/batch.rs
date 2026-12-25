//! Many pieces of independent work on several threads.

use occt_parallel::work;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::OnceLock;

/// The stack of a worker: that of the thread datum compiles on (virtual memory, committed as it is
/// touched).
const WORKER_STACK_BYTES: usize = 256 * 1024 * 1024;

/// `make(k)` for each of the `costs`, the dearest first, on up to `threads` threads with this one among
/// them; the results in order. So the result does not depend on the threads as long as `make(k)` reads
/// nothing that another one writes. `make` catches the kernel itself
/// ([`message`](crate::error::message)), so that one failure is not that of the others: a panic of
/// `make` is one of the whole batch.
pub(crate) fn side_by_side<T: Send + Sync>(
    costs: &[usize],
    threads: usize,
    make: impl Fn(usize) -> T + Sync,
) -> Vec<T> {
    let mut order: Vec<usize> = (0..costs.len()).collect();
    order.sort_by_key(|&k| std::cmp::Reverse(costs[k]));
    let made: Vec<OnceLock<T>> = costs.iter().map(|_| OnceLock::new()).collect();
    let next = AtomicUsize::new(0);
    let work = || {
        while let Some(&k) = order.get(next.fetch_add(1, Ordering::Relaxed)) {
            work::tick();
            let _ = made[k].set(make(k));
        }
    };
    std::thread::scope(|scope| {
        for _ in 1..threads.min(costs.len()) {
            work::tick();
            // A thread that cannot be started leaves its share to the others.
            let _ = std::thread::Builder::new()
                .name("datum-kernel".into())
                .stack_size(WORKER_STACK_BYTES)
                .spawn_scoped(scope, work);
        }
        work();
    });
    // (All of them are there: the scope would have panicked with the thread that left one out.)
    made.into_iter().filter_map(OnceLock::into_inner).collect()
}

#[cfg(test)]
mod tests {
    use super::side_by_side;

    #[test]
    fn results_come_in_order_whatever_the_costs_and_threads() {
        for threads in [0, 1, 4, 99] {
            let made = side_by_side(&[3, 1, 7, 1], threads, |k| k * 10);
            assert_eq!(made, [0, 10, 20, 30]);
        }
        assert!(side_by_side(&[], 4, |k| k).is_empty());
    }
}
