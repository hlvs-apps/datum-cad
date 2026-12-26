//! Errors of the bridge, and the one place where the kernel is caught.

use std::any::Any;
use std::cell::Cell;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};
use std::sync::{Once, OnceLock};

use occt_parallel::work;

/// A failed call. [`Exception::what`] is its message, as with `cxx::Exception`.
#[derive(Clone, Debug)]
pub struct Exception(String);

impl Exception {
    pub fn what(&self) -> &str {
        &self.0
    }
}

/// What a function of the bridge returns.
pub type Result<T> = std::result::Result<T, Exception>;

/// What the inside of a function of the bridge returns. `?` works on the errors of the kernel.
pub(crate) type Answer<T> = std::result::Result<T, Failure>;

/// Why a call failed.
#[derive(Debug)]
pub(crate) enum Failure {
    /// In datum's words, without the name of the operation. Made by [`fail!`](crate::error::fail).
    Said(String),
    /// The same with the code datum shows for it (`E0483`).
    Coded(&'static str, String),
    /// All of the message, with its code if it has one, without the operation: what a file or a shape holds is
    /// the same for whoever asks. Made by `fail!(whole ...)`.
    Whole(String),
    /// In the kernel's words: an error it returned, or its panic.
    Kernel(String),
}

/// Every error of the kernel. (`Failure` is no `std::error::Error` itself, or this would clash with
/// `impl From<T> for T`.)
impl<E: std::error::Error> From<E> for Failure {
    fn from(e: E) -> Failure {
        Failure::Kernel(e.to_string())
    }
}

impl Failure {
    /// The same without its code. E0417 is for a solid that somebody wanted: who only asks how much two solids share gets
    /// no answer, which is no fault of a solid.
    pub(crate) fn without_code(self) -> Failure {
        match self {
            Failure::Coded(_, what) => Failure::Said(what),
            other => other,
        }
    }

    /// The message of a failure of `op`. The code comes first: `datum-occt` looks for it there.
    pub(crate) fn told(self, op: &str) -> String {
        match self {
            Failure::Said(what) => format!("{op}: {what}"),
            Failure::Coded(code, what) => format!("{code}: {op}: {what}"),
            Failure::Whole(what) => what,
            Failure::Kernel(what) => format!("the kernel, {op}: {what}"),
        }
    }
}

/// Returns a [`Failure::Said`]: `fail!("the radius must be positive")`, or a [`Failure::Coded`]:
/// `fail!(code "E0483", "no edge lies in the region")`, or a [`Failure::Whole`]:
/// `fail!(whole "E0511: an edge has no 3D curve")`.
macro_rules! fail {
    (whole $($what:tt)+) => {
        return Err($crate::error::Failure::Whole(format!($($what)+)))
    };
    (code $code:literal, $($what:tt)+) => {
        return Err($crate::error::Failure::Coded($code, format!($($what)+)))
    };
    ($($what:tt)+) => {
        return Err($crate::error::Failure::Said(format!($($what)+)))
    };
}
pub(crate) use fail;

/// Runs the function `op` of the bridge. Every call into the kernel goes through here, so a panic of
/// the kernel ends as an error of the operation that ran into it.
///
/// The work may have changed the context before it panicked. So whoever writes to the context does it
/// last, when the kernel is done.
pub(crate) fn called<T>(op: &str, work: impl FnOnce() -> Answer<T>) -> Result<T> {
    message(op, work).map_err(Exception)
}

/// [`called`] for a batch, which gives back messages.
pub(crate) fn message<T>(
    op: &str,
    work: impl FnOnce() -> Answer<T>,
) -> std::result::Result<T, String> {
    let mut used = 0;
    let limited = || {
        work::limited(LIMIT.load(Relaxed), || {
            let done = work();
            used = work::used();
            done
        })
    };
    let done = quietly(|| catch_unwind(AssertUnwindSafe(limited)));
    if is_logged() {
        eprintln!("work {op} {used}");
    }
    match done {
        Ok(Ok(done)) => done,
        Ok(Err(stopped)) => Err(too_much(stopped)),
        Err(panic) => Err(Failure::Kernel(said_by(panic.as_ref()))),
    }
    .map_err(|failure| failure.told(op))
}

/// The steps of work (`occt_parallel::work`) that every operation may do. A step takes 30 to 90 ns, so this is about a
/// minute. The largest one of the examples and of the tests needs a twentieth of what it may do with [`allow_for`].
const STEPS: u64 = 1_000_000_000;
/// And what it may do more for each face and each edge of a shape it takes.
const STEPS_PER_PIECE: u64 = 1_000_000;
static LIMIT: AtomicU64 = AtomicU64::new(STEPS);
static PER_PIECE: AtomicU64 = AtomicU64::new(STEPS_PER_PIECE);

/// For the tests: every operation of the process may do `steps` of work, and `per_piece` more for each face and edge.
pub(crate) fn set_limit(steps: u64, per_piece: u64) {
    LIMIT.store(steps, Relaxed);
    PER_PIECE.store(per_piece, Relaxed);
}

/// The operation takes a shape of so many faces and edges, so it may work longer.
pub(crate) fn allow_for(pieces: usize) {
    work::allow(pieces as u64 * PER_PIECE.load(Relaxed));
}

/// The operation reads a file of so many bytes. (An edge takes some 500 bytes in a STEP file.)
pub(crate) fn allow_for_bytes(bytes: usize) {
    work::allow(bytes as u64 * (PER_PIECE.load(Relaxed) / 500));
}

fn too_much(stopped: work::TooMuchWork) -> Failure {
    let steps = stopped.limit / 1_000_000;
    Failure::Coded(
        "E0519",
        format!(
            "the geometry kernel was stopped: it had not finished after {steps} million steps of work, many times what \
             a shape of this size takes. Surfaces that nearly touch, nearly coincide or meet in a very flat angle can do \
             this: move or turn one body a little (0.01 mm), change the radius a little, or split the shape"
        ),
    )
}

/// With `OCCT_WORK` in the environment every operation writes its steps of work to stderr.
fn is_logged() -> bool {
    static LOGGED: OnceLock<bool> = OnceLock::new();
    *LOGGED.get_or_init(|| std::env::var_os("OCCT_WORK").is_some())
}

thread_local! {
    /// Set while the thread works for a function of the bridge.
    static INSIDE: Cell<bool> = const { Cell::new(false) };
}

/// Runs `work`, whose panics are caught, without Rust's own message about them on stderr.
///
/// Whatever hook the process has for panics stays in place behind this one, and gets every other panic as before: those
/// of other threads, and those of this thread outside of the kernel.
fn quietly<T>(work: impl FnOnce() -> T) -> T {
    static HOOK: Once = Once::new();
    // (Nobody may change the hook while the thread is panicking.)
    if !std::thread::panicking() {
        HOOK.call_once(|| {
            let others = std::panic::take_hook();
            std::panic::set_hook(Box::new(move |panic| {
                // (Gone when the thread is about to end: then nothing of the kernel runs in it.)
                let inside = INSIDE.try_with(Cell::get).unwrap_or(false);
                if !inside && !occt_parallel::is_running_items() {
                    others(panic);
                }
            }));
        });
    }
    struct Back(bool);
    impl Drop for Back {
        fn drop(&mut self) {
            INSIDE.set(self.0);
        }
    }
    let _back = Back(INSIDE.replace(true));
    work()
}

fn said_by(panic: &(dyn Any + Send)) -> String {
    let what = (panic.downcast_ref::<&str>().copied())
        .or_else(|| panic.downcast_ref::<String>().map(String::as_str));
    match what {
        Some(what) => format!("a panic: {what}"),
        None => "a panic".to_string(),
    }
}

/// The body of a function that is declared but not written.
pub(crate) fn not_yet<T>(op: &str) -> Result<T> {
    called(op, || fail!("not yet written for the Rust kernel"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_failure_names_its_operation_and_a_code_comes_first() {
        let what = |work: fn() -> Answer<()>| called("cut", work).unwrap_err().what().to_string();
        assert_eq!(what(|| fail!("no {}", "tool")), "cut: no tool");
        assert_eq!(what(|| fail!(code "E0417", "wrong")), "E0417: cut: wrong");
        assert_eq!(what(|| fail!(whole "E0511: no curve")), "E0511: no curve");
        let kernel = what(|| Err(std::io::Error::other("lost").into()));
        assert_eq!(kernel, "the kernel, cut: lost");
    }

    #[test]
    fn a_panic_is_an_error() {
        let e = called::<()>("cut", || panic!("index {}", 7)).unwrap_err();
        assert_eq!(e.what(), "the kernel, cut: a panic: index 7");
    }

    /// Panics inside a call of the bridge, on this thread and on those of the kernel, and outside of one.
    #[test]
    #[ignore = "started by nobody_hears_of_a_caught_panic, which reads what it writes to stderr"]
    fn panics_here_and_there() {
        let in_a_loop = || {
            let one = |_: &mut (), i: usize, _: &mut u8| {
                std::thread::sleep(std::time::Duration::from_millis(5));
                assert!(i != 60, "inside, in a loop");
            };
            occt_parallel::map_mut(true, true, &mut [0u8; 64], &mut (), || (), one);
            Ok(())
        };
        let what = |e: Exception| e.what().to_string();
        assert!(called("cut", in_a_loop)
            .map_err(what)
            .unwrap_err()
            .contains("in a loop"));
        assert!(called::<()>("cut", || panic!("inside, alone")).is_err());
        // A call within a call does not end the silence of the outer one.
        let nested = called::<()>("cut", || {
            called::<()>("fuse", || panic!("inside, twice")).unwrap_err();
            panic!("inside, afterwards")
        });
        assert!(nested.is_err());
        assert!(catch_unwind(|| panic!("outside, here")).is_err());
        let there = std::thread::spawn(|| panic!("outside, there")).join();
        assert!(there.is_err());
    }

    #[test]
    fn nobody_hears_of_a_caught_panic() {
        let test = std::env::current_exe().expect("this test");
        let name = "error::tests::panics_here_and_there";
        let child = std::process::Command::new(test)
            .args(["--ignored", "--exact", name, "--nocapture"])
            .output()
            .expect("another process");
        let said = String::from_utf8_lossy(&child.stderr);
        assert!(child.status.success(), "{said}");
        assert!(!said.contains("inside"), "{said}");
        for heard in ["outside, here", "outside, there"] {
            assert_eq!(said.matches(heard).count(), 1, "{said}");
        }
    }
}
