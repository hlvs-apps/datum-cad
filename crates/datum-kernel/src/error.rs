//! Errors of the bridge, and the one place where the kernel is caught.

use std::any::Any;
use std::panic::{catch_unwind, AssertUnwindSafe};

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
    /// The same with the code datum shows for it (`E0483`). (No function has one yet.)
    #[allow(dead_code)]
    Coded(&'static str, String),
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
    /// The message of a failure of `op`. The code comes first: `datum-occt` looks for it there.
    fn told(self, op: &str) -> String {
        match self {
            Failure::Said(what) => format!("{op}: {what}"),
            Failure::Coded(code, what) => format!("{code}: {op}: {what}"),
            Failure::Kernel(what) => format!("the kernel, {op}: {what}"),
        }
    }
}

/// Returns a [`Failure::Said`]: `fail!("the radius must be positive")`, or a [`Failure::Coded`]:
/// `fail!(code "E0483", "no edge lies in the region")`.
macro_rules! fail {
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
    catch_unwind(AssertUnwindSafe(work))
        .unwrap_or_else(|panic| Err(Failure::Kernel(said_by(panic.as_ref()))))
        .map_err(|failure| failure.told(op))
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
        let kernel = what(|| Err(std::io::Error::other("lost").into()));
        assert_eq!(kernel, "the kernel, cut: lost");
    }

    #[test]
    fn a_panic_is_an_error() {
        let e = called::<()>("cut", || panic!("index {}", 7)).unwrap_err();
        assert_eq!(e.what(), "the kernel, cut: a panic: index 7");
    }
}
