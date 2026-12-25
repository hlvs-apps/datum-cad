//! Run a check for its verdict alone: what it prints on the way is dropped.

/// Run `check` with this process's stdout and stderr pointed at nothing. (Where that is not possible it
/// is printed.) What a panic says is lost with the rest, so its message is told again.
pub(crate) fn quietly<T>(check: impl FnOnce() -> T) -> T {
    #[cfg(unix)]
    let hidden = Hidden::new();
    let done = std::panic::catch_unwind(std::panic::AssertUnwindSafe(check));
    #[cfg(unix)]
    drop(hidden);
    done.unwrap_or_else(|panic| {
        let said = panic.downcast_ref::<String>().map(String::as_str);
        if let Some(why) = said.or(panic.downcast_ref::<&str>().copied()) {
            eprintln!("panicked: {why}");
        }
        std::panic::resume_unwind(panic)
    })
}

/// The two streams' real destinations; they are put back when this is dropped.
#[cfg(unix)]
struct Hidden([std::os::fd::OwnedFd; 2]);

#[cfg(unix)]
impl Hidden {
    /// `None`, and nothing changed, where the streams cannot be put back later.
    fn new() -> Option<Hidden> {
        use std::os::fd::{AsFd, AsRawFd};
        flush();
        let nothing = std::fs::OpenOptions::new()
            .write(true)
            .open("/dev/null")
            .ok()?;
        let stdout = std::io::stdout().as_fd().try_clone_to_owned().ok()?;
        let stderr = std::io::stderr().as_fd().try_clone_to_owned().ok()?;
        let hidden = Hidden([stdout, stderr]);
        for stream in [libc::STDOUT_FILENO, libc::STDERR_FILENO] {
            // SAFETY: both descriptors are open, and `dup2` only makes the second name the first one's
            // file.
            unsafe { libc::dup2(nothing.as_raw_fd(), stream) };
        }
        Some(hidden)
    }
}

#[cfg(unix)]
impl Drop for Hidden {
    fn drop(&mut self) {
        use std::os::fd::AsRawFd;
        flush();
        for (real, stream) in self
            .0
            .iter()
            .zip([libc::STDOUT_FILENO, libc::STDERR_FILENO])
        {
            // SAFETY: as in `Hidden::new`; `real` is open for as long as `self` is.
            unsafe { libc::dup2(real.as_raw_fd(), stream) };
        }
    }
}

/// What is still buffered goes where it was written to.
#[cfg(unix)]
fn flush() {
    use std::io::Write;
    let _ = std::io::stdout().flush();
    let _ = std::io::stderr().flush();
}
