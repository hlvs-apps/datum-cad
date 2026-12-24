//! Child processes that never outlive their use: each is the leader of its own process group,
//! killed as a whole and reaped.

use std::future::Future;
use std::io::{self, Read, Seek, SeekFrom};
use std::path::Path;
use std::process::{Command, ExitStatus};
use std::time::Duration;

use tokio::process::{ChildStdin, ChildStdout};
use tokio::sync::oneshot;

/// How much of a dead child's stderr is shown.
const STDERR_TAIL: u64 = 4 * 1024;

/// Starts the children, all from one thread. On Linux a child is killed with its parent
/// THREAD (`PR_SET_PDEATHSIG`), and a runtime's threads come and go; this one lives exactly
/// as long as the session.
#[derive(Clone)]
pub(super) struct Spawner(std::sync::mpsc::Sender<Job>);

struct Job {
    command: Command,
    started: oneshot::Sender<io::Result<Child>>,
}

impl Spawner {
    /// Needs a tokio runtime.
    pub fn start() -> io::Result<Self> {
        let (jobs, queue) = std::sync::mpsc::channel::<Job>();
        let runtime = tokio::runtime::Handle::current();
        std::thread::Builder::new()
            .name("datum-children".into())
            .spawn(move || {
                let _in_runtime = runtime.enter();
                for job in queue {
                    // With nobody waiting any more the child is dropped, so killed, here.
                    let _ = job.started.send(Child::spawn(job.command));
                }
            })?;
        Ok(Spawner(jobs))
    }

    pub async fn spawn(&self, command: Command) -> io::Result<Child> {
        let gone = || io::Error::other("the session is ending");
        let (started, child) = oneshot::channel();
        self.0.send(Job { command, started }).map_err(|_| gone())?;
        child.await.map_err(|_| gone())?
    }
}

/// The command line of a child that does `work` (`__display-…`), for the caller to add to. Every
/// child of the viewer is started with it: what this run was started with and decides about the
/// geometry, a child has to be told, since it compiles the design on its own. That is `--printer`;
/// the environment it inherits.
pub(super) fn datum(exe: &Path, work: &str) -> Command {
    let mut command = Command::new(exe);
    command.arg(work);
    if let Some(printer) = crate::printer_flag() {
        // (One argument: an id with a dash in front is no option of the child.)
        command.arg(format!("--printer={printer}"));
    }
    command
}

/// A running child. Dropping it kills the group without waiting; [`Child::kill`] waits too.
pub(super) struct Child(tokio::process::Child);

impl Child {
    #[cfg_attr(not(unix), allow(unused_mut))]
    fn spawn(mut command: Command) -> io::Result<Self> {
        #[cfg(unix)]
        std::os::unix::process::CommandExt::process_group(&mut command, 0);
        #[cfg(target_os = "linux")]
        die_with_parent(&mut command);
        tokio::process::Command::from(command).spawn().map(Child)
    }

    pub fn take_pipes(&mut self) -> Option<(ChildStdin, ChildStdout)> {
        Some((self.0.stdin.take()?, self.0.stdout.take()?))
    }

    pub fn take_stdout(&mut self) -> Option<ChildStdout> {
        self.0.stdout.take()
    }

    pub async fn wait(&mut self) -> io::Result<ExitStatus> {
        self.0.wait().await
    }

    /// The status when it has ended already.
    pub fn ended(&mut self) -> Option<ExitStatus> {
        let group = self.0.id();
        let status = self.0.try_wait().ok().flatten()?;
        kill_group(group);
        Some(status)
    }

    pub async fn kill(&mut self) -> io::Result<ExitStatus> {
        self.signal_group();
        self.0.wait().await
    }

    fn signal_group(&mut self) {
        // Without an id it is reaped already, and its group was killed then.
        kill_group(self.0.id());
        #[cfg(not(unix))]
        let _ = self.0.start_kill();
    }
}

/// Kill the group a child leads or has led until this moment. The number of a group stays
/// taken as long as it has a member, and an empty one is not given to anybody else so soon: the
/// system hands the numbers out in a circle.
fn kill_group(leader: Option<u32>) {
    #[cfg(unix)]
    if let Some(pid) = leader.and_then(|id| i32::try_from(id).ok()) {
        // SAFETY: a plain system call; the child leads the group with its own number.
        unsafe { libc::killpg(pid, libc::SIGKILL) };
    }
    #[cfg(not(unix))]
    let _ = leader;
}

/// End what a child started and left behind when it ended by itself. Asked first and killed
/// only after a second: the X server a picture was drawn with ends in this moment anyway, and
/// removes its files.
async fn end_leftovers(leader: Option<u32>) {
    #[cfg(unix)]
    if let Some(pid) = leader.and_then(|id| i32::try_from(id).ok()) {
        // SAFETY: as above; signal 0 only asks whether anybody is there.
        let reached = |signal| unsafe { libc::killpg(pid, signal) } == 0;
        if !reached(libc::SIGTERM) {
            return;
        }
        for _ in 0..100 {
            tokio::time::sleep(Duration::from_millis(10)).await;
            if !reached(0) {
                return;
            }
        }
    }
    kill_group(leader);
}

pub(super) enum End {
    /// By itself, or the system cannot tell.
    Ended(io::Result<ExitStatus>),
    TimedOut,
    Cancelled,
}

/// Wait for a child that should end by itself. Whatever is returned, it is dead and reaped, and
/// so is what it started.
pub(super) async fn watch(
    mut child: Child,
    limit: Duration,
    cancelled: impl Future<Output = ()>,
) -> End {
    let group = child.0.id();
    let end = tokio::select! {
        biased;
        () = cancelled => End::Cancelled,
        ended = tokio::time::timeout(limit, child.wait()) => match ended {
            Ok(status) => {
                end_leftovers(group).await;
                return End::Ended(status);
            }
            Err(_) => End::TimedOut,
        },
    };
    let _ = child.kill().await;
    end
}

impl Drop for Child {
    fn drop(&mut self) {
        self.signal_group();
    }
}

/// Have the kernel kill the child when this thread ends, whatever ended it: a server killed
/// with SIGKILL runs no cleanup of its own.
#[cfg(target_os = "linux")]
fn die_with_parent(command: &mut Command) {
    use std::os::unix::process::CommandExt;
    let parent = std::process::id();
    // SAFETY: the closure runs between fork and exec and makes only async-signal-safe calls.
    unsafe {
        command.pre_exec(move || {
            if libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGKILL) != 0 {
                return Err(io::Error::last_os_error());
            }
            // The parent died before the call above: nobody would ever send the signal.
            if libc::getppid() as u32 != parent {
                return Err(io::Error::from_raw_os_error(libc::ESRCH));
            }
            Ok(())
        });
    }
}

/// How a child ended, for people: `exit code 2`, `signal 6 (SIGABRT)`.
pub(super) fn describe(status: ExitStatus) -> String {
    #[cfg(unix)]
    if let Some(signal) = std::os::unix::process::ExitStatusExt::signal(&status) {
        let name = match signal {
            libc::SIGABRT => " (SIGABRT)",
            libc::SIGBUS => " (SIGBUS)",
            libc::SIGFPE => " (SIGFPE)",
            libc::SIGILL => " (SIGILL)",
            libc::SIGKILL => " (SIGKILL)",
            libc::SIGSEGV => " (SIGSEGV)",
            libc::SIGTERM => " (SIGTERM)",
            _ => "",
        };
        return format!("signal {signal}{name}");
    }
    match status.code() {
        Some(code) => format!("exit code {code}"),
        None => "an unknown status".into(),
    }
}

/// The end of a child's stderr file, whole lines. The children write to a file and not a
/// pipe: a process they leave behind could hold a pipe open for ever.
pub(super) fn stderr_tail(file: &Path) -> String {
    let read = || -> io::Result<(Vec<u8>, bool)> {
        let mut f = std::fs::File::open(file)?;
        let skipped = f.metadata()?.len().saturating_sub(STDERR_TAIL);
        f.seek(SeekFrom::Start(skipped))?;
        let mut bytes = Vec::new();
        f.take(STDERR_TAIL).read_to_end(&mut bytes)?;
        Ok((bytes, skipped > 0))
    };
    let Ok((bytes, cut)) = read() else {
        return String::new();
    };
    let text = String::from_utf8_lossy(&bytes);
    let whole = match text.split_once('\n') {
        Some((_, rest)) if cut => rest,
        _ => &text,
    };
    whole.trim_end().to_string()
}
