//! # `profile` — wall AND CPU time of a phase (`DATUM_ASSEMBLY_PROFILE=1`)
//!
//! The assembly profile lines (`[assembly-profile] …`, stderr only, never the report) give
//! each phase's wall time; on a many-core machine that hides where the CPU goes (a phase
//! running on every core for a minute costs a laptop far more than a serial one). A
//! [`Stamp`] records the wall clock AND the process's CPU time (user + system, every
//! thread: `getrusage(RUSAGE_SELF)`) at its start; [`Stamp::report`] renders both deltas,
//! `12.345 s (cpu 45.6 s)`.
//!
//! The CPU figure is the PROCESS's: while phases run concurrently (`datum assembly` runs
//! its independent checks side by side) a phase's CPU includes the others' over the same
//! window; run with `DATUM_ASSEMBLY_PHASES=sequential` for an exact per-phase split.
//!
//! Profiling only: nothing here is read by a decision, and without the profile switch a
//! stamp is the wall clock alone (no system call).

use std::time::{Duration, Instant};

/// The process's CPU time so far (user + system, all threads), when the platform reports
/// it.
pub fn process_cpu() -> Option<Duration> {
    #[cfg(unix)]
    {
        // SAFETY: `getrusage` only writes the zero-initialised struct it is given.
        let mut usage: libc::rusage = unsafe { std::mem::zeroed() };
        if unsafe { libc::getrusage(libc::RUSAGE_SELF, &mut usage) } != 0 {
            return None;
        }
        let tv = |t: libc::timeval| {
            Duration::from_secs(u64::try_from(t.tv_sec).unwrap_or(0))
                + Duration::from_micros(u64::try_from(t.tv_usec).unwrap_or(0))
        };
        Some(tv(usage.ru_utime) + tv(usage.ru_stime))
    }
    #[cfg(not(unix))]
    {
        None
    }
}

/// A phase's start: the wall clock, and the process CPU time when profiling.
#[derive(Clone, Copy, Debug)]
pub struct Stamp {
    wall: Instant,
    cpu: Option<Duration>,
}

impl Stamp {
    /// Now (the CPU time is read only while `DATUM_ASSEMBLY_PROFILE=1`).
    pub fn now() -> Stamp {
        Stamp {
            wall: Instant::now(),
            cpu: if crate::ride_assembly::profiling() {
                process_cpu()
            } else {
                None
            },
        }
    }

    /// The wall time since the stamp (as [`Instant::elapsed`]).
    pub fn elapsed(&self) -> Duration {
        self.wall.elapsed()
    }

    /// The process CPU time since the stamp (`None`: not recorded or not available).
    pub fn cpu_elapsed(&self) -> Option<Duration> {
        let start = self.cpu?;
        Some(process_cpu()?.saturating_sub(start))
    }

    /// `"<wall> s (cpu <cpu> s)"`, or `"<wall> s"` without a CPU reading.
    pub fn report(&self) -> String {
        let wall = self.elapsed().as_secs_f64();
        match self.cpu_elapsed() {
            Some(cpu) => format!("{wall:.3} s (cpu {:.1} s)", cpu.as_secs_f64()),
            None => format!("{wall:.3} s"),
        }
    }
}

impl From<Instant> for Stamp {
    /// A bare wall-clock start (no CPU reading).
    fn from(wall: Instant) -> Stamp {
        Stamp { wall, cpu: None }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_stamp_reports_wall_and_cpu_when_cpu_was_read() {
        let s = Stamp {
            wall: Instant::now(),
            cpu: process_cpu(),
        };
        // Burn a little CPU so the delta is measurable on every platform that reports it.
        let mut x = 0u64;
        for i in 0..2_000_000u64 {
            x = x.wrapping_mul(6364136223846793005).wrapping_add(i);
        }
        std::hint::black_box(x);
        let r = s.report();
        assert!(r.ends_with(" s") || r.ends_with(" s)"), "{r}");
        if cfg!(unix) {
            assert!(s.cpu_elapsed().is_some());
            assert!(r.contains("(cpu "), "{r}");
        }
    }

    #[test]
    fn a_bare_instant_reports_wall_only() {
        let s = Stamp::from(Instant::now());
        assert!(s.cpu_elapsed().is_none());
        assert!(!s.report().contains("cpu"));
    }
}
