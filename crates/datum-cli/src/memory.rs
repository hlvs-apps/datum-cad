//! The machine's memory as the CLI's schedulers see it: how much is still available. Read
//! from `/proc/meminfo` (Linux); unknown elsewhere — a scheduler then takes the choice that
//! needs the least memory. Scheduling only: no verdict, file or printed result depends on it.

/// A snapshot of the machine's memory, in bytes (`None`: unknown).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Memory {
    /// What the kernel estimates can still be allocated without swapping (`MemAvailable`).
    pub(crate) available: Option<u64>,
}

impl Memory {
    /// The memory now (`/proc/meminfo`).
    pub(crate) fn now() -> Memory {
        Memory {
            available: std::fs::read_to_string("/proc/meminfo")
                .ok()
                .and_then(|t| kib_field(&t, "MemAvailable:")),
        }
    }
}

/// What one memory-bounded job (the spring checks of one emitted root, the global STEP of one
/// mechanism assembly) is assumed to hold at most, per part it lowers: about twice the peak
/// one pose of the 228-part Verschalung measured (6.9 GiB, ≈ 31 MiB per member; its global
/// STEP far less — AGENTS.md, "Export knob"), so that an estimate errs towards running the
/// jobs one after another.
pub(crate) const JOB_BYTES_PER_PART: u64 = 64 << 20;

/// The least a memory-bounded job is assumed to hold, however few parts it has.
pub(crate) const JOB_BYTES_MIN: u64 = 1 << 30;

/// What a job lowering `parts` parts is assumed to hold at most ([`JOB_BYTES_PER_PART`],
/// at least [`JOB_BYTES_MIN`]).
pub(crate) fn job_bytes(parts: usize) -> u64 {
    u64::try_from(parts)
        .unwrap_or(u64::MAX)
        .saturating_mul(JOB_BYTES_PER_PART)
        .max(JOB_BYTES_MIN)
}

/// The cores this process may use (1 when unknown).
pub(crate) fn cores() -> usize {
    std::thread::available_parallelism().map_or(1, std::num::NonZeroUsize::get)
}

/// How many of the jobs `needs` (what each is assumed to hold, [`job_bytes`]) to run at once:
/// the most whose LARGEST needs fit together into three quarters of the memory `memory` says
/// is available, at most one per four of `cores` (each job runs parallel work of its own),
/// always at least one. One when the available memory is unknown — a schedule never trades
/// memory it cannot see for speed.
pub(crate) fn concurrent_jobs(needs: &[u64], memory: &Memory, cores: usize) -> usize {
    let Some(available) = memory.available else {
        return 1;
    };
    let budget = available / 4 * 3;
    let mut largest = needs.to_vec();
    largest.sort_unstable_by(|a, b| b.cmp(a));
    let mut held = 0u64;
    let fit = largest
        .iter()
        .take_while(|&&need| {
            held = held.saturating_add(need);
            held <= budget
        })
        .count();
    fit.min(cores / 4).max(1)
}

/// The value of the `key` line (`key   1234 kB`) of a `/proc` table, in bytes.
fn kib_field(table: &str, key: &str) -> Option<u64> {
    let line = table.lines().find(|l| l.starts_with(key))?;
    let mut words = line[key.len()..].split_whitespace();
    let kib: u64 = words.next()?.parse().ok()?;
    match words.next() {
        Some("kB") => kib.checked_mul(1024),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=the `/proc` fields the schedulers size their concurrency from are read
    // as bytes, and an absent or malformed field is UNKNOWN (never zero, never a guess);
    // fails_when=a unit is dropped, a prefix-matching key is taken for another, or a
    // malformed line parses; why_new=`Memory`; seam=`kib_field`; no_claim=the kernel's own
    // estimate.
    // Value: protects=the memory bound of the concurrent jobs (the spring checks of several
    // emitted roots, the global STEPs of several assemblies): a job runs beside others only
    // when the largest jobs' assumed needs fit together into three quarters of the available
    // memory and the cores allow it; unknown memory, a small machine or one big job means one
    // job at a time; fails_when=the bound sums the smallest jobs, ignores the cores, returns 0,
    // or runs jobs concurrently on a machine whose memory it cannot see; why_new=the review's
    // unbounded per-root threads (+4.5 GB on the Verschalung export); seam=`concurrent_jobs`;
    // no_claim=what a job really holds (the per-part figure is an assumption).
    #[test]
    fn concurrent_jobs_fit_the_available_memory_and_the_cores() {
        const GIB: u64 = 1 << 30;
        let free = |gib: u64| Memory {
            available: Some(gib * GIB),
        };
        // The 228-part machine in two poses: ~14 GiB each.
        let machine = job_bytes(228);
        assert_eq!(machine, 228 * 64 * (1 << 20));
        let poses = [machine, machine];
        assert_eq!(
            concurrent_jobs(&poses, &free(45), 24),
            2,
            "a big workstation"
        );
        assert_eq!(concurrent_jobs(&poses, &free(26), 24), 1, "a 32 GB machine");
        assert_eq!(concurrent_jobs(&poses, &free(12), 8), 1, "a 16 GB laptop");
        assert_eq!(concurrent_jobs(&poses, &free(400), 4), 1, "four cores");
        assert_eq!(
            concurrent_jobs(&poses, &Memory::default(), 24),
            1,
            "unknown memory"
        );
        // The largest jobs decide: one big and two small ones never run all at once when
        // the big one does not fit beside the others.
        let mixed = [job_bytes(10), machine, job_bytes(10)];
        assert_eq!(job_bytes(10), JOB_BYTES_MIN);
        assert_eq!(concurrent_jobs(&mixed, &free(21), 24), 2);
        assert_eq!(concurrent_jobs(&mixed, &free(16), 24), 1);
        assert_eq!(
            concurrent_jobs(&mixed, &free(64), 8),
            2,
            "eight cores: two jobs"
        );
        assert_eq!(concurrent_jobs(&[], &free(64), 24), 1, "never zero");
        assert_eq!(job_bytes(usize::MAX), u64::MAX, "saturates");
    }

    #[test]
    fn proc_fields_are_bytes_and_a_missing_one_is_unknown() {
        let meminfo = "MemTotal:       64000000 kB\nMemFree:         1000 kB\n\
                       MemAvailable:   48000000 kB\n";
        assert_eq!(kib_field(meminfo, "MemAvailable:"), Some(48_000_000 * 1024));
        assert_eq!(kib_field(meminfo, "MemTotal:"), Some(64_000_000 * 1024));
        assert_eq!(kib_field(meminfo, "VmRSS:"), None);
        assert_eq!(kib_field("VmRSS: lots kB\n", "VmRSS:"), None);
        assert_eq!(kib_field("VmRSS: 12\n", "VmRSS:"), None, "no unit");
        assert_eq!(
            kib_field("VmRSS:\t  2048 kB\n", "VmRSS:"),
            Some(2048 * 1024)
        );
        // The machine's memory can be read where `/proc` exists.
        if std::path::Path::new("/proc/meminfo").exists() {
            let now = Memory::now();
            assert!(now.available.is_some_and(|a| a > 0), "{now:?}");
        }
    }
}
