//! The VERDICT CACHE of the assembly checks (`DATUM_GATE_CACHE`, next to [`crate::gate_cache`]).
//!
//! A "simple question" — a re-run of `datum assembly`, a `datum verify` or `datum export` after
//! a `datum assembly` — re-ran every slow check on an UNCHANGED design: the settled motion and
//! the spring report, retention, collision, accessibility, the insertion order (the spring
//! mounting search), the dovetails. This cache stores what those checks PRINT and their verdict,
//! so a later command on the same design prints the same bytes in seconds.
//!
//! ## What is cached (a [`Unit`])
//!
//! - `datum assembly` (without `-o`): each deliverable's whole report
//!   ([`crate::assemble_deliverable`]: every check, its lines on stdout and stderr, its exit
//!   code) — kind `assembly`;
//! - the spring checks of each emitted root ([`crate::spring_report::check_roots`]: `datum
//!   verify`, the pre-write gate of `datum export` / `build -o`): the root's report and its
//!   status — kind `spring-root`. `datum assembly` also stores the entry of every deliverable
//!   it checked whose spring check it can PROVE equal to what `check_roots` would measure
//!   (the same calls on the same inputs: [`crate::spring_report::prefill_from_assembly`]),
//!   so an export after an assembly reuses it ([`Prefill`]);
//! - `datum assembly`'s laser plate verification ([`crate::laser::verify`]: every laser-cut
//!   plate lowered and profiled) — kind `laser`, [`laser_verify`].
//!
//! A unit's value is its OUTPUT — the exact bytes it wrote to stdout and stderr, in order —
//! and its verdict (the exit code / the status). It is recorded while the unit runs: the
//! process's stdout / stderr file descriptors are redirected into pipes for the unit's
//! duration and copied on to the real ones as they arrive (the live output is unchanged),
//! [`capture`]. `[assembly-profile]` / `[export-profile]` lines (timings, never part of the
//! report) are not stored. On a hit the bytes are written back in the same order and the
//! verdict returned: stdout, stderr without profile lines and the exit code are those of a
//! fresh run, byte for byte (`crates/datum-cli/tests/cli_verdict_cache.rs`).
//!
//! ## The trust model (the gate cache's)
//!
//! An entry is reused only when EVERYTHING the unit reads is equal. The key material — stored
//! in full in the entry and compared byte for byte on load — holds:
//!
//! - the cache format, the datum version and [`crate::gate_cache::SOURCE_HASH`] (every
//!   compiler source, the kernel shim, the CLI, the dependency lock and manifests: any code or
//!   dependency change misses), the build (debug / release, architecture, OS) and the
//!   OpenCascade version;
//! - the exact IR: SHA-256 of the design's `Debug` rendering plus every field it omits
//!   (the manufacturing record, the member-name tables, the view flags), and the content of
//!   every imported asset;
//! - the SOURCE MAP (every file's path and text: diagnostics are rendered from it);
//! - the unit's own inputs (`Debug`, exact: floats print their shortest round-trip form):
//!   the deliverable's root and name, its joint rows and the gate's insertion orders, the
//!   force / FEM status, the root's index and whether several roots are reported;
//! - every switch a check reads — [`crate::gate_cache::SWITCHES`] (`DATUM_JOINT_KERNEL`,
//!   `DATUM_JOINT_MEMO`, `DATUM_INSERTION_EXHAUSTIVE`, `DATUM_GEOM_MEMO`,
//!   `DATUM_MESH_COLLISION`, `DATUM_LOWERING_MEMO`, `DATUM_GEOM_CACHE`): a memo or cache
//!   switched off is never defeated by an entry stored with it on.
//!
//! NOT part of the key, because they provably change no printed byte and no verdict:
//! `DATUM_CONCURRENT_PHASES` (scheduling: `cli_concurrent_phases.rs` compares both modes),
//! `DATUM_SPRING_ROOT_THREADS` and `RAYON_NUM_THREADS` (scheduling, deterministic results),
//! `DATUM_ASSEMBLY_PROFILE` / `DATUM_EXPORT_PROFILE` (only profile lines, never stored),
//! `DATUM_GEOM_CACHE_MAX_MB` / `DATUM_GATE_CACHE_MAX_MB` (sizes), `--allow-indeterminate`
//! (read only where a file is written, outside every unit), the FEM knobs (the FEM status is
//! an input of the key). A run with a debug TRACE switch set (`DATUM_MESH_DEBUG`,
//! `DATUM_INSERTION_DEBUG`, `DATUM_JOINT_PROFILE`, `DATUM_MOTION_PROFILE`, `DATUM_INFER_DEBUG`:
//! they print lines of their own) neither reads nor writes the cache ([`BYPASS`]).
//!
//! Each entry ends in the SHA-256 of everything before it: a truncated, corrupt or foreign
//! entry is a miss. A hit says so only in the profile (`DATUM_ASSEMBLY_PROFILE=1`:
//! `[assembly-profile] verdict cache: … reused (key …)`), never in the output it replays; a
//! failed store likewise. `DATUM_GATE_CACHE=off` turns it off together with the gate cache —
//! the way to measure the checks themselves (a profile of a hit has no check lines).
//!
//! Only on Unix (the output is captured through the file descriptors); elsewhere every unit
//! runs as before.

use std::fmt::Write as _;
use std::process::ExitCode;

use datum_core::diag::SourceMap;
use datum_core::discharge::Status;
use datum_core::ir::Design;
use sha2::{Digest as _, Sha256};

use crate::gate_cache::{hex, sha_hex, GateCache};

/// Bump when the stored form changes (the source hash covers every code change).
pub(crate) const FORMAT: u32 = 1;

/// The first bytes of every entry.
const MAGIC: &[u8] = b"datum-verdict\n";

/// Debug TRACE switches: a run with any of them set prints lines of its own, so it neither
/// reads nor writes the cache.
pub(crate) const BYPASS: [&str; 5] = [
    "DATUM_MESH_DEBUG",
    "DATUM_INSERTION_DEBUG",
    "DATUM_JOINT_PROFILE",
    "DATUM_MOTION_PROFILE",
    "DATUM_INFER_DEBUG",
];

/// The prefixes of the profile lines a unit may print on stderr (timings of THIS run):
/// shown live, never stored.
const PROFILE_PREFIXES: [&[u8]; 2] = [b"[assembly-profile]", b"[export-profile]"];

/// The cache, when units are cached in this run: the gate cache's directory
/// (`DATUM_GATE_CACHE`), no trace switch set, and output capture available.
fn cache() -> Option<GateCache> {
    if cfg!(test) || !cfg!(unix) {
        // The CLI's own unit tests share one process (and its stdout / stderr) between
        // threads; the CLI tests run the binary.
        return None;
    }
    if BYPASS.iter().any(|v| std::env::var_os(v).is_some()) {
        return None;
    }
    GateCache::from_env()
}

/// A profile line (`DATUM_ASSEMBLY_PROFILE=1`) about the cache.
fn profile(line: std::fmt::Arguments<'_>) {
    if datum_core::ride_assembly::profiling() {
        eprintln!("[assembly-profile] verdict cache: {line}");
    }
}

// ---- the key -------------------------------------------------------------------------

/// A `fmt::Write` that hashes what is written (a `Debug` rendering is never materialized).
struct HashWriter(Sha256);

impl std::fmt::Write for HashWriter {
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        self.0.update(s.as_bytes());
        Ok(())
    }
}

/// SHA-256 (hex) of `value`'s `Debug` rendering.
fn debug_sha(value: &dyn std::fmt::Debug) -> String {
    let mut h = HashWriter(Sha256::new());
    // Writing into a hasher cannot fail; a `Debug` impl that errors only shortens the text.
    let _ = write!(h, "{value:?}");
    hex(&h.0.finalize())
}

/// SHA-256 (hex) of the WHOLE design: its `Debug` rendering and every field that rendering
/// omits (the manufacturing record while it holds only the pre-W2 surface, the member-name
/// tables, the view flags), each after a separator.
fn design_sha(design: &Design) -> String {
    let mut h = HashWriter(Sha256::new());
    let _ = write!(
        h,
        "{design:?}\u{1}{:?}\u{1}{:?}\u{1}{:?}\u{1}{:?}\u{1}{:?}",
        design.manufacturing,
        design.union_names,
        design.spread_names,
        design.check_view,
        design.view_subset
    );
    hex(&h.0.finalize())
}

/// The digests of what every unit of one command reads: the design (with its imported
/// assets' contents) and the source map. Computed once per command.
#[derive(Clone, Debug)]
pub(crate) struct Digest {
    design: String,
    assets: Vec<(String, String)>,
    source: String,
}

impl Digest {
    /// The digests of `design` and `source`; `None` when nothing is cached in this run (the
    /// cache is off), so a run without a cache pays nothing.
    pub(crate) fn of(design: &Design, source: &SourceMap) -> Option<Digest> {
        cache()?;
        let t0 = datum_core::profile::Stamp::now();
        let assets = design
            .imported_assets
            .iter()
            .map(|a| {
                let content = std::fs::read(&a.path)
                    .map(|b| sha_hex(&b))
                    .unwrap_or_else(|e| format!("unreadable: {e}"));
                (a.path.clone(), content)
            })
            .collect();
        let digest = Digest {
            design: design_sha(design),
            assets,
            source: debug_sha(source),
        };
        datum_core::ride_assembly::note("verdict cache: the key digests", t0);
        Some(digest)
    }
}

/// The key material of a unit (one JSON object, canonical: every field a string or a list).
fn material(kind: &str, digest: &Digest, inputs: &dyn std::fmt::Debug) -> String {
    #[derive(serde::Serialize)]
    struct Material<'a> {
        format: u32,
        kind: &'a str,
        datum_version: &'a str,
        source_hash: &'a str,
        build: String,
        kernel_version: String,
        design_sha256: &'a str,
        assets: &'a [(String, String)],
        source_sha256: &'a str,
        inputs_sha256: String,
        switches: Vec<(&'a str, Option<String>)>,
    }
    let m = Material {
        format: FORMAT,
        kind,
        datum_version: crate::gate_cache::DATUM_VERSION.trim(),
        source_hash: crate::gate_cache::SOURCE_HASH,
        build: format!(
            "{} {} {}",
            if cfg!(debug_assertions) {
                "debug"
            } else {
                "release"
            },
            std::env::consts::ARCH,
            std::env::consts::OS
        ),
        kernel_version: crate::kernel_version(),
        design_sha256: &digest.design,
        assets: &digest.assets,
        source_sha256: &digest.source,
        inputs_sha256: debug_sha(inputs),
        switches: crate::gate_cache::SWITCHES
            .iter()
            .map(|v| (*v, std::env::var(v).ok()))
            .collect(),
    };
    // Strings and numbers only: serializing cannot fail (an empty material would only be a
    // guaranteed miss).
    serde_json::to_string(&m).unwrap_or_default()
}

// ---- the stored value ------------------------------------------------------------------

/// A unit's verdict besides its output.
pub(crate) trait Outcome: Sized {
    /// The stored form (`None`: not storable — the unit is then not cached).
    fn encode(&self) -> Option<Vec<u8>>;
    /// Back from [`Outcome::encode`] (`None`: corrupt).
    fn decode(bytes: &[u8]) -> Option<Self>;
}

impl Outcome for ExitCode {
    fn encode(&self) -> Option<Vec<u8>> {
        // `ExitCode` exposes no value: find the byte it was made from.
        (0..=u8::MAX)
            .find(|&n| ExitCode::from(n) == *self)
            .map(|n| vec![n])
    }

    fn decode(bytes: &[u8]) -> Option<Self> {
        match bytes {
            [n] => Some(ExitCode::from(*n)),
            _ => None,
        }
    }
}

impl Outcome for Status {
    fn encode(&self) -> Option<Vec<u8>> {
        Some(vec![match self {
            Status::Pass => 0,
            Status::Fail => 1,
            Status::Indeterminate => 2,
        }])
    }

    fn decode(bytes: &[u8]) -> Option<Self> {
        match bytes {
            [0] => Some(Status::Pass),
            [1] => Some(Status::Fail),
            [2] => Some(Status::Indeterminate),
            _ => None,
        }
    }
}

/// A check that passes or stops the command with an exit code ([`laser_verify`]).
impl Outcome for Result<(), ExitCode> {
    fn encode(&self) -> Option<Vec<u8>> {
        match self {
            Ok(()) => Some(vec![0]),
            Err(code) => code.encode().map(|c| [&[1][..], &c].concat()),
        }
    }

    fn decode(bytes: &[u8]) -> Option<Self> {
        match bytes {
            [0] => Some(Ok(())),
            [1, code @ ..] => ExitCode::decode(code).map(Err),
            _ => None,
        }
    }
}

/// [`crate::laser::verify`] of the emitted `roots` (every laser-cut plate lowered and
/// profiled: seconds on a large design), cached as the unit `laser`.
pub(crate) fn laser_verify(
    design: &Design,
    roots: &[datum_core::ir::ShapeId],
    source: &SourceMap,
    digest: Option<&Digest>,
) -> Result<(), ExitCode> {
    let unit = Unit::new(
        "laser",
        "laser plate verification".to_string(),
        digest,
        &roots,
    );
    run(unit.as_ref(), || crate::laser::verify(design, roots, source))
}

/// Standard output.
const STDOUT: u8 = 1;
/// Standard error.
const STDERR: u8 = 2;

/// What a unit printed: its chunks in the order they arrived, each on its stream
/// ([`STDOUT`] / [`STDERR`]), profile lines left out.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub(crate) struct Transcript {
    chunks: Vec<(u8, Vec<u8>)>,
}

impl Transcript {
    fn push(&mut self, stream: u8, bytes: &[u8]) {
        if bytes.is_empty() {
            return;
        }
        match self.chunks.last_mut() {
            Some((s, b)) if *s == stream => b.extend_from_slice(bytes),
            _ => self.chunks.push((stream, bytes.to_vec())),
        }
    }

    /// Whether nothing was printed.
    pub(crate) fn is_empty(&self) -> bool {
        self.chunks.is_empty()
    }

    /// The bytes of `stream`, concatenated.
    #[cfg(test)]
    fn stream(&self, stream: u8) -> Vec<u8> {
        self.chunks
            .iter()
            .filter(|(s, _)| *s == stream)
            .flat_map(|(_, b)| b.iter().copied())
            .collect()
    }

    /// Print it again, chunk by chunk, through the process's stdout / stderr. A write that
    /// fails (a closed pipe) is skipped, as the rest of the output.
    fn replay(&self) {
        use std::io::Write;
        for (stream, bytes) in &self.chunks {
            if *stream == STDOUT {
                let _ = std::io::stdout().lock().write_all(bytes);
            } else {
                let _ = std::io::stdout().lock().flush();
                let _ = std::io::stderr().lock().write_all(bytes);
            }
        }
        let _ = std::io::stdout().lock().flush();
    }
}

fn put_bytes(out: &mut Vec<u8>, bytes: &[u8]) {
    out.extend_from_slice(&(bytes.len() as u64).to_le_bytes());
    out.extend_from_slice(bytes);
}

/// An entry: [`MAGIC`], the format, the key material, the outcome, the chunks (stream byte
/// and length-prefixed bytes each), then the SHA-256 of everything before it.
fn encode_entry(material: &str, outcome: &[u8], transcript: &Transcript) -> Vec<u8> {
    let size: usize = transcript.chunks.iter().map(|(_, b)| b.len() + 9).sum();
    let mut out = Vec::with_capacity(MAGIC.len() + material.len() + outcome.len() + size + 64);
    out.extend_from_slice(MAGIC);
    out.extend_from_slice(&FORMAT.to_le_bytes());
    put_bytes(&mut out, material.as_bytes());
    put_bytes(&mut out, outcome);
    out.extend_from_slice(&(transcript.chunks.len() as u64).to_le_bytes());
    for (stream, bytes) in &transcript.chunks {
        out.push(*stream);
        put_bytes(&mut out, bytes);
    }
    let sum = Sha256::digest(&out);
    out.extend_from_slice(&sum);
    out
}

/// A cursor over an entry's bytes; every read is bounds-checked.
struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        if n > self.0.len() {
            return None;
        }
        let (head, rest) = self.0.split_at(n);
        self.0 = rest;
        Some(head)
    }

    fn u64(&mut self) -> Option<u64> {
        Some(u64::from_le_bytes(self.take(8)?.try_into().ok()?))
    }

    fn bytes(&mut self) -> Option<&'a [u8]> {
        let n = usize::try_from(self.u64()?).ok()?;
        self.take(n)
    }
}

/// The outcome bytes and the transcript of an entry stored under `material`; `None` when the
/// entry is truncated, corrupt (its checksum), of another format or another key.
fn decode_entry(bytes: &[u8], material: &str) -> Option<(Vec<u8>, Transcript)> {
    let body_len = bytes.len().checked_sub(32)?;
    let (body, sum) = bytes.split_at(body_len);
    if Sha256::digest(body).as_slice() != sum {
        return None;
    }
    let mut r = Reader(body);
    if r.take(MAGIC.len())? != MAGIC {
        return None;
    }
    if u32::from_le_bytes(r.take(4)?.try_into().ok()?) != FORMAT {
        return None;
    }
    if r.bytes()? != material.as_bytes() {
        return None;
    }
    let outcome = r.bytes()?.to_vec();
    let n = r.u64()?;
    let mut transcript = Transcript::default();
    for _ in 0..n {
        let stream = *r.take(1)?.first()?;
        if stream != STDOUT && stream != STDERR {
            return None;
        }
        transcript.chunks.push((stream, r.bytes()?.to_vec()));
    }
    r.0.is_empty().then_some((outcome, transcript))
}

// ---- units -----------------------------------------------------------------------------

/// One cached unit of a command's report: its key in the cache.
pub(crate) struct Unit {
    cache: GateCache,
    hex: String,
    material: String,
    /// What the profile lines call it.
    what: String,
}

impl Unit {
    /// The unit `kind` (`what` in the profile) reading `digest`'s design and source plus
    /// `inputs`; `None` when nothing is cached in this run.
    pub(crate) fn new(
        kind: &str,
        what: String,
        digest: Option<&Digest>,
        inputs: &dyn std::fmt::Debug,
    ) -> Option<Unit> {
        let digest = digest?;
        let cache = cache()?;
        let material = material(kind, digest, inputs);
        Some(Unit {
            cache,
            hex: sha_hex(material.as_bytes()),
            material,
            what,
        })
    }

    /// The stored output and verdict, or `None` (a miss).
    pub(crate) fn lookup<T: Outcome>(&self) -> Option<Hit<T>> {
        let bytes = self.cache.load_blob(&self.hex)?;
        let (outcome, transcript) = decode_entry(&bytes, &self.material)?;
        Some(Hit {
            outcome: T::decode(&outcome)?,
            transcript,
            what: self.what.clone(),
            hex: self.hex.clone(),
        })
    }

    /// Store `transcript` and `outcome` (best effort: a failure is a profile line).
    fn store<T: Outcome>(&self, transcript: &Transcript, outcome: &T) {
        let Some(code) = outcome.encode() else {
            return;
        };
        let bytes = encode_entry(&self.material, &code, transcript);
        match self.cache.store_blob(&self.hex, &bytes) {
            Ok(()) => profile(format_args!(
                "{} stored ({} bytes, key {})",
                self.what,
                bytes.len(),
                self.hex
            )),
            Err(e) => profile(format_args!("{} not stored: {e}", self.what)),
        }
    }

    /// Run `unit` — printed live — and store what it printed and returned.
    pub(crate) fn record<T: Outcome>(&self, unit: impl FnOnce() -> T) -> T {
        let (outcome, transcript) = capture(true, unit);
        if let Some(transcript) = transcript {
            self.store(&transcript, &outcome);
        }
        outcome
    }

    /// Run `unit` SILENTLY (what it prints is stored, not shown; its profile lines are
    /// shown) and store what it printed and returned.
    pub(crate) fn record_silently<T: Outcome>(&self, unit: impl FnOnce() -> T) {
        let (outcome, transcript) = capture(false, unit);
        if let Some(transcript) = transcript {
            self.store(&transcript, &outcome);
        }
    }
}

/// A unit found in the cache.
pub(crate) struct Hit<T> {
    outcome: T,
    transcript: Transcript,
    what: String,
    hex: String,
}

impl<T> Hit<T> {
    /// Print the stored output again and return the stored verdict.
    pub(crate) fn replay(self) -> T {
        self.transcript.replay();
        profile(format_args!("{} reused (key {})", self.what, self.hex));
        self.outcome
    }
}

/// `unit` cached as `this`: replayed on a hit, else run (printed live) and stored.
pub(crate) fn run<T: Outcome>(this: Option<&Unit>, unit: impl FnOnce() -> T) -> T {
    let Some(this) = this else {
        return unit();
    };
    match this.lookup::<T>() {
        Some(hit) => hit.replay(),
        None => this.record(unit),
    }
}

// ---- datum assembly → the spring check of a root -----------------------------------------

/// What `datum assembly` needs to store the `spring-root` entry of the deliverable it checks
/// ([`Prefill::install`]): the unit [`crate::spring_report::check_roots`] would look up for
/// the root, and how `check_roots` picks the root's mounting order.
pub(crate) struct Prefill {
    pub(crate) unit: Unit,
    /// The root and its index among the emitted roots (`Springs in emitted pose #index+1`).
    pub(crate) root: Option<datum_core::ir::ShapeId>,
    pub(crate) index: usize,
    /// Whether several roots are reported (each under its header).
    pub(crate) several: bool,
    /// The scope root of the design `check_roots` measures the root on.
    pub(crate) scope_root: Option<datum_core::ir::ShapeId>,
    /// The gate's joint scopes and insertion orders (`check_roots`'s `mounting`).
    pub(crate) scopes: Vec<datum_core::joint::JointScope>,
    pub(crate) orders: Vec<(usize, datum_core::insertion::InsertionOrder)>,
    /// The joints `check_roots` would leave uncertified for the root.
    pub(crate) uncertified: Vec<usize>,
}

thread_local! {
    /// The [`Prefill`] of the deliverable `datum assembly` is checking on this thread.
    static PREFILL: std::cell::RefCell<Option<Prefill>> = const { std::cell::RefCell::new(None) };
}

/// Clears this thread's [`Prefill`] when dropped.
pub(crate) struct PrefillGuard(());

impl Drop for PrefillGuard {
    fn drop(&mut self) {
        PREFILL.with(|p| p.borrow_mut().take());
    }
}

impl Prefill {
    /// Make `prefill` this thread's until the guard drops (`None`: none).
    pub(crate) fn install(prefill: Option<Prefill>) -> PrefillGuard {
        PREFILL.with(|p| *p.borrow_mut() = prefill);
        PrefillGuard(())
    }

    /// This thread's [`Prefill`], taken (each is stored at most once).
    pub(crate) fn take() -> Option<Prefill> {
        PREFILL.with(|p| p.borrow_mut().take())
    }
}

// ---- output capture ----------------------------------------------------------------------

/// Run `unit` with this process's stdout and stderr recorded. `tee`: still printed live as
/// it arrives; else not printed at all (profile lines excepted: they always go to stderr).
/// The transcript is `None` when the output could not be captured (no pipe, another thread
/// already capturing, not Unix): `unit` then ran with the output as it was.
pub(crate) fn capture<T>(tee: bool, unit: impl FnOnce() -> T) -> (T, Option<Transcript>) {
    #[cfg(unix)]
    {
        let Some(active) = fd::Active::start(tee) else {
            return (unit(), None);
        };
        let out = unit();
        (out, Some(active.finish()))
    }
    #[cfg(not(unix))]
    {
        let _ = tee;
        (unit(), None)
    }
}

/// Whether a complete stderr line is a profile line (not stored).
fn is_profile(line: &[u8]) -> bool {
    PROFILE_PREFIXES.iter().any(|p| line.starts_with(p))
}

/// The recorder of one capture: stdout chunks as they come, stderr by complete lines (a
/// profile line is left out — and, when not teeing, still printed).
#[derive(Default)]
struct Recorder {
    transcript: Transcript,
    /// The stderr line still being written.
    line: Vec<u8>,
}

impl Recorder {
    /// Record `bytes` of `stream`; `forward` receives the profile lines (silent mode).
    fn feed(&mut self, stream: u8, bytes: &[u8], forward: &mut dyn FnMut(&[u8])) {
        if stream == STDOUT {
            self.transcript.push(STDOUT, bytes);
            return;
        }
        let mut rest = bytes;
        while let Some(at) = rest.iter().position(|&b| b == b'\n') {
            self.line.extend_from_slice(&rest[..=at]);
            rest = &rest[at + 1..];
            self.complete(forward);
        }
        self.line.extend_from_slice(rest);
    }

    fn complete(&mut self, forward: &mut dyn FnMut(&[u8])) {
        let line = std::mem::take(&mut self.line);
        if is_profile(&line) {
            forward(&line);
        } else {
            self.transcript.push(STDERR, &line);
        }
    }

    /// The transcript, the unfinished last stderr line included.
    fn finish(mut self, forward: &mut dyn FnMut(&[u8])) -> Transcript {
        if !self.line.is_empty() {
            self.complete(forward);
        }
        self.transcript
    }
}

#[cfg(unix)]
mod fd {
    //! The capture itself: file descriptors 1 and 2 pointed at pipes, a reader thread each.

    use std::io::Write;
    use std::os::fd::{AsFd, AsRawFd, OwnedFd, RawFd};
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex};

    use super::{Recorder, Transcript, STDERR, STDOUT};

    /// The thread capturing, and how deep (a unit may capture inside another one on the
    /// same thread; another thread does not capture while one does).
    static OWNER: Mutex<Option<(std::thread::ThreadId, usize)>> = Mutex::new(None);

    fn enter() -> bool {
        let me = std::thread::current().id();
        let mut owner = OWNER.lock().unwrap_or_else(|p| p.into_inner());
        match &mut *owner {
            Some((t, depth)) if *t == me => {
                *depth += 1;
                true
            }
            Some(_) => false,
            None => {
                *owner = Some((me, 1));
                true
            }
        }
    }

    fn leave() {
        let mut owner = OWNER.lock().unwrap_or_else(|p| p.into_inner());
        if let Some((_, depth)) = &mut *owner {
            *depth -= 1;
            if *depth == 0 {
                *owner = None;
            }
        }
    }

    /// `dup2(from, to)`, retried on `EINTR`.
    fn redirect(from: RawFd, to: RawFd) -> bool {
        loop {
            // SAFETY: plain system call on descriptors this process owns; `to` is 1 or 2.
            let r = unsafe { libc::dup2(from, to) };
            if r != -1 {
                return true;
            }
            if std::io::Error::last_os_error().kind() != std::io::ErrorKind::Interrupted {
                return false;
            }
        }
    }

    /// A running capture.
    pub(super) struct Active {
        /// What descriptors 1 and 2 were before (restored at the end).
        saved: [OwnedFd; 2],
        readers: Vec<std::thread::JoinHandle<()>>,
        closing: Arc<AtomicBool>,
        recorder: Arc<Mutex<Recorder>>,
        /// Where the profile lines go when not teeing (the saved stderr).
        forward: Option<std::fs::File>,
        restored: bool,
    }

    impl Active {
        /// Point descriptors 1 and 2 at fresh pipes and start their readers; `None` (nothing
        /// changed) when that is not possible.
        pub(super) fn start(tee: bool) -> Option<Active> {
            if !enter() {
                return None;
            }
            let active = Self::open(tee);
            if active.is_none() {
                leave();
            }
            active
        }

        fn open(tee: bool) -> Option<Active> {
            let (out_r, out_w) = std::io::pipe().ok()?;
            let (err_r, err_w) = std::io::pipe().ok()?;
            let stdout = std::io::stdout();
            let stderr = std::io::stderr();
            // No other thread writes while the descriptors change (Rust's own printing).
            let mut out_lock = stdout.lock();
            let err_lock = stderr.lock();
            let _ = out_lock.flush();
            let saved = [
                out_lock.as_fd().try_clone_to_owned().ok()?,
                err_lock.as_fd().try_clone_to_owned().ok()?,
            ];
            // Teeing, each reader copies its pipe to the real stream; silent, the stderr
            // reader still shows the profile lines there.
            let file = |fd: &OwnedFd| fd.try_clone().ok().map(std::fs::File::from);
            let targets = if tee {
                [(file(&saved[0]), None), (file(&saved[1]), None)]
            } else {
                [(None, None), (None, file(&saved[1]))]
            };
            let forward = if tee { None } else { file(&saved[1]) };
            if !redirect(out_w.as_raw_fd(), 1) {
                return None;
            }
            if !redirect(err_w.as_raw_fd(), 2) {
                redirect(saved[0].as_raw_fd(), 1);
                return None;
            }
            drop(err_lock);
            drop(out_lock);
            // Descriptors 1 and 2 now hold the only write ends.
            drop(out_w);
            drop(err_w);
            let mut active = Active {
                saved,
                readers: Vec::new(),
                closing: Arc::new(AtomicBool::new(false)),
                recorder: Arc::new(Mutex::new(Recorder::default())),
                forward,
                restored: false,
            };
            for ((stream, pipe), (live, forward)) in [
                (STDOUT, OwnedFd::from(out_r)),
                (STDERR, OwnedFd::from(err_r)),
            ]
            .into_iter()
            .zip(targets)
            {
                let closing = Arc::clone(&active.closing);
                let recorder = Arc::clone(&active.recorder);
                let spawned = std::thread::Builder::new()
                    .name(format!("datum-capture-{stream}"))
                    .spawn(move || read_pipe(stream, pipe, live, forward, closing, recorder));
                match spawned {
                    Ok(h) => active.readers.push(h),
                    Err(_) => {
                        // Put everything back (the caller leaves); a pipe nobody reads is
                        // closed with its thread's arguments.
                        active.restore();
                        active.join();
                        return None;
                    }
                }
            }
            Some(active)
        }

        /// Descriptors 1 and 2 back to what they were.
        fn restore(&mut self) {
            if self.restored {
                return;
            }
            let stdout = std::io::stdout();
            let stderr = std::io::stderr();
            let mut out_lock = stdout.lock();
            let err_lock = stderr.lock();
            let _ = out_lock.flush();
            redirect(self.saved[0].as_raw_fd(), 1);
            redirect(self.saved[1].as_raw_fd(), 2);
            drop(err_lock);
            drop(out_lock);
            self.restored = true;
        }

        /// Wait for the readers: every byte written before [`Active::restore`] is in the
        /// pipes; they read them all, then stop.
        fn join(&mut self) {
            self.closing.store(true, Ordering::SeqCst);
            for r in self.readers.drain(..) {
                let _ = r.join();
            }
        }

        /// Restore the descriptors and return what was printed.
        pub(super) fn finish(mut self) -> Transcript {
            self.restore();
            self.join();
            leave();
            self.restored = true;
            let recorder = std::mem::take(
                &mut *self.recorder.lock().unwrap_or_else(|p| p.into_inner()),
            );
            let mut forward = self.forward.take();
            let transcript = recorder.finish(&mut |line| {
                if let Some(f) = forward.as_mut() {
                    let _ = f.write_all(line);
                }
            });
            // Disarm the drop (already restored and joined).
            self.readers.clear();
            transcript
        }
    }

    impl Drop for Active {
        /// A unit that panicked: the descriptors go back and the output still arrives.
        fn drop(&mut self) {
            if !self.restored {
                self.restore();
                self.join();
                leave();
            }
        }
    }

    /// One reader: copy the pipe to `live` (teeing), record it (profile lines to `forward`
    /// when silent), until the end of the pipe — or, once `closing`, until it is empty.
    fn read_pipe(
        stream: u8,
        pipe: OwnedFd,
        mut live: Option<std::fs::File>,
        mut forward: Option<std::fs::File>,
        closing: Arc<AtomicBool>,
        recorder: Arc<Mutex<Recorder>>,
    ) {
        let fd = pipe.as_raw_fd();
        let mut buf = vec![0u8; 64 * 1024];
        loop {
            let mut pfd = libc::pollfd {
                fd,
                events: libc::POLLIN,
                revents: 0,
            };
            // SAFETY: one valid pollfd for a descriptor this thread owns.
            let ready = unsafe { libc::poll(&mut pfd, 1, 20) };
            if ready < 0 {
                if std::io::Error::last_os_error().kind() == std::io::ErrorKind::Interrupted {
                    continue;
                }
                return;
            }
            if ready == 0 {
                // Nothing arrived for a while: done once the descriptors are back (every
                // earlier write is already in the pipe and would have been readable).
                if closing.load(Ordering::SeqCst) {
                    return;
                }
                continue;
            }
            // SAFETY: reading into a buffer this thread owns, at most its length.
            let n = unsafe { libc::read(fd, buf.as_mut_ptr().cast(), buf.len()) };
            if n == 0 {
                return;
            }
            if n < 0 {
                match std::io::Error::last_os_error().kind() {
                    std::io::ErrorKind::Interrupted | std::io::ErrorKind::WouldBlock => continue,
                    _ => return,
                }
            }
            let bytes = &buf[..n as usize];
            if let Some(f) = live.as_mut() {
                if f.write_all(bytes).is_err() {
                    // The real stream is gone (a closed pipe): keep recording.
                    live = None;
                }
            }
            recorder
                .lock()
                .unwrap_or_else(|p| p.into_inner())
                .feed(stream, bytes, &mut |line| {
                    if let Some(f) = forward.as_mut() {
                        let _ = f.write_all(line);
                    }
                });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn design(src: &str) -> Design {
        let r = datum_core::pipeline::compile(src);
        assert!(r.accepted(), "{:?}", r.diagnostics);
        r.design.expect("a design")
    }

    fn digest(d: &Design, source: &SourceMap) -> Digest {
        Digest {
            design: design_sha(d),
            assets: Vec::new(),
            source: debug_sha(source),
        }
    }

    fn transcript(chunks: &[(u8, &[u8])]) -> Transcript {
        let mut t = Transcript::default();
        for (s, b) in chunks {
            t.push(*s, b);
        }
        t
    }

    // Value: protects=an entry is reused only under its own key and only when intact;
    // fails_when=a truncated / bit-flipped / foreign entry decodes (a replay of wrong
    // bytes); why_new=new entry format; seam=none; no_claim=the file I/O (gate_cache's)
    #[test]
    fn an_entry_round_trips_and_any_corruption_is_a_miss() {
        let t = transcript(&[
            (STDOUT, b"Assembly instructions:\n"),
            (STDERR, b"\x1b[33m[W0770] Warning:\x1b[0m play\n"),
            (STDOUT, b"OK\n\xff\x00 not utf-8"),
        ]);
        let bytes = encode_entry("{\"k\":1}", &[3], &t);
        assert_eq!(
            decode_entry(&bytes, "{\"k\":1}"),
            Some((vec![3], t.clone()))
        );
        // Another key: a miss.
        assert_eq!(decode_entry(&bytes, "{\"k\":2}"), None);
        // Every truncation and every single flipped bit: a miss.
        for n in 0..bytes.len() {
            assert_eq!(decode_entry(&bytes[..n], "{\"k\":1}"), None, "truncated at {n}");
        }
        for i in 0..bytes.len() {
            for bit in [0x01u8, 0x80] {
                let mut b = bytes.clone();
                b[i] ^= bit;
                assert_eq!(decode_entry(&b, "{\"k\":1}"), None, "byte {i} bit {bit:#x}");
            }
        }
        // Trailing garbage: a miss.
        let mut b = bytes.clone();
        b.push(0);
        assert_eq!(decode_entry(&b, "{\"k\":1}"), None);
    }

    #[test]
    fn outcomes_round_trip() {
        for code in [0u8, 1, 2, 3, 101, 255] {
            let e = ExitCode::from(code).encode().expect("an exit code");
            assert_eq!(e, vec![code]);
            assert!(ExitCode::decode(&e) == Some(ExitCode::from(code)));
        }
        assert!(ExitCode::SUCCESS.encode() == Some(vec![0]));
        assert!(ExitCode::FAILURE.encode() == Some(vec![1]));
        for s in [Status::Pass, Status::Fail, Status::Indeterminate] {
            assert_eq!(Status::decode(&s.encode().expect("a status")), Some(s));
        }
        assert_eq!(Status::decode(&[3]), None);
        assert!(ExitCode::decode(&[]).is_none());
        type Check = Result<(), ExitCode>;
        assert_eq!(Check::Ok(()).encode(), Some(vec![0]));
        assert!(matches!(Check::decode(&[0]), Some(Ok(()))));
        for code in [1u8, 2, 3] {
            let e = Check::Err(ExitCode::from(code)).encode().expect("a check");
            assert_eq!(e, vec![1, code]);
            assert!(Check::decode(&e) == Some(Err(ExitCode::from(code))));
        }
        for corrupt in [&[][..], &[0, 0], &[1], &[1, 2, 3], &[2]] {
            assert!(Check::decode(corrupt).is_none(), "{corrupt:?}");
        }
    }

    // Value: protects=profile lines (timings of one run) are never stored, every other
    // byte is, in order, split lines and an unfinished last line included;
    // fails_when=a profile line is replayed (a warm run's stderr shows a cold run's
    // timings) or a line split over two writes is lost / reordered; why_new=new recorder;
    // seam=none; no_claim=the descriptor redirection (CLI tests)
    #[test]
    fn the_recorder_keeps_every_byte_but_the_profile_lines() {
        let mut forwarded = Vec::new();
        let mut fwd = |l: &[u8]| forwarded.extend_from_slice(l);
        let mut r = Recorder::default();
        r.feed(STDOUT, b"a\nb", &mut fwd);
        r.feed(STDERR, b"warn", &mut fwd);
        r.feed(STDERR, b"ing\n[assembly-profile] x: 1.0 s\n[export-pro", &mut fwd);
        r.feed(STDOUT, b"c\n", &mut fwd);
        r.feed(STDERR, b"file] y\nerror: e\n  [assembly-profile] not at the start\nlast", &mut fwd);
        let t = r.finish(&mut fwd);
        assert_eq!(t.stream(STDOUT), b"a\nbc\n");
        assert_eq!(
            t.stream(STDERR),
            b"warning\nerror: e\n  [assembly-profile] not at the start\nlast"
        );
        assert_eq!(forwarded, b"[assembly-profile] x: 1.0 s\n[export-profile] y\n");
        // The order of the streams is kept chunk by chunk.
        let streams: Vec<u8> = t.chunks.iter().map(|c| c.0).collect();
        assert_eq!(streams, vec![STDOUT, STDERR, STDOUT, STDERR]);
    }

    // Value: protects=every input of a unit is in its key (design, a member rename the
    // `Debug` omits, the view flags, the source text and file names, the unit's own inputs,
    // every switch) and nothing else varies it; fails_when=one of them is left out (a warm
    // entry printed for a changed design / source / switch); why_new=new key;
    // seam=none; no_claim=imported assets (read from disk, as the gate cache's)
    #[test]
    fn the_key_covers_design_source_inputs_and_switches() {
        let src = "fn main() { process fdm; let ab = box(1mm, 1mm, 1mm); let cd = move(box(1mm, 1mm, 1mm), 5mm, 0mm, 0mm); emit union(ab, cd); }";
        let d = design(src);
        let source = SourceMap::single("a.datum", src);
        let k = |d: &Design, s: &SourceMap, inputs: &dyn std::fmt::Debug| {
            sha_hex(material("assembly", &digest(d, s), inputs).as_bytes())
        };
        let base = k(&d, &source, &(1, "x"));
        assert_eq!(base, k(&d, &source, &(1, "x")), "deterministic");
        // The IR.
        let d2 = design(&src.replace("5mm", "6mm"));
        assert_ne!(base, k(&d2, &source, &(1, "x")));
        // A rename only the member-name tables see.
        let renamed = design(&src.replace("ab", "xy"));
        assert_eq!(format!("{d:?}"), format!("{renamed:?}"));
        assert_ne!(base, k(&renamed, &source, &(1, "x")));
        // The view flags.
        let mut view = d.clone();
        view.check_view = true;
        assert_ne!(base, k(&view, &source, &(1, "x")));
        // The source text and the file name (diagnostics render both).
        assert_ne!(base, k(&d, &SourceMap::single("b.datum", src), &(1, "x")));
        assert_ne!(
            base,
            k(&d, &SourceMap::single("a.datum", format!("{src} ")), &(1, "x"))
        );
        // The unit's own inputs, bit-exactly.
        assert_ne!(base, k(&d, &source, &(2, "x")));
        assert_ne!(
            k(&d, &source, &0.1f64),
            k(&d, &source, &f64::from_bits(0.1f64.to_bits() + 1))
        );
        // The kind.
        assert_ne!(
            base,
            sha_hex(material("spring-root", &digest(&d, &source), &(1, "x")).as_bytes())
        );
        // Every switch the checks read.
        let m = material("assembly", &digest(&d, &source), &());
        for v in crate::gate_cache::SWITCHES {
            assert!(m.contains(&format!("\"{v}\"")), "{v} in {m}");
        }
        for v in ["DATUM_CONCURRENT_PHASES", "DATUM_SPRING_ROOT_THREADS"] {
            assert!(!m.contains(v), "{v} changes no output: not in {m}");
        }
        assert!(m.contains(crate::gate_cache::SOURCE_HASH));
    }

    #[test]
    fn a_unit_test_build_caches_nothing() {
        let d = design("fn main() { process fdm; emit box(1mm, 1mm, 1mm); }");
        let source = SourceMap::single("a.datum", "");
        assert!(Digest::of(&d, &source).is_none());
        let digest = digest(&d, &source);
        assert!(Unit::new("assembly", "x".into(), Some(&digest), &()).is_none());
        assert_eq!(run(None, || Status::Fail), Status::Fail);
    }
}
